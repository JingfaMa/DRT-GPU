/* 逐位核对 Fast 两个入口的筛选结果、末尾补位及 RR-V 压缩后的任务顺序。 */
// Cross-check both Fast entry points, tail padding and RR-V compaction.
// The scalar fastCheck/fullCheck path does not use the GPU prefix cache.
#include "gpu.hpp"
#include "host/rrv_run.hpp"
#include "fast.cl"
#include "full.clh"
#include <array>
#include <random>

static constexpr u32 none=DRT_TIME_NONE;
static Batch fixture(u32 cars,u32 cols,u32 length,u32 step) {
  Batch b{};
  b.cfg={cols,cars,0}; b.Tk=100; b.Tmax=4000; b.phiNum=3; b.phiDen=2;
  std::mt19937 rng(71823+cols);
  auto draw=[&](u32 n){return u32(rng()%n);};
  auto road=[](u32 a,u32 d){return a<d?(d-a)*2:(a-d)*3;};
  auto add=[&](u32 from,u32 to,u32 q,u32 t,u32 w,bool onboard) {
    u32 i=narrow(b.reqs.size());
    b.reqs.push_back({301+5*i,{from,q,t,w},{to,800}});
    b.states.push_back({road(from,to),none,onboard?96u:none});
    return i;
  };
  for(u32 i=0;i<cols;++i)
    b.members.push_back(add(1+draw(8),1+draw(8),1+draw(4),90+draw(60),i%4?3000:draw(30),false));
  std::shuffle(b.members.begin(),b.members.end(),rng);
  for(u32 v=0;v<cars;++v) {
    const u32 m=length==none?v%35:length;
    const u32 start=narrow(b.stops.size());
    // Put the initial passenger's drop last. Some orders must wait for
    // a late seat release, even when a pickup has an early time window.
    for(u32 j=0;j<m/2;++j) {
      u32 r=add(1+draw(8),1+draw(8),1,110+draw(120),3000,false);
      b.stops.push_back({r,DRT_STOP_PICKUP,8888});
      b.stops.push_back({r,DRT_STOP_DROPOFF,9999});
    }
    if(m%2) b.stops.push_back({add(1,8,1,80,3000,true),DRT_STOP_DROPOFF,9999});
    b.vehs.push_back({700+v,1+draw(8),90+draw(30),4,m%2,{start,m}});
    for(u32 j=0;j<cols;++j) b.directions.push_back(step && (v+j)%step==0);
  }
  drt::TimeCache cache(road);
  b.travel=drt::prepareTimes(cache,b.vehs,b.reqs,b.stops,b.members,false);
  return b;
}

template<class T> static std::vector<T> read(Queue &q,cl_mem mem,size_t n) {
  std::vector<T> v(n);
  q.read(mem,v.data(),n*sizeof(T));
  return v;
}

struct Standalone {
  Queue &q;
  const Batch &b;
  cl_mem vehs,reqs,states,stops,times,members,dir;
  std::array<cl_mem,3> maps;
  Standalone(Queue &q,const Batch &b,const std::vector<u32> &seed):q(q),b(b) {
    vehs=q.upload("test-vehicles",b.vehs);
    reqs=q.upload("test-requests",b.travel.requests);
    states=q.upload("test-states",b.states);
    stops=q.upload("test-stops",b.stops);
    times=q.upload("test-times",b.travel.times);
    members=q.upload("test-members",b.members);
    dir=q.upload("test-dir",b.directions);
    maps={q.upload("test-pass",seed),q.upload("test-missing",seed),q.upload("test-bad",seed)};
  }
  void launch(u32 no,u32 rows,u32 base,u32 sz) {
    const auto &t=b.travel;
    size_t width=searchWords(base+sz)-base/32;
    q.launch("buildFast",width*32,32,rows,vehs,reqs,states,stops,times,members,dir,
             b.cfg.nvehs,narrow(b.reqs.size()),narrow(b.stops.size()),t.roots,t.groups,
             u64(t.times.size()),b.Tk,no,b.cfg.num,base,sz,maps[0],maps[1],maps[2]);
  }
};

static InsertionData data(const Batch &b,u32 v) {
  const auto &t=b.travel;
  return {t.requests.data(),b.states.data(),b.stops.data(),t.times.data(),narrow(b.reqs.size()),
          narrow(b.stops.size()),v,t.times.size(),t.layout()};
}

static void segment(Queue &q,const Batch &b,u32 no,u32 rows,u32 base,u32 sz) {
  const auto cols=b.cfg.num, words=searchWords(cols);
  std::vector<u32> seed(b.vehs.size()*words,0xa5a55a5au);
  Standalone gpu(q,b,seed);
  gpu.launch(no,rows,base,sz);
  std::array<std::vector<u32>,3> expected={seed,seed,seed};
  for(u32 v=no;v<no+rows;++v) {
    auto d=data(b,v);
    for(u32 j=base;j<searchWords(base+sz)*32;++j) {
      if(j>=base+sz && j<cols) continue;
      Position pos;
      i32 rc=DRT_INSERT_REJECT;
      if(j<cols) rc=fastCheck(&d,&b.vehs[v],b.Tk,b.members[j],b.directions[v*cols+j],&pos);
      u32 bit=1u<<(j%32);
      for(auto &m:expected) m[v*words+j/32]&=~bit;
      if(rc!=DRT_INSERT_REJECT)
        expected[rc==DRT_INSERT_OK?0:rc==DRT_INSERT_MISSING?1:2][v*words+j/32]|=bit;
    }
  }
  for(size_t i=0;i<3;++i) assert(read<u32>(q,gpu.maps[i],seed.size())==expected[i]);
}

// Check every bit and every retained task index, including empty rows.
static void graph(Queue &q,const Batch &b) {
  const auto g=runRRV(q,b);
  const u32 cols=b.cfg.num,words=searchWords(cols);
  auto fast=read<u32>(q,g.fast,b.vehs.size()*words);
  auto rv=readRV(q,g);
  std::vector<u32> want(fast.size()),edges(rv.size());
  std::vector<SearchRange> ranges;
  std::vector<u32> order;
  if(g.first.layer.num) {
    ranges=read<SearchRange>(q,g.first.ranges,b.vehs.size());
    order=read<u32>(q,g.first.order,g.first.layer.num);
  }
  u32 total=0,live=0,flags=0;
  for(u32 v=0;v<b.vehs.size();++v) {
    auto d=data(b,v);
    u32 start=total,count=0;
    std::vector<Stop> trial(b.vehs[v].route.sz+2);
    for(u32 j=0;j<cols;++j) {
      u32 r=b.members[j],bit=1u<<(j%32);
      Position p;
      i32 rc=fastCheck(&d,&b.vehs[v],b.Tk,r,b.directions[v*cols+j],&p);
      if(rc==DRT_INSERT_MISSING) flags|=SEARCH_MISSING;
      if(rc!=DRT_INSERT_OK) continue;
      want[v*words+j/32]|=bit;
      InsertionCheck c{r,DRT_CHECK_FULL,b.Tk,b.Tmax,b.phiNum,b.phiDen,1};
      InsertionResult result{};
      rc=fullCheck(&d,&c,&b.vehs[v],b.vehs[v].route,trial.data(),0,narrow(trial.size()),&result);
      if(rc==DRT_INSERT_MISSING) flags|=SEARCH_MISSING;
      if(rc==DRT_INSERT_OK) {
        assert(start+count<order.size() && order[start+count]==total);
        edges[v*words+j/32]|=bit;
        ++count;
      }
      ++total;
    }
    if(!ranges.empty()) assert(ranges[v].first==start && ranges[v].sz==count);
    live+=count;
  }
  assert(fast==want && rv==edges && live==g.edges && total==g.first.layer.num && flags==g.flags);
  assert(g.controlBytes==(total?20u:12u));
}

// Moving the pickup to the tail would wrongly rescue the first case.
static void firstPickup(Queue &q) {
  Batch b{};
  b.cfg={1,1,0}; b.Tk=100; b.Tmax=400; b.phiNum=4; b.phiDen=1;
  b.reqs={{901,{20,1,100,50},{40,5}}, {72,{10,1,70,200},{30,20}}};
  b.states={{20,none,none},{20,none,70}};
  b.vehs={{801,10,100,2,1,{0,1}}};
  b.stops={{1,DRT_STOP_DROPOFF,110}};
  b.members={0}; b.directions={1};
  drt::TimeCache cache([](u32 a,u32 d) {
    if(a==40 && d==30) return DRT_UNREACHABLE;
    if(a==20 && d==30) return 16u;
    return a<d?d-a:(a-d)*11/10;
  });
  auto checkCase=[&](i32 expected) {
    b.travel=drt::prepareTimes(cache,b.vehs,b.reqs,b.stops,b.members,false);
    auto d=data(b,0);
    Position p;
    assert(fastCheck(&d,&b.vehs[0],b.Tk,0,b.directions[0],&p)==expected);
    if(expected==DRT_INSERT_OK) assert(p.pu==0 && p.drop==1);
    segment(q,b,0,1,0,1);
    graph(q,b);
  };
  checkCase(DRT_INSERT_REJECT); // ride 26 > 20 + 5
  b.reqs[0].dropoff.Dmax=6;
  checkCase(DRT_INSERT_OK);
  b.states[0].direct=DRT_TIME_MISSING;
  b.directions[0]=0;
  checkCase(DRT_INSERT_REJECT);
  b.directions[0]=1;
  checkCase(DRT_INSERT_MISSING);
  // With both events at the head the original vehicle->stop leg is
  // not visited. A missing value there must not poison the Fast word.
  b.states[0].direct=20;
  b.travel.times[b.travel.layout().link+3]=11;
  b.travel.times[b.travel.layout().route]=DRT_TIME_MISSING;
  auto d=data(b,0);
  Position p;
  assert(fastCheck(&d,&b.vehs[0],b.Tk,0,1,&p)==DRT_INSERT_OK && !p.pu && !p.drop);
  segment(q,b,0,1,0,1);

  // No seat at the head. Neither exit at that gap is required. A short
  // block must also preserve this successful pickup after the last stop.
  b.vehs[0].capacity=1;
  b.travel=drt::prepareTimes(cache,b.vehs,b.reqs,b.stops,b.members,false);
  auto const link=b.travel.layout().link;
  b.travel.times[link+1]=b.travel.times[link+3]=DRT_TIME_MISSING;
  for(auto size:{link+4,link+1,link}) {
    b.travel.times.resize(size);
    auto view=data(b,0);
    i32 const rc=fastCheck(&view,&b.vehs[0],b.Tk,0,1,&p);
    if(size==link) assert(rc==DRT_INSERT_MISSING);
    else assert(rc==DRT_INSERT_OK && p.pu==1 && p.drop==1);
    segment(q,b,0,1,0,1);
  }
}

static void measure(Queue &q,const Batch &b) {
  graph(q,b); // CPU reference comparison outside the timed sections
  u32 v=b.cfg.nvehs,n=b.cfg.num;
  std::vector<u32> seed(v*searchWords(n));
  Standalone fast(q,b,seed);
  std::vector<double> screen,rrv;
  constexpr unsigned repeat=32;
  auto ref=runRRV(q,b);
  auto rv=readRV(q,ref);
  auto bitmap=read<u32>(q,ref.fast,seed.size());
  // Time the two paths in separate loops. Neither timing contains the
  // other's queue drain, intervening buffer uploads, or verification.
  for(int j=-5;j<21;++j) {
    auto time=Clock::now();
    for(unsigned k=0;k<repeat;++k) fast.launch(0,v,0,n);
    q.drain();
    if(j>=0) screen.push_back(elapsedMs(time)/repeat);
  }
  assert(bitmap==read<u32>(q,fast.maps[0],seed.size()));
  for(int j=-5;j<21;++j) {
    auto time=Clock::now();
    auto g=runRRV(q,b);
    double r=elapsedMs(time);
    assert(g.edges==ref.edges && g.flags==ref.flags && g.launches==ref.launches);
    if(j>=0) rrv.push_back(r);
    if(j==20) assert(rv==readRV(q,g) && bitmap==read<u32>(q,g.fast,seed.size()));
  }
  std::sort(screen.begin(),screen.end());
  std::sort(rrv.begin(),rrv.end());
  std::printf("BENCH v=%u n=%u m=%u edges=%u launches=%u Fast_ms=%.5f RR-V_ms=%.5f p25=%.5f p75=%.5f\n",
              v,n,b.vehs.front().route.sz,ref.edges,ref.launches,screen[10],rrv[10],rrv[5],rrv[15]);
}

int main(int argc,char **argv) {
  return testGPU(argc,argv,"rrv.cl",[](Queue &q) {
    if(std::getenv("DRT_RRV_BENCH")) {
      measure(q,fixture(3,65,0,1));
      measure(q,fixture(128,128,0,1));
      measure(q,fixture(32,65,6,4));
      measure(q,fixture(32,257,0,4));
      measure(q,fixture(8,2049,0,1));
      auto rejected=fixture(128,256,24,1);
      for(u32 j:rejected.members) {
        rejected.reqs[j].pickup.Wmax=rejected.travel.requests[j].Wmax=0;
        rejected.reqs[j].pickup.t=rejected.travel.requests[j].t=0;
      }
      measure(q,rejected);
      return;
    }
    firstPickup(q);
    for(u32 n:{1u,31u,32u,33u,63u,64u,65u,255u,256u,257u}) {
      auto b=fixture(5,n,2,3);
      segment(q,b,0,5,0,n);
      graph(q,b);
    }
    auto b=fixture(35,97,none,1);
    auto &t=b.travel;
    for(size_t i=t.layout().link;i<t.times.size();++i) {
      if(i%59==0) t.times[i]=DRT_TIME_MISSING;
      if(i%37==0) t.times[i]=DRT_UNREACHABLE;
    }
    segment(q,b,0,35,0,97);
    segment(q,b,1,33,7,67);
    segment(q,b,2,29,31,65);
    segment(q,b,0,35,93,4);
    graph(q,b);
    b.members[32]=UINT32_MAX;
    b.states[b.members[41]].direct=DRT_TIME_MISSING;
    segment(q,b,0,35,0,97);
    auto sparse=fixture(12,255,0,1);
    for(u32 v=0;v<12;++v)
      for(u32 j=0;j<255;++j) sparse.directions[255*v+j]=v%3 && (j<32 || j>=192);
    graph(q,sparse);
    std::fill(sparse.directions.begin(),sparse.directions.end(),0);
    graph(q,sparse);
    auto wide=fixture(129,4097,0,0); // 16,641 words with sparse survivors in different blocks
    wide.directions[0]=wide.directions[64*4097+110]=wide.directions.back()=1;
    graph(q,wide);
    graph(q,fixture(3,2048,2,1));
    graph(q,fixture(3,2049,2,1));
    std::puts("PASS Fast masks, partial words, missing/unreachable legs, 0..34 stops, RV bits and stable task ranges");
  });
}
