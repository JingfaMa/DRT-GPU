/* 验证多层搜索、前缀和、设备缓冲区与候选路线，支持分析搜索各阶段的耗时。 */
// From the folder containing search.cl. No external data files.
#define CL_TARGET_OPENCL_VERSION 120
#ifdef __APPLE__
#define CL_SILENCE_DEPRECATION
#include <OpenCL/opencl.h>
#else
#include <CL/cl.h>
#endif
#include "fast.cl"
#include "search.clh"
#include "host/search_run.hpp"
using namespace drt_example;
#include <map>
#include <algorithm>
#include "full.clh"
#include <cassert>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "gpu.hpp"
static u32 lineTime(u32 a, u32 b) {
  return a>6 || b>6 ? DRT_TIME_MISSING : 10*(a>b?a-b:b-a);
}
static Batch sample(u32 cols,u32 beam,bool injectMissing,bool edges) {
  const u32 nvehs=3, nr=cols+2;
  constexpr u32 none=DRT_TIME_NONE, Tk=100, Tmax=200, phi_num=3, phi_den=2;
  std::vector<Request> reqs(nr);
  std::vector<RequestState> states(nr,RequestState{30,none,none});
  reqs[0]={190,{2,1,100,100},{5,0}};
  states[0].latest_pickup=110;
  reqs[cols+1]={191,{2,1,90,150},{5,0}};
  states[cols+1].actual_pickup=95;
  std::vector<Vehicle> vehs={{86,1,100,3,0,{0,0}},{52,1,100,2,0,{1,2}},
                             {90,1,100,1,1,{3,1}}};
  std::vector<Stop> root={{0,0,none},{0,0,999},{0,1,1000},{cols+1,1,140}};

  std::vector<u32> members(cols);
  std::vector<u8> dir(nvehs*cols,1);
  for(u32 j=0;j<cols;j++) {
    u32 r=cols-j;
    members[j]=r;
    reqs[r]={501+7*r,{3,1,100,100},{6,30}};
    switch(j%10) {
      case 1: reqs[r].pickup.node=4; states[r].direct=20; break;
      case 2: reqs[r].pickup.Wmax=20; break;
      case 3: reqs[r].pickup.q=2; break;
      case 4: dir[cols+j]=0; break;
      case 5: reqs[r].dropoff.node=1; states[r].direct=20; break;
      case 6: if(injectMissing) reqs[r].pickup.node=80; break;
      case 7: reqs[r].pickup.q=4; break;
      case 8: reqs[r].pickup.Wmax=1; break;
      case 9: // car 1 can serve it before the old pair only if their deadline is ignored
        reqs[r].pickup={3,2,115,5}; break;
    }
  }

  // Synthetic directed RR bitmap. Rows are cluster columns, like members[].
  u32 words=searchWords(cols);
  std::vector<u32> rr(cols*words,0);
  if(edges)
    for(u32 i=0;i<cols;i++) for(u32 step:{1u,7u,10u,31u}) {
      u32 j=(i+step)%cols;
      if(i!=j) rr[i*words+j/32]|=1u<<(j%32);
    }
  drt::TimeCache cache(lineTime);
  auto travel=drt::prepareTimes(cache,vehs,reqs,root,members);
  return {{cols,nvehs,beam},Tk,Tmax,phi_num,phi_den,vehs,reqs,states,root,
          std::move(travel),members,rr,dir};
}

#include "search_audit.hpp"

static void checkScan(Queue &q) {
  const std::vector<u32> zero(3);
  for(u32 n:{1u,32u,64u,65u,10001u,16384u,16385u,65539u,2u}) {
    std::vector<u32> counts(n);
    for(u32 j=0;j<n;j++) counts[j]=(j*13+5)%33;
    if(n==2) counts={UINT32_MAX,1};
    auto x=q.upload("test-counts",counts), y=q.reserve<u32>("prefix",n), ctrl=q.upload("tctrl",zero);
    auto before=q.launches;
    scanGraphCounts(q,x,n,y,0u,ctrl);
    assert(q.launches-before==3);
    auto a=get<u32>(q,ctrl,3);
    auto offsets=get<u32>(q,y,n);
    u64 sum=0;
    for(u32 j=0;j<n;j++) { assert(offsets[j]==sum); sum+=counts[j]; }
    if(n==2) assert(!a[0] && a[2]==4); else assert(a[0]==sum && !a[2]);
  }
  for(auto second:{1u,DRT_SCAN_BLOCK}) {
    std::vector<u32> a(16385,0);
    a[0]=UINT32_MAX; a[second]=1;
    auto x=q.upload("test-counts",a),y=q.reserve<u32>("prefix",a.size());
    auto ctrl=q.upload("tctrl",zero);
    scanGraphCounts(q,x,narrow(a.size()),y,1u,ctrl);
    assert(get<u32>(q,ctrl,3)==std::vector<u32>({0,0,SEARCH_OVERFLOW}));
  }
  std::puts("PASS scan sizes through 65539, single-group and block overflows");
}

static void compare(Queue &q,const char *name,const Batch &b) {
  std::printf("Case %s: %u vehicles, %u columns, B=%u\n",name,b.cfg.nvehs,b.cfg.num,b.cfg.beam);
  Audit ref(b,q);
  auto baseline=q.readBytes;
  auto graph=runRRV(q,b);
  assert(q.readBytes-baseline==graph.controlBytes);
  assert(graph.launches==(graph.first.layer.num?8u:4u));
  auto debug=runBeamSearch(q,graph,[&](const Inspect &s){ref.layer(s);});
  u32 calls=debug.layers?11:0;
  for(auto const &t:debug.trace) {
    calls+=8;
    for(u32 k=0;k<t.windows;++k) calls+=5+t.calls(k);
  }
  assert(debug.launches==calls && debug.candidateBytes<=graph.travel.searchBytes);
  debug.launches+=graph.launches;
  assert(readRV(q,graph)==ref.potential);
  u32 singles=0;
  for(auto word:ref.potential) singles+=__builtin_popcount(word);
  assert(singles==graph.edges);
  const auto exported=readRVEdges(q,graph);
  assert(exported.size()==singles);
  for(auto const &e:exported) {
    assert(e.req==b.members.at(e.col) && e.route.size()==b.vehs.at(e.row).route.sz+2);
    assert(searchBit(ref.potential.data(),b.cfg.num,e.row,e.col));
  }
  ref.verify(debug);
  auto auditBytes=q.readBytes-baseline;
  const auto uploaded=q.uploadedBytes;
  baseline=q.readBytes;
  auto out=runSearch(q,b); // no inspection callback: no intermediate array reads
  ref.verify(out);
  assert(q.readBytes-baseline==out.controlBytes+out.resultBytes);
  std::printf("  buffer bytes: audit read=%llu normal read=%llu normal upload=%llu\n",
              (unsigned long long)auditBytes,(unsigned long long)(q.readBytes-baseline),
              (unsigned long long)(q.uploadedBytes-uploaded));
  assert(out.launches==debug.launches && out.controlBytes==12u*(out.layers+1)+(out.layers?8u:0u));
  std::printf("  PASS audit and normal, %u Full tasks, %u launches per run, flags=%u\n",
              ref.total,out.launches,out.flags);
  std::printf("  normal readback: %zu control bytes + %zu output bytes\n",out.controlBytes,out.resultBytes);
  if(b.cfg.nvehs<=3) for(const auto &a:out.best) if(a.sz)
    std::printf("  vehicle %u: %u requests, %lld seconds, %u stops\n",
                a.veh,a.sz,(long long)a.cost,a.route.sz);
  if(std::getenv("DRT_FULL_BENCH")) {
    for(u32 j=0;j<5;++j) runSearch(q,b);
    std::vector<double> ms;
    for(u32 j=0;j<21;++j) {
      auto start=Clock::now();
      auto got=runSearch(q,b);
      ms.push_back(elapsedMs(start));
      ref.verify(got);
    }
    std::sort(ms.begin(),ms.end());
    std::printf("BENCH vehicles=%u orders=%u B=%u median=%.4f ms p25=%.4f p75=%.4f\n",
                b.cfg.nvehs,b.cfg.num,b.cfg.beam,ms[10],ms[5],ms[15]);
  }
}
// Run the original RR with one work-item per row, then pass its device
// bitmap to Search without an intervening host read or RR upload.
static void checkRR(Queue &q) {
  Batch b{};
  b.cfg={2,1,2}; b.Tk=100; b.Tmax=500; b.phiNum=3; b.phiDen=2;
  b.vehs={{127,1,100,4,0,{0,0}}};
  b.reqs={{71,{2,1,100,200},{4,200}}, {12,{3,1,100,200},{5,200}}};
  u32 const ids[]={71,12};
  b.members=drt::clusterMembers(b.reqs,ids,2);
  b.directions={1,1};
  // Directed times make using the reverse leg by mistake detectable.
  auto road=[](u32 a,u32 b){return a>b ? (a-b)*13 : (b-a)*10;};
  drt::TimeCache cache(road);
  for(auto const &r:b.reqs)
    b.states.push_back({cache.get(r.pickup.node,r.dropoff.node),DRT_TIME_NONE,DRT_TIME_NONE});
  const std::vector<u32> zero={0};
  std::vector<u32> data[2];
  for(u32 i=0;i<2;i++) {
    auto row=cache.rrTimes(b.reqs[i],b.reqs[1-i]);
    data[i].assign(row.begin(),row.end());
  }
  b.travel=drt::prepareTimes(cache,b.vehs,b.reqs,b.stops,b.members);
  auto reqs=q.upload("rr-requests",b.reqs), rr=q.reserve<u32>("rr-test",2);
  for(u32 i=0;i<2;i++) {
    auto bitmap=q.upload("rr-row",zero), times=q.upload("rr-times",data[i]);
    q.launch("buildRR",1,1,0,reqs,times,b.Tk,i,1u-i,1u,bitmap);
    q.copy(bitmap,rr,sizeof(u32),sizeof(u32)*i);
  }
  auto graph=runRRV(q,b,rr);
  assert(graph.rr==rr && graph.edges==2 && !graph.flags);
  auto const uploaded=q.uploadedBytes;
  const auto out=runBeamSearch(q,graph);
  auto again=runBeamSearch(q,graph);
  assert(again.sets==out.sets && again.events.size()==out.events.size());
  assert(q.uploadedBytes==uploaded && readRV(q,graph)==std::vector<u32>({3}));
  std::printf("  RR-V %.3f ms (%u launches), Beam %.3f ms (%u launches), zero re-upload\n",
              graph.buildMs,graph.launches,out.beamMs,out.launches);
  assert(out.layers==2 && !out.flags && out.best[0].sz==2 && out.sets[0]==3);
  assert(get<u32>(q,rr,2)==std::vector<u32>({2,1}));
  assert(out.best[0].cost==40 && out.events.size()==4);
  for(u32 i=0;i<4;i++) assert(out.events[i].t==110+10*i);
  std::puts("PASS buildRR -> device bitmap -> Fast/Full/Search, two layers, cost 40 s");
  // Missing inter-order times are first referenced by the second layer.
  b.travel.times.resize(b.travel.layout().pair);
  const auto incomplete=runSearch(q,b,{},rr);
  assert(incomplete.flags==1 && incomplete.best[0].sz==1);
  std::puts("PASS missing times at depth 2 signalled without fabricating a path");
}

static Batch manyVehicles(u32 vehicles=70) {
  auto many=sample(5,2,false,true);
  many.cfg.nvehs=vehicles;
  many.vehs.resize(vehicles,many.vehs.front());

  many.directions.assign(vehicles*5,1);
  for(u32 i=0;i<vehicles;++i) {
    many.vehs[i].id=i+100;
    if(i%3==0) std::fill_n(many.directions.begin()+i*5,5,0);
  }
  drt::TimeCache cache(lineTime);
  many.travel=drt::prepareTimes(cache,many.vehs,many.reqs,many.stops,many.members);
  return many;
}

// Identical OD, many ties, an upper-triangular RR and poisoned tail bits.
// Tight pickup windows allow two riders together but no third pickup.
static Batch pairs(u32 cols,u32 beam) {
  Batch b{};
  b.cfg={cols,1,beam};
  b.Tk=100; b.Tmax=200; b.phiNum=3; b.phiDen=2;
  b.vehs={{11,1,100,2,0,{0,0}}};
  u32 words=searchWords(cols);
  b.rr.resize(size_t(cols)*words);
  for(u32 j=0;j<cols;++j) {
    b.members.push_back(cols-1-j);
    b.reqs.push_back({3*j+9,{2,1,100,10},{4,0}});
    b.states.push_back({20,DRT_TIME_NONE,DRT_TIME_NONE});
    b.directions.push_back(1);
    for(u32 k=j+1;k<words*32;++k)
      b.rr[j*words+k/32]|=1u<<(k%32);
  }
  drt::TimeCache cache(lineTime);
  b.travel=drt::prepareTimes(cache,b.vehs,b.reqs,b.stops,b.members);
  return b;
}

// Deliberately split a parent in the middle of a word, keep ties across
// boundaries, then shrink and restore the limit on the very same queue.
static void checkWindows(Queue &q) {
  auto b=pairs(6,2);
  auto g=runRRV(q,b);
  auto reference=runBeamSearch(q,g);
  auto const slot=searchSlotBytes(1,4);
  g.travel.searchBytes=sizeof(SearchRange)+4*slot;
  Audit cpu(b,q);
  cpu.quiet=true;
  u64 const sent=q.uploadedBytes;
  auto small=runBeamSearch(q,g,[&](Inspect const &s){cpu.layer(s);});
  cpu.verify(small);
  cpu.verify(reference);
  assert(cpu.crossTies && small.trace.at(0).tasks==30 && small.trace[0].step==2);
  assert(small.trace[0].windows==15 && small.trace.at(1).step==1);
  assert(small.candidateBytes==g.travel.searchBytes && q.uploadedBytes==sent);
  assert(cpu.stable && cpu.newOut<cpu.oldOut && cpu.archive<=cpu.oldBest);
  auto const read=q.readBytes;
  cpu.verify(runBeamSearch(q,g));
  assert(q.readBytes-read==small.controlBytes+small.resultBytes && q.uploadedBytes==sent);
  g.travel.searchBytes=sizeof(SearchRange)+3*slot-1;
  bool caught=false;
  try {runBeamSearch(q,g);} catch(std::length_error const &e) {
    caught=std::strstr(e.what(),"Search budget")!=nullptr;
  }
  assert(caught && q.poolBytes("window-")<=g.travel.searchBytes);
  g.travel.searchBytes=256*1024;
  cpu.verify(runBeamSearch(q,g));
  std::printf("PASS tiny windows, %u cross-window ties, exact byte cap, one-byte underflow, replay\n",
              cpu.crossTies);
}

// A non-tile-aligned cut, with an old ordered run spanning >64 lanes
// and >128 keys. The last page is shorter than the retained prefix.
static void checkWideMerge(Queue &q) {
  auto b=pairs(33,191);
  auto g=runRRV(q,b);
  auto reference=runBeamSearch(q,g);
  g.travel.searchBytes=sizeof(SearchRange)+(191+153)*searchSlotBytes(2,4);
  Audit cpu(b,q);
  cpu.quiet=true;
  auto out=runBeamSearch(q,g,[&](const Inspect &s){cpu.layer(s);});
  cpu.verify(out);
  cpu.verify(reference);
  assert(out.trace.at(0).step==153 && out.trace[0].windows==7);
  assert(cpu.stable>191 && cpu.crossTies && cpu.oldOut>cpu.newOut);
  assert(out.candidateBytes<=g.travel.searchBytes);
  std::puts("PASS stable Top-B slots, 191-way old run, 153-job windows, short tail");
}

// Only the centre touches all leaves. After adding the first leaf a
// child must inherit options from an older ancestor to reach depth four.
static Batch star() {
  auto b=pairs(129,4);
  b.vehs[0].capacity=4;
  std::fill(b.rr.begin(),b.rr.end(),0);
  std::fill(b.directions.begin(),b.directions.end(),0);
  b.directions[64]=1;
  for(u32 j:{0u,31u,32u,96u,128u}) {
    b.directions[j]=1;
    b.rr[64*searchWords(b.cfg.num)+j/32]|=1u<<(j%32);
  }
  return b;
}

// Beam-only wall time. The input graph stays on the device. Verify
// every layer against Audit before timing and each final result after.
static void beamMeasure(Queue &q,const char *name,const Batch &b) {
  auto g=runRRV(q,b);
  Audit ref(b,q);
  auto checked=runBeamSearch(q,g,[&](const Inspect &s){ref.layer(s);});
  ref.verify(checked);
  const auto uploaded=q.uploadedBytes;
  std::vector<double> ms;
  for(int j=-5;j<21;++j) {
    auto bytes=q.readBytes;
    auto start=Clock::now();
    auto out=runBeamSearch(q,g);
    auto dt=elapsedMs(start);
    if(j>=0) ms.push_back(dt);
    assert(q.uploadedBytes==uploaded && q.readBytes-bytes==out.controlBytes+out.resultBytes);
    assert(out.launches==checked.launches);
    ref.verify(out);
  }
  assert(get<u32>(q,g.rr,b.rr.size())==b.rr && readRV(q,g)==ref.potential);
  std::sort(ms.begin(),ms.end());
  std::printf("BEAM case=%s v=%u cols=%u B=%u layers=%u edges=%u tasks=%u launches=%u control=%zu result=%zu ms=%.5f p25=%.5f p75=%.5f\n",
              name,b.cfg.nvehs,b.cfg.num,b.cfg.beam,checked.layers,g.edges,
              ref.total-g.first.layer.num,checked.launches,checked.controlBytes,
              checked.resultBytes,ms[10],ms[5],ms[15]);
}

int main(int argc,char **argv) {
  return testGPU(argc,argv,"tests/reference_program.cl",[](Queue &q){
    if(std::getenv("DRT_SEARCH_BENCH")) {
      beamMeasure(q,"small",sample(32,1,false,true));
      beamMeasure(q,"multi",sample(65,5,false,true));
      beamMeasure(q,"wide",sample(257,8,false,true));
      beamMeasure(q,"sparse",star());
      beamMeasure(q,"dense",pairs(97,8));
      beamMeasure(q,"many",manyVehicles());
      return;
    }
    checkScan(q);
    checkRR(q);
    const bool bench=std::getenv("DRT_FULL_BENCH")!=nullptr;
    if(!bench) compare(q,"previous fixture with missing data",sample(67,3,true,true));
    compare(q,"word boundary",sample(32,1,false,true));
    compare(q,"multiword",sample(65,5,false,true));
    if(bench) compare(q,"large multiword",sample(257,8,false,true));
    else {
      compare(q,"no RR edges",sample(33,3,false,false));
      compare(q,"one column",sample(1,4,false,true));
      auto empty=sample(31,2,false,true);
      std::fill(empty.directions.begin(),empty.directions.end(),0);
      compare(q,"no Fast passes",empty);
    }
    if(!bench) {
      checkWindows(q);
      checkWideMerge(q);
      auto sparse=star();
      compare(q,"ancestor-only compatibility",sparse);
      auto g=runRRV(q,sparse);
      assert(runBeamSearch(q,g).best[0].sz==4);
      auto dense=pairs(129,3);
      compare(q,"129 roots, dense one-way RR and ties",dense);
      compare(q,"B exceeds one sort tile",pairs(33,191));
      compare(q,"B exceeds unique node count",pairs(17,999));
      compare(q,"wide rows with unequal costs",sample(257,8,false,true));
      for (u32 v:{7u,31u,63u,64u,65u})
        compare(q,"parent scan and gather boundary",manyVehicles(v));
    }
    auto many=manyVehicles();
    compare(q,"70 vehicles with gaps",many);
    auto invalid=sample(5,2,false,true);
    invalid.members[0]=UINT32_MAX;
    bool caught=false;
    try {runSearch(q,invalid);} catch(const std::runtime_error &ex) {
      caught=std::string(ex.what()).find("flags=2")!=std::string::npos;
    }
    assert(caught);
    std::puts("PASS invalid member rejected");
    std::puts("PASS all GPU search tests");
  });
}
