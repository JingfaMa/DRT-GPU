/* 用小批次和有限时间表验证 RR 分段、时间复用、分页、回调异常恢复与后续搜索。 */
// Force both dimensions of the production window planner, including
// shared bitmap words. The dense CPU layout is used only by the oracle.
#include "tests/grid_roads.hpp"
#include "gpu.hpp"
#include "host/src3_run.hpp"
#include <cstring>

#include "check_time_table.hpp"
namespace {
using namespace src3_fixture;
using namespace drt::src3;
template<class T> bool same(std::vector<T> const &a,std::vector<T> const &b) {
  return a.size()==b.size() && (a.empty() || !std::memcmp(a.data(),b.data(),a.size()*sizeof(T)));
}
template<class F> void reject(F fn) {
  try {fn();} catch(std::exception const &) {return;}
  throw std::logic_error("expected failure");
}
// The GPU lookup must preserve every bit of a time, including on a
// change of index width, a partial final word or a raw page reset.
void checkCodes(Queue &q) {
  PageCodes dict;
  constexpr u32 cap=200000;
  auto table=q.reserve<u32>("code-test",cap);
  auto out=q.reserve<u32>("code-copy",cap);
  auto test=[&](u32 keys,u32 n,u32 width,u32 expectedFormat,u32 expectedStart) {
    std::vector<u32> raw(n+n*width),send,decoded(n*width);
    for(u32 i=0;i<n;++i) raw[i]=n+i*width;
    for(u32 i=0;i<n*width;++i) {
      u32 const key=i%keys;
      raw[n+i]=key==0 ? DRT_UNREACHABLE : key==1 ? 0u : 0x80000000u+key;
    }
    u32 start;
    u32 const format=dict.encode(raw,n,cap,send,start);
    assert(format==expectedFormat && start==expectedStart);
    assert(send.size()<=raw.size() && send.size()+start<=cap);
    q.write(table,send.data(),send.size()*sizeof(u32),size_t(start)*sizeof(u32));
    q.launch("checkPageValues",decoded.size(),0,0,table,format,width,out);
    q.read(out,decoded.data(),decoded.size()*sizeof(u32));
    assert(std::equal(decoded.begin(),decoded.end(),raw.begin()+n));
  };
  test(256,7,101,257,0);
  test(256,3,103,257,256);
  test(257,7,103,258,256);
  test(301,9,105,302,257);
  test(65537,1,65537,1,0);
  test(7,3,11,8,0);
  test(77,7,11,1,0); // a short page with no saving
  std::puts("PASS Search time dictionary, 8/16-bit indices, raw reset, exact u32, unreachable, cross-page append");
}
unsigned batches;
u32 interrupted(u32 *out,u32 *a,u32 *b,u32 n) {
  return (++batches==4) ? n-1 : timeP(out,a,b,n);
}
u32 blocked(u32 a,u32 b) {
  return a!=b && (a+13*b)%17==0 ? DRT_UNREACHABLE : timeS(a,b);
}
// A larger synthetic network with unequal east/west costs. The test
// deliberately keeps every candidate endpoint distinct to exceed 128 KiB.
u32 gridTime(u32 a,u32 b) {
  int dx=int(b%16)-int(a%16),dy=int(b/16)-int(a/16);
  return (dx>=0?dx:-2*dx)+(dy>=0?dy:-2*dy);
}
void run(Queue &q,u32 n,bool unreachable,bool distinct=false) {
  Roads roads;
  RoutingScope scope(roads);
  auto s=scenario(n,3,5);
  drt::Engine engine=unreachable?drt::Engine{blocked,nullptr,nullptr}:drt::Engine{timeS,timeM,timeP};
  if(distinct) {
    engine={gridTime,nullptr,nullptr};
    for(u32 k=2;k<s.reqs.size();++k) {
      auto &r=s.reqs[k];
      r.pickup.node=100+2*k;
      r.dropoff.pickup=r.pickup.node;
      r.dropoff.node=r.pickup.node+1;
    }
  } else if(n>=4) {
    for(u32 k=2;k<5;++k) s.reqs[k]=s.request(s.reqs[k].id,43,65,1,1000,36,70);
    s.reqs[3].pickup.t_requested=100; // expired copy, still supplies travel data
    s.reqs[5]=s.request(s.reqs[5].id,44,44,1,1000,80,50);
  }
  std::vector<VehicleView> fleet;
  for(auto const &car:s.fleet) fleet.push_back(car.view());
  drt::Cluster c{s.ids.data(),n,n};
  auto state=snapshot(s.reqs.data(),narrow(s.reqs.size()),fleet,s.round,s.bindings());
  auto plan=[&]{
    return prepareCluster(state,nullptr,engine,s.reqs.data(),c,fleet,s.round,s.bindings());
  };
  auto ref=s.prepare(engine,s.bindings());
  auto expected=runSrc3(q,ref);
  std::vector<u32> rr(size_t(n)*searchWords(n));
  auto read=[&](cl_mem buffer,std::vector<u32> &v) {q.read(buffer,v.data(),4*v.size());};
  read(enqueueRR(q,ref.rr,ref.batch.Tk),rr);
  auto verify=[&](drt::Engine const &provider,StreamLimits limits) {
    auto p=plan();
    RRStream stream(q,provider,limits);
    auto buffers=stream.build(p);
    auto const stats=stream.report();
    assert(stats.hostBytes<=limits.windowBytes && stats.scratchBytes<=limits.windowBytes);
    assert(stats.tableBytes<=limits.tableBytes && stats.rrBytes==u64(n)*(n-1)*20);
    assert(p.rr.times.empty() && p.batch.travel.times.empty());
    assert(same(p.batch.states,ref.batch.states));
    std::vector<u32> bitmap(rr.size()),times(buffers.travel.count);
    read(buffers.bitmap,bitmap);
    checkTimes(q,buffers.travel,ref.batch.travel);
    assert(bitmap==rr);
    auto graph=runRRV(q,p.batch,buffers.bitmap,nullptr,buffers.travel);
    auto out=runBeamSearch(q,graph);
    assert(out.candidateBytes<=limits.searchBytes);
    assert(q.poolBytes("window-")<=limits.searchBytes);
    if(distinct) {
      assert(out.layers>=2 && graph.travel.rootResident);
      if(limits.tableBytes==128*1024) {
        assert(graph.travel.pages && out.pageUpload && out.pageRead);
        auto again=runBeamSearch(q,graph);
        assert(again.sets==out.sets && same(again.events,out.events) && same(again.best,out.best));
        std::printf("PASS %u unique endpoints, default spill, prefix reused, Search replay, upload=%llu read=%llu\n",
                    2*n,(unsigned long long)out.pageUpload,(unsigned long long)out.pageRead);
      } else assert(!graph.travel.pages && graph.travel.nodes==2*n);
    }
    if(buffers.travel.pages) {
      if(buffers.travel.rootResident) assert(!graph.pageUpload && !graph.pageRead);
      else assert(graph.pageUpload>0);
    }
    else assert(!graph.pageUpload && !out.pageRead && !out.pageUpload);
    assert(out.flags==expected.flags && out.layers==expected.layers && out.sets==expected.sets);
    assert(same(out.best,expected.best) && same(out.events,expected.events));
    std::printf("PASS n=%u bytes=%zu windows=%u merged=%u slices=%u RR=%llu table=%zu\n",
                n,limits.windowBytes,stats.windows,stats.merged,stats.slices,
                (unsigned long long)stats.rrBytes,times.size()*4);
    // Every following build must overwrite this poison, including all tail bits.
    std::fill(bitmap.begin(),bitmap.end(),~0u);
    std::fill(times.begin(),times.end(),DRT_TIME_MISSING);
    q.write(buffers.bitmap,bitmap.data(),bitmap.size()*4);
    q.write(buffers.travel.table,times.data(),times.size()*4);
    q.finish();
  };
  verify(engine,{});
  if(distinct) {
    verify(engine,{128*1024,256*1024,4096});
    return;
  }
  if(n==1) verify(engine,{224,64,1024});
  if(n>=9) {
    if(n==9) verify(engine,{4096,256,1024}); // force root paging too
    verify(engine,{4096,512,1024}); // spills, with a partial Fast word
    verify(engine,{4096,128*1024,1024}); // repeated launches, no spill
  }
  if(n>=21) {
    verify(engine,{224});
    verify(engine,{451});
    verify(engine,{896});
    verify(engine,{size_t(n-1)*28*3});
  }
  // At depth seven this case needs more than 64 words even for a
  // single insertion. Never submit a partial task or drop candidates.
  if(n==33) {
    try {verify(engine,{4096,256,1024}); throw std::logic_error("missing guard");}
    catch(std::length_error const &e) {assert(std::strstr(e.what(),"one insertion"));}
    verify(engine,{4096,512,1024,8192});
    verify(engine,{4096,512,1024});
  }
  if(n==21 && !unreachable) {
    auto const before=q.launches;
    reject([&]{verify(engine,{223});});
    reject([&]{verify(engine,{224,3});});
    reject([&]{verify(engine,{224,512,4});});
    assert(q.launches==before);
    batches=0;
    reject([&]{verify({timeS,timeM,interrupted},{224});});
    assert(batches==4);
    verify({nullptr,timeM,nullptr},{224,512,1024});
    verify({timeS,nullptr,nullptr},{224});
    auto result=runSrc3(q,engine,s.reqs.data(),narrow(s.reqs.size()),c,fleet,s.round,s.bindings(),{224});
    assert(same(result.best,expected.best) && result.sets==expected.sets &&
           same(result.events,expected.events));
  }
}
}
int main(int argc,char **argv) {
  return testGPU(argc,argv,"tests/page_values.cl",[](Queue &q) {
    checkCodes(q);
    for(u32 n:{1,2,9,21,32,33,65}) run(q,n,false);
    run(q,21,true);
    run(q,97,false,true);
    std::puts("PASS src3 streamed time reuse, tiny windows, expired & repeated OD, partial callback recovery and Search");
  });
}
