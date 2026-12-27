/* 对一个指定聚类从行驶时间重新构建 RR，串联 Fast、Full、RR-V 和 Search，记录阶段耗时。 */
// Single-cluster pipeline. Every invocation rebuilds all ordered RR
// pairs from road times. Batch::rr is empty, even during validation.
#include "tests/grid_roads.hpp"
#include "search_audit.hpp"
#include "host/src3_run.hpp"
#include <array>
#include <functional>
#include <queue>
#include <random>
#include <utility>

#include "check_time_table.hpp"
#include "tests/reference/rr_src2.hpp"
namespace {
using namespace src3_fixture;

enum Field {Convert,PrepRR,PrepRV,Prepare,RR,Upload,Fast,Pack,Full,Index,Remainder,RRV,Beam,Pipeline,Total,
            GpuRR,GpuBuild,GpuCommit,GpuFast,GpuFull,GpuOther,GpuBeam,GpuBeamFull,GpuSum,
            Setup,Expand,BeamFull,Dedup,Top,Read,GpuSetup,GpuExpand,GpuDedup,GpuTop,Fields};
const char *labels[]={"cpu_convert","cpu_rr","cpu_rv","cpu","rr","upload","fast","pack","full1","index",
                      "rv_other","rrv_inclusive","search","pipeline","total","gpu_rr","gpu_build","gpu_commit","gpu_fast",
                      "gpu_full1","gpu_rv_other","gpu_search","gpu_full_in_search","gpu_sum",
                      "setup","expand","beam_full","dedup","top","read","gpu_setup","gpu_expand",
                      "gpu_dedup","gpu_top"};
static_assert(sizeof(labels)/sizeof(*labels)==Fields);
struct Sample {
  std::array<double,Fields> t{};
  u32 rrCalls=0,rvCalls=0,beamCalls=0,gpuZeros=0,gpuOverlap=0;
};
struct Run {
  RRInput rr;
  Batch batch;
  RRVGraph graph;
  Output result;
  Sample sample;
  u32 sources=0;
};

void execute(Queue &q,Scenario &input,Run &r,bool split,bool original=false) {
  if(split) q.beginEvents();
  auto &m=r.sample;
  auto &b=r.batch;
  const auto start=Clock::now();
  Roads roads;
  drt::src3::PreparationTimes times;
  RoutingScope scope(roads);
  drt::Engine engine{timeS,timeM,timeP};
  // The historical --bench-rr test intentionally times identical eager
  // input buffers. All normal single-cluster runs use production windows.
  bool const streamed=!original && !std::getenv("DRT_RR_COMPARE");
  drt::src3::Prepared data;
  if(streamed) {
    std::vector<drt::src3::VehicleView> cars;
    for(auto const &c:input.fleet) cars.push_back(c.view());
    auto bind=input.bindings();
    auto state=drt::src3::snapshot(input.reqs.data(),narrow(input.reqs.size()),cars,input.round,bind);
    drt::Cluster cluster{input.ids.data(),narrow(input.ids.size()),narrow(input.ids.size())};
    data=drt::src3::prepareCluster(state,nullptr,engine,input.reqs.data(),cluster,cars,input.round,bind,&times);
  } else data=input.prepare(engine,input.bindings(),&times);
  assert(data.fleetRows.size()==data.batch.vehs.size());
  for(size_t i=0;i<data.batch.vehs.size();++i)
    assert(input.fleet.at(data.fleetRows[i]).id==data.batch.vehs[i].id);
  if(!data.batch.rr.empty()) throw std::logic_error("Pipeline forbids host RR bitmaps");
  const auto initial=q.launches;
  const auto bytes=q.readBytes;
  const auto prepared=Clock::now();
  std::unique_ptr<RRStream> stream;
  RRBuffers rr{};
  if(streamed) {
    stream=std::make_unique<RRStream>(q,engine);
    rr=stream->build(data);
  } else rr.bitmap=original?enqueueRRReference(q,data.rr,data.batch.Tk):enqueueRR(q,data.rr,data.batch.Tk);
  r.sources=roads.sources;
  auto bitmap=rr.bitmap;
  b=std::move(data.batch);
  r.rr=std::move(data.rr);
  if(split) q.finish();
  const auto built=Clock::now();
  m.rrCalls=q.launches-initial;
  RRVTimings stages;
  r.graph=runRRV(q,b,bitmap,split?&stages:nullptr,rr.travel);
  const auto seeded=Clock::now();
  const auto uploaded=q.uploadedBytes;
  SearchTimings beam;
  r.result=runBeamSearch(q,r.graph,{},split?&beam:nullptr);
  const auto end=Clock::now();
  auto ms=[](auto left,auto right){return std::chrono::duration<double,std::milli>(right-left).count();};
  m.t[Convert]=ms(start,times.converted); m.t[PrepRR]=ms(times.converted,times.rrReady);
  m.t[PrepRV]=ms(times.rrReady,prepared); m.t[Prepare]=ms(start,prepared);
  m.t[Beam]=ms(seeded,end); m.t[Pipeline]=ms(prepared,end); m.t[Total]=ms(start,end);
  m.rvCalls=r.graph.launches; m.beamCalls=r.result.launches;
  assert(r.graph.rr==bitmap && b.rr.empty() && q.uploadedBytes-uploaded==r.result.pageUpload);
  assert(q.readBytes-bytes==r.graph.controlBytes+r.result.controlBytes+r.result.resultBytes+r.graph.pageRead+r.result.pageRead);
  const u32 n=b.cfg.num;
  if(streamed) {
    assert(r.rr.times.empty() && b.travel.times.empty());
    assert(m.rrCalls==stream->report().windows && stream->report().rrBytes==u64(n)*(n-1)*20);
  } else assert(m.rrCalls==(original?3*n-1:1+(n-1)/rrRowsPerBatch(n)));
  assert(!r.graph.flags && !r.result.flags);
  if(!split) return;
  m.t[Setup]=beam.setup; m.t[Expand]=beam.expand; m.t[BeamFull]=beam.full;
  m.t[Dedup]=beam.dedup; m.t[Top]=beam.top; m.t[Read]=beam.read;
  m.t[RR]=ms(prepared,built);
  m.t[Upload]=stages.upload; m.t[Pack]=stages.pack; m.t[Index]=stages.index;
  m.t[Fast]=stages.fast; m.t[Full]=stages.full;
  m.t[RRV]=ms(built,seeded);
  m.t[Remainder]=m.t[RRV]-stages.fast-stages.full;
  // Check actual launches after timing. Every nonempty layer must
  // follow the same sequence, including layers with a single parent.
  std::vector<std::string> expected;
  auto scan=[&] {
    expected.insert(expected.end(),{"scanBlocks","scanCounts","addBlockOffsets"});
  };
  expected.insert(expected.end(),r.graph.fastBatches,"screenRRV");
  scan();
  if(r.graph.first.layer.num) {
    expected.push_back("packRRV");
    expected.insert(expected.end(),r.graph.fullBatches,"buildFullGroup");
    expected.insert(expected.end(),{"buildRRV","indexRRV"});
  }
  assert(expected.size()==m.rvCalls);
  if(r.result.layers) {
    expected.push_back("resetSearch");
    for(u32 depth=1;depth<=r.result.layers;++depth) {
      if(depth==1) expected.insert(expected.end(),{"rankSearch","finishSearch"});
      else {
        auto const &t=r.result.trace.at(depth-2);
        for(u32 j=0;j<t.windows;++j) {
          expected.push_back("packSearch");
          expected.insert(expected.end(),t.calls(j),"buildFullGroup");
          expected.insert(expected.end(),{"makeSearchNodes","uniqueSearch","rankSearch","finishSearch"});
        }
      }
      scan();
      expected.insert(expected.end(),{"gatherSearch","markSearch"});
      scan(); // final expansion counts zero, so there is no final pack
    }
  }
  assert(expected.size()==m.rvCalls+m.beamCalls);
  u32 k=0;
  bool expanding=false;
  cl_ulong last=0;
  q.visitEvents([&](const std::string &name,cl_ulong a,cl_ulong z) {
    if(k>=m.rrCalls && name!=expected.at(k-m.rrCalls))
      throw std::runtime_error("Unexpected kernel at "+std::to_string(k)+": "+name);
    if(z==a) ++m.gpuZeros;
    if(a<last) ++m.gpuOverlap;
    last=z;
    const bool full=name=="buildFullGroup";
    const double dt=double(z-a)/1e6;
    Field field;
    if(k<m.rrCalls) {
      assert(original?(name=="buildRR" || name=="commitRRRow"):name==(streamed?"buildRRWindow":"buildRRParallel"));
      field=GpuRR;
      m.t[name=="commitRRRow"?GpuCommit:GpuBuild]+=dt;
    }
    else if(k<m.rrCalls+m.rvCalls)
      field=full?GpuFull:name=="screenRRV"?GpuFast:GpuOther;
    else {
      field=GpuBeam;
      if(name=="markSearch" || name=="packSearch") expanding=true;
      if(full) expanding=false;
      Field part;
      if(full) part=GpuBeamFull;
      else if(name=="resetSearch") part=GpuSetup;
      else if(name=="uniqueSearch" || name=="makeSearchNodes") part=GpuDedup;
      else if(expanding) part=GpuExpand;
      else part=GpuTop;
      m.t[part]+=dt;
    }
    m.t[field]+=dt;
    m.t[GpuSum]+=dt;
    ++k;
  });
  assert(k==m.rrCalls+m.rvCalls+m.beamCalls);
}

struct Oracle {
  std::vector<u32> rr,rv,fast;
  Output out;
  u32 edges=0,asym=0,trials=0;
};
Oracle verify(Queue &q,const Run &r) {
  auto b=r.batch;
  const auto &g=r.graph;
  const u32 n=b.cfg.num,words=searchWords(n);
  Oracle ref;
  // The FIRST map read is after normal Search has already finished.
  ref.rr=get<u32>(q,g.rr,size_t(n)*words);
  Roads check;
  if(b.travel.times.empty()) {
    drt::TimeCache cache([&](u32 a,u32 d){return check(a,d);});
    b.travel=drt::prepareTimes(cache,b.vehs,b.reqs,b.stops,b.members);
    checkTimes(q,g.travel,b.travel);
  }
  for(u32 i=0;i<n;++i) for(u32 j=0;j<words*32;++j) {
    const bool got=(ref.rr[size_t(i)*words+j/32]>>(j%32))&1u;
    bool want=i!=j && j<n && edge(check,b.reqs[b.members[i]],b.reqs[b.members[j]],b.Tk);
    if(got!=want)
      throw std::runtime_error("RR mismatch at row "+std::to_string(i)+", col "+std::to_string(j)+
                               ", n="+std::to_string(n)+", got word="+
                               std::to_string(ref.rr[size_t(i)*words+j/32]));
    ref.edges+=got;
    if(got && !searchBit(ref.rr.data(),n,j,i)) ++ref.asym;
  }
  ref.rv=readRV(q,g);
  ref.fast=get<u32>(q,g.fast,ref.rv.size());
  Audit cpu(b,q,ref.rr);
  std::vector<u32> masks(ref.fast.size());
  for(auto job:cpu.jobs())
    masks[job.task.veh*words+job.link.col/32]|=1u<<(job.link.col%32);
  assert(masks==ref.fast);
  // Debug rerun only. The CPU independently enumerates and ranks every
  // layer. No bitmap is ever uploaded, including on this second call.
  auto debug=runBeamSearch(q,g,[&](const Inspect &s){cpu.layer(s);});
  cpu.verify(debug);
  cpu.verify(r.result);
  assert(ref.rv==cpu.potential && ref.rr==get<u32>(q,g.rr,ref.rr.size()));
  ref.out=r.result;
  ref.trials=cpu.total-g.first.layer.num;
  std::printf("CHECK n=%u cars=%u B=%u sources=%u pairs=%llu RR=%u one_way=%u Fast=%u RV=%u search_trials=%u layers=%u flags=%u\n",
              n,b.cfg.nvehs,b.cfg.beam,r.sources,(unsigned long long)n*(n-1),ref.edges,
              ref.asym,g.first.layer.num,g.edges,ref.trials,r.result.layers,r.result.flags);
  for(const auto &p:r.result.best) if(p.sz)
    std::printf("  proposal car=%u served=%u cost=%lld seconds stops=%u\n",
                b.vehs[p.veh].id,p.sz,(long long)p.cost,p.route.sz);
  return ref;
}
void compareRun(Queue &q,const Run &r,const Oracle &ref) {
  auto &g=r.graph;
  assert(get<u32>(q,g.rr,ref.rr.size())==ref.rr);
  assert(get<u32>(q,g.fast,ref.fast.size())==ref.fast && readRV(q,g)==ref.rv);
  auto &a=r.result;
  auto &b=ref.out;
  assert(a.flags==b.flags && a.layers==b.layers && a.sets==b.sets);
  assert(a.best.size()==b.best.size() && a.events.size()==b.events.size());
  for(size_t i=0;i<a.best.size();++i) assert(equalRecord(a.best[i],b.best[i]));
  for(size_t i=0;i<a.events.size();++i) assert(equalRecord(a.events[i],b.events[i]));
}

void summary(const std::vector<Sample> &samples,u32 n,bool split,bool original) {
  const auto &m=samples.front();
  const auto mode=split?"split":"normal";
  const auto impl=original?"original":"parallel";
  std::printf("MEDIAN mode=%s impl=%s n=%u calls=%u/%u/%u samples=%zu",mode,impl,n,m.rrCalls,m.rvCalls,
              m.beamCalls,samples.size());
  for(unsigned i=0;i<Fields;++i) {
    if(!split && i>Prepare && i!=Beam && i!=Pipeline && i!=Total) continue;
    std::vector<double> v;
    for(const auto &x:samples) v.push_back(x.t[i]);
    std::sort(v.begin(),v.end());
    std::printf(" %s=%.5f",labels[i],v[v.size()/2]);
    if(i==Total) std::printf(" p25=%.5f p75=%.5f",v[v.size()/4],v[v.size()*3/4]);
  }
  u32 zeros=0,overlap=0;
  for(auto &x:samples) {zeros+=x.gpuZeros;overlap+=x.gpuOverlap;}
  std::printf(" zero_events=%u overlapping_events=%u\n",zeros,overlap);
  if(std::getenv("DRT_PIPELINE_SAMPLES")) {
    u32 round=0;
    for(const auto &x:samples) {
      std::printf("RAW mode=%s impl=%s n=%u round=%u",mode,impl,n,++round);
      for(unsigned i=0;i<Fields;++i) {
        if(!split && i>Prepare && i!=Beam && i!=Pipeline && i!=Total) continue;
        std::printf(" %s=%.8f",labels[i],x.t[i]);
      }
      std::puts("");
    }
  }
  // A single observed run with additive wall-time components.
  auto ordered=samples;
  std::sort(ordered.begin(),ordered.end(),[](auto &a,auto &b){return a.t[Total]<b.t[Total];});
  if(split) {
    const auto &mid=ordered[ordered.size()/2].t;
    std::printf("ROW impl=%s n=%u",impl,n);
    for(unsigned i=0;i<Fields;++i) std::printf(" %s=%.5f",labels[i],mid[i]);
    std::puts("");
  }
}

// Time RR with one completion fence and no event profiling. Use identical
// seven-leg records for both implementations. Read back only after timing.
void timeRR(Queue &q,const RRInput &in,u32 tk,const Oracle &ref,int warm,int repeat) {
  const u32 n=rrColumns(in);
  std::vector<double> ms[2];
  q.finish();
  for(int j=-warm;j<repeat;++j) for(int k=0;k<2;++k) {
    const bool original=(j+warm+k)%2;
    auto start=Clock::now();
    auto bitmap=original?enqueueRRReference(q,in,tk):enqueueRR(q,in,tk);
    q.finish();
    const auto end=Clock::now();
    assert(get<u32>(q,bitmap,ref.rr.size())==ref.rr);
    if(j>=0) ms[original].push_back(std::chrono::duration<double,std::milli>(end-start).count());
  }
  for(bool original:{false,true}) {
    const char *impl=original?"original":"parallel";
    auto &v=ms[original];
    if(std::getenv("DRT_PIPELINE_SAMPLES")) {
      int round=0;
      for(double t:v) std::printf("RAW mode=rr_only impl=%s n=%u round=%d rr=%.8f\n",impl,n,++round,t);
    }
    std::sort(v.begin(),v.end());
    std::printf("MEDIAN mode=rr_only impl=%s n=%u samples=%zu rr=%.5f p25=%.5f p75=%.5f\n",
                impl,n,v.size(),v[v.size()/2],v[v.size()/4],v[v.size()*3/4]);
  }
}

// Eq. (9) counts from Tk. Eq. (17) counts from actual pickup.
// Direct time 54->55 is 10 s. The onboard rider has spent 5 s in the
// vehicle. A new request can share precisely the remaining 10 s.
void src3Limits(Queue &q) {
  Roads roads;
  RoutingScope scope(roads);
  assert(timeS(54,55)==10);
  auto trial=[&](drt::src3::Limits limits,u32 want) {
    Scenario s;
    s.limits=limits;
    s.round={1000,2,0,20,1,110};
    auto old=s.request(701,54,55,1,995,45,40);
    old.dropoff.t_actual=995;
    s.reqs={old,s.request(9001,54,55,1,1000,30,40)};
    s.ids={9001};
    s.addCar(51,54,{0,0},1,{{701,old.dropoff}});
    auto in=s.prepare({timeS,timeM,timeP},s.bindings());
    auto out=runSrc3(q,in);
    assert(!out.flags && out.best.size()==1 && out.best[0].sz==want);
    if(want) {
      assert(out.events.size()==3 && out.events.back().t==1010);
      assert(in.batch.reqs.at(out.events.front().req).id==9001);
    }
    s.fleet.clear();
    auto empty=s.prepare({timeS,timeM,timeP},s.bindings());
    u32 const before=q.launches;
    assert(runSrc3(q,empty).best.empty() && q.launches==before);
  };
  trial({10,3,2},1);
  trial({9,3,2},0);
  trial({10,7,5},0);
  std::puts("PASS src3 GPU boundary: 10 s horizon and 15 s onboard accepted, 9 s or 14 s rejected");
}

void runCases(Queue &q,bool split,std::map<u32,Oracle> &refs,bool bench) {
  const bool rrCompare=std::getenv("DRT_RR_COMPARE")!=nullptr;
  if(!split) {
    src3Limits(q);
    // Same roads, same car and same RV. Change only the pickup windows.
    // Run the dense case first to catch stale bits on buffer reuse.
    auto tiny=scenario(2,1,2);
    for(u32 j=0;j<2;++j) {
      auto &x=tiny.reqs[1-j];
      x=tiny.request(x.id,43u+2*j,46u+j,1,tiny.round.Tk,100,60);
    }
    Run connected;
    execute(q,tiny,connected,false);
    auto wide=verify(q,connected);
    assert(wide.edges==2 && wide.trials==2 && connected.result.best[0].sz==2);
    for(auto &r:tiny.reqs) r.pickup.W_max=11;
    Run noEdges;
    execute(q,tiny,noEdges,false);
    auto expected=verify(q,noEdges);
    assert(!expected.edges && noEdges.graph.edges==2 && !expected.trials);
    assert(wide.rv==expected.rv && noEdges.result.best[0].sz==1);
    std::puts("PASS only Wmax changed 100 -> 11; same RV, RR 2 -> 0, depth-2 tasks 2 -> 0, best size 2 -> 1");
    Run singleton;
    auto singleInput=scenario(1,3,2);
    execute(q,singleInput,singleton,false);
    assert(!verify(q,singleton).edges);
  }
  for(u32 n:{8u,32u,65u,129u,257u}) {
    if(!bench && n!=65) continue;
    auto input=scenario(n,3,5);
    const int warm=bench?5:0, repeat=bench?21:1;
    if(!split) {
      Run first;
      execute(q,input,first,false);
      refs[n]=verify(q,first);
      assert(refs[n].edges && refs[n].trials && first.result.layers>=2);
      std::printf("PASS n=%u fixed Search matches CPU layer by layer\n",n);
      Run old;
      execute(q,input,old,false,true);
      compareRun(q,old,refs.at(n));
      std::printf("PASS n=%u original and parallel match RR, Fast, RV and Search\n",n);
      if(rrCompare) timeRR(q,first.rr,first.batch.Tk,refs.at(n),warm,repeat);
    }
    std::vector<Sample> records[2];
    for(int j=-warm;j<repeat;++j) {
      // Alternate the order of the two implementations within each pair.
      for(int k=0;k<(rrCompare?2:1);++k) {
        const bool original=rrCompare && (j+warm+k)%2;
        Run r;
        execute(q,input,r,split,original);
        compareRun(q,r,refs.at(n));
        if(j>=0) records[original].push_back(r.sample);
      }
    }
    summary(records[0],n,split,false);
    if(rrCompare) summary(records[1],n,split,true);
    std::fflush(stdout);
  }
}
} // namespace

int main(int argc,char **argv) {
  const bool bench=std::getenv("DRT_PIPELINE_BENCH")!=nullptr;
  std::map<u32,Oracle> refs;
  for(bool split:{false,true}) {
    std::printf("MODE %s (ms), fresh RR from directed travel times in every iteration\n",
                split?"split with host fences and OpenCL event profiling":"uninterrupted");
    int code=testGPU(argc,argv,"tests/reference_program.cl",[&](Queue &q){runCases(q,split,refs,bench);},split);
    if(code) return code;
  }
  std::puts("PASS src3 Request + Vehicle.seq + Cluster + timeS/M/P -> CPU conversion");
  std::puts("PASS parallel RR -> Fast -> Full -> RV and N1 -> Beam Search; no host RR upload");
}
