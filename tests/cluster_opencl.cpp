/* 从原始订单开始做整轮联合测试，逐个聚类核对 RR、Fast、Full、RR-V 和 Search，并输出阶段统计。 */
// End-to-end benchmark from a raw src3 pool. No preselected membership
// or host RR bitmap. Only an untimed audit reads intermediate buffers.
#include "tests/grid_roads.hpp"
#include <iostream>
#include "search_audit.hpp"
#include "host/cluster_run.hpp"

#include "check_time_table.hpp"
namespace {
using namespace src3_fixture;
constexpr f32 radius=3;

// The GPU reuses scratch between clusters. Check a cluster while its
// device graph is still live, before the next one overwrites it.
struct Check {
  Queue &q;
  Roads road;
  u64 edges=0, full=0, audited=0, pagedJobs=0, ties=0, improved=0;
  u64 oldIn=0,oldOut=0,oldBest=0,newOut=0,archive=0,priorKeys=0,mergedKeys=0,stable=0,movedRank=0;
  void operator()(u32 j,drt::src3::Prepared const &in,RRVGraph const &g,Output const &out) {
    assert(j==audited++ && !g.flags && !out.flags);
    // Outside timing: independently reconstruct every device time, including
    // those never visited by a successful insertion or RR edge.
    auto b=in.batch;
    assert(in.rr.times.empty() && b.travel.times.empty());
    drt::TimeCache cache([&](u32 a,u32 d){return road(a,d);});
    b.travel=drt::prepareTimes(cache,b.vehs,b.reqs,b.stops,b.members);
    if(!g.travel.pages) checkTimes(q,g.travel,b.travel);
    for(size_t i=0;i<b.reqs.size();++i) if(b.states[i].direct!=DRT_TIME_MISSING)
      assert(b.states[i].direct==road(b.reqs[i].pickup.node,b.reqs[i].dropoff.node));
    u32 const n=b.cfg.num,w=searchWords(n);
    auto rr=get<u32>(q,g.rr,size_t(n)*w);
    for(u32 i=0;i<n;++i) for(u32 k=0;k<w*32;++k) {
      bool want=k<n && i!=k && edge(road,b.reqs[b.members[i]],b.reqs[b.members[k]],b.Tk);
      assert(bool(searchBit(rr.data(),n,i,k))==want);
      edges+=want;
    }
    Audit cpu(b,q,rr);
    cpu.quiet=true;
    std::vector<u32> fast(size_t(b.cfg.nvehs)*w);
    for(auto job:cpu.jobs())
      fast[job.task.veh*w+job.link.col/32]|=1u<<(job.link.col%32);
    assert(fast==get<u32>(q,g.fast,fast.size()));
    auto debug=runBeamSearch(q,g,[&](Inspect const &s){cpu.layer(s);});
    cpu.verify(debug);
    cpu.verify(out);
    assert(readRV(q,g)==cpu.potential);
    full+=cpu.total;
    ties+=cpu.crossTies;
    improved+=cpu.crossBetter;
    oldIn+=cpu.oldIn; oldOut+=cpu.oldOut; oldBest+=cpu.oldBest;
    newOut+=cpu.newOut; archive+=cpu.archive;
    priorKeys+=cpu.priorKeys; mergedKeys+=cpu.mergedKeys;
    stable+=cpu.stable; movedRank+=cpu.movedRank;
    assert(out.candidateBytes<=g.travel.searchBytes && debug.candidateBytes<=g.travel.searchBytes);
    if(g.travel.pages) pagedJobs+=cpu.total-g.first.layer.num;
  }
};

template<class T> bool same(const std::vector<T> &a,const std::vector<T> &b) {
  return a.size()==b.size() && (a.empty() || !std::memcmp(a.data(),b.data(),a.size()*sizeof(T)));
}
void compare(RoundResult const &out,RoundResult const &ref) {
  assert(out.clusters.size()==ref.clusters.size() && out.cpu.pending==ref.cpu.pending);
  for(size_t j=0;j<ref.clusters.size();++j) {
    auto const &x=out.clusters[j],&y=ref.clusters[j];
    assert(x.ids==y.ids && x.fleetRows==y.fleetRows && x.fast==y.fast && x.edges==y.edges);
    assert(x.rrCalls==y.rrCalls && x.rvCalls==y.rvCalls);
    auto const &a=x.proposals,&b=y.proposals;
    assert(!a.flags && a.layers==b.layers && a.launches==b.launches);
    assert(same(a.best,b.best) && a.sets==b.sets && same(a.events,b.events));
  }
}

// Validate the fixed command sequence, and separately accumulate only
// the event durations. No staging/queue waits are counted in gpu_*.
struct Device {
  double rr=0,fast=0,full=0,other=0,search=0,deeper=0;
  void check(Queue &q,RoundResult const &out) {
    std::vector<std::string> names;
    std::vector<double *> bins;
    auto add=[&](const char *name,double &bin){names.emplace_back(name);bins.push_back(&bin);};
    auto scan=[&](double &bin) {
      add("scanBlocks",bin);add("scanCounts",bin);add("addBlockOffsets",bin);
    };
    for(auto const &r:out.clusters) {
      if(r.fleetRows.empty()) continue;
      for(u32 i=0;i<r.rrCalls;++i) add("buildRRWindow",rr);
      for(u32 i=0;i<r.fastBatches;++i) add("screenRRV",fast);
      scan(other);
      if(r.fast) {
        add("packRRV",other);for(u32 i=0;i<r.fullBatches;++i) add("buildFullGroup",full);
        add("buildRRV",other);add("indexRRV",other);
      }
      if(!r.proposals.layers) continue;
      add("resetSearch",search);
      for(u32 depth=1;depth<=r.proposals.layers;++depth) {
        if(depth==1) {
          add("rankSearch",search);add("finishSearch",search);
        } else {
          auto const &t=r.proposals.trace.at(depth-2);
          for(u32 k=0;k<t.windows;++k) {
            add("packSearch",search);
            for(u32 i=0;i<t.calls(k);++i) add("buildFullGroup",deeper);
            add("makeSearchNodes",search);add("uniqueSearch",search);
            add("rankSearch",search);add("finishSearch",search);
          }
        }
        scan(search);
        add("gatherSearch",search);add("markSearch",search);
        scan(search);
      }
    }
    size_t i=0;
    q.visitEvents([&](std::string const &name,cl_ulong a,cl_ulong b) {
      if(name!=names.at(i)) throw std::runtime_error("Unexpected kernel "+name);
      *bins[i++]+=double(b-a)/1e6;
    });
    assert(i==names.size());
    search+=deeper;
  }
};

RoundResult execute(Queue &q,Scenario const &s,StageTimes *times,ClusterAudit const &audit={}) {
  assert(s.ids.empty());
  auto start=Clock::now();
  Roads roads;
  RoutingScope scope(roads);
  drt::Engine engine{timeS,timeM,timeP};
  std::vector<drt::src3::VehicleView> views;
  for(auto const &c:s.fleet) views.push_back(c.view());
  drt::src3::StreamLimits limits;
  if(auto env=std::getenv("DRT_WINDOW_BYTES")) limits.windowBytes=std::stoull(env);
  if(auto env=std::getenv("DRT_TABLE_BYTES")) limits.tableBytes=std::stoull(env);
  if(auto env=std::getenv("DRT_WORK_BYTES")) limits.workBytes=std::stoull(env);
  if(auto env=std::getenv("DRT_SEARCH_BYTES")) limits.searchBytes=std::stoull(env);
  auto out=runClustered(q,engine,s.reqs.data(),narrow(s.reqs.size()),views,s.round,
                        s.bindings(),radius,times,audit,limits);
  out.totalMs=elapsedMs(start);
  return out;
}

void run(Queue &q,bool split,bool bench,std::map<u32,RoundResult> &refs) {
  if(!split) {
    auto const before=q.launches;
    assert(execute(q,rawScenario(0,3,5),nullptr).clusters.empty());
    auto empty=execute(q,rawScenario(2,0,5),nullptr);
    assert(empty.cpu.pending==2 && empty.clusters.size() && before==q.launches);
    auto one=execute(q,rawScenario(1,3,5),nullptr);
    assert(one.cpu.singletons==1 && one.clusters[0].rrCalls==1);
  }
  for(u32 n:{8u,32u,65u,129u,257u}) {
    if(!bench && !std::getenv("DRT_CLUSTER_CHECK") && n!=8 && n!=65) continue;
    auto input=rawScenario(n,3,5);
    if(!split) {
      Check check{q,{}};
      auto result=execute(q,input,nullptr,std::ref(check));
      auto const &s=result.cpu;
      assert(s.pending==n && s.clusters==check.audited);
      u64 fast=0,rv=0,rrCalls=0,rvCalls=0,searchCalls=0;
      for(auto const &r:result.clusters) {
        assert(r.rrCalls && r.fleetRows.size()==3 && !r.proposals.flags);
        fast+=r.fast; rv+=r.edges;
        rrCalls+=r.rrCalls; rvCalls+=r.rvCalls; searchCalls+=r.proposals.launches;
      }
      std::printf("CHECK n=%u clusters=%u singleton=%u largest=%u members=%llu pairs=%llu RR=%llu Fast=%llu RV=%llu Full_tasks=%llu calls=%llu/%llu/%llu\n",
        n,s.clusters,s.singletons,s.largest,(unsigned long long)s.memberships,(unsigned long long)s.pairs,
        (unsigned long long)check.edges,(unsigned long long)fast,(unsigned long long)rv,
        (unsigned long long)check.full,(unsigned long long)rrCalls,(unsigned long long)rvCalls,(unsigned long long)searchCalls);
      u64 fastCalls=0,firstCalls=0,laterCalls=0;
      for(auto const &r:result.clusters) {
        fastCalls+=r.fastBatches;
        firstCalls+=r.fullBatches;
        for(auto count:r.proposals.fullBatches) laterCalls+=count;
      }
      std::cout << "PAGES n=" << n << " spills=" << result.pagedClusters
                << " paged_jobs=" << check.pagedJobs << " write=" << result.pageUpload << " read=" << result.pageRead
                << " fast=" << fastCalls << " full=" << firstCalls << " deeper=" << laterCalls << std::endl;
      std::cout << "DEDUP n=" << n << " cross_ties=" << check.ties
                << " cross_improved=" << check.improved << std::endl;
      std::cout << "COPY_MODEL n=" << n << " old_in=" << check.oldIn << " old_out=" << check.oldOut
                << " old_best=" << check.oldBest << " new_out=" << check.newOut
                << " archive=" << check.archive << " stable=" << check.stable
                << " changed_rank=" << check.movedRank << " old_keys=" << check.priorKeys
                << " merged_keys=" << check.mergedKeys << std::endl;
      auto const &m=result.stream;
      assert(m.windows==rrCalls && m.rrBytes==s.pairs*20);
      std::cout << "MEM n=" << n << " host=" << m.hostBytes << " scratch=" << m.scratchBytes
                << " table=" << m.tableBytes << " pool=" << m.poolBytes << " router=" << sizeof(drt::src3::RouteWindow)
                << " rr_bytes=" << m.rrBytes << " prefix_bytes=" << m.prefixBytes
                << " upload=" << m.uploaded << " calls=" << m.calls << " legs=" << m.legs
                << " hits=" << m.hits << " windows=" << m.windows << " merged=" << m.merged
                << " slices=" << m.slices << " max_rows=" << m.maxRows << std::endl;
      refs.emplace(n,std::move(result));
    }
    int const warm=bench?3:0,repeats=bench?11:1;
    for(int i=-warm;i<repeats;++i) {
      StageTimes t;
      Device gpu;
      if(split) q.beginEvents();
      auto out=execute(q,input,split?&t:nullptr);
      if(split) gpu.check(q,out);
      compare(out,refs.at(n));
      if(i<0) continue;
      std::printf("RAW mode=%s n=%u sample=%d cluster=%.7f prep=%.7f total=%.7f",
                  split?"split":"normal",n,i+1,out.cpu.clusterMs,out.cpu.preparationMs,out.totalMs);
      std::printf(" route_stage=%.7f",out.stream.routeMs);
      if(split) std::printf(" rr=%.7f upload=%.7f fast=%.7f full=%.7f rv_other=%.7f search=%.7f expand=%.7f deeper_full=%.7f unique=%.7f top=%.7f read=%.7f gpu_rr=%.7f gpu_fast=%.7f gpu_full=%.7f gpu_rv_other=%.7f gpu_search=%.7f gpu_deeper_full=%.7f",
             t.rr,t.upload,t.fast,t.full,t.rvOther,t.search,t.expand,t.deeperFull,t.unique,t.top,t.read,
             gpu.rr,gpu.fast,gpu.full,gpu.other,gpu.search,gpu.deeper);
      std::puts("");std::fflush(stdout);
    }
  }
}
}

int main(int argc,char **argv) {
  bool const bench=std::getenv("DRT_CLUSTER_BENCH")!=nullptr;
  std::map<u32,RoundResult> refs;
  std::printf("Raw src3 orders, grid=10x10 radius=%.1f cars=3 B=5 warm=%d samples=%d times=ms\n",
              radius,bench?3:0,bench?11:1);
  for(bool split:{false,true}) {
    int rc=testGPU(argc,argv,"program.cl",[&](Queue &q){run(q,split,bench,refs);},split);
    if(rc) return rc;
  }
  std::puts("PASS original Engine::cluster -> RR -> Fast -> Full -> RR-V -> Search, all clusters audited");
}
