/* 在多种订单规模下重复执行整轮调度，记录有效缓冲区快照、内存与传输统计。 */
// Compile this same harness against both trees. Capture live buffers only
// in the separate snapshot process. Measure RSS without audits or profiling.
#include <tests/grid_roads.hpp>
#include <tests/gpu.hpp>
#include <host/cluster_run.hpp>
#include <iostream>
#include <fstream>
#include <cassert>
#if __has_include(<host/search_window.hpp>)
#define DRT_HAS_WINDOWS 1
#endif

namespace {
using namespace src3_fixture;
std::ofstream snapshot;
template<class T> void save(std::vector<T> const &v) {
  u64 n=v.size();
  snapshot.write((char const *)&n,sizeof(n));
  if(n) snapshot.write((char const *)v.data(),sizeof(T)*n);
}
struct Capture {
  Queue &q;
  u64 host=0,rr=0,table=0,tableSum=0,inspection=0;
  void buffer(cl_mem b,size_t count) {
    std::vector<u32> values(count);
    q.read(b,values.data(),count*sizeof(u32));
    inspection+=count*sizeof(u32);
    save(values);
  }
  void operator()(u32,drt::src3::Prepared const &data,RRVGraph const &g,Output const &) {
    auto const &b=data.batch;
    u32 const words=searchWords(b.cfg.num);
    buffer(g.rr,size_t(words)*b.cfg.num);
    buffer(g.fast,size_t(words)*b.cfg.nvehs);
    buffer(g.rv,size_t(words)*b.cfg.nvehs);
    // Physical time layout differs. Independent logical checks live in cluster_opencl.cpp.
    save(b.states);
    host=std::max<u64>(host,4*(data.rr.times.size()+b.travel.times.size()));
    rr=std::max<u64>(rr,4*data.rr.times.size());
    table=std::max<u64>(table,4*g.ntimes);
    tableSum+=4*g.ntimes;
  }
};

void run(Queue &q) {
  bool const record=snapshot.is_open();
  bool const pageTest=std::getenv("DRT_COMPARE_PAGES")!=nullptr;
  drt::src3::StreamLimits limits;
  if(pageTest) {
    if(auto env=std::getenv("DRT_TABLE_BYTES")) limits.tableBytes=std::stoull(env);
    if(auto env=std::getenv("DRT_WORK_BYTES")) limits.workBytes=std::stoull(env);
  }
  bool const topTest=std::getenv("DRT_COMPARE_TOPB")!=nullptr;
  bool const profile=std::getenv("DRT_PROFILE_TOPB")!=nullptr;
  bool const windowTest=std::getenv("DRT_COMPARE_WINDOWS")!=nullptr;
#ifdef DRT_HAS_WINDOWS
  if(auto env=std::getenv("DRT_SEARCH_BYTES")) limits.searchBytes=std::stoull(env);
#endif
  bool const paired=std::getenv("DRT_PAIR_ROUNDS")!=nullptr;
  if(paired) std::cout<<"READY"<<std::endl;
  for(u32 n:{8u,32u,65u,129u,257u}) {
    if(!record && n!=257) continue;
    auto s=rawScenario(n,3,5);
    for(int i=record?0:-1;paired || i<(record||pageTest?1:3);++i) {
      StageTimes stages;
      int split=0;
      if(paired && !(std::cin>>split)) return;
      if(profile) q.beginEvents();
      auto const start=Clock::now();
      auto const prev=q.uploadedBytes, initialRead=q.readBytes;
      Roads road;
      RoutingScope scope(road);
      drt::Engine engine{timeS,timeM,timeP};
      std::vector<drt::src3::VehicleView> views;
      for(auto const &car:s.fleet) views.push_back(car.view());
      Capture audit{q};
      ClusterAudit hook;
      if(record) hook=std::ref(audit);
      auto result=runClustered(q,engine,s.reqs.data(),narrow(s.reqs.size()),views,
                               s.round,s.bindings(),3,split?&stages:nullptr,hook,limits);
      double const ms=elapsedMs(start);
      if(paired) {
        double rank=0,finish=0,gather=0,make=0,unique=0;
        if(profile) q.visitEvents([&](std::string const &name,cl_ulong begin,cl_ulong end) {
          double const ms=double(end-begin)/1e6;
          if(name=="rankSearch") rank+=ms;
          if(name=="finishSearch") finish+=ms;
          if(name=="gatherSearch") gather+=ms;
          if(name=="makeSearchNodes") make+=ms;
          if(name=="uniqueSearch") unique+=ms;
        });
        std::printf("PAIR total=%.7f cluster=%.7f prep=%.7f rr=%.7f upload=%.7f fast=%.7f full=%.7f rv_other=%.7f search=%.7f deeper=%.7f expand=%.7f unique=%.7f top=%.7f readback=%.7f",
          ms,result.cpu.clusterMs,result.cpu.preparationMs,stages.rr,stages.upload,stages.fast,
          stages.full,stages.rvOther,stages.search,stages.deeperFull,stages.expand,stages.unique,stages.top,stages.read);
        if(topTest) std::printf(" gpu_rank=%.7f gpu_finish=%.7f gpu_gather=%.7f gpu_select=%.7f gpu_nodes=%.7f gpu_unique=%.7f gpu_combined=%.7f",
            rank,finish,gather,rank+finish+gather,make,unique,rank+finish+gather+make+unique);
        std::puts("");
        std::fflush(stdout);
      } else if(record) {
        u32 rrCalls=0;
        u64 launches=0,windows=0,layers=0,workspace=0,frontier=0,largest=0;
        u64 poolPeak=result.stream.poolBytes;
        u64 deepRead=0,deepWrite=0,deepCalls=0;
        for(auto const &r:result.clusters) {
          rrCalls+=r.rrCalls;
          save(r.ids);save(r.fleetRows);
          auto const &o=r.proposals;
          save(std::vector<u32>{r.fast,r.edges,o.flags,o.layers});
          if(pageTest) {
            deepRead+=o.pageRead;
            deepWrite+=o.pageUpload;
            for(auto count:o.fullBatches) deepCalls+=count;
            if(!windowTest) {
              save(std::vector<u32>{r.rrCalls,r.rvCalls,o.launches});
              save(o.fullBatches);
            } else {
              save(std::vector<u32>{r.rrCalls,r.rvCalls});
              launches+=o.launches;
              layers+=o.fullBatches.size();
#ifdef DRT_HAS_WINDOWS
              if(topTest) {
                save(std::vector<u32>{o.launches});
                save(o.fullBatches);
                for(auto const &t:o.trace)
                  save(std::vector<u32>{t.tasks,t.step,t.windows,t.full,t.tail});
              }
              poolPeak=q.peakPoolBytes();
              workspace=std::max(workspace,o.candidateBytes);
              frontier=std::max(frontier,o.frontierBytes);
              assert(workspace<=limits.searchBytes);
              for(auto const &t:o.trace) {
                windows+=t.windows;
                largest=std::max<u64>(largest,t.tasks);
              }
#else
              windows=layers;
#endif
            }
          }
          save(o.best);save(o.sets);save(o.events);
        }
        if(windowTest) {
          // Compare the same set of live pool allocations at round end.
          // Include root ranking (previously shared with all layers),
          // both frontiers and the dense parent list on both sides.
          u64 selection=q.bufferBytes("parents");
#ifdef DRT_HAS_WINDOWS
          selection+=q.poolBytes("window-")+q.poolBytes("frontier-")+q.poolBytes("root-");
#else
          for(std::string tag:{"odd-","even-"}) {
            largest=std::max<u64>(largest,q.bufferBytes(tag+"jobs")/sizeof(FullTask));
            for(auto part:{"jobs","links","nodes","results","stops","served","status",
                           "ranges","order","origins"})
              workspace+=q.bufferBytes(tag+part);
          }
          for(auto name:{"beam-heads","winner","ranks","next","beam-merge"})
            workspace+=q.bufferBytes(name);
          selection+=workspace;
#endif
          u64 routes=0;
          for(auto name:{"even-stops","odd-stops","window-stops","frontier-even-stops","frontier-odd-stops"})
            routes+=q.bufferBytes(name);
          std::cout<<"WINDOW layers="<<layers<<" windows="<<windows<<" max_tasks="<<largest
            <<" launches="<<launches<<" workspace="<<workspace<<" frontier="<<frontier
            <<" selection_pool="<<selection<<" route_pool="<<routes<<" peak_pool="<<poolPeak<<std::endl;
        }
        if(pageTest) std::cout<<"PAGES n="<<n<<" spills="<<result.pagedClusters
            <<" search_read="<<deepRead<<" search_write="<<deepWrite<<" search_full="<<deepCalls
            <<" root_read="<<(result.pageRead-deepRead)<<" root_write="<<(result.pageUpload-deepWrite)
            <<" pool="<<result.stream.poolBytes<<" table="<<result.stream.tableBytes<<std::endl;
        std::cout<<"CHECK n="<<n<<" uploaded="<<q.uploadedBytes-prev<<" host_packed="<<audit.host
                 <<" rr_host="<<audit.rr<<" table="<<audit.table<<" table_sum="<<audit.tableSum
                 <<" read="<<(q.readBytes-initialRead-audit.inspection)<<" rr_calls="<<rrCalls<<std::endl;
      } else if(i>=0)
        std::printf("RUN n=%u sample=%d total=%.7f upload=%llu\n",n,i+1,ms,
                    (unsigned long long)(q.uploadedBytes-prev));
    }
  }
}
}
int main(int argc,char **argv) {
  if(argc>2) {
    snapshot.exceptions(std::ios::failbit | std::ios::badbit);
    snapshot.open(argv[2],std::ios::binary);
  }
  auto rc=testGPU(argc,argv,"program.cl",run,std::getenv("DRT_PROFILE_TOPB")!=nullptr);
  if(snapshot.is_open()) snapshot.close();
  return rc;
}
