/* 调度 Fast、前缀和、任务打包、首层 Full 和 RR-V 建图，将设备上的图和首层节点传给 Search。 */
// Standalone OpenCL 1.2 RR-V construction. Build kernels/rrv.cl by itself,
// or include it alongside kernels/search.cl in the same program.
#pragma once
#include "opencl_queue.hpp"
#include "prepare.hpp"
#include "search_pages.hpp"
#include <chrono>

namespace drt_example {
using Clock=std::chrono::steady_clock;
inline double elapsedMs(Clock::time_point start) {
  return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
}

struct Layer {
  cl_mem nodes=nullptr, served=nullptr, stops=nullptr;
  u32 num=0, slots=0; // task slots, including failed insertions
};
struct Trials {
  Layer layer;
  cl_mem jobs=nullptr, links=nullptr, results=nullptr, status=nullptr;
  cl_mem order=nullptr, ranges=nullptr;
};

// Borrowed handles. A new runRRV on the same Queue invalidates the
// preceding view. Beam buffers are separate, so the graph can be reused.
struct RRVGraph {
  Queue const *owner=nullptr;
  u64 generation=0;
  SearchConfig config{};
  u32 nr=0, maxOld=0, roots=0, groups=0, Tk=0, Tmax=0, phiNum=0, phiDen=0;
  u64 ntimes=0;
  DeviceTimes travel;
  u32 fastBatches=0,fullBatches=0;
  u64 pageRead=0,pageUpload=0;
  bool forSearch=false;
  cl_mem cfg=nullptr, vehs=nullptr, reqs=nullptr, states=nullptr;
  cl_mem members=nullptr, times=nullptr, rr=nullptr, fast=nullptr, rv=nullptr;
  Trials first;
  u32 edges=0, flags=0, fastFlags=0, launches=0;
  size_t controlBytes=0;
  double buildMs=0;
  void check(Queue const &q) const {
    if(owner!=&q || generation!=q.generation)
      throw std::logic_error("Expired RR-V graph or different Queue");
  }
};

inline Trials reserveTrials(Queue &q,const RRVGraph &g,const std::string &name,
                            u32 n,u32 depth,size_t cap=SIZE_MAX) {
  const u32 stride=narrow(u64(g.maxOld)+2ull*depth), slots=narrow(u64(n)*stride);
  Trials t;
  t.layer={q.reserve<SearchNode>(name+"-nodes",n,cap),
           q.reserve<u32>(name+"-served",u64(n)*searchWords(g.config.num),cap),
           q.reserve<Stop>(name+"-stops",slots,cap),n,slots};
  t.jobs=q.reserve<FullTask>(name+"-jobs",n,cap);
  t.links=q.reserve<SearchTask>(name+"-links",n,cap);
  t.results=q.reserve<InsertionResult>(name+"-results",n,cap);
  t.status=q.reserve<i32>(name+"-status",n,cap);
  t.order=q.reserve<u32>(name+"-order",n,cap);
  t.ranges=q.reserve<SearchRange>(name+"-ranges",g.config.nvehs,cap);
  return t;
}
// Allocate exactly the gap rows needed by this layer, up to the cache
// limit. The team size, number of tasks per group and kernel never change.
inline LocalMemory fullGapMemory(u32 stride) {
  return {sizeof(InsertionGap)*DRT_FULL_TASKS*fullGapCount(stride)};
}
inline LocalMemory fullClockMemory(u32 stride) {
  return {sizeof(u32)*DRT_FULL_WIDTH*fullGapCount(stride)};
}
// (1) The same number of insertions per group at every depth.
inline u32 insertTrials(Queue &q,const RRVGraph &g,const Trials &a,
                        cl_mem stops,u32 slots,bool first=false,SearchPages *pages=nullptr,u32 begin=0) {
  const auto &x=a.layer;
  if(!x.num) return 0;
  const u32 stride=x.slots/x.num;
  if(stride<2) throw std::invalid_argument("Full stride");
  const auto &t=g.travel;
  const u32 block=t.tasks(stride-2,first), pitch=t.pitch(stride-2,first);
  u32 batches=0;
  for(u32 base=begin;base<x.num;) {
    const u32 sz=std::min(block,x.num-base), groups=fullGroups(sz);
    if(u64(groups)*DRT_FULL_WIDTH>SIZE_MAX)
      throw std::overflow_error("Full work range");
    u32 format=0;
    if(pitch) {
      if(first) {
        t.pages->first(q,g.times,a.jobs,base,sz,pitch);
        format=1;
      } else {
        if(!pages) throw std::logic_error("Missing Search page stream");
        format=pages->upload(q,t,x.nodes,sz,pitch);
      }
    }
    q.launch("buildFullGroup",size_t(groups)*DRT_FULL_WIDTH,DRT_FULL_WIDTH,0,
             g.vehs,g.reqs,g.states,stops,g.times,a.jobs,
             g.config.nvehs,g.nr,slots,g.roots,g.groups,g.ntimes,t.nodes,format,g.Tk,g.Tmax,
             g.phiNum,g.phiDen,x.num,base,sz,stride,x.slots,x.stops,a.results,a.status,
             fullGapMemory(stride),fullClockMemory(stride));
    base+=sz;
    ++batches;
  }
  return batches;
}
inline void groupTrials(Queue &q,const RRVGraph &g,const Trials &a) {
  const auto v=g.config.nvehs;
  q.launch("groupNodes",v,0,0,a.jobs,a.status,a.layer.num,v,a.order,a.ranges);
}
// (2) The same exclusive scan for Fast words, Search words and parents.
// Even one block passes through all three commands on the in-order queue.
inline void scanGraphCounts(Queue &q,cl_mem counts,u32 n,cl_mem offsets,u32 field,cl_mem ctrl) {
  if(!n) throw std::invalid_argument("Empty prefix input");
  const u32 blocks=1+(n-1)/DRT_SCAN_BLOCK;
  auto sums=q.reserve<u32>("scan-block-counts",blocks);
  auto bases=q.reserve<u32>("scan-block-offsets",blocks);
  q.launch("scanBlocks",size_t(blocks)*64,64,0,counts,n,offsets,sums,ctrl);
  q.launch("scanCounts",64,64,0,sums,blocks,bases,field,ctrl);
  q.launch("addBlockOffsets",n,0,0,offsets,bases,n);
}
inline void checkFlags(u32 flags,u32 depth) {
  if(flags&~SEARCH_MISSING)
    throw std::runtime_error("Invalid input or prefix overflow, flags="+std::to_string(flags)+
                             ", depth="+std::to_string(depth));
}

// Diagnostic only. Fences deliberately separate host wall-time stages.
// Leave this pointer null for the normal uninterrupted pipeline.
struct RRVTimings {
  double upload=0, fast=0, pack=0, full=0, index=0;
};

// RR is never regenerated here. For a standalone V->R calculation, both
// RR inputs can be absent. A supplied device RR belongs to the caller.
inline RRVGraph runRRV(Queue &q,const Batch &b,cl_mem deviceRR=nullptr,RRVTimings *timing=nullptr,
                       DeviceTimes prepared={}) {
  auto start=Clock::now();
  if(timing) *timing={};
  auto last=start;
  auto split=[&](double &ms) {
    q.finish();
    auto now=Clock::now();
    ms=std::chrono::duration<double,std::milli>(now-last).count();
    last=now;
  };
  RRVGraph g;
  g.owner=&q;
  g.generation=++q.generation;
  g.config=b.cfg;
  const u32 v=b.cfg.nvehs, cols=b.cfg.num, words=searchWords(cols);
  const u32 width=narrow(u64(v)*words), nr=narrow(b.reqs.size());
  if(!cols || !v) {g.buildMs=elapsedMs(start); return g;}
  if(u64(width)*32>SIZE_MAX) throw std::overflow_error("OpenCL range");
  const auto &t=b.travel;
  if(b.vehs.size()!=v || b.states.size()!=nr || t.vehicles!=v || t.requests.size()!=nr ||
     !t.groups || t.groups>cols || 2ull*t.groups+t.roots>DRT_NO_KEY ||
     b.members.size()!=cols || b.directions.size()!=u64(v)*cols)
    throw std::invalid_argument("Invalid cluster dimensions");
  if(deviceRR) {
    size_t bytes=0;
    checkCL(clGetMemObjectInfo(deviceRR,CL_MEM_SIZE,sizeof(bytes),&bytes,nullptr),"device RR");
    if(bytes/sizeof(u32)<u64(cols)*words) throw std::invalid_argument("Short RR bitmap");
  } else if(!b.rr.empty() && b.rr.size()!=u64(cols)*words)
    throw std::invalid_argument("RR bitmap dimensions");

  u64 rootCount=0;
  for(const auto &car:b.vehs) {
    if(u64(car.route.first)+car.route.sz>b.stops.size()) throw std::invalid_argument("Vehicle route");
    rootCount+=car.route.sz;
    g.maxOld=std::max(g.maxOld,u32(car.route.sz));
  }
  if(t.roots!=rootCount) throw std::invalid_argument("Stale travel snapshot");
  g.nr=nr; g.roots=t.roots; g.groups=t.groups; g.ntimes=t.times.size();
  if(prepared.table) {
    size_t bytes=0;
    checkCL(clGetMemObjectInfo(prepared.table,CL_MEM_SIZE,sizeof(bytes),&bytes,nullptr),"shared times");
    if(!deviceRR || !t.times.empty() || prepared.count>bytes/sizeof(u32) ||
       (!prepared.pages && (prepared.count<t.layout().pair || !prepared.nodes ||
        prepared.count!=t.layout().pair+2ull*t.groups+u64(prepared.nodes)*(prepared.nodes-1))))
      throw std::invalid_argument("Invalid shared device travel times");
    g.ntimes=prepared.count;
    g.travel=prepared;
  } else if(t.times.empty() && t.forSearch)
    throw std::invalid_argument("Missing shared device travel times");
  g.forSearch=t.forSearch;
  g.Tk=b.Tk; g.Tmax=b.Tmax; g.phiNum=b.phiNum; g.phiDen=b.phiDen;
  const u32 nstops=narrow(b.stops.size()), before=q.launches;
  const std::vector<SearchConfig> config{b.cfg};
  const std::vector<u32> zero(3);
  try {
    g.cfg=q.upload("rrv-config",config);
    g.vehs=q.upload("rrv-vehicles",b.vehs);
    g.reqs=q.upload("rrv-requests",t.requests);
    g.states=q.upload("rrv-states",b.states);
    g.times=prepared.table?prepared.table:q.upload("rrv-times",t.times);
    g.members=q.upload("rrv-members",b.members);
    g.rr=deviceRR;
    if(!deviceRR && !b.rr.empty()) g.rr=q.upload("rrv-rr",b.rr);
    auto roots=q.upload("rrv-original",b.stops), dir=q.upload("rrv-directions",b.directions);
    auto ctrl=q.upload("rrv-ctrl",zero);
    auto counts=q.reserve<u32>("rrv-counts",width), offsets=q.reserve<u32>("rrv-offsets",width);
    g.fast=q.reserve<u32>("rrv-fast",width);
    g.rv=q.reserve<u32>("rrv-bitmap",width);
    if(timing) split(timing->upload);

    // Stable rectangular windows. Each word is complete before the
    // single global prefix scan, including non-aligned last segments.
    const auto &view=g.travel;
    const u32 capacity=view.tasks(g.maxOld,true,true), pitch=view.pitch(g.maxOld,true,true);
    const u32 span=capacity>=cols?cols:capacity>=32?capacity/32*32:capacity;
    const auto up=q.uploadedBytes;
    for(u32 base=0;base<cols;) {
      const u32 sz=std::min(span,cols-base), rows=capacity/sz;
      const u32 touched=searchWords((base%32)+sz);
      for(u32 no=0;no<v;) {
        const u32 take=std::min(v-no,rows);
        if(pitch) view.pages->fast(q,g.times,b,no,take,base,sz,pitch);
        q.launch("screenRRV",size_t(touched)*32,32,take,g.vehs,g.reqs,g.states,roots,g.times,g.members,
                 dir,v,nr,nstops,t.roots,t.groups,g.ntimes,b.Tk,cols,no,base,sz,pitch,g.fast,counts,g.rv,ctrl);
        ++g.fastBatches;
        no+=take;
      }
      base+=sz;
    }
    g.pageUpload=q.uploadedBytes-up;
    if(timing) split(timing->fast);
    scanGraphCounts(q,counts,width,offsets,0u,ctrl);
    u32 info[3]={};
    q.read(ctrl,info,sizeof(info));
    g.controlBytes=sizeof(info);
    g.fastFlags=info[2];
    checkFlags(info[2],1);
    const u32 n=info[0];
    if(n) {
      auto &a=g.first;
      a=reserveTrials(q,g,"rrv-first",n,1);
      q.launch("packRRV",size_t(width)*32,32,0,g.cfg,g.vehs,g.members,g.fast,offsets,a.jobs,a.links);
      if(timing) split(timing->pack);
      const auto beforeRead=q.readBytes,beforeUpload=q.uploadedBytes;
      g.fullBatches=insertTrials(q,g,a,roots,nstops,true);
      g.pageRead+=q.readBytes-beforeRead;
      g.pageUpload+=q.uploadedBytes-beforeUpload;
      if(timing) split(timing->full);
      q.launch("buildRRV",size_t(width)*32,32,0,g.cfg,g.members,g.fast,offsets,
               a.jobs,a.links,a.results,a.status,a.layer.slots,n,a.layer.nodes,a.layer.served,g.rv,ctrl);
      q.launch("indexRRV",size_t(v)*64,64,0,g.fast,g.rv,offsets,words,a.order,a.ranges);
      // Read the edge count and status after all batches are indexed.
      q.read(ctrl,info+1,2*sizeof(u32),sizeof(u32));
      g.controlBytes+=2*sizeof(u32);
      checkFlags(info[2],1);
      if(timing) timing->index=elapsedMs(last);
    } else if(timing) {
      timing->pack=elapsedMs(last);
    }
    g.edges=info[1]; g.flags=info[2]; g.launches=q.launches-before;
    g.buildMs=elapsedMs(start);
    return g;
  } catch(...) {q.drain(); throw;}
}

// Explicit inspection only. Neither runRRV nor runBeamSearch reads the map.
inline std::vector<u32> readRV(Queue &q,const RRVGraph &g) {
  g.check(q);
  std::vector<u32> rv(size_t(g.config.nvehs)*searchWords(g.config.num));
  q.read(g.rv,rv.data(),rv.size()*sizeof(u32));
  return rv;
}

// Optional host export for other consumers. Transfer no event slots
// belonging to rejected tasks. Do not call this on the hot search path.
struct RVEdge {
  u32 row, col, req; // local vehicle row, cluster column, request pool index
  Position pos;
  i64 detour;
  std::vector<Stop> route;
};

inline std::vector<RVEdge> readRVEdges(Queue &q,const RRVGraph &g) {
  g.check(q);
  std::vector<RVEdge> edges;
  if(!g.edges) return edges;
  const auto &a=g.first;
  const auto n=a.layer.num;
  std::vector<SearchRange> ranges(g.config.nvehs);
  std::vector<u32> order(n);
  std::vector<SearchTask> links(n);
  std::vector<InsertionResult> results(n);
  q.read(a.ranges,ranges.data(),ranges.size()*sizeof(SearchRange));
  q.read(a.order,order.data(),order.size()*sizeof(u32));
  q.read(a.links,links.data(),links.size()*sizeof(SearchTask));
  q.read(a.results,results.data(),results.size()*sizeof(InsertionResult));
  edges.reserve(g.edges);
  for(u32 v=0;v<ranges.size();++v) {
    const auto range=ranges[v];
    if(u64(range.first)+range.sz>n) throw std::runtime_error("Invalid RR-V range");
    for(u32 j=0;j<range.sz;++j) {
      const u32 i=order[range.first+j];
      if(i>=n) throw std::runtime_error("Invalid RR-V index");
      const auto &r=results[i];
      if(!r.valid || u64(r.route.first)+r.route.sz>a.layer.slots)
        throw std::runtime_error("Invalid RR-V route");
      RVEdge edge={v,links[i].col,r.req,r.pos,r.detour,{}};
      edge.route.resize(r.route.sz);
      q.read(a.layer.stops,edge.route.data(),edge.route.size()*sizeof(Stop),
             size_t(r.route.first)*sizeof(Stop));
      edges.push_back(std::move(edge));
    }
  }
  if(edges.size()!=g.edges) throw std::runtime_error("RR-V edge count mismatch");
  return edges;
}
} // namespace drt_example
