/* 逐层调度候选扩展、Full、去重和 Top-B 合并，回读每辆车的候选路线与统计。 */
// Beam Search consumes a previously built, immutable RR-V graph.
#pragma once
#include "search_window.hpp"
#include "kernels/search.h"
#include <functional>

namespace drt_example {
struct Output {
  std::vector<SearchNode> best;
  std::vector<u32> sets;
  std::vector<Stop> events; // packed host copy with adjusted route.first
  u32 flags=0, layers=0, launches=0;
  size_t controlBytes=0, resultBytes=0;
  double beamMs=0;
  std::vector<u32> fullBatches; // one count per depth starting at two
  std::vector<SearchTrace> trace;
  u64 candidateBytes=0,frontierBytes=0;
  u64 pageRead=0,pageUpload=0;
};

// Test inspection only. Paged Search reads only compact insertion edits
// and candidate IDs. All intermediate Stop arrays remain on the GPU.
struct Inspect {
  u32 depth, n, parents, flags;
  u32 base, carry, total;
  Layer layer;
  Frontier output;
  cl_mem jobs, links, results, status, winner, ranks, kept, active, potential, order;
};
using Observer=std::function<void(const Inspect&)>;

// Explicit fences for diagnostic runs only. Keep normal enqueue order intact.
struct SearchTimings {
  double setup=0, expand=0, full=0, dedup=0, top=0, read=0;
};
inline Output runBeamSearch(Queue &q,const RRVGraph &g,const Observer &inspect={},
                            SearchTimings *timing=nullptr) {
  g.check(q);
  const auto start=Clock::now();
  if(timing) *timing={};
  auto last=start;
  auto split=[&](double &stage,bool fence=true) {
    if(fence) q.finish();
    auto now=Clock::now();
    stage+=std::chrono::duration<double,std::milli>(now-last).count();
    last=now;
  };
  const u32 v=g.config.nvehs, cols=g.config.num, beam=g.config.beam;
  const u32 words=searchWords(cols), mapSize=narrow(u64(v)*words);
  Output out;
  if(q.poolBytes("window-")>g.travel.searchBytes) q.dropGroup("window-");
  out.best.resize(v);
  out.sets.resize(mapSize);
  out.flags=g.flags;
  if(!v || !cols || !g.first.layer.num) {out.beamMs=elapsedMs(start); return out;}
  if(!beam || !g.rr || !g.forSearch)
    throw std::invalid_argument("Beam Search needs RR, full search times and positive B");

  const u32 bestStride=narrow(u64(g.maxOld)+2ull*cols), bestSlots=narrow(u64(v)*bestStride);
  const u32 before=q.launches;
  const auto cfg=g.cfg;
  auto best=q.reserve<SearchNode>("best",v), saved=q.reserve<u32>("saved",mapSize);
  auto events=q.reserve<Stop>("events",bestSlots), ctrl=q.reserve<u32>("ctrl",3);
  const u32 rootSlots=g.first.layer.num;
  auto kept=q.reserve<SearchRange>("kept",v);
  auto counts=q.reserve<u32>("beam-counts",v), offsets=q.reserve<u32>("beam-offsets",v);
  auto root=reserveSelection(q,"root",rootSlots);
  // (0) Keep the directed RR intact. Compute the symmetric compatibility
  // bitmap once, then share it across all vehicles and depths.
  const u64 lanes=std::max<u64>(std::max(mapSize,rootSlots),u64(words)*words*32);
  if(lanes>SIZE_MAX-31 || u64(v)*64>SIZE_MAX)
    throw std::overflow_error("Search work range");
  auto compat=q.reserve<u32>("beam-rr",u64(cols)*words);
  q.launch("resetSearch",size_t((lanes+31)/32)*32,32,0,cfg,ctrl,best,saved,g.flags,
           g.rr,compat,g.first.status,rootSlots,root.winner,root.ranks);
  if(timing) split(timing->setup);
  Layer prev=g.first.layer;
  cl_mem parents=nullptr;
  auto retain=[&](const Trials &a,u32 depth,u32 previous,u32 flags,Selection sel,
                  cl_mem rows,Frontier dest,u32 base,u32 carry,u32 total) {
    const auto &now=a.layer;
    const u32 n=now.num, finalBatch=(base+(n-carry)==total);
    // (1) Sort and merge on the device. All preceding winners have
    // lower physical slots than this window's jobs. Only the last
    // window publishes parents and updates the best across depths.
    const u64 groups=u64(v)+(n-carry)/DRT_SEARCH_TILE;
    if(groups>SIZE_MAX/64) throw std::overflow_error("Search sort range");
    q.launch("rankSearch",size_t(groups)*64,64,0,cfg,now.nodes,a.order,a.ranges,
             sel.winner,depth,sel.next,carry);
    // N1 keeps the original RR-V slots. For later layers the chain
    // buffer becomes the ordered index of stable frontier slots.
    auto order=depth==1?sel.next:a.order;
    q.launch("finishSearch",size_t(v)*64,64,0,cfg,now.nodes,now.served,a.ranges,depth,
             sel.ranks,sel.next,sel.scratch,kept,counts,now.stops,depth==1?0u:now.slots/n,
             dest.pitch,carry,a.links,rows,a.results,dest.layer.nodes,dest.layer.served,
             dest.layer.stops,dest.links,dest.origins,dest.results,order,sel.winner);
    if(finalBatch) {
      parents=q.reserve<u32>("parents",dest.layer.num);
      scanGraphCounts(q,counts,v,offsets,1u,ctrl);
      q.launch("gatherSearch",size_t(v)*32,32,0,order,kept,offsets,cfg,parents,
               dest.layer.nodes,dest.layer.served,dest.layer.num,dest.layer.slots,
               prev.stops,prev.slots,depth,best,saved,events,bestStride,bestSlots,ctrl);
      out.layers=depth;
    }
    if(timing) split(timing->top);
    if(inspect) inspect({depth,n,previous,flags,base,carry,total,now,dest,a.jobs,a.links,
                         a.results,a.status,sel.winner,sel.ranks,kept,parents,g.rv,order});
  };
  Frontier const first{g.first.layer,g.first.links,g.rv,g.first.results,0};
  retain(g.first,1,0,g.fastFlags,root,g.rv,first,0,0,rootSlots);
  // At depth two there is no prior candidate bitmap. The two dummy
  // handles are never read until the previous row count is nonzero.
  cl_mem prior=g.rv, origins=g.rv, links=g.first.links;
  u32 previous=0;
  cl_mem placed=g.first.results;
  std::unique_ptr<SearchPages> pages;
  if(g.travel.pages) pages=std::make_unique<SearchPages>();
  for(u32 depth=2;;++depth) {
    const u32 rows=depth==2 ? std::max(1u,g.edges) : u32(std::min<u64>(prev.num,u64(v)*beam));
    const u32 width=narrow(u64(rows)*words);

    auto masks=q.reserve<u32>(depth%2?"odd-masks":"even-masks",width);
    const std::string tag=depth%2?"odd":"even";
    auto starts=q.reserve<u32>("job-offsets",width);
    // (2) Reuse scan input for the one edit header per parent.
    auto jobs=q.reserve<u32>("job-counts",std::max<u64>(width,pages?5ull*rows:0));
    q.launch("markSearch",width,0,0,cfg,compat,g.rv,prev.nodes,prev.served,links,
             prev.num,parents,origins,prior,previous,ctrl,masks,jobs);
    scanGraphCounts(q,jobs,width,starts,0u,ctrl);
    u32 info[3]={};
    q.read(ctrl,info,sizeof(info));
    out.controlBytes+=sizeof(info);
    const u32 n=info[0];
    out.flags=info[2];
    checkFlags(out.flags,depth);
    if(!n) {
      if(timing) split(timing->expand,false);
      break;
    }
    if(depth>cols || info[1]>rows) throw std::runtime_error("Invalid frontier");
    const u32 editRows=pages?info[1]:0;
    auto const w=reserveSearchWindow(q,g,n,depth);
    out.candidateBytes=std::max(out.candidateBytes,w.bytes);
    const u64 bound=u64(v)*beam;
    auto dest=reserveFrontier(q,"frontier-"+tag,u32(std::min<u64>(bound,n)),w.stride,
                              words,bound<n?beam:0u);
    out.frontierBytes=q.poolBytes("frontier-");
    SearchTrace trace{n,w.step};
    u32 launches=0;
    for(u32 base=0;base<n;) {
      const u32 size=std::min(w.step,n-base), carry=base?w.capacity-w.step:0;
      auto a=w.trials;
      auto &now=a.layer;
      now.num=carry+size;
      now.slots=now.num*w.stride;
      u32 const lanes=std::max(now.num,base?0u:editRows);
      auto const groups=1+(lanes-1)/32;
      if(u64(groups)*32>SIZE_MAX) throw std::overflow_error("Search pack range");
      q.launch("packSearch",size_t(groups)*32,32,0,cfg,g.members,prev.nodes,parents,
               masks,starts,a.jobs,a.links,w.origins,w.heads,placed,origins,previous,
               editRows,n,now.nodes,jobs,width,base,size,carry);
      if(timing) split(timing->expand);
      const auto beforeRead=q.readBytes,beforeUpload=q.uploadedBytes;
      if(pages) {
        if(!base) pages->begin(depth,editRows,n);
        pages->window(q,now.nodes,base?nullptr:jobs,size,std::min(g.travel.count,g.travel.work));
      }
      trace.tail=insertTrials(q,g,a,prev.stops,prev.slots,false,pages.get(),carry);
      if(!base) trace.full=trace.tail;
      ++trace.windows;
      launches+=trace.tail;
      out.pageRead+=q.readBytes-beforeRead;
      out.pageUpload+=q.uploadedBytes-beforeUpload;
      if(timing) split(timing->full);
      // (3) Deduplicate the exact union of previous winners and new
      // tasks. The chain buffer is no longer needed during selection.
      q.launch("makeSearchNodes",now.num,0,0,cfg,prev.nodes,prev.served,prev.num,g.members,
               a.jobs,a.links,a.results,now.slots,now.num,now.nodes,now.served,a.status,
               ctrl,w.heads,a.order,w.select.winner,carry,counts,dest.layer.nodes,dest.layer.served);
      q.launch("uniqueSearch",std::max(v,now.num),0,0,cfg,now.nodes,now.served,now.num,a.status,
               w.heads,a.order,w.select.winner,w.select.ranks,a.ranges,offsets,info[1],starts,
               base,size);
      if(timing) split(timing->dedup);
      retain(a,depth,info[1],info[2],w.select,w.origins,dest,base,carry,n);
      base+=size;
    }
    out.trace.push_back(trace);
    out.fullBatches.push_back(launches);
    prev=dest.layer;
    placed=dest.results;
    links=dest.links;
    origins=dest.origins;
    previous=info[1];
    prior=masks;
  }
  q.read(best,out.best.data(),v*sizeof(SearchNode));
  out.resultBytes=v*sizeof(SearchNode)+mapSize*sizeof(u32);
  // Allocate once, then enqueue only the live slices. The final set
  // read waits for every route copy, with no per-vehicle host wait.
  u64 used=0;
  for(const auto &a:out.best) if(a.sz) {
    const u32 slots=a.sz==out.layers?prev.slots:bestSlots;
    if(a.sz>out.layers || u64(a.route.first)+a.route.sz>slots)
      throw std::runtime_error("Invalid proposal");
    used+=a.route.sz;
  }
  out.events.resize(narrow(used));
  out.resultBytes+=out.events.size()*sizeof(Stop);
  try {
    u32 at=0;
    for(auto &a:out.best) if(a.sz) {
      auto &r=a.route;
      // A live node still owns its final route. Only vehicles that
      // stopped at an earlier depth use the archived slice.
      q.readAsync(a.sz==out.layers?prev.stops:events,out.events.data()+at,
                  r.sz*sizeof(Stop),r.first*sizeof(Stop));
      r.first=at;
      at+=r.sz;
    }
    q.read(saved,out.sets.data(),mapSize*sizeof(u32));
  } catch(...) {q.drain(); throw;}
  if(timing) split(timing->read,false);
  out.launches=q.launches-before;
  out.beamMs=elapsedMs(start);
  return out;
}

// Backward-compatible entry point for an already prepared batch.
inline Output runSearch(Queue &q,const Batch &b,const Observer &inspect={},
                        cl_mem deviceRR=nullptr) {
  if(b.cfg.num && b.cfg.nvehs && (!b.cfg.beam || !b.travel.forSearch || (!deviceRR && b.rr.empty())))
    throw std::invalid_argument("Incomplete search inputs");
  const auto graph=runRRV(q,b,deviceRR);
  auto out=runBeamSearch(q,graph,inspect);
  out.controlBytes+=graph.controlBytes;
  out.launches+=graph.launches;
  return out;
}
} // namespace drt_example
