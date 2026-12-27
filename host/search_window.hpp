/* 按内存预算划分候选批次，为父子层、路线、排名和跨批保留结果分配可复用缓冲区。 */
#pragma once
#include "rrv_run.hpp"

namespace drt_example {
// The two compact frontiers are independent of the number of expansions.
// If even a single layer is smaller than V*B, its raw ranges suffice.
struct Frontier {
  Layer layer;
  cl_mem links, origins, results;
  u32 pitch;
};
inline Frontier reserveFrontier(Queue &q,const std::string &tag,u32 slots,
                                u32 stride,u32 words,u32 pitch) {
  u32 const count=narrow(u64(slots)*stride);
  return {{q.reserve<SearchNode>(tag+"-nodes",slots),
           q.reserve<u32>(tag+"-served",u64(slots)*words),
           q.reserve<Stop>(tag+"-stops",count),slots,count},
          q.reserve<SearchTask>(tag+"-links",slots),
          q.reserve<u32>(tag+"-origins",slots),
          q.reserve<InsertionResult>(tag+"-results",slots),pitch};
}

struct Selection {
  cl_mem winner,ranks,next,scratch;
};
inline Selection reserveSelection(Queue &q,const std::string &tag,u32 n,size_t cap=SIZE_MAX) {
  return {q.reserve<u32>(tag+"-winner",n,cap),q.reserve<u32>(tag+"-ranks",n,cap),
          q.reserve<u32>(tag+"-next",n,cap),q.reserve<u32>(tag+"-merge",n,cap)};
}

// Cost of a physical slot. The eight words are status, chain, origin,
// bucket head, winner, rank and two merge buffers. Account for all
// vehicle ranges once. No per-candidate allocation outside this group.
constexpr u64 searchFixedBytes=sizeof(FullTask)+sizeof(SearchTask)+sizeof(InsertionResult)
                             +sizeof(SearchNode)+8*sizeof(u32);
inline u64 searchSlotBytes(u32 words,u32 stride) {
  return searchFixedBytes+u64(words)*sizeof(u32)+u64(stride)*sizeof(Stop);
}
struct SearchWindow {
  u32 stride,capacity,step;
  Trials trials;
  cl_mem origins,heads;
  Selection select;
  u64 bytes;
};
inline SearchWindow reserveSearchWindow(Queue &q,RRVGraph const &g,u32 n,u32 depth) {
  u32 const v=g.config.nvehs, words=searchWords(g.config.num);
  u32 const stride=narrow(u64(g.maxOld)+2ull*depth);
  u64 const ranges=u64(v)*sizeof(SearchRange), limit=g.travel.searchBytes;
  u64 const fit=limit>ranges?(limit-ranges)/searchSlotBytes(words,stride):0;
  u32 slots=u32(std::min<u64>({fit,n,UINT32_MAX/stride}));
  u64 const carry=slots<n?u64(v)*g.config.beam:0;
  if(slots<=carry)
    throw std::length_error("Search budget cannot hold retained sets and one new candidate");
  // Keep the existing Full page boundaries whenever one complete
  // time page fits. This also preserves packed-word padding and reuse.
  if(carry && g.travel.pages) {
    const u32 page=g.travel.tasks(stride-2,false);
    if(page<=slots-carry) slots-=(slots-u32(carry))%page;
  }
  // The pool can retain maxima from different depths. Check their
  // combined high-water mark before growing any individual allocation.
  auto high=[&](const char *name,u64 need){return std::max<u64>(q.bufferBytes(name),need);};
  u64 const projected=high("window-jobs",u64(slots)*sizeof(FullTask))/sizeof(FullTask)*searchFixedBytes
        +high("window-served",u64(slots)*words*sizeof(u32))
        +high("window-stops",u64(slots)*stride*sizeof(Stop))+high("window-ranges",ranges);
  if(projected>limit) q.dropGroup("window-"); // blocking ctrl read completed this layer's scan
  SearchWindow w{stride,slots,slots-u32(carry),reserveTrials(q,g,"window",slots,depth,limit),
                 q.reserve<u32>("window-origins",slots,limit),q.reserve<u32>("window-heads",slots,limit),
                 reserveSelection(q,"window",slots,limit),q.poolBytes("window-")};
  if(w.bytes>limit) throw std::logic_error("Search workspace accounting");
  return w;
}

// Every full window has the same launch count. Only the tail may differ.
// Keep constant-size trace metadata per depth even for very small windows.
struct SearchTrace {
  u32 tasks=0, step=0, windows=0, full=0, tail=0;
  u32 calls(u32 k) const {return k+1==windows?tail:full;}
};
} // namespace drt_example
