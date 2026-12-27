/* 从 Fast 位图提取候选，汇总 Full 的可行结果，生成车辆到订单的边和算法 11 的第一层节点。 */
#ifndef _DRT_RRV_CL_
#define _DRT_RRV_CL_

#include "kernels/rrv.clh"
#include "kernels/graph_ops.clh"
#include "kernels/fast.cl"
#include "kernels/full.cl"

/*
 * RR-V graph construction, Eq. (20), Algorithm 11 lines 2--8.
 * The RR bitmap is immutable and shared by all vehicles. Only V->R
 * edges need to be built. The cluster columns are exactly those of RR.
 * screenRRV -> block prefix -> packRRV -> buildFullGroup ->
 * buildRRV -> indexRRV. No Beam Search or RR kernel is needed.
 */

/* Rectangular windows in an in-order queue. Fast, popcount and reset
 * share the same word owner within each submission. Missing/invalid words need not make a round trip through
 * global memory. buildFast + countRRV remain available for partial rows. */
__attribute__ ((reqd_work_group_size(32, 1, 1)))
kernel void screenRRV
(global struct Vehicle const *vehs,
 global struct InsertionRequest const *reqs, global struct RequestState const *states,
 global struct Stop const *stops, global u32 const *times, global u32 const *members,
 global u8 const *dir, u32 const nvehs, u32 const nreqs, u32 const nstops,
 u32 const nroots, u32 const groups, u64 const ntimes, u32 const Tk, u32 const num,
 u32 no, u32 base, u32 sz, u32 page,
 global u32 *fast, global u32 *counts, global u32 *rv, global u32 *ctrl)
{
  u32 const row = no + (u32)get_group_id(1), word = base / 32 + (u32)get_group_id(0);
  u32 const words = searchWords(num);
  if (row >= nvehs || word >= words)
    return;
  local struct FastCache cache;
  local uint4 parts[32];
  struct TimeLayout layout = timeLayout(nvehs, nroots, groups);
  layout.pitch = page;
  layout.parent = vehs[row].route;
  struct InsertionData const d = {reqs, states, stops, times + (u64)(row - no) * sz * page,
                                  nreqs, nstops, row, ntimes, layout};
  struct Vehicle const v = vehs[row];
  uint4 const mask = fastWord(&d, &v, Tk, members, dir, num, word * 32, base, (u64)base + sz, &cache, parts);
  if (!get_local_id(0)) {
    u64 const w = (u64)row * words + word;
    /* A partial word is continued only by the next in-order window.
     * Its first segment always replaces all old bits, including padding. */
    u32 const value = word * 32 < base ? fast[w] | mask.x : mask.x;
    fast[w] = value;
    counts[w] = popcount(value);
    rv[w] = 0;
    u32 const error = rrvErrors(mask.y, mask.z);
    if (error)
      atomic_or(ctrl + 2, error);
  }
}

/* One work-item per word. Clear RV even if the whole batch is rejected. */
kernel void countRRV
(global u32 const *fast, global u32 const *missing, global u32 const *invalid,
 u32 const words, global u32 *counts, global u32 *rv, global u32 *ctrl)
{
  if (get_global_id(0) >= words)
    return;
  u32 const i = (u32)get_global_id(0);
  u32 const error = rrvErrors(missing[i], invalid[i]);
  if (error)
    atomic_or(ctrl + 2, error);
  counts[i] = popcount(fast[i]);
  rv[i] = 0;
}

/* There is one group per (vehicle, bitmap word). Each surviving lane
 * has its own slot in the packed Full input. No atomic append. */
__attribute__ ((reqd_work_group_size(32, 1, 1)))
kernel void packRRV
(global struct SearchConfig const *cfg, global struct Vehicle const *vehs,
 global u32 const *members, global u32 const *fast, global u32 const *offsets,
 global struct FullTask *tasks, global struct SearchTask *links)
{
  u32 const w = (u32)get_group_id(0);
  u32 const lane = (u32)get_local_id(0), bit = 1u << lane;
  u32 const mask = fast[w];
  if (!(mask & bit))
    return;
  u32 const words = searchWords(cfg->num);
  u32 const row = w / words, col = (w % words) * 32 + lane;
  u32 const i = offsets[w] + bitmapRank(mask, bit);
  struct FullTask task;
  struct SearchTask link;
  rrvTask(vehs[row], row, members[col], col, &task, &link);
  tasks[i] = task;
  links[i] = link;
}

/* One group converts a Fast word to a final RV word. A Full failure
 * is never an edge. No work-item leaves before the reduction. */
static inline uint4 rrvWord
(global struct SearchConfig const *cfg, global u32 const *members,
 global struct FullTask const *tasks, global struct SearchTask const *links,
 global struct InsertionResult const *results, global i32 *status,
 u32 const slots, u32 const num, global struct SearchNode *nodes,
 global u32 *served, u32 const mask, u32 const i, local uint4 *parts)
{
  u32 const lane = (u32)get_local_id(0), bit = 1u << lane;
  i32 ret = DRT_INSERT_REJECT;
  if (mask & bit) {
    ret = searchMakeNode(*cfg, 0, members, tasks[i], links[i],
                         status[i], results[i], slots, nodes, served, num, i);
    status[i] = ret;
  }
  return bitmapWord(parts, lane, ret, 0);
}

static inline void addRRV(global u32 *ctrl, u32 const count, u32 const error)
{
  if (count)
    atomic_add(ctrl + 1, count);
  if (error)
    atomic_or(ctrl + 2, error);
}

/* Retain every feasible single insertion, including those beyond B.
 * A successful task owns a first-layer node, its served row and a
 * route in buildFullGroup's output. Only lane zero writes the RV word.
 * ctrl[0] counts Full trials, ctrl[1] counts edges, ctrl[2] holds flags.
 */
__attribute__ ((reqd_work_group_size(32, 1, 1)))
kernel void buildRRV
(global struct SearchConfig const *cfg, global u32 const *members,
 global u32 const *fast, global u32 const *offsets,
 global struct FullTask const *tasks, global struct SearchTask const *links,
 global struct InsertionResult const *results, global i32 *status,
 u32 const slots, u32 const num, global struct SearchNode *nodes,
 global u32 *served, global u32 *rv, global u32 *ctrl)
{
  u32 const w = (u32)get_group_id(0);
  u32 const mask = fast[w];
  if (!mask)
    return; /* uniform, screenRRV or countRRV already cleared this word */
  u32 const i = offsets[w] + bitmapRank(mask, 1u << get_local_id(0));
  local uint4 parts[32];
  uint4 const result = rrvWord(cfg, members, tasks, links, results, status, slots, num,
                               nodes, served, mask, i, parts);
  if (!get_local_id(0)) {
    rv[w] = result.x;
    addRRV(ctrl, popcount(result.x), rrvErrors(result.y, result.z));
  }
}

/* Share the vehicle's words across 64 lanes in column order.
 * RV is a subset of Fast. Only visit live bits and map them back to
 * their original Full slots. No search through failed tasks or atomics. */
__attribute__ ((reqd_work_group_size(64, 1, 1)))
kernel void indexRRV
(global u32 const *fast, global u32 const *rv, global u32 const *offsets,
 u32 const words, global u32 *order, global struct SearchRange *ranges)
{
  u32 const row = (u32)get_group_id(0), lane = (u32)get_local_id(0);
  u32 const start = row * words, base = offsets[start];
  u32 const first = start + scanStart(words, lane);
  u32 const end = start + scanStart(words, lane + 1);
  local u64 sums[2][64];
  u64 live = 0, offset;
  for (u32 w = first; w < end; ++ w)
    live += popcount(rv[w]);
  u64 const total = scanParts(live, words, sums, &offset);
  if (!lane) {
    struct SearchRange const range = {base, (u32)total};
    ranges[row] = range;
  }
  u32 at = base + (u32)offset;
  for (u32 w = first; w < end; ++ w) {
    u32 const mask = fast[w], slot = offsets[w];
    for (u32 bits = rv[w]; bits; bits &= bits - 1u) {
      u32 const bit = bits & (0u - bits);
      order[at ++] = slot + bitmapRank(mask, bit);
    }
  }
}
#endif /* _DRT_RRV_CL_ */
