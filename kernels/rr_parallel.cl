/* 算法 4。buildRRWindow 并行构建有向 RR 位图并复用行驶时间，buildRRParallel 支持已备好时间的整行批次。 */
#ifndef _DRT_RR_PARALLEL_CL_
#define _DRT_RR_PARALLEL_CL_

#include "gpu/request.h"
#include "kernels/travel.h"

/* Algorithm 4. Preserve rr.cl's unsigned arithmetic and its checks on
 * the three legs actually driven in each sequence. The caller has
 * checked a's pickup deadline, which is common to all three cases. */
static inline u32 rrFeasible(u32 pp, u32 directA, u32 pd, u32 directB, u32 dp,
                             u32 dd, u32 back, u32 Tk, u32 delayA, u32 latestB, u32 delayB)
{
  u32 const limitA = directA + delayA;
  u32 const common = (pp != -1u) & (Tk + pp <= latestB);

  /* (0) pu(a), pu(b), do(a), do(b) */
  u32 const b0 = (pd != -1u) & (dd != -1u) &
                 (pp + pd <= limitA) & (pd + dd <= directB + delayB);
  /* (1) pu(a), pu(b), do(b), do(a) */
  u32 const b1 = (directB != -1u) & (back != -1u) & (pp + directB + back <= limitA);
  /* (2) pu(a), do(a), pu(b), do(b) */
  u32 const b2 = (directA != -1u) & (dp != -1u) & (directB != -1u) &
                 (Tk + directA + dp <= latestB);
  return (common & (b0 | b1)) | b2;
}

/* Diagonal, tail and unused lanes reach every local fence. */
static inline u32 rrWord(local u32 *bits, u32 lane, u32 pass)
{
  bits[lane] = pass << lane;
  for (u32 step = 8; step >= 2; step >>= 2) {
    barrier(CLK_LOCAL_MEM_FENCE);
    if (lane < step)
      bits[lane] = (bits[lane] | bits[lane + step]) |
                   (bits[lane + 2 * step] | bits[lane + 3 * step]);
  }
  barrier(CLK_LOCAL_MEM_FENCE);
  return bits[0] | bits[1];
}

/* X = 32 * ceil(n/32), Y = number of submitted rows, local = (32,1).
 * reqs and bitmap refer to the whole cluster. times starts at row no,
 * seven directed times per pair in rr.cl order, without self pairs.
 * One group owns one output word, including any unused high bits. */
__attribute__ ((reqd_work_group_size(32, 1, 1)))
kernel void buildRRParallel
(global struct Request const *reqs, global u32 const *times,
 u32 const Tk, u32 const n, u32 const no, global u32 *bitmap)
{
  u32 const lane = (u32)get_local_id(0), word = (u32)get_group_id(0);
  u32 const row = (u32)get_group_id(1), i = no + row, j = word * 32 + lane;
  u32 const words = n / 32 + (n % 32 != 0);
  u64 const dst = (u64)i * words + word;
  global struct Request const *a = reqs + i;
  if (Tk > a->pickup.t + a->pickup.Wmax) {
    if (!lane)
      bitmap[dst] = 0;
    return; /* uniform across this group */
  }

  u32 pass = 0;
  if (j < n && j != i) {
    u64 const at = (u64)row * (n - 1) + j - (j > i);
    global struct Request const *b = reqs + j;
    global u32 const *t = times + at * 7;
    pass = rrFeasible(t[0], t[5], t[1], t[3], t[6], t[2], t[4], Tk, a->dropoff.Dmax,
                      b->pickup.t + b->pickup.Wmax, b->dropoff.Dmax);
  }
  local u32 bits[32];
  u32 const value = rrWord(bits, lane, pass);
  if (!lane)
    bitmap[dst] = value;
}

/* Each distinct endpoint has one dense index, independent of OD identity.
 * Different OD pairs can yield the same directed leg. Every writer has
 * the same time in a routing snapshot. Atomic exchange avoids a data race.
 * A zero node count means that consumers use bounded task pages instead. */
static inline void storeLeg(global u32 *data, u32 n, u32 a, u32 b, u32 time)
{
  if (a != b)
    atomic_xchg(data + timePair(n, a, b), time);
}

static inline void rrStore(global u32 *keys, u32 groups, u32 nodes,
                           struct RRWindowRow a, struct RRWindowRow b, global u32 const *t)
{
  if (!nodes)
    return;
  global u32 *data = keys + (u64)2 * groups;
  u32 const p = keys[2 * a.group], d = keys[2 * a.group + 1];
  u32 const q = keys[2 * b.group], e = keys[2 * b.group + 1];
  storeLeg(data, nodes, p, q, t[0]);
  storeLeg(data, nodes, q, d, t[1]);
  storeLeg(data, nodes, d, q, t[2]);
  storeLeg(data, nodes, d, e, t[3]);
}

/* Seven-leg order from core/rr.cl. Each group writes one word of one source row.
 * Only 8/16-column windows can share a word across successive launches.
 * Base zero within a word always replaces it, including stale high bits. */
__attribute__ ((reqd_work_group_size(32, 1, 1)))
kernel void buildRRWindow
(global struct RRWindowRow const *reqs, global u32 const *times,
 u32 Tk, u32 n, u32 no, u32 base, u32 sz, global u32 *bitmap,
 global u32 *travel, u64 pair, u32 groups, u32 nodes)
{
  u32 const lane = get_local_id(0), row = get_group_id(1), i = no + row;
  u32 const word = get_group_id(0), col = 32 * word + lane, j = base + col;
  u32 pass = 0;
  if (col < sz && i != j) {
    /* Exclude earlier diagonals and then this row's diagonal. */
    u32 const lo = max(no, base), hi = min(i, base + sz);
    u64 const at = (u64)row * sz + col - (max(hi, lo) - lo) - ((i >= base) & (i < j));
    global u32 const *t = times + at * 5;
    struct RRWindowRow const a = reqs[i], b = reqs[j];
    rrStore(travel + pair, groups, nodes, a, b, t);
    pass = (Tk <= a.t + a.Wmax) &
           rrFeasible(t[0], a.direct, t[1], b.direct, t[2], t[3], t[4], Tk,
                      a.Dmax, b.t + b.Wmax, b.Dmax);
  }
  local u32 bits[32];
  u32 const value = rrWord(bits, lane, pass);
  if (!lane) {
    u64 const dst = (u64)i * (n / 32 + (n % 32 != 0)) + base / 32 + word;
    u32 const shift = base & 31;
    bitmap[dst] = shift ? bitmap[dst] | (value << shift) : value;
  }
}
#endif /* _DRT_RR_PARALLEL_CL_ */
