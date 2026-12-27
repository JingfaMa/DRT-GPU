/* 定义 RR-V 与 Search 共用的配置、任务、节点、车辆区间、状态位及位图访问方法。 */

#ifndef _DRT_RRV_H_
#define _DRT_RRV_H_

#include "kernels/full.h"

#define DRT_SCAN_BLOCK  512u

/* Shared status bits. Missing inputs can yield a partial graph. */
#define SEARCH_MISSING  1u
#define SEARCH_INVALID  2u
#define SEARCH_OVERFLOW 4u
#define DRT_SEARCH_ROOT (-1u)

#ifdef __OPENCL_C_VERSION__
#define DRT_SEARCH_GLOBAL __global
#else
#define DRT_SEARCH_GLOBAL
#endif

#ifdef __cplusplus
extern "C" {
#endif

  /*
   * Algorithm 11 -- one cluster at a time. The order of members is
   * fixed for the entire search. Column j denotes reqs[members[j]].
   * RR, Fast, C and S all use this order and the same 32-bit words.
   */
  struct __attribute__ ((packed,aligned(1))) SearchConfig {
    u32 num; /* number of requests in the cluster */
    u32 nvehs; /* number of vehicle rows, as in buildFast */
    u32 beam; /* B, positive, applied to each vehicle from depth 2 */
  };

  /*
   * Keep a parallel array, search[i] for tasks[i] of buildFullGroup.
   * Do not interleave these fields with the FullTask array.
   */
  struct __attribute__ ((packed,aligned(1))) SearchTask {
    u32 parent; /* index in the preceding node pool, or DRT_SEARCH_ROOT */
    u32 col; /* cluster column, tasks[i].req == members[col] */
  };

  /*
   * A node (S, pi, f). Row i of served belongs to nodes[i].
   * Only successful insertions enter the search. The vehicle's old
   * commitments belong to pi, but are not counted in S.
   */
  struct __attribute__ ((packed,aligned(1))) SearchNode {
    u32 veh; /* vehicle row in vehs and the time buffer */
    u32 sz; /* cardinality of S, also the search depth */
    struct Route route; /* pi, a slice of this layer's stops */
    i64 cost; /* f, cumulative extra driving time in seconds */
  };

  /* Per vehicle, order[first .. first + sz) holds indices into nodes.
   * Reorder indices only. A node, its served row and its route stay put.
   */
  struct __attribute__ ((packed,aligned(1))) SearchRange {
    u32 first; /* first entry in order, not a node or stop index */
    u32 sz; /* number of entries, zero for an empty range */
  };

  /* Bitmap rows: rr[request], fast[vehicle], rv[vehicle],
   * served[node]. The caller supplies valid rows and buffer sizes.
   */
  static inline u32 searchWords(u32 const num) {
    return num / 32 + (num % 32 != 0);
  }

  static inline u32 searchBit(DRT_SEARCH_GLOBAL u32 const *map, u32 const num,
                              u32 const row, u32 const col) {
    if (col >= num)
      return 0;
    u64 const at = (u64)row * searchWords(num) + col / 32;
    return (map[at] >> (col % 32)) & 1u;
  }

#ifdef __cplusplus
}
#endif
#undef DRT_SEARCH_GLOBAL
#endif /* _DRT_RRV_H_ */
