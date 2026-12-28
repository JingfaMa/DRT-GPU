/* 定义算法 11 的候选扩展条件、已服务订单集合比较和节点优先级规则。 */

#ifndef _DRT_SEARCH_H_
#define _DRT_SEARCH_H_

#include "kernels/rrv.h"

/* Two entries per lane in the local sorting network. */
#define DRT_SEARCH_TILE 128u
#define DRT_SEARCH_SKIP (-1u) /* no candidate or rank */

#ifdef __OPENCL_C_VERSION__
#define DRT_SEARCH_GLOBAL __global
#else
#define DRT_SEARCH_GLOBAL
#endif

#ifdef __cplusplus
extern "C" {
#endif

  /* Eq. (19), Algorithm 11 line 12. Inherit the surviving options of
   * the parent and add only the neighbours of its newest request.
   * First-layer nodes start with inherited = 0. */
  static inline u32 searchOptions(u32 const inherited, u32 const neighbours,
                                  u32 const potential, u32 const served) {
    return (inherited | neighbours) & potential & ~served;
  }

  /* (19) Either direction of the original directed RR graph suffices. */
  static inline u32 searchRR(DRT_SEARCH_GLOBAL u32 const *rr, u32 const num,
                             u32 const a, u32 const b) {
    return a < num && b < num && a != b &&
           (searchBit(rr, num, a, b) || searchBit(rr, num, b, a));
  }

  /* Line 12. r must be in C but outside S. Only one member of S
   * needs to be compatible with r. C contains only single-request
   * insertions which passed both Fast and Full.
   */
  static inline u32 searchCanExtend(struct SearchConfig const cfg,
                                    DRT_SEARCH_GLOBAL u32 const *rr,
                                    DRT_SEARCH_GLOBAL u32 const *rv,
                                    DRT_SEARCH_GLOBAL u32 const *served,
                                    DRT_SEARCH_GLOBAL struct SearchNode const *nodes,
                                    u32 const parent, u32 const col) {
    if (parent == DRT_SEARCH_ROOT || col >= cfg.num)
      return 0;
    u32 const veh = nodes[parent].veh;
    if (veh >= cfg.nvehs || !searchBit(rv, cfg.num, veh, col) ||
        searchBit(served, cfg.num, parent, col))
      return 0;
    u32 const words = searchWords(cfg.num);
    for (u32 i = 0; i < words; ++ i) {
      u32 bits = served[(u64)parent * words + i];
      while (bits) {
#ifdef __OPENCL_C_VERSION__
        u32 const bit = 31u - clz(bits);
#else
        u32 const bit = 31u - (u32)__builtin_clz(bits);
#endif
        if (searchRR(rr, cfg.num, i * 32 + bit, col))
          return 1;
        bits ^= 1u << bit;
      }
    }
    return 0;
  }

  /* Line 18. Compare the complete sets within the same vehicle.
   * Ignore unused high bits, the order of insertions and route order.
   */
  static inline u32 searchSameSet(DRT_SEARCH_GLOBAL struct SearchNode const *nodes,
                                  DRT_SEARCH_GLOBAL u32 const *served,
                                  u32 const num, u32 const a, u32 const b) {
    if (nodes[a].veh != nodes[b].veh || nodes[a].sz != nodes[b].sz)
      return 0;
    u32 const words = searchWords(num);
    for (u32 i = 0; i < words; ++ i) {
      u32 diff = served[(u64)a * words + i] ^ served[(u64)b * words + i];
      if (i + 1 == words && num % 32)
        diff &= (1u << (num % 32)) - 1u;
      if (diff)
        return 0;
    }
    return 1;
  }

  /* (25), (27). Compare within a vehicle. Use stable input order
   * to break exact ties, never the completion order of work-items.
   */
  static inline u32 searchBetter(struct SearchNode const a, u32 const ia,
                                 struct SearchNode const b, u32 const ib) {
    if (a.sz != b.sz)
      return a.sz > b.sz;
    if (a.cost != b.cost)
      return a.cost < b.cost;
    return ia < ib;
  }

  /* Lines 8 and 18--20. Count distinct nodes before taking the top B.
   * The first layer contains all feasible single-request insertions.
   */
  static inline u32 searchKeep(struct SearchConfig const cfg,
                               u32 const depth, u32 const count) {
    return depth == 1 || count < cfg.beam ? count : cfg.beam;
  }

#ifdef __cplusplus
}
#endif
#undef DRT_SEARCH_GLOBAL
#endif /* _DRT_SEARCH_H_ */
