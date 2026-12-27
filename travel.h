/* 定义插入所需的订单字段、RR 行记录和时间表布局，统一各阶段查找有向行驶时间的下标。 */

#ifndef _DRT_TRAVEL_H_
#define _DRT_TRAVEL_H_

#include "gpu/vehicle.h"

/* Time values and event keys occupy different name spaces. */
#define DRT_TIME_MISSING (-2u) /* no CPU value, distinct from an unreachable road */
#define DRT_CAR_KEY      (-1u) /* the current vehicle */
#define DRT_NO_KEY       (-2u) /* unassigned event */

#ifdef __cplusplus
extern "C" {
#endif

  /* reqs[req]. Two events of OD group g have keys 2*g and 2*g+1.
   * A committed stop keeps 2*groups + its dense index in the original routes,
   * even when a child route moves it to another slot in another buffer.
   */
  struct __attribute__ ((packed,aligned(1))) InsertionRequest {
    u32 pu, drop; /* time keys, never road node ids */
    u32 q, t, Wmax; /* original pickup fields */
    u32 Dmax; /* original dropoff allowance */
  };

  /* Only five pair-specific legs travel in each RR record. Direct is shared by the entire row/column. */
  struct RRWindowRow {
    u32 t, Wmax, Dmax, group, direct;
  };

  /* Offsets count u32 elements, never bytes. */
  struct TimeLayout {
    u64 route, link, pair;
    u32 groups, roots;
    /* Private kernel view. Zero values preserve the standalone CPU layout. */
    u32 nodes, pitch, candidate;
    u32 codes; /* first packed time index, zero for direct loads */
    struct Route parent;
  };

  static inline struct TimeLayout timeLayout(u32 const vehicles, u32 const roots,
                                             u32 const groups) {
    struct TimeLayout t = {0, 0, 0, 0, 0, 0, 0, 0, 0, {0, 0}};
    t.groups = groups;
    t.roots = roots;
    t.route = (u64)vehicles * groups;
    t.link = t.route + roots;
    t.pair = t.link + (u64)roots * groups * 4;
    return t;
  }

  /* Skip the diagonal. A compact endpoint pair occupies one u32.
   * The legacy table uses four directed times per pair of DIFFERENT groups.
   * Within a record: P->P, P->D, D->P, D->D. Repeated OD groups
   * need just one additional D->P value each at the end.
   */
  static inline u64 timePair(u32 const groups, u32 const a, u32 const b) {
    return (u64)a * (groups - 1) + b - (b > a);
  }

  static inline u64 timeReverse(u32 const groups, u32 const a) {
    return (u64)groups * (groups - 1) * 4 + a;
  }

#ifdef __cplusplus
}
#endif
#endif /* _DRT_TRAVEL_H_ */
