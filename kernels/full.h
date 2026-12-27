/* 定义一次完整插入的输入 FullTask、工作组分工和局部缓存大小。 */

#ifndef _DRT_FULL_H_
#define _DRT_FULL_H_

#include "gpu/types.h"
#include "kernels/insertion.h"

/* Width of the cooperative OpenCL 1.2 kernel and its local cache.
 * These constants do not impose a limit on valid route lengths. */
#define DRT_FULL_WIDTH 32u
#define DRT_FULL_LANES  8u   /* work-items per insertion */
#define DRT_FULL_TASKS (DRT_FULL_WIDTH / DRT_FULL_LANES)
#define DRT_FULL_GAPS  64u   /* including TAIL */
#if !DRT_FULL_LANES || (DRT_FULL_LANES & (DRT_FULL_LANES - 1)) || (DRT_FULL_WIDTH % DRT_FULL_LANES)
#error "Full requires equal power-of-two teams"
#endif

/* Avoid overflow in rounding up a batch, including UINT32_MAX. */
static inline u32 fullGroups(u32 const sz) {
  return sz / DRT_FULL_TASKS + (sz % DRT_FULL_TASKS != 0);
}

/* A child needs two additional events. A parent of length m has m+1
 * gaps. One slot keeps local pointer arithmetic valid for empty inputs. */
static inline u32 fullGapCount(u32 const stride) {
  u32 const n = stride > 1 ? stride - 1 : 1;
  return n < DRT_FULL_GAPS ? n : DRT_FULL_GAPS;
}

#ifdef __cplusplus
extern "C" {
#endif

  /* One insertion at any depth of Algorithm 11.
   * At depth one, parent is vehs[veh].route. At later depths, parent
   * refers to a successful insertion in the previous layer's buffer.
   */
  struct __attribute__ ((packed,aligned(1))) FullTask {
    u32 veh; /* vehicle row in vehs and the time buffer */
    u32 req; /* index into reqs and states */
    struct Route parent; /* a slice of the read-only input stops */
  };

#ifdef __cplusplus
}
#endif
#endif /* _DRT_FULL_H_ */
