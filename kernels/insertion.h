/* 定义插入位置、间隙缓存和插入结果，供 Fast、Full 和 Search 共用。 */

#ifndef _DRT_INSERTION_H_
#define _DRT_INSERTION_H_

#include "kernels/travel.h"

#ifdef __OPENCL_C_VERSION__
#define u32 uint
#define i64 long
#endif

#define DRT_POS_NONE (-1u)

#ifdef __cplusplus
extern "C" {
#endif

  /* Local Full scratch. Host and device share its size only. */
  struct InsertionGap {
    u32 toPU, toDO;       /* predecessor -> pickup/dropoff */
    u32 fromPU, fromDO;   /* pickup/dropoff -> old event g */
    u32 original;         /* predecessor -> old event g */
    u32 room;             /* can carry the new party in gap g */
    u32 earliest, latest; /* absolute bounds on old event g */
    u32 mate, ride;       /* old pickup index and relative ride limit */
  };

  /*
   * Both positions refer to gaps in the input route, before insertion.
   * For m events, gap i precedes event i, and gap m is the tail.
   * Equal positions mean pickup immediately followed by dropoff.
   */
  struct __attribute__ ((packed,aligned(1))) Position {
    u32 pu; /* pickup gap, or DRT_POS_NONE */
    u32 drop; /* dropoff gap, or DRT_POS_NONE */
  };

  /*
   * One full insertion into a given parent route. Only valid results
   * have a child route. The parent and its other children stay intact.
   */
  struct __attribute__ ((packed,aligned(1))) InsertionResult {
    u32 valid; /* 1 on success, 0 if infeasible (ignore the other fields) */
    u32 req; /* index of the inserted request in reqs and states */
    struct Position pos; /* chosen gaps in the parent route */
    struct Route route; /* child route, including both new events */
    i64 detour; /* child minus parent travel time in seconds */
  };

#ifdef __cplusplus
}
#endif
#ifdef __OPENCL_C_VERSION__
#undef u32
#undef i64
#endif
#endif /* _DRT_INSERTION_H_ */
