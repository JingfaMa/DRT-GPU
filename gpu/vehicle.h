/* 定义紧凑车辆、订单状态、停靠事件与路线。路线用起始下标和长度引用连续的事件数组。 */

#ifndef _DRT_GPU_VEHICLE_H_
#define _DRT_GPU_VEHICLE_H_

/* Use native OpenCL integers without pulling in stdint.h or double. */
#ifdef __OPENCL_C_VERSION__
#define u32 uint
#else
#include "gpu/types.h"
#endif

#define DRT_STOP_PICKUP  0u
#define DRT_STOP_DROPOFF 1u
#define DRT_TIME_NONE   (-1u)
#define DRT_UNREACHABLE (-1u)

#ifdef __cplusplus
extern "C" {
#endif

  /*
   * Times are in seconds. All timestamps have the same origin as Tk.
   * reqs and states share an index, including requests already assigned.
   * Neither array changes while exploring alternative routes.
   */
  struct __attribute__ ((packed,aligned(1))) RequestState {
    u32 direct; /* travel time from pickup to dropoff, or DRT_UNREACHABLE */
    u32 latest_pickup; /* committed pickup deadline, or DRT_TIME_NONE */
    u32 actual_pickup; /* actual pickup time if onboard, or DRT_TIME_NONE */
  };

  /* An onboard request has only its dropoff left in the route. */
  struct __attribute__ ((packed,aligned(1))) Stop {
    u32 req; /* index into reqs and states, not the request's id */
    u32 kind; /* DRT_STOP_PICKUP or DRT_STOP_DROPOFF */
    u32 t; /* planned service time on this route, or DRT_TIME_NONE */
  };

  /* Event i of a route is stops[first + i], for 0 <= i < sz. */
  struct __attribute__ ((packed,aligned(1))) Route {
    u32 first; /* index of the first event in stops */
    u32 sz; /* number of events, zero for an empty route */
  };

#ifdef __cplusplus
}
namespace drt_gpu {
#endif
  struct __attribute__ ((packed,aligned(1))) Vehicle {
    u32 id; /* vehicle's id */
    u32 node; /* node from which the remaining route starts */
    u32 ready_t; /* earliest departure time at node */
    u32 capacity; /* total seats */
    u32 load; /* occupied seats at departure, before the first event */
    struct Route route; /* remaining events at the start of this round */
  };

#ifdef __cplusplus
} /* namespace drt_gpu */
#ifndef DRT_USE_CORE_TYPES
using drt_gpu::Vehicle;
#endif
#endif
#ifdef __OPENCL_C_VERSION__
#undef u32
#endif
#endif /* _DRT_GPU_VEHICLE_H_ */
