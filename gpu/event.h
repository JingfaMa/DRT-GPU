/* 仅保留插入判断需要的上车点、下车点、人数、请求时间、等待和延误限制。 */

#ifndef _DRT_GPU_EVENT_H_
#define _DRT_GPU_EVENT_H_

#include "gpu/types.h"

#ifdef __cplusplus
extern "C" {
#endif

  struct __attribute__ ((packed,aligned(1))) Pickup {
    u32 node; /* node `id' */
    u32 q; /* requested seats */
    u32 t; /* requested pickup time */
    u32 Wmax; /* latest allowed pickup */
    /* add more if needed */
  };

  struct __attribute__ ((packed,aligned(1))) Dropoff {
    u32 node; /* node `id' */
    u32 Dmax; /* arrival delay limit */
    /* add more if needed */
  };

#ifdef __cplusplus
}
#endif
#endif /* _DRT_GPU_EVENT_H_ */
