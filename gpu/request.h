/* 定义 28 字节的紧凑订单，包含订单 ID 和精简的上下车字段，动态状态另存。 */

#ifndef _DRT_GPU_REQUEST_H_
#define _DRT_GPU_REQUEST_H_

#include "gpu/types.h"
#include "gpu/event.h"

#ifdef __cplusplus
namespace drt_gpu {
#endif

  /*
   * `u64' is used as time's type. Time's unit is determined to be second.
   */
  struct __attribute__((packed,aligned(1))) Request {
    u32 id; /* All requests are identified by `id'. */
    struct Pickup pickup;
    struct Dropoff dropoff;
  };

#ifdef __cplusplus
} /* namespace drt_gpu */
#ifndef DRT_USE_CORE_TYPES
using drt_gpu::Request;
#endif
#endif
#endif /* _DRT_GPU_REQUEST_H_ */
