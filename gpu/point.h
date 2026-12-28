/* 定义双精度坐标，用于主机侧计算聚类中心、车辆距离和方向。 */

#ifndef _DRT_GPU_POINT_H_
#define _DRT_GPU_POINT_H_

#include "gpu/types.h"

#ifdef __cplusplus
namespace drt_gpu {
#endif

  struct __attribute__ ((packed,aligned(1))) Point {
    f64 x;
    f64 y;
  };

#ifdef __cplusplus
} /* namespace drt_gpu */
#ifndef DRT_USE_CORE_TYPES
using drt_gpu::Point;
#endif
#endif
#endif /* _DRT_GPU_POINT_H_ */
