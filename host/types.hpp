/* 定义车辆数据视图、订单约束、业务回调、调度参数和单个聚类转换后的输入。 */
#ifndef _DRT_SRC3_TYPES_HPP_
#define _DRT_SRC3_TYPES_HPP_

/* Include this entry point before the legacy host headers. src3 owns
 * the global names. The compact C++ types live under drt_gpu. */
#if defined(_DRT_GPU_VEHICLE_H_) || defined(_DRT_GPU_REQUEST_H_) || defined(_DRT_GPU_POINT_H_)
#error "Include host/convert.hpp before the GPU host headers"
#endif
#define DRT_SRC3_HOST 1
#include "core/engine.hpp"
#include "core/vehicle.h"
#include "core/point.h"
#include "host/prepare.hpp"
#include <cstddef>

namespace drt::src3 {
  static_assert(sizeof(Event) == 34 && sizeof(Request) == 72);
  static_assert(sizeof(Vehicle) == 20 && offsetof(Vehicle, seq) == sizeof(Vehicle));
  static_assert(sizeof(drt_gpu::Request) == 28 && sizeof(drt_gpu::Vehicle) == 28);

  /* A vehicle record is followed by up to msz events. bytes measures
   * the readable record, including at least the sz live events. */
  struct VehicleView {
    void const *data;
    size_t bytes;
    Point position, heading;
  };

  struct Limits {
    u32 T_max;
    u32 phi_num, phi_den; /* exact ratio used in (17) */
  };

  /* Metadata is supplied by the host, never guessed from a node or Tk.
   * Each resolver returns false when the requested binding is unknown.
   * eventId returns a business id, not a request subscript. */
  struct Bindings {
    void const *context;
    bool (*eventId)(void const *, u32 vehicle, u32 slot, Event const &, u32 *id);
    bool (*ready)(void const *, Vehicle const &, u32 *time);
    bool (*limits)(void const *, Request const &, Limits *);
    u32 unset = DRT_TIME_NONE; /* t_latest and t_actual only */
  };

  struct Round {
    u32 Tk, beam;
    double radius, maxRadius;
    u32 minVehicles;
    double maxAngleDegrees;
  };

  struct Prepared {
    drt_example::Batch batch{};
    drt_example::RRInput rr; /* streamed path keeps only the requests */
    TravelPlan plan;
    std::vector<u32> fleetRows; /* GPU row -> input vehicle row */
    double radius = 0;
  };
}
#endif /* _DRT_SRC3_TYPES_HPP_ */
