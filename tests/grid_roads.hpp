/* 在示例路网上独立重放 RR 的服务顺序，核对 GPU 生成的每一条有向边。 */
#pragma once
#include "examples/grid_roads.hpp"

namespace src3_fixture {
// Independent event replay of the three orders in rr.cl. This is only
// used AFTER the device pipeline, never as an OpenCL input.
inline bool edge(Roads &road,const drt_gpu::Request &a,const drt_gpu::Request &b,u32 tk) {
  const u32 p=a.pickup.node,d=a.dropoff.node,q=b.pickup.node,e=b.dropoff.node;
  const u64 limitA=u64(road(p,d))+a.dropoff.Dmax, limitB=u64(road(q,e))+b.dropoff.Dmax;
  const u64 deadline=u64(b.pickup.t)+b.pickup.Wmax;
  if(tk>u64(a.pickup.t)+a.pickup.Wmax) return false;
  const u64 toB=road(p,q);
  if(tk+toB<=deadline) {
    if(toB+road(q,d)<=limitA && u64(road(q,d))+road(d,e)<=limitB) return true;
    if(toB+road(q,e)+road(e,d)<=limitA) return true;
  }
  return u64(tk)+road(p,d)+road(d,q)<=deadline;
}

} // namespace src3_fixture
