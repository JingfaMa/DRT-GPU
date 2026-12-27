/* 单聚类入口 runSrc3，支持直接传入原始数据或已经备好行驶时间的输入。 */
#ifndef _DRT_SRC3_RUN_HPP_
#define _DRT_SRC3_RUN_HPP_

#include "host/convert.hpp"
#include "rr_build.hpp"
#include "search_run.hpp"
#include "rr_stream.hpp"

namespace drt_example {
  /* Stream a single explicit src3 cluster through the same fixed flow. */
  inline Output runSrc3(Queue &q, drt::Engine const &engine, Request const *reqs, u32 num,
                        drt::Cluster const &cluster,
                        std::vector<drt::src3::VehicleView> const &cars,
                        drt::src3::Round const &round, drt::src3::Bindings const &bind,
                        drt::src3::StreamLimits limits = {}) {
    auto state = drt::src3::snapshot(reqs, num, cars, round, bind);
    auto data = drt::src3::prepareCluster(state, nullptr, engine, reqs, cluster, cars, round, bind);
    if (!data.batch.cfg.nvehs)
      return {};
    RRStream stream(q, engine, limits);
    u32 const start = q.launches;
    try {
      auto const rr = stream.build(data);
      auto graph = runRRV(q, data.batch, rr.bitmap, nullptr, rr.travel);
      auto out = runBeamSearch(q, graph);
      out.controlBytes += graph.controlBytes;
      out.launches = q.launches - start;
      return out;
    } catch (...) {
      q.drain();
      throw;
    }
  }

  /* Compatibility for callers that already hold eager times.
   * Feed the existing in-order pipeline. The host never provides a
   * bitmap. Prepared owns the inputs until the final blocking read. */
  inline Output runSrc3(Queue &q, drt::src3::Prepared const &input) {
    auto const &b = input.batch;
    if (!b.rr.empty() || rrColumns(input.rr) != b.cfg.num)
      throw std::invalid_argument("src3 inconsistent RR inputs");
    if (!b.cfg.nvehs)
      return {};
    u32 const start = q.launches;
    try {
      auto const bitmap = enqueueRR(q, input.rr, b.Tk);
      auto out = runSearch(q, b, {}, bitmap);
      out.launches = q.launches - start;
      return out;
    } catch (...) {
      q.drain();
      throw;
    }
  }
}
#endif /* _DRT_SRC3_RUN_HPP_ */
