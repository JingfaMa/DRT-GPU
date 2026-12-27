/* 整轮入口 runClustered，串联聚类、RR、Fast、Full、RR-V 与 Search，汇总每个聚类的路线和统计。 */
#ifndef DRT_CLUSTER_RUN_HPP
#define DRT_CLUSTER_RUN_HPP

#include "host/cluster.hpp"
#include "src3_run.hpp"

namespace drt_example {
  struct ClusterResult {
    std::vector<u32> ids;       // served bit j -> original request id
    std::vector<u32> fleetRows; // local vehicle index -> original fleet row
    u32 fast = 0, edges = 0, rrCalls = 0, rvCalls = 0;
    u32 fastBatches = 0, fullBatches = 0;
    Output proposals;           // Stop.req indexes the original request pool
  };

  struct RoundResult {
    drt::src3::ClusterStats cpu;
    StreamStats stream;
    std::vector<ClusterResult> clusters;
    double totalMs = 0;
    u64 pageUpload = 0, pageRead = 0;
    u32 pagedClusters = 0;
  };

  /* Optional diagnostic fences only. All numbers sum over all clusters.
   * rvOther excludes input upload, Fast and the FIRST Full.
   * search includes every subsequent Full and the final readback. */
  struct StageTimes {
    double rr = 0, upload = 0, fast = 0, full = 0, rvOther = 0, search = 0;
    double expand = 0, deeperFull = 0, unique = 0, top = 0, read = 0;
  };

  // Optional audit before the next cluster reuses this graph's buffers.
  using ClusterAudit = std::function<void(u32, drt::src3::Prepared const &,
                                          RRVGraph const &, Output const &)>;

  inline RoundResult runClustered(Queue &q, drt::Engine &engine, Request const *reqs, u32 num,
                                  std::vector<drt::src3::VehicleView> const &cars,
                                  drt::src3::Round const &round, drt::src3::Bindings const &bind,
                                  f32 radius, StageTimes *times = nullptr,
                                  ClusterAudit const &audit = {},
                                  drt::src3::StreamLimits limits = {}) {
    auto const start = Clock::now();
    if (times) *times = {};
    RoundResult out;
    RRStream stream(q, engine, limits);
    u64 diagnosticBytes = 0;
    out.cpu = drt::src3::forEachCluster(engine, reqs, num, cars, round, bind, radius,
      [&](u32 j, drt::Cluster const &c, drt::src3::Prepared &data) {
        out.clusters.emplace_back();
        auto &r = out.clusters.back();
        r.ids.assign(c.ids, c.ids + c.sz);
        r.fleetRows = data.fleetRows;
        auto const &b = data.batch;
        if (!b.rr.empty() || data.rr.cluster.size() != b.cfg.num)
          throw std::invalid_argument("src3 inconsistent RR input");
        if (!b.cfg.nvehs)
          return;
        try {
          u32 const before = q.launches;
          auto const t = Clock::now();
          auto const buffers = stream.build(data);
          auto const bitmap = buffers.bitmap;
          r.rrCalls = q.launches - before;
          if (times) {
            q.finish();
            times->rr += elapsedMs(t);
          }
          RRVTimings rv;
          auto const graph = runRRV(q, b, bitmap, times ? &rv : nullptr, buffers.travel);
          r.fast = graph.first.layer.num;
          r.edges = graph.edges;
          r.rvCalls = graph.launches;
          r.fastBatches = graph.fastBatches;
          r.fullBatches = graph.fullBatches;
          out.pagedClusters += bool(graph.travel.pages);
          SearchTimings beam;
          auto const uploaded = q.uploadedBytes;
          r.proposals = runBeamSearch(q, graph, {}, times ? &beam : nullptr);
          out.pageUpload += graph.pageUpload + r.proposals.pageUpload;
          out.pageRead += graph.pageRead + r.proposals.pageRead;
          if (graph.rr != bitmap || q.uploadedBytes - uploaded != r.proposals.pageUpload ||
              (!graph.travel.pages && (r.proposals.pageRead || r.proposals.pageUpload)))
            throw std::logic_error("Device RR was not retained");
          if (times) {
            times->upload += rv.upload;
            times->fast += rv.fast;
            times->full += rv.full;
            times->rvOther += graph.buildMs - rv.upload - rv.fast - rv.full;
            times->search += r.proposals.beamMs;
            times->expand += beam.expand;
            times->deeperFull += beam.full;
            times->unique += beam.dedup;
            times->top += beam.top;
            times->read += beam.read;
          }
          if (audit) {
            auto const beforeAudit = q.uploadedBytes;
            audit(j, data, graph, r.proposals);
            diagnosticBytes += q.uploadedBytes - beforeAudit;
          }
        } catch (...) {
          q.drain(); // data owns the sources of nonblocking writes
          throw;
        }
      });
    out.stream = stream.report();
    out.stream.uploaded -= diagnosticBytes;
    out.totalMs = elapsedMs(start);
    return out;
  }
}
#endif /* DRT_CLUSTER_RUN_HPP */
