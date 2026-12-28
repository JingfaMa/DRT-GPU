/* 单聚类与整轮调度共用 RR、Fast、Full、RR-V 和 Search，按聚类汇总路线与统计。 */
#ifndef DRT_CLUSTER_RUN_HPP
#define DRT_CLUSTER_RUN_HPP

#include "cluster.hpp"
#include "rr_build.hpp"
#include "rr_stream.hpp"
#include "search_run.hpp"

namespace drt {
  struct ClusterResult {
    std::vector<u32> ids;       // served bit j -> original request id
    std::vector<u32> fleetRows; // local vehicle index -> original fleet row
    u32 fast = 0, edges = 0, rrCalls = 0, rvCalls = 0;
    u32 fastBatches = 0, fullBatches = 0;
    Output proposals;           // Stop.req indexes the original request pool
  };

  struct RoundResult {
    ClusterStats cpu;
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
  using ClusterAudit = std::function<void(u32, Prepared const &,
                                          RRVGraph const &, Output const &)>;

  namespace detail {
    // Process the graph before the next cluster reuses its device buffers.
    template<class Consume>
    void runStreamed(Queue &q, RRStream &stream, Prepared &data, ClusterResult &r,
                     StageTimes *times, Consume consume) {
      auto const &b = data.batch;
      if (!b.rr.empty() || data.rr.cluster.size() != b.cfg.num)
        throw std::invalid_argument("inconsistent RR input");
      if (!b.cfg.nvehs)
        return;
      try {
        u32 const before = q.launches;
        auto const t = Clock::now();
        auto const buffers = stream.build(data);
        r.rrCalls = q.launches - before;
        if (times) {
          q.finish();
          times->rr += elapsedMs(t);
        }
        RRVTimings rv;
        auto const graph = runRRV(q, b, buffers.bitmap, times ? &rv : nullptr, buffers.travel);
        r.fast = graph.first.layer.num;
        r.edges = graph.edges;
        r.rvCalls = graph.launches;
        r.fastBatches = graph.fastBatches;
        r.fullBatches = graph.fullBatches;
        SearchTimings beam;
        auto const uploaded = q.uploadedBytes;
        r.proposals = runBeamSearch(q, graph, {}, times ? &beam : nullptr);
        if (graph.rr != buffers.bitmap || q.uploadedBytes - uploaded != r.proposals.pageUpload ||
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
        consume(graph);
      } catch (...) {
        q.drain(); // data owns the sources of nonblocking writes
        throw;
      }
    }
  }

  // A single cluster reports the cost of all stages in one Output.
  inline Output runCluster(Queue &q, Engine const &engine, Request const *reqs, u32 num,
                           Cluster const &cluster, std::vector<VehicleView> const &cars,
                           Round const &round, Bindings const &bind, StreamLimits limits = {}) {
    auto state = snapshot(reqs, num, cars, round, bind);
    auto data = prepareCluster(state, nullptr, engine, reqs, cluster, cars, round, bind);
    if (!data.batch.cfg.nvehs)
      return {};
    RRStream stream(q, engine, limits);
    ClusterResult r;
    u32 const start = q.launches;
    detail::runStreamed(q, stream, data, r, nullptr, [&](RRVGraph const &graph) {
      r.proposals.controlBytes += graph.controlBytes;
      r.proposals.launches = q.launches - start;
    });
    return std::move(r.proposals);
  }

  // An already materialized time table only needs the row-based RR builder.
  inline Output runCluster(Queue &q, Prepared const &input) {
    auto const &b = input.batch;
    if (!b.rr.empty() || rrColumns(input.rr) != b.cfg.num)
      throw std::invalid_argument("inconsistent RR inputs");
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

  // Keep one bounded routing cache for the round. Report launches per stage.
  inline RoundResult runClustered(Queue &q, Engine &engine, Request const *reqs, u32 num,
                                  std::vector<VehicleView> const &cars,
                                  Round const &round, Bindings const &bind,
                                  f32 radius, StageTimes *times = nullptr,
                                  ClusterAudit const &audit = {},
                                  StreamLimits limits = {}) {
    auto const start = Clock::now();
    if (times) *times = {};
    RoundResult out;
    RRStream stream(q, engine, limits);
    u64 diagnosticBytes = 0;
    out.cpu = forEachCluster(engine, reqs, num, cars, round, bind, radius,
      [&](u32 j, Cluster const &c, Prepared &data) {
        out.clusters.emplace_back();
        auto &r = out.clusters.back();
        r.ids.assign(c.ids, c.ids + c.sz);
        detail::runStreamed(q, stream, data, r, times, [&](RRVGraph const &graph) {
          out.pagedClusters += bool(graph.travel.pages);
          out.pageUpload += graph.pageUpload + r.proposals.pageUpload;
          out.pageRead += graph.pageRead + r.proposals.pageRead;
          if (audit) {
            auto const beforeAudit = q.uploadedBytes;
            audit(j, data, graph, r.proposals);
            diagnosticBytes += q.uploadedBytes - beforeAudit;
          }
        });
        r.fleetRows = std::move(data.fleetRows);
      });
    out.stream = stream.report();
    out.stream.uploaded -= diagnosticBytes;
    out.totalMs = elapsedMs(start);
    return out;
  }
}
#endif /* DRT_CLUSTER_RUN_HPP */
