/* 从订单池筛出待调度订单，调用 Engine::cluster，检查订单覆盖范围并逐个处理聚类。 */
#ifndef DRT_SRC3_CLUSTER_HPP
#define DRT_SRC3_CLUSTER_HPP

#include "convert.hpp"
#include <memory>
#include <limits>

namespace drt::src3 {
  using RoundClock = std::chrono::steady_clock;
  inline double msSince(RoundClock::time_point t) {
    return std::chrono::duration<double, std::milli>(RoundClock::now() - t).count();
  }

  struct ClusterStats {
    u32 pending = 0, clusters = 0, singletons = 0, largest = 0;
    u64 memberships = 0, pairs = 0;
    double clusterMs = 0, preparationMs = 0;
  };

  namespace detail {
    struct Release {
      u32 count;
      void operator()(Cluster *p) const noexcept { Engine::free(p, count); }
    };

    /* Guard the upstream dense grid before any float-to-u32 casts or
     * products. Use its initial extrema, also for negative coordinates. */
    inline void checkGrid(std::vector<Request> const &pending, f32 radius) {
      f32 x0 = std::numeric_limits<f32>::max(), y0 = x0;
      f32 x1 = std::numeric_limits<f32>::min(), y1 = x1;
      for (auto const &r : pending) {
        auto const &p = r.pickup;
        auto const &d = r.dropoff;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
            !std::isfinite(d.x) || !std::isfinite(d.y))
          throw std::invalid_argument("src3 non-finite request position");
        x0 = std::min(x0, f32(p.x));
        y0 = std::min(y0, f32(p.y));
        x1 = std::max(x1, f32(p.x));
        y1 = std::max(y1, f32(p.y));
      }
      auto cells = [radius](f32 lo, f32 hi) -> u64 {
        f32 const span = (hi - lo) / radius;
        if (!std::isfinite(span) || span >= INT32_MAX / 2 ||
            !std::isfinite(lo + radius * (std::ceil(span) + 1)))
          throw std::length_error("src3 cluster extent");
        return (u64)std::ceil(span) + 1;
      };
      // The original index adds the column to a row offset in f32.
      if (cells(x0, x1) * cells(y0, y1) >= (1u << 24))
        throw std::length_error("src3 grid exceeds exact f32 cell indexing");
    }
  }

  /* One round starts with the request pool, including any onboard or
   * committed requests. Only pending requests enter Engine::cluster.
   * Consume each prepared cluster before reusing the device buffers. */
  template<class Consume>
  ClusterStats forEachCluster(Engine &engine, Request const *reqs, u32 num,
                              std::vector<VehicleView> const &cars, Round const &round,
                              Bindings const &bind, f32 radius, Consume consume) {
    if (!std::isfinite(radius) || radius <= 0)
      throw std::invalid_argument("src3 cluster radius must be positive and finite");
    auto const begin = RoundClock::now();
    ClusterStats stats;
    auto state = snapshot(reqs, num, cars, round, bind);
    std::vector<Request> pending;
    pending.reserve(num);
    for (u32 i = 0; i < num; ++ i)
      if (state.pending(i))
        pending.push_back(reqs[i]);
    stats.pending = (u32)pending.size();
    if (pending.empty()) {
      stats.preparationMs = msSince(begin);
      return stats;
    }
    detail::checkGrid(pending, radius);
    auto const start = RoundClock::now();
    Cluster *raw = engine.cluster(pending.data(), stats.pending, radius, &stats.clusters);
    stats.clusterMs = msSince(start);
    std::unique_ptr<Cluster, detail::Release> holder(raw, detail::Release{stats.clusters});
    if (!raw || !stats.clusters)
      throw std::runtime_error("src3 failed to cluster pending requests");

    // Check coverage before submitting any work. Overlap between clusters
    // is meaningful. A repeated id inside one cluster is not.
    std::vector<u32> last(num, UINT32_MAX);
    u32 covered = 0;
    for (u32 j = 0; j < stats.clusters; ++ j) {
      auto const &c = raw[j];
      if (!c.ids || !c.sz || c.sz > c.msz || c.sz > stats.pending)
        throw std::runtime_error("src3 invalid cluster dimensions");
      stats.singletons += c.sz == 1;
      stats.largest = std::max(stats.largest, c.sz);
      stats.memberships += c.sz;
      stats.pairs += (u64)c.sz * (c.sz - 1);
      for (u32 k = 0; k < c.sz; ++ k) {
        u32 const r = state.index.at(c.ids[k]);
        if (!state.pending(r) || last[r] == j)
          throw std::runtime_error("src3 repeated or committed cluster member");
        covered += last[r] == UINT32_MAX;
        last[r] = j;
      }
    }
    if (covered != stats.pending)
      throw std::runtime_error("src3 incomplete order coverage");
    stats.preparationMs = msSince(begin) - stats.clusterMs;
    for (u32 j = 0; j < stats.clusters; ++ j) {
      auto const t = RoundClock::now();
      auto data = prepareCluster(state, nullptr, engine, reqs, raw[j], cars, round, bind);
      stats.preparationMs += msSince(t);
      consume(j, raw[j], data);
    }
    return stats;
  }
}
#endif /* DRT_SRC3_CLUSTER_HPP */
