/* 主流程的 RR 调度。分批查询和上传行驶时间，提交 buildRRWindow，把设备位图和可复用时间交给后续阶段。 */
#ifndef DRT_RR_STREAM_HPP
#define DRT_RR_STREAM_HPP

#include "host/rr_windows.hpp"
#include "rrv_run.hpp"
#include <memory>

namespace drt_example {
  struct StreamStats {
    u64 hostBytes = 0, scratchBytes = 0, tableBytes = 0, poolBytes = 0;
    u64 uploaded = 0, rrBytes = 0, prefixBytes = 0, calls = 0, legs = 0, hits = 0;
    u32 windows = 0, merged = 0, slices = 0, maxRows = 0;
    double routeMs = 0;
  };

  struct RRBuffers {
    cl_mem bitmap;
    DeviceTimes travel;
  };

  /* In-order queue. The last transfer event protects the host array
   * until DMA has consumed it. Device writes are ordered after the prior
   * reader. No clFinish per batch and no intermediate bitmap readback. */
  class RRStream {
    Queue &q;
    drt::src3::StreamLimits limits;
    std::shared_ptr<drt::src3::RouteWindow> router;
    std::unique_ptr<u32[]> host;
    size_t capacity = 0, next = 0;
    cl_event last = nullptr;
    std::vector<RRWindowRow> rows;
    StreamStats stats;
    u64 initial;
    bool failed = false;

    void wait() {
      if (last) {
        checkCL(clWaitForEvents(1, &last), "travel staging");
        clReleaseEvent(last);
        last = nullptr;
      }
    }

    u32 *space(size_t count) {
      if (count > capacity)
        throw std::length_error("travel staging overflow");
      if (count > capacity - next) {
        wait();
        next = 0;
      }
      return host.get() + next;
    }

    void transfer(cl_mem target, size_t count, u64 offset = 0) {
      if (!count)
        return;
      cl_event event = nullptr;
      q.write(target, host.get() + next, count * sizeof(u32), offset * sizeof(u32), &event);
      if (last)
        clReleaseEvent(last);
      last = event;
      next += count;
    }

    void direct(Batch &b) {
      auto add = [&](u32 i) {
        auto const &r = b.reqs.at(i);
        // direct is the first u32 of a packed RequestState.
        static_assert(offsetof(RequestState, direct) == 0);
        router->put(r.pickup.node, r.dropoff.node, &b.states[i]);
      };
      for (u32 i : b.members)
        add(i);
      for (auto const &v : b.vehs)
        for (u32 j = 0; j < v.route.sz; ++ j)
          add(b.stops.at(size_t(v.route.first) + j).req);
      router->flush();
    }

    void prefix(drt::src3::Prepared const &in, cl_mem table, std::vector<u32> const &keys) {
      size_t offset = 0, used = 0;
      u32 *dst = space(capacity);
      auto send = [&] {
        router->flush();
        transfer(table, used, offset);
        offset += used;
        used = 0;
      };
      drt::travelPrefix(in.plan, in.batch.vehs, [&](u32 a, u32 b) {
        if (used == capacity) {
          send();
          dst = space(capacity);
        }
        router->put(a, b, dst + used++);
      });
      router->flush();
      for (auto key : keys) {
        if (used == capacity) {
          send();
          dst = space(capacity);
        }
        dst[used++] = key;
      }
      send();
      if (offset != in.batch.travel.layout().pair + keys.size())
        throw std::logic_error("travel prefix size");
      stats.prefixBytes += offset * sizeof(u32);
    }

  public:
    RRStream(Queue &queue, drt::Engine const &engine, drt::src3::StreamLimits l = {})
      : q(queue), limits(l), router(std::make_shared<drt::src3::RouteWindow>(engine)), initial(q.uploadedBytes) {}
    RRStream(Queue &, drt::Engine &&, drt::src3::StreamLimits = {}) = delete;
    RRStream(RRStream const &) = delete;
    ~RRStream() {
      if (last) {
        clWaitForEvents(1, &last);
        clReleaseEvent(last);
      }
    }

    /* Consume the resulting graph before starting the next cluster.
     * 'in' owns its non-time inputs through runRRV's blocking read. */
    RRBuffers build(drt::src3::Prepared &in) {
      using namespace drt::src3;
      if (failed)
        throw std::logic_error("discard failed routing round");
      auto &b = in.batch;
      auto const &t = b.travel;
      u32 const n = b.cfg.num;
      if (!n || !b.cfg.nvehs || b.cfg.nvehs != b.vehs.size() || n != b.members.size() || n != in.rr.cluster.size() ||
          !b.rr.empty() || !in.rr.times.empty() || !t.times.empty() ||
          !t.forSearch || !t.groups || t.groups != in.plan.od.size() ||
          t.requests.size() != b.reqs.size() || b.states.size() != b.reqs.size())
        throw std::invalid_argument("invalid streaming cluster");
      u64 const pair = t.layout().pair;
      if (in.plan.arcs.size() != t.roots || t.vehicles != b.cfg.nvehs ||
          !in.plan.count ||
          in.plan.count != pair + 4ull * t.groups * (t.groups - 1) + in.plan.repeated)
        throw std::length_error("shared insertion table size or budget");
      // Each physical endpoint has one ID. The key map follows the
      // vehicle/committed prefix and is uploaded in the same write.
      std::unordered_map<u32, u32> ids;
      std::vector<u32> keys;
      keys.reserve(2ull * t.groups);
      for (auto const &od : in.plan.od)
        for (u32 node : {od.p, od.d})
          keys.push_back(ids.emplace(node, narrow(ids.size())).first->second);
      u64 const nodes = ids.size(), cells = nodes * (nodes - 1);
      u64 const limit = limits.tableBytes / sizeof(u32);
      bool const fits = pair + keys.size() <= limit && cells <= limit - pair - keys.size();
      DeviceTimes view;
      view.searchBytes = limits.searchBytes;
      view.work = limits.workBytes / sizeof(u32);
      view.nodes = fits ? (u32)nodes : 0;
      view.rootResident = pair <= limit;
      if (!fits) keys.clear();
      u64 const prefixCount = view.rootResident ? pair + keys.size() : 0;
      view.count = fits ? prefixCount + cells : std::max(prefixCount, std::min(limit, view.work));
      if (!fits) {
        auto page = std::make_shared<TimePages>();
        page->requests.reserve(b.reqs.size());
        for (auto const &r : b.reqs)
          page->requests.push_back({r.pickup.node, r.dropoff.node});
        page->vehicles = b.vehs;
        page->roots = b.stops; // also the starting point for CPU replay
        page->leg = [r=router](u32 a, u32 b, void *dst) { r->put(a, b, dst); };
        page->flush = [r=router] { r->flush(); };
        page->cancel = [r=router] { r->cancel(); };
        view.pages = std::move(page);
      }
      for (auto const &car : b.vehs)
        view.tasks(car.route.sz, true);
      if (limits.windowBytes < sizeof(u32))
        throw std::length_error("empty travel window");
      size_t const cap = limits.windowBytes / sizeof(u32);
      u64 const totalPairs = (u64)n * (n - 1);
      // Budget seven logical legs, copy only the five pair-specific ones.
      size_t const scratch = (size_t)std::min<u64>(cap / 7, totalPairs) * 5;
      size_t const need = std::max<size_t>(1, scratch + (size_t)std::min<u64>(cap - scratch, prefixCount));
      if (n > 1 && scratch / 5 < std::min(8u, n - 1))
        throw std::length_error("RR window too small for one bitmap byte");
      wait();
      next = 0;
      if (capacity < need) {
        host.reset();
        capacity = 0;
        host.reset(new u32[need]);
        capacity = need;
      }
      ++q.generation;
      auto table = q.reserve<u32>("rrv-times", view.count, limits.tableBytes);
      view.table = table;
      auto tmp = q.reserve<u32>("rr-window", scratch, limits.windowBytes);
      auto bitmap = q.reserve<u32>("rr-directed", (u64)n * searchWords(n));
      rows.clear();
      rows.reserve(n);
      std::vector<u32> copies(t.groups);
      for (u32 i : b.members) {
        auto const &r = t.requests.at(i);
        u32 const group = r.pu / 2;
        ++copies.at(group);
        rows.push_back({r.t, r.Wmax, r.Dmax, group, 0});
      }
      for (u32 g = 0; g < t.groups; ++ g)
        if (!copies[g] || (copies[g] > 1) != (g < in.plan.repeated))
          throw std::invalid_argument("inconsistent OD group");
      try {
        // Include the metadata upload in the staging event chain, also
        // for a singleton with no RR records of its own.
        auto const start = Clock::now();
        direct(b);
        for (u32 i = 0; i < n; ++ i)
          rows[i].direct = b.states[b.members[i]].direct;
        stats.routeMs += elapsedMs(start);
        auto requests = q.reserve<RRWindowRow>("rr-cluster", rows.size());
        q.write(requests, rows.data(), rows.size() * sizeof(RRWindowRow), 0, &last);
        if (view.rootResident) {
          auto const begin = Clock::now();
          prefix(in, table, keys);
          stats.routeMs += elapsedMs(begin);
        }
        windows(n, limits.windowBytes, [&](RRWindow w) {
          size_t const count = (size_t)w.pairs() * 5;
          auto *dst = space(count);
          auto const begin = Clock::now();
          fillRR(*router, b, w, dst);
          stats.routeMs += elapsedMs(begin);
          transfer(tmp, count);
          q.launch("buildRRWindow", size_t(searchWords(w.sz)) * 32, 32, w.rows,
                   requests, tmp, b.Tk, n, w.no, w.base, w.sz, bitmap, table, fits ? pair : u64(0), t.groups, view.nodes);
          stats.rrBytes += count * sizeof(u32);
          ++stats.windows;
          stats.merged += w.rows > 1;
          stats.slices += w.sz < n;
          stats.maxRows = std::max(stats.maxRows, w.rows);
        });
      } catch (...) {
        failed = true;
        q.drain();
        throw;
      }
      return {bitmap, view};
    }

    StreamStats report() const {
      auto out = stats;
      out.hostBytes = capacity * sizeof(u32);
      out.scratchBytes = q.bufferBytes("rr-window");
      out.tableBytes = q.bufferBytes("rrv-times");
      out.poolBytes = q.poolBytes();
      out.uploaded = q.uploadedBytes - initial;
      out.calls = router->calls;
      out.legs = router->legs;
      out.hits = router->hits;
      return out;
    }
  };
}
#endif
