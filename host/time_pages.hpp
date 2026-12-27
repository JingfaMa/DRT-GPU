/* 当共享时间表超过容量时，按插入任务收集需要的有向路段，构建可复用的时间页。 */
#ifndef DRT_EXAMPLE_TIME_PAGES_HPP
#define DRT_EXAMPLE_TIME_PAGES_HPP

#include "opencl_queue.hpp"
#include "prepare.hpp"
#include "kernels/full.h"
#include <memory>
#include <functional>

namespace drt_example {
  /* A page holds one incoming arc plus the four directed candidate
   * links per parent stop and one vehicle-to-pickup arc per task.
   * Direct trip lengths stay in the immutable RequestState buffer. */
  struct TimePages {
    using Leg = std::function<void(u32, u32, void *)>;
    Leg leg;
    std::function<void()> flush;
    // Any failed callback must release pending destinations before
    // the transient page storage is discarded.
    std::function<void()> cancel;
    struct Pending {
      TimePages const &page;
      bool complete = false;
      void finish() { page.flush(); complete = true; }
      ~Pending() { if (!complete) page.cancel(); }
    };
    struct OD { u32 p, d; };
    std::vector<OD> requests;
    std::vector<drt_gpu::Vehicle> vehicles;
    std::vector<Stop> roots;

    u32 node(Stop const &e) const {
      auto const &r = requests.at(e.req);
      return e.kind == DRT_STOP_PICKUP ? r.p : r.d;
    }

    template<class At>
    void pack(u32 *out, u32 veh, u32 req, u32 size, At at) const {
      auto const &r = requests.at(req);
      u32 prev = vehicles.at(veh).node;
      leg(prev, r.p, out++);
      for (u32 k = 0; k < size; ++k) {
        u32 const s = at(k);
        leg(prev, s, out++);
        leg(s, r.p, out++);
        leg(r.p, s, out++);
        leg(s, r.d, out++);
        leg(r.d, s, out++);
        prev = s;
      }
    }

    void root(u32 *out, u32 veh, u32 req, Route r) const {
      pack(out, veh, req, r.sz, [&](u32 k) { return node(roots.at(size_t(r.first) + k)); });
    }

    void fast(Queue &q, cl_mem table, Batch const &b, u32 no, u32 rows,
              u32 base, u32 cols, u32 pitch) const {
      std::vector<u32> values(size_t(rows) * cols * pitch);
      Pending pending{*this};
      for (u32 i = 0; i < rows; ++i) {
        auto const route = vehicles.at(no + i).route;
        for (u32 j = 0; j < cols; ++j)
          root(values.data() + (size_t(i) * cols + j) * pitch, no + i, b.members.at(base + j), route);
      }
      pending.finish();
      q.writePage(table, values.data(), values.size() * sizeof(u32));
    }

    // The initial Full uses only CPU-owned stops. Subsequent layers
    // consume the compact edits produced by packSearch (search_pages.hpp).
    void first(Queue &q, cl_mem table, cl_mem tasks, u32 base, u32 num, u32 pitch) const {
      std::vector<FullTask> jobs(num);
      q.read(tasks, jobs.data(), size_t(num) * sizeof(FullTask), size_t(base) * sizeof(FullTask));
      std::vector<u32> values(size_t(num) * pitch);
      Pending pending{*this};
      u32 cursor = num;
      for (u32 i = 0; i < num; ++i) {
        auto const &x = jobs[i];
        if ((u64)x.parent.first + x.parent.sz > roots.size() || 2 + 5ull * x.parent.sz > pitch)
          throw std::runtime_error("Invalid page parent");
        values[i] = cursor;
        root(values.data() + cursor, x.veh, x.req, x.parent);
        cursor += 1 + 5 * x.parent.sz;
      }
      pending.finish();
      q.writePage(table, values.data(), size_t(cursor) * sizeof(u32));
    }
  };

  struct DeviceTimes {
    cl_mem table = nullptr;
    u64 count = 0;
    u32 nodes = 0;
    u64 work = UINT64_MAX; // count of directed values per dispatch
    std::shared_ptr<TimePages> pages;
    // Even if the endpoint block does not fit, the original-route
    // prefix can serve Fast and Full before Search reuses its buffer.
    bool rootResident = false;
    size_t searchBytes = 256 * 1024;
    u32 pitch(u32 m, bool root, bool fast = false) const {
      return pages && !(root && rootResident) ? narrow((fast ? 1 : 2) + 5ull * m) : 0;
    }
    u32 tasks(u32 m, bool root, bool fast = false) const {
      // Include direct times for the candidate and all existing stops.
      u64 n = work / (2 + 6ull * m);
      if (auto row = pitch(m, root, fast))
        n = std::min(n, std::min<u64>(count, UINT32_MAX) / row);
      if (!n) throw std::length_error("Time budget cannot hold one insertion");
      return (u32)std::min<u64>(n, UINT32_MAX);
    }
  };
}
#endif
