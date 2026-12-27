/* 在有限缓存中合并重复的有向节点对查询，批量调用 CPU 路径服务并把结果写到对应位置。 */
#ifndef DRT_SRC3_ROUTE_WINDOW_HPP
#define DRT_SRC3_ROUTE_WINDOW_HPP

#include "routing.hpp"
#include <cstring>

namespace drt::src3 {
  /* One fixed-size memo per round. A collision merely causes a later
   * re-query. Never retain the union of all pairs in overlapping clusters. */
  class RouteWindow {
    static constexpr u32 slots = 4096, width = 256;
    struct Entry { u32 a, b, time, pending; };
    struct Target { void *address; u32 index; };
    Entry memo[slots]{};
    Target targets[width];
    u32 from[width], to[width], result[width], used = 0, count = 0;
    Engine engine; /* own the three function pointers, not the road network */

    Entry &entry(u32 a, u32 b) {
      return memo[((a * 2654435761u) ^ (b * 2246822519u)) >> 20];
    }

  public:
    u64 calls = 0, legs = 0, hits = 0;
    explicit RouteWindow(Engine const &e) : engine(e) {}
    RouteWindow(Engine &&) = delete;

    /* Destination can be an unaligned, packed RequestState. It must
     * remain live until flush. Abort this round on a callback failure. */
    void put(u32 a, u32 b, void *dst) {
      if (a == b) {
        std::memset(dst, 0, sizeof(u32));
        return;
      }
      auto &m = entry(a, b);
      if (a != m.a || b != m.b) {
        m = {a, b, DRT_TIME_MISSING, count};
        from[count] = a;
        to[count++] = b;
      } else if (m.time != DRT_TIME_MISSING) {
        ++ hits;
        std::memcpy(dst, &m.time, sizeof(u32));
        return;
      } else
        ++ hits;
      targets[used++] = {dst, m.pending};
      if (used == width)
        flush();
    }

    // An incomplete callback may leave pointers to a short-lived page.
    // Invalidate pending memo entries as well as their destinations.
    void cancel() noexcept {
      if (used) std::memset(memo, 0, sizeof(memo));
      used = count = 0;
    }

    void flush() {
      if (!count)
        return;
      legs += count;
      std::fill_n(result, count, DRT_TIME_MISSING);
      if (engine.timeP) {
        ++ calls;
        if (engine.timeP(result, from, to, count) != count)
          throw std::runtime_error("src3 incomplete timeP");
      } else if (engine.timeM) {
        for (u32 i = 0, j; i < count; i = j) {
          for (j = i + 1; j < count && from[j] == from[i]; ++ j) {}
          ++ calls;
          if (engine.timeM(result + i, from[i], to + i, j - i) != j - i)
            throw std::runtime_error("src3 incomplete timeM");
        }
      } else {
        calls += count;
        for (u32 i = 0; i < count; ++ i)
          result[i] = single(engine, from[i], to[i]);
      }
      for (u32 i = 0; i < count; ++ i)
        entry(from[i], to[i]) = {from[i], to[i], seconds(result[i]), 0};
      for (u32 i = 0; i < used; ++ i)
        std::memcpy(targets[i].address, result + targets[i].index, sizeof(u32));
      used = count = 0;
    }
  };
}
#endif
