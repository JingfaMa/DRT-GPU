/* 按源订单和目标区间划分 RR 任务，在内存预算内合并多行或切分单行，准备本批所需的时间。 */
#ifndef DRT_SRC3_RR_WINDOWS_HPP
#define DRT_SRC3_RR_WINDOWS_HPP

#include "route_window.hpp"

namespace drt::src3 {
  /* Per-buffer limits in bytes. The resident insertion table is shared
   * across all depths. Its limit is independent of RR staging. */
  struct StreamLimits {
    size_t windowBytes = 128 * 1024;
    size_t tableBytes = 128 * 1024; /* device time cache or reusable page */
    size_t workBytes = 128 * 1024;  /* worst-case directed legs per launch */
    size_t searchBytes = 256 * 1024; /* Search candidate workspace, depth >= 2 */
  };

  struct RRWindow {
    u32 no, rows, base, sz;
    u64 pairs() const {
      u32 const lo = std::max(no, base), hi = std::min(no + rows, base + sz);
      return (u64)rows * sz - (hi > lo ? hi - lo : 0);
    }
  };

  /* First split by source, then by target interval. Combine consecutive
   * sources sharing an interval in the Y dimension. Non-final intervals
   * are byte aligned, and normally own complete u32 bitmap words. */
  template<class Submit>
  void windows(u32 n, size_t bytes, Submit submit) {
    if (!n)
      throw std::invalid_argument("empty RR window");
    u64 const limit = bytes / (7 * sizeof(u32));
    if (limit < std::min(8u, n - 1))
      throw std::length_error("RR window too small for one bitmap byte");
    u32 const span = limit >= n - 1 ? n :
                     limit >= 32 ? (u32)(limit / 32 * 32) : limit >= 16 ? 16 : 8;
    for (u32 base = 0; base < n;) {
      u32 const sz = std::min(span, n - base);
      u32 const stride = sz == n ? std::max(1u, n - 1) : sz;
      u32 const block = (u32)std::max<u64>(1, std::min<u64>(n, limit / stride));
      for (u32 no = 0; no < n;) {
        u32 const rows = std::min(block, n - no);
        submit(RRWindow{no, rows, base, sz});
        no += rows;
      }
      base += sz;
    }
  }

  /* Preserve rr.cl order after omitting the two direct legs. Exclude the diagonal. Direct times already exist
   * in the states shared with Fast and all Full calls. */
  inline void fillRR(RouteWindow &router, drt_example::Batch const &b,
                     RRWindow w, u32 *out) {
    for (u32 i = w.no; i < w.no + w.rows; ++ i) {
      u32 const ai = b.members[i];
      auto const &a = b.reqs[ai];
      u32 const p = a.pickup.node, d = a.dropoff.node;
      for (u32 j = w.base; j < w.base + w.sz; ++ j) {
        if (i == j)
          continue;
        u32 const bi = b.members[j];
        auto const &other = b.reqs[bi];
        u32 const q = other.pickup.node, e = other.dropoff.node;
        router.put(p, q, out);
        router.put(q, d, out + 1);
        router.put(d, q, out + 2);
        router.put(d, e, out + 3);
        router.put(e, d, out + 4);
        out += 5;
      }
    }
    router.flush();
  }
}
#endif
