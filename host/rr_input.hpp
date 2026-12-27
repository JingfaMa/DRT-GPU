/* 为 RR 对照测试保留 72 字节的 src3 订单，并按 rr.cl 的顺序为订单对准备七项行驶时间。 */
#pragma once
#include "request.h"
#include <vector>
#include <stdexcept>

/* The RR program gets the original 72-byte records. Both implementations
 * share the same dense row-major input. Every record contains exactly
 * seven directed times in the order in rr.cl, lines 33--36. */
namespace drt::src3 {
  struct RRData {
    std::vector<::Request> requests;
    std::vector<u32> times;
    u32 n, Tk;
    u32 bytes() const { return n / 8 + (n % 8 != 0); }
  };

  template<class TravelTime>
  RRData makeRR(std::vector<::Request> const &pool, std::vector<u32> const &members,
                u32 Tk, TravelTime &time) {
    static_assert(sizeof(::Request)==72 && sizeof(::Event)==34);
    if (members.empty() || members.size() > UINT32_MAX / 7 ||
        members.size() > std::vector<u32>().max_size() / 7 / members.size())
      throw std::length_error("invalid src3 RR input");
    RRData data{{},{},(u32)members.size(),Tk};
    data.requests.reserve(data.n);
    std::vector<bool> seen(pool.size(), false);
    for (u32 row : members) {
      if (row >= pool.size() || seen[row])
        throw std::invalid_argument("src3 RR member");
      seen[row] = true;
      data.requests.push_back(pool[row]);
    }
    data.times.reserve(size_t(data.n) * data.n * 7);
    for (auto const &a : data.requests) for (auto const &b : data.requests) {
      if (&a == &b) {
        data.times.insert(data.times.end(), 7, UINT32_MAX);
        continue;
      }
      u32 const p = a.pickup.node, d = a.dropoff.node;
      u32 const q = b.pickup.node, e = b.dropoff.node;
      data.times.insert(data.times.end(), {time(p,q), time(p,d), time(q,d),
                                           time(q,e), time(d,q), time(d,e), time(e,d)});
    }
    return data;
  }
}
