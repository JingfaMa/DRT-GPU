/* 适配 Engine 的三种行驶时间回调，预取直达和跨订单路段，并检查返回数量及缺失值。 */
#ifndef _DRT_SRC3_ROUTING_HPP_
#define _DRT_SRC3_ROUTING_HPP_

#include "types.hpp"
#include <unordered_set>

namespace drt::src3 {

  /* Eager conversion finishes all callbacks at preparation time. The
   * streaming runner needs the snapshot through the final Search layer.
   * No callback pointer reaches the GPU. */
  inline u32 seconds(u32 value) {
    if (value == DRT_TIME_MISSING)
      throw std::runtime_error("src3 missing travel time");
    return value; /* -1u denotes a known unreachable road */
  }

  inline u32 single(Engine const &engine, u32 from, u32 to) {
    if (engine.timeS)
      return seconds(engine.timeS(from, to));
    u32 result = DRT_TIME_MISSING;
    if (!engine.timeM && !engine.timeP)
      throw std::invalid_argument("src3 missing routing callback");
    u32 const count = engine.timeM ? engine.timeM(&result, from, &to, 1)
                                   : engine.timeP(&result, &from, &to, 1);
    if (count != 1)
      throw std::runtime_error("src3 incomplete single route");
    return seconds(result);
  }

  /* timeP serves the distinct direct journeys. timeM supplies the
   * other pickup-to-endpoint legs of RR. All remaining misses use
   * single(). Never consume an unwritten suffix of a callback result. */
  inline void prefetch(Engine const &engine, TimeCache &cache,
                       std::vector<drt_gpu::Request> const &reqs,
                       std::vector<u32> const &members) {
    if (members.size() < 2 || (!engine.timeP && !engine.timeM))
      return;
    std::vector<u32> from, to, result;
    std::unordered_set<u64> pairs;
    std::unordered_set<u32> origins, ends;
    for (u32 i : members) {
      auto const &r = reqs.at(i);
      u32 const p = r.pickup.node, d = r.dropoff.node;
      if (engine.timeP && !cache.contains(p, d) && pairs.insert(((u64)p << 32) | d).second) {
        from.push_back(p);
        to.push_back(d);
      }
      if (engine.timeM) {
        origins.insert(p);
        ends.insert(p);
        ends.insert(d);
      }
    }
    if (!from.empty()) {
      result.assign(from.size(), DRT_TIME_MISSING);
      if (engine.timeP(result.data(), from.data(), to.data(), (u32)from.size()) != from.size())
        throw std::runtime_error("src3 incomplete timeP");
      for (size_t i = 0; i < result.size(); ++ i)
        cache.importLeg(from[i], to[i], seconds(result[i]));
    }
    for (u32 p : origins) {
      to.clear();
      for (u32 d : ends)
        if (!cache.contains(p, d))
          to.push_back(d);
      if (to.empty())
        continue;
      if (to.size() > UINT32_MAX)
        throw std::length_error("src3 timeM size");
      result.assign(to.size(), DRT_TIME_MISSING);
      if (engine.timeM(result.data(), p, to.data(), (u32)to.size()) != to.size())
        throw std::runtime_error("src3 incomplete timeM");
      for (size_t i = 0; i < result.size(); ++ i)
        cache.importLeg(p, to[i], seconds(result[i]));
    }
  }
}
#endif /* _DRT_SRC3_ROUTING_HPP_ */
