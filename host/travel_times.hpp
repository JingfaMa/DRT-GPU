/* 按聚类列号组织订单，合并重复起终点，规划或填充车辆、已有停靠点及订单之间的共享时间表。 */
#ifndef _DRT_TRAVEL_TIMES_HPP_
#define _DRT_TRAVEL_TIMES_HPP_

#include "gpu/request.h"
#include "kernels/travel.h"
#include <array>
#include <functional>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace drt {

/* Engine::cluster stores Request.id. Search and Stop.req index reqs[].
 * Keep the cluster's column order exactly as supplied by the caller.
 */
inline std::vector<u32> clusterMembers(std::vector<drt_gpu::Request> const &reqs,
                                      u32 const *ids, u32 const count)
{
  if ((!ids && count) || reqs.size() > UINT32_MAX)
    throw std::invalid_argument("Invalid cluster input");
  std::unordered_map<u32, u32> indices;
  for (u32 i = 0; i < reqs.size(); ++ i) {
    u32 const id = reqs[i].id;
    if (!indices.emplace(id, i).second)
      throw std::invalid_argument("Ambiguous request id");
  }
  std::vector<u32> members;
  members.reserve(count);
  for (u32 i = 0; i < count; ++ i) {
    auto const it = indices.find(ids[i]);
    if (it == indices.end())
      throw std::invalid_argument("Unknown or repeated cluster id");
    members.push_back(it->second);
    indices.erase(it);
  }
  return members;
}

/* One cache per routing snapshot. Its key is directed: a->b != b->a.
 * The caller supplies CPU routing in seconds, or preloads RR records.
 */
class TimeCache {
public:
  using Router = std::function<u32(u32, u32)>;
  using RR = std::array<u32, 7>;

  explicit TimeCache(Router route = {}) : route_(std::move(route)) {}

  u32 get(u32 const a, u32 const b) {
    if (a == b)
      return 0;
    u64 const k = key(a, b);
    auto const it = seconds_.find(k);
    if (it != seconds_.end())
      return it->second;
    u32 const t = route_ ? route_(a, b) : DRT_TIME_MISSING;
    seconds_.emplace(k, t);
    return t;
  }

  /* CPU bulk routes and individual queries use the same directed key. */
  bool contains(u32 a, u32 b) const {
    return a == b || seconds_.count(key(a, b));
  }

  void importLeg(u32 a, u32 b, u32 t) {
    if (t == DRT_TIME_MISSING || (a == b && t))
      throw std::invalid_argument("Invalid routed time");
    auto const entry = seconds_.emplace(key(a, b), t);
    if (!entry.second && entry.first->second != t)
      throw std::invalid_argument("Conflicting routed time");
  }

  /* Import times + i*7 while the original RR input is still available.
   * A missing entry may be filled later. Unreachable is a real result.
   */
  void importRR(drt_gpu::Request const &a, drt_gpu::Request const &b, u32 const *times) {
    if (!times)
      throw std::invalid_argument("Null RR record");
    auto const legs = rrLegs(a, b);
    for (unsigned i = 0; i < legs.size(); ++ i) {
      auto const [x, y] = legs[i];
      u32 const t = times[i];
      if (t == DRT_TIME_MISSING)
        continue;
      if (x == y && t != 0)
        throw std::invalid_argument("Nonzero travel time to the same node");
      auto const it = seconds_.find(key(x, y));
      if (it != seconds_.end() && it->second != DRT_TIME_MISSING && it->second != t)
        throw std::invalid_argument("Inconsistent RR times in one snapshot");
      for (unsigned j = 0; j < i; ++ j)
        if (legs[j] == legs[i] && times[j] != DRT_TIME_MISSING && times[j] != t)
          throw std::invalid_argument("Conflicting entries in RR record");
    }
    for (unsigned i = 0; i < legs.size(); ++ i)
      if (times[i] != DRT_TIME_MISSING)
        seconds_[key(legs[i].first, legs[i].second)] = times[i];
  }

  /* RR understands -1u (unreachable), but has no missing-data flag. */
  RR rrTimes(drt_gpu::Request const &a, drt_gpu::Request const &b) {
    RR times;
    auto const legs = rrLegs(a, b);
    for (unsigned i = 0; i < legs.size(); ++ i) {
      times[i] = get(legs[i].first, legs[i].second);
      if (times[i] == DRT_TIME_MISSING)
        throw std::runtime_error("Incomplete RR times");
    }
    return times;
  }

private:
  Router route_;
  std::unordered_map<u64, u32> seconds_;
  static u64 key(u32 a, u32 b) { return ((u64)a << 32) | b; }
  static std::array<std::pair<u32, u32>, 7> rrLegs(drt_gpu::Request const &a, drt_gpu::Request const &b) {
    u32 const p = a.pickup.node, d = a.dropoff.node;
    u32 const q = b.pickup.node, e = b.dropoff.node;
    return {{{p,q}, {q,d}, {d,e}, {q,e}, {e,d}, {p,d}, {d,q}}};
  }
};

struct PackedTimes {
  std::vector<InsertionRequest> requests; /* parallel to reqs */
  std::vector<u32> times; /* vehicle, route, stop/OD, OD/OD */
  u32 groups = 0, roots = 0, vehicles = 0;
  bool forSearch = false;
  TimeLayout layout() const { return timeLayout(vehicles, roots, groups); }
};

/* Only OD and existing-route metadata. No pair-sized allocation. */
struct TravelPlan {
  struct Group { u32 p, d, count; };
  struct Arc { u32 from, to; };
  std::vector<Group> od;
  std::vector<Arc> arcs;
  u32 repeated = 0;
  u64 count = 0; /* number of u32 in the final device table */
};

/* Group equal (pickup node, dropoff node) pairs only for travel times.
 * Time windows, party sizes, RR bits and search identities stay separate.
 * Pass forSearch=false to omit all inter-candidate legs for Fast or a
 * single Full insertion against the original vehicles.
 */
inline PackedTimes planTimes(TravelPlan &plan, std::vector<drt_gpu::Vehicle> const &vehs,
                                std::vector<drt_gpu::Request> const &reqs,
                                std::vector<Stop> const &stops,
                                std::vector<u32> const &members, bool forSearch = true)
{
  if (vehs.size() > UINT32_MAX || reqs.size() > UINT32_MAX ||
      stops.size() > UINT32_MAX || members.size() > UINT32_MAX)
    throw std::length_error("Travel input exceeds 32-bit indices");
  PackedTimes out;
  out.vehicles = (u32)vehs.size();
  u64 roots = 0;
  for (auto const &v : vehs) {
    if ((u64)v.route.first + v.route.sz > stops.size())
      throw std::invalid_argument("Invalid vehicle route");
    roots += v.route.sz;
  }
  if (roots > UINT32_MAX)
    throw std::length_error("Too many original stops");
  out.roots = (u32)roots;
  out.forSearch = forSearch;
  out.requests.reserve(reqs.size());
  for (auto const &r : reqs)
    out.requests.push_back({DRT_NO_KEY, DRT_NO_KEY, r.pickup.q, r.pickup.t,
                            r.pickup.Wmax, r.dropoff.Dmax});

  plan = {};
  using Group = TravelPlan::Group;
  auto &od = plan.od;
  std::unordered_map<u64, u32> index;
  for (u32 r : members) {
    if (r >= reqs.size() || out.requests[r].pu != DRT_NO_KEY)
      throw std::invalid_argument("Unknown or duplicate cluster member");
    u32 const p = reqs[r].pickup.node, d = reqs[r].dropoff.node;
    auto [it, fresh] = index.emplace(((u64)p << 32) | d, (u32)od.size());
    if (fresh)
      od.push_back({p, d, 0});
    out.requests[r].pu = it->second;
    ++ od[it->second].count;
  }
  u32 const n = out.groups = (u32)od.size();
  if (2ull * n + out.roots > DRT_NO_KEY)
    throw std::length_error("Too many stop keys");

  /* Repeated groups first: only they need a same-group pair record. */
  std::vector<u32> remap(n);
  std::vector<Group> sorted;
  for (auto repeat : {true, false})
    for (u32 i = 0; i < n; ++ i)
      if ((od[i].count > 1) == repeat) {
        remap[i] = (u32)sorted.size();
        sorted.push_back(od[i]);
      }
  od.swap(sorted);
  auto &repeated = plan.repeated;
  while (repeated < n && od[repeated].count > 1)
    ++ repeated;
  for (u32 r : members) {
    u32 const pu = remap[out.requests[r].pu] * 2;
    out.requests[r].pu = pu;
    out.requests[r].drop = pu + 1;
  }

  /* Check products before forming offsets, including on 32-bit hosts. */
  u64 const limit = out.times.max_size();
  u64 const rows = (u64)out.vehicles * n + out.roots;
  u64 const links = (u64)out.roots * n;
  u64 const pairs = forSearch && n ? (u64)n * (n - 1) : 0;
  u64 const reverse = forSearch ? repeated : 0;
  if (rows + reverse > limit || links > (limit - rows - reverse) / 4 ||
      pairs > (limit - rows - reverse - 4 * links) / 4)
    throw std::length_error("Travel buffer size");
  TimeLayout const t = out.layout();
  plan.count = t.pair + 4 * pairs + reverse;
  plan.arcs.reserve(out.roots);
  u32 slot = 0;
  for (u32 v = 0; v < out.vehicles; ++ v) {
    auto const &car = vehs[v];

    u32 prev = car.node;
    for (u32 k = 0; k < car.route.sz; ++ k) {
      u32 const i = slot ++;
      auto const e = stops[car.route.first + k];
      if (e.req >= reqs.size() || e.kind > DRT_STOP_DROPOFF)
        throw std::invalid_argument("Invalid committed stop");
      auto &key = out.requests[e.req];
      auto const &r = reqs[e.req];
      bool const pickup = e.kind == DRT_STOP_PICKUP;
      if ((pickup ? key.pu : key.drop) != DRT_NO_KEY)
        throw std::invalid_argument("Repeated event or committed cluster member");
      (pickup ? key.pu : key.drop) = 2 * n + i;
      u32 const s = pickup ? r.pickup.node : r.dropoff.node;
      plan.arcs.push_back({prev, s});
      prev = s;
    }
  }
  return out;
}

/* Emit the first three blocks in device order, without staging a matrix.
 * Each call supplies one directed leg, including zero-length legs. */
template<class Emit>
inline void travelPrefix(TravelPlan const &plan, std::vector<drt_gpu::Vehicle> const &vehs,
                         Emit emit) {
  for (auto const &car : vehs)
    for (auto const &g : plan.od)
      emit(car.node, g.p);
  for (auto const &arc : plan.arcs)
    emit(arc.from, arc.to);
  for (auto const &arc : plan.arcs)
    for (auto const &g : plan.od) {
      emit(arc.to, g.p);
      emit(g.p, arc.to);
      emit(arc.to, g.d);
      emit(g.d, arc.to);
    }
}

/* Eager CPU reference for standalone insertions and regression tests. */
inline PackedTimes prepareTimes(TimeCache &cache, std::vector<drt_gpu::Vehicle> const &vehs,
                                std::vector<drt_gpu::Request> const &reqs,
                                std::vector<Stop> const &stops,
                                std::vector<u32> const &members, bool forSearch = true) {
  TravelPlan plan;
  auto out = planTimes(plan, vehs, reqs, stops, members, forSearch);
  auto const &od = plan.od;
  u32 const n = out.groups, repeated = plan.repeated;
  TimeLayout const t = out.layout();
  out.times.reserve(plan.count);
  travelPrefix(plan, vehs, [&](u32 a, u32 b) { out.times.push_back(cache.get(a, b)); });
  out.times.resize(plan.count, DRT_TIME_MISSING);
  if (forSearch)
    for (u32 a = 0; a < n; ++ a)
      for (u32 b = 0; b < n; ++ b) {
        if (a == b) {
          if (a < repeated)
            out.times[t.pair + timeReverse(n, a)] = cache.get(od[a].d, od[a].p);
          continue;
        }
        u64 const at = t.pair + timePair(n, a, b) * 4;
        out.times[at    ] = cache.get(od[a].p, od[b].p);
        out.times[at + 1] = cache.get(od[a].p, od[b].d);
        out.times[at + 2] = cache.get(od[a].d, od[b].p);
        out.times[at + 3] = cache.get(od[a].d, od[b].d);
      }
  return out;
}
} /* namespace drt */
#endif /* _DRT_TRAVEL_TIMES_HPP_ */
