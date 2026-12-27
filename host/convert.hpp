/* 校验原始订单与车辆事件，把业务 ID 映射为数组下标，展开已有路线并为每个聚类准备 GPU 输入。 */
#ifndef _DRT_SRC3_CONVERT_HPP_
#define _DRT_SRC3_CONVERT_HPP_

#include "types.hpp"
#include "routing.hpp"
#include <cstring>
#include <chrono>
#include <string>
#include <numeric>

namespace drt::src3 {
  namespace detail {
    inline u32 timeValue(u32 value, u32 unset) {
      if (value == unset)
        return DRT_TIME_NONE;
      if (value == DRT_TIME_NONE)
        throw std::invalid_argument("src3 invalid timestamp");
      return value;
    }

    inline u32 mergeTime(u32 value, u32 event) {
      if (event == DRT_TIME_NONE)
        return value;
      if (value != DRT_TIME_NONE && value != event)
        throw std::invalid_argument("src3 conflicting event timestamp");
      return event;
    }

    /* Check only the requests participating in this cluster or fleet.
     * The current kernels take a single horizon and exact rational.
     * Reject different effective limits before any routing or upload. */
    inline void checkRequest(Request const &r, Bindings const &bind,
                             drt_example::Batch &b) {
      auto const &p = r.pickup;
      auto const &d = r.dropoff;
      if (p.kind != Event::PICKUP || d.kind != Event::DROPOFF || !p.q ||
          p.q != d.q || d.pickup != p.node || p.t_requested == DRT_TIME_NONE)
        throw std::invalid_argument("src3 invalid request " + std::to_string(r.id));
      Limits lim{};
      if (!bind.limits || !bind.limits(bind.context, r, &lim) ||
          lim.T_max == DRT_TIME_NONE || !lim.phi_num || !lim.phi_den)
        throw std::invalid_argument("src3 unresolved limits for " + std::to_string(r.id));
      u32 const divisor = std::gcd(lim.phi_num, lim.phi_den);
      lim.phi_num /= divisor;
      lim.phi_den /= divisor;
      if (p.T_max != lim.T_max || d.T_max != lim.T_max ||
          d.varphi_max != (f32)((double)lim.phi_num / lim.phi_den) ||
          (b.phiDen && (b.Tmax != lim.T_max || b.phiNum != lim.phi_num ||
                        b.phiDen != lim.phi_den)))
        throw std::invalid_argument("src3 inconsistent T_max or varphi_max for " +
                                    std::to_string(r.id));
      b.Tmax = lim.T_max;
      b.phiNum = lim.phi_num;
      b.phiDen = lim.phi_den;
    }

    struct Visit {
      u32 vehicle = UINT32_MAX;
      bool pickup = false, dropoff = false;
    };

    inline drt_gpu::Vehicle flatten(VehicleView const &view, u32 row, Bindings const &bind,
                                    Request const *reqs, std::unordered_map<u32,u32> const &index,
                                    std::vector<Visit> &visits, drt_example::Batch &b) {
      if (!view.data || view.bytes < sizeof(Vehicle))
        throw std::invalid_argument("src3 truncated vehicle header");
      Vehicle v;
      std::memcpy(&v, view.data, sizeof(v));
      if (v.sz > v.msz || v.sz > (view.bytes - sizeof(v)) / sizeof(Event) ||
          v.load > v.cap || b.stops.size() > UINT32_MAX - v.sz)
        throw std::invalid_argument("src3 invalid vehicle or event count");
      u32 ready = DRT_TIME_NONE;
      if (!bind.ready || !bind.ready(bind.context, v, &ready) || ready == DRT_TIME_NONE)
        throw std::invalid_argument("src3 unresolved ready time for " + std::to_string(v.id));

      u32 const first = (u32)b.stops.size();
      auto const seq = (u8 const *)view.data + sizeof(v);
      u32 load = v.load;
      for (u32 j = 0; j < v.sz; ++ j) {
        Event e;
        std::memcpy(&e, seq + (size_t)j * sizeof(e), sizeof(e));
        u32 id = 0;
        if (!bind.eventId || !bind.eventId(bind.context, v.id, j, e, &id))
          throw std::invalid_argument("src3 unresolved event id for vehicle " +
                                      std::to_string(v.id) + " slot " + std::to_string(j));
        auto const it = index.find(id);
        if (it == index.end() || (e.kind != Event::PICKUP && e.kind != Event::DROPOFF))
          throw std::invalid_argument("src3 unknown request or event kind");
        u32 const i = it->second;
        auto const &r = reqs[i];
        auto &seen = visits[i];
        auto &state = b.states[i];
        if (seen.dropoff || (seen.pickup && seen.vehicle != row))
          throw std::invalid_argument("src3 duplicate or misassigned event");
        if (!seen.pickup)
          checkRequest(r, bind, b);
        seen.vehicle = row;
        bool const pickup = e.kind == Event::PICKUP;
        auto const &source = pickup ? r.pickup : r.dropoff;
        if (e.node != source.node || e.q != source.q || e.T_max != source.T_max)
          throw std::invalid_argument("src3 event and request disagree");
        if (pickup) {
          if (seen.pickup || state.actual_pickup != DRT_TIME_NONE ||
              e.q > v.cap - load || e.t_requested != source.t_requested ||
              e.W_max != source.W_max)
            throw std::invalid_argument("src3 invalid committed pickup");
          state.latest_pickup = mergeTime(state.latest_pickup, timeValue(e.t_latest, bind.unset));
          seen.pickup = true;
          load += e.q;
        } else {
          state.actual_pickup = mergeTime(state.actual_pickup, timeValue(e.t_actual, bind.unset));
          bool const onboard = state.actual_pickup != DRT_TIME_NONE;
          if (onboard == seen.pickup || (onboard && state.actual_pickup > b.Tk) ||
              e.q > load || e.pickup != r.pickup.node || e.D_max != source.D_max ||
              e.varphi_max != source.varphi_max)
            throw std::invalid_argument("src3 invalid committed dropoff");
          seen.dropoff = true;
          load -= e.q;
        }
        b.stops.push_back({i, pickup ? DRT_STOP_PICKUP : DRT_STOP_DROPOFF, DRT_TIME_NONE});
      }
      if (load)
        throw std::invalid_argument("src3 incomplete vehicle route");
      return {v.id, v.node, ready, v.cap, v.load, {first, v.sz}};
    }
  }

  struct PreparationTimes {
    std::chrono::steady_clock::time_point converted, rrReady;
  };

  /* Stable request indices and vehicle routes for the entire round.
   * A cluster may share orders with any number of other clusters. */
  struct Snapshot {
    drt_example::Batch base{};
    std::unordered_map<u32, u32> index;
    std::vector<detail::Visit> visits;
    std::vector<drt_gpu::Vehicle> fleet;
    std::vector<drt_gpu::Point> headings;

    bool pending(u32 i) const {
      auto const &s = base.states[i];
      return !visits[i].dropoff && s.actual_pickup == DRT_TIME_NONE &&
             s.latest_pickup == DRT_TIME_NONE;
    }
  };

  inline Snapshot snapshot(Request const *reqs, u32 num, std::vector<VehicleView> const &cars,
                           Round const &round, Bindings const &bind) {
    if ((!reqs && num) || cars.size() > UINT32_MAX || round.Tk == DRT_TIME_NONE || !round.beam)
      throw std::invalid_argument("src3 invalid scheduling round");
    Snapshot state;
    auto &b = state.base;
    auto &index = state.index;
    auto &visits = state.visits;
    auto &fleet = state.fleet;
    auto &headings = state.headings;
    b.Tk = round.Tk;
    b.cfg.beam = round.beam;
    b.reqs.reserve(num);
    b.states.reserve(num);
    index.reserve(num);
    visits.resize(num);
    for (u32 i = 0; i < num; ++ i) {
      auto const &r = reqs[i];
      if (r.pickup.kind != Event::PICKUP || r.dropoff.kind != Event::DROPOFF)
        throw std::invalid_argument("src3 request event kind");
      u32 const id = r.id;
      if (!index.emplace(id, i).second)
        throw std::invalid_argument("src3 duplicate request id");
      auto const &p = r.pickup;
      auto const &d = r.dropoff;
      b.reqs.push_back({id, {p.node, p.q, p.t_requested, p.W_max}, {d.node, d.D_max}});
      b.states.push_back({DRT_TIME_MISSING, detail::timeValue(p.t_latest, bind.unset),
                         detail::timeValue(d.t_actual, bind.unset)});
    }

    std::unordered_set<u32> seen;
    for (u32 i = 0; i < cars.size(); ++ i) {
      auto const &v = cars[i];
      auto car = detail::flatten(v, i, bind, reqs, index, visits, b);
      u32 const id = car.id;
      if (!seen.insert(id).second)
        throw std::invalid_argument("src3 duplicate vehicle id");
      fleet.push_back(car);
      headings.push_back({v.heading.x, v.heading.y});
    }
    for (auto const &v : visits)
      if (v.pickup && !v.dropoff)
        throw std::invalid_argument("src3 missing paired dropoff");

    return state;
  }

  inline Prepared prepareCluster(Snapshot const &state, TimeCache *reference, Engine const &engine,
                                 Request const *reqs, Cluster const &cluster,
                                 std::vector<VehicleView> const &cars, Round const &round,
                                 Bindings const &bind, PreparationTimes *times = nullptr) {
    if (!cluster.ids || !cluster.sz || cluster.sz > cluster.msz ||
        cluster.sz > state.base.reqs.size() || (u64)(cluster.sz - 1) * 7 > UINT32_MAX)
      throw std::invalid_argument("src3 invalid cluster");
    Prepared out;
    auto &b = out.batch;
    b = state.base;
    auto const &index = state.index;
    auto const &fleet = state.fleet;
    auto const &headings = state.headings;
    std::vector<bool> member(b.reqs.size());
    drt_gpu::Point center{};
    for (u32 j = 0; j < cluster.sz; ++ j) {
      auto const it = index.find(cluster.ids[j]);
      if (it == index.end() || member[it->second])
        throw std::invalid_argument("src3 unknown or duplicate cluster id");
      u32 const i = it->second;
      detail::checkRequest(reqs[i], bind, b);
      if (!state.pending(i))
        throw std::invalid_argument("src3 committed request in new cluster");
      member[i] = true;
      b.members.push_back(i);
      auto const &p = reqs[i].pickup;
      center.x += (p.x - center.x) / (j + 1);
      center.y += (p.y - center.y) / (j + 1);
    }

    auto position = [&](u32 i) {
      return drt_gpu::Point{cars[i].position.x, cars[i].position.y};
    };
    auto axis = [&](u32 i) {
      auto const &r = reqs[i];
      return drt_gpu::Point{(double)r.dropoff.x - r.pickup.x, (double)r.dropoff.y - r.pickup.y};
    };
    CandidateRule rule{center, round.radius, round.maxRadius, round.minVehicles, round.maxAngleDegrees};
    auto rows = candidateRows(headings, b.members, position, axis, rule);
    if (times) times->converted = std::chrono::steady_clock::now();
    if (!reference) {
      if (times) times->rrReady = times->converted;
      /* The GPU path defers routing until a bounded window is available. */
      out.rr.cluster.reserve(b.members.size());
      for (u32 i : b.members)
        out.rr.cluster.push_back(b.reqs[i]);
      for (u32 row : rows.fleetRows)
        b.vehs.push_back(fleet.at(row));
      b.cfg.num = cluster.sz;
      b.cfg.nvehs = (u32)b.vehs.size();
      b.directions = std::move(rows.directions);
      if (b.cfg.nvehs)
        b.travel = planTimes(out.plan, b.vehs, b.reqs, b.stops, b.members);
      out.fleetRows = std::move(rows.fleetRows);
      out.radius = rows.radius;
      return out;
    }
    /* Keep the eager, independently checkable CPU layout for old callers. */
    auto &cache = *reference;
    prefetch(engine, cache, b.reqs, b.members);
    out.rr = drt_example::prepareRR(cache, b.reqs, b.members);
    if (times) times->rrReady = std::chrono::steady_clock::now();
    for (u32 row : rows.fleetRows) {
      auto const route = fleet[row].route;
      for (u32 j = 0; j < route.sz; ++ j) {
        u32 const i = b.stops[route.first + j].req;
        b.states[i].direct = cache.get(reqs[i].pickup.node, reqs[i].dropoff.node);
      }
    }
    rows = drt_example::packRRV(b, cache, fleet, std::move(rows), true);
    out.fleetRows = std::move(rows.fleetRows);
    out.radius = rows.radius;
    return out;
  }

  /* Eager compatibility overloads. Use runClustered or the raw runSrc3
   * overload for bounded routing through RR, RR-V and Search. */
  inline Prepared prepareCluster(Snapshot const &state, TimeCache &cache, Engine const &engine,
                                 Request const *reqs, Cluster const &cluster,
                                 std::vector<VehicleView> const &cars, Round const &round,
                                 Bindings const &bind, PreparationTimes *times = nullptr) {
    return prepareCluster(state, &cache, engine, reqs, cluster, cars, round, bind, times);
  }


  inline Prepared prepare(Engine const &engine, Request const *reqs, u32 num,
                          Cluster const &cluster, std::vector<VehicleView> const &cars,
                          Round const &round, Bindings const &bind,
                          PreparationTimes *times = nullptr) {
    auto state = snapshot(reqs, num, cars, round, bind);
    TimeCache cache([&](u32 a, u32 d) { return single(engine, a, d); });
    return prepareCluster(state, &cache, engine, reqs, cluster, cars, round, bind, times);
  }
}
#endif /* _DRT_SRC3_CONVERT_HPP_ */
