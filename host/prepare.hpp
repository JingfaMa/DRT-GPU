/* 定义一批车单数据及 RR 输入，组装车辆、订单、时间表和方向标记，支持预先计算完整的行驶时间表。 */
// CPU preparation shared by the standalone and src3 entry points.
#pragma once
#include "size.hpp"
#include "host/candidate.hpp"
#include "host/travel_times.hpp"
#include "kernels/rrv.h"

namespace drt_example {
struct Batch {
  SearchConfig cfg;
  u32 Tk, Tmax, phiNum, phiDen;
  std::vector<drt_gpu::Vehicle> vehs;
  std::vector<drt_gpu::Request> reqs;
  std::vector<RequestState> states;
  std::vector<Stop> stops;
  drt::PackedTimes travel;
  std::vector<u32> members, rr;
  std::vector<u8> directions;
};

struct RRInput {
  std::vector<drt_gpu::Request> cluster; // dense in members order, NOT Request.id order
  std::vector<u32> times;       // row-major ordered pairs, skipping the diagonal
};

inline RRInput prepareRR(drt::TimeCache &cache,const std::vector<drt_gpu::Request> &reqs,
                         const std::vector<u32> &members) {
  const u32 n=narrow(members.size());
  if(!n) throw std::invalid_argument("RR needs a nonempty cluster");
  RRInput in;
  if(u64(n)*(n-1)>in.times.max_size()/7 || u64(n-1)*7>UINT32_MAX)
    throw std::length_error("RR times exceed addressable size");
  in.cluster.reserve(n);
  for(u32 i:members) in.cluster.push_back(reqs.at(i));
  in.times.reserve(size_t(n)*(n-1)*7);
  for(u32 i=0;i<n;++i)
    for(u32 j=0;j<n;++j) if(i!=j) {
      const auto t=cache.rrTimes(in.cluster[i],in.cluster[j]);
      in.times.insert(in.times.end(),t.begin(),t.end());
    }
  return in;
}

inline drt::Candidates packRRV(Batch &b, drt::TimeCache &cache,
                                const std::vector<drt_gpu::Vehicle> &fleet,
                                drt::Candidates rows, bool forSearch) {
  std::vector<drt_gpu::Vehicle> selected;
  for(auto i:rows.fleetRows) selected.push_back(fleet.at(i));
  if(b.states.size()!=b.reqs.size()) throw std::invalid_argument("Request states");
  drt::PackedTimes t;
  if(!selected.empty()) {
    for(u32 r:b.members) {
      auto const &x=b.reqs.at(r);
      b.states[r].direct=cache.get(x.pickup.node,x.dropoff.node);
    }
    t=drt::prepareTimes(cache,selected,b.reqs,b.stops,b.members,forSearch);
  }
  b.cfg.num=narrow(b.members.size());
  b.cfg.nvehs=narrow(selected.size());
  b.vehs=std::move(selected);
  b.directions=rows.directions;
  b.travel=std::move(t);
  return rows;
}

template<class Location>
drt::Candidates prepareRRV(Batch &b, drt::TimeCache &cache,
                            const std::vector<drt_gpu::Vehicle> &fleet,
                            const std::vector<drt_gpu::Point> &headings,
                            const Location &location, const drt::CandidateRule &rule,
                            bool forSearch=true) {
  auto rows=drt::selectCandidates(fleet,headings,b.reqs,b.members,location,rule);
  return packRRV(b,cache,fleet,std::move(rows),forSearch);
}
} // namespace drt_example
