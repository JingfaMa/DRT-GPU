/* 按聚类中心、搜索半径和车辆朝向挑选候选车辆，保留车辆行号与方向筛选结果。 */
#ifndef _DRT_CANDIDATE_HPP_
#define _DRT_CANDIDATE_HPP_

#include "gpu/point.h"
#include "gpu/vehicle.h"
#include "gpu/request.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace drt {

/* One cluster, one snapshot. Coordinates are already projected onto a
 * plane. Radii use their units and headings use the same axes. */
struct CandidateRule {
  drt_gpu::Point center;
  double radius, maxRadius;
  u32 minVehicles;
  double maxAngleDegrees;
};

struct Candidates {
  double radius;              /* effective radius including boundary ties */
  std::vector<u32> fleetRows; /* candidate row -> original fleet subscript */
  std::vector<u8> directions; /* row * members.size() + cluster column */
};

inline drt_gpu::Point finitePoint(drt_gpu::Point p) {
  if (!std::isfinite(p.x) || !std::isfinite(p.y))
    throw std::invalid_argument("Non-finite location or direction");
  return p;
}

/* Optional center if the cluster builder only supplied request ids. */
template<class Location>
drt_gpu::Point pickupCenter(std::vector<drt_gpu::Request> const &reqs, std::vector<u32> const &members,
                   Location const &location)
{
  if (members.empty())
    throw std::invalid_argument("Empty cluster has no centroid");
  drt_gpu::Point center = {0, 0};
  size_t n = 0;
  for (u32 r : members) {
    drt_gpu::Point const p = finitePoint(location(reqs.at(r).pickup.node));
    ++ n;
    center.x += (p.x - center.x) / n;
    center.y += (p.y - center.y) / n;
  }
  return finitePoint(center);
}

/* A stationary car with no known heading, or a request with coincident
 * endpoints, has no directional evidence against it. Keep it for Full. */
inline drt_gpu::Point unitDirection(drt_gpu::Point p) {
  finitePoint(p);
  double const length = std::hypot(p.x, p.y);
  if (!std::isfinite(length))
    throw std::invalid_argument("Direction overflow");
  return length ? drt_gpu::Point{p.x / length, p.y / length} : drt_gpu::Point{0, 0};
}

/* Both front ends share radius expansion and direction tests. A core
 * event has its own coordinates even when two events use the same node. */
template<class VehiclePosition, class Axis>
Candidates candidateRows(std::vector<drt_gpu::Point> const &headings,
                         std::vector<u32> const &members, VehiclePosition const &position,
                         Axis const &axis, CandidateRule const &rule)
{
  finitePoint(rule.center);
  if (headings.size() > UINT32_MAX ||
      members.size() > UINT32_MAX || !std::isfinite(rule.radius) ||
      !std::isfinite(rule.maxRadius) || rule.radius < 0 || rule.maxRadius < rule.radius ||
      !(rule.maxAngleDegrees >= 0 && rule.maxAngleDegrees <= 180))
    throw std::invalid_argument("Candidate geometry or thresholds");
  Candidates out = {rule.radius, {}, {}};
  if (members.empty())
    return out;

  /* Expand only when short of vehicles. The smallest sufficient radius
   * is the distance of the kth vehicle, capped at the configured limit. */
  std::vector<double> distances, outside;
  size_t nearby = 0;
  distances.reserve(headings.size());
  for (u32 i = 0; i < headings.size(); ++ i) {
    drt_gpu::Point const p = finitePoint(position(i));
    double const d = std::hypot(p.x - rule.center.x, p.y - rule.center.y);
    distances.push_back(d);
    if (d <= rule.radius)
      ++ nearby;
    else if (d <= rule.maxRadius)
      outside.push_back(d);
  }
  if (nearby < rule.minVehicles) {
    size_t const need = rule.minVehicles - nearby;
    if (outside.size() < need)
      out.radius = rule.maxRadius;
    else {
      auto const kth = outside.begin() + (need - 1);
      std::nth_element(outside.begin(), kth, outside.end());
      out.radius = *kth;
    }
  }
  for (u32 i = 0; i < headings.size(); ++ i)
    if (distances[i] <= out.radius)
      out.fleetRows.push_back(i);

  std::vector<drt_gpu::Point> axes;
  for (u32 r : members)
    axes.push_back(unitDirection(axis(r)));
  double const threshold = std::cos(rule.maxAngleDegrees * std::acos(-1.0) / 180);
  double const epsilon = 8 * std::numeric_limits<double>::epsilon();
  if (out.fleetRows.size() > out.directions.max_size() / members.size())
    throw std::length_error("Candidate bitmap size");
  out.directions.reserve(out.fleetRows.size() * members.size());
  for (u32 row : out.fleetRows) {
    drt_gpu::Point const h = unitDirection(headings[row]);
    for (drt_gpu::Point a : axes) {
      bool const unknown = (!h.x && !h.y) || (!a.x && !a.y);
      out.directions.push_back(unknown || h.x*a.x + h.y*a.y + epsilon >= threshold);
    }
  }
  return out;
}

template<class Location>
Candidates selectCandidates(std::vector<drt_gpu::Vehicle> const &fleet,
                            std::vector<drt_gpu::Point> const &headings,
                            std::vector<drt_gpu::Request> const &reqs,
                            std::vector<u32> const &members,
                            Location const &location, CandidateRule const &rule)
{
  if (fleet.size() != headings.size())
    throw std::invalid_argument("Candidate vehicle count");
  auto position = [&](u32 i) { return location(fleet[i].node); };
  auto axis = [&](u32 r) {
    auto const &req = reqs.at(r);
    auto const p = finitePoint(location(req.pickup.node));
    auto const d = finitePoint(location(req.dropoff.node));
    return drt_gpu::Point{d.x - p.x, d.y - p.y};
  };
  return candidateRows(headings, members, position, axis, rule);
}
} /* namespace drt */
#endif /* _DRT_CANDIDATE_HPP_ */
