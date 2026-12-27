/* 检查聚类中心、半径扩展、等距车辆、方向过滤和空输入。 */
#include "host/candidate.hpp"
#include <cassert>
#include <cstdio>

using namespace drt;
int main() {
  // x,y in metres. The second and third vehicles tie at 5 metres.
  std::vector<Point> xy={{0,0},{1,0},{3,4},{-3,-4},{11,0},{1,1}};
  auto at=[&](u32 n){return xy.at(n);};
  std::vector<Vehicle> cars;
  for(u32 n:{4u,2u,1u,3u}) cars.push_back({90+n,n,100,2,0,{0,0}});
  std::vector<Point> heading={{0,0},{-1,0},{1,0},{0,0}};
  std::vector<Request> reqs={{91,{0,1,0,100},{1,0}},{63,{1,1,0,100},{0,0}},
                             {78,{1,1,0,100},{1,0}},{95,{0,1,0,100},{5,0}}};
  std::vector<u32> members={1,0,2,3};
  auto const center=pickupCenter(reqs,members,at);
  assert(center.x==0.5 && center.y==0);
  CandidateRule rule={{0,0},1,10,1,45};
  auto select=[&](){return selectCandidates(cars,heading,reqs,members,at,rule);};
  auto rows=select();
  assert(rows.radius==1 && rows.fleetRows==std::vector<u32>({2}));
  assert(rows.directions==std::vector<u8>({0,1,1,1}));
  rule.minVehicles=2;
  rows=select();
  assert(rows.radius==5 && rows.fleetRows==std::vector<u32>({1,2,3}));
  assert(rows.directions==std::vector<u8>({1,0,1,0, 0,1,1,1, 1,1,1,1}));
  rule.minVehicles=9; rule.maxRadius=4;
  rows=select();
  assert(rows.radius==4 && rows.fleetRows==std::vector<u32>({2}));
  rule.center={3,4}; rule.radius=0; rule.maxRadius=0;
  rule.maxAngleDegrees=180;
  rows=select();
  assert(rows.fleetRows==std::vector<u32>({1}) && rows.directions==std::vector<u8>(4,1));
  rule.center={100,100};
  assert(select().fleetRows.empty());
  assert(selectCandidates(cars,heading,reqs,{},at,rule).fleetRows.empty());
  rule.maxAngleDegrees=181;
  bool bad=false;
  try {select();} catch(std::invalid_argument const &) {bad=true;}
  assert(bad);
  std::puts("PASS pickup center, radius expansion/cap/ties, overlapping clusters, directions and empty inputs");
}
