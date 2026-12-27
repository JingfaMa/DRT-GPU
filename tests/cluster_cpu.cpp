/* 检查聚类模块的覆盖、重叠、边界和异常输入，确认准备聚类时不会提前查询行驶时间。 */
#include "examples/src3_fixture.hpp"
#include "host/cluster.hpp"
#include <cstdio>
#include <cassert>
#include <set>

using namespace src3_fixture;
using namespace drt::src3;
namespace {
std::set<std::pair<u32,u32>> calls;
u32 route(u32 a,u32 b) {
  assert(a!=b && calls.emplace(a,b).second);
  return 100*a+b;
}
u32 many(u32 *r,u32 a,u32 *b,u32 n) {
  for(u32 i=0;i<n;++i) r[i]=route(a,b[i]);
  return n;
}
u32 pairs(u32 *r,u32 *a,u32 *b,u32 n) {
  for(u32 i=0;i<n;++i) r[i]=route(a[i],b[i]);
  return n;
}

using Groups=std::vector<std::vector<u32>>;
Groups collect(Scenario &s, f32 radius, bool stop=false) {
  drt::Engine engine{route,many,pairs};
  std::vector<VehicleView> views;
  for(auto &car:s.fleet) views.push_back(car.view());
  assert(s.ids.empty());
  calls.clear();
  Groups g;
  auto stats=forEachCluster(engine,s.reqs.data(),(u32)s.reqs.size(),views,s.round,
                           s.bindings(),radius,[&](u32 j,drt::Cluster const &c,Prepared const &p) {
    if(stop) throw std::runtime_error("test unwind");
    assert(g.size()==j && p.batch.rr.empty() && p.batch.members.size()==c.sz);
    assert(p.rr.times.empty() && p.batch.travel.times.empty());
    g.emplace_back(c.ids,c.ids+c.sz);
    for(u32 i=0;i<c.sz;++i) {
      assert(p.batch.reqs.at(p.batch.members.at(i)).id==c.ids[i]);
      assert(p.rr.cluster[i].id==c.ids[i]);
    }
  });
  assert(g.size()==stats.clusters && calls.empty()); // defer routing until a window is available
  return g;
}
template<class Action> void rejected(Action fn) {
  try {fn();} catch(std::exception const &) {return;}
  throw std::runtime_error("Expected invalid grid or input");
}
}
int main() {
  auto s=rawScenario(0,3,5);
  assert(collect(s,3).empty() && calls.empty()); // only committed + onboard
  s=rawScenario(1,3,5);
  assert(collect(s,3)==Groups({{739}}));
  // Committed via seq even if t_latest is only in the vehicle event.
  s.reqs[0].pickup.t_latest=none;
  assert(collect(s,3)==Groups({{739}}));
  s=rawScenario(0,1,5);
  s.reqs={s.request(97,10,20,1,998,60,30),s.request(12,13,24,1,998,60,30)};
  auto pair=collect(s,5); // sqrt(3^2 + 4^2) = 5
  assert(pair==Groups({{97,12}}));
  assert(collect(s,4.99f).size()==2);
  s.reqs[1]=s.request(12,10,20,1,998,60,30);
  assert(collect(s,3)==pair);
  rejected([&]{collect(s,0);});
  rejected([&]{collect(s,-1);});
  rejected([&]{collect(s,INFINITY);});
  rejected([&]{collect(s,3,true);});
  s.reqs[0].pickup.x=NAN;
  rejected([&]{collect(s,3);});
  s.reqs[0].pickup.x=1e20f;
  rejected([&]{collect(s,1);});
  s.reqs[0]=s.reqs[1];
  rejected([&]{collect(s,3);});
  std::puts("PASS empty, singleton, exact radius, same OD, commitments, invalid grid, duplicate and cleanup");

  for(u32 n:{8u,32u,65u,129u,257u}) {
    auto input=rawScenario(n,3,5);
    auto groups=collect(input,3);
    assert(collect(input,3)==groups);
    std::set<u32> covered;
    size_t total=0;
    for(auto const &g:groups) {
      assert(std::set<u32>(g.begin(),g.end()).size()==g.size());
      covered.insert(g.begin(),g.end());
      total+=g.size();
    }
    assert(covered.size()==n && !covered.count(701) && !covered.count(720));
    for(size_t i=2;i<input.reqs.size();++i) {
      u32 const id=input.reqs[i].id;
      assert(covered.count(id));
    }
    if(n>=32) assert(total>n);
    std::printf("PASS pending=%u clusters=%zu memberships=%zu premature_routes=%zu\n",
                n,groups.size(),total,calls.size());
  }
}
