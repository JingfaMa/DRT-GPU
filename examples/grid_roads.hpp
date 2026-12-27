/* 在有向网格上用 Dijkstra 计算行驶时间，演示如何实现 timeS、timeM 和 timeP。 */
#pragma once
#include "examples/src3_fixture.hpp"
#include <functional>
#include <queue>
#include <utility>

namespace src3_fixture {
// Directed, weighted grid. Dijkstra runs once per distinct source in
// each iteration. Neither shortest paths nor RR bits survive between runs.
struct Roads {
  std::vector<std::vector<u32>> dist=std::vector<std::vector<u32>>(nodes);
  u32 sources=0;
  u32 operator()(u32 from,u32 to) {
    auto &d=dist.at(from);
    if(!d.empty()) return d.at(to);
    ++sources;
    d.assign(nodes,DRT_UNREACHABLE);
    using Entry=std::pair<u32,u32>;
    std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> heap;
    d[from]=0; heap.emplace(0,from);
    while(!heap.empty()) {
      const auto cost=heap.top().first,a=heap.top().second;
      heap.pop();
      if(d[a]!=cost) continue;
      auto relax=[&](u32 b) {
        const u32 time=cost+5+(a*17+b*13+3)%7;
        if(time<d[b]) {d[b]=time;heap.emplace(time,b);}
      };
      if(a%side) relax(a-1);
      if(a%side+1<side) relax(a+1);
      if(a>=side) relax(a-side);
      if(a+side<nodes) relax(a+side);
    }
    return d.at(to);
  }
};

// Engine has plain function pointers. Bind this test's fresh road snapshot
// for the duration of CPU conversion on this thread only.
inline thread_local Roads *activeRoads=nullptr;
inline u32 timeS(u32 a,u32 b) {return (*activeRoads)(a,b);}
inline u32 timeM(u32 *result,u32 from,u32 *to,u32 count) {
  for(u32 i=0;i<count;++i) result[i]=timeS(from,to[i]);
  return count;
}
inline u32 timeP(u32 *result,u32 *from,u32 *to,u32 count) {
  for(u32 i=0;i<count;++i) result[i]=timeS(from[i],to[i]);
  return count;
}
struct RoutingScope {
  Roads *prev=activeRoads;
  explicit RoutingScope(Roads &roads) {activeRoads=&roads;}
  ~RoutingScope() {activeRoads=prev;}
};
} // namespace src3_fixture
