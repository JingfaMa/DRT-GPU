/* 核对 RR 七项时间的顺序、不同方向的路段、重复起终点及共享时间表下标。 */
// Validate the packing independently of Fast, Full and the GPU search.
#include "insertion.clh"
#include "host/travel_times.hpp"
#include <cassert>
#include <cstdio>
#include <set>

static u32 road(u32 a, u32 b) {return a==b ? 0 : 100*a+b;}
constexpr u32 none=DRT_TIME_NONE;

int main() {
  static_assert(sizeof(InsertionRequest)==24);
  std::vector<Request> reqs={{91,{1,1,100,90},{2,45}},
                             {27,{3,1,100,90},{4,45}}};
  std::vector<Stop> stops={{0,0,none},{0,1,none}};
  Vehicle car={123,9,100,5,0,{0,2}};
  const auto a=reqs[0], b=reqs[1];
  u32 const ids[]={27,91};
  assert(drt::clusterMembers(reqs,ids,2)==std::vector<u32>({1,0}));
  const drt::TimeCache::RR ab={103,302,204,304,402,102,203};
  const drt::TimeCache::RR ba={301,104,402,102,204,304,401};
  std::set<std::pair<u32,u32>> queries;
  drt::TimeCache cache([&](u32 x,u32 y){
    assert(queries.emplace(x,y).second); // at most one CPU call per directed leg
    return road(x,y);
  });
  cache.importRR(a,b,ab.data());
  cache.importRR(b,a,ba.data());
  assert(cache.rrTimes(a,b)==ab && cache.rrTimes(b,a)==ba && queries.empty());
  assert(cache.get(3,4)==304);
  auto t=drt::prepareTimes(cache,{car},reqs,stops,{1},false);
  // Exactly 11 times in the buffer plus the direct time in states[1].
  std::vector<u32> expected={903,901,102,103,301,104,401,203,302,204,402};
  assert(t.times==expected && queries.size()==2);
  assert(queries.count({9,1}) && queries.count({9,3}));
  std::puts("PASS RR 7-slot order, two directions reused, only 2 vehicle legs fetched, 11+1 times");

  // Repeated OD, equal endpoints, differently ordered members, addresses
  // in the parent stop buffer unrelated to original route offsets.
  reqs.push_back({35,{5,2,90,12},{6,14}});
  reqs.push_back({63,{3,2,95,83},{4,18}});
  reqs.push_back({71,{7,1,91,94},{7,37}});
  std::vector<RequestState> states;
  for(auto const &r:reqs) states.push_back({road(r.pickup.node,r.dropoff.node),none,none});
  std::vector<u32> members={2,1,4,3};
  t=drt::prepareTimes(cache,{car},reqs,stops,members);
  assert(t.groups==3 && t.requests[1].pu==t.requests[3].pu);
  assert(t.requests[1].q!=t.requests[3].q);
  auto const root=drt::prepareTimes(cache,{car},reqs,stops,members,false);
  assert(root.times.size()==3+2+2*3*4 && t.times.size()==root.times.size()+4*3*2+1);
  InsertionData d={t.requests.data(),states.data(),stops.data(),t.times.data(),
                   (u32)reqs.size(),2,0,t.times.size(),t.layout()};
  auto key=[&](u32 r,u32 k) {return timeKey(&d,{r,k,none});};
  auto node=[&](u32 r,u32 k) {return k ? reqs[r].dropoff.node : reqs[r].pickup.node;};
  u32 sec=0, checked=0;
  for(u32 i=0;i<reqs.size();++i) for(u32 j=0;j<reqs.size();++j) {
    if(i==j) continue;
    for(u32 k=0;k<2;++k) for(u32 l=0;l<2;++l) {
      assert(travelTime(&d,key(i,k),{j,l,none},&sec)==DRT_INSERT_OK);
      assert(sec==road(node(i,k),node(j,l)));
      ++checked;
    }
  }
  for(u32 j:members) {
    assert(travelTime(&d,DRT_CAR_KEY,{j,0,none},&sec)==DRT_INSERT_OK);
    assert(sec==road(9,node(j,0)));
    assert(travelTime(&d,key(j,0),{j,1,none},&sec)==DRT_INSERT_OK);
    assert(sec==states[j].direct);
  }
  assert(travelTime(&d,key(0,0),{0,1,none},&sec)==DRT_INSERT_OK && sec==102);
  assert(travelTime(&d,DRT_CAR_KEY,{0,0,none},&sec)==DRT_INSERT_OK && sec==901);
  // The paired loads must agree with two independent directed lookups.
  // Cover both directions, same OD, committed stops and truncated records.
  unsigned pairs=0;
  for(auto limit : {t.times.size(),root.times.size(),root.times.size()-1}) {
    auto view=d;
    view.ntimes=limit;
    for(u32 r:members) for(u32 i=0;i<reqs.size();++i)
      for(u32 k=0;k<2;++k) for(bool after:{false,true}) {
        Stop const e={i,k,none}, pu={r,0,none}, drop={r,1,none};
        u32 a=0,b=0,x=0,y=0;
        bool p=(after ? travelTime(&view,key(r,0),e,&a)
                      : travelTime(&view,key(i,k),pu,&a))==DRT_INSERT_OK;
        bool q=(after ? travelTime(&view,key(r,1),e,&b)
                      : travelTime(&view,key(i,k),drop,&b))==DRT_INSERT_OK;
        bool ok=gapLegs(&view,key(r,0)/2,key(i,k),after?i:r,after,&x,&y);
        assert(ok==(p && q));
        if(ok) assert(a==x && b==y);
        ++pairs;
      }
  }
  std::printf("PASS %u paired gap lookups vs directed legs\n",pairs);
  d.ntimes=root.times.size();
  assert(travelTime(&d,key(1,1),{2,0,none},&sec)==DRT_INSERT_MISSING);
  t.times[0]=DRT_UNREACHABLE;
  assert(travelTime(&d,DRT_CAR_KEY,{1,0,none},&sec)==DRT_INSERT_REJECT);
  t.times[0]=DRT_TIME_MISSING;
  assert(travelTime(&d,DRT_CAR_KEY,{1,0,none},&sec)==DRT_INSERT_MISSING);
  bool caught=false;
  try {drt::TimeCache().rrTimes(a,b);} catch(std::runtime_error const &) {caught=true;}
  assert(caught);
  caught=false;
  try {auto bad=ab; ++bad[5]; cache.importRR(a,b,bad.data());}
  catch(std::invalid_argument const &) {caught=true;}
  assert(caught);
  caught=false;
  try {drt::prepareTimes(cache,{car},reqs,stops,{0});}
  catch(std::invalid_argument const &) {caught=true;}
  assert(caught);
  std::printf("PASS %u directed cross-request legs, repeated OD, missing, unreachable and bad inputs\n",checked);
}
