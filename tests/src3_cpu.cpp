/* 检查原始订单和车辆的转换、业务 ID 绑定、约束及三种路径回调的结果。 */
#include "examples/src3_fixture.hpp"
#include <cassert>
#include <cstdio>
#include <set>

using namespace src3_fixture;
using namespace drt::src3;

namespace {
std::set<std::pair<u32,u32>> queried;
unsigned ns=0, nm=0, np=0;
u32 road(u32 a,u32 b) { return a==b ? 0 : 100*a+b; }
u32 fetch(u32 a,u32 b) {
  assert(a!=b && queried.emplace(a,b).second);
  return road(a,b);
}
u32 one(u32 a,u32 b) { ++ns; return fetch(a,b); }
u32 many(u32 *r,u32 a,u32 *b,u32 n) {
  ++nm;
  for(u32 i=0;i<n;++i) r[i]=fetch(a,b[i]);
  return n;
}
u32 pairs(u32 *r,u32 *a,u32 *b,u32 n) {
  ++np;
  for(u32 i=0;i<n;++i) r[i]=fetch(a[i],b[i]);
  return n;
}
drt::Engine all{one,many,pairs};
Prepared run(Scenario &s,drt::Engine const &engine,Bindings bind) {
  queried.clear();
  ns=nm=np=0;
  return s.prepare(engine,bind);
}
Prepared run(Scenario &s) { return run(s,all,s.bindings()); }
unsigned rejected=0;
template<class F> void reject(F test,const char *message) {
  try {test();}
  catch(std::exception const &e) {
    if(std::string(e.what()).find(message)==std::string::npos) throw;
    ++rejected;
    return;
  }
  throw std::runtime_error(std::string("Expected error: ")+message);
}

void normal() {
  auto s=scenario(65,3,5);
  s.fleet[0].ready=1037; // deliberately different from Tk
  auto out=run(s);
  auto const &b=out.batch;
  assert(ns && nm && np && b.rr.empty() && b.cfg.num==65 && b.cfg.nvehs==3);
  assert(out.fleetRows==std::vector<u32>({0,1,2}));
  assert(b.vehs[0].ready_t==1037 && b.vehs[1].route.sz==2 && b.vehs[2].route.first==2);
  assert(b.states[0].latest_pickup==1015 && b.states[1].actual_pickup==995);
  assert(b.stops.size()==3 && b.stops[2].req==1 && b.stops[2].kind==DRT_STOP_DROPOFF);
  assert(b.members.front()==66 && b.members.back()==2 && b.Tmax==300 && b.phiNum==2 && b.phiDen==1);
  size_t k=0;
  for(auto i:b.members) for(auto j:b.members) if(i!=j) {
    auto const &a=s.reqs[i],&c=s.reqs[j];
    u32 p=a.pickup.node,d=a.dropoff.node,q=c.pickup.node,e=c.dropoff.node;
    for(u32 x:{road(p,q),road(q,d),road(d,e),road(q,e),road(e,d),road(p,d),road(d,q)})
      assert(out.rr.times.at(k++)==x);
  }
  assert(k==out.rr.times.size());
  const auto need=queried;
  for(drt::Engine engine: {drt::Engine{one,nullptr,nullptr},drt::Engine{nullptr,many,nullptr},
                           drt::Engine{nullptr,nullptr,pairs}}) {
    auto other=run(s,engine,s.bindings());
    assert(other.rr.times==out.rr.times && other.batch.travel.times==b.travel.times);
    assert(queried==need);
  }
  std::printf("PASS src3 %zu directed RR times, %zu unique CPU legs, S/M/P and single-provider parity\n",k,need.size());
}

void mapping() {
  auto s=scenario(2,0,3);
  auto a=s.request(107,45,67,1,991,60,30);
  auto b=s.request(209,45,67,1,992,60,30);
  s.reqs.push_back(a);
  s.reqs.push_back(b);
  a.pickup.t_latest=1025; // only the vehicle event has this deadline
  s.addCar(99,45,{0,0},0,{{107,a.pickup},{209,b.pickup},{209,b.dropoff},{107,a.dropoff}});
  auto result=run(s);
  auto const &stops=result.batch.stops;
  assert(stops[0].req==2 && stops[1].req==3 && stops[2].req==3 && stops[3].req==2);
  assert(result.batch.states[2].latest_pickup==1025);
  s.fleet[0].ids[1]=107;
  reject([&]{run(s);},"invalid committed pickup");

  auto g=scenario(2,3,3);
  g.round.radius=g.round.maxRadius=0;
  g.round.minVehicles=0;
  for(u32 i=2;i<4;++i) {
    g.reqs[i].pickup.x=100; g.reqs[i].pickup.y=101;
    g.reqs[i].dropoff.x=i==2?99:101; g.reqs[i].dropoff.y=101;
  }
  g.fleet[1].pos={100,101};
  auto selected=run(g);
  assert(selected.fleetRows==std::vector<u32>{1});
  assert(selected.batch.vehs[0].id==54 && selected.batch.directions==std::vector<u8>({1,0}));
  g.fleet[1].pos={200,200};
  assert(run(g).fleetRows.empty());
  std::puts("PASS repeated OD, slot ids, signed heading, event coordinates, selected fleet rows and no candidates");
}

void limits() {
  auto s=scenario(2,1,3);
  s.limits={600,6,4};
  for(auto &r:s.reqs) {
    r.pickup.T_max=r.dropoff.T_max=600;
    r.dropoff.varphi_max=1.5f;
    r.pickup.t_latest=0;
    r.dropoff.t_actual=0;
  }
  auto bind=s.bindings();
  bind.unset=0;
  auto b=run(s,all,bind).batch;
  assert(b.Tmax==600 && b.phiNum==3 && b.phiDen==2 && b.states[0].actual_pickup==none);
  s.reqs[1].dropoff.varphi_max=2;
  reject([&]{run(s,all,bind);},"inconsistent");
  bind.limits=[](void const *,Request const &r,Limits *l) {
    *l=r.dropoff.varphi_max==2 ? Limits{600,2,1} : Limits{600,3,2};
    return true;
  };
  reject([&]{run(s,all,bind);},"inconsistent");
  assert(queried.empty());
  s.reqs[1].dropoff.varphi_max=1.5f;
  s.reqs[0].pickup.T_max=601;
  reject([&]{run(s,all,bind);},"inconsistent");
  std::puts("PASS explicit unset code, exact 6/4 -> 3/2 and mixed limits rejected before routing");
}

void badInputs() {
  auto s=scenario(6,3,4);
  auto bind=s.bindings();
  bind.eventId=nullptr;
  reject([&]{run(s,all,bind);},"event id");
  bind=s.bindings();bind.ready=nullptr;
  reject([&]{run(s,all,bind);},"ready time");
  bind=s.bindings();bind.limits=nullptr;
  reject([&]{run(s,all,bind);},"unresolved limits");
  s.limits.phi_den=0;
  reject([&]{run(s);},"unresolved limits");
  s.limits.phi_den=1;
  auto shortP=all;
  shortP.timeP=[](u32 *,u32 *,u32 *,u32 n){return n-1;};
  reject([&]{run(s,shortP,s.bindings());},"incomplete timeP");
  auto shortM=all;
  shortM.timeM=[](u32 *,u32,u32 *,u32 n){return n-1;};
  reject([&]{run(s,shortM,s.bindings());},"incomplete timeM");
  auto unwritten=all;
  unwritten.timeM=[](u32 *,u32,u32 *,u32 n){return n;};
  reject([&]{run(s,unwritten,s.bindings());},"missing travel time");
  reject([&]{run(s,{},s.bindings());},"missing routing");
  auto blocked=run(s,{[](u32,u32){return DRT_UNREACHABLE;},nullptr,nullptr},s.bindings());
  assert(blocked.batch.states[0].direct==DRT_UNREACHABLE);
  s.fleet[1].bytes.resize(sizeof(Vehicle)+sizeof(Event));
  reject([&]{run(s);},"invalid vehicle");
  s.fleet[1].bytes.resize(sizeof(Vehicle)-1);
  reject([&]{run(s);},"truncated");
  auto c=scenario(2,1,3);
  c.ids[1]=c.ids[0];
  reject([&]{run(c);},"duplicate cluster");
  c.reqs[1].id=c.reqs[0].id;
  reject([&]{run(c);},"duplicate request");
  auto t=scenario(2,3,3);
  t.fleet[2].ids.clear();
  reject([&]{run(t);},"unresolved event");
  t.fleet[2].ids.push_back(99999);
  reject([&]{run(t);},"unknown request");
  std::printf("PASS %u rejected src3 inputs, unreachable kept distinct from missing\n",rejected);
}
}

int main() {normal();mapping();limits();badInputs();}
