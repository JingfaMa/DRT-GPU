/* 生成符合 src3 格式的示例订单、车辆事件和业务映射，也为回归测试提供相同输入。 */
// Source-native inputs for both the CPU and end-to-end GPU tests.
#pragma once
#include "host/convert.hpp"
#include <random>

namespace src3_fixture {
constexpr u32 side=10, nodes=side*side, none=DRT_TIME_NONE;
inline Point position(u32 i) {return {float(i%side),float(i/side)};}

struct Car {
  u32 id,ready;
  Point pos,heading;
  std::vector<u32> ids;
  std::vector<u8> bytes;
  drt::src3::VehicleView view() const {
    return {bytes.data(),bytes.size(),pos,heading};
  }
};

struct Scenario {
  drt::src3::Round round{};
  drt::src3::Limits limits{300,2,1};
  std::vector<Request> reqs;
  std::vector<u32> ids;
  std::vector<Car> fleet;

  Request request(u32 id,u32 p,u32 d,u8 q,u32 when,u32 wait,u32 delay) const {
    Request r{};
    auto &a=r.pickup; auto &b=r.dropoff;
    a.kind=Event::PICKUP; b.kind=Event::DROPOFF;
    a.x=position(p).x; a.y=position(p).y; a.node=p; a.q=q;
    b.x=position(d).x; b.y=position(d).y; b.node=d; b.q=q;
    a.T_max=b.T_max=limits.T_max;
    a.t_requested=when; a.W_max=wait; a.t_latest=none;
    b.t_actual=none; b.pickup=p; b.D_max=delay;
    b.varphi_max=float(limits.phi_num)/limits.phi_den;
    r.id=id;
    return r;
  }

  void addCar(u32 id,u32 node,Point heading,u16 load,
              const std::vector<std::pair<u32,Event>> &events) {
    Vehicle v{};
    v.id=id; v.node=node; v.cap=3; v.load=load; v.msz=6; v.sz=(u32)events.size();
    if(v.sz>v.msz) throw std::length_error("Too many fixture events");
    Car car{id,1000,position(node),heading,{},{}};
    car.bytes.assign(sizeof(v)+sizeof(Event)*v.msz,0xa5); // unused slots
    std::memcpy(car.bytes.data(),&v,sizeof(v));
    for(auto const &item:events) {
      std::memcpy(car.bytes.data()+sizeof(v)+sizeof(Event)*car.ids.size(),&item.second,sizeof(Event));
      car.ids.push_back(item.first);
    }
    fleet.push_back(std::move(car));
  }

  drt::src3::Bindings bindings() const {
    return {this,
      [](void const *ctx,u32 v,u32 j,Event const &,u32 *id) {
        for(auto const &c:static_cast<Scenario const *>(ctx)->fleet)
          if(c.id==v && j<c.ids.size()) {*id=c.ids[j];return true;}
        return false;
      },
      [](void const *ctx,Vehicle const &v,u32 *time) {
        for(auto const &c:static_cast<Scenario const *>(ctx)->fleet)
          if(c.id==v.id) {*time=c.ready;return true;}
        return false;
      },
      [](void const *ctx,Request const &,drt::src3::Limits *limit) {
        *limit=static_cast<Scenario const *>(ctx)->limits;
        return true;
      }};
  }

  drt::src3::Prepared prepare(drt::Engine const &engine, drt::src3::Bindings bind,
                              drt::src3::PreparationTimes *times=nullptr) {
    drt::Cluster cluster{ids.data(),(u32)ids.size(),(u32)ids.size()};
    std::vector<drt::src3::VehicleView> views;
    for(auto const &car:fleet) views.push_back(car.view());
    return drt::src3::prepare(engine,reqs.data(),(u32)reqs.size(),cluster,views,round,bind,times);
  }
};

inline Scenario rawScenario(u32 cols,u32 cars,u32 beam) {
  Scenario s;
  s.round={1000,beam,0,20,cars,110};
  auto add=[&](u32 p,u32 d,u8 q,u32 when,u32 wait,u32 delay)->Request& {
    s.reqs.push_back(s.request(701+19*(u32)s.reqs.size(),p,d,q,when,wait,delay));
    return s.reqs.back();
  };
  for(u32 v=0;v<cars;++v) {
    u32 const id=51+3*v;
    if(v%3==1) {
      auto &r=add(45,67,1,995,45,30);
      r.pickup.t_latest=1015;
      s.addCar(id,45,{1,0},0,{{r.id,r.pickup},{r.id,r.dropoff}});
    } else if(v%3==2) {
      auto &r=add(54,76,1,995,40,40);
      r.dropoff.t_actual=995;
      s.addCar(id,54,{0,1},1,{{r.id,r.dropoff}});
    } else s.addCar(id,44,{0,0},0,{});
  }
  std::mt19937 rng(71349);
  for(u32 j=0;j<cols;++j) {
    const u32 x=1+rng()%8, y=1+rng()%8, p=x+side*y;
    u32 d=rng()%nodes;
    if(p==d) d=(d+21)%nodes;
    const u32 wait=18+rng()%46, delay=6+rng()%36, when=995+rng()%6;
    add(p,d,1+(j%7==3),when,wait,delay);
  }
  return s;
}

// Legacy one-cluster fixture only. The raw pipeline calls rawScenario.
inline Scenario scenario(u32 cols,u32 cars,u32 beam) {
  auto s=rawScenario(cols,cars,beam);
  for(u32 j=0;j<cols;++j) {
    u32 const id=s.reqs[s.reqs.size()-1-j].id;
    s.ids.push_back(id);
  }
  return s;
}
} // namespace src3_fixture
