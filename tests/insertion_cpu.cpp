/* 在 CPU 上逐个重放上下车事件，核对算法 5～7 的位置与可行性检查。 */
// C++17 CPU verification of the same inline code compiled for OpenCL C.
#include "insertion.clh"
#include <algorithm>
#include <array>
#include <cassert>
#include <cstdio>
#include <random>
#include <vector>

static constexpr u32 none = DRT_TIME_NONE;
static constexpr u32 pu = DRT_STOP_PICKUP, drop = DRT_STOP_DROPOFF;
static constexpr i32 ok = DRT_INSERT_OK, no = DRT_INSERT_REJECT;
static constexpr i32 bad = DRT_INSERT_INVALID;

#include "fixture.hpp"
struct Case : Fixture {
  Request reqs[4] = {{901,{20,2,100,10},{40,5}}, {103,{10,1,90,50},{30,10}}};
  RequestState states[4] = {{20,none,none},{20,none,none}};
  Stop old[8] = {}, out[10] = {};
  u32 times[18] = {99,98, 0,10,20,30, 11,0,10,20, 22,11,0,10, 33,22,11,0};
  Vehicle v = {200,10,80,4,0,{0,0}};
  InsertionCheck c = {0,DRT_CHECK_FULL,100,200,3,2,1};
  InsertionData data() {
    return pack(reqs,states,old,v,[&](u32 a,u32 b) {
      if(!a || !b || a%10 || b%10 || a>40 || b>40) return DRT_TIME_MISSING;
      return times[2+(a/10-1)*4+b/10-1];
    });
  }
  i32 run(Position p) {
    auto d = data();
    return checkInsertion(&d,&c,&v,v.route,p,c.mode == DRT_CHECK_FAST ? nullptr : out,10);
  }
};

static void examples() {
  auto x = initPosition(0);
  assert(x.pu == 0 && x.drop == 0 && compatible(x,0));
  auto y = initPosition(2);
  assert(y.pu == DRT_POS_NONE && y.drop == DRT_POS_NONE && !compatible(y,2));
  assert(!compatible({0,none},2) && !compatible({none,0},2));
  assert(!compatible({2,1},2) && !compatible({0,3},2));
  assert(compatible({0,2},2) && compatible({1,1},2) && compatible({2,2},2));
  Case a;
  auto d = a.data();
  u32 t = 99;
  assert(travelTime(&d,DRT_CAR_KEY,{0,pu,none},&t) == ok && t == 10);
  assert(travelTime(&d,DRT_NO_KEY,{0,pu,none},&t) == DRT_INSERT_MISSING);
  d.ntimes=0;
  assert(travelTime(&d,DRT_CAR_KEY,{0,pu,none},&t) == DRT_INSERT_MISSING);
  d = a.data();
  assert(checkInsertion(&d,&a.c,&a.v,a.v.route,x,a.out,1) == bad);
  assert(checkInsertion(&d,&a.c,&a.v,{8,1},x,a.out,10) == bad);
  assert(a.run(x) == ok && a.out[0].t == 110 && a.out[1].t == 130);
  a.c.Tmax = 29;
  assert(a.run(x) == no);
  a.c.Tmax = 30;
  assert(a.run(x) == ok);
  a.c.dir_ok = 0;
  assert(a.run(x) == ok);
  a.c.mode = DRT_CHECK_FAST;
  assert(a.run(x) == no);
  a.c.dir_ok = 1;
  a.v.ready_t = 101;
  assert(a.run(x) == no);
  a.v.ready_t = 100;
  a.reqs[0].pickup.t = 115;
  a.c.mode = DRT_CHECK_FULL;
  a.c.Tmax = 35;
  assert(a.run(x) == ok && a.out[0].t == 115 && a.out[1].t == 135);
  a.times[3] = DRT_UNREACHABLE;
  assert(a.run(x) == no);

  Case b;
  b.v.route = {2,2};
  b.old[2] = {1,pu,999};
  b.old[3] = {1,drop,1001};
  b.reqs[0].pickup.Wmax = 200;
  b.reqs[1].dropoff.Dmax = 40;
  assert(b.run({1,1}) == ok);
  assert(b.out[0].t == 100 && b.out[1].t == 110 && b.out[2].t == 130 && b.out[3].t == 141);
  assert(b.old[2].t == 999 && b.old[3].t == 1001);
  assert(b.run({2,2}) == ok && b.out[2].t == 131);
  b.reqs[1].dropoff.Dmax = 20;
  assert(b.run({1,1}) == no); // old passenger rides 41 s, one second too long
  b.c.mode = DRT_CHECK_FAST;
  assert(b.run({1,1}) == ok);
  b.v.capacity = 2;
  assert(b.run({1,1}) == no && b.run({2,2}) == ok);
  b.v.capacity = 4;
  b.states[1].latest_pickup = 120;
  assert(b.run({0,0}) == ok);
  b.c.mode = DRT_CHECK_FULL;
  b.reqs[1].pickup.Wmax = 100;
  assert(b.run({0,0}) == no);
  b.states[1].latest_pickup = 163;
  assert(b.run({0,0}) == ok);
  b.old[2].req = 0;
  assert(b.run({1,1}) == no);
  b.old[2].req = 7;
  assert(b.run({1,1}) == bad);
  b.old[2] = {1,pu,123};
  auto valid=b.data();
  b.old[2] = {1,drop,123};
  assert(checkInsertion(&valid,&b.c,&b.v,b.v.route,{1,1},b.out,10)==bad);

  Case o;
  o.v.route = {0,1};
  o.v.load = 1;
  o.v.capacity = 2;
  o.old[0] = {1,drop,999};
  o.states[1] = {80,none,0};
  o.reqs[0].pickup.Wmax = 31;
  assert(o.run({0,0}) == no);
  assert(o.run({1,1}) == ok && o.out[0].t == 120);
  o.states[1].direct = 79;
  assert(o.run({1,1}) == no); // 120 > 79 * 3/2
  o.c.phi_den = 0;
  assert(o.run({1,1}) == bad);

  Case q;
  auto data = q.data();
  InsertionCursor cur{100,3};
  assert(check(&data,&q.c,&q.v,{0,pu,none},10,none,&cur) == no);
  assert(cur.t == 100 && cur.load == 3);
  cur.load = 0;
  assert(check(&data,&q.c,&q.v,{0,pu,none},10,none,&cur) == ok);
  assert(cur.t == 110 && cur.load == 2);
  assert(check(&data,&q.c,&q.v,{0,drop,none},26,110,&cur) == no);
  assert(cur.t == 110 && cur.load == 2);
  assert(check(&data,&q.c,&q.v,{0,drop,none},25,none,&cur) == no);
  assert(check(&data,&q.c,&q.v,{0,drop,none},25,110,&cur) == ok);
  assert(cur.t == 135 && cur.load == 0);
  q.reqs[0].pickup.t = none-20;
  q.reqs[0].pickup.Wmax = 50;
  q.c.Tk = none-20;
  cur.t = q.c.Tk;
  data = q.data();
  assert(check(&data,&q.c,&q.v,{0,pu,none},15,none,&cur) == ok);
  assert(check(&data,&q.c,&q.v,{0,drop,none},5,none-5,&cur) == no);
  assert(check(&data,&q.c,&q.v,{0,drop,none},10,none-5,&cur) == no);
}

// Independent reference: materialize a vector, then simulate each event.
// All edges in this suite are finite and stops refer to sparse ids 10...40.
static bool simulate(const Case &a, Position p, std::vector<Stop> &route) {
  const auto &c = a.c;
  const bool full = c.mode == DRT_CHECK_FULL;
  if (!full && !c.dir_ok) return false;
  const auto *start = a.old + a.v.route.first;
  route.assign(start, start+a.v.route.sz);
  route.insert(route.begin()+p.pu, Stop{0,pu,none});
  route.insert(route.begin()+p.drop+1, Stop{0,drop,none});
  u64 now = std::max(c.Tk,a.v.ready_t);
  u32 node = a.v.node;
  int load = int(a.v.load);
  std::array<u64,4> pickup{};
  for (auto &e : route) {
    const auto &r = a.reqs[e.req];
    const auto &s = a.states[e.req];
    const u32 dest = e.kind == pu ? r.pickup.node : r.dropoff.node;
    now += a.times[2 + (node/10-1)*4 + dest/10-1];
    node = dest;
    if (e.kind == pu) {
      now = std::max(now,u64(r.pickup.t));
      if ((full || e.req==0) && now > u64(r.pickup.t)+r.pickup.Wmax) return false;
      if (full && now>s.latest_pickup) return false;
      pickup[e.req] = now;
      load += int(r.pickup.q);
    } else {
      if (full || e.req==0) {
        if (s.actual_pickup!=none) {
          if (now > s.actual_pickup + (u64(s.direct)*c.phi_num)/c.phi_den) return false;
        } else if (now>pickup[e.req]+s.direct+r.dropoff.Dmax) return false;
      }
      load -= int(r.pickup.q);
    }
    if (load<0 || load>int(a.v.capacity)) return false;
    if (full && now>u64(c.Tk)+c.Tmax) return false;
    e.t = u32(now);
    if (!full && e.kind == drop && e.req==0) break;
  }
  return true;
}

int main() {
  examples();
  std::mt19937 gen(20261221);
  auto draw = [&](u32 limit) { return u32(gen() % limit); };
  unsigned checked[2]={}, passed[2]={};
  for (int round=0; round<800; ++round) {
    Case a;
    a.c.Tmax = 40+draw(220);
    a.c.dir_ok = draw(5) != 0;
    a.v.capacity = 2+draw(5);
    a.v.ready_t = 90+draw(30);
    a.v.route.first = 1;
    unsigned n=draw(4);
    for(unsigned j=0;j<=n;j++) {
      u32 from=draw(4), to=draw(4);
      a.reqs[j] = {100+47*j, {10+10*from,1+draw(3),80+draw(45),5+draw(180)}, {10+10*to,draw(120)}};
      a.states[j] = {a.times[2+from*4+to],none,none};
      if (j) {
        if (draw(4)==0 && a.v.load+a.reqs[j].pickup.q<=a.v.capacity) {
          a.states[j].actual_pickup = 80+draw(21);
          a.v.load += a.reqs[j].pickup.q;
        } else {
          if (draw(3)==0) a.states[j].latest_pickup=100+draw(200);
          a.old[1+a.v.route.sz++] = {j,pu,none};
        }
        a.old[1+a.v.route.sz++] = {j,drop,none};
      }
    }
    for (u32 mode=0;mode<2;mode++)
      for (u32 i=0;i<=a.v.route.sz;i++)
        for (u32 j=i;j<=a.v.route.sz;j++) {
          a.c.mode = mode;
          std::vector<Stop> route;
          bool expected = simulate(a,{i,j},route);
          i32 result = a.run({i,j});
          assert(result == (expected?ok:no));
          if (expected && mode==DRT_CHECK_FULL)
            for(unsigned k=0;k<route.size();k++)
              assert(route[k].t==a.out[k].t && route[k].kind==a.out[k].kind && route[k].req==a.out[k].req);
          checked[mode]++;
          passed[mode]+=expected;
        }
  }
  std::printf("PASS boundary tests, Fast %u (%u accepted), Full %u (%u accepted)\n",checked[0],passed[0],checked[1],passed[1]);
}
