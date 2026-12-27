/* 显式插入事件并重放路线前缀，独立验证 Fast 的接受或拒绝结果。 */
// CPU check. The reference inserts actual events into a vector and replays
// its prefix from scratch. It does not call the OpenCL event checker.
#include "fast.cl"
#include <algorithm>
#include <array>
#include <cassert>
#include <cstdio>
#include <random>
#include <vector>

constexpr u32 none = DRT_TIME_NONE, pu = DRT_STOP_PICKUP, drop = DRT_STOP_DROPOFF;
constexpr int yes = DRT_INSERT_OK, no = DRT_INSERT_REJECT;
#include "fixture.hpp"
struct Case : Fixture {
  Request reqs[5] = {{901,{20,1,100,50},{40,5}}, {72,{10,1,70,200},{30,20}}};
  RequestState states[5] = {{20,none,none},{20,none,70}};
  Vehicle v = {801,10,100,2,1,{1,1}};
  Stop old[10] = {{0,0,0},{1,drop,110}};
  u32 times[18] = {99,98, 0,10,20,30, 11,0,10,20, 22,11,0,10, 33,22,11,0};
  u32 Tk = 100, dir = 1;
  u32 &leg(u32 a, u32 b) { return times[2+(a/10-1)*4+b/10-1]; }
  InsertionData data() {
    return pack(reqs,states,old,v,[&](u32 a,u32 b) {
      if(!a || !b || a%10 || b%10 || a>40 || b>40) return DRT_TIME_MISSING;
      return times[2+(a/10-1)*4+b/10-1];
    });
  }
  i32 run(Position &p) {
    auto d=data();
    i32 ret=fastCheck(&d,&v,Tk,0,dir,&p);
    if (ret==yes) {
      InsertionCheck c={0,DRT_CHECK_FAST,Tk,0,0,1,dir};
      assert(checkInsertion(&d,&c,&v,v.route,p,nullptr,0)==yes);
    }
    return ret;
  }
  bool reference(Position &p) {
    const auto &r=reqs[0];
    if (!dir || states[0].direct==none || leg(v.node,r.pickup.node)==none) return false;
    auto node=[&](const Stop &s) {
      return s.kind==pu ? reqs[s.req].pickup.node : reqs[s.req].dropoff.node;
    };
    const u32 m=v.route.sz;
    const auto *first=old+v.route.first;
    for(u32 g=0;g<=m;g++) {
      if (g<m && leg(r.pickup.node,node(first[g]))==none) continue;
      // Simulate the prefix through the proposed pickup.
      std::vector<Stop> at(first,first+m);
      at.insert(at.begin()+g,{0,pu,none});
      auto replay=[&](const std::vector<Stop> &path, u32 last) {
        u64 now=std::max(Tk,v.ready_t), picked=0;
        int load=int(v.load);
        u32 from=v.node;
        for(u32 i=0;i<=last;i++) {
          const auto &s=path[i];
          u32 to=node(s), dt=leg(from,to);
          if (dt==none) return false;
          from=to;
          now+=dt;
          const auto &r0=reqs[s.req];
          if(s.kind==pu) {
            now=std::max(now,u64(r0.pickup.t));
            if(!s.req) {
              if(now>u64(r0.pickup.t)+r0.pickup.Wmax) return false;
              picked=now;
            }
            load+=int(r0.pickup.q);
          } else {
            if(!s.req && now>picked+states[0].direct+r0.dropoff.Dmax) return false;
            load-=int(r0.pickup.q);
          }
          if(load<0 || load>int(v.capacity) || now>=none) return false;
        }
        return true;
      };
      if (!replay(at,g)) continue;
      for(u32 h=g;h<=m;h++) {
        if(h<m && leg(r.dropoff.node,node(first[h]))==none) continue;
        auto both=at;
        both.insert(both.begin()+h+1,{0,drop,none});
        if(replay(both,h+1)) {p={g,h};return true;}
      }
      return false; // the first pickup has been fixed
    }
    return false;
  }
};

static void examples() {
  Case a;
  Position p={none,none};
  assert(a.run(p)==yes && p.pu==0 && p.drop==0);
  a.v.capacity=1;
  assert(a.run(p)==yes && p.pu==1 && p.drop==1); // first unload, then pickup at tail
  a.reqs[0].pickup.Wmax=30;
  assert(a.run(p)==no);
  a.reqs[0].pickup.Wmax=31;
  assert(a.run(p)==yes);
  a.v.route.sz=0; a.v.load=0; a.reqs[0].pickup.Wmax=9;
  assert(a.run(p)==no); // empty route still checks the time window
  a.reqs[0].pickup.Wmax=10;
  assert(a.run(p)==yes && p.pu==0 && p.drop==0);
  a.v.ready_t++;
  assert(a.run(p)==no);
  Case b;
  b.leg(40,30)=none; // D cannot return to the old stop
  assert(b.run(p)==yes && p.pu==0 && p.drop==1);
  b.leg(20,30)=none; // P cannot reconnect either
  assert(b.run(p)==yes && p.pu==1 && p.drop==1);
  b.leg(10,20)=none;
  assert(b.run(p)==no);
  Case c;
  c.leg(40,30)=none;
  c.leg(20,30)=16;
  assert(c.run(p)==no); // ride 26 > 25, no second pickup attempt
  c.reqs[0].dropoff.Dmax=6;
  assert(c.run(p)==yes && p.pu==0 && p.drop==1);
  c.dir=0; assert(c.run(p)==no);
  c.dir=1; c.reqs[0].pickup.node=90;
  assert(c.run(p)==DRT_INSERT_MISSING);
  c.old[1].req=5; assert(c.run(p)==DRT_INSERT_INVALID);
  Case d;
  d.v.route={2,2};
  d.old[2]={1,drop,103};
  d.old[3]={0,pu,104};
  assert(d.run(p)==no);
  d.v.route={1,1};
  d.states[0].latest_pickup=220; assert(d.run(p)==no);
  d.states[0].latest_pickup=none;
  d.states[0].actual_pickup=0; assert(d.run(p)==no);
  d.states[0].actual_pickup=none;
  d.reqs[0].pickup.q=2;
  assert(d.run(p)==yes && p.pu==1);
  d.v.route={9,2}; assert(d.run(p)==DRT_INSERT_INVALID);
  Case e;
  e.v.route.sz=0; e.v.load=0;
  e.v.ready_t=none-10;
  e.reqs[0].pickup.t=none-20;
  assert(e.run(p)==no);
}

int main() {
  examples();
  std::mt19937 engine(80021);
  auto randn=[&](u32 n){return u32(engine()%n);};
  u32 passed=0, split=0, tail=0;
  constexpr unsigned runs=30000;
  for(unsigned k=0;k<runs;k++) {
    Case a;
    a.v.capacity=1+randn(6);
    a.v.ready_t=80+randn(60);
    a.v.load=0; a.v.route.sz=0;
    a.dir=randn(5)!=0;
    // Either a two-way line, a one-way line, or a line with a one-way exit.
    u32 mode=randn(3);
    for(u32 i=10;i<=40;i+=10)
      for(u32 j=10;j<i;j+=10)
        if(mode==1 || (mode==2 && i==40)) a.leg(i,j)=none;
    u32 n=randn(5);
    for(u32 i=0;i<=n;i++) {
      u32 f=10+10*randn(4), t=10+10*randn(4);
      if(i && f>t) std::swap(f,t);
      a.reqs[i]={901+31*i,{f,1+randn(3),70+randn(60),randn(130)},{t,randn(50)}};
      a.states[i]={a.leg(f,t),none,none};
      if(!i) continue;
      if(randn(2) && a.v.load+a.reqs[i].pickup.q<=a.v.capacity) {
        a.states[i].actual_pickup=60;
        a.v.load+=a.reqs[i].pickup.q;
      } else a.old[1+a.v.route.sz++]={i,pu,none};
      a.old[1+a.v.route.sz++]={i,drop,none};
    }
    Position p={none,none}, expected={none,none};
    bool accept=a.reference(expected);
    assert(a.run(p)==(accept?yes:no));
    if(accept) {
      assert(expected.pu==p.pu && expected.drop==p.drop);
      ++passed;
      split+=p.pu!=p.drop;
      tail+=a.v.route.sz>0 && p.drop==a.v.route.sz;
    }
  }
  std::printf("PASS %u comparisons, %u accepted, %u split, %u nonempty tail\n",runs,passed,split,tail);
}
