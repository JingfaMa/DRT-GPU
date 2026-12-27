/* 枚举插入位置并重新累计整条路线的代价，核对 Full 的位置选择和绕行代价。 */
// Reference: build real event vectors and compute costs by summing the
// whole route. Do not use detour(), check() or checkInsertion() in the oracle.
#include "full.h"
#include "full.clh"
#include "fast.cl"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <random>
#include <tuple>
#include <vector>

constexpr u32 none=DRT_TIME_NONE, pu=DRT_STOP_PICKUP, dr=DRT_STOP_DROPOFF;
constexpr i32 ok=DRT_INSERT_OK, reject=DRT_INSERT_REJECT;
using Seq=std::vector<Stop>;
struct Choice {
  Seq route;
  u32 p=0, h=0;
  i64 pickup=0, drop=0;
  bool later=false, not_joint=false;
};
#include "fixture.hpp"
struct Case : Fixture {
  static constexpr u32 n=6, nr=6;
  Request reqs[nr]={{701,{3,1,100,100},{6,0}}, {112,{2,1,100,100},{5,0}}};
  RequestState states[nr]={{30,none,none},{30,110,none}};
  Vehicle v={101,1,100,2,0,{1,2}};
  InsertionCheck c={0,DRT_CHECK_FULL,100,250,3,2,1};
  Stop stops[16]={{0,pu,0},{1,pu,999},{1,dr,1000}};
  u32 times[n*n+2]={};
  InsertionResult result={};
  Stop buf[20]={};
  u32 &leg(u32 i,u32 j) {return times[2+(i-1)*n+j-1];}
  Case() {
    for(u32 i=1;i<=n;i++) for(u32 j=1;j<=n;j++) leg(i,j)=10*(i>j?i-j:j-i);
  }
  InsertionData data() {
    return pack(reqs,states,stops,v,[&](u32 a,u32 b) {
      return !a || !b || a>n || b>n ? DRT_TIME_MISSING : leg(a,b);
    });
  }
  i32 run(u32 slots=20) {
    auto d=data();
    result.valid=1;
    const auto status=fullCheck(&d,&c,&v,v.route,buf,3,slots,&result);
    assert(result.valid==u32(status==ok));
    return status;
  }
  u32 node(Stop s) {return s.kind==pu?reqs[s.req].pickup.node:reqs[s.req].dropoff.node;}
  i64 drive(const Seq &path) {
    i64 travel=0;
    u32 from=v.node;
    for(auto e:path) {
      u32 dest=node(e),dt=leg(from,dest);
      if(dt==none) return -1;
      travel+=dt;
      from=dest;
    }
    return travel;
  }
  bool replay(Seq &path) {
    u64 t=std::max(c.Tk,v.ready_t);
    int load=int(v.load);
    u32 from=v.node, boarded[nr]={};
    for(auto &e:path) {
      const auto r=reqs[e.req];
      const auto s=states[e.req];
      u32 to=node(e),dt=leg(from,to);
      if(dt==none || s.direct==none) return false;
      t+=dt;
      if(e.kind==pu) {
        t=std::max(t,u64(r.pickup.t));
        if(t>u64(r.pickup.t)+r.pickup.Wmax || t>s.latest_pickup) return false;
        boarded[e.req]=u32(t);
        load+=int(r.pickup.q);
      } else {
        load-=int(r.pickup.q);
        if(s.actual_pickup==none) {
          if(t>u64(boarded[e.req])+s.direct+r.dropoff.Dmax) return false;
        } else if((t-s.actual_pickup)*c.phi_den>u64(s.direct)*c.phi_num) return false;
      }
      if(t>=none || t>u64(c.Tk)+c.Tmax || load<0 || load>int(v.capacity)) return false;
      e.t=u32(t);
      from=to;
    }
    return load==0;
  }
  Choice oracle() {
    Choice best;
    if(leg(v.node,reqs[0].pickup.node)==none) return best;
    const auto first=stops+v.route.first;
    const u32 m=v.route.sz;
    Seq parent(first,first+m);
    i64 base=drive(parent), joint=INT64_MAX;
    assert(base>=0);
    using Key=std::tuple<i64,u32,i64,u32>;
    Key smallest={};
    for(u32 g=0;g<=m;g++) {
      Seq a=parent;
      a.insert(a.begin()+g,{0,pu,none});
      i64 via=drive(a);
      if(via<0) continue;
      for(u32 h=g;h<=m;h++) {
        Seq b=a;
        b.insert(b.begin()+h+1,{0,dr,none});
        if(!replay(b)) continue;
        i64 total=drive(b);
        joint=std::min(joint,total-base);
        Key key={via-base,g,total-via,h};
        if(best.route.empty() || key<smallest) {
          bool improved=!best.route.empty();
          best={b,g,h,via-base,total-via,improved,false};
          smallest=key;
        }
      }
    }
    if(!best.route.empty()) best.not_joint=best.pickup+best.drop>joint;
    return best;
  }
};

// Check the exact helpers used by buildFullGroup. The independent
// vector oracle above also covers policies that differ from joint cost.
static bool cooperative(Case &a,const Choice &ref) {
  auto d=a.data();
  const auto m=a.v.route.sz;
  InsertionGap gaps[DRT_FULL_GAPS];
  for(u32 g=0;g<=m;++g)
    if(!prepareGap(&d,&a.c,&a.v,a.v.route,g,gaps)) return false;
  const auto ready=std::max(a.c.Tk,a.v.ready_t);
  const auto horizon=lastSecond(u64(a.c.Tk)+a.c.Tmax);
  FullChoice best{0,0,{none,none}};
  u32 t[DRT_FULL_GAPS],pickup,dropoff;
  for(u32 i=0;i<(m+1)*(m+2)/2;++i) {
    const auto pos=fullPosition(i);
    assert(compatible(pos,m) && pos.drop*(pos.drop+1)/2+pos.pu==i);
    if(!testGaps(gaps,t,1,m,pos,ready,d.reqs[0],d.states[0].direct,horizon,&pickup,&dropoff))
      continue;
    auto cand=fullChoice(pos,gaps[pos.pu],gaps[pos.drop],d.states[0].direct);
    if(fullBetter(cand,best)) best=cand;
  }
  assert((best.pos.pu==none)==ref.route.empty());
  if(ref.route.empty()) return true;
  assert(best.pos.pu==ref.p && best.pos.drop==ref.h);
  assert(best.pickup==ref.pickup && best.drop==ref.drop);
  assert(testGaps(gaps,t,1,m,best.pos,ready,d.reqs[0],d.states[0].direct,horizon,&pickup,&dropoff));
  assert(pickup==ref.route[ref.p].t && dropoff==ref.route[ref.h+1].t);
  for(u32 i=0;i<m;++i)
    assert(t[i]==ref.route[i+(i>=ref.p)+(i>=ref.h)].t);
  return true;
}

static void examples() {
  for(u32 h=0,i=0;h<DRT_FULL_GAPS;++h)
    for(u32 p=0;p<=h;++p) {
      const auto pos=fullPosition(i++);
      assert(pos.pu==p && pos.drop==h);
    }
  Case a;
  auto d=a.data();
  Position p;
  assert(fastCheck(&d,&a.v,100,0,1,&p)==ok && p.pu==0 && p.drop==0);
  assert(a.run()==ok && a.result.pos.pu==1 && a.result.pos.drop==2);
  assert(a.result.detour==10 && a.buf[3].t==110 && a.buf[4].t==120 &&
         a.buf[5].t==140 && a.buf[6].t==150);
  assert(a.run(6)==DRT_INSERT_INVALID);
  assert(a.run(7)==ok);
  a.c.Tmax=49; assert(a.run()==reject);
  a.c.Tmax=50; assert(a.run()==ok);
  a.states[1].latest_pickup=109; assert(a.run()==reject);
  a.states[1].latest_pickup=110;
  a.c.Tmax=250;
  a.v.capacity=1;
  assert(a.run()==ok && a.result.pos.pu==2 && a.result.pos.drop==2);
  a.reqs[0].pickup.Wmax=20;
  assert(a.run()==reject); // Fast passed, but the committed rider cannot wait
  Case b;
  b.reqs[0].dropoff.node=1; b.states[0].direct=20;
  assert(b.run()==ok && b.result.pos.pu==2 && b.result.pos.drop==2);
  b.v.route={1,0};
  assert(b.run()==ok && b.result.detour==40 && b.result.pos.pu==0 && b.result.pos.drop==0);
  b.reqs[0].pickup.t=180;
  assert(b.run()==ok && b.result.detour==40 && b.buf[3].t==180 && b.buf[4].t==200);
  b.reqs[0].pickup.t=100; b.reqs[0].pickup.Wmax=19;
  assert(b.run()==reject);
  b.reqs[0].pickup.Wmax=20; assert(b.run()==ok);
  b.leg(1,3)=none; assert(b.run()==reject);
  b.reqs[0].pickup.node=80; assert(b.run()==DRT_INSERT_MISSING);
  Case c;
  c.v.route={2,1}; c.v.load=1;
  c.states[1].actual_pickup=95; // t=140, exactly 45 seconds at phi=3/2
  assert(c.run()==ok);
  c.states[1].actual_pickup=94; assert(c.run()==reject);
  c.states[1].actual_pickup=95;
  c.c.phi_den=0; assert(c.run()==DRT_INSERT_INVALID);
  c.c.phi_den=2;
  c.stops[2].req=0; assert(c.run()==reject);
  c.stops[2].req=7; assert(c.run()==DRT_INSERT_INVALID);
  Case e;
  e.v.route={15,2}; assert(e.run()==DRT_INSERT_INVALID);
  e.v.route={1,2};
  e.states[0].latest_pickup=100; assert(e.run()==reject);
  e.states[0].latest_pickup=none; e.states[0].actual_pickup=0; assert(e.run()==reject);
  e.states[0].actual_pickup=none; e.states[0].direct=none; assert(e.run()==reject);
  // Same-gap detour subtracts P -> successor. Its predecessor is no longer the vehicle.
  i64 value=0;
  d=a.data();
  assert(detour(&d,&a.v,a.v.route,{0,dr,none},{0,0},&value)==ok && value==60);
  a.leg(1,3)=3000000000u; a.leg(3,2)=3100000000u;
  d=a.data();
  assert(detour(&d,&a.v,a.v.route,{0,pu,none},{0,0},&value)==ok && value==6099999990LL);
  a.leg(1,3)=1; a.leg(3,2)=2;
  d=a.data();
  assert(detour(&d,&a.v,a.v.route,{0,pu,none},{0,0},&value)==ok && value==-7);
}

int main() {
  examples();
  std::mt19937 gen(20261221);
  auto rn=[&](u32 n){return u32(gen()%n);};
  constexpr unsigned runs=20000;
  unsigned accepted=0, same=0, split=0, improved=0, staged=0;
  unsigned grouped=0,groupedOK=0;
  for(unsigned k=0;k<runs;k++) {
    Case a;
    // Asymmetric directed shortest paths, including zero-time edges.
    const u32 n=a.n;
    for(u32 i=1;i<=n;i++) for(u32 j=1;j<=n;j++)
      a.leg(i,j)=i==j?0:rn(60);
    for(u32 mid=1;mid<=n;mid++) for(u32 i=1;i<=n;i++) for(u32 j=1;j<=n;j++)
      a.leg(i,j)=std::min(a.leg(i,j),a.leg(i,mid)+a.leg(mid,j));
    a.v.node=1+rn(n); a.v.ready_t=70+rn(50);
    a.v.capacity=1+rn(6); a.v.route={1,0}; a.v.load=0;
    a.c.Tmax=50+rn(190); a.c.phi_num=2+rn(8);
    const u32 older=rn(a.nr);
    for(u32 i=0;i<=older;i++) {
      u32 f=1+rn(n), t=1+rn(n);
      a.reqs[i]={501+37*i,{f,1+rn(2),90+rn(60),30+rn(160)},{t,rn(90)}};
      a.states[i]={a.leg(f,t),none,none};
      if(!i) continue;
      if(rn(4)==0 && a.v.load+a.reqs[i].pickup.q<=a.v.capacity) {
        a.states[i].actual_pickup=80+rn(20);
        a.v.load+=a.reqs[i].pickup.q;
      } else {
        if(rn(2)==0) a.states[i].latest_pickup=130+rn(100);
        a.stops[1+a.v.route.sz++]={i,pu,5000};
      }
      a.stops[1+a.v.route.sz++]={i,dr,6000};
    }
    const auto ref=a.oracle();
    if(cooperative(a,ref)) {
      ++grouped;
      groupedOK+=!ref.route.empty();
    }
    const auto ret=a.run();
    assert(ret==(ref.route.empty()?reject:ok));
    if(ret!=ok) continue;
    ++accepted;
    const auto &r=a.result;
    assert(r.req==0 && r.route.first==3 && r.route.sz==ref.route.size());
    assert(r.pos.pu==ref.p && r.pos.drop==ref.h && r.detour==ref.pickup+ref.drop);
    for(u32 j=0;j<r.route.sz;j++) {
      auto s=a.buf[3+j], q=ref.route[j];
      assert(s.req==q.req && s.kind==q.kind && s.t==q.t);
    }
    same+=ref.p==ref.h; split+=ref.p!=ref.h;
    improved+=ref.later; staged+=ref.not_joint;
  }
  assert(split && staged && improved);
  assert(groupedOK==accepted);
  std::printf("PASS cooperative helpers vs independent oracle: %u cases, %u feasible, %u fallback\n",
              grouped,groupedOK,runs-grouped);
  std::printf("PASS %u cases, %u accepted, %u same gap, %u split, %u improved, %u differ from joint minimum\n",
              runs,accepted,same,split,improved,staged);
}
