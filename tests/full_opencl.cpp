/* 对照串行 Full 检查工作组内的多任务插入、不同路线长度、分批边界及输出。 */
// Exercise fixed work-groups on mixed-length, packed inputs. Reference
// fullCheck is sequential. tests/full_cpu.cpp also uses a vector oracle.
#include "gpu.hpp"
#include "host/rrv_run.hpp"
#include "full.clh"
#include "fast.cl"
#include <algorithm>
#include <cstring>
#include <random>

static constexpr u32 none=DRT_TIME_NONE;
static constexpr u32 columns=37;
static constexpr u32 stride=DRT_FULL_GAPS+2;

static Batch input(bool ties) {
  Batch b{};
  b.Tk=100; b.Tmax=5000; b.phiNum=3; b.phiDen=2;
  std::mt19937 gen(20261222);
  auto draw=[&](u32 n){return u32(gen()%n);};
  auto road=[&](u32 a,u32 d){return ties?0u:(a<d?(d-a)*2:(a-d)*3);};
  drt::TimeCache cache(road);
  auto add=[&](u32 p,u32 h,u32 q,u32 t,u32 w,u32 maxDelay,u32 actual){
    const u32 r=narrow(b.reqs.size());
    b.reqs.push_back({300+r,{p,q,t,w},{h,maxDelay}});
    b.states.push_back({road(p,h),none,actual});
    return r;
  };
  for(u32 i=0;i<columns;++i) {
    u32 r=add(1+draw(16),1+draw(16),ties?1u:1+draw(3),100+draw(30),
              i%3?3000u:draw(40),i%4?500u:0u,none);
    b.members.push_back(r);
  }
  for(u32 m:{0u,1u,2u,3u,4u,5u,6u,7u,8u,9u,10u,11u,12u,13u,14u,15u,16u,17u,
             31u,32u,33u,63u,64u}) {
    const u32 start=narrow(b.stops.size());
    if(m%2) {
      u32 r=add(1,16,1,90,200,200,ties?100u:95u);
      b.stops.push_back({r,DRT_STOP_DROPOFF,9999});
    }
    for(u32 n=m/2;n;) {
      u32 group=std::min(n,3u),first=narrow(b.reqs.size());
      for(u32 j=0;j<group;++j) {
        u32 r=add(1+draw(16),1+draw(16),1,100+draw(50),4000,500,none);
        b.stops.push_back({r,DRT_STOP_PICKUP,8888});
      }
      for(u32 j=0;j<group;++j)
        b.stops.push_back({first+j,DRT_STOP_DROPOFF,9999});
      n-=group;
    }
    b.vehs.push_back({1000+m,1,100,5,m%2,{start,m}});
  }
  b.cfg={columns,narrow(b.vehs.size()),0};
  b.directions.assign(columns*b.vehs.size(),1);
  b.travel=drt::prepareTimes(cache,b.vehs,b.reqs,b.stops,b.members,false);
  return b;
}

static void compareFull(Queue &q,const Batch &b,bool ties,bool partial) {
  // Run the real RR-V path, including Fast and the mixed-length batch.
  const auto g=runRRV(q,b);
  auto rv=readRV(q,g);
  const auto &t=b.travel;
  const auto &cfg=b.cfg;
  const auto root=q.upload("full-input",b.stops);
  std::vector<FullTask> tasks(1); // first and last slots are guards
  for(u32 v=0;v<cfg.nvehs;++v)
    for(auto r:b.members) tasks.push_back({v,r,b.vehs[v].route});
  const u32 n=narrow(tasks.size()-1);
  tasks.push_back({});
  const u32 total=n+2,slots=stride*total;
  auto jobs=q.upload("full-jobs",tasks);
  auto result=q.reserve<InsertionResult>("full-out",total);
  auto child=q.reserve<Stop>("full-paths",slots);
  std::vector<i32> status(total,99);
  auto code=q.upload("full-status",status);
  // An extra group verifies that [base,base+sz) is respected.
  q.launch("buildFullGroup",size_t(fullGroups(n)+1)*DRT_FULL_WIDTH,DRT_FULL_WIDTH,0,
           g.vehs,g.reqs,g.states,root,g.times,jobs,cfg.nvehs,g.nr,g.roots,g.roots,
           g.groups,g.ntimes,0u,0u,b.Tk,b.Tmax,b.phiNum,b.phiDen,total,1u,n,stride,slots,
           child,result,code,fullGapMemory(stride),fullClockMemory(stride));
  std::vector<InsertionResult> results(total);
  std::vector<Stop> events(slots),expected(stride);
  q.read(code,status.data(),total*sizeof(i32));
  q.read(result,results.data(),total*sizeof(InsertionResult));
  q.read(child,events.data(),slots*sizeof(Stop));
  assert(status.front()==99 && status.back()==99);
  u32 passed=0,missing=0,split=0,edges=0;
  for(u32 i=1;i<=n;++i) {
    auto job=tasks[i];
    auto &v=b.vehs[job.veh];
    InsertionData d{t.requests.data(),b.states.data(),b.stops.data(),t.times.data(),
                    g.nr,g.roots,job.veh,t.times.size(),t.layout()};
    InsertionCheck c{job.req,DRT_CHECK_FULL,b.Tk,b.Tmax,b.phiNum,b.phiDen,1};
    InsertionResult ref{};
    auto rc=fullCheck(&d,&c,&v,job.parent,expected.data(),0,stride,&ref);
    const auto &r=results[i];
    assert(status[i]==rc && r.valid==ref.valid);
    missing+=rc==DRT_INSERT_MISSING;
    Position fast;
    bool edge=rc==DRT_INSERT_OK && fastCheck(&d,&v,b.Tk,job.req,1,&fast)==DRT_INSERT_OK;
    assert(bool(searchBit(rv.data(),columns,job.veh,job.req))==edge);
    edges+=edge;
    if(rc!=DRT_INSERT_OK) continue;
    ++passed;
    split+=ref.pos.pu!=ref.pos.drop;
    assert(r.req==job.req && r.detour==ref.detour && r.route.first==i*stride);
    assert(r.route.sz==ref.route.sz && r.pos.pu==ref.pos.pu && r.pos.drop==ref.pos.drop);
    assert(!std::memcmp(&events[r.route.first],expected.data(),sizeof(Stop)*r.route.sz));
  }
  assert(edges==g.edges && passed && (partial?missing>0:missing==0));
  if(!ties && !partial) assert(split);
  std::printf("PASS buildFullGroup vs scalar and RR-V: %u tasks, %u feasible, %u split, %u missing, %u RV edges\n",
              n,passed,split,missing,edges);
}

// Combine valid, invalid, infeasible, missing and uncached routes in the
// same work-group. Try every possible tail length and nonzero base.
static void mixedGroups(Queue &q) {
  static_assert(sizeof(InsertionGap)==10*sizeof(u32),"Full gap layout");
  assert(fullGroups(0)==0 && fullGroups(1)==1 && fullGroups(DRT_FULL_TASKS)==1);
  assert(fullGroups(UINT32_MAX)==u64(UINT32_MAX-1)/DRT_FULL_TASKS+1);
  assert(fullGapCount(2)==1 && fullGapCount(6)==5 &&
         fullGapCount(UINT32_MAX)==DRT_FULL_GAPS);
  auto b=input(true);
  auto &t=b.travel;
  t.requests[2].q=6; // vehicle capacity is five
  b.states[3].direct=DRT_TIME_MISSING;
  const auto g=runRRV(q,b);
  auto root=q.upload("mixed-input",b.stops);
  const u32 last=narrow(b.vehs.size())-1;
  const std::vector<FullTask> cases={
    {2,0,b.vehs[2].route}, {last,1,b.vehs[last].route}, // 2 and 64 stops
    {0,2,b.vehs[0].route}, {0,3,b.vehs[0].route},
    {UINT32_MAX,0,{0,0}}, {0,4,{0,0}}, {0,UINT32_MAX,{0,0}},
    {last-1,5,b.vehs[last-1].route}, {0,0,{UINT32_MAX,1}}
  };
  const u32 total=narrow(cases.size())+2, slots=total*stride;
  std::vector<FullTask> tasks(total);
  std::copy(cases.begin(),cases.end(),tasks.begin()+1);
  auto jobs=q.upload("mixed-jobs",tasks);
  auto result=q.reserve<InsertionResult>("mixed-result",total);
  auto child=q.reserve<Stop>("mixed-path",slots);
  std::vector<Stop> expected(stride),events(slots);
  const std::vector<i32> guards(total,99);
  std::vector<i32> status(total);
  std::vector<InsertionResult> results(total);
  for(u32 n=1;n<=cases.size();++n) {
    auto code=q.upload("mixed-code",guards);
    q.launch("buildFullGroup",size_t(fullGroups(n))*DRT_FULL_WIDTH,DRT_FULL_WIDTH,0,
             g.vehs,g.reqs,g.states,root,g.times,jobs,b.cfg.nvehs,g.nr,g.roots,g.roots,
             g.groups,g.ntimes,0u,0u,b.Tk,b.Tmax,b.phiNum,b.phiDen,total,1u,n,stride,slots,
             child,result,code,fullGapMemory(stride),fullClockMemory(stride));
    q.read(code,status.data(),total*sizeof(i32));
    q.read(result,results.data(),total*sizeof(InsertionResult));
    q.read(child,events.data(),slots*sizeof(Stop));
    assert(status[0]==99);
    for(u32 i=n+1;i<total;++i) assert(status[i]==99);
    for(u32 i=1;i<=n;++i) {
      const auto &job=tasks[i];
      InsertionResult ref{};
      i32 rc=DRT_INSERT_INVALID;
      if(job.veh<b.cfg.nvehs) {
        InsertionData d{t.requests.data(),b.states.data(),b.stops.data(),t.times.data(),
                        g.nr,g.roots,job.veh,t.times.size(),t.layout()};
        InsertionCheck c{job.req,DRT_CHECK_FULL,b.Tk,b.Tmax,b.phiNum,b.phiDen,1};
        rc=fullCheck(&d,&c,&b.vehs[job.veh],job.parent,expected.data(),0,stride,&ref);
      }
      assert(status[i]==rc && results[i].valid==ref.valid);
      if(rc!=DRT_INSERT_OK) continue;
      ref.route.first=i*stride;
      assert(!std::memcmp(&results[i],&ref,sizeof(ref)));
      assert(!std::memcmp(&events[ref.route.first],expected.data(),ref.route.sz*sizeof(Stop)));
    }
  }
  assert(status[1]==DRT_INSERT_OK && status[2]==DRT_INSERT_OK);
  assert(status[3]==DRT_INSERT_REJECT && status[4]==DRT_INSERT_MISSING);
  std::printf("PASS %u insertions/group, mixed statuses, 63/64 stops, base=1, sizes 1..9, guard slots\n",
              DRT_FULL_TASKS);
}

int main(int argc,char **argv) {
  return testGPU(argc,argv,"rrv.cl",[](Queue &q) {
    mixedGroups(q);
    auto b=input(false);
    compareFull(q,b,false,false);
    compareFull(q,input(true),true,false);
    b.travel.times[0]=DRT_TIME_MISSING;
    b.travel.times[b.travel.groups]=DRT_UNREACHABLE;
    // Speculatively loaded stop legs may not be visited by scalar Full.
    for(size_t j=b.travel.layout().link+7;j<b.travel.times.size();j+=337)
      b.travel.times[j]=DRT_TIME_MISSING;
    compareFull(q,b,false,true);
  });
}
