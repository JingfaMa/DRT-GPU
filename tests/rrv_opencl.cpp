/* 独立测试 RR-V 的车辆映射、筛选、建图，以及空批次和失效缓冲区的处理。 */
// The GPU program in this example contains only rrv.cl and its dependencies.
// No beam search, RR builder, pre-filled direction filter or RR edges.
#include "gpu.hpp"
#include "host/rrv_run.hpp"

int main(int argc,char **argv) {
  return testGPU(argc,argv,"rrv.cl",[](Queue &q){
    Batch b{};
    b.Tk=100; b.Tmax=200; b.phiNum=3; b.phiDen=2;
    std::vector<Point> xy={{0,0},{1,0},{2,0},{3,0},{4,0},{15,0}};
    auto point=[&](u32 n){return xy.at(n);};
    b.reqs={{41,{1,1,100,100},{3,50}},{92,{3,1,100,100},{1,50}}};
    b.states.assign(2,{DRT_TIME_MISSING,DRT_TIME_NONE,DRT_TIME_NONE});
    b.members={1,0}; // deliberately opposite to the global request order
    std::vector<Vehicle> fleet={{81,5,100,4,0,{0,0}}, {37,0,100,3,0,{0,0}},
                                {29,3,100,3,0,{0,0}}};
    std::vector<Point> headings={{0,0},{1,0},{-1,0}};
    drt::TimeCache cache([](u32 a,u32 d){return a<d ? 10*(d-a) : 12*(a-d);});
    const drt::CandidateRule rule={drt::pickupCenter(b.reqs,b.members,point),1,6,2,45};
    const auto rows=prepareRRV(b,cache,fleet,headings,point,rule,false);
    assert(rows.fleetRows==std::vector<u32>({1,2}) && rows.radius==2);
    assert(!b.cfg.beam && !b.travel.forSearch);
    const auto baseline=q.readBytes;
    const auto g=runRRV(q,b);
    assert(!g.rr && g.edges==2 && !g.flags && g.first.layer.num==2);
    assert(q.readBytes-baseline==g.controlBytes);
    const auto bits=readRV(q,g);
    assert(bits==std::vector<u32>({2,1}));
    std::printf("Standalone rrv.cl: radius %.0f, %u edges, %u launches, %.3f ms\n",
                rows.radius,g.edges,g.launches,g.buildMs);
    auto edges=readRVEdges(q,g);
    assert(edges.size()==2);
    for(auto const &edge:edges) {
      auto const &path=edge.route;
      u32 const i=edge.row;
      assert(i<2 && edge.col==1-i && edge.req==i && path.size()==2);
      assert(path[0].kind==0 && path[1].kind==1 && path[0].req==i && path[1].req==i);
      assert(path[0].t==(i?100u:110u) && path[1].t==(i?124u:130u));
      assert(edge.detour==(i?24:30));
      std::printf("  V%u -> R%u, pickup %u, dropoff %u, detour %lld s\n",
                  fleet[rows.fleetRows[i]].id,b.reqs[edge.req].id,
                  path[0].t,path[1].t,(long long)edge.detour);
    }
    // All pass Fast, all fail Full's horizon. Reused RV words must be zero.
    b.Tmax=1;
    auto reject=runRRV(q,b);
    assert(reject.first.layer.num==2 && reject.edges==0 && !reject.flags);
    assert(readRV(q,reject)==std::vector<u32>(2,0));
    bool expired=false;
    try {readRV(q,g);} catch(std::logic_error const &){expired=true;}
    assert(expired);

    b.Tmax=200;
    b.states[1].direct=DRT_TIME_MISSING;
    auto partial=runRRV(q,b);
    assert(partial.flags==SEARCH_MISSING && partial.edges==1);
    assert(readRVEdges(q,partial).at(0).req==0);
    std::fill(b.directions.begin(),b.directions.end(),0);
    auto empty=runRRV(q,b);
    assert(!empty.first.layer.num && !empty.edges && !empty.flags);
    assert(readRV(q,empty)==std::vector<u32>(2,0));
    prepareRRV(b,cache,fleet,headings,point,{{90,90},1,2,3,45},false);
    auto noCars=runRRV(q,b);
    assert(!noCars.launches && readRV(q,noCars).empty());
    std::puts("PASS standalone RR-V, mapped rows, Fast-only rejections, partial data, empty batches and stale handles");
  });
}
