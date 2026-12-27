/* 验证搜索辅助函数的候选扩展、集合去重、节点排序和保留范围。 */
#include "search.clh"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <map>
#include <random>
#include <set>
#include <vector>

static void examples() {
  constexpr SearchConfig cfg={65,2,2};
  u32 members[65];
  for(u32 i=0;i<65;i++) members[i]=64-i;
  Vehicle vehs[2]={{200,3,90,4,0,{4,0}}, {201,8,70,2,0,{2,0}}};
  FullTask task={};
  SearchTask link={};
  assert(rrvErrors(1,0)==SEARCH_MISSING && rrvErrors(0,1)==SEARCH_INVALID);
  assert(rrvErrors(0,0)==0 && rrvErrors(1,1)==3);
  rrvTask(vehs[0],0,members[31],31,&task,&link);
  assert(task.req==33 && task.parent.first==4 &&
         link.parent==DRT_SEARCH_ROOT && link.col==31);
  SearchNode roots[4]={}, kids[2]={};
  u32 sets[12]={}, nextSets[6]={};
  SearchLayer parents={roots,sets,4};
  InsertionResult r={1,33,{0,0},{5,2},12};
  auto root=[&](u32 i,i32 status) {
    return searchMakeNode(cfg,nullptr,members,task,link,status,r,32,roots,sets,4,i);
  };
  assert(root(1,-1)==DRT_INSERT_MISSING && root(1,0)==DRT_INSERT_REJECT);
  assert(root(4,1)==DRT_INSERT_INVALID && !roots[1].sz);
  assert(root(1,1)==1 && roots[1].cost==12 && sets[3]==0x80000000u);
  rrvTask(vehs[0],0,members[64],64,&task,&link);
  r={1,0,{0,0},{11,2},9};
  assert(root(3,1)==1);
  u32 potential[6]={0x80000000u,0,1,0,0,0};
  u32 rr[65*3]={};
  rr[64*3]=1u<<31; // reverse edge only
  auto expand=[&](u32 p,u32 j) {
    return searchExpand(cfg,&parents,members,65,rr,potential,p,j,&task,&link);
  };
  assert(expand(4,0)==-2 && expand(0,31)==-2 && expand(1,31)==0 && expand(1,32)==0);
  assert(expand(1,64)==1 && task.parent.first==5 && task.req==0 && link.parent==1);
  r={1,0,{0,2},{2,4},-3};
  auto child=[&]() {
    return searchMakeNode(cfg,&parents,members,task,link,1,r,12,kids,nextSets,2,0);
  };
  assert(child()==1 && kids[0].cost==9 && kids[0].sz==2);
  assert(nextSets[0]==0x80000000u && nextSets[2]==1 && sets[5]==0);
  r.valid=0; assert(child()==-2); r.valid=1;
  r.route.first=10; assert(child()==-2); r.route.first=2;
  task.req=4; assert(child()==-2); task.req=0;
  ++task.parent.first; assert(child()==-2); --task.parent.first;
  roots[1].cost=INT64_MIN; assert(child()==-2);
  roots[1].cost=INT64_MAX; r.detour=1; assert(child()==-2);
  SearchLayer layer={kids,nextSets,2};
  u32 next[2]={0}, saved[6]={};
  SearchNode best[2]={};
  Stop events[12]={}, out[8]={};
  events[2]={33,0,120}; events[5]={0,1,160};
  auto save=[&](u32 n,u32 stride) {
    return searchSaveBest(cfg,0,&layer,next,{0,n},events,12,best,saved,out,stride,8);
  };
  assert(save(0,4)==0 && save(1,3)==-2 && best[0].sz==0);
  assert(save(1,4)==1 && save(1,4)==0);
  ++kids[0].cost;
  assert(save(1,4)==0);
  kids[0].cost=8;
  assert(save(1,4)==1 && best[0].cost==8);
  events[2].t=999; nextSets[0]=0; kids[0].route.first=11;
  assert(out[0].t==120 && out[3].t==160 && saved[0]==0x80000000u && best[0].route.first==0);
}

int main() {
  examples();
  std::mt19937 rng(1121);
  auto randomIndex=[&](u32 n){return u32(rng()%n);};
  unsigned comparisons=0, retained=0;
  constexpr u32 rounds=3000;
  for(u32 run=0;run<rounds;run++) {
    u32 n=1+randomIndex(90), depth=1+randomIndex(5);
    SearchConfig cfg={97,1,1+randomIndex(9)};
    using Set=std::set<u32>;
    std::map<Set,u32> cheapest;
    std::vector<Set> keys(n+2);
    std::vector<SearchNode> nodes(n+2);
    std::vector<u32> sets((n+2)*4),order(n+2,~0u),winner(n+2),rank(n+2),next(n+2,~0u);
    SearchLayer layer={nodes.data(),sets.data(),n+2};
    for(u32 i=1;i<=n;i++) {
      nodes[i]={0,depth,{i*10,2*depth},i64(randomIndex(19))-9};
      if(depth==1) keys[i].insert(i);
      else if(i>1 && randomIndex(3)==0) keys[i]=keys[i-1];
      else while(keys[i].size()<depth) keys[i].insert(randomIndex(cfg.num));
      for(auto j:keys[i]) sets[4*i+j/32]|=1u<<(j%32);
      sets[4*i+3]|=u32(rng())<<1; // unused high bits must not change equality
      order[i]=i;
      auto found=cheapest.find(keys[i]);
      if(found==cheapest.end() || nodes[i].cost<nodes[found->second].cost) cheapest[keys[i]]=i;
    }
    std::shuffle(order.begin()+1,order.begin()+1+n,rng);
    SearchRange range={1,n};
    for(u32 i=1;i<=n;i++) {
      winner[i]=searchUnique(cfg,&layer,order.data(),range,i);
      assert(winner[i]==(cheapest.at(keys[i])==i));
    }
    std::vector<u32> expected;
    for(auto &p:cheapest) expected.push_back(p.second);
    std::sort(expected.begin(),expected.end(),[&](u32 a,u32 b){
      return nodes[a].cost==nodes[b].cost?a<b:nodes[a].cost<nodes[b].cost;
    });
    if(depth>1 && expected.size()>cfg.beam) expected.resize(cfg.beam);
    for(u32 i=1;i<=n;i++) {
      rank[i]=searchRank(cfg,&layer,order.data(),range,winner.data(),i);
      auto pos=std::find(expected.begin(),expected.end(),i);
      assert(rank[i]==(pos==expected.end()?DRT_SEARCH_SKIP:u32(pos-expected.begin())));
      ++comparisons;
    }
    auto kept=searchCollect(order.data(),range,rank.data(),next.data());
    assert(kept.first==1 && kept.sz==expected.size() && next[0]==~0u && next[n+1]==~0u);
    assert(std::equal(expected.begin(),expected.end(),next.begin()+1));
    retained+=kept.sz;
  }
  std::printf("PASS boundary cases and %u randomized ranges, %u node comparisons, %u retained\n",
              rounds,comparisons,retained);
}
