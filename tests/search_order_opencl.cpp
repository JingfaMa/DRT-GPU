/* 单独验证 GPU 去重与 Top-B 排名，覆盖哈希冲突、同分、空槽和不同搜索宽度。 */
// Exercise GPU selection independently of Full. Deliberately put every
// valid slot in one bucket. Compare against exact CPU sets and sorting.
#include "gpu.hpp"
#include "search.clh"
#include <array>
#include <map>
#include <numeric>
#include <random>

template<class T> static std::vector<T> download(Queue &q,cl_mem mem,size_t n) {
  std::vector<T> x(n);
  q.read(mem,x.data(),n*sizeof(T));
  return x;
}

static void checkOrder(Queue &q,u32 beam) {
  constexpr u32 skip=DRT_SEARCH_SKIP, cols=97, words=4;
  using Key=std::array<u32,words>;
  const std::vector<u32> sizes={0,1,2,31,0,63,64,65,127,128,129,131,257,777,0};
  const u32 v=narrow(sizes.size()), n=std::accumulate(sizes.begin(),sizes.end(),0u);
  std::vector<SearchConfig> config={{cols,v,beam}};
  std::vector<SearchNode> nodes(n),empty(v);
  std::vector<Stop> events(n);
  std::vector<i32> status(n,DRT_INSERT_OK);
  std::vector<u32> sets(n*words),heads(n,skip),chain(n,skip),buckets(n,0);
  std::vector<u32> rows(v),starts(v*words),ctrl(3);
  std::vector<u32> expected(n),ranks(n,skip);
  std::vector<std::vector<u32>> retained(v);
  std::mt19937 gen(6798);
  auto less=[&](u32 a,u32 b) {
    return nodes[a].cost!=nodes[b].cost ? nodes[a].cost<nodes[b].cost : a<b;
  };
  u32 at=0;
  for(u32 car=0;car<v;++car) {
    rows[car]=car;
    starts[car*words]=at;
    std::map<Key,u32> unique;
    for(u32 k=0;k<sizes[car];++k,++at) {
      u32 x=k?gen()%cols:0, y=k?gen()%cols:96;
      if(x==y) y=(x+1)%cols;
      Key key{};
      key[x/32]|=1u<<(x%32);
      key[y/32]|=1u<<(y%32);
      if(k%9==1 && !unique.empty()) key=unique.begin()->first;
      std::copy(key.begin(),key.end(),sets.begin()+at*words);
      sets[at*words+3]|=u32(gen())<<1; // different padding, same set
      i64 cost=i64(gen()%37)-18;
      if(k%17==0) cost=INT64_MAX;
      if(k%23==2) cost=INT64_MIN;
      nodes[at]={car,2,{at,1},cost};
      events[at]={at,0,at};
      if(car==3 || k%11==6) {status[at]=DRT_INSERT_REJECT;continue;}
      chain[at]=heads[0]; heads[0]=at;
      if(!unique.count(key) || less(at,unique[key])) unique[key]=at;
    }
    auto &ids=retained[car];
    for(auto &kv:unique) {ids.push_back(kv.second); expected[kv.second]=1;}
    std::sort(ids.begin(),ids.end(),less);
    if(ids.size()>beam) ids.resize(beam);
    for(u32 k=0;k<ids.size();++k) ranks[ids[k]]=k;
  }
  auto cfg=q.upload("cfg",config), a=q.upload("nodes",nodes), b=q.upload("sets",sets);
  auto h=q.upload("heads",heads),c=q.upload("chain",chain),w=q.upload("buckets",buckets);
  auto r=q.reserve<u32>("ranks",n), idx=q.reserve<SearchRange>("ranges",v);
  auto s=q.upload("status",status),x=q.upload("rows",rows),y=q.upload("starts",starts);
  auto order=q.reserve<u32>("order",n),tmp=q.reserve<u32>("tmp",n);
  auto kept=q.reserve<SearchRange>("kept",v),counts=q.reserve<u32>("counts",v);
  auto stops=q.upload("events",events),best=q.upload("best",empty);
  auto saved=q.reserve<u32>("saved",v*words),out=q.reserve<Stop>("out",v);
  auto flags=q.upload("flags",ctrl);
  q.launch("uniqueSearch",n,0,0,cfg,a,b,n,s,h,c,w,r,idx,x,v,y,0u,n);
  q.launch("rankSearch",size_t(v+n/DRT_SEARCH_TILE)*64,64,0,cfg,a,c,idx,w,2u,order,0u);
  q.launch("finishSearch",size_t(v)*64,64,0,cfg,a,b,idx,2u,r,order,tmp,kept,counts,
           stops,0u,0u,0u,a,a,a,a,a,a,a,a,a,order,w);
  auto parents=q.reserve<u32>("order-parents",n);
  std::vector<u32> offsets(v);
  for(u32 i=0;i<v;++i) offsets[i]=starts[i*words];
  auto prefix=q.upload("order-offsets",offsets);
  q.launch("gatherSearch",size_t(v)*32,32,0,order,kept,prefix,cfg,parents,a,b,n,n,
           stops,n,2u,best,saved,out,1u,v,flags);
  assert(download<u32>(q,w,n)==expected && download<u32>(q,r,n)==ranks);
  assert(download<u32>(q,flags,3)==ctrl);
  auto got=download<u32>(q,order,n);
  auto ranges=download<SearchRange>(q,kept,v);
  auto proposals=download<SearchNode>(q,best,v);
  auto selected=download<u32>(q,parents,n);
  auto bitmap=download<u32>(q,saved,v*words);
  for(u32 car=0;car<v;++car) {
    const auto &ids=retained[car];
    assert(ranges[car].first==starts[car*words] && ranges[car].sz==ids.size());
    assert(std::equal(ids.begin(),ids.end(),got.begin()+ranges[car].first));
    if(ids.empty()) assert(!proposals[car].sz);
    else {
      assert(proposals[car].cost==nodes[ids[0]].cost && proposals[car].route.first==ids[0]);
      assert(std::equal(ids.begin(),ids.end(),selected.begin()+offsets[car]));
      assert(std::equal(bitmap.begin()+car*words,bitmap.begin()+(car+1)*words,sets.begin()+ids[0]*words));
    }
  }
}

int main(int argc,char **argv) {
  return testGPU(argc,argv,"search.cl",[](Queue &q) {
    for(u32 b:{1u,2u,3u,4u,5u,6u,7u,8u,63u,64u,127u,128u,129u,255u,512u,UINT32_MAX})
      checkOrder(q,b);
    std::puts("PASS one-bucket collisions, tail padding, holes, INT64 limits, ties, 16 beam widths, 0..777 slots/car");
  });
}
