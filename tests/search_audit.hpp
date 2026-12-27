/* 在 CPU 上重建搜索各层的预期节点与路线，逐层核对 GPU 的选择和最终输出。 */
#pragma once
#include "gpu.hpp"
#include "host/search_run.hpp"
// Run the CPU copies of the device helpers against the compact vehicle.
#ifdef DRT_SRC3_HOST
namespace drt_gpu {
#endif
#include "fast.cl"
#include "full.clh"
#include "search.clh"
#ifdef DRT_SRC3_HOST
}
using drt_gpu::InsertionCheck;
using drt_gpu::InsertionData;
#endif
#include <cstring>
#include <map>

template<class T> static bool equalRecord(const T &a,const T &b) {
  return std::memcmp(&a,&b,sizeof(T))==0;
}
template<class T> static std::vector<T> get(Queue &q,cl_mem b,size_t n) {
  std::vector<T> data(n);
  q.read(b,data.data(),sizeof(T)*n);
  return data;
}
// Host reference: independent candidate enumeration, sorted sets and per-car ranking.
// Reuse only the original CPU versions of fastCheck and fullCheck for the route math.
struct Audit {
  bool quiet=false;
  const Batch &b;
  Queue &q;
  const std::vector<u32> &rr;
  u32 v,cols,words,nr,depth=0,total=0,flags=0;
  struct Path {
    u32 slot,veh;
    std::vector<u32> cols;
    Route route;
    i64 cost;
  };
  struct Job {FullTask task; SearchTask link; u32 pos;};
  std::vector<Path> active;
  std::vector<Stop> stops;
  std::vector<u32> potential;
  std::vector<SearchNode> best;
  std::vector<std::vector<Stop>> bestStops;
  std::vector<u32> bestSets;
  Audit(const Batch &input,Queue &queue):Audit(input,queue,input.rr) {}
  Audit(const Batch &input,Queue &queue,const std::vector<u32> &edges)
    :b(input),q(queue),rr(edges),v(b.cfg.nvehs),cols(b.cfg.num),
    words(searchWords(cols)),nr(u32(b.reqs.size())),stops(b.stops),potential(v*words),best(v),
    bestStops(v),bestSets(v*words) {}
  InsertionData data(u32 veh) {
    const auto &t=b.travel;
    return {t.requests.data(),b.states.data(),stops.data(),t.times.data(),nr,
            u32(stops.size()),veh,t.times.size(),t.layout()};
  }
  bool bit(const std::vector<u32> &m,u32 i,u32 j) {
    return (m[i*words+j/32]>>(j%32))&1u;
  }
  std::vector<Job> jobs() {
    std::vector<Job> ret;
    for(u32 k=0;k<(depth?active.size():v);++k) {
      u32 veh=depth?active[k].veh:k;
      for(u32 j=0;j<cols;j++) {
        if(!depth) {
          auto d=data(veh);
          Position pos;
          auto r=fastCheck(&d,&b.vehs[veh],b.Tk,b.members[j],b.directions[veh*cols+j],&pos);
          if(r==DRT_INSERT_MISSING) flags|=1u;
          assert(r!=DRT_INSERT_INVALID);
          if(r!=DRT_INSERT_OK) continue;
        } else {
          if(!bit(potential,veh,j)) continue;
          bool seen=false,edge=false;
          for(auto a:active[k].cols) {
            seen|=a==j;
            edge|=bit(rr,a,j) || bit(rr,j,a);
          }
          if(seen || !edge) continue;
        }
        ret.push_back({{veh,b.members[j],depth?active[k].route:b.vehs[veh].route},
                       {depth?active[k].slot:DRT_SEARCH_ROOT,j},k});
      }
    }
    return ret;
  }
  // The test oracle deliberately keeps the entire layer on the CPU.
  // Compare every GPU prefix with an independent, unbounded map of all
  // sets seen so far, including representatives evicted in earlier batches.
  using BySet=std::map<std::vector<u32>,u32>;
  std::vector<Job> expected;
  std::vector<Stop> scratch;
  std::vector<Path> nodes;
  std::vector<InsertionResult> edits;
  std::vector<BySet> bySet;
  std::vector<u32> saved, physical;
  // Logical Stop writes from the verified selections, not bus traffic.
  // The old schedule copied each carried route in and all winners out.
  u64 oldIn=0,oldOut=0,oldBest=0,newOut=0,archive=0;
  u64 priorKeys=0,mergedKeys=0,stable=0,movedRank=0;
  u32 live=0,seen=0,crossTies=0,crossBetter=0;
  void layer(const Inspect &s) {
    assert(s.parents==active.size() && s.depth==depth+1);
    u32 const n=s.n,stride=s.layer.slots/n,end=s.base+(n-s.carry);
    if(!s.base) {
      expected=jobs();
      assert(s.total==expected.size());
      total+=s.total;
      scratch.resize(size_t(s.total)*stride);
      nodes.assign(s.total,{});
      edits.resize(s.total);
      bySet.assign(v,{});
      saved.clear();
      physical.clear();
      live=seen=0;
    }
    assert(s.flags==flags && s.base==seen && end<=s.total && n>s.carry && s.carry==saved.size());
    seen=end;
    auto const firstCar=expected[s.base].task.veh, lastCar=expected[end-1].task.veh;
    auto task=get<FullTask>(q,s.jobs,n);
    auto link=get<SearchTask>(q,s.links,n);
    auto status=get<i32>(q,s.status,n);
    auto placed=get<InsertionResult>(q,s.results,n);
    auto child=get<SearchNode>(q,s.layer.nodes,n);
    auto events=get<Stop>(q,s.layer.stops,s.layer.slots);
    auto sets=get<u32>(q,s.layer.served,n*words);
    auto winner=get<u32>(q,s.winner,n);
    auto ranks=get<u32>(q,s.ranks,n);
    auto kept=get<SearchRange>(q,s.kept,v);
    auto better=[&](u32 a,u32 b) {
      return nodes[a].cost==nodes[b].cost?a<b:nodes[a].cost<nodes[b].cost;
    };
    std::vector<BySet> local(v);
    std::vector<u32> slot(s.total,DRT_SEARCH_SKIP);
    for(u32 i=0;i<n;i++) {
      bool const carry=i<s.carry;
      u32 const j=carry?saved[i]:s.base+i-s.carry;
      if(j==DRT_SEARCH_SKIP) {
        assert(status[i]==DRT_INSERT_REJECT);
        continue;
      }
      if(carry) {
        ++priorKeys;
        oldIn+=nodes[j].route.sz;
        if(nodes[j].veh!=firstCar) {
          assert(status[i]==DRT_INSERT_REJECT);
          continue;
        }
        ++mergedKeys;
      }
      auto &job=expected[j];
      auto const &t=job.task;
      const u32 car=t.veh,col=job.link.col;
      if(!carry) {
        assert(equalRecord(job.link,link[i]));
        assert(equalRecord(t,task[i]));
        InsertionCheck c={t.req,DRT_CHECK_FULL,b.Tk,b.Tmax,b.phiNum,b.phiDen,1};
        auto d=data(car);
        InsertionResult r={};
        auto rc=fullCheck(&d,&c,&b.vehs[car],t.parent,scratch.data(),j*stride,
                          narrow(scratch.size()),&r);
        assert(status[i]==rc && rc>=0);
        if(rc!=DRT_INSERT_OK) continue;
        ++live;
        edits[j]=r;
        Path p={j,car,{},r.route,r.detour};
        if(depth) {p.cols=active[job.pos].cols; p.cost+=active[job.pos].cost;}
        else potential[car*words+col/32]|=1u<<(col%32);
        p.cols.push_back(col);
        std::sort(p.cols.begin(),p.cols.end());
        nodes[j]=p;
        auto &key=bySet[car];
        auto it=key.find(p.cols);
        if(it!=key.end() && it->second<s.base) {
          crossTies+=nodes[it->second].cost==p.cost;
          crossBetter+=better(j,it->second);
        }
        if(it==key.end() || better(j,it->second)) key[p.cols]=j;
      }
      assert(status[i]==DRT_INSERT_OK);
      auto const &p=nodes[j];
      auto r=edits[j];
      r.route.first=(carry?physical[i]:i)*stride;
      if(!carry) {
        assert(equalRecord(r,placed[i]));
        assert(!std::memcmp(&scratch[j*stride],&events[i*stride],sizeof(Stop)*r.route.sz));
      }
      SearchNode want={car,depth+1,r.route,p.cost};
      assert(equalRecord(want,child[i]));
      for(u32 k=0;k<cols;k++)
        assert(bit(sets,i,k)==std::binary_search(p.cols.begin(),p.cols.end(),k));
      auto &key=local[car];
      if(!key.count(p.cols) || better(j,key.at(p.cols))) key[p.cols]=j;
      slot[j]=i;
    }
    assert(get<u32>(q,s.potential,v*words)==potential);
    std::vector<u32> wantWinner(n),wantRank(n,DRT_SEARCH_SKIP);
    auto const &dest=s.output.layer;
    auto compact=get<SearchNode>(q,dest.nodes,dest.num);
    auto routes=get<Stop>(q,dest.stops,dest.slots);
    auto bitmap=get<u32>(q,dest.served,dest.num*words);
    auto links=get<SearchTask>(q,s.output.links,dest.num);
    auto results=get<InsertionResult>(q,s.output.results,dest.num);
    auto origin=depth?get<u32>(q,s.output.origins,dest.num):std::vector<u32>{};
    auto order=get<u32>(q,s.order,dest.num);
    std::vector<u32> nextSaved(dest.num,DRT_SEARCH_SKIP);
    std::vector<bool> used(dest.num);
    std::vector<u32> previousSlot(s.total,DRT_SEARCH_SKIP);
    for(u32 i=0;i<s.carry;++i)
      if(saved[i]!=DRT_SEARCH_SKIP) previousSlot[saved[i]]=physical[i];
    std::vector<Path> selected;
    std::vector<Stop> compactStops(dest.slots);
    u32 distinct=0;
    for(u32 car=0;car<v;car++) {
      for(auto &kv:local[car]) wantWinner[slot[kv.second]]=1;
      std::vector<u32> sorted;
      for(auto &kv:bySet[car]) sorted.push_back(kv.second);
      distinct+=u32(sorted.size());
      size_t length=depth?std::min<size_t>(b.cfg.beam,sorted.size()):sorted.size();
      std::partial_sort(sorted.begin(),sorted.begin()+length,sorted.end(),better);
      sorted.resize(length);
      assert(kept[car].sz==sorted.size());
      for(u32 k=0;k<sorted.size();k++) {
        u32 const j=sorted[k];
        if(!s.carry || (firstCar<=car && car<=lastCar)) {
          assert(slot[j]!=DRT_SEARCH_SKIP);
          wantRank[slot[j]]=k;
        } else assert(slot[j]==DRT_SEARCH_SKIP);
        u32 const logical=kept[car].first+k;
        assert(logical<dest.num);
        u32 const at=order[logical];
        assert(at<dest.num && !used[at]);
        used[at]=true;
        if(!depth) assert(at==j);
        else {
          oldOut+=nodes[j].route.sz;
          if(s.output.pitch) {
            assert(kept[car].first==car*s.output.pitch);
            assert(at>=kept[car].first && at-kept[car].first<length);
          }
          if(j<s.base) {
            assert(previousSlot[j]==at);
            ++stable;
            movedRank+=saved[logical]!=j;
          } else newOut+=nodes[j].route.sz;
        }
        nextSaved[logical]=j;
        auto p=nodes[j];
        p.slot=at;
        p.route.first=at*stride;
        selected.push_back(p);
        SearchNode want={car,depth+1,p.route,p.cost};
        auto edit=edits[j]; edit.route=p.route;
        assert(equalRecord(want,compact[at]) && equalRecord(edit,results[at]));
        assert(equalRecord(expected[j].link,links[at]));
        if(depth) assert(expected[j].pos==origin[at]);
        for(u32 col=0;col<cols;++col)
          assert(bit(bitmap,at,col)==std::binary_search(p.cols.begin(),p.cols.end(),col));
        assert(!std::memcmp(&routes[at*stride],&scratch[j*stride],sizeof(Stop)*p.route.sz));
        std::copy_n(scratch.begin()+j*stride,p.route.sz,compactStops.begin()+at*stride);
      }
      if(end<s.total) continue;
      if(sorted.empty()) {
        if(depth && best[car].sz==depth) archive+=best[car].route.sz;
        continue;
      }
      const auto &p=nodes[sorted.front()];
      oldBest+=p.route.sz;
      best[car]={car,depth+1,{0,p.route.sz},p.cost};
      bestStops[car].assign(scratch.begin()+p.route.first,scratch.begin()+p.route.first+p.route.sz);
      std::fill_n(bestSets.begin()+car*words,words,0u);
      for(auto col:p.cols) bestSets[car*words+col/32]|=1u<<(col%32);
    }
    assert(wantWinner==winner && wantRank==ranks);
    saved.swap(nextSaved);
    physical.swap(order);
    if(end<s.total) return;
    active.swap(selected);
    auto indices=get<u32>(q,s.active,active.size());
    for(size_t k=0;k<active.size();k++) assert(active[k].slot==indices[k]);
    stops.swap(compactStops);
    ++depth;
    if(!quiet) std::printf("  layer %u  Full=%u valid=%u unique=%u kept=%zu\n",depth,s.total,live,distinct,active.size());
  }
  void verify(const Output &out) {
    assert(jobs().empty() && depth==out.layers && flags==out.flags);
    assert(bestSets==out.sets);
    for(u32 i=0;i<v;i++) {
      auto a=out.best[i];
      const u32 start=a.route.first;
      a.route.first=0;
      assert(equalRecord(a,best[i]));
      if(a.sz) assert(!std::memcmp(&out.events[start],bestStops[i].data(),a.route.sz*sizeof(Stop)));
    }
  }
};
