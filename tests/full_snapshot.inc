/* 为 Full 的前后版本对照提供独立入口，把有效任务与结果写入二进制快照。 */
// Use after the pipeline's test helpers, with a different main.
// Versions preceding the team split had exactly one task per group.
#ifndef DRT_FULL_TASKS
#define DRT_FULL_TASKS 1u
#define DRT_FULL_LANES DRT_FULL_WIDTH
#endif
// Snapshot live data only. Skipped slots and unused storage are unspecified.
int main(int argc, char **argv) {
  if(argc!=3) return 2;
  std::ofstream out(argv[2],std::ios::binary);
  if(!out) return 2;
  auto write=[&](const auto &item){
    out.write(reinterpret_cast<const char *>(&item),sizeof(item));
  };
  auto array=[&](const auto &items){
    write(narrow(items.size()));
    for (const auto &x:items) write(x);
  };
  return testGPU(argc,argv,"tests/reference_program.cl",[&](Queue &q) {
    u32 tasks=0,valid=0;
    for(u32 n:{8u,32u,65u,129u,257u}) {
      auto input=scenario(n,3,5);
      Run r;
      execute(q,input,r,false);
      const auto ref=verify(q,r);
      write(n);
      array(ref.rr);array(ref.fast);array(ref.rv);
      const auto debug=runBeamSearch(q,r.graph,[&](const Inspect &s){
        write(s.depth);write(s.parents);write(s.flags);
        tasks+=s.n;
        auto status=get<i32>(q,s.status,s.n);
        array(status);
        auto jobs=get<FullTask>(q,s.jobs,s.n);
        array(jobs);
        // Model lane slots in the position-pair loop. A group pays for
        // the longest team. Independent of device occupancy or clocks.
        u64 pairs=0,slots=0,groups=0;
        for(u32 start=0;start<s.n;start+=DRT_FULL_TASKS) {
          u32 rounds=0;
          ++groups;
          for(u32 j=start;j<std::min(s.n,start+DRT_FULL_TASKS);++j) {
            const u32 m=jobs[j].parent.sz;
            assert(m<DRT_FULL_GAPS);
            const u32 positions=(m+1)*(m+2)/2;
            pairs+=positions;
            rounds=std::max(rounds,(positions+DRT_FULL_LANES-1)/DRT_FULL_LANES);
          }
          slots+=rounds*DRT_FULL_WIDTH;
        }
        std::printf("PAIR_SLOTS n=%u layer=%u tasks=%u groups=%llu pairs=%llu slots=%llu ratio=%.3f%%\n",
                    n,s.depth,s.n,(unsigned long long)groups,(unsigned long long)pairs,
                    (unsigned long long)slots,100.0*pairs/slots);
        array(get<SearchTask>(q,s.links,s.n));
        array(get<u32>(q,s.winner,s.n));array(get<u32>(q,s.ranks,s.n));
        const auto kept=get<SearchRange>(q,s.kept,r.graph.config.nvehs);
        array(kept);
        u32 count=0;
        for(auto k:kept) count+=k.sz;
        array(get<u32>(q,s.active,count));
        auto placed=get<InsertionResult>(q,s.results,s.n);
        auto nodes=get<SearchNode>(q,s.layer.nodes,s.n);
        auto sets=get<u32>(q,s.layer.served,size_t(s.n)*searchWords(n));
        auto stops=get<Stop>(q,s.layer.stops,s.layer.slots);
        for(u32 i=0;i<s.n;++i) if(status[i]==DRT_INSERT_OK) {
          ++valid;
          write(placed[i]);write(nodes[i]);
          for(u32 w=0;w<searchWords(n);++w)write(sets.at(i*searchWords(n)+w));
          auto route=placed[i].route;
          for(u32 k=0;k<route.sz;++k)write(stops.at(route.first+k));
        }
      });
      array(debug.best);array(debug.sets);array(debug.events);
      array(r.result.best);array(r.result.sets);array(r.result.events);
    }
    out.flush();
    assert(out.good());
    std::printf("SNAPSHOT tasks=%u valid=%u bytes=%lld\n",tasks,valid,(long long)out.tellp());
  });
}
