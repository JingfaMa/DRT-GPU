/* 从设备缓冲区还原逻辑行驶时间表，逐项比对 CPU 参考结果。 */
#pragma once
// Reconstruct the logical OD table from device endpoint slots. Test only.
// The CPU oracle has an independent eager layout. Never inspect unused
// same-order-only records or stale tail space in a spill buffer.
static void checkTimes(Queue &q,DeviceTimes const &view,drt::PackedTimes const &ref) {
  if(view.pages && !view.rootResident) return;
  std::vector<u32> times(view.pages?ref.layout().pair:view.count);
  q.read(view.table,times.data(),times.size()*4);
  auto const base=ref.layout().pair;
  assert(std::equal(times.begin(),times.begin()+base,ref.times.begin()));
  if(view.pages) return; // Only the original-route prefix is live at depth one.
  const u32 n=ref.groups;
  auto value=[&](u32 p,u32 d) {
    u32 a=times.at(base+p),b=times.at(base+d);
    assert(a<view.nodes && b<view.nodes);
    return a==b ? 0u : times.at(base+2*n+timePair(view.nodes,a,b));
  };
  for(u32 a=0;a<n;++a) {
    for(u32 b=0;b<n;++b) if(a!=b)
      for(u32 i=0;i<4;++i)
        assert(value(2*a+i/2,2*b+i%2)==ref.times.at(base+4*timePair(n,a,b)+i));
    auto const at=base+timeReverse(n,a);
    if(at<ref.times.size()) assert(value(2*a+1,2*a)==ref.times[at]);
  }
}
