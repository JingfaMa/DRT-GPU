/* 检查分批是否覆盖全部有向订单对，验证缓存、回调短返回、缺失值与不可达路段的处理。 */
#include "examples/src3_fixture.hpp"
#include "host/rr_windows.hpp"
#include <cassert>
#include <cstdio>

using namespace drt::src3;
namespace {
u32 one(u32 a,u32 b) {
  if(a==b) return 0;
  return (a+7*b)%19 ? a*113+b : DRT_UNREACHABLE;
}
u32 many(u32 *r,u32 a,u32 *b,u32 n) {
  assert(n && n<=256);
  for(u32 i=0;i<n;++i) r[i]=one(a,b[i]);
  return n;
}
u32 pairs(u32 *r,u32 *a,u32 *b,u32 n) {
  assert(n && n<=256);
  for(u32 i=0;i<n;++i) r[i]=one(a[i],b[i]);
  return n;
}
template<class Fn> void fails(Fn fn) {
  try {fn();} catch(std::exception const &) {return;}
  throw std::logic_error("expected rejection");
}
void layout(u32 n,size_t budget) {
  std::vector<u8> written(size_t(n)*n);
  u64 total=0;
  windows(n,budget,[&](RRWindow w) {
    assert(w.no+w.rows<=n && w.base+w.sz<=n && w.rows && w.sz);
    assert(w.base%8==0 && (w.sz%8==0 || w.base+w.sz==n));
    assert(w.pairs()*28<=budget);
    u64 count=0;
    for(u32 i=w.no;i<w.no+w.rows;++i) for(u32 j=w.base;j<w.base+w.sz;++j) {
      assert(written[size_t(i)*n+j]++==0);
      count+=i!=j;
    }
    assert(w.pairs()==count);
    total+=count;
  });
  assert(total==u64(n)*(n-1));
  for(auto v:written) assert(v==1);
}
void callbacks(drt::Engine const &engine) {
  RouteWindow router(engine);
  u32 staged[513];
  // A cancelled page must release its pending pointers, even on retry
  // of the very same directed key.
  u32 abandoned=123;
  router.put(17,3,&abandoned);
  router.cancel();
  router.put(17,3,&staged[0]);
  router.flush();
  assert(abandoned==123 && staged[0]==one(17,3));
  for(u32 pass=0;pass<30;++pass) {
    for(u32 i=0;i<513;++i) router.put((i/4+pass*31)%107,i%81,&staged[i]);
    router.flush();
    for(u32 i=0;i<513;++i) assert(staged[i]==one((i/4+pass*31)%107,i%81));
  }
  // Repeated misses can share one pending callback result.
  for(u32 k=0;k<300;++k) router.put(10,4,&staged[k]);
  router.flush();
  for(u32 k=0;k<300;++k) assert(staged[k]==one(10,4));
}
}
int main() {
  for(u32 n:{1,2,7,8,9,17,21,31,32,33,63,64,65,129,257,1100})
    for(size_t bytes:{224,225,448,672,896,1120,1792,4095,131072}) layout(n,bytes);
  fails([]{layout(10,223);});
  fails([]{layout(0,224);});
  for(drt::Engine e:{drt::Engine{one,nullptr,nullptr},drt::Engine{nullptr,many,nullptr},
                     drt::Engine{nullptr,nullptr,pairs}}) callbacks(e);
  fails([]{callbacks({});});
  fails([]{callbacks({one,many,[](u32*,u32*,u32*,u32 n){return n-1;}});});
  fails([]{callbacks({one,[](u32*,u32,u32*,u32 n){return n+1;},nullptr});});
  fails([]{callbacks({nullptr,nullptr,[](u32*,u32*,u32*,u32 n){return n;}});});
  std::puts("PASS 144 window covers, byte boundaries, S/M/P, bounded memo, short/unwritten and unreachable legs");
}
