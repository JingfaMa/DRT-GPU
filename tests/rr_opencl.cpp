/* 核对 RR 的三种服务顺序、时间边界、不可达路段和并行位图结果。 */
#include "gpu.hpp"
#include "host/rr_build.hpp"
#include <random>

#include "tests/reference/rr_src2.hpp"
namespace {
constexpr u32 tk=1000;
RRInput dense(u32 n) {
  RRInput in;
  for(u32 i=0;i<n;++i)
    in.cluster.push_back({57+11*i,{7,1,tk,2},{7,0}});
  in.times.resize(size_t(n)*(n-1)*7,0);
  return in;
}

std::vector<u32> build(Queue &q,const RRInput &in,u32 now,bool original=false,
                       size_t budget=rrTimeBudget) {
  const u32 n=rrColumns(in);
  const auto start=q.launches;
  const auto bytes=q.uploadedBytes;
  auto bitmap=original?enqueueRRReference(q,in,now):enqueueRR(q,in,now,budget);
  assert(q.uploadedBytes-bytes==n*sizeof(Request)+in.times.size()*sizeof(u32));
  assert(q.launches-start==(original?3*n-1:1+(n-1)/rrRowsPerBatch(n,budget)));
  std::vector<u32> out(size_t(n)*searchWords(n));
  q.read(bitmap,out.data(),out.size()*sizeof(u32));
  return out;
}

// Only the named sequence can succeed. It reaches B exactly at the
// deadline. Making any of its three legs unreachable must break it.
void sequences(Queue &q) {
  const u32 cases[3][7]={{2,3,2,5,4,5,4},{2,6,4,2,1,5,4},{9,8,5,5,0,1,1}};
  const u32 legs[3][3]={{0,1,2},{0,3,4},{5,6,3}};
  for(u32 k=0;k<3;++k) {
    auto in=dense(2);
    in.cluster[0].pickup.Wmax=0;
    std::fill(in.times.begin()+7,in.times.end(),DRT_UNREACHABLE);
    for(u32 j=0;j<4;++j) {
      std::copy_n(cases[k],7,in.times.begin());
      if(j) in.times[legs[k][j-1]]=DRT_UNREACHABLE;
      const std::vector<u32> want={j?0u:2u,0u};
      assert(build(q,in,tk,true)==want);
      assert(build(q,in,tk)==want);
    }
  }
  std::puts("PASS three isolated sequences, exact deadlines, directed and unreachable legs");
}

void check(Queue &q) {
  sequences(q);
  std::mt19937 rng(25411);
  for(u32 n:{1u,2u,8u,31u,32u,33u,63u,64u,65u,129u,257u,1100u}) {
    auto in=dense(n);
    auto full=build(q,in,tk);
    const u32 words=searchWords(n);
    for(u32 i=0;i<n;++i) for(u32 j=0;j<words*32;++j)
      assert(((full[size_t(i)*words+j/32]>>(j%32))&1u)==(i!=j && j<n));
    // Overwrite the exact same buffer. Every row expires together.
    assert(build(q,in,tk+3)==std::vector<u32>(full.size()));
    for(auto &r:in.cluster) {
      r.pickup.t=tk-rng()%10;
      r.pickup.Wmax=rng()%65;
      r.dropoff.Dmax=rng()%28;
    }
    for(auto &t:in.times) t=(rng()%9==0)?DRT_UNREACHABLE:rng()%60;
    // Each builder shares the output buffer. Change its contents between
    // runs so a missing write cannot inherit a correct word by accident.
    auto got=build(q,in,tk);
    auto ref=build(q,in,tk,true);
    assert(got==ref);
    assert(build(q,in,tk+100)==std::vector<u32>(full.size()));
    // Split at deliberately uneven boundaries, also test a sub-row budget.
    if(n>1) {
      try {enqueueRR(q,in,tk,0);assert(false);} catch(const std::length_error &) {}
    }
    size_t budget=n==1?4:size_t(n-1)*7*sizeof(u32)*(n<=33?1:n<=257?7:137);
    assert(build(q,in,tk,false,budget)==ref);
    std::printf("PASS n=%u words=%u rows_per_batch=%u forced_rows=%u\n",
                n,words,rrRowsPerBatch(n),rrRowsPerBatch(n,budget));
  }
  auto bad=dense(2);
  bad.times.pop_back();
  for(const auto &in:{RRInput{},bad}) {
    try {enqueueRR(q,in,tk);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  std::puts("PASS RR row batches, reused buffers, diagonal and padding, input dimensions");
}
} // namespace

int main(int argc,char **argv) {return testGPU(argc,argv,"tests/reference_program.cl",check);}
