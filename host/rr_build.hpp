/* 为已备好七项时间的输入按完整行分批，提交 buildRRParallel，保留旧版对照路径。 */
// Eager src2 reference and legacy comparison. For raw src3 orders use
// RRStream, which also splits within a row and builds the insertion table.
#pragma once
#include "opencl_queue.hpp"
#include "prepare.hpp"

namespace drt_example {
inline u32 rrColumns(const RRInput &in) {
  const u32 n=narrow(in.cluster.size());
  if(!n || u64(n-1)*7>UINT32_MAX || u64(n)*(n-1)*7!=in.times.size())
    throw std::invalid_argument("RR input dimensions");
  return n;
}

// Reference inputs require complete rows. Reject an impossible budget.
constexpr size_t rrTimeBudget=32u*1024*1024;
inline u32 rrRowsPerBatch(u32 n,size_t budget=rrTimeBudget) {
  if(n<=1) return n;
  const u64 bytes=u64(n-1)*7*sizeof(u32);
  if(budget<bytes) throw std::length_error("Eager RR requires one row. Use RRStream for sub-rows");
  return u32(std::min<u64>(n,budget/bytes));
}

// For both builders keep in alive through the subsequent runRRV blocking
// control read or call q.finish(). The result is reused on the next RR build.
inline cl_mem enqueueRR(Queue &q,const RRInput &in,u32 Tk,size_t budget=rrTimeBudget) {
  const u32 n=rrColumns(in),words=searchWords(n),block=rrRowsPerBatch(n,budget);
  const size_t stride=size_t(n-1)*7;
  auto bitmap=q.reserve<u32>("rr-directed",u64(n)*words);
  auto times=q.reserve<u32>("rr-batched-seven",block*stride,budget);
  try {
    auto requests=q.upload("rr-cluster",in.cluster);
    for(u32 no=0;no<n;) {
      const u32 rows=std::min(n-no,block);
      if(stride) q.write(times,in.times.data()+no*stride,rows*stride*sizeof(u32));
      q.launch("buildRRParallel",size_t(words)*32,32,rows,requests,times,Tk,n,no,bitmap);
      no+=rows;
    }
  } catch(...) {q.drain();throw;}
  return bitmap;
}
} // namespace drt_example
