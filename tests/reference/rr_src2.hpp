/* 在主机端逐行调用 src2 的 buildRR，并提交行复制任务，供同一后续流程比较。 */
#pragma once
#include "host/rr_build.hpp"

namespace drt_example {
// Original buildRR(no,base,sz) with a separate row-commit kernel.
inline cl_mem enqueueRRReference(Queue &q,const RRInput &in,u32 Tk) {
  const u32 n=rrColumns(in),words=searchWords(n);
  auto bitmap=q.reserve<u32>("rr-directed",u64(n)*words);
  auto row=q.reserve<u32>("rr-row-scratch",words);
  auto times=q.reserve<u32>("rr-seven",u64(n-1)*7);
  auto requests=q.upload("rr-cluster",in.cluster);
  size_t pos=0;
  // Use explicit device stores. Repeated clEnqueueFillBuffer calls
  // returned nonzero patterns on the tested Apple OpenCL runtime.
  q.launch("commitRRRow",words,0,0,row,bitmap,0u,words);
  for(u32 no=0;no<n;++no) {
    auto submit=[&](u32 base,u32 sz) {
      if(!sz) return;
      size_t count=size_t(sz)*7;
      q.write(times,in.times.data()+pos,count*sizeof(u32));
      pos+=count;
      // rr.cl has a scalar loop, no global ID. One work-item per
      // interval, ordered on the same queue even at a shared word.
      q.launch("buildRR",1,1,0,requests,times,Tk,no,base,sz,row);
    };
    submit(0,no);
    submit(no+1,n-no-1);
    q.launch("commitRRRow",words,0,0,row,bitmap,no+1,words);
  }
  return bitmap;
}
} // namespace drt_example
