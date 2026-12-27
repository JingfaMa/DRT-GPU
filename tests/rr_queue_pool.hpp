/* 为 RR 对照测试创建多条命令队列，管理队列生命周期与子缓冲区对齐。 */
// Shared by the two RR versions. alignment counts u32 elements.
#pragma once
#include "gpu.hpp"
#include <array>
#include <memory>
#include <numeric>

namespace rr_bench {
constexpr unsigned maxQueues=8;
struct Pool {
  std::array<cl_command_queue,maxQueues> raw{};
  std::array<std::unique_ptr<Queue>,maxQueues> q;
  size_t alignment;
  Pool(cl_context c,cl_command_queue first,cl_program p,cl_device_id dev,bool profile) {
    cl_uint bits=0;
    size_t tick=0;
    CL_CHECK(clGetDeviceInfo(dev,CL_DEVICE_MEM_BASE_ADDR_ALIGN,sizeof(bits),&bits,nullptr));
    CL_CHECK(clGetDeviceInfo(dev,CL_DEVICE_PROFILING_TIMER_RESOLUTION,sizeof(tick),&tick,nullptr));
    alignment=std::lcm(size_t((bits+7)/8),sizeof(u32))/sizeof(u32);
    if(!alignment) throw std::runtime_error("device alignment");
    std::printf("DEVICE profile=%d alignment_bytes=%zu timer_ns=%zu\n",profile,alignment*sizeof(u32),tick);
    for(unsigned i=0;i<maxQueues;++i) {
      cl_int rc=CL_SUCCESS;
      raw[i]=i?clCreateCommandQueue(c,dev,profile?CL_QUEUE_PROFILING_ENABLE:0,&rc):first;
      require(rc,"create queue");
      q[i]=std::make_unique<Queue>(c,raw[i],p);
    }
  }
  // Establish one common producer before any queue reads its inputs.
  void ready(unsigned count) {
    if(count==1) return;
    cl_event e;
    CL_CHECK(clEnqueueMarkerWithWaitList(raw[0],0,nullptr,&e));
    CL_CHECK(clFlush(raw[0]));
    for(unsigned i=1;i<count;++i)
      CL_CHECK(clEnqueueBarrierWithWaitList(raw[i],1,&e,nullptr));
    CL_CHECK(clReleaseEvent(e));
  }
  void join(unsigned count) {
    // Flush all queues before waiting for any one of them.
    std::array<cl_event,maxQueues> done{};
    for(unsigned i=1;i<count;++i) {
      CL_CHECK(clEnqueueMarkerWithWaitList(raw[i],0,nullptr,&done[i]));
      CL_CHECK(clFlush(raw[i]));
    }
    if(count>1) {
      CL_CHECK(clEnqueueBarrierWithWaitList(raw[0],count-1,&done[1],nullptr));
      for(unsigned i=1;i<count;++i) CL_CHECK(clReleaseEvent(done[i]));
    }
  }
  ~Pool() {
    for(unsigned i=1;i<maxQueues;++i) {
      q[i].reset();
      clReleaseCommandQueue(raw[i]);
    }
  }
};

} // namespace rr_bench
