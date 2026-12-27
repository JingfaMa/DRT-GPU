/* 管理设备缓冲区、Kernel 参数、提交与同步，并统计启动次数和数据传输量。 */
#pragma once
#ifndef CL_TARGET_OPENCL_VERSION
#define CL_TARGET_OPENCL_VERSION 120
#endif
#ifdef __APPLE__
#ifndef CL_SILENCE_DEPRECATION
#define CL_SILENCE_DEPRECATION
#endif
#include <OpenCL/opencl.h>
#else
#include <CL/cl.h>
#endif
#include "size.hpp"
#include <algorithm>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace drt_example {
inline void checkCL(cl_int rc, const char *where) {
  if(rc!=CL_SUCCESS) throw std::runtime_error(std::string(where)+" OpenCL "+std::to_string(rc));
}
// OpenCL local arguments reserve bytes per work-group, with no upload.
struct LocalMemory {size_t bytes;};

// Cache kernels and grow reusable buffers only when the current batch requires it.
class Queue {
  template<class T> static cl_int argument(cl_kernel k,cl_uint i,const T &value) {
    return clSetKernelArg(k,i,sizeof(value),&value);
  }
  static cl_int argument(cl_kernel k,cl_uint i,const LocalMemory &value) {
    return clSetKernelArg(k,i,value.bytes,nullptr);
  }
  cl_context context;
  cl_command_queue queue;
  cl_program program;
  std::map<std::string,cl_kernel> kernels;
  struct Buffer { cl_mem mem=nullptr; size_t size=0; };
  std::map<std::string,Buffer> buffers;
  u64 allocated=0,peak=0;
  bool record=false;
  std::vector<std::pair<std::string,cl_event>> pending;
public:
  u64 generation=0; // reusable RR-V buffers belong to the latest build
  u32 launches=0;
  u64 readBytes=0, uploadedBytes=0;
  Queue(cl_context c, cl_command_queue q, cl_program p):context(c),queue(q),program(p) {
    cl_command_queue_properties props=0;
    checkCL(clGetCommandQueueInfo(q,CL_QUEUE_PROPERTIES,sizeof(props),&props,nullptr),"queue");
    if(props&CL_QUEUE_OUT_OF_ORDER_EXEC_MODE_ENABLE) throw std::runtime_error("Use an in-order queue");
  }
  Queue(const Queue&)=delete;
  Queue& operator=(const Queue&)=delete;
  ~Queue() {
    clearEvents();
    for(auto &p:kernels) if(p.second) clReleaseKernel(p.second);
    for(auto &p:buffers) if(p.second.mem) clReleaseMemObject(p.second.mem);
  }
  size_t bufferBytes(const std::string &name) const {
    auto it=buffers.find(name);
    return it==buffers.end()?0:it->second.size;
  }
  u64 peakPoolBytes() const {return peak;}
  // Use only at a consumed boundary. A smaller budget must also
  // cover allocations retained from a preceding, larger workload.
  void dropGroup(const std::string &prefix) {
    if(prefix.empty()) throw std::invalid_argument("Empty buffer prefix");
    auto it=buffers.lower_bound(prefix);
    while(it!=buffers.end() && !it->first.compare(0,prefix.size(),prefix)) {
      allocated-=it->second.size;
      if(it->second.mem) clReleaseMemObject(it->second.mem);
      it=buffers.erase(it);
    }
  }
  u64 poolBytes(const std::string &prefix={}) const {
    if(prefix.empty()) return allocated;
    u64 bytes=0;
    for(auto const &p:buffers) if(!p.first.compare(0,prefix.size(),prefix)) bytes+=p.second.size;
    return bytes;
  }
  template<class T> cl_mem reserve(const std::string &name, u64 count, size_t cap=SIZE_MAX) {
    if(count>SIZE_MAX/sizeof(T)) throw std::overflow_error("Buffer size");
    size_t size=std::max<size_t>(1,size_t(count))*sizeof(T);
    if(size>cap) throw std::length_error(name+" exceeds buffer budget");
    auto &b=buffers[name];
    if(b.size<size || b.size>cap) {
      // A capped window is renewed only at a consumed layer or cluster boundary.
      if(cap!=SIZE_MAX && b.mem) {
        clReleaseMemObject(b.mem);
        allocated-=b.size;
        b={};
      }
      cl_int rc;
      cl_mem mem=clCreateBuffer(context,CL_MEM_READ_WRITE,size,nullptr,&rc);
      checkCL(rc,name.c_str());
      if(b.mem) clReleaseMemObject(b.mem);
      allocated=allocated-b.size+size;
      peak=std::max(peak,allocated);
      b={mem,size};
    }
    return b.mem;
  }
  template<class T> cl_mem upload(const char *name, const std::vector<T> &v) {
    cl_mem b=reserve<T>(name,v.size());
    write(b,v.data(),v.size()*sizeof(T));
    return b;
  }
  // Nonblocking. The caller owns the immutable source until completion.
  void write(cl_mem mem,const void *p,size_t bytes,size_t offset=0,cl_event *done=nullptr) {
    if(bytes) checkCL(clEnqueueWriteBuffer(queue,mem,CL_FALSE,offset,bytes,p,0,nullptr,done),"write");
    uploadedBytes+=bytes;
  }
  // A transient spill page has no lifetime past the upload.
  void writePage(cl_mem mem,const void *p,size_t bytes) {
    if(bytes) checkCL(clEnqueueWriteBuffer(queue,mem,CL_TRUE,0,bytes,p,0,nullptr,nullptr),"time page");
    uploadedBytes+=bytes;
  }
  void read(cl_mem mem,void *p,size_t bytes,size_t offset=0) {
    if(bytes) checkCL(clEnqueueReadBuffer(queue,mem,CL_TRUE,offset,bytes,p,0,nullptr,nullptr),"read");
    readBytes+=bytes;
  }
  // Keep p alive until the next blocking read on this in-order queue.
  void readAsync(cl_mem mem,void *p,size_t bytes,size_t offset=0) {
    if(bytes) checkCL(clEnqueueReadBuffer(queue,mem,CL_FALSE,offset,bytes,p,0,nullptr,nullptr),"readAsync");
    readBytes+=bytes;
  }
  template<class... Args> void launch(const char *name, size_t x, size_t local,
                                     size_t y, const Args &...args) {
    auto &kernel=kernels[name];
    if(!kernel) {
      cl_int rc;
      kernel=clCreateKernel(program,name,&rc);
      checkCL(rc,name);
    }
    cl_uint i=0;
    (checkCL(argument(kernel,i++,args),name),...);
    size_t g[2]={x,y}, l[2]={local,1};
    if(record) pending.emplace_back(name,nullptr);
    checkCL(clEnqueueNDRangeKernel(queue,kernel,y?2:1,nullptr,g,local?l:nullptr,
                                   0,nullptr,record?&pending.back().second:nullptr),name);
    ++launches;
  }
  void copy(cl_mem src,cl_mem dst,size_t bytes,size_t offset) {
    checkCL(clEnqueueCopyBuffer(queue,src,dst,0,offset,bytes,0,nullptr,nullptr),"copy");
  }
  void drain() {clFinish(queue);}
  void finish() {checkCL(clFinish(queue),"finish");}
  // Optional profiling. Read timestamps only after the end of the run.
  void clearEvents() {
    for(auto &e:pending) if(e.second) clReleaseEvent(e.second);
    pending.clear();
    record=false;
  }
  void beginEvents() {clearEvents();record=true;}
  template<class Visitor> void visitEvents(Visitor visit) {
    for(const auto &e:pending) {
      cl_ulong start=0,end=0;
      checkCL(clGetEventProfilingInfo(e.second,CL_PROFILING_COMMAND_START,sizeof(start),&start,nullptr),"event start");
      checkCL(clGetEventProfilingInfo(e.second,CL_PROFILING_COMMAND_END,sizeof(end),&end,nullptr),"event end");
      if(end<start) throw std::runtime_error("Reversed OpenCL timestamps");
      visit(e.first,start,end);
    }
    clearEvents();
  }
};

} // namespace drt_example
