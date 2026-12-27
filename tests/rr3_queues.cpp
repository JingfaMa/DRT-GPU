/* 比较 src3 分段提交和工作项并行的 RR 结果、启动次数与耗时，检查对角线和补位。 */
// RR3 only. The device compiler receives the checked src3 Request and
// Event headers, the adapted buildRR kernel, and the src3 work-item entry.
#include "tests/grid_roads.hpp"
#include "rr_queue_pool.hpp"
#include "search_audit.hpp"
#include "host/rr_input.hpp"

namespace {
using namespace src3_fixture;
using drt::src3::RRData;
using rr_bench::Pool;
using Timer=std::chrono::steady_clock;

struct Job {
  u32 no,base,sz;
  size_t offset;              // u32 index into the aligned staging array
  cl_mem times,row;
};

// An aligned sub-buffer gives buildRR the first time of this segment and
// the first byte of the whole OUTPUT ROW, as required by its two indices.
struct Plan {
  RRData const &in;
  size_t pitch;               // bytes
  std::vector<Job> jobs;
  std::vector<cl_mem> slices;
  std::vector<u32> staging;
  std::vector<u8> zeros;
  cl_mem requests,records,rows,dense;
  cl_mem slice(cl_mem parent,size_t origin,size_t bytes) {
    cl_buffer_region r{origin,bytes};
    cl_int rc;
    auto b=clCreateSubBuffer(parent,0,CL_BUFFER_CREATE_TYPE_REGION,&r,&rc);
    require(rc,"src3 sub-buffer");
    slices.push_back(b);
    return b;
  }
  Plan(Pool &pool,RRData const &data,bool split):in(data) {
    auto &q=*pool.q[0];
    const size_t align=pool.alignment*sizeof(u32);
    pitch=(in.bytes()+align-1)/align*align;
    zeros.resize(in.n*pitch);
    requests=q.reserve<::Request>("src3-orders",in.n);
    rows=q.reserve<u8>("src3-pitched",zeros.size());
    dense=q.reserve<u8>("src3-dense",size_t(in.n)*in.bytes());
    // First piece ends at a byte boundary. Only the final piece can be
    // short. For up to 8 orders there is one indivisible byte.
    const u32 cut=split?(in.bytes()/2)*8:0;
    size_t offset=0;
    for(u32 i=0;i<in.n;++i) {
      auto row=slice(rows,i*pitch,in.bytes());
      auto add=[&](u32 base,u32 sz) {
        if(base%8 || !sz || (base+sz!=in.n && sz%8))
          throw std::logic_error("unaligned src3 RR interval");
        offset=(offset+pool.alignment-1)/pool.alignment*pool.alignment;
        jobs.push_back({i,base,sz,offset,nullptr,row});
        offset+=7*sz;
      };
      if(cut) add(0,cut);
      add(cut,in.n-cut);
    }
    staging.resize(offset);
    records=q.reserve<u32>(split?"src3-segments":"src3-lines",staging.size());
    for(auto &j:jobs)
      j.times=slice(records,j.offset*sizeof(u32),7*j.sz*sizeof(u32));
  }
  Plan(const Plan&)=delete;
  Plan& operator=(const Plan&)=delete;
  ~Plan(){for(auto mem:slices) clReleaseMemObject(mem);}
  void upload(Queue &q) {
    for(auto &j:jobs)
      std::copy_n(in.times.data()+7*(size_t(j.no)*in.n+j.base),7*j.sz,staging.data()+j.offset);
    q.write(requests,in.requests.data(),in.n*sizeof(::Request));
    q.write(records,staging.data(),staging.size()*sizeof(u32));
    q.write(rows,zeros.data(),zeros.size());
  }
  void dispatch(Pool &pool,unsigned count) {
    // Keep each row on its own in-order queue. Disjoint rows never use
    // the same non-atomic byte. buildRR processes its range with a single work-item.
    for(auto const &j:jobs)
      pool.q[j.no%count]->launch("buildRR",1,1,0,requests,j.times,in.Tk,j.no,j.base,j.sz,j.row);
  }
  cl_mem compact(Pool &pool) {
    if(pitch==in.bytes()) return rows;
    const size_t start[3]={},region[3]={in.bytes(),in.n,1};
    CL_CHECK(clEnqueueCopyBufferRect(pool.raw[0],rows,dense,start,start,region,pitch,0,
                                     in.bytes(),0,0,nullptr,nullptr));
    return dense;
  }
};

struct Method { const char *name; unsigned count; Plan *plan; };

void trace(Pool &pool,const Method &m,u32 n,int round) {
  size_t events=0;
  for(unsigned i=0;i<m.count;++i)
    pool.q[i]->visitEvents([&](const std::string &name,cl_ulong a,cl_ulong b) {
      if(name!=(m.plan?"buildRR":"buildRRParallel3")) throw std::logic_error("unexpected entry");
      ++events;
      if(round>0) std::printf("EVENT %s %u %u %d %u %llu %llu\n",m.name,m.count,n,round,i,
                              (unsigned long long)a,(unsigned long long)b);
    });
  if(events!=(m.plan?m.plan->jobs.size():1)) throw std::logic_error("event count");
}

// All inputs stay in scope until the final finish on queue 0.
struct Bench {
  Pool &pool;
  Queue &q;
  RRData const &in;
  Plan split,row;
  std::vector<Method> methods;
  std::vector<u8> got,dirty;
  cl_mem target,requests,records;
  Bench(Pool &p,RRData const &data):pool(p),q(*p.q[0]),in(data),
      split(pool,in,true),row(pool,in,false),got(size_t(in.n)*in.bytes()),dirty(row.zeros.size(),255) {
    for(auto *plan:{&split,&row}) for(unsigned count:{1u,2u,4u,8u})
      if(count<=in.n) methods.push_back({plan==&split?"split":"row",count,plan});
    methods.push_back({"parallel",1,nullptr});
    target=q.reserve<u8>("src3-parallel",got.size());
    requests=q.reserve<::Request>("src3-input",in.n);
    records=q.reserve<u32>("src3-seven",in.times.size());
  }
  void upload(Plan *plan) {
    if(plan) plan->upload(q);
    else {
      q.write(requests,in.requests.data(),in.n*sizeof(::Request));
      q.write(records,in.times.data(),in.times.size()*sizeof(u32));
    }
  }
  cl_mem execute(Method const &m,bool resident,bool profile,int round,u32 edges) {
    auto plan=m.plan;
    auto count=m.count;
    if(plan) {
      q.write(plan->rows,dirty.data(),dirty.size());
      q.write(plan->dense,dirty.data(),got.size());
    } else q.write(target,dirty.data(),got.size());
    if(resident) upload(plan);
    q.finish();
    if(profile) for(unsigned i=0;i<count;++i) pool.q[i]->beginEvents();
    u32 before=0,after=0;
    for(unsigned i=0;i<count;++i) before+=pool.q[i]->launches;
    const auto start=Timer::now();
    if(!resident) {
      upload(plan);
      pool.ready(count);
    }
    cl_mem out=target;
    if(plan) {
      plan->dispatch(pool,count);
      if(resident) {
        if(count>1) for(unsigned i=0;i<count;++i) CL_CHECK(clFlush(pool.raw[i]));
        for(unsigned i=1;i<count;++i) pool.q[i]->finish();
      } else {
        pool.join(count);
        out=plan->compact(pool);
      }
    } else {
      q.launch("buildRRParallel3",size_t(searchWords(in.n))*32,32,in.n,
               requests,records,in.Tk,in.n,0u,target);
    }
    q.finish();
    const double ms=std::chrono::duration<double,std::milli>(Timer::now()-start).count();
    for(unsigned i=0;i<count;++i) after+=pool.q[i]->launches;
    if(after-before!=(plan?plan->jobs.size():1)) throw std::logic_error("wrong number of launches");
    if(profile) trace(pool,m,in.n,round);
    if(resident && plan) out=plan->compact(pool);
    if(round>0) std::printf("SAMPLE %s %s %u %u %d %u %u %.8f\n",
                profile?"profile":resident?"resident":"stage",m.name,count,in.n,round,after-before,edges,ms);
    return out;
  }
  void verify(cl_mem out,Method const &m,std::vector<u8> const &expected) {
    q.read(out,got.data(),got.size());
    if(got!=expected) {
      auto k=std::mismatch(got.begin(),got.end(),expected.begin()).first-got.begin();
      std::fprintf(stderr,"mismatch %s q=%u n=%u row=%zu byte=%zu got=%02x expected=%02x\n",
                   m.name,m.count,in.n,size_t(k)/in.bytes(),size_t(k)%in.bytes(),got[k],expected[k]);
      throw std::logic_error("src3 bitmap != CPU");
    }
  }
};

// Feed the actual GPU bytes into the fixed downstream graph. This is
// outside both timed modes. The CPU never uploads a reference bitmap.
void downstream(Queue &q,Batch const &b,cl_mem bitmap,std::vector<u8> const &want,Method const &m) {
  u32 const n=b.cfg.num,w=searchWords(n),stride=(n+7)/8;
  cl_mem words=q.reserve<u32>("rr3-words",u64(n)*w);
  q.launch("packRR3Words",w,0,n,bitmap,n,words);
  auto graph=runRRV(q,b,words);
  auto normal=runBeamSearch(q,graph,{});
  if(graph.rr!=words || graph.flags || normal.flags) throw std::logic_error("RR-V or Search flags");
  auto rr=get<u32>(q,words,size_t(n)*w);
  for(u32 i=0;i<n;++i) for(u32 j=0;j<w*32;++j) {
    bool expected=j<n && ((want[i*stride+j/8]>>(j%8))&1);
    if(searchBit(rr.data(),n,i,j)!=expected) throw std::logic_error("src3 byte-to-word conversion");
  }
  Audit audit(b,q,rr);
  audit.quiet=true;
  std::vector<u32> fast(size_t(w)*b.cfg.nvehs);
  for(auto j:audit.jobs()) fast[j.task.veh*w+j.link.col/32]|=1u<<(j.link.col%32);
  if(fast!=get<u32>(q,graph.fast,fast.size())) throw std::logic_error("Fast bitmap");
  auto debug=runBeamSearch(q,graph,[&](const Inspect &s){audit.layer(s);});
  audit.verify(debug);
  audit.verify(normal);
  if(readRV(q,graph)!=audit.potential) throw std::logic_error("RV mismatch");
  std::printf("CHECK src3 %s q=%u n=%u Fast=%u RV=%u Full=%u Search_layers=%u CPU_match=1\n",
              m.name,m.count,n,graph.first.layer.num,graph.edges,audit.total,normal.layers);
}

void run(Pool &pool,u32 n,bool profile,bool resident,int warm,int repeat) {
  auto s=scenario(n,3,5);
  Roads roads;
  RoutingScope scope(roads);
  // Only vehicle inputs and the order index mapping of this fixture are
  // used here. RR3 times come directly from Dijkstra and native Requests.
  auto fixture=s.prepare({timeS,timeM,timeP},s.bindings());
  auto const &b=fixture.batch;
  auto in=drt::src3::makeRR(s.reqs,b.members,b.Tk,roads);
  if(in.n!=n || !b.rr.empty()) throw std::logic_error("bad fixture");
  std::vector<u8> expected(size_t(n)*in.bytes());
  u32 edges=0;
  Roads replay;
  for(u32 i=0;i<n;++i) for(u32 j=0;j<n;++j)
    if(i!=j && edge(replay,b.reqs[b.members[i]],b.reqs[b.members[j]],b.Tk)) {
      expected[i*in.bytes()+j/8]|=1u<<(j%8);
      ++edges;
    }
  Bench bench(pool,in);
  const char *mode=profile?"profile":resident?"resident":"stage";
  std::printf("INPUT n=%u edges=%u pairs=%u stride_bytes=%u row_bytes=%zu split_bytes=%zu parallel_bytes=%zu\n",
         n,edges,n*(n-1),in.bytes(),bench.row.staging.size()*4,bench.split.staging.size()*4,in.times.size()*4);
  for(int round=1-warm;round<=repeat;++round) {
    for(size_t k=0;k<bench.methods.size();++k) {
      auto const &m=bench.methods[(k+round+warm-1)%bench.methods.size()];
      auto bitmap=bench.execute(m,resident,profile,round,edges);
      bench.verify(bitmap,m,expected);
    }
    std::fflush(stdout);
  }
  if(n==65 && !resident && !profile) {
    for(auto const &m:bench.methods) {
      auto bitmap=bench.execute(m,false,false,0,edges);
      downstream(bench.q,b,bitmap,expected,m);
    }
  }
  std::printf("PASS mode=%s n=%u warm=%d repeat=%d src3 all bytes incl diagonal and padding\n",
              mode,n,warm,repeat);
}

// An isolated feasible sequence at an exact deadline, followed by one
// failure for each of its three driven legs. Target order is src3.
void limits(Pool &pool) {
  const u32 examples[3][7]={{2,5,3,5,4,2,4},{2,5,6,2,4,4,1},{9,1,8,5,1,5,0}};
  const u32 legs[3][3]={{0,2,5},{0,3,6},{1,4,3}};
  auto s=rawScenario(2,0,5);
  for(auto &r:s.reqs) {
    r.pickup.t_requested=1000;
    r.pickup.W_max=2;
    r.dropoff.D_max=0;
  }
  s.reqs[0].pickup.W_max=0;
  RRData in{s.reqs,std::vector<u32>(28,UINT32_MAX),2,1000};
  Bench test(pool,in);
  for(unsigned k=0;k<3;++k) for(unsigned missing=0;missing<5;++missing) {
    std::copy_n(examples[k],7,in.times.begin()+7);
    if(missing>0 && missing<=3) in.times[7+legs[k][missing-1]]=UINT32_MAX;
    in.Tk=missing==4?1001:1000;
    std::vector<u8> want{(u8)(missing?0:2),0};
    for(auto const &m:test.methods) test.verify(test.execute(m,false,false,0,0),m,want);
  }
  std::puts("PASS src3 time slots, three sequences, directed unreachable legs, expired rows, exact limits");
}
} // namespace

int main(int argc,char **argv) {
  auto program=std::getenv("DRT_RR3_PROGRAM");
  if(!program) { std::fprintf(stderr,"Run sh tests/bench_rr3_queues.sh\n"); return 1; }
  bool quick=std::getenv("DRT_RR_QUICK");
  for(bool profile:{false,true}) {
    auto rc=testGPUDevice(argc,argv,program,[&](cl_context c,cl_command_queue q,cl_program p,cl_device_id dev) {
      Pool pool(c,q,p,dev,profile);
      if(!profile) {
        limits(pool);
        for(u32 n:{1u,2u,7u,9u,15u,16u,17u,31u,33u,64u}) run(pool,n,false,false,1,0);
      }
      for(u32 n:{8u,32u,65u,129u,257u}) {
        if(quick && n!=8 && n!=65) continue;
        run(pool,n,profile,false,quick?1:profile?2:5,quick?1:profile?5:27);
        if(!profile) run(pool,n,false,true,quick?1:5,quick?1:27);
      }
    },profile);
    if(rc) return rc;
  }
  std::puts("PASS all RR queue comparisons");
}
