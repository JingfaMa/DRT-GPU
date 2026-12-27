/* 保存 src2 的逐行 RR 构建逻辑，作为并行算法 4 的设备端对照。 */

#include "gpu/types.h"
#include "gpu/event.h"
#include "gpu/request.h"

/*
 * This is an OpenCL implementation of Algorithm 4 -- RR graphc construction.
 * Suppse the $k^{th}$ cluster constructed is of $n$ requests.
 * Then the RR graph to be built is of no more than $n \ast (n-1)$ RR edges.
 * To build the RR graph, the whole work undergoes two divisions.
 * The first division is to divide into $n$ jobs, each of which is to build
 * RR edges from a specific request to the left $n-1$ requests.
 * The second division is to divide each divided job into even small jobs
 * or OpenCL tasks (kernel - `buildRR'), each of which is only in charge of
 * building RR edges to a portion of the left $n-1$ requests.
 *
 * For the kernel `buildRR', `reqs' is the cluster of requests, which is
 * represented as an array. `times' denote travel times to be used.
 * `Tk' is the current scheduling time. `no' is the given request's index
 * in `reqs'. `base' together with `sz', i.e. [base, base+sz), tells
 * the portion of `reqs', to which RR edges are being built.
 * To save space, constructed RR edges are represented with a bitmap.
 *
 * To explain the structure of `times', consider requests - `a' and `b'.
 * According to Algorithm 4, to determine whether a RR edge from `a' to `b'
 * exists, three sequences will be examined, namely
 * (0) pu(a), pu(b), do(a), do(b);
 * (1) pu(a), pu(b), do(b), do(a);
 * (2) pu(a), do(a), pu(b), do(b).
 * The three sequences imply 7 travel time, namely
 * (0) pu(a)->pu(b), (1) pu(b)->do(a), (2) do(a)->do(b),
 * (3) pu(b)->do(b), (4) do(b)->do(a),
 * (5) pu(a)->do(a), (6) do(a)->pu(b).
 *
 * Let the specific request to be `a' and the portion of requests to be
 * b_0, b_1, ..., b_{sz-1}. Then `times' is organized as the following.
 * The first 7 elements denote travel time for `a' and `b_0" in the
 * aforementioned order. Then the next 7 elements are for `a' and `b_1'.
 * Things repeats till `b_{sz-1}'.
 */
kernel void buildRR
(global struct Request const *reqs,
 global u32 const *times,
 u32 const Tk,
 u32 const no,
 u32 const base,
 u32 const sz,
 global u32 *bitmap)
{
  typeof(reqs) a = reqs + no;
  for (u32 i = 0; i < sz; ++ i) {
    typeof(reqs) b = reqs + (base + i);
    /* (0) pu(a), pu(b), do(a), do(b) */
    bool b0 = (times[i * 7] != -1);
    b0 = b0 && (times[i * 7 + 1] != -1);
    b0 = b0 && (times[i * 7 + 2] != -1);
    b0 = b0 && (Tk <= a->pickup.t + a->pickup.Wmax);
    b0 = b0 && (times[i * 7] + times[i * 7 + 1] <= times[i * 7 + 5] + a->dropoff.Dmax);
    b0 = b0 && (Tk + times[i * 7] <= b->pickup.t + b->pickup.Wmax);
    b0 = b0 && (times[i * 7 + 1] + times[i * 7 + 2] <= times[i * 7 + 3] + b->dropoff.Dmax);
    /* (1) pu(a), pu(b), do(b), do(a) */
    bool b1 = (times[i * 7] != -1);
    b1 = b1 && (times[i * 7 + 3] != -1);
    b1 = b1 && (times[i * 7 + 4] != -1);
    b1 = b1 && (Tk <= a->pickup.t + a->pickup.Wmax);
    b1 = b1 && (times[i * 7] + times[i * 7 + 3] + times[i * 7 + 4] <= times[i * 7 + 5] + a->dropoff.Dmax);
    b1 = b1 && (Tk + times[i * 7] <= b->pickup.t + b->pickup.Wmax);
    //b1 = b1 && (times[i * 7 + 3] <= times[i * 7 + 3] + b->dropoff.Dmax);
    /* (2) pu(a), do(a), pu(b), do(b) */
    bool b2 = (times[i * 7 + 5] != -1);
    b2 = b2 && (times[i * 7 + 6] != -1);
    b2 = b2 && (times[i * 7 + 3] != -1);
    b2 = b2 && (Tk <= a->pickup.t + a->pickup.Wmax);
    //b2 = b2 && (times[i * 7 + 5] <= times[i * 7 + 5] + a->dropoff.Dmax);
    b2 = b2 && (Tk + times[i * 7 + 5] + times[i * 7 + 6] <= b->pickup.t + b->pickup.Wmax);
    //b2 = b2 && (times[i * 7 + 3] <= times[i * 7 + 3] + b->dropoff.Dmax);
    b0 = b0 || b1 || b2;
    if (b0)
      bitmap[(base + i) / (sizeof(*bitmap) * 8)] |= 1 << ((base + i) % (sizeof(*bitmap) * 8));
  }
}
