
#include "utils/types.h"
#include "event.h"
#include "request.h"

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
 * Note: except the last portion, all other portions must have a size of
 * multiplier of 8.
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
 * (0) pu(a)->pu(b), (1) pu(a)->do(a),
 * (2) pu(b)->do(a), (3) pu(b)->do(b),
 * (4) do(a)->pu(b), (5) do(a)->do(b),
 * (6) do(b)->do(a).
 *
 * Let the specific request to be `a' and the portion of requests to be
 * b_0, b_1, ..., b_{sz-1}. Then `times' is organized as the following.
 * The first 7 elements denote travel time for `b_0'
 * in the aforementioned order. Then the next 7 elements are for `b_1'.
 * Things repeat till `b_{sz-1}'.
 */
kernel void buildRR
(global struct Request const *reqs,
 global u32 const *times,
 u32 Tk,
 u32 no,
 u32 base,
 u32 sz,
 global u8 *bitmap)
{ /* Except the last portion, it is strictly required that `sz % 8 == 0'. */
  typeof(reqs[0]) a = reqs[no];
  for (u32 i = 0; i < sz; ++ i) {
    typeof(reqs) b = reqs + (base + i);
    typeof(*bitmap) j = 0; // non-existent edge
    /* (0) pu(a), pu(b), do(a), do(b) */
    bool b = (times[i * 7 + 0] != -1);
    b = b && (times[i * 7 + 2] != -1);
    b = b && (times[i * 7 + 5] != -1);
    b = b && (Tk <= a.pickup.t_requested + a.pickup.W_max);
    b = b && (times[i * 7 + 0] + times[i * 7 + 2] <= times[i * 7 + 1] + a.dropoff.D_max);
    b = b && (Tk + times[i * 7 + 0] <= b->pickup.t_requested + b->pickup.W_max);
    b = b && (times[i * 7 + 2] + times[i * 7 + 5] <= times[i * 7 + 3] + b->dropoff.D_max);
    j = b ? 1 : j;
    /* (1) pu(a), pu(b), do(b), do(a) */
    b = (times[i * 7 + 0] != -1);
    b = b && (times[i * 7 + 3] != -1);
    b = b && (times[i * 7 + 6] != -1);
    b = b && (Tk <= a.pickup.t_requested + a.pickup.W_max);
    b = b && (times[i * 7 + 0] + times[i * 7 + 3] + times[i * 7 + 6] <= times[i * 7 + 1] + a.dropoff.D_max);
    b = b && (Tk + times[i * 7 + 0] <= b->pickup.t_requested + b->pickup.W_max);
    //b = b && (times[i * 7 + 3] <= times[i * 7 + 3] + b->dropoff.D_max);
    j = b ? 1 : j;
    /* (2) pu(a), do(a), pu(b), do(b) */
    b = (times[i * 7 + 1] != -1);
    b = b && (times[i * 7 + 4] != -1);
    b = b && (times[i * 7 + 3] != -1);
    b = b && (Tk <= a.pickup.t_requested + a.pickup.W_max);
    //b = b && (times[i * 7 + 1] <= times[i * 7 + 1] + a->dropoff.D_max);
    b = b && (Tk + times[i * 7 + 1] + times[i * 7 + 4] <= b->pickup.t_requested + b->pickup.W_max);
    //b = b && (times[i * 7 + 3] <= times[i * 7 + 3] + b->dropoff.D_max);
    j = b ? 1 : j;
    bitmap[(base + i) >> 3] |= j << ((base + i) & 0x7);
  }
}
