
#ifndef _DRT_ENGINE_HPP_
#define _DRT_ENGINE_HPP_

#include "utils/hashtab.h"
#include "request.h"

namespace drt {
  struct Cluster {
    struct __attribute__ ((aligned(4))) Map {
      u32 req; /* request's `id' */
      u32 cluster; /* index into `clusters' */
      static i32 compare(Map const *m1, Map const *m2) noexcept {
        i32 i;
        (i = m1->req - m2->req) || (i = m1->cluster - m2->cluster);
        return i;
      }
      static u32 hash(Map const *m) noexcept {
        return ::hash(m, sizeof(*m));
      }
    };
    u32 *ids; /* requests' `id' */
    u32 sz, msz;
  };

  extern "C" typedef u32 (*TimeS)(u32 from, u32 to);
  extern "C" typedef u32 (*TimeM)(u32 *result, u32 from, u32 *to, u32 sz);
  extern "C" typedef u32 (*TimeP)(u32 *result, u32 *from, u32 *to, u32 sz);

  /*
   * For the core engine, network related operations are achieved through
   * installed C callbacks. By doing this, the engine can be kept small,
   * flexible, and efficiently.
   */
  struct Engine {
    /*
     * Three travel time retrieval callbacks are provided.
     *
     * `timeS' is to retrieve the travel time from `from' to `to'.
     *
     * `timeM' is to retrieve travel time from `from' to nodes
     * denoted by `to' with number being indicated by `sz'.
     * The result is saved to `result' and the return value is
     * the number of travel time retrieved, which is `<= sz' and
     * indicates a premature if `<' is the case.
     *
     * `timeP' is to retrieve travel time for pairs. `from' denotes
     * pairs' from nodes. And `to' denotes pairs' to nodes. `sz' tells
     * the number of pairs. See above for explanation of `result' and
     * the return value.
     */
    TimeS timeS;
    TimeM timeM;
    TimeP timeP;

    Cluster *cluster(Request const *reqs, u32 num, f32 radius, u32 *sz) noexcept;
    static void free(Cluster *clusters, u32 sz) noexcept;
  };
}

#endif /* _DRT_ENGINE_HPP_ */
