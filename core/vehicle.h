
#ifndef _DRT_VEHICLE_H_
#define _DRT_VEHICLE_H_

#include "utils/types.h"
#include "event.h"

#ifdef __cplusplus
extern "C" {
#endif

  struct __attribute__ ((packed,aligned(1))) Vehicle {
    u32 id; /* vehicle's id */
    u32 node; /* current locating node */
    u16 cap; /* maximally allowed number of persons */
    u16 load; /* number of loaded persons */
    u32 msz, sz;
    struct Event seq[0];
    /*
     * The sequence of events is appended in the end. As a being service person
     * can at most introduce a pickup event and a dropoff event. Meanwhile,
     * in a DRT vehicle, a person is generally not allowed to stand, but seat.
     * Therefore, the sequence is pre-allocated, according to `seats'.
     * This is to say that, in general, `msz = 2 * seats'. In principle,
     * `msz' can be ignored. But, to accommendate situations where people
     * can stand, `msz' is kept. `sz' is the number of existing events.
     */ 
  };

#ifdef __cplusplus
}
#endif
#endif /* _DRT_VEHICLE_H_ */
