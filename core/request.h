
#ifndef _DRT_REQUEST_H_
#define _DRT_REQUEST_H_

#include "utils/types.h"
#include "event.h"

#ifdef __cplusplus
extern "C" {
#endif

  /*
   * `u64' is used as time's type. Time's unit is determined to be second.
   */
  struct __attribute__((packed,aligned(1))) Request {
    u32 id; /* All requests are identified by `id'. */
    struct Event pickup;
    struct Event dropoff;
  };

#ifdef __cplusplus
}
#endif
#endif /* _DRT_REQUEST_H_ */
