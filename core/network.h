
#ifndef _DRT_NETWORK_H_
#define _DRT_NETWORK_H_

#include "utils/types.h"
#include "point.h"

#ifdef __cplusplus
extern "C" {
#endif

  struct Node {
    u32 id; /* node's `id' */
    struct Point pos; /* node's position */
    /* add more if needed */
  };

  struct Link {
    u32 id; /* link's `id' */
    u32 from; /* from node */
    u32 to; /* to node */
    f32 cost;
    /* add more if needed */
  };

#ifdef __cplusplus
}
#endif
#endif /* _DRT_NETWORK_H_ */
