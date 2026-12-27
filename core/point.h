
#ifndef _DRT_POINT_H_
#define _DRT_POINT_H_

#include "utils/types.h"

#ifdef __cplusplus
extern "C" {
#endif

  struct __attribute__ ((packed,aligned(1))) Point {
    f32 x;
    f32 y;
  };

#ifdef __cplusplus
}
#endif
#endif /* _DRT_POINT_H_ */
