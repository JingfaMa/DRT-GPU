
#ifndef _DRT_EVENT_H_
#define _DRT_EVENT_H_

#include "utils/types.h"

#ifdef __cplusplus
extern "C" {
#endif

  struct __attribute__ ((packed,aligned(1))) Event {
    enum : u8 { PICKUP, DROPOFF, } kind; // pickup or dropoff
    f32 x, y; /* position */
    u32 node; /* node `id' */
    u8 q; /* number of requested persons; 255 */
    u32 T_max; /* planning-horizon length */
    union __attribute__ ((packed,aligned(1))) { /* add more if needed */
      struct __attribute__ ((packed,aligned(1))) {
        u32 t_requested; /* requested pickup time */
        u32 t_latest; /* latest pickup time */
        u32 W_max; /* latest allowed pickup */
      };
      struct __attribute__ ((packed,aligned(1))) {
        u32 t_actual; /* actual pickup time */
        u32 D_max; /* arrival delay limit */
        u32 pickup; /* pickup node */
        f32 varphi_max; /* maximum onboard detour factor */
      };
    };
  };

#ifdef __cplusplus
}
#endif
#endif /* _DRT_EVENT_H_ */
