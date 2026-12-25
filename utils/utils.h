
#ifndef _DRT_UTILS_UTILS_H_
#define _DRT_UTILS_UTILS_H_

#include <stdbool.h>
#include <string.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__GNUC__) && __GNUC__ >= 7
#define FALL_THROUGH __attribute__((fallthrough))
#else
#define FALL_THROUGH ((void)0)
#endif

#ifndef likely
#define likely(_x) __builtin_expect((_x), 1)
#endif

#ifndef unlikely
#define unlikely(_x) __builtin_expect((_x), 0)
#endif

#define cast(_t, _v) ((_t)(_v))
#define barrier() ({ __asm__ __volatile__ ("":::"memory"); })

#if defined(__x86_64__)
#define cpu_pause() ({ __asm__ __volatile__ ("pause":::"memory"); })
#else
#error "platform not considered"
#endif

  __attribute__ ((always_inline))
  static inline void memswap(void *v1, void *v2, size_t sz) {
    for (u8 buf[128];;) {
      size_t i = sz > sizeof(buf) ? sizeof(buf) : sz;
      memcpy(buf, v1, i);
      memcpy(v1, v2, i);
      memcpy(v2, buf, i);
      sz -= i;
      if (sz == 0)
        return;
      v1 = (u8 *)v1 + i;
      v2 = (u8 *)v2 + i;
    }
  }

  /* least 2^n no less than the given value if non-zero or zero */
  __attribute__ ((always_inline))
  static inline u32 leastsize(u32 sz) {
    if (unlikely(__builtin_popcount(sz) <= 1))
      return sz;
    return (u32)(1 << (32 - __builtin_clz(sz)));
  }

#ifdef __cplusplus
}
#endif
#endif
