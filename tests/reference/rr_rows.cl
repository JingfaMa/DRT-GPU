/* 把 buildRR 的单行临时位图写入完整位图，并清空下一行使用的临时空间。 */
/* A row buffer bridges the original buildRR bitmap to the dense RR
 * required by Search. The first call only initializes scratch. Subsequent
 * calls commit the preceding row and clear scratch in the same pass. */
#include "gpu/types.h"
kernel void commitRRRow(global u32 *scratch, global u32 *rr, u32 const completed, u32 const words)
{
  u32 const w = (u32)get_global_id(0);
  if (w >= words)
    return;
  if (completed)
    rr[(u64)(completed - 1) * words + w] = scratch[w];
  scratch[w] = 0;
}
