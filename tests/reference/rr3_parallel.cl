/* 使用 src3 的原始订单布局和七项时间并行计算 RR，与 buildRR 的输出逐字节核对。 */
#ifndef DRT_SRC3_RR_PARALLEL_CL
#define DRT_SRC3_RR_PARALLEL_CL

/* RR3Request is the original src3 Request under a separate type name.
 * Both kernels consume seven travel times in src3 order, including an
 * unreachable record on the diagonal. One byte holds eight columns. */
static inline u32 rr3Feasible(global u32 const *t, u32 Tk, u32 delayA,
                              u32 latestB, u32 delayB)
{
  u32 const pp = t[0], directA = t[1], pd = t[2], directB = t[3];
  u32 const dp = t[4], dd = t[5], back = t[6];
  u32 const limitA = directA + delayA;
  u32 const common = (pp != -1u) & (Tk + pp <= latestB);
  u32 const b0 = (pd != -1u) & (dd != -1u) &
                 (pp + pd <= limitA) & (pd + dd <= directB + delayB);
  u32 const b1 = (directB != -1u) & (back != -1u) & (pp + directB + back <= limitA);
  u32 const b2 = (directA != -1u) & (dp != -1u) & (directB != -1u) &
                 (Tk + directA + dp <= latestB);
  return (common & (b0 | b1)) | b2;
}

/* Global (32 * ceil(n/32), rows), local (32,1). Each group produces up
 * to four bytes. All lanes, including padding, reach the same barrier. */
__attribute__ ((reqd_work_group_size(32, 1, 1)))
kernel void buildRRParallel3
(global struct RR3Request const *reqs, global u32 const *times,
 u32 Tk, u32 n, u32 no, global u8 *bitmap)
{
  u32 const lane = get_local_id(0), row = get_group_id(1);
  u32 const i = no + row, first = 32 * (u32)get_group_id(0);
  u32 const j = first + lane;
  global struct RR3Request const *a = reqs + i;
  u32 pass = 0;
  if (Tk <= a->pickup.t_requested + a->pickup.W_max && j < n && i != j) {
    global struct RR3Request const *b = reqs + j;
    pass = rr3Feasible(times + 7 * ((u64)row * n + j), Tk, a->dropoff.D_max,
                       b->pickup.t_requested + b->pickup.W_max, b->dropoff.D_max);
  }
  local u32 bits[32];
  bits[lane] = pass << (lane & 7);
  barrier(CLK_LOCAL_MEM_FENCE);
  u32 const bytes = n / 8 + (n % 8 != 0), col = first / 8 + lane;
  if (lane < 4 && col < bytes) {
    local u32 const *b = bits + 8 * lane;
    bitmap[(u64)i * bytes + col] = (u8)((b[0] | b[1]) | (b[2] | b[3]) |
                                        (b[4] | b[5]) | (b[6] | b[7]));
  }
}

/* Optional interface to the existing RR-V and Search word layout. No
 * readback and no dependence on host endianness. Outside RR timing. */
kernel void packRR3Words(global u8 const *bytes, u32 n, global u32 *words)
{
  u32 const col = get_global_id(0), row = get_global_id(1);
  u32 const stride = n / 8 + (n % 8 != 0);
  u32 value = 0;
  for (u32 i = 0; i < 4 && 4 * col + i < stride; ++i)
    value |= (u32)bytes[(u64)row * stride + 4 * col + i] << (8 * i);
  words[(u64)row * get_global_size(0) + col] = value;
}
#endif
