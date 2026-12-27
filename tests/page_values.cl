/* 提供测试专用 Kernel，读取原始或字典编码时间页，验证 GPU 解码结果。 */
// Diagnostic only, never part of the scheduling program.
#include "program.cl"

kernel void checkPageValues(global u32 const *table, u32 format, u32 width, global u32 *out)
{
  u32 const i = get_global_id(0), row = i / width;
  struct InsertionData d = {0};
  d.layout.pitch = format;
  d.layout.codes = format > 1 ? table[format - 1 + row] : 0;
  d.times = format > 1 ? table : table + table[row];
  out[i] = pageValue(&d, i % width);
}
