/* 在把长度或偏移缩小为 32 位设备下标前检查是否越界。 */
#pragma once
#include "gpu/types.h"
#include <stdexcept>

namespace drt_example {
inline u32 narrow(u64 n) {
  if(n>UINT32_MAX) throw std::overflow_error("Search buffer index exceeds 32 bits");
  return u32(n);
}
}
