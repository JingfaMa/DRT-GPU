#pragma once
#include "gpu/types.h"
#include <stdexcept>

namespace drt_example {
inline u32 narrow(u64 n) {
  if(n>UINT32_MAX) throw std::overflow_error("Search buffer index exceeds 32 bits");
  return u32(n);
}
}
