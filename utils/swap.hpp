#ifndef _DRT_UTILS_SWAP_HPP_
#define _DRT_UTILS_SWAP_HPP_

namespace utils {
  template <typename T>
  void swap(T *t1, T *t2) noexcept {
    T temp = *t1;
    *t1 = *t2;
    *t2 = temp;
  }
}

#endif
