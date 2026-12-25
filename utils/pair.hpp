#ifndef _DRT_UTILS_PAIR_HPP_
#define _DRT_UTILS_PAIR_HPP_

#include "trait.hpp"

namespace utils {
  template <typename T1, typename T2>
  struct pair final
  {
    using first_type = typename utils::remove_const<T1>::type;
    using second_type = typename utils::remove_const<T2>::type;
    first_type first;
    second_type second;
  };
}

#endif
