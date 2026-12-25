
#ifndef _DRT_UTILS_ITERATE_HPP_
#define _DRT_UTILS_ITERATE_HPP_

#include "types.h"

namespace utils {
  /*
   * This provides C++ compliant ways to iterate the implemented C data
   * structures - hashtab, queue, and tree.
   */

  template <typename Cont, typename Info>
  i32 iterate(Cont *cont,
              i32 (*c_func)(typename Cont::container *,
                            i32 (*)(void *info, void *),
                            void *info),
              Info *info,
              i32 (Info::*m)(typename Cont::element *) noexcept)
    noexcept
  {
    using C = typename Cont::container;
    using E = typename Cont::element;
    auto info2 = [info, m](E *t) noexcept -> i32 {
      return (info->*m)(t);
    };
    using I = decltype(&info2);
    i32 (*func)(I, E *) = [](I info, E *t) noexcept -> i32 {
      return info->operator ()(t);
    };
    return reinterpret_cast<i32 (*)(C *, i32 (*)(I, E *), I)>
      (c_func)(cont->the(), func, &info2);
  }

  template <typename Cont, typename Info>
  i32 iterate(Cont *cont,
              i32 (*c_func)(typename Cont::container *,
                            i32 (*)(void *info, void *),
                            void *info),
              Info *info) noexcept
  {
    using E = typename Cont::element;
    auto m = reinterpret_cast<i32 (Info::*)(E *) noexcept>(&Info::operator());
    return iterate(cont, c_func, info, m);
  }

  template <typename Cont, typename Info>
  i32 iterate(Cont *cont,
              i32 (*c_func)(typename Cont::container *,
                            i32 (*)(void *info, void *),
                            void *info),
              const Info *info) noexcept
  { return iterate(cont, c_func, const_cast<Info *>(info)); }

  template <typename Cont, typename Info>
  i32 iterate(Cont *cont,
              i32 (*c_func)(typename Cont::container *,
                            i32 (*)(void *info, void *),
                            void *info),
              Info info) noexcept
  { return iterate(cont, c_func, &info); }

  /* This is for iteration of btree and bptree. */
  template <typename Cont, typename Info>
  i32 iterate(Cont *cont,
              i32 (*c_func)(typename Cont::container *,
                            typename Cont::position *,
                            i32 (*)(void *info, const void *),
                            void *info),
              Info *info,
              typename Cont::position *pos,
              i32 (Info::*m)(typename Cont::element *) noexcept)
    noexcept
  {
    using C = typename Cont::container;
    using E = typename Cont::element;
    using P = typename Cont::position;
    auto info2 = [info, m](E *t) noexcept -> i32 {
      return (info->*m)(t);
    };
    using I = decltype(&info2);
    i32 (*func)(I, E *) = [](I info, E *t) noexcept -> i32 {
      return info->operator ()(t);
    };
    return reinterpret_cast<i32 (*)(C *, P *, i32 (*)(I, E *), I)>
      (c_func)(cont->the(), pos, func, &info2);
  }

  template <typename Cont, typename Info>
  i32 iterate(Cont *cont,
              i32 (*c_func)(typename Cont::container *,
                            typename Cont::position *,
                            i32 (*)(void *info, const void *),
                            void *info),
              Info *info,
              typename Cont::position *pos) noexcept
  {
    using E = typename Cont::element;
    auto m = reinterpret_cast<i32 (Info::*)(E *) noexcept>(&Info::operator ());
    return iterate(cont, c_func, info, pos, m);
  }

  template <typename Cont, typename Info>
  i32 iterate(Cont *cont,
              i32 (*c_func)(typename Cont::container *,
                            typename Cont::position *,
                            i32 (*)(void *info, const void *),
                            void *info),
              const Info *info,
              typename Cont::position *pos) noexcept
  { return iterate(cont, c_func, const_cast<Info *>(info), pos); }

  template <typename Cont, typename Info>
  i32 iterate(Cont *cont,
              i32 (*c_func)(typename Cont::container *,
                            typename Cont::position *,
                            i32 (*)(void *info, const void *),
                            void *info),
              Info info,
              typename Cont::position *pos) noexcept
  { return iterate(cont, c_func, &info, pos); }
}

#endif
