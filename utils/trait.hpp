
#ifndef _DRT_UTILS_TRAIT_HPP_
#define _DRT_UTILS_TRAIT_HPP_

namespace utils {
  template <typename T>
  struct remove_const
  {
    using type = T;
  };

  template <typename T>
  struct remove_const<T const>
  {
    using type = T;
  };


  template <typename T>
  struct remove_reference
  {
    using type = T;
  };

  template <typename T>
  struct remove_reference<T &>
  {
    using type = T;
  };

  template <typename T>
  struct remove_reference<const T &>
  {
    using type = T;
  };

  template <typename T>
  struct remove_reference<T &&>
  {
    using type = T;
  };


  template <typename T>
  struct remove_pointer
  {
    using type = T;
  };

  template <typename T>
  struct remove_pointer<T *>
  {
    using type = T;
  };

  template <typename T>
  struct remove_pointer<T *const>
  {
    using type = T;
  };
}

#endif
