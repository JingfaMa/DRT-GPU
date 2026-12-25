#ifndef _DRT_UTILS_FUNCTION_HPP_
#define _DRT_UTILS_FUNCTION_HPP_

#include <cmath>
#include <cstring>
#include "pair.hpp"
#include "string.hpp"
#include "swap.hpp"
#include "types.h"
#include "hashtab.h"
#include "utils.h"

namespace utils {
  /* quick sort */
  template <typename T, typename Info>
  void sort(T *arr, u32 low, u32 high, Info *info,
            i32 (Info::*m)(T const *, T const *) noexcept)
    noexcept
  {
    if (low < high) {
      u32 i = (low + high) >> 1;
      T pivot = arr[i];
      utils::swap(&arr[i], &arr[high]);
      i = low;
      for (u32 j = low; j < high; ++ j) {
        if ((info->*m)(&arr[j], &pivot) <= 0) {
          utils::swap(&arr[i], &arr[j]);
          ++ i;
        }
      }
      utils::swap(&arr[i], &arr[high]);
      sort(arr, low, i - 1, info, m);
      sort(arr, i + 1, high, info, m);
    }
  }

  template <typename T,  typename Info>
  void sort(T *arr, u32 low, u32 high, Info *info) noexcept
  {
    auto m = reinterpret_cast<i32 (Info::*)(T const *, T const *) noexcept>
      (&Info::operator ());
    sort(arr, low, high, info, m);
  }

  template <typename T, typename Info>
  void sort(T *arr, u32 low, u32 high, const Info *info) noexcept
  { sort(arr, low, high, const_cast<Info *>(info)); }

  template <typename T, typename Info>
  void sort(T *arr, u32 low, u32 high, Info info) noexcept
  { sort(arr, low, high, &info); }

  template <typename T, typename Info>
  void sort(T *arr, u32 num, Info *info) noexcept
  { sort(arr, 0, num, info); }

  template <typename T, typename Info>
  void sort(T *arr, u32 num, const Info *info) noexcept
  { sort(arr, 0, num, info); }

  template <typename T, typename Info>
  void sort(T *arr, u32 num, Info info) noexcept
  { sort(arr, 0, num, &info); }

  /* binary search */
  template <typename T, typename Info>
  T *search(T const *key, T *arr, u32 low, u32 high, Info *info,
            i32 (Info::*mp)(T const *, T const *) noexcept)
    noexcept
  { /* assume the array is sorted; [low, high) */
    assert(high >= low);
    for (i64 l = low, h = high;;) {
      if (l == h)
        return nullptr;
      i64 m = (l + h) >> 1;
      i32 i = (info->*mp)(key, arr + m);
      if (i == 0)
        return arr + m;
      if (i > 0)
        l = m + 1;
      else
        h = m;
    }
  }

  template <typename T, typename Info>
  T *search(T const *key, T *arr, u32 low, u32 high, Info *info) noexcept
  {
    auto m = reinterpret_cast<i32 (Info::*)(T const *, T const *) noexcept>
      (&Info::operator ());
    return search(key, arr, low, high, info, m);
  }

  template <typename T, typename Info>
  T *search(T const *key, T *arr, u32 low, u32 high, Info const *info) noexcept
  { return search(key, arr, low, high, const_cast<Info *>(info)); }

  template <typename T, typename Info>
  T *search(T const *key, T *arr, u32 low, u32 high, Info info) noexcept
  { return search(key, arr, low, high, &info); }

  template <typename T, typename Info>
  T *search(T const *key, T *arr, u32 num, Info *info) noexcept
  { return search(key, arr, 0, num, info); }

  template <typename T, typename Info>
  T *search(T const *key, T *arr, u32 num, const Info *info) noexcept
  { return search(key, arr, 0, num, info); }

  template <typename T, typename Info>
  T *search(T const *key, T *arr, u32 num, Info info) noexcept
  { return search(key, arr, 0, num, &info); }

  /* binary range search */
  template <typename T, typename Info>
  utils::pair<T *, T *>
  range_search(T const *key, T *arr, u32 low, u32 high, Info *info,
               i32 (Info::*mp)(T const *, T const *) noexcept)
    noexcept
  {
    assert(high >= low);
    i64 l1 = low, h1 = high, m1;
    for (;;) {
      if (l1 == h1)
      	return utils::pair<T *, T *>(nullptr, nullptr);
      m1 = (l1 + h1) >> 1;
      i32 i = (info->*mp)(key, arr + m1);
      if (i == 0)
        break;
      if (i > 0)
        l1 = m1 + 1;
      else
        h1 = m1;
    }
    i64 l2 = l1, h2 = m1;
    for (;;) {
      if (l2 == h2)
        break;
      i64 m2 = (l2 + h2) >> 1;
      i32 i = (info->*mp)(key, arr + m2);
      assert(i <= 0);
      if (i == 0)
        h2 = m2;
      else if (l2 == m2)
        break;
      else l2 = m2;
    }
    i64 l3 = m1, h3 = h1;
    for (;;) {
      i64 m3 = (l3 + h3) >> 1;
      if (l3 == m3)
        break;
      i32 i = (info->*mp)(key, arr + m3);
      assert(i >= 0);
      if (i == 0)
        l3 = m3;
      else
        h3 = m3;
    }
    return utils::pair(arr + h2, arr + l3);
  }

  template <typename T, typename Info>
  utils::pair<T *, T *>
  range_search(T const *key, T *arr, u32 low, u32 high, Info *info) noexcept
  {
    auto m = reinterpret_cast<i32 (Info::*)(T const *, T const *) noexcept>
      (&Info::operator ());
    return range_search(key, arr, low, high, info, m);
  }

  template <typename T, typename Info>
  utils::pair<T *, T *>
  range_search(T const *key, T *arr, u32 low, u32 high, Info const *info) noexcept
  { return range_search(key, arr, low, high, const_cast<Info *>(info)); }

  template <typename T, typename Info>
  utils::pair<T *, T *>
  range_search(T const *key, T *arr, u32 low, u32 high, Info info) noexcept
  { return range_search(key, arr, low, high, &info); }

  template <typename T, typename Info>
  utils::pair<T *, T *>
  range_search(T const *key, T *arr, u32 num, Info *info) noexcept
  { return range_search(key, arr, 0, num, info); }

  template <typename T, typename Info>
  utils::pair<T *, T *>
  range_search(T const *key, T *arr, u32 num, const Info *info) noexcept
  { return range_search(key, arr, 0, num, info); }

  template <typename T, typename Info>
  utils::pair<T *, T *>
  range_search(T const *key, T *arr, u32 num, Info info) noexcept
  { return range_search(key, arr, 0, num, &info); }

  /* hash function */
  template <typename T>
  u32 hash(T t) noexcept
  {
    return ::hash(&t, sizeof(T));
  }

  template <typename T>
  u32 hash(T const *t) noexcept
  {
    return ::hash(t, sizeof(T));
  }

  template <>
  u32 hash(void const *v) noexcept {
    intptr_t i = reinterpret_cast<intptr_t>(v);
    return ::hash(&i, sizeof(i));
  }

  template <>
  u32 hash(char const *s) noexcept
  {
    return ::hash(s, strlen(s));
  }

  template <>
  u32 hash(utils::string const *s) noexcept
  {
    if (unlikely(s->size() == 0))
      return 0;
    return ::hash(s->unwrap(), s->size());
  }

  /* comparison function */
  template <typename T>
  i32 compare(T t1, T t2) noexcept
  {
    return memcmp(&t1, &t2, sizeof(T));
  }

  template <typename T>
  i32 compare(T const *t1, T const *t2) noexcept
  {
    return memcmp(t1, t2, sizeof(T));
  }

  template <>
  i32 compare(void const *v1, void const *v2) noexcept {
    intptr_t i1 = reinterpret_cast<intptr_t>(v1);
    intptr_t i2 = reinterpret_cast<intptr_t>(v2);
    if (i1 > i2)
      return 1;
    return i1 < i2 ? -1 : 0;
  }

  template <>
  i32 compare(utils::string const *s1, utils::string const *s2) noexcept
  {
    i32 i = ::strncmp(s1->unwrap(), s2->unwrap(), s1->size() <= s2->size() ? s1->size() : s2->size());
    if (i != 0)
      return i;
    if (s1->size() == s2->size())
      return 0;
    return s1->size() < s2->size() ? -1 : 1;
  }

  i32 compare(utils::string const *s1, char const *s)
    noexcept
  {
    utils::string s2;
    s2.wrap(s);
    return compare(s1, &s2);
  }

  i32 compare(char const *s, utils::string const *s2)
    noexcept
  {
    utils::string s1;
    s1.wrap(s);
    return compare(&s1, s2);
  }

  template <>
  i32 compare(i8 const *t1, i8 const *t2) noexcept
  {
    return *t1 - *t2;
  }

  template <>
  i32 compare(i8 t1, i8 t2) noexcept
  { return compare(&t1, &t2); }

  template <>
  i32 compare(u8 const *t1, u8 const *t2) noexcept
  {
    return (i8)(*t1 - *t2);
  }

  template <>
  i32 compare(u8 t1, u8 t2) noexcept
  { return compare(&t1, &t2); }

  template <>
  i32 compare(i16 const *t1, i16 const *t2) noexcept
  {
    return *t1 - *t2;
  }

  template <>
  i32 compare(i16 t1, i16 t2) noexcept
  { return compare(&t1, &t2); }

  template <>
  i32 compare(u16 const *t1, u16 const *t2) noexcept
  {
    return (i16)(*t1 - *t2);
  }

  template <>
  i32 compare(u16 t1, u16 t2) noexcept
  { return compare(&t1, &t2); }

  template <>
  i32 compare(i32 const *t1, i32 const *t2) noexcept
  {
    return *t1 - *t2;
  }

  template <>
  i32 compare(i32 t1, i32 t2) noexcept
  { return compare(&t1, &t2); }

  template <>
  i32 compare(u32 const *t1, u32 const *t2) noexcept
  {
    return (i32)(*t1 - *t2);
  }

  template <>
  i32 compare(u32 t1, u32 t2) noexcept
  { return compare(&t1, &t2); }

  template <>
  i32 compare(i64 const *t1, i64 const *t2) noexcept
  {
    i64 i = *t1 - *t2;
    if (i == 0)
      return 0;
    return i > 0 ? 1 : -1;
  }

  template <>
  i32 compare(i64 t1, i64 t2) noexcept
  { return compare(&t1, &t2); }

  template <>
  i32 compare(u64 const *t1, u64 const *t2) noexcept
  {
    i64 i = *t1 - *t2;
    if (i == 0)
      return 0;
    return i > 0 ? 1 : -1;
  }

  template <>
  i32 compare(u64 t1, u64 t2) noexcept
  { return compare(&t1, &t2); }

  template <>
  i32 compare(f32 const *t1, f32 const *t2) noexcept
  {
    if (std::isless(*t1, *t2))
      return -1;
    else if (std::isgreater(*t1, *t2))
      return 1;
    else return 0;
  }

  template <>
  i32 compare(f32 t1, f32 t2) noexcept
  { return compare(&t1, &t2); }

  template <>
  i32 compare(f64 const *t1, f64 const *t2) noexcept
  {
    if (std::isless(*t1, *t2))
      return -1;
    else if (std::isgreater(*t1, *t2))
      return 1;
    else return 0;
  }

  template <>
  i32 compare(f64 t1, f64 t2) noexcept
  { return compare(&t1, &t2); }

  template <>
  i32 compare(bool const *t1, bool const *t2) noexcept
  {
    return (*t1 ? 1 : 0) - (*t2 ? 1 : 0);
  }

  template <>
  i32 compare(bool t1, bool t2) noexcept
  { return compare(&t1, &t2); }

  template <typename T>
  T max(T const t1, T const t2) noexcept
  {
    return t1 < t2 ? t2 : t1;
  }

  template <>
  i8 max(i8 const t1, i8 const t2) noexcept
  {
    return t1 < t2 ? t2 : t1;
  }

  template <>
  u8 max(u8 const t1, u8 const t2) noexcept
  {
    return t1 < t2 ? t2 : t1;
  }

  template <>
  i16 max(i16 const t1, i16 const t2) noexcept
  {
    return t1 < t2 ? t2 : t1;
  }

  template <>
  u16 max(u16 const t1, u16 const t2) noexcept
  {
    return t1 < t2 ? t2 : t1;
  }

  template <>
  i32 max(i32 const t1, i32 const t2) noexcept
  {
    return t1 < t2 ? t2 : t1;
  }

  template <>
  u32 max(u32 const t1, u32 const t2) noexcept
  {
    return t1 < t2 ? t2 : t1;
  }

  template <>
  i64 max(i64 const t1, i64 const t2) noexcept
  {
    return t1 < t2 ? t2 : t1;
  }

  template <>
  u64 max(u64 const t1, u64 const t2) noexcept
  {
    return t1 < t2 ? t2 : t1;
  }

  template <>
  f32 max(f32 const t1, f32 const t2) noexcept
  {
    return std::isless(t1, t2) ? t2 : t1;
  }

  template <>
  f64 max(f64 const t1, f64 const t2) noexcept
  {
    return std::isless(t1, t2) ? t2 : t1;
  }

  template <typename T>
  T min(T const t1, T const t2) noexcept
  {
    return t1 < t2 ? t1 : t2;
  }

  template <>
  i8 min(i8 const t1, i8 const t2) noexcept
  {
    return t1 < t2 ? t1 : t2;
  }

  template <>
  u8 min(u8 const t1, u8 const t2) noexcept
  {
    return t1 < t2 ? t1 : t2;
  }

  template <>
  i16 min(i16 const t1, i16 const t2) noexcept
  {
    return t1 < t2 ? t1 : t2;
  }

  template <>
  u16 min(u16 const t1, u16 const t2) noexcept
  {
    return t1 < t2 ? t1 : t2;
  }

  template <>
  i32 min(i32 const t1, i32 const t2) noexcept
  {
    return t1 < t2 ? t1 : t2;
  }

  template <>
  u32 min(u32 const t1, u32 const t2) noexcept
  {
    return t1 < t2 ? t1 : t2;
  }

  template <>
  i64 min(i64 const t1, i64 const t2) noexcept
  {
    return t1 < t2 ? t1 : t2;
  }

  template <>
  u64 min(u64 const t1, u64 const t2) noexcept
  {
    return t1 < t2 ? t1 : t2;
  }

  template <>
  f32 min(f32 const t1, f32 const t2) noexcept
  {
    return std::isless(t1, t2) ? t1 : t2;
  }

  template <>
  f64 min(f64 const t1, f64 const t2) noexcept
  {
    return std::isless(t1, t2) ? t1 : t2;
  }
}

#endif
