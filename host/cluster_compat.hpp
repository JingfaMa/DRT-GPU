/* 为聚类模块提供兼容的排序与哈希表访问，处理比较回调和未对齐的哈希槽位。 */
#ifndef DRT_CLUSTER_COMPAT_HPP
#define DRT_CLUSTER_COMPAT_HPP

/* Forced include for the original cluster.cpp only. Keep the original
 * geometry, sorting keys, vector, C hash table and allocation routines. */
#include "cluster_platform.h"
#include <algorithm>
#include <cassert>
#include <cstdlib>
#include <cstring>
#include "utils/function.hpp"
#include "utils/hashtab.hpp"
#include "utils/vector.hpp"

namespace drt::utils {
  using ::utils::min;
  using ::utils::max;
  using ::utils::vector;

  /* cluster.cpp passes a count. The upstream three-argument sort treats
   * count as an inclusive high index. Keep ties in the incoming order. */
  template<class T, class Compare>
  void sort(T *a, u32 count, Compare compare) {
    std::stable_sort(a, a + count, [&](T const &x, T const &y) {
      // The two read-only lambdas in cluster.cpp accept mutable pointers.
      return compare(const_cast<T *>(&x), const_cast<T *>(&y)) < 0;
    });
  }

  /* C table slots have a one-byte tag before the payload. Do not access
   * a slot as an aligned Cluster::Map, even on a rehash. Also use actual
   * C callback signatures rather than calling through a cast pointer. */
  template<class T> struct hashtab {
    ::hashtab_t table{};
    static i32 compare(void const *a, void const *b) {
      T x, y;
      std::memcpy(&x, a, sizeof(x));
      std::memcpy(&y, b, sizeof(y));
      return T::compare(&x, &y);
    }
    static u32 hash(void const *a) {
      T x;
      std::memcpy(&x, a, sizeof(x));
      return T::hash(&x);
    }
    void init(i32 (*cmp)(T const *, T const *), u32 (*h)(T const *),
              void (*kill)(T *), u32 count) {
      if (cmp != T::compare || h != T::hash || kill)
        std::abort(); // adapter is specific to Cluster::Map
      ::hashtab_init(&table, sizeof(T), compare, hash, nullptr, count);
    }
    void const *find(T *item) { return ::hashtab_find(&table, item); }
    void insert(T *item) { ::hashtab_insert(&table, item); }
    void free() { ::hashtab_kill(&table); }
  };
}
#endif
