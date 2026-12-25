
#ifndef _DRT_UTILS_VECTOR_H_
#define _DRT_UTILS_VECTOR_H_

#include <cstdlib>
#include "mem.h"
#include "types.h"
#include "utils.h"
#include "function.hpp"
#include "pair.hpp"
#include "swap.hpp"
#include "trait.hpp"

namespace utils {
  template <typename T>
  struct vector final
  {
    using element = typename utils::remove_const<T>::type;

    element *content;
    u32 sz;
    u32 msz;

    void init() noexcept {
      content = nullptr;
      sz = 0;
      msz = 0;
    }

    void free() noexcept {
      if (content != nullptr) {
        FREE(content);
        init();
      }
    }

    void clear() noexcept {
      sz = 0;
    }

    template <typename W> i32 iterate(W w) const noexcept
    { return iterate(&w); }

    template <typename W>
    i32 iterate(W *w) const noexcept
    {
      for (u32 i = 0; i < size(); ++ i) {
        i32 j = (*w)(at(i));
        if (j != 0)
          return j;
      }
      return 0;
    }

    template <typename W> i32 reverse_iterate(W w) const noexcept
    { return reverse_iterate(&w); }

    template <typename W>
    i32 reverse_iterate(W *w) const noexcept
    {
      for (u32 i = size(); i > 0;) {
        -- i;
        i32 j = (*w)(at(i));
        if (j != 0)
          return j;
      }
      return 0;
    }

    u32 size() const noexcept {
      return sz;
    }

    u32 capacity() const noexcept {
      return msz;
    }

    element *at(u32 idx) const noexcept {
      return content + idx;
    }

    element *last() const noexcept {
      assert(size() > 0);
      return at(size() - 1);
    }

    void reserve(u32 least, bool margin = true) noexcept {
      if (least <= msz)
        return;
      if (margin)
        least = leastsize(least);
      content = static_cast<element *>(REALLOC(content, sizeof(element) * least));
      ::memset(at(msz), 0, sizeof(element) * (least - msz));
      msz = least;
    }

    void append(const vector *vec) noexcept {
      reserve(sz + vec->size());
      ::memcpy(at(sz), vec->at(0), vec->size() * sizeof(element));
      sz += vec->size();
    }

    void append(const element *t) noexcept {
      reserve(sz + 1);
      content[sz] = *t;
      ++ sz;
    }

    void remove(u32 idx, u32 len) noexcept {
      assert(sz >= idx + len);
      sz -= len;
      ::memmove(at(idx), at(idx + len), sizeof(element) * (sz - idx));
    }

    void insert(u32 idx, element const *t, u32 len) noexcept {
      assert(idx <= sz);
      reserve(sz + len);
      ::memmove(at(idx + len), at(idx), sizeof(element) * (sz - idx));
      ::memcpy(at(idx), t, sizeof(element) * len);
    }

    void insert(u32 idx, element const *t) noexcept {
      assert(idx < sz);
      reserve(sz + 1);
      ::memmove(at(idx + 1), at(idx), sizeof(element) * (sz - idx));
      *at(idx) = *t;
    }

    void replace(u32 idx, element const *t) noexcept {
      content[idx] = *t;
    }

    void replace(u32 idx, u32 olen, element const *t, u32 nlen) noexcept {
      assert(idx + olen <= sz);
      if (olen < nlen)
        reserve(sz + (nlen - olen));
      ::memmove(at(idx + nlen), at(idx + olen), sizeof(element) * (sz - idx - olen));
      ::memcpy(at(idx), t, sizeof(element) * nlen);
    }

    void move(u32 from, u32 to, u32 len) noexcept { /* member-wise ror/rol */
      u32 i = from < to ? from : to;
      u32 range = (from < to ? to - from : from - to) + len;
      element *start = at(i);
      element *const a[4] = {
        from > to ? start + (range - 1) : start,
        from > to ? start + 1 : start,
        from > to ? start : start + 1,
        from > to ? start : start + (range - 1),
      };
      for (u32 reps = len; reps > 0; -- reps) {
        element t = *a[0];
        ::memmove(a[1], a[2], (range - 1) * sizeof(element));
        *a[3] = t;
      }
    }

    /*
     * These provides the append functionality for situations where
     * resource management might be involved.
     */
    template <typename Info>
    void append(Info *info, void (Info::*m)(element *) noexcept)
      noexcept
    {
      reserve(sz + 1);
      (info->*m)(content + sz);
      ++ sz;
    }

    template <typename Info>
    void append(Info const *info, void (Info::*m)(element *) const noexcept)
      noexcept
    {
      reserve(sz + 1);
      (info->*m)(content + sz);
      ++ sz;
    }

    /* quick sort */
    template <typename Info>
    void sort(Info *info) noexcept
    { utils::sort(content, 0, size(), info); }

    template <typename Info>
    void sort(const Info *info) noexcept
    { sort(const_cast<Info *>(info)); }

    template <typename Info>
    void sort(Info info) noexcept
    { sort(&info); }

    /* binary search */
    template <typename Info>
    element *search(element const *key, Info *info) noexcept
    { return search(key, content, 0, size(), info); }

    template <typename Info>
    element *search(element const *key, const Info *info) noexcept
    { return search(key, const_cast<Info *>(info)); }

    template <typename Info>
    element *search(element const *key, Info info) noexcept
    { return search(key, &info); }

    /* binary range search */
    template <typename Info>
    utils::pair<element *, element *>
    range_search(element const *key, Info *info) noexcept
    { return utils::range_search(key, content, 0, size(), info); }

    template <typename Info>
    utils::pair<element *, element *>
    range_search(element const *key, const Info *info) noexcept
    { return range_search(key, const_cast<Info *>(info)); }

    template <typename Info>
    utils::pair<element *, element *>
    range_search(element const *key, Info info) noexcept
    { return range_search(key, &info); }
  };
}

#endif
