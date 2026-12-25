#ifndef _DRT_UTILS_HASHTAB_HPP_
#define _DRT_UTILS_HASHTAB_HPP_

#include "hashtab.h"
#include "iterate.hpp"
#include "trait.hpp"

namespace utils {
  template <typename T>
  struct hashtab final
  { /* wrapper of the C hashtab_t */
    using container = ::hashtab_t;
    using element = typename utils::remove_const<T>::type;

    container ht;

    container *the() noexcept {
      return &ht;
    }

    void init() noexcept {
      *the() = HASHTAB_INITIALIZER;
    }

    void init(i32 (*cmp)(element const *, element const *),
              u32 (*hash)(element const *),
              void (*kill)(element *),
              u32 init_num) noexcept {
      hashtab_init(the(),
                   sizeof(element),
                   reinterpret_cast<i32 (*)(const void *, const void *)>(cmp),
                   reinterpret_cast<u32 (*)(const void *)>(hash),
                   reinterpret_cast<void (*)(void *)>(kill),
                   init_num);
    }

    void free() noexcept {
      hashtab_kill(the());
    }

    void clear() noexcept {
      hashtab_clear(the());
    }

    u32 size() const noexcept {
      return ht.sz;
    }

    element *find(element const *t) noexcept {
      return reinterpret_cast<element *>(hashtab_find(the(), const_cast<element *>(t)));
    }

    element *insert(element const *t) noexcept {
      return reinterpret_cast<element *>(hashtab_insert(the(), const_cast<element *>(t)));
    }

    i32 erase(element const *t, element *wri) noexcept {
      return hashtab_erase(the(), const_cast<element *>(t), wri);
    }

    template <typename Info>
    i32 iterate(Info info) noexcept
    { return iterate(&info); }

    template <typename Info>
    i32 iterate(Info *info) noexcept {
      return utils::iterate(this, hashtab_iterate, info);
    }
  };
}

#endif
