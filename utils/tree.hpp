#ifndef _DRT_UTILS_TREE_HPP_
#define _DRT_UTILS_TREE_HPP_

#include "tree.h"
#include "iterate.hpp"
#include "trait.hpp"

namespace utils {
  template <typename T>
  struct tree final
  { /* wrapper of the C tree_t */
    using container = ::tree_t;
    using element = typename utils::remove_const<T>::type;

    container tr;

    container *the() noexcept {
      return &tr;
    }

    void init() noexcept {
      *the() = TREE_INITIALIZER;
    }

    void init(i32 (*cmp)(const element *, const element *),
              void (*free)(element *)) noexcept {
      tree_init(the(), sizeof(element),
                reinterpret_cast<i32 (*)(const void *, const void *)>(cmp),
                reinterpret_cast<void (*)(void *)>(free));
    }

    void free() noexcept {
      tree_kill(the());
    }

    void clear() noexcept {
      tree_clear(the());
    }

    u32 size() const noexcept {
      return tr.sz;
    }

    element *find(const element *t) noexcept {
      return reinterpret_cast<element *>(::tree_find(the(), const_cast<element *>(t)));
    }

    element *insert(const element *t) noexcept {
      return reinterpret_cast<element *>(::tree_insert(the(), const_cast<element *>(t)));
    }

    i32 erase(const element *t, element *wri) noexcept {
      return ::tree_erase(the(), const_cast<element *>(t), wri);
    }

    template <typename Info>
    i32 preorder(Info *info) noexcept {
      return utils::iterate(this, ::tree_preorder, info);
    }

    template <typename Info>
    i32 preorder(Info info) noexcept
    { return preorder(&info); }

    template <typename Info>
    i32 postorder(Info *info) noexcept {
      return utils::iterate(this, ::tree_postorder, info);
    }

    template <typename Info>
    i32 postorder(Info info) noexcept
    { return postorder(&info); }

    template <typename Info>
    i32 inorder(Info *info) noexcept {
      return utils::iterate(this, ::tree_inorder, info);
    }

    template <typename Info>
    i32 inorder(Info info) noexcept
    { return inorder(&info); }

    template <typename Info>
    i32 disorder(Info *info) noexcept {
      return utils::iterate(this, ::tree_disorder, info);
    }

    template <typename Info>
    i32 disorder(Info info) noexcept
    { return disorder(&info); }
  };
}

#endif
