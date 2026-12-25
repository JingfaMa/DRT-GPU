
#ifndef _DRT_UTILS_TREE_H_
#define _DRT_UTILS_TREE_H_

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

  struct tree_t {
    struct tree_node_t *root;
    u32 sz;     // number of elements
    size_t esz; // element size
    i32 (*cmp) (const void *, const void *); // 0 means equal
    void (*free) (void *);
  };

  void tree_init(struct tree_t *, size_t,
                 i32 (*cmp)(const void *, const void *),
                 void (*kill)(void *));
  void tree_kill(struct tree_t *);
  void tree_clear(struct tree_t *);
  void *tree_find(struct tree_t *, void *);
  void *tree_insert(struct tree_t *, void *);
  i32 tree_erase(struct tree_t *, void *, void *wri);

  /* When the following various iteration functions are used, `tree_insert'
   * and `tree_erase' should not be called to keep the internal structure
   * unchanged. */

  i32 tree_preorder(struct tree_t *, i32 (*)(void *info, void *), void *info);
  i32 tree_postorder(struct tree_t *, i32 (*)(void *info, void *), void *info);
  i32 tree_inorder(struct tree_t *, i32 (*)(void *info, void *), void *info);
  i32 tree_disorder(struct tree_t *, i32 (*)(void *info, void *), void *info);

#define TREE_INITIALIZER                         \
    ((struct tree_t) {                           \
      .root = NULL,                              \
      .sz = 0,                                   \
      .esz = 0,                                  \
      .cmp = NULL,                               \
      .free = NULL, })

  /* The followings are extensions of corresponding general operations,
   * which are used when multiple elements of a same key are allowed.  For
   * meaning of `cond', see `hashtabx_t@hash.h'.
   *
   * Unlike the situation of hash table, no new struct is introduced.
   * The extensions are also functioning on `tree_t'.  Therefore it is end
   * users' responsibility to determine when repetitive keys should be
   * allowed or prohibited? */

  enum TreexInsertOrder {
    treex_insert_preorder,
    treex_insert_inorder,
    treex_insert_postorder,
  };

#define treex_t tree_t
#define TREEX_INITIALIZER TREE_INITIALIZER

  void treex_init(struct treex_t *, size_t,
                  i32 (*)(const void *, const void *),
                  void (*)(void *));
  void treex_kill(struct treex_t *);
  void treex_clear(struct treex_t *);

  void *treex_find(struct treex_t *, void *,
                   i32 (*cond)(void *info, const void *), void *info);
  void *treex_insert(struct treex_t *, void *,
                     i32 (*cond)(void *info, const void *), void *info,
                     enum TreexInsertOrder);
  i32 treex_erase(struct treex_t *, void *, void *wri,
                  i32 (*cond)(void *info, const void *), void *info);

  i32 treex_preorder(struct treex_t *, i32 (*)(void *info, void *), void *info);
  i32 treex_postorder(struct treex_t *, i32 (*)(void *info, void *), void *info);
  i32 treex_inorder(struct treex_t *, i32 (*)(void *info, void *), void *info);
  i32 treex_disorder(struct treex_t *, i32 (*)(void *info, void *), void *info);

#ifdef __cplusplus
}
#endif
#endif
