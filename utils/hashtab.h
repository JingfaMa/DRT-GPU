
#ifndef _DRT_UTILS_HASHTAB_H_
#define _DRT_UTILS_HASHTAB_H_

#include <stdbool.h>
#include <stddef.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

  /*
   * one-time initialization
   * must be done in the very beginning
   */
  extern u32 hash_init_val;

  struct hashtab_t {
    u32 idx;      // index of prime table
    u32 sz;       // # items
    u32 usz;      // used slots, including active & deleted
    size_t esz;   // size of element
    void *table;
    i32 (*cmp) (const void *, const void *); // 0 means equivalence
    u32 (*hash) (const void *);
    void (*free) (void *);
  };

  void hashtab_init(struct hashtab_t *, size_t esz,
                    i32 (*cmp)(const void *, const void *),
                    u32 (*hash)(const void *),
                    void (*kill)(void *),
                    u32 init_num);
  void hashtab_kill(struct hashtab_t *);
  void hashtab_clear(struct hashtab_t *);
  i32 hashtab_iterate(struct hashtab_t *, i32 (*)(void *info, void *), void *info);

  void *hashtab_find(struct hashtab_t *, void *);
  void *hashtab_insert(struct hashtab_t *, void *);
  i32 hashtab_erase(struct hashtab_t *, void *, void *wri);

  u32 hash(const void *, size_t);

#define HASHTAB_INITIALIZER                     \
    ((struct hashtab_t) {                       \
      .idx = 0,                                 \
      .sz = 0,                                  \
      .usz = 0,                                 \
      .esz = 0,                                 \
      .table = NULL,                            \
      .cmp = NULL,                              \
      .hash = NULL,                             \
      .free = NULL, })

  /* UNSIGNED_64BIT_TYPE: enable usage of 64-bit int in hash_mod and hash_mod2 */
//#define UNSIGNED_64BIT_TYPE u64

  /* Unlike `ht_erase', here `k' is actually the item stored in the hash table.
   * In addition, no table shrinkage operation will occur so that the internal
   * structure will not change. */
  void hashtab_erase_item(struct hashtab_t *, void *k);

  void *hashtab_qfind(struct hashtab_t *, void *, u32);

  extern const struct {
    u32 prime;
    u32 inv;
    u32 inv_m2;
    u32 shift;
  } hash_primes[30];

  u32 hash_prime_index(u32);

  /* magnification criteria */
  __attribute__ ((always_inline))
  static inline bool
  hashtab_need_magnify(u32 idx, size_t items, u32 used_slots) {
    /* > 75% */
    return hash_primes[idx].prime * 3 < used_slots * 4;
  }

  /* shrinkage criteria */
  __attribute__ ((always_inline))
  static inline bool
  hashtab_need_shrink(u32 idx, size_t items, u32 used_slots) {
    /* < 20% */
    return items > 20 && hash_primes[idx].prime > items * 5;
  }

  /* This is an extension of the foregoing hash table, which allows multiple
   * items of a same key.  It is an extension since it can be used as an
   * original hash table, although with a little performance decrease. */

  struct hashtabx_t {
    u32 idx;      // index of prime table
    u32 sz;       // # items
    u32 usz;      // used slots, including active & deleted
    size_t esz;   // sizeof element
    void *table;
    i32 (*cmp) (const void *, const void *);
    u32 (*hash) (const void *);
    void (*free) (void *);
  };

  void hashtabx_init(struct hashtabx_t *, size_t esz,
                     i32 (*cmp)(const void *, const void *),
                     u32 (*hash)(const void *),
                     void (*kill)(void *),
                     u32 init_num);
  void hashtabx_kill(struct hashtabx_t *);
  void hashtabx_clear(struct hashtabx_t *);
  i32 hashtabx_iterate(struct hashtabx_t *, i32 (*)(void *info, void *), void *info);

  /*
   * `cond' is used to tell which item should be returned.
   *
   *  > 0: ignore this item and continue;
   *  = 0: return this item;
   *  < 0: abort and return NULL;
   *
   * The function can also serve as a special version of `ht_iterate' for
   * iteration of items of a certain key.  Lastly, `cond' can be NULL.  This
   * is equivalent to a function that always returns 0.
   */
  void *hashtabx_find
  (struct hashtabx_t *, void *, i32 (*cond)(void *info, const void *), void *info);

  /*
   * `cond' is used to tell the iteration way of items of the given key.
   *
   *  > 0: continue the iteration;
   *  = 0: insert;
   *  < 0: return without insertion
   *
   * If, for all these items, `cond' always returns a positive value.  Then the
   * item will be inserted in the end.  If `cond' returns zero for one of these
   * items, then not only this means the item will be inserted, but also
   * calls of `cond' for all not-yet-iterated items will be bypassed.
   *
   * Lastly `cond' can be NULL.  This is equivalent to a function that always
   * returns 0.
   */
  void *hashtabx_insert
  (struct hashtabx_t *, void *, i32 (*cond)(void *info, const void *), void *info);

  /*
   * `cond' is used to tell the iteration way of items of the given key.
   *
   *  > 0: continue the iteration;
   *  = 0: erase;
   *  < 0: return without erasion;
   *
   * The real item to be erased is the last one whose call of `cond' returns
   * zero.  Therefore, if `cond' always returns a positive value for all
   * these items, then no item will be erased.
   *
   * Lastly `cond' can be NULL.  This is equivalent to a function that always
   * returns 0.
   */
  i32 hashtabx_erase
  (struct hashtabx_t *, void *, void *wri, i32 (*cond)(void *info, const void *), void *info);

#define HASHTABX_INITIALIZER                    \
    ((struct hashtabx_t) {                      \
      .idx = 0,                                 \
      .sz = 0,                                  \
      .usz = 0,                                 \
      .esz = 0,                                 \
      .table = NULL,                            \
      .cmp = NULL,                              \
      .hash = NULL,                             \
      .free = NULL, })

  void hashtabx_erase_item(struct hashtabx_t *, void *);

#ifdef __cplusplus
}
#endif
#endif
