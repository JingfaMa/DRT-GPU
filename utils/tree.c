
#include <assert.h>
#include "mem.h"
#include "tree.h"
#include "utils.h"

struct tree_node_t {
  struct tree_node_t *left, *right, *parent;
  enum {
    RED = 0,
    BLACK = 1,
  } color;
};

#define COLOR(n) (n == NULL || n->color)
#define ITEM(n) (cast(void *, (n)) + sizeof(struct tree_node_t))

static struct tree_node_t *rotate_left
(struct tree_t *tr, struct tree_node_t *k)
{
  struct tree_node_t *e = k->right;
  k->right = e->left;
  if (e->left != NULL)
    e->left->parent = k;
  e->parent = k->parent;
  if (k->parent != NULL) {
    if (k == (k->parent)->left)
      k->parent->left = e;
    else
      k->parent->right = e;
  }
  else tr->root = e;
  e->left = k;
  k->parent = e;
  return e;
}

static struct tree_node_t *rotate_right
(struct tree_t *tr, struct tree_node_t *k)
{
  struct tree_node_t *e = k->left;
  k->left = e->right;
  if (e->right != NULL)
    e->right->parent = k;
  e->parent = k->parent;
  if (k->parent != NULL) {
    if (k == (k->parent)->left)
      k->parent->left = e;
    else
      k->parent->right = e;
  }
  else tr->root = e;
  e->right = k;
  k->parent = e;
  return e;
}

static struct tree_node_t *new_node(void *k, size_t sz) {
  struct tree_node_t *e = MALLOC(sizeof(struct tree_node_t) + sz);
  e->left = e->right = e->parent = NULL;
  memcpy(ITEM(e), k, sz);
  return e;
}

inline static void free_node(struct tree_node_t *n) {
  FREE(n);
}

void *tree_find(struct tree_t *tr, void *k) {
  for (struct tree_node_t *e = tr->root; e;) {
    i32 i = tr->cmp(k, ITEM(e));
    if (i == 0)
      return ITEM(e);
    if (i > 0) e = e->right;
    else e = e->left;
  }
  return NULL;
}

static struct tree_node_t *
treex_find2
(struct tree_t *tr, void *k,
 i32 (*cond)(void *info, const void *), void *info,
 struct tree_node_t *e, struct tree_node_t **f)
{
  i32 i = cond ? cond(info, ITEM(e)) : 0;
  if (i == 0) {
    *f = e;
    return NULL;
  }
  if (i < 0)
    return NULL;
  if (e->left && tr->cmp(k, ITEM(e->left)) == 0) {
    if (treex_find2(tr, k, cond, info, e->left, f) == NULL)
      return NULL;
  }
  if (e->right && tr->cmp(k, ITEM(e->right)) == 0)
    return treex_find2(tr, k, cond, info, e->right, f);
  return e;
}

void *treex_find
(struct tree_t *tr, void *k, i32 (*cond)(void *info, const void *), void *info)
{
  for (struct tree_node_t *e = tr->root; e;) {
    i32 i = tr->cmp(k, ITEM(e));
    if (i == 0) {
      struct tree_node_t *f = NULL;
      treex_find2(tr, k, cond, info, e, &f);
      if (unlikely(f == NULL))
        return NULL;
      return ITEM(f);
    }
    else if (i > 0) e = e->right;
    else e = e->left;
  }
  return NULL;
}

/*
 * insert a new node unbalanced.  If the key already exists, will return
 * a NULL as an indicator; otherwise return non-NULL value.
 */
static struct tree_node_t *insert(struct tree_t *tr, void *k) {
  if (tr->root == NULL) {
    assert(tr->sz == 0);
    tr->sz = 1;
    return tr->root = new_node(k, tr->esz);
  }
  for (struct tree_node_t *e = tr->root;;) {
    i32 i = tr->cmp(k, ITEM(e));
    if (i == 0)
      return NULL;
    else if (i > 0) {
      if (e->right == NULL) {
        ++ tr->sz;
        struct tree_node_t *f = new_node(k, tr->esz);
        f->parent = e;
        e->right = f;
        return f;
      }
      else e = e->right;
    }
    else if (e->left == NULL) {
      ++ tr->sz;
      struct tree_node_t *f = new_node(k, tr->esz);
      f->parent = e;
      e->left = f;
      return f;
    }
    else e = e->left;
  }
}

static void *insert2(struct tree_t *tr, struct tree_node_t *k) {
  if (unlikely(k == NULL))
    return NULL;
  struct tree_node_t *k2 = k; // used for return value
  k->color = RED;
  while ((k != tr->root) && (k->parent->color == RED)) {
    if (k->parent == k->parent->parent->left) {
      struct tree_node_t *e = k->parent->parent->right;
      if (COLOR(e) == RED) {
        k->parent->color = BLACK;
        e->color = BLACK;
        k->parent->parent->color = RED;
        k = k->parent->parent;
      }
      else {
        if (k == k->parent->right) {
          k = k->parent;
          rotate_left(tr, k);
        }
        k->parent->color = BLACK;
        k->parent->parent->color = RED;
        rotate_right(tr, k->parent->parent);
      }
    }
    else {
      struct tree_node_t *e = k->parent->parent->left;
      if (COLOR(e) == RED) {
        k->parent->color = BLACK;
        e->color = BLACK;
        k->parent->parent->color = RED;
        k = k->parent->parent;
      }
      else {
        if (k == k->parent->left) {
          k = k->parent;
          rotate_right(tr, k);
        }
        k->parent->color = BLACK;
        k->parent->parent->color = RED;
        rotate_left(tr, k->parent->parent);
      }
    }
  }
  tr->root->color = BLACK;
  return ITEM(k2);
}

void *tree_insert(struct tree_t *tr, void *k) {
  return insert2(tr, insert(tr, k));
}

static struct tree_node_t *
preorder_insertx
(struct tree_t *tr, void *k,
 i32 (*cond)(void *info, const void *), void *info,
 struct tree_node_t *e, struct tree_node_t **f)
{
  if (e->left && tr->cmp(k, ITEM(e->left)) == 0) {
    if (preorder_insertx(tr, k, cond, info, e->left, f) == NULL)
      return NULL;
  }
  i32 i = cond ? cond(info, ITEM(e)) : 0;
  if (i == 0) {
    if (e->right == NULL) {
      ++ tr->sz;
      *f = new_node(k, tr->esz);
      (*f)->parent = e;
      e->right = *f;
      return NULL;
    }
    for (e = e->right; e->left;)
      e = e->left;
    ++ tr->sz;
    *f = new_node(k, tr->esz);
    (*f)->parent = e;
    e->left = *f;
    return NULL;
  }
  else if (i < 0)
    return NULL;
  if (e->right && tr->cmp(k, ITEM(e->right)) == 0)
    return preorder_insertx(tr, k, cond, info, e->right, f);
  return e;
}

static struct tree_node_t *
postorder_insertx
(struct tree_t *tr, void *k,
 i32 (*cond)(void *info, const void *), void *info,
 struct tree_node_t *e, struct tree_node_t **f)
{
  if (e->right && tr->cmp(k, ITEM(e->right)) == 0) {
    if (postorder_insertx(tr, k, cond, info, e->right, f) == NULL)
      return NULL;
  }
  i32 i = cond ? cond(info, ITEM(e)) : 0;
  if (i == 0) {
    if (e->left == NULL) {
      ++ tr->sz;
      *f = new_node(k, tr->esz);
      (*f)->parent = e;
      e->left = *f;
      return NULL;
    }
    for (e = e->left; e->right;)
      e = e->right;
    ++ tr->sz;
    *f = new_node(k, tr->esz);
    (*f)->parent = e;
    e->right = *f;
    return NULL;
  }
  else if (i < 0)
    return NULL;
  if (e->left && tr->cmp(k, ITEM(e->left)) == 0)
    return postorder_insertx(tr, k, cond, info, e->left, f);
  return e;
}

static struct tree_node_t *
inorder_insertx
(struct tree_t *tr, void *k,
 i32 (*cond)(void *info, const void *), void *info,
 struct tree_node_t *e, struct tree_node_t **f)
{
  i32 i = cond ? cond(info, ITEM(e)) : 0;
  if (i == 0) {
    if (e->right == NULL) {
      ++ tr->sz;
      *f = new_node(k, tr->esz);
      (*f)->parent = e;
      e->right = *f;
      return NULL;
    }
    for (e = e->right; e->left;)
      e = e->left;
    ++ tr->sz;
    *f = new_node(k, tr->esz);
    (*f)->parent = e;
    e->left = *f;
    return NULL;
  }
  else if (i < 0)
    return NULL;
  if (e->left && tr->cmp(k, ITEM(e->left)) == 0) {
    if (inorder_insertx(tr, k, cond, info, e->left, f) == NULL)
      return NULL;
  }
  if (e->right && tr->cmp(k, ITEM(e->right)) == 0)
    return inorder_insertx(tr, k, cond, info, e->right, f);
  return e;
}

static struct tree_node_t *insertx
(struct tree_t *tr, void *k,
 i32 (*cond)(void *info, const void *), void *info,
 enum TreexInsertOrder order)
{
  if (tr->root == NULL) {
    assert(tr->sz == 0);
    tr->sz = 1;
    return tr->root = new_node(k, tr->esz);
  }
  for (struct tree_node_t *e = tr->root;;) {
    i32 i = tr->cmp(k, ITEM(e));
    if (i == 0) {
      struct tree_node_t *f = NULL;
      if (order == treex_insert_preorder) { // preorder
        if (!(e = preorder_insertx(tr, k, cond, info, e, &f)))
          return f;
        if (e->right == NULL) {
          ++ tr->sz;
          f = new_node(k, tr->esz);
          f->parent = e;
          e->right = f;
        }
        else {
          assert(tr->cmp(k, ITEM(e->right)) < 0);
          for (e = e->right; e->left;)
            e = e->left;
          ++ tr->sz;
          f = new_node(k, tr->esz);
          f->parent = e;
          e->left = f;
        }
      }
      else if (order == treex_insert_postorder) { // postorder
        if (!(e = postorder_insertx(tr, k, cond, info, e, &f)))
          return f;
        if (e->left == NULL) {
          ++ tr->sz;
          f = new_node(k, tr->esz);
          f->parent = e;
          e->left = f;
        }
        else {
          assert(tr->cmp(k, ITEM(e->left)) > 0);
          for (e = e->left; e->right;)
            e = e->right;
          ++ tr->sz;
          f = new_node(k, tr->esz);
          f->parent = e;
          e->right = f;
        }
      }
      else { // inorder
        assert(order == treex_insert_inorder);
        if (!(e = inorder_insertx(tr, k, cond, info, e, &f)))
          return f;
        if (e->right == NULL) {
          ++ tr->sz;
          f = new_node(k, tr->esz);
          f->parent = e;
          e->right = f;
        }
        else {
          assert(tr->cmp(k, ITEM(e->right)) < 0);
          for (e = e->right; e->left;)
            e = e->left;
          ++ tr->sz;
          f = new_node(k, tr->esz);
          f->parent = e;
          e->left = f;
        }
      }
      return f;
    }
    else if (i > 0) {
      if (e->right == NULL) {
        ++ tr->sz;
        struct tree_node_t *f = new_node(k, tr->esz);
        f->parent = e;
        e->right = f;
        return f;
      }
      else e = e->right;
    }
    else if (e->left == NULL) {
      ++ tr->sz;
      struct tree_node_t *f = new_node(k, tr->esz);
      f->parent = e;
      e->left = f;
      return f;
    }
    else e = e->left;
  }
}

void *treex_insert
(struct tree_t *tr, void *k,
 i32 (*cond)(void *info, const void *), void *info,
 enum TreexInsertOrder order)
{
  return insert2(tr, insertx(tr, k, cond, info, order));
}

static struct tree_node_t *erase(struct tree_t *tr, void *k, void *wri) {
  void *p = tree_find(tr, k);
  if (p == NULL)
    return NULL;
  if (wri)
    memcpy(wri, p, tr->esz);
  if (tr->free)
    tr->free(p);
  -- tr->sz;
  struct tree_node_t *e = p - sizeof(struct tree_node_t);
  if (e->left == NULL || e->right == NULL)
    return e;
  struct tree_node_t *f = e->left;
  while (f->right != NULL)
    f = f->right;
  memcpy(p, ITEM(f), tr->esz);
  return f;
}

static void erase_node(struct tree_t *tr, struct tree_node_t *k) {
  struct tree_node_t *parent, *e = k->left ? k->left : k->right;

  if (k != tr->root) {
    parent = k->parent;
    if (k->parent->left == k)
      k->parent->left = e;
    else k->parent->right = e;
    if (e != NULL)
      e->parent = parent;
  }
  else {
    tr->root = e;
    if (e != NULL)
      e->parent = NULL;
  }

  typeof(k->color) color = k->color;
  free_node(k);

  // this is the easiest case
  if (color == RED)
    return;

  // restore the Red-Black property
  while (COLOR(e) != RED && tr->root != e) {
    // e is the left child of its parent
    if (parent->left == e) {
      k = parent->right;
      // case B
      if (k->color == BLACK &&
          COLOR(k->left) == BLACK &&
          COLOR(k->right) == BLACK) {
        k->color = RED;
        e = k->parent;
        parent = e->parent;
      }
      else {
        // case C
        if (k->color == RED) {
          rotate_left(tr, parent);
          parent->color = RED;
          parent->parent->color = BLACK;
        }
        else {
          // case D, subcase 1
          if (COLOR(k->right) == BLACK) {
            rotate_right(tr, k);
            k->color = RED;
            k->parent->color = BLACK;
            // restore k for next subcase
            k = k->parent;
          }
          // case D, subcase 2
          rotate_left(tr, k->parent);
          k->color = k->left->color;
          k->right->color = BLACK;
          k->left->color = BLACK;
          return;
        }
      }
    }
    else {
      k = parent->left;
      if (k->color == BLACK &&
          COLOR(k->left) == BLACK &&
          COLOR(k->right) == BLACK) {
        k->color = RED;
        e = k->parent;
        parent = e->parent;
      }
      else {
        if (k->color == RED) {
          rotate_right(tr, parent);
          parent->color = RED;
          parent->parent->color = BLACK;
        }
        else {
          if (COLOR(k->left) == BLACK) {
            rotate_left(tr, k);
            k->color = RED;
            k->parent->color = BLACK;
            k = k->parent;
          }
          rotate_right(tr, k->parent);
          k->color = k->right->color;
          k->right->color = BLACK;
          k->left->color = BLACK;
          return;
        }
      }
    }
  }

  // case A
  if (e != NULL)
    e->color = BLACK;
}

i32 tr_erase(struct tree_t *tr, void *k, void *wri) { /* zero on success or nonzero */
  struct tree_node_t *e = erase(tr, k, wri);
  if (e == NULL)
    return 1;
  erase_node(tr, e);
  return 0;
}

static struct tree_node_t *erasex
(struct tree_t *tr, void *k, void *wri, i32 (*cond)(void *info, const void *), void *info)
{
  void *p = treex_find(tr, k, cond, info);
  if (p == NULL)
    return NULL;
  if (wri)
    memcpy(wri, p, tr->esz);
  if (tr->free)
    tr->free(p);
  -- tr->sz;
  struct tree_node_t *e = p - sizeof(struct tree_node_t);
  if (e->left == NULL || e->right == NULL)
    return e;
  struct tree_node_t *f = e->left;
  while (f->right != NULL)
    f = f->right;
  memcpy(p, ITEM(f), tr->esz);
  return f;
}

i32 treex_erase
(struct tree_t *tr, void *k, void *wri, i32 (*cond)(void *info, const void *), void *info)
{
  struct tree_node_t *e = erasex(tr, k, wri, cond, info);
  if (e == NULL)
    return 1;
  erase_node(tr, e);
  return 0;
}

void tree_init(struct tree_t *tr, size_t esz,
               i32 (*cmp)(const void *, const void *),
               void (*free)(void *))
{
  tr->root = NULL;
  tr->sz = 0;
  tr->esz = esz;
  tr->cmp = cmp;
  tr->free = free;
}

void treex_init(struct treex_t *, size_t,
                i32 (*)(const void *, const void *),
                void (*)(void *)) __attribute__ ((alias("tree_init")));

static void clear(struct tree_t *tr, struct tree_node_t *n) {
  if (n != NULL) {
    clear(tr, n->left);
    clear(tr, n->right);
    if (tr->free)
      tr->free(ITEM(n));
    free_node(n);
  }
}

void tree_clear(struct tree_t *tr) {
  assert(tr);
  clear(tr, tr->root);
  tr->root = NULL;
  tr->sz = 0;
}

void treex_clear(struct treex_t *) __attribute__ ((alias("tree_clear")));
void tree_kill(struct tree_t *) __attribute__ ((alias("tree_clear")));
void treex_kill(struct treex_t *) __attribute__ ((alias("tree_clear")));

static i32
disorder_enumerate(struct tree_t *tr, struct tree_node_t *n, i32 (*dof)(void *, void *), void *info)
{
  if (n != NULL) {
    i32 i;
    switch (cast(u32, rand()) % 6) {
    case 0: /* left mid right */
      if ((i = disorder_enumerate(tr, n->left, dof, info)) ||
          (i = dof(info, ITEM(n))) ||
          (i = disorder_enumerate(tr, n->right, dof, info)))
        return i;
      break;
    case 1: /* left right mid */
      if ((i = disorder_enumerate(tr, n->left, dof, info)) ||
          (i = disorder_enumerate(tr, n->right, dof, info)) ||
          (i = dof(info, ITEM(n))))
        return i;
      break;
    case 2: /* mid left right */
      if ((i = dof(info, ITEM(n))) ||
          (i = disorder_enumerate(tr, n->left, dof, info)) ||
          (i = disorder_enumerate(tr, n->right, dof, info)))
        return i;
      break;
    case 3: /* mid right left */
      if ((i = dof(info, ITEM(n))) ||
          (i = disorder_enumerate(tr, n->right, dof, info)) ||
          (i = disorder_enumerate(tr, n->left, dof, info)))
        return i;
      break;
    case 4: /* right left mid */
      if ((i = disorder_enumerate(tr, n->right, dof, info)) ||
          (i = disorder_enumerate(tr, n->left, dof, info)) ||
          (i = dof(info, ITEM(n))))
        return i;
      break;
    default: /* right mid left */
      if ((i = disorder_enumerate(tr, n->right, dof, info)) ||
          (i = dof(info, ITEM(n))) ||
          (i = disorder_enumerate(tr, n->left, dof, info)))
        return i;
      break;
    }
  }
  return 0;
}

i32 tree_disorder(struct tree_t *tr, int (*dof)(void *, void *), void *info) {
  return disorder_enumerate(tr, tr->root, dof, info);
}

i32 treex_disorder(struct treex_t *, i32 (*)(void *, void *), void *) __attribute__ ((alias("tree_disorder")));

static i32
inorder_enumerate
(struct tree_t *tr, struct tree_node_t *n, i32 (*dof)(void *, void *), void *info)
{
  if (n != NULL) {
    i32 i;
    if ((i = dof(info, ITEM(n))) ||
        (i = inorder_enumerate(tr, n->left, dof, info)) ||
        (i = inorder_enumerate(tr, n->right, dof, info)))
      return i;
  }
  return 0;
}

i32 tree_inorder(struct tree_t *tr, i32 (*dof)(void *, void *), void *info) {
  return inorder_enumerate(tr, tr->root, dof, info);
}

i32 treex_inorder(struct treex_t *, i32 (*)(void *, void *), void *) __attribute__ ((alias("tree_inorder")));

static i32
postorder_enumerate
(struct tree_t *tr, struct tree_node_t *n, i32 (*dof)(void *, void *), void *info)
{
  if (n != NULL) {
    i32 i;
    if ((i = postorder_enumerate(tr, n->right, dof, info)) ||
        (i = dof(info, ITEM(n))) ||
        (i = postorder_enumerate(tr, n->left, dof, info)))
      return i;
  }
  return 0;
}

i32 tree_postorder(struct tree_t *tr, int (*dof)(void *, void *), void *info) {
  return postorder_enumerate(tr, tr->root, dof, info);
}

i32 treex_postorder(struct treex_t *, i32 (*)(void *, void *), void *) __attribute__ ((alias("tree_postorder")));

static i32
preorder_enumerate
(struct tree_t *tr, struct tree_node_t *n, i32 (*dof)(void *, void *), void *info)
{
  if (n != NULL) {
    i32 i;
    if ((i = preorder_enumerate(tr, n->left, dof, info)) ||
        (i = dof(info, ITEM(n))) ||
        (i = preorder_enumerate(tr, n->right, dof, info)))
      return i;
  }
  return 0;
}

i32 tree_preorder(struct tree_t *tr, i32 (*dof)(void *, void *), void *info) {
  return preorder_enumerate(tr, tr->root, dof, info);
}

i32 treex_preorder(struct treex_t *, i32 (*)(void *, void *), void *) __attribute__ ((alias("tree_preorder")));
