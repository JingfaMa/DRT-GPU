/* 算法 11。并行扩展候选，按已服务订单集合去重，分块排序并跨批归并每辆车的 Top-B 路线。 */
#include "kernels/search.h"
#include "kernels/rrv.clh"
#include "kernels/graph_ops.clh"
#include "kernels/bitmap.clh"
#include "kernels/full.cl"

/* Algorithm 11, line 18. One table per candidate window. The bucket only limits
 * the comparison set. A hash match alone never eliminates a node. */
static inline u32 searchBucket(global u32 const *served, u32 const num,
                               u32 const veh, u32 const i, u32 const slots)
{
  u32 const words = searchWords(num);
  u32 h = (veh + 1u) * 0x9e3779b9u;
  for (u32 w = 0; w < words; ++ w) {
    u32 bits = served[(u64)i * words + w];
    if (w + 1 == words && num % 32)
      bits &= (1u << (num % 32)) - 1u;
    h = (h ^ bits) * 16777619u;
    h ^= h >> 16;
  }
  h ^= h >> 13;
  h *= 0x85ebca6bu;
  return (h ^ (h >> 16)) % slots;
}

static inline u32 searchWinner(global struct SearchNode const *nodes,
                               global u32 const *served, u32 const num, u32 const i,
                               global u32 const *heads, global u32 const *chain, u32 const bucket)
{
  struct SearchNode const a = nodes[i];
  for (u32 j = heads[bucket]; j != DRT_SEARCH_SKIP; j = chain[j])
    if (searchBetter(nodes[j], j, a, i) && searchSameSet(nodes, served, num, i, j))
      return 0;
  return 1;
}

/* Same vehicle and depth within a run. Only cost and the original slot
 * enter the sort. The padding key follows even a valid INT64_MAX. */
struct SearchKey {
  i64 cost;
  u32 slot;
};

static inline u32 searchLess(struct SearchKey const a, struct SearchKey const b)
{
  return (a.cost < b.cost) | ((a.cost == b.cost) & (a.slot < b.slot));
}

/* Each of 64 lanes owns a disjoint comparator per step. The block need
 * only be sorted to the next power of two. All lanes reach each fence. */
static inline void searchSort(local struct SearchKey *keys, u32 const size)
{
  u32 const lane = (u32)get_local_id(0);
  for (u32 span = 2; span / 2 < size; span <<= 1)
    for (u32 step = span / 2; step; step >>= 1) {
      barrier(CLK_LOCAL_MEM_FENCE);
      u32 const left = 2 * lane - (lane & (step - 1u));
      u32 const right = left + step;
      struct SearchKey const a = keys[left], b = keys[right];
      u32 const swap = searchLess(b, a) ^ ((left & span) != 0);
      keys[left] = swap ? b : a;
      keys[right] = swap ? a : b;
    }
  barrier(CLK_LOCAL_MEM_FENCE);
}

/* Stable key order for every tile, including the last partial tile. */
static inline void searchOrderTile(global struct SearchNode const *nodes,
                                   global u32 const *order, global u32 const *winner,
                                   u32 const depth, u32 const start, u32 const n,
                                   local struct SearchKey *keys)
{
  for (u32 k = (u32)get_local_id(0); k < DRT_SEARCH_TILE; k += 64) {
    struct SearchKey key = {(i64)(((u64)-1) >> 1), DRT_SEARCH_SKIP};
    if (k < n) {
      u32 const i = depth == 1 ? order[start + k] : start + k;
      if (winner[i]) {
        key.slot = i;
        key.cost = nodes[i].cost;
      }
    }
    keys[k] = key;
  }
  searchSort(keys, n);
}

/* SearchRange.first / TILE + vehicle is strictly increasing, even for
 * empty vehicles. Hence n/TILE+v groups suffice without a host read of
 * per-car sizes or allocating the largest possible row for every car. */
static inline u32 searchTileOwner(global struct SearchRange const *ranges,
                                  u32 const vehicles, u64 const group)
{
  u32 lo = 0, hi = vehicles;
  while (lo + 1 < hi) {
    u32 const mid = lo + (hi - lo) / 2;
    if ((u64)mid + ranges[mid].first / DRT_SEARCH_TILE <= group)
      lo = mid;
    else
      hi = mid;
  }
  return lo;
}

static inline u32 searchBefore(global struct SearchNode const *nodes, u32 const a, u32 const b)
{
  if (a == DRT_SEARCH_SKIP || b == DRT_SEARCH_SKIP)
    return a < b;
  return searchBetter(nodes[a], a, nodes[b], b);
}

/* Find just the k-th element of two sorted prefixes. Each work-item
 * computes its own partition, independently of the other output ranks. */
static inline u32 searchMergeAt(global struct SearchNode const *nodes,
                                global u32 const *a, u32 const na,
                                global u32 const *b, u32 const nb, u32 const k)
{
  u32 lo = k > nb ? k - nb : 0, hi = min(k, na);
  while (lo < hi) {
    u32 const m = lo + (hi - lo) / 2;
    if (searchBefore(nodes, a[m], b[k - m - 1]))
      lo = m + 1;
    else
      hi = m;
  }
  u32 const x = lo < na ? a[lo] : DRT_SEARCH_SKIP;
  u32 const y = k - lo < nb ? b[k - lo] : DRT_SEARCH_SKIP;
  return searchBefore(nodes, x, y) ? x : y;
}

/* Merge disjoint runs of one vehicle. Each input prefix contains the
 * best min(limit, run length) entries, padded with SKIP. An entry past
 * B in either sorted run cannot be in the combined top B. */
static inline void searchMergeRuns(global struct SearchNode const *nodes,
                                   global u32 const *src, global u32 *dst,
                                   u32 const size, u32 const span, u32 const limit)
{
  u32 const width = span * 2;
  u32 const take = min(limit, width);
  u32 const pairs = 1 + (size - 1) / width;
  for (u64 out = get_local_id(0); out < (u64)pairs * take; out += get_local_size(0)) {
    u32 const base = (u32)(out / take) * width;
    u32 const k = (u32)(out % take);
    u32 const n = min(size - base, width);
    if (k >= n)
      continue;
    u32 const left = min(n, span);
    dst[base + k] = searchMergeAt(nodes, src + base, min(left, take),
                                  src + base + left, min(n - left, take), k);
  }
}

/* Algorithm 11, lines 9--26. RR-V owns the unpruned first layer.
 * ctrl stores Full task count, retained parent count and error flags.
 * Queue order separates stages. Neither RR nor RV is ever modified. */

/* (0) Start the search and fold RR into RR | transpose(RR).
 * One group loads 32 reverse words per 32 x 32 tile. Each lane builds
 * one output word. The split between rows and columns follows rr.cl. */
__attribute__ ((reqd_work_group_size(32, 1, 1)))
kernel void resetSearch
(global struct SearchConfig const *cfg, global u32 *ctrl,
 global struct SearchNode *best, global u32 *sets, u32 const flags,
 global u32 const *rr, global u32 *compat,
 global i32 const *status, u32 const slots, global u32 *winner, global u32 *ranks)
{
  u32 const num = cfg->num, words = searchWords(num);
  u64 const i = get_global_id(0);
  if (!i) {
    ctrl[0] = ctrl[1] = 0;
    ctrl[2] = flags;
  }
  if (i < cfg->nvehs) {
    struct SearchNode const empty = {0, 0, {0, 0}, 0};
    best[i] = empty;
  }
  if (i < (u64)cfg->nvehs * words)
    sets[i] = 0;
  if (i < slots) {
    winner[i] = status[i] == DRT_INSERT_OK; /* one slot per (car, column) */
    ranks[i] = DRT_SEARCH_SKIP;
  }

  u64 const tile = get_group_id(0);
  if (tile >= (u64)words * words)
    return;
  u32 const lane = (u32)get_local_id(0);
  u32 const block = (u32)(tile / words), word = (u32)(tile % words);
  u32 const row = block * 32 + lane, col = word * 32 + lane;
  local u32 reverse[32];
  reverse[lane] = col < num ? rr[(u64)col * words + block] : 0;
  barrier(CLK_LOCAL_MEM_FENCE);
  if (row < num) {
    u64 const at = (u64)row * words + word;
    u32 bits = rr[at];
    for (u32 k = 0; k < 32; ++ k)
      bits |= ((reverse[k] >> lane) & 1u) << k;
    compat[at] = bits;
  }
}

/* (1) One item for 32 columns. Parent rows are dense, unlike node
 * slots. origins maps each Full task to the row it was extended from.
 * Only the latest insertion contributes new RR neighbours. */
kernel void markSearch
(global struct SearchConfig const *cfg, global u32 const *compat,
 global u32 const *rv, global struct SearchNode const *nodes,
 global u32 const *served, global struct SearchTask const *links, u32 const slots,
 global u32 const *parents, global u32 const *origins, global u32 const *inherited,
 u32 const previous, global u32 *ctrl, global u32 *masks, global u32 *counts)
{
  u32 const at = (u32)get_global_id(0);
  u32 const words = searchWords(cfg->num);
  u32 const row = at / words, word = at % words;
  u32 mask = 0;
  if (row < ctrl[1]) {
    u32 const p = parents[row];
    if (p >= slots || nodes[p].veh >= cfg->nvehs || links[p].col >= cfg->num ||
        (previous && origins[p] >= previous)) {
      atomic_or(ctrl + 2, SEARCH_INVALID);
    } else {
      u32 const veh = nodes[p].veh;
      u32 const options = rv[(u64)veh * words + word];
      u32 const used = served[(u64)p * words + word];
      u32 const old = previous ? inherited[(u64)origins[p] * words + word] : 0;
      u32 const bits = compat[(u64)links[p].col * words + word];
      mask = searchOptions(old, bits, options, used);
    }
  }
  masks[at] = mask; /* also clear inactive rows on buffer reuse */
  counts[at] = popcount(mask);
}

/* (2) Invert the existing prefix without scanning the whole bitmap on
 * every window. Each lane emits one consecutive task. An upper bound
 * skips empty words, including empty rows with identical prefixes. */
static inline u32 searchWord(global u32 const *offsets, u32 width, u32 ordinal)
{
  u32 lo = 0;
  while (lo + 1 < width) {
    u32 const mid = lo + (width - lo) / 2;
    u32 const right = offsets[mid] <= ordinal;
    lo = right ? mid : lo;
    width = right ? width : mid;
  }
  return lo;
}

/* Select the rank-th set bit, in increasing column order. Five fixed
 * steps, including for a full word or a word with only its high bit. */
static inline u32 searchSelectBit(u32 mask, u32 rank)
{
  u32 bit = 0;
  for (u32 step = 16; step; step >>= 1) {
    u32 const count = popcount(mask & ((1u << step) - 1u));
    u32 const shift = rank >= count ? step : 0;
    rank -= shift ? count : 0;
    mask >>= shift;
    bit += shift;
  }
  return bit;
}

__attribute__ ((reqd_work_group_size(32, 1, 1)))
kernel void packSearch
(global struct SearchConfig const *cfg,
 global u32 const *members, global struct SearchNode const *nodes,
 global u32 const *parents, global u32 const *masks, global u32 const *offsets,
 global struct FullTask *tasks, global struct SearchTask *links,
 global u32 *origins, global u32 *heads,
 global struct InsertionResult const *placed, global u32 const *oldOrigins,
 u32 previous, u32 editRows, u32 num, global u32 *edits,
 global u32 *headers, u32 width, u32 base, u32 size, u32 carry)
{
  size_t const lane = get_global_id(0);
  if (lane < carry + size)
    heads[lane] = DRT_SEARCH_SKIP;
  u32 const words = searchWords(cfg->num);
  /* Once per layer, reuse the consumed scan counts for parent edits.
   * Preserve empty rows so inherited bitmap indices remain unchanged. */
  if (!base && lane < editRows) {
    u32 const row = (u32)lane, w = row * words;
    u32 const p = parents[row], start = offsets[w];
    u32 const end = row + 1 < editRows ? offsets[w + words] : num;
    global u32 *dst = headers + (u64)5 * row;
    dst[0] = end - start;
    dst[1] = previous ? oldOrigins[p] : nodes[p].veh;
    dst[2] = placed[p].req;
    dst[3] = placed[p].pos.pu;
    dst[4] = placed[p].pos.drop;
  }
  if (lane >= size)
    return;
  u32 const slot = (u32)lane, ordinal = base + slot;
  u32 const w = searchWord(offsets, width, ordinal), row = w / words;
  u32 const col = (w % words) * 32 + searchSelectBit(masks[w], ordinal - offsets[w]);
  u32 const i = carry + slot;
  u32 const p = parents[row];
  struct FullTask const task = {nodes[p].veh, members[col], nodes[p].route};
  struct SearchTask const link = {p, col};
  tasks[i] = task;
  if (editRows)
    edits[slot] = task.req;
  links[i] = link;
  origins[i] = row;
}

/* (3) Publish successful nodes after Full. The following kernel
 * sees complete bucket chains on the in-order queue. */
kernel void makeSearchNodes
(global struct SearchConfig const *cfg,
 global struct SearchNode const *prevNodes, global u32 const *prevSets, u32 const prevSlots,
 global u32 const *members, global struct FullTask const *tasks,
 global struct SearchTask const *links, global struct InsertionResult const *results,
 u32 const nstops, u32 const num, global struct SearchNode *nodes,
 global u32 *served, global i32 *status, global u32 *ctrl,
 global u32 *heads, global u32 *chain, global u32 *buckets,
 u32 carry, global u32 const *counts, global struct SearchNode const *savedNodes,
 global u32 const *savedSets)
{
  u32 const i = (u32)get_global_id(0);
  if (i >= num)
    return;
  i32 ret = DRT_INSERT_REJECT;
  if (i < carry) {
    /* Jobs are contiguous by vehicle. Only the first vehicle in this
     * window can also have winners from the preceding one. For that
     * vehicle consume the old rank -> slot mapping before reusing the
     * same word as a chain link. The retained routes stay in place. */
    u32 const v = i / cfg->beam;
    if (v == tasks[carry].veh && i % cfg->beam < counts[v]) {
      u32 const at = chain[i];
      nodes[i] = savedNodes[at];
      u32 const words = searchWords(cfg->num);
      for (u32 k = 0; k < words; ++k)
        served[(u64)i * words + k] = savedSets[(u64)at * words + k];
      ret = DRT_INSERT_OK;
    }
  } else {
    struct SearchLayer const prev = {prevNodes, prevSets, prevSlots};
    ret = searchMakeNode(*cfg, &prev, members, tasks[i], links[i],
                         status[i], results[i], nstops, nodes, served, num, i);
  }
  status[i] = ret;
  if (ret == DRT_INSERT_OK) {
    u32 const bucket = searchBucket(served, cfg->num, nodes[i].veh, i, num);
    buckets[i] = bucket;
    chain[i] = atomic_xchg(heads + bucket, i);
  } else if (ret < 0)
    atomic_or(ctrl + 2, ret == DRT_INSERT_MISSING ? SEARCH_MISSING : SEARCH_INVALID);
}

/* (4) Check exact sets within each bucket. Reuse the parent and task
 * offsets for each vehicle's range before ranking. */
kernel void uniqueSearch
(global struct SearchConfig const *cfg,
 global struct SearchNode const *nodes, global u32 const *served, u32 const num,
 global i32 const *status, global u32 const *heads, global u32 const *chain,
 global u32 *winner, global u32 *ranks, global struct SearchRange *ranges,
 global u32 const *parents, u32 const rows, global u32 const *offsets,
 u32 base, u32 size)
{
  u32 const i = (u32)get_global_id(0);
  if (i < num) {
    /* winner holds this slot's bucket number only until this point. */
    winner[i] = status[i] == DRT_INSERT_OK &&
                searchWinner(nodes, served, cfg->num, i, heads, chain, winner[i]);
    ranks[i] = DRT_SEARCH_SKIP;
  }
  if (i < cfg->nvehs) {
    u32 const words = searchWords(cfg->num);
    u32 const start = parents[i], end = i + 1 < cfg->nvehs ? parents[i + 1] : rows;
    u32 const limit = base + size;
    u32 const first = clamp(start < rows ? offsets[start * words] : limit, base, limit);
    u32 const last = clamp(end < rows ? offsets[end * words] : limit, base, limit);
    /* Only new keys need sorting. The old run is already ordered. */
    struct SearchRange const r = {first - base, last - first};
    ranges[i] = r;
  }
}

/* (5) Each group sorts up to 128 keys for one vehicle. Read RR-V's
 * compact order only for N1. Leave the prefix for old winners and
 * sort only the new jobs, with rejected and duplicate entries last. */
__attribute__ ((reqd_work_group_size(64, 1, 1)))
kernel void rankSearch
(global struct SearchConfig const *cfg, global struct SearchNode const *nodes,
 global u32 const *order, global struct SearchRange const *ranges,
 global u32 const *winner, u32 const depth, global u32 *sorted, u32 carry)
{
  u64 const group = get_group_id(0);
  u32 const v = searchTileOwner(ranges, cfg->nvehs, group);
  struct SearchRange const r = ranges[v];
  u64 const base = (group - v - r.first / DRT_SEARCH_TILE) * DRT_SEARCH_TILE;
  if (base >= r.sz)
    return;
  u32 const n = min(DRT_SEARCH_TILE, r.sz - (u32)base);
  u32 const start = carry + r.first + (u32)base;
  local struct SearchKey keys[DRT_SEARCH_TILE];
  searchOrderTile(nodes, order, winner, depth, start, n, keys);
  u32 const take = searchKeep(*cfg, depth, n);
  for (u32 k = (u32)get_local_id(0); k < take; k += 64)
    sorted[start + k] = keys[k].slot;
}

/* (6) A retained route has a stable physical slot. Old logical rank i
 * maps to ranks[first+i] if it survives. Starting at a NEW rank, follow
 * those displacements to a dropped or unused slot. The paths are disjoint:
 * each retained rank has one predecessor, a new rank has none. */
static inline u32 searchVacancy(global struct SearchNode const *nodes,
                                 global u32 const *ranks, u32 first, u32 old,
                                 u32 rank, u32 stride)
{
  while (rank < old && ranks[first + rank] != DRT_SEARCH_SKIP)
    rank = ranks[first + rank];
  return rank < old ? nodes[first + rank].route.first / stride : first + rank;
}

__attribute__ ((reqd_work_group_size(64, 1, 1)))
kernel void finishSearch
(global struct SearchConfig const *cfg,
 global struct SearchNode const *nodes, global u32 const *served,
 global struct SearchRange const *ranges, u32 depth,
 global u32 *ranks, global u32 *next, global u32 *scratch,
 global struct SearchRange *kept, global u32 *counts,
 global struct Stop const *stops, u32 stride, u32 pitch, u32 carry,
 global struct SearchTask const *links, global u32 const *origins,
 global struct InsertionResult const *results, global struct SearchNode *savedNodes,
 global u32 *savedSets, global struct Stop *savedStops, global struct SearchTask *savedLinks,
 global u32 *savedOrigins, global struct InsertionResult *savedResults, global u32 *order,
 global u32 const *winner)
{
  u32 const v = (u32)get_group_id(0), lane = (u32)get_local_id(0);
  struct SearchRange const r = ranges[v];
  if (carry && !r.sz)
    return; /* uniform: old count, mapping and routes remain valid */
  u32 const first = pitch ? v * pitch : r.first;
  u32 const old = carry ? counts[v] : 0;
  u32 take = searchKeep(*cfg, depth, r.sz);
  global u32 *src = next + carry + r.first, *dst = scratch + carry + r.first;
  for (u32 span = DRT_SEARCH_TILE; span < r.sz; span <<= 1) {
    searchMergeRuns(nodes, src, dst, r.sz, span, take);
    barrier(CLK_GLOBAL_MEM_FENCE);
    global u32 *swap = src;
    src = dst;
    dst = swap;
  }

  /* At most one car straddles the cut. Filter its old run without
   * changing the order. Both merge buffers have a reserved prefix,
   * disjoint from every vehicle's new jobs, even for a short tail. */
  local u64 sums[2][64];
  if (old) {
    global u32 *prior = next + first;
    global u32 *merged = scratch + first;
    u32 const begin = scanStart(old, lane), end = scanStart(old, lane + 1);
    u64 offset, count = 0;
    for (u32 j = begin; j < end; ++j)
      count += winner[first + j];
    u32 const live = (u32)scanParts(count, old, sums, &offset);
    for (u32 j = begin; j < end; ++j)
      if (winner[first + j])
        prior[offset++] = first + j;
    barrier(CLK_GLOBAL_MEM_FENCE);
    u32 const limit = min(cfg->beam, live + take);
    for (u32 j = lane; j < limit; j += 64)
      merged[j] = searchMergeAt(nodes, prior, live, src, take, j);
    barrier(CLK_GLOBAL_MEM_FENCE);
    take = limit;
    src = merged;
  }

  /* Find the first padding entry. Save ranks only for retained nodes. */
  local u32 length;
  if (!lane)
    length = take;
  barrier(CLK_LOCAL_MEM_FENCE);
  for (u32 k = lane; k < take; k += 64) {
    u32 const i = src[k];
    if (i == DRT_SEARCH_SKIP) {
      if (!k || src[k - 1] != DRT_SEARCH_SKIP)
        length = k;
    } else {
      if (!stride && src != next + r.first)
        next[r.first + k] = i;
      ranks[i] = k;
    }
  }
  barrier(CLK_LOCAL_MEM_FENCE | CLK_GLOBAL_MEM_FENCE);
  if (!lane) {
    struct SearchRange const out = {first, length};
    kept[v] = out;
    counts[v] = length;
  }
  if (!stride)
    return; /* N1 already belongs to RR-V */

  /* Reuse the finished hash chain for rank -> physical slot. Only
   * newly selected routes need writes. Eight lanes share each copy. */
  u32 const words = searchWords(cfg->num);
  u32 const part = lane % 8;
  for (u32 k = lane / 8; k < length; k += 8) {
    u32 const i = src[k];
    if (i < carry) {
      if (!part)
        order[first + k] = nodes[i].route.first / stride;
      continue;
    }
    u32 const dest = old ? searchVacancy(nodes, ranks, first, old, k, stride) : first + k;
    struct SearchNode node = nodes[i];
    u32 const at = dest * stride;
    for (u32 j = part; j < node.route.sz; j += 8)
      savedStops[at + j] = stops[node.route.first + j];
    for (u32 j = part; j < words; j += 8)
      savedSets[(u64)dest * words + j] = served[(u64)i * words + j];
    if (!part) {
      struct InsertionResult edit = results[i];
      node.route.first = edit.route.first = at;
      savedNodes[dest] = node;
      savedLinks[dest] = links[i];
      savedOrigins[dest] = origins[i];
      savedResults[dest] = edit;
      order[first + k] = dest;
    }
  }
}

/* (7) Publish the new parents and their best node once per depth.
 * If a vehicle stops expanding, preserve its previous route once,
 * before that frontier can be reused. Live winners are already stored
 * in the frontier and can be read directly when the search terminates. */
__attribute__ ((reqd_work_group_size(32, 1, 1)))
kernel void gatherSearch
(global u32 const *order, global struct SearchRange const *kept,
 global u32 const *offsets, global struct SearchConfig const *cfg, global u32 *parents,
 global struct SearchNode const *nodes, global u32 const *served, u32 num, u32 nstops,
 global struct Stop const *prevStops, u32 prevSlots, u32 depth,
 global struct SearchNode *best, global u32 *sets, global struct Stop *events,
 u32 stride, u32 slots, global u32 *ctrl)
{
  u32 const v = (u32)get_group_id(0), lane = (u32)get_local_id(0);
  struct SearchRange const r = kept[v];
  for (u64 k = lane; k < r.sz; k += 32)
    parents[(u64)offsets[v] + k] = order[(u64)r.first + k];

  if (!r.sz) {
    if (!lane && depth > 1 && best[v].sz == depth - 1) {
      struct Route route = best[v].route;
      u64 const at = (u64)v * stride;
      if ((u64)route.first + route.sz > prevSlots || route.sz > stride || at + route.sz > slots) {
        atomic_or(ctrl + 2, SEARCH_INVALID);
        return;
      }
      for (u32 j = 0; j < route.sz; ++j)
        events[at + j] = prevStops[route.first + j];
      best[v].route.first = (u32)at;
    }
    return;
  }
  u32 const i = order[r.first];
  if (i >= num) {
    if (!lane) atomic_or(ctrl + 2, SEARCH_INVALID);
    return;
  }
  struct SearchNode const node = nodes[i];
  if (node.veh != v || node.sz != depth || depth > cfg->num ||
      (u64)node.route.first + node.route.sz > nstops) {
    if (!lane) atomic_or(ctrl + 2, SEARCH_INVALID);
    return;
  }
  if (!lane)
    best[v] = node;
  u32 const words = searchWords(cfg->num);
  for (u32 k = lane; k < words; k += 32)
    sets[(u64)v * words + k] = served[(u64)i * words + k];
}
