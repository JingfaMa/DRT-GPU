/* 算法 9、10。计算绕行代价，选择可行插入位置，供 RR-V 和 Search 通过 buildFullGroup 并行评估。 */
#ifndef _DRT_FULL_CL_
#define _DRT_FULL_CL_

#include "kernels/full.h"
#include "kernels/insertion.clh"

#ifdef __OPENCL_C_VERSION__
#define FULL_GLOBAL __global
#else
#define FULL_GLOBAL
#endif

/*
 * Algorithm 9 -- detour due to the insertion of one event.
 * For a pickup, use the parent. For a dropoff, the pickup has already
 * been inserted. In the same gap it is the immediate predecessor.
 * Both gap indices refer to the original parent. No wait is charged.
 */
static inline i32 detour(struct InsertionData const *d, struct Vehicle const *v,
                        struct Route const parent, struct Stop const e,
                        struct Position const pos, i64 *delta)
{
  bool const pu = e.kind == DRT_STOP_PICKUP;
  u32 const g = pu ? pos.pu : pos.drop;
  if (!v || !delta || !d->reqs || !d->states || e.req >= d->nreqs || e.kind > DRT_STOP_DROPOFF ||
      (parent.sz && !d->stops) || g > parent.sz || (!pu && !compatible(pos, parent.sz)) ||
      (u64)parent.first + parent.sz > d->nstops)
    return DRT_INSERT_INVALID;

  bool const same = !pu && pos.pu == g;
  u32 const node = timeKey(d, e);
  u32 prev = DRT_CAR_KEY, a, b, old;
  i32 status;

  /* (0) The predecessor is pu(r), a preceding event, or the vehicle. */
  if (same) {
    prev = d->reqs[e.req].pu;
    a = d->states[e.req].direct;
    if (a == DRT_TIME_MISSING)
      return DRT_INSERT_MISSING;
    if (a == DRT_UNREACHABLE)
      return DRT_INSERT_REJECT;
  } else {
    if (g)
      prev = timeKey(d, d->stops[parent.first + g - 1]);
    status = travelTime(d, prev, e, &a);
    if (status != DRT_INSERT_OK)
      return status;
  }

  /* (1) TAIL, including an empty route. */
  if (g == parent.sz) {
    *delta = a;
    return DRT_INSERT_OK;
  }

  /* (2) Replace prev -> next by prev -> node -> next. */
  struct Stop const next = d->stops[parent.first + g];
  status = travelTime(d, node, next, &b);
  if (status != DRT_INSERT_OK)
    return status;
  status = travelTime(d, prev, next, &old);
  if (status != DRT_INSERT_OK)
    return status;
  *delta = (i64)a + b - old;
  return DRT_INSERT_OK;
}

/*
 * Algorithm 10 -- insert a request into a given parent under Cfull.
 * The event being minimized is pu(r) first, then do(r). The latter
 * must follow the selected pickup. Keep the first minimum on a tie.
 *
 * A pickup qualifies if some dropoff completes it under Cfull. This
 * lets replayInsertion test the entire schedule, including old riders,
 * without inventing a dropoff time or keeping a seat until TAIL.
 * The caller owns a separate child buffer. Only success publishes it.
 */
static inline i32 fullCheck(struct InsertionData const *d, struct InsertionCheck const *c,
                            struct Vehicle const *v, struct Route const parent,
                            FULL_GLOBAL struct Stop *children, u32 const first,
                            u32 const slots, struct InsertionResult *result)
{
  u32 const req = c->req, m = parent.sz;
  if (!result)
    return DRT_INSERT_INVALID;
  result->valid = 0;
  if (c->mode != DRT_CHECK_FULL || !c->phi_den || c->Tmax == DRT_TIME_NONE ||
      c->Tk == DRT_TIME_NONE || v->ready_t == DRT_TIME_NONE || v->load > v->capacity ||
      !d->reqs || !d->states || req >= d->nreqs || (m && !d->stops) ||
      (u64)parent.first + m > d->nstops || !children || (u64)first + m + 2 > slots)
    return DRT_INSERT_INVALID;
  struct InsertionRequest const r = d->reqs[req];
  struct RequestState const s = d->states[req];
  if (!r.q || r.t == DRT_TIME_NONE)
    return DRT_INSERT_INVALID;
  if (r.q > v->capacity || s.direct == DRT_UNREACHABLE ||
      s.latest_pickup != DRT_TIME_NONE || s.actual_pickup != DRT_TIME_NONE)
    return DRT_INSERT_REJECT;
  if (s.direct == DRT_TIME_MISSING)
    return DRT_INSERT_MISSING;
  for (u32 i = 0; i < m; ++ i) {
    struct Stop const e = d->stops[parent.first + i];
    if (e.req >= d->nreqs || e.kind > DRT_STOP_DROPOFF)
      return DRT_INSERT_INVALID;
    if (e.req == req)
      return DRT_INSERT_REJECT;
  }

  struct Position pos = initPosition(m);
  struct Stop const pu = {req, DRT_STOP_PICKUP, DRT_TIME_NONE};
  struct Stop const drop = {req, DRT_STOP_DROPOFF, DRT_TIME_NONE};
  FULL_GLOBAL struct Stop *trial = children + first;
  i64 best_pu = 0, best_drop = 0;
  bool found = false;
  u32 leg;
  i32 status = travelTime(d, DRT_CAR_KEY, pu, &leg); /* (18) */
  if (status != DRT_INSERT_OK)
    return status;

  /* (0) Pick the least-detour pickup admitting a complete insertion.
   * A running minimum replaces sorting S. Stop at the first feasible
   * dropoff for each improving pickup and remember that lower bound.
   */
  for (u32 g = 0; g <= m; ++ g) {
    struct Position at = {g, g};
    i64 cost;
    status = detour(d, v, parent, pu, at, &cost);
    if (status < 0)
      return status;
    if (status == DRT_INSERT_REJECT || (found && cost >= best_pu))
      continue;
    for (; at.drop <= m; ++ at.drop) {
      status = replayInsertion(d, c, v, parent, at, trial);
      if (status < 0)
        return status;
      if (status == DRT_INSERT_OK) {
        pos = at;
        best_pu = cost;
        found = true;
        break;
      }
    }
  }
  if (!found)
    return DRT_INSERT_REJECT;

  /* (1) Fix pu(r). The first feasible dropoff is already known.
   * Test later gaps only if they can improve its detour.
   */
  status = detour(d, v, parent, drop, pos, &best_drop);
  if (status != DRT_INSERT_OK)
    return status;
  for (u32 g = pos.drop + 1; g <= m; ++ g) {
    struct Position const at = {pos.pu, g};
    i64 cost;
    status = detour(d, v, parent, drop, at, &cost);
    if (status < 0)
      return status;
    if (status == DRT_INSERT_REJECT || cost >= best_drop)
      continue;
    status = replayInsertion(d, c, v, parent, at, trial);
    if (status < 0)
      return status;
    if (status == DRT_INSERT_OK) {
      pos = at;
      best_drop = cost;
    }
  }

  /* (2) A rejected trial may have overwritten a prefix. Replay the
   * selected pair once to publish exactly its events and service times.
   */
  status = replayInsertion(d, c, v, parent, pos, trial);
  if (status != DRT_INSERT_OK)
    return status;
  result->req = req;
  result->pos = pos;
  result->route.first = first;
  result->route.sz = m + 2;
  result->detour = best_pu + best_drop;
  result->valid = 1;
  return DRT_INSERT_OK;
}

/* Number legal pairs by dropoff row: (0,0), (0,1), (1,1), ...
 * Integer binary lifting avoids sqrt rounding at triangular boundaries.
 * DRT_FULL_GAPS is a power of two, including the final tail gap. */
static inline struct Position fullPosition(u32 const index) {
  u32 h = 0;
  for (u32 step = DRT_FULL_GAPS / 2; step; step >>= 1) {
    u32 const row = h + step;
    h = row * (row + 1) / 2 <= index ? row : h;
  }
  struct Position const pos = {index - h * (h + 1) / 2, h};
  return pos;
}

/* Algorithm 10 selects the pickup first. A pickup must have a feasible
 * dropoff. Gap order is the stable tie-break at each of the two stages.
 * DRT_POS_NONE denotes no feasible pair. */
struct FullChoice {
  i64 pickup, drop;
  struct Position pos;
};

static inline bool fullBetter(struct FullChoice const a, struct FullChoice const b) {
  /* Compare the complete key. Each field is defined even on a padding lane. */
  u32 const h = (u32)(a.drop < b.drop) |
                ((u32)(a.drop == b.drop) & (u32)(a.pos.drop < b.pos.drop));
  u32 const p = (u32)(a.pos.pu < b.pos.pu) | ((u32)(a.pos.pu == b.pos.pu) & h);
  u32 const less = (u32)(a.pickup < b.pickup) | ((u32)(a.pickup == b.pickup) & p);
  return (u32)(a.pos.pu != DRT_POS_NONE) & ((u32)(b.pos.pu == DRT_POS_NONE) | less);
}

/* Algorithm 9. Tail legs and the replaced tail arc are zero in the
 * gap cache. In the same gap, dropoff replaces pickup -> successor. */
static inline struct FullChoice fullChoice(struct Position const pos,
                                          struct InsertionGap const p,
                                          struct InsertionGap const h, u32 const direct) {
  struct FullChoice a;
  a.pos = pos;
  a.pickup = (i64)p.toPU + p.fromPU - p.original;
  a.drop = pos.pu == pos.drop ? (i64)direct + h.fromDO - p.fromPU
                              : (i64)h.toDO + h.fromDO - h.original;
  return a;
}

#undef FULL_GLOBAL

#ifdef __OPENCL_C_VERSION__

/*
 * Algorithms 9 and 10 -- full insertion for a batch of search tasks.
 * Each task specifies a vehicle, a parent route and a request. At depth
 * one, tasks are obtained from the set bits of the Fast bitmap. Later,
 * Algorithm 11 supplies the surviving parents and compatible requests.
 *
 * 'base' and 'sz' select [base, base + sz) in tasks. Each task i owns
 * results[i], status[i] and stride slots starting at children[i * stride].
 * 'slots' is the total number of Stop entries in children. Input stops
 * and output children are separate buffers. Swap them between layers.
 * Launch fullGroups(sz) groups. Each fixed team owns a disjoint task,
 * a row of gap records and a slice of the reduction array. All lanes,
 * including padding in the last group, participate in every barrier.
 * Allocate fullGapCount(stride) rows of DRT_FULL_TASKS gap records
 * and DRT_FULL_WIDTH clock values in local memory.
 */
__attribute__ ((reqd_work_group_size(DRT_FULL_WIDTH, 1, 1)))
kernel void buildFullGroup
(global struct Vehicle const *vehs,
 global struct InsertionRequest const *reqs,
 global struct RequestState const *states,
 global struct Stop const *stops,
 global u32 const *times,
 global struct FullTask const *tasks,
 u32 const nvehs, u32 const nreqs, u32 const nstops,
 u32 const nroots, u32 const groups, u64 const ntimes, u32 nodes, u32 page,
 u32 const Tk, u32 const Tmax, u32 const phi_num, u32 const phi_den,
 u32 const num, u32 const base, u32 const sz,
 u32 const stride, u32 const slots,
 global struct Stop *children,
 global struct InsertionResult *results,
 global i32 *status,
 local struct InsertionGap *cache, local u32 *clocks)
{
  u64 const start = get_group_id(0) * (u64)DRT_FULL_TASKS;
  if (start >= sz || (u64)base + sz > num)
    return; /* uniform across the entire work-group */

  u32 const lid = (u32)get_local_id(0);
  u32 const team = lid / DRT_FULL_LANES, lane = lid % DRT_FULL_LANES;
  u32 const head = team * DRT_FULL_LANES;
  bool const live = start + team < sz;
  /* Padding lanes may read only the first valid descriptor of this group.
   * They never prepare gaps, replay a route or write an output. */
  u32 const i = base + (u32)start + (live ? team : 0);
  struct FullTask const task = tasks[i];
  u32 const m = task.parent.sz;
  u64 const first = (u64)i * stride;
  bool const valid = live && vehs && reqs && states && (!m || stops) &&
                     task.veh < nvehs && task.req < nreqs &&
                     (u64)m + 2 <= stride && first + stride <= slots &&
                     (u64)task.parent.first + m <= nstops;
  struct Vehicle v = {0};
  struct InsertionRequest r = {0};
  struct RequestState s = {0};
  if (valid) {
    v = vehs[task.veh];
    r = reqs[task.req];
    s = states[task.req];
  }
  struct TimeLayout layout = timeLayout(nvehs, nroots, groups);
  layout.nodes = nodes;
  layout.pitch = page;
  layout.candidate = task.req;
  layout.parent = task.parent;
  /* 0 = resident, 1 = raw page, K+1 = K exact dictionary values.
   * Indices are absolute within this page. Every lane uses one format. */
  if (page > 1)
    layout.codes = times[(u64)(page - 1) + (i - base)];
  struct InsertionData const d = {reqs, states, stops, times + (page == 1 ? times[i - base] : 0),
                                  nreqs, nstops, task.veh, ntimes,
                                  layout};
  struct InsertionCheck const c = {task.req, DRT_CHECK_FULL, Tk, Tmax, phi_num, phi_den, 1};
  u32 const pitch = fullGapCount(stride);
  local struct InsertionGap *gaps = cache + team * pitch;
  local struct FullChoice choices[DRT_FULL_WIDTH];
  local u32 errors[DRT_FULL_WIDTH];

  /* (0) Resolve each directed leg once per gap. Publish a private flag
   * per lane so no atomic update or cross-team error is needed. */
  bool const prepare = valid && m < pitch && phi_den &&
                       Tk != DRT_TIME_NONE && Tmax != DRT_TIME_NONE &&
                       v.ready_t != DRT_TIME_NONE && v.load <= v.capacity &&
                       r.q && r.q <= v.capacity && r.t != DRT_TIME_NONE &&
                       s.direct < DRT_TIME_MISSING && s.actual_pickup == DRT_TIME_NONE &&
                       s.latest_pickup == DRT_TIME_NONE;
  u32 bad = !prepare;
  if (prepare)
    for (u32 g = lane; g <= m; g += DRT_FULL_LANES)
      bad |= !prepareGap(&d, &c, &v, task.parent, g, gaps);
  errors[lid] = bad;
  barrier(CLK_LOCAL_MEM_FENCE);
  for (u32 j = 0; j < DRT_FULL_LANES; ++ j)
    bad |= errors[head + j];

  /* (1) Enumerate the same triangle for every task. Columns of clocks
   * belong to physical lanes, so different teams never alias. */
  u32 const ready = max(v.ready_t, Tk), horizon = lastSecond((u64)Tk + Tmax);
  u32 const pairs = bad ? 0 : (m + 1) * (m + 2) / 2;
  struct FullChoice best = {0, 0, {DRT_POS_NONE, DRT_POS_NONE}};
  for (u32 t = lane; t < pairs; t += DRT_FULL_LANES) {
    struct Position const pos = fullPosition(t);
    u32 pickup, dropoff;
    u32 const ok = testGaps(gaps, clocks + lid, DRT_FULL_WIDTH, m, pos, ready, r, s.direct,
                            horizon, &pickup, &dropoff);
    struct FullChoice const a = fullChoice(pos, gaps[pos.pu], gaps[pos.drop], s.direct);
    best = (ok & fullBetter(a, best)) ? a : best;
  }

  /* (2) Independent stable minima. Barriers are always group-wide.
   * Never compare candidates from different requests. */
  choices[lid] = best;
  barrier(CLK_LOCAL_MEM_FENCE);
  for (u32 step = DRT_FULL_LANES / 2; step; step >>= 1) {
    if (lane < step) {
      struct FullChoice const other = choices[lid + step];
      best = fullBetter(other, best) ? other : best;
      choices[lid] = best;
    }
    barrier(CLK_LOCAL_MEM_FENCE);
  }

  /* (3) The leader replays the sole winner using its own clock column.
   * Defer the scalar safety check until after the final group barrier. */
  best = choices[head];
  struct Position const pos = best.pos;
  bool const found = pos.pu != DRT_POS_NONE;
  if (!lane && live) {
    struct InsertionResult out = {0, task.req, {DRT_POS_NONE, DRT_POS_NONE}, {0, 0}, 0};
    if (found) {
      u32 pickup, dropoff;
      testGaps(gaps, clocks + head, DRT_FULL_WIDTH, m, pos, ready, r, s.direct,
               horizon, &pickup, &dropoff);
      struct Stop const a = {task.req, DRT_STOP_PICKUP, pickup};
      struct Stop const b = {task.req, DRT_STOP_DROPOFF, dropoff};
      children[first + pos.pu] = a;
      children[first + pos.drop + 1] = b;
      out.valid = 1;
      out.pos = pos;
      out.route.first = (u32)first;
      out.route.sz = m + 2;
      out.detour = best.pickup + best.drop;
    }
    if (!valid || !bad) {
      results[i] = out;
      status[i] = !valid ? DRT_INSERT_INVALID : found ? DRT_INSERT_OK : DRT_INSERT_REJECT;
    }
  }
  barrier(CLK_LOCAL_MEM_FENCE);
  if (found) {
    for (u32 j = lane; j < m; j += DRT_FULL_LANES) {
      struct Stop e = stops[task.parent.first + j];
      e.t = clocks[j * DRT_FULL_WIDTH + head];
      children[first + j + (j >= pos.pu) + (j >= pos.drop)] = e;
    }
  } else if (!lane && valid && bad) {
    /* Overflow of the local cache or incomplete data affects this task
     * only. Observe missing legs in the original scalar visit order. */
    struct InsertionResult out = {0, task.req, {DRT_POS_NONE, DRT_POS_NONE}, {0, 0}, 0};
    status[i] = fullCheck(&d, &c, &v, task.parent, children, (u32)first, slots, &out);
    results[i] = out;
  }
}

#endif /* __OPENCL_C_VERSION__ */
#endif /* _DRT_FULL_CL_ */
