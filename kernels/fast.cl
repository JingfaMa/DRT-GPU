/* 算法 8。按方向、时间与路线约束快速筛选车辆和订单，生成候选位图，供 RR-V 使用。 */
#ifndef _DRT_FAST_CL_
#define _DRT_FAST_CL_

#include "kernels/insertion.clh"

/* Keep the same validation precedence in the reference and cached paths.
 * In particular a direction rejection does not require a direct time. */
static inline i32 fastEligible(struct InsertionRequest const r, struct RequestState const s,
                               u32 const capacity, u32 const dir)
{
  u32 const invalid = (!r.q) | (r.t == DRT_TIME_NONE);
  u32 const pass = (dir != 0) & (r.q <= capacity) & (s.direct != DRT_UNREACHABLE) &
                   (s.actual_pickup == DRT_TIME_NONE) & (s.latest_pickup == DRT_TIME_NONE);
  i32 const code = s.direct == DRT_TIME_MISSING ? DRT_INSERT_MISSING : DRT_INSERT_OK;
  return invalid ? DRT_INSERT_INVALID : pass ? code : DRT_INSERT_REJECT;
}

/*
 * Algorithm 8 -- feasibility check against Cfast.
 * Try pickup first and keep the first admissible gap. Try dropoff
 * starting at that same gap. Gap v->route.sz denotes TAIL.
 * Only the cursor of an accepted event advances. No trial route is
 * copied, and no work-item changes the vehicle's remaining events.
 */
static inline i32 fastCheck(struct InsertionData const *d, struct Vehicle const *v,
                           u32 const Tk, u32 const req, u32 const dir_ok,
                           struct Position *result)
{
  struct Route const route = v->route;
  struct Position pos = initPosition(route.sz);
  if (!result || req >= d->nreqs || !d->reqs || !d->states || (route.sz && !d->stops) ||
      (u64)route.first + route.sz > d->nstops || route.sz > (-1u) - 2 ||
      Tk == DRT_TIME_NONE || v->ready_t == DRT_TIME_NONE || v->load > v->capacity)
    return DRT_INSERT_INVALID;

  struct InsertionRequest const r = d->reqs[req];
  struct RequestState const s = d->states[req];
  i32 const eligible = fastEligible(r, s, v->capacity, dir_ok);
  if (eligible != DRT_INSERT_OK)
    return eligible;

  /* Check the entire parent, even if both events fit at the head. */
  for (u32 i = 0; i < route.sz; ++ i) {
    struct Stop const e = d->stops[route.first + i];
    if (e.req >= d->nreqs || e.kind > DRT_STOP_DROPOFF)
      return DRT_INSERT_INVALID;
    if (e.req == req)
      return DRT_INSERT_REJECT;
  }

  struct InsertionCheck const c = {req, DRT_CHECK_FAST, Tk, 0, 0, 1, dir_ok};
  struct InsertionCursor cur = {v->ready_t > Tk ? v->ready_t : Tk, v->load};
  struct Stop const pu = {req, DRT_STOP_PICKUP, DRT_TIME_NONE};
  struct Stop const drop = {req, DRT_STOP_DROPOFF, DRT_TIME_NONE};
  u32 from = DRT_CAR_KEY, picked = DRT_TIME_NONE;

  for (u32 g = 0; g <= route.sz; ++ g) {
    u32 leg, next = 0, onward = 0;
    i32 status;
    bool const tail = g == route.sz;
    struct Stop old = {0, 0, 0};
    if (!tail) {
      old = d->stops[route.first + g];
      next = timeKey(d, old);
    }

    /* (0) Try pu(r) before the next event or at the tail. */
    if (picked == DRT_TIME_NONE) {
      status = travelTime(d, from, pu, &leg);
      if (status < 0 || (g == 0 && status == DRT_INSERT_REJECT))
        return status; /* (18), the vehicle must be able to reach pu(r) */
      if (status == DRT_INSERT_OK) {
        struct InsertionCursor trial = cur;
        status = check(d, &c, v, pu, leg, DRT_TIME_NONE, &trial);
        /* A one-way road may put this pickup beyond the next stop.
         * Such a gap cannot serve as the first pickup position. */
        if (status == DRT_INSERT_OK && !tail)
          status = travelTime(d, r.pu, old, &onward);
        if (status < 0)
          return status;
        if (status == DRT_INSERT_OK) {
          cur = trial;
          pos.pu = g;
          picked = cur.t;
          from = r.pu;
        }
      }
    }

    /* (1) Try do(r). A failed connection to the successor must leave
     * the passenger onboard for the next trial. */
    if (picked != DRT_TIME_NONE) {
      struct InsertionCursor trial = cur;
      if (g == pos.pu) {
        leg = s.direct;
        status = DRT_INSERT_OK;
      } else
        status = travelTime(d, from, drop, &leg);
      if (status == DRT_INSERT_OK)
        status = check(d, &c, v, drop, leg, picked, &trial);
      if (status == DRT_INSERT_OK && !tail)
        status = travelTime(d, r.drop, old, &leg);
      if (status < 0)
        return status;
      if (status == DRT_INSERT_OK) {
        pos.drop = g;
        if (!compatible(pos, route.sz))
          return DRT_INSERT_REJECT;
        *result = pos;
        return DRT_INSERT_OK;
      }
    }

    /* (2) Advance through one original event, including its seat change. */
    if (tail)
      break;
    if (pos.pu == g)
      leg = onward;
    else {
      status = travelTime(d, from, old, &leg);
      if (status != DRT_INSERT_OK)
        return status;
    }
    status = check(d, &c, v, old, leg, DRT_TIME_NONE, &cur);
    if (status != DRT_INSERT_OK)
      return status;
    from = next;
  }
  return DRT_INSERT_REJECT;
}

#ifdef __OPENCL_C_VERSION__

#include "kernels/bitmap.clh"

/* Prefix of the ORIGINAL committed route. Before its first pickup,
 * every candidate on this vehicle sees the same clock and seat count.
 * One arc is t -> max(t + drive, earliest). Composition is associative.
 * Two banks avoid in-place cross-lane dependencies during the scan. */
struct FastSpan {
  u64 drive, earliest;
  i64 change;
};

struct FastCache {
  struct FastSpan span[2][32];
  u32 fallback;
};

static inline bool fastPrefix(struct InsertionData const *d, struct Vehicle const *v,
                              u32 const Tk, local struct FastCache *cache,
                              u32 *bank, u32 *slot)
{
  u32 const lane = (u32)get_local_id(0), m = v->route.sz;
  u32 const start = v->route.first;
  *bank = 0;
  *slot = 0;
  if (Tk == DRT_TIME_NONE || v->ready_t == DRT_TIME_NONE || v->load > v->capacity ||
      m > 32 || (u64)start + m > d->nstops || !d->reqs || !d->states || !d->times)
    return false;
  if (!m)
    return true;
  if (!d->stops)
    return false;

  u64 const first = (u64)d->layout.groups * 2;
  u32 const key = timeKey(d, d->stops[start]);
  if (key < first || (u64)key + m > first + d->layout.roots ||
      first + d->layout.roots > DRT_NO_KEY)
    return false;
  *slot = key - (u32)first;
  u64 const base = d->layout.route + *slot;
  /* Every order in the word uses this same range of committed stops.
   * Check all four directed legs for all OD groups before scanning gaps.
   * A short buffer still follows fastCheck's exact access order. */
  u64 const links = ((u64)*slot + m) * d->layout.groups * 4;
  if (!d->layout.pitch && (base + m > d->ntimes || d->layout.link > d->ntimes ||
      links > d->ntimes - d->layout.link))
    return false;

  u32 const ready = max(Tk, v->ready_t);
  if (!lane)
    cache->fallback = 0;
  struct FastSpan a = {0, 0, 0};
  bool valid = true;
  if (lane < m) {
    struct Stop const e = d->stops[start + lane];
    valid = timeKey(d, e) == key + lane;
    if (valid) {
      struct InsertionRequest const r = d->reqs[e.req];
      u32 const actual = d->states[e.req].actual_pickup;
      bool const pickup = e.kind == DRT_STOP_PICKUP;
      a.drive = d->times[d->layout.pitch ? 1 + 5 * lane : base + lane];
      a.earliest = pickup ? r.t : 0;
      a.change = pickup ? (i64)r.q : -(i64)r.q;
      valid = (r.q != 0) & (r.t != DRT_TIME_NONE) & (a.drive < DRT_TIME_MISSING) &
              ((actual == DRT_TIME_NONE) | (!pickup & (actual <= ready)));
    }
  }
  cache->span[0][lane] = a;
  barrier(CLK_LOCAL_MEM_FENCE);
  for (u32 step = 1; step < m; step <<= 1) {
    if (lane >= step && lane < m) {
      struct FastSpan const left = cache->span[*bank][lane - step];
      a.earliest = max(a.earliest, left.earliest + a.drive);
      a.drive += left.drive;
      a.change += left.change;
    }
    *bank ^= 1;
    cache->span[*bank][lane] = a;
    barrier(CLK_LOCAL_MEM_FENCE);
  }
  if (lane < m) {
    u64 const t = max((u64)ready + a.drive, a.earliest);
    i64 const load = (i64)v->load + a.change;
    if (!valid || t >= DRT_TIME_NONE || load < 0 || load > v->capacity)
      atomic_or(&cache->fallback, 1u);
    cache->span[*bank][lane].earliest = t;
    cache->span[*bank][lane].change = load;
  }
  barrier(CLK_LOCAL_MEM_FENCE);
  return !cache->fallback;
}

/* Algorithm 8. Only the first reachable pickup satisfying Cfast can
 * win. Direct P->D meets (12) by construction. A one-way exit at D
 * may force a later drop: resume the exact scalar rule in that case.
 * Never speculate a missing-data error from an unvisited leg. */
static inline i32 fastScreen(struct InsertionData const *d, struct Vehicle const *v,
                             u32 const Tk, u32 const req, u32 const dir,
                             local struct FastSpan const *prefix, u32 const slot)
{
  struct Position pos;
  if (req >= d->nreqs)
    return DRT_INSERT_INVALID;
  struct InsertionRequest const r = d->reqs[req];
  struct RequestState const s = d->states[req];
  i32 const eligible = fastEligible(r, s, v->capacity, dir);
  if (eligible != DRT_INSERT_OK)
    return eligible;

  u32 const od = r.pu / 2;
  bool const paged = d->layout.pitch != 0;
  u64 const car = paged ? 0 : (u64)d->veh * d->layout.groups + od;
  if (od >= d->layout.groups || (r.pu & 1u) || r.drop != r.pu + 1 ||
      car >= d->layout.route || car >= d->ntimes)
    return fastCheck(d, v, Tk, req, dir, &pos);

  u32 leg = d->times[car];
  if (leg >= DRT_TIME_MISSING)
    return leg == DRT_TIME_MISSING ? DRT_INSERT_MISSING : DRT_INSERT_REJECT;
  u64 t = max(v->ready_t, Tk);
  u32 load = v->load;
  u64 const latest = (u64)r.t + r.Wmax;
  u64 const step = paged ? 5 : (u64)d->layout.groups * 4;
  u64 at = paged ? 2 : d->layout.link + ((u64)slot * d->layout.groups + od) * 4;
  /* Interior gaps have an outgoing arc. Stop at the FIRST admissible
   * pickup, even if a one-way exit later forces a different dropoff. */
  for (u32 g = 0; g < v->route.sz; ++ g, at += step) {
    u64 const picked = max(t + leg, (u64)r.t);
    u32 const fits = (r.q <= v->capacity - load) & (picked <= latest) &
                     (picked < DRT_TIME_NONE) & (leg != DRT_UNREACHABLE);
    u32 const onward = d->times[at + 1]; /* P->S */
    if (fits & (onward != DRT_UNREACHABLE)) {
      if (onward == DRT_TIME_MISSING)
        return DRT_INSERT_MISSING;
      u32 const exitTime = d->times[at + 3]; /* D->S */
      if ((picked + s.direct >= DRT_TIME_NONE) | (exitTime == DRT_UNREACHABLE))
        return fastCheck(d, v, Tk, req, dir, &pos);
      return exitTime == DRT_TIME_MISSING ? DRT_INSERT_MISSING : DRT_INSERT_OK;
    }
    t = prefix[g].earliest;
    load = (u32)prefix[g].change;
    leg = d->times[at]; /* S->P */
    if (leg == DRT_TIME_MISSING)
      return DRT_INSERT_MISSING;
  }
  /* TAIL includes an empty route. There is no successor to read. */
  u64 const picked = max(t + leg, (u64)r.t);
  u32 const fits = (r.q <= v->capacity - load) & (picked <= latest) &
                   (leg != DRT_UNREACHABLE) & (picked + s.direct < DRT_TIME_NONE);
  return fits ? DRT_INSERT_OK : DRT_INSERT_REJECT;
}

/* All lanes call the scan, even when an order column is padding. */
static inline uint4 fastWord(struct InsertionData const *d, struct Vehicle const *v,
                            u32 const Tk, global u32 const *members, global u8 const *dir,
                            u32 const num, u32 const first, u32 const base, u64 const end,
                            local struct FastCache *cache, local uint4 *parts)
{
  u32 const lane = (u32)get_local_id(0), j = first + lane;
  u32 bank, slot;
  bool const cached = fastPrefix(d, v, Tk, cache, &bank, &slot);
  bool const active = j >= base && j < end;
  i32 status = DRT_INSERT_REJECT;
  if (active) {
    u32 const req = members[j], direction = dir[(u64)d->veh * num + j];
    struct Position pos;
    struct InsertionData item = *d;
    item.layout.candidate = req;
    if (item.layout.pitch)
      item.times += (u64)(j - base) * item.layout.pitch;
    status = cached ? fastScreen(&item, v, Tk, req, direction, cache->span[bank], slot)
                    : fastCheck(&item, v, Tk, req, direction, &pos);
  }
  return bitmapWord(parts, lane, status, active || j >= num);
}

/* A complete word has a single writer. At an unaligned block boundary
 * retain the other bits, including those from an adjacent block. */
static inline void writeFastWord(global u32 *dst, u32 const mask, u32 const bits)
{
  if (mask == -1u) {
    *dst = bits;
    return;
  }
  u32 old = atomic_or(dst, 0u);
  for (;;) {
    u32 const prev = atomic_cmpxchg(dst, old, (old & ~mask) | (bits & mask));
    if (prev == old)
      return;
    old = prev;
  }
}

/*
 * One cluster, vehicles starting at 'no', columns [base, base + sz).
 * members[j] indexes reqs and states. dir_ok[v * num + j] is the
 * directional test for vehicle v and column j in this cluster.
 * Indexed requests and times are shared by Fast and all search layers.
 *
 * One work-group per 32-bit word, one work-item per vehicle/request pair.
 * local size (32, 1), global size (32 * words touched, vehicles in batch).
 * All three bitmaps have nvehs rows of ceil(num / 32) words. The same
 * pair must not be submitted twice concurrently. Padded lanes also wait.
 */
__attribute__ ((reqd_work_group_size(32, 1, 1)))
kernel void buildFast
(global struct Vehicle const *vehs,
 global struct InsertionRequest const *reqs,
 global struct RequestState const *states,
 global struct Stop const *stops,
 global u32 const *times,
 global u32 const *members,
 global u8 const *dir_ok,
 u32 const nvehs, u32 const nreqs, u32 const nstops,
 u32 const nroots, u32 const groups, u64 const ntimes,
 u32 const Tk, u32 const no, u32 const num,
 u32 const base, u32 const sz,
 global u32 *bitmap, global u32 *missing, global u32 *invalid)
{
  u64 const row = (u64)no + get_group_id(1);
  u64 const word = (u64)(base / 32) + get_group_id(0);
  u64 const end = (u64)base + sz;
  if (!sz || row >= nvehs || end > num || word * 32 >= end)
    return; /* uniform across the work-group */

  local struct FastCache cache;
  local uint4 parts[32];
  struct InsertionData const d = {reqs, states, stops, times, nreqs, nstops, (u32)row,
                                  ntimes, timeLayout(nvehs, nroots, groups)};
  struct Vehicle const v = vehs[row];
  uint4 const masks = fastWord(&d, &v, Tk, members, dir_ok, num, (u32)(word * 32),
                               base, end, &cache, parts);
  if (!get_local_id(0)) {
    u64 const at = row * (((u64)num + 31) / 32) + word;
    writeFastWord(bitmap + at, masks.w, masks.x);
    writeFastWord(missing + at, masks.w, masks.y);
    writeFastWord(invalid + at, masks.w, masks.z);
  }
}
#endif

#endif /* _DRT_FAST_CL_ */
