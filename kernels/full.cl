/* 算法 9、10 的并行入口 buildFullGroup。一个工作组分成多个小组，分别评估插入任务，供 RR-V 和 Search 调用。 */
#ifndef _DRT_FULL_CL_
#define _DRT_FULL_CL_

#include "kernels/full.h"
#include "kernels/full.clh"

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

#endif /* _DRT_FULL_CL_ */
