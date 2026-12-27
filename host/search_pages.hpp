/* 在时间表放不下时整理父路线和所需路段，用时间值字典与下标减少重复上传。 */
#pragma once
#include "time_pages.hpp"
#include <unordered_map>

namespace drt_example {
  // One dictionary per invocation of runBeamSearch. Only the exact u32
  // travel times are interned. Route direction and slot order stay intact.
  struct PageCodes {
    std::unordered_map<u32, u32> ids;
    std::vector<u32> codes;

    // GPU layout: [dictionary][task offsets][packed indices]. A single
    // write appends new entries and replaces the previous offsets/indices.
    // Return 1 for raw words or 1 + dictionary size for indexed times.
    u32 encode(std::vector<u32> const &raw, u32 n, u64 capacity,
               std::vector<u32> &send, u32 &start) {
      start = narrow(ids.size());
      send.clear();
      codes.clear();
      size_t const legs = raw.size() - n;
      for (size_t i = n; i < raw.size(); ++i) {
        auto const [it, fresh] = ids.emplace(raw[i], u32(ids.size()));
        if (fresh) send.push_back(raw[i]);
        codes.push_back(it->second);
        if (ids.size() > 65536) break;
      }
      u32 const size = narrow(ids.size());
      u32 const lanes = size <= 256 ? 4 : 2;
      size_t const packed = (legs + lanes - 1) / lanes;
      // The packet must fit both the device budget and the old raw
      // transfer size. No change to the launch range or task order.
      if (size > 65536 || size + u64(n) + packed > capacity ||
          send.size() + packed >= legs || (size + u64(n)) * lanes + legs > UINT32_MAX) {
        ids.clear();
        start = 0;
        send.assign(raw.begin(), raw.end());
        return 1;
      }
      u32 const first = (size + n) * lanes;
      for (u32 i = 0; i < n; ++i)
        send.push_back(first + (raw[i] - n));
      size_t const begin = send.size();
      send.resize(begin + packed, 0);
      for (size_t i = 0; i < legs; ++i)
        send[begin + i / lanes] |= codes[i] << ((i % lanes) * (32 / lanes));
      return size + 1;
    }
  };

  // A retained parent is the preceding row plus a single GPU-chosen
  // insertion. Keep only node IDs for two frontiers, never Stop clocks.
  class SearchPages {
    struct Row { u32 veh, count; size_t offset; };
    struct Frontier {
      std::vector<Row> rows;
      std::vector<u32> path;
      void clear() { rows.clear(); path.clear(); }
    };
    Frontier prior, current;
    PageCodes dict;
    std::vector<u32> raw, input, headers;
    u64 length = 0, fetched = 0;
    size_t cursor = 0;
    u32 rows = 0, left = 0, remaining = 0;
    bool root = false;

    // Host storage cannot be reused until its own transfer completes.
    // Device commands share the same time buffer on the in-order queue.
    struct Stage {
      std::vector<u32> data;
      cl_event done = nullptr;
      void wait() {
        if (!done) return;
        cl_int const rc = clWaitForEvents(1, &done);
        clReleaseEvent(done);
        done = nullptr;
        checkCL(rc, "Search time upload");
      }
      ~Stage() {
        if (done) {
          clWaitForEvents(1, &done);
          clReleaseEvent(done);
        }
      }
    } stage[2];
    u32 turn = 0;

    // Read the current window of request IDs in bounded contiguous chunks.
    // The source is the next node buffer, unused until makeSearchNodes.
    void refill(Queue &q, cl_mem records) {
      if (fetched >= length) throw std::logic_error("Truncated Search edits");
      size_t const count = std::min<u64>(input.size(), length - fetched);
      input.resize(count);
      q.read(records, input.data(), count * sizeof(u32), size_t(fetched) * sizeof(u32));
      fetched += count;
      cursor = 0;
    }
    u32 take(Queue &q, cl_mem records) {
      if (cursor == input.size()) refill(q, records);
      return input[cursor++];
    }

    void parent(TimePages const &page, u32 pitch) {
      if (current.rows.size() >= rows) throw std::logic_error("Search edit count");
      auto const *edit = headers.data() + 5 * current.rows.size();
      left = edit[0];
      u32 const source = edit[1], req = edit[2], pu = edit[3], drop = edit[4];
      if (left > remaining) throw std::logic_error("Search candidate range");
      if (!left) {
        // Preserve dense parent indices. An empty row has no descendants.
        current.rows.push_back({0, 0, 0});
        return;
      }
      auto const od = page.requests.at(req);
      u32 const veh = root ? source : prior.rows.at(source).veh;
      auto const route = page.vehicles.at(veh).route;
      u32 const m = root ? route.sz : prior.rows[source].count;
      if ((!root && !m) || pu > drop || drop > m || 2 + 5ull * (u64(m) + 2) > pitch)
        throw std::logic_error("Invalid Full insertion edit");
      auto &path = current.path;
      auto const offset = path.size();
      current.rows.push_back({veh, m + 2, offset});
      path.resize(offset + m + 2);
      for (u32 i = 0; i < m; ++i)
        path[offset + i + (i >= pu) + (i >= drop)] =
            root ? page.node(page.roots.at(size_t(route.first) + i))
                 : prior.path.at(prior.rows[source].offset + i);
      path[offset + pu] = od.p;
      path[offset + drop + 1] = od.d;
    }

  public:
    SearchPages() = default;
    SearchPages(SearchPages const &) = delete;
    void begin(u32 depth, u32 active, u32 tasks) {
      std::swap(prior, current);
      current.clear();
      root = depth == 2;
      rows = active;
      remaining = tasks;
      left = 0;
      headers.resize(size_t(rows) * 5);
    }
    // A parent may straddle any number of candidate and time pages.
    // Keep its remaining count and the time dictionary across windows.
    void window(Queue &q, cl_mem records, cl_mem edits, u32 tasks, u64 limit) {
      fetched = 0;
      length = tasks;
      input.resize(size_t(std::min(length, limit)));
      // Wait for the once-per-layer headers and first ID block together.
      if (edits) q.readAsync(edits, headers.data(), headers.size() * sizeof(u32));
      try { refill(q, records); } catch (...) { q.drain(); throw; }
    }

    u32 upload(Queue &q, DeviceTimes const &t, cl_mem records, u32 num, u32 pitch) {
      auto const &page = *t.pages;
      raw.resize(size_t(num) * pitch);
      TimePages::Pending pending{page};
      u32 at = num;
      for (u32 i = 0; i < num; ++i) {
        while (!left) parent(page, pitch);
        auto const r = current.rows.back();
        u32 const req = take(q, records);
        raw[i] = at;
        page.pack(raw.data() + at, r.veh, req, r.count,
                  [&](u32 k) { return current.path[r.offset + k]; });
        at += 1 + 5 * r.count;
        --left;
        --remaining;
      }
      pending.finish();
      raw.resize(at);
      auto &slot = stage[turn++ & 1u];
      slot.wait();
      u32 start;
      auto const format = dict.encode(raw, num, t.count, slot.data, start);
      q.write(t.table, slot.data.data(), slot.data.size() * sizeof(u32),
              size_t(start) * sizeof(u32), &slot.done);
      return format;
    }
  };
}
