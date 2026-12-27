
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include "utils/function.hpp"
#include "utils/hashtab.hpp"
#include "utils/mem.h"
#include "utils/utils.h"
#include "utils/vector.hpp"
#include "engine.hpp"

namespace drt {
  Cluster *Engine::cluster(Request const *reqs, u32 num, f32 radius, u32 *sz)
    noexcept
  {
    if (unlikely(num == 0 || std::signbit(radius)))
      return nullptr;

    struct {
      f32 xmin, xmax;
      f32 ymin, ymax;
      u32 xcells;
      u32 ycells;
    } scene = {
      .xmin = std::numeric_limits<f32>::max(),
      .xmax = std::numeric_limits<f32>::min(),
      .ymin = std::numeric_limits<f32>::max(),
      .ymax = std::numeric_limits<f32>::min(),
    };

    for (u32 i = 0; i < num; ++ i) {
      scene.xmin = utils::min(scene.xmin, reqs[i].pickup.x);
      scene.xmax = utils::max(scene.xmax, reqs[i].pickup.x);
      scene.ymin = utils::min(scene.ymin, reqs[i].pickup.y);
      scene.ymax = utils::max(scene.ymax, reqs[i].pickup.y);
    }

    scene.xmax = (scene.xmax - scene.xmin) / radius;
    if (std::isinf(scene.xmax) || std::isnan(scene.xmax))
      return nullptr;
    scene.xcells = std::ceil(scene.xmax);
    if (unlikely(std::isgreaterequal(scene.xcells, scene.xmax)))
      scene.xcells += 1;
    scene.xmax = scene.xmin + radius * scene.xcells;

    scene.ymax = (scene.ymax - scene.ymin) / radius;
    if (std::isinf(scene.ymax) || std::isnan(scene.ymax))
      return nullptr;
    scene.ycells = std::ceil(scene.ymax);
    if (unlikely(std::isgreaterequal(scene.ycells, scene.ymax)))
      scene.ycells += 1;
    scene.ymax = scene.ymin + radius * scene.ycells;

    auto index_pickup = [radius, &scene](Request const *r) noexcept -> u32 {
      u32 i = (r->pickup.y - scene.ymin) / radius;
      i *= scene.xcells;
      i += (r->pickup.x - scene.xmin) / radius;
      assert(i < scene.xcells * scene.ycells);
      return i;
    };

    auto index_point = [&scene, radius](f32 x, f32 y) noexcept -> u32 {
      if (std::isless(x, scene.xmin) || std::isgreaterequal(x, scene.xmax) ||
          std::isless(y, scene.ymin) || std::isgreaterequal(y, scene.ymax))
        return -1u; /* -1u represents invalid. */
      u32 i = (y - scene.ymin) / radius;
      i *= scene.xcells;
      i += (x - scene.xmin) / radius;
      assert(i < scene.xcells * scene.ycells);
      return i;
    };

    struct __attribute__ ((aligned(4))) { /* scene.xcells * scene.ycells */
      u32 from;
      u32 to;
    } *cells;
    struct __attribute__ ((aligned(4))) { /* dynamic requests */
      Request const *req;
      bool singleton;
      f32 dist;
      utils::vector<u32> clusters;
    } *dyns;
    u32 *dynIds;

    void *head = MALLOC(sizeof(*cells) * scene.xcells * scene.ycells +
                        sizeof(*dyns) * num +
                        sizeof(*dynIds) * num);

    cells = reinterpret_cast<typeof(cells)>(head);
    std::memset(cells, 0xff, sizeof(*cells) * scene.xcells * scene.ycells);

    dyns = reinterpret_cast<typeof(dyns)>(cells + scene.xcells * scene.ycells);
    for (u32 i = 0; i < num; ++ i) {
      dyns[i].req = reqs + i;
      dyns[i].singleton = true;
      dyns[i].dist = 0;
      dyns[i].clusters.init();
    };

    utils::sort(dyns, num, [&index_pickup](typeof(dyns) d1, typeof(dyns) d2) noexcept -> i32 {
        return index_pickup(d1->req) - index_pickup(d2->req);
      });

    dynIds = reinterpret_cast<typeof(dynIds)>(dyns + num);
    for (u32 i = 0; i < num; ++ i) {
      dynIds[i] = i;
      typeof(cells) c = cells + index_pickup(dyns[i].req);
      if (c->from == -1)
        c->from = i;
      c->to = i + 1;
    }

    for (u32 i = 0; i < num; ++ i) {
      u32 nos[9];
      nos[0] = index_point(dyns[i].req->pickup.x - radius, dyns[i].req->pickup.y - radius);
      nos[1] = index_point(dyns[i].req->pickup.x, dyns[i].req->pickup.y - radius);
      nos[2] = index_point(dyns[i].req->pickup.x + radius, dyns[i].req->pickup.y - radius);
      nos[3] = index_point(dyns[i].req->pickup.x - radius, dyns[i].req->pickup.y);
      nos[4] = index_pickup(dyns[i].req);
      nos[5] = index_point(dyns[i].req->pickup.x + radius, dyns[i].req->pickup.y);
      nos[6] = index_point(dyns[i].req->pickup.x - radius, dyns[i].req->pickup.y + radius);
      nos[7] = index_point(dyns[i].req->pickup.x, dyns[i].req->pickup.y + radius);
      nos[8] = index_point(dyns[i].req->pickup.x + radius, dyns[i].req->pickup.y + radius);
      for (u32 j = 0; j < sizeof(nos) / sizeof(nos[0]); ++ j) {
        u32 no = nos[j];
        if (unlikely(no == -1))
          continue;
        for (u32 k = cells[no].from; k < cells[no].to; ++ k) {
          if (unlikely(i == k))
            continue; // exclude itself
          f32 d = std::hypot(std::hypot(dyns[i].req->pickup.x - dyns[k].req->pickup.x,
                                        dyns[i].req->pickup.y - dyns[k].req->pickup.y),
                             std::hypot(dyns[i].req->dropoff.x - dyns[k].req->dropoff.x,
                                        dyns[i].req->dropoff.y - dyns[k].req->dropoff.y));
          if (std::islessequal(d, radius)) {
            dyns[i].singleton = false;
            dyns[i].dist += radius - d;
          }
        }
      }
    }

    utils::sort(dynIds, num, [dyns](typeof(dynIds) i1, typeof(dynIds) i2) noexcept -> i32 {
        if (std::isgreater(dyns[*i1].dist, dyns[*i2].dist))
          return -1;
        if (std::isless(dyns[*i1].dist, dyns[*i2].dist))
          return 1;
        return 0;
      });

    utils::hashtab<Cluster::Map> maps; /* request <-> cluster */
    maps.init(Cluster::Map::compare, Cluster::Map::hash, nullptr, num);

    utils::vector<Cluster> clusters;
    clusters.init();

    for (u32 i = 0; i < num; ++ i) {
      typeof(dyns) dyn = dyns + dynIds[i];
      if (unlikely(dyn->singleton)) {
        Cluster cluster = {
          .ids = reinterpret_cast<u32 *>(MALLOC(sizeof(*cluster.ids))),
          .sz = 1,
          .msz = 1,
        };
        cluster.ids[0] = dyn->req->id;
        clusters.append(&cluster);
        Cluster::Map map = {
          .req = dyn->req->id,
          .cluster = clusters.size() - 1,
        };
        maps.insert(&map);
        u32 j = map.cluster;
        dyn->clusters.append(&j);
        continue;
      }
      u32 nos[9];
      nos[0] = index_point(dyn->req->pickup.x - radius, dyn->req->pickup.y - radius);
      nos[1] = index_point(dyn->req->pickup.x, dyn->req->pickup.y - radius);
      nos[2] = index_point(dyn->req->pickup.x + radius, dyn->req->pickup.y - radius);
      nos[3] = index_point(dyn->req->pickup.x - radius, dyn->req->pickup.y);
      nos[4] = index_pickup(dyn->req);
      nos[5] = index_point(dyn->req->pickup.x + radius, dyn->req->pickup.y);
      nos[6] = index_point(dyn->req->pickup.x - radius, dyn->req->pickup.y + radius);
      nos[7] = index_point(dyn->req->pickup.x, dyn->req->pickup.y + radius);
      nos[8] = index_point(dyn->req->pickup.x + radius, dyn->req->pickup.y + radius);
      for (u32 j = 0; j < sizeof(nos) / sizeof(nos[0]); ++ j) {
        u32 no = nos[j];
        if (unlikely(no == -1))
          continue;
        for (u32 k = utils::max(cells[no].from, dynIds[i] + 1); k < cells[no].to; ++ k) {
          assert(dyn != dyns + k);
          f32 d = std::hypot(std::hypot(dyn->req->pickup.x - dyns[k].req->pickup.x,
                                        dyn->req->pickup.y - dyns[k].req->pickup.y),
                             std::hypot(dyn->req->dropoff.x - dyns[k].req->dropoff.x,
                                        dyn->req->dropoff.y - dyns[k].req->dropoff.y));
          if (std::isgreater(d, radius))
            continue;
          bool include = false;
          for (u32 l = 0; l < dyn->clusters.size(); ++ l) {
            Cluster::Map map = {
              .req = dyns[k].req->id,
              .cluster = *dyn->clusters.at(l),
            };
            if (maps.find(&map) != nullptr)
              continue;
            Cluster *cluster = clusters.at(*dyn->clusters.at(l));
            if (cluster->sz == cluster->msz) {
              u32 sz = ::leastsize(utils::max(cluster->sz << 1, 8u));
              cluster->ids = reinterpret_cast<u32 *>(REALLOC(cluster->ids, sz * sizeof(*cluster->ids)));
              cluster->msz = sz;
            }
            cluster->ids[cluster->sz++] = dyns[k].req->id;
            maps.insert(&map);
            dyns[k].clusters.append(dyn->clusters.at(l));
            include = true;
          }
          if (!include) {
            Cluster cluster = {
              .ids = reinterpret_cast<u32 *>(MALLOC(8 * sizeof(*cluster.ids))),
              .sz = 2,
              .msz = 8,
            };
            cluster.ids[0] = dyn->req->id;
            cluster.ids[1] = dyns[k].req->id;
            clusters.append(&cluster);
            Cluster::Map map = {
              .req = dyn->req->id,
              .cluster = clusters.size() - 1,
            };
            maps.insert(&map);
            map.req = dyns[k].req->id;
            maps.insert(&map);
            u32 l = map.cluster;
            dyn->clusters.append(&l);
            dyns[k].clusters.append(&l);
          }
        }
      }
    }

    for (u32 i = 0; i < num; ++ i)
      dyns[i].clusters.free();
    FREE(head);
    maps.free();

    *sz = clusters.size();
    return clusters.at(0);
  }

  void Engine::free(Cluster *clusters, u32 sz) noexcept {
    for (u32 i = 0; i < sz; ++ i)
      FREE(clusters[i].ids);
    FREE(clusters);
  }
}
