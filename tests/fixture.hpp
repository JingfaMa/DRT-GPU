/* 用测试路段时间构造紧凑的插入输入，为正常路线与异常路线提供测试数据。 */
// Build real packed buffers from the independent road-time oracle in each
// test. Malformed routes in negative tests are passed directly to kernels
// with an empty root snapshot so their own input guards are exercised.
#pragma once
#include "host/travel_times.hpp"
struct Fixture {
  drt::PackedTimes input;
  template<size_t N, size_t M, typename RouteTime>
  InsertionData pack(Request const (&r)[N], RequestState const (&s)[N],
                     Stop const (&old)[M], Vehicle car, RouteTime road) {
    drt::TimeCache cache(road);
    bool malformed = u64(car.route.first)+car.route.sz>M;
    bool seen[N][2]={};
    for(u32 j=0; !malformed && j<car.route.sz; ++j) {
      auto e=old[car.route.first+j];
      malformed=!e.req || e.req>=N || e.kind>1 || seen[e.req][e.kind];
      if(!malformed) seen[e.req][e.kind]=true;
    }
    if(malformed) car.route={0,0};
    input=drt::prepareTimes(cache,{car},{r,r+N},{old,old+M},{0},false);
    return {input.requests.data(),s,old,input.times.data(),N,M,0,input.times.size(),input.layout()};
  }
};
