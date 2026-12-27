/* 对外提供整轮和单聚类调度接口，先引入 src3 原始类型，再加载 GPU 适配与运行环境。 */
#pragma once
// Import src3 types before their compact device representations.
#include "host/cluster_run.hpp"
#include "host/runtime.hpp"
