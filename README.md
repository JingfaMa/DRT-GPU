# DRT OpenCL

DRT OpenCL 根据订单和车辆状态生成候选路线。CPU 负责订单聚类和行驶时间查询，GPU 并行构建订单之间、车辆与订单之间的可行关系，并搜索每辆车的候选路线。跨聚类的最终派单由上层系统处理。

[工程目录](#工程目录) · [算法与代码对应](#算法与代码对应) · [构建与接入](#构建与接入)

## 工程目录

工程可独立构建。C++ 应用包含 [`drt.hpp`](drt.hpp)，OpenCL 从 [`program.cl`](program.cl) 加载设备代码。

```text
DRT-GPU/
├── core/
│   ├── cluster.cpp             # 算法 2、3 · 计算 OD 距离并对订单聚类
│   ├── engine.hpp
│   ├── event.h
│   ├── network.h
│   ├── point.h
│   ├── request.h
│   ├── rr.cl                   # 算法 4 · 逐行、分段构建 RR 位图
│   └── vehicle.h
├── gpu/
│   ├── event.h
│   ├── point.h
│   ├── request.h
│   ├── types.h
│   └── vehicle.h
├── host/
│   ├── candidate.hpp
│   ├── cluster.hpp
│   ├── cluster_compat.hpp
│   ├── cluster_platform.h
│   ├── cluster_run.hpp
│   ├── convert.hpp
│   ├── opencl_queue.hpp
│   ├── prepare.hpp
│   ├── route_window.hpp
│   ├── routing.hpp
│   ├── rr_build.hpp
│   ├── rr_stream.hpp
│   ├── rr_windows.hpp
│   ├── rrv_run.hpp
│   ├── runtime.hpp
│   ├── search_pages.hpp
│   ├── search_run.hpp
│   ├── search_window.hpp
│   ├── size.hpp
│   ├── time_pages.hpp
│   ├── travel_times.hpp
│   └── types.hpp
├── kernels/
│   ├── bitmap.clh              # 合成 32 位位图，计算每个有效位的次序
│   ├── fast.cl                 # 算法 8 · 快速筛选候选车单组合
│   ├── full.cl                 # 算法 9、10 · 并行评估插入位置和绕行代价
│   ├── full.h
│   ├── graph_ops.clh           # 并行计算前缀和，按车辆对可行节点分组
│   ├── insertion.clh           # 算法 5～7 · 初始化插入位置、检查路线约束和上下车顺序
│   ├── insertion.h
│   ├── rr_parallel.cl          # 算法 4 · 分批并行构建 RR 位图，主流程使用
│   ├── rrv.cl                  # 公式（20）、算法 11 第 2～8 行 · 构建 RR-V 和首层搜索节点
│   ├── rrv.clh                 # 算法 11 · 根据插入结果生成搜索节点，更新已服务订单集合
│   ├── rrv.h
│   ├── search.cl               # 算法 11 第 9～26 行 · 扩展候选、去重、跨批归并与 Top-B 排名
│   ├── search.h                # 算法 11 · 判断候选能否扩展、比较订单集合和节点优先级
│   └── travel.h
├── utils/
│   ├── function.hpp
│   ├── hashtab.c
│   ├── hashtab.h
│   ├── hashtab.hpp
│   ├── iterate.hpp
│   ├── mem.h
│   ├── opencl.c
│   ├── opencl.h
│   ├── pair.hpp
│   ├── string.hpp
│   ├── swap.hpp
│   ├── trait.hpp
│   ├── tree.c
│   ├── tree.h
│   ├── tree.hpp
│   ├── types.h
│   ├── utils.h
│   └── vector.hpp
├── .gitattributes
├── .gitignore
├── Makefile
├── README.md
├── drt.hpp
└── program.cl
```

## 算法与代码对应

编号依据 *A Graph-Based Algorithm for Large-Scale Online Demand-Responsive Transport Scheduling* 第 3～6 页。

| 算法 | 计算内容 | 主要代码 |
| --- | --- | --- |
| 2 | OD 距离，合并两单上车点之间和下车点之间的距离 | [core/cluster.cpp](core/cluster.cpp) 中的嵌套 `std::hypot` |
| 3 | 按 OD 邻域组织允许重叠的订单聚类 | [Engine::cluster](core/cluster.cpp) 与 [host/cluster.hpp](host/cluster.hpp) |
| 4 | 对有向订单对检查三种服务顺序，构建 RR 位图 | [逐行版本](core/rr.cl) 与 [并行版本](kernels/rr_parallel.cl)。按需查询时间时用 `buildRRWindow`，已有完整时间表时用 `buildRRParallel` |
| 5 | 初始化上车与下车的插入位置 | [initPosition](kernels/insertion.clh) |
| 6 | 检查插入后的时间、载客量等约束 | [check、checkInsertion](kernels/insertion.clh) |
| 7 | 检查上下车位置及先后关系 | [compatible](kernels/insertion.clh) |
| 8 | Fast 快速筛选车单组合 | [kernels/fast.cl](kernels/fast.cl)，批量筛选入口为 [screenRRV](kernels/rrv.cl) |
| 9 | 计算插入一个事件增加的绕行代价 | [detour](kernels/full.cl) |
| 10 | Full 评估可行位置，生成插入后的路线 | [fullCheck、buildFullGroup](kernels/full.cl) |
| 11 第 2～8 行 | 结合 Fast 与 Full 构建 RR-V，按公式（20）确定车单边并生成首层节点 | [kernels/rrv.cl](kernels/rrv.cl)、[searchMakeNode](kernels/rrv.clh) 与 [host/rrv_run.hpp](host/rrv_run.hpp) |
| 11 第 9～26 行 | 扩展候选、复用 Full、去重、保留 Top-B 并选出每辆车的候选路线 | [kernels/search.cl](kernels/search.cl)、[扩展与比较规则](kernels/search.h) 与 [host/search_run.hpp](host/search_run.hpp) |

**公共计算逻辑**　Fast 和 Full 通过 [insertion.clh](kernels/insertion.clh) 共用插入检查。Fast 和 RR-V 通过 [bitmap.clh](kernels/bitmap.clh) 合成位图。RR-V 和 Search 共用 [rrv.clh](kernels/rrv.clh) 的节点生成函数、[graph_ops.clh](kernels/graph_ops.clh) 的并行前缀和，以及 [full.cl](kernels/full.cl) 的 `buildFullGroup`。

**聚类排序的差异**　论文算法 3 第 4～5 行按邻居距离之和升序排列。当前 `Engine::cluster` 对半径内的每个邻居累加 `radius - d`，按累计值降序排列。当邻居数量不同时，两种规则可能给出不同的处理顺序。

**RR 和 RV 位图**　RR 的第 i 行、第 j 列表示以订单 i 为起点时，算法 4 能否接受订单 j。RR-V 中的 RV 位图用车辆作行、订单作列。两者共用当前聚类的订单列顺序。主流程用实际行驶时间构建 RR，搜索直接复用设备上的结果。

**行驶时间复用**　`core/rr.cl` 为每对订单读取七项时间。流式实现将两单各自的直达时间按订单保存，每个有向订单对再填五项时间。CPU 通过 `Engine` 回调查询路网，GPU 读取结果。时间表放不下时按需分页。

**任务分批与批内并行**　以 RR 为例，主机端用 `no`、`rows`、`base` 和 `sz` 选定这次处理的源订单行与目标订单区间。Kernel 内的工作项再分担这一批的订单对。这样可以限制一次上传的数据量，同时保留批内并行。

## 构建与接入

需要 Make、支持 GNU C11 和 GNU C++17 的编译器以及归档工具 `ar`。运行调度还需要 OpenCL 1.2 GPU、驱动、开发头文件和库。Linux 链接 `libOpenCL`，macOS 使用系统 OpenCL 框架。

在仓库根目录执行 `make`，生成 `build/libdrt-cluster.a`。静态库包含聚类和哈希表实现。调度接口通过 [drt.hpp](drt.hpp) 引入，设备程序从 [program.cl](program.cl) 加载，由 OpenCL 驱动在运行时编译。部署时需保留 `program.cl`、`kernels/` 和 `gpu/` 的相对位置。自定义设备程序入口使用相对于仓库根目录的路径，例如 `kernels/rrv.cl`。

### 调用约定

1. 应用先包含 `drt.hpp`，创建 `drt::Runtime`。第一个参数是包含 `program.cl` 的目录，第二个参数可用设备名片段（如 `P5000`）指定 GPU。
2. 为 [drt::Engine](core/engine.hpp) 绑定行驶时间回调。节点对有方向，返回值以秒为单位。一次调度内保持路网和计时基准一致。
3. 提供车辆序列、调度时刻、搜索宽度和业务字段映射。同一批订单的有效 `T_max` 和 `varphi_max` 需一致，否则主机会在上传前报错。
4. 根据输入选择 [host/cluster_run.hpp](host/cluster_run.hpp) 中的入口。两种入口都在设备上构建 RR 位图，供 RR-V 和 Search 复用。

| 手头的输入 | 调用方式 | 返回值 |
| --- | --- | --- |
| 原始订单池和车辆 | `drt::runClustered(q, engine, orders, count, fleet, round, bindings, radius)` | `RoundResult`，含各聚类的订单 ID、车辆行号、候选路线和统计 |
| 已知聚类的订单 ID | `drt::runCluster(q, engine, orders, count, cluster, fleet, round, bindings)` | `Output`，含该聚类的候选路线和统计 |
| 已由 `drt::prepare` 备好完整行驶时间的输入 | `drt::runCluster(q, prepared)` | `Output`，复用已准备的行驶时间 |

`q` 由 `runtime.get()` 提供。前两种调用按内存预算分批查询行驶时间，整轮内各聚类共用同一个缓存。单聚类的 `Output.launches` 统计所有阶段的 Kernel 启动次数。整轮中每个聚类的总次数为 `rrCalls + rvCalls + proposals.launches`，分别对应 RR 构建、含 Fast 和首层 Full 的 RR-V 构建、后续搜索。

整轮结果通过 `ids` 和 `fleetRows` 分别映射回订单 ID 与输入车队行号。`Stop.req` 是原始订单池下标。

以下函数由业务应用调用。运行环境可在多轮调度间复用。

```cpp
#include "drt.hpp"

drt::RoundResult schedule(
    drt::Runtime &runtime, drt::Engine &engine,
    Request const *orders, u32 count,
    std::vector<drt::VehicleView> const &fleet,
    drt::Round const &round, drt::Bindings const &bindings,
    f32 radius)
{
    return drt::runClustered(runtime.get(), engine, orders, count,
                             fleet, round, bindings, radius);
}
```

在仓库根目录链接应用。下方的 `app.cpp` 代表调用方提供的应用入口。

```sh
# Linux
c++ -std=c++17 -O2 -I. app.cpp build/libdrt-cluster.a -lOpenCL -o app

# macOS
c++ -std=c++17 -O2 -I. app.cpp build/libdrt-cluster.a -framework OpenCL -o app
```
