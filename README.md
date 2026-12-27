<!-- 工程接口、构建方式、调度流程和源码索引。 -->
# DRT OpenCL

DRT OpenCL 根据订单和车辆状态生成候选路线。CPU 负责订单聚类和行驶时间查询，GPU 并行构建订单与订单、车辆与订单之间的可行关系，搜索每辆车的候选路线。当前实现覆盖算法 4～11。跨聚类的最终派单由上层系统处理。

**仓库可以独立构建。** 引擎接口、聚类、基础容器、主机调度及 OpenCL 源码均在仓库内，无需相邻的 `src`、`src 2` 或 `src 3` 目录。业务应用负责提供订单、车辆和路网行驶时间回调。

[工程目录](#工程目录) · [构建与接入](#构建与接入) · [调度流程](#一次调度如何执行) · [文件索引](#文件索引)

## 工程目录

根目录保留两个入口。C++ 应用包含 [`drt.hpp`](drt.hpp)，OpenCL 运行环境从 [`program.cl`](program.cl) 加载设备代码。构建、文档和 Git 配置也放在根目录。

| 目录 | 职责 |
| --- | --- |
| [`core/`](core/) | 引擎接口、原始订单与车辆、聚类及逐行 RR 实现。 |
| [`gpu/`](gpu/) | 供设备使用的紧凑数据结构。 |
| [`host/`](host/) | 在 CPU 上转换订单与车辆，准备行驶时间，分批提交 Kernel 并回读结果。 |
| [`kernels/`](kernels/) | 并行 RR、插入检查、Fast、Full、RR-V、Search 及其共享头文件。 |
| [`utils/`](utils/) | 基础类型、容器和通用工具。 |

**同名文件如何区分**　[`core/vehicle.h`](core/vehicle.h) 定义业务车辆，车辆记录后紧接已有的上下车事件。[`gpu/vehicle.h`](gpu/vehicle.h) 定义紧凑车辆，通过下标和长度引用事件数组。两者由 [`host/convert.hpp`](host/convert.hpp) 转换。业务代码通常只需包含 `drt.hpp`。

```text
DRT-GPU/
├── core/
│   ├── cluster.cpp
│   ├── engine.hpp
│   ├── event.h
│   ├── network.h
│   ├── point.h
│   ├── request.h
│   ├── rr.cl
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
│   ├── src3_run.hpp
│   ├── time_pages.hpp
│   ├── travel_times.hpp
│   └── types.hpp
├── kernels/
│   ├── bitmap.clh
│   ├── fast.cl
│   ├── full.cl
│   ├── full.clh
│   ├── full.h
│   ├── graph_ops.clh
│   ├── insertion.clh
│   ├── insertion.h
│   ├── rr_parallel.cl
│   ├── rrv.cl
│   ├── rrv.clh
│   ├── rrv.h
│   ├── search.cl
│   ├── search.clh
│   ├── search.h
│   ├── search_order.clh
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

## 构建与接入

需要 Make、支持 GNU C11 和 GNU C++17 的编译器以及归档工具 `ar`。运行调度还需要 OpenCL 1.2 GPU、驱动、开发头文件和库。Linux 链接 `libOpenCL`，macOS 使用系统 OpenCL 框架。

在仓库根目录执行 `make`，生成 `build/libdrt-cluster.a`。静态库包含聚类和哈希表实现。调度接口通过 [drt.hpp](drt.hpp) 引入，设备程序从 [program.cl](program.cl) 加载，由 OpenCL 驱动在运行时编译。部署时需保留 `program.cl`、`kernels/` 和 `gpu/` 的相对位置。自定义设备程序入口使用相对于仓库根目录的路径，例如 `kernels/rrv.cl`。

### 调用约定

1. 应用先包含 `drt.hpp`，创建 `drt_example::Runtime`。第一个参数是包含 `program.cl` 的目录，第二个参数可用设备名片段（如 `P5000`）指定 GPU。
2. 为 [drt::Engine](core/engine.hpp) 绑定行驶时间回调。节点对有方向，返回值以秒为单位。一次调度内保持路网和计时基准一致。
3. 用 [VehicleView、Round 和 Bindings](host/types.hpp) 描述车辆序列、调度时刻、搜索宽度和业务字段映射。
4. 调用 [runClustered](host/cluster_run.hpp) 处理整轮订单。如果调用方已有聚类，使用 [runSrc3](host/src3_run.hpp) 直接处理单个聚类。

以下函数由业务应用调用。运行环境可在多轮调度间复用。

```cpp
#include "drt.hpp"

drt_example::RoundResult schedule(
    drt_example::Runtime &runtime, drt::Engine &engine,
    Request const *orders, u32 count,
    std::vector<drt::src3::VehicleView> const &fleet,
    drt::src3::Round const &round, drt::src3::Bindings const &bindings,
    f32 radius)
{
    return drt_example::runClustered(runtime.get(), engine, orders, count,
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

## 一次调度如何执行

| 阶段 | 主机端负责什么 | GPU 做什么 |
| --- | --- | --- |
| 聚类与转换 | `forEachCluster` 调用 `Engine::cluster`，把业务 ID 映射到本轮订单池，展开车辆已有的事件序列。 | 该阶段在 CPU 完成。 |
| RR Build | `RRStream::build` 控制源订单行数与目标区间，调用路径服务，分批上传时间。 | `buildRRWindow` 并行判断有向订单对，把结果写入 RR 位图。 |
| Fast | `runRRV` 准备车辆、订单和方向标记，提交筛选和打包任务。 | `screenRRV` 生成候选位图，经前缀和与 `packRRV` 整理出待验证任务。 |
| Full 与 RR-V | 主机按任务数和内存预算提交完整插入及建图操作。 | `buildFullGroup` 检查可行性与代价，`buildRRV` 和 `indexRRV` 形成车单关系及首层节点。 |
| Search | `runBeamSearch` 逐层提交候选批次，控制时间页和工作区复用，回读候选路线。 | 复用两张位图扩展候选，再调用 Full。按已服务订单集合去重，每辆车最多保留 B 个节点进入下一层。 |

**RR 和 RV 位图**　RR 的第 i 行、第 j 列表示以订单 i 为起点时，算法 4 能否接受订单 j。RR-V 中的 RV 位图用车辆作行、订单作列。两者共用当前聚类的订单列顺序。主流程用实际行驶时间构建 RR，搜索直接复用设备上的结果。

**订单数据布局**　`core/request.h` 中的 `Request` 是 src3 的 72 字节原始订单。`gpu/request.h` 中的 `drt_gpu::Request` 是 28 字节的紧凑订单。主机在 `host/convert.hpp` 中逐字段转换，额外状态单独存放。返回结果中 `ids` 把聚类列号映射回订单 ID，`fleetRows` 把车辆行号映射回输入车队，`Stop.req` 则是原始订单池下标。

**行驶时间复用**　`core/rr.cl` 为每对订单读取七项时间。流式实现将两单各自的直达时间按订单保存，两个不同订单之间另填五项时间。CPU 通过 `Engine` 回调查询路网，GPU 读取结果。时间表放不下时按需分页。

**任务分批与批内并行**　以 RR 为例，主机端用 `no`、`rows`、`base` 和 `sz` 选定这次处理的源订单行与目标订单区间。Kernel 内的工作项再分担这一批的订单对。这样可以限制一次上传的数据量，同时保留批内并行。

## 文件索引

主流程使用 `kernels/rr_parallel.cl` 构建 RR。`core/rr.cl` 保留了逐行分段的实现。

### 引擎接口与业务数据结构 `core/`

| 文件 | 用途 |
| --- | --- |
| [`core/cluster.cpp`](core/cluster.cpp) | 实现 `Engine::cluster` 和 `Engine::free`，按上车点坐标与半径生成聚类，管理聚类占用的内存。 |
| [`core/engine.hpp`](core/engine.hpp) | 声明 `Cluster`、`Engine` 和行驶时间回调。`timeS` 查一对节点，`timeM` 查同一起点到多个终点，`timeP` 按指定的节点对批量查询。 |
| [`core/event.h`](core/event.h) | 定义上下车事件 `Event`，保存位置、人数、规划时域，以及上车等待和下车延误等约束。 |
| [`core/network.h`](core/network.h) | 定义路网节点 `Node` 和有向路段 `Link`，记录起终点与路段代价。 |
| [`core/point.h`](core/point.h) | 定义原始二维坐标 `Point`，两个分量均为单精度浮点数。 |
| [`core/request.h`](core/request.h) | 定义原始订单 `Request`，把订单 ID 和一对上下车事件放在一起。 |
| [`core/vehicle.h`](core/vehicle.h) | 定义原始车辆 `Vehicle`。车头记录位置、容量和载客量，后面紧接已有的事件序列 `seq`。 |
| [`core/rr.cl`](core/rr.cl) | 算法 4 的逐行实现。`buildRR` 通过 `no`、`base`、`sz` 选择源订单和目标区间，依据每对订单的七项行驶时间判断可行性。 |

### 公共工具库 `utils/`

| 文件 | 用途 |
| --- | --- |
| [`utils/function.hpp`](utils/function.hpp) | 提供排序、取最大值和最小值等通用函数，聚类使用其中的排序与数值运算。 |
| [`utils/hashtab.c`](utils/hashtab.c) | 实现哈希计算、槽位查找、插入及容量调整，供 CPU 端建立索引。 |
| [`utils/hashtab.h`](utils/hashtab.h) | 声明 C 哈希表的结构、回调和各项操作。 |
| [`utils/hashtab.hpp`](utils/hashtab.hpp) | 把 C 哈希表封装为带元素类型的 C++ 容器，连接元素的比较与哈希函数。 |
| [`utils/iterate.hpp`](utils/iterate.hpp) | 把 C 容器的遍历回调接到 C++ 成员函数或可调用对象。 |
| [`utils/mem.h`](utils/mem.h) | 提供内存分配、清零分配、扩容和释放用的宏。 |
| [`utils/opencl.c`](utils/opencl.c) | 实现 OpenCL 平台和设备探测，读取硬件能力与资源限制。 |
| [`utils/opencl.h`](utils/opencl.h) | 声明 OpenCL 硬件信息结构及上下文、程序回调。 |
| [`utils/pair.hpp`](utils/pair.hpp) | 定义存放两个值的通用 C++ 类型 `pair`。 |
| [`utils/string.hpp`](utils/string.hpp) | 定义字符串类型，封装字符数据及其操作。 |
| [`utils/swap.hpp`](utils/swap.hpp) | 提供交换两个对象内容的模板函数。 |
| [`utils/trait.hpp`](utils/trait.hpp) | 提供移除 `const`、引用等限定的编译期类型工具。 |
| [`utils/tree.c`](utils/tree.c) | 实现红黑树的查找、插入、旋转和平衡维护。 |
| [`utils/tree.h`](utils/tree.h) | 声明 C 树结构、比较回调以及查找、插入和释放接口。 |
| [`utils/tree.hpp`](utils/tree.hpp) | 把 C 树接口封装成带元素类型的 C++ 有序容器。 |
| [`utils/types.h`](utils/types.h) | 定义 `u32`、`i64`、`f32` 等统一宽度的整数与浮点类型。 |
| [`utils/utils.h`](utils/utils.h) | 提供分支提示、内存交换、容量取整及平台相关宏。 |
| [`utils/vector.hpp`](utils/vector.hpp) | 定义可扩容的连续数组，供聚类等代码保存变长数据。 |

### 调度入口与 GPU 算法 `kernels/`

| 文件 | 用途 |
| --- | --- |
| [`drt.hpp`](drt.hpp) | 对外提供整轮和单聚类调度接口，先引入 src3 原始类型，再加载 GPU 适配与运行环境。 |
| [`program.cl`](program.cl) | 汇集 RR、RR-V 和 Search 的 OpenCL 源码。RR-V 还会引入 Fast 与 Full。 |
| [`kernels/rr_parallel.cl`](kernels/rr_parallel.cl) | 算法 4。`buildRRWindow` 并行构建有向 RR 位图并复用行驶时间，`buildRRParallel` 支持已备好时间的整行批次。 |
| [`kernels/travel.h`](kernels/travel.h) | 定义插入所需的订单字段、RR 行记录和时间表布局，统一各阶段查找有向行驶时间的下标。 |
| [`kernels/insertion.h`](kernels/insertion.h) | 定义插入位置、间隙缓存和插入结果，供 Fast、Full 和 Search 共用。 |
| [`kernels/insertion.clh`](kernels/insertion.clh) | 算法 5～7。初始化插入位置、检查路线约束，并判断上下车位置的先后关系是否合法。 |
| [`kernels/fast.cl`](kernels/fast.cl) | 算法 8。按方向、时间与路线约束快速筛选车辆和订单，生成候选位图，供 RR-V 使用。 |
| [`kernels/full.h`](kernels/full.h) | 定义一次完整插入的输入 `FullTask`、工作组分工和局部缓存大小。 |
| [`kernels/full.clh`](kernels/full.clh) | 算法 9、10 的辅助函数。计算绕行代价和可行插入位置，提供比较候选与串行核对的逻辑。 |
| [`kernels/full.cl`](kernels/full.cl) | 算法 9、10 的并行入口 `buildFullGroup`。一个工作组分成多个小组，分别评估插入任务，供 RR-V 和 Search 调用。 |
| [`kernels/rrv.h`](kernels/rrv.h) | 定义 RR-V 与 Search 共用的配置、任务、节点、车辆区间、状态位及位图访问方法。 |
| [`kernels/rrv.clh`](kernels/rrv.clh) | 将车单组合转换为插入任务，处理插入状态，并把可行结果转换为搜索节点。 |
| [`kernels/rrv.cl`](kernels/rrv.cl) | 从 Fast 位图提取候选，汇总 Full 的可行结果，生成车辆到订单的边和算法 11 的第一层节点。 |
| [`kernels/search.h`](kernels/search.h) | 定义算法 11 的候选扩展条件、已服务订单集合比较和节点优先级规则。 |
| [`kernels/search.clh`](kernels/search.clh) | 汇集算法 11 的节点操作与并行排序函数，定义无效候选的标记。 |
| [`kernels/search.cl`](kernels/search.cl) | 算法 11 的并行入口。扩展候选、生成子节点、去重并为每辆车保留 Top-B，收集下一层与候选路线。 |
| [`kernels/search_order.clh`](kernels/search_order.clh) | 实现 GPU 分桶、同集合节点择优、分块排序和归并，用于跨批去重与 Top-B 排名。 |
| [`kernels/bitmap.clh`](kernels/bitmap.clh) | 把工作项的判断结果合成 32 位位图，计算某个有效位在当前字中的顺序。 |
| [`kernels/graph_ops.clh`](kernels/graph_ops.clh) | 提供 RR-V 与 Search 共用的并行前缀和与节点分组操作，把候选计数转换成连续存储位置。 |

### GPU 数据结构 `gpu/`

| 文件 | 用途 |
| --- | --- |
| [`gpu/types.h`](gpu/types.h) | 为 OpenCL C 与主机 C++ 提供位宽一致的基础类型，供紧凑结构共享。 |
| [`gpu/event.h`](gpu/event.h) | 仅保留插入判断需要的上车点、下车点、人数、请求时间、等待和延误限制。 |
| [`gpu/point.h`](gpu/point.h) | 定义双精度坐标，用于主机侧计算聚类中心、车辆距离和方向。 |
| [`gpu/request.h`](gpu/request.h) | 定义 28 字节的紧凑订单，包含订单 ID 和精简的上下车字段，动态状态另存。 |
| [`gpu/vehicle.h`](gpu/vehicle.h) | 定义紧凑车辆、订单状态、停靠事件与路线。路线用起始下标和长度引用连续的事件数组。 |

### 主机端的输入与聚类 `host/`

| 文件 | 用途 |
| --- | --- |
| [`host/types.hpp`](host/types.hpp) | 定义车辆数据视图、订单约束、业务回调、调度参数和单个聚类转换后的输入。 |
| [`host/convert.hpp`](host/convert.hpp) | 校验原始订单与车辆事件，把业务 ID 映射为数组下标，展开已有路线并为每个聚类准备 GPU 输入。 |
| [`host/candidate.hpp`](host/candidate.hpp) | 按聚类中心、搜索半径和车辆朝向挑选候选车辆，保留车辆行号与方向筛选结果。 |
| [`host/prepare.hpp`](host/prepare.hpp) | 定义一批车单数据及 RR 输入，组装车辆、订单、时间表和方向标记，支持预先计算完整的行驶时间表。 |
| [`host/cluster_platform.h`](host/cluster_platform.h) | 在 ARM64 上编译聚类模块与哈希表时，处理工具头文件中的 x86 平台限定。 |
| [`host/cluster_compat.hpp`](host/cluster_compat.hpp) | 为聚类模块提供兼容的排序与哈希表访问，处理比较回调和未对齐的哈希槽位。 |
| [`host/cluster.hpp`](host/cluster.hpp) | 从订单池筛出待调度订单，调用 `Engine::cluster`，检查订单覆盖范围并逐个处理聚类。 |
| [`host/cluster_run.hpp`](host/cluster_run.hpp) | 整轮入口 `runClustered`，串联聚类、RR、Fast、Full、RR-V 与 Search，汇总每个聚类的路线和统计。 |
| [`host/src3_run.hpp`](host/src3_run.hpp) | 单聚类入口 `runSrc3`，支持直接传入原始数据或已经备好行驶时间的输入。 |

### 主机端的行驶时间与 RR 批次 `host/`

| 文件 | 用途 |
| --- | --- |
| [`host/routing.hpp`](host/routing.hpp) | 适配 `Engine` 的三种行驶时间回调，预取直达和跨订单路段，并检查返回数量及缺失值。 |
| [`host/route_window.hpp`](host/route_window.hpp) | 在有限缓存中合并重复的有向节点对查询，批量调用 CPU 路径服务并把结果写到对应位置。 |
| [`host/travel_times.hpp`](host/travel_times.hpp) | 按聚类列号组织订单，合并重复起终点，规划或填充车辆、已有停靠点及订单之间的共享时间表。 |
| [`host/rr_windows.hpp`](host/rr_windows.hpp) | 按源订单和目标区间划分 RR 任务，在内存预算内合并多行或切分单行，准备本批所需的时间。 |
| [`host/rr_stream.hpp`](host/rr_stream.hpp) | 主流程的 RR 调度。分批查询和上传行驶时间，提交 `buildRRWindow`，把设备位图和可复用时间交给后续阶段。 |
| [`host/rr_build.hpp`](host/rr_build.hpp) | 若已有全部行驶时间，按整行分批，提交 `buildRRParallel` 完成 RR 构建。 |
| [`host/time_pages.hpp`](host/time_pages.hpp) | 当共享时间表超过容量时，按插入任务收集需要的有向路段，构建可复用的时间页。 |

### 主机端的设备与搜索调度 `host/`

| 文件 | 用途 |
| --- | --- |
| [`host/runtime.hpp`](host/runtime.hpp) | 选择 OpenCL GPU，创建上下文和命令队列，展开源码引用并编译程序。 |
| [`host/opencl_queue.hpp`](host/opencl_queue.hpp) | 管理设备缓冲区、Kernel 参数、提交与同步，并统计启动次数和数据传输量。 |
| [`host/size.hpp`](host/size.hpp) | 在把长度或偏移缩小为 32 位设备下标前检查是否越界。 |
| [`host/rrv_run.hpp`](host/rrv_run.hpp) | 调度 Fast、前缀和、任务打包、首层 Full 和 RR-V 建图，将设备上的图和首层节点传给 Search。 |
| [`host/search_run.hpp`](host/search_run.hpp) | 逐层调度候选扩展、Full、去重和 Top-B 合并，回读每辆车的候选路线与统计。 |
| [`host/search_window.hpp`](host/search_window.hpp) | 按内存预算划分候选批次，为父子层、路线、排名和跨批保留结果分配可复用缓冲区。 |
| [`host/search_pages.hpp`](host/search_pages.hpp) | 在时间表放不下时整理父路线和所需路段，用时间值字典与下标减少重复上传。 |

### 构建与仓库配置

| 文件 | 用途 |
| --- | --- |
| [`Makefile`](Makefile) | 编译聚类和哈希表，生成静态库并跟踪头文件依赖。 |
| [`README.md`](README.md) | 说明接口、构建方式、调度流程与逐文件用途。 |
| [`.gitignore`](.gitignore) | 排除本地开发文件、编译产物和日志。 |
| [`.gitattributes`](.gitattributes) | 约定换行和空白检查方式，保留上游文件的原始格式。 |
