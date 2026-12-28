<!-- 工程接口、构建方式、调度流程和源码索引。 -->
# DRT OpenCL

DRT OpenCL 根据订单和车辆状态生成候选路线。CPU 负责订单聚类和行驶时间查询，GPU 并行构建订单与订单、车辆与订单之间的可行关系，搜索每辆车的候选路线。代码对应论文算法 2～11。跨聚类的最终派单由上层系统处理。

**仓库可以独立构建。** 引擎接口、聚类、基础容器、主机调度及 OpenCL 源码均在仓库内，构建和运行均无需额外的源码目录。业务应用负责提供订单、车辆和路网行驶时间回调。

[工程目录](#工程目录) · [构建与接入](#构建与接入) · [同名头文件与数据复用](#同名头文件与数据复用) · [算法与代码对应](#算法与代码对应) · [文件索引](#文件索引)

## 工程目录

根目录保留两个入口。C++ 应用包含 [`drt.hpp`](drt.hpp)，OpenCL 运行环境从 [`program.cl`](program.cl) 加载设备代码。构建、文档和 Git 配置也放在根目录。

| 目录 | 职责 |
| --- | --- |
| [`core/`](core/) | 引擎接口、原始订单与车辆、聚类及逐行 RR 实现。 |
| [`gpu/`](gpu/) | 车辆、订单等紧凑结构及主机筛选使用的坐标类型。 |
| [`host/`](host/) | 在 CPU 上转换订单与车辆，准备行驶时间，分批提交 Kernel 并回读结果。 |
| [`kernels/`](kernels/) | 并行 RR、插入检查、Fast、Full、RR-V、Search 及其共享头文件。 |
| [`utils/`](utils/) | 基础类型、容器和通用工具。 |

文件名右侧标明职责和对应的论文算法。共用的数据结构、工具和编译配置只标用途。

```text
DRT-GPU/
├── core/                         # 引擎接口、业务数据和聚类
│   ├── cluster.cpp               # 算法 2、3 · OD 距离与订单聚类
│   ├── engine.hpp                # 聚类接口与 CPU 行驶时间回调
│   ├── event.h                   # 上下车事件与服务约束
│   ├── network.h                 # 路网节点和有向路段
│   ├── point.h                   # 业务坐标，单精度
│   ├── request.h                 # 原始订单，含一对上下车事件
│   ├── rr.cl                     # 算法 4 · 逐行分段构建 RR
│   └── vehicle.h                 # 原始车辆和尾随事件序列
├── gpu/                          # 紧凑数据结构与坐标计算类型
│   ├── event.h                   # 精简的上车和下车字段
│   ├── point.h                   # 主机筛选用的双精度坐标
│   ├── request.h                 # 紧凑订单，供主机转换和整行 RR 使用
│   ├── types.h                   # C++ 与 OpenCL C 基础类型适配
│   └── vehicle.h                 # 车辆、路线区间、停靠点与订单状态
├── host/                         # CPU 数据转换、分批和 Kernel 调度
│   ├── candidate.hpp             # 候选车辆的距离和方向筛选
│   ├── cluster.hpp               # 算法 2、3 · 筛选待调度订单并调用聚类
│   ├── cluster_compat.hpp        # 聚类排序与哈希表访问适配
│   ├── cluster_platform.h        # ARM64 平台编译适配
│   ├── cluster_run.hpp           # 单聚类与整轮调度，共用 RR、RR-V 和 Search
│   ├── convert.hpp               # 校验业务输入，转换车辆与订单
│   ├── opencl_queue.hpp          # 设备缓冲区、任务提交和同步
│   ├── prepare.hpp               # 整理单批订单、车辆与行驶时间
│   ├── route_window.hpp          # 节点对去重、缓存和批量查询
│   ├── routing.hpp               # 适配 timeS、timeM、timeP 回调
│   ├── rr_build.hpp              # 算法 4 · 已有完整时间表时按行提交
│   ├── rr_stream.hpp             # 算法 4 · 分批上传时间并提交并行 RR
│   ├── rr_windows.hpp            # 算法 4 · 划分源订单行与目标区间
│   ├── rrv_run.hpp               # 算法 8、10、11 · 调度 Fast、Full 和 RR-V
│   ├── runtime.hpp               # 选择设备、加载并编译 OpenCL 程序
│   ├── search_pages.hpp          # 按需重建父路线并编码时间页
│   ├── search_run.hpp            # 算法 11 · 逐层调度搜索与回读结果
│   ├── search_window.hpp         # 候选分批、工作区与跨批结果缓冲
│   ├── size.hpp                  # 检查 32 位设备下标溢出
│   ├── time_pages.hpp            # 时间表超出容量时按任务分页
│   ├── travel_times.hpp          # 共享时间表布局与重复 OD 合并
│   └── types.hpp                 # 车辆视图、业务映射与调度参数
├── kernels/                      # 并行算法、共享函数和数据布局
│   ├── bitmap.clh                # 合并位图并计算有效位的次序
│   ├── fast.cl                   # 算法 8 · Fast 快速筛选车单组合
│   ├── full.cl                   # 算法 9、10 · 计算绕行代价，工作组并行选择插入位置
│   ├── full.h                    # Full 任务、工作组分工与缓存大小
│   ├── graph_ops.clh             # RR-V 和 Search 共用的前缀和与分组
│   ├── insertion.clh             # 算法 5～7 · 位置初始化、约束与兼容检查
│   ├── insertion.h               # 插入位置、间隙缓存与插入结果
│   ├── rr_parallel.cl            # 算法 4 · 并行构建 RR 位图，主流程入口
│   ├── rrv.cl                    # 公式（20）、算法 11 第 2～8 行 · 构建 RR-V 和首层
│   ├── rrv.clh                   # 算法 11 · 将可行插入转换为搜索节点
│   ├── rrv.h                     # 车单图与搜索共用的任务、节点和位图
│   ├── search.cl                 # 算法 11 第 9～26 行 · 候选扩展、去重、跨批归并与 Top-B
│   ├── search.h                  # 算法 11 · 扩展条件、集合比较和优先级
│   └── travel.h                  # RR 行记录、插入订单与行驶时间索引
├── utils/                        # 通用类型、容器和基础工具
│   ├── function.hpp              # 排序和数值比较
│   ├── hashtab.c                 # 哈希表实现
│   ├── hashtab.h                 # 哈希表 C 接口
│   ├── hashtab.hpp               # 哈希表 C++ 封装
│   ├── iterate.hpp               # 容器遍历回调适配
│   ├── mem.h                     # 内存分配与释放
│   ├── opencl.c                  # OpenCL 平台与设备探测
│   ├── opencl.h                  # 硬件信息和回调声明
│   ├── pair.hpp                  # 二元组
│   ├── string.hpp                # 字符串
│   ├── swap.hpp                  # 对象交换
│   ├── trait.hpp                 # 编译期类型工具
│   ├── tree.c                    # 红黑树实现
│   ├── tree.h                    # 红黑树 C 接口
│   ├── tree.hpp                  # 有序容器 C++ 封装
│   ├── types.h                   # 主机端基础数值类型
│   ├── utils.h                   # 分支提示、内存交换与容量取整
│   └── vector.hpp                # 动态数组
├── .gitattributes                # 源码换行与空白规则
├── .gitignore                    # 排除构建产物和本地开发文件
├── Makefile                      # 编译聚类静态库
├── README.md                     # 构建、算法与文件索引
├── drt.hpp                       # C++ 调度入口
└── program.cl                    # OpenCL 程序编译入口
```

## 构建与接入

需要 Make、支持 GNU C11 和 GNU C++17 的编译器以及归档工具 `ar`。运行调度还需要 OpenCL 1.2 GPU、驱动、开发头文件和库。Linux 链接 `libOpenCL`，macOS 使用系统 OpenCL 框架。

在仓库根目录执行 `make`，生成 `build/libdrt-cluster.a`。静态库包含聚类和哈希表实现。调度接口通过 [drt.hpp](drt.hpp) 引入，设备程序从 [program.cl](program.cl) 加载，由 OpenCL 驱动在运行时编译。部署时需保留 `program.cl`、`kernels/` 和 `gpu/` 的相对位置。自定义设备程序入口使用相对于仓库根目录的路径，例如 `kernels/rrv.cl`。

### 调用约定

1. 应用先包含 `drt.hpp`，创建 `drt::Runtime`。第一个参数是包含 `program.cl` 的目录，第二个参数可用设备名片段（如 `P5000`）指定 GPU。
2. 为 [drt::Engine](core/engine.hpp) 绑定行驶时间回调。节点对有方向，返回值以秒为单位。一次调度内保持路网和计时基准一致。
3. 用 [VehicleView、Round 和 Bindings](host/types.hpp) 描述车辆序列、调度时刻、搜索宽度和业务字段映射。
4. 根据输入选择 [host/cluster_run.hpp](host/cluster_run.hpp) 中的入口。两种入口都在设备上构建 RR 位图，供 RR-V 和 Search 复用。

| 手头的输入 | 调用方式 | 返回值 |
| --- | --- | --- |
| 原始订单池和车辆 | `drt::runClustered(q, engine, orders, count, fleet, round, bindings, radius)` | `RoundResult`，含各聚类的订单 ID、车辆行号、候选路线和统计 |
| 已知聚类的订单 ID | `drt::runCluster(q, engine, orders, count, cluster, fleet, round, bindings)` | `Output`，含该聚类的候选路线和统计 |
| 已由 `drt::prepare` 备好完整行驶时间的输入 | `drt::runCluster(q, prepared)` | `Output`，复用已准备的行驶时间 |

`q` 由 `runtime.get()` 提供。前两种调用按内存预算分批查询行驶时间，整轮内各聚类共用同一个缓存。单聚类的 `Output.launches` 统计所有阶段的 Kernel 启动次数。整轮中每个聚类的总次数为 `rrCalls + rvCalls + proposals.launches`，分别对应 RR 构建、含 Fast 和首层 Full 的 RR-V 构建、后续搜索。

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

## 同名头文件与数据复用

在 `kernels/` 中，`.h` 存放主机与设备共享的数据布局、常量和规则，`.cl` 放 Kernel 及本模块专用的辅助函数，`.clh` 留给多个模块共同引用的 OpenCL 代码。比如 [full.h](kernels/full.h) 约定任务格式，[full.cl](kernels/full.cl) 用这个格式计算插入位置，[insertion.clh](kernels/insertion.clh) 则让 Fast 和 Full 使用相同的约束检查。

其余三个共享头也各有调用方。Fast 与 Search 共用 [bitmap.clh](kernels/bitmap.clh) 的位图操作，RR-V 与 Search 共用 [rrv.clh](kernels/rrv.clh) 的节点操作和 [graph_ops.clh](kernels/graph_ops.clh) 的前缀和与分组操作。

业务应用通过 [drt.hpp](drt.hpp) 直接使用 `core/` 中的订单和车辆。主机在 [host/convert.hpp](host/convert.hpp) 建立订单下标，展开车辆事件，并补充可出发时刻。各阶段按自己的访问方式读取这些数据。下表的大小来自当前 C++ 结构布局，单位为字节，不代表整批上传量。

| 文件 | 业务或主机表示 | 计算时使用的表示 |
| --- | --- | --- |
| `vehicle.h` | [core](core/vehicle.h) 的 `Vehicle` 固定部分为 20，尾部 `seq` 按车辆容量预留事件空间。 | [gpu](gpu/vehicle.h) 的 `drt_gpu::Vehicle` 为 28，包含 `ready_t`，用 `Route{first, sz}` 指向独立的 `Stop[]`。每个 `Stop` 为 12。 |
| `event.h` | [core](core/event.h) 的 `Event` 为 34，包含事件类型、坐标、人数和上下车约束。 | [gpu](gpu/event.h) 将订单字段拆为 `Pickup`（16）与 `Dropoff`（8）。路线里的停靠事件另用 `Stop`，按订单下标查询约束。 |
| `request.h` | [core](core/request.h) 的 `Request` 为 72，包含 ID 和两份完整事件。 | [gpu](gpu/request.h) 的紧凑订单为 28。直达时间、最晚上车时刻和实际上车时刻单独保存在 `RequestState`（12）中。 |
| `point.h` | [core](core/point.h) 的 `Point` 为两个单精度数（8）。 | [gpu](gpu/point.h) 的 `drt_gpu::Point` 为两个双精度数（16）。当前只在主机上计算聚类中心、距离和方向，未作为坐标数组上传。 |
| `types.h` | [utils](utils/types.h) 定义主机基础数值类型。 | [gpu](gpu/types.h) 为 OpenCL C 提供等位宽类型，C++ 分支与主机定义重合。[host/types.hpp](host/types.hpp) 另外定义业务映射和调度参数。 |

### 为什么要转换车辆

假设 A 车有两个待服务事件，B 车有一个。业务输入中，每辆车的事件紧跟自己的车辆记录，占用空间取决于预留容量。主机只取有效事件，依次写入共享数组。

```text
车辆数组     A.route = {first=0, sz=2}    B.route = {first=2, sz=1}
停靠点数组   stops[0] = A 的上车事件      stops[1] = A 的下车事件
             stops[2] = B 的下车事件
```

工作项用 `vehs[i]` 定位车辆，再用 `stops[first + j]` 读取该车的第 j 个事件。Search 生成多条候选路线时，可以共享只读订单和约束。若直接使用原始变长布局，仍需提供每辆车的起始偏移、事件对应的订单下标和可出发时刻。两种布局可以共享业务输入，但不能把原始车辆缓冲区直接解释成 `drt_gpu::Vehicle[]`。

### 各阶段读取哪些订单字段

- 流式 RR 由 [host/rr_stream.hpp](host/rr_stream.hpp) 上传 `RRWindowRow`（20），每个订单对另外提供五项时间。预先准备完整时间表的 [host/rr_build.hpp](host/rr_build.hpp) 才向 `buildRRParallel` 直接上传 28 字节的紧凑订单。
- Fast、Full 和 Search 通过 [host/rrv_run.hpp](host/rrv_run.hpp) 复用 `InsertionRequest`（24）和 `RequestState`。前者的 `pu`、`drop` 是行驶时间表中的键，业务路网节点 ID 需要先转换。
- `T_max` 与 `varphi_max` 在原始事件中可逐单记录。当前主机转换会检查同批有效约束是否一致，随后作为批次参数传入。若同批订单采用不同的有效值，会在上传前报错。

## 算法与代码对应

编号依据 *A Graph-Based Algorithm for Large-Scale Online Demand-Responsive Transport Scheduling* 第 3～6 页。目录树中的算法号表示该文件承担的计算或调度职责。

| 算法 | 计算内容 | 主要代码 |
| --- | --- | --- |
| 2 | OD 距离，合并两单上车点之间和下车点之间的距离 | [core/cluster.cpp](core/cluster.cpp) 中的嵌套 `std::hypot` |
| 3 | 按 OD 邻域组织允许重叠的订单聚类 | [Engine::cluster](core/cluster.cpp) 与 [host/cluster.hpp](host/cluster.hpp) |
| 4 | 对有向订单对检查三种服务顺序，构建 RR 位图 | [逐行版本](core/rr.cl) 与 [并行版本](kernels/rr_parallel.cl)，主流程使用 `buildRRWindow` |
| 5 | 初始化上车与下车的插入位置 | [initPosition](kernels/insertion.clh) |
| 6 | 检查插入后的时间、载客量等约束 | [check、checkInsertion](kernels/insertion.clh) |
| 7 | 检查上下车位置及先后关系 | [compatible](kernels/insertion.clh) |
| 8 | Fast 快速筛选车单组合 | [kernels/fast.cl](kernels/fast.cl)，批量筛选入口为 [screenRRV](kernels/rrv.cl) |
| 9 | 计算插入一个事件增加的绕行代价 | [detour](kernels/full.cl) |
| 10 | Full 评估可行位置，生成插入后的路线 | [fullCheck、buildFullGroup](kernels/full.cl) |
| 11 第 2～8 行 | 结合 Fast 与 Full 构建 RR-V，按公式（20）确定车单边并生成首层节点 | [kernels/rrv.cl](kernels/rrv.cl) 与 [host/rrv_run.hpp](host/rrv_run.hpp) |
| 11 第 9～26 行 | 扩展候选、复用 Full、去重、保留 Top-B 并选出每辆车的候选路线 | [kernels/search.cl](kernels/search.cl) 与 [host/search_run.hpp](host/search_run.hpp) |

**聚类排序的差异**　论文算法 3 第 4～5 行按邻居距离之和升序排列。当前 `Engine::cluster` 对半径内的每个邻居累加 `radius - d`，按累计值降序排列。当邻居数量不同时，两种规则可能给出不同的处理顺序。

**RR 和 RV 位图**　RR 的第 i 行、第 j 列表示以订单 i 为起点时，算法 4 能否接受订单 j。RR-V 中的 RV 位图用车辆作行、订单作列。两者共用当前聚类的订单列顺序。主流程用实际行驶时间构建 RR，搜索直接复用设备上的结果。

**行驶时间复用**　`core/rr.cl` 为每对订单读取七项时间。流式实现将两单各自的直达时间按订单保存，每个有向订单对再填五项时间。CPU 通过 `Engine` 回调查询路网，GPU 读取结果。时间表放不下时按需分页。

**任务分批与批内并行**　以 RR 为例，主机端用 `no`、`rows`、`base` 和 `sz` 选定这次处理的源订单行与目标订单区间。Kernel 内的工作项再分担这一批的订单对。这样可以限制一次上传的数据量，同时保留批内并行。

**结果下标**　`ids` 把聚类列号映射回订单 ID，`fleetRows` 把车辆行号映射回输入车队。`Stop.req` 是原始订单池下标。

## 文件索引

主流程使用 `kernels/rr_parallel.cl` 构建 RR。`core/rr.cl` 保留了逐行分段的实现。

### 引擎接口与业务数据结构 `core/`

| 文件 | 用途 |
| --- | --- |
| [`core/cluster.cpp`](core/cluster.cpp) | 实现 `Engine::cluster` 和 `Engine::free`，按上车点网格定位邻居，结合上下车点的 OD 距离生成聚类并管理其内存。 |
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
| [`drt.hpp`](drt.hpp) | 对外提供整轮和单聚类调度接口，先引入核心数据类型，再加载 GPU 适配与运行环境。 |
| [`program.cl`](program.cl) | 汇集 RR、RR-V 和 Search 的 OpenCL 源码。RR-V 还会引入 Fast 与 Full。 |
| [`kernels/rr_parallel.cl`](kernels/rr_parallel.cl) | 算法 4。`buildRRWindow` 并行构建有向 RR 位图并复用行驶时间，`buildRRParallel` 支持已备好时间的整行批次。 |
| [`kernels/travel.h`](kernels/travel.h) | 定义插入所需的订单字段、RR 行记录和时间表布局，统一各阶段查找有向行驶时间的下标。 |
| [`kernels/insertion.h`](kernels/insertion.h) | 定义插入位置、间隙缓存和插入结果，供 Fast、Full 和 Search 共用。 |
| [`kernels/insertion.clh`](kernels/insertion.clh) | 算法 5～7。初始化插入位置、检查路线约束，并判断上下车位置的先后关系是否合法。 |
| [`kernels/fast.cl`](kernels/fast.cl) | 算法 8。按方向、时间与路线约束快速筛选车辆和订单，生成候选位图，供 RR-V 使用。 |
| [`kernels/full.h`](kernels/full.h) | 定义一次完整插入的输入 `FullTask`、工作组分工和局部缓存大小。 |
| [`kernels/full.cl`](kernels/full.cl) | 算法 9、10。计算绕行代价和可行插入位置。`buildFullGroup` 将一个工作组分成多个小组，并行评估 RR-V 和 Search 提供的插入任务。 |
| [`kernels/rrv.h`](kernels/rrv.h) | 定义 RR-V 与 Search 共用的配置、任务、节点、车辆区间、状态位及位图访问方法。 |
| [`kernels/rrv.clh`](kernels/rrv.clh) | 将车单组合转换为插入任务，处理插入状态，并把可行结果转换为搜索节点。 |
| [`kernels/rrv.cl`](kernels/rrv.cl) | 从 Fast 位图提取候选，汇总 Full 的可行结果，生成车辆到订单的边和算法 11 的第一层节点。 |
| [`kernels/search.h`](kernels/search.h) | 定义算法 11 的候选扩展条件、已服务订单集合比较和节点优先级规则。 |
| [`kernels/search.cl`](kernels/search.cl) | 算法 11 第 9～26 行。扩展候选、生成子节点，第 18～20 行按已服务订单集合去重，分块排序并跨批归并每辆车的 Top-B。 |
| [`kernels/bitmap.clh`](kernels/bitmap.clh) | 把工作项的判断结果合成 32 位位图，计算某个有效位在当前字中的顺序。 |
| [`kernels/graph_ops.clh`](kernels/graph_ops.clh) | 提供 RR-V 与 Search 共用的并行前缀和与节点分组操作，把候选计数转换成连续存储位置。 |

### 紧凑数据结构与基础类型 `gpu/`

| 文件 | 用途 |
| --- | --- |
| [`gpu/types.h`](gpu/types.h) | 为 OpenCL C 与主机 C++ 提供位宽一致的基础类型，供紧凑结构共享。 |
| [`gpu/event.h`](gpu/event.h) | 定义构成紧凑订单的 `Pickup` 和 `Dropoff`，保留节点、人数、请求时间与等待和延误限制。 |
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
| [`host/cluster_run.hpp`](host/cluster_run.hpp) | 单聚类入口 `runCluster` 与整轮入口 `runClustered` 共用 RR、Fast、Full、RR-V 与 Search 调度，汇总路线与统计。 |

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
