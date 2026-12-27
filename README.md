<!-- 工程导读。说明调度流程、每个文件的用途以及构建、测试和更新方法。 -->
# DRT OpenCL

DRT OpenCL 根据订单和车辆状态生成候选路线。CPU 负责订单聚类和行驶时间查询，GPU 并行构建订单之间、车辆与订单之间的可行关系，再为每辆车搜索候选路线。当前实现覆盖算法 4～11，按聚类和车辆输出结果。跨聚类的最终派单由上层系统处理。

[examples/demo.cpp](examples/demo.cpp) 调用 [runClustered](host/cluster_run.hpp) 完成一轮调度。以 RR 构建为例，主机端在 [host/rr_stream.hpp](host/rr_stream.hpp) 提交任务，GPU 在 [rr_parallel.cl](rr_parallel.cl) 的 `buildRRWindow` 中并行处理订单对。

[工程目录](#工程目录) · [运行示例](#运行示例) · [调度流程](#一次调度如何执行) · [文件索引](#文件索引) · [测试与更新](#测试与更新)

## 工程目录

根目录包含引擎接口、业务数据结构和 OpenCL 算法。主机调度与设备数据转换位于 `host/`，GPU 使用的紧凑结构位于 `gpu/`，公共工具位于 `utils/`。

```text
drt-opencl/
├── cluster.cpp          订单聚类
├── engine.hpp           引擎和路径回调
├── event.h              上下车事件
├── network.h            路网节点与路段
├── point.h              平面坐标
├── request.h            订单
├── vehicle.h            车辆与事件序列
├── rr.cl                算法 4 的对照实现
├── utils/               基础类型、容器及工具
│
├── rr_parallel.cl       算法 4 · 并行构建 RR
├── insertion.h
├── insertion.clh        算法 5～7 · 共用的插入检查
├── fast.cl              算法 8 · 快速筛选
├── full.h
├── full.clh
├── full.cl              算法 9、10 · 绕行代价与完整插入
├── rrv.h
├── rrv.clh
├── rrv.cl               RR-V · 车单可行关系与搜索首层
├── search.h
├── search.clh
├── search.cl            算法 11 · 并行搜索
├── search_order.clh     节点去重与 Top-B
├── bitmap.clh           位图合并与位次计算
├── graph_ops.clh        并行前缀和与分组
├── travel.h             共用行驶时间表的布局
├── program.cl           OpenCL 编译入口
├── drt.hpp              C++ 调用入口
│
├── gpu/                 GPU 使用的紧凑数据结构
├── host/                CPU 数据适配、分批和 Kernel 调度
├── examples/            可运行示例与模拟路网
├── tests/               CPU、GPU、联合测试及对照程序
│   └── reference/       只在对照测试中使用的 RR 实现
├── tools/               聚类编译、原始源码校验及版本更新
│
├── Makefile
├── run_tests.sh         分阶段测试入口
├── README.md
├── .gitignore
└── .gitattributes
```

## 运行示例

需要 Make、Python 3.8+、支持 C++17 的 C/C++ 编译工具和支持 OpenCL 1.2 的 GPU。macOS 使用系统 OpenCL 框架。Linux 需要 OpenCL 头文件、`libOpenCL` 和显卡驱动。在工程根目录运行以下命令。

```sh
make verify                 # 校验 src3 的 26 份原始源码
make run                    # 编译并运行 65 个待处理订单、3 辆车的示例
make run DEVICE=P5000       # 多 GPU 时可用设备名片段选卡
```

示例程序生成在 `build/drt-demo`，运行时读取并编译 `.cl` 文件。输出中 `pairs` 是聚类内有向订单对数，`Fast` 是通过快速筛选的车单组合数，`RV` 是通过完整插入检查的车单边数。`launches` 统计 Kernel 提交次数，`total_ms` 记录一次调度的耗时。

## 一次调度如何执行

| 阶段 | 主机端负责什么 | GPU 做什么 |
| --- | --- | --- |
| 聚类与转换 | `forEachCluster` 调用 `Engine::cluster`，把业务 ID 映射到本轮订单池，展开车辆已有的事件序列。 | 该阶段在 CPU 完成。 |
| RR Build | `RRStream::build` 控制源订单行数与目标区间，调用路径服务，分批上传时间。 | `buildRRWindow` 并行判断有向订单对，把结果写入 RR 位图。 |
| Fast | `runRRV` 准备车辆、订单和方向标记，提交筛选和打包任务。 | `screenRRV` 生成候选位图，经前缀和与 `packRRV` 整理出待验证任务。 |
| Full 与 RR-V | 主机按任务数和内存预算提交完整插入及建图操作。 | `buildFullGroup` 检查可行性与代价，`buildRRV` 和 `indexRRV` 形成车单关系及首层节点。 |
| Search | `runBeamSearch` 逐层提交候选批次，控制时间页和工作区复用，回读候选路线。 | 复用两张位图扩展候选，再调用 Full。按已服务订单集合去重，每辆车最多保留 B 个节点进入下一层。 |

**RR 和 RV 位图**　RR 的第 i 行、第 j 列表示以订单 i 为起点时，算法 4 能否接受订单 j。RR-V 中的 RV 位图用车辆作行、订单作列。两者共用当前聚类的订单列顺序。主流程用实际行驶时间构建 RR，搜索直接复用设备上的结果。

**订单数据布局**　根目录的 `Request` 是 src3 的 72 字节原始订单。`gpu/request.h` 中的 `drt_gpu::Request` 是 28 字节的紧凑订单。主机在 `host/convert.hpp` 中逐字段转换，额外状态单独存放。返回结果中 `ids` 把聚类列号映射回订单 ID，`fleetRows` 把车辆行号映射回输入车队，`Stop.req` 则是原始订单池下标。

**行驶时间复用**　`rr.cl` 为每对订单读取七项时间。流式实现将两单各自的直达时间按订单保存，两个不同订单之间另填五项时间。CPU 通过 `Engine` 回调查询路网，GPU 读取结果。时间表放不下时按需分页。接入实际路网可参考 [examples/grid_roads.hpp](examples/grid_roads.hpp) 的三个回调。

**任务分批与批内并行**　以 RR 为例，主机端用 `no`、`rows`、`base` 和 `sz` 选定这次处理的源订单行与目标订单区间。Kernel 内的工作项再分担这一批的订单对。这样可以限制一次上传的数据量，同时保留批内并行。

## 文件索引

文件按模块分组。主流程使用 `rr_parallel.cl` 构建 RR，`rr.cl` 用于结果与性能对照。

### 引擎接口与业务数据结构

| 文件 | 用途 |
| --- | --- |
| [`cluster.cpp`](cluster.cpp) | 实现 `Engine::cluster` 和 `Engine::free`，按上车点坐标与半径生成聚类，管理聚类占用的内存。 |
| [`engine.hpp`](engine.hpp) | 声明 `Cluster`、`Engine` 和行驶时间回调。`timeS` 查一对节点，`timeM` 查同一起点到多个终点，`timeP` 按指定的节点对批量查询。 |
| [`event.h`](event.h) | 定义上下车事件 `Event`，保存位置、人数、规划时域，以及上车等待和下车延误等约束。 |
| [`network.h`](network.h) | 定义路网节点 `Node` 和有向路段 `Link`，记录起终点与路段代价。 |
| [`point.h`](point.h) | 定义原始二维坐标 `Point`，两个分量均为单精度浮点数。 |
| [`request.h`](request.h) | 定义原始订单 `Request`，把订单 ID 和一对上下车事件放在一起。 |
| [`vehicle.h`](vehicle.h) | 定义原始车辆 `Vehicle`。车头记录位置、容量和载客量，后面紧接已有的事件序列 `seq`。 |
| [`rr.cl`](rr.cl) | 算法 4 的对照实现。`buildRR` 通过 `no`、`base`、`sz` 选择源订单和目标区间，依据每对订单的七项行驶时间判断可行性。 |

### 公共工具库 `utils/`

| 文件 | 用途 |
| --- | --- |
| [`utils/function.hpp`](utils/function.hpp) | 提供排序、取最大值和最小值等通用函数，聚类使用其中的排序与数值运算。 |
| [`utils/hashtab.c`](utils/hashtab.c) | 实现哈希计算、槽位查找、插入及容量调整，供 CPU 端建立索引。 |
| [`utils/hashtab.h`](utils/hashtab.h) | 声明 C 哈希表的结构、回调和各项操作。 |
| [`utils/hashtab.hpp`](utils/hashtab.hpp) | 把 C 哈希表封装为带元素类型的 C++ 容器，连接元素的比较与哈希函数。 |
| [`utils/iterate.hpp`](utils/iterate.hpp) | 把 C 容器的遍历回调接到 C++ 成员函数或可调用对象。 |
| [`utils/mem.h`](utils/mem.h) | 提供内存分配、清零分配、扩容和释放用的宏。 |
| [`utils/opencl.c`](utils/opencl.c) | 实现OpenCL 平台和设备探测，读取硬件能力与资源限制。 |
| [`utils/opencl.h`](utils/opencl.h) | 声明OpenCL 硬件信息结构及上下文、程序回调。 |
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

### 调度入口与 GPU 算法

| 文件 | 用途 |
| --- | --- |
| [`drt.hpp`](drt.hpp) | 对外提供整轮和单聚类调度接口，先引入 src3 原始类型，再加载 GPU 适配与运行环境。 |
| [`program.cl`](program.cl) | 汇集 RR、RR-V 和 Search 的 OpenCL 源码。RR-V 还会引入 Fast 与 Full。 |
| [`rr_parallel.cl`](rr_parallel.cl) | 算法 4。`buildRRWindow` 并行构建有向 RR 位图并复用行驶时间，`buildRRParallel` 支持已备好时间的整行批次。 |
| [`travel.h`](travel.h) | 定义插入所需的订单字段、RR 行记录和时间表布局，统一各阶段查找有向行驶时间的下标。 |
| [`insertion.h`](insertion.h) | 定义插入位置、间隙缓存和插入结果，供 Fast、Full 和 Search 共用。 |
| [`insertion.clh`](insertion.clh) | 算法 5～7。初始化插入位置、检查路线约束，并判断上下车位置的先后关系是否合法。 |
| [`fast.cl`](fast.cl) | 算法 8。按方向、时间与路线约束快速筛选车辆和订单，生成候选位图，供 RR-V 使用。 |
| [`full.h`](full.h) | 定义一次完整插入的输入 `FullTask`、工作组分工和局部缓存大小。 |
| [`full.clh`](full.clh) | 算法 9、10 的辅助函数。计算绕行代价和可行插入位置，提供比较候选与串行核对的逻辑。 |
| [`full.cl`](full.cl) | 算法 9、10 的并行入口 `buildFullGroup`。一个工作组分成多个小组，分别评估插入任务，供 RR-V 和 Search 调用。 |
| [`rrv.h`](rrv.h) | 定义 RR-V 与 Search 共用的配置、任务、节点、车辆区间、状态位及位图访问方法。 |
| [`rrv.clh`](rrv.clh) | 将车单组合转换为插入任务，处理插入状态，并把可行结果转换为搜索节点。 |
| [`rrv.cl`](rrv.cl) | 从 Fast 位图提取候选，汇总 Full 的可行结果，生成车辆到订单的边和算法 11 的第一层节点。 |
| [`search.h`](search.h) | 定义算法 11 的候选扩展条件、已服务订单集合比较和节点优先级规则。 |
| [`search.clh`](search.clh) | 提供算法 11 的逐项扩展、去重、排名及结果保存函数，供串行检查和对照测试使用。 |
| [`search.cl`](search.cl) | 算法 11 的并行入口。扩展候选、生成子节点、去重并为每辆车保留 Top-B，收集下一层与候选路线。 |
| [`search_order.clh`](search_order.clh) | 实现 GPU 分桶、同集合节点择优、分块排序和归并，用于跨批去重与 Top-B 排名。 |
| [`bitmap.clh`](bitmap.clh) | 把工作项的判断结果合成 32 位位图，计算某个有效位在当前字中的顺序。 |
| [`graph_ops.clh`](graph_ops.clh) | 提供 RR-V 与 Search 共用的并行前缀和与节点分组操作，把候选计数转换成连续存储位置。 |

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
| [`host/rr_input.hpp`](host/rr_input.hpp) | 为 RR 对照测试保留 72 字节的 src3 订单，并按 `rr.cl` 的顺序为订单对准备七项行驶时间。 |
| [`host/rr_windows.hpp`](host/rr_windows.hpp) | 按源订单和目标区间划分 RR 任务，在内存预算内合并多行或切分单行，准备本批所需的时间。 |
| [`host/rr_stream.hpp`](host/rr_stream.hpp) | 主流程的 RR 调度。分批查询和上传行驶时间，提交 `buildRRWindow`，把设备位图和可复用时间交给后续阶段。 |
| [`host/rr_build.hpp`](host/rr_build.hpp) | 为已备好七项时间的输入按完整行分批，提交 `buildRRParallel`，保留旧版对照路径。 |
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

### 可运行示例 `examples/`

| 文件 | 用途 |
| --- | --- |
| [`examples/demo.cpp`](examples/demo.cpp) | 演示如何创建 GPU 环境、绑定路径回调并用 65 个待调度订单和 3 辆车调用 `runClustered`。 |
| [`examples/src3_fixture.hpp`](examples/src3_fixture.hpp) | 生成符合 src3 格式的示例订单、车辆事件和业务映射，也为回归测试提供相同输入。 |
| [`examples/grid_roads.hpp`](examples/grid_roads.hpp) | 在有向网格上用 Dijkstra 计算行驶时间，演示如何实现 `timeS`、`timeM` 和 `timeP`。 |

### 构建、更新和仓库配置

| 文件 | 用途 |
| --- | --- |
| [`Makefile`](Makefile) | 提供示例构建、运行、源码校验、回归测试、内存压力测试和性能测试入口。 |
| [`run_tests.sh`](run_tests.sh) | 按参数选择 CPU 与 GPU 用例，在临时目录编译并运行各阶段的测试程序。 |
| [`tools/build_cluster.sh`](tools/build_cluster.sh) | 从 `cluster.cpp` 和 `hashtab.c` 编译聚类目标文件，按平台加载兼容头，支持开启内存检查。 |
| [`tools/upstream.py`](tools/upstream.py) | 根据清单校验上游源码，比较新版目录或 ZIP，并在独立目录中组装待验证的工程。 |
| [`tools/src3.json`](tools/src3.json) | 记录 26 个 src3 源文件的相对路径和 SHA-256 校验值，供 `make verify` 和上游更新工具使用。 |
| [`README.md`](README.md) | 介绍从原始订单到候选路线的处理流程，列出每个文件的用途和运行命令。 |
| [`.gitignore`](.gitignore) | 指定 Git 应忽略的构建产物、测试输出、日志和本机编辑器配置。 |
| [`.gitattributes`](.gitattributes) | 约定文本换行和空白检查方式，保留 src3 原始文件中的换行与缩进。 |

### CPU 测试 `tests/`

| 文件 | 用途 |
| --- | --- |
| [`tests/candidate_cpu.cpp`](tests/candidate_cpu.cpp) | 检查聚类中心、半径扩展、等距车辆、方向过滤和空输入。 |
| [`tests/travel_cpu.cpp`](tests/travel_cpu.cpp) | 核对 RR 七项时间的顺序、不同方向的路段、重复起终点及共享时间表下标。 |
| [`tests/insertion_cpu.cpp`](tests/insertion_cpu.cpp) | 在 CPU 上逐个重放上下车事件，核对算法 5～7 的位置与可行性检查。 |
| [`tests/fast_cpu.cpp`](tests/fast_cpu.cpp) | 显式插入事件并重放路线前缀，独立验证 Fast 的接受或拒绝结果。 |
| [`tests/full_cpu.cpp`](tests/full_cpu.cpp) | 枚举插入位置并重新累计整条路线的代价，核对 Full 的位置选择和绕行代价。 |
| [`tests/search_functions.cpp`](tests/search_functions.cpp) | 验证搜索辅助函数的候选扩展、集合去重、节点排序和保留范围。 |
| [`tests/src3_cpu.cpp`](tests/src3_cpu.cpp) | 检查原始订单和车辆的转换、业务 ID 绑定、约束及三种路径回调的结果。 |
| [`tests/stream_cpu.cpp`](tests/stream_cpu.cpp) | 检查分批是否覆盖全部有向订单对，验证缓存、回调短返回、缺失值与不可达路段的处理。 |
| [`tests/cluster_cpu.cpp`](tests/cluster_cpu.cpp) | 检查聚类模块的覆盖、重叠、边界和异常输入，确认准备聚类时不会提前查询行驶时间。 |

### GPU 与联合测试 `tests/`

| 文件 | 用途 |
| --- | --- |
| [`tests/rr_opencl.cpp`](tests/rr_opencl.cpp) | 核对 RR 的三种服务顺序、时间边界、不可达路段和并行位图结果。 |
| [`tests/bitmap_opencl.cpp`](tests/bitmap_opencl.cpp) | 逐位核对 Fast 两个入口的筛选结果、末尾补位及 RR-V 压缩后的任务顺序。 |
| [`tests/full_opencl.cpp`](tests/full_opencl.cpp) | 对照串行 Full 检查工作组内的多任务插入、不同路线长度、分批边界及输出。 |
| [`tests/rrv_opencl.cpp`](tests/rrv_opencl.cpp) | 独立测试 RR-V 的车辆映射、筛选、建图，以及空批次和失效缓冲区的处理。 |
| [`tests/search_order_opencl.cpp`](tests/search_order_opencl.cpp) | 单独验证 GPU 去重与 Top-B 排名，覆盖哈希冲突、同分、空槽和不同搜索宽度。 |
| [`tests/search_opencl.cpp`](tests/search_opencl.cpp) | 验证多层搜索、前缀和、设备缓冲区与候选路线，支持分析搜索各阶段的耗时。 |
| [`tests/pipeline_opencl.cpp`](tests/pipeline_opencl.cpp) | 对一个指定聚类从行驶时间重新构建 RR，串联 Fast、Full、RR-V 和 Search，记录阶段耗时。 |
| [`tests/stream_opencl.cpp`](tests/stream_opencl.cpp) | 用小批次和有限时间表验证 RR 分段、时间复用、分页、回调异常恢复与后续搜索。 |
| [`tests/cluster_opencl.cpp`](tests/cluster_opencl.cpp) | 从原始订单开始做整轮联合测试，逐个聚类核对 RR、Fast、Full、RR-V 和 Search，并输出阶段统计。 |

### 对照程序、数据与测试工具

| 文件 | 用途 |
| --- | --- |
| [`tests/fixture.hpp`](tests/fixture.hpp) | 用测试路段时间构造紧凑的插入输入，为正常路线与异常路线提供测试数据。 |
| [`tests/gpu.hpp`](tests/gpu.hpp) | 为测试选择 GPU、加载指定 OpenCL 程序，统一处理设备信息、错误和计时选项。 |
| [`tests/grid_roads.hpp`](tests/grid_roads.hpp) | 在示例路网上独立重放 RR 的服务顺序，核对 GPU 生成的每一条有向边。 |
| [`tests/check_time_table.hpp`](tests/check_time_table.hpp) | 从设备缓冲区还原逻辑行驶时间表，逐项比对 CPU 参考结果。 |
| [`tests/page_values.cl`](tests/page_values.cl) | 提供测试专用 Kernel，读取原始或字典编码时间页，验证 GPU 解码结果。 |
| [`tests/search_audit.hpp`](tests/search_audit.hpp) | 在 CPU 上重建搜索各层的预期节点与路线，逐层核对 GPU 的选择和最终输出。 |
| [`tests/full_snapshot.inc`](tests/full_snapshot.inc) | 为 Full 的前后版本对照提供独立入口，把有效任务与结果写入二进制快照。 |
| [`tests/stream_rounds.cpp`](tests/stream_rounds.cpp) | 在多种订单规模下重复执行整轮调度，记录有效缓冲区快照、内存与传输统计。 |
| [`tests/snapshots.sh`](tests/snapshots.sh) | 分别以默认和小内存预算运行整轮快照测试，与已有 M1 基准的 SHA-256 逐份比对。 |
| [`tests/summarize_cluster.py`](tests/summarize_cluster.py) | 解析整轮性能日志，校验样本并导出逐轮数据和各阶段耗时中位数。 |
| [`tests/reference_program.cl`](tests/reference_program.cl) | 把正式程序与 src2 的 RR 对照实现编译到同一测试程序，便于比较两条执行路径。 |
| [`tests/reference/rr_src2.cl`](tests/reference/rr_src2.cl) | 保存 src2 的逐行 RR 构建逻辑，作为并行算法 4 的设备端对照。 |
| [`tests/reference/rr_src2.hpp`](tests/reference/rr_src2.hpp) | 在主机端逐行调用 src2 的 `buildRR`，并提交行复制任务，供同一后续流程比较。 |
| [`tests/reference/rr_rows.cl`](tests/reference/rr_rows.cl) | 把 `buildRR` 的单行临时位图写入完整位图，并清空下一行使用的临时空间。 |
| [`tests/reference/rr3_parallel.cl`](tests/reference/rr3_parallel.cl) | 使用 src3 的原始订单布局和七项时间并行计算 RR，与 `buildRR` 的输出逐字节核对。 |
| [`tests/build_rr3_program.py`](tests/build_rr3_program.py) | 核对 src3 的原始文件，在临时目录生成适配 OpenCL 1.2 的 RR 对照程序和修改记录。 |
| [`tests/rr_queue_pool.hpp`](tests/rr_queue_pool.hpp) | 为 RR 对照测试创建多条命令队列，管理队列生命周期与子缓冲区对齐。 |
| [`tests/rr3_queues.cpp`](tests/rr3_queues.cpp) | 比较 src3 分段提交和工作项并行的 RR 结果、启动次数与耗时，检查对角线和补位。 |
| [`tests/bench_rr3_queues.sh`](tests/bench_rr3_queues.sh) | 在临时目录生成、编译并运行 src3 的多命令队列 RR 对照实验。 |

## 测试与更新

| 命令 | 检查范围 |
| --- | --- |
| `make cpu` | 单独运行 CPU 测试，适合先检查订单、车辆和时间表。 |
| `make test` | 运行 CPU 与 GPU 回归，再从原始订单检查 8、32、65、129、257 单的完整流程。 |
| `make cluster` | 只运行聚类及整轮联合测试。 |
| `make stress` | 缩小时间表、单批工作量和搜索工作区预算，检查分页、跨批去重和 Top-B。 |
| `make snapshots` | 在默认与小内存预算下比较二进制结果，仓库内的基准来自 Apple M1。 |
| `make rr3` | 在临时目录生成 OpenCL 1.2 兼容程序，对照 src3 的多队列提交与工作项并行。 |
| `make bench` | 整轮调度预热 3 轮、采样 11 轮。 |

更新 src3 依赖时，先检查差异，再生成独立候选目录。输入可以是目录或 ZIP。工具会拒绝覆盖已有目录，当前工程仍可继续使用。

```sh
python3 tools/upstream.py diff ../new-src.zip
python3 tools/upstream.py stage ../new-src.zip ../drt-opencl-next
cd ../drt-opencl-next
make test
make stress
```

重点核对 `host/types.hpp`、`host/convert.hpp`、`host/cluster_compat.hpp` 和 `rr_parallel.cl` 对字段及回调的使用。`make verify` 检查原始文件的字节内容，算法结果由回归测试检查。
