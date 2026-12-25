# DRT OpenCL

工程根目录沿用 src3 的源码布局。原版 `engine.hpp`、`cluster.cpp`、`rr.cl`、订单和车辆头文件以及 `utils/` 可直接与喻老师发来的源码比较。26 个源文件的 SHA-256 保存在 [tools/src3.json](tools/src3.json)。随包的 4 个目标文件由构建过程按需重新编译，Git 不跟踪它们。

## 构建与运行

需要 Make、Python 3.8+、C/C++17 编译器和支持 OpenCL 1.2 的 GPU。macOS 使用 OpenCL.framework，Linux 需要 OpenCL 开发头文件、libOpenCL 和对应显卡驱动。所有命令在仓库根目录运行。

```sh
make verify
make run
make test
```

- `make` 生成 `build/drt-demo`，各个 Kernel 在启动时由 OpenCL 编译。多 GPU 时用 `make run DEVICE=P5000` 指定设备名称中的一段文字。
- `make cpu` 只跑 CPU 检查。`make test` 从原始订单开始，运行 CPU、GPU 回归和 8、32、65、129、257 单联合测试。
- `make cluster` 只测聚类及完整流程。`make stress` 缩小内存预算，检查分页、跨批去重和 Top-B。`make snapshots` 对照既有 M1 结果，包含批次和调用计数。
- `make rr3` 在临时目录生成兼容 OpenCL 1.2 的原版 RR 对照程序。`make bench` 对完整流程预热 3 轮、采样 11 轮。

## 从哪里开始读

1. [示例入口](examples/demo.cpp) 引入 [drt.hpp](drt.hpp)，传入订单、车辆以及 `timeS`、`timeM`、`timeP` 三个 CPU 路径回调。示例使用有向网格和 Dijkstra，可替换成业务路网。
2. [主机入口](host/cluster_run.hpp) 的 `runClustered` 调用 [原始聚类](cluster.cpp)。[host/convert.hpp](host/convert.hpp) 转换订单和车辆。根目录 `request.h` 是 72 字节的原始订单，`gpu/request.h` 是 28 字节的紧凑表示，其余状态另存。两个同名类型不能互换。
3. [host/rr_windows.hpp](host/rr_windows.hpp) 按源订单和目标区间分批。[host/rr_stream.hpp](host/rr_stream.hpp) 在 CPU 上通过回调准备行驶时间并提交 GPU 工作。原版 [rr.cl](rr.cl) 保留作对照，实际并行入口为 [rr_parallel.cl](rr_parallel.cl) 中的 `buildRRWindow`。
4. [program.cl](program.cl) 汇集并行 Kernel。根目录的 `fast.cl`、`full.cl`、`rrv.cl` 和 `search.cl` 依次完成筛选、插入验证、图构建和搜索。[host/rrv_run.hpp](host/rrv_run.hpp) 与 [host/search_run.hpp](host/search_run.hpp) 负责提交、分批和结果回读。当前输出到算法 11 的候选路线。

## 后续更新

`host/` 集中管理我们的数据转换、聚类兼容和 OpenCL 调度。原版聚类仍由 [tools/build_cluster.sh](tools/build_cluster.sh) 从源文件编译，额外加载排序、哈希槽访问和平台兼容头。工程不依赖相邻的 src 2 或 src 3 目录。

收到新版源码目录或 ZIP 时，先比较差异，再生成一个独立的候选目录。工具不会覆盖已有目录或复制 Git 元数据。

```sh
python3 tools/upstream.py diff ../new-src.zip
python3 tools/upstream.py stage ../new-src.zip ../drt-opencl-next
```

检查新代码，重点核对 `host/types.hpp`、`host/convert.hpp`、`host/cluster_compat.hpp` 和 `rr_parallel.cl`。在候选目录运行 `make test` 和 `make stress`，确认兼容后再将变更合入当前 Git 仓库。原版文件校验只检查内容是否一致，不能代替算法回归。

## Git

在工程根目录执行 `git status` 查看变更。可用 `git add -p` 选择已有文件的改动，新增文件用 `git add 文件路径`，提交前用 `git diff --cached --check` 检查。保留 `.gitattributes`，避免 Git 转换上游原有换行符。构建产物、日志、旧报告和个人编辑器配置不纳入提交。
