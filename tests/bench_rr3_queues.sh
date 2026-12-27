#!/bin/sh
# 在临时目录生成、编译并运行 src3 的多命令队列 RR 对照实验。
# Run from the project directory. Clang/driver artifacts go to a separate build.
set -eu
cd "$(dirname "$0")/.."
build=$(mktemp -d "${TMPDIR:-/tmp}/rr3-queues.XXXXXXXX")
python3 tests/build_rr3_program.py "$build"
case "$(uname -s)" in
 Darwin) lib="-framework OpenCL";;
 *) lib="-lOpenCL";;
esac
"${CXX:-c++}" -std=c++17 -O2 -Wall -Wextra -I. tests/rr3_queues.cpp $lib -o "$build/rr3_queues"
DRT_RR3_PROGRAM="$build/program3.cl" "$build/rr3_queues" "$@"
