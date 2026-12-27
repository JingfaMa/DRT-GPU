#!/bin/sh
# 从 cluster.cpp 和 hashtab.c 编译聚类目标文件，按平台加载兼容头，支持开启内存检查。
# Compile src3 from source, keeping all outputs out of the source directories.
set -eu
root=$(cd "$(dirname "$0")/.." && pwd -P)
build=${1:?Pass a build directory}
build=$(python3 -c 'from pathlib import Path; import sys; print(Path(sys.argv[1]).resolve())' "$build")
case "$build" in
  "$root"|"$root/utils"|"$root/utils"/*) echo "Use a separate build directory" >&2; exit 1 ;;
esac
mkdir -p "$build"
echo "Compiling $root/cluster.cpp and utils/hashtab.c"
flags="-O2"
if [ "${2:-}" = --sanitize ]; then
  flags="-O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all"
fi
# VALGRIND is the upstream hash function's bounded-read variant.
"${CC:-cc}" -std=gnu11 $flags -DVALGRIND -I"$root" -include "$root/host/cluster_platform.h" \
  -c "$root/utils/hashtab.c" -o "$build/hashtab.o"
"${CXX:-c++}" -std=gnu++17 $flags -Wno-deprecated-declarations -I"$root" \
  -include "$root/host/cluster_compat.hpp" -c "$root/cluster.cpp" -o "$build/cluster.o"
