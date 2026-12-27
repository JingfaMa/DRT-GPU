#!/bin/sh
# 分别以默认和小内存预算运行整轮快照测试，与已有 M1 基准的 SHA-256 逐份比对。
# Compare raw records to the pre-migration M1 reference with identical budgets.
set -eu
cd "$(dirname "$0")/.."
python3 tools/upstream.py verify
build=$(mktemp -d "${TMPDIR:-/tmp}/drt-snapshot.XXXXXXXX")
sh tools/build_cluster.sh "$build"
case "$(uname -s)" in
  Darwin) lib="-framework OpenCL" ;;
  *) lib="-lOpenCL" ;;
esac
"${CXX:-c++}" -std=c++17 -O2 -I. tests/stream_rounds.cpp "$build/cluster.o" "$build/hashtab.o" $lib -o "$build/rounds"
export DRT_COMPARE_PAGES=1 DRT_COMPARE_WINDOWS=1 DRT_COMPARE_TOPB=1
unset DRT_PROFILE_TOPB DRT_PAIR_ROUNDS DRT_TABLE_BYTES DRT_WORK_BYTES DRT_SEARCH_BYTES
"$build/rounds" "${1:-}" "$build/default.bin"
export DRT_TABLE_BYTES=8192 DRT_WORK_BYTES=16384 DRT_SEARCH_BYTES=32768
"$build/rounds" "${1:-}" "$build/tight.bin"
python3 - "$build" <<'PY'
import hashlib
from pathlib import Path
import sys
for name, expected in (
    ("default.bin","0cb36bad525c7096ada9eba362bedb22be7bec1f43a7171e3981cfd27f1468ca"),
    ("tight.bin","91b6d7930b6d3056b152da499eb5a293533aac85ba87cb88427c0ba51bad072f")
):
    path = Path(sys.argv[1]) / name
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != expected:
        raise SystemExit(f"Mismatch vs M1 migration baseline for {path}: {digest}")
    print("PASS snapshot", name, digest)
PY
