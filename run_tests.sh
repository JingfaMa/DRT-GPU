#!/bin/sh
# 按参数选择 CPU 与 GPU 用例，在临时目录编译并运行各阶段的测试程序。
# sh run_tests.sh [--rr|--rrv|--search|--cpu|--src3|--stream|--cluster|--bench-cluster|--pipeline|--bench|--bench-rr|--bench-rrv|--bench-search|--bench-pipeline|--bench-beam] [GPU name fragment]
set -eu
cd "$(dirname "$0")"
build=$(mktemp -d "${TMPDIR:-/tmp}/drt-rrv.XXXXXXXX")
python3 tools/upstream.py verify
printf 'Test executables: %s\n' "$build"
compiler=${CXX:-c++}
cpu="candidate_cpu travel_cpu insertion_cpu fast_cpu full_cpu search_functions src3_cpu stream_cpu cluster_cpu"
rrv="rrv_opencl bitmap_opencl"
gpu="rr_opencl full_opencl $rrv search_order_opencl search_opencl pipeline_opencl stream_opencl cluster_opencl"
case "${1:-}" in
  --rr) cpu=""; gpu=rr_opencl; shift ;;
  --bench-rr) cpu=""; gpu=pipeline_opencl; export DRT_PIPELINE_BENCH=1 DRT_RR_COMPARE=1; shift ;;
  --bench-beam) cpu=""; gpu=pipeline_opencl; export DRT_PIPELINE_BENCH=1; shift ;;
  --rrv) cpu=candidate_cpu; gpu="$rrv"; shift ;;
  --search) cpu=search_functions; gpu="search_order_opencl search_opencl"; shift ;;
  --stream) cpu=stream_cpu; gpu=stream_opencl; shift ;;
  --cluster) cpu=cluster_cpu; gpu=cluster_opencl; shift ;;
  --bench-cluster) cpu=""; gpu=cluster_opencl; export DRT_CLUSTER_BENCH=1; shift ;;
  --src3) cpu="src3_cpu stream_cpu"; gpu="stream_opencl pipeline_opencl"; shift ;;
  --pipeline) cpu=""; gpu=pipeline_opencl; shift ;;
  --bench-pipeline) cpu=""; gpu=pipeline_opencl; export DRT_PIPELINE_BENCH=1; shift ;;
  --bench-search) cpu=""; gpu=search_opencl; export DRT_SEARCH_BENCH=1; shift ;;
  --bench-rrv) cpu=""; gpu=bitmap_opencl; export DRT_RRV_BENCH=1; shift ;;
  --cpu) gpu=""; shift ;;
  --bench) cpu=""; gpu=search_opencl; export DRT_FULL_BENCH=1; shift ;;
esac
case " $cpu $gpu " in
  *" cluster_cpu "*|*" cluster_opencl "*) sh tools/build_cluster.sh "$build" ;;
esac
for name in $cpu; do
  if [ "$name" = cluster_cpu ]; then
    "$compiler" -std=c++17 -O2 -I. tests/cluster_cpu.cpp "$build/cluster.o" "$build/hashtab.o" -o "$build/$name"
    "$build/$name"
    continue
  fi
  "$compiler" -std=c++17 -O2 -Wall -Wextra -I. "tests/$name.cpp" -o "$build/$name"
  "$build/$name"
done
build_gpu() {
  case "$(uname -s)" in
    Darwin) "$compiler" -std=c++17 -O2 -I. "tests/$name.cpp" "$@" -framework OpenCL -o "$build/$name" ;;
    *)      "$compiler" -std=c++17 -O2 -I. "tests/$name.cpp" "$@" -lOpenCL -o "$build/$name" ;;
  esac
}
for name in $gpu; do
  if [ "$name" = cluster_opencl ]; then
    build_gpu "$build/cluster.o" "$build/hashtab.o"
  else
    build_gpu
  fi
  "$build/$name" "$@"
done
