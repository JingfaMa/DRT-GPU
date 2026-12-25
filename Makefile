# Compile the teacher sources in place, with generated files under build/.
CXX ?= c++
DEVICE ?=
BUILD := build
ifeq ($(shell uname -s),Darwin)
OPENCL := -framework OpenCL
else
OPENCL := -lOpenCL
endif
HEADERS := $(wildcard *.h *.hpp host/*.h host/*.hpp gpu/*.h utils/*.h utils/*.hpp examples/*.hpp)
TEACHER := cluster.cpp utils/hashtab.c
.PHONY: all run verify cpu test cluster stress bench snapshots rr3
all: verify $(BUILD)/drt-demo
verify:
	python3 tools/upstream.py verify
$(BUILD)/drt-demo: examples/demo.cpp $(HEADERS) $(TEACHER) tools/build_cluster.sh Makefile | verify
	sh tools/build_cluster.sh "$(BUILD)"
	$(CXX) -std=c++17 -O2 -I. examples/demo.cpp $(BUILD)/cluster.o $(BUILD)/hashtab.o $(OPENCL) -o $@
run: all
	./$(BUILD)/drt-demo . "$(DEVICE)"
cpu:
	sh run_tests.sh --cpu
test:
	DRT_CLUSTER_CHECK=1 sh run_tests.sh "$(DEVICE)"
cluster:
	DRT_CLUSTER_CHECK=1 sh run_tests.sh --cluster "$(DEVICE)"
stress:
	DRT_TABLE_BYTES=8192 DRT_WORK_BYTES=16384 DRT_SEARCH_BYTES=32768 DRT_CLUSTER_CHECK=1 sh run_tests.sh --cluster "$(DEVICE)"
bench:
	sh run_tests.sh --bench-cluster "$(DEVICE)"
snapshots:
	sh tests/snapshots.sh "$(DEVICE)"
rr3: verify
	DRT_RR_QUICK=1 sh tests/bench_rr3_queues.sh "$(DEVICE)"
