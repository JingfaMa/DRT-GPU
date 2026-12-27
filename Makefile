# 编译聚类模块，主机调度通过 drt.hpp 接入，OpenCL 源码在运行时编译。
BUILD := build
OBJECTS := $(BUILD)/cluster.o $(BUILD)/hashtab.o

.PHONY: all
all: $(BUILD)/libdrt-cluster.a

$(BUILD)/libdrt-cluster.a: $(OBJECTS)
	$(AR) rcs $@ $^

$(BUILD):
	mkdir -p $@

$(BUILD)/cluster.o: core/cluster.cpp Makefile | $(BUILD)
	$(CXX) -O2 $(CPPFLAGS) $(CXXFLAGS) -std=gnu++17 -Wno-deprecated-declarations -I. -MMD -MP \
		-include host/cluster_compat.hpp -c $< -o $@

# VALGRIND 选择哈希函数的边界安全读取实现。
$(BUILD)/hashtab.o: utils/hashtab.c Makefile | $(BUILD)
	$(CC) -O2 $(CPPFLAGS) $(CFLAGS) -std=gnu11 -I. -MMD -MP -DVALGRIND \
		-include host/cluster_platform.h -c $< -o $@

-include $(OBJECTS:.o=.d)
