/* 在 ARM64 上编译聚类模块与哈希表时，处理工具头文件中的 x86 平台限定。 */
#ifndef DRT_CLUSTER_PLATFORM_H
#define DRT_CLUSTER_PLATFORM_H
/* Only used while compiling the two upstream translation units on
 * ARM64. utils.h checks for x86 to define cpu_pause, which is unused
 * by clustering. Load system headers for the real target FIRST, keep
 * the compatibility define local to utils.h and discard the assembly. */
#if defined(__aarch64__) && !defined(__x86_64__)
#include <stdbool.h>
#include <string.h>
#include "utils/types.h"
#define __x86_64__ 1
#include "utils/utils.h"
#undef __x86_64__
#undef cpu_pause
#endif
#endif
