/* 为 OpenCL C 与主机 C++ 提供位宽一致的基础类型，供紧凑结构共享。 */
#ifndef _DRT_UTILS_TYPES_H_
#define _DRT_UTILS_TYPES_H_

#ifdef __OPENCL_C_VERSION__
  /* OpenCL C supplies fixed-width scalar types without host headers. */
  typedef char i8;
  typedef short i16;
  typedef int i32;
  typedef long i64;

  typedef uchar u8;
  typedef ushort u16;
  typedef uint u32;
  typedef ulong u64;

  typedef float f32;
#if defined(cl_khr_fp64)
#pragma OPENCL EXTENSION cl_khr_fp64 : enable
#endif
#if defined(cl_khr_fp64) || defined(__opencl_c_fp64)
  typedef double f64;
#endif
#else
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

  typedef int8_t i8;
  typedef int16_t i16;
  typedef int32_t i32;
  typedef int64_t i64;

  typedef uint8_t u8;
  typedef uint16_t u16;
  typedef uint32_t u32;
  typedef uint64_t u64;

  typedef float f32;
  typedef double f64;

  //typedef __int128_t i128;
  //typedef __uint128_t u128;

#ifdef __cplusplus
}
#endif
#endif /* __OPENCL_C_VERSION__ */
#endif
