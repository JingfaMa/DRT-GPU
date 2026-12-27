/* 为测试选择 GPU、加载指定 OpenCL 程序，统一处理设备信息、错误和计时选项。 */
#pragma once
#include "host/runtime.hpp"
#include <cassert>
#include <cstdio>
#include <cstdlib>

using namespace drt_example;
#define CL_CHECK(op) checkCL((op), #op)
inline void require(cl_int rc, char const *where) { checkCL(rc, where); }

template<class Test>
int withGPU(int argc, char **argv, const char *path, Test test, bool profile) {
  try {
    Runtime runtime(".", argc > 1 ? argv[1] : "", profile, path);
    auto dev = runtime.gpu();
    cl_device_type type = 0;
    CL_CHECK(clGetDeviceInfo(dev, CL_DEVICE_TYPE, sizeof(type), &type, nullptr));
    if (!(type & CL_DEVICE_TYPE_GPU)) return 2;
    for (auto key : {CL_DEVICE_NAME, CL_DEVICE_VENDOR, CL_DEVICE_VERSION, CL_DRIVER_VERSION}) {
      char val[1024] = {};
      CL_CHECK(clGetDeviceInfo(dev, key, sizeof(val), val, nullptr));
      std::printf("%s: %s\n", key==CL_DEVICE_NAME?"GPU":key==CL_DEVICE_VENDOR?"Vendor":
                  key==CL_DEVICE_VERSION?"OpenCL":"Driver", val);
    }
    std::puts("Device type from clGetDeviceInfo: CL_DEVICE_TYPE_GPU");
    test(runtime);
    return 0;
  } catch (std::exception const &ex) {
    std::fprintf(stderr, "FAIL %s\n", ex.what());
    return 2;
  }
}
template<class Test>
int testGPUDevice(int argc, char **argv, const char *path, Test test, bool profile=false) {
  return withGPU(argc, argv, path, [&](Runtime &r) {
    test(r.context(), r.commands(), r.program(), r.gpu());
  }, profile);
}
template<class Test>
int testGPU(int argc, char **argv, const char *path, Test test, bool profile=false) {
  return withGPU(argc, argv, path, [&](Runtime &r) { test(r.get()); }, profile);
}
