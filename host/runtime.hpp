/* 选择 OpenCL GPU，创建上下文和命令队列，展开源码引用并编译程序。 */
#pragma once
#include "opencl_queue.hpp"
#include <filesystem>
#include <fstream>
#include <memory>

namespace drt_example {
  // One in-order queue per runtime. For callers that already own their
  // OpenCL context, pass an existing Queue directly to runClustered().
  class Runtime {
    struct Handles {
      cl_context context = nullptr;
      cl_command_queue commands = nullptr;
      cl_program program = nullptr;
      ~Handles() {
        if (program) clReleaseProgram(program);
        if (commands) clReleaseCommandQueue(commands);
        if (context) clReleaseContext(context);
      }
    } cl;
    cl_device_id device = nullptr;
    std::unique_ptr<Queue> queue;

    // All quoted includes in the OpenCL bundle are project-relative.
    // Build from their contents so .clh changes invalidate the driver cache.
    static std::string source(std::filesystem::path const &root,
                              std::filesystem::path const &path, unsigned depth = 0) {
      auto file = root / path;
      if (depth > 64) throw std::runtime_error("Cyclic OpenCL include at " + file.string());
      std::ifstream in(file);
      if (!in) throw std::runtime_error("Cannot read " + file.string());
      std::string text, line;
      std::string const prefix = "#include \"";
      while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.compare(0, prefix.size(), prefix) == 0 && line.back() == '"')
          text += source(root, line.substr(prefix.size(), line.size() - prefix.size() - 1), depth+1);
        else text += line + "\n";
      }
      if (in.bad()) throw std::runtime_error("Read failed for " + file.string());
      return text;
    }

    static cl_device_id select(std::string const &filter) {
      cl_uint count = 0;
      checkCL(clGetPlatformIDs(0, nullptr, &count), "clGetPlatformIDs");
      std::vector<cl_platform_id> platforms(count);
      if (count) checkCL(clGetPlatformIDs(count, platforms.data(), nullptr), "clGetPlatformIDs");
      for (auto platform : platforms) {
        cl_int rc = clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, 0, nullptr, &count);
        if (rc == CL_DEVICE_NOT_FOUND) continue;
        checkCL(rc, "clGetDeviceIDs");
        std::vector<cl_device_id> devices(count);
        checkCL(clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, count, devices.data(), nullptr),
                "clGetDeviceIDs");
        for (auto dev : devices) {
          char name[512] = {};
          checkCL(clGetDeviceInfo(dev, CL_DEVICE_NAME, sizeof(name), name, nullptr), "GPU name");
          if (std::string(name).find(filter) != std::string::npos) return dev;
        }
      }
      throw std::runtime_error("No matching OpenCL GPU found for '" + filter + "'");
    }

  public:
    explicit Runtime(std::filesystem::path const &root, std::string const &filter = {},
                     bool profile = false, std::filesystem::path const &entry = "program.cl")
        : device(select(filter)) {
      auto const text = source(root, entry);
      char const *src = text.c_str();
      cl_int rc;
      cl.context = clCreateContext(nullptr, 1, &device, nullptr, nullptr, &rc);
      checkCL(rc, "clCreateContext");
      cl.commands = clCreateCommandQueue(cl.context, device, profile ? CL_QUEUE_PROFILING_ENABLE : 0, &rc);
      checkCL(rc, "clCreateCommandQueue");
      cl.program = clCreateProgramWithSource(cl.context, 1, &src, nullptr, &rc);
      checkCL(rc, "clCreateProgramWithSource");
      rc = clBuildProgram(cl.program, 1, &device, "-cl-std=CL1.2", nullptr, nullptr);
      if (rc != CL_SUCCESS) {
        size_t n = 0;
        checkCL(clGetProgramBuildInfo(cl.program, device, CL_PROGRAM_BUILD_LOG, 0, nullptr, &n),
                "clGetProgramBuildInfo");
        std::vector<char> log(n+1);
        if (n) checkCL(clGetProgramBuildInfo(cl.program, device, CL_PROGRAM_BUILD_LOG, n,
                                            log.data(), nullptr), "clGetProgramBuildInfo");
        throw std::runtime_error("clBuildProgram " + std::to_string(rc) + "\n" + log.data());
      }
      queue = std::make_unique<Queue>(cl.context, cl.commands, cl.program);
    }
    Runtime(Runtime const &) = delete;
    Runtime &operator=(Runtime const &) = delete;
    Queue &get() { return *queue; }
    cl_device_id gpu() const { return device; }
    cl_context context() const { return cl.context; }
    cl_command_queue commands() const { return cl.commands; }
    cl_program program() const { return cl.program; }
  };
}
