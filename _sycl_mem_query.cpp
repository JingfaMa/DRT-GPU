#include <sycl/sycl.hpp>
#include <iostream>
int main(){
  sycl::queue q{sycl::gpu_selector_v};
  auto d = q.get_device();
  std::cout << "name=" << d.get_info<sycl::info::device::name>() << "\n";
  std::cout << "backend=" << (q.get_backend()==sycl::backend::ext_oneapi_level_zero?"level_zero":(q.get_backend()==sycl::backend::opencl?"opencl":"other")) << "\n";
  std::cout << "global_mem_size=" << d.get_info<sycl::info::device::global_mem_size>() << "\n";
  std::cout << "max_mem_alloc_size=" << d.get_info<sycl::info::device::max_mem_alloc_size>() << "\n";
  std::cout << "local_mem_size=" << d.get_info<sycl::info::device::local_mem_size>() << "\n";
  std::cout << "max_compute_units=" << d.get_info<sycl::info::device::max_compute_units>() << "\n";
  return 0;
}
