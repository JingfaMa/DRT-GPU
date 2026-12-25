
#ifndef _DRT_UTILS_OPENCL_H_
#define _DRT_UTILS_OPENCL_H_

#include <CL/cl.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

  extern struct { /* OpenCL hardwares */
    size_t sz; /* # of platforms */
    struct {
      cl_platform_id id;
      const char *profile;
      const char *version;
      const char *name;
      const char *vendor;
      const char *extensions;
      size_t sz; /* # of devices */
      struct {
        cl_device_id id;
        cl_uint address_bits;
        cl_bool available;
        cl_bool compiler_available;
        cl_device_fp_config double_fp_config;
        cl_bool endian_little;
        cl_bool error_correction_support;
        cl_device_exec_capabilities exec_capabilities;
        const char *extensions;
        cl_ulong global_mem_cache_size;
        cl_device_mem_cache_type global_mem_cache_type;
        cl_uint global_mem_cacheline_size;
        cl_ulong global_mem_size;
        //cl_device_fp_config half_fp_config;
        cl_bool image_support;
        size_t image2d_max_height;
        size_t image2d_max_width;
        size_t image3d_max_depth;
        size_t image3d_max_height;
        size_t image3d_max_width;
        cl_ulong local_mem_size;
        cl_device_local_mem_type local_mem_type;
        cl_uint max_clock_frequency;
        cl_uint max_compute_units;
        cl_uint max_constant_args;
        cl_ulong max_constant_buffer_size;
        cl_ulong max_mem_alloc_size;
        size_t max_parameter_size;
        cl_uint max_read_image_args;
        cl_uint max_samplers;
        size_t max_work_group_size;
        cl_uint max_work_item_dimensions;
        const size_t *max_work_item_sizes;
        cl_uint max_write_image_args;
        cl_uint mem_base_addr_align;
        cl_uint min_data_type_align_size;
        const char *name;
        cl_platform_id platform;
        cl_uint preferred_vector_width_char;
        cl_uint preferred_vector_width_short;
        cl_uint preferred_vector_width_int;
        cl_uint preferred_vector_width_long;
        cl_uint preferred_vector_width_float;
        cl_uint preferred_vector_width_double;
        const char *profile;
        size_t profiling_timer_resolution;
        cl_command_queue_properties queue_properties;
        cl_device_fp_config single_fp_config;
        cl_device_type type;
        const char *vendor;
        cl_uint vendor_id;
        const char *version;
        const char *driver_version;
      } *devices;
    } *platforms;
  } opencl_hardware;

  void contextCallback(const char *errinfo, const void *private_info, size_t cb, void *user_data);
  void programCallback(cl_program prog, void *user_data);

#ifdef __cplusplus
}
#endif
#endif /* _DRT_UTILS_OPENCL_H_ */
