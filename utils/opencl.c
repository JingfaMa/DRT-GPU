
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include "mem.h"
#include "opencl.h"
#include "utils.h"

static cl_int detect_device(cl_device_id *id, typeof(opencl_hardware.platforms->devices) d) {
  cl_int status;
  cl_uint address_bits;
  status = clGetDeviceInfo(*id, CL_DEVICE_ADDRESS_BITS, sizeof(cl_uint), &address_bits, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_bool available;
  status = clGetDeviceInfo(*id, CL_DEVICE_AVAILABLE, sizeof(cl_bool), &available, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_bool compiler_available;
  status = clGetDeviceInfo(*id, CL_DEVICE_COMPILER_AVAILABLE, sizeof(cl_bool), &compiler_available, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_device_fp_config double_fp_config;
  status = clGetDeviceInfo(*id, CL_DEVICE_DOUBLE_FP_CONFIG, sizeof(cl_device_fp_config), &double_fp_config, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_bool endian_little;
  status = clGetDeviceInfo(*id, CL_DEVICE_ENDIAN_LITTLE, sizeof(cl_bool), &endian_little, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_bool error_correction_support;
  status = clGetDeviceInfo(*id, CL_DEVICE_ERROR_CORRECTION_SUPPORT, sizeof(cl_bool), &error_correction_support, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_device_exec_capabilities exec_capabilities;
  status = clGetDeviceInfo(*id, CL_DEVICE_EXECUTION_CAPABILITIES, sizeof(cl_device_exec_capabilities), &exec_capabilities, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_ulong global_mem_cache_size;
  status = clGetDeviceInfo(*id, CL_DEVICE_GLOBAL_MEM_CACHE_SIZE, sizeof(cl_ulong), &global_mem_cache_size, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_device_mem_cache_type global_mem_cache_type;
  status = clGetDeviceInfo(*id, CL_DEVICE_GLOBAL_MEM_CACHE_TYPE, sizeof(cl_device_mem_cache_type), &global_mem_cache_type, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint global_mem_cacheline_size;
  status = clGetDeviceInfo(*id, CL_DEVICE_GLOBAL_MEM_CACHELINE_SIZE, sizeof(cl_uint), &global_mem_cacheline_size, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_ulong global_mem_size;
  status = clGetDeviceInfo(*id, CL_DEVICE_GLOBAL_MEM_SIZE, sizeof(cl_ulong), &global_mem_size, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  //cl_device_fp_config half_fp_config;
  //status = clGetDeviceInfo(*id, CL_DEVICE_HALF_FP_CONFIG, sizeof(cl_device_fp_config), &half_fp_config, NULL);
  //if (unlikely(status != CL_SUCCESS))
  //  return status;

  cl_bool image_support;
  status = clGetDeviceInfo(*id, CL_DEVICE_IMAGE_SUPPORT, sizeof(cl_bool), &image_support, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  size_t image2d_max_height;
  status = clGetDeviceInfo(*id, CL_DEVICE_IMAGE2D_MAX_HEIGHT, sizeof(size_t), &image2d_max_height, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  size_t image2d_max_width;
  status = clGetDeviceInfo(*id, CL_DEVICE_IMAGE2D_MAX_WIDTH, sizeof(size_t), &image2d_max_width, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  size_t image3d_max_depth;
  status = clGetDeviceInfo(*id, CL_DEVICE_IMAGE3D_MAX_DEPTH, sizeof(size_t), &image3d_max_depth, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  size_t image3d_max_height;
  status = clGetDeviceInfo(*id, CL_DEVICE_IMAGE3D_MAX_HEIGHT, sizeof(size_t), &image3d_max_height, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  size_t image3d_max_width;
  status = clGetDeviceInfo(*id, CL_DEVICE_IMAGE3D_MAX_WIDTH, sizeof(size_t), &image3d_max_width, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_ulong local_mem_size;
  status = clGetDeviceInfo(*id, CL_DEVICE_LOCAL_MEM_SIZE, sizeof(cl_ulong), &local_mem_size, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_device_local_mem_type local_mem_type;
  status = clGetDeviceInfo(*id, CL_DEVICE_LOCAL_MEM_TYPE, sizeof(cl_device_local_mem_type), &local_mem_type, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint max_clock_frequency;
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_CLOCK_FREQUENCY, sizeof(cl_uint), &max_clock_frequency, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint max_compute_units;
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_COMPUTE_UNITS, sizeof(cl_uint), &max_compute_units, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint max_constant_args;
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_CONSTANT_ARGS, sizeof(cl_uint), &max_constant_args, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_ulong max_constant_buffer_size;
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_CONSTANT_BUFFER_SIZE, sizeof(cl_ulong), &max_constant_buffer_size, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_ulong max_mem_alloc_size;
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_MEM_ALLOC_SIZE, sizeof(cl_ulong), &max_mem_alloc_size, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  size_t max_parameter_size;
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_PARAMETER_SIZE, sizeof(size_t), &max_parameter_size, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint max_read_image_args;
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_READ_IMAGE_ARGS, sizeof(cl_uint), &max_read_image_args, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint max_samplers;
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_SAMPLERS, sizeof(cl_uint), &max_samplers, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  size_t max_work_group_size;
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_WORK_GROUP_SIZE, sizeof(size_t), &max_work_group_size, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint max_work_item_dimensions;
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_WORK_ITEM_DIMENSIONS, sizeof(cl_uint), &max_work_item_dimensions, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint max_write_image_args;
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_WRITE_IMAGE_ARGS, sizeof(cl_uint), &max_write_image_args, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint mem_base_addr_align;
  status = clGetDeviceInfo(*id, CL_DEVICE_MEM_BASE_ADDR_ALIGN, sizeof(cl_uint), &mem_base_addr_align, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint min_data_type_align_size;
  status = clGetDeviceInfo(*id, CL_DEVICE_MIN_DATA_TYPE_ALIGN_SIZE, sizeof(cl_uint), &min_data_type_align_size, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_platform_id platform;
  status = clGetDeviceInfo(*id, CL_DEVICE_PLATFORM, sizeof(cl_platform_id), &platform, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint preferred_vector_width_char;
  status = clGetDeviceInfo(*id, CL_DEVICE_PREFERRED_VECTOR_WIDTH_CHAR, sizeof(cl_uint), &preferred_vector_width_char, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint preferred_vector_width_short;
  status = clGetDeviceInfo(*id, CL_DEVICE_PREFERRED_VECTOR_WIDTH_SHORT, sizeof(cl_uint), &preferred_vector_width_short, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint preferred_vector_width_int;
  status = clGetDeviceInfo(*id, CL_DEVICE_PREFERRED_VECTOR_WIDTH_INT, sizeof(cl_uint), &preferred_vector_width_int, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint preferred_vector_width_long;
  status = clGetDeviceInfo(*id, CL_DEVICE_PREFERRED_VECTOR_WIDTH_LONG, sizeof(cl_uint), &preferred_vector_width_long, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint preferred_vector_width_float;
  status = clGetDeviceInfo(*id, CL_DEVICE_PREFERRED_VECTOR_WIDTH_FLOAT, sizeof(cl_uint), &preferred_vector_width_float, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint preferred_vector_width_double;
  status = clGetDeviceInfo(*id, CL_DEVICE_PREFERRED_VECTOR_WIDTH_DOUBLE, sizeof(cl_uint), &preferred_vector_width_double, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  size_t profiling_timer_resolution;
  status = clGetDeviceInfo(*id, CL_DEVICE_PROFILING_TIMER_RESOLUTION, sizeof(size_t), &profiling_timer_resolution, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_command_queue_properties queue_properties;
  status = clGetDeviceInfo(*id, CL_DEVICE_QUEUE_PROPERTIES, sizeof(cl_command_queue_properties), &queue_properties, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_device_fp_config single_fp_config;
  status = clGetDeviceInfo(*id, CL_DEVICE_SINGLE_FP_CONFIG, sizeof(cl_device_fp_config), &single_fp_config, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_device_type type;
  status = clGetDeviceInfo(*id, CL_DEVICE_TYPE, sizeof(cl_device_type), &type, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  cl_uint vendor_id;
  status = clGetDeviceInfo(*id, CL_DEVICE_VENDOR_ID, sizeof(cl_uint), &vendor_id, NULL);
  if (unlikely(status != CL_SUCCESS))
    return status;

  char *extensions = NULL;
  size_t *max_work_item_sizes = NULL;
  char *name = NULL;
  char *profile = NULL;
  char *vendor = NULL;
  char *version = NULL;
  char *driver_version = NULL;

  if (0) { err:
    FREE(extensions);
    FREE(max_work_item_sizes);
    FREE(name);
    FREE(profile);
    FREE(vendor);
    FREE(version);
    FREE(driver_version);
    return status;
  }

  size_t sz;
  status = clGetDeviceInfo(*id, CL_DEVICE_EXTENSIONS, 0, NULL, &sz);
  if (unlikely(status != CL_SUCCESS))
    goto err;
  extensions = MALLOC(sz);
  status = clGetDeviceInfo(*id, CL_DEVICE_EXTENSIONS, sz, extensions, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  sz = sizeof(size_t) * max_work_item_dimensions;
  max_work_item_sizes = MALLOC(sz);
  status = clGetDeviceInfo(*id, CL_DEVICE_MAX_WORK_ITEM_SIZES, sz, max_work_item_sizes, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  status = clGetDeviceInfo(*id, CL_DEVICE_NAME, 0, NULL, &sz);
  if (unlikely(status != CL_SUCCESS))
    goto err;
  name = MALLOC(sz);
  status = clGetDeviceInfo(*id, CL_DEVICE_NAME, sz, name, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  status = clGetDeviceInfo(*id, CL_DEVICE_PROFILE, 0, NULL, &sz);
  if (unlikely(status != CL_SUCCESS))
    goto err;
  profile = MALLOC(sz);
  status = clGetDeviceInfo(*id, CL_DEVICE_PROFILE, sz, profile, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  status = clGetDeviceInfo(*id, CL_DEVICE_VENDOR, 0, NULL, &sz);
  if (unlikely(status != CL_SUCCESS))
    goto err;
  vendor = MALLOC(sz);
  status = clGetDeviceInfo(*id, CL_DEVICE_VENDOR, sz, vendor, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  status = clGetDeviceInfo(*id, CL_DEVICE_VERSION, 0, NULL, &sz);
  if (unlikely(status != CL_SUCCESS))
    goto err;
  version = MALLOC(sz);
  status = clGetDeviceInfo(*id, CL_DEVICE_VERSION, sz, version, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  status = clGetDeviceInfo(*id, CL_DRIVER_VERSION, 0, NULL, &sz);
  if (unlikely(status != CL_SUCCESS))
    goto err;
  driver_version = MALLOC(sz);
  status = clGetDeviceInfo(*id, CL_DRIVER_VERSION, sz, driver_version, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  d->id = *id;
  d->address_bits = address_bits;
  d->available = available;
  d->compiler_available = compiler_available;
  d->double_fp_config = double_fp_config;
  d->endian_little = endian_little;
  d->error_correction_support = error_correction_support;
  d->exec_capabilities = exec_capabilities;
  d->extensions = extensions;
  d->global_mem_cache_size = global_mem_cache_size;
  d->global_mem_cache_type = global_mem_cache_type;
  d->global_mem_cacheline_size = global_mem_cacheline_size;
  d->global_mem_size = global_mem_size;
  //d->half_fp_config = half_fp_config;
  d->image_support = image_support;
  d->image2d_max_height = image2d_max_height;
  d->image2d_max_width = image2d_max_width;
  d->image3d_max_depth = image3d_max_depth;
  d->image3d_max_height = image3d_max_height;
  d->image3d_max_width = image3d_max_width;
  d->local_mem_size = local_mem_size;
  d->local_mem_type = local_mem_type;
  d->max_clock_frequency = max_clock_frequency;
  d->max_compute_units = max_compute_units;
  d->max_constant_args = max_constant_args;
  d->max_constant_buffer_size = max_constant_buffer_size;
  d->max_mem_alloc_size = max_mem_alloc_size;
  d->max_parameter_size = max_parameter_size;
  d->max_read_image_args = max_read_image_args;
  d->max_samplers = max_samplers;
  d->max_work_group_size = max_work_group_size;
  d->max_work_item_dimensions = max_work_item_dimensions;
  d->max_work_item_sizes = max_work_item_sizes;
  d->max_write_image_args = max_write_image_args;
  d->mem_base_addr_align = mem_base_addr_align;
  d->min_data_type_align_size = min_data_type_align_size;
  d->name = name;
  d->platform = platform;
  d->preferred_vector_width_char = preferred_vector_width_char;
  d->preferred_vector_width_short = preferred_vector_width_short;
  d->preferred_vector_width_int = preferred_vector_width_int;
  d->preferred_vector_width_long = preferred_vector_width_long;
  d->preferred_vector_width_float = preferred_vector_width_float;
  d->preferred_vector_width_double = preferred_vector_width_double;
  d->profile = profile;
  d->profiling_timer_resolution = profiling_timer_resolution;
  d->queue_properties = queue_properties;
  d->single_fp_config = single_fp_config;
  d->type = type;
  d->vendor = vendor;
  d->vendor_id = vendor_id;
  d->version = version;
  d->driver_version = driver_version;

  return CL_SUCCESS;
}

static cl_int detect_platform(cl_platform_id *id, typeof(opencl_hardware.platforms) p) {
  cl_int status;

  {
    cl_uint sz;
    status = clGetDeviceIDs(*id, CL_DEVICE_TYPE_ALL, 0, NULL, &sz);
    if (unlikely(status != CL_SUCCESS))
      return status;

    cl_device_id *ids = CALLOC(sz, sizeof(cl_device_id));
    if (unlikely(ids == NULL))
      return errno;

    status = clGetDeviceIDs(*id, CL_DEVICE_TYPE_ALL, sz, ids, NULL);
    if (status != CL_SUCCESS) {
      FREE(ids);
      return status;
    }

    p->devices = CALLOC(sz, sizeof(*opencl_hardware.platforms->devices));
    if (unlikely(p->devices == NULL)) {
      FREE(ids);
      return errno;
    }

    for (cl_uint i = 0; i < sz; ++ i) {
      status = detect_device(ids + i, p->devices + i);
      if (status != CL_SUCCESS)
        return status;
    }

    p->sz = sz;
  }

  char *profile = NULL;
  char *version = NULL;
  char *name = NULL;
  char *vendor = NULL;
  char *extensions = NULL;

  if (0) { err:
    FREE(profile);
    FREE(version);
    FREE(name);
    FREE(vendor);
    FREE(extensions);
    return status;
  }

  size_t sz;
  status = clGetPlatformInfo(*id, CL_PLATFORM_PROFILE, 0, NULL, &sz);
  if (unlikely(status != CL_SUCCESS))
    goto err;
  profile = MALLOC(sz);
  status = clGetPlatformInfo(*id, CL_PLATFORM_PROFILE, sz, profile, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  status = clGetPlatformInfo(*id, CL_PLATFORM_VERSION, 0, NULL, &sz);
  if (unlikely(status != CL_SUCCESS))
    goto err;
  version = MALLOC(sz);
  status = clGetPlatformInfo(*id, CL_PLATFORM_VERSION, sz, version, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  status = clGetPlatformInfo(*id, CL_PLATFORM_NAME, 0, NULL, &sz);
  if (unlikely(status != CL_SUCCESS))
    goto err;
  name = MALLOC(sz);
  status = clGetPlatformInfo(*id, CL_PLATFORM_NAME, sz, name, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  status = clGetPlatformInfo(*id, CL_PLATFORM_VENDOR, 0, NULL, &sz);
  if (unlikely(status != CL_SUCCESS))
    goto err;
  vendor = MALLOC(sz);
  status = clGetPlatformInfo(*id, CL_PLATFORM_VENDOR, sz, vendor, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  status = clGetPlatformInfo(*id, CL_PLATFORM_EXTENSIONS, 0, NULL, &sz);
  if (unlikely(status != CL_SUCCESS))
    goto err;
  extensions = MALLOC(sz);
  status = clGetPlatformInfo(*id, CL_PLATFORM_EXTENSIONS, sz, extensions, NULL);
  if (unlikely(status != CL_SUCCESS))
    goto err;

  p->id = *id;
  p->profile = profile;
  p->version = version;
  p->name = name;
  p->vendor = vendor;
  p->extensions = extensions;

  return CL_SUCCESS;
}

typeof(opencl_hardware) opencl_hardware = {
  .sz = 0,
  .platforms = NULL,
};

static __attribute__ ((destructor)) void destruct() {
  if (unlikely(opencl_hardware.sz == 0))
    return;
  for (typeof(opencl_hardware.sz) i = 0; i < opencl_hardware.sz; ++ i) {
    typeof(opencl_hardware.platforms) p = &opencl_hardware.platforms[i];
    if (unlikely(p->sz == 0))
      continue;
    for (typeof(p->sz) j = 0; j < p->sz; ++ j) {
      typeof(opencl_hardware.platforms->devices) d = p->devices + j;
      FREE((char *) d->extensions);
      FREE((size_t *) d->max_work_item_sizes);
      FREE((char *) d->name);
      FREE((char *) d->profile);
      FREE((char *) d->vendor);
      FREE((char *) d->version);
      FREE((char *) d->driver_version);
    }
    FREE((char *) p->profile);
    FREE((char *) p->version);
    FREE((char *) p->name);
    FREE((char *) p->vendor);
    FREE((char *) p->extensions);
    FREE(p->devices);
  }
  FREE(opencl_hardware.platforms);
  opencl_hardware.sz = 0;
  opencl_hardware.platforms = NULL;
}

static __attribute__ ((constructor)) void construct() {
  cl_uint sz;
  if (unlikely(clGetPlatformIDs(0, NULL, &sz) != CL_SUCCESS)) {
    fprintf(stderr, "OpenCL detection failure\n");
    exit(0);
  }

  cl_platform_id *ids = CALLOC(sz, sizeof(cl_platform_id));
  if (unlikely(ids == NULL)) {
    fprintf(stderr, "OpenCL detection failure\n");
    exit(0);
  }

  if (clGetPlatformIDs(sz, ids, NULL) != CL_SUCCESS) {
    FREE(ids);
    fprintf(stderr, "OpenCL detection failure\n");
    exit(0);
  }

  typeof(opencl_hardware.platforms) p = CALLOC(sz, sizeof(typeof(*opencl_hardware.platforms)));
  if (unlikely(p == NULL)) {
    FREE(ids);
    fprintf(stderr, "OpenCL detection failure\n");
    exit(0);
  }

  opencl_hardware.sz = sz;
  opencl_hardware.platforms = p;

  for (typeof(sz) i = 0; i < sz; ++ i) {
    if (detect_platform(ids + i, p + i)) {
      destroy();
      fprintf(stderr, "OpenCL detection failure\n");
      exit(0);
    }
  }
}

void
contextCallback
(const char *errinfo, const void *private_info, size_t cb, void *user_data)
{
  fprintf(stderr, "%s\n", errinfo);
}

void programCallback(cl_program prog, void *user_data) {
  cl_int status;

  cl_uint num_devices;
  status = clGetProgramInfo(prog, CL_PROGRAM_NUM_DEVICES, sizeof(cl_uint), &num_devices, NULL);
  if (unlikely(status != CL_SUCCESS)) {
    fprintf(stderr, "build program: fetch number of devices failure\n");
    return;
  }

  size_t sz;
  cl_device_id IDs[8], *ids = &IDs[0];

  status = clGetProgramInfo(prog, CL_PROGRAM_DEVICES, sizeof(IDs), ids, &sz);
  if (unlikely(status != CL_SUCCESS)) {
    fprintf(stderr, "build program: fetch device IDs failure\n");
    return;
  }

  if (sz > sizeof(IDs)) {
    ids = MALLOC(sz);
    if (unlikely(ids == NULL)) {
      fprintf(stderr, "build program: memory allocation failure\n");
      return;
    }
    status = clGetProgramInfo(prog, CL_PROGRAM_DEVICES, sz, ids, NULL);
    if (unlikely(status != CL_SUCCESS)) {
      fprintf(stderr, "build program: fetch device IDs failure\n");
      FREE(ids);
      return;
    }
  }

  char STR[4096], *str = STR;
  size_t len = sizeof(STR);

  for (u32 i = (sz /= sizeof(cl_device_id)); i < sz; ++ i) {
    cl_build_status status;
    if (clGetProgramBuildInfo(prog, ids[i], CL_PROGRAM_BUILD_STATUS, sizeof(cl_build_status), &status, NULL) != CL_SUCCESS)
      break;
    switch (status) {
    case CL_BUILD_ERROR:
      fprintf(stderr, "%i. failure\n", 1 + i);
      break;
    case CL_BUILD_SUCCESS:
      fprintf(stderr, "%i. success\n", 1 + i);
      break;
    case CL_BUILD_IN_PROGRESS:
      fprintf(stderr, "%i. in progress\n", 1 + i);
      break;
    default: /* CL_BUILD_NONE */
      fprintf(stderr, "%i. none\n", 1 + i);
      return;
    }

    size_t j;
    if (clGetProgramBuildInfo(prog, ids[i], CL_PROGRAM_BUILD_OPTIONS, 0, NULL, &j) != CL_SUCCESS)
      break;
    if (unlikely(j > len)) {
      str = REALLOC(str == STR ? NULL : str, j);
      len = j;
    }
    if (clGetProgramBuildInfo(prog, ids[i], CL_PROGRAM_BUILD_OPTIONS, j, str, NULL) != CL_SUCCESS)
      break;
    fprintf(stderr, " option: %s\n", str);

    if (clGetProgramBuildInfo(prog, ids[i], CL_PROGRAM_BUILD_LOG, 0, NULL, &j) != CL_SUCCESS)
      break;
    if (unlikely(j > len)) {
      str = REALLOC(str == STR ? NULL : str, j);
      len = j;
    }
    if (clGetProgramBuildInfo(prog, ids[i], CL_PROGRAM_BUILD_LOG, j, str, NULL) != CL_SUCCESS)
      break;
    fprintf(stderr, "%s", str);
  }

  if (unlikely(ids != &IDs[0]))
    FREE(ids);
  if (unlikely(str != STR))
    FREE(str);
}
