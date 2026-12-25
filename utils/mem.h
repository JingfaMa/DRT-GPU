#ifndef _DRT_UTILS_MEM_H_
#define _DRT_UTILS_MEM_H_

#include <stdlib.h>

#ifdef __cplusplus
#define MALLOC(...) ::malloc(__VA_ARGS__)
#define CALLOC(...) ::calloc(__VA_ARGS__)
#define REALLOC(...) ::realloc(__VA_ARGS__)
#define FREE(...) ::free(__VA_ARGS__)
#else
#define MALLOC(...) malloc(__VA_ARGS__)
#define CALLOC(...) calloc(__VA_ARGS__)
#define REALLOC(...) realloc(__VA_ARGS__)
#define FREE(...) free(__VA_ARGS__)
#endif
#endif
