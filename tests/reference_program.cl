#include "program.cl"

// Scalar src2 reference only. OpenCL C 1.2 has no typeof.
#define typeof(expr) global struct Request const *
#include "tests/reference/rr_src2.cl"
#undef typeof
#include "tests/reference/rr_rows.cl"
