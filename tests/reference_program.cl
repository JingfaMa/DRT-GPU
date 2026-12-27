/* 把正式程序与 src2 的 RR 对照实现编译到同一测试程序，便于比较两条执行路径。 */
#include "program.cl"

// Scalar src2 reference only. OpenCL C 1.2 has no typeof.
#define typeof(expr) global struct Request const *
#include "tests/reference/rr_src2.cl"
#undef typeof
#include "tests/reference/rr_rows.cl"
