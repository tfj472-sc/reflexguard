/* N6: anytime behaviour of the work budget. For every n <= N6_NMAX, arbitrary boxes,
 * ANY cfg, and ANY budget B > 0, comparing a run with work_budget = B against the
 * same input with work_budget = 0 (structural bound only):
 *   N6a  the budgeted output is a prefix of the unbudgeted output;
 *   N6b  truncated <=> unbudgeted iou_ops > B;  truncated => iou_ops == B;
 *        not truncated => identical output and iou_ops;
 *   N6c  if the unbudgeted run emits >= 1 box, so does the budgeted one (the best box). */
#include "rg_nms.h"
#include <string.h>
#ifndef N6_NMAX
#define N6_NMAX 3
#endif
uint32_t nondet_u32(void);
uint64_t nondet_u64(void);
int32_t nondet_i32(void);
static float any_float(void) { uint32_t u = nondet_u32(); float f; memcpy(&f, &u, sizeof f); return f; }
static rg_nms_ws g_ws0, g_wsB;

int main(void)
{
    rg_box in[N6_NMAX];
    uint32_t o0[N6_NMAX + 1], oB[N6_NMAX + 1];
    rg_nms_cfg c0, cB;
    rg_nms_stats s0, sB;
    uint32_t n = nondet_u32(), i;
    int32_t r0, rB;

    __CPROVER_assume(n <= N6_NMAX);
    for (i = 0; i < N6_NMAX; i++) {
        in[i].cx = any_float(); in[i].cy = any_float(); in[i].w = any_float(); in[i].h = any_float();
        in[i].score = any_float(); in[i].cls = nondet_i32();
    }
    c0.score_thresh = any_float(); c0.iou_thresh = any_float();
    c0.max_candidates = nondet_u32(); c0.max_output = nondet_u32(); c0.work_budget = 0u;
    cB = c0; cB.work_budget = nondet_u64();
    __CPROVER_assume(cB.work_budget > 0u);
    r0 = rg_nms_bounded(in, n, &c0, &g_ws0, o0, &s0);
    rB = rg_nms_bounded(in, n, &cB, &g_wsB, oB, &sB);
    __CPROVER_assert(r0 >= 0 && rB >= 0 && rB <= r0, "N6a: budgeted output not longer");
    for (i = 0; i < (uint32_t)rB && i <= N6_NMAX; i++) __CPROVER_assert(oB[i] == o0[i], "N6a: budgeted output is a prefix");
    __CPROVER_assert(sB.truncated == (s0.iou_ops > cB.work_budget), "N6b: truncated iff unbudgeted run needs more than B");
    if (sB.truncated) __CPROVER_assert(sB.iou_ops == cB.work_budget, "N6b: truncated run uses exactly B");
    else __CPROVER_assert(rB == r0 && sB.iou_ops == s0.iou_ops, "N6b: untruncated run is identical");
    if (r0 >= 1) __CPROVER_assert(rB >= 1, "N6c: the best box survives any budget");
    return 0;
}
