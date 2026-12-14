/* N4: bounded == reference whenever the header says so. For every n <= N4_NMAX,
 * arbitrary boxes (ALL float bit patterns, NaN included; any class) and ANY cfg
 * (any thresholds, K, M, budget), restricted to the documented precondition
 * "n_after_threshold <= K and the budget is not hit" (!capped && !truncated):
 *   rc_bounded == rc_reference, out_bounded[t] == out_reference[t] for t < rc,
 *   equal n_after_threshold / n_invalid, and iou_ops_bounded <= iou_ops_reference.
 * rg_nms_reference() calls qsort, for which CBMC 6.11 has no body; the model below
 * is an insertion sort. ref_cmp is a strict total order on entries with distinct
 * idx (NaN scores never reach it), so every correct qsort yields the same array. */
#include "rg_nms.h"
#include <stdlib.h>
#include <string.h>
#ifndef N4_NMAX
#define N4_NMAX 3
#endif
uint32_t nondet_u32(void);
uint64_t nondet_u64(void);
int32_t nondet_i32(void);
static float any_float(void) { uint32_t u = nondet_u32(); float f; memcpy(&f, &u, sizeof f); return f; }
void qsort(void *base, size_t nmemb, size_t size, int (*compar)(const void *, const void *))
{
    unsigned char *b = (unsigned char *)base, tmp[16];
    size_t i, j;
    __CPROVER_assert(size <= sizeof tmp, "qsort model: element size");
    for (i = 1; i < nmemb; i++)
        for (j = i; j > 0 && compar(b + (j - 1) * size, b + j * size) > 0; j--) {
            memcpy(tmp, b + (j - 1) * size, size); memcpy(b + (j - 1) * size, b + j * size, size); memcpy(b + j * size, tmp, size);
        }
}
static rg_nms_ws g_ws;

int main(void)
{
    rg_box in[N4_NMAX];
    uint32_t outr[N4_NMAX + 1], outb[N4_NMAX + 1];
    rg_nms_cfg cv;
    rg_nms_stats sr, sb;
    uint32_t n = nondet_u32(), i;
    int32_t rr, rb;

    __CPROVER_assume(n <= N4_NMAX);
    for (i = 0; i < N4_NMAX; i++) {
        in[i].cx = any_float(); in[i].cy = any_float(); in[i].w = any_float(); in[i].h = any_float();
        in[i].score = any_float(); in[i].cls = nondet_i32();
    }
    cv.score_thresh = any_float(); cv.iou_thresh = any_float();
    cv.max_candidates = nondet_u32(); cv.max_output = nondet_u32(); cv.work_budget = nondet_u64();
    rr = rg_nms_reference(in, n, &cv, outr, &sr);
    rb = rg_nms_bounded(in, n, &cv, &g_ws, outb, &sb);
    __CPROVER_assume(!sb.capped && !sb.truncated); /* documented precondition */
    __CPROVER_assert(rr >= 0 && rr == rb, "N4: same number of boxes");
    for (i = 0; i < (uint32_t)rb && i <= N4_NMAX; i++) __CPROVER_assert(outr[i] == outb[i], "N4: same boxes in the same order");
    __CPROVER_assert(sr.n_after_threshold == sb.n_after_threshold && sr.n_invalid == sb.n_invalid, "N4: same filter counts");
    __CPROVER_assert(sb.iou_ops <= sr.iou_ops, "N4: bounded never does more IoUs than reference");
    return 0;
}
