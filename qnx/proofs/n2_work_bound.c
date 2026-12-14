/* N2: work bound of rg_nms_bounded() (qnx/src/rg_nms.c).
 * For every n <= N2_NMAX, every input of exactly n boxes with arbitrary float
 * bit patterns and classes, and ANY cfg (thresholds any float, K and M any
 * uint32, any work_budget), with K = min(max_candidates, 1024), M = min(max_output, K):
 *   N2a  stats.iou_ops <= rg_nms_iou_bound(max_candidates, max_output)
 *        and <= (M-1)(2K-M)/2 (header formula restated; 0 for M < 2);
 *   N2b  sharper: stats.iou_ops <= (M'-1)(2S-M')/2 with S = n_kept_topk, M' = min(M, S);
 *   N2c  work_budget > 0  =>  iou_ops <= work_budget;  truncated => budget > 0 && iou_ops == budget;
 *   N2d  rc == stats.n_out <= M;  n_kept_topk == min(n_after_threshold, K);
 *        capped == (n_after_threshold > K);
 *   N2e  heap_ops <= rg_nms_heap_bound(n_after_threshold, max_candidates).
 * -DN2_TIGHT (expected to FAIL): n = N2_NMAX, K = N2_NMAX-1, M = 3, budget 0, and
 * the claim "iou_ops never reaches rg_nms_iou_bound(K, M)"; a counterexample
 * shows the bound is reached, i.e. tight, even while top-K drops a candidate. */
#include "rg_nms.h"
#include <stdlib.h>
#include <string.h>
#ifndef N2_NMAX
#define N2_NMAX 3
#endif
uint32_t nondet_u32(void);
uint64_t nondet_u64(void);
int32_t nondet_i32(void);
static float any_float(void) { uint32_t u = nondet_u32(); float f; memcpy(&f, &u, sizeof f); return f; }
static uint64_t spec_iou(uint32_t K, uint32_t M) /* M <= K */
{
    return M < 2u ? 0u : ((uint64_t)(M - 1u) * (uint64_t)(2u * K - M)) / 2u;
}
static rg_nms_ws g_ws;

int main(void)
{
    rg_box in[N2_NMAX];
    uint32_t out[N2_NMAX + 1];
    rg_nms_cfg cv;
    rg_nms_stats st;
    uint32_t n = nondet_u32(), i, K, M;
    int32_t rc;

    __CPROVER_assume(n <= N2_NMAX);
    for (i = 0; i < N2_NMAX; i++) {
        in[i].cx = any_float(); in[i].cy = any_float(); in[i].w = any_float(); in[i].h = any_float();
        in[i].score = any_float(); in[i].cls = nondet_i32();
    }
    cv.score_thresh = any_float(); cv.iou_thresh = any_float();
    cv.max_candidates = nondet_u32(); cv.max_output = nondet_u32(); cv.work_budget = nondet_u64();
#ifdef N2_TIGHT
    __CPROVER_assume(n == N2_NMAX);
    cv.max_candidates = N2_NMAX - 1u; cv.max_output = 3u; cv.work_budget = 0u;
#endif
    K = cv.max_candidates < RG_NMS_MAX_K ? cv.max_candidates : RG_NMS_MAX_K;
    M = cv.max_output < K ? cv.max_output : K;
    /* out[] has N2_NMAX+1 >= min(M, n) + 1 entries; rc <= n is proven in N1. */
    rc = rg_nms_bounded(in, n, &cv, &g_ws, out, &st);
#ifdef N2_TIGHT
    __CPROVER_assert(st.iou_ops < rg_nms_iou_bound(cv.max_candidates, cv.max_output),
                     "N2t: (expected to fail) the IoU bound is never reached");
#else
    {
        uint32_t S = st.n_kept_topk, Ms = M < S ? M : S;
        __CPROVER_assert(st.iou_ops <= rg_nms_iou_bound(cv.max_candidates, cv.max_output), "N2a: iou_ops <= rg_nms_iou_bound(K, M)");
        __CPROVER_assert(st.iou_ops <= spec_iou(K, M), "N2a: iou_ops <= (M-1)(2K-M)/2");
        __CPROVER_assert(st.iou_ops <= spec_iou(S, Ms), "N2b: iou_ops <= (M'-1)(2S-M')/2, S = kept");
        if (cv.work_budget != 0u) __CPROVER_assert(st.iou_ops <= cv.work_budget, "N2c: iou_ops <= work_budget");
        __CPROVER_assert(!st.truncated || (cv.work_budget != 0u && st.iou_ops == cv.work_budget), "N2c: truncated => budget used exactly");
        __CPROVER_assert(rc >= 0 && (uint32_t)rc == st.n_out && st.n_out <= M, "N2d: rc == n_out <= M");
        __CPROVER_assert(st.n_kept_topk == (st.n_after_threshold < K ? st.n_after_threshold : K), "N2d: kept == min(n_after_threshold, K)");
        __CPROVER_assert(st.capped == (st.n_after_threshold > K), "N2d: capped iff n_after_threshold > K");
        __CPROVER_assert(st.heap_ops <= rg_nms_heap_bound(st.n_after_threshold, cv.max_candidates), "N2e: heap_ops <= heap bound");
    }
#endif
    return 0;
}
