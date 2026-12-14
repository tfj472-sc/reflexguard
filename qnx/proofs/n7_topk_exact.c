/* N7: top-K selection + sort are exact. With pairwise different classes nothing can
 * be suppressed and no IoU is computed, so the output must be exactly the
 * min(M, #candidates) best candidates in the header's total order.
 * For every n <= N7_NMAX, arbitrary floats, class_i = i, ANY cfg:
 *   rc == min(M, #candidates)   and   out[t] is the candidate of rank t
 *   (exactly t candidates rank above it), for every t < rc.
 * This exercises heap insert, heap replace-root (n > K), and the in-place heap sort. */
#include "rg_nms.h"
#include <string.h>
#ifndef N7_NMAX
#define N7_NMAX 4
#endif
uint32_t nondet_u32(void);
uint64_t nondet_u64(void);
static float any_float(void) { uint32_t u = nondet_u32(); float f; memcpy(&f, &u, sizeof f); return f; }
static int bits_finite(float f) { uint32_t u; memcpy(&u, &f, sizeof u); return ((u >> 23) & 0xffu) != 0xffu; }
static int spec_valid(const rg_box *b)
{
    float x1, x2, y1, y2;
    if (!bits_finite(b->cx) || !bits_finite(b->cy) || !bits_finite(b->w) || !bits_finite(b->h)) return 0;
    if (!(b->w > 0.0f) || !(b->h > 0.0f)) return 0;
    x1 = b->cx - 0.5f * b->w; x2 = b->cx + 0.5f * b->w;
    y1 = b->cy - 0.5f * b->h; y2 = b->cy + 0.5f * b->h;
    if (!bits_finite(x1) || !bits_finite(x2) || !bits_finite(y1) || !bits_finite(y2)) return 0;
    return bits_finite(b->w * b->h);
}
static int spec_better(const rg_box *in, uint32_t a, uint32_t b)
{
    return in[a].score > in[b].score || (in[a].score == in[b].score && a < b);
}
static rg_nms_ws g_ws;

int main(void)
{
    rg_box in[N7_NMAX];
    uint32_t out[N7_NMAX + 1];
    int cand[N7_NMAX];
    rg_nms_cfg cv;
    rg_nms_stats st;
    uint32_t n = nondet_u32(), i, j, t, K, M, ncand = 0;
    int32_t rc;

    __CPROVER_assume(n <= N7_NMAX);
    for (i = 0; i < N7_NMAX; i++) {
        in[i].cx = any_float(); in[i].cy = any_float(); in[i].w = any_float(); in[i].h = any_float();
        in[i].score = any_float(); in[i].cls = (int32_t)i;
    }
    cv.score_thresh = any_float(); cv.iou_thresh = any_float();
    cv.max_candidates = nondet_u32(); cv.max_output = nondet_u32(); cv.work_budget = nondet_u64();
    K = cv.max_candidates < RG_NMS_MAX_K ? cv.max_candidates : RG_NMS_MAX_K;
    M = cv.max_output < K ? cv.max_output : K;
    rc = rg_nms_bounded(in, n, &cv, &g_ws, out, &st);
    for (i = 0; i < n; i++) { cand[i] = in[i].score >= cv.score_thresh && spec_valid(&in[i]); ncand += (uint32_t)cand[i]; }
    __CPROVER_assert(rc == (int32_t)(M < ncand ? M : ncand), "N7: rc == min(M, #candidates)");
    for (t = 0; t < (uint32_t)rc && t <= N7_NMAX; t++) {
        uint32_t o = out[t], above = 0;
        if (o >= n) { __CPROVER_assert(0, "N7: out index < n"); break; }
        __CPROVER_assert(cand[o], "N7: out[t] is a candidate");
        for (j = 0; j < n; j++) if (cand[j] && spec_better(in, j, o)) above++;
        __CPROVER_assert(above == t, "N7: out[t] has rank exactly t");
    }
    return 0;
}
