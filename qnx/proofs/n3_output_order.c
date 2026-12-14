/* N3: the output of rg_nms_bounded() is a well-formed, best-first subset of the input.
 * For every n <= N3_NMAX, arbitrary boxes (all float bit patterns, any class) and
 * ANY cfg, with K = min(max_candidates, 1024), M = min(max_output, K), and
 * "candidate j" meaning score_j >= score_thresh and box j valid (spec_valid below:
 * finite cx,cy,w,h by bit pattern, w > 0, h > 0, finite corners, finite w*h):
 *   N3a  every out[t] (t < rc) is an index < n of a candidate;
 *   N3b  out[t-1] ranks strictly above out[t] in the header's total order
 *        (higher score, ties by lower index): no duplicates, scores non-increasing;
 *   N3c  every out[t] is among the K best candidates (fewer than K candidates rank above it);
 *   N3d  if there is at least one candidate and M >= 1, then rc >= 1 and out[0] is the
 *        best candidate, whatever the work budget. */
#include "rg_nms.h"
#include <string.h>
#ifndef N3_NMAX
#define N3_NMAX 3
#endif
uint32_t nondet_u32(void);
uint64_t nondet_u64(void);
int32_t nondet_i32(void);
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
    rg_box in[N3_NMAX];
    uint32_t out[N3_NMAX + 1];
    int cand[N3_NMAX];
    rg_nms_cfg cv;
    rg_nms_stats st;
    uint32_t n = nondet_u32(), i, j, t, K, M, ncand = 0;
    int32_t rc;

    __CPROVER_assume(n <= N3_NMAX);
    for (i = 0; i < N3_NMAX; i++) {
        in[i].cx = any_float(); in[i].cy = any_float(); in[i].w = any_float(); in[i].h = any_float();
        in[i].score = any_float(); in[i].cls = nondet_i32();
    }
    cv.score_thresh = any_float(); cv.iou_thresh = any_float();
    cv.max_candidates = nondet_u32(); cv.max_output = nondet_u32(); cv.work_budget = nondet_u64();
    K = cv.max_candidates < RG_NMS_MAX_K ? cv.max_candidates : RG_NMS_MAX_K;
    M = cv.max_output < K ? cv.max_output : K;
    rc = rg_nms_bounded(in, n, &cv, &g_ws, out, &st);
    __CPROVER_assume(rc >= 0); /* rc >= 0 for valid arguments is N1 */
    for (i = 0; i < n; i++) { cand[i] = in[i].score >= cv.score_thresh && spec_valid(&in[i]); ncand += (uint32_t)cand[i]; }
    for (t = 0; t < (uint32_t)rc; t++) {
        uint32_t o = out[t], above = 0;
        __CPROVER_assert(o < n, "N3a: out index < n");
        if (o >= n) break;
        __CPROVER_assert(cand[o], "N3a: emitted box passed the score threshold and is valid");
        if (t > 0) __CPROVER_assert(spec_better(in, out[t - 1], o), "N3b: strictly best-first (distinct, scores non-increasing)");
        for (j = 0; j < n; j++) if (cand[j] && spec_better(in, j, o)) above++;
        __CPROVER_assert(above < K, "N3c: emitted box is among the K best candidates");
    }
    if (ncand >= 1u && M >= 1u) {
        __CPROVER_assert(rc >= 1, "N3d: some box is emitted");
        if (rc >= 1 && out[0] < n)
            for (j = 0; j < n; j++) __CPROVER_assert(!(cand[j] && spec_better(in, j, out[0])), "N3d: out[0] is the best candidate");
    }
    return 0;
}
