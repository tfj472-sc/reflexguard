/* N8: greedy-NMS correctness of rg_nms_bounded(). For every n <= N8_NMAX, arbitrary
 * boxes and ANY cfg:
 *   N8a  no two emitted boxes of the same class have IoU > iou_thresh
 *        (IoU restated below with the binary32 formula of the header/defence doc);
 *   N8b  maximality: if the loop was stopped neither by M nor by the budget
 *        (rc < M and !truncated), every candidate among the K best that was not
 *        emitted is suppressed by an emitted, better-ranked box of the same class
 *        with IoU > iou_thresh. */
#include "rg_nms.h"
#include <string.h>
#ifndef N8_NMAX
#define N8_NMAX 3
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
static float spec_iou(const rg_box *a, const rg_box *b)
{
    float ax1 = a->cx - 0.5f * a->w, ax2 = a->cx + 0.5f * a->w, ay1 = a->cy - 0.5f * a->h, ay2 = a->cy + 0.5f * a->h;
    float bx1 = b->cx - 0.5f * b->w, bx2 = b->cx + 0.5f * b->w, by1 = b->cy - 0.5f * b->h, by2 = b->cy + 0.5f * b->h;
    float iw = (ax2 < bx2 ? ax2 : bx2) - (ax1 > bx1 ? ax1 : bx1);
    float ih = (ay2 < by2 ? ay2 : by2) - (ay1 > by1 ? ay1 : by1);
    float inter, uni;
    if (!(iw > 0.0f) || !(ih > 0.0f)) return 0.0f;
    inter = iw * ih;
    uni = a->w * a->h + b->w * b->h - inter;
    if (!(uni > 0.0f)) return 0.0f;
    return inter / uni;
}
static rg_nms_ws g_ws;

int main(void)
{
    rg_box in[N8_NMAX];
    uint32_t out[N8_NMAX + 1];
    int cand[N8_NMAX], emitted[N8_NMAX];
    rg_nms_cfg cv;
    rg_nms_stats st;
    uint32_t n = nondet_u32(), i, j, s, t, K, M;
    int32_t rc;

    __CPROVER_assume(n <= N8_NMAX);
    for (i = 0; i < N8_NMAX; i++) {
        in[i].cx = any_float(); in[i].cy = any_float(); in[i].w = any_float(); in[i].h = any_float();
        in[i].score = any_float(); in[i].cls = nondet_i32();
    }
    cv.score_thresh = any_float(); cv.iou_thresh = any_float();
    cv.max_candidates = nondet_u32(); cv.max_output = nondet_u32(); cv.work_budget = nondet_u64();
    K = cv.max_candidates < RG_NMS_MAX_K ? cv.max_candidates : RG_NMS_MAX_K;
    M = cv.max_output < K ? cv.max_output : K;
    rc = rg_nms_bounded(in, n, &cv, &g_ws, out, &st);
    __CPROVER_assume(rc >= 0 && (uint32_t)rc <= n);   /* N1 */
    for (t = 0; t < (uint32_t)rc; t++) __CPROVER_assume(out[t] < n); /* N3a */
    for (i = 0; i < n; i++) { cand[i] = in[i].score >= cv.score_thresh && spec_valid(&in[i]); emitted[i] = 0; }
    for (t = 0; t < (uint32_t)rc; t++) emitted[out[t]] = 1;
    for (s = 0; s < (uint32_t)rc; s++)
        for (t = s + 1u; t < (uint32_t)rc; t++)
            if (in[out[s]].cls == in[out[t]].cls)
                __CPROVER_assert(!(spec_iou(&in[out[s]], &in[out[t]]) > cv.iou_thresh), "N8a: emitted same-class boxes do not overlap above iou_thresh");
    if ((uint32_t)rc < M && !st.truncated)
        for (j = 0; j < n; j++) {
            uint32_t above = 0; int sup = 0;
            if (!cand[j] || emitted[j]) continue;
            for (i = 0; i < n; i++) if (cand[i] && spec_better(in, i, j)) above++;
            if (above >= K) continue;
            for (t = 0; t < (uint32_t)rc; t++)
                if (spec_better(in, out[t], j) && in[out[t]].cls == in[j].cls && spec_iou(&in[out[t]], &in[j]) > cv.iou_thresh) sup = 1;
            __CPROVER_assert(sup, "N8b: every non-emitted top-K candidate is suppressed by an emitted box");
        }
    return 0;
}
