/* N9: filter semantics and statistics of rg_nms_bounded() (and, with -DN9_REF, of
 * rg_nms_reference()). For every n <= N9_NMAX, arbitrary boxes and ANY cfg:
 *   n_in == n;  n_after_threshold == #{i : score_i >= score_thresh && valid(i)};
 *   n_invalid == #{i : score_i >= score_thresh && !valid(i)}   (NaN scores never pass).
 * valid(i) is restated from the header: finite cx, cy, w, h (bit pattern), w > 0,
 * h > 0, finite corners cx +- w/2, cy +- h/2 -- plus finite w*h, which the code also
 * requires. -DSPEC_HEADER_ONLY drops the w*h clause (the header text does not
 * mention it); that run is EXPECTED TO FAIL and documents the gap (e.g. w = h = 2^70:
 * corners finite, w*h = +inf, box dropped as invalid). */
#include "rg_nms.h"
#include <stdlib.h>
#include <string.h>
#ifndef N9_NMAX
#define N9_NMAX 3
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
#ifndef SPEC_HEADER_ONLY
    if (!bits_finite(b->w * b->h)) return 0;
#endif
    return 1;
}
#ifdef N9_REF
/* CBMC 6.11 has no body for qsort; this insertion sort is a correct qsort for the
 * strict total order ref_cmp imposes (distinct idx), whose sorted result is unique. */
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
#else
static rg_nms_ws g_ws;
#endif

int main(void)
{
    rg_box in[N9_NMAX];
    uint32_t out[N9_NMAX + 1];
    rg_nms_cfg cv;
    rg_nms_stats st;
    uint32_t n = nondet_u32(), i, pass = 0, inval = 0;
    int32_t rc;

    __CPROVER_assume(n <= N9_NMAX);
    for (i = 0; i < N9_NMAX; i++) {
        in[i].cx = any_float(); in[i].cy = any_float(); in[i].w = any_float(); in[i].h = any_float();
        in[i].score = any_float(); in[i].cls = nondet_i32();
    }
    cv.score_thresh = any_float(); cv.iou_thresh = any_float();
    cv.max_candidates = nondet_u32(); cv.max_output = nondet_u32(); cv.work_budget = nondet_u64();
#ifdef N9_REF
    rc = rg_nms_reference(in, n, &cv, out, &st);
#else
    rc = rg_nms_bounded(in, n, &cv, &g_ws, out, &st);
#endif
    for (i = 0; i < n; i++)
        if (in[i].score >= cv.score_thresh) { if (spec_valid(&in[i])) pass++; else inval++; }
    __CPROVER_assert(rc >= 0, "N9: rc >= 0 for valid arguments");
    __CPROVER_assert(st.n_in == n, "N9: n_in == n");
    __CPROVER_assert(st.n_after_threshold == pass, "N9: n_after_threshold == #(score >= thr && valid)");
    __CPROVER_assert(st.n_invalid == inval, "N9: n_invalid == #(score >= thr && !valid)");
    return 0;
}
