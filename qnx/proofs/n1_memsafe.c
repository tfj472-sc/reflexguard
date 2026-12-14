/* N1: memory safety and argument contract of rg_nms_bounded() (qnx/src/rg_nms.c).
 * Run with --bounds-check --pointer-check --signed-overflow-check
 * --unsigned-overflow-check --undefined-shift-check --conversion-check.
 *
 * For every n <= N1_NMAX and
 *  - an input array of EXACTLY n boxes whose float fields are arbitrary 32-bit
 *    patterns (NaN with any payload, +-inf, subnormals, +-0) and any int32 class,
 *  - ANY cfg: score/iou thresholds any float, max_candidates (K) and
 *    max_output (M) any uint32 (0, small, > RG_NMS_MAX_K, UINT32_MAX), any
 *    64-bit work_budget,
 *  - a workspace from malloc, i.e. with nondeterministic (uninitialised) contents,
 *  - an out_idx buffer of EXACTLY the documented min(max_output, K) entries
 *    (K = min(max_candidates, RG_NMS_MAX_K)), a zero-size object when that is 0,
 *  - and NULL, nondeterministically, for any of in / cfg / ws / out_idx / stats:
 * rg_nms_bounded never accesses memory outside these objects, never dereferences
 * NULL, has no signed/unsigned overflow, bad shift or lossy conversion, and
 * returns -1 iff an argument is bad (cfg or ws NULL, in NULL with n > 0, out_idx
 * NULL with min(max_output,K) > 0); otherwise 0 <= rc <= min(M, n), and
 * stats->n_out == rc.
 * -DN1_REF: the same for rg_nms_reference() (the malloc-based baseline) with an
 * out_idx of exactly min(max_output, n) entries, run with --malloc-may-fail
 * --malloc-fail-null --memory-leak-check: -1 iff bad arguments (cfg NULL, in NULL
 * with n > 0, out_idx NULL with max_output > 0) or out of memory, never a leak.
 * rg_nms_reference() calls qsort, which has no body in CBMC 6.11; an insertion
 * sort stands in (ref_cmp is a strict total order, so the result is unique). */
#include "rg_nms.h"
#include <stdlib.h>
#include <string.h>
#ifndef N1_NMAX
#define N1_NMAX 12
#endif
uint32_t nondet_u32(void);
uint64_t nondet_u64(void);
int32_t nondet_i32(void);
int nondet_int(void);
static float any_float(void) { uint32_t u = nondet_u32(); float f; memcpy(&f, &u, sizeof f); return f; }
#ifdef N1_REF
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
#endif

int main(void)
{
    uint32_t n = nondet_u32(), i, K, M;
    rg_box *in, *in_alloc;
    uint32_t *out_alloc;
    rg_nms_cfg cv;
    const rg_nms_cfg *cfg;
    rg_nms_ws *ws;
    uint32_t *out;
    rg_nms_stats sv, *st;
    int32_t rc;
    int bad;

    __CPROVER_assume(n <= N1_NMAX);
    in = malloc((size_t)n * sizeof *in);          /* exactly n boxes */
    for (i = 0; i < n; i++) {
        in[i].cx = any_float(); in[i].cy = any_float(); in[i].w = any_float(); in[i].h = any_float();
        in[i].score = any_float(); in[i].cls = nondet_i32();
    }
    in_alloc = in;
    if (nondet_int()) in = NULL;

    cv.score_thresh = any_float(); cv.iou_thresh = any_float();
    cv.max_candidates = nondet_u32(); cv.max_output = nondet_u32(); cv.work_budget = nondet_u64();
    cfg = nondet_int() ? &cv : NULL;
    K = cv.max_candidates < RG_NMS_MAX_K ? cv.max_candidates : RG_NMS_MAX_K;
    M = cv.max_output < K ? cv.max_output : K;

#ifdef N1_REF
    (void)ws;
    M = cv.max_output < n ? cv.max_output : n;     /* documented capacity min(max_output, n) */
    out = malloc((size_t)M * sizeof *out);
    out_alloc = out;
    if (nondet_int()) out = NULL;
    st = nondet_int() ? &sv : NULL;
    rc = rg_nms_reference(in, n, cfg, out, st);
    bad = !cfg || (n > 0 && !in) || (cv.max_output > 0 && !out);
    if (bad) __CPROVER_assert(rc == -1, "N1r: bad arguments -> -1");
    else __CPROVER_assert(rc == -1 || ((uint32_t)rc <= M), "N1r: -1 (out of memory) or 0 <= rc <= min(max_output, n)");
    free(out_alloc);
    free(in_alloc);
    return 0;
#else
    (void)in_alloc; (void)out_alloc;
#endif
    ws = malloc(sizeof *ws);                        /* contents nondeterministic */
    if (nondet_int()) ws = NULL;
    out = malloc((size_t)M * sizeof *out);          /* exactly the documented capacity */
    if (nondet_int()) out = NULL;
    st = nondet_int() ? &sv : NULL;

    rc = rg_nms_bounded(in, n, cfg, ws, out, st);

    bad = !cfg || !ws || (n > 0 && !in) || (M > 0 && !out);
    __CPROVER_assert((rc == -1) == bad, "N1: returns -1 iff an argument is bad");
    if (!bad) {
        __CPROVER_assert(rc >= 0 && (uint32_t)rc <= M && (uint32_t)rc <= n, "N1: 0 <= rc <= min(M, n)");
        if (st) __CPROVER_assert(sv.n_out == (uint32_t)rc, "N1: stats.n_out == rc");
    }
    return 0;
}
