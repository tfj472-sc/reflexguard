/* rg_nms.c - see rg_nms.h. Portable C99. */
#include "rg_nms.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ---- shared helpers ---------------------------------------------------- */

static int rg_box_valid(const rg_box *b)
{
    float x1, y1, x2, y2;
    if (!isfinite(b->cx) || !isfinite(b->cy) || !isfinite(b->w) || !isfinite(b->h))
        return 0;
    if (!(b->w > 0.0f) || !(b->h > 0.0f))
        return 0;
    x1 = b->cx - 0.5f * b->w;  x2 = b->cx + 0.5f * b->w;
    y1 = b->cy - 0.5f * b->h;  y2 = b->cy + 0.5f * b->h;
    if (!isfinite(x1) || !isfinite(x2) || !isfinite(y1) || !isfinite(y2))
        return 0;
    return isfinite(b->w * b->h);
}

/* Intersection over union of two VALID boxes; 0 on any degenerate result. */
static float rg_iou(const rg_box *a, const rg_box *b)
{
    float ax1 = a->cx - 0.5f * a->w, ax2 = a->cx + 0.5f * a->w;
    float ay1 = a->cy - 0.5f * a->h, ay2 = a->cy + 0.5f * a->h;
    float bx1 = b->cx - 0.5f * b->w, bx2 = b->cx + 0.5f * b->w;
    float by1 = b->cy - 0.5f * b->h, by2 = b->cy + 0.5f * b->h;
    float ix1 = ax1 > bx1 ? ax1 : bx1;
    float ix2 = ax2 < bx2 ? ax2 : bx2;
    float iy1 = ay1 > by1 ? ay1 : by1;
    float iy2 = ay2 < by2 ? ay2 : by2;
    float iw = ix2 - ix1, ih = iy2 - iy1, inter, uni;
    if (!(iw > 0.0f) || !(ih > 0.0f))
        return 0.0f;
    inter = iw * ih;
    uni = a->w * a->h + b->w * b->h - inter;
    if (!(uni > 0.0f))
        return 0.0f;
    return inter / uni;
}

/* Total order: nonzero iff candidate a ranks strictly better than b. */
static int rg_better(const rg_box *in, uint32_t a, uint32_t b)
{
    float sa = in[a].score, sb = in[b].score;
    if (sa != sb)
        return sa > sb;
    return a < b;
}

/* ---- bound formulas ---------------------------------------------------- */

static uint32_t rg_floor_log2(uint32_t k)
{
    uint32_t l = 0;
    while (k > 1u) { k >>= 1; l++; }
    return l;
}

uint64_t rg_nms_iou_bound(uint32_t K, uint32_t M)
{
    uint64_t k, m;
    if (K > RG_NMS_MAX_K) K = RG_NMS_MAX_K;
    if (M > K) M = K;
    if (M < 2u) return 0;
    k = K; m = M;
    return (m - 1u) * (k - 1u) - (m - 1u) * (m - 2u) / 2u;
}

uint64_t rg_nms_heap_bound(uint32_t n_after_threshold, uint32_t K)
{
    uint64_t l;
    if (K > RG_NMS_MAX_K) K = RG_NMS_MAX_K;
    if (K == 0) return 0;
    l = rg_floor_log2(K);
    return (uint64_t)n_after_threshold * (1u + 2u * l) + 2u * (uint64_t)K * l;
}

/* ---- min-heap on candidate indices (root = worst kept) ----------------- */

static void sift_up(const rg_box *in, uint32_t *h, uint32_t pos, uint64_t *ops)
{
    uint32_t v = h[pos];
    while (pos > 0) {
        uint32_t parent = (pos - 1u) / 2u;
        (*ops)++;
        if (!rg_better(in, h[parent], v))   /* parent worse than v: stop */
            break;
        h[pos] = h[parent];
        pos = parent;
    }
    h[pos] = v;
}

static void sift_down(const rg_box *in, uint32_t *h, uint32_t size, uint32_t pos,
                      uint64_t *ops)
{
    uint32_t v = h[pos];
    for (;;) {
        uint32_t c = 2u * pos + 1u;
        if (c >= size) break;
        if (c + 1u < size) {
            (*ops)++;
            if (rg_better(in, h[c], h[c + 1u]))  /* pick the worse child */
                c++;
        }
        (*ops)++;
        if (!rg_better(in, v, h[c]))             /* v already worse than child */
            break;
        h[pos] = h[c];
        pos = c;
    }
    h[pos] = v;
}

/* ---- bounded NMS ------------------------------------------------------- */

int32_t rg_nms_bounded(const rg_box *in, uint32_t n, const rg_nms_cfg *cfg,
                       rg_nms_ws *ws, uint32_t *out_idx, rg_nms_stats *stats)
{
    rg_nms_stats st;
    uint32_t K, M, i, j, size = 0, n_out = 0;
    uint64_t budget;

    memset(&st, 0, sizeof st);
    if (stats) *stats = st;
    if (!cfg || !ws || (n > 0 && !in)) return -1;
    K = cfg->max_candidates;
    if (K > RG_NMS_MAX_K) K = RG_NMS_MAX_K;
    M = cfg->max_output < K ? cfg->max_output : K;
    if (M > 0 && !out_idx) return -1;
    budget = cfg->work_budget;
    st.n_in = n;

    /* (a) threshold + validity filter, (b) top-K via fixed-size min-heap. */
    if (K > 0) {
        for (i = 0; i < n; i++) {
            if (!(in[i].score >= cfg->score_thresh))   /* also rejects NaN */
                continue;
            if (!rg_box_valid(&in[i])) { st.n_invalid++; continue; }
            st.n_after_threshold++;
            if (size < K) {
                ws->heap[size] = i;
                sift_up(in, ws->heap, size, &st.heap_ops);
                size++;
            } else {
                st.heap_ops++;
                if (rg_better(in, i, ws->heap[0])) {   /* beats current worst */
                    ws->heap[0] = i;
                    sift_down(in, ws->heap, size, 0, &st.heap_ops);
                }
            }
        }
    } else {
        for (i = 0; i < n; i++)
            if (in[i].score >= cfg->score_thresh) {
                if (rg_box_valid(&in[i])) st.n_after_threshold++;
                else st.n_invalid++;
            }
    }
    st.n_kept_topk = size;
    st.capped = st.n_after_threshold > K;

    /* In-place heap sort: repeatedly move the worst to the back -> best first. */
    for (j = size; j > 1u; j--) {
        uint32_t t = ws->heap[0];
        ws->heap[0] = ws->heap[j - 1u];
        ws->heap[j - 1u] = t;
        sift_down(in, ws->heap, j - 1u, 0, &st.heap_ops);
    }
    for (i = 0; i < size; i++) {
        ws->box[i] = in[ws->heap[i]];
        ws->sup[i] = 0;
    }

    /* (c)+(d) greedy suppression over <= K boxes, <= M outputs, <= budget IoUs. */
    for (i = 0; i < size && n_out < M; i++) {
        if (ws->sup[i]) continue;
        out_idx[n_out++] = ws->heap[i];
        if (n_out >= M) break;
        for (j = i + 1u; j < size; j++) {
            if (ws->sup[j] || ws->box[j].cls != ws->box[i].cls) continue;
            if (budget != 0 && st.iou_ops >= budget) { st.truncated = 1; goto done; }
            st.iou_ops++;
            if (rg_iou(&ws->box[i], &ws->box[j]) > cfg->iou_thresh)
                ws->sup[j] = 1;
        }
    }
done:
    st.n_out = n_out;
    if (stats) *stats = st;
    return (int32_t)n_out;
}

/* ---- reference (vulnerable baseline) ----------------------------------- */

typedef struct { float score; uint32_t idx; } ref_ent;

static int ref_cmp(const void *pa, const void *pb)
{
    const ref_ent *a = (const ref_ent *)pa, *b = (const ref_ent *)pb;
    if (a->score != b->score) return a->score > b->score ? -1 : 1;
    if (a->idx != b->idx) return a->idx < b->idx ? -1 : 1;
    return 0;
}

int32_t rg_nms_reference(const rg_box *in, uint32_t n, const rg_nms_cfg *cfg,
                         uint32_t *out_idx, rg_nms_stats *stats)
{
    rg_nms_stats st;
    ref_ent *ent = NULL;
    uint8_t *sup = NULL;
    uint32_t i, j, m = 0, n_out = 0, M;

    memset(&st, 0, sizeof st);
    if (stats) *stats = st;
    if (!cfg || (n > 0 && !in)) return -1;
    M = cfg->max_output;
    if (M > 0 && !out_idx) return -1;
    st.n_in = n;
    if (n > 0) {
        ent = (ref_ent *)malloc((size_t)n * sizeof *ent);
        sup = (uint8_t *)calloc(n, 1);
        if (!ent || !sup) { free(ent); free(sup); return -1; }
    }
    for (i = 0; i < n; i++) {
        if (!(in[i].score >= cfg->score_thresh)) continue;
        if (!rg_box_valid(&in[i])) { st.n_invalid++; continue; }
        ent[m].score = in[i].score;
        ent[m].idx = i;
        m++;
    }
    st.n_after_threshold = st.n_kept_topk = m;
    if (m > 1) qsort(ent, m, sizeof *ent, ref_cmp);

    for (i = 0; i < m; i++) {
        const rg_box *bi;
        if (sup[i]) continue;
        if (n_out < M) out_idx[n_out] = ent[i].idx;
        n_out++;                       /* keep going: classic NMS has no early exit */
        bi = &in[ent[i].idx];
        for (j = i + 1u; j < m; j++) {
            const rg_box *bj = &in[ent[j].idx];
            if (sup[j] || bj->cls != bi->cls) continue;
            st.iou_ops++;
            if (rg_iou(bi, bj) > cfg->iou_thresh) sup[j] = 1;
        }
    }
    if (n_out > M) n_out = M;
    st.n_out = n_out;
    free(ent);
    free(sup);
    if (stats) *stats = st;
    return (int32_t)n_out;
}
