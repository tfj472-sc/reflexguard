/*
 * rg_nms.h - work-budgeted Non-Maximum Suppression (NMS) for ReflexGuard.
 *
 * Portable C99 (standard C + <math.h> only). No malloc in rg_nms_bounded().
 *
 * Threat model: latency / "sponge" attacks (e.g. Phantom Sponges, WACV 2023,
 * arXiv 2205.13618) make a YOLO-style detector emit thousands of candidate
 * boxes so that classic NMS, whose cost grows with the SQUARE of the number of
 * candidates, blows its time budget. rg_nms_reference() is that classic,
 * vulnerable algorithm. rg_nms_bounded() has a worst-case amount of work that
 * does not depend on the number of input candidates n.
 *
 * ---------------------------------------------------------------------------
 * WORST-CASE WORK BOUND
 *
 *   K  = min(cfg.max_candidates, RG_NMS_MAX_K)    (top-K cap)
 *   M  = min(cfg.max_output, K)                   (output cap)
 *   L  = floor(log2(K))
 *
 * IoU evaluations (the dominant cost; counted in stats.iou_ops):
 *
 *   iou_ops <= RG_NMS_IOU_BOUND(K, M)
 *            =  (M-1)*(K-1) - (M-1)*(M-2)/2          for M >= 2, else 0
 *
 *   e.g. K=300, M=100 -> 24750;   K=300, M=300 -> K(K-1)/2 = 44850.
 *   Reason: the t-th emitted box (t = 0..M-2) is compared with at most the
 *   K-1-t boxes ranked below it; after the M-th box is emitted we stop.
 *   If cfg.work_budget > 0 the stricter  iou_ops <= work_budget  also holds.
 *   The bound is INDEPENDENT of n (the number of input candidates).
 *
 * Heap/ordering comparisons (stats.heap_ops), top-K selection + final sort:
 *
 *   heap_ops <= RG_NMS_HEAP_BOUND(n_after_threshold, K)
 *            =  n_after_threshold * (1 + 2L) + 2*K*L
 *
 * This part is O(n log K): linear in n, never quadratic.
 *
 * Total hot-path work is therefore
 *   n (threshold/validity tests) + RG_NMS_HEAP_BOUND + RG_NMS_IOU_BOUND,
 * i.e. O(n log K + K^2) with K a build/config-time constant.
 * ---------------------------------------------------------------------------
 *
 * Semantics (identical in reference and bounded versions):
 *   - Boxes are (cx, cy, w, h), score, class. NMS is class-aware: a box only
 *     suppresses boxes of the same class.
 *   - A box is a candidate iff score >= score_thresh AND it is valid
 *     (all coordinates finite, w > 0, h > 0, finite corners). NaN scores and
 *     degenerate boxes are silently dropped (counted in stats.n_invalid when
 *     they pass the score test).
 *   - Total order: higher score first; ties broken by lower input index.
 *     Output is in that order (best first).
 *   - A lower-ranked box is suppressed if IoU > iou_thresh with a kept box.
 *   - Whenever n_after_threshold <= K and the budget is not hit, the bounded
 *     output is identical to the reference output (first M entries).
 *   - Anytime behaviour: boxes are emitted best-first, so when the work budget
 *     stops the loop, the output is an exact PREFIX of the untruncated output.
 */
#ifndef RG_NMS_H
#define RG_NMS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Compile-time ceiling for K; sizes the fixed workspace. */
#define RG_NMS_MAX_K 1024u

typedef struct {
    float   cx, cy, w, h;   /* centre / size, pixels */
    float   score;          /* objectness * class score */
    int32_t cls;            /* class id */
} rg_box;

typedef struct {
    float    score_thresh;      /* e.g. 0.25 */
    float    iou_thresh;        /* e.g. 0.45 */
    uint32_t max_candidates;    /* K: top-K cap (<= RG_NMS_MAX_K), e.g. 300 */
    uint32_t max_output;        /* M: max boxes returned, e.g. 100 */
    uint64_t work_budget;       /* max IoU computations; 0 = only structural bound */
} rg_nms_cfg;

typedef struct {
    uint32_t n_in;               /* candidates offered */
    uint32_t n_after_threshold;  /* valid and score >= score_thresh */
    uint32_t n_kept_topk;        /* entering suppression (<= K) */
    uint32_t n_out;              /* boxes returned */
    uint32_t n_invalid;          /* passed score test but degenerate/non-finite */
    uint64_t iou_ops;            /* IoU evaluations performed */
    uint64_t heap_ops;           /* comparisons in top-K selection and sort (bounded only) */
    int      truncated;          /* 1 if work_budget stopped the suppression loop early */
    int      capped;             /* 1 if n_after_threshold > K (top-K dropped candidates;
                                    a useful sponge-attack indicator) */
} rg_nms_stats;

/* Fixed-size workspace for rg_nms_bounded(); place on stack or in static
 * storage (~32 KiB). Contents are scratch; no initialisation needed. */
typedef struct {
    uint32_t heap[RG_NMS_MAX_K];
    rg_box   box[RG_NMS_MAX_K];
    uint8_t  sup[RG_NMS_MAX_K];
} rg_nms_ws;

/* Bound formulas (functions so the tests can assert against them). */
uint64_t rg_nms_iou_bound(uint32_t K, uint32_t M);
uint64_t rg_nms_heap_bound(uint32_t n_after_threshold, uint32_t K);

/*
 * Classic greedy NMS: sort ALL candidates by score, O(n^2) suppression, no
 * candidate cap, no budget (cfg.max_candidates / work_budget are ignored).
 * cfg.max_output only truncates the final list (classic "max detections").
 * Uses malloc internally: it is the vulnerable baseline, not the safety path.
 * out_idx must hold min(max_output, n) entries; receives indices into `in`.
 * Returns number of boxes written, or -1 on bad arguments / out of memory.
 */
int32_t rg_nms_reference(const rg_box *in, uint32_t n, const rg_nms_cfg *cfg,
                         uint32_t *out_idx, rg_nms_stats *stats);

/*
 * Work-bounded NMS. No malloc; all memory from `ws` and `out_idx`.
 * out_idx must hold min(max_output, K) entries; receives indices into `in`.
 * Returns number of boxes written, or -1 on bad arguments.
 */
int32_t rg_nms_bounded(const rg_box *in, uint32_t n, const rg_nms_cfg *cfg,
                       rg_nms_ws *ws, uint32_t *out_idx, rg_nms_stats *stats);

#ifdef __cplusplus
}
#endif
#endif /* RG_NMS_H */
