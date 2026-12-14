/* nms_repro_1.c - concrete replay of the CBMC counterexample for N9h (expected-FAIL
 * harness n9_filter_stats.c -DSPEC_HEADER_ONLY). Independent replay, 2026-11-30.
 *
 * Box: cx = cy = 0xBFFFFFFF (-1.9999999), w = 0x3FFFFFFF (1.9999999),
 *      h = 0x7F7FFFFF (FLT_MAX), score = score_thresh = 0xBFFFFFFF.
 * Header text (rg_nms.h): valid iff finite cx,cy,w,h, w > 0, h > 0, finite corners.
 * All of that holds, but w*h = +inf, and rg_box_valid() also requires finite w*h,
 * so the code counts the box in n_invalid instead of n_after_threshold.
 * Exit 0 iff the replay shows exactly that (in BOTH rg_nms_reference and rg_nms_bounded).
 *
 *   cd qnx/proofs && cc -std=c99 -g -fsanitize=address,undefined -I../src \
 *        nms_repro_1.c ../src/rg_nms.c -lm -o /tmp/nms_repro_1 && /tmp/nms_repro_1
 */
#include "rg_nms.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static float f_of(uint32_t u) { float f; memcpy(&f, &u, sizeof f); return f; }
static rg_nms_ws ws;

int main(void)
{
    rg_box b;
    rg_nms_cfg cfg;
    rg_nms_stats sr, sb;
    uint32_t out[4];
    int32_t rr, rb;
    float x1, x2, y1, y2;
    int header_valid, ok;

    b.cx = f_of(0xBFFFFFFFu); b.cy = f_of(0xBFFFFFFFu);
    b.w = f_of(0x3FFFFFFFu);  b.h = f_of(0x7F7FFFFFu);
    b.score = f_of(0xBFFFFFFFu); b.cls = -1;
    cfg.score_thresh = f_of(0xBFFFFFFFu); cfg.iou_thresh = f_of(0xBFFFFFFFu);
    cfg.max_candidates = 4294967295u; cfg.max_output = 4294967295u;
    cfg.work_budget = 18446744073709551615ull;

    x1 = b.cx - 0.5f * b.w; x2 = b.cx + 0.5f * b.w;
    y1 = b.cy - 0.5f * b.h; y2 = b.cy + 0.5f * b.h;
    header_valid = isfinite(b.cx) && isfinite(b.cy) && isfinite(b.w) && isfinite(b.h) &&
                   b.w > 0.0f && b.h > 0.0f &&
                   isfinite(x1) && isfinite(x2) && isfinite(y1) && isfinite(y2);
    printf("box cx=%.9g cy=%.9g w=%.9g h=%.9g score=%.9g thr=%.9g\n",
           b.cx, b.cy, b.w, b.h, b.score, cfg.score_thresh);
    printf("corners x1=%.9g x2=%.9g y1=%.9g y2=%.9g  w*h=%g  header-text valid=%d\n",
           x1, x2, y1, y2, b.w * b.h, header_valid);

    rr = rg_nms_reference(&b, 1, &cfg, out, &sr);
    rb = rg_nms_bounded(&b, 1, &cfg, &ws, out, &sb);
    printf("reference: rc=%d n_after_threshold=%u n_invalid=%u\n", rr, sr.n_after_threshold, sr.n_invalid);
    printf("bounded:   rc=%d n_after_threshold=%u n_invalid=%u\n", rb, sb.n_after_threshold, sb.n_invalid);

    ok = header_valid && isinf(b.w * b.h) &&
         rr == 0 && sr.n_after_threshold == 0 && sr.n_invalid == 1 &&
         rb == 0 && sb.n_after_threshold == 0 && sb.n_invalid == 1;
    printf("%s: code drops a box the header text calls valid (finite-area rule undocumented)\n",
           ok ? "REPRODUCED" : "NOT REPRODUCED");
    return ok ? 0 : 1;
}
