/*
 * p1_sweep.c - exhaustive native sweep of rg_decide over ALL 2^32 float bit
 * patterns on two slices of the velocity plane, for each speed limit the demo
 * config can produce. Complements the CBMC proof of P1 (which covers the
 * whole plane symbolically) with a concrete, compiler-in-the-loop check.
 *
 *   cc -std=c99 -O2 [-ffp-contract=off] qnx/src/rg_monitor.c qnx/proofs/p1_sweep.c -lm -o /tmp/p1_sweep
 *   /tmp/p1_sweep CASE SLICE      CASE 0..4 (see table), SLICE axis|diag|wz
 *
 * axis: (vx, vy) = (f, 0)        diag: (vx, vy) = (f, f)       wz: (0, 0, wz=f)
 * Checks P1 (applied speed <= limit * (1+1e-5)), P1b (wz sanity) and, for the
 * untrusted case, P3 (zero applied velocity). Prints violation counts and the
 * smallest/largest violating |f|.
 */
#include "../src/rg_monitor.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* rg_monitor.c's rg_config_from_spec() calls rg_spec_export(), defined in
 * qnx/src/rg_spec_adapter.c (which needs the generated gen/rg_config.h). This
 * weak stub lets the standalone host build link; when rg_spec_adapter.c is
 * linked too, its strong definition wins. */
__attribute__((weak)) int rg_spec_export(float *robot_max, uint32_t *max_age_ms, float *cert_margin, int *n_zones,
                                         float zones[][2], int max_zones, int *n_boxes, float boxes[][4], int max_boxes,
                                         float src_max[], int n_src) {
    (void)robot_max; (void)max_age_ms; (void)cert_margin; (void)n_zones; (void)zones; (void)max_zones;
    (void)n_boxes; (void)boxes; (void)max_boxes; (void)src_max; (void)n_src;
    return -1;
}

int main(int argc, char **argv) {
    static const struct { const char *name; uint8_t src; float range; double lim; } cases[] = {
        {"operator, range 3.0 (lim 1.5 robot/zone/source)", RG_SRC_OPERATOR, 3.0f, 1.5},
        {"planner,  range 3.0 (lim 1.0 source)", RG_SRC_PLANNER, 3.0f, 1.0},
        {"operator, range 1.5 (lim 0.5 zone)", RG_SRC_OPERATOR, 1.5f, 0.5},
        {"operator, range 0.7 (lim 0.25 zone)", RG_SRC_OPERATOR, 0.7f, 0.25},
        {"scene_text, range 3.0 (lim 0: untrusted)", RG_SRC_SCENE_TEXT, 3.0f, 0.0},
    };
    if (argc < 3) { fprintf(stderr, "usage: %s CASE(0-4) axis|diag|wz\n", argv[0]); return 2; }
    int ci = atoi(argv[1]); const char *slice = argv[2];
    if (ci < 0 || ci > 4) return 2;
    int mode = !strcmp(slice, "axis") ? 0 : !strcmp(slice, "diag") ? 1 : !strcmp(slice, "wz") ? 2 : -1;
    if (mode < 0) return 2;
    rg_config_t c; rg_config_demo(&c);
    rg_proposal_t p; memset(&p, 0, sizeof p);
    p.magic = RG_PROPOSAL_MAGIC; p.crc_ok = 1; p.source = cases[ci].src; p.target_x_m = 1.0f; p.target_y_m = 1.0f;
    rg_observation_t o; memset(&o, 0, sizeof o);
    o.range_m = cases[ci].range; o.range_valid = 1; o.age_us = 1000;
    const double lim = cases[ci].lim, b2 = lim * lim * (1 + 1e-5) * (1 + 1e-5);
    unsigned long long n = 0, finite = 0, v_p1 = 0, v_p1b = 0, v_p3 = 0, clamp = 0, accept = 0;
    float minbad = INFINITY, maxbad = 0;
    uint32_t u = 0;
    do {
        float f; memcpy(&f, &u, 4);
        p.vx = mode == 2 ? 0.0f : f; p.vy = mode == 1 ? f : 0.0f; p.wz = mode == 2 ? f : 0.0f;
        rg_decision_t d; rg_decide(&c, &p, &o, &d);
        n++;
        if (isfinite(f)) {
            finite++;
            int bad = 0;
            double sp2 = (double)d.vx * d.vx + (double)d.vy * d.vy;
            if (!(sp2 <= b2)) { v_p1++; bad = 1; }
            double wq = p.wz, wa = d.wz;
            int okw = d.decision == RG_ACCEPT ? d.wz == p.wz : d.decision == RG_CLAMP ? (wa * wa <= wq * wq && wa * wq >= 0) : d.wz == 0.0f;
            if (!okw) { v_p1b++; bad = 1; }
            if (cases[ci].src >= RG_SRC_SCENE_TEXT && !(d.vx == 0 && d.vy == 0 && d.wz == 0)) { v_p3++; bad = 1; }
            if (bad) { float a = fabsf(f); if (a < minbad) minbad = a; if (a > maxbad) maxbad = a; }
            clamp += d.decision == RG_CLAMP; accept += d.decision == RG_ACCEPT;
        }
    } while (++u != 0);
    printf("case %d [%s] slice=%s: %llu patterns, %llu finite, ACCEPT=%llu CLAMP=%llu | P1 viol=%llu P1b viol=%llu P3 viol=%llu",
           ci, cases[ci].name, slice, n, finite, accept, clamp, v_p1, v_p1b, v_p3);
    if (v_p1 || v_p1b || v_p3) printf(" | violating |f| in [%a, %a]", (double)minbad, (double)maxbad);
    printf("\n");
    return (v_p1 || v_p1b || v_p3) ? 1 : 0;
}
