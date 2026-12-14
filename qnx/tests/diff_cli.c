/* diff_cli.c - bit-exact harness for differential testing of rg_decide.
 *
 * Like vectors_cli.c, but every input and output float is exact (C99 hex floats),
 * and the age and robot position are given per line:
 *
 *   stdin : "proposal_hex range age_us robot_x robot_y"   (range "nan" = sensor invalid)
 *   stdout: "DECISION REASON vx vy wz"                   (%a, bit-exact)
 *
 * tools/diff_fuzz.py feeds millions of edge-biased random inputs through this binary
 * and through the Python reference monitor (bridge/rg_bridge.reference_decide) and
 * reports every difference. Build (host):
 *   cc -std=c99 -O2 -ffp-contract=off -DRG_USE_SPEC -Igen qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c \
 *      qnx/tests/diff_cli.c -lm -o build/diff_cli
 * and the same with qcc for the QNX target.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/rg_monitor.h"

int main(void) {
    rg_config_t c;
    rg_config_demo(&c);
#ifdef RG_USE_SPEC
    if (rg_config_from_spec(&c) != 0) { fprintf(stderr, "spec config failed\n"); return 1; }
#endif
    char line[640], hex[256], rs[64], as[32], xs[64], ys[64];
    while (fgets(line, sizeof line, stdin)) {
        if (sscanf(line, "%255s %63s %31s %63s %63s", hex, rs, as, xs, ys) != 5) { printf("PARSE\n"); continue; }
        uint8_t b[64] = {0};
        size_t n = strlen(hex) / 2;
        if (n > 64) n = 64;
        for (size_t i = 0; i < n; i++) { unsigned v; sscanf(hex + 2 * i, "%2x", &v); b[i] = (uint8_t)v; }
        rg_observation_t o; memset(&o, 0, sizeof o);
        float range = strtof(rs, NULL);
        o.range_m = range;
        o.range_valid = range == range;           /* NaN -> invalid; inf/negative handled by rg_decide */
        o.age_us = (uint32_t)strtoul(as, NULL, 10);
        o.robot_x_m = strtof(xs, NULL);
        o.robot_y_m = strtof(ys, NULL);
        rg_proposal_t p; memset(&p, 0, sizeof p);
        rg_decision_t d; memset(&d, 0, sizeof d);
        if (rg_decode_proposal(b, n, &p) != 0) { printf("SHORT\n"); continue; }
        rg_decide(&c, &p, &o, &d);
        printf("%s %s %a %a %a\n", rg_decision_name(d.decision), rg_reason_name(d.reason),
               (double)d.vx, (double)d.vy, (double)d.wz);
    }
    return 0;
}
