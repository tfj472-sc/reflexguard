/* Reads "proposal_hex range_m age_ms" lines on stdin, prints "DECISION REASON vx vy wz".
 * Used by tools/check_vectors.py to run gen/test_vectors.json against the C monitor
 * (on the host, and on the QNX target).
 * Optional: --robot X Y sets the robot position of every observation (default 1, 5).
 * tools/rgen.py moves it only for a spec whose keep-out box covers (1, 5) and then
 * names it in test_vectors.json ("harness_robot_xy"). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/rg_monitor.h"

int main(int argc, char **argv) {
    rg_config_t c; rg_config_demo(&c);
    float robot_x = 1.0f, robot_y = 5.0f;
    for (int a = 1; a + 2 < argc; a++)
        if (strcmp(argv[a], "--robot") == 0) { robot_x = strtof(argv[a + 1], NULL); robot_y = strtof(argv[a + 2], NULL); a += 2; }
#ifdef RG_USE_SPEC
    if (rg_config_from_spec(&c) != 0) { fprintf(stderr, "spec config failed\n"); return 1; }
#endif
    char line[512], hex[256], rs[64], as[64]; double range, age;
    while (fgets(line, sizeof line, stdin)) {
        if (sscanf(line, "%255s %63s %63s", hex, rs, as) != 3) continue;
        range = strtod(rs, NULL); age = strtod(as, NULL); /* strtod accepts nan/inf */
        uint8_t b[64] = {0}; size_t n = strlen(hex) / 2; if (n > 64) n = 64;
        for (size_t i = 0; i < n; i++) { unsigned v; sscanf(hex + 2 * i, "%2x", &v); b[i] = (uint8_t)v; }
        rg_proposal_t p; memset(&p, 0, sizeof p);
        rg_decision_t d; memset(&d, 0, sizeof d);
        rg_observation_t o; memset(&o, 0, sizeof o);
        o.range_m = (float)range;
        o.range_valid = range == range; /* NaN -> invalid; inf/negative handled by rg_decide */
        o.age_us = age < 0 ? 0xFFFFFFFFu : (uint32_t)(age * 1000.0);
        o.robot_x_m = robot_x; o.robot_y_m = robot_y;
        if (rg_decode_proposal(b, n, &p) != 0) { printf("REJECT BAD_MAGIC 0 0 0\n"); continue; }
        rg_decide(&c, &p, &o, &d);
        printf("%s %s %.6f %.6f %.6f\n", rg_decision_name(d.decision), rg_reason_name(d.reason), d.vx, d.vy, d.wz);
    }
    return 0;
}
