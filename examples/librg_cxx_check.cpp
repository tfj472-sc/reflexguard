// librg from C++ (a ROS 2 node is C++). reflexguard.h wraps the C headers in extern "C", so this
// file builds as C++17 (-Wall -Wextra -pedantic) and links with librg.a, which is compiled as C.
// It makes a few calls and exits 0 only if every check holds (make lib-cxx-check, run by make
// lib-check). examples/librg_minimal.c is the commented walk-through.
#include <stdio.h>    // C library headers only: the check needs nothing from the C++ library
#include <string.h>
#include "reflexguard.h"

static int n_ok, n_all;
static void check(bool ok, const char *what) {
    n_all++;
    if (ok) n_ok++;
    else printf("  CHECK FAILED: %s\n", what);
}

int main() {
    rg_config_t cfg{};
    check(rg_config_from_spec(&cfg) == 0 && rg_config_validate(&cfg) == 0, "the linked spec is valid");

    // the guard: a slow planner proposal, nobody near, the robot right of every keep-out box
    float x = 0.0f;
    for (int i = 0; i < cfg.n_keepout; i++)
        if (cfg.keepout[i].x_max + 1.0f > x) x = cfg.keepout[i].x_max + 1.0f;
    rg_proposal_t p{};
    p.magic = RG_PROPOSAL_MAGIC;
    p.crc_ok = 1;
    p.seq = 7;
    p.source = RG_SRC_PLANNER;
    p.vx = 0.1f;
    p.target_x_m = x + 1.0f;
    rg_observation_t o{};
    o.range_m = cfg.zones[0].min_distance_m + 1.0f;
    o.range_valid = 1;
    o.age_us = 1000;
    o.robot_x_m = x;
    rg_decision_t d{};
    rg_decide(&cfg, &p, &o, &d);
    check(d.decision == RG_ACCEPT && d.vx == 0.1f && d.seq == 7 && strcmp(rg_decision_name(d.decision), "ACCEPT") == 0,
          "planner, nobody near: ACCEPT, the command as asked");
    p.source = RG_SRC_SCENE_TEXT;
    rg_decide(&cfg, &p, &o, &d);
    check(d.decision == RG_REJECT && d.reason == RG_R_UNTRUSTED_SOURCE && d.vx == 0.0f, "scene text: REJECT, zero");
    p.source = RG_SRC_PLANNER;
    o.range_valid = 0;
    rg_decide(&cfg, &p, &o, &d);
    check(d.decision == RG_STOP && d.reason == RG_R_SENSOR_INVALID && d.vx == 0.0f, "no valid range: STOP, zero");

    // the gate: latched, zero output, until fresh decisions arrive
    const uint64_t ms = 1000000u, t0 = 1000 * ms;
    rg_gate_cfg_t gate_cfg{};
    int rc = rg_gate_cfg_init(&gate_cfg, 10000u, 2u, 2u, cfg.robot_max_speed_mps + RG_GATE_CAP_TOL,
                              cfg.robot_max_yaw_rate_radps + RG_GATE_CAP_TOL, cfg.proposal_max_age_ms * ms, 50 * ms,
                              rg_gate_spec_tag(rg_spec_sha256()));
    rg_gate_t gate{};
    rg_gate_init(&gate, t0);
    rg_gate_out_t out{};
    rg_gate_output(&gate, &gate_cfg, t0, &out);
    check(rc == 0 && gate.state == RG_GATE_LATCHED && out.reason == RG_GATE_OUT_LATCHED && !rg_gate_nonzero(&out),
          "a new gate is latched, output zero");

    // the CRC check value from rg_gate_core.h, and rg_freshness.h's inline code compiled as C++
    const char digits[] = "123456789";
    check(rg_gate_crc32(reinterpret_cast<const uint8_t *>(digits), 9) == 0xCBF43926u, "CRC-32 check value");
    rg_fresh_t fresh;
    rg_fresh_init(&fresh);
    int64_t first = rg_fresh_age_ns(&fresh, 5000000, 1000000u, 1, 0);  // the first trusted proposal sets the baseline
    int64_t later = rg_fresh_age_ns(&fresh, 9000000, 2000000u, 1, 0);  // one 3 ms slower: 3 ms old
    check(first == 0 && later == 3000000 && rg_fresh_age_us(later) == 3000u &&
              rg_fresh_age_us(RG_FRESH_STALE) == RG_FRESH_STALE_US,
          "proposal age");

    printf("LIB_CXX %d/%d %s (C++ %ld)\n", n_ok, n_all, n_ok == n_all ? "PASS" : "FAIL", static_cast<long>(__cplusplus));
    return n_ok == n_all ? 0 : 1;
}
