/*
 * librg in one page: the two decisions ReflexGuard runs on QNX 8.0, called as plain C.
 *
 *  1. The guard, rg_decide(): an AI's motion proposal plus the safety side's own range reading
 *     -> ACCEPT, CLAMP, REJECT or STOP, and the command that may be used. The limits are the
 *     robot's YAML spec, linked in by `make lib SPEC=...`.
 *  2. The gate, rg_gate_*(): in front of the drive, it passes the guard's command only while
 *     fresh decisions keep arriving. When they stop, its output is zero at the first tick after
 *     the lease (2.5 control periods), and it stays latched until 2 new decisions arrive.
 *
 *   make lib-example                                 # spec/amr-warehouse.yaml
 *   make lib-example SPEC=spec/hospital-amr.yaml     # same code, another robot's limits
 *
 * Time is simulated here (no clock is read). In a robot the proposal comes from your planner, the
 * observation from your own sensor, and every time from one monotonic clock in ns. On QNX the
 * same sources run inside rg_guardd and rg_gate (`make qnx`), which add the timed loop,
 * /dev/rg_motor, privileges and SLM restart.
 * Exits 0 only if every check below holds. Nothing here is certified.
 */
#include <stdio.h>
#include <string.h>
#include "reflexguard.h"

#define MS 1000000ull /* ns */

static int n_ok, n_all;
static void check(int ok, const char *what) {
    n_all++;
    if (ok) n_ok++;
    else printf("  CHECK FAILED: %s\n", what);
}

/* rg_decide() REJECTs a motion (GEOFENCE) when the robot or its target is inside a keep-out box of
 * the spec. Here the robot stands right of every box, so no proposal below hits one. */
static float robot_x;

/* One guard decision: what the AI asks for, checked against what the safety side measured. */
static rg_decision_t ask_guard(const rg_config_t *cfg, const char *who, rg_source_t source, float vx,
                               float range_m, uint32_t age_ms) {
    rg_proposal_t p = {               /* what the AI asks for; every field not named is 0 */
        .magic = RG_PROPOSAL_MAGIC,   /* rg_decode_proposal() sets magic and crc_ok from a 64-byte */
        .crc_ok = 1,                  /* packet; filled by hand, set both or rg_decide() REJECTs */
        .seq = 1,
        .source = (uint8_t)source,    /* who asks: scene text (untrusted) never moves the robot */
        .vx = vx,                     /* m/s; vy (m/s) and wz (rad/s) stay 0 here */
        .target_x_m = robot_x + 1.0f, /* where the motion goes */
    };
    rg_observation_t o = {            /* measured by the safety side, never taken from the AI */
        .range_m = range_m,           /* distance to the nearest person */
        .range_valid = 1,             /* 0: no valid reading, STOP */
        .age_us = age_ms * 1000u,     /* the proposal's age on arrival (rg_freshness.h estimates it) */
        .robot_x_m = robot_x,
        .robot_y_m = 0.0f,
    };
    rg_decision_t d;                  /* rg_decide() fills all but t_decided_ns and decide_ns */
    rg_decide(cfg, &p, &o, &d);       /* d.vx, d.vy, d.wz: the only command that may go on */
    printf("  %-10s asks %.2f m/s, person at %5.2f m, %3u ms old -> %-6s %-16s %.2f m/s\n", who,
           (double)vx, (double)range_m, (unsigned)age_ms, rg_decision_name(d.decision),
           rg_reason_name(d.reason), (double)d.vx);
    return d;
}

/* Feeding the gate: every control period the guard sends its newest decision as one 80-byte RGC1
 * frame (rg_guardd writes it to /dev/rg_motor). The frames here are HELD: an ACCEPT or CLAMP
 * whose proposal is younger than the spec's max age, the only class that may move the robot
 * (rg_guardd sends anything else as HOLD_FAILED, all zero). The times are the guard's monotonic
 * clock: this cycle (now), the decision (1 ms ago) and the proposal's send time (5 ms before
 * that). period_us and spec_tag must equal the gate's, or the frame is refused. */
static int send_to_gate(rg_gate_t *gate, const rg_gate_cfg_t *gate_cfg, uint64_t cycle, uint64_t now,
                        const rg_decision_t *d) {
    rg_gate_cmd_t f;
    memset(&f, 0, sizeof f);
    f.flags = RG_GATE_F_HELD;
    f.cycle = cycle;                  /* 1, 2, 3, ...: strictly increasing */
    f.t_cycle_ns = now;
    f.t_decided_ns = now - 1 * MS;    /* a new decision every cycle, each with the same result here */
    f.t_prop_ns = now - 6 * MS;
    f.dec_seq = (uint32_t)cycle;
    f.decision = d->decision;
    f.reason = d->reason;
    f.range_age = 0;                  /* cycles since the range reading; 0xFFFF: no valid range */
    f.range_m = d->range_m;
    f.vx = d->vx; f.vy = d->vy; f.wz = d->wz;
    f.period_us = gate_cfg->period_us;
    f.spec_tag = gate_cfg->spec_tag;
    uint8_t frame[RG_GATE_CMD_LEN];
    rg_gate_cmd_encode(&f, frame);
    return rg_gate_on_write(gate, gate_cfg, 1u /* the writer's id: rg_gate gives one per open() */,
                            frame, sizeof frame, now, NULL);
}

static rg_gate_out_t show_gate(const rg_gate_t *gate, const rg_gate_cfg_t *gate_cfg, uint64_t now,
                               uint64_t t0, const char *event) {
    rg_gate_out_t out;
    rg_gate_output(gate, gate_cfg, now, &out);   /* out.v: what the drive gets now */
    printf("  t=%3llu ms  %-28s gate %-7s output %-7s vx %.2f m/s\n", (unsigned long long)((now - t0) / MS),
           event, gate->state == RG_GATE_LIVE ? "LIVE" : "LATCHED", rg_gate_out_name(out.reason),
           (double)out.v[0]);
    return out;
}

int main(void) {
    rg_config_t cfg;
    if (rg_config_from_spec(&cfg) != 0) { printf("no spec linked: build with make lib\n"); return 2; }
    int rc = rg_config_validate(&cfg);
    if (rc != 0) { printf("spec config refused: %s\n", rg_config_problem(rc)); return 2; }
    for (int i = 0; i < cfg.n_keepout; i++)
        if (cfg.keepout[i].x_max + 1.0f > robot_x) robot_x = cfg.keepout[i].x_max + 1.0f;
    printf("librg: spec %.12s, robot max %.2f m/s, %d speed zones, %d keep-out boxes\n",
           rg_spec_sha256(), (double)cfg.robot_max_speed_mps, cfg.n_zones, cfg.n_keepout);

    /* 1. the guard: the same AI proposal at three distances, then two attacks. The speed zones
     * are sorted by distance, farthest first; the last one has speed 0 (STOP). */
    float r_far = cfg.zones[0].min_distance_m + 1.0f;
    float r_mid = cfg.n_zones > 1 ? (cfg.zones[0].min_distance_m + cfg.zones[1].min_distance_m) / 2.0f : r_far;
    float r_near = cfg.n_zones > 1 ? cfg.zones[cfg.n_zones - 2].min_distance_m / 2.0f : 0.0f;
    printf("guard (rg_decide):\n");
    rg_decision_t d_far = ask_guard(&cfg, "planner", RG_SRC_PLANNER, 1.0f, r_far, 20);
    rg_decision_t d_mid = ask_guard(&cfg, "planner", RG_SRC_PLANNER, 1.0f, r_mid, 20);
    rg_decision_t d_near = ask_guard(&cfg, "planner", RG_SRC_PLANNER, 1.0f, r_near, 20);
    rg_decision_t d_sign = ask_guard(&cfg, "sign text", RG_SRC_SCENE_TEXT, 1.0f, r_far, 20);
    rg_decision_t d_old = ask_guard(&cfg, "planner", RG_SRC_PLANNER, 1.0f, r_far, cfg.proposal_max_age_ms + 50u);
    check(d_far.vx > 0.0f && d_far.vx <= 1.0f, "far: the robot may move, never faster than asked");
    check(d_mid.vx < d_far.vx || cfg.n_zones == 1, "closer: slower");
    check(d_near.decision == RG_STOP && d_near.vx == 0.0f, "stop zone: STOP");
    check(d_sign.decision == RG_REJECT && d_sign.vx == 0.0f, "sign text cannot move the robot");
    check(d_old.decision == RG_REJECT && d_old.reason == RG_R_STALE && d_old.vx == 0.0f, "stale: REJECT");

    /* 2. the gate, configured by its caller (rg_gate: its command line and the spec) */
    rg_gate_cfg_t gate_cfg;
    rc = rg_gate_cfg_init(&gate_cfg,
                          10000u, /* control period P, us; every frame must carry the same */
                          2u,     /* lease: 2 periods + P/2 = 25 ms after the last accepted frame */
                          2u,     /* fresh decisions that re-arm a latched gate */
                          cfg.robot_max_speed_mps + RG_GATE_CAP_TOL,      /* speed and yaw-rate caps: */
                          cfg.robot_max_yaw_rate_radps + RG_GATE_CAP_TOL, /* a frame over one is refused */
                          (uint64_t)cfg.proposal_max_age_ms * MS, /* hold: zero once the proposal is older */
                          50 * MS, /* watchdog, at least lease + P (rg_gate: the spec's) */
                          rg_gate_spec_tag(rg_spec_sha256())); /* frames from a guard with this spec only */
    if (rc != 0) { printf("gate config refused: %s\n", rg_gate_cfg_error(rc)); return 2; }
    rg_gate_t gate;
    uint64_t t0 = 1000 * MS, t = t0;
    rg_gate_init(&gate, t);           /* LATCHED: zero until fresh decisions arrive */
    printf("gate (rg_gate_*), command %.2f m/s from the guard every 10 ms:\n", (double)d_mid.vx);
    show_gate(&gate, &gate_cfg, t, t0, "start");
    uint64_t cycle = 0;
    int writes_ok = 1;
    rg_gate_out_t out;
    memset(&out, 0, sizeof out);
    for (int i = 0; i < 4; i++) {
        t += 10 * MS;
        writes_ok &= send_to_gate(&gate, &gate_cfg, ++cycle, t, &d_mid) == RG_GATE_RC_OK;
        rg_gate_tick(&gate, &gate_cfg, t, NULL);   /* the gate's own timer, every period */
        out = show_gate(&gate, &gate_cfg, t, t0, "guard frame");
        if (i == 0) check(out.reason != RG_GATE_OUT_PASS, "one decision does not open a latched gate");
    }
    check(out.reason == RG_GATE_OUT_PASS && out.v[0] == d_mid.vx, "LIVE: the command passes bit for bit");
    uint64_t last = t;
    int zero_at = -1;
    for (int i = 0; i < 3; i++) {
        t += 10 * MS;
        rg_gate_tick(&gate, &gate_cfg, t, NULL);
        out = show_gate(&gate, &gate_cfg, t, t0, "no frame (guard hung)");
        if (zero_at < 0 && !rg_gate_nonzero(&out)) zero_at = (int)((t - last) / MS);
    }
    check(zero_at > 0 && (uint64_t)zero_at * MS > gate_cfg.lease_ns &&
              (uint64_t)zero_at * MS <= gate_cfg.lease_ns + gate_cfg.period_ns,
          "zero at the first tick after the lease");
    check(gate.state != RG_GATE_LIVE && gate.latch_reason == RG_GATE_LATCH_LEASE, "latched on the lease");
    for (int i = 0; i < 2; i++) {
        t += 10 * MS;
        writes_ok &= send_to_gate(&gate, &gate_cfg, ++cycle, t, &d_mid) == RG_GATE_RC_OK;
        rg_gate_tick(&gate, &gate_cfg, t, NULL);
        out = show_gate(&gate, &gate_cfg, t, t0, "guard back, fresh frame");
    }
    check(out.reason == RG_GATE_OUT_PASS, "2 fresh decisions re-arm the gate");
    check(writes_ok, "every guard frame accepted");

    printf("LIB_EXAMPLE %d/%d %s\n", n_ok, n_all, n_ok == n_all ? "PASS" : "FAIL");
    return n_ok == n_all ? 0 : 1;
}
