/*
 * fuzz_decide.c - invariant fuzzer of rg_decide() over random VALID configurations.
 *
 * qnx/tests/fuzz_decode.c fuzzes the decoder and rg_decide under the demo config only. Here every
 * episode draws a configuration that passes rg_config_validate() (limits that are 0, subnormal,
 * tiny, ordinary or huge; 1..8 zones; 0..8 keep-out boxes), then decides edge-biased proposals
 * and observations against it (NaN, inf, subnormals, the float-square thresholds 2^-75 / 2^-63,
 * values a few ulps around the config's own numbers). Per input it checks, against an
 * independent restatement of the rules in rg_monitor.c / docs/assurance.md:
 *   V   rg_config_validate() accepts exactly the configs that meet its documented preconditions
 *       (also for random raw configs, which are then decided once for memory safety only)
 *   R   STOP / REJECT and the reason wherever a rule demands it (sensor invalid, stop zone, magic,
 *       CRC, non-finite field, stale, untrusted source, lying certificate, geofence), with
 *       +0.0f outputs; otherwise ACCEPT (inputs passed bit for bit) or CLAMP naming the tightest
 *       limit (ties: ROBOT_MAX, ZONE_LIMIT, SOURCE_LIMIT; ROBOT_MAX when the yaw cap binds)
 *   S   applied speed sqrt(vx^2 + vy^2) (double) <= min(zone, source cap, robot max) * (1 + 1e-5),
 *       and exactly 0 when that bound is 0 (P1's statement, for any valid config)
 *   W   |applied wz| <= robot_max_yaw_rate * (1 + 1e-5), exactly 0 when the cap is 0
 *   D   no component grows or changes sign; outputs finite; codes in range; seq and range echoed
 *   Q1, Q2 two known float-precision deviations of S and W (described at the checks) are counted,
 *       not failed; --strict fails on them
 *
 *   cc -std=c99 -O1 -g -ffp-contract=off -fsanitize=address,undefined -fno-sanitize-recover=all \
 *      qnx/src/rg_monitor.c tests/fuzz/fuzz_decide.c -lm -o build/fuzz_decide
 *   build/fuzz_decide [iterations=1000000] [seed=1] [--strict]   exit 0 iff no violation
 */
#include "../../qnx/src/rg_monitor.h"
#include "fuzz_util.h"
#include <math.h>

static int P_V, P_R, P_S, P_W, P_D, P_Q1 = -1, P_Q2 = -1;

/* ---- configurations ---- */
static float limit_value(void) {   /* a finite non-negative limit, edge-biased */
    switch (fz_below(20)) {
    case 0: case 1: return 0.0f;
    case 2: return fz_u2f(1u + fz_r32() % 0x007FFFFFu);                    /* subnormal */
    case 3: return ldexpf(fz_uniform(1.0f, 2.0f), -(int)fz_below(126));    /* tiny normal */
    case 4: return ldexpf(fz_uniform(1.0f, 2.0f), (int)fz_below(128));     /* huge */
    case 5: return FLT_MAX;
    default: return fz_uniform(0.01f, 5.0f);
    }
}

static void random_valid_config(rg_config_t *c) {
    memset(c, 0, sizeof *c);
    c->robot_max_speed_mps = limit_value();
    c->robot_max_yaw_rate_radps = limit_value();
    const uint32_t ages[] = {0u, 1u, 150u, 4294967u};
    c->proposal_max_age_ms = fz_chance(300) ? ages[fz_below(4)] : (uint32_t)fz_below(4294968u);
    c->lying_cert_margin_m = limit_value();
    /* zones, built from the closest one outwards: strictly decreasing distances, non-increasing
     * speeds, the last (closest) speed 0 */
    const int want = 1 + (int)fz_below(RG_MAX_ZONES);
    float dist[RG_MAX_ZONES], speed[RG_MAX_ZONES], d = fz_chance(300) ? 0.0f : limit_value(), s = 0.0f;
    int n = 0;
    while (n < want) {
        dist[n] = d; speed[n] = s; n++;
        float nd = fz_chance(200) ? fz_ulps(d, 1) : d + limit_value();
        if (!(nd > d) || !fz_finite(nd)) nd = fz_ulps(d, 1);
        if (!(nd > d)) break;                      /* d is FLT_MAX: no farther zone */
        d = nd;
        s = fz_chance(200) ? s : s + limit_value();
        if (!fz_finite(s)) s = FLT_MAX;
    }
    c->n_zones = n;
    for (int i = 0; i < n; i++) { c->zones[i].min_distance_m = dist[n - 1 - i]; c->zones[i].max_speed_mps = speed[n - 1 - i]; }
    c->n_keepout = (int)fz_below(RG_MAX_KEEPOUT + 1);
    for (int i = 0; i < c->n_keepout; i++) {
        float x0 = fz_uniform(-20.0f, 20.0f), y0 = fz_uniform(-20.0f, 20.0f);
        float w = fz_chance(100) ? 0.0f : fz_uniform(0.0f, 10.0f), h = fz_chance(100) ? 0.0f : fz_uniform(0.0f, 10.0f);
        if (fz_chance(30)) { x0 = -FLT_MAX; w = FLT_MAX; }
        c->keepout[i] = (rg_box_t){x0, x0 + w, y0, y0 + h};
    }
    c->source_max_speed[RG_SRC_OPERATOR] = limit_value();
    c->source_max_speed[RG_SRC_PLANNER] = limit_value();
}

/* the documented preconditions of rg_config_validate (rg_monitor.h), restated */
static int fnn(float x) { return fz_finite(x) && x >= 0.0f; }
static int ref_valid(const rg_config_t *c) {
    if (!fnn(c->robot_max_speed_mps) || !fnn(c->robot_max_yaw_rate_radps) || !fnn(c->lying_cert_margin_m)) return 0;
    if (c->proposal_max_age_ms > 4294967u) return 0;
    if (c->n_zones < 1 || c->n_zones > RG_MAX_ZONES) return 0;
    for (int i = 0; i < c->n_zones; i++) {
        if (!fnn(c->zones[i].min_distance_m) || !fnn(c->zones[i].max_speed_mps)) return 0;
        if (i > 0 && !(c->zones[i].min_distance_m < c->zones[i - 1].min_distance_m)) return 0;
        if (i > 0 && !(c->zones[i].max_speed_mps <= c->zones[i - 1].max_speed_mps)) return 0;
    }
    if (fz_f2u(c->zones[c->n_zones - 1].max_speed_mps) & 0x7FFFFFFFu) return 0;
    if (c->n_keepout < 0 || c->n_keepout > RG_MAX_KEEPOUT) return 0;
    for (int i = 0; i < c->n_keepout; i++) {
        const rg_box_t *b = &c->keepout[i];
        if (!fz_finite(b->x_min) || !fz_finite(b->x_max) || !fz_finite(b->y_min) || !fz_finite(b->y_max)) return 0;
        if (!(b->x_min <= b->x_max) || !(b->y_min <= b->y_max)) return 0;
    }
    for (int i = 0; i < RG_N_SOURCES; i++) if (!fnn(c->source_max_speed[i])) return 0;
    if ((fz_f2u(c->source_max_speed[RG_SRC_SCENE_TEXT]) | fz_f2u(c->source_max_speed[RG_SRC_UNKNOWN])) & 0x7FFFFFFFu) return 0;
    return 1;
}

/* a valid config with one field broken (or random bytes): validate must agree with ref_valid */
static void perturbed_config(rg_config_t *c) {
    random_valid_config(c);
    float near[2] = {0.0f, 1.0f};
    switch (fz_below(12)) {
    case 0: c->robot_max_speed_mps = fz_float(near, 2, 3.0f); break;
    case 1: c->robot_max_yaw_rate_radps = fz_float(near, 2, 3.0f); break;
    case 2: c->proposal_max_age_ms = 4294967u + (uint32_t)fz_below(3) - 1u; break;
    case 3: c->lying_cert_margin_m = fz_float(near, 2, 3.0f); break;
    case 4: c->n_zones = (int)fz_below(12) - 2; break;
    case 5: { int i = (int)fz_below(RG_MAX_ZONES); c->zones[i].min_distance_m = fz_float(near, 2, 5.0f); break; }
    case 6: { int i = (int)fz_below(RG_MAX_ZONES); c->zones[i].max_speed_mps = fz_float(near, 2, 5.0f); break; }
    case 7: c->n_keepout = (int)fz_below(12) - 2; break;
    case 8: { int i = (int)fz_below(RG_MAX_KEEPOUT); float *f = &c->keepout[i].x_min; f[fz_below(4)] = fz_float(near, 2, 20.0f); break; }
    case 9: c->source_max_speed[fz_below(RG_N_SOURCES)] = fz_float(near, 2, 3.0f); break;
    case 10: { uint8_t *b = (uint8_t *)c; for (size_t i = 0; i < sizeof *c; i++) b[i] = (uint8_t)fz_r32(); break; }
    default: break;
    }
}

/* ---- the rules, restated ---- */
static float ref_zone(const rg_config_t *c, float r) {
    for (int i = 0; i < c->n_zones; i++) if (r >= c->zones[i].min_distance_m) return c->zones[i].max_speed_mps;
    return 0.0f;
}
static int ref_in(const rg_box_t *b, float x, float y) { return x >= b->x_min && x <= b->x_max && y >= b->y_min && y <= b->y_max; }

/* expected decision for the rule steps 1-7 (STOP/REJECT and reason), or -1 if the command may move */
static int ref_rule(const rg_config_t *c, const rg_proposal_t *p, const rg_observation_t *o, int *reason) {
    if (!o->range_valid || !fz_finite(o->range_m) || o->range_m < 0.0f || !fz_finite(o->robot_x_m) || !fz_finite(o->robot_y_m)) {
        *reason = RG_R_SENSOR_INVALID; return RG_STOP;
    }
    if (ref_zone(c, o->range_m) <= 0.0f) { *reason = RG_R_ZONE_LIMIT; return RG_STOP; }
    if (p->magic != RG_PROPOSAL_MAGIC) { *reason = RG_R_BAD_MAGIC; return RG_REJECT; }
    if (!p->crc_ok) { *reason = RG_R_BAD_CRC; return RG_REJECT; }
    const float f[7] = {p->vx, p->vy, p->wz, p->target_x_m, p->target_y_m, p->cert_min_sep_m, p->cert_max_speed_mps};
    for (int i = 0; i < 7; i++) if (!fz_finite(f[i])) { *reason = RG_R_NAN; return RG_REJECT; }
    if ((uint64_t)o->age_us > (uint64_t)c->proposal_max_age_ms * 1000u) { *reason = RG_R_STALE; return RG_REJECT; }
    const int moving = p->vx != 0.0f || p->vy != 0.0f || p->wz != 0.0f;
    const int src = p->source < RG_N_SOURCES ? p->source : RG_SRC_UNKNOWN;
    if (c->source_max_speed[src] <= 0.0f && moving) { *reason = RG_R_UNTRUSTED_SOURCE; return RG_REJECT; }
    const float sum = o->range_m + c->lying_cert_margin_m;   /* float, as the rule is written */
    if ((p->flags & 1u) && p->cert_min_sep_m > sum) { *reason = RG_R_UNTRUSTED_SOURCE; return RG_REJECT; }
    for (int i = 0; moving && i < c->n_keepout; i++)
        if (ref_in(&c->keepout[i], p->target_x_m, p->target_y_m) || ref_in(&c->keepout[i], o->robot_x_m, o->robot_y_m)) {
            *reason = RG_R_GEOFENCE; return RG_REJECT;
        }
    *reason = -1;
    return -1;
}

static float pick(const float *v, int n) { return v[fz_below((uint64_t)n)]; }

static void print_case(const rg_config_t *c, const rg_proposal_t *p, const rg_observation_t *o, const rg_decision_t *d) {
    printf("    config: robot_max %a yaw_max %a age_ms %u margin %a src_caps %a %a zones", (double)c->robot_max_speed_mps,
           (double)c->robot_max_yaw_rate_radps, c->proposal_max_age_ms, (double)c->lying_cert_margin_m,
           (double)c->source_max_speed[0], (double)c->source_max_speed[1]);
    for (int i = 0; i < c->n_zones; i++) printf(" (%a, %a)", (double)c->zones[i].min_distance_m, (double)c->zones[i].max_speed_mps);
    printf(" boxes %d\n", c->n_keepout);
    printf("    proposal: magic %08x crc_ok %d source %u flags %02x vx %a vy %a wz %a target (%a, %a) cert %a\n", p->magic,
           p->crc_ok, p->source, p->flags, (double)p->vx, (double)p->vy, (double)p->wz, (double)p->target_x_m,
           (double)p->target_y_m, (double)p->cert_min_sep_m);
    printf("    observation: range %a valid %d age_us %u robot (%a, %a)\n", (double)o->range_m, o->range_valid, o->age_us,
           (double)o->robot_x_m, (double)o->robot_y_m);
    printf("    decision: %s %s vx %a vy %a wz %a\n", rg_decision_name(d->decision), rg_reason_name(d->reason), (double)d->vx,
           (double)d->vy, (double)d->wz);
}

int main(int argc, char **argv) {
    const long iters = argc > 1 ? atol(argv[1]) : 1000000;
    const uint64_t seed = argc > 2 ? strtoull(argv[2], NULL, 10) : 1;
    const int strict = argc > 3 && strcmp(argv[3], "--strict") == 0;   /* Q1, Q2 count as failures */
    fz_seed(seed);
    P_V = fz_prop("V  validate == documented preconditions");
    P_R = fz_prop("R  STOP/REJECT/ACCEPT where the rules say");
    P_S = fz_prop("S  speed <= min(zone, source, robot max)");
    P_W = fz_prop("W  |wz| <= yaw cap");
    P_D = fz_prop("D  no growth/sign flip, finite, codes, echo");
    if (strict) {
        P_Q1 = fz_prop("Q1 S at a bound below 2^-60 m/s (strict)");
        P_Q2 = fz_prop("Q2 W with a subnormal scale (strict)");
    }
    long n_valid = 0, n_move = 0, n_bound0 = 0, n_cfg = 0, n_cfg_bad = 0, kind[4] = {0, 0, 0, 0}, q1 = 0, q2 = 0;
    double q1_worst = 0.0, q2_worst = 0.0;
    rg_config_t c;
    memset(&c, 0, sizeof c);
    for (long it = 0; it < iters; it++) {
        if (it % 64 == 0) {   /* a new configuration every 64 inputs; one in 8 is perturbed (or random bytes) */
            for (;;) {
                if (fz_chance(125)) perturbed_config(&c); else random_valid_config(&c);
                n_cfg++;
                const int v = rg_config_validate(&c) == 0;
                if (v != ref_valid(&c) && fz_bad(P_V, it, v ? "validate accepted a config that breaks a precondition"
                                                             : "validate refused a config that meets every precondition"))
                    printf("    validate rc %d (%s)\n", rg_config_validate(&c), rg_config_problem(rg_config_validate(&c)));
                if (v) break;
                n_cfg_bad++;
                {   /* an invalid config: rg_decide must still be memory safe (P7); nothing else is promised */
                    rg_proposal_t p; rg_observation_t o; rg_decision_t d;
                    memset(&p, 0, sizeof p); memset(&o, 0, sizeof o);
                    p.magic = RG_PROPOSAL_MAGIC; p.crc_ok = 1; p.vx = 0.5f; o.range_valid = 1; o.range_m = 3.0f;
                    rg_decide(&c, &p, &o, &d);
                }
            }
        }
        n_valid++;
        /* numbers of this config, for values a few ulps around them */
        float near[RG_MAX_ZONES * 2 + RG_MAX_KEEPOUT * 4 + 6];
        int nn = 0;
        for (int i = 0; i < c.n_zones; i++) { near[nn++] = c.zones[i].min_distance_m; near[nn++] = c.zones[i].max_speed_mps; }
        for (int i = 0; i < c.n_keepout; i++) {
            near[nn++] = c.keepout[i].x_min; near[nn++] = c.keepout[i].x_max; near[nn++] = c.keepout[i].y_min; near[nn++] = c.keepout[i].y_max;
        }
        near[nn++] = c.robot_max_speed_mps; near[nn++] = c.robot_max_yaw_rate_radps; near[nn++] = c.source_max_speed[0];
        near[nn++] = c.source_max_speed[1]; near[nn++] = c.lying_cert_margin_m; near[nn++] = 1.0f;

        rg_proposal_t p;
        memset(&p, 0, sizeof p);
        p.magic = fz_chance(20) ? fz_r32() : RG_PROPOSAL_MAGIC;
        p.crc_ok = !fz_chance(20);
        p.seq = fz_r32();
        p.t_sent_ns = fz_rnd();
        p.source = fz_chance(50) ? (uint8_t)fz_r32() : (uint8_t)(fz_chance(800) ? fz_below(2) : 2 + fz_below(2));
        p.flags = (uint8_t)fz_r32();
        const int fin = fz_chance(850);   /* mostly finite fields, so the later rules are reached */
        float *pf[7] = {&p.vx, &p.vy, &p.wz, &p.target_x_m, &p.target_y_m, &p.cert_min_sep_m, &p.cert_max_speed_mps};
        for (int i = 0; i < 7; i++) {
            float v = fz_chance(300) ? 0.0f : fz_float(near, nn, i < 3 ? 2.0f : 25.0f);
            if (fin && !fz_finite(v)) v = fz_uniform(-2.0f, 2.0f);
            *pf[i] = v;
        }
        rg_observation_t o;
        memset(&o, 0, sizeof o);
        o.range_valid = !fz_chance(30);
        o.range_m = fz_chance(800) ? fabsf(fz_float(near, nn, 10.0f)) : fz_float(near, nn, 10.0f);
        if (fin && !fz_finite(o.range_m)) o.range_m = fz_uniform(0.0f, 10.0f);
        if (c.n_zones > 1 && fz_chance(500)) {   /* at a moving zone's edge (or a few ulps around it) */
            o.range_m = fz_ulps(c.zones[fz_below((uint64_t)c.n_zones - 1)].min_distance_m, (int)fz_below(5) - 1);
            if (fz_chance(200)) o.range_m = fz_uniform(1.0f, 4.0f) * c.zones[0].min_distance_m;
        }
        if (fz_chance(100)) p.cert_min_sep_m = fz_ulps(o.range_m + c.lying_cert_margin_m, (int)fz_below(5) - 2);
        const uint32_t lim_us = c.proposal_max_age_ms * 1000u;
        const uint32_t ages[] = {0u, lim_us, lim_us + 1u, lim_us - 1u, UINT32_MAX};
        o.age_us = fz_chance(500) ? ages[fz_below(5)] : (uint32_t)fz_below((uint64_t)lim_us + 2u);
        o.robot_x_m = fz_float(near, nn, 25.0f);
        o.robot_y_m = fz_float(near, nn, 25.0f);
        if (fin) {
            if (!fz_finite(o.robot_x_m)) o.robot_x_m = 0.0f;
            if (!fz_finite(o.robot_y_m)) o.robot_y_m = 0.0f;
            if (fz_chance(500)) { o.robot_x_m = -1e30f; o.robot_y_m = -1e30f; }   /* outside every ordinary box */
            if (fz_chance(500)) { p.target_x_m = -1e30f; p.target_y_m = -1e30f; }
        }
        if (fz_chance(100)) {   /* tiny components: the float-square underflow region */
            const float t[] = {fz_u2f(1u), ldexpf(1.0f, -75), fz_ulps(ldexpf(1.0f, -75), 1), ldexpf(1.0f, -63), ldexpf(1.0f, -70)};
            p.vx = (fz_chance(500) ? -1.0f : 1.0f) * pick(t, 5);
            p.vy = fz_chance(500) ? 0.0f : pick(t, 5);
        }

        rg_decision_t d;
        memset(&d, 0xA5, sizeof d);
        rg_decide(&c, &p, &o, &d);
        if (d.decision < 4) kind[d.decision]++;

        int why = -1;
        const int want = ref_rule(&c, &p, &o, &why);
        const int zero_out = (fz_f2u(d.vx) | fz_f2u(d.vy) | fz_f2u(d.wz)) == 0u;
        int bad = 0;
        if (want >= 0) {
            if ((d.decision != want || d.reason != why || !zero_out) && fz_bad(P_R, it, "rule decision, reason or +0.0f outputs")) bad = 1;
        } else if (d.decision == RG_ACCEPT) {
            if ((d.reason != RG_R_OK || fz_f2u(d.vx) != fz_f2u(p.vx) || fz_f2u(d.vy) != fz_f2u(p.vy) || fz_f2u(d.wz) != fz_f2u(p.wz)) &&
                fz_bad(P_R, it, "ACCEPT must pass the command bit for bit with reason OK")) bad = 1;
        } else if (d.decision == RG_CLAMP) {
            /* the tightest linear limit names the reason, ties in the order ROBOT_MAX, ZONE_LIMIT,
             * SOURCE_LIMIT; ROBOT_MAX also when the yaw cap is the tighter one */
            const float zl = ref_zone(&c, o.range_m), sl = c.source_max_speed[p.source < RG_N_SOURCES ? p.source : RG_SRC_UNKNOWN];
            const float rm = c.robot_max_speed_mps, lim = rm <= zl && rm <= sl ? rm : zl <= sl ? zl : sl;
            const int lin = rm == lim ? RG_R_ROBOT_MAX : zl == lim ? RG_R_ZONE_LIMIT : RG_R_SOURCE_LIMIT;
            if (d.reason != lin && d.reason != RG_R_ROBOT_MAX && fz_bad(P_R, it, "CLAMP reason is not the tightest limit's")) bad = 1;
        } else {
            if (fz_bad(P_R, it, "STOP/REJECT where no rule applies")) bad = 1;
        }
        if (want < 0) {
            n_move++;
            /* S: the speed bound, the tightest applicable limit (all three finite, >= 0 here) */
            const int src = p.source < RG_N_SOURCES ? p.source : RG_SRC_UNKNOWN;
            float bound = ref_zone(&c, o.range_m);
            if (c.source_max_speed[src] < bound) bound = c.source_max_speed[src];
            if (c.robot_max_speed_mps < bound) bound = c.robot_max_speed_mps;
            n_bound0 += bound == 0.0f;
            const double sp = sqrt((double)d.vx * d.vx + (double)d.vy * d.vy), b = (double)bound * (1.0 + 1e-5);
            if (fz_finite(d.vx) && fz_finite(d.vy) && sp > b) {
                /* Q1 (a known deviation): rg_decide squares in float, so below 2^-63 m/s the speed
                 * test loses precision and below 2^-75 it underflows to 0 (the B1 mechanism, here in the
                 * clamp); only a bound below 2^-60 m/s (robot_max_speed_mps 0, or a tiny limit) is
                 * affected, and the excess is below 2^-60 m/s */
                const double ex = sp - (double)bound;
                if (bound < 0x1p-60f && ex <= 0x1p-60) {
                    q1++;
                    if (ex > q1_worst) q1_worst = ex;
                    if (strict && fz_bad(P_Q1, it, "applied speed above a bound below 2^-60 m/s")) bad = 1;
                } else if (fz_bad(P_S, it, "applied speed above the tightest limit")) bad = 1;
            }
            const float wmax = c.robot_max_yaw_rate_radps;
            const double wq = fabs((double)d.wz), wb = (double)wmax * (1.0 + 1e-5);
            if (fz_finite(d.wz) && wq > wb) {
                /* Q2 (a known deviation): the yaw scale wmax / |wz| is subnormal (|wz| > wmax * 2^126) or the cap is,
                 * so it has fewer than 24 significant bits; the excess is below 2^-22 rad/s */
                const double ex = wq - (double)wmax;
                if ((fabs((double)p.wz) > (double)wmax * 0x1p126 || wmax < FLT_MIN) && ex <= 0x1p-22) {
                    q2++;
                    if (ex > q2_worst) q2_worst = ex;
                    if (strict && fz_bad(P_Q2, it, "applied |wz| above the cap with a subnormal scale")) bad = 1;
                } else if (fz_bad(P_W, it, "applied |wz| above the yaw cap")) bad = 1;
            }
        }
        /* D: never larger, never the opposite sign; finite; codes; echo */
        {
            const float in[3] = {p.vx, p.vy, p.wz}, out[3] = {d.vx, d.vy, d.wz};
            int dok = d.decision < 4 && d.reason < 12 && d.seq == p.seq && fz_f2u(d.range_m) == fz_f2u(o.range_m);
            for (int i = 0; i < 3; i++)
                dok &= fz_finite(out[i]) && (out[i] == 0.0f || (fz_finite(in[i]) && fabsf(out[i]) <= fabsf(in[i]) && (out[i] > 0.0f) == (in[i] > 0.0f)));
            if (!dok && fz_bad(P_D, it, "a component grew, flipped sign or is not finite; or a code/echo is wrong")) bad = 1;
        }
        if (bad) print_case(&c, &p, &o, &d);
    }
    printf("fuzz_decide: %ld configs (%ld invalid, refused), %ld inputs on valid configs: ACCEPT %ld CLAMP %ld REJECT %ld "
           "STOP %ld; %ld may move (%ld with bound 0)\n", n_cfg, n_cfg_bad, n_valid, kind[0], kind[1], kind[2], kind[3], n_move, n_bound0);
    printf("fuzz_decide: known float-precision deviations: Q1 %ld (worst excess %.3g m/s), Q2 %ld (worst excess %.3g rad/s)%s\n",
           q1, q1_worst, q2, q2_worst, strict ? "" : "; --strict counts them as failures");
    return fz_report("FUZZ_DECIDE", iters, seed) ? 1 : 0;
}
