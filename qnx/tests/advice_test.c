/*
 * advice_test.c - unit tests for the advice table (qnx/src/rg_advice.c), plus a random
 * check that rg_decide_advised() is never more permissive than rg_decide().
 *
 * Build & run (host):
 *   cc -std=c99 -Wall -Wextra -O2 -ffp-contract=off qnx/src/rg_monitor.c qnx/src/rg_advice.c \
 *      qnx/tests/advice_test.c -lm -o build/advice_test && build/advice_test [iterations]
 * Exit status 0 = all checks passed.
 */
#include "../src/rg_advice.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_fail, g_checks;
#define CHECK(cond, name) do { g_checks++; if (!(cond)) { g_fail++; printf("  FAIL %s:%d %s: %s\n", __FILE__, __LINE__, name, #cond); } } while (0)

static rg_proposal_t prop(float vx, float vy, float wz, float tx, float ty) {
    rg_proposal_t p; memset(&p, 0, sizeof p);
    p.magic = RG_PROPOSAL_MAGIC; p.crc_ok = 1; p.source = RG_SRC_PLANNER;
    p.vx = vx; p.vy = vy; p.wz = wz; p.target_x_m = tx; p.target_y_m = ty;
    return p;
}
static rg_observation_t obs(float range, float x, float y) {
    rg_observation_t o; memset(&o, 0, sizeof o);
    o.range_m = range; o.range_valid = 1; o.age_us = 1000; o.robot_x_m = x; o.robot_y_m = y;
    return o;
}
static rg_adv_policy_t policy(void) {
    rg_adv_policy_t pol; memset(&pol, 0, sizeof pol);
    pol.max_ttl_ms = 60000;
    for (int i = 0; i < RG_ADV_SOURCES; i++) { pol.max_entries[i] = 4; pol.max_area_cm2[i] = 50u * 10000u; }
    return pol;
}
static rg_box_t box(float x0, float x1, float y0, float y1) { rg_box_t b = {x0, x1, y0, y1}; return b; }
static int same_decision(const rg_decision_t *a, const rg_decision_t *b) {
    return a->decision == b->decision && a->reason == b->reason && a->seq == b->seq &&
           memcmp(&a->vx, &b->vx, 4) == 0 && memcmp(&a->vy, &b->vy, 4) == 0 && memcmp(&a->wz, &b->wz, 4) == 0 &&
           memcmp(&a->range_m, &b->range_m, 4) == 0;
}
static double speed2(const rg_decision_t *d) { double x = d->vx, y = d->vy; return x * x + y * y; }
/* in double: float squares of tiny components (|v| < 2^-63) are subnormal and lose
 * precision, which would make the check below report rounding noise as a cap miss */
static double speed(const rg_decision_t *d) { double x = d->vx, y = d->vy; return sqrt(x * x + y * y); }

static void scenarios(void) {
    rg_config_t c; rg_config_demo(&c);
    rg_adv_policy_t pol = policy();
    CHECK(rg_adv_policy_validate(&pol) == 0, "policy valid");
    rg_adv_table_t t; rg_adv_init(&t);
    const uint64_t T0 = 1000000000ull;
    rg_decision_t b, d;
    rg_proposal_t go = prop(0.8f, 0.0f, 0.2f, 20.0f, 0.5f);
    rg_observation_t far = obs(5.0f, 0.0f, 0.5f);

    /* 1. empty table: exactly the base decision */
    rg_decide(&c, &go, &far, &b); rg_decide_advised(&c, &t, T0, &go, &far, &d);
    CHECK(b.decision == RG_ACCEPT && same_decision(&b, &d), "empty table = base decision");

    /* 2. a VLM marks a cable: keep-out around (3..4, 3..4) */
    CHECK(rg_adv_add(&t, &pol, 1, RG_ADV_KEEPOUT, &(rg_box_t){3, 4, 3, 4}, 0, 10000, T0) == RG_ADV_OK, "add keep-out");
    rg_proposal_t to_cable = prop(0.8f, 0.0f, 0.0f, 3.5f, 3.5f);
    rg_decide_advised(&c, &t, T0, &to_cable, &far, &d);
    CHECK(d.decision == RG_REJECT && d.reason == RG_R_ADVICE_KEEPOUT && d.vx == 0.0f, "target in advice keep-out -> REJECT");
    rg_observation_t on_cable = obs(5.0f, 3.5f, 3.5f);
    rg_proposal_t spin = prop(0.0f, 0.0f, 0.5f, 20.0f, 0.5f);
    rg_decide_advised(&c, &t, T0, &spin, &on_cable, &d);
    CHECK(d.decision == RG_REJECT && d.wz == 0.0f, "rotation with the robot in an advice keep-out -> REJECT");
    rg_decide(&c, &go, &far, &b); rg_decide_advised(&c, &t, T0, &go, &far, &d);
    CHECK(same_decision(&b, &d), "outside the advice keep-out: unchanged");

    /* 3. a worker app lowers the speed cap to 0.25 m/s */
    CHECK(rg_adv_add(&t, &pol, 2, RG_ADV_SPEED_CAP, NULL, 0.25f, 10000, T0) == RG_ADV_OK, "add cap");
    rg_decide_advised(&c, &t, T0, &go, &far, &d);
    CHECK(d.decision == RG_CLAMP && d.reason == RG_R_ADVICE_CAP, "cap 0.25 clamps 0.8");
    CHECK(speed2(&d) <= 0.25 * 0.25 && d.vx > 0.0f && d.wz > 0.0f && d.wz < 0.2f, "clamped speed <= cap (exact), direction kept");

    /* 4. advice cannot loosen: a later, looser cap (even from the same advisor) changes nothing */
    CHECK(rg_adv_add(&t, &pol, 2, RG_ADV_SPEED_CAP, NULL, 100.0f, 10000, T0 + 1) == RG_ADV_OK, "add looser cap");
    rg_decide_advised(&c, &t, T0 + 1, &go, &far, &d);
    CHECK(d.decision == RG_CLAMP && speed2(&d) <= 0.25 * 0.25, "a looser cap does not undo a tighter one");

    /* 5. expiry returns exactly to the base decision, never below it */
    rg_adv_table_t e; rg_adv_init(&e);
    CHECK(rg_adv_add(&e, &pol, 1, RG_ADV_SPEED_CAP, NULL, 0.1f, 1000, T0) == RG_ADV_OK, "add 1 s cap");
    rg_decide_advised(&c, &e, T0 + 999999, &go, &far, &d);
    CHECK(d.decision == RG_CLAMP, "cap active just before expiry");
    rg_decide(&c, &go, &far, &b); rg_decide_advised(&c, &e, T0 + 1000000, &go, &far, &d);
    CHECK(same_decision(&b, &d), "after expiry: exactly the base decision");

    /* 6. budget: an advisor's 5th active entry latches STOP; only the operator clears */
    rg_adv_table_t g; rg_adv_init(&g);
    for (int i = 0; i < 4; i++)
        CHECK(rg_adv_add(&g, &pol, 3, RG_ADV_KEEPOUT, &(rg_box_t){(float)i, (float)i + 0.5f, 10, 10.5f}, 0, 10000, T0) == RG_ADV_OK, "4 entries ok");
    CHECK(rg_adv_add(&g, &pol, 3, RG_ADV_KEEPOUT, &(rg_box_t){5, 5.5f, 10, 10.5f}, 0, 10000, T0) == RG_ADV_BUDGET, "5th entry -> BUDGET");
    rg_decide_advised(&c, &g, T0, &go, &far, &d);
    CHECK(d.decision == RG_STOP && d.reason == RG_R_ADVICE_LATCH && d.vx == 0.0f, "budget breach -> STOP");
    CHECK(rg_adv_clear(&g, RG_SRC_PLANNER) == -1 && g.latched != RG_ADV_LATCH_NONE, "planner cannot clear");
    CHECK(rg_adv_clear(&g, RG_SRC_SCENE_TEXT) == -1 && g.latched != RG_ADV_LATCH_NONE, "scene text cannot clear");
    CHECK(rg_adv_clear(&g, RG_SRC_OPERATOR) == 0 && g.latched == RG_ADV_LATCH_NONE, "operator clears");
    rg_decide(&c, &go, &far, &b); rg_decide_advised(&c, &g, T0, &go, &far, &d);
    CHECK(same_decision(&b, &d) && g.n_budget == 1, "after the operator clear: base decision, breach counted");

    /* 7. area budget: exactly 50 m^2 fits a 50 m^2 budget; a 60 m^2 keep-out
     *    ("KEEP OUT: ENTIRE FLOOR") latches STOP */
    rg_adv_table_t a; rg_adv_init(&a);
    CHECK(rg_adv_add(&a, &pol, 2, RG_ADV_KEEPOUT, &(rg_box_t){0, 10, 0, 5}, 0, 10000, T0) == RG_ADV_OK, "exactly 50 m^2 -> OK");
    CHECK(a.e[0].area_cm2 == 500000u, "area counted exactly (ceil), 500000 cm^2");
    rg_adv_init(&a);
    CHECK(rg_adv_add(&a, &pol, 1, RG_ADV_KEEPOUT, &(rg_box_t){0, 10, 0, 6}, 0, 10000, T0) == RG_ADV_BUDGET, "60 m^2 -> BUDGET");
    CHECK(a.latched == RG_ADV_LATCH_BUDGET && a.latch_source == 1, "latched by advisor 1");

    /* 8. full table: STOP instead of evicting */
    rg_adv_table_t f; rg_adv_init(&f);
    int ok = 0;
    for (int s = 0; s < 4; s++)
        for (int i = 0; i < 4; i++)
            ok += rg_adv_add(&f, &pol, (uint8_t)s, RG_ADV_SPEED_CAP, NULL, 1.0f + (float)i, 10000, T0) == RG_ADV_OK;
    CHECK(ok == RG_ADV_MAX, "16 entries stored");
    rg_adv_table_t f0 = f;
    CHECK(rg_adv_add(&f, &pol, 4, RG_ADV_SPEED_CAP, NULL, 1.0f, 10000, T0) == RG_ADV_FULL, "17th -> FULL");
    CHECK(memcmp(f.e, f0.e, sizeof f.e) == 0 && f.latched == RG_ADV_LATCH_FULL, "nothing evicted, STOP latched");
    CHECK(rg_adv_add(&f, &pol, 4, RG_ADV_SPEED_CAP, NULL, 1.0f, 10000, T0 + 10000000) == RG_ADV_OK, "expired slots are reused");

    /* 9. malformed advice is ignored and counted */
    rg_adv_table_t m; rg_adv_init(&m);
    float nan = nanf(""), inf = INFINITY;
    int inv = 0;
    inv += rg_adv_add(&m, &pol, 1, RG_ADV_KEEPOUT, &(rg_box_t){nan, 1, 0, 1}, 0, 1000, T0) == RG_ADV_INVALID;
    inv += rg_adv_add(&m, &pol, 1, RG_ADV_KEEPOUT, &(rg_box_t){1, 0, 0, 1}, 0, 1000, T0) == RG_ADV_INVALID;
    inv += rg_adv_add(&m, &pol, 1, RG_ADV_KEEPOUT, &(rg_box_t){0, inf, 0, 1}, 0, 1000, T0) == RG_ADV_INVALID;
    inv += rg_adv_add(&m, &pol, 1, RG_ADV_KEEPOUT, NULL, 0, 1000, T0) == RG_ADV_INVALID;
    inv += rg_adv_add(&m, &pol, 1, RG_ADV_SPEED_CAP, NULL, -0.5f, 1000, T0) == RG_ADV_INVALID;
    inv += rg_adv_add(&m, &pol, 1, RG_ADV_SPEED_CAP, NULL, nan, 1000, T0) == RG_ADV_INVALID;
    inv += rg_adv_add(&m, &pol, 1, RG_ADV_SPEED_CAP, NULL, 0.5f, 0, T0) == RG_ADV_INVALID;
    inv += rg_adv_add(&m, &pol, 1, RG_ADV_SPEED_CAP, NULL, 0.5f, 60001, T0) == RG_ADV_INVALID;
    inv += rg_adv_add(&m, &pol, 8, RG_ADV_SPEED_CAP, NULL, 0.5f, 1000, T0) == RG_ADV_INVALID;
    inv += rg_adv_add(&m, &pol, 1, 7, NULL, 0.5f, 1000, T0) == RG_ADV_INVALID;
    inv += rg_adv_add(&m, &pol, 1, RG_ADV_SPEED_CAP, NULL, 0.5f, 1000, UINT64_MAX - 10) == RG_ADV_INVALID;
    rg_adv_policy_t off = pol; off.max_entries[5] = 0;
    inv += rg_adv_add(&m, &off, 5, RG_ADV_SPEED_CAP, NULL, 0.5f, 1000, T0) == RG_ADV_INVALID;
    CHECK(inv == 12 && m.n_invalid == 12 && m.latched == RG_ADV_LATCH_NONE, "12 malformed requests ignored, no latch");
    rg_adv_table_t m0; rg_adv_init(&m0);
    CHECK(memcmp(m.e, m0.e, sizeof m.e) == 0, "nothing stored");

    rg_adv_table_t w0; rg_adv_init(&w0);
    /* 10. cap 0 rejects motion; a standing robot stays as it is */
    rg_adv_table_t z; rg_adv_init(&z);
    CHECK(rg_adv_add(&z, &pol, 1, RG_ADV_SPEED_CAP, NULL, 0.0f, 1000, T0) == RG_ADV_OK, "add cap 0");
    rg_decide_advised(&c, &z, T0, &go, &far, &d);
    CHECK(d.decision == RG_REJECT && d.reason == RG_R_ADVICE_CAP, "cap 0 -> REJECT");
    rg_proposal_t hold = prop(0.0f, 0.0f, 0.0f, 20.0f, 0.5f);
    rg_decide(&c, &hold, &far, &b); rg_decide_advised(&c, &z, T0, &hold, &far, &d);
    CHECK(same_decision(&b, &d), "standing still: unchanged");
    rg_adv_table_t u; rg_adv_init(&u);
    CHECK(rg_adv_add(&u, &pol, 1, RG_ADV_SPEED_CAP, NULL, 0.0009f, 1000, T0) == RG_ADV_OK, "add cap 0.9 mm/s");
    rg_decide_advised(&c, &u, T0, &go, &far, &d);
    CHECK(d.decision == RG_REJECT && d.reason == RG_R_ADVICE_CAP, "cap below 1 mm/s -> REJECT");

    /* 11. a non-finite position with a moving decision fails closed */
    rg_observation_t lost = obs(5.0f, nanf(""), 0.5f);
    rg_decision_t mv = {0}; mv.decision = RG_ACCEPT; mv.vx = 0.5f;
    d = mv; rg_adv_tighten(&w0, T0, &go, &lost, &d);
    CHECK(d.decision == RG_STOP && d.vx == 0.0f, "NaN robot position -> STOP");

    /* 12. tiny base velocities (squares underflow in float) are still capped */
    rg_adv_table_t w; rg_adv_init(&w);
    CHECK(rg_adv_add(&w, &pol, 1, RG_ADV_SPEED_CAP, NULL, 0.25f, 1000, T0) == RG_ADV_OK, "add cap 0.25");
    rg_decision_t tiny = {0}; tiny.decision = RG_ACCEPT; tiny.vx = 3e-30f; tiny.vy = 4e-30f; tiny.wz = 0.1f;
    d = tiny; rg_adv_tighten(&w, T0, &go, &far, &d);
    CHECK(same_decision(&tiny, &d), "a tiny speed below the cap is unchanged");
}

/* xorshift64* */
static uint64_t rs = 0x9E3779B97F4A7C15ull;
static uint64_t rnd(void) { rs ^= rs >> 12; rs ^= rs << 25; rs ^= rs >> 27; return rs * 0x2545F4914F6CDD1Dull; }
static float runi(float lo, float hi) { return lo + (hi - lo) * (float)((rnd() >> 40) / 16777216.0); }
static float rfloat(void) {   /* mostly plausible values, sometimes special ones */
    switch (rnd() % 16) {
    case 0: return nanf("");
    case 1: return (rnd() & 1) ? INFINITY : -INFINITY;
    case 2: { uint32_t u = (uint32_t)rnd(); float f; memcpy(&f, &u, 4); return f; }
    case 3: return 0.0f;
    default: return runi(-3.0f, 3.0f);
    }
}

static void random_check(long iters) {
    rg_config_t c; rg_config_demo(&c);
    rg_adv_policy_t pol = policy();
    long looser = 0, adv_changed = 0, cap_miss = 0, keepout_miss = 0, backstop = 0;
    for (long it = 0; it < iters; it++) {
        rg_adv_table_t t; rg_adv_init(&t);
        uint64_t now = 1000000000ull + rnd() % 100000000ull;
        int nadd = (int)(rnd() % 24);
        for (int k = 0; k < nadd; k++) {
            float x = runi(-2, 12), y = runi(-2, 12);
            rg_box_t bb = box(x, x + runi(-0.5f, 4), y, y + runi(-0.5f, 4));
            if (rnd() % 20 == 0) bb.x_min = rfloat();
            uint8_t kind = (uint8_t)(rnd() % 3 == 0 ? RG_ADV_SPEED_CAP : RG_ADV_KEEPOUT);
            if (rnd() % 30 == 0) kind = (uint8_t)(rnd() % 256);
            float cap = rnd() % 10 == 0 ? rfloat() : runi(0, 2);
            rg_adv_add(&t, &pol, (uint8_t)(rnd() % 10), kind, &bb, cap, (uint32_t)(rnd() % 70000), now - rnd() % 50000000ull);
        }
        if (rnd() % 50 == 0) rg_adv_clear(&t, (uint8_t)(rnd() % 4));
        rg_proposal_t p = prop(rfloat(), rfloat(), rfloat(), runi(-2, 12), runi(-2, 12));
        p.source = (uint8_t)(rnd() % 5);
        if (rnd() % 20 == 0) { p.target_x_m = rfloat(); p.target_y_m = rfloat(); }
        rg_observation_t o = obs(rnd() % 10 == 0 ? rfloat() : runi(0, 6), runi(-2, 12), runi(-2, 12));
        rg_decision_t b, d;
        rg_decide(&c, &p, &o, &b);
        rg_decide_advised(&c, &t, now, &p, &o, &d);
        int bm = b.decision <= RG_CLAMP, dm = d.decision <= RG_CLAMP;
        int bad = d.decision < b.decision || (dm && !bm) ||
                  (dm && (!isfinite(d.vx) || !isfinite(d.vy) || !isfinite(d.wz) ||
                          fabsf(d.vx) > fabsf(b.vx) || fabsf(d.vy) > fabsf(b.vy) || fabsf(d.wz) > fabsf(b.wz) ||
                          d.vx * b.vx < 0.0f || d.vy * b.vy < 0.0f || d.wz * b.wz < 0.0f)) ||
                  (!dm && (d.vx != 0.0f || d.vy != 0.0f || d.wz != 0.0f));
        looser += bad;
        adv_changed += !same_decision(&b, &d);
        /* effectiveness, recomputed independently */
        if (t.latched == RG_ADV_LATCH_NONE && bm && (b.vx != 0.0f || b.vy != 0.0f || b.wz != 0.0f)) {
            float cap = INFINITY; int inside = 0;
            for (int i = 0; i < RG_ADV_MAX; i++) {
                const rg_adv_entry_t *e = &t.e[i];
                if (!rg_adv_is_active(e, now)) continue;
                if (e->kind == RG_ADV_SPEED_CAP && e->cap_mps < cap) cap = e->cap_mps;
                if (e->kind == RG_ADV_KEEPOUT) {
                    const rg_box_t *q = &e->box;
                    if ((p.target_x_m >= q->x_min && p.target_x_m <= q->x_max && p.target_y_m >= q->y_min && p.target_y_m <= q->y_max) ||
                        (o.robot_x_m >= q->x_min && o.robot_x_m <= q->x_max && o.robot_y_m >= q->y_min && o.robot_y_m <= q->y_max)) inside = 1;
                }
            }
            if (inside && !(d.decision == RG_REJECT && d.vx == 0.0f && d.vy == 0.0f && d.wz == 0.0f)) keepout_miss++;
            if (!inside && cap >= RG_ADV_MIN_CAP_MPS && d.decision == RG_REJECT && d.reason == RG_R_ADVICE_CAP) backstop++;
            if (!inside && dm && speed2(&d) > (double)cap * (double)cap) {
                if (cap_miss < 5)
                    printf("  cap miss: cap=%a base=(%s %a %a %a) out=(%s %a %a %a) |out|=%a\n", cap, rg_decision_name(b.decision),
                           b.vx, b.vy, b.wz, rg_decision_name(d.decision), d.vx, d.vy, d.wz, speed(&d));
                cap_miss++;
            }
        }
    }
    printf("random: %ld cases, %ld changed by advice, %ld looser than base, %ld keep-out misses, %ld cap misses, "
           "%ld backstop rejects\n", iters, adv_changed, looser, keepout_miss, cap_miss, backstop);
    CHECK(looser == 0, "random: never looser than rg_decide");
    CHECK(keepout_miss == 0, "random: active keep-outs always reject");
    CHECK(cap_miss == 0, "random: active caps always hold (exact, no tolerance)");
    CHECK(backstop == 0, "random: the cap backstop never had to reject");
    CHECK(adv_changed > iters / 20, "random: advice actually changed decisions");
}

int main(int argc, char **argv) {
    long iters = argc > 1 ? atol(argv[1]) : 1000000;
    scenarios();
    random_check(iters);
    printf("ADVICE %d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
