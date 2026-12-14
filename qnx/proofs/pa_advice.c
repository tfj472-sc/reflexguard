/* PA: the advice table (qnx/src/rg_advice.c) can only tighten the guard.
 *
 * Everything is nondeterministic: every float is any binary32 bit pattern (NaN, +-inf,
 * subnormals), every one of the RG_ADV_MAX table slots holds arbitrary contents (any
 * kind byte, source, expiry, box, area, cap), the latch byte is arbitrary, time is any
 * uint64, and the base decision is arbitrary. Because the properties hold for ANY table
 * state, they hold for every state the table can reach, whatever sequence of advice,
 * expiries and clears led there. With -DPA_ANY_SQRT, sqrt (double) returns ANY double,
 * so the properties hold for every sqrt implementation, correct or not.
 *
 * -DPA_TIGHTEN (rg_adv_tighten on an arbitrary base decision)
 *   PA1  never more permissive: the decision code never goes down (ACCEPT < CLAMP <
 *        REJECT < STOP); if motion is still allowed, the base allowed it and every
 *        velocity component is finite, no larger in magnitude than the base component
 *        and not in the opposite direction; if motion is not allowed, all are 0; seq,
 *        the time fields and range_m are untouched (later stages read range_m).
 *   PA2  a latched table (full, or an advisor over budget) gives STOP with zero velocity.
 *   PA3  with no latch and no active entry, a well-formed base decision (what rg_decide
 *        produces) comes out bit for bit unchanged: expired advice returns exactly to
 *        the spec baseline.
 *   PA7  effective: no motion if the robot or the target is inside an active keep-out,
 *        an active cap is below 1 mm/s, or a position is not finite; a moving base then
 *        becomes REJECT (or STOP for a non-finite position).
 *   PA8  effective: with active caps (all >= 1 mm/s), a decision that allows motion has
 *        vx^2 + vy^2 <= cap^2 for the smallest cap (squares exact in double).
 * -DPA_ADD (rg_adv_add), any policy, box pointer NULL or not
 *   PA4  the outcome is exactly as specified (restated here independently): malformed ->
 *        INVALID; over the advisor's entry or area budget -> BUDGET and STOP latched; no
 *        free slot -> FULL and STOP latched; otherwise OK. An entry active at that time is
 *        never changed or removed; the latch is never cleared or changed; nothing is
 *        stored unless OK; OK stores exactly the requested advice (box or cap bit for bit,
 *        expiry = now + ttl) in a slot that held no active entry.
 *   PA6  the counted area covers the box (ceil, in cm^2); OK only within both budgets and
 *        within the policy's maximum TTL.
 * -DPA_CLEAR (rg_adv_clear)
 *   PA5  any caller other than the operator changes nothing; the operator clears every
 *        entry and the latch.
 * -DPA_COMPOSE (rg_decide, then rg_adv_tighten, any validated config)
 *   PAC  PA1, PA2, PA7, PA8 on the guard's real decision path. rg_decide_advised is
 *        exactly these two calls; the harness makes them itself because CBMC's sqrtf
 *        model picks any of several roots of a subnormal argument independently in each
 *        call, so two separate rg_decide calls would not be comparable.
 * -DPA_ADVISED (one call of rg_decide_advised, any validated config)
 *   PAD  PA2, PA7, PA8 on rg_decide_advised itself (catches a wrapper that skips advice).
 * -DPA_COVER=n with any mode: reachability checks that must FAIL (anti-vacuity). A cover
 *   build checks only its COVER assertion (CBMC checks assertions, it does not assume
 *   them, so leaving the others out changes nothing about what is reachable).
 * -DPA_GROUP=n checks one group only, so a long proof runs as smaller parallel jobs:
 *   1 = PA1, 2 = PA2 and PA7, 3 = PA3, 8 = PA8 (default 0 = all).
 *
 * PA8 and the cap test. rg_advice.c tests "vx^2 + vy^2 <= cap^2" (in double) through one
 * function, within_cap, before clamping and on the clamped output. With -DRG_ADV_PROOF_UF
 * both rg_advice.c and this harness use an uninterpreted function instead: a predicate CBMC
 * knows nothing about except that equal arguments give equal results. PA8 proven that way
 * says: every output that may move passes the cap test for the smallest active cap, for ANY
 * cap test; so also for within_cap, whose body is the formula above. Without it the solver
 * must show that two separate double multipliers agree on equal inputs, which is slow.
 */
#include "rg_proof_common.h"
#include "rg_advice.h"
#include <stdbool.h>

bool nondet_bool(void);

#ifndef PA_GROUP
#ifdef PA_COVER
#define PA_GROUP (-1)
#else
#define PA_GROUP 0
#endif
#endif
#define G(n) (PA_GROUP == 0 || PA_GROUP == (n))

#ifdef RG_ADV_PROOF_UF
int __CPROVER_uninterpreted_within_cap(float vx, float vy, float cap);
#define pa8_within __CPROVER_uninterpreted_within_cap
#else
static int pa8_within(float vx, float vy, float cap) {
    double x = vx, y = vy, c = cap;
    return x * x + y * y <= c * c;
}
#endif

#ifdef PA_ANY_SQRT
/* rg_adv_tighten computes the speed with sqrt (double) */
double sqrt(double x) { (void)x; uint64_t u = nondet_u64(); double r; memcpy(&r, &u, sizeof r); return r; }
#endif

static int same_bits(float a, float b) { return memcmp(&a, &b, sizeof a) == 0; }

static void any_box(rg_box_t *b) {
    b->x_min = any_float(); b->x_max = any_float(); b->y_min = any_float(); b->y_max = any_float();
}

static void any_table(rg_adv_table_t *t) {
    memset(t, 0, sizeof *t);
    for (int i = 0; i < RG_ADV_MAX; i++) {
        rg_adv_entry_t *e = &t->e[i];
        e->kind = nondet_u8(); e->source = nondet_u8(); e->expires_us = nondet_u64();
        any_box(&e->box); e->area_cm2 = nondet_u32(); e->cap_mps = any_float();
    }
    t->latched = nondet_u8(); t->latch_source = nondet_u8();
    t->n_invalid = nondet_u32(); t->n_budget = nondet_u32(); t->n_full = nondet_u32();
}

static void any_valid_config(rg_config_t *c) {
    c->robot_max_speed_mps = any_float(); c->robot_max_yaw_rate_radps = any_float();
    c->proposal_max_age_ms = nondet_u32(); c->lying_cert_margin_m = any_float();
    c->n_zones = nondet_int(); c->n_keepout = nondet_int();
    for (int i = 0; i < RG_MAX_ZONES; i++) { c->zones[i].min_distance_m = any_float(); c->zones[i].max_speed_mps = any_float(); }
    for (int i = 0; i < RG_MAX_KEEPOUT; i++) any_box(&c->keepout[i]);
    for (int i = 0; i < RG_N_SOURCES; i++) c->source_max_speed[i] = any_float();
    __CPROVER_assume(rg_config_validate(c) == 0);
}

/* Spec restatements, independent of the implementation. */
static int spec_active(const rg_adv_entry_t *e, uint64_t now) {
    return (e->kind == RG_ADV_KEEPOUT || e->kind == RG_ADV_SPEED_CAP) && now < e->expires_us;
}
static int spec_in(const rg_box_t *b, float x, float y) {
    return x >= b->x_min && x <= b->x_max && y >= b->y_min && y <= b->y_max;
}
static int same_entry(const rg_adv_entry_t *a, const rg_adv_entry_t *b) {
    return a->kind == b->kind && a->source == b->source && a->expires_us == b->expires_us &&
           same_bits(a->box.x_min, b->box.x_min) && same_bits(a->box.x_max, b->box.x_max) &&
           same_bits(a->box.y_min, b->box.y_min) && same_bits(a->box.y_max, b->box.y_max) &&
           a->area_cm2 == b->area_cm2 && same_bits(a->cap_mps, b->cap_mps);
}
static int is_zero(const rg_decision_t *d) { return d->vx == 0.0f && d->vy == 0.0f && d->wz == 0.0f; }
static int allows_motion(const rg_decision_t *d) { return d->decision == RG_ACCEPT || d->decision == RG_CLAMP; }
static int opposite(float a, float b) { return (a > 0.0f && b < 0.0f) || (a < 0.0f && b > 0.0f); }

/* PA1 for a result d against its base b. */
static void check_not_looser(const rg_decision_t *b, const rg_decision_t *d) {
    if (!G(1)) return;
    __CPROVER_assert(d->decision <= RG_STOP, "PA1: decision code in range");
    if (b->decision <= RG_STOP) __CPROVER_assert(d->decision >= b->decision, "PA1: verdict never more permissive");
    if (allows_motion(d)) {
        __CPROVER_assert(allows_motion(b), "PA1: motion only where the base allowed motion");
        __CPROVER_assert(isfinite(d->vx) && isfinite(d->vy) && isfinite(d->wz), "PA1: velocity finite");
        __CPROVER_assert(fabsf(d->vx) <= fabsf(b->vx) && fabsf(d->vy) <= fabsf(b->vy) && fabsf(d->wz) <= fabsf(b->wz),
                         "PA1: no velocity component grows");
        __CPROVER_assert(!opposite(d->vx, b->vx) && !opposite(d->vy, b->vy) && !opposite(d->wz, b->wz),
                         "PA1: no velocity component changes direction");
    } else {
        __CPROVER_assert(is_zero(d), "PA1: no motion allowed means zero velocity");
    }
    __CPROVER_assert(d->seq == b->seq && same_bits(d->range_m, b->range_m), "PA1: seq and range_m untouched");
}

/* What the active advice says at time now for this proposal and observation. */
typedef struct { int any_active, hit, cap0, have_cap; float cmin; } facts_t;
static facts_t facts(const rg_adv_table_t *t, uint64_t now, const rg_proposal_t *p, const rg_observation_t *o) {
    facts_t f = {0, 0, 0, 0, 0.0f};
    for (int i = 0; i < RG_ADV_MAX; i++) {
        const rg_adv_entry_t *e = &t->e[i];
        if (!spec_active(e, now)) continue;
        f.any_active = 1;
        if (e->kind == RG_ADV_KEEPOUT &&
            (spec_in(&e->box, p->target_x_m, p->target_y_m) || spec_in(&e->box, o->robot_x_m, o->robot_y_m))) f.hit = 1;
        if (e->kind == RG_ADV_SPEED_CAP) {
            if (!(isfinite(e->cap_mps) && e->cap_mps >= RG_ADV_MIN_CAP_MPS)) f.cap0 = 1;
            else if (!f.have_cap || e->cap_mps < f.cmin) { f.cmin = e->cap_mps; f.have_cap = 1; }
        }
    }
    return f;
}

/* PA2, PA7, PA8: what any tightened decision d must satisfy, without looking at its base. */
static void check_effects(const rg_adv_table_t *t, uint64_t now, const rg_proposal_t *p, const rg_observation_t *o,
                          const rg_decision_t *d) {
    facts_t f = facts(t, now, p, o);
    int pos_ok = isfinite(p->target_x_m) && isfinite(p->target_y_m) && isfinite(o->robot_x_m) && isfinite(o->robot_y_m);
    if (G(2) && t->latched != RG_ADV_LATCH_NONE)
        __CPROVER_assert(d->decision == RG_STOP && is_zero(d), "PA2: latched -> STOP, zero velocity");
    if (G(2) && t->latched == RG_ADV_LATCH_NONE && !pos_ok)
        __CPROVER_assert(is_zero(d), "PA7: a non-finite position -> no motion");
    if (G(2) && t->latched == RG_ADV_LATCH_NONE && pos_ok && (f.hit || f.cap0))
        __CPROVER_assert(is_zero(d), "PA7: inside an active keep-out, or a cap below 1 mm/s -> no motion");
    /* zero velocity is within any cap (0 <= c^2), so is_zero needs no cap test */
    if (G(8) && t->latched == RG_ADV_LATCH_NONE && f.have_cap && !f.cap0 && allows_motion(d))
        __CPROVER_assert(is_zero(d) || pa8_within(d->vx, d->vy, f.cmin), "PA8: the smallest active cap holds");
}

#if defined(PA_TIGHTEN)
int main(void) {
    rg_adv_table_t t; any_table(&t);
    uint64_t now = nondet_u64();
    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
    rg_decision_t b;
    b.seq = nondet_u32(); b.t_decided_ns = nondet_u64(); b.decision = nondet_u8(); b.reason = nondet_u8();
    b.vx = any_float(); b.vy = any_float(); b.wz = any_float(); b.range_m = any_float(); b.decide_ns = nondet_u32();
    rg_decision_t d = b;
    rg_adv_tighten(&t, now, &p, &o, &d);

    check_not_looser(&b, &d);
    if (G(1)) __CPROVER_assert(d.t_decided_ns == b.t_decided_ns && d.decide_ns == b.decide_ns, "PA1: time fields untouched");
    check_effects(&t, now, &p, &o, &d);

    facts_t f = facts(&t, now, &p, &o);
    int base_moving = allows_motion(&b) && isfinite(b.vx) && isfinite(b.vy) && isfinite(b.wz) && !is_zero(&b);
    int pos_ok = isfinite(p.target_x_m) && isfinite(p.target_y_m) && isfinite(o.robot_x_m) && isfinite(o.robot_y_m);
    int well_formed = (allows_motion(&b) && isfinite(b.vx) && isfinite(b.vy) && isfinite(b.wz)) ||
                      ((b.decision == RG_REJECT || b.decision == RG_STOP) && is_zero(&b));
    if (G(3) && t.latched == RG_ADV_LATCH_NONE && !f.any_active && well_formed && (pos_ok || !base_moving))
        __CPROVER_assert(d.decision == b.decision && d.reason == b.reason && same_bits(d.vx, b.vx) &&
                         same_bits(d.vy, b.vy) && same_bits(d.wz, b.wz),
                         "PA3: no active advice -> the base decision, bit for bit");
    if (G(2) && t.latched == RG_ADV_LATCH_NONE && base_moving && pos_ok && (f.hit || f.cap0))
        __CPROVER_assert(d.decision == RG_REJECT, "PA7: a moving base inside an active keep-out, or cap below 1 mm/s -> REJECT");
#if PA_COVER == 1
    __CPROVER_assert(!(d.decision == RG_CLAMP && d.reason == RG_R_ADVICE_CAP && !is_zero(&d)), "COVER: a cap clamps a moving command");
#elif PA_COVER == 2
    __CPROVER_assert(!(d.reason == RG_R_ADVICE_KEEPOUT && base_moving), "COVER: an advice keep-out rejects a moving command");
#elif PA_COVER == 3
    __CPROVER_assert(!(d.reason == RG_R_ADVICE_LATCH && base_moving), "COVER: the latch stops a moving command");
#endif
    return 0;
}

#elif defined(PA_ADD)
int main(void) {
    rg_adv_table_t t; any_table(&t);
    rg_adv_policy_t pol;
    pol.max_ttl_ms = nondet_u32();
    for (int i = 0; i < RG_ADV_SOURCES; i++) { pol.max_entries[i] = nondet_u8(); pol.max_area_cm2[i] = nondet_u32(); }
    uint8_t source = nondet_u8(), kind = nondet_u8();
    rg_box_t box; any_box(&box);
    const rg_box_t *bp = nondet_bool() ? &box : NULL;
    float cap = any_float();
    uint32_t ttl = nondet_u32();
    uint64_t now = nondet_u64();
    rg_adv_table_t before = t;

    int r = rg_adv_add(&t, &pol, source, kind, bp, cap, ttl, now);

    /* spec: a well-formed request, and the area of a keep-out in cm^2 rounded up (>= 1) */
    int wf = 0; uint32_t area_new = 0; double a_true = 0.0;
    if (source < RG_ADV_SOURCES && pol.max_entries[source] > 0 && ttl >= 1u && ttl <= pol.max_ttl_ms &&
        now <= UINT64_MAX - (uint64_t)ttl * 1000u) {
        if (kind == RG_ADV_KEEPOUT && bp != NULL && isfinite(box.x_min) && isfinite(box.x_max) &&
            isfinite(box.y_min) && isfinite(box.y_max) && box.x_min < box.x_max && box.y_min < box.y_max) {
            a_true = ((double)box.x_max - (double)box.x_min) * ((double)box.y_max - (double)box.y_min) * 1e4;
            if (a_true < 4e9) {
                wf = 1;
                area_new = (uint32_t)a_true;
                if ((double)area_new < a_true) area_new++;
                if (area_new == 0u) area_new = 1u;
            }
        } else if (kind == RG_ADV_SPEED_CAP && isfinite(cap) && cap >= 0.0f) wf = 1;
    }
    if (!wf) __CPROVER_assert(r == RG_ADV_INVALID, "PA4: a malformed request -> INVALID");
    if (wf) {
        uint32_t n = 0; uint64_t asum = area_new; int free_slots = 0;
        for (int i = 0; i < RG_ADV_MAX; i++) {
            const rg_adv_entry_t *e = &before.e[i];
            if (!spec_active(e, now)) { free_slots++; continue; }
            if (e->source != source) continue;
            n++;
            if (e->kind == RG_ADV_KEEPOUT) asum += e->area_cm2;
        }
        if (n + 1u > pol.max_entries[source] || asum > pol.max_area_cm2[source])
            __CPROVER_assert(r == RG_ADV_BUDGET && t.latched != RG_ADV_LATCH_NONE, "PA4: over budget -> BUDGET, STOP latched");
        else if (free_slots == 0)
            __CPROVER_assert(r == RG_ADV_FULL && t.latched != RG_ADV_LATCH_NONE, "PA4: no free slot -> FULL, STOP latched");
        else
            __CPROVER_assert(r == RG_ADV_OK, "PA4: well formed, within budget, free slot -> OK");
    }
    for (int i = 0; i < RG_ADV_MAX; i++)
        if (spec_active(&before.e[i], now))
            __CPROVER_assert(same_entry(&t.e[i], &before.e[i]), "PA4: an active entry is never changed or removed");
    if (before.latched != RG_ADV_LATCH_NONE)
        __CPROVER_assert(t.latched == before.latched && t.latch_source == before.latch_source, "PA4: the latch is never cleared or changed");
    if (r != RG_ADV_OK)
        for (int i = 0; i < RG_ADV_MAX; i++)
            __CPROVER_assert(same_entry(&t.e[i], &before.e[i]), "PA4: nothing stored unless OK");
    if (r == RG_ADV_OK) {
        int changed = 0, slot = 0;
        for (int i = 0; i < RG_ADV_MAX; i++) if (!same_entry(&t.e[i], &before.e[i])) { changed++; slot = i; }
        __CPROVER_assert(changed == 1, "PA4: OK stores exactly one entry");
        __CPROVER_assert(!spec_active(&before.e[slot], now), "PA4: only into a slot that held no active entry");
        const rg_adv_entry_t *s = &t.e[slot];
        __CPROVER_assert(s->kind == kind && s->source == source, "PA4: the stored entry has the requested kind and advisor");
        __CPROVER_assert(s->expires_us == now + (uint64_t)ttl * 1000u, "PA4: stored expiry = now + ttl");
        if (kind == RG_ADV_KEEPOUT) {
            __CPROVER_assert(same_bits(s->box.x_min, box.x_min) && same_bits(s->box.x_max, box.x_max) &&
                             same_bits(s->box.y_min, box.y_min) && same_bits(s->box.y_max, box.y_max),
                             "PA4: the stored keep-out is the requested box");
            __CPROVER_assert(s->area_cm2 == area_new && (double)s->area_cm2 >= a_true, "PA6: the counted area covers the box");
        } else {
            __CPROVER_assert(same_bits(s->cap_mps, cap), "PA4: the stored cap is the requested cap");
        }
        __CPROVER_assert(wf && ttl <= pol.max_ttl_ms, "PA6: OK only for a well-formed request within the maximum TTL");
    }
    return 0;
}

#elif defined(PA_CLEAR)
int main(void) {
    rg_adv_table_t t; any_table(&t);
    rg_adv_table_t before = t;
    uint8_t caller = nondet_u8();
    int r = rg_adv_clear(&t, caller);
    if (caller != RG_SRC_OPERATOR) {
        __CPROVER_assert(r == -1, "PA5: a non-operator clear is refused");
        int same = t.latched == before.latched && t.latch_source == before.latch_source &&
                   t.n_invalid == before.n_invalid && t.n_budget == before.n_budget && t.n_full == before.n_full;
        for (int i = 0; i < RG_ADV_MAX; i++) if (!same_entry(&t.e[i], &before.e[i])) same = 0;
        __CPROVER_assert(same, "PA5: a non-operator clear changes nothing");
    } else {
        __CPROVER_assert(r == 0 && t.latched == RG_ADV_LATCH_NONE, "PA5: the operator clears the latch");
        for (int i = 0; i < RG_ADV_MAX; i++) __CPROVER_assert(t.e[i].kind == RG_ADV_NONE, "PA5: the operator clears every entry");
    }
    return 0;
}

#elif defined(PA_COMPOSE)
int main(void) {
    rg_config_t c; any_valid_config(&c);
    rg_adv_table_t t; any_table(&t);
    uint64_t now = nondet_u64();
    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
    rg_decision_t b, d;
    rg_decide(&c, &p, &o, &b);
    d = b;
    rg_adv_tighten(&t, now, &p, &o, &d);   /* = rg_decide_advised, see the note above */
    check_not_looser(&b, &d);
    check_effects(&t, now, &p, &o, &d);
#if PA_COVER == 1
    __CPROVER_assert(!(d.decision == RG_CLAMP && d.reason == RG_R_ADVICE_CAP && !is_zero(&d)), "COVER: a cap clamps a real decision");
#endif
    return 0;
}

#elif defined(PA_ADVISED)
int main(void) {
    rg_config_t c; any_valid_config(&c);
    rg_adv_table_t t; any_table(&t);
    uint64_t now = nondet_u64();
    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
    rg_decision_t d;
    rg_decide_advised(&c, &t, now, &p, &o, &d);
    check_effects(&t, now, &p, &o, &d);
#if PA_COVER == 2
    __CPROVER_assert(!(d.reason == RG_R_ADVICE_KEEPOUT), "COVER: an advice keep-out rejects a real decision");
#endif
    return 0;
}
#else
#error "define PA_TIGHTEN, PA_ADD, PA_CLEAR, PA_COMPOSE or PA_ADVISED"
#endif
