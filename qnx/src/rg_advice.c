/*
 * ReflexGuard advice table (see rg_advice.h): untrusted advisors may only tighten.
 * Portable C99, no I/O, no allocation; every loop runs RG_ADV_MAX times at most.
 */
#include "rg_advice.h"
#include <math.h>
#include <string.h>

void rg_adv_init(rg_adv_table_t *t) { memset(t, 0, sizeof *t); }

int rg_adv_policy_validate(const rg_adv_policy_t *pol) {
    if (!pol) return -1;
    if (pol->max_ttl_ms < 1u || pol->max_ttl_ms > RG_ADV_MAX_TTL_MS) return -2;
    for (int i = 0; i < RG_ADV_SOURCES; i++)
        if (pol->max_entries[i] > RG_ADV_MAX) return -3;
    return 0;
}

int rg_adv_is_active(const rg_adv_entry_t *e, uint64_t now_us) {
    return (e->kind == RG_ADV_KEEPOUT || e->kind == RG_ADV_SPEED_CAP) && now_us < e->expires_us;
}

/* Box area in cm^2 rounded up (at least 1), or 0 if the box is malformed or absurdly large. */
static uint32_t box_area_cm2(const rg_box_t *b) {
    if (!isfinite(b->x_min) || !isfinite(b->x_max) || !isfinite(b->y_min) || !isfinite(b->y_max)) return 0;
    if (!(b->x_min < b->x_max) || !(b->y_min < b->y_max)) return 0;
    double a = ((double)b->x_max - (double)b->x_min) * ((double)b->y_max - (double)b->y_min) * 1e4;
    if (!(a < RG_ADV_MAX_BOX_CM2)) return 0;   /* 0 < a < 4e9, so the conversion is defined */
    uint32_t r = (uint32_t)a;
    if ((double)r < a) r++;                    /* ceil */
    return r > 0u ? r : 1u;
}

/* 0 if the request is well formed; then *area and *expires are set. */
static int well_formed(const rg_adv_policy_t *pol, uint8_t source, uint8_t kind, const rg_box_t *box,
                       float cap_mps, uint32_t ttl_ms, uint64_t now_us, uint32_t *area, uint64_t *expires) {
    if (source >= RG_ADV_SOURCES || pol->max_entries[source] == 0) return -1;   /* not an advisor */
    if (ttl_ms < 1u || ttl_ms > pol->max_ttl_ms) return -1;
    uint64_t ttl_us = (uint64_t)ttl_ms * 1000u;
    if (now_us > UINT64_MAX - ttl_us) return -1;
    *expires = now_us + ttl_us;
    *area = 0;
    if (kind == RG_ADV_KEEPOUT) {
        if (!box) return -1;
        *area = box_area_cm2(box);
        return *area > 0u ? 0 : -1;
    }
    if (kind == RG_ADV_SPEED_CAP) return isfinite(cap_mps) && cap_mps >= 0.0f ? 0 : -1;
    return -1;
}

static void latch(rg_adv_table_t *t, uint8_t cause, uint8_t source) {
    if (t->latched == RG_ADV_LATCH_NONE) { t->latched = cause; t->latch_source = source; }
}

int rg_adv_add(rg_adv_table_t *t, const rg_adv_policy_t *pol, uint8_t source, uint8_t kind,
               const rg_box_t *box, float cap_mps, uint32_t ttl_ms, uint64_t now_us) {
    uint32_t area = 0; uint64_t expires = 0;
    if (well_formed(pol, source, kind, box, cap_mps, ttl_ms, now_us, &area, &expires) != 0) {
        t->n_invalid++;
        return RG_ADV_INVALID;
    }
    /* the advisor's budget counts its entries that are still active */
    uint32_t n = 0; uint64_t a = area; int free_slot = -1;
    for (int i = 0; i < RG_ADV_MAX; i++) {
        const rg_adv_entry_t *e = &t->e[i];
        if (!rg_adv_is_active(e, now_us)) { if (free_slot < 0) free_slot = i; continue; }
        if (e->source != source) continue;
        n++;
        if (e->kind == RG_ADV_KEEPOUT) a += e->area_cm2;
    }
    if (n + 1u > pol->max_entries[source] || a > pol->max_area_cm2[source]) {
        t->n_budget++; latch(t, RG_ADV_LATCH_BUDGET, source); return RG_ADV_BUDGET;
    }
    /* no free slot: STOP rather than evict an active entry (evicting would loosen) */
    if (free_slot < 0) { t->n_full++; latch(t, RG_ADV_LATCH_FULL, source); return RG_ADV_FULL; }
    rg_adv_entry_t *s = &t->e[free_slot];
    memset(s, 0, sizeof *s);
    s->kind = kind; s->source = source; s->expires_us = expires;
    if (kind == RG_ADV_KEEPOUT) { s->box = *box; s->area_cm2 = area; }
    else s->cap_mps = cap_mps;
    return RG_ADV_OK;
}

int rg_adv_clear(rg_adv_table_t *t, uint8_t caller) {
    if (caller != RG_SRC_OPERATOR) return -1;
    memset(t->e, 0, sizeof t->e);
    t->latched = RG_ADV_LATCH_NONE; t->latch_source = 0;
    return 0;
}

static int in_box(const rg_box_t *b, float x, float y) {
    return x >= b->x_min && x <= b->x_max && y >= b->y_min && y <= b->y_max;
}

/* Last step of the advice stage: a component never grows in magnitude and never turns
 * to the opposite direction relative to the base decision (a NaN falls back to base). */
static float not_looser(float a, float base) {
    if (!(fabsf(a) <= fabsf(base))) return base;
    if ((a > 0.0f && base < 0.0f) || (a < 0.0f && base > 0.0f)) return 0.0f;
    return a;
}

static void no_motion(rg_decision_t *d, int kind, int reason) {
    d->decision = (uint8_t)kind; d->reason = (uint8_t)reason;
    d->vx = 0.0f; d->vy = 0.0f; d->wz = 0.0f;
}

/* The cap test, used before and after clamping. Speed in double: float squares underflow
 * for components below 2^-63 (cf. bug B1), which would hide the speed from the cap;
 * double holds every float square exactly. A proof build (-DRG_ADV_PROOF_UF, see PA8 in
 * qnx/proofs/pa_advice.c) makes this an uninterpreted function: a property proven that
 * way holds for every predicate, so also for this one. */
#ifdef RG_ADV_PROOF_UF
int __CPROVER_uninterpreted_within_cap(float vx, float vy, float cap);
#define within_cap __CPROVER_uninterpreted_within_cap
#else
static int within_cap(float vx, float vy, float cap) {
    double x = vx, y = vy, c = cap;
    return x * x + y * y <= c * c;
}
#endif

void rg_adv_tighten(const rg_adv_table_t *t, uint64_t now_us, const rg_proposal_t *p,
                    const rg_observation_t *o, rg_decision_t *d) {
    if (t->latched != RG_ADV_LATCH_NONE) { no_motion(d, RG_STOP, RG_R_ADVICE_LATCH); return; }
    if (d->decision == RG_REJECT || d->decision == RG_STOP) {
        /* the base already forbids motion; rg_decide sends 0 and it stays 0 (-0.0f stays) */
        if (d->vx != 0.0f) d->vx = 0.0f;
        if (d->vy != 0.0f) d->vy = 0.0f;
        if (d->wz != 0.0f) d->wz = 0.0f;
        return;
    }
    if ((d->decision != RG_ACCEPT && d->decision != RG_CLAMP) ||
        !isfinite(d->vx) || !isfinite(d->vy) || !isfinite(d->wz)) {
        no_motion(d, RG_STOP, RG_R_ADVICE_BAD_BASE); return;
    }
    if (d->vx == 0.0f && d->vy == 0.0f && d->wz == 0.0f) return;   /* no motion to tighten */
    /* a non-finite position would make every keep-out test false (cf. bug B2): fail closed.
     * rg_decide already stops on these; this keeps rg_adv_tighten safe for any caller. */
    if (!isfinite(p->target_x_m) || !isfinite(p->target_y_m) || !isfinite(o->robot_x_m) || !isfinite(o->robot_y_m)) {
        no_motion(d, RG_STOP, RG_R_ADVICE_BAD_BASE); return;
    }
    float cap = 0.0f; int have_cap = 0;
    for (int i = 0; i < RG_ADV_MAX; i++) {
        const rg_adv_entry_t *e = &t->e[i];
        if (!rg_adv_is_active(e, now_us)) continue;
        if (e->kind == RG_ADV_KEEPOUT) {
            if (in_box(&e->box, p->target_x_m, p->target_y_m) || in_box(&e->box, o->robot_x_m, o->robot_y_m)) {
                no_motion(d, RG_REJECT, RG_R_ADVICE_KEEPOUT); return;
            }
        } else {
            /* a stored cap that is not finite and >= 0 counts as 0 (fail closed) */
            float ci = isfinite(e->cap_mps) && e->cap_mps >= 0.0f ? e->cap_mps : 0.0f;
            if (!have_cap || ci < cap) cap = ci;
            have_cap = 1;
        }
    }
    if (!have_cap) return;
    /* a cap below 1 mm/s means "do not move" (also keeps the clamp away from subnormals) */
    if (!(cap >= RG_ADV_MIN_CAP_MPS)) { no_motion(d, RG_REJECT, RG_R_ADVICE_CAP); return; }
    float fx = d->vx, fy = d->vy, fw = d->wz;
    if (within_cap(fx, fy, cap)) return;                             /* already within the cap */
    double bx = fx, by = fy;
    double v = sqrt(bx * bx + by * by);
    /* v > cap > 0, so 0 < k < 1: direction and curvature kept. The factor 1 - 2^-22 absorbs
     * the rounding of the float result (about 2^-24), so the clamped speed stays below cap. */
    double k = (double)cap / v * (1.0 - 0x1p-22);
    d->decision = RG_CLAMP; d->reason = RG_R_ADVICE_CAP;
    d->vx = not_looser((float)(bx * k), fx);
    d->vy = not_looser((float)(by * k), fy);
    d->wz = not_looser((float)((double)fw * k), fw);
    /* backstop, checked on the output itself: whatever sqrt returned, a clamped command
     * never exceeds the cap; if it would, no motion. */
    if (!within_cap(d->vx, d->vy, cap)) no_motion(d, RG_REJECT, RG_R_ADVICE_CAP);
}

void rg_decide_advised(const rg_config_t *c, const rg_adv_table_t *t, uint64_t now_us,
                       const rg_proposal_t *p, const rg_observation_t *o, rg_decision_t *d) {
    rg_decide(c, p, o, d);
    rg_adv_tighten(t, now_us, p, o, d);
}

const char *rg_adv_reason_name(int r) {
    switch (r) {
    case RG_R_ADVICE_KEEPOUT: return "ADVICE_KEEPOUT";
    case RG_R_ADVICE_CAP: return "ADVICE_CAP";
    case RG_R_ADVICE_LATCH: return "ADVICE_LATCH";
    case RG_R_ADVICE_BAD_BASE: return "ADVICE_BAD_BASE";
    default: return rg_reason_name(r);
    }
}
