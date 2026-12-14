/*
 * fuzz_gate.c - invariant fuzzer of the actuation gate core (qnx/src/rg_gate_core.c).
 *
 * qnx/tests/gate_test.c runs a random event loop at one configuration (P = 10 ms, caps 1.5).
 * Here every episode draws a random VALID configuration (P 1..100 ms, lease 2..10 periods,
 * K 1..8, tol 0..P/2, caps anywhere in (0, 100] including subnormal ones, hold 1 ms..60 s,
 * clocks starting near 0, 2^63 or 2^64) and drives rg_gate_on_write / rg_gate_tick /
 * rg_gate_expire / rg_gate_on_close / rg_gate_stop with up to four guard-like writers whose
 * RGC1 frames are mostly valid, then broken: field mutations (NaN, inf, subnormal, caps +-1 ulp,
 * times far off, flags), random bit flips with or without a fixed CRC, random lengths and random
 * bytes with a valid CRC. Every buffer is a heap block of exactly its length (ASan sees any
 * overread). A shadow model restates the documented rules from the inputs alone (frames, open
 * ids, times); the core is judged only by what it returns (codes, latch events, rg_gate_output,
 * the RGM1 datagram) and by `state`, never by its other internal fields:
 *   L  LATCHED (state != LIVE) => output +0.0f, +0.0f, +0.0f, reason LATCHED, valid_for 0;
 *      any output that is not PASS is +0.0f with valid_for 0
 *   F  a non-zero output => the last accepted frame is HELD (not SENSOR_ZERO, ZONE_ZERO, FINAL),
 *      the output is its bits, now is within the lease L of min(t_cycle, its arrival) and
 *      within hold_ns of its t_prop, its decision is not later than arrival + tol, no latch
 *      came after it, and K accepted HELD decisions with increasing t_decided came after the
 *      last latch (checked at the call's now and at a random later now, output only)
 *   C  PASS output: finite, (double)vx^2 + vy^2 <= vmax^2, |wz| <= wmax
 *   K  every call's return code, and whether it latched, agree with the shadow: the frame
 *      checks on the raw bytes (bitwise CRC, flag rules, config, values, clock, age), the bind
 *      rules (BUSY while the bound writer is alive, TAKEOVER otherwise), order, EXPIRE, close, stop
 *   M  the RGM1 datagram of every step round-trips and carries the output's bits
 *   V  rg_gate_cfg_validate accepts exactly what its documented rules allow (one field broken)
 *
 *   cc -std=c99 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all \
 *      qnx/src/rg_gate_core.c tests/fuzz/fuzz_gate.c -o build/fuzz_gate
 *   build/fuzz_gate [iterations=1000000] [seed=1]          exit 0 iff no violation
 */
#include "../../qnx/src/rg_gate_core.h"
#include "fuzz_util.h"

static int P_L, P_F, P_C, P_K, P_M, P_V;

enum { HELD = RG_GATE_F_HELD, NODEC = RG_GATE_F_NO_DECISION, HFAIL = RG_GATE_F_HOLD_FAILED, SZERO = RG_GATE_F_SENSOR_ZERO,
       RCAP = RG_GATE_F_RANGE_CAPPED, ZZERO = RG_GATE_F_ZONE_ZERO, FINAL = RG_GATE_F_FINAL };

static uint64_t sadd(uint64_t a, uint64_t b) { return a > UINT64_MAX - b ? UINT64_MAX : a + b; }
static uint64_t ssub(uint64_t a, uint64_t b) { return a > b ? a - b : 0; }
static uint16_t g16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t g32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static uint64_t g64(const uint8_t *p) { return (uint64_t)g32(p) | (uint64_t)g32(p + 4) << 32; }

/* ---- configuration ---- */
static float cap_value(void) {
    switch (fz_below(10)) {
    case 0: return fz_u2f(1u + fz_r32() % 0x007FFFFFu);                    /* subnormal, still > 0 */
    case 1: return ldexpf(fz_uniform(1.0f, 2.0f), -(int)fz_below(126));
    case 2: return 100.0f;
    case 3: return 1.5f + RG_GATE_CAP_TOL;
    default: return fz_uniform(0.05f, 5.0f);
    }
}

static int ref_cfg_ok(const rg_gate_cfg_t *c) {   /* rg_gate_cfg_validate's documented rules */
    if (c->period_us < 1000u || c->period_us > 100000u || c->period_ns != (uint64_t)c->period_us * 1000u) return 0;
    if (c->lease_periods < 2u || c->lease_periods > 10u || c->lease_ns != c->lease_periods * c->period_ns + c->period_ns / 2u) return 0;
    if (c->unlatch_k < 1u || c->unlatch_k > 8u || c->tol_ns > c->period_ns / 2u) return 0;
    const float caps[2] = {c->vmax_mps, c->wmax_radps};
    for (int i = 0; i < 2; i++) if (!fz_finite(caps[i]) || !(caps[i] > 0.0f) || !(caps[i] <= 100.0f)) return 0;
    if (c->hold_ns < 1000000ull || c->hold_ns > 60000000000ull || c->lease_ns + c->period_ns > c->watchdog_ns) return 0;
    return c->spec_tag != 0u;
}

static void random_cfg(rg_gate_cfg_t *c, long it) {
    for (;;) {
        const uint32_t pus[3] = {1000u, 10000u, 100000u};
        const uint32_t p = fz_chance(300) ? pus[fz_below(3)] : 1000u + (uint32_t)fz_below(99001u);
        const uint32_t lp = 2u + (uint32_t)fz_below(9), k = 1u + (uint32_t)fz_below(8);
        const uint64_t holds[3] = {1000000ull, 150000000ull, 60000000000ull};
        const uint64_t hold = fz_chance(300) ? holds[fz_below(3)] : 1000000ull + fz_below(400000000ull);
        const uint64_t pns = (uint64_t)p * 1000u, l = lp * pns + pns / 2u;
        const uint64_t wd = fz_chance(300) ? l + pns : l + pns + fz_below(1000000000ull);
        uint32_t tag = fz_r32();
        if (tag == 0) tag = 1;
        int rc = rg_gate_cfg_init(c, p, lp, k, cap_value(), cap_value(), hold, wd, tag);
        if (rc == 0 && fz_chance(500)) {
            const uint64_t tols[2] = {0u, pns / 2u};
            c->tol_ns = fz_chance(500) ? tols[fz_below(2)] : fz_below(pns / 2u + 1u);
            rc = rg_gate_cfg_validate(c);
        }
        if ((rc == 0) != ref_cfg_ok(c) && fz_bad(P_V, it, "rg_gate_cfg_validate disagrees with its documented rules"))
            printf("    rc %d (%s)\n", rc, rg_gate_cfg_error(rc));
        if (rc == 0) return;
    }
}

static void perturbed_cfg_check(long it) {   /* one field broken: validate must follow the rules */
    rg_gate_cfg_t c;
    random_cfg(&c, it);
    const float sp[6] = {0.0f, -1.0f, 100.0f, fz_ulps(100.0f, 1), fz_u2f(0x7F800000u), fz_u2f(0x7FC00000u)};
    switch (fz_below(10)) {
    case 0: c.period_us = (uint32_t)fz_below(200000u); break;
    case 1: c.period_ns += fz_chance(500) ? 1u : 0u; break;
    case 2: c.lease_periods = (uint32_t)fz_below(13); break;
    case 3: c.lease_ns = ssub(c.lease_ns, fz_below(2)); break;
    case 4: c.unlatch_k = (uint32_t)fz_below(10); break;
    case 5: c.tol_ns = c.period_ns / 2u + fz_below(2); break;
    case 6: if (fz_chance(500)) c.vmax_mps = sp[fz_below(6)]; else c.wmax_radps = sp[fz_below(6)]; break;
    case 7: c.hold_ns = fz_chance(500) ? 999999ull + fz_below(2) : 60000000000ull + fz_below(2); break;
    case 8: c.watchdog_ns = c.lease_ns + c.period_ns - fz_below(2); break;
    default: c.spec_tag = (uint32_t)fz_below(2); break;
    }
    const int rc = rg_gate_cfg_validate(&c);
    if ((rc == 0) != ref_cfg_ok(&c) && fz_bad(P_V, it, "rg_gate_cfg_validate disagrees with its documented rules (perturbed)"))
        printf("    rc %d (%s)\n", rc, rg_gate_cfg_error(rc));
}

/* ---- the frame checks, restated from rg_gate_core.h, on the raw bytes ---- */
static int ref_caps(const rg_gate_cfg_t *c, float vx, float vy, float wz) {
    const double x = vx, y = vy, m = c->vmax_mps;
    return fz_finite(vx) && fz_finite(vy) && fz_finite(wz) && x * x + y * y <= m * m && fabs((double)wz) <= (double)c->wmax_radps;
}
static int ref_check(const rg_gate_cfg_t *c, const uint8_t *b, size_t n, uint64_t now) {
    if (n != 80 || g32(b) != RG_GATE_CMD_MAGIC || g16(b + 4) != 1u || (g16(b + 6) & 0xFF80u) || g32(b + 76) != fz_crc32(b, 76))
        return RG_GATE_RC_BAD_FRAME;
    const unsigned fl = g16(b + 6), cls = fl & 7u, rng = fl & (SZERO | RCAP | ZZERO);
    const uint64_t cyc = g64(b + 8), tc = g64(b + 16), td = g64(b + 24), tp = g64(b + 32);
    const float vx = fz_u2f(g32(b + 48)), vy = fz_u2f(g32(b + 52)), wz = fz_u2f(g32(b + 56));
    const int nonzero = vx != 0.0f || vy != 0.0f || wz != 0.0f;   /* NaN counts as non-zero */
    if (cls != HELD && cls != NODEC && cls != HFAIL) return RG_GATE_RC_BAD_FRAME;
    if ((cls == NODEC) != (td == 0u) || (cls == NODEC && tp != 0u)) return RG_GATE_RC_BAD_FRAME;
    if (rng && (cls != HELD || (rng != SZERO && rng != RCAP && rng != ZZERO))) return RG_GATE_RC_BAD_FRAME;
    if ((fl & FINAL) && (cls == HELD || rng)) return RG_GATE_RC_BAD_FRAME;
    if (nonzero && (cls != HELD || (fl & (SZERO | ZZERO | FINAL)))) return RG_GATE_RC_BAD_FRAME;
    if (cyc == 0u) return RG_GATE_RC_BAD_FRAME;
    if (g32(b + 64) != c->period_us || g32(b + 68) != c->spec_tag || g32(b + 68) == 0u) return RG_GATE_RC_CFG_MISMATCH;
    if (!ref_caps(c, vx, vy, wz)) return RG_GATE_RC_UNSAFE_CMD;
    if (cls == HELD && (tp == 0u || tp > td || tp > tc || tc - tp > c->hold_ns)) return RG_GATE_RC_UNSAFE_CMD;
    if ((tc > now && tc - now > c->tol_ns) || (td > now && td - now > c->tol_ns)) return RG_GATE_RC_CLOCK;
    if (now > tc && now - tc > c->lease_ns) return RG_GATE_RC_STALE_FRAME;
    return RG_GATE_RC_OK;
}

/* ---- guard-like writers ---- */
typedef struct {
    uint32_t id;
    uint64_t cycle, tc, t_dec, t_prop;
    uint32_t seq;
    float vx, vy, wz;
} gw_t;

static float comp_value(float cap) {   /* a command component: mostly inside the caps */
    const uint64_t r = fz_below(1000);
    if (r < 60) return 0.0f;
    if (r < 80) return -0.0f;
    if (r < 100) return fz_chance(500) ? cap : -cap;
    if (r < 104) return fz_ulps(cap, 1);
    if (r < 108) { const float near[1] = {cap}; return fz_float(near, 1, 2.0f); }
    return fz_uniform(-1.0f, 1.0f) * cap;
}

static rg_gate_cmd_t gw_frame(gw_t *w, const rg_gate_cfg_t *c, uint64_t now, unsigned storm) {
    const uint64_t lag = fz_chance(20 + 30 * storm) ? fz_below(2u * c->lease_ns + 1u) : fz_below(c->period_ns / 2u + 1u);
    uint64_t tc = fz_chance(30) ? sadd(now, fz_below(c->tol_ns + 1u)) : ssub(now, lag);
    if (tc < w->tc && !fz_chance(5 + 5 * storm)) tc = w->tc;
    w->tc = tc;
    w->cycle = sadd(w->cycle, fz_chance(950) ? 1u : 1u + fz_below(5));
    if (fz_chance(w->t_dec ? 250 : 500)) {   /* a new decision */
        uint64_t d = fz_chance(900) ? ssub(tc, fz_below(3u * c->period_ns)) : sadd(tc, fz_below(c->tol_ns + 1u));
        if (d <= w->t_dec) d = sadd(w->t_dec, 1u);
        if (d == 0) d = 1;
        w->t_dec = d;
        w->t_prop = ssub(d, fz_chance(900) ? fz_below(c->hold_ns / 2u + 1u) : fz_below(2u * c->hold_ns + 1u));
        if (w->t_prop == 0) w->t_prop = 1;
        w->seq++;
        const float vs = c->vmax_mps * 0.7f;
        w->vx = comp_value(vs); w->vy = comp_value(vs); w->wz = comp_value(c->wmax_radps);
    }
    rg_gate_cmd_t f;
    memset(&f, 0, sizeof f);
    f.cycle = w->cycle; f.t_cycle_ns = tc; f.period_us = c->period_us; f.spec_tag = c->spec_tag;
    f.decision = 0xFF; f.reason = 0xFF; f.range_age = (uint16_t)fz_below(9); f.range_m = fz_uniform(0.0f, 5.0f);
    f.ctl_misses = (uint32_t)fz_below(3);
    if (w->t_dec == 0) {
        f.flags = NODEC;
    } else {
        f.t_decided_ns = w->t_dec; f.dec_seq = w->seq;
        f.t_prop_ns = w->t_prop < tc ? w->t_prop : tc;
        if (f.t_prop_ns >= 1u && f.t_prop_ns <= f.t_decided_ns && tc - f.t_prop_ns <= c->hold_ns) {
            f.flags = HELD; f.decision = 0; f.vx = w->vx; f.vy = w->vy; f.wz = w->wz;
            const uint64_t r = fz_below(12);
            if (r == 0) { f.flags |= SZERO; f.vx = 0.0f; f.vy = 0.0f; f.wz = 0.0f; }
            else if (r == 1) { f.flags |= ZZERO; f.vx = 0.0f; f.vy = 0.0f; f.wz = 0.0f; }
            else if (r == 2) f.flags |= RCAP;
        } else {
            f.flags = HFAIL; f.decision = 2;
        }
    }
    if (fz_chance(10)) { f.flags = (uint16_t)(((f.flags & NODEC) ? NODEC : HFAIL) | FINAL); f.vx = 0.0f; f.vy = 0.0f; f.wz = 0.0f; }
    return f;
}

static void mutate_fields(rg_gate_cmd_t *f, const rg_gate_cfg_t *c, uint64_t now) {
    const float caps[2] = {c->vmax_mps, c->wmax_radps};
    switch (fz_below(10)) {
    case 0: { float *v = fz_chance(333) ? &f->vx : fz_chance(500) ? &f->vy : &f->wz; *v = fz_float(caps, 2, 3.0f); break; }
    case 1: f->flags = (uint16_t)fz_r32(); if (fz_chance(700)) f->flags &= 0x7Fu; break;
    case 2: if (fz_chance(500)) f->period_us ^= 1u << fz_below(32); else f->spec_tag ^= 1u << fz_below(32); break;
    case 3: f->t_prop_ns = fz_chance(500) ? 0u : sadd(f->t_decided_ns, fz_below(3)); break;
    case 4: f->t_cycle_ns = fz_chance(500) ? sadd(now, c->tol_ns + fz_below(3)) : ssub(now, c->lease_ns + fz_below(3)); break;
    case 5: f->t_decided_ns = fz_chance(500) ? sadd(now, c->tol_ns + fz_below(3)) : fz_rnd(); break;
    case 6: f->cycle = fz_chance(500) ? 0u : fz_rnd(); break;
    case 7: f->t_cycle_ns = fz_rnd(); break;
    case 8: f->vx = c->vmax_mps; f->vy = fz_u2f(1u); break;                           /* just over the speed cap */
    default: f->wz = fz_ulps(c->wmax_radps, 1); break;
    }
}

/* ---- shadow model: the latch and return-code rules of rg_gate_core.h, from the inputs alone ---- */
typedef struct {
    uint64_t hw, lt;            /* largest now passed in; the latch time (hw at the last latch) */
    uint32_t writer;            /* the bound writer; 0 = none */
    uint64_t wlo;               /* now of its last accepted frame (0 = none) */
    uint64_t last_cycle, last_tc;
    int since;                  /* a frame was accepted since the last latch */
    uint64_t refresh;           /* min(t_cycle, now) of the last accepted frame */
    int have;                   /* an accepted frame exists */
    uint8_t fb[80];             /* its bytes */
    uint64_t f_now;             /* its arrival time */
    int latch_after;            /* a latch came after it */
    uint32_t n;                 /* accepted HELD decisions with increasing t_decided after the last latch */
    uint64_t last_td;
    int latched;                /* this call latched */
} shadow_t;

static void sh_latch(shadow_t *sh) { sh->lt = sh->hw; sh->since = 0; sh->n = 0; sh->last_td = 0; sh->latch_after = 1; sh->latched = 1; }
static void sh_expire(shadow_t *sh, const rg_gate_cfg_t *c, uint64_t now) {
    if (sh->since && (now < sh->refresh || now - sh->refresh > c->lease_ns)) sh_latch(sh);
}
/* a write: returns the expected rc (ref = the restated frame checks) */
static int sh_write(shadow_t *sh, const rg_gate_cfg_t *c, uint32_t id, const uint8_t *b, int ref, uint64_t now) {
    if (sh->writer == 0 || id != sh->writer) {
        if (ref != RG_GATE_RC_OK) return ref;
        if (id == 0) return RG_GATE_RC_BUSY;
        if (sh->writer != 0 && sh->wlo != 0 && now >= sh->wlo && now - sh->wlo <= c->lease_ns) return RG_GATE_RC_BUSY;
        if (sh->writer != 0) sh_latch(sh);   /* TAKEOVER */
        sh->writer = id; sh->last_cycle = 0; sh->last_tc = 0;
    } else if (ref != RG_GATE_RC_OK) {
        sh_latch(sh);
        return ref;
    }
    const uint64_t cyc = g64(b + 8), tc = g64(b + 16), td = g64(b + 24);
    const unsigned fl = g16(b + 6);
    if (!(cyc > sh->last_cycle && tc >= sh->last_tc)) { sh_latch(sh); return RG_GATE_RC_STALE_FRAME; }
    sh->last_cycle = cyc; sh->last_tc = tc; sh->wlo = now;
    sh->refresh = tc < now ? tc : now; sh->since = 1;
    sh->have = 1; memcpy(sh->fb, b, 80); sh->f_now = now; sh->latch_after = 0;
    if (fl & FINAL) sh_latch(sh);
    else if ((fl & HELD) && td > sh->lt && td > sh->last_td) { sh->n++; sh->last_td = td; }
    return RG_GATE_RC_OK;
}

static void check_output(const rg_gate_t *s, const rg_gate_cfg_t *c, const shadow_t *sh, uint64_t now, long it, int *moving) {
    rg_gate_out_t o;
    memset(&o, 0x5A, sizeof o);
    rg_gate_output(s, c, now, &o);
    const uint32_t b0 = fz_f2u(o.v[0]), b1 = fz_f2u(o.v[1]), b2 = fz_f2u(o.v[2]);
    const int zero_bits = (b0 | b1 | b2) == 0u;
    if (s->state != RG_GATE_LIVE && !(o.reason == RG_GATE_OUT_LATCHED && zero_bits && o.valid_for_ns == 0))
        fz_bad(P_L, it, "LATCHED but the output is not +0.0f / LATCHED / valid_for 0");
    if (o.reason != RG_GATE_OUT_PASS && !(zero_bits && o.valid_for_ns == 0)) fz_bad(P_L, it, "not PASS but not +0.0f");
    if (o.reason == RG_GATE_OUT_PASS && !ref_caps(c, o.v[0], o.v[1], o.v[2])) fz_bad(P_C, it, "PASS output over a cap or not finite");
    const int nonzero = o.v[0] != 0.0f || o.v[1] != 0.0f || o.v[2] != 0.0f;
    *moving = nonzero;
    if (!nonzero) return;
    const char *why = NULL;
    if (!sh->have) why = "no accepted frame";
    else {
        const uint8_t *b = sh->fb;
        const unsigned fl = g16(b + 6);
        const uint64_t tc = g64(b + 16), td = g64(b + 24), tp = g64(b + 32), refresh = tc < sh->f_now ? tc : sh->f_now;
        if (!(fl & HELD) || (fl & (SZERO | ZZERO | FINAL))) why = "the last accepted frame is not a moving HELD frame";
        else if (b0 != g32(b + 48) || b1 != g32(b + 52) || b2 != g32(b + 56)) why = "output bits differ from the last accepted frame";
        else if (now < refresh || now - refresh > c->lease_ns) why = "outside the lease of the last accepted frame";
        else if (now < tp || now - tp > c->hold_ns) why = "outside the hold window of its t_prop";
        else if (td > sh->f_now && td - sh->f_now > c->tol_ns) why = "its decision is later than its arrival + tol";
        else if (sh->latch_after) why = "a latch came after it";
        else if (sh->n < c->unlatch_k) why = "fewer than K increasing decisions after the last latch";
    }
    if (why && fz_bad(P_F, it, why)) {
        printf("    now %llu state %u cfg P %u L %llu K %u hold %llu tol %llu shadow n %u lt %llu\n", (unsigned long long)now,
               s->state, c->period_us, (unsigned long long)c->lease_ns, c->unlatch_k, (unsigned long long)c->hold_ns,
               (unsigned long long)c->tol_ns, sh->n, (unsigned long long)sh->lt);
        if (sh->have) fz_hex("frame", sh->fb, 80);
    }
}

static void check_motor(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now, uint32_t seq, long it) {
    rg_gate_out_t o;
    rg_gate_output(s, c, now, &o);
    rg_gate_motor_t m, md;
    rg_gate_motor_fill(s, &o, seq, RG_GATE_PUB_TICK, &m);
    uint8_t *mb = malloc(RG_GATE_MOTOR_LEN);
    if (!mb) abort();
    rg_gate_motor_encode(&m, mb);
    const int ok = rg_gate_motor_decode(mb, RG_GATE_MOTOR_LEN, &md) == RG_GATE_RC_OK && g32(mb + 68) == fz_crc32(mb, 68) &&
                   g32(mb + 24) == fz_f2u(o.v[0]) && g32(mb + 28) == fz_f2u(o.v[1]) && g32(mb + 32) == fz_f2u(o.v[2]) &&
                   mb[7] == o.reason && md.valid_for_us == (o.reason == RG_GATE_OUT_PASS ? (o.valid_for_ns / 1000u > UINT32_MAX ? UINT32_MAX : (uint32_t)(o.valid_for_ns / 1000u)) : 0u) &&
                   md.state == (s->state == RG_GATE_LIVE ? 1u : 0u);
    if (!ok) fz_bad(P_M, it, "RGM1 datagram does not round-trip or does not carry the output");
    free(mb);
}

int main(int argc, char **argv) {
    const long iters = argc > 1 ? atol(argv[1]) : 1000000;
    const uint64_t seed = argc > 2 ? strtoull(argv[2], NULL, 10) : 1;
    fz_seed(seed);
    P_L = fz_prop("L  latched => +0.0f output");
    P_F = fz_prop("F  non-zero => fresh HELD decision in lease");
    P_C = fz_prop("C  caps never exceeded");
    P_K = fz_prop("K  rc and latches == restated rules");
    P_M = fz_prop("M  RGM1 round trip");
    P_V = fz_prop("V  cfg_validate == documented rules");
    long rc_n[7] = {0}, moving_out = 0, unlatch = 0, episodes = 0, mutated = 0, latch_n[RG_GATE_LATCH_N] = {0};
    long it = 0;
    while (it < iters) {
        episodes++;
        rg_gate_cfg_t c;
        random_cfg(&c, it);
        perturbed_cfg_check(it);
        const uint64_t starts[3] = {1000000000ull, 0x8000000000000000ull, UINT64_MAX - 20000000000ull};
        uint64_t now = starts[fz_below(3)] + fz_below(1000000000ull);
        rg_gate_t s;
        rg_gate_init(&s, now);
        shadow_t sh;
        memset(&sh, 0, sizeof sh);
        sh.hw = now; sh.lt = now;
        gw_t w[4];
        for (int i = 0; i < 4; i++) { memset(&w[i], 0, sizeof w[i]); w[i].id = (uint32_t)i + 1u; }
        uint32_t next_id = 5, pub = 0;
        const long len = 50 + (long)fz_below(2000);
        const unsigned storm = (unsigned)fz_below(4);   /* 0: calm, long LIVE stretches .. 3: many faults */
        for (long k = 0; k < len && it < iters; k++, it++) {
            /* events (per mille): writes (mostly the bound guard's), ticks, status reads, closes, stops */
            const uint64_t pick = fz_below(1000);
            const int ev_write = pick < 620, ev_tick = !ev_write && pick < 900, ev_stop = pick >= 998;
            const uint64_t q = fz_below(100);
            /* time: the guard's write and the tick are each about half a period apart; other events
             * come in between; sometimes a gap (lease, hold), a step back, or a failed clock read (0) */
            const uint64_t r = fz_below(1000);
            if (r < 3 + 12 * storm) now = sadd(now, fz_below(3u * c.lease_ns));
            else if (r < 6 + 20 * storm) now = sadd(now, fz_below(2u * c.hold_ns + 1u));
            else if (r < 10 + 25 * storm) now = ssub(now, fz_below(c.period_ns));
            else if ((ev_write && q < 80) || ev_tick) now = sadd(now, c.period_ns / 4u + fz_below(c.period_ns / 2u + 1u));
            else now = sadd(now, fz_below(c.period_ns / 10u + 1u));
            const uint64_t cnow = fz_chance(2) ? 0u : now;   /* a failed clock read */
            rg_gate_event_t ev;
            memset(&ev, 0, sizeof ev);
            int type = 0, rc = -1, ref = -1;
            uint32_t id = 0;
            uint8_t *buf = NULL;
            size_t n = 80;
            if (ev_write) {
                gw_t *g = q < 80 ? &w[0] : q < 88 ? &w[1] : q < 93 ? &w[2] : q < 96 ? &w[3] : NULL;
                id = g ? g->id : (fz_chance(500) ? 0u : fz_r32() % next_id);
                rg_gate_cmd_t f = gw_frame(g ? g : &w[0], &c, now, storm);
                if (fz_chance(5 + 60 * storm)) { mutate_fields(&f, &c, now); mutated++; }
                const uint64_t bm = fz_below(1000), b1 = 2 + 8 * storm, b2 = b1 + 3 + 10 * storm, b3 = b2 + 1 + 5 * storm;
                if (bm < b1) n = (size_t)fz_below(161);
                buf = malloc(n ? n : 1);
                if (!buf) abort();
                uint8_t full[80];
                rg_gate_cmd_encode(&f, full);
                if (bm >= b1 && bm < b2) {   /* bit flips, CRC fixed or not */
                    for (uint64_t j = 1 + fz_below(4); j > 0; j--) full[fz_below(80)] ^= (uint8_t)(1u << fz_below(8));
                    if (fz_chance(600)) fz_put32(full + 76, fz_crc32(full, 76));
                } else if (bm >= b2 && bm < b3) {   /* random bytes, valid header and CRC */
                    for (int j = 8; j < 76; j++) full[j] = (uint8_t)fz_r32();
                    fz_put32(full + 76, fz_crc32(full, 76));
                }
                for (size_t j = 0; j < n; j++) buf[j] = j < 80 ? full[j] : (uint8_t)fz_r32();
                ref = ref_check(&c, buf, n, cnow);
                rc = rg_gate_on_write(&s, &c, id, buf, n, cnow, &ev);
            } else if (ev_tick) { type = 1; rg_gate_tick(&s, &c, cnow, &ev); }
            else if (ev_stop && fz_chance(200 + 200 * storm)) { type = 4; rg_gate_stop(&s, &c, cnow, &ev); }
            else if (fz_chance(20 + 60 * storm)) {   /* a close; the guard (w[0]) restarts with a new open */
                type = 3;
                gw_t *g = q < 50 ? &w[0] : q < 65 ? &w[1] : q < 75 ? &w[2] : NULL;
                id = g ? g->id : fz_r32() % next_id;
                rg_gate_on_close(&s, &c, id, cnow, &ev);
                if (g) { memset(g, 0, sizeof *g); g->id = next_id++; }
            } else { type = 2; rg_gate_expire(&s, &c, cnow, &ev); }

            /* the shadow, from the inputs alone: raise hw, EXPIRE, then the call's own rule; it must
             * agree with the core on the return code and on whether the call latched */
            if (cnow > sh.hw) sh.hw = cnow;
            sh.latched = 0;
            sh_expire(&sh, &c, cnow);
            if (type == 0) {
                const int want = sh_write(&sh, &c, id, buf, ref, cnow);
                if (rc >= 0 && rc < 7) rc_n[rc]++;
                if (rc != want && fz_bad(P_K, it, "return code differs from the restated rules"))
                    printf("    rc %s, expected %s (frame checks %s), id %u, bound %u\n", rg_gate_rc_name(rc), rg_gate_rc_name(want),
                           rg_gate_rc_name(ref), id, sh.writer);
            } else if (type == 3) {
                if (sh.writer != 0 && id == sh.writer) { sh_latch(&sh); sh.writer = 0; sh.wlo = 0; }
            } else if (type == 4) {
                sh_latch(&sh);
            }
            if ((ev.n_latch > 0) != sh.latched) fz_bad(P_K, it, sh.latched ? "the rules latch here, the core did not" : "the core latched where no rule does");
            unlatch += ev.unlatched;
            for (int j = 0; j < ev.n_latch && j < RG_GATE_EV_LATCH_MAX; j++) if (ev.latch[j] < RG_GATE_LATCH_N) latch_n[ev.latch[j]]++;
            free(buf);

            int mv = 0, mv2 = 0;
            check_output(&s, &c, &sh, cnow, it, &mv);
            moving_out += mv;
            const uint64_t later = sadd(cnow, fz_chance(500) ? fz_below(c.lease_ns + 1u) : fz_below(2u * c.hold_ns + 1u));
            check_output(&s, &c, &sh, later, it, &mv2);   /* the pure output, later, without a call */
            check_motor(&s, &c, cnow, pub++, it);
        }
    }
    printf("fuzz_gate: %ld episodes; rc OK %ld BAD_FRAME %ld CFG_MISMATCH %ld UNSAFE_CMD %ld CLOCK %ld STALE_FRAME %ld BUSY %ld; "
           "%ld mutated frames; %ld unlatches; %ld steps with a moving output\n", episodes, rc_n[0], rc_n[1], rc_n[2], rc_n[3],
           rc_n[4], rc_n[5], rc_n[6], mutated, unlatch, moving_out);
    printf("fuzz_gate: latches");
    for (int j = 1; j < RG_GATE_LATCH_N; j++) printf(" %s %ld", rg_gate_latch_name(j), latch_n[j]);
    printf("\n");
    return fz_report("FUZZ_GATE", iters, seed) ? 1 : 0;
}
