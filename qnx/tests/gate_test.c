/*
 * gate_test.c - unit tests for the actuation gate core (qnx/src/rg_gate_core.c): scenarios
 * S1-S13 (below; docs/rg-gate.md section 12), golden RGC1/RGM1 vectors (the same hex is
 * asserted by bridge/tests/test_gate_wire.py), and a random event loop that checks the
 * oracles G1-G8 after every step, plus the re-arm property G9 over the sequence. G9 judges
 * against the test's own latch time, the largest `now` passed in so far when the gate latched
 * (never read from the core), for sequences whose `now` steps back and fails to 0.
 *
 * Build & run (host):
 *   cc -std=c99 -Wall -Wextra -O2 -ffp-contract=off qnx/src/rg_gate_core.c qnx/tests/gate_test.c \
 *      -o build/gate_test && build/gate_test [steps]
 * Exit status 0 = all checks passed. No libm: special floats are built from their bits.
 */
#include "../src/rg_gate_core.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_fail, g_checks;
#define CHECK(cond, name) do { g_checks++; if (!(cond)) { g_fail++; printf("  FAIL %s:%d %s: %s\n", __FILE__, __LINE__, name, #cond); } } while (0)

/* the demo configuration (docs/rg-gate.md section 9): P = 10 ms, L = 2P + P/2, K = 2, A = 150 ms, W = 50 ms */
#define MS 1000000ull
#define P_NS (10 * MS)
#define L_NS (25 * MS)
#define A_NS (150 * MS)
#define TOL_NS (1 * MS)
#define W_NS (50 * MS)
#define SPEC_TAG 0x55b53048u
static const char SPEC_SHA[] = "55b530481809f7fbaa9ad6c50425e5cc1ba517aaec4acaa22ec080137ff3381f";
static const float CAP = 1.5f + RG_GATE_CAP_TOL;   /* what rg_gate.c passes: spec cap + tolerance */

enum { HELD = RG_GATE_F_HELD, NODEC = RG_GATE_F_NO_DECISION, HFAIL = RG_GATE_F_HOLD_FAILED,
       SZERO = RG_GATE_F_SENSOR_ZERO, RCAP = RG_GATE_F_RANGE_CAPPED, ZZERO = RG_GATE_F_ZONE_ZERO,
       FINAL = RG_GATE_F_FINAL };
enum { OK = RG_GATE_RC_OK, BAD = RG_GATE_RC_BAD_FRAME, CFG = RG_GATE_RC_CFG_MISMATCH,
       UNSAFE = RG_GATE_RC_UNSAFE_CMD, CLOCK = RG_GATE_RC_CLOCK, STALE = RG_GATE_RC_STALE_FRAME,
       BUSY = RG_GATE_RC_BUSY };
enum { LATCHED = RG_GATE_LATCHED, LIVE = RG_GATE_LIVE };

/* ---- bits, bytes, CRC (independent of the core) ---- */
static float fb(uint32_t u) { float f; memcpy(&f, &u, sizeof f); return f; }
static uint32_t bf(float f) { uint32_t u; memcpy(&u, &f, sizeof u); return u; }
static float up(float f) { return fb(bf(f) + 1u); }             /* next float away from zero */
static float neg(float f) { return fb(bf(f) ^ 0x80000000u); }
#define F_NAN fb(0x7FC00000u)
#define F_INF fb(0x7F800000u)
#define F_NINF fb(0xFF800000u)
static uint64_t sadd(uint64_t a, uint64_t b) { return a > UINT64_MAX - b ? UINT64_MAX : a + b; }
static uint64_t ssub(uint64_t a, uint64_t b) { return a > b ? a - b : 0; }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) { uint32_t v = 0; for (int i = 3; i >= 0; i--) v = (v << 8) | p[i]; return v; }
static uint64_t rd64(const uint8_t *p) { uint64_t v = 0; for (int i = 7; i >= 0; i--) v = (v << 8) | p[i]; return v; }
static void wr32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static uint32_t crc_bitwise(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c & 1u) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
    }
    return ~c;
}
static void fix_crc(uint8_t *b, size_t n) { wr32(b + n - 4, crc_bitwise(b, n - 4)); }
static void to_hex(const uint8_t *b, size_t n, char *out) {
    static const char d[] = "0123456789abcdef";
    for (size_t i = 0; i < n; i++) { out[2 * i] = d[b[i] >> 4]; out[2 * i + 1] = d[b[i] & 15]; }
    out[2 * n] = '\0';
}

/* ---- configuration, frames, writes ---- */
static rg_gate_cfg_t cfg_n(uint32_t lease_periods, uint32_t k) {
    rg_gate_cfg_t c;
    int rc = rg_gate_cfg_init(&c, 10000, lease_periods, k, CAP, CAP, A_NS, W_NS, rg_gate_spec_tag(SPEC_SHA));
    if (rc != 0) printf("  cfg_init(%u, %u): %s\n", lease_periods, k, rg_gate_cfg_error(rc));
    return c;
}

static rg_gate_cmd_t fr(unsigned flags, uint64_t cycle, uint64_t t_cycle, uint64_t t_dec, uint64_t t_prop,
                        float vx, float vy, float wz) {
    rg_gate_cmd_t f;
    memset(&f, 0, sizeof f);
    f.flags = (uint16_t)flags;
    f.cycle = cycle; f.t_cycle_ns = t_cycle; f.t_decided_ns = t_dec; f.t_prop_ns = t_prop;
    f.dec_seq = (uint32_t)(t_dec / MS);
    f.decision = (flags & HELD) ? 0 : (flags & NODEC) ? 0xFF : 2;
    f.reason = 0xFF; f.range_age = 0xFFFF;
    f.vx = vx; f.vy = vy; f.wz = wz; f.range_m = -1.0f;
    f.period_us = 10000; f.spec_tag = SPEC_TAG; f.ctl_misses = 0;
    return f;
}
static rg_gate_cmd_t nodec(uint64_t cycle, uint64_t t_cycle) { return fr(NODEC, cycle, t_cycle, 0, 0, 0.0f, 0.0f, 0.0f); }
/* a HELD frame of the decision made at t_dec on a proposal sent 5 ms earlier */
static rg_gate_cmd_t held(uint64_t cycle, uint64_t t_cycle, uint64_t t_dec, float vx, float wz) {
    return fr(HELD, cycle, t_cycle, t_dec, t_dec - 5 * MS, vx, 0.0f, wz);
}
static int put(rg_gate_t *s, const rg_gate_cfg_t *c, uint32_t id, const rg_gate_cmd_t *f, uint64_t now, rg_gate_event_t *ev) {
    uint8_t b[RG_GATE_CMD_LEN];
    rg_gate_cmd_encode(f, b);
    return rg_gate_on_write(s, c, id, b, sizeof b, now, ev);
}
static rg_gate_out_t out(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now) {
    rg_gate_out_t o;
    rg_gate_output(s, c, now, &o);
    return o;
}
static int zero_bits(const rg_gate_out_t *o) { return bf(o->v[0]) == 0u && bf(o->v[1]) == 0u && bf(o->v[2]) == 0u; }
static int same_cmd(const rg_gate_cmd_t *a, const rg_gate_cmd_t *b) {
    return a->flags == b->flags && a->cycle == b->cycle && a->t_cycle_ns == b->t_cycle_ns &&
           a->t_decided_ns == b->t_decided_ns && a->t_prop_ns == b->t_prop_ns && a->dec_seq == b->dec_seq &&
           a->decision == b->decision && a->reason == b->reason && a->range_age == b->range_age &&
           bf(a->vx) == bf(b->vx) && bf(a->vy) == bf(b->vy) && bf(a->wz) == bf(b->wz) &&
           bf(a->range_m) == bf(b->range_m) && a->period_us == b->period_us && a->spec_tag == b->spec_tag &&
           a->ctl_misses == b->ctl_misses;
}
static int same_motor(const rg_gate_motor_t *a, const rg_gate_motor_t *b) {
    return a->state == b->state && a->out_reason == b->out_reason && a->latch_reason == b->latch_reason &&
           a->fresh == b->fresh && a->frame_flags == b->frame_flags && a->boot_epoch == b->boot_epoch &&
           a->pub_seq == b->pub_seq && a->gate_tick == b->gate_tick && bf(a->vx) == bf(b->vx) &&
           bf(a->vy) == bf(b->vy) && bf(a->wz) == bf(b->wz) && a->valid_for_us == b->valid_for_us &&
           a->frame_cycle == b->frame_cycle && a->dec_seq == b->dec_seq && bf(a->range_m) == bf(b->range_m) &&
           a->range_age == b->range_age && a->writer_epoch == b->writer_epoch && a->guard_misses == b->guard_misses &&
           a->ticks_since_frame == b->ticks_since_frame && a->pub_kind == b->pub_kind && a->latches == b->latches;
}

/* Every field except the counters a refused or foreign event may change (refused_*, foreign,
 * foreign_bad, bad_open_id, clock_future, closes_other) and now_hw, which every entry point
 * raises to its now (the random loop checks it against its own maximum of the times). */
static int same_core(const rg_gate_t *a, const rg_gate_t *b) {
    return a->state == b->state && a->latch_reason == b->latch_reason && a->have_frame == b->have_frame &&
           a->fresh == b->fresh && a->latch_ns == b->latch_ns && memcmp(a->cmd, b->cmd, sizeof a->cmd) == 0 &&
           a->cmd_flags == b->cmd_flags && a->range_age == b->range_age && a->dec_seq == b->dec_seq &&
           a->range_bits == b->range_bits && a->guard_misses == b->guard_misses && a->cmd_t_prop == b->cmd_t_prop &&
           a->cmd_t_decided == b->cmd_t_decided && a->cmd_cycle == b->cmd_cycle && a->refresh_ns == b->refresh_ns &&
           a->accept_tick == b->accept_tick && a->writer == b->writer && a->writer_epoch == b->writer_epoch &&
           a->writer_last_ok_ns == b->writer_last_ok_ns && a->last_cycle == b->last_cycle &&
           a->last_t_cycle == b->last_t_cycle && a->final_seen == b->final_seen &&
           a->last_counted_t_dec == b->last_counted_t_dec &&
           memcmp(a->fresh_seq, b->fresh_seq, sizeof a->fresh_seq) == 0 && a->boot_epoch == b->boot_epoch &&
           a->ticks == b->ticks && a->accepted == b->accepted && a->takeovers == b->takeovers &&
           a->closes == b->closes && memcmp(a->latches, b->latches, sizeof a->latches) == 0 &&
           a->latches_total == b->latches_total && a->unlatches == b->unlatches &&
           a->fresh_ignored_old == b->fresh_ignored_old && a->lag_min_ns == b->lag_min_ns &&
           a->lag_max_ns == b->lag_max_ns && memcmp(a->react, b->react, sizeof a->react) == 0 &&
           a->react_max == b->react_max && a->hold_on == b->hold_on && a->hold_t_dec == b->hold_t_dec &&
           a->hold_start_cycle == b->hold_start_cycle && a->holds == b->holds && a->hold_cycles_max == b->hold_cycles_max;
}

/* The time rule restated: an entry point first raises now_hw to its now, and a latch is dated
 * at now_hw, the largest now passed in so far (= now while time runs forward; a now that went
 * back must not date a latch before any time the gate has already seen). */
static void ref_begin(rg_gate_t *e, uint64_t now) { if (now > e->now_hw) e->now_hw = now; }
/* An entry point's first steps restated (ref_begin, then EXPIRE of docs/rg-gate.md section 4, which judges the
 * lease at now itself); returns the latch reason or -1 */
static int ref_expire(rg_gate_t *e, const rg_gate_cfg_t *c, uint64_t now) {
    int r = -1;
    ref_begin(e, now);
    if (e->state == LIVE && !e->have_frame) r = RG_GATE_LATCH_LEASE;
    else if (e->have_frame && now < e->refresh_ns) r = RG_GATE_LATCH_CLOCK;
    else if (e->have_frame && now - e->refresh_ns > c->lease_ns) r = RG_GATE_LATCH_LEASE;
    if (r >= 0) {
        e->state = LATCHED; e->latch_reason = (uint8_t)r; e->latch_ns = e->now_hw; e->fresh = 0; e->have_frame = 0;
        if (e->latches[r] != UINT32_MAX) e->latches[r]++;
        if (e->latches_total != UINT32_MAX) e->latches_total++;
    }
    return r;
}
static int latched_at(const rg_gate_t *s, uint64_t t, int reason) {
    return s->state == LATCHED && s->latch_reason == reason && s->latch_ns == t && s->fresh == 0 && !s->have_frame;
}
static int latched_now(const rg_gate_t *s, uint64_t now, int reason) { return latched_at(s, now, reason); }
static int latch_of_rc(int rc) {
    switch (rc) {
    case CFG: return RG_GATE_LATCH_CFG_MISMATCH;
    case UNSAFE: return RG_GATE_LATCH_UNSAFE_CMD;
    case CLOCK: return RG_GATE_LATCH_CLOCK;
    case STALE: return RG_GATE_LATCH_STALE_FRAME;
    default: return RG_GATE_LATCH_BAD_FRAME;
    }
}

/* The frame checks of docs/rg-gate.md section 3, restated (counted bits instead of masks). */
static int ref_finite(float f) { return ((bf(f) >> 23) & 0xFFu) != 0xFFu; }
static int ref_caps(const rg_gate_cfg_t *c, float vx, float vy, float wz) {
    double x = vx, y = vy, m = c->vmax_mps;
    return x * x + y * y <= m * m && wz <= c->wmax_radps && wz >= neg(c->wmax_radps);
}
static int spec_check(const rg_gate_cfg_t *c, const rg_gate_cmd_t *f, uint64_t now) {
    const unsigned fl = f->flags;
    const int h = !!(fl & HELD), nd = !!(fl & NODEC), hf = !!(fl & HFAIL);
    const int sz = !!(fl & SZERO), rcp = !!(fl & RCAP), zz = !!(fl & ZZERO), fin = !!(fl & FINAL);
    const int moving = !(f->vx == 0.0f) || !(f->vy == 0.0f) || !(f->wz == 0.0f);
    if ((fl >> 7) != 0u || h + nd + hf != 1 || nd != (f->t_decided_ns == 0) || (nd && f->t_prop_ns != 0) ||
        (sz + rcp + zz > 0 && !h) || sz + rcp + zz > 1 || (fin && (h || sz + rcp + zz > 0)) ||
        (moving && (!h || sz || zz || fin)) || f->cycle == 0)
        return BAD;
    if (f->period_us != c->period_us || f->spec_tag != c->spec_tag || f->spec_tag == 0) return CFG;
    if (!ref_finite(f->vx) || !ref_finite(f->vy) || !ref_finite(f->wz) || !ref_caps(c, f->vx, f->vy, f->wz)) return UNSAFE;
    if (h && !(f->t_prop_ns >= 1 && f->t_prop_ns <= f->t_decided_ns && f->t_prop_ns <= f->t_cycle_ns &&
               f->t_cycle_ns - f->t_prop_ns <= c->hold_ns)) return UNSAFE;
    if ((f->t_cycle_ns > now ? f->t_cycle_ns - now : 0) > c->tol_ns) return CLOCK;
    if ((f->t_decided_ns > now ? f->t_decided_ns - now : 0) > c->tol_ns) return CLOCK;
    if ((now > f->t_cycle_ns ? now - f->t_cycle_ns : 0) > c->lease_ns) return STALE;
    return OK;
}

/* A gate made LIVE by writer 1 with distinct decisions after its START latch at t0. The last
 * accepted frame is HELD (vx, 0, wz) with t_cycle == *t, accepted at *t; *cyc is the next
 * cycle, *dec the last decision time. */
static void make_live(rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t t0, float vx, float wz,
                      uint64_t *t, uint64_t *cyc, uint64_t *dec) {
    uint64_t now = t0 + P_NS, n = 1, d = 0;
    rg_gate_cmd_t f = nodec(n++, now);
    rg_gate_init(s, t0);
    put(s, c, 1, &f, now, NULL);
    for (uint32_t i = 0; i < RG_GATE_K_MAX && s->state != LIVE; i++) {
        now += P_NS;
        d = now - 2 * MS;
        f = held(n++, now, d, vx, wz);
        f.dec_seq = 100 + i;
        put(s, c, 1, &f, now, NULL);
    }
    *t = now; *cyc = n; *dec = d;
}

/* ---- S1 start ---- */
static void s1_start(void) {
    rg_gate_cfg_t c = cfg_n(2, 2);
    rg_gate_t s;
    rg_gate_event_t ev;
    const uint64_t T0 = 1000 * MS;
    rg_gate_init(&s, T0);
    CHECK(s.state == LATCHED && s.latch_reason == RG_GATE_LATCH_START && s.latch_ns == T0, "S1 init: LATCHED(START)");
    CHECK(s.now_hw == T0, "S1 init: now_hw = the init time");
    CHECK(s.latches_total == 1 && s.latches[RG_GATE_LATCH_START] == 1 && s.writer == 0 && !s.have_frame, "S1 one latch, no writer");
    CHECK(s.boot_epoch == ((uint32_t)(T0 / MS) | 1u) && rg_gate_boot_epoch(2 * MS) == 3u, "S1 boot_epoch = ms | 1");
    int churn = 0, moving = 0;
    for (uint64_t i = 1; i <= 1000; i++) {
        const uint64_t now = T0 + i * P_NS;
        rg_gate_tick(&s, &c, now, &ev);
        churn += ev.n_latch != 0 || ev.zero_edge;
        if (i % 7 == 0) { rg_gate_expire(&s, &c, now, &ev); churn += ev.n_latch != 0; }   /* status reads */
        const rg_gate_out_t o = out(&s, &c, now);
        moving += !zero_bits(&o) || o.reason != RG_GATE_OUT_LATCHED || o.valid_for_ns != 0;
    }
    CHECK(churn == 0 && s.latch_ns == T0 && s.latches_total == 1 && s.latch_reason == RG_GATE_LATCH_START,
          "S1 1000 ticks: latch_ns unchanged and latches == 1 (no churn)");
    CHECK(moving == 0 && s.ticks == 1000 && s.state == LATCHED, "S1 +0.0f LATCHED throughout");
    CHECK(s.now_hw == T0 + 1000 * P_NS, "S1 every tick and status read raises now_hw (latch_ns stays T0)");
    rg_gate_tick(&s, &c, T0, &ev);
    rg_gate_expire(&s, &c, 0, &ev);
    CHECK(s.now_hw == T0 + 1000 * P_NS && s.latch_ns == T0 && ev.n_latch == 0, "S1 an earlier now never lowers now_hw");
}

/* ---- S2 bind and re-arm ---- */
static void s2_rearm(void) {
    rg_gate_cfg_t c = cfg_n(2, 2);
    rg_gate_t s;
    rg_gate_event_t ev;
    rg_gate_cmd_t f;
    const uint64_t T0 = 1000 * MS;
    uint64_t t = T0, n;
    int ok = 1;
    rg_gate_init(&s, T0);
    for (n = 1; n <= 5; n++) {
        t += P_NS;
        f = nodec(n, t);
        ok &= put(&s, &c, 1, &f, t, &ev) == OK && ev.accepted;
        if (n == 1)
            CHECK(ev.bound && !ev.takeover && ev.writer == 1 && ev.prev_writer == 0 && s.writer_epoch == 1 && ev.n_latch == 0,
                  "S2 the first valid frame binds (no extra latch)");
    }
    CHECK(ok && s.state == LATCHED && s.latch_reason == RG_GATE_LATCH_START && s.have_frame && s.fresh == 0,
          "S2 NO_DECISION frames are accepted and keep the latch");
    CHECK(out(&s, &c, t).reason == RG_GATE_OUT_LATCHED, "S2 output stays LATCHED");
    t += P_NS; f = held(n++, t, T0 - 20 * MS, 0.4f, 0.1f);
    CHECK(put(&s, &c, 1, &f, t, &ev) == OK && s.fresh == 0 && s.fresh_ignored_old == 1, "S2 a decision before the latch is ignored");
    t += P_NS; f = held(n++, t, T0, 0.4f, 0.1f);
    CHECK(put(&s, &c, 1, &f, t, &ev) == OK && s.fresh == 0 && s.fresh_ignored_old == 2, "S2 a decision at the latch time is ignored");
    t += P_NS; f = fr(HFAIL, n++, t, t - 1 * MS, t - 3 * MS, 0.0f, 0.0f, 0.0f);
    CHECK(put(&s, &c, 1, &f, t, &ev) == OK && s.fresh == 0, "S2 a HOLD_FAILED frame never counts");
    t += P_NS;
    const uint64_t d1 = t - 2 * MS;
    f = held(n++, t, d1, 0.4f, 0.1f); f.dec_seq = 101;
    CHECK(put(&s, &c, 1, &f, t, &ev) == OK && s.fresh == 1 && s.state == LATCHED && !ev.unlatched,
          "S2 one decision after the latch is not enough");
    for (int i = 0; i < 3; i++) {
        t += P_NS; f = held(n++, t, d1, 0.4f, 0.1f); f.dec_seq = 101;
        put(&s, &c, 1, &f, t, &ev);
    }
    CHECK(s.fresh == 1 && s.state == LATCHED, "S2 frames repeating the same decision count once");
    t += P_NS;
    const uint64_t d2 = t - 2 * MS;
    f = held(n++, t, d2, 0.4f, 0.1f); f.dec_seq = 102;
    CHECK(put(&s, &c, 1, &f, t, &ev) == OK && ev.unlatched && s.state == LIVE &&
          s.latch_reason == RG_GATE_LATCH_NONE && s.unlatches == 1 && s.fresh == 2, "S2 the second distinct decision re-arms");
    CHECK(ev.n_unlatch_seq == 2 && ev.unlatch_seq[0] == 101 && ev.unlatch_seq[1] == 102, "S2 UNLATCH lists the counted dec_seq");
    rg_gate_out_t o = out(&s, &c, t);
    CHECK(o.reason == RG_GATE_OUT_PASS && bf(o.v[0]) == bf(0.4f) && bf(o.v[1]) == 0u && bf(o.v[2]) == bf(0.1f),
          "S2 LIVE passes the stored command");
    const uint64_t t_live = t;   /* time of s's last frame (t restarts below for K = 3 and K = 1) */

    /* K = 3: two decisions are not enough, the third re-arms; K = 1: one is enough */
    rg_gate_cfg_t c3 = cfg_n(2, 3), c1 = cfg_n(2, 1);
    rg_gate_t s3, s1;
    rg_gate_init(&s3, T0); rg_gate_init(&s1, T0);
    t = T0;
    for (n = 1; n <= 3; n++) {
        t += P_NS; f = held(n, t, t - 2 * MS, 0.3f, 0.0f);
        put(&s3, &c3, 1, &f, t, NULL);
        put(&s1, &c1, 1, &f, t, NULL);
        if (n == 1) CHECK(s1.state == LIVE && s1.unlatches == 1, "S2 K = 1: one decision re-arms");
        if (n == 2) CHECK(s3.state == LATCHED && s3.fresh == 2, "S2 K = 3: two decisions are not enough");
    }
    CHECK(s3.state == LIVE && s3.unlatches == 1, "S2 K = 3: the third decision re-arms");

    /* decide_rc: a nonzero decode result is BAD_FRAME whatever the frame */
    rg_gate_t sb = s;
    f = held(n++, t_live + P_NS, t_live, 0.4f, 0.0f);
    CHECK(rg_gate_apply(&sb, &c, 1, 99, &f, t_live + P_NS, &ev) == BAD && latched_now(&sb, t_live + P_NS, RG_GATE_LATCH_BAD_FRAME),
          "S2 apply: any decode_rc != OK counts as BAD_FRAME");
    sb = s;
    CHECK(rg_gate_on_write(&sb, &c, 1, NULL, RG_GATE_CMD_LEN, t_live + P_NS, &ev) == BAD, "S2 on_write: NULL buffer is BAD_FRAME");
}

/* ---- S3 lease boundary ---- */
static void s3_lease(void) {
    rg_gate_cfg_t c = cfg_n(2, 2);
    rg_gate_t s0, s;
    rg_gate_event_t ev;
    rg_gate_cmd_t f;
    uint64_t t, cyc, dec;
    make_live(&s0, &c, 1000 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
    CHECK(s0.state == LIVE && s0.refresh_ns == t && c.lease_ns == L_NS, "S3 setup: LIVE, refresh = last t_cycle, L = 25 ms");
    s = s0;
    rg_gate_out_t o = out(&s, &c, t + L_NS);
    CHECK(o.reason == RG_GATE_OUT_PASS && bf(o.v[0]) == bf(0.5f) && o.valid_for_ns == 0, "S3 PASS at exactly refresh + L");
    o = out(&s, &c, t + L_NS + 1);
    CHECK(o.reason == RG_GATE_OUT_LEASE && zero_bits(&o) && o.valid_for_ns == 0, "S3 zero 1 ns after refresh + L");
    rg_gate_tick(&s, &c, t + L_NS, &ev);
    CHECK(s.state == LIVE && ev.n_latch == 0, "S3 a tick at refresh + L keeps LIVE");
    rg_gate_tick(&s, &c, t + L_NS + 1, &ev);
    CHECK(latched_now(&s, t + L_NS + 1, RG_GATE_LATCH_LEASE) && ev.n_latch == 1 && ev.latch[0] == RG_GATE_LATCH_LEASE,
          "S3 the next tick latches LEASE");
    CHECK(!ev.zero_edge, "S3 a lapse is no zero edge (the output was zero already)");
    const uint32_t nl = s.latches_total;
    for (uint64_t i = 2; i < 50; i++) rg_gate_tick(&s, &c, t + L_NS + i * P_NS, &ev);
    CHECK(s.latches_total == nl && s.latch_ns == t + L_NS + 1, "S3 no re-latch without a frame");

    s = s0;
    o = out(&s, &c, UINT64_MAX);
    CHECK(o.reason == RG_GATE_OUT_LEASE && zero_bits(&o), "S3 now = UINT64_MAX: zero");
    rg_gate_tick(&s, &c, UINT64_MAX, &ev);
    CHECK(latched_now(&s, UINT64_MAX, RG_GATE_LATCH_LEASE), "S3 now = UINT64_MAX latches LEASE");

    s = s0;
    o = out(&s, &c, t - 1);
    CHECK(o.reason == RG_GATE_OUT_LEASE && zero_bits(&o), "S3 now < refresh: zero");
    rg_gate_tick(&s, &c, t - 1, &ev);
    CHECK(latched_at(&s, t, RG_GATE_LATCH_CLOCK) && ev.latch[0] == RG_GATE_LATCH_CLOCK,
          "S3 now < refresh latches CLOCK, dated at the last accepted frame (t), not at the earlier now");
    s = s0;
    rg_gate_expire(&s, &c, t - 1, &ev);
    CHECK(latched_at(&s, t, RG_GATE_LATCH_CLOCK), "S3 a status read with now < refresh latches CLOCK (dated t)");

    /* A now of 0 (a caller's failed clock read; rg_gate.c latches STOP instead) latches CLOCK dated at the last accepted
     * frame, not at 0: the decision the guard still holds from before the latch does not count
     * (fresh_ignored_old) and exactly K new decisions re-arm (docs/rg-gate.md section 4). Dated at 0, the held
     * decision counted: with K = 1 the gate passed 0.5 m/s again with no new decision. */
    for (uint32_t k = 1; k <= 3; k++) {
        const rg_gate_cfg_t ck = cfg_n(2, k);
        uint64_t tk, kc, kd;
        make_live(&s, &ck, 1000 * MS, 0.5f, 0.0f, &tk, &kc, &kd);
        tk += P_NS;
        const uint64_t d3 = tk - 2 * MS;                                    /* decided while LIVE */
        f = held(kc++, tk, d3, 0.5f, 0.0f);
        int ok = put(&s, &ck, 1, &f, tk, &ev) == OK && s.state == LIVE;
        rg_gate_tick(&s, &ck, 0, &ev);                                       /* the clock read failed */
        ok &= latched_at(&s, tk, RG_GATE_LATCH_CLOCK) && out(&s, &ck, 0).reason == RG_GATE_OUT_LATCHED;
        const uint32_t old = s.fresh_ignored_old;
        tk += P_NS; f = held(kc++, tk, d3, 0.5f, 0.0f);                    /* the clock works again */
        ok &= put(&s, &ck, 1, &f, tk, &ev) == OK && s.fresh == 0 && s.fresh_ignored_old == old + 1 &&
              s.state == LATCHED && out(&s, &ck, tk).reason == RG_GATE_OUT_LATCHED;
        uint32_t need = 0;
        while (s.state != LIVE && need < RG_GATE_K_MAX) {
            tk += P_NS; need++;
            f = held(kc++, tk, tk - 2 * MS, 0.5f, 0.0f);
            put(&s, &ck, 1, &f, tk, &ev);
        }
        char m[200];
        snprintf(m, sizeof m, "S3 K = %u: CLOCK latch at now = 0 dated at the last frame; the held decision is old, %u new ones re-arm",
                 (unsigned)k, (unsigned)k);
        CHECK(ok && need == k, m);
    }
    /* The guard stalls (LEASE), then a write comes at now = 0 (refused, CLOCK): the
     * re-latch keeps the LEASE time, so the decision held over the stall stays old */
    {
        uint64_t ts, cs, ds;
        make_live(&s, &c, 1000 * MS, 0.5f, 0.0f, &ts, &cs, &ds);
        rg_gate_tick(&s, &c, ts + L_NS + 1, &ev);
        f = held(cs++, ts + 30 * MS, ds, 0.5f, 0.0f);
        CHECK(latched_at(&s, ts + L_NS + 1, RG_GATE_LATCH_LEASE) && put(&s, &c, 1, &f, 0, &ev) == CLOCK &&
              latched_at(&s, ts + L_NS + 1, RG_GATE_LATCH_CLOCK), "S3 a refused write at now = 0 re-latches CLOCK at the LEASE time");
        f = held(cs++, ts + 40 * MS, ds, 0.5f, 0.0f);
        CHECK(put(&s, &c, 1, &f, ts + 40 * MS, &ev) == OK && s.fresh == 0 && s.fresh_ignored_old == 1 && s.state == LATCHED,
              "S3 after it, the decision held over the stall is still ignored");
    }
    /* a close (or stop) at now = 0 is dated at the last accepted frame too */
    s = s0;
    rg_gate_on_close(&s, &c, 1, 0, &ev);
    CHECK(latched_at(&s, t, RG_GATE_LATCH_CLOSE_ABRUPT) && s.writer == 0,
          "S3 a close at now = 0 latches CLOSE_ABRUPT dated at the last accepted frame");
    rg_gate_stop(&s, &c, 0, &ev);
    CHECK(latched_at(&s, t, RG_GATE_LATCH_STOP), "S3 a stop at now = 0 keeps the latch time (never earlier)");

    /* now_hw: a latch at a now that went back is dated at the largest now the gate has seen, not
     * only at or after its last accepted frame. Writer 1 (K = 1) is LIVE with its last frame at
     * t1; the gate then sees hi = t1 + 10 ms through a tick, a status read, a foreign frame
     * (BUSY), a refused foreign frame or a foreign close, none of which latches; then a latch
     * comes at a now that went back (CLOCK: a tick at t1 - 5 ms; a refusal, a close or a stop at
     * t1 + 2 ms). It is dated hi, so the decision the guard made at t1 + 5 ms, before it, does
     * not count; dated at the last frame or at that now, it counted and K = 1 re-armed on it.
     * One new decision then re-arms. */
    {
        static const char *const seen_name[5] = {"a tick", "a status read", "a foreign frame (BUSY)",
                                                 "a refused foreign frame", "a foreign close"};
        static const char *const lname[4] = {"CLOCK", "a refusal of the bound writer", "a close of the bound writer", "a stop"};
        const rg_gate_cfg_t c1 = cfg_n(2, 1);
        for (int lk = 0; lk < 4; lk++) {
            int failed = 0;
            for (int sk = 0; sk < 5; sk++) {
                uint64_t tb, cb, db;
                make_live(&s, &c1, 1000 * MS, 0.5f, 0.0f, &tb, &cb, &db);
                const uint64_t t1 = tb + P_NS, hi = t1 + P_NS;
                f = held(cb++, t1, t1 - 2 * MS, 0.5f, 0.0f);
                int ok = put(&s, &c1, 1, &f, t1, &ev) == OK && s.state == LIVE;
                rg_gate_cmd_t g = nodec(1, hi);
                switch (sk) {                                               /* the gate sees hi */
                case 0: rg_gate_tick(&s, &c1, hi, &ev); break;
                case 1: rg_gate_expire(&s, &c1, hi, &ev); break;
                case 2: ok &= put(&s, &c1, 2, &g, hi, &ev) == BUSY; break;
                case 3: g.period_us = 1; ok &= put(&s, &c1, 2, &g, hi, &ev) == CFG; break;
                default: rg_gate_on_close(&s, &c1, 2, hi, &ev); break;
                }
                ok &= s.state == LIVE && s.now_hw == hi && ev.n_latch == 0;
                uint32_t id = 1;                                            /* the latch, at a now that went back */
                switch (lk) {
                case 0: rg_gate_tick(&s, &c1, t1 - 5 * MS, &ev); ok &= latched_at(&s, hi, RG_GATE_LATCH_CLOCK); break;
                case 1: ok &= rg_gate_apply(&s, &c1, 1, BAD, &f, t1 + 2 * MS, &ev) == BAD &&
                              latched_at(&s, hi, RG_GATE_LATCH_BAD_FRAME); break;
                case 2: rg_gate_on_close(&s, &c1, 1, t1 + 2 * MS, &ev); id = 3;       /* a restarted guard binds next */
                        ok &= latched_at(&s, hi, RG_GATE_LATCH_CLOSE_ABRUPT) && s.writer == 0; break;
                default: rg_gate_stop(&s, &c1, t1 + 2 * MS, &ev); ok &= latched_at(&s, hi, RG_GATE_LATCH_STOP); break;
                }
                ok &= s.now_hw == hi;
                const uint32_t old = s.fresh_ignored_old;
                f = held(id == 1 ? cb++ : 1, hi + P_NS, t1 + 5 * MS, 0.5f, 0.0f);    /* decided before the latch */
                ok &= put(&s, &c1, id, &f, hi + P_NS, &ev) == OK && s.state == LATCHED && s.fresh == 0 &&
                      s.fresh_ignored_old == old + 1 && out(&s, &c1, hi + P_NS).reason == RG_GATE_OUT_LATCHED;
                f = held(id == 1 ? cb++ : 2, hi + 2 * P_NS, hi + 2 * P_NS - 2 * MS, 0.5f, 0.0f);   /* decided after it */
                ok &= put(&s, &c1, id, &f, hi + 2 * P_NS, &ev) == OK && ev.unlatched && s.state == LIVE;
                if (!ok) { failed++; printf("    S3 now_hw: %s after %s at a later now: wrong\n", lname[lk], seen_name[sk]); }
            }
            char m[260];
            snprintf(m, sizeof m, "S3 %s at a now that went back, after a tick, status read, foreign frame, refused foreign "
                     "frame or foreign close at a later now: dated at the largest now seen; the decision made before it never counts",
                     lname[lk]);
            CHECK(failed == 0, m);
        }
    }

    /* the lease runs from the frame's cycle time, not from its arrival */
    s = s0;
    f = held(cyc, t + 5 * MS, t + 3 * MS, 0.5f, 0.0f);
    CHECK(put(&s, &c, 1, &f, t + 20 * MS, &ev) == OK && s.refresh_ns == t + 5 * MS, "S3 a late frame refreshes from t_cycle");
    CHECK(out(&s, &c, t + 30 * MS).reason == RG_GATE_OUT_PASS && out(&s, &c, t + 30 * MS + 1).reason == RG_GATE_OUT_LEASE,
          "S3 lease end = t_cycle + L");
    s = s0;
    f = held(cyc, t + 10 * MS + TOL_NS, t + 9 * MS, 0.5f, 0.0f);
    CHECK(put(&s, &c, 1, &f, t + 10 * MS, &ev) == OK && s.refresh_ns == t + 10 * MS, "S3 a frame from the future refreshes from now");
}

/* ---- S4 hold cut ---- */
static void s4_hold(void) {
    rg_gate_cfg_t c = cfg_n(2, 2);
    rg_gate_t s;
    rg_gate_event_t ev;
    uint64_t t, cyc, dec;
    make_live(&s, &c, 1000 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
    t += P_NS;
    const uint64_t tp = t - (A_NS - 10 * MS), td = t - 1 * MS;     /* a proposal 140 ms old */
    rg_gate_cmd_t f = fr(HELD, cyc++, t, td, tp, 0.5f, 0.0f, 0.0f);
    CHECK(put(&s, &c, 1, &f, t, &ev) == OK && s.state == LIVE, "S4 accepted with t_cycle - t_prop = 140 ms");
    const uint32_t nl = s.latches_total;
    rg_gate_out_t o = out(&s, &c, tp + A_NS);                        /* t + 10 ms: inside the lease */
    CHECK(o.reason == RG_GATE_OUT_PASS && o.valid_for_ns == 0 && bf(o.v[0]) == bf(0.5f), "S4 PASS at exactly t_prop + A");
    o = out(&s, &c, tp + A_NS - 1);
    CHECK(o.reason == RG_GATE_OUT_PASS && o.valid_for_ns == 1, "S4 valid_for = 1 ns just before the hold end");
    o = out(&s, &c, tp + A_NS + 1);
    CHECK(o.reason == RG_GATE_OUT_HOLD && zero_bits(&o) && o.valid_for_ns == 0, "S4 HOLD zero 1 ns after t_prop + A");
    rg_gate_tick(&s, &c, tp + A_NS + 1, &ev);
    CHECK(s.state == LIVE && ev.n_latch == 0 && s.latches_total == nl, "S4 the hold cut does not latch");
    CHECK(out(&s, &c, t - 1).reason == RG_GATE_OUT_LEASE, "S4 (now < refresh is LEASE before HOLD)");
    f = fr(HFAIL, cyc++, t + P_NS, td, tp, 0.0f, 0.0f, 0.0f);
    CHECK(put(&s, &c, 1, &f, t + P_NS, &ev) == OK && ev.hold_end && ev.hold_cycles == 1 && s.holds == 1 &&
          s.state == LIVE && out(&s, &c, t + P_NS).reason == RG_GATE_OUT_ZERO_CMD,
          "S4 the guard's HOLD_FAILED for the held decision: HOLD_END, still LIVE, ZERO_CMD");
}

/* ---- S5 writer binding ---- */
static void s5_binding(void) {
    rg_gate_cfg_t c = cfg_n(2, 2);
    rg_gate_t s, e;
    rg_gate_event_t ev;
    rg_gate_cmd_t f;
    uint64_t t, cyc, dec;
    make_live(&s, &c, 1000 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
    /* the guard's release index jumps after a stall: any increase is accepted */
    t += P_NS; f = held(500, t, dec, 0.5f, 0.0f);
    CHECK(put(&s, &c, 1, &f, t, &ev) == OK && s.last_cycle == 500, "S5 release index jump accepted");
    /* a foreign valid frame while the bound writer is alive: BUSY, no change */
    e = s;
    f = nodec(1, t + 1 * MS);
    CHECK(put(&s, &c, 2, &f, t + 1 * MS, &ev) == BUSY && same_core(&s, &e) && s.foreign == 1 && !ev.accepted,
          "S5 foreign valid frame while the writer is alive: BUSY, nothing changes");
    e = s;
    CHECK(put(&s, &c, 2, &f, t + L_NS, &ev) == BUSY && same_core(&s, &e), "S5 still BUSY at exactly L of silence");
    e = s;
    CHECK(put(&s, &c, 0, &f, t + 1 * MS, &ev) == BUSY && same_core(&s, &e) && s.bad_open_id == 1, "S5 open_id 0 never binds");
    /* the bound writer closes (kill -9): CLOSE_ABRUPT, unbind; a new writer at cycle 1 binds. The
     * probes above passed t + L, then t + 1 ms: the latch is dated t + L, the largest now seen */
    rg_gate_on_close(&s, &c, 1, t + 2 * MS, &ev);
    CHECK(latched_at(&s, t + L_NS, RG_GATE_LATCH_CLOSE_ABRUPT) && s.now_hw == t + L_NS && s.writer == 0 &&
          s.writer_last_ok_ns == 0 && ev.zero_edge && s.closes == 1,
          "S5 close of the bound writer: CLOSE_ABRUPT dated at the largest now seen (t + L), unbound, zero edge");
    f = nodec(1, t + 3 * MS);
    CHECK(put(&s, &c, 2, &f, t + 3 * MS, &ev) == OK && ev.bound && !ev.takeover && s.writer == 2 && s.last_cycle == 1 &&
          s.writer_epoch == 2 && ev.n_latch == 0, "S5 a restarted guard at cycle 1 binds (order reset)");
    e = s;
    rg_gate_on_close(&s, &c, 1, t + 4 * MS, &ev);
    CHECK(same_core(&s, &e) && s.closes_other == 1, "S5 closing the old OCB changes nothing");
    e = s;
    f = held(501, t + 4 * MS, dec, 0.5f, 0.0f);
    CHECK(put(&s, &c, 1, &f, t + 4 * MS, &ev) == BUSY && same_core(&s, &e), "S5 the old writer's frames now get BUSY");

    /* takeover after L of silence */
    make_live(&s, &c, 2000 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
    f = nodec(1, t + L_NS + 1);
    CHECK(put(&s, &c, 2, &f, t + L_NS + 1, &ev) == OK && ev.takeover && ev.bound && ev.prev_writer == 1 && ev.writer == 2 &&
          s.takeovers == 1 && s.last_cycle == 1 && s.state == LATCHED && s.latch_reason == RG_GATE_LATCH_TAKEOVER &&
          s.latch_ns == t + L_NS + 1, "S5 a foreign frame after L of silence takes over (order reset)");
    CHECK(ev.n_latch == 2 && ev.latch[0] == RG_GATE_LATCH_LEASE && ev.latch[1] == RG_GATE_LATCH_TAKEOVER,
          "S5 takeover events: LEASE (expired first), then TAKEOVER");
    e = s;
    rg_gate_on_close(&s, &c, 1, t + L_NS + 2, &ev);
    CHECK(same_core(&s, &e), "S5 closing the replaced OCB changes nothing");
    e = s;
    rg_gate_on_close(&s, &c, 77, t + L_NS + 2, &ev);
    CHECK(same_core(&s, &e) && s.closes_other == 2, "S5 closing an unknown OCB changes nothing");
    /* the new writer re-arms with its own decisions */
    uint64_t now = t + L_NS + 1;
    for (uint64_t n = 2; n <= 3; n++) {
        now += P_NS; f = held(n, now, now - 2 * MS, 0.2f, 0.0f);
        put(&s, &c, 2, &f, now, &ev);
    }
    CHECK(s.state == LIVE && s.writer == 2, "S5 the new writer re-arms after two decisions");
}

/* ---- S6 one refusal per check ---- */
static rg_gate_cfg_t g6c;
static rg_gate_t g6s;
static uint64_t g6t, g6cyc, g6dec;
#define NOW6 (g6t + 5 * MS)

static rg_gate_cmd_t ok6(void) {       /* a valid HELD frame from writer 1 arriving at NOW6 */
    return fr(HELD, g6cyc, NOW6 - 1 * MS, NOW6 - 3 * MS, NOW6 - 8 * MS, 0.5f, 0.0f, 0.2f);
}
static void refuse_buf(const char *what, const uint8_t *b, size_t len, uint64_t now, int rc, int lr) {
    char m[200];
    rg_gate_t s = g6s, e = g6s;
    rg_gate_event_t ev;
    const int exp_latch = ref_expire(&e, &g6c, now);
    int r = rg_gate_on_write(&s, &g6c, 2, b, len, now, &ev);
    snprintf(m, sizeof m, "S6 %s: a foreign OCB gets %s and nothing else changes", what, rg_gate_rc_name(rc));
    CHECK(r == rc && same_core(&s, &e) && !ev.accepted && !ev.bound && ev.n_latch == (exp_latch >= 0) &&
          s.foreign_bad == g6s.foreign_bad + 1, m);
    s = g6s;
    const rg_gate_out_t before = out(&s, &g6c, now);
    r = rg_gate_on_write(&s, &g6c, 1, b, len, now, &ev);
    const rg_gate_out_t after = out(&s, &g6c, now);
    snprintf(m, sizeof m, "S6 %s: the bound writer gets %s and latches %s", what, rg_gate_rc_name(rc), rg_gate_latch_name(lr));
    CHECK(r == rc && latched_now(&s, now, lr) && !ev.accepted && ev.n_latch >= 1 && ev.latch[ev.n_latch - 1] == lr &&
          zero_bits(&after) && after.reason == RG_GATE_OUT_LATCHED &&
          ev.zero_edge == (rg_gate_nonzero(&before) && !rg_gate_nonzero(&after)), m);
}
static void refuse(const char *what, const rg_gate_cmd_t *f, uint64_t now, int rc) {
    uint8_t b[RG_GATE_CMD_LEN];
    rg_gate_cmd_encode(f, b);
    refuse_buf(what, b, sizeof b, now, rc, latch_of_rc(rc));
}
static void accept6(const char *what, const rg_gate_cmd_t *f, uint64_t now) {
    char m[200];
    rg_gate_t s = g6s, e = g6s;
    rg_gate_event_t ev;
    ref_expire(&e, &g6c, now);
    int r = put(&s, &g6c, 1, f, now, &ev);
    snprintf(m, sizeof m, "S6 %s: accepted from the bound writer, still LIVE", what);
    CHECK(r == OK && ev.accepted && s.state == LIVE && ev.n_latch == 0, m);
    s = g6s;
    r = put(&s, &g6c, 2, f, now, &ev);
    snprintf(m, sizeof m, "S6 %s: BUSY from a foreign OCB", what);
    CHECK(r == BUSY && same_core(&s, &e), m);
}
/* bound writer only: refusals from the order check (a foreign OCB has no order state) */
static void refuse_order(const char *what, const rg_gate_cmd_t *f, uint64_t now) {
    char m[200];
    rg_gate_t s = g6s;
    rg_gate_event_t ev;
    int r = put(&s, &g6c, 1, f, now, &ev);
    snprintf(m, sizeof m, "S6 %s: STALE_FRAME latch", what);
    CHECK(r == STALE && latched_now(&s, now, RG_GATE_LATCH_STALE_FRAME) && s.refused_order == 1, m);
}

static void s6_refusals(void) {
    g6c = cfg_n(2, 2);
    make_live(&g6s, &g6c, 1000 * MS, 0.5f, 0.0f, &g6t, &g6cyc, &g6dec);
    rg_gate_cmd_t f = ok6();
    uint8_t b[RG_GATE_CMD_LEN + 16];
    accept6("the reference frame", &f, NOW6);

    /* layout */
    memset(b, 0, sizeof b);
    rg_gate_cmd_encode(&f, b);
    refuse_buf("size 0", b, 0, NOW6, BAD, RG_GATE_LATCH_BAD_FRAME);
    refuse_buf("size 79", b, 79, NOW6, BAD, RG_GATE_LATCH_BAD_FRAME);
    refuse_buf("size 81", b, 81, NOW6, BAD, RG_GATE_LATCH_BAD_FRAME);
    rg_gate_cmd_encode(&f, b); b[0] ^= 0x01; fix_crc(b, RG_GATE_CMD_LEN);
    refuse_buf("magic", b, RG_GATE_CMD_LEN, NOW6, BAD, RG_GATE_LATCH_BAD_FRAME);
    rg_gate_cmd_encode(&f, b); b[4] = 2; fix_crc(b, RG_GATE_CMD_LEN);
    refuse_buf("version 2", b, RG_GATE_CMD_LEN, NOW6, BAD, RG_GATE_LATCH_BAD_FRAME);
    rg_gate_cmd_encode(&f, b); b[76] ^= 0x80;
    refuse_buf("CRC", b, RG_GATE_CMD_LEN, NOW6, BAD, RG_GATE_LATCH_BAD_FRAME);
    rg_gate_cmd_encode(&f, b); b[50] ^= 0x10;
    refuse_buf("a body bit without its CRC", b, RG_GATE_CMD_LEN, NOW6, BAD, RG_GATE_LATCH_BAD_FRAME);
    f = ok6(); f.flags |= 0x0080u; refuse("reserved bit 7", &f, NOW6, BAD);
    f = ok6(); f.flags |= 0x8000u; refuse("reserved bit 15", &f, NOW6, BAD);

    /* flag rules */
    const uint64_t n = NOW6, tc = n - 1 * MS, td = n - 3 * MS, tp = n - 8 * MS;
    f = fr(0, g6cyc, tc, td, tp, 0, 0, 0); refuse("no class bit", &f, n, BAD);
    f = fr(HELD | HFAIL, g6cyc, tc, td, tp, 0, 0, 0); refuse("HELD + HOLD_FAILED", &f, n, BAD);
    f = fr(HELD | NODEC, g6cyc, tc, td, tp, 0, 0, 0); refuse("HELD + NO_DECISION", &f, n, BAD);
    f = fr(HELD | NODEC | HFAIL, g6cyc, tc, td, tp, 0, 0, 0); refuse("three classes", &f, n, BAD);
    f = fr(NODEC, g6cyc, tc, td, 0, 0, 0, 0); refuse("NO_DECISION with t_decided != 0", &f, n, BAD);
    f = fr(HELD, g6cyc, tc, 0, 0, 0, 0, 0); refuse("HELD with t_decided == 0", &f, n, BAD);
    f = fr(HFAIL, g6cyc, tc, 0, 0, 0, 0, 0); refuse("HOLD_FAILED with t_decided == 0", &f, n, BAD);
    f = fr(NODEC, g6cyc, tc, 0, tp, 0, 0, 0); refuse("NO_DECISION with t_prop != 0", &f, n, BAD);
    f = fr(HFAIL | SZERO, g6cyc, tc, td, tp, 0, 0, 0); refuse("SENSOR_ZERO without HELD", &f, n, BAD);
    f = fr(HFAIL | RCAP, g6cyc, tc, td, tp, 0, 0, 0); refuse("RANGE_CAPPED without HELD", &f, n, BAD);
    f = fr(NODEC | ZZERO, g6cyc, tc, 0, 0, 0, 0, 0); refuse("ZONE_ZERO without HELD", &f, n, BAD);
    f = fr(HELD | SZERO | ZZERO, g6cyc, tc, td, tp, 0, 0, 0); refuse("SENSOR_ZERO + ZONE_ZERO", &f, n, BAD);
    f = fr(HELD | SZERO | RCAP, g6cyc, tc, td, tp, 0, 0, 0); refuse("SENSOR_ZERO + RANGE_CAPPED", &f, n, BAD);
    f = fr(HELD | RCAP | ZZERO, g6cyc, tc, td, tp, 0, 0, 0); refuse("RANGE_CAPPED + ZONE_ZERO", &f, n, BAD);
    f = fr(HELD | FINAL, g6cyc, tc, td, tp, 0, 0, 0); refuse("FINAL + HELD", &f, n, BAD);
    f = fr(HELD | FINAL | ZZERO, g6cyc, tc, td, tp, 0, 0, 0); refuse("FINAL + HELD + ZONE_ZERO", &f, n, BAD);
    f = fr(HFAIL, g6cyc, tc, td, tp, 0.1f, 0, 0); refuse("vx != 0 on HOLD_FAILED", &f, n, BAD);
    f = fr(HFAIL, g6cyc, tc, td, tp, 0, -0.1f, 0); refuse("vy != 0 on HOLD_FAILED", &f, n, BAD);
    f = fr(NODEC, g6cyc, tc, 0, 0, 0, 0, 0.1f); refuse("wz != 0 on NO_DECISION", &f, n, BAD);
    f = fr(HFAIL | FINAL, g6cyc, tc, td, tp, 0.1f, 0, 0); refuse("vx != 0 on FINAL", &f, n, BAD);
    f = fr(HELD | SZERO, g6cyc, tc, td, tp, 0.1f, 0, 0); refuse("vx != 0 on SENSOR_ZERO", &f, n, BAD);
    f = fr(HELD | ZZERO, g6cyc, tc, td, tp, 0, 0, 0.1f); refuse("wz != 0 on ZONE_ZERO", &f, n, BAD);
    f = fr(HFAIL, g6cyc, tc, td, tp, F_NAN, 0, 0); refuse("NaN on HOLD_FAILED", &f, n, BAD);
    f = fr(HFAIL, g6cyc, tc, td, tp, 0, 0, fb(0x00000001u)); refuse("a subnormal on HOLD_FAILED", &f, n, BAD);
    f = ok6(); f.cycle = 0; refuse("cycle 0", &f, n, BAD);
    f = fr(HELD | RCAP, g6cyc, tc, td, tp, 0.3f, 0, 0); accept6("RANGE_CAPPED with a command", &f, n);
    f = fr(HFAIL, g6cyc, tc, td, tp, neg(0.0f), neg(0.0f), neg(0.0f)); accept6("HOLD_FAILED with -0.0f", &f, n);

    /* values: finite, caps, hold rule */
    const float specials[3] = {F_NAN, F_INF, F_NINF};
    const char *sname[3] = {"NaN", "+inf", "-inf"};
    for (int k = 0; k < 3; k++)
        for (int i = 0; i < 3; i++) {
            char w[64];
            f = ok6();
            if (i == 0) f.vx = specials[k]; else if (i == 1) f.vy = specials[k]; else f.wz = specials[k];
            snprintf(w, sizeof w, "%s in component %d", sname[k], i);
            refuse(w, &f, n, UNSAFE);
        }
    f = ok6(); f.vx = CAP; f.wz = 0; accept6("vx = 1.5 + 1e-4 (cap)", &f, n);
    f = ok6(); f.vx = up(CAP); f.wz = 0; refuse("vx = next float above the cap", &f, n, UNSAFE);
    f = ok6(); f.vx = neg(CAP); f.wz = 0; accept6("vx = -cap", &f, n);
    f = ok6(); f.vx = neg(up(CAP)); f.wz = 0; refuse("vx = -(next float above the cap)", &f, n, UNSAFE);
    f = ok6(); f.vx = 0; f.vy = CAP; f.wz = 0; accept6("vy = cap", &f, n);
    f = ok6(); f.vx = 0; f.vy = up(CAP); f.wz = 0; refuse("vy above the cap", &f, n, UNSAFE);
    f = ok6(); f.vx = CAP; f.vy = 1e-4f; f.wz = 0; refuse("(cap, 1e-4): over the cap in exact squares, not in float", &f, n, UNSAFE);
    f = ok6(); f.vx = 1.0f; f.vy = 1.1f; accept6("(1.0, 1.1): speed 1.487 within the cap", &f, n);
    f = ok6(); f.vx = 1.0f; f.vy = 1.2f; refuse("(1.0, 1.2): speed 1.562 over the cap", &f, n, UNSAFE);
    f = ok6(); f.wz = CAP; accept6("wz = cap", &f, n);
    f = ok6(); f.wz = up(CAP); refuse("wz above the cap", &f, n, UNSAFE);
    f = ok6(); f.wz = neg(CAP); accept6("wz = -cap", &f, n);
    f = ok6(); f.wz = neg(up(CAP)); refuse("wz below -cap", &f, n, UNSAFE);
    f = fr(HELD, g6cyc, tc, td, tc - A_NS, 0.5f, 0, 0); accept6("t_cycle - t_prop = A", &f, n);
    f = fr(HELD, g6cyc, tc, td, tc - A_NS - 1, 0.5f, 0, 0); refuse("t_cycle - t_prop = A + 1 ns", &f, n, UNSAFE);
    f = fr(HELD, g6cyc, tc, td, 0, 0.5f, 0, 0); refuse("HELD with t_prop 0", &f, n, UNSAFE);
    f = fr(HELD, g6cyc, tc, td, td + 1, 0.5f, 0, 0); refuse("t_prop > t_decided", &f, n, UNSAFE);
    f = fr(HELD, g6cyc, tc, n, tc + 1, 0.5f, 0, 0); refuse("t_prop > t_cycle", &f, n, UNSAFE);
    f = fr(HELD, g6cyc, tc, n, tc, 0.5f, 0, 0); accept6("t_prop = t_cycle < t_decided (decided after t)", &f, n);

    /* configuration */
    f = ok6(); f.period_us = 9999; refuse("period_us 9999", &f, n, CFG);
    f = ok6(); f.spec_tag ^= 1u; refuse("another spec tag", &f, n, CFG);
    f = ok6(); f.spec_tag = 0; refuse("spec tag 0 (a guard without RG_USE_SPEC)", &f, n, CFG);

    /* time */
    f = fr(HELD, g6cyc, n + TOL_NS, td, tp, 0.5f, 0, 0); accept6("t_cycle = now + 1 ms", &f, n);
    f = fr(HELD, g6cyc, n + TOL_NS + 1, td, tp, 0.5f, 0, 0); refuse("t_cycle = now + 1 ms + 1 ns", &f, n, CLOCK);
    f = fr(HELD, g6cyc, tc, n + TOL_NS, tp, 0.5f, 0, 0); accept6("t_decided = now + 1 ms", &f, n);
    f = fr(HELD, g6cyc, tc, n + TOL_NS + 1, tp, 0.5f, 0, 0); refuse("t_decided = now + 1 ms + 1 ns", &f, n, CLOCK);
    /* stale: the last accepted frame was stamped and accepted at g6t, so t_cycle = g6t keeps the order */
    f = fr(HELD, g6cyc, g6t, g6t - 1 * MS, g6t - 2 * MS, 0.5f, 0, 0); accept6("now - t_cycle = L", &f, g6t + L_NS);
    refuse("now - t_cycle = L + 1 ns", &f, g6t + L_NS + 1, STALE);

    /* order (bound writer) */
    f = ok6(); f.cycle = g6cyc - 1; refuse_order("repeated cycle", &f, n);
    f = ok6(); f.cycle = g6cyc - 2; refuse_order("decreasing cycle", &f, n);
    f = ok6(); f.t_cycle_ns = g6t - 1; refuse_order("decreasing t_cycle", &f, n);
    f = ok6(); f.t_cycle_ns = g6t; accept6("same t_cycle, next cycle", &f, n);
}

/* ---- S7 bit identity ---- */
static void s7_bits(void) {
    rg_gate_cfg_t c = cfg_n(2, 2);
    uint32_t v[6][3] = {
        {0x80000000u, 0x80000000u, 0x80000000u},   /* -0.0f everywhere */
        {0x00000001u, 0x80000001u, 0x007FFFFFu},   /* subnormals */
        {0x00000000u, 0x80000000u, 0x3F000000u},   /* +0, -0, 0.5 */
        {0, 0, 0}, {0, 0, 0}, {0, 0, 0},           /* at the caps, filled below */
    };
    v[3][0] = bf(CAP); v[3][2] = bf(neg(CAP));
    v[4][0] = bf(neg(CAP)); v[4][2] = bf(CAP);
    v[5][1] = bf(neg(CAP)); v[5][2] = bf(CAP);
    int bad = 0, bad_wire = 0;
    for (int i = 0; i < 6; i++) {
        rg_gate_t s;
        rg_gate_event_t ev;
        uint64_t t, cyc, dec;
        make_live(&s, &c, 1000 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
        t += P_NS;
        rg_gate_cmd_t f = fr(HELD, cyc, t, t - 1 * MS, t - 3 * MS, fb(v[i][0]), fb(v[i][1]), fb(v[i][2]));
        const int r = put(&s, &c, 1, &f, t, &ev);
        const rg_gate_out_t o = out(&s, &c, t);
        bad += r != OK || o.reason != RG_GATE_OUT_PASS || bf(o.v[0]) != v[i][0] || bf(o.v[1]) != v[i][1] || bf(o.v[2]) != v[i][2];
        rg_gate_motor_t m, d;
        uint8_t b[RG_GATE_MOTOR_LEN];
        rg_gate_motor_fill(&s, &o, 1, RG_GATE_PUB_TICK, &m);
        rg_gate_motor_encode(&m, b);
        bad_wire += rg_gate_motor_decode(b, sizeof b, &d) != OK || bf(d.vx) != v[i][0] || bf(d.vy) != v[i][1] ||
                    bf(d.wz) != v[i][2] || rd32(b + 24) != v[i][0] || rd32(b + 32) != v[i][2];
    }
    CHECK(bad == 0, "S7 LIVE output is bit-identical (-0.0f, subnormals, values at the caps)");
    CHECK(bad_wire == 0, "S7 the same bits reach the RGM1 datagram");
    /* the output re-checks the stored command (unreachable through rg_gate_apply; any-state defense) */
    {
        rg_gate_t s0;
        uint64_t t, cyc, dec;
        make_live(&s0, &c, 1000 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
        const uint32_t corrupt[6][2] = {{0, 0x7FC00000u}, {1, 0x7F800000u}, {2, 0xFF800000u},
                                        {0, 0}, {1, 0}, {2, 0}};   /* NaN, inf, -inf; then over a cap */
        int invalid = 0;
        for (int i = 0; i < 6; i++) {
            rg_gate_t s = s0;
            s.cmd[corrupt[i][0]] = i < 3 ? corrupt[i][1] : (i == 5 ? bf(neg(up(CAP))) : bf(up(CAP)));
            const rg_gate_out_t o = out(&s, &c, t);
            invalid += o.reason == RG_GATE_OUT_INVALID && zero_bits(&o) && o.valid_for_ns == 0;
        }
        CHECK(invalid == 6, "S7 a stored non-finite or over-cap component gives INVALID +0.0f");
    }
    rg_gate_out_t z;
    memset(&z, 0, sizeof z);
    z.v[0] = neg(0.0f);
    CHECK(!rg_gate_nonzero(&z), "S7 -0.0f is numerically zero");
}

/* ---- S8 the guard's zero frames keep the gate LIVE ---- */
static void s8_zero_frames(void) {
    rg_gate_cfg_t c = cfg_n(2, 2);
    rg_gate_t s;
    rg_gate_event_t ev;
    rg_gate_cmd_t f;
    uint64_t t, cyc, dec;
    make_live(&s, &c, 1000 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
    const uint32_t nl = s.latches_total;
    int edges = 0, live = 1;
    const unsigned zf[4] = {HELD | ZZERO, HELD | SZERO, HFAIL, NODEC};
    const int zr[4] = {RG_GATE_OUT_PASS, RG_GATE_OUT_PASS, RG_GATE_OUT_ZERO_CMD, RG_GATE_OUT_ZERO_CMD};
    for (int i = 0; i < 4; i++) {
        t += P_NS; f = held(cyc++, t, dec, 0.5f, 0.0f);                    /* moving again */
        put(&s, &c, 1, &f, t, &ev);
        const rg_gate_out_t om = out(&s, &c, t);
        live &= rg_gate_nonzero(&om) && !ev.zero_edge;
        t += P_NS;
        f = fr(zf[i], cyc++, t, (zf[i] & NODEC) ? 0 : dec, (zf[i] & NODEC) ? 0 : dec - 5 * MS, 0, 0, 0);
        f.range_age = (uint16_t)i;
        const int r = put(&s, &c, 1, &f, t, &ev);
        const rg_gate_out_t o = out(&s, &c, t);
        live &= r == OK && s.state == LIVE && o.reason == zr[i] && zero_bits(&o);
        edges += ev.zero_edge;
        t += P_NS; f.cycle = cyc++; f.t_cycle_ns = t;                       /* zero -> zero */
        put(&s, &c, 1, &f, t, &ev);
        live &= s.state == LIVE && !ev.zero_edge;
    }
    CHECK(live && s.latches_total == nl, "S8 ZONE_ZERO, SENSOR_ZERO, HOLD_FAILED and NO_DECISION keep the gate LIVE");
    CHECK(edges == 4, "S8 each non-zero -> zero transition sets zero_edge (zero -> zero does not)");
    CHECK(s.react[0] == 1 && s.react_max == 0, "S8 the ZONE_ZERO drop is counted in react[range_age]");
}

/* ---- S9 FINAL and close ---- */
static void s9_final(void) {
    rg_gate_cfg_t c = cfg_n(2, 2);
    rg_gate_t s;
    rg_gate_event_t ev;
    rg_gate_cmd_t f;
    uint64_t t, cyc, dec;
    make_live(&s, &c, 1000 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
    t += P_NS; f = fr(HFAIL | FINAL, cyc++, t, dec, dec - 5 * MS, 0, 0, 0);
    CHECK(put(&s, &c, 1, &f, t, &ev) == OK && ev.accepted && latched_now(&s, t, RG_GATE_LATCH_FINAL) && s.final_seen &&
          ev.zero_edge && ev.n_latch == 1 && ev.latch[0] == RG_GATE_LATCH_FINAL, "S9 FINAL -> LATCHED(FINAL), zero edge");
    rg_gate_on_close(&s, &c, 1, t + 1 * MS, &ev);
    CHECK(latched_now(&s, t + 1 * MS, RG_GATE_LATCH_CLOSE_CLEAN) && s.writer == 0, "S9 close after FINAL -> CLOSE_CLEAN");
    /* a new guard binds after that clean stop, re-arms and is killed (no FINAL): bind clears
     * final_seen, so its close is CLOSE_ABRUPT (gate_test.sh T3/T9 judge this label) */
    {
        uint64_t n2 = 1;
        t += 2 * MS; f = nodec(n2++, t);
        int ok = put(&s, &c, 2, &f, t, &ev) == OK && ev.bound && s.writer == 2 && !s.final_seen;
        for (int i = 0; i < 2; i++) {
            t += P_NS; f = held(n2++, t, t - 2 * MS, 0.5f, 0.0f);
            ok &= put(&s, &c, 2, &f, t, &ev) == OK;
        }
        ok &= s.state == LIVE && !s.final_seen;
        rg_gate_on_close(&s, &c, 2, t + 1 * MS, &ev);
        CHECK(ok && latched_now(&s, t + 1 * MS, RG_GATE_LATCH_CLOSE_ABRUPT) && s.writer == 0 && ev.zero_edge,
              "S9 a writer bound after a clean stop, killed without FINAL -> CLOSE_ABRUPT (bind clears final_seen)");
    }
    make_live(&s, &c, 2000 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
    rg_gate_on_close(&s, &c, 1, t + 1 * MS, &ev);
    CHECK(latched_now(&s, t + 1 * MS, RG_GATE_LATCH_CLOSE_ABRUPT) && s.writer == 0 && ev.zero_edge,
          "S9 close without FINAL -> CLOSE_ABRUPT");
    rg_gate_init(&s, 3000 * MS);
    t = 3000 * MS + P_NS;
    f = fr(NODEC | FINAL, 1, t, 0, 0, 0, 0, 0);
    CHECK(put(&s, &c, 1, &f, t, &ev) == OK && latched_now(&s, t, RG_GATE_LATCH_FINAL) && s.writer == 1,
          "S9 FINAL before any decision (NO_DECISION) binds and latches FINAL");
    rg_gate_stop(&s, &c, t + 1, &ev);
    CHECK(latched_now(&s, t + 1, RG_GATE_LATCH_STOP) && ev.latch[0] == RG_GATE_LATCH_STOP, "S9 stop -> LATCHED(STOP)");
}

/* ---- S10 near wrap, saturating counters ---- */
static void s10_wrap(void) {
    rg_gate_cfg_t c = cfg_n(2, 2);
    rg_gate_t s;
    rg_gate_event_t ev;
    rg_gate_cmd_t f;
    uint64_t t, cyc, dec;
    /* bind, re-arm, lease and hold in the last 200 ms of the clock, up to now = UINT64_MAX */
    make_live(&s, &c, UINT64_MAX - 200 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
    CHECK(s.state == LIVE, "S10 LIVE near the end of the clock");
    CHECK(out(&s, &c, t + L_NS).reason == RG_GATE_OUT_PASS && out(&s, &c, t + L_NS + 1).reason == RG_GATE_OUT_LEASE,
          "S10 lease edge near the end of the clock");
    int ok = 1;
    while (t <= UINT64_MAX - P_NS) {
        t += P_NS;
        f = held(cyc++, t, t - 1 * MS, 0.5f, 0.0f);
        ok &= put(&s, &c, 1, &f, t, &ev) == OK && s.state == LIVE;
    }
    f = held(cyc++, UINT64_MAX, UINT64_MAX - 1 * MS, 0.5f, 0.0f);
    ok &= put(&s, &c, 1, &f, UINT64_MAX, &ev) == OK && s.state == LIVE && s.refresh_ns == UINT64_MAX;
    const rg_gate_out_t o = out(&s, &c, UINT64_MAX);
    CHECK(ok && o.reason == RG_GATE_OUT_PASS && o.valid_for_ns == L_NS, "S10 a frame stamped UINT64_MAX passes at UINT64_MAX");
    rg_gate_tick(&s, &c, UINT64_MAX, &ev);
    CHECK(s.state == LIVE && ev.n_latch == 0, "S10 a tick at UINT64_MAX keeps LIVE");
    f = held(cyc, UINT64_MAX, UINT64_MAX, 0.5f, 0.0f);
    f.t_cycle_ns = UINT64_MAX;
    CHECK(rg_gate_cmd_check(&c, &f, UINT64_MAX - TOL_NS) == OK && rg_gate_cmd_check(&c, &f, UINT64_MAX - TOL_NS - 1) == CLOCK,
          "S10 the future tolerance near the end of the clock");
    f.t_cycle_ns = 0; f.t_prop_ns = 0;
    CHECK(rg_gate_cmd_check(&c, &f, UINT64_MAX) == UNSAFE, "S10 t_prop 0 at the end of the clock");
    f = nodec(1, 0);
    CHECK(rg_gate_cmd_check(&c, &f, UINT64_MAX) == STALE && rg_gate_cmd_check(&c, &f, L_NS) == OK &&
          rg_gate_cmd_check(&c, &f, 0) == OK, "S10 t_cycle 0 against now = 0, L and UINT64_MAX");

    /* cycles at the top: UINT64_MAX is accepted once, then nothing can follow it */
    rg_gate_init(&s, 1000 * MS);
    t = 1000 * MS;
    ok = 1;
    t += P_NS; f = nodec(UINT64_MAX - 2, t); ok &= put(&s, &c, 1, &f, t, &ev) == OK;
    t += P_NS; f = nodec(UINT64_MAX - 1, t); ok &= put(&s, &c, 1, &f, t, &ev) == OK;
    t += P_NS; f = nodec(UINT64_MAX, t); ok &= put(&s, &c, 1, &f, t, &ev) == OK;
    CHECK(ok && s.last_cycle == UINT64_MAX, "S10 cycles up to UINT64_MAX accepted");
    t += P_NS; f = nodec(UINT64_MAX, t);
    CHECK(put(&s, &c, 1, &f, t, &ev) == STALE && latched_now(&s, t, RG_GATE_LATCH_STALE_FRAME), "S10 no cycle after UINT64_MAX (no wrap)");
    rg_gate_on_close(&s, &c, 1, t, &ev);
    t += P_NS; f = nodec(1, t);
    CHECK(put(&s, &c, 2, &f, t, &ev) == OK && s.last_cycle == 1, "S10 a new writer starts again at cycle 1");

    /* saturating counters */
    make_live(&s, &c, 1000 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
    s.accepted = UINT32_MAX - 1;
    for (int i = 0; i < 3; i++) { t += P_NS; f = held(cyc++, t, dec, 0.5f, 0.0f); put(&s, &c, 1, &f, t, &ev); }
    CHECK(s.accepted == UINT32_MAX, "S10 accepted saturates");
    s.ticks = UINT64_MAX - 1;
    for (int i = 0; i < 3; i++) rg_gate_tick(&s, &c, t, &ev);
    CHECK(s.ticks == UINT64_MAX, "S10 ticks saturate");
    s.refused_bad = UINT32_MAX; s.foreign_bad = UINT32_MAX; s.foreign = UINT32_MAX;
    f = nodec(1, t); f.period_us = 1;
    put(&s, &c, 2, &f, t, &ev);
    f = nodec(1, t);
    put(&s, &c, 2, &f, t, &ev);
    CHECK(s.refused_cfg == 1 && s.foreign_bad == UINT32_MAX && s.foreign == UINT32_MAX, "S10 foreign counters saturate");
    s.latches_total = UINT32_MAX; s.latches[RG_GATE_LATCH_STOP] = UINT32_MAX;
    rg_gate_stop(&s, &c, t, &ev);
    CHECK(s.latches_total == UINT32_MAX && s.latches[RG_GATE_LATCH_STOP] == UINT32_MAX && s.latch_reason == RG_GATE_LATCH_STOP,
          "S10 latch counters saturate");
    s.writer_epoch = UINT32_MAX;
    rg_gate_on_close(&s, &c, 1, t, &ev);
    f = nodec(1, t);
    CHECK(put(&s, &c, 3, &f, t, &ev) == OK && s.writer_epoch == UINT32_MAX, "S10 writer_epoch saturates");

    /* RGM1 narrowings: masks and saturation */
    rg_gate_out_t po;
    rg_gate_motor_t m;
    memset(&po, 0, sizeof po);
    s.ticks = 70000; s.accept_tick = 0; s.cmd_cycle = 0x100000005ull;
    po.reason = RG_GATE_OUT_PASS; po.valid_for_ns = UINT64_MAX; po.v[0] = 0.25f;
    rg_gate_motor_fill(&s, &po, 9, RG_GATE_PUB_URGENT, &m);
    CHECK(m.ticks_since_frame == 0xFFFFu && m.frame_cycle == 5u && m.valid_for_us == UINT32_MAX && m.writer_epoch == 0xFFFFu &&
          m.gate_tick == 70000u && bf(m.vx) == bf(0.25f) && m.pub_kind == RG_GATE_PUB_URGENT && m.pub_seq == 9,
          "S10 RGM1: ticks_since_frame and valid_for_us saturate, frame_cycle and writer_epoch are masked");
    s.ticks = 0x1234567890ull; s.accept_tick = s.ticks + 1;
    po.reason = RG_GATE_OUT_HOLD;
    rg_gate_motor_fill(&s, &po, 9, RG_GATE_PUB_TICK, &m);
    CHECK(bf(m.vx) == 0u && m.valid_for_us == 0 && m.gate_tick == 0x34567890u && m.ticks_since_frame == 0xFFFFu,
          "S10 RGM1: not PASS sends +0.0f and valid_for 0 whatever the output struct holds");
    CHECK(rg_gate_boot_epoch(UINT64_MAX) == (((uint32_t)((UINT64_MAX / MS) & 0xFFFFFFFFu)) | 1u), "S10 boot_epoch masks");
}

/* ---- S11 CRC and golden vectors ---- */
/* RGC1: HELD|RANGE_CAPPED (0x0011), cycle 123456789, t_cycle 5000 s, t_decided 4999.95 s,
 * t_prop 4999.94 s, dec_seq 4242, decision CLAMP (1), reason 6, range_age 1, vx 0.5,
 * vy -0.0, wz -0.25, range_m 1.75, period 10000 us, spec_tag 0x55b53048, ctl_misses 3 */
static const char GOLD_RGC1[] =
    "524743310100110015cd5b0700000000005039278c040000805f3e248c04000000c9a5238c040000"
    "92100000010601000000003f00000080000080be0000e03f102700004830b555030000007f70f271";
/* RGM1: LIVE, PASS, latch NONE, fresh 2, frame_flags 0x0011, boot_epoch 123457, pub_seq 77,
 * gate_tick 4321, vx 0.5, vy -0.0, wz -0.25, valid_for_us 25000, frame_cycle 123456789,
 * dec_seq 4242, range_m 1.75, range_age 1, writer_epoch 3, guard_misses 3,
 * ticks_since_frame 1, pub_kind TICK (0), latches 5 */
static const char GOLD_RGM1[] =
    "52474d31010001000002110041e201004d000000e11000000000003f00000080000080bea8610000"
    "15cd5b07921000000000e03f010003000300000001000000050000005041e291";
/* RGM1 whose fields are all non-zero and distinct within their width, so that swapping any
 * two fields changes the bytes (GOLD_RGM1 cannot show it: out_reason, latch_reason and pub_kind
 * are 0 there, range_age and ticks_since_frame both 1): LIVE, out HOLD (4), latch TAKEOVER
 * (11), fresh 3, frame_flags HELD|ZONE_ZERO (0x0021), boot_epoch 0x2B3C4D5F, pub_seq 4097,
 * gate_tick 0xABCDEF, vx -0.125, vy 2.5, wz 0.375, valid_for_us 18000, frame_cycle 0xC0FFEE,
 * dec_seq 0xBEEF, range_m -1.0, range_age 0xFFFF, writer_epoch 0x0102, guard_misses 42,
 * ticks_since_frame 7, pub_kind FINAL (2), latches 9. Byte-identical to
 * pack_motor(distinct_motor()) in bridge/tests/test_gate_wire.py. */
static const char GOLD_RGM1_DISTINCT[] =
    "52474d31010001040b0321005f4d3c2b01100000efcdab00000000be000020400000c03e50460000"
    "eeffc000efbe0000000080bfffff02012a0000000700020009000000182dfb5e";

static rg_gate_cmd_t gold_cmd(void) {
    rg_gate_cmd_t f;
    memset(&f, 0, sizeof f);
    f.flags = HELD | RCAP; f.cycle = 123456789u;
    f.t_cycle_ns = 5000000000000ull; f.t_decided_ns = 4999950000000ull; f.t_prop_ns = 4999940000000ull;
    f.dec_seq = 4242; f.decision = 1; f.reason = 6; f.range_age = 1;
    f.vx = 0.5f; f.vy = neg(0.0f); f.wz = -0.25f; f.range_m = 1.75f;
    f.period_us = 10000; f.spec_tag = SPEC_TAG; f.ctl_misses = 3;
    return f;
}
static rg_gate_motor_t gold_motor(void) {
    rg_gate_motor_t m;
    memset(&m, 0, sizeof m);
    m.state = LIVE; m.out_reason = RG_GATE_OUT_PASS; m.latch_reason = RG_GATE_LATCH_NONE; m.fresh = 2;
    m.frame_flags = HELD | RCAP; m.boot_epoch = 123457; m.pub_seq = 77; m.gate_tick = 4321;
    m.vx = 0.5f; m.vy = neg(0.0f); m.wz = -0.25f; m.valid_for_us = 25000; m.frame_cycle = 123456789u;
    m.dec_seq = 4242; m.range_m = 1.75f; m.range_age = 1; m.writer_epoch = 3; m.guard_misses = 3;
    m.ticks_since_frame = 1; m.pub_kind = RG_GATE_PUB_TICK; m.latches = 5;
    return m;
}
static rg_gate_motor_t distinct_motor(void) {
    rg_gate_motor_t m;
    memset(&m, 0, sizeof m);
    m.state = LIVE; m.out_reason = RG_GATE_OUT_HOLD; m.latch_reason = RG_GATE_LATCH_TAKEOVER; m.fresh = 3;
    m.frame_flags = HELD | ZZERO; m.boot_epoch = 0x2B3C4D5Fu; m.pub_seq = 4097; m.gate_tick = 0xABCDEFu;
    m.vx = -0.125f; m.vy = 2.5f; m.wz = 0.375f; m.valid_for_us = 18000; m.frame_cycle = 0xC0FFEEu;
    m.dec_seq = 0xBEEFu; m.range_m = -1.0f; m.range_age = 0xFFFFu; m.writer_epoch = 0x0102u; m.guard_misses = 42;
    m.ticks_since_frame = 7; m.pub_kind = RG_GATE_PUB_FINAL; m.latches = 9;
    return m;
}

static void s11_codec(void) {
    char h[2 * RG_GATE_CMD_LEN + 1];
    uint8_t b[RG_GATE_CMD_LEN + 16];
    const uint8_t check[] = "123456789";
    CHECK(rg_gate_crc32(check, 9) == 0xCBF43926u && rg_gate_crc32(check, 0) == 0u, "S11 CRC-32 check value 0xCBF43926");
    int tbl = 0;
    for (int i = 0; i < 256; i++) {
        uint32_t x = (uint32_t)i;
        for (int k = 0; k < 8; k++) x = (x & 1u) ? (x >> 1) ^ 0xEDB88320u : x >> 1;
        tbl += rg_gate_crc32_table((uint8_t)i) != x;
    }
    CHECK(tbl == 0, "S11 the CRC table equals the bitwise step for every index");

    rg_gate_cfg_t c = cfg_n(2, 2);
    rg_gate_cmd_t f = gold_cmd(), d;
    memset(b, 0xA5, sizeof b);
    rg_gate_cmd_encode(&f, b);
    to_hex(b, RG_GATE_CMD_LEN, h);
    CHECK(strcmp(h, GOLD_RGC1) == 0, "S11 RGC1 golden bytes");
    if (strcmp(h, GOLD_RGC1) != 0) printf("    got %s\n", h);
    CHECK(b[RG_GATE_CMD_LEN] == 0xA5 && b[RG_GATE_CMD_LEN + 15] == 0xA5, "S11 encode writes 80 bytes only");
    CHECK(rg_gate_cmd_decode(b, RG_GATE_CMD_LEN, &d) == OK && same_cmd(&d, &f), "S11 RGC1 decode(golden) = the documented fields");
    CHECK(rg_gate_cmd_check(&c, &d, f.t_cycle_ns) == OK, "S11 the golden RGC1 frame is valid (demo cfg, now = t_cycle)");
    CHECK(rd32(b + 76) == crc_bitwise(b, 76), "S11 RGC1 CRC equals the bitwise CRC");

    char hm[2 * RG_GATE_MOTOR_LEN + 1];
    uint8_t mb[RG_GATE_MOTOR_LEN + 8];
    rg_gate_motor_t m = gold_motor(), md;
    memset(mb, 0xA5, sizeof mb);
    rg_gate_motor_encode(&m, mb);
    to_hex(mb, RG_GATE_MOTOR_LEN, hm);
    CHECK(strcmp(hm, GOLD_RGM1) == 0, "S11 RGM1 golden bytes");
    if (strcmp(hm, GOLD_RGM1) != 0) printf("    got %s\n", hm);
    CHECK(mb[RG_GATE_MOTOR_LEN] == 0xA5 && mb[RG_GATE_MOTOR_LEN + 7] == 0xA5, "S11 RGM1 encode writes 72 bytes only");
    CHECK(rg_gate_motor_decode(mb, RG_GATE_MOTOR_LEN, &md) == OK && same_motor(&md, &m), "S11 RGM1 decode(golden)");
    /* every field distinct: a swap of two fields (in encode or in decode) changes the result */
    {
        const rg_gate_motor_t dm = distinct_motor();
        rg_gate_motor_t dd;
        memset(mb, 0xA5, sizeof mb);
        rg_gate_motor_encode(&dm, mb);
        to_hex(mb, RG_GATE_MOTOR_LEN, hm);
        CHECK(strcmp(hm, GOLD_RGM1_DISTINCT) == 0, "S11 RGM1 distinct-field golden bytes (= pack_motor(distinct_motor()))");
        if (strcmp(hm, GOLD_RGM1_DISTINCT) != 0) printf("    got %s\n", hm);
        CHECK(mb[RG_GATE_MOTOR_LEN] == 0xA5 && rd32(mb + 68) == crc_bitwise(mb, 68), "S11 RGM1 distinct: 72 bytes, bitwise CRC");
        CHECK(mb[6] == LIVE && mb[7] == RG_GATE_OUT_HOLD && mb[8] == RG_GATE_LATCH_TAKEOVER && mb[9] == 3 &&
              rd16(mb + 10) == 0x0021u && rd16(mb + 52) == 0xFFFFu && rd16(mb + 54) == 0x0102u && rd16(mb + 60) == 7u &&
              mb[62] == RG_GATE_PUB_FINAL && mb[63] == 0 && rd32(mb + 36) == 18000u && rd32(mb + 40) == 0xC0FFEEu &&
              rd32(mb + 44) == 0xBEEFu && rd32(mb + 56) == 42u && rd32(mb + 64) == 9u,
              "S11 RGM1 distinct: each field at its offset of the RGM1 layout");
        CHECK(rg_gate_motor_decode(mb, RG_GATE_MOTOR_LEN, &dd) == OK && same_motor(&dd, &dm),
              "S11 RGM1 decode(distinct golden) = the documented fields");
    }
    rg_gate_motor_encode(&m, mb);
    mb[63] = 1; fix_crc(mb, RG_GATE_MOTOR_LEN);
    CHECK(rg_gate_motor_decode(mb, RG_GATE_MOTOR_LEN, &md) == BAD, "S11 RGM1 reserved byte must be 0");
    CHECK(rg_gate_motor_decode(mb, 71, &md) == BAD && md.dec_seq == 0, "S11 RGM1 size 71 refused, output zeroed");

    /* the same RGM1 bytes from a gate state through rg_gate_motor_fill */
    rg_gate_t s;
    rg_gate_out_t o;
    rg_gate_init(&s, 0);
    s.state = LIVE; s.latch_reason = RG_GATE_LATCH_NONE; s.fresh = 2; s.cmd_flags = HELD | RCAP; s.boot_epoch = 123457;
    s.ticks = 4321; s.accept_tick = 4320; s.cmd_cycle = 123456789u; s.dec_seq = 4242; s.range_bits = bf(1.75f);
    s.range_age = 1; s.writer_epoch = 3; s.guard_misses = 3; s.latches_total = 5;
    memset(&o, 0, sizeof o);
    o.reason = RG_GATE_OUT_PASS; o.v[0] = 0.5f; o.v[1] = neg(0.0f); o.v[2] = -0.25f; o.valid_for_ns = 25000999u;
    rg_gate_motor_fill(&s, &o, 77, RG_GATE_PUB_TICK, &m);
    rg_gate_motor_encode(&m, mb);
    to_hex(mb, RG_GATE_MOTOR_LEN, hm);
    CHECK(strcmp(hm, GOLD_RGM1) == 0, "S11 motor_fill + encode reproduce the RGM1 golden bytes (valid_for floored)");

    /* decode on every length 0..128 of an exactly sized object */
    int lens = 0;
    for (size_t n = 0; n <= 128; n++) {
        uint8_t *p = (uint8_t *)malloc(n ? n : 1);
        if (!p) continue;
        memset(p, 0, n);
        if (n >= RG_GATE_CMD_LEN) rg_gate_cmd_encode(&f, p);
        lens += (rg_gate_cmd_decode(p, n, &d) == OK) != (n == RG_GATE_CMD_LEN);
        free(p);
    }
    CHECK(lens == 0, "S11 decode accepts exactly 80 bytes");
    CHECK(strcmp(rg_gate_rc_name(BUSY), "BUSY") == 0 && strcmp(rg_gate_latch_name(RG_GATE_LATCH_TAKEOVER), "TAKEOVER") == 0 &&
          strcmp(rg_gate_out_name(RG_GATE_OUT_HOLD), "HOLD") == 0 && strcmp(rg_gate_rc_name(7), "?") == 0 &&
          strcmp(rg_gate_latch_name(13), "?") == 0 && strcmp(rg_gate_out_name(-1), "?") == 0, "S11 names");
}

/* ---- S12 valid_for ---- */
static void s12_valid_for(void) {
    rg_gate_cfg_t c = cfg_n(2, 2);
    rg_gate_t s;
    rg_gate_event_t ev;
    rg_gate_motor_t m;
    uint64_t t, cyc, dec;
    make_live(&s, &c, 1000 * MS, 0.5f, 0.0f, &t, &cyc, &dec);
    t += P_NS;
    rg_gate_cmd_t f = fr(HELD, cyc++, t, t - 1 * MS, t - 8 * MS, 0.5f, 0, 0);
    put(&s, &c, 1, &f, t, &ev);
    rg_gate_out_t o = out(&s, &c, t + 3 * MS);
    CHECK(o.reason == RG_GATE_OUT_PASS && o.valid_for_ns == 22 * MS, "S12 lease-limited: valid_for = refresh + L - now");
    o = out(&s, &c, t + 3 * MS - 999);
    rg_gate_motor_fill(&s, &o, 1, RG_GATE_PUB_TICK, &m);
    CHECK(o.valid_for_ns == 22 * MS + 999 && m.valid_for_us == 22000, "S12 valid_for_us = floor(valid_for_ns / 1000)");
    t += P_NS;
    f = fr(HELD, cyc++, t, t - 1 * MS, t - 140 * MS, 0.5f, 0, 0);
    put(&s, &c, 1, &f, t, &ev);
    o = out(&s, &c, t + 3 * MS);
    CHECK(o.reason == RG_GATE_OUT_PASS && o.valid_for_ns == 7 * MS, "S12 hold-limited: valid_for = t_prop + A - now");
    t += P_NS;
    f = fr(HELD, cyc++, t, t - 1 * MS, t + L_NS - A_NS, 0.5f, 0, 0);
    put(&s, &c, 1, &f, t, &ev);
    o = out(&s, &c, t + 5 * MS);
    CHECK(o.reason == RG_GATE_OUT_PASS && o.valid_for_ns == 20 * MS, "S12 lease end = hold end");
    o = out(&s, &c, t + L_NS + 1);
    rg_gate_motor_fill(&s, &o, 1, RG_GATE_PUB_TICK, &m);
    CHECK(o.reason == RG_GATE_OUT_LEASE && o.valid_for_ns == 0 && m.valid_for_us == 0, "S12 LEASE: valid_for 0");
    t += P_NS;
    f = fr(HFAIL, cyc++, t, t - 1 * MS, t - 140 * MS, 0, 0, 0);
    put(&s, &c, 1, &f, t, &ev);
    o = out(&s, &c, t);
    CHECK(o.reason == RG_GATE_OUT_ZERO_CMD && o.valid_for_ns == 0, "S12 ZERO_CMD: valid_for 0");
    rg_gate_stop(&s, &c, t, &ev);
    o = out(&s, &c, t);
    CHECK(o.reason == RG_GATE_OUT_LATCHED && o.valid_for_ns == 0, "S12 LATCHED: valid_for 0");
}

/* ---- S13 configuration ---- */
static void s13_config(void) {
    rg_gate_cfg_t c;
    const uint32_t tag = rg_gate_spec_tag(SPEC_SHA);
    CHECK(tag == SPEC_TAG, "S13 spec tag of RG_SPEC_SHA256 = 0x55b53048");
    char up_sha[65];
    memcpy(up_sha, SPEC_SHA, sizeof up_sha);
    for (int i = 0; i < 64; i++) if (up_sha[i] >= 'a' && up_sha[i] <= 'f') up_sha[i] = (char)(up_sha[i] - 'a' + 'A');
    char shortsha[64], longsha[66], badsha[65];
    memcpy(shortsha, SPEC_SHA, 63); shortsha[63] = '\0';
    memcpy(longsha, SPEC_SHA, 64); longsha[64] = '0'; longsha[65] = '\0';
    memcpy(badsha, SPEC_SHA, sizeof badsha); badsha[40] = 'g';
    CHECK(rg_gate_spec_tag(up_sha) == SPEC_TAG && rg_gate_spec_tag(shortsha) == 0 && rg_gate_spec_tag(longsha) == 0 &&
          rg_gate_spec_tag(badsha) == 0 && rg_gate_spec_tag(NULL) == 0 && rg_gate_spec_tag("") == 0 &&
          rg_gate_spec_tag("55b53048") == 0, "S13 spec tag: 64 hex digits only, 0 on bad input");

    CHECK(rg_gate_cfg_init(&c, 10000, 2, 2, CAP, CAP, A_NS, W_NS, tag) == 0 && c.lease_ns == 25 * MS && c.period_ns == 10 * MS &&
          c.tol_ns == TOL_NS && c.vmax_mps == CAP, "S13 lease periods 2 at 10 ms: L = 25 ms, tol 1 ms");
    CHECK(rg_gate_cfg_init(&c, 10000, 3, 2, CAP, CAP, A_NS, W_NS, tag) == 0 && c.lease_ns == 35 * MS,
          "S13 lease periods 3 at 10 ms: 35 + 10 <= 50 ms");
    CHECK(rg_gate_cfg_init(&c, 10000, 4, 2, CAP, CAP, A_NS, W_NS, tag) == -8 && c.lease_ns == 45 * MS,
          "S13 lease periods 4 refused by the start-up check (45 + 10 > 50 ms)");
    CHECK(rg_gate_cfg_init(&c, 10000, 1, 2, CAP, CAP, A_NS, W_NS, tag) == -3 &&
          rg_gate_cfg_init(&c, 1000, 11, 2, CAP, CAP, A_NS, W_NS, tag) == -3 &&
          rg_gate_cfg_init(&c, 1000, 10, 2, CAP, CAP, A_NS, W_NS, tag) == 0 &&
          rg_gate_cfg_init(&c, 1000, UINT32_MAX, 2, CAP, CAP, A_NS, W_NS, tag) == -3, "S13 lease periods 2..10");
    CHECK(rg_gate_cfg_init(&c, 999, 2, 2, CAP, CAP, A_NS, W_NS, tag) == -2 &&
          rg_gate_cfg_init(&c, 1000, 2, 2, CAP, CAP, A_NS, W_NS, tag) == 0 && c.tol_ns == 500000u &&
          rg_gate_cfg_init(&c, 100000, 2, 2, CAP, CAP, A_NS, 1000 * MS, tag) == 0 &&
          rg_gate_cfg_init(&c, 100000, 2, 2, CAP, CAP, A_NS, W_NS, tag) == -8 &&
          rg_gate_cfg_init(&c, 100001, 2, 2, CAP, CAP, A_NS, 1000 * MS, tag) == -2 &&
          rg_gate_cfg_init(&c, UINT32_MAX, 2, 2, CAP, CAP, A_NS, UINT64_MAX, tag) == -2,
          "S13 period 1000..100000 us (tol = min(1 ms, P/2))");
    CHECK(rg_gate_cfg_init(&c, 10000, 2, 0, CAP, CAP, A_NS, W_NS, tag) == -4 &&
          rg_gate_cfg_init(&c, 10000, 2, 1, CAP, CAP, A_NS, W_NS, tag) == 0 &&
          rg_gate_cfg_init(&c, 10000, 2, 8, CAP, CAP, A_NS, W_NS, tag) == 0 &&
          rg_gate_cfg_init(&c, 10000, 2, 9, CAP, CAP, A_NS, W_NS, tag) == -4, "S13 K 1..8");
    CHECK(rg_gate_cfg_init(&c, 10000, 2, 2, 0.0f, CAP, A_NS, W_NS, tag) == -6 &&
          rg_gate_cfg_init(&c, 10000, 2, 2, CAP, -1.0f, A_NS, W_NS, tag) == -6 &&
          rg_gate_cfg_init(&c, 10000, 2, 2, F_NAN, CAP, A_NS, W_NS, tag) == -6 &&
          rg_gate_cfg_init(&c, 10000, 2, 2, CAP, F_INF, A_NS, W_NS, tag) == -6 &&
          rg_gate_cfg_init(&c, 10000, 2, 2, up(100.0f), CAP, A_NS, W_NS, tag) == -6 &&
          rg_gate_cfg_init(&c, 10000, 2, 2, 100.0f, fb(0x00000001u), A_NS, W_NS, tag) == 0, "S13 caps finite in (0, 100]");
    CHECK(rg_gate_cfg_init(&c, 10000, 2, 2, CAP, CAP, 1 * MS - 1, W_NS, tag) == -7 &&
          rg_gate_cfg_init(&c, 10000, 2, 2, CAP, CAP, 1 * MS, W_NS, tag) == 0 &&
          rg_gate_cfg_init(&c, 10000, 2, 2, CAP, CAP, 60000 * MS, W_NS, tag) == 0 &&
          rg_gate_cfg_init(&c, 10000, 2, 2, CAP, CAP, 60000 * MS + 1, W_NS, tag) == -7, "S13 hold in [1 ms, 60 s]");
    CHECK(rg_gate_cfg_init(&c, 10000, 2, 2, CAP, CAP, A_NS, 35 * MS, tag) == 0 &&
          rg_gate_cfg_init(&c, 10000, 2, 2, CAP, CAP, A_NS, 35 * MS - 1, tag) == -8, "S13 start-up check L + P <= W at the edge");
    CHECK(rg_gate_cfg_init(&c, 10000, 2, 2, CAP, CAP, A_NS, W_NS, 0) == -9, "S13 spec tag 0 refused");
    rg_gate_cfg_init(&c, 10000, 2, 2, CAP, CAP, A_NS, W_NS, tag);
    rg_gate_cfg_t x = c; x.tol_ns = 5 * MS;
    CHECK(rg_gate_cfg_validate(&x) == 0, "S13 tol may be raised up to P/2");
    x.tol_ns = 5 * MS + 1;
    CHECK(rg_gate_cfg_validate(&x) == -5, "S13 tol above P/2 refused");
    x = c; x.lease_ns += 1;
    CHECK(rg_gate_cfg_validate(&x) == -3, "S13 lease_ns must equal n*P + P/2");
    x = c; x.period_ns += 1;
    CHECK(rg_gate_cfg_validate(&x) == -2, "S13 period_ns must equal period_us * 1000");
    CHECK(rg_gate_cfg_validate(NULL) == -1 && rg_gate_cfg_init(NULL, 10000, 2, 2, CAP, CAP, A_NS, W_NS, tag) == -1,
          "S13 NULL configuration");
    int named = 1;
    for (int r = -9; r <= 0; r++) named &= strlen(rg_gate_cfg_error(r)) > 1;
    CHECK(named, "S13 every configuration error has a message");
}

/* ---- random event loop with the oracles G1-G9 ---- */
static uint64_t rs = 0x9E3779B97F4A7C15ull;   /* xorshift64* */
static uint64_t rnd(void) { rs ^= rs >> 12; rs ^= rs << 25; rs ^= rs >> 27; return rs * 0x2545F4914F6CDD1Dull; }
static float runi(float lo, float hi) { return lo + (hi - lo) * (float)((double)(rnd() >> 40) / 16777216.0); }

typedef struct {
    uint32_t id;
    uint64_t cycle, tc;      /* last cycle and t_cycle sent */
    uint64_t t_dec, t_prop;  /* current decision, 0 = none */
    uint32_t seq;
    uint32_t stall;          /* frames left without a new decision (an AI stall) */
    float vx, vy, wz;
} gw_t;

/* the guard's next frame at now: valid unless a lag beyond L breaks the stream */
static rg_gate_cmd_t gw_frame(gw_t *w, uint64_t now) {
    const uint64_t lag = rnd() % 10 ? rnd() % (3 * MS) : rnd() % (40 * MS);
    uint64_t tc = ssub(now, lag);
    if (rnd() % 40 == 0) tc = sadd(now, rnd() % (TOL_NS + 1));
    if (tc < w->tc) tc = w->tc;
    w->tc = tc;
    w->cycle = sadd(w->cycle, 1 + (rnd() % 20 == 0 ? rnd() % 5 : 0));
    if (w->stall == 0 && rnd() % 40 == 0) w->stall = 10 + (uint32_t)(rnd() % 40);
    if (w->stall > 0) w->stall--;
    else if (rnd() % (w->t_dec ? 6 : 3) == 0) {
        uint64_t d = rnd() % 10 ? ssub(tc, rnd() % (3 * MS)) : sadd(tc, rnd() % (TOL_NS / 2));
        if (d <= w->t_dec) d = sadd(w->t_dec, 1);
        if (d == 0) d = 1;
        w->t_dec = d;
        w->t_prop = ssub(d, rnd() % (25 * MS));
        if (w->t_prop == 0) w->t_prop = 1;
        w->seq++;
        const int k = (int)(rnd() % 10);
        if (k < 7) { w->vx = runi(-1.0f, 1.0f); w->vy = runi(-0.3f, 0.3f); w->wz = runi(-1.4f, 1.4f); }
        else if (k < 8) { w->vx = 0.0f; w->vy = 0.0f; w->wz = 0.0f; }
        else if (k < 9) { w->vx = CAP; w->vy = 0.0f; w->wz = neg(CAP); }
        else { w->vx = fb(0x00000001u); w->vy = neg(0.0f); w->wz = fb(0x80000001u); }
    }
    rg_gate_cmd_t f;
    memset(&f, 0, sizeof f);
    f.cycle = w->cycle; f.t_cycle_ns = tc; f.period_us = 10000; f.spec_tag = SPEC_TAG;
    f.ctl_misses = (uint32_t)(rnd() % 3); f.range_age = (uint16_t)(rnd() % 4); f.range_m = runi(0.3f, 4.0f);
    f.decision = 0xFF; f.reason = 0xFF;
    if (w->t_dec == 0) {
        f.flags = NODEC; f.range_age = 0xFFFF; f.range_m = -1.0f;
    } else {
        f.t_decided_ns = w->t_dec; f.dec_seq = w->seq;
        f.t_prop_ns = w->t_prop < tc ? w->t_prop : tc;                    /* clamped to [0, t] */
        if (f.t_prop_ns >= 1 && tc - f.t_prop_ns <= A_NS) {
            f.flags = HELD; f.decision = 0; f.vx = w->vx; f.vy = w->vy; f.wz = w->wz;
            const int r = (int)(rnd() % 12);
            if (r == 0) { f.flags |= SZERO; f.vx = 0.0f; f.vy = 0.0f; f.wz = 0.0f; }
            else if (r == 1) { f.flags |= ZZERO; f.vx = 0.0f; f.vy = 0.0f; f.wz = 0.0f; }
            else if (r == 2) f.flags |= RCAP;
        } else {
            f.flags = HFAIL; f.decision = 2;
        }
    }
    if (rnd() % 100 == 0) {
        f.flags = (uint16_t)(((f.flags & NODEC) ? NODEC : HFAIL) | FINAL);
        f.vx = 0.0f; f.vy = 0.0f; f.wz = 0.0f;
    }
    return f;
}

/* break one thing in the frame (before encoding) */
static void mutate_fields(rg_gate_cmd_t *f, uint64_t now, int m) {
    switch (m) {
    case 2: { const float sp[5] = {F_NAN, F_INF, F_NINF, fb((uint32_t)rnd()), up(CAP)};
              const float v = sp[rnd() % 5]; const int i = (int)(rnd() % 3);
              if (i == 0) f->vx = v; else if (i == 1) f->vy = v; else f->wz = v; break; }
    case 3: f->flags = HELD; f->t_decided_ns = f->t_decided_ns ? f->t_decided_ns : now;
            f->t_prop_ns = f->t_prop_ns ? f->t_prop_ns : ssub(now, 1); f->vx = up(CAP); break;
    case 4: f->flags = (uint16_t)rnd(); if (rnd() % 2) f->flags &= 0x7F; break;
    case 5: if (rnd() % 2) f->period_us = 9999; else f->spec_tag ^= (uint32_t)(1u << (rnd() % 32)); break;
    case 6: switch (rnd() % 4) {
            case 0: f->t_prop_ns = 0; break;
            case 1: f->t_prop_ns = sadd(f->t_decided_ns, 1); break;
            case 2: f->t_prop_ns = sadd(f->t_cycle_ns, 1); break;
            default: f->t_prop_ns = ssub(f->t_cycle_ns, A_NS + 1); break;
            } break;
    case 7: f->t_cycle_ns = sadd(now, TOL_NS + 1 + rnd() % (5 * MS)); break;
    case 8: f->t_decided_ns = sadd(now, TOL_NS + 1 + rnd() % (5 * MS)); break;
    case 9: f->t_cycle_ns = ssub(now, L_NS + 1 + rnd() % (50 * MS)); break;
    case 10: f->cycle = rnd() % 3 == 0 ? 0 : ssub(f->cycle, rnd() % 3); break;
    case 11: f->t_cycle_ns = ssub(f->t_cycle_ns, 1 + rnd() % (5 * MS)); break;
    case 14: f->flags |= (uint16_t)(0x80u << (rnd() % 9)); break;
    case 15: if (rnd() % 2) f->vx = 0.25f; else f->wz = -0.25f; f->flags = (uint16_t)((f->flags & ~HELD) | HFAIL); break;
    default: break;
    }
}

enum { E_WRITE, E_TICK, E_EXPIRE, E_CLOSE, E_STOP };
static long viol[12];
static const char *const viol_name[12] = {"", "G1 lease", "G2 latched output", "G3 output form", "G4 hold", "G5 re-arm",
    "G6 latch effects", "G7 codec", "G8 time and order", "G9 re-arm sequence", "invariants", "events"};
static void bad(int g, long step, const char *what) {
    if (viol[g]++ < 3) printf("  %s violation at step %ld: %s\n", viol_name[g], step, what);
}
/* State the test keeps itself, from the events and the times it passes in (never read from the
 * core): the largest time, the G9 count, the latch time, the bound writer, its FINAL and its
 * last accepted frame. */
typedef struct {
    uint32_t n;       /* G9: distinct increasing decisions counted since the last latch */
    uint64_t last;    /* G9: t_decided of the last one counted */
    uint64_t hw;      /* the largest now passed in so far (rg_gate_init's included) */
    uint64_t lt;      /* the latch time: hw when the gate last latched (rg_gate_init: its now) */
    uint64_t wlo;     /* now of the bound writer's last accepted frame; 0 after its close */
    uint32_t bw;      /* the bound writer: the open_id of the last accepted frame; 0 after its close */
    uint8_t fin;      /* the bound writer's FINAL was accepted (cleared when another open_id binds) */
} shadow_t;
typedef struct { long accepted, moving_pass, unlatch, takeover, busy, zero_edge, hold_out, hold_end, react, bad_id,
                 latch[RG_GATE_LATCH_N], rc[7], clock0, back_latch, back_latch_hw; } cover_t;

static int ref_alive(const rg_gate_t *e, const rg_gate_cfg_t *c, uint64_t now) {
    return e->writer_last_ok_ns != 0 && now >= e->writer_last_ok_ns && now - e->writer_last_ok_ns <= c->lease_ns;
}

static void check_step(const rg_gate_cfg_t *c, const rg_gate_t *pre, const rg_gate_t *e, int e_latch,
                       const rg_gate_t *s, int type, uint32_t id, int dec_ok, const rg_gate_cmd_t *d, int rc,
                       const rg_gate_event_t *ev, uint64_t now, long step, shadow_t *sh, cover_t *cv) {
    const rg_gate_out_t o = out(s, c, now), o0 = out(pre, c, now);
    const int pass = o.reason == RG_GATE_OUT_PASS, live = s->state == LIVE;
    const int held_f = type == E_WRITE && (d->flags & HELD) && !(d->flags & FINAL);
    /* the time a latch of this step must carry, from the shadow: the largest now passed in so
     * far, this step's included (the time rule of rg_gate_core.h) */
    const uint64_t hw = sh->hw > now ? sh->hw : now, lt = hw;
    if (live && (!s->have_frame || s->writer == 0)) bad(10, step, "LIVE without a frame or a writer");
    if (s->latch_ns > s->now_hw || s->writer_last_ok_ns > s->now_hw) bad(10, step, "latch_ns or writer_last_ok_ns above now_hw");
    /* G1 */
    if (pass && !(live && s->have_frame && s->refresh_ns <= now && now - s->refresh_ns <= c->lease_ns)) bad(1, step, "PASS outside the lease");
    if (live && !(s->have_frame && s->refresh_ns <= now && now - s->refresh_ns <= c->lease_ns)) bad(1, step, "LIVE with the lease lapsed after an entry point");
    /* G2 */
    if (!live && !(o.reason == RG_GATE_OUT_LATCHED && zero_bits(&o) && o.valid_for_ns == 0)) bad(2, step, "LATCHED output not +0.0f");
    /* G3 */
    for (int i = 0; i < 3; i++)
        if (bf(o.v[i]) != 0u && bf(o.v[i]) != s->cmd[i]) bad(3, step, "a component neither +0.0f nor the stored bits");
    if (pass) {
        if (bf(o.v[0]) != s->cmd[0] || bf(o.v[1]) != s->cmd[1] || bf(o.v[2]) != s->cmd[2]) bad(3, step, "PASS not bit-identical");
        if (!ref_finite(o.v[0]) || !ref_finite(o.v[1]) || !ref_finite(o.v[2]) || !ref_caps(c, o.v[0], o.v[1], o.v[2]))
            bad(3, step, "PASS non-finite or over a cap");
        if (s->refresh_ns <= now && now - s->refresh_ns <= c->lease_ns && s->cmd_t_prop <= now && now - s->cmd_t_prop <= c->hold_ns) {
            const uint64_t ll = c->lease_ns - (now - s->refresh_ns), hl = c->hold_ns - (now - s->cmd_t_prop);
            if (o.valid_for_ns != (ll < hl ? ll : hl)) bad(3, step, "valid_for != min(lease end, hold end) - now");
        }
        cv->moving_pass += rg_gate_nonzero(&o);
    } else if (!zero_bits(&o) || o.valid_for_ns != 0) bad(3, step, "not PASS but not +0.0f / valid_for 0");
    /* G4 */
    if (pass && !((s->cmd_flags & HELD) && s->cmd_t_prop <= now && now - s->cmd_t_prop <= c->hold_ns)) bad(4, step, "PASS outside the hold");
    if (type == E_WRITE && ev->accepted && (d->flags & HELD) &&
        !(d->t_prop_ns > 0 && d->t_prop_ns <= d->t_cycle_ns && d->t_prop_ns <= d->t_decided_ns && d->t_cycle_ns - d->t_prop_ns <= c->hold_ns))
        bad(4, step, "an accepted HELD frame breaks the hold rule");
    cv->hold_out += o.reason == RG_GATE_OUT_HOLD;
    /* G5 */
    if (s->fresh > pre->fresh + 1) bad(5, step, "fresh grew by more than 1");
    /* LATCHED -> LIVE inside the call: also LIVE -> TAKEOVER latch -> LIVE (K = 1) in one write */
    if (e->state != LIVE && live && !ev->unlatched) bad(5, step, "LATCHED -> LIVE without an UNLATCH event");
    if (ev->unlatched && !live) bad(5, step, "UNLATCH event but not LIVE");
    if (ev->unlatched) {
        const uint64_t lns = ev->takeover ? lt : e->latch_ns, lct = ev->bound ? 0 : e->last_counted_t_dec;
        if (!(type == E_WRITE && rc == OK && ev->accepted && held_f && id == s->writer && d->t_decided_ns > lns &&
              d->t_decided_ns > lct && s->fresh >= c->unlatch_k))
            bad(5, step, "LATCHED -> LIVE outside the re-arm rule");
    }
    /* G6 */
    const int from_bound = type == E_WRITE && e->writer != 0 && id == e->writer;
    if (from_bound && rc == BUSY) bad(6, step, "the bound writer got BUSY");
    if (from_bound && rc != OK && !latched_at(s, lt, latch_of_rc(rc))) bad(6, step, "a refusal of the bound writer did not latch");
    if (type == E_WRITE && !from_bound && rc != OK &&
        (!same_core(s, e) || ev->accepted || ev->bound || ev->n_latch != (e_latch >= 0)))
        bad(6, step, "a refused or BUSY foreign frame changed more than counters");
    if (type == E_CLOSE) {   /* the expected label comes from the shadow, not from the core's final_seen */
        if (sh->bw != 0 && id == sh->bw) {
            if (!latched_at(s, lt, sh->fin ? RG_GATE_LATCH_CLOSE_CLEAN : RG_GATE_LATCH_CLOSE_ABRUPT) || s->writer != 0 ||
                s->writer_last_ok_ns != 0)
                bad(6, step, "close of the bound writer (CLOSE_CLEAN iff its own FINAL was accepted)");
        } else if (!same_core(s, e)) bad(6, step, "close of another open_id changed the state");
    }
    if (ev->takeover) {
        int seen = 0;
        for (int i = 0; i < ev->n_latch; i++) seen |= ev->latch[i] == RG_GATE_LATCH_TAKEOVER;
        if (!(type == E_WRITE && e->writer != 0 && id != e->writer && s->writer == id && seen && s->latch_ns == lt &&
              s->latches[RG_GATE_LATCH_TAKEOVER] == (e->latches[RG_GATE_LATCH_TAKEOVER] == UINT32_MAX ? UINT32_MAX : e->latches[RG_GATE_LATCH_TAKEOVER] + 1)))
            bad(6, step, "takeover");
    }
    if (type == E_WRITE && ev->accepted && (d->flags & FINAL) && !(latched_at(s, lt, RG_GATE_LATCH_FINAL) && s->final_seen))
        bad(6, step, "FINAL did not latch");
    if (type == E_STOP && !latched_at(s, lt, RG_GATE_LATCH_STOP)) bad(6, step, "stop did not latch");
    if ((type == E_TICK || type == E_EXPIRE) && pre->state != LIVE && !pre->have_frame &&
        (s->latch_ns != pre->latch_ns || s->latch_reason != pre->latch_reason || ev->n_latch != 0))
        bad(6, step, "re-latch without a frame (churn)");
    if (type == E_TICK || type == E_EXPIRE) {
        rg_gate_t e2 = *e;
        if (type == E_TICK && e2.ticks != UINT64_MAX) e2.ticks++;
        if (!same_core(s, &e2)) bad(6, step, "tick or status read changed more than EXPIRE");
    }
    /* G7: decode result and frame classes against the restated rules */
    if (type == E_WRITE) {
        if (!dec_ok && rc != BAD) bad(7, step, "an undecodable frame was not BAD_FRAME");
        if (dec_ok) {
            const int sc = spec_check(c, d, now);
            if (rg_gate_cmd_check(c, d, now) != sc) bad(7, step, "rg_gate_cmd_check differs from the restated rules");
            if (sc != OK && rc != sc) bad(7, step, "rc is not the class of the first failing check");
        }
    }
    /* G8 */
    if (type == E_WRITE && ev->accepted) {
        if (rc != OK) bad(8, step, "accepted with rc != OK");
        if (!ev->bound && !(d->cycle > e->last_cycle && d->t_cycle_ns >= e->last_t_cycle)) bad(8, step, "accepted out of order");
        if (now > d->t_cycle_ns && now - d->t_cycle_ns > c->lease_ns) bad(8, step, "accepted a frame older than L");
        if (d->t_cycle_ns > now && d->t_cycle_ns - now > c->tol_ns) bad(8, step, "accepted a frame from the future");
        if (s->last_cycle != d->cycle || s->last_t_cycle != d->t_cycle_ns || s->writer_last_ok_ns != now) bad(8, step, "accept bookkeeping");
    }
    if (type == E_WRITE && ev->bound && !ev->accepted) bad(8, step, "bound without accepting");
    if (type == E_WRITE && dec_ok && id != 0 && !from_bound && spec_check(c, d, now) == OK) {
        if (e->writer == 0 || !ref_alive(e, c, now)) {
            if (!(rc == OK && ev->accepted && ev->bound && s->writer == id && s->last_cycle == d->cycle))
                bad(8, step, "a valid frame from a new writer was refused (bind must reset the order state)");
        } else if (!(rc == BUSY && same_core(s, e))) bad(8, step, "a valid foreign frame while the writer is alive did not get BUSY");
    }
    if (now < s->refresh_ns && pass) bad(8, step, "now < refresh passed");
    /* events */
    if (ev->prev_writer != pre->writer || ev->writer != s->writer) bad(11, step, "event writers");
    if (pre->latches_total < UINT32_MAX - 8 && s->latches_total - pre->latches_total != ev->n_latch) bad(11, step, "latch count != latch events");
    if (!!ev->zero_edge != (rg_gate_nonzero(&o0) && !rg_gate_nonzero(&o))) bad(11, step, "zero_edge");
    if (ev->bound && (s->writer != id || ev->writer != id)) bad(11, step, "BIND event");
    /* G9 on the sequence: LIVE => K strictly increasing decisions after the shadow's latch time,
     * the largest now passed in when the gate last latched (whatever the sequence of times) */
    if (ev->n_latch) {
        const uint64_t r1 = sh->wlo > sh->lt ? sh->wlo : sh->lt;    /* the round-1 date: max(now, wlo, lt) */
        cv->back_latch += now < hw;
        cv->back_latch_hw += hw > (r1 > now ? r1 : now);
        sh->lt = lt; sh->n = 0; sh->last = 0;
    }
    if (s->latch_ns != sh->lt) bad(6, step, "latch_ns is not the largest now passed in when the gate last latched");
    if (s->now_hw != hw) bad(10, step, "now_hw is not the largest now passed in so far");
    sh->hw = hw;
    if (type == E_WRITE && ev->accepted && held_f && d->t_decided_ns > sh->lt && d->t_decided_ns > sh->last) {
        sh->n++; sh->last = d->t_decided_ns;
    }
    if (live && sh->n < c->unlatch_k) bad(9, step, "LIVE with fewer than K increasing decisions after the latch");
    /* the shadow's writer (the core's rules: a bind resets final_seen; a close unbinds) */
    if (type == E_WRITE && ev->accepted) {
        if (id != sh->bw) { sh->bw = id; sh->fin = 0; }
        if (d->flags & FINAL) sh->fin = 1;
        sh->wlo = now;
    }
    if (type == E_CLOSE && sh->bw != 0 && id == sh->bw) { sh->bw = 0; sh->wlo = 0; }
    if (s->writer != sh->bw || s->final_seen != sh->fin || s->writer_last_ok_ns != sh->wlo)
        bad(6, step, "writer, final_seen or writer_last_ok_ns differs from the shadow");
    /* coverage */
    for (int i = 0; i < ev->n_latch; i++) if (ev->latch[i] < RG_GATE_LATCH_N) cv->latch[ev->latch[i]]++;
    cv->unlatch += ev->unlatched; cv->takeover += ev->takeover; cv->zero_edge += ev->zero_edge;
    cv->hold_end += ev->hold_end; cv->react += ev->react;
    if (type == E_WRITE) {
        cv->accepted += ev->accepted;
        if (rc >= 0 && rc < 7) cv->rc[rc]++;
        cv->busy += rc == BUSY;
        cv->bad_id += rc == BUSY && id == 0;
    }
}

static void random_check(long steps) {
    cover_t cv;
    memset(&cv, 0, sizeof cv);
    long episodes = 0, codec_bad = 0, motor_bad = 0;
    uint32_t next_id = 4;
    for (long step = 0; step < steps; episodes++) {
        const rg_gate_cfg_t c = cfg_n(2 + (uint32_t)(rnd() % 2), 1 + (uint32_t)(rnd() % 3));
        uint64_t now = rnd() % 8 == 0 ? UINT64_MAX - rnd() % (8000 * MS) : 1000 * MS + rnd() % (1000 * MS);
        rg_gate_t s;
        rg_gate_init(&s, now);
        gw_t w[3];
        for (int i = 0; i < 3; i++) { memset(&w[i], 0, sizeof w[i]); w[i].id = (uint32_t)(i + 1); }
        shadow_t sh = {0, 0, now, now, 0, 0, 0};   /* rg_gate_init: START at now, now_hw = now, no writer */
        uint32_t pub_seq = 0;
        const long len = 20 + (long)(rnd() % 600);
        const uint64_t storm = rnd() % 4;          /* 0 = calm (re-arms with K = 3) .. 3 = frequent gaps */
        for (long k = 0; k < len && step < steps; k++, step++) {
            /* time (per mille): long gaps, medium gaps, the exact edges of the lease and the hold,
             * small steps back, otherwise small steps forward */
            const uint64_t r = rnd() % 1000, g_long = 5 + 20 * storm, g_mid = g_long + 20 + 60 * storm;
            if (r < g_long) now = sadd(now, rnd() % (400 * MS));
            else if (r < g_mid) now = sadd(now, rnd() % (40 * MS));
            else if (r < g_mid + 20) { const uint64_t edge = sadd(s.refresh_ns, c.lease_ns + rnd() % 2); if (edge > now) now = edge; }
            else if (r < g_mid + 60) {   /* the hold edge, if it comes before the lease edge */
                const uint64_t edge = sadd(s.cmd_t_prop, c.hold_ns + rnd() % 2);
                if (edge > now && edge - now <= c.lease_ns) now = edge; else now = sadd(now, rnd() % (P_NS + 1));
            }
            else if (r < g_mid + 70 + 10 * storm) now = ssub(now, rnd() % (3 * MS));
            else now = sadd(now, rnd() % (P_NS + 1));
            /* cnow is the time this step's call is given: now, or 0 as a caller's failed clock read
             * (rg_gate.c never passes one, it latches STOP; this model's episode goes on) */
            const uint64_t cnow = rnd() % 1000 < 2 ? 0 : now;
            cv.clock0 += cnow != now;

            const rg_gate_t pre = s;
            rg_gate_t e = s;
            const int e_latch = ref_expire(&e, &c, cnow);
            rg_gate_event_t ev;
            rg_gate_cmd_t d;
            memset(&d, 0, sizeof d);
            int type, rc = OK, dec_ok = 0;
            uint32_t id = 0;
            /* events (per mille): writes, ticks, status reads, closes and stops; calm episodes
             * close and mutate rarely, so the gate stays LIVE through long AI stalls */
            const uint64_t pick = rnd() % 1000, p_stop = 2 + storm, p_close = 10 + 20 * storm;
            if (pick >= 170 + p_close + p_stop) {
                type = E_WRITE;
                const uint64_t q = rnd() % 100;
                gw_t *g = q < 72 ? &w[0] : q < 84 ? &w[1] : q < 92 ? &w[2] : NULL;
                rg_gate_cmd_t f;
                if (g) { f = gw_frame(g, now); id = g->id; }
                else { f = gw_frame(&w[0], now); id = q < 96 ? 0 : (uint32_t)(rnd() % next_id); }
                const int m = rnd() % 100 < 2 + 6 * storm ? (int)(rnd() % 16) : -1;
                mutate_fields(&f, now, m);
                uint8_t b[RG_GATE_CMD_LEN + 48];
                memset(b, 0xA5, sizeof b);
                rg_gate_cmd_encode(&f, b);
                if (b[RG_GATE_CMD_LEN] != 0xA5 || b[sizeof b - 1] != 0xA5 || rd32(b + 76) != crc_bitwise(b, 76) ||
                    rd32(b) != RG_GATE_CMD_MAGIC || rd16(b + 4) != 1 || rd16(b + 6) != f.flags || rd64(b + 8) != f.cycle ||
                    rd64(b + 16) != f.t_cycle_ns || rd64(b + 24) != f.t_decided_ns || rd64(b + 32) != f.t_prop_ns ||
                    rd32(b + 48) != bf(f.vx) || rd32(b + 56) != bf(f.wz) || rd32(b + 68) != f.spec_tag)
                    codec_bad++;
                {
                    rg_gate_cmd_t rt;
                    rg_gate_cmd_decode(b, RG_GATE_CMD_LEN, &rt);
                    codec_bad += !same_cmd(&rt, &f);                      /* decode(encode(f)) == f */
                }
                size_t n = RG_GATE_CMD_LEN;
                if (m == 0) b[rnd() % RG_GATE_CMD_LEN] ^= (uint8_t)(1u << (rnd() % 8));
                if (m == 1) { b[rnd() % 76] ^= (uint8_t)(1u << (rnd() % 8)); fix_crc(b, RG_GATE_CMD_LEN); }
                if (m == 12) { n = (size_t)(rnd() % 129); if (n == RG_GATE_CMD_LEN) n++; }
                if (m == 13) { b[rnd() % 6] ^= (uint8_t)(1u << (rnd() % 8)); fix_crc(b, RG_GATE_CMD_LEN); }
                const int ind_ok = n == RG_GATE_CMD_LEN && rd32(b) == RG_GATE_CMD_MAGIC && rd16(b + 4) == 1 &&
                                   (rd16(b + 6) & 0xFF80u) == 0 && rd32(b + 76) == crc_bitwise(b, 76);
                dec_ok = rg_gate_cmd_decode(b, n, &d) == OK;
                if (dec_ok != ind_ok) codec_bad++;
                if (n == RG_GATE_CMD_LEN && (d.cycle != rd64(b + 8) || d.t_cycle_ns != rd64(b + 16) || d.dec_seq != rd32(b + 40) ||
                                             d.range_age != rd16(b + 46) || bf(d.vy) != rd32(b + 52) || bf(d.range_m) != rd32(b + 60) ||
                                             d.period_us != rd32(b + 64) || d.ctl_misses != rd32(b + 72) || d.decision != b[44] || d.reason != b[45]))
                    codec_bad++;                                           /* every field is its LE restatement */
                rc = rg_gate_on_write(&s, &c, id, b, n, cnow, &ev);
            } else if (pick < 120) {
                type = E_TICK;
                rg_gate_tick(&s, &c, cnow, &ev);
            } else if (pick < 170) {
                type = E_EXPIRE;
                rg_gate_expire(&s, &c, cnow, &ev);
            } else if (pick < 170 + p_close) {
                type = E_CLOSE;
                const uint64_t q = rnd() % 100;
                gw_t *g = q < 45 ? &w[0] : q < 60 ? &w[1] : q < 70 ? &w[2] : NULL;
                id = g ? g->id : (uint32_t)(rnd() % next_id);
                if (q >= 90 && g == NULL) {                                /* the guard reopens without a close (no close_ocb) */
                    type = E_EXPIRE;
                    memset(&w[0], 0, sizeof w[0]); w[0].id = next_id++;
                    rg_gate_expire(&s, &c, cnow, &ev);
                } else {
                    rg_gate_on_close(&s, &c, id, cnow, &ev);
                    if (g) { memset(g, 0, sizeof *g); g->id = next_id++; }   /* the process restarts with a new open */
                }
            } else {
                type = E_STOP;
                rg_gate_stop(&s, &c, cnow, &ev);
            }
            check_step(&c, &pre, &e, e_latch, &s, type, id, dec_ok, &d, rc, &ev, cnow, step, &sh, &cv);
            /* every step's datagram: fill, encode, decode */
            {
                const rg_gate_out_t o = out(&s, &c, cnow);
                rg_gate_motor_t m, md;
                uint8_t mb[RG_GATE_MOTOR_LEN + 8];
                memset(mb, 0xA5, sizeof mb);
                rg_gate_motor_fill(&s, &o, pub_seq++, ev.zero_edge ? RG_GATE_PUB_URGENT : RG_GATE_PUB_TICK, &m);
                rg_gate_motor_encode(&m, mb);
                motor_bad += rg_gate_motor_decode(mb, RG_GATE_MOTOR_LEN, &md) != OK || !same_motor(&m, &md) ||
                             mb[RG_GATE_MOTOR_LEN] != 0xA5 || rd32(mb + 68) != crc_bitwise(mb, 68) ||
                             md.state != (s.state == LIVE) || md.out_reason != o.reason ||
                             (o.reason == RG_GATE_OUT_PASS ? (bf(md.vx) != s.cmd[0] || bf(md.wz) != s.cmd[2])
                                                           : (bf(md.vx) | bf(md.vy) | bf(md.wz) | md.valid_for_us) != 0u);
            }
        }
    }
    printf("random: %ld steps in %ld episodes; accepted=%ld moving PASS outputs=%ld unlatch=%ld takeover=%ld busy=%ld "
           "(open_id 0: %ld) zero_edges=%ld hold_outputs=%ld hold_end=%ld react=%ld\n",
           steps, episodes, cv.accepted, cv.moving_pass, cv.unlatch, cv.takeover, cv.busy, cv.bad_id, cv.zero_edge,
           cv.hold_out, cv.hold_end, cv.react);
    printf("random: rc OK=%ld BAD_FRAME=%ld CFG_MISMATCH=%ld UNSAFE_CMD=%ld CLOCK=%ld STALE_FRAME=%ld BUSY=%ld; latches",
           cv.rc[0], cv.rc[1], cv.rc[2], cv.rc[3], cv.rc[4], cv.rc[5], cv.rc[6]);
    for (int i = 1; i < RG_GATE_LATCH_N; i++) printf(" %s=%ld", rg_gate_latch_name(i), cv.latch[i]);
    printf("\n");
    printf("random: time: failed clock reads (now = 0)=%ld; latches at a now below the largest seen=%ld, of which dated "
           "later than max(now, last accepted frame, last latch)=%ld\n", cv.clock0, cv.back_latch, cv.back_latch_hw);
    for (int g = 1; g < 12; g++) {
        char m[96];
        snprintf(m, sizeof m, "random: no %s violation (%ld)", viol_name[g], viol[g]);
        CHECK(viol[g] == 0, m);
    }
    CHECK(codec_bad == 0, "random: G7 encode/decode round trip, exact length, LE fields, independent CRC");
    CHECK(motor_bad == 0, "random: RGM1 of every step round-trips and follows the PASS rule");
    if (steps < 100000) {   /* non-vacuity needs a long run; the default (200000) and CI check it */
        printf("random: coverage checks skipped (fewer than 100000 steps)\n");
        return;
    }
    int all_latches = 1;
    for (int i = RG_GATE_LATCH_LEASE; i < RG_GATE_LATCH_N; i++) all_latches &= cv.latch[i] > 0;
    CHECK(all_latches, "random: every latch reason was reached");
    int all_rc = 1;
    for (int i = 0; i < 7; i++) all_rc &= cv.rc[i] > 0;
    CHECK(all_rc, "random: every return code was reached");
    CHECK(cv.moving_pass > steps / 50 && cv.unlatch > 0 && cv.takeover > 0 && cv.bad_id > 0 && cv.zero_edge > 0 &&
          cv.hold_out > 0 && cv.hold_end > 0 && cv.react > 0, "random: moving PASS, re-arm, takeover, open_id 0, zero edges, hold and react reached");
    CHECK(cv.clock0 > 0 && cv.back_latch > 0 && cv.back_latch_hw > 0,
          "random: failed clock reads, and latches at a now that went back below a time seen since the last frame, reached");
}

int main(int argc, char **argv) {
    const long steps = argc > 1 ? atol(argv[1]) : 200000;
    s1_start();
    s2_rearm();
    s3_lease();
    s4_hold();
    s5_binding();
    s6_refusals();
    s7_bits();
    s8_zero_frames();
    s9_final();
    s10_wrap();
    s11_codec();
    s12_valid_for();
    s13_config();
    random_check(steps);
    printf("GATE %d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
