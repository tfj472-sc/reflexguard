/* PG: CBMC proofs for the actuation gate core qnx/src/rg_gate_core.c, properties G0-G9 (listed
 * below; docs/rg-gate.md sections 11 and 13 for the proofs, 3-5 for the frames, the state machine
 * and the datagram). Runner: qnx/proofs/run_proofs_gate.sh; findings are numbered GF1, GF2, ...
 *
 * Self-contained: its own nondet_* and any_float. rg_proof_common.h is not used (it includes
 * rg_monitor.h). Everything is nondeterministic: every field of the gate state (padding too: the
 * state byte is any u8, every time any u64 (now_hw included, in any order with latch_ns and
 * writer_last_ok_ns), the stored command any binary32 bit pattern, every counter any value), the
 * configuration (any value that rg_gate_cfg_validate accepts, or the
 * demo configuration (docs/rg-gate.md section 9) with -DPG_DEMO_CFG), the time now, the open_id, the decode
 * result, every field of the decoded frame (floats: every bit pattern) and every input byte.
 * Outputs are poisoned with 0xA5 before each call (event, output, decoded frame or datagram,
 * encode buffer, the configuration of cfg_init, the state of init), so a field the code forgets
 * to write is caught. Because the state is arbitrary, a single-step property holds for every
 * state the gate can reach, whatever sequence of frames, closes, ticks and reads led there. The
 * invariants the code maintains (LIVE => have_frame && writer != 0, which is also writer == 0 =>
 * LATCHED; latch_ns <= now_hw and writer_last_ok_ns <= now_hw) are never assumed; INV checks that
 * every entry point preserves them.
 *
 * The time rule (rg_gate_core.h): every entry point first raises now_hw to hw = max(now_hw, now),
 * and every latch is dated at hw ("latch at hw" below; hw = now while time runs forward). EXPIRE,
 * the lease and the output judge at now itself. TIME (in every group 1) checks the raise.
 *
 * The rules (docs/rg-gate.md sections 3-5 and 8) are restated here (spec_*, m_*), independently of the code:
 * only the API constants of rg_gate_core.h are shared, and its flag bits are compared with section 3
 * at compile time. "now + x <= y + z" is checked exactly, without wrap (sum_le).
 *
 * Modes: exactly one of the -D names below (anything else is #error). -DPG_GROUP=n checks group
 * n only, -DPG_GROUP=-n every group but n (default 0 = all), so a long proof runs as smaller jobs;
 * -DPG_COVER=n builds a must-FAIL reachability check that asserts only its COVER line (CBMC checks
 * assertions and does not assume them, so leaving the others out changes nothing about what is
 * reachable).
 *
 *   PG_INIT    1 G0   rg_gate_cfg_validate == 0 iff: period 1000..100000 us with P = period_us
 *                     * 1000; lease periods 2..10 with L = n*P + P/2; K 1..8; tol <= P/2; both
 *                     caps finite in (0, 100]; A in [1 ms, 60 s]; L + P <= W; spec_tag != 0;
 *                     else negative. rg_gate_cfg_init stores the arguments, derives P, L and
 *                     tol = min(1 ms, P/2), and returns 0 iff the same rules hold for them.
 *              2      rg_gate_init: exactly LATCHED(START) at now (latch_ns = now_hw = now,
 *                     latches[START] = latches_total = 1, every other field 0, boot_epoch odd:
 *                     its ms value is checked by gate_test.c, see check_init); its output is
 *                     +0.0f at every later time and cfg (G2); not LIVE (G5).
 *              3      rg_gate_spec_tag: 64 hex digits then NUL give the first 8 digits as a
 *                     number, anything else 0; it never reads past the NUL.
 *   PG_OUTPUT  1 G1   PASS => LIVE, have_frame, refresh <= now, now - refresh <= L.
 *                G2   state != LIVE => reason LATCHED, every component +0.0f, valid_for 0.
 *                G4   PASS => HELD, t_prop <= now, now - t_prop <= A.
 *              3 G3   each component is +0.0f or bit-identical to the stored one; PASS => all
 *                     bit-identical; not PASS => all +0.0f; PASS => every component finite and
 *                     within the caps; PASS => now + valid_for <= refresh + L and <= t_prop + A.
 *             10 GS   reason = the restated first-match order of the output; on PASS valid_for =
 *                     min(refresh + L, t_prop + A) - now; rg_gate_nonzero is "any component != 0".
 *   PG_APPLY   (rg_gate_apply on a nondeterministic decode result and decoded frame: decode and apply are proven apart)
 *              1 G1   LIVE afterwards => the lease predicate (also after an accepting apply).
 *                G2   LATCHED afterwards => output +0.0f.   INV preserved.   TIME now_hw = hw.
 *                G4   an accepted HELD frame has 0 < t_prop <= min(t_cycle, t_decided) and
 *                     t_cycle - t_prop <= A; an accepted frame is stored bit for bit, is finite,
 *                     and has no non-zero component unless HELD without SENSOR_ZERO, ZONE_ZERO,
 *                     FINAL (the RGC1 flag rules).
 *              5 G5   LATCHED -> LIVE only on an accepted HELD frame of the bound writer with
 *                     t_decided > latch_ns and > the last counted t_decided, when fresh reaches
 *                     K (also LIVE -> latch -> LIVE inside one call); fresh grows by <= 1.
 *              6 G6   a refused frame of the bound writer latches (LATCHED, fresh 0, have_frame
 *                     0, latch_ns = hw, the reason of its class); a frame of any other open_id
 *                     that is refused or BUSY changes nothing but counters (after the now_hw raise
 *                     and EXPIRE); a takeover happens only after the bound writer lapsed, latches
 *                     TAKEOVER at hw, resets the order state, and the frame then counts at most
 *                     once (iff t_decided > hw); an accepted FINAL latches FINAL at hw; open_id 0
 *                     never binds.
 *              8 G8   now < refresh fails closed (first latch of the call is CLOCK at hw);
 *                     order: cycle > last_cycle and t_cycle >= last_t_cycle unless this call
 *                     bound a new writer; now - t_cycle > L never accepted; accepted => t_cycle,
 *                     t_decided <= now + tol; accepting sets refresh = min(t_cycle, now),
 *                     writer_last_ok = now and the order state; nothing else refreshes the lease.
 *             81 G8   bind/takeover resets the order: an otherwise valid frame (restated checks)
 *                     from a new writer when none is bound or the bound one lapsed is accepted,
 *                     whatever last_cycle and last_t_cycle are; G6: the same frame while the
 *                     bound writer is alive gets EBUSY; an accepted frame passed every
 *                     restated frame check.
 *             10 GS   return code, every non-counter field, the latch list and the event equal
 *                     the restated transition (m_apply); latches_total grows by the number of latches.
 *   PG_CLOSE   1 G1, G2, INV, TIME after rg_gate_on_close.   5 G5 never sets LIVE.   6 G6 the
 *                     bound writer's close latches CLOSE_CLEAN (FINAL accepted) or CLOSE_ABRUPT at
 *                     hw and unbinds; any other close changes nothing but counters (after the
 *                     now_hw raise and EXPIRE).
 *             10 GS   exact restated transition and event.
 *   PG_TICK    1, 5, 6, 10 as PG_CLOSE for rg_gate_tick: the raise, EXPIRE, ticks + 1, nothing
 *                     else; G6 LATCHED without a frame => latch_ns and latch_reason unchanged (no
 *                     churn).
 *   PG_EXPIRE  1, 5, 6, 10 for rg_gate_expire (the status read) or rg_gate_stop (either, by a
 *                     nondeterministic choice): the raise and EXPIRE only, no churn; stop latches
 *                     STOP at hw.
 *   PG_CODEC   1 G7   CRC: table[i] == 8 bitwise LFSR steps of i for every i; one table step ==
 *                     8 bitwise steps for every state and byte; rg_gate_crc32 == the bitwise
 *                     CRC-32 for every 0-, 1- and 2-byte input; check value; in bounds for every
 *                     length <= 128. The loop body of rg_gate_crc32 is that table step, so by
 *                     induction it equals the bitwise CRC-32 for every input (the P5c argument).
 *              2 G7   decode, for every len 0..128 on an object of exactly len bytes (NULL too
 *                     when len is 0): in bounds; OK iff len == 80, magic RGC1, version 1,
 *                     reserved flag bits 0 and bytes 76..79 == the bitwise CRC-32 of 0..75;
 *                     every field is its little-endian restatement (len 80) or 0.
 *              3 G7   encode writes exactly bytes 0..79 (an object of 80 bytes), as restated,
 *                     with the bitwise CRC of 0..75; decode(encode(f)) == f bit for bit, OK iff
 *                     the reserved flag bits are 0.
 *                     Groups 2 and 3 run with -DPG_CRC_STUB (below): the CRC function is the
 *                     bitwise one written here, and group 1 proves the core's CRC equal to it.
 *   PG_MOTOR   1 G7   rg_gate_motor_fill from any state and any output: every field as in the RGM1 layout; the
 *                     command and valid_for are +0.0f / 0 unless PASS; valid_for_us = floor(
 *                     valid_for_ns / 1000) saturated.
 *              2 G7   RGM1 encode/decode as RGC1 (72 B, reserved byte 63, CRC of 0..67).
 *   PG_CAPS    1      rg_gate_within_caps == the restatement for ALL floats (vx, vy, wz, both
 *                     caps): (double)vx*vx + (double)vy*vy <= (double)vmax*vmax && |wz| <= wmax.
 *              2      false for a NaN or infinite component when both caps are valid.
 *   PG_WRAP           rg_gate_on_write == rg_gate_cmd_decode then rg_gate_apply: same return
 *                     code, same state (every field) and same event, for any state, cfg, open_id,
 *                     len 0..128 and bytes (CRC stubbed: -DPG_CRC_STUB -DPG_CRC_ANY).
 *   PG_SEQ     9 G9   BOUNDED: from rg_gate_init, K = 2, up to PG_SEQ_STEPS (default 6) events of
 *                     any kind (write from open_id 1 or 2 with any decode result and frame,
 *                     close of 1 or 2, tick, expire), each at ANY time (now is any u64 at every
 *                     event: steps back and a failed clock read's 0 included): LIVE => at least 2
 *                     accepted HELD frames of the bound writer since the last latch, with strictly
 *                     increasing t_decided > the latch time, i.e. the largest now passed in when
 *                     the gate last latched (a ghost value of the harness); and latch_ns equals
 *                     that latch time.
 *
 * Covers (-DPG_COVER=n, each must FAIL on its own COVER assertion):
 *   1 G1t (OUTPUT) non-zero PASS at exactly now - refresh == L.
 *   4 G4t (OUTPUT) non-zero PASS at exactly now - t_prop == A.
 *   2 G2c (APPLY)  an accepted frame leaves the gate LIVE with a non-zero PASS.
 *   5 G5c (APPLY)  LATCHED -> LIVE.
 *   6 G6c (APPLY)  a takeover: a frame of a new open_id accepted while another was bound.
 *   7 G7c (CODEC)  rg_gate_cmd_decode returns OK with the real CRC.
 *   9 G9c (SEQ)    LIVE after exactly 2 HELD frames from init (use -DPG_SEQ_STEPS=2).
 *
 * The cap test. rg_gate_within_caps squares in double. With -DRG_GATE_PROOF_UF the core's uses
 * and spec_caps below become one uninterpreted function (equal arguments give equal results,
 * nothing else is known), so a property proven that way holds for EVERY cap predicate, hence for
 * rg_gate_within_caps, which PG_CAPS proves equal to the restatement (the pa_advice.c technique).
 * Without it, every property that compares the core's cap test with the restated one makes the
 * solver prove two separately built double multipliers equal: the PG_CAPS query alone (one such
 * pair) took 519 s of CPU on 2026-11-30.
 *
 * -DPG_CRC_STUB (with a copy of rg_gate_core.c in which only the definition of rg_gate_crc32 is
 * renamed; run_proofs_gate.sh makes it) replaces the core's CRC by the bitwise CRC-32 of this file,
 * remembered per content, so two calls on the same bytes return the same value without asking the
 * solver to prove two CRC circuits equal (a 60-byte CRC equivalence did not finish in 45 min:
 * P5b in docs/assurance.md). -DPG_CRC_ANY makes the stub return any value (still the same value
 * for the same content): "any CRC function".
 */
#include "rg_gate_core.h"
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#if (defined(PG_INIT) + defined(PG_EXPIRE) + defined(PG_APPLY) + defined(PG_CLOSE) + defined(PG_TICK) + \
     defined(PG_OUTPUT) + defined(PG_CODEC) + defined(PG_MOTOR) + defined(PG_CAPS) + defined(PG_WRAP) + \
     defined(PG_SEQ)) != 1
#error "define exactly one of PG_INIT, PG_EXPIRE, PG_APPLY, PG_CLOSE, PG_TICK, PG_OUTPUT, PG_CODEC, PG_MOTOR, PG_CAPS, PG_WRAP, PG_SEQ"
#endif

#ifndef PG_GROUP
#if defined(PG_COVER) && PG_COVER != 0
#define PG_GROUP 999   /* no group: a cover build checks only its COVER assertion */
#else
#define PG_GROUP 0
#endif
#endif
#ifndef PG_COVER
#define PG_COVER 0
#endif
/* PG_GROUP 0: every group; n > 0: group n only; -n: every group but n */
#define G(n) (PG_GROUP == 0 || PG_GROUP == (n) || (PG_GROUP < 0 && PG_GROUP != -(n)))
#define CHECKS (PG_COVER == 0)   /* the harness's own sanity checks: not in cover builds */

uint8_t nondet_u8(void);
uint16_t nondet_u16(void);
uint32_t nondet_u32(void);
uint64_t nondet_u64(void);
int nondet_int(void);
size_t nondet_size(void);
bool nondet_bool(void);
rg_gate_t nondet_gate(void);
rg_gate_cfg_t nondet_cfg(void);
rg_gate_cmd_t nondet_cmd(void);
rg_gate_out_t nondet_out(void);
rg_gate_motor_t nondet_motor(void);

/* ---- RGC1 flag bits (docs/rg-gate.md section 3) ---- */
#define F_HELD  0x0001u
#define F_NODEC 0x0002u
#define F_HFAIL 0x0004u
#define F_SZERO 0x0008u
#define F_RCAP  0x0010u
#define F_ZZERO 0x0020u
#define F_FINAL 0x0040u
#define F_RSVD  0xFF80u   /* bits 7..15 */
#if RG_GATE_F_HELD != F_HELD || RG_GATE_F_NO_DECISION != F_NODEC || RG_GATE_F_HOLD_FAILED != F_HFAIL || \
    RG_GATE_F_SENSOR_ZERO != F_SZERO || RG_GATE_F_RANGE_CAPPED != F_RCAP || RG_GATE_F_ZONE_ZERO != F_ZZERO || \
    RG_GATE_F_FINAL != F_FINAL || RG_GATE_F_RESERVED != F_RSVD
#error "rg_gate_core.h flag bits differ from the RGC1 flags restated here"
#endif
#if RG_GATE_CMD_LEN != 80u || RG_GATE_MOTOR_LEN != 72u
#error "rg_gate_core.h frame sizes differ from RGC1 80 bytes / RGM1 72 bytes"
#endif

enum { OK = RG_GATE_RC_OK, BAD = RG_GATE_RC_BAD_FRAME, CFGMIS = RG_GATE_RC_CFG_MISMATCH, UNSAFE = RG_GATE_RC_UNSAFE_CMD,
       CLOCK = RG_GATE_RC_CLOCK, STALE = RG_GATE_RC_STALE_FRAME, BUSY = RG_GATE_RC_BUSY };
enum { LATCHED = RG_GATE_LATCHED, LIVE = RG_GATE_LIVE };

/* ---- bits and arithmetic without wrap ---- */
static uint32_t fbits(float f) { uint32_t u; memcpy(&u, &f, sizeof u); return u; }
static float bitsf(uint32_t u) { float f; memcpy(&f, &u, sizeof f); return f; }
static float any_float(void) { return bitsf(nondet_u32()); }
static uint64_t umin(uint64_t a, uint64_t b) { return a < b ? a : b; }
static uint32_t sat_inc32(uint32_t x) { return x == UINT32_MAX ? x : x + 1u; }
static uint64_t sat_inc64(uint64_t x) { return x == UINT64_MAX ? x : x + 1u; }
static uint32_t sat_add32(uint32_t x, uint32_t k) { return x > UINT32_MAX - k ? UINT32_MAX : x + k; }
/* t > now + tol, exactly */
static int after(uint64_t t, uint64_t now, uint64_t tol) { return t > now && t - now > tol; }
/* a + v <= b + d, exactly, for any values */
static int sum_le(uint64_t a, uint64_t v, uint64_t b, uint64_t d) {
    if (a >= b) return a - b <= d && v <= d - (a - b);
    return v <= d || v - d <= b - a;
}
static int is_pzero(float f) { return fbits(f) == 0u; }   /* +0.0f exactly */
static int out_pzero(const rg_gate_out_t *o) { return is_pzero(o->v[0]) && is_pzero(o->v[1]) && is_pzero(o->v[2]); }
static int out_nonzero(const rg_gate_out_t *o) { return o->v[0] != 0.0f || o->v[1] != 0.0f || o->v[2] != 0.0f; }

/* ---- little-endian bytes (the RGC1 and RGM1 layouts, sections 3 and 5) ---- */
static uint16_t rd16(const uint8_t *p) { return (uint16_t)((unsigned)p[0] | ((unsigned)p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd64(const uint8_t *p) { return (uint64_t)rd32(p) | ((uint64_t)rd32(p + 4) << 32); }
static int le_is(const uint8_t *p, uint64_t v, int n) {   /* p[0..n-1] hold the low n bytes of v */
    int ok = 1;
    for (int i = 0; i < n; i++) if (p[i] != (uint8_t)((v >> (8 * i)) & 0xFFu)) ok = 0;
    return ok;
}

/* ---- CRC-32 (zlib: reflected polynomial 0xEDB88320, init and final xor ~0), bit by bit ---- */
static uint32_t crc_step_bitwise(uint32_t c, uint8_t b) {
    c ^= b;
    for (int k = 0; k < 8; k++) c = (c & 1u) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
    return c;
}
static uint32_t crc_bitwise(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) c = crc_step_bitwise(c, p[i]);
    return c ^ 0xFFFFFFFFu;
}

#ifdef PG_CRC_STUB
/* The core's rg_gate_crc32 is renamed away in the copy the runner builds; this is the CRC the
 * codec sees: the bitwise CRC-32 above (or, with PG_CRC_ANY, any value), computed once per
 * distinct (length, content) and returned again for the same content. */
#define MEMO 3
static unsigned memo_n;
static size_t memo_len[MEMO];
static uint8_t memo_buf[MEMO][RG_GATE_CMD_LEN];
static uint32_t memo_val[MEMO];
uint32_t rg_gate_crc32(const uint8_t *p, size_t n) {
    if (CHECKS) __CPROVER_assert(n <= RG_GATE_CMD_LEN, "stub: CRC of at most 80 bytes");
    if (n > RG_GATE_CMD_LEN) n = RG_GATE_CMD_LEN;
    for (unsigned k = 0; k < MEMO; k++) {
        if (k >= memo_n || memo_len[k] != n) continue;
        int same = 1;
        for (size_t i = 0; i < n; i++) if (memo_buf[k][i] != p[i]) same = 0;
        if (same) return memo_val[k];
    }
    if (CHECKS) __CPROVER_assert(memo_n < MEMO, "stub: at most 3 distinct CRC inputs");
    __CPROVER_assume(memo_n < MEMO);
    const unsigned k = memo_n;
    memo_n = k + 1u;
    memo_len[k] = n;
    for (size_t i = 0; i < n; i++) memo_buf[k][i] = p[i];
#ifdef PG_CRC_ANY
    memo_val[k] = nondet_u32();
#else
    memo_val[k] = crc_bitwise(p, n);
#endif
    return memo_val[k];
}
static uint32_t ref_crc(const uint8_t *p, size_t n) { return rg_gate_crc32(p, n); }   /* the stub: shared */
#else
static uint32_t ref_crc(const uint8_t *p, size_t n) { return crc_bitwise(p, n); }
#endif

/* ---- the cap test (section 3, UNSAFE_CMD) ---- */
static int spec_caps_real(const rg_gate_cfg_t *c, float vx, float vy, float wz) {
    const double x = vx, y = vy, m = c->vmax_mps;
    return x * x + y * y <= m * m && wz <= c->wmax_radps && -wz <= c->wmax_radps;   /* |wz| <= wmax */
}
#ifdef RG_GATE_PROOF_UF
int __CPROVER_uninterpreted_rg_gate_caps(float vx, float vy, float wz, float vmax, float wmax);
static int spec_caps(const rg_gate_cfg_t *c, float vx, float vy, float wz) {
    return __CPROVER_uninterpreted_rg_gate_caps(vx, vy, wz, c->vmax_mps, c->wmax_radps) != 0;
}
#else
static int spec_caps(const rg_gate_cfg_t *c, float vx, float vy, float wz) { return spec_caps_real(c, vx, vy, wz); }
#endif

/* ---- configuration (section 8, G0) ---- */
static int spec_cap_ok(float v) { return isfinite(v) && v > 0.0f && v <= 100.0f; }
static int spec_cfg_ok(const rg_gate_cfg_t *c) {
    return c->period_us >= 1000u && c->period_us <= 100000u && c->period_ns == (uint64_t)c->period_us * 1000u &&
           c->lease_periods >= 2u && c->lease_periods <= 10u &&
           c->lease_ns == (uint64_t)c->lease_periods * c->period_ns + c->period_ns / 2u &&
           c->unlatch_k >= 1u && c->unlatch_k <= 8u && c->tol_ns <= c->period_ns / 2u &&
           spec_cap_ok(c->vmax_mps) && spec_cap_ok(c->wmax_radps) &&
           c->hold_ns >= 1000000u && c->hold_ns <= 60000000000u &&
           c->lease_ns + c->period_ns <= c->watchdog_ns && c->spec_tag != 0u;
}

/* every field nondeterministic, padding included: the state byte any u8, times any u64 (now_hw
 * too, unrelated to latch_ns, writer_last_ok_ns or now), the stored command any binary32 bit
 * pattern, counters any value */
static void any_gate_state(rg_gate_t *s) { *s = nondet_gate(); }
/* the time a latch of a call at now is dated: hw = max(now_hw before the call, now) */
static uint64_t spec_hw(const rg_gate_t *s0, uint64_t now) { return s0->now_hw > now ? s0->now_hw : now; }

static void any_cfg(rg_gate_cfg_t *c) {
#ifdef PG_DEMO_CFG
    memset(c, 0, sizeof *c);
    c->period_us = 10000u; c->lease_periods = 2u; c->unlatch_k = 2u; c->spec_tag = 0x55b53048u;
    c->period_ns = 10000000u; c->lease_ns = 25000000u; c->tol_ns = 1000000u; c->hold_ns = 150000000u;
    c->watchdog_ns = 50000000u; c->vmax_mps = 1.5f + 1e-4f; c->wmax_radps = 1.5f + 1e-4f;
    if (CHECKS) __CPROVER_assert(rg_gate_cfg_validate(c) == 0, "harness: the demo configuration is valid");
#else
    *c = nondet_cfg();
#endif
    __CPROVER_assume(rg_gate_cfg_validate(c) == 0);
}

/* ---- frames (sections 3 and 4) ---- */
static int spec_rules(const rg_gate_cmd_t *f) {
    const unsigned fl = f->flags;
    const int held = (fl & F_HELD) != 0u, nodec = (fl & F_NODEC) != 0u, hfail = (fl & F_HFAIL) != 0u;
    const int sz = (fl & F_SZERO) != 0u, rcap = (fl & F_RCAP) != 0u, zz = (fl & F_ZZERO) != 0u, fin = (fl & F_FINAL) != 0u;
    const int nonzero = f->vx != 0.0f || f->vy != 0.0f || f->wz != 0.0f;   /* NaN counts as non-zero */
    if ((fl & F_RSVD) != 0u) return 0;                   /* bits 7..15 are 0 */
    if (held + nodec + hfail != 1) return 0;             /* exactly one class */
    if (nodec != (f->t_decided_ns == 0u)) return 0;      /* NO_DECISION <=> t_decided == 0 */
    if (nodec && f->t_prop_ns != 0u) return 0;           /* NO_DECISION => t_prop == 0 */
    if ((sz || rcap || zz) && !held) return 0;           /* each range bit implies HELD */
    if (sz + rcap + zz > 1) return 0;                    /* at most one range bit */
    if (fin && (held || sz || rcap || zz)) return 0;     /* FINAL => not HELD, no range bit */
    if (nonzero && (!held || sz || zz || fin)) return 0; /* non-zero => HELD, no SENSOR_ZERO/ZONE_ZERO/FINAL */
    if (f->cycle == 0u) return 0;                        /* the release index starts at 1 */
    return 1;
}
static int spec_values(const rg_gate_cfg_t *c, const rg_gate_cmd_t *f) {
    if (!isfinite(f->vx) || !isfinite(f->vy) || !isfinite(f->wz)) return 0;
    if (!spec_caps(c, f->vx, f->vy, f->wz)) return 0;
    if ((f->flags & F_HELD) != 0u) {
        if (!(f->t_prop_ns != 0u && f->t_prop_ns <= f->t_decided_ns && f->t_prop_ns <= f->t_cycle_ns)) return 0;
        if (f->t_cycle_ns - f->t_prop_ns > c->hold_ns) return 0;
    }
    return 1;
}
/* The frame checks of section 3 in order; the first failing class. */
static int spec_check(const rg_gate_cfg_t *c, const rg_gate_cmd_t *f, uint64_t now) {
    if (!spec_rules(f)) return BAD;
    if (f->period_us != c->period_us || f->spec_tag != c->spec_tag || f->spec_tag == 0u) return CFGMIS;
    if (!spec_values(c, f)) return UNSAFE;
    if (after(f->t_cycle_ns, now, c->tol_ns) || after(f->t_decided_ns, now, c->tol_ns)) return CLOCK;
    if (now > f->t_cycle_ns && now - f->t_cycle_ns > c->lease_ns) return STALE;
    return OK;
}
static uint8_t spec_latch_of(int rc) {
    switch (rc) {
    case CFGMIS: return RG_GATE_LATCH_CFG_MISMATCH;
    case UNSAFE: return RG_GATE_LATCH_UNSAFE_CMD;
    case CLOCK: return RG_GATE_LATCH_CLOCK;
    case STALE: return RG_GATE_LATCH_STALE_FRAME;
    default: return RG_GATE_LATCH_BAD_FRAME;
    }
}
static int any_nonzero(const rg_gate_cmd_t *f) { return f->vx != 0.0f || f->vy != 0.0f || f->wz != 0.0f; }

/* ---- the state machine and the output (sections 4 and 5) ---- */
static int spec_lapsed(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now) {
    return s->have_frame == 0u || now < s->refresh_ns || now - s->refresh_ns > c->lease_ns;
}
static int spec_lease_ok(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now) {   /* the G1 predicate */
    return s->have_frame != 0u && s->refresh_ns <= now && now - s->refresh_ns <= c->lease_ns;
}
static int spec_alive(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now) {
    return s->writer_last_ok_ns != 0u && now >= s->writer_last_ok_ns && now - s->writer_last_ok_ns <= c->lease_ns;
}
static int spec_inv(const rg_gate_t *s) { return s->state != LIVE || (s->have_frame != 0u && s->writer != 0u); }
static int spec_out_reason(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now) {
    if (s->state != LIVE) return RG_GATE_OUT_LATCHED;
    if (spec_lapsed(s, c, now)) return RG_GATE_OUT_LEASE;
    if ((s->cmd_flags & F_HELD) == 0u) return RG_GATE_OUT_ZERO_CMD;
    if (now < s->cmd_t_prop || now - s->cmd_t_prop > c->hold_ns) return RG_GATE_OUT_HOLD;
    const float x = bitsf(s->cmd[0]), y = bitsf(s->cmd[1]), w = bitsf(s->cmd[2]);
    if (!isfinite(x) || !isfinite(y) || !isfinite(w) || !spec_caps(c, x, y, w)) return RG_GATE_OUT_INVALID;
    return RG_GATE_OUT_PASS;
}

typedef struct {
    rg_gate_t s;                  /* expected state; the counters are not modelled (same_modelled) */
    int rc, n_latch, accepted, bound, takeover, unlatched;
    uint8_t latch[4];
} model_t;

/* the first step of every entry point (time rule): now_hw = max(now_hw, now) */
static void m_begin(model_t *m, const rg_gate_t *s0, uint64_t now) {
    m->s = *s0;
    m->s.now_hw = spec_hw(s0, now);
    m->rc = OK; m->n_latch = 0; m->accepted = 0; m->bound = 0; m->takeover = 0; m->unlatched = 0;
    m->latch[0] = m->latch[1] = m->latch[2] = m->latch[3] = 0;
}
/* a latch is dated at now_hw (raised by m_begin) */
static void m_latch(model_t *m, uint8_t r) {
    m->s.state = LATCHED; m->s.latch_reason = r; m->s.latch_ns = m->s.now_hw; m->s.fresh = 0; m->s.have_frame = 0;
    if (m->n_latch < 4) m->latch[m->n_latch] = r;
    m->n_latch++;
}
/* EXPIRE: the next step of every entry point, judged at now itself; a LATCHED gate without a
 * frame is not re-latched */
static void m_expire(model_t *m, const rg_gate_cfg_t *c, uint64_t now) {
    if (m->s.state == LIVE && m->s.have_frame == 0u) m_latch(m, RG_GATE_LATCH_LEASE);
    else if (m->s.have_frame != 0u && spec_lapsed(&m->s, c, now))
        m_latch(m, now < m->s.refresh_ns ? RG_GATE_LATCH_CLOCK : RG_GATE_LATCH_LEASE);
}
static void m_apply(model_t *m, const rg_gate_t *s0, const rg_gate_cfg_t *c, uint32_t id, int drc,
                    const rg_gate_cmd_t *f, uint64_t now) {
    m_begin(m, s0, now);
    m_expire(m, c, now);
    const int rc = drc == OK ? spec_check(c, f, now) : BAD;
    if (m->s.writer == 0u || id != m->s.writer) {          /* not from the bound writer */
        if (rc != OK) { m->rc = rc; return; }
        if (id == 0u) { m->rc = BUSY; return; }
        if (m->s.writer != 0u && spec_alive(&m->s, c, now)) { m->rc = BUSY; return; }
        if (m->s.writer != 0u) { m_latch(m, RG_GATE_LATCH_TAKEOVER); m->takeover = 1; }
        m->s.writer = id; m->s.last_cycle = 0; m->s.last_t_cycle = 0; m->s.final_seen = 0; m->s.last_counted_t_dec = 0;
        m->s.writer_epoch = sat_inc32(m->s.writer_epoch);
        m->bound = 1;
    } else if (rc != OK) {
        m_latch(m, spec_latch_of(rc)); m->rc = rc; return;
    }
    if (!(f->cycle > m->s.last_cycle && f->t_cycle_ns >= m->s.last_t_cycle)) {
        m_latch(m, RG_GATE_LATCH_STALE_FRAME); m->rc = STALE; return;
    }
    m->accepted = 1; m->rc = OK;
    m->s.cmd[0] = fbits(f->vx); m->s.cmd[1] = fbits(f->vy); m->s.cmd[2] = fbits(f->wz);
    m->s.cmd_flags = f->flags; m->s.cmd_t_prop = f->t_prop_ns; m->s.cmd_t_decided = f->t_decided_ns;
    m->s.cmd_cycle = f->cycle; m->s.dec_seq = f->dec_seq; m->s.range_bits = fbits(f->range_m);
    m->s.range_age = f->range_age; m->s.guard_misses = f->ctl_misses;
    m->s.refresh_ns = umin(f->t_cycle_ns, now);
    m->s.last_cycle = f->cycle; m->s.last_t_cycle = f->t_cycle_ns;
    m->s.writer_last_ok_ns = now; m->s.accept_tick = m->s.ticks; m->s.have_frame = 1;
    if ((f->flags & F_FINAL) != 0u) {
        m->s.final_seen = 1;
        m_latch(m, RG_GATE_LATCH_FINAL);
    } else if (m->s.state != LIVE && (f->flags & F_HELD) != 0u &&
               f->t_decided_ns > m->s.latch_ns && f->t_decided_ns > m->s.last_counted_t_dec) {
        m->s.fresh = m->s.fresh == 255u ? (uint8_t)255u : (uint8_t)(m->s.fresh + 1u);
        m->s.last_counted_t_dec = f->t_decided_ns;
        if (m->s.fresh >= c->unlatch_k) { m->s.state = LIVE; m->s.latch_reason = RG_GATE_LATCH_NONE; m->unlatched = 1; }
    }
}
static void m_close(model_t *m, const rg_gate_t *s0, const rg_gate_cfg_t *c, uint32_t id, uint64_t now) {
    m_begin(m, s0, now);
    m_expire(m, c, now);
    if (m->s.writer != 0u && id == m->s.writer) {
        m_latch(m, m->s.final_seen != 0u ? RG_GATE_LATCH_CLOSE_CLEAN : RG_GATE_LATCH_CLOSE_ABRUPT);
        m->s.writer = 0; m->s.writer_last_ok_ns = 0;
    }
}

/* every field that a restated transition defines (not the counters, not the diagnostics) */
static int same_modelled(const rg_gate_t *a, const rg_gate_t *b) {
    return a->state == b->state && a->latch_reason == b->latch_reason && a->have_frame == b->have_frame &&
           a->fresh == b->fresh && a->latch_ns == b->latch_ns && a->now_hw == b->now_hw &&
           a->cmd[0] == b->cmd[0] && a->cmd[1] == b->cmd[1] && a->cmd[2] == b->cmd[2] && a->cmd_flags == b->cmd_flags &&
           a->range_age == b->range_age && a->dec_seq == b->dec_seq && a->range_bits == b->range_bits &&
           a->guard_misses == b->guard_misses && a->cmd_t_prop == b->cmd_t_prop &&
           a->cmd_t_decided == b->cmd_t_decided && a->cmd_cycle == b->cmd_cycle && a->refresh_ns == b->refresh_ns &&
           a->accept_tick == b->accept_tick && a->writer == b->writer && a->writer_epoch == b->writer_epoch &&
           a->writer_last_ok_ns == b->writer_last_ok_ns && a->last_cycle == b->last_cycle &&
           a->last_t_cycle == b->last_t_cycle && a->final_seen == b->final_seen &&
           a->last_counted_t_dec == b->last_counted_t_dec && a->boot_epoch == b->boot_epoch && a->ticks == b->ticks;
}
/* the diagnostic state (not counters): only an accepted frame may change it */
static int same_diag(const rg_gate_t *a, const rg_gate_t *b) {
    int same = a->hold_on == b->hold_on && a->hold_t_dec == b->hold_t_dec && a->hold_start_cycle == b->hold_start_cycle &&
               a->lag_min_ns == b->lag_min_ns && a->lag_max_ns == b->lag_max_ns && a->react_max == b->react_max &&
               a->hold_cycles_max == b->hold_cycles_max;
    for (int i = 0; i < (int)RG_GATE_K_MAX; i++) if (a->fresh_seq[i] != b->fresh_seq[i]) same = 0;
    return same;
}
static int same_counters(const rg_gate_t *a, const rg_gate_t *b) {
    int same = a->accepted == b->accepted && a->refused_bad == b->refused_bad && a->refused_cfg == b->refused_cfg &&
               a->refused_unsafe == b->refused_unsafe && a->refused_clock == b->refused_clock &&
               a->refused_stale == b->refused_stale && a->refused_order == b->refused_order &&
               a->foreign == b->foreign && a->foreign_bad == b->foreign_bad && a->bad_open_id == b->bad_open_id &&
               a->takeovers == b->takeovers && a->closes == b->closes && a->closes_other == b->closes_other &&
               a->latches_total == b->latches_total && a->unlatches == b->unlatches &&
               a->fresh_ignored_old == b->fresh_ignored_old && a->clock_future == b->clock_future && a->holds == b->holds;
    for (int i = 0; i < RG_GATE_LATCH_N; i++) if (a->latches[i] != b->latches[i]) same = 0;
    for (int i = 0; i < RG_GATE_REACT_BINS; i++) if (a->react[i] != b->react[i]) same = 0;
    return same;
}

static int spec_inv_time(const rg_gate_t *s) { return s->latch_ns <= s->now_hw && s->writer_last_ok_ns <= s->now_hw; }
/* G1 and G2 after an entry point, INV and TIME */
static void check_after(const rg_gate_t *s0, const rg_gate_t *s1, const rg_gate_cfg_t *c, uint64_t now,
                        const rg_gate_out_t *oa) {
    if (s1->state == LIVE)
        __CPROVER_assert(spec_lease_ok(s1, c, now), "G1: LIVE after the call => have_frame, refresh <= now, now - refresh <= L");
    if (s1->state != LIVE)
        __CPROVER_assert(oa->reason == RG_GATE_OUT_LATCHED && out_pzero(oa) && oa->valid_for_ns == 0u,
                         "G2: LATCHED after the call => output +0.0f, +0.0f, +0.0f, reason LATCHED, valid_for 0");
    __CPROVER_assert(!spec_inv(s0) || spec_inv(s1), "INV: LIVE => have_frame && writer != 0 is preserved");
    __CPROVER_assert(!spec_inv_time(s0) || spec_inv_time(s1), "INV: latch_ns <= now_hw and writer_last_ok_ns <= now_hw are preserved");
    __CPROVER_assert(s1->now_hw == spec_hw(s0, now), "TIME: the call raised now_hw to max(now_hw, now), never lowered it");
}
/* the event and the zero edge (GS), against a model */
static void check_event(const rg_gate_event_t *ev, const model_t *m, const rg_gate_t *s0, const rg_gate_t *s1,
                        const rg_gate_out_t *ob, const rg_gate_out_t *oa) {
    int latches_same = ev->n_latch == m->n_latch;
    for (int i = 0; i < 4; i++) if (i < m->n_latch && ev->latch[i] != m->latch[i]) latches_same = 0;
    __CPROVER_assert(latches_same, "GS: the event lists the latches of the call, in order");
    __CPROVER_assert(ev->prev_writer == s0->writer && ev->writer == s1->writer, "GS: event prev_writer/writer");
    __CPROVER_assert(ev->accepted == m->accepted && ev->bound == m->bound && ev->takeover == m->takeover &&
                     ev->unlatched == m->unlatched, "GS: event accepted/bound/takeover/unlatched");
    __CPROVER_assert(ev->zero_edge == (out_nonzero(ob) && !out_nonzero(oa)),
                     "GS: zero_edge iff the output at now went from numerically non-zero to zero");
    __CPROVER_assert(s1->latches_total == sat_add32(s0->latches_total, (uint32_t)m->n_latch),
                     "GS: latches_total counts every latch (saturating)");
}

/* ======================================================================================== */
#if defined(PG_INIT)
static void check_cfg(void) {
    const rg_gate_cfg_t c = nondet_cfg();
    const int r = rg_gate_cfg_validate(&c);
    __CPROVER_assert((r == 0) == spec_cfg_ok(&c), "G0: rg_gate_cfg_validate == 0 iff the restated configuration rules hold");
    __CPROVER_assert(r <= 0, "G0: rg_gate_cfg_validate returns 0 or a negative code");
    __CPROVER_assert(rg_gate_cfg_validate(NULL) < 0, "G0: a NULL configuration is refused");

    const uint32_t p_us = nondet_u32(), lp = nondet_u32(), k = nondet_u32(), tag = nondet_u32();
    const float vmax = any_float(), wmax = any_float();
    const uint64_t hold = nondet_u64(), w = nondet_u64();
    rg_gate_cfg_t d;
    memset(&d, 0xA5, sizeof d);
    const int ri = rg_gate_cfg_init(&d, p_us, lp, k, vmax, wmax, hold, w, tag);
    const uint64_t p = (uint64_t)p_us * 1000u;
    __CPROVER_assert(d.period_us == p_us && d.lease_periods == lp && d.unlatch_k == k && d.spec_tag == tag &&
                     d.hold_ns == hold && d.watchdog_ns == w && fbits(d.vmax_mps) == fbits(vmax) &&
                     fbits(d.wmax_radps) == fbits(wmax), "G0: cfg_init stores its arguments");
    __CPROVER_assert(d.period_ns == p && d.tol_ns == umin(1000000u, p / 2u), "G0: cfg_init derives P = period_us * 1000 and tol = min(1 ms, P/2)");
    if (lp <= 10u) __CPROVER_assert(d.lease_ns == (uint64_t)lp * p + p / 2u, "G0: cfg_init derives L = n*P + P/2");
    const int init_ok = p_us >= 1000u && p_us <= 100000u && lp >= 2u && lp <= 10u && k >= 1u && k <= 8u &&
                        spec_cap_ok(vmax) && spec_cap_ok(wmax) && hold >= 1000000u && hold <= 60000000000u &&
                        (uint64_t)lp * p + p / 2u + p <= w && tag != 0u;
    __CPROVER_assert((ri == 0) == init_ok && ri <= 0, "G0: cfg_init returns 0 iff the rules hold for its arguments, else negative");
}

static void check_init(uint64_t now) {
    rg_gate_t s;
    memset(&s, 0xA5, sizeof s);
    rg_gate_init(&s, now);
    rg_gate_t want;
    memset(&want, 0, sizeof want);
    want.state = LATCHED; want.latch_reason = RG_GATE_LATCH_START; want.latch_ns = now; want.now_hw = now;
    want.latches[RG_GATE_LATCH_START] = 1; want.latches_total = 1;
    want.boot_epoch = s.boot_epoch;   /* checked below */
    __CPROVER_assert(same_modelled(&s, &want) && same_diag(&s, &want) && same_counters(&s, &want),
                     "INIT: exactly LATCHED(START) at now (latch_ns = now_hw = now), latches[START] = latches_total = 1, every other field 0");
    /* boot_epoch = (floor(now / 1e6) mod 2^32) | 1. Only "odd, never 0" is proven here: restating the
     * value needs a second 64-bit division (two dividers proven equal: not finished in 300 s), and
     * bounding the masked quotient instead did not finish in 900 s (2026-11-30). The value is checked
     * by qnx/tests/gate_test.c S1 (ms | 1) and S10 (the mask at UINT64_MAX). */
    __CPROVER_assert((s.boot_epoch & 1u) == 1u, "INIT: boot_epoch is odd (never 0)");
    __CPROVER_assert(s.state != LIVE, "G5 init: not LIVE");
    rg_gate_cfg_t c;
    any_cfg(&c);
    const uint64_t later = nondet_u64();
    rg_gate_out_t o;
    memset(&o, 0xA5, sizeof o);
    rg_gate_output(&s, &c, later, &o);
    __CPROVER_assert(o.reason == RG_GATE_OUT_LATCHED && out_pzero(&o) && o.valid_for_ns == 0u,
                     "G2 init: the output is +0.0f (LATCHED) at any time, for any valid cfg");
}

static int hexv(uint8_t ch) {
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    return -1;
}
static void check_spec_tag(void) {
    const size_t n = nondet_size();             /* a C string in an object of exactly n bytes */
    __CPROVER_assume(n >= 1u && n <= 66u);
    uint8_t *str = malloc(n);
    __CPROVER_assume(str != NULL);
    for (size_t i = 0; i < 66u; i++) if (i < n) str[i] = nondet_u8();
    __CPROVER_assume(str[n - 1u] == 0u);
    const uint32_t tag = rg_gate_spec_tag((const char *)str);
    int len = -1;                               /* the C string length */
    for (int i = 65; i >= 0; i--) if ((size_t)i < n && str[i] == 0u) len = i;
    int all_hex = len == 64;
    uint32_t want = 0;
    for (int i = 0; i < 64; i++) {
        if (i >= len) break;
        const int v = hexv(str[i]);
        if (v < 0) all_hex = 0;
        else if (i < 8) want = (want << 4) | (uint32_t)v;
    }
    __CPROVER_assert(tag == (all_hex ? want : 0u), "G0 spec_tag: 64 hex digits then NUL -> the first 8 as a number, else 0");
    __CPROVER_assert(rg_gate_spec_tag(NULL) == 0u, "G0 spec_tag: NULL -> 0");
    free(str);
}

int main(void) {
    if (G(1)) check_cfg();
    if (G(2)) check_init(nondet_u64());
    if (G(3)) check_spec_tag();
#if PG_COVER != 0
#error "PG_INIT has no cover"
#endif
    return 0;
}

/* ======================================================================================== */
#elif defined(PG_OUTPUT)
static void check_output(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now) {
    rg_gate_out_t o;
    memset(&o, 0xA5, sizeof o);
    rg_gate_output(s, c, now, &o);
    const int pass = o.reason == RG_GATE_OUT_PASS;
    if (G(1)) {
        if (pass) __CPROVER_assert(s->state == LIVE && spec_lease_ok(s, c, now),
                                   "G1 output: PASS => LIVE, have_frame, refresh <= now, now - refresh <= L");
        if (s->state != LIVE) __CPROVER_assert(o.reason == RG_GATE_OUT_LATCHED && out_pzero(&o) && o.valid_for_ns == 0u,
                                               "G2 output: state != LIVE => reason LATCHED, +0.0f, +0.0f, +0.0f, valid_for 0");
        if (pass) __CPROVER_assert((s->cmd_flags & F_HELD) != 0u && s->cmd_t_prop <= now && now - s->cmd_t_prop <= c->hold_ns,
                                   "G4 output: PASS => HELD, t_prop <= now, now - t_prop <= A");
    }
    if (G(3)) {
        for (int i = 0; i < 3; i++)
            __CPROVER_assert(fbits(o.v[i]) == 0u || fbits(o.v[i]) == s->cmd[i], "G3 output: each component is +0.0f or the stored bits");
        if (pass) __CPROVER_assert(fbits(o.v[0]) == s->cmd[0] && fbits(o.v[1]) == s->cmd[1] && fbits(o.v[2]) == s->cmd[2],
                                   "G3 output: PASS => bit-identical to the stored command (-0.0f, subnormals included)");
        if (!pass) __CPROVER_assert(out_pzero(&o) && o.valid_for_ns == 0u, "G3 output: not PASS => +0.0f, +0.0f, +0.0f and valid_for 0");
        if (pass) __CPROVER_assert(isfinite(o.v[0]) && isfinite(o.v[1]) && isfinite(o.v[2]), "G3 output: PASS => every component finite");
        if (pass) __CPROVER_assert(spec_caps(c, o.v[0], o.v[1], o.v[2]), "G3 output: PASS => within the speed and yaw caps");
        if (pass) __CPROVER_assert(sum_le(now, o.valid_for_ns, s->refresh_ns, c->lease_ns) &&
                                   sum_le(now, o.valid_for_ns, s->cmd_t_prop, c->hold_ns),
                                   "G3 output: PASS => now + valid_for <= refresh + L and now + valid_for <= t_prop + A");
        __CPROVER_assert((rg_gate_nonzero(&o) != 0) == out_nonzero(&o), "G3 output: rg_gate_nonzero == any component numerically != 0");
    }
    if (G(10)) {
        __CPROVER_assert(o.reason == spec_out_reason(s, c, now), "GS output: reason = the restated first-match order of the output");
        if (pass && s->refresh_ns <= now && now - s->refresh_ns <= c->lease_ns && s->cmd_t_prop <= now && now - s->cmd_t_prop <= c->hold_ns)
            __CPROVER_assert(o.valid_for_ns == umin(c->lease_ns - (now - s->refresh_ns), c->hold_ns - (now - s->cmd_t_prop)),
                             "GS output: PASS => valid_for = min(refresh + L, t_prop + A) - now");
    }
#if PG_COVER == 1
    __CPROVER_assert(!(pass && out_nonzero(&o) && s->refresh_ns <= now && now - s->refresh_ns == c->lease_ns),
                     "COVER: G1t a non-zero PASS at exactly now - refresh == L");
#elif PG_COVER == 4
    __CPROVER_assert(!(pass && out_nonzero(&o) && s->cmd_t_prop <= now && now - s->cmd_t_prop == c->hold_ns),
                     "COVER: G4t a non-zero PASS at exactly now - t_prop == A");
#elif PG_COVER != 0
#error "PG_OUTPUT covers: 1 (G1t), 4 (G4t)"
#endif
}
int main(void) {
    rg_gate_t s;
    any_gate_state(&s);
    rg_gate_cfg_t c;
    any_cfg(&c);
    check_output(&s, &c, nondet_u64());
    return 0;
}

/* ======================================================================================== */
#elif defined(PG_APPLY)
static void check_apply(const rg_gate_t *s0, const rg_gate_cfg_t *c, uint32_t id, int drc, const rg_gate_cmd_t *f,
                        uint64_t now) {
    rg_gate_t s1 = *s0;
    rg_gate_event_t ev;
    memset(&ev, 0xA5, sizeof ev);
    const int rc = rg_gate_apply(&s1, c, id, drc, f, now, &ev);
    const int accepted = rc == OK;
    const int bound0 = s0->writer != 0u && id == s0->writer;   /* EXPIRE never changes the writer */
    const int held = (f->flags & F_HELD) != 0u, fin = (f->flags & F_FINAL) != 0u;
    const int rebound = s1.writer != s0->writer;               /* this call bound a (new) writer */
    const uint64_t hw = spec_hw(s0, now);                      /* the time of every latch of this call */
    rg_gate_out_t oa;
    memset(&oa, 0xA5, sizeof oa);
    if (G(1) || G(10) || PG_COVER == 2) rg_gate_output(&s1, c, now, &oa);

    if (G(1)) {
        check_after(s0, &s1, c, now, &oa);
        if (accepted && held)
            __CPROVER_assert(f->t_prop_ns != 0u && f->t_prop_ns <= f->t_cycle_ns && f->t_prop_ns <= f->t_decided_ns &&
                             f->t_cycle_ns - f->t_prop_ns <= c->hold_ns,
                             "G4 apply: an accepted HELD frame has 0 < t_prop <= min(t_cycle, t_decided), t_cycle - t_prop <= A");
        if (accepted)
            __CPROVER_assert(s1.cmd[0] == fbits(f->vx) && s1.cmd[1] == fbits(f->vy) && s1.cmd[2] == fbits(f->wz) &&
                             s1.cmd_flags == f->flags && s1.cmd_t_prop == f->t_prop_ns && s1.cmd_t_decided == f->t_decided_ns,
                             "G4 apply: an accepted frame is stored bit for bit (command, flags, t_prop, t_decided)");
        if (accepted)
            __CPROVER_assert(isfinite(f->vx) && isfinite(f->vy) && isfinite(f->wz), "G4 apply: an accepted command is finite");
        if (accepted)
            __CPROVER_assert(!any_nonzero(f) || (held && (f->flags & (F_SZERO | F_ZZERO | F_FINAL)) == 0u),
                             "G4 apply: an accepted non-zero command is HELD without SENSOR_ZERO, ZONE_ZERO, FINAL (flag rules)");
    }
    if (G(5)) {
        const uint64_t prior = rebound ? 0u : s0->last_counted_t_dec;   /* a bind resets the count */
        if (s1.state == LIVE && (s0->state != LIVE || ev.n_latch != 0u))
            __CPROVER_assert(accepted && held && !fin && id != 0u && s1.writer == id && f->t_decided_ns > s1.latch_ns &&
                             f->t_decided_ns > prior && s1.last_counted_t_dec == f->t_decided_ns && s1.fresh >= c->unlatch_k,
                             "G5 apply: LATCHED -> LIVE only on an accepted HELD frame of the bound writer, t_decided > latch_ns and > the last counted, fresh >= K");
        __CPROVER_assert((int)s1.fresh <= (int)s0->fresh + 1, "G5 apply: fresh grows by at most 1 per call");
    }
    if (G(6)) {
        if (bound0 && !accepted) {
            __CPROVER_assert(rc >= BAD && rc <= STALE, "G6 apply: a refusal of the bound writer is one of the five classes");
            __CPROVER_assert(s1.state == LATCHED && s1.fresh == 0u && s1.have_frame == 0u && s1.latch_ns == hw,
                             "G6 apply: a refused frame of the bound writer latches: LATCHED, fresh 0, have_frame 0, latch_ns = max(now_hw, now)");
            __CPROVER_assert(s1.latch_reason == spec_latch_of(rc) && s1.writer == s0->writer,
                             "G6 apply: ... with the latch reason of its class, and the writer stays bound");
        }
        if (!bound0 && !accepted) {
            model_t m;
            m_begin(&m, s0, now);
            m_expire(&m, c, now);
            __CPROVER_assert(same_modelled(&m.s, &s1) && same_diag(s0, &s1),
                             "G6 apply: a refused or BUSY frame of any other open_id changes nothing but counters (after the now_hw raise and EXPIRE)");
        }
        if (s0->writer != 0u && id != s0->writer && accepted) {   /* a takeover */
            const int counted = !fin && held && f->t_decided_ns > hw;
            __CPROVER_assert(!spec_alive(s0, c, now), "G6 apply: a takeover only once the bound writer is not alive (lease lapsed)");
            __CPROVER_assert(s1.writer == id && s1.latch_ns == hw && s1.fresh == (counted ? 1u : 0u) &&
                             s1.have_frame == (fin ? 0u : 1u),
                             "G6 apply: a takeover latches at max(now_hw, now) (fresh 0, have_frame 0), then its frame is accepted and counts at most once");
            __CPROVER_assert(s1.state == ((counted && c->unlatch_k == 1u) ? LIVE : LATCHED) &&
                             s1.latch_reason == (fin ? RG_GATE_LATCH_FINAL : (s1.state == LIVE ? RG_GATE_LATCH_NONE : RG_GATE_LATCH_TAKEOVER)),
                             "G6 apply: after a takeover the gate is LATCHED(TAKEOVER) unless K = 1 and the frame itself counts");
            __CPROVER_assert(s1.last_cycle == f->cycle && s1.last_t_cycle == f->t_cycle_ns &&
                             s1.last_counted_t_dec == (counted ? f->t_decided_ns : 0u) && s1.final_seen == (fin ? 1u : 0u),
                             "G6 apply: a takeover resets the order state for the new writer");
        }
        if (accepted && fin)
            __CPROVER_assert(s1.state == LATCHED && s1.fresh == 0u && s1.have_frame == 0u && s1.latch_ns == hw &&
                             s1.latch_reason == RG_GATE_LATCH_FINAL && s1.final_seen != 0u,
                             "G6 apply: an accepted FINAL frame latches FINAL at max(now_hw, now)");
        if (id == 0u) __CPROVER_assert(!accepted && s1.writer == s0->writer, "G6 apply: open_id 0 is never accepted and never binds");
    }
    if (G(8)) {
        if (s0->have_frame != 0u && now < s0->refresh_ns)
            __CPROVER_assert(ev.n_latch >= 1u && ev.latch[0] == RG_GATE_LATCH_CLOCK && s1.latch_ns == hw &&
                             (s1.state != LIVE || (accepted && s1.refresh_ns <= now)),
                             "G8 apply: now < refresh fails closed: CLOCK latch at max(now_hw, now); LIVE again only on a new frame, refresh <= now");
        if (accepted && !rebound)
            __CPROVER_assert(f->cycle > s0->last_cycle && f->t_cycle_ns >= s0->last_t_cycle,
                             "G8 apply: an accepted frame of the same writer has cycle > last_cycle and t_cycle >= last_t_cycle");
        if (now > f->t_cycle_ns && now - f->t_cycle_ns > c->lease_ns)
            __CPROVER_assert(!accepted, "G8 apply: a frame with now - t_cycle > L is never accepted");
        if (accepted)
            __CPROVER_assert(!after(f->t_cycle_ns, now, c->tol_ns) && !after(f->t_decided_ns, now, c->tol_ns),
                             "G8 apply: an accepted frame has t_cycle <= now + tol and t_decided <= now + tol");
        if (accepted)
            __CPROVER_assert(s1.refresh_ns == umin(f->t_cycle_ns, now) && s1.writer_last_ok_ns == now &&
                             s1.last_cycle == f->cycle && s1.last_t_cycle == f->t_cycle_ns,
                             "G8 apply: accepting sets refresh = min(t_cycle, now), writer_last_ok = now, last_cycle, last_t_cycle");
        if (!accepted)
            __CPROVER_assert(s1.refresh_ns == s0->refresh_ns && s1.writer_last_ok_ns == s0->writer_last_ok_ns,
                             "G8 apply: only an accepted frame refreshes the lease");
    }
    if (G(81)) {
        const int valid = drc == OK && spec_check(c, f, now) == OK;
        const int newcomer = id != 0u && id != s0->writer;
        if (valid && newcomer && (s0->writer == 0u || !spec_alive(s0, c, now)))
            __CPROVER_assert(accepted && s1.writer == id && s1.last_cycle == f->cycle,
                             "G8 apply: bind/takeover resets the order: a valid frame of a new writer is accepted whatever last_cycle/last_t_cycle");
        if (valid && newcomer && s0->writer != 0u && spec_alive(s0, c, now))
            __CPROVER_assert(rc == BUSY, "G6 apply: a valid frame of another open_id while the bound writer is alive gets EBUSY");
        if (accepted) __CPROVER_assert(valid, "G8 apply: an accepted frame passed every restated frame check");
    }
    if (G(10)) {
        model_t m;
        m_apply(&m, s0, c, id, drc, f, now);
        __CPROVER_assert(rc == m.rc, "GS apply: return code = the restated transition");
        __CPROVER_assert(same_modelled(&m.s, &s1), "GS apply: every non-counter field = the restated transition");
        rg_gate_out_t ob;
        memset(&ob, 0xA5, sizeof ob);
        rg_gate_output(s0, c, now, &ob);
        check_event(&ev, &m, s0, &s1, &ob, &oa);
    }
#if PG_COVER == 2
    __CPROVER_assert(!(accepted && s1.state == LIVE && oa.reason == RG_GATE_OUT_PASS && out_nonzero(&oa)),
                     "COVER: G2c an accepted frame leaves the gate LIVE with a non-zero PASS");
#elif PG_COVER == 5
    __CPROVER_assert(!(s0->state != LIVE && s1.state == LIVE), "COVER: G5c LATCHED -> LIVE in apply");
#elif PG_COVER == 6
    __CPROVER_assert(!(accepted && s0->writer != 0u && s1.writer != s0->writer),
                     "COVER: G6c a takeover (a frame of a new open_id accepted while another was bound)");
#elif PG_COVER != 0
#error "PG_APPLY covers: 2 (G2c), 5 (G5c), 6 (G6c)"
#endif
}
int main(void) {
    rg_gate_t s;
    any_gate_state(&s);
    rg_gate_cfg_t c;
    any_cfg(&c);
    const uint64_t now = nondet_u64();
    const uint32_t id = nondet_u32();
    const int drc = nondet_int();
    const rg_gate_cmd_t f = nondet_cmd();
    check_apply(&s, &c, id, drc, &f, now);
    return 0;
}

/* ======================================================================================== */
#elif defined(PG_CLOSE) || defined(PG_TICK) || defined(PG_EXPIRE)
#if PG_COVER != 0
#error "PG_CLOSE, PG_TICK and PG_EXPIRE have no cover"
#endif
/* kind: 0 close, 1 tick, 2 expire (status read), 3 stop */
static void check_entry(int kind, const rg_gate_t *s0, const rg_gate_cfg_t *c, uint32_t id, uint64_t now) {
    rg_gate_t s1 = *s0;
    rg_gate_event_t ev;
    memset(&ev, 0xA5, sizeof ev);
    model_t m;
    if (kind == 0) {
        rg_gate_on_close(&s1, c, id, now, &ev);
        m_close(&m, s0, c, id, now);
    } else {
        if (kind == 1) rg_gate_tick(&s1, c, now, &ev);
        else if (kind == 2) rg_gate_expire(&s1, c, now, &ev);
        else rg_gate_stop(&s1, c, now, &ev);
        m_begin(&m, s0, now);
        m_expire(&m, c, now);
        if (kind == 1) m.s.ticks = sat_inc64(m.s.ticks);
        if (kind == 3) m_latch(&m, RG_GATE_LATCH_STOP);
    }
    const int bound0 = s0->writer != 0u && id == s0->writer;
    const uint64_t hw = spec_hw(s0, now);   /* the time of every latch of this call */
    rg_gate_out_t oa;
    memset(&oa, 0xA5, sizeof oa);
    if (G(1) || G(10)) rg_gate_output(&s1, c, now, &oa);
    if (G(1)) check_after(s0, &s1, c, now, &oa);
    if (G(5)) {
        __CPROVER_assert(s1.state != LIVE || s0->state == LIVE, "G5: on_close, tick, expire and stop never set LIVE");
        __CPROVER_assert(s1.fresh == s0->fresh || s1.fresh == 0u, "G5: on_close, tick, expire and stop never count a decision");
    }
    if (G(6)) {
        if (kind == 0 && bound0)
            __CPROVER_assert(s1.state == LATCHED && s1.fresh == 0u && s1.have_frame == 0u && s1.latch_ns == hw &&
                             s1.latch_reason == (s0->final_seen != 0u ? RG_GATE_LATCH_CLOSE_CLEAN : RG_GATE_LATCH_CLOSE_ABRUPT) &&
                             s1.writer == 0u && s1.writer_last_ok_ns == 0u,
                             "G6 close: the bound writer's close latches CLOSE_CLEAN (FINAL seen) or CLOSE_ABRUPT at max(now_hw, now) and unbinds");
        if (kind == 0 && !bound0)
            __CPROVER_assert(same_modelled(&m.s, &s1) && same_diag(s0, &s1),
                             "G6 close: closing any other open_id changes nothing but counters (after the now_hw raise and EXPIRE)");
        if (kind == 1 || kind == 2)
            __CPROVER_assert(same_modelled(&m.s, &s1) && same_diag(s0, &s1),
                             "G6 tick/expire: the now_hw raise and EXPIRE only (tick: ticks + 1)");
        if ((kind == 1 || kind == 2) && s0->state != LIVE && s0->have_frame == 0u)
            __CPROVER_assert(s1.state == s0->state && s1.latch_ns == s0->latch_ns && s1.latch_reason == s0->latch_reason,
                             "G6 tick/expire: LATCHED without a frame => no re-latch (latch_ns, latch_reason unchanged)");
        if (kind == 3)
            __CPROVER_assert(s1.state == LATCHED && s1.fresh == 0u && s1.have_frame == 0u && s1.latch_ns == hw &&
                             s1.latch_reason == RG_GATE_LATCH_STOP && same_modelled(&m.s, &s1) && same_diag(s0, &s1),
                             "G6 stop: LATCHED(STOP), fresh 0, have_frame 0, latch_ns = max(now_hw, now); nothing else but the raise and EXPIRE");
    }
    if (G(10)) {
        __CPROVER_assert(same_modelled(&m.s, &s1), "GS: every non-counter field = the restated transition");
        __CPROVER_assert(same_diag(s0, &s1), "GS: the diagnostic state is unchanged");
        rg_gate_out_t ob;
        memset(&ob, 0xA5, sizeof ob);
        rg_gate_output(s0, c, now, &ob);
        check_event(&ev, &m, s0, &s1, &ob, &oa);
        if (kind == 0)
            __CPROVER_assert(s1.closes == (bound0 ? sat_inc32(s0->closes) : s0->closes) &&
                             s1.closes_other == (bound0 ? s0->closes_other : sat_inc32(s0->closes_other)),
                             "GS close: closes counts the bound writer's closes, closes_other the rest");
        __CPROVER_assert(s1.ticks == m.s.ticks, "GS: ticks + 1 per tick only");
    }
}
int main(void) {
    rg_gate_t s;
    any_gate_state(&s);
    rg_gate_cfg_t c;
    any_cfg(&c);
    const uint64_t now = nondet_u64();
#if defined(PG_CLOSE)
    check_entry(0, &s, &c, nondet_u32(), now);
#elif defined(PG_TICK)
    check_entry(1, &s, &c, 0u, now);
#else
    check_entry(nondet_bool() ? 3 : 2, &s, &c, 0u, now);
#endif
    return 0;
}

/* ======================================================================================== */
#elif defined(PG_CODEC)
#if defined(PG_CRC_STUB) && (PG_GROUP == 0 || PG_GROUP == 1 || (PG_GROUP < 0 && PG_GROUP != -1))
#error "PG_CODEC group 1 proves the core's own CRC: build it without PG_CRC_STUB"
#endif
static int same_cmd(const rg_gate_cmd_t *a, const rg_gate_cmd_t *b) {
    return a->flags == b->flags && a->cycle == b->cycle && a->t_cycle_ns == b->t_cycle_ns &&
           a->t_decided_ns == b->t_decided_ns && a->t_prop_ns == b->t_prop_ns && a->dec_seq == b->dec_seq &&
           a->decision == b->decision && a->reason == b->reason && a->range_age == b->range_age &&
           fbits(a->vx) == fbits(b->vx) && fbits(a->vy) == fbits(b->vy) && fbits(a->wz) == fbits(b->wz) &&
           fbits(a->range_m) == fbits(b->range_m) && a->period_us == b->period_us && a->spec_tag == b->spec_tag &&
           a->ctl_misses == b->ctl_misses;
}
static int rgc1_header(const uint8_t *b) { return b[0] == 'R' && b[1] == 'G' && b[2] == 'C' && b[3] == '1' && rd16(b + 4) == 1u; }

static void check_crc(void) {
    const uint8_t i = nondet_u8();
    __CPROVER_assert(rg_gate_crc32_table(i) == crc_step_bitwise(0u, i), "G7 CRC: table[i] == 8 bitwise LFSR steps of i, for every i");
    const uint32_t c = nondet_u32();
    const uint8_t b = nondet_u8();
    __CPROVER_assert((rg_gate_crc32_table((uint8_t)((c ^ b) & 0xFFu)) ^ (c >> 8)) == crc_step_bitwise(c, b),
                     "G7 CRC: one table step == 8 bitwise steps, for every 32-bit state and byte");
    uint8_t two[2];
    two[0] = nondet_u8(); two[1] = nondet_u8();
    const size_t n = nondet_size();
    __CPROVER_assume(n <= 2u);
    __CPROVER_assert(rg_gate_crc32(two, n) == crc_bitwise(two, n), "G7 CRC: rg_gate_crc32 == the bitwise CRC-32 on every 0-, 1-, 2-byte input");
    static const uint8_t kat[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    __CPROVER_assert(rg_gate_crc32(kat, 9) == 0xCBF43926u, "G7 CRC: check value crc(\"123456789\") == 0xCBF43926");
    const size_t len = nondet_size();
    __CPROVER_assume(len <= 128u);
    uint8_t *p = malloc(len);
    __CPROVER_assume(p != NULL);
    (void)rg_gate_crc32(p, len);   /* bounds: every read is checked */
    free(p);
}

static void check_decode(const uint8_t *buf, size_t len) {
    int crc_ok = 0;
    if (len == RG_GATE_CMD_LEN) crc_ok = rd32(buf + 76) == ref_crc(buf, 76);
    rg_gate_cmd_t f;
    memset(&f, 0xA5, sizeof f);
    const int rc = rg_gate_cmd_decode(buf, len, &f);
    const int hdr = len == RG_GATE_CMD_LEN && rgc1_header(buf) && (rd16(buf + 6) & F_RSVD) == 0u;
    __CPROVER_assert(rc == OK || rc == BAD, "G7 decode: OK or BAD_FRAME");
    __CPROVER_assert((rc == OK) == (hdr && crc_ok),
                     "G7 decode: OK iff len == 80, magic RGC1, version 1, reserved flag bits 0, bytes 76..79 = bitwise CRC-32 of 0..75");
    if (len == RG_GATE_CMD_LEN) {
        __CPROVER_assert(f.flags == rd16(buf + 6) && f.cycle == rd64(buf + 8) && f.t_cycle_ns == rd64(buf + 16) &&
                         f.t_decided_ns == rd64(buf + 24) && f.t_prop_ns == rd64(buf + 32) && f.dec_seq == rd32(buf + 40) &&
                         f.decision == buf[44] && f.reason == buf[45] && f.range_age == rd16(buf + 46),
                         "G7 decode: the integer fields are their little-endian bytes (RGC1 layout), also when refused");
        __CPROVER_assert(fbits(f.vx) == rd32(buf + 48) && fbits(f.vy) == rd32(buf + 52) && fbits(f.wz) == rd32(buf + 56) &&
                         fbits(f.range_m) == rd32(buf + 60) && f.period_us == rd32(buf + 64) && f.spec_tag == rd32(buf + 68) &&
                         f.ctl_misses == rd32(buf + 72),
                         "G7 decode: the float and trailing fields are their little-endian bytes, bit for bit");
    } else {
        __CPROVER_assert(f.flags == 0u && f.cycle == 0u && f.t_cycle_ns == 0u && f.t_decided_ns == 0u && f.t_prop_ns == 0u &&
                         f.dec_seq == 0u && f.decision == 0u && f.reason == 0u && f.range_age == 0u && fbits(f.vx) == 0u &&
                         fbits(f.vy) == 0u && fbits(f.wz) == 0u && fbits(f.range_m) == 0u && f.period_us == 0u &&
                         f.spec_tag == 0u && f.ctl_misses == 0u,
                         "G7 decode: a wrong length leaves every field 0");
    }
}

static void check_encode(const rg_gate_cmd_t *f) {
    uint8_t *out = malloc(RG_GATE_CMD_LEN);   /* exactly 80 bytes: a write past byte 79 is a bounds failure */
    __CPROVER_assume(out != NULL);
    memset(out, 0xA5, RG_GATE_CMD_LEN);
    rg_gate_cmd_encode(f, out);
    __CPROVER_assert(rgc1_header(out) && le_is(out + 6, f->flags, 2) && le_is(out + 8, f->cycle, 8) &&
                     le_is(out + 16, f->t_cycle_ns, 8) && le_is(out + 24, f->t_decided_ns, 8) && le_is(out + 32, f->t_prop_ns, 8) &&
                     le_is(out + 40, f->dec_seq, 4) && out[44] == f->decision && out[45] == f->reason &&
                     le_is(out + 46, f->range_age, 2),
                     "G7 encode: bytes 0..47 are magic RGC1, version 1 and the little-endian fields of the RGC1 layout");
    __CPROVER_assert(le_is(out + 48, fbits(f->vx), 4) && le_is(out + 52, fbits(f->vy), 4) && le_is(out + 56, fbits(f->wz), 4) &&
                     le_is(out + 60, fbits(f->range_m), 4) && le_is(out + 64, f->period_us, 4) &&
                     le_is(out + 68, f->spec_tag, 4) && le_is(out + 72, f->ctl_misses, 4),
                     "G7 encode: bytes 48..75 are the float bits and trailing fields, little-endian");
    __CPROVER_assert(rd32(out + 76) == ref_crc(out, 76), "G7 encode: bytes 76..79 = the bitwise CRC-32 of bytes 0..75");
    rg_gate_cmd_t g;
    memset(&g, 0xA5, sizeof g);
    const int rc = rg_gate_cmd_decode(out, RG_GATE_CMD_LEN, &g);
    __CPROVER_assert((rc == OK) == ((f->flags & F_RSVD) == 0u), "G7: decode(encode(f)) is OK iff the reserved flag bits are 0");
    __CPROVER_assert(same_cmd(f, &g), "G7: decode(encode(f)) == f, bit for bit");
    free(out);
}

int main(void) {
    if (G(1)) check_crc();
    if (G(2)) {
        const size_t len = nondet_size();
        __CPROVER_assume(len <= 128u);
        uint8_t *buf = (len == 0u && nondet_bool()) ? NULL : malloc(len);   /* exactly len bytes */
        __CPROVER_assume(buf != NULL || len == 0u);
        check_decode(buf, len);
        free(buf);
    }
    if (G(3)) {
        const rg_gate_cmd_t f = nondet_cmd();
        check_encode(&f);
    }
#if PG_COVER == 7
#ifdef PG_CRC_STUB
#error "the G7c cover needs the real CRC"
#endif
    {
        uint8_t *b = malloc(RG_GATE_CMD_LEN);
        __CPROVER_assume(b != NULL);
        rg_gate_cmd_t f;
        const int rc = rg_gate_cmd_decode(b, RG_GATE_CMD_LEN, &f);
        __CPROVER_assert(rc != OK, "COVER: G7c rg_gate_cmd_decode returns OK with the real CRC");
        free(b);
    }
#elif PG_COVER != 0
#error "PG_CODEC cover: 7 (G7c)"
#endif
    return 0;
}

/* ======================================================================================== */
#elif defined(PG_MOTOR)
#if PG_COVER != 0
#error "PG_MOTOR has no cover"
#endif
static int same_motor(const rg_gate_motor_t *a, const rg_gate_motor_t *b) {
    return a->state == b->state && a->out_reason == b->out_reason && a->latch_reason == b->latch_reason &&
           a->fresh == b->fresh && a->frame_flags == b->frame_flags && a->boot_epoch == b->boot_epoch &&
           a->pub_seq == b->pub_seq && a->gate_tick == b->gate_tick && fbits(a->vx) == fbits(b->vx) &&
           fbits(a->vy) == fbits(b->vy) && fbits(a->wz) == fbits(b->wz) && a->valid_for_us == b->valid_for_us &&
           a->frame_cycle == b->frame_cycle && a->dec_seq == b->dec_seq && fbits(a->range_m) == fbits(b->range_m) &&
           a->range_age == b->range_age && a->writer_epoch == b->writer_epoch && a->guard_misses == b->guard_misses &&
           a->ticks_since_frame == b->ticks_since_frame && a->pub_kind == b->pub_kind && a->latches == b->latches;
}
static int rgm1_header(const uint8_t *b) { return b[0] == 'R' && b[1] == 'G' && b[2] == 'M' && b[3] == '1' && rd16(b + 4) == 1u; }

static void check_fill(const rg_gate_t *s, const rg_gate_out_t *o, uint32_t pub_seq, uint8_t pub_kind) {
    rg_gate_motor_t m;
    memset(&m, 0xA5, sizeof m);
    rg_gate_motor_fill(s, o, pub_seq, pub_kind, &m);
    const int pass = o->reason == RG_GATE_OUT_PASS;
    __CPROVER_assert(m.state == (s->state == LIVE ? 1u : 0u) && m.out_reason == o->reason && m.latch_reason == s->latch_reason &&
                     m.fresh == s->fresh && m.frame_flags == s->cmd_flags && m.boot_epoch == s->boot_epoch &&
                     m.pub_seq == pub_seq && m.gate_tick == (uint32_t)(s->ticks & 0xFFFFFFFFu),
                     "G7 RGM1 fill: state (1 iff LIVE), reasons, fresh, flags, boot_epoch, pub_seq, gate_tick (RGM1 layout)");
    if (pass)
        __CPROVER_assert(fbits(m.vx) == fbits(o->v[0]) && fbits(m.vy) == fbits(o->v[1]) && fbits(m.wz) == fbits(o->v[2]),
                         "G7 RGM1 fill: on PASS the output command, bit for bit");
    if (!pass)
        __CPROVER_assert(is_pzero(m.vx) && is_pzero(m.vy) && is_pzero(m.wz) && m.valid_for_us == 0u,
                         "G7 RGM1 fill: +0.0f and valid_for_us 0 unless PASS");
    if (pass) {
        const uint64_t v = o->valid_for_ns, q = m.valid_for_us;
        __CPROVER_assert(q == UINT32_MAX ? v >= (uint64_t)UINT32_MAX * 1000u : (q * 1000u <= v && v - q * 1000u < 1000u),
                         "G7 RGM1 fill: valid_for_us = floor(valid_for_ns / 1000), saturated");
    }
    const uint64_t since = s->ticks >= s->accept_tick ? s->ticks - s->accept_tick : UINT64_MAX;
    __CPROVER_assert(m.frame_cycle == (uint32_t)(s->cmd_cycle & 0xFFFFFFFFu) && m.dec_seq == s->dec_seq &&
                     fbits(m.range_m) == s->range_bits && m.range_age == s->range_age &&
                     m.writer_epoch == (uint16_t)(s->writer_epoch & 0xFFFFu) && m.guard_misses == s->guard_misses &&
                     m.ticks_since_frame == (since > 0xFFFFu ? 0xFFFFu : (uint16_t)since) && m.pub_kind == pub_kind &&
                     m.latches == s->latches_total,
                     "G7 RGM1 fill: stored-frame fields, writer_epoch (low 16), ticks_since_frame (saturating), pub_kind, latches");
}

static void check_motor_codec(const rg_gate_motor_t *m, const uint8_t *buf, size_t len) {
    uint8_t *out = malloc(RG_GATE_MOTOR_LEN);   /* exactly 72 bytes */
    __CPROVER_assume(out != NULL);
    memset(out, 0xA5, RG_GATE_MOTOR_LEN);
    rg_gate_motor_encode(m, out);
    __CPROVER_assert(rgm1_header(out) && out[6] == m->state && out[7] == m->out_reason && out[8] == m->latch_reason &&
                     out[9] == m->fresh && le_is(out + 10, m->frame_flags, 2) && le_is(out + 12, m->boot_epoch, 4) &&
                     le_is(out + 16, m->pub_seq, 4) && le_is(out + 20, m->gate_tick, 4) && le_is(out + 24, fbits(m->vx), 4) &&
                     le_is(out + 28, fbits(m->vy), 4) && le_is(out + 32, fbits(m->wz), 4) && le_is(out + 36, m->valid_for_us, 4),
                     "G7 RGM1 encode: bytes 0..39 as the RGM1 layout, little-endian");
    __CPROVER_assert(le_is(out + 40, m->frame_cycle, 4) && le_is(out + 44, m->dec_seq, 4) && le_is(out + 48, fbits(m->range_m), 4) &&
                     le_is(out + 52, m->range_age, 2) && le_is(out + 54, m->writer_epoch, 2) && le_is(out + 56, m->guard_misses, 4) &&
                     le_is(out + 60, m->ticks_since_frame, 2) && out[62] == m->pub_kind && out[63] == 0u &&
                     le_is(out + 64, m->latches, 4),
                     "G7 RGM1 encode: bytes 40..67 as the RGM1 layout, reserved byte 63 = 0");
    __CPROVER_assert(rd32(out + 68) == ref_crc(out, 68), "G7 RGM1 encode: bytes 68..71 = the bitwise CRC-32 of 0..67");
    rg_gate_motor_t g;
    memset(&g, 0xA5, sizeof g);
    __CPROVER_assert(rg_gate_motor_decode(out, RG_GATE_MOTOR_LEN, &g) == OK && same_motor(m, &g),
                     "G7 RGM1: decode(encode(m)) is OK and == m, bit for bit");
    free(out);

    int crc_ok = 0;
    if (len == RG_GATE_MOTOR_LEN) crc_ok = rd32(buf + 68) == ref_crc(buf, 68);
    rg_gate_motor_t d;
    memset(&d, 0xA5, sizeof d);
    const int rc = rg_gate_motor_decode(buf, len, &d);
    const int hdr = len == RG_GATE_MOTOR_LEN && rgm1_header(buf) && buf[63] == 0u;
    __CPROVER_assert((rc == OK) == (hdr && crc_ok) && (rc == OK || rc == BAD),
                     "G7 RGM1 decode: OK iff len == 72, magic RGM1, version 1, byte 63 = 0, bytes 68..71 = bitwise CRC of 0..67");
    if (len == RG_GATE_MOTOR_LEN)
        __CPROVER_assert(d.state == buf[6] && d.out_reason == buf[7] && d.latch_reason == buf[8] && d.fresh == buf[9] &&
                         d.frame_flags == rd16(buf + 10) && d.boot_epoch == rd32(buf + 12) && d.pub_seq == rd32(buf + 16) &&
                         d.gate_tick == rd32(buf + 20) && fbits(d.vx) == rd32(buf + 24) && fbits(d.vy) == rd32(buf + 28) &&
                         fbits(d.wz) == rd32(buf + 32) && d.valid_for_us == rd32(buf + 36) && d.frame_cycle == rd32(buf + 40) &&
                         d.dec_seq == rd32(buf + 44) && fbits(d.range_m) == rd32(buf + 48) && d.range_age == rd16(buf + 52) &&
                         d.writer_epoch == rd16(buf + 54) && d.guard_misses == rd32(buf + 56) &&
                         d.ticks_since_frame == rd16(buf + 60) && d.pub_kind == buf[62] && d.latches == rd32(buf + 64),
                         "G7 RGM1 decode: every field is its little-endian bytes (RGM1 layout)");
    else
        __CPROVER_assert(d.state == 0u && d.out_reason == 0u && d.latch_reason == 0u && d.fresh == 0u && d.frame_flags == 0u &&
                         d.boot_epoch == 0u && d.pub_seq == 0u && d.gate_tick == 0u && fbits(d.vx) == 0u && fbits(d.vy) == 0u &&
                         fbits(d.wz) == 0u && d.valid_for_us == 0u && d.frame_cycle == 0u && d.dec_seq == 0u &&
                         fbits(d.range_m) == 0u && d.range_age == 0u && d.writer_epoch == 0u && d.guard_misses == 0u &&
                         d.ticks_since_frame == 0u && d.pub_kind == 0u && d.latches == 0u,
                         "G7 RGM1 decode: a wrong length leaves every field 0");
}

int main(void) {
    if (G(1)) {
        rg_gate_t s;
        any_gate_state(&s);
        const rg_gate_out_t o = nondet_out();
        check_fill(&s, &o, nondet_u32(), nondet_u8());
    }
    if (G(2)) {
        const rg_gate_motor_t m = nondet_motor();
        const size_t len = nondet_size();
        __CPROVER_assume(len <= 128u);
        uint8_t *buf = (len == 0u && nondet_bool()) ? NULL : malloc(len);   /* exactly len bytes */
        __CPROVER_assume(buf != NULL || len == 0u);
        check_motor_codec(&m, buf, len);
        free(buf);
    }
    return 0;
}

/* ======================================================================================== */
#elif defined(PG_CAPS)
#if PG_COVER != 0
#error "PG_CAPS has no cover"
#endif
#ifdef RG_GATE_PROOF_UF
#error "PG_CAPS proves the real predicate: build it without RG_GATE_PROOF_UF"
#endif
int main(void) {
    const rg_gate_cfg_t c = nondet_cfg();   /* any configuration: the predicate reads only the two caps */
    const float vx = any_float(), vy = any_float(), wz = any_float();
    const int r = rg_gate_within_caps(&c, vx, vy, wz);
    if (G(1))
        __CPROVER_assert((r != 0) == spec_caps_real(&c, vx, vy, wz),
                         "CAPS: rg_gate_within_caps == ((double)vx*vx + (double)vy*vy <= (double)vmax^2 && |wz| <= wmax), all floats");
    if (G(2) && spec_cap_ok(c.vmax_mps) && spec_cap_ok(c.wmax_radps) && (!isfinite(vx) || !isfinite(vy) || !isfinite(wz)))
        __CPROVER_assert(r == 0, "CAPS: false for a NaN or infinite component (caps finite in (0, 100])");
    return 0;
}

/* ======================================================================================== */
#elif defined(PG_WRAP)
#if PG_COVER != 0
#error "PG_WRAP has no cover"
#endif
#ifndef PG_CRC_STUB
#error "PG_WRAP runs with the CRC stubbed (-DPG_CRC_STUB, on the runner's copy of rg_gate_core.c)"
#endif
static int same_event(const rg_gate_event_t *a, const rg_gate_event_t *b) {
    int same = a->zero_edge == b->zero_edge && a->accepted == b->accepted && a->bound == b->bound &&
               a->takeover == b->takeover && a->unlatched == b->unlatched && a->n_unlatch_seq == b->n_unlatch_seq &&
               a->n_latch == b->n_latch && a->react == b->react && a->hold_end == b->hold_end &&
               a->react_age == b->react_age && a->hold_cycles == b->hold_cycles && a->writer == b->writer &&
               a->prev_writer == b->prev_writer;
    for (int i = 0; i < 4; i++) if (a->latch[i] != b->latch[i]) same = 0;
    for (int i = 0; i < (int)RG_GATE_K_MAX; i++) if (a->unlatch_seq[i] != b->unlatch_seq[i]) same = 0;
    return same;
}
static void check_wrap(const rg_gate_t *s0, const rg_gate_cfg_t *c, uint32_t id, const uint8_t *buf, size_t len, uint64_t now) {
    rg_gate_t sa = *s0, sb = *s0;
    rg_gate_event_t ea, eb;
    memset(&ea, 0xA5, sizeof ea);
    memset(&eb, 0xA5, sizeof eb);
    const int ra = rg_gate_on_write(&sa, c, id, buf, len, now, &ea);
    rg_gate_cmd_t f;
    memset(&f, 0xA5, sizeof f);
    const int drc = rg_gate_cmd_decode(buf, len, &f);
    const int rb = rg_gate_apply(&sb, c, id, drc, &f, now, &eb);
    __CPROVER_assert(ra == rb, "WRAP: on_write returns what decode + apply return");
    __CPROVER_assert(same_modelled(&sa, &sb) && same_diag(&sa, &sb) && same_counters(&sa, &sb),
                     "WRAP: on_write leaves the state decode + apply leave (every field)");
    __CPROVER_assert(same_event(&ea, &eb), "WRAP: on_write gives the event decode + apply give");
}
int main(void) {
    rg_gate_t s;
    any_gate_state(&s);
    rg_gate_cfg_t c;
    any_cfg(&c);
    const size_t len = nondet_size();
    __CPROVER_assume(len <= 128u);
    uint8_t *buf = (len == 0u && nondet_bool()) ? NULL : malloc(len);   /* exactly len bytes */
    __CPROVER_assume(buf != NULL || len == 0u);
    check_wrap(&s, &c, nondet_u32(), buf, len, nondet_u64());
    free(buf);
    return 0;
}

/* ======================================================================================== */
#elif defined(PG_SEQ)
#ifndef PG_SEQ_STEPS
#define PG_SEQ_STEPS 6
#endif
#if PG_COVER != 0 && PG_COVER != 9
#error "PG_SEQ cover: 9 (G9c)"
#endif
/* ghost state: the accepted frames since the last latch (from the observable effects of each
 * call), the largest time and the latch time (from the times passed in, never from latch_ns) */
typedef struct {
    int n;
    uint8_t held[PG_SEQ_STEPS];
    uint64_t t_dec[PG_SEQ_STEPS];
    uint32_t id[PG_SEQ_STEPS];
    uint64_t hw;   /* the largest now passed in so far (rg_gate_init's included) */
    uint64_t lt;   /* the latch time: hw when the gate last latched (rg_gate_init: its now) */
} hist_t;
static uint64_t seq_now;   /* the current time (read by a native test driver; CBMC ignores it) */

static int two_counted(const hist_t *h, const rg_gate_t *s) {
    int found = 0;
    for (int i = 0; i < PG_SEQ_STEPS; i++)
        for (int j = 0; j < PG_SEQ_STEPS; j++)
            if (i < j && j < h->n && h->held[i] && h->held[j] && h->id[i] == s->writer && h->id[j] == s->writer &&
                h->lt < h->t_dec[i] && h->t_dec[i] < h->t_dec[j]) found = 1;
    return found;
}
int main(void) {
    rg_gate_cfg_t c;
    any_cfg(&c);
    __CPROVER_assume(c.unlatch_k == 2u);
    uint64_t now = nondet_u64();
    rg_gate_t s;
    memset(&s, 0xA5, sizeof s);
    rg_gate_init(&s, now);
    hist_t h;
    memset(&h, 0, sizeof h);
    h.hw = now;
    h.lt = now;
    int held_total = 0;
    for (int step = 0; step < PG_SEQ_STEPS; step++) {
        now = nondet_u64();                          /* ANY time: steps back and 0 (a failed clock read) included */
        if (now > h.hw) h.hw = now;
        seq_now = now;
        const uint8_t kind = nondet_u8();
        const uint32_t id = nondet_bool() ? 1u : 2u;
        const rg_gate_cmd_t f = nondet_cmd();
        const uint32_t lt0 = s.latches_total;
        const uint64_t ln0 = s.latch_ns;
        const uint8_t st0 = s.state;
        rg_gate_event_t ev;
        int accepted = 0;
        if (kind == 0u) accepted = rg_gate_apply(&s, &c, id, nondet_int(), &f, now, &ev) == OK;   /* write, any decode result */
        else if (kind == 1u) rg_gate_on_close(&s, &c, id, now, &ev);
        else if (kind == 2u) rg_gate_tick(&s, &c, now, &ev);
        else rg_gate_expire(&s, &c, now, &ev);
        /* a latch happened in this call; every latch of an accepting call precedes the accept, except FINAL */
        const int latched = s.latches_total != lt0 || s.latch_ns != ln0 || (st0 == LIVE && s.state != LIVE);
        if (latched) { h.n = 0; h.lt = h.hw; }
        if (accepted && !(latched && (f.flags & F_FINAL) != 0u) && h.n < PG_SEQ_STEPS) {
            h.held[h.n] = (f.flags & F_HELD) != 0u;
            h.t_dec[h.n] = f.t_decided_ns;
            h.id[h.n] = id;
            h.n++;
        }
        if (accepted && (f.flags & F_HELD) != 0u) held_total++;
        if (G(9))
            __CPROVER_assert(s.latch_ns == h.lt, "G9 BOUNDED: latch_ns = the largest now passed in when the gate last latched");
        if (G(9) && s.state == LIVE)
            __CPROVER_assert(two_counted(&h, &s),
                             "G9 BOUNDED: LIVE => >= 2 accepted HELD frames of the bound writer since the last latch, t_decided increasing, > the latch time");
#if PG_COVER == 9
        __CPROVER_assert(!(s.state == LIVE && held_total == 2), "COVER: G9c LIVE after exactly 2 HELD frames from init");
#endif
    }
    (void)held_total;
    return 0;
}
#else
#error "define one of PG_INIT, PG_EXPIRE, PG_APPLY, PG_CLOSE, PG_TICK, PG_OUTPUT, PG_CODEC, PG_MOTOR, PG_CAPS, PG_WRAP, PG_SEQ"
#endif
