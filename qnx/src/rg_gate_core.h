/*
 * ReflexGuard actuation gate core: the portable part of rg_gate, the QNX process that puts the
 * guard's reflex in the actuation path (docs/rg-gate.md: the RGC1 frame in section 3, the state
 * machine in 4, the output and the RGM1 datagram in 5).
 *
 * rg_guardd encodes one 80-byte RGC1 frame per control cycle (rg_gate_cmd_encode) and writes
 * it to /dev/rg_motor. rg_gate passes every write to rg_gate_on_write(), runs rg_gate_tick()
 * every period, and sends the pure output rg_gate_output() to the plant as a 72-byte RGM1
 * datagram. This file decides what may reach the drive:
 *
 *  - two states. LATCHED outputs +0.0f in every component; LIVE passes the stored command bit
 *    for bit, but only while the lease and the hold hold (see rg_gate_output);
 *  - lease: only a frame from the bound writer that passes every check refreshes the gate. The
 *    lease L = lease_periods * P + P/2 runs from min(t_cycle, now) of the last accepted frame.
 *    Every entry point first runs EXPIRE, which latches LEASE once it has lapsed (or CLOCK if
 *    `now` is earlier than the refresh time), and the output re-checks it on its own;
 *  - one latch set (START, LEASE, CLOCK, CLOSE_ABRUPT, CLOSE_CLEAN, FINAL, BAD_FRAME,
 *    UNSAFE_CMD, CFG_MISMATCH, STALE_FRAME, TAKEOVER, STOP) and one re-arm rule for all of
 *    them: K accepted HELD frames from the bound writer whose t_decided values are strictly
 *    increasing and later than the latch time, with no latch in between. A LATCHED gate with
 *    no frame since its latch is never re-latched (no churn of latch_ns);
 *  - writer binding: the first valid frame binds its open_id. While the bound writer has had
 *    a frame accepted within L, a frame from any other open_id gets BUSY and changes nothing.
 *    After that, a valid frame from another open_id takes over (TAKEOVER latch). Every bind
 *    resets the writer's order state, so a guard restarted at cycle 1 is accepted;
 *  - any frame from the bound writer that is refused latches (reason from the class below);
 *    a refused frame from any other open_id changes nothing but counters;
 *  - the gate never clamps a command and never takes a limit from a frame: caps, hold limit,
 *    period and spec tag come from rg_gate_cfg_t, filled by the caller (rg_gate.c reads the
 *    gen/rg_config.h macros and its command line; this file includes neither).
 *
 * Time rule: every `now` is one monotonic clock (CLOCK_MONOTONIC, the clock rg_guardd stamps
 * its frames with), in ns, read by the caller when the call is made: rg_gate reads it while
 * holding its mutex, immediately before each call, which keeps `now` from going backwards
 * between calls. A time is never taken from a message: the times in a frame are only compared
 * with `now`. If `now` does go back (rg_gate.c passes 0 when a clock read fails), the gate
 * fails safe:
 *  - EXPIRE, the lease and the output use `now` itself. A `now` earlier than the refresh time
 *    gives zero output and a CLOCK latch at the next entry point; a `now` earlier than the bound
 *    writer's last accepted frame makes that writer count as not alive, so a valid foreign
 *    frame takes over (TAKEOVER latch, zero until K new decisions);
 *  - every entry point first raises now_hw, the largest `now` passed in since rg_gate_init, and
 *    every latch is dated at now_hw (= `now` under this rule). A latch is therefore never dated
 *    before a time the gate has already been given (by any call: a write, a tick, a status read,
 *    a close), whatever the sequence of `now` values, and a decision made before it (t_decided
 *    <= latch_ns) never counts toward re-arm (frame times keep their tol_ns allowance).
 * rg_gate_init has no earlier time and dates START at its `now`, so a caller must not pass it a
 * failed clock read.
 *
 * Proofs: qnx/proofs/pg_gate.c, run with qnx/proofs/run_proofs_gate.sh (CBMC, properties
 * G0-G9 listed in pg_gate.c, single-step properties for ANY state, time, input bytes and float bit
 * pattern; G9 is a sequence property bounded to 6 events at any times, steps back included).
 * Host test: qnx/tests/gate_test.c.
 *
 * Rules of this file and rg_gate_core.c: pure C99 that also compiles as gnu11; no I/O, no
 * allocation, no libm (finiteness is an exponent-bit test), no stdatomic, no QNX headers, no
 * rg_monitor.h, no gen/ headers. Times are uint64 ns and no comparison or subtraction can
 * wrap. Floats are only compared, bit-copied or set to +0.0f; the one exception is the speed
 * cap test, which squares in double (exact). Counters saturate, and every narrowing masks or
 * saturates. Every loop is bounded by a constant (or by the length argument of the CRC).
 * Wire formats are little-endian and encoded byte by byte (no struct casts).
 */
#ifndef RG_GATE_CORE_H
#define RG_GATE_CORE_H
#include <stddef.h>
#include <stdint.h>

/* ---- wire formats ---- */
#define RG_GATE_CMD_MAGIC     0x31434752u  /* 'RGC1': guard -> gate frame */
#define RG_GATE_CMD_VERSION   1u
#define RG_GATE_CMD_LEN       80u          /* CRC-32 of bytes 0..75 at 76..79 */
#define RG_GATE_MOTOR_MAGIC   0x314D4752u  /* 'RGM1': gate -> plant datagram */
#define RG_GATE_MOTOR_VERSION 1u
#define RG_GATE_MOTOR_LEN     72u          /* CRC-32 of bytes 0..67 at 68..71 */

/* RGC1 flags. Exactly one class bit (HELD, NO_DECISION, HOLD_FAILED); bits 7..15 must be 0. */
#define RG_GATE_F_HELD         0x0001u  /* a held ACCEPT/CLAMP: the only class that may move */
#define RG_GATE_F_NO_DECISION  0x0002u  /* no decision yet (t_decided == 0, t_prop == 0) */
#define RG_GATE_F_HOLD_FAILED  0x0004u  /* a stale hold, or REJECT/STOP: zero */
#define RG_GATE_F_SENSOR_ZERO  0x0008u  /* HELD, zeroed: range not valid */
#define RG_GATE_F_RANGE_CAPPED 0x0010u  /* HELD, scaled down by the range re-check */
#define RG_GATE_F_ZONE_ZERO    0x0020u  /* HELD, zeroed: stop zone or non-finite speed */
#define RG_GATE_F_FINAL        0x0040u  /* the guard's last frame on a clean stop: zero */
#define RG_GATE_F_RESERVED     0xFF80u

/* Return codes of rg_gate_cmd_decode/_check, rg_gate_apply and rg_gate_on_write. The glue
 * maps each to the errno of the writer's write(): */
enum {
    RG_GATE_RC_OK = 0,           /* accepted: write() returns 80 */
    RG_GATE_RC_BAD_FRAME = 1,    /* EBADMSG: size, magic, version, CRC, reserved bits, flag rules, cycle 0 */
    RG_GATE_RC_CFG_MISMATCH = 2, /* EINVAL: period_us or spec_tag differ from the gate's */
    RG_GATE_RC_UNSAFE_CMD = 3,   /* ERANGE: non-finite component, over a cap, or the hold rule */
    RG_GATE_RC_CLOCK = 4,        /* ETIMEDOUT: t_cycle or t_decided more than tol_ns after now */
    RG_GATE_RC_STALE_FRAME = 5,  /* ETIMEDOUT: older than L on arrival, or not after the writer's last frame */
    RG_GATE_RC_BUSY = 6          /* EBUSY: another writer is bound and alive (or open_id 0) */
};

enum { RG_GATE_LATCHED = 0, RG_GATE_LIVE = 1 };   /* state; any other byte counts as LATCHED */

/* Output reasons (RGM1 out_reason), in the order rg_gate_output tests them after LATCHED. */
enum {
    RG_GATE_OUT_PASS = 0,     /* the stored command, bit for bit */
    RG_GATE_OUT_ZERO_CMD = 1, /* LIVE, the stored frame is not HELD: the guard's own zero */
    RG_GATE_OUT_LATCHED = 2,
    RG_GATE_OUT_LEASE = 3,    /* no frame since the latch, now < refresh, or now - refresh > L */
    RG_GATE_OUT_HOLD = 4,     /* gate-side hold cut: now < t_prop or now - t_prop > hold_ns */
    RG_GATE_OUT_INVALID = 5   /* stored command non-finite or over a cap (unreachable; defense in depth) */
};

/* Latch reasons (RGM1 latch_reason; index of rg_gate_t.latches). */
enum {
    RG_GATE_LATCH_NONE = 0, RG_GATE_LATCH_START = 1, RG_GATE_LATCH_LEASE = 2, RG_GATE_LATCH_CLOCK = 3,
    RG_GATE_LATCH_CLOSE_ABRUPT = 4, RG_GATE_LATCH_CLOSE_CLEAN = 5, RG_GATE_LATCH_FINAL = 6,
    RG_GATE_LATCH_BAD_FRAME = 7, RG_GATE_LATCH_UNSAFE_CMD = 8, RG_GATE_LATCH_CFG_MISMATCH = 9,
    RG_GATE_LATCH_STALE_FRAME = 10, RG_GATE_LATCH_TAKEOVER = 11, RG_GATE_LATCH_STOP = 12,
    RG_GATE_LATCH_N = 13
};

enum { RG_GATE_PUB_TICK = 0, RG_GATE_PUB_URGENT = 1, RG_GATE_PUB_FINAL = 2 };   /* RGM1 pub_kind */

/* Configuration limits (rg_gate_cfg_validate). */
#define RG_GATE_PERIOD_US_MIN     1000u
#define RG_GATE_PERIOD_US_MAX     100000u
#define RG_GATE_LEASE_PERIODS_MIN 2u
#define RG_GATE_LEASE_PERIODS_MAX 10u
#define RG_GATE_K_MIN             1u
#define RG_GATE_K_MAX             8u
#define RG_GATE_TOL_NS            1000000ull      /* default tol_ns: 1 ms, at most P/2 */
#define RG_GATE_HOLD_NS_MIN       1000000ull      /* hold_ns (A) in [1 ms, 60 s] */
#define RG_GATE_HOLD_NS_MAX       60000000000ull
#define RG_GATE_CAP_MAX           100.0f          /* caps finite and in (0, 100] */
#define RG_GATE_CAP_TOL           1e-4f           /* rg_gate.c passes RG_ROBOT_MAX_* + RG_GATE_CAP_TOL */
#define RG_GATE_REACT_BINS        8               /* react[]: range_age 0..6, last bin 7 or more */
#define RG_GATE_EV_LATCH_MAX      4               /* at most 3 latches happen in one call */

typedef struct {
    uint32_t period_us;     /* P: --period-us, 1000..100000; frames must carry the same value */
    uint32_t lease_periods; /* --lease-periods, 2..10 */
    uint32_t unlatch_k;     /* K: --unlatch-decisions, 1..8 */
    uint32_t spec_tag;      /* rg_gate_spec_tag(RG_SPEC_SHA256); must not be 0 */
    uint64_t period_ns;     /* = period_us * 1000 */
    uint64_t lease_ns;      /* L = lease_periods * period_ns + period_ns / 2 */
    uint64_t tol_ns;        /* how far a frame time may be after now; 0 .. period_ns / 2 */
    uint64_t hold_ns;       /* A: RG_PROPOSAL_MAX_AGE_NS, in [1 ms, 60 s] */
    uint64_t watchdog_ns;   /* W: RG_WATCHDOG_TIMEOUT_NS; start-up check L + P <= W */
    float vmax_mps;         /* speed cap: (double)vx*vx + (double)vy*vy <= (double)vmax*vmax */
    float wmax_radps;       /* yaw cap: |wz| <= wmax; both finite and in (0, 100] */
} rg_gate_cfg_t;

/* RGC1 frame contents (magic, version and CRC are written and checked by the codec). */
typedef struct {
    uint16_t flags;         /* RG_GATE_F_* */
    uint64_t cycle;         /* the guard's release index: >= 1, strictly increasing per process */
    uint64_t t_cycle_ns;    /* guard CLOCK_MONOTONIC at the start of control_step */
    uint64_t t_decided_ns;  /* the held decision's decision time (0 = none) */
    uint64_t t_prop_ns;     /* the proposal send-time estimate, clamped to [0, t_cycle] (0 = none) */
    uint32_t dec_seq;
    uint8_t decision;       /* 0 ACCEPT, 1 CLAMP, 2 REJECT, 3 STOP, 0xFF none (not checked) */
    uint8_t reason;         /* 0xFF none (not checked) */
    uint16_t range_age;     /* range_age_cycles; 0xFFFF = no valid range */
    float vx, vy, wz;       /* the final command, bit-copied */
    float range_m;          /* -1.0 if the range is not valid; diagnostics only */
    uint32_t period_us;
    uint32_t spec_tag;
    uint32_t ctl_misses;    /* the guard's miss counter (saturating) */
} rg_gate_cmd_t;

/* Gate state. Every field may hold any value: the single-step proofs assume nothing about it.
 * The code maintains LIVE => have_frame && writer != 0, and writer == 0 => LATCHED; and
 * latch_ns <= now_hw, writer_last_ok_ns <= now_hw. */
typedef struct {
    /* latch state */
    uint8_t state;               /* RG_GATE_LATCHED or RG_GATE_LIVE */
    uint8_t latch_reason;        /* RG_GATE_LATCH_*; NONE while LIVE */
    uint8_t have_frame;          /* a frame was accepted since the last latch */
    uint8_t fresh;               /* re-arm count: distinct decisions accepted since the last latch */
    uint64_t latch_ns;           /* gate time of the last latch: now_hw when it latched */
    uint64_t now_hw;             /* the largest `now` passed in since rg_gate_init (raised first by every entry point) */
    /* the last accepted frame (kept through latches for diagnostics) */
    uint32_t cmd[3];             /* vx, vy, wz as binary32 bit patterns */
    uint16_t cmd_flags;
    uint16_t range_age;
    uint32_t dec_seq;
    uint32_t range_bits;         /* range_m bit pattern */
    uint32_t guard_misses;       /* the frame's ctl_misses */
    uint64_t cmd_t_prop, cmd_t_decided, cmd_cycle;
    uint64_t refresh_ns;         /* min(t_cycle, now) of the last accepted frame: the lease runs from here */
    uint64_t accept_tick;        /* `ticks` when it was accepted */
    /* writer binding */
    uint32_t writer;             /* open_id of the bound writer; 0 = none */
    uint32_t writer_epoch;       /* binds since rg_gate_init (saturating); RGM1 carries the low 16 bits */
    uint64_t writer_last_ok_ns;  /* gate time of the bound writer's last accepted frame; 0 = none */
    uint64_t last_cycle;         /* order state of the bound writer, reset on every bind */
    uint64_t last_t_cycle;
    uint8_t final_seen;          /* the bound writer's FINAL frame was accepted */
    /* re-arm */
    uint64_t last_counted_t_dec; /* t_decided of the last counted decision; reset on bind only */
    uint32_t fresh_seq[RG_GATE_K_MAX];  /* dec_seq of each counted decision (UNLATCH event) */
    uint32_t boot_epoch;         /* rg_gate_boot_epoch(now) at rg_gate_init */
    /* counters (saturating) */
    uint64_t ticks;              /* rg_gate_tick calls */
    uint32_t accepted;
    uint32_t refused_bad, refused_cfg, refused_unsafe, refused_clock, refused_stale;  /* any open_id */
    uint32_t refused_order;      /* bound writer: cycle not increasing or t_cycle decreasing (STALE_FRAME) */
    uint32_t foreign;            /* BUSY: a valid frame from another open_id while the writer is alive */
    uint32_t foreign_bad;        /* refused frames from an open_id other than the bound writer */
    uint32_t bad_open_id;        /* frames with open_id 0 (a glue error; BUSY, nothing changes) */
    uint32_t takeovers;
    uint32_t closes;             /* closes of the bound writer */
    uint32_t closes_other;       /* closes of any other open_id: no effect */
    uint32_t latches[RG_GATE_LATCH_N];  /* per reason (START counts the init) */
    uint32_t latches_total;
    uint32_t unlatches;
    uint32_t fresh_ignored_old;  /* HELD frames after a latch whose decision is not later than it */
    /* diagnostics (no decision reads them) */
    uint32_t clock_future;       /* frames that decoded with t_cycle > now (accepted within tol or not) */
    int64_t lag_min_ns, lag_max_ns;  /* now - t_cycle of accepted frames (valid once accepted > 0) */
    uint32_t react[RG_GATE_REACT_BINS];  /* range_age of accepted ZONE_ZERO frames that stopped a moving PASS */
    uint16_t react_max;
    uint8_t hold_on;             /* hold tracking of the bound writer's frames (reset on bind) */
    uint64_t hold_t_dec, hold_start_cycle;
    uint32_t holds;              /* HOLD_END events */
    uint32_t hold_cycles_max;
} rg_gate_t;

/* What one entry point did, for the glue's event ring and urgent publication. Every entry
 * point clears it first; NULL may be passed. */
typedef struct {
    uint8_t zero_edge;           /* the numeric output dropped from non-zero to zero: publish URGENT now */
    uint8_t accepted;            /* the frame was accepted */
    uint8_t bound;               /* this call bound `writer` (BIND event) */
    uint8_t takeover;            /* ... replacing `prev_writer` after a TAKEOVER latch */
    uint8_t unlatched;           /* LATCHED -> LIVE (UNLATCH event) */
    uint8_t n_unlatch_seq;       /* the counted decisions' dec_seq, in order */
    uint8_t n_latch;             /* latches in this call, in order */
    uint8_t latch[RG_GATE_EV_LATCH_MAX];
    uint8_t react;               /* react[] was updated; react_age is the frame's range_age */
    uint8_t hold_end;            /* a held decision went stale: HOLD_FAILED with the same t_decided */
    uint16_t react_age;
    uint32_t hold_cycles;        /* HOLD_END: cycles from the decision's first HELD frame to HOLD_FAILED */
    uint32_t unlatch_seq[RG_GATE_K_MAX];
    uint32_t writer;             /* bound open_id after the call */
    uint32_t prev_writer;        /* bound open_id before the call */
} rg_gate_event_t;

typedef struct {
    float v[3];                  /* vx, vy, wz: the stored bits on PASS, else +0.0f */
    uint8_t reason;              /* RG_GATE_OUT_* */
    uint64_t valid_for_ns;       /* PASS: min(refresh + L, t_prop + A) - now; else 0 */
} rg_gate_out_t;

/* RGM1 datagram contents (magic, version, the reserved byte and the CRC are written by the
 * codec). Python: MOTOR_FMT = '<IHBBBBHIIIfffIIIfHHIHBBII'. */
typedef struct {
    uint8_t state, out_reason, latch_reason, fresh;
    uint16_t frame_flags;
    uint32_t boot_epoch, pub_seq, gate_tick;
    float vx, vy, wz;            /* bit-identical to the accepted command on PASS, else +0.0f */
    uint32_t valid_for_us;       /* floor(valid_for_ns / 1000), saturated; 0 unless PASS */
    uint32_t frame_cycle;        /* low 32 bits of the stored frame's cycle */
    uint32_t dec_seq;
    float range_m;
    uint16_t range_age, writer_epoch;
    uint32_t guard_misses;
    uint16_t ticks_since_frame;  /* ticks - accept_tick, saturating */
    uint8_t pub_kind;            /* RG_GATE_PUB_* */
    uint32_t latches;            /* all latches since start */
} rg_gate_motor_t;

/* ---- CRC-32 (zlib: reflected polynomial 0xEDB88320, init and final xor 0xFFFFFFFF) ---- */
uint32_t rg_gate_crc32(const uint8_t *p, size_t n);   /* rg_gate_crc32("123456789", 9) == 0xCBF43926 */
uint32_t rg_gate_crc32_table(uint8_t i);               /* entry i of the static const table (G7) */

/* First 8 hex digits of a SHA-256 hex string (exactly 64 hex digits, either case, then NUL)
 * as a number: "55b53048..." -> 0x55b53048. 0 on bad input (NULL, wrong length, non-hex);
 * a spec whose tag really is 0 is therefore refused too. */
uint32_t rg_gate_spec_tag(const char *sha256_hex);

/* RGM1 boot_epoch: now in ms, low 32 bits, | 1 (never 0). */
uint32_t rg_gate_boot_epoch(uint64_t now_ns);

/* Fills *c from the command line and gen/rg_config.h values, derives period_ns, lease_ns and
 * tol_ns = min(RG_GATE_TOL_NS, P/2), then returns rg_gate_cfg_validate(c). Pass the caps
 * with the tolerance already added (RG_ROBOT_MAX_SPEED_MPS + RG_GATE_CAP_TOL): the core does
 * no float arithmetic. The caller may change tol_ns afterwards and validate again. */
int rg_gate_cfg_init(rg_gate_cfg_t *c, uint32_t period_us, uint32_t lease_periods, uint32_t unlatch_k,
                     float vmax_mps, float wmax_radps, uint64_t hold_ns, uint64_t watchdog_ns, uint32_t spec_tag);

/* 0 iff: period_us in 1000..100000 and period_ns == period_us * 1000; lease_periods in 2..10
 * and lease_ns == lease_periods * period_ns + period_ns / 2; unlatch_k in 1..8;
 * tol_ns <= period_ns / 2; both caps finite and in (0, 100]; hold_ns in [1 ms, 60 s];
 * lease_ns + period_ns <= watchdog_ns (start-up check, exit 2 otherwise); spec_tag != 0.
 * Otherwise a negative code (rg_gate_cfg_error). */
int rg_gate_cfg_validate(const rg_gate_cfg_t *c);
const char *rg_gate_cfg_error(int rc);

/* ---- RGC1 codec ---- */
/* Writes exactly bytes 0..79: magic, version 1, the fields of *f as given (flags too), CRC. */
void rg_gate_cmd_encode(const rg_gate_cmd_t *f, uint8_t out[RG_GATE_CMD_LEN]);
/* Reads buf only if len == 80, then fills every field of *f (even when it then refuses);
 * otherwise *f is zeroed. OK iff len == 80, magic, version 1, flags bits 7..15 clear and the
 * CRC matches; else BAD_FRAME. */
int rg_gate_cmd_decode(const uint8_t *buf, size_t len, rg_gate_cmd_t *f);
/* The content checks of a decoded frame, in order (the first failing class is returned):
 *   BAD_FRAME    flag rules: reserved bits clear; exactly one class; NO_DECISION <=> t_decided
 *                == 0; NO_DECISION => t_prop == 0; SENSOR_ZERO, RANGE_CAPPED, ZONE_ZERO each
 *                imply HELD and at most one is set; FINAL => not HELD and no range bit; every
 *                component == 0.0f unless HELD without SENSOR_ZERO, ZONE_ZERO, FINAL (so a
 *                non-zero component implies that); cycle >= 1;
 *   CFG_MISMATCH period_us != c->period_us, or spec_tag != c->spec_tag, or spec_tag == 0;
 *   UNSAFE_CMD   a component non-finite, or the caps (rg_gate_within_caps) fail; for HELD:
 *                0 < t_prop <= t_decided, t_prop <= t_cycle and t_cycle - t_prop <= hold_ns;
 *   CLOCK        t_cycle or t_decided later than now + tol_ns;
 *   STALE_FRAME  now - t_cycle > lease_ns.
 * The per-writer order check is in rg_gate_apply. */
int rg_gate_cmd_check(const rg_gate_cfg_t *c, const rg_gate_cmd_t *f, uint64_t now);
/* The cap predicate: (double)vx*vx + (double)vy*vy <= (double)vmax*vmax (squares exact in
 * double) and |wz| <= wmax. False for NaN or inf. With -DRG_GATE_PROOF_UF the core's own
 * uses become an uninterpreted function (see pg_gate.c); this function stays the real one. */
int rg_gate_within_caps(const rg_gate_cfg_t *c, float vx, float vy, float wz);

/* ---- state machine (every call under the glue's mutex, `now` read just before it) ---- */
/* Every entry point below first raises now_hw to `now`, then runs EXPIRE; every latch is dated
 * at now_hw (see the time rule). */
/* LATCHED(START) at now (latch_ns = now_hw = now); every counter 0 except latches[START] =
 * latches_total = 1. */
void rg_gate_init(rg_gate_t *s, uint64_t now);
/* A write of len bytes from open_id (nonzero, unique per open): exactly
 * rg_gate_cmd_decode(buf, len, &f) followed by rg_gate_apply(s, c, open_id, rc, &f, now, ev). */
int rg_gate_on_write(rg_gate_t *s, const rg_gate_cfg_t *c, uint32_t open_id, const uint8_t *buf,
                     size_t len, uint64_t now, rg_gate_event_t *ev);
/* EXPIRE; any decode_rc other than OK counts as BAD_FRAME, else rg_gate_cmd_check. Then:
 *  - not the bound writer (or none bound): a refusal returns its class and changes nothing
 *    else; open_id 0 gets BUSY; a valid frame while the bound writer is alive gets BUSY; else
 *    TAKEOVER latch if a writer was bound, and bind (order state reset, writer_epoch + 1);
 *  - the bound writer: a refusal latches its class and returns it;
 *  - order: cycle > last_cycle and t_cycle >= last_t_cycle, else STALE_FRAME latch;
 *  - accept: store the frame, refresh = min(t_cycle, now), writer_last_ok = now; FINAL latches;
 *    while not LIVE, a HELD frame with t_decided > latch_ns and > last_counted_t_dec counts
 *    (fresh + 1) and the K-th count sets LIVE; a HELD frame with t_decided <= latch_ns is
 *    counted in fresh_ignored_old. */
int rg_gate_apply(rg_gate_t *s, const rg_gate_cfg_t *c, uint32_t open_id, int decode_rc,
                  const rg_gate_cmd_t *f, uint64_t now, rg_gate_event_t *ev);
/* close_ocb: EXPIRE; the bound writer's close latches CLOSE_CLEAN (its FINAL was accepted) or
 * CLOSE_ABRUPT and unbinds; any other open_id only counts closes_other. */
void rg_gate_on_close(rg_gate_t *s, const rg_gate_cfg_t *c, uint32_t open_id, uint64_t now, rg_gate_event_t *ev);
/* Lease timer: EXPIRE, then ticks + 1. */
void rg_gate_tick(rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now, rg_gate_event_t *ev);
/* EXPIRE alone (status read): latch LEASE if LIVE without a frame; if a frame was accepted
 * since the latch and now < refresh_ns latch CLOCK, or now - refresh_ns > L latch LEASE. */
void rg_gate_expire(rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now, rg_gate_event_t *ev);
/* SIGTERM / --seconds: EXPIRE, then latch STOP. */
void rg_gate_stop(rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now, rg_gate_event_t *ev);

/* Pure output at now (every RGM1 send and every status read), first match wins:
 *   LATCHED   state != LIVE
 *   LEASE     !have_frame, now < refresh_ns or now - refresh_ns > lease_ns
 *   ZERO_CMD  the stored frame is not HELD
 *   HOLD      now < cmd_t_prop or now - cmd_t_prop > hold_ns
 *   INVALID   a stored component is non-finite or the caps fail
 *   PASS      v = the stored bits (including -0.0f), valid_for_ns = min(L - (now - refresh_ns),
 *             A - (now - cmd_t_prop))
 * Not PASS: v = +0.0f, +0.0f, +0.0f and valid_for_ns = 0. */
void rg_gate_output(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now, rg_gate_out_t *o);
int rg_gate_nonzero(const rg_gate_out_t *o);   /* any component numerically != 0 */

/* ---- RGM1 ---- */
/* Fills *m from the state and an output computed at the same now (under the mutex); v and
 * valid_for_us are +0.0f / 0 unless o->reason is PASS. pub_seq is the glue's counter. */
void rg_gate_motor_fill(const rg_gate_t *s, const rg_gate_out_t *o, uint32_t pub_seq, uint8_t pub_kind,
                        rg_gate_motor_t *m);
/* Writes exactly bytes 0..71: magic, version 1, the fields, reserved byte 0, CRC. */
void rg_gate_motor_encode(const rg_gate_motor_t *m, uint8_t out[RG_GATE_MOTOR_LEN]);
/* For tests: OK iff len == 72, magic, version 1, reserved byte 0 and the CRC match. Fills *m
 * when len == 72, else zeroes it. */
int rg_gate_motor_decode(const uint8_t *buf, size_t len, rg_gate_motor_t *m);

const char *rg_gate_rc_name(int rc);
const char *rg_gate_latch_name(int r);
const char *rg_gate_out_name(int r);
#endif
