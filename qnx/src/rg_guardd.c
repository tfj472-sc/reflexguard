/*
 * rg_guardd — ReflexGuard safety domain daemon for QNX 8.0.
 *
 *  intake thread  (FIFO 50): UDP 47800 proposals -> rg_decide() -> UDP 47801 decisions
 *  sensor thread  (FIFO 55): UDP 47802 independent range sensor (float range_m, x, y)
 *  control thread (FIFO 60, pinned to last CPU): periodic high-resolution timer whose
 *      pulse carries priority 60 explicitly on a _NTO_CHF_FIXED_PRIORITY channel (our
 *      settings; ctl_prio_check() verifies SCHED_FIFO 60 every cycle);
 *      computes the command of each cycle from the last decision only while it is fresh,
 *      otherwise zero (fail-safe); every cycle it re-checks the newest range reading (zero
 *      when the range is invalid/stale, cap to that range's zone limit: tighten only) and
 *      its own policy/priority; counts its own deadline hits/misses. Without --gate that
 *      command is not sent anywhere (the sims apply the decisions on 47801). With --gate
 *      PATH it is handed to rg_gate, a separate process, as one 80-byte RGC1 frame per
 *      cycle: a lock-free slot plus a one-shot wake, so the loop does not wait for the gate.
 *  gate writer thread (FIFO 59, --gate only, pinned by --gate-cpu): makes the only open()
 *      and write() calls on PATH (rg_gate's /dev/rg_motor), newest frame first; it alone
 *      may block on the gate, and a missing gate does not stop the guard.
 *  perception thread (FIFO 52, explicit attrs, pinned off CPU 0 and the control CPU):
 *      UDP 47803 rg_perceptd status datagrams -> perception health
 *      (ABSENT / HEALTHY / DEGRADED / STALE); the intake tightens (never relaxes)
 *      each decision by that state, see docs/perception-link.md.
 *  main (FIFO 70): supervisor, prints statistics.
 *
 * Freshness without synchronised clocks: the intake learns a baseline, the smallest
 * (arrival - t_sent) of a trusted proposal so far; a proposal's age = (arrival - t_sent) - baseline.
 * Network delay variation shows up as age; an AI slowdown only if the sender stamps t_sent when it
 * captured its input (ours stamp it when they send: README Known limits). The arithmetic and its
 * limits (no overflow; a proposal stamped more than proposal_max_age ahead of the learned clock
 * relation is STALE; one baseline for all senders that never moves up) are in rg_freshness.h.
 */
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#ifdef __QNX__
#include <semaphore.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/syspage.h>
#endif
#include "rg_monitor.h"
#include "rg_privileges.h"
#include "rg_auth.h"
#include "rg_linkauth.h"
#include "rg_gate_core.h"
#include "rg_freshness.h"

#define NS 1000000000LL
static int64_t now_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (int64_t)t.tv_sec * NS + t.tv_nsec; }

static rg_config_t cfg;
static atomic_int stop_all;
static int port_in = 47800, port_out = 47801, port_sensor = 47802;
static long period_us = 10000; /* demo profile for QEMU; 1000 on bare metal */
static long tolerance_us = 10;
static int run_seconds = 0;    /* 0 = forever */
static int require_auth = 0;   /* --require-auth: only HMAC-verified proposals keep their source label */
static int drop_unauth = 0;    /* --drop-unauth (needs --require-auth): unauthenticated proposals get no decision */
static int sim_range = 1;      /* --no-sim-range: ignore the unauthenticated RNG1 feed on the proposal port */
/* Range independence: with --sensor-keyfile the sensor port accepts only 'RNS1' datagrams
 * {magic, seq, t_ns, range, x, y, 0} + 8-byte HMAC-SHA256 tag under a key that only the
 * sensor side holds, so the AI host cannot overwrite the range it is judged against
 * (tools/attack_range_spoof.py). --sensor-from limits the sender address as well. */
#define RNS1_SIZE 40
static uint8_t sensor_key[32]; static int sensor_auth = 0;
static uint32_t sensor_from = 0;          /* network byte order; 0 = any */
static uint32_t sensor_last_seq = 0; static int64_t sensor_last_ok_ns = 0;
static rg_keyring_t keyring;   /* loaded from --keyfile before privileges are dropped; read-only afterwards */
/* --decision-keyfile: every decision gets the link tag (rg_linkauth.h); intake thread only */
static rg_link_t decision_link; static int decision_auth = 0;
/* --clock-sync-ms S: proposal t_sent_ns and RNS1 t_ns are CLOCK_REALTIME, age = now - t
 * (rg_fresh_sync_age_ns), no learned baseline; RNS1 t_ns must rise for the daemon's lifetime */
static long clock_sync_ms = -1;   /* -1 = off */
/* --percept-keyfile: rg_perceptd status datagrams must carry the link tag (perception thread only) */
static rg_link_t percept_link; static int percept_auth = 0;
static uint64_t sensor_last_t = 0;
static long decide_deadline_ns = 500000; /* spec timing.monitor_deadline_us */
static long inject_delay_us = 0, inject_every = 0; /* test hook: exercise the DEADLINE path */
#define CTL_PRIO 60                    /* control thread: SCHED_FIFO 60 (docs/timing-design.md) */
#define RANGE_MAX_AGE_MS 200           /* range validity window, the same for intake and control loop */
/* float rounding of an earlier clamp is not a new cap: under RG_USE_SPEC main() sets this to the spec's
 * RG_SPEED_EPS_MPS through rg_spec_speed_eps() (gen/rg_config.h itself cannot be included in this file:
 * it and rg_monitor.h define types with the same names, see rg_spec_adapter.c); 1e-6f without the spec. */
static float ctl_speed_eps = 1e-6f;
#define CTL_RX_ERR_MAX 10              /* consecutive MsgReceivePulse failures (not EINTR) before exit(1) */
static int inject_pulse_inherit = 0;   /* --inject-pulse-prio-inherit, TEST ONLY: re-creates the old timer
                                        * pulse (SIGEV_PULSE_PRIO_INHERIT, non-fixed channel) to exercise the
                                        * ctl_prio_bad self-check; never use in operation */

/* perception link (docs/perception-link.md). Thresholds are command-line options. */
static int port_percept = 47803;      /* --percept-port */
static long percept_period_ms = 100;  /* --percept-period-ms: rg_perceptd period; HEALTHY needs a status within 2 periods */
static long percept_stale_ms = 300;   /* --percept-stale-ms: no status for longer -> STALE */
static int percept_window = 10;       /* --percept-window N (1..32): a bad frame among the last N -> DEGRADED */
static long percept_cpu_us = 40000;   /* --percept-cpu-us: frame cpu_us at/above this counts as bad (spec perception_budget_us; 0 = off) */
static int percept_required = 0;      /* --perception-required: STALE -> REJECT/SENSOR_INVALID instead of a cap */
static int percept_cpu = -1;          /* --percept-cpu N: CPU for the perception thread (-1 auto: ncpu-2 when ncpu >= 4) */
enum { PS_ABSENT = 0, PS_HEALTHY, PS_DEGRADED, PS_STALE };
static const char *ps_name(int s) { static const char *n[] = {"ABSENT", "HEALTHY", "DEGRADED", "STALE"}; return s >= 0 && s < 4 ? n[s] : "?"; }
#define RG_PST_LEN 48

/* shared state (guarded by mutex; writers are the intake and sensor threads) */
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
/* rel: the control loop's release index (st.ctl_rel), read before the sample's time stamp, so
 * that the age it gives (gate frames: range_age) can only be overstated, never understated */
static struct { float range_m, x, y; int64_t t_ns; long rel; } sensor = { -1.0f, 0, 0, 0, 0 };
/* t_ns: decision time (0 = never decided); t_prop_ns: local-clock estimate of when the proposal was
 * sent (arrival - max(age, 0)); the control loop holds the decision only while it is fresh from there */
static struct { rg_decision_t d; int64_t t_ns, t_prop_ns; } last;
static rg_fresh_t fresh;   /* the intake's clock-offset baseline (rg_freshness.h); zero = nothing learned yet */
/* replay protection, one stream per key_id (slot RG_AUTH_MAX_KEYS = unauthenticated) so the
 * operator console and the planner, which number their proposals independently, do not
 * refuse each other's packets */
static uint32_t last_seq[RG_AUTH_MAX_KEYS + 1]; static int64_t last_seq_t_ns[RG_AUTH_MAX_KEYS + 1];
/* perception health (writer: perception thread; reader: intake). bad_hist bit i = frame i back was bad. */
static struct { int64_t rx_ns; uint32_t bad_hist; uint32_t last_frame; int have; uint8_t label; } percept;

static struct {
    atomic_long proposals, by_decision[4], by_reason[12], bad_len, replays, deadline_overrides;
    atomic_long auth_ok, auth_fail, auth_untagged, sim_range_dropped;
    atomic_long auth_dropped;   /* --drop-unauth: unauthenticated proposals dropped */
    atomic_long sensor_ok, sensor_legacy, sensor_bad_auth, sensor_replay, sensor_wrong_src;
    atomic_long sensor_stale;   /* --clock-sync-ms: RNS1 outside the age window */
    atomic_long percept_link_refused;   /* --percept-keyfile: status datagrams without a valid tag (also ignored) */
    atomic_long ctl_cycles, ctl_misses, ctl_stale_zeroed;
    atomic_long decide_ns_max, decide_ns_sum;
    atomic_long ctl_late_max_ns;
    atomic_long percept_rx, percept_ignored, percept_bad_frames, percept_gaps;
    atomic_long percept_caps, percept_stale_rejects, percept_by_state[4];
    atomic_long percept_lbl_decisions[3], percept_lbl_caps[3]; /* by label of the last status (0 clean, 1 sponge, 2 other): test evidence */
    atomic_int percept_pin_rc, percept_prio_rc;
    /* control-loop self-checks (appended at the end of STATS) */
    atomic_long ctl_prio_bad, ctl_prio_min;        /* cycles not SCHED_FIFO at CTL_PRIO; lowest priority seen */
    atomic_long ctl_range_caps, ctl_sensor_zeroed; /* fresh-range re-check: commands capped / zeroed */
    atomic_long ctl_overruns;                      /* releases skipped after a cycle ran >= 1 period late: cycles that never ran */
    /* gate hook (--gate). ctl_rel is the release index of the current cycle: + 1 + skipped
     * releases per cycle (ctl_account), 1 at the first cycle; not printed. The gate_* counters
     * are appended to STATS only with --gate. */
    atomic_long ctl_rel;
    atomic_long gate_posts, gate_writes, gate_refused, gate_foreign, gate_errors, gate_busy, gate_nofd;
    atomic_long gate_opens, gate_open_fail, gate_wake_err, gate_torn, gate_write_us_max;
    atomic_int gate_pin_rc, gate_prio_rc;
} st;

static void amax(atomic_long *a, long v) { long o = atomic_load(a); while (v > o && !atomic_compare_exchange_weak(a, &o, v)) {} }
static void amin(atomic_long *a, long v) { long o = atomic_load(a); while (v < o && !atomic_compare_exchange_weak(a, &o, v)) {} }

static int set_prio(int prio) {
    struct sched_param sp = { .sched_priority = prio };
    return pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
}

static int pin_last_cpu(void) {
#ifdef __QNX__
    int n = _syspage_ptr->num_cpu;
    unsigned mask = 1u << (n - 1);
    return ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)mask) == -1 ? -errno : 0;
#else
    return 0;
#endif
}

static int udp_bind(int port) {
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) { perror("socket"); exit(1); }
    struct sockaddr_in a; memset(&a, 0, sizeof a);
    a.sin_family = AF_INET; a.sin_port = htons((uint16_t)port); a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(s, (struct sockaddr *)&a, sizeof a) < 0) { perror("bind"); exit(1); }
    struct timeval tv = { 0, 200000 }; /* wake periodically to check stop_all */
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    return s;
}

static void *sensor_thread(void *arg) {
    (void)arg; set_prio(55);
    int s = udp_bind(port_sensor);
    uint8_t b[64];
    while (!atomic_load(&stop_all)) {
        struct sockaddr_in from; socklen_t fl = sizeof from;
        ssize_t n = recvfrom(s, b, sizeof b, 0, (struct sockaddr *)&from, &fl);
        if (n < 12) continue;
        if (sensor_from && from.sin_addr.s_addr != sensor_from) { atomic_fetch_add(&st.sensor_wrong_src, 1); continue; }
        float r, x, y;
        int64_t back = 0;   /* --clock-sync-ms: the reading's age at arrival (its range age counts from then) */
        if (sensor_auth) {
            if (n != RNS1_SIZE || b[0] != 'R' || b[1] != 'N' || b[2] != 'S' || b[3] != '1') {
                atomic_fetch_add(&st.sensor_legacy, 1); continue;      /* unauthenticated format: dropped */
            }
            uint8_t mac[32];
            rg_hmac_sha256(sensor_key, sizeof sensor_key, b, 32, mac);
            if (!rg_auth_ct_equal(mac, b + 32, 8)) { atomic_fetch_add(&st.sensor_bad_auth, 1); continue; }
            uint32_t seq; memcpy(&seq, b + 4, 4);
            int64_t t = now_ns();
            if (clock_sync_ms >= 0) {
                /* t_ns must rise for the daemon's lifetime and be fresh on CLOCK_REALTIME */
                uint64_t tr; memcpy(&tr, b + 8, 8);
                if (tr <= sensor_last_t) { atomic_fetch_add(&st.sensor_replay, 1); continue; }
                back = rg_fresh_sync_age_ns(rg_link_realtime_ns(), tr, (int64_t)RANGE_MAX_AGE_MS * 1000000, (int64_t)clock_sync_ms * 1000000);
                if (back < 0) { atomic_fetch_add(&st.sensor_stale, 1); continue; }
                sensor_last_t = tr;
            }
            /* replay protection: seq must increase while the stream is live; resync after 1 s */
            else if (sensor_last_ok_ns && t - sensor_last_ok_ns < 1000000000LL && seq <= sensor_last_seq) {
                atomic_fetch_add(&st.sensor_replay, 1); continue;
            }
            sensor_last_seq = seq; sensor_last_ok_ns = t;
            memcpy(&r, b + 16, 4); memcpy(&x, b + 20, 4); memcpy(&y, b + 24, 4);
        } else {
            atomic_fetch_add(&st.sensor_legacy, 1);                 /* accepted: demo mode, unauthenticated */
            memcpy(&r, b, 4); memcpy(&x, b + 4, 4); memcpy(&y, b + 8, 4);
        }
        atomic_fetch_add(&st.sensor_ok, 1);
        long rel = atomic_load(&st.ctl_rel);
        pthread_mutex_lock(&mu);
        sensor.range_m = r; sensor.x = x; sensor.y = y; sensor.t_ns = now_ns() - back; sensor.rel = rel;
        pthread_mutex_unlock(&mu);
    }
    close(s); return NULL;
}

/* ---------------- perception link ------------------------------------------------------
 * rg_perceptd publishes one 48-byte status datagram per frame (docs/perception-budget.md):
 *   0 magic "RGP1" | 4 u16 version=1 | 6 u16 flags (bit1 cpu_cutoff, bit2 degraded, bit4 late)
 *   8 u32 frame_id | 20 u32 n_out | 24 u8 truncated | 25 u8 degraded | 28 u32 cpu_us | 32 u32 latency_us
 * Anything with another length, magic or version is ignored (counted). */
static uint32_t le32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

static int pin_cpu(int cpu) {
#ifdef __QNX__
    int n = _syspage_ptr->num_cpu;
    if (cpu < 0) cpu = n >= 4 ? n - 2 : -1;                 /* auto: not CPU 0, not the control CPU (last) */
    if (cpu <= 0 || cpu >= n || (n >= 2 && cpu == n - 1)) return 1; /* refuse CPU 0 / control CPU: stay unpinned */
    unsigned mask = 1u << cpu;
    return ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)mask) == -1 ? -errno : 0;
#else
    (void)cpu; return 0;
#endif
}

static void *perception_thread(void *arg) {
    (void)arg; /* priority comes from the explicit attributes set by main() */
    atomic_store(&st.percept_pin_rc, pin_cpu(percept_cpu));
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in a; memset(&a, 0, sizeof a);
    a.sin_family = AF_INET; a.sin_port = htons((uint16_t)port_percept); a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (s < 0 || bind(s, (struct sockaddr *)&a, sizeof a) < 0) {
        /* not fatal: the state stays ABSENT (or STALE-rejects under --perception-required) */
        fprintf(stderr, "rg_guardd: perception port %d: %s (perception link off)\n", port_percept, strerror(errno));
        if (s >= 0) close(s);
        return NULL;
    }
    struct timeval tv = { 0, 200000 };
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    uint8_t b[128];
    while (!atomic_load(&stop_all)) {
        ssize_t n = recv(s, b, sizeof b, 0);
        if (n < 0) continue;
        if (percept_auth) {   /* tag, rising t_ns and, with --clock-sync-ms, |now - t_ns| <= S + percept_stale_ms */
            int64_t win = clock_sync_ms >= 0 ? ((int64_t)clock_sync_ms + percept_stale_ms) * 1000000 : -1;
            if (rg_link_verify(&percept_link, b, (size_t)n, RG_PST_LEN, rg_link_realtime_ns(), win) != RG_LINK_OK) {
                atomic_fetch_add(&st.percept_link_refused, 1); atomic_fetch_add(&st.percept_ignored, 1); continue;
            }
            n = RG_PST_LEN;
        }
        if (n != RG_PST_LEN || b[0] != 'R' || b[1] != 'G' || b[2] != 'P' || b[3] != '1' || (b[4] | b[5] << 8) != 1) {
            atomic_fetch_add(&st.percept_ignored, 1); continue;
        }
        int64_t t = now_ns();
        unsigned flags = (unsigned)(b[6] | b[7] << 8);
        uint32_t frame = le32(b + 8), cpu_us = le32(b + 28);
        int bad = b[24] != 0 || b[25] != 0 || (flags & (2u | 4u | 16u)) != 0 ||
                  (percept_cpu_us > 0 && (long)cpu_us >= percept_cpu_us);
        pthread_mutex_lock(&mu);
        /* a frame-id gap means rg_perceptd dropped periods (overrun): also a bad frame.
         * A smaller id is taken as a restart of the sender. */
        int gap = percept.have && frame > percept.last_frame + 1u;
        uint32_t shift = gap ? (frame - percept.last_frame > 32u ? 32u : frame - percept.last_frame) : 1u;
        uint32_t hist = shift >= 32u ? 0u : percept.bad_hist << shift;
        /* the missed frames and this one: all bad on a gap; otherwise just this frame's verdict */
        if (gap) hist |= shift >= 32u ? 0xFFFFFFFFu : (1u << shift) - 1u;
        else hist |= (uint32_t)bad;
        percept.bad_hist = hist;
        percept.last_frame = frame; percept.rx_ns = t; percept.have = 1; percept.label = b[27] < 3 ? b[27] : 2;
        pthread_mutex_unlock(&mu);
        atomic_fetch_add(&st.percept_rx, 1);
        if (bad) atomic_fetch_add(&st.percept_bad_frames, 1);
        if (gap) atomic_fetch_add(&st.percept_gaps, 1);
    }
    close(s); return NULL;
}

/* caller holds mu */
static int percept_state_locked(int64_t t) {
    if (!percept.have) return PS_ABSENT;
    int64_t age = t - percept.rx_ns;
    if (age > (int64_t)percept_stale_ms * 1000000LL) return PS_STALE;
    uint32_t mask = percept_window >= 32 ? 0xFFFFFFFFu : (1u << percept_window) - 1u;
    if ((percept.bad_hist & mask) || age > 2LL * percept_period_ms * 1000000LL) return PS_DEGRADED;
    return PS_HEALTHY;
}

/* caller holds mu. The one range-validity rule, used by the intake (for rg_decide()) and by
 * the control loop: received at least once, at most RANGE_MAX_AGE_MS old, finite, >= 0. */
static int range_valid_locked(int64_t t) {
    int64_t age_ms = (t - sensor.t_ns) / 1000000;
    return sensor.t_ns > 0 && age_ms <= RANGE_MAX_AGE_MS && isfinite(sensor.range_m) && sensor.range_m >= 0;
}

/* zone limit of the zone a range falls in: the same cfg table and first-match rule as
 * rg_decide() (rg_monitor.c zone_limit(); duplicated here so rg_monitor.c/.h stay unchanged) */
static float zone_limit_cfg(float range) {
    for (int i = 0; i < cfg.n_zones && i < RG_MAX_ZONES; i++)
        if (range >= cfg.zones[i].min_distance_m) return cfg.zones[i].max_speed_mps;
    return 0.0f;
}

/* zone limit one level stricter than the zone the measured range falls in */
static float stricter_zone_limit(float range) {
    for (int i = 0; i < cfg.n_zones && i < RG_MAX_ZONES; i++)
        if (range >= cfg.zones[i].min_distance_m)
            return i + 1 < cfg.n_zones && i + 1 < RG_MAX_ZONES ? cfg.zones[i + 1].max_speed_mps : 0.0f;
    return 0.0f;
}

/* Only ever tightens: STOP/REJECT pass unchanged; ACCEPT/CLAMP may become CLAMP (lower speed) or REJECT. */
static void percept_apply(int ps, rg_decision_t *d) {
    if (d->decision != RG_ACCEPT && d->decision != RG_CLAMP) return;
    if (ps == PS_HEALTHY || (ps == PS_ABSENT && !percept_required)) return;
    float v = sqrtf(d->vx * d->vx + d->vy * d->vy);
    if (percept_required && (ps == PS_STALE || ps == PS_ABSENT)) {
        if (v <= 0.0f && d->wz == 0.0f) return; /* standing still needs no perception */
        d->decision = RG_REJECT; d->reason = RG_R_SENSOR_INVALID; d->vx = d->vy = d->wz = 0.0f;
        atomic_fetch_add(&st.percept_stale_rejects, 1);
        return;
    }
    /* DEGRADED, or STALE when perception is not required */
    float cap = stricter_zone_limit(d->range_m);
    if (v > cap || (cap <= 0.0f && d->wz != 0.0f)) {
        float k = (cap > 0.0f && v > 0.0f) ? cap / v : 0.0f;
        d->decision = RG_CLAMP; d->reason = RG_R_ZONE_LIMIT; d->vx *= k; d->vy *= k; d->wz *= k;
        atomic_fetch_add(&st.percept_caps, 1);
    }
}

static void *intake_thread(void *arg) {
    (void)arg; set_prio(50);
    int s = udp_bind(port_in);
    int so = socket(AF_INET, SOCK_DGRAM, 0);
    uint8_t b[256], out[RG_DECISION_SIZE + RG_LINK_TRAILER];
    while (!atomic_load(&stop_all)) {
        struct sockaddr_in from; socklen_t fl = sizeof from;
        ssize_t n = recvfrom(s, b, sizeof b, 0, (struct sockaddr *)&from, &fl);
        if (n < 0) continue;
        long rel = atomic_load(&st.ctl_rel); /* RNG1 range: release index read before the arrival stamp */
        int64_t arrival = now_ns();
        uint64_t arrival_rt = clock_sync_ms >= 0 ? rg_link_realtime_ns() : 0;
        /* Demo-sim range feed on the proposal port: 24 B 'RNG1' {magic,seq,t_ns,range_m,crc}.
         * On real hardware the range comes from the sensor thread (own sensor), not from Linux. */
        if (n == 24 && b[0] == 'R' && b[1] == 'N' && b[2] == 'G' && b[3] == '1') {
            if (!sim_range) { atomic_fetch_add(&st.sim_range_dropped, 1); continue; }
            uint32_t crc; memcpy(&crc, b + 20, 4);
            if (rg_crc32(b, 20) == crc) {
                float r; memcpy(&r, b + 16, 4);
                pthread_mutex_lock(&mu); sensor.range_m = r; sensor.t_ns = arrival; sensor.rel = rel; pthread_mutex_unlock(&mu);
            }
            continue;
        }
        atomic_fetch_add(&st.proposals, 1);
        rg_proposal_t p; rg_observation_t o; rg_decision_t d; memset(&d, 0, sizeof d);
        if (rg_decode_proposal(b, (size_t)n, &p) != 0) { atomic_fetch_add(&st.bad_len, 1); continue; }
        /* Authenticate BEFORE anything trusts the packet (clock-offset learning, replay state,
         * rg_decide). The source label is replaced by the one the key is bound to; a packet
         * that fails verification is source=UNKNOWN, which rg_decide() never lets move.
         * Without --require-auth, untagged legacy packets keep their label (CRC-only, as before),
         * but a packet that carries a tag and fails it is still demoted to UNKNOWN. */
        int auth_src = RG_SRC_UNKNOWN;
        int auth_st = rg_auth_verify(b, &keyring, &auth_src); /* CRC/magic are rg_decide()'s job */
        int authed = auth_st == RG_AUTH_OK;
        if (authed) { atomic_fetch_add(&st.auth_ok, 1); p.source = (uint8_t)auth_src; }
        else if (auth_st == RG_AUTH_ERR_NO_TAG && !require_auth) atomic_fetch_add(&st.auth_untagged, 1);
        else { atomic_fetch_add(&st.auth_fail, 1); p.source = RG_SRC_UNKNOWN; }
        /* --drop-unauth: no decision, no clock or seq learning, so the held decision stays */
        if (drop_unauth && !authed) { atomic_fetch_add(&st.auth_dropped, 1); continue; }
        int trusted = p.crc_ok && p.magic == RG_PROPOSAL_MAGIC && (authed || !require_auth);
        int stream = authed ? b[RG_AUTH_OFF_KEY_ID] : RG_AUTH_MAX_KEYS;
        pthread_mutex_lock(&mu);
        /* only trusted packets may teach the clock offset (an untrusted far-future t_sent would
         * otherwise make every genuine proposal look stale). No overflow for any t_sent; a t_sent
         * >= 2^63 is STALE and teaches nothing; a trusted proposal more than proposal_max_age
         * ahead of the learned baseline is STALE and still lowers it, so no proposal is ever
         * fresher than under the plain minimum (rg_freshness.h: poisoned and future-dated stamps) */
        int64_t age = clock_sync_ms >= 0   /* --clock-sync-ms: absolute age, no baseline */
            ? rg_fresh_sync_age_ns(arrival_rt, p.t_sent_ns, (int64_t)cfg.proposal_max_age_ms * 1000000, (int64_t)clock_sync_ms * 1000000)
            : rg_fresh_age_ns(&fresh, arrival, p.t_sent_ns, trusted, (int64_t)cfg.proposal_max_age_ms * 1000000);
        o.range_m = sensor.range_m; o.robot_x_m = sensor.x; o.robot_y_m = sensor.y;
        o.range_valid = range_valid_locked(arrival);
        int pstate = percept_state_locked(arrival); /* perception health snapshot, same lock */
        int plabel = percept.have ? percept.label : -1;
        pthread_mutex_unlock(&mu);
        o.age_us = rg_fresh_age_us(age);   /* STALE: 0xFFFFFFFF, older than any proposal_max_age_ms */
        /* when the proposal was sent, on our clock: the hold window starts here, not at the decision */
        int64_t t_prop = rg_fresh_sent_ns(arrival, age);
        /* Replay: a sequence number not greater than the last good one is refused while the
         * stream is live (> 1 s of silence allows a sender restart; its old timestamps are
         * then still caught by the freshness check). CRC is not authentication: see docs. */
        int replay = 0;
        pthread_mutex_lock(&mu);
        if (trusted) { /* forged packets must not advance last_seq (seq=0xFFFFFFFF would block the real sender) */
            if (last_seq_t_ns[stream] && p.seq <= last_seq[stream] && arrival - last_seq_t_ns[stream] < 1000000000LL) replay = 1;
            else { last_seq[stream] = p.seq; last_seq_t_ns[stream] = arrival; }
        }
        pthread_mutex_unlock(&mu);
        int64_t t0 = now_ns();
        rg_decide(&cfg, &p, &o, &d);
        if (inject_every > 0 && (atomic_load(&st.proposals) % inject_every) == 0) {
            int64_t until = now_ns() + inject_delay_us * 1000LL; while (now_ns() < until) {} /* busy: simulated overrun */
        }
        /* A decision that took longer than its deadline is not used for motion: the
         * world may have changed meanwhile. STOP stays STOP; anything else -> REJECT/DEADLINE. */
        if (now_ns() - t0 > decide_deadline_ns && d.decision != RG_STOP) {
            d.decision = RG_REJECT; d.reason = RG_R_DEADLINE; d.vx = d.vy = d.wz = 0.0f;
            atomic_fetch_add(&st.deadline_overrides, 1);
        }
        if (replay && d.decision != RG_STOP) {
            d.decision = RG_REJECT; d.reason = RG_R_STALE; d.vx = d.vy = d.wz = 0.0f;
            atomic_fetch_add(&st.replays, 1);
        }
        /* perception link: tighten only (cap one zone level stricter, or REJECT when required and stale) */
        long caps0 = atomic_load(&st.percept_caps);
        percept_apply(pstate, &d);
        atomic_fetch_add(&st.percept_by_state[pstate & 3], 1);
        if (plabel >= 0) {
            atomic_fetch_add(&st.percept_lbl_decisions[plabel], 1);
            if (atomic_load(&st.percept_caps) != caps0) atomic_fetch_add(&st.percept_lbl_caps[plabel], 1);
        }
        int64_t t1 = now_ns();
        d.decide_ns = (uint32_t)(t1 - t0);
        d.t_decided_ns = (uint64_t)t1;
        amax(&st.decide_ns_max, (long)d.decide_ns);
        atomic_fetch_add(&st.decide_ns_sum, (long)d.decide_ns);
        atomic_fetch_add(&st.by_decision[d.decision & 3], 1);
        if (d.reason < 12) atomic_fetch_add(&st.by_reason[d.reason], 1);
        pthread_mutex_lock(&mu); last.d = d; last.t_ns = t1; last.t_prop_ns = t_prop; pthread_mutex_unlock(&mu);
        rg_encode_decision(&d, out);
        size_t outn = decision_auth ? rg_link_sign(&decision_link, out, RG_DECISION_SIZE, rg_link_realtime_ns()) : RG_DECISION_SIZE;
        from.sin_port = htons((uint16_t)port_out);
        sendto(so, out, outn, 0, (struct sockaddr *)&from, sizeof from);
    }
    close(s); close(so); return NULL;
}

/* ---------------- gate hook (--gate PATH) ----------------------------------------------
 * Every control cycle the control thread encodes one 80-byte RGC1 frame (rg_gate_core.h)
 * into a single-producer seqlock slot and posts a one-shot wake; the gate writer thread
 * makes the only open()/write() calls on PATH. On QNX the control thread gains no lock, no
 * IPC, no open()/write(), no printf and no allocation: one struct fill, one 76-byte table
 * CRC, 22 atomic stores into the slot, one atomic exchange and at most one sem_post per
 * cycle (a process-private semaphore: the post does not block; with gw_pending the count
 * stays <= 1, so a stuck writer cannot grow a queue). Host builds wake the writer with a
 * mutex + condvar instead (macOS has no unnamed semaphores; no real-time claim is made for
 * host builds). The newest frame wins: a writer that falls behind skips frames (gate_busy),
 * and no frame is written twice. A missing, refusing or stopped gate does not make rg_guardd
 * exit: without frames the gate's lease runs out and its output is zero anyway. */
#define GATE_PRIO 59                     /* writer: below the control loop (60), above sensor (55) */
#define GATE_REOPEN_NS 100000000LL       /* open() at most every 100 ms, also after an error */
#define GATE_WAIT_NS 100000000L          /* wake wait timeout: the slot is re-read at least every 100 ms */
#define GATE_SLOT_RETRIES 4              /* seqlock read retries before gate_torn */
static const char *gate_path = NULL;     /* --gate PATH: rg_gate's /dev/rg_motor[_SFX] (host smoke: a FIFO) */
static int gate_cpu = -1;                /* --gate-cpu N; -1 = auto (see gate_pin) */
static int gate_on = 0;                  /* writer thread running: control_step publishes (set before the control thread starts) */
static uint32_t gate_spec_tag = 0;       /* rg_gate_spec_tag(rg_spec_sha256()); 0 without RG_USE_SPEC (rg_gate refuses it) */
static struct { atomic_uint seq; atomic_uint w[20]; } gslot;   /* 20 x 4 = 80 bytes; seq odd while writing */
static atomic_ulong g_posted, g_taken;   /* cycle of the newest published / taken frame */
static atomic_int gw_pending;            /* one outstanding wake at most */
static atomic_int gw_final_done;         /* the FINAL frame was written (write() returned 80): STATS gate_final */
#ifdef __QNX__
static sem_t gw_sem;
#else
static pthread_mutex_t gw_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t gw_cv = PTHREAD_COND_INITIALIZER;
static int gw_flag;
#endif

static uint32_t gate_sat32(long v) { return v <= 0 ? 0u : (unsigned long)v > UINT32_MAX ? UINT32_MAX : (uint32_t)v; }
static uint16_t gate_le16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint64_t gate_le64(const uint8_t *p) { return (uint64_t)le32(p) | (uint64_t)le32(p + 4) << 32; }

static void gate_nap(void) { struct timespec ts = { 0, 10000000 }; nanosleep(&ts, NULL); }  /* 10 ms */

/* control thread. QNX: sem_post, which does not block; host: mutex + condvar */
static void gate_wake(void) {
#ifdef __QNX__
    if (sem_post(&gw_sem) != 0) atomic_fetch_add(&st.gate_wake_err, 1);
#else
    if (pthread_mutex_lock(&gw_mu) != 0) { atomic_fetch_add(&st.gate_wake_err, 1); return; }
    gw_flag = 1;
    int rc = pthread_cond_signal(&gw_cv);
    pthread_mutex_unlock(&gw_mu);
    if (rc != 0) atomic_fetch_add(&st.gate_wake_err, 1);
#endif
}

/* writer thread: the wake, or GATE_WAIT_NS; it never spins on an unexpected error */
static void gate_wait(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0) { gate_nap(); return; }
    ts.tv_nsec += GATE_WAIT_NS;
    if (ts.tv_nsec >= NS) { ts.tv_sec += 1; ts.tv_nsec -= NS; }
#ifdef __QNX__
    for (;;) {
        if (sem_timedwait(&gw_sem, &ts) == 0) return;
        if (errno == EINTR) continue;
        if (errno != ETIMEDOUT) gate_nap();
        return;
    }
#else
    if (pthread_mutex_lock(&gw_mu) != 0) { gate_nap(); return; }
    int rc = 0;
    while (!gw_flag && rc == 0) rc = pthread_cond_timedwait(&gw_cv, &gw_mu, &ts);
    gw_flag = 0;
    pthread_mutex_unlock(&gw_mu);
    if (rc != 0 && rc != ETIMEDOUT) gate_nap();
#endif
}

/* Single producer: the control thread (also for FINAL). The final seq store is seq_cst (a
 * release store is enough for the seqlock itself): with the writer's seq_cst clearing of
 * gw_pending and its seq_cst first load, a publish that finds a wake still pending is always
 * seen by the writer's next slot read, so a coalesced wake cannot hide the newest frame. */
static void gate_publish(const uint8_t f[RG_GATE_CMD_LEN], uint64_t cycle) {
    unsigned s = atomic_load_explicit(&gslot.seq, memory_order_relaxed);
    atomic_store_explicit(&gslot.seq, s + 1u, memory_order_relaxed);        /* odd: writing */
    atomic_thread_fence(memory_order_release);
    for (int i = 0; i < 20; i++) atomic_store_explicit(&gslot.w[i], le32(f + 4 * i), memory_order_relaxed);
    atomic_store_explicit(&gslot.seq, s + 2u, memory_order_seq_cst);        /* even: stable */
    if (atomic_load(&g_taken) < atomic_load(&g_posted)) atomic_fetch_add(&st.gate_busy, 1); /* previous frame overwritten */
    atomic_store(&g_posted, cycle);
    atomic_fetch_add(&st.gate_posts, 1);
    if (!atomic_exchange(&gw_pending, 1)) gate_wake();
}

/* Writer: 1 = f holds a stable frame; 0 = nothing published yet; -1 = still torn after the retries.
 * "Nothing published" is read from the frame (the slot starts zeroed; every frame starts with
 * the RGC1 magic), not from seq == 0: seq wraps to 0 at the end of the 2^31-th publish. */
static int gate_read_slot(uint8_t f[RG_GATE_CMD_LEN]) {
    for (int k = 0; k <= GATE_SLOT_RETRIES; k++) {
        uint32_t w[20];
        unsigned s0 = atomic_load_explicit(&gslot.seq, memory_order_seq_cst);
        for (int i = 0; i < 20; i++) w[i] = atomic_load_explicit(&gslot.w[i], memory_order_relaxed);
        atomic_thread_fence(memory_order_acquire);
        unsigned s1 = atomic_load_explicit(&gslot.seq, memory_order_relaxed);
        if (s0 != s1 || (s0 & 1u) != 0u) continue;
        if (w[0] != RG_GATE_CMD_MAGIC) return 0;
        for (int i = 0; i < 20; i++)
            for (int j = 0; j < 4; j++) f[4 * i + j] = (uint8_t)(w[i] >> (8 * j));
        return 1;
    }
    return -1;
}

/* Builds and publishes the RGC1 frame of one cycle (control thread only). flags: the branch
 * of control_step that produced (vx, vy, wz); the components are bit-copied. */
static void gate_send(unsigned flags, uint64_t cycle, int64_t t, const rg_decision_t *d, int64_t t_dec, int64_t t_prop,
                      float vx, float vy, float wz, int range_ok, float range, long rel) {
    const int none = (flags & RG_GATE_F_NO_DECISION) != 0u;   /* set exactly when t_dec <= 0 */
    rg_gate_cmd_t f;
    memset(&f, 0, sizeof f);
    f.flags = (uint16_t)flags;
    f.cycle = cycle;
    f.t_cycle_ns = t > 0 ? (uint64_t)t : 0u;
    f.t_decided_ns = none ? 0u : (uint64_t)t_dec;                           /* unclamped */
    /* clamped to [0, t]: t was read before mu, so a decision stored in between can carry a later
     * arrival; the clamp keeps the frame consistent and can only make the gate's hold check stricter */
    f.t_prop_ns = none || t_prop <= 0 ? 0u : (uint64_t)(t_prop < t ? t_prop : t);
    f.dec_seq = d->seq;
    f.decision = none ? 0xFF : d->decision;
    f.reason = none ? 0xFF : d->reason;
    /* release indices since the range sample arrived; 0xFFFF = no valid range (a valid range
     * saturates at 0xFFFE so that the two cannot be confused) */
    const uint64_t r = rel > 0 ? (uint64_t)rel : 0u;
    f.range_age = !range_ok ? (uint16_t)0xFFFFu : cycle <= r ? (uint16_t)0u
                : cycle - r >= 0xFFFEu ? (uint16_t)0xFFFEu : (uint16_t)(cycle - r);
    f.vx = vx; f.vy = vy; f.wz = wz;
    f.range_m = range_ok ? range : -1.0f;
    f.period_us = gate_sat32(period_us);
    f.spec_tag = gate_spec_tag;
    f.ctl_misses = gate_sat32(atomic_load(&st.ctl_misses));
    uint8_t b[RG_GATE_CMD_LEN];
    rg_gate_cmd_encode(&f, b);
    gate_publish(b, cycle);
}

/* Clean stop: the control thread, after its loop saw stop_all, publishes one FINAL zero frame
 * (cycle = last + 1, class HOLD_FAILED, or NO_DECISION if there never was a decision). It
 * stays the slot's only producer. kill -9 and the exit(1) paths send no FINAL: there rg_gate
 * sees the close (CLOSE_ABRUPT), with its lease as the backstop. */
static void gate_send_final(void) {
    int64_t t = now_ns();
    pthread_mutex_lock(&mu);
    rg_decision_t d = last.d; int64_t t_dec = last.t_ns, t_prop = last.t_prop_ns;
    float range = sensor.range_m; int range_ok = range_valid_locked(t); long rel = sensor.rel;
    pthread_mutex_unlock(&mu);
    unsigned flags = RG_GATE_F_FINAL | (t_dec > 0 ? RG_GATE_F_HOLD_FAILED : RG_GATE_F_NO_DECISION);
    gate_send(flags, (uint64_t)atomic_load(&st.ctl_rel) + 1u, t, &d, t_dec, t_prop, 0.0f, 0.0f, 0.0f, range_ok, range, rel);
}

/* --gate-cpu N >= 0: pin the writer to CPU N (pin_cpu refuses CPU 0, the control CPU and CPUs
 * that do not exist: it then stays unpinned, rc 1). -1 (default): CPU ncpu-3 when ncpu >= 5
 * (CPU 3, mask 0x8, on the 6-CPU target), unpinned on smaller targets (rc 2). rc 0 = pinned
 * (host: no pinning, always 0); < 0 = -errno of the runmask call. At FIFO 59 the writer can
 * never pre-empt the FIFO 60 control loop, so a failed pin is only reported (gate_pin_rc). */
static int gate_pin(void) {
#ifdef __QNX__
    int cpu = gate_cpu;
    if (cpu < 0) {
        int n = _syspage_ptr->num_cpu;
        if (n < 5) return 2;
        cpu = n - 3;
    }
    return pin_cpu(cpu);
#else
    return pin_cpu(gate_cpu);
#endif
}

/* Read-back of the writer's own policy and priority (gate_prio_rc): 0 = SCHED_FIFO at GATE_PRIO
 * (host: SCHED_OTHER), 1 = anything else, < 0 = -error of pthread_getschedparam. */
static int gate_prio_check(void) {
    int pol = -1; struct sched_param sp; memset(&sp, 0, sizeof sp);
    int rc = pthread_getschedparam(pthread_self(), &pol, &sp);
    if (rc != 0) return -rc;
#ifdef __QNX__
    return pol == SCHED_FIFO && sp.sched_priority == GATE_PRIO ? 0 : 1;
#else
    return pol == SCHED_OTHER ? 0 : 1;
#endif
}

/* The gate writer thread (FIFO 59, signals blocked, detached; never joined: process exit ends
 * it). Only this thread can block on the gate, and it may block without bound (a SIGSTOPped
 * gate); the control loop then only sees gate_busy grow. open() runs with the dropped
 * credentials (uid 1001 on the target: node 0240 owned by 1001 grants write only). */
static void *gate_writer(void *arg) {
    (void)arg;
    atomic_store(&st.gate_pin_rc, gate_pin());
    atomic_store(&st.gate_prio_rc, gate_prio_check());
    int fd = -1;
    int64_t next_open = 0;               /* earliest time of the next open() */
    uint64_t last_written = 0;           /* cycle of the last frame handed to write() */
    uint8_t f[RG_GATE_CMD_LEN];
    for (;;) {
        gate_wait();
        atomic_store(&gw_pending, 0);    /* before reading the slot, so that a later publish posts again */
        int sr = gate_read_slot(f);
        if (sr < 0) atomic_fetch_add(&st.gate_torn, 1);
        if (sr <= 0) continue;           /* torn: wait for the next wake; empty: nothing published yet */
        uint64_t cycle = gate_le64(f + 8);
        if (cycle <= last_written) continue;   /* never a cycle twice: spurious and coalesced wakes are harmless */
        atomic_store(&g_taken, cycle);
        if (fd < 0) {
            int64_t t = now_ns();
            if (t >= next_open) {
                next_open = t + GATE_REOPEN_NS;
                fd = open(gate_path, O_WRONLY | O_CLOEXEC);
                atomic_fetch_add(fd >= 0 ? &st.gate_opens : &st.gate_open_fail, 1);
            }
            if (fd < 0) { atomic_fetch_add(&st.gate_nofd, 1); continue; }
        }
        int64_t t0 = now_ns();
        ssize_t n = write(fd, f, sizeof f);
        int e = errno;
        amax(&st.gate_write_us_max, (long)((now_ns() - t0) / 1000));
        if (n < 0 && e == EINTR) continue;     /* retried at the next wake, if it is still the newest frame */
        last_written = cycle;
        if (n == (ssize_t)sizeof f) {
            atomic_fetch_add(&st.gate_writes, 1);
            if (gate_le16(f + 6) & RG_GATE_F_FINAL) {   /* clean stop: FINAL delivered; close (rg_gate: CLOSE_CLEAN) */
                atomic_store(&gw_final_done, 1);
                close(fd);
                return NULL;
            }
        } else if (n < 0 && (e == EBADMSG || e == ERANGE || e == EINVAL || e == ETIMEDOUT)) {
            atomic_fetch_add(&st.gate_refused, 1);      /* the gate refused this frame; fd kept */
        } else if (n < 0 && e == EBUSY) {
            atomic_fetch_add(&st.gate_foreign, 1);      /* another writer is bound; fd kept */
        } else {                                        /* EBADF, ESRCH, EPIPE, a short write, ...: reopen */
            atomic_fetch_add(&st.gate_errors, 1);
            close(fd); fd = -1;
            next_open = now_ns() + GATE_REOPEN_NS;
        }
    }
}

/* main, only with --gate: after the privilege drop, before the control thread. Explicit
 * attributes: SCHED_FIFO GATE_PRIO (host: SCHED_OTHER), all signals blocked in the new thread
 * (pattern of rg_resmgr.c), detached. Any failure leaves the gate off (gate_on=0, gate_prio_rc
 * = -error) and the guard runs on. */
static void gate_start(void) {
    int rc = 0;
#ifdef __QNX__
    if (sem_init(&gw_sem, 0, 0) != 0) rc = errno ? errno : EINVAL;
#endif
    pthread_attr_t pa;
    if (rc == 0) rc = pthread_attr_init(&pa);
    if (rc == 0) {
        rc = pthread_attr_setinheritsched(&pa, PTHREAD_EXPLICIT_SCHED);
#ifdef __QNX__
        struct sched_param sp; memset(&sp, 0, sizeof sp); sp.sched_priority = GATE_PRIO;
        if (rc == 0) rc = pthread_attr_setschedpolicy(&pa, SCHED_FIFO);
        if (rc == 0) rc = pthread_attr_setschedparam(&pa, &sp);
#else
        if (rc == 0) rc = pthread_attr_setschedpolicy(&pa, SCHED_OTHER);   /* host: no real-time priority */
#endif
        if (rc == 0) rc = pthread_attr_setdetachstate(&pa, PTHREAD_CREATE_DETACHED);
        if (rc == 0) {
            sigset_t all, old;
            sigfillset(&all);
            pthread_sigmask(SIG_SETMASK, &all, &old);   /* the new thread starts with all signals blocked */
            pthread_t tid;
            rc = pthread_create(&tid, &pa, gate_writer, NULL);
            pthread_sigmask(SIG_SETMASK, &old, NULL);
        }
        pthread_attr_destroy(&pa);
    }
    if (rc == 0) { gate_on = 1; return; }
    atomic_store(&st.gate_prio_rc, -rc);
    fprintf(stderr, "rg_guardd: gate writer thread: %s (gate off; the guard runs on)\n", strerror(rc));
}

/* One control cycle: the command from the last decision while it is fresh, else zero, then
 * re-checked against the newest range. It is not an actuator write. Without --gate the
 * command goes nowhere (the sims apply the decisions on 47801). With --gate it is handed to
 * rg_gate, a separate process, as this cycle's RGC1 frame (gate_send: no lock, no I/O here);
 * rg_gate's output stream is what a gate-mode plant applies. */
static void control_step(void) {
    int64_t t = now_ns();
    pthread_mutex_lock(&mu);
    rg_decision_t d = last.d; int64_t t_dec = last.t_ns, t_prop = last.t_prop_ns;
    float range = sensor.range_m; int range_ok = range_valid_locked(t); /* newest range, same lock */
    long rel = sensor.rel;                                              /* its release index (gate frames) */
    pthread_mutex_unlock(&mu);
    float vx = 0, vy = 0, wz = 0;
    unsigned gf;   /* RGC1 flags: which branch below produced the command (sent only with --gate) */
    /* Hold the last ACCEPT/CLAMP only while now - t_prop <= proposal_max_age_ms, t_prop being when
     * the proposal was sent (not when it was decided): a 145 ms old proposal may drive the motors for
     * about 5 ms more, not 150. Written as t_prop >= t - max_age so that no subtraction can overflow. */
    if (t_dec > 0 && t_prop >= t - (int64_t)cfg.proposal_max_age_ms * 1000000 && (d.decision == RG_ACCEPT || d.decision == RG_CLAMP)) {
        vx = d.vx; vy = d.vy; wz = d.wz;
        gf = RG_GATE_F_HELD;
    } else if (t_dec > 0) {
        atomic_fetch_add(&st.ctl_stale_zeroed, 1); /* fail-safe: no fresh decision -> zero command */
        gf = RG_GATE_F_HOLD_FAILED;                 /* a stale hold, or REJECT/STOP */
    } else {
        gf = RG_GATE_F_NO_DECISION;
    }
    /* Fresh-range re-check. The decision above may be up to proposal_max_age_ms old and was
     * made with the range of its own time; re-bound it by the newest range every cycle.
     * Tighten only: a command is zeroed or scaled down, never increased (STOP/REJECT are
     * already zero). Counted only when the check actually reduced a non-zero command. */
    if (vx != 0.0f || vy != 0.0f || wz != 0.0f) {
        if (!range_ok) { /* non-finite, negative, never received or older than RANGE_MAX_AGE_MS */
            vx = vy = wz = 0.0f;
            gf |= RG_GATE_F_SENSOR_ZERO;
            atomic_fetch_add(&st.ctl_sensor_zeroed, 1);
        } else {
            float lim = zone_limit_cfg(range), v = sqrtf(vx * vx + vy * vy);
            if (lim <= 0.0f || !isfinite(v)) { /* zero-speed zone: rg_decide() would STOP */
                vx = vy = wz = 0.0f;
                gf |= RG_GATE_F_ZONE_ZERO;
                atomic_fetch_add(&st.ctl_range_caps, 1);
            } else if (v > lim + ctl_speed_eps) { /* rg_decide()'s clamp: one factor for vx, vy and wz */
                float k = lim / v;
                vx *= k; vy *= k; wz *= k;
                gf |= RG_GATE_F_RANGE_CAPPED;
                atomic_fetch_add(&st.ctl_range_caps, 1);
            }
        }
    }
    if (gate_on) gate_send(gf, (uint64_t)atomic_load(&st.ctl_rel), t, &d, t_dec, t_prop, vx, vy, wz, range_ok, range, rel);
}

/* Self-check, once per cycle: is this thread SCHED_FIFO at CTL_PRIO right now? It checks
 * sched_priority and, on QNX, sched_curpriority (QNX 8.0 sched_param:
 * https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/s/sched_param.html). */
static void ctl_prio_check(void) {
    int pol = -1; struct sched_param sp; memset(&sp, 0, sizeof sp);
    if (pthread_getschedparam(pthread_self(), &pol, &sp) != 0) { atomic_fetch_add(&st.ctl_prio_bad, 1); return; }
    long prio = sp.sched_priority, cur = prio;
#ifdef __QNX__
    cur = sp.sched_curpriority;
#endif
    if (pol != SCHED_FIFO || prio != CTL_PRIO || cur < CTL_PRIO) atomic_fetch_add(&st.ctl_prio_bad, 1);
    amin(&st.ctl_prio_min, cur < prio ? cur : prio);
}

/* The control loop cannot run: print why and exit(1), so that SLM restarts the process (a
 * thread spinning at FIFO 60 on a failing call would be no safety function and would starve
 * everything below it). */
static void ctl_fatal(const char *what, int err) {
    fprintf(stderr, "rg_guardd: control: %s: %s; exiting (1) for a restart\n", what, strerror(err));
    fflush(stdout); fflush(stderr);
    exit(1);
}

/* Deadline bookkeeping of one cycle released at *release that started `late` ns after it.
 * The cycle counts at most once in ctl_misses, however late it is. If it is one period late or
 * more, the floor(late/period) releases it overran never ran: they are added to ctl_overruns and
 * the schedule moves past them (*release advances), instead of chasing them as a burst of late
 * back-to-back cycles, or judging every later cycle against a release that is already past. */
static void ctl_account(int64_t *release, int64_t late, int64_t period, int64_t deadline) {
    atomic_fetch_add(&st.ctl_cycles, 1);
    if (late > deadline) atomic_fetch_add(&st.ctl_misses, 1);
    amax(&st.ctl_late_max_ns, (long)late);
    int64_t k = 0;
    if (late >= period) {
        k = late / period;
        *release += k * period;
        atomic_fetch_add(&st.ctl_overruns, (long)k);
    }
    atomic_fetch_add(&st.ctl_rel, (long)(1 + k));   /* release index: a stall shows as a jump of 1 + k */
}

#ifndef __QNX__
/* Host build only: sleep until the absolute CLOCK_MONOTONIC time t (ns). Linux has
 * clock_nanosleep(TIMER_ABSTIME); macOS has neither, so it sleeps the remaining relative time. */
static void sleep_until_ns(int64_t t) {
#if defined(__APPLE__)
    for (;;) {
        int64_t rem = t - now_ns();
        if (rem <= 0) return;
        struct timespec r = { (time_t)(rem / NS), (long)(rem % NS) };
        if (nanosleep(&r, NULL) == 0) return;
        if (errno != EINTR) ctl_fatal("nanosleep", errno);
    }
#else
    struct timespec a = { (time_t)(t / NS), (long)(t % NS) };
    int rc;
    while ((rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &a, NULL)) == EINTR) {}
    if (rc != 0) ctl_fatal("clock_nanosleep(TIMER_ABSTIME)", rc);
#endif
}
#endif

static void *control_thread(void *arg) {
    (void)arg; set_prio(CTL_PRIO);
    int pin = pin_last_cpu();
    if (pin) fprintf(stderr, "control: pin failed %d\n", pin);
    const int64_t period = period_us * 1000LL, deadline = period / 2;
#ifdef __QNX__
    /* Our settings for this loop's priority (QNX 8.0 ChannelCreate():
     * https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channelcreate.html):
     *  - the timer pulse carries CTL_PRIO (60) explicitly, not SIGEV_PULSE_PRIO_INHERIT;
     *  - the private channel is created with _NTO_CHF_FIXED_PRIORITY.
     * --inject-pulse-prio-inherit (test only) undoes both, to exercise the ctl_prio_bad
     * self-check.
     * ctl_prio_check() verifies the result every cycle. */
    unsigned chflags = _NTO_CHF_PRIVATE | (inject_pulse_inherit ? 0u : _NTO_CHF_FIXED_PRIORITY);
    int pulse_prio = inject_pulse_inherit ? SIGEV_PULSE_PRIO_INHERIT : CTL_PRIO;
    if (inject_pulse_inherit) fprintf(stderr, "control: TEST --inject-pulse-prio-inherit: old pulse priority (expect ctl_prio_bad > 0)\n");
    /* setup: any failure here means no periodic control loop at all -> exit(1) (SLM restarts) */
    int chid = ChannelCreate(chflags);
    if (chid == -1) ctl_fatal("ChannelCreate", errno);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) ctl_fatal("ConnectAttach", errno);
    struct sigevent ev; SIGEV_PULSE_INIT(&ev, coid, pulse_prio, _PULSE_CODE_MINAVAIL, 0);
    timer_t tid;
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) != 0) ctl_fatal("timer_create", errno);
    struct itimerspec tol = {0}; tol.it_value.tv_nsec = tolerance_us * 1000;
    if (timer_settime(tid, TIMER_TOLERANCE, &tol, NULL) != 0) fprintf(stderr, "TIMER_TOLERANCE: %s\n", strerror(errno));
    int64_t release = now_ns() + period;
    struct itimerspec its = {0};
    its.it_value.tv_sec = release / NS; its.it_value.tv_nsec = release % NS;
    its.it_interval.tv_sec = period / NS; its.it_interval.tv_nsec = period % NS; /* tv_nsec < 1 s, or EINVAL -> exit */
    if (timer_settime(tid, TIMER_ABSTIME, &its, NULL) != 0) ctl_fatal("timer_settime(TIMER_ABSTIME)", errno);
    struct _pulse p;
    int rx_err = 0;
    while (!atomic_load(&stop_all)) {
        if (MsgReceivePulse(chid, &p, sizeof p, NULL) == -1) {
            int e = errno; /* EINTR (a signal) is not a failure; anything else repeated is */
            if (e != EINTR && ++rx_err >= CTL_RX_ERR_MAX) ctl_fatal("MsgReceivePulse failed repeatedly", e);
            continue;
        }
        rx_err = 0;
        int64_t late = now_ns() - release;
        /* Our rule (rg_gate.c lease_thread has the same one): a pulse taken more than half a period
         * before the release this loop expects runs no control step and is not counted here (no
         * ctl_account()); `release` is left as it is, and the next pulse is judged against it. */
        if (late < -deadline) continue;
        ctl_account(&release, late, period, deadline);
        release += period;
        ctl_prio_check();
        control_step();
    }
    timer_delete(tid);
#else
    int64_t next = now_ns();
    while (!atomic_load(&stop_all)) {
        next += period;
        sleep_until_ns(next);
        int64_t late = now_ns() - next;
        ctl_account(&next, late, period, deadline);
        ctl_prio_check();
        control_step();
    }
#endif
    if (gate_on) gate_send_final();   /* clean stop (stop_all): one FINAL zero frame */
    return NULL;
}

static void on_signal(int s) { (void)s; atomic_store(&stop_all, 1); }

static void print_stats(void) {
    long n = atomic_load(&st.proposals);
    printf("STATS deadline_overrides=%ld replays=%ld proposals=%ld bad_len=%ld accept=%ld clamp=%ld reject=%ld stop=%ld | ", atomic_load(&st.deadline_overrides), atomic_load(&st.replays), n, atomic_load(&st.bad_len),
           atomic_load(&st.by_decision[0]), atomic_load(&st.by_decision[1]), atomic_load(&st.by_decision[2]), atomic_load(&st.by_decision[3]));
    for (int r = 0; r < 12; r++) if (atomic_load(&st.by_reason[r])) printf("%s=%ld ", rg_reason_name(r), atomic_load(&st.by_reason[r]));
    printf("| decide_ns max=%ld avg=%ld | control cycles=%ld misses=%ld late_max_us=%.1f stale_zeroed=%ld",
           atomic_load(&st.decide_ns_max), n ? atomic_load(&st.decide_ns_sum) / n : 0,
           atomic_load(&st.ctl_cycles), atomic_load(&st.ctl_misses), atomic_load(&st.ctl_late_max_ns) / 1000.0,
           atomic_load(&st.ctl_stale_zeroed));
    printf(" | auth require=%d ok=%ld fail=%ld untagged=%ld sim_range_dropped=%ld", require_auth, atomic_load(&st.auth_ok),
           atomic_load(&st.auth_fail), atomic_load(&st.auth_untagged), atomic_load(&st.sim_range_dropped));
    if (drop_unauth) printf(" unauth_dropped=%ld", atomic_load(&st.auth_dropped));   /* printed only with --drop-unauth */
    printf(" | sensor auth=%d ok=%ld legacy=%ld bad_auth=%ld replay=%ld wrong_src=%ld", sensor_auth,
           atomic_load(&st.sensor_ok), atomic_load(&st.sensor_legacy), atomic_load(&st.sensor_bad_auth),
           atomic_load(&st.sensor_replay), atomic_load(&st.sensor_wrong_src));
    int ps; pthread_mutex_lock(&mu); ps = percept_state_locked(now_ns()); pthread_mutex_unlock(&mu);
    printf(" | percept state=%s required=%d rx=%ld ignored=%ld bad_frames=%ld gaps=%ld percept_caps=%ld percept_stale_rejects=%ld"
           " decisions_absent=%ld healthy=%ld degraded=%ld stale=%ld pin_rc=%d prio_rc=%d"
           " | by_label clean=%ld/%ld sponge=%ld/%ld other=%ld/%ld (caps/decisions)",
           ps_name(ps), percept_required, atomic_load(&st.percept_rx), atomic_load(&st.percept_ignored), atomic_load(&st.percept_bad_frames),
           atomic_load(&st.percept_gaps), atomic_load(&st.percept_caps), atomic_load(&st.percept_stale_rejects),
           atomic_load(&st.percept_by_state[PS_ABSENT]), atomic_load(&st.percept_by_state[PS_HEALTHY]),
           atomic_load(&st.percept_by_state[PS_DEGRADED]), atomic_load(&st.percept_by_state[PS_STALE]),
           atomic_load(&st.percept_pin_rc), atomic_load(&st.percept_prio_rc),
           atomic_load(&st.percept_lbl_caps[0]), atomic_load(&st.percept_lbl_decisions[0]),
           atomic_load(&st.percept_lbl_caps[1]), atomic_load(&st.percept_lbl_decisions[1]),
           atomic_load(&st.percept_lbl_caps[2]), atomic_load(&st.percept_lbl_decisions[2]));
    /* appended fields (keep existing ones above unchanged: tools parse them). ctl_prio_min=-1: no cycle yet */
    long pmin = atomic_load(&st.ctl_prio_min);
    printf(" | ctl_prio_bad=%ld ctl_prio_min=%ld ctl_range_caps=%ld ctl_sensor_zeroed=%ld ctl_overruns=%ld",
           atomic_load(&st.ctl_prio_bad), pmin == LONG_MAX ? -1L : pmin,
           atomic_load(&st.ctl_range_caps), atomic_load(&st.ctl_sensor_zeroed), atomic_load(&st.ctl_overruns));
    if (percept_auth)   /* printed only with --percept-keyfile */
        printf(" | percept_link refused=%ld", atomic_load(&st.percept_link_refused));
    if (clock_sync_ms >= 0)   /* printed only with --clock-sync-ms */
        printf(" | clock_sync ms=%ld sensor_stale=%ld", clock_sync_ms, atomic_load(&st.sensor_stale));
    /* gate hook, printed only with --gate (a run without it prints the line above unchanged).
     * Every name starts with gate_, so no tool's first-match key (cycles=, misses=, ctl_*) can
     * match it. gate_final: 1 once the FINAL frame was written. */
    if (gate_path)
        printf(" | gate_on=%d gate_posts=%ld gate_writes=%ld gate_refused=%ld gate_foreign=%ld gate_errors=%ld"
               " gate_busy=%ld gate_nofd=%ld gate_opens=%ld gate_open_fail=%ld gate_wake_err=%ld gate_torn=%ld"
               " gate_write_us_max=%ld gate_final=%d gate_pin_rc=%d gate_prio_rc=%d",
               gate_on, atomic_load(&st.gate_posts), atomic_load(&st.gate_writes), atomic_load(&st.gate_refused),
               atomic_load(&st.gate_foreign), atomic_load(&st.gate_errors), atomic_load(&st.gate_busy),
               atomic_load(&st.gate_nofd), atomic_load(&st.gate_opens), atomic_load(&st.gate_open_fail),
               atomic_load(&st.gate_wake_err), atomic_load(&st.gate_torn), atomic_load(&st.gate_write_us_max),
               atomic_load(&gw_final_done), atomic_load(&st.gate_pin_rc), atomic_load(&st.gate_prio_rc));
    printf("\n");
    fflush(stdout);
}

/* --period-us / --tolerance-us: a whole decimal number; -1 (refused for both) for anything else
 * ("10ms", "", beyond long), so that main() refuses it with exit 2 instead of reading a prefix */
static long parse_us(const char *s) {
    char *end;
    errno = 0;
    long v = strtol(s, &end, 10);
    return end == s || *end != '\0' || errno == ERANGE ? -1 : v;
}

#ifdef RG_USE_SPEC
unsigned rg_spec_monitor_deadline_us(void);
float rg_spec_speed_eps(void);
#endif
int main(int argc, char **argv) {
    const char *run_as = NULL;
    int allow_root = 0;   /* --allow-root: on QNX, a root start without --run-as keeps root on purpose */
    const char *keyfile = NULL;
    const char *sensor_keyfile = NULL;
    const char *decision_keyfile = NULL;
    const char *percept_keyfile = NULL;
#ifdef RG_USE_SPEC
    decide_deadline_ns = (long)rg_spec_monitor_deadline_us() * 1000L;
    ctl_speed_eps = rg_spec_speed_eps();
#endif
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--period-us") && i + 1 < argc) period_us = parse_us(argv[++i]);
        else if (!strcmp(argv[i], "--tolerance-us") && i + 1 < argc) tolerance_us = parse_us(argv[++i]);
        else if (!strcmp(argv[i], "--seconds") && i + 1 < argc) run_seconds = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--port") && i + 1 < argc) port_in = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--run-as") && i + 1 < argc) run_as = argv[++i];
        else if (!strcmp(argv[i], "--allow-root")) allow_root = 1;
        else if (!strcmp(argv[i], "--decide-deadline-us") && i + 1 < argc) decide_deadline_ns = atol(argv[++i]) * 1000L;
        else if (!strcmp(argv[i], "--inject-decide-delay-us") && i + 2 < argc) { inject_delay_us = atol(argv[++i]); inject_every = atol(argv[++i]); }
        else if (!strcmp(argv[i], "--inject-pulse-prio-inherit")) inject_pulse_inherit = 1;
        else if (!strcmp(argv[i], "--require-auth")) require_auth = 1;
        else if (!strcmp(argv[i], "--drop-unauth")) drop_unauth = 1;
        else if (!strcmp(argv[i], "--no-sim-range")) sim_range = 0;
        else if (!strcmp(argv[i], "--sim-range")) sim_range = 1;
        else if (!strcmp(argv[i], "--sensor-keyfile") && i + 1 < argc) sensor_keyfile = argv[++i];
        else if (!strcmp(argv[i], "--sensor-from") && i + 1 < argc) {
            struct in_addr a; if (inet_pton(AF_INET, argv[++i], &a) != 1) { fprintf(stderr, "rg_guardd: bad --sensor-from\n"); return 2; }
            sensor_from = a.s_addr;
        }
        else if (!strcmp(argv[i], "--keyfile") && i + 1 < argc) keyfile = argv[++i];
        else if (!strcmp(argv[i], "--decision-keyfile") && i + 1 < argc) decision_keyfile = argv[++i];
        else if (!strcmp(argv[i], "--percept-keyfile") && i + 1 < argc) percept_keyfile = argv[++i];
        else if (!strcmp(argv[i], "--clock-sync-ms") && i + 1 < argc) {
            clock_sync_ms = parse_us(argv[++i]);
            if (clock_sync_ms < 0 || clock_sync_ms > 60000) { fprintf(stderr, "rg_guardd: --clock-sync-ms must be 0..60000\n"); return 2; }
        }
        else if (!strcmp(argv[i], "--perception-required")) percept_required = 1;
        else if (!strcmp(argv[i], "--percept-port") && i + 1 < argc) port_percept = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--percept-period-ms") && i + 1 < argc) percept_period_ms = atol(argv[++i]);
        else if (!strcmp(argv[i], "--percept-stale-ms") && i + 1 < argc) percept_stale_ms = atol(argv[++i]);
        else if (!strcmp(argv[i], "--percept-window") && i + 1 < argc) percept_window = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--percept-cpu-us") && i + 1 < argc) percept_cpu_us = atol(argv[++i]);
        else if (!strcmp(argv[i], "--percept-cpu") && i + 1 < argc) percept_cpu = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--gate") && i + 1 < argc) gate_path = argv[++i];
        else if (!strcmp(argv[i], "--gate-cpu") && i + 1 < argc) gate_cpu = atoi(argv[++i]);
        else { fprintf(stderr, "usage: %s [--period-us N(1..1000000)] [--tolerance-us N(0..999999)] [--seconds N] [--port N] [--run-as uid:gid|name] [--allow-root] [--decide-deadline-us N] [--inject-decide-delay-us US EVERY_N] [--inject-pulse-prio-inherit (test)]"
                               " [--keyfile PATH] [--require-auth] [--no-sim-range|--sim-range] [--sensor-keyfile PATH] [--sensor-from A.B.C.D]"
                               " [--decision-keyfile PATH] [--clock-sync-ms S(0..60000)] [--drop-unauth (with --require-auth)] [--percept-keyfile PATH]"
                               " [--perception-required] [--percept-port N] [--percept-period-ms N] [--percept-stale-ms N]"
                               " [--percept-window N(1..32)] [--percept-cpu-us N(0=off)] [--percept-cpu N]"
                               " [--gate PATH] [--gate-cpu N(-1=auto)]\n", argv[0]); return 2; }
    }
    if (percept_window < 1 || percept_window > 32 || percept_period_ms <= 0 || percept_stale_ms <= 0 || percept_cpu_us < 0) {
        fprintf(stderr, "rg_guardd: bad perception thresholds (window 1..32, period/stale > 0, cpu-us >= 0)\n"); return 2;
    }
    /* --period-us: 1 us .. 1 s. The control thread sees a stop request only at its next pulse, so a
     * longer period would hold up shutdown (and leave the robot without a control cycle) for that
     * long, and period_us * 1000 must stay far from overflow */
    if (period_us < 1 || period_us > 1000000) { fprintf(stderr, "rg_guardd: --period-us must be 1..1000000\n"); return 2; }
    /* --tolerance-us becomes a timespec tv_nsec (us * 1000), so it must stay below 1 s */
    if (tolerance_us < 0 || tolerance_us > 999999) { fprintf(stderr, "rg_guardd: --tolerance-us must be 0..999999\n"); return 2; }
    if (gate_path && !*gate_path) { fprintf(stderr, "rg_guardd: --gate needs a path\n"); return 2; }
    if (drop_unauth && !require_auth) { fprintf(stderr, "rg_guardd: --drop-unauth needs --require-auth\n"); return 2; }
    if (gate_cpu < -1) { fprintf(stderr, "rg_guardd: --gate-cpu must be -1 (auto) or a CPU number\n"); return 2; }
#ifdef __QNX__
    /* Never root by accident: a root start drops its privileges (--run-as) or
     * says that it keeps root (--allow-root). Checked before any file is read or socket bound. */
    if (geteuid() == 0 && !run_as) {
        if (!allow_root) { fprintf(stderr, "rg_guardd: refusing to run as root without --run-as uid:gid or --allow-root\n"); return 1; }
        fprintf(stderr, "rg_guardd: WARNING running as root without a privilege drop (--allow-root)\n");
    }
#else
    (void)allow_root;   /* host build: no privilege handling, the flag is accepted and ignored */
    printf("rg_guardd: host build (no QNX pulses, priorities or pinning; functional tests only)\n");
#endif
    atomic_store(&st.ctl_prio_min, LONG_MAX); /* lowest priority seen: none yet */
    rg_keyring_init(&keyring);
    if (keyfile) { /* read while still privileged; the file should be 0400 root and never on the Linux side */
        FILE *kf = fopen(keyfile, "r");
        if (!kf) { perror(keyfile); return 1; }
        char line[256]; int ln = 0, nkeys = 0;
        while (fgets(line, sizeof line, kf)) {
            ln++;
            /* A line longer than the buffer would come back in pieces, and each piece would be parsed
             * as a line of its own (a key inside a long comment would load): refuse the whole file
             * (a line of up to 255 characters fits). A full buffer followed by '\n' or the end of the file is a whole line. */
            if (!strchr(line, '\n')) {
                int c = getc(kf);
                if (c != EOF && c != '\n') {
                    fprintf(stderr, "%s:%d: line longer than %d characters: keyfile refused\n", keyfile, ln, (int)sizeof line - 1);
                    memset(line, 0, sizeof line); fclose(kf); return 1;
                }
            }
            int r = rg_keyring_parse_line(&keyring, line);
            if (r < 0) { fprintf(stderr, "%s:%d: bad key line (%d)\n", keyfile, ln, r); fclose(kf); return 1; }
            nkeys += r == 0;
        }
        memset(line, 0, sizeof line); fclose(kf);
        printf("rg_guardd: %d auth key(s) loaded from %s\n", nkeys, keyfile);
    }
    if (require_auth && !keyfile) fprintf(stderr, "rg_guardd: --require-auth without --keyfile: every proposal is source=unknown (no motion)\n");
    if (sensor_keyfile) { /* one line: 64 hex chars (32-byte key); read while still privileged */
        FILE *kf = fopen(sensor_keyfile, "r");
        if (!kf) { perror(sensor_keyfile); return 1; }
        char line[160] = {0}; int ok = fgets(line, sizeof line, kf) != NULL; fclose(kf);
        for (int k = 0; ok && k < 32; k++) {
            unsigned v; if (sscanf(line + 2 * k, "%2x", &v) != 1) ok = 0; else sensor_key[k] = (uint8_t)v;
        }
        memset(line, 0, sizeof line);
        if (!ok) { fprintf(stderr, "rg_guardd: %s: expected 64 hex characters\n", sensor_keyfile); return 1; }
        sensor_auth = 1;
        if (sim_range) { sim_range = 0; printf("rg_guardd: --sensor-keyfile turns the RNG1 sim range feed off\n"); }
        printf("rg_guardd: sensor datagrams must be authenticated (RNS1 + HMAC) from %s\n", sensor_keyfile);
    } else {
        printf("rg_guardd: WARNING sensor port %d is unauthenticated (demo mode): the range can be set by any host"
               " that reaches it; use --sensor-keyfile\n", port_sensor);
    }
    if (decision_keyfile) { /* one line: 64 hex chars; read while still privileged */
        if (rg_link_load_key(decision_keyfile, decision_link.key) != 0) {
            fprintf(stderr, "rg_guardd: %s: expected one line of 64 hex characters\n", decision_keyfile); return 1;
        }
        decision_auth = 1;
        printf("rg_guardd: decisions carry a link tag (t_ns + HMAC, %d more bytes) from %s\n", RG_LINK_TRAILER, decision_keyfile);
    }
    if (percept_keyfile) { /* one line: 64 hex chars; read while still privileged */
        if (rg_link_load_key(percept_keyfile, percept_link.key) != 0) {
            fprintf(stderr, "rg_guardd: %s: expected one line of 64 hex characters\n", percept_keyfile); return 1;
        }
        percept_auth = 1;
        printf("rg_guardd: perception status must carry a link tag (t_ns + HMAC) from %s\n", percept_keyfile);
    }
    if (clock_sync_ms >= 0)
        printf("rg_guardd: --clock-sync-ms %ld: proposal and RNS1 stamps are CLOCK_REALTIME, fresh only within"
               " -%ld ms .. limit + %ld ms of this clock (clocks must be synced to within %ld ms)\n",
               clock_sync_ms, clock_sync_ms, clock_sync_ms, clock_sync_ms);
    if (sim_range) printf("rg_guardd: WARNING RNG1 sim range feed on the proposal port is ON (demo only; --no-sim-range)\n");
#ifdef RG_USE_SPEC
    if (rg_config_from_spec(&cfg) != 0) { fprintf(stderr, "rg_guardd: generated spec config invalid\n"); return 1; }
    { int vrc = rg_config_validate(&cfg);   /* F2: the proven properties hold only for valid configs */
      if (vrc != 0) { fprintf(stderr, "rg_guardd: refusing to start: config invalid: %s\n", rg_config_problem(vrc)); return 1; } }
    printf("rg_guardd: config from spec sha256=%.12s\n", rg_spec_sha256());
    gate_spec_tag = rg_gate_spec_tag(rg_spec_sha256());   /* RGC1 spec_tag: rg_gate refuses frames from another spec */
#else
    rg_config_demo(&cfg);
    { int vrc = rg_config_validate(&cfg);
      if (vrc != 0) { fprintf(stderr, "rg_guardd: refusing to start: config invalid: %s\n", rg_config_problem(vrc)); return 1; } }
#endif
    signal(SIGINT, on_signal); signal(SIGTERM, on_signal);
    if (gate_path) signal(SIGPIPE, SIG_IGN);   /* a closed gate (or FIFO) is an EPIPE for the writer, never a kill */
    if (run_as) {
        /* least privilege (rg_privileges.c): keep only PRIORITY (<= 70) and HIGH_RESOLUTION_TIMER; switch
         * to uid:gid; deny and lock the rest */
        rg_priv_cfg_t pc; rg_priv_defaults(&pc);
        pc.need_pathspace = 0;   /* no PATHSPACE in any mode: rg_guardd attaches no path, and
                                  * --gate only open()s rg_gate's node (no impostor /dev/rg_motor) */
        if (rg_priv_parse_user(run_as, &pc) != 0 || rg_priv_drop(&pc) != 0) { fprintf(stderr, "rg_guardd: privilege drop failed\n"); return 1; }
        rg_priv_report();
    } else {
        /* No --run-as: started non-root (a secure-policy start), or as root with --allow-root (QNX: a root
         * start without either flag was refused above). Nothing is dropped or locked here: the only
         * ability call ALLOWs HIGH_RESOLUTION_TIMER for the ROOT domain, and no other ability is changed. */
#ifdef __QNX__
        if (procmgr_ability(0, PROCMGR_ADN_ROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_HIGH_RESOLUTION_TIMER, PROCMGR_AID_EOL) != 0)
            fprintf(stderr, "procmgr_ability(HIGH_RESOLUTION_TIMER): %s\n", strerror(errno));
#endif
    }
    set_prio(70);
    printf("rg_guardd: ports in=%d out=%d sensor=%d percept=%d period_us=%ld\n", port_in, port_out, port_sensor, port_percept, period_us);
    printf("rg_guardd: perception required=%d period_ms=%ld stale_ms=%ld window=%d cpu_us=%ld cpu=%d\n",
           percept_required, percept_period_ms, percept_stale_ms, percept_window, percept_cpu_us, percept_cpu);
    if (gate_path) {   /* after the privilege drop, before the control thread */
        gate_start();
        printf("rg_guardd: gate %s: one RGC1 frame per control cycle to %s (spec_tag=%08x gate_cpu=%d)\n",
               gate_on ? "on" : "OFF (no writer thread)", gate_path, (unsigned)gate_spec_tag, gate_cpu);
        if (gate_spec_tag == 0)
            printf("rg_guardd: WARNING gate spec_tag is 0 (built without RG_USE_SPEC): rg_gate refuses these frames\n");
    }
    fflush(stdout);
    pthread_t a, b, c, pt;
    pthread_create(&a, NULL, sensor_thread, NULL);
    pthread_create(&b, NULL, intake_thread, NULL);
    pthread_create(&c, NULL, control_thread, NULL);
    /* perception thread: EXPLICIT attributes (never inherit main's FIFO 70), FIFO 52 */
    pthread_attr_t pa; struct sched_param psp; memset(&psp, 0, sizeof psp); psp.sched_priority = 52;
    pthread_attr_init(&pa);
    pthread_attr_setinheritsched(&pa, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&pa, SCHED_FIFO);
    pthread_attr_setschedparam(&pa, &psp);
    int prc = pthread_create(&pt, &pa, perception_thread, NULL);
    pthread_attr_destroy(&pa);
    if (prc) { /* no fallback with NULL attrs: that would inherit main's FIFO 70. Link stays ABSENT. */
        atomic_store(&st.percept_prio_rc, prc);
        fprintf(stderr, "rg_guardd: perception thread FIFO 52: %s (perception link off)\n", strerror(prc));
    }
    int64_t start = now_ns();
    while (!atomic_load(&stop_all)) {
        sleep(1);
        if (run_seconds && now_ns() - start >= (int64_t)run_seconds * NS) atomic_store(&stop_all, 1);
        if (((now_ns() - start) / NS) % 5 == 0) print_stats();
    }
    pthread_join(a, NULL); pthread_join(b, NULL); pthread_join(c, NULL);
    if (prc == 0) pthread_join(pt, NULL);
    /* the control thread has published FINAL: give the writer at most 100 ms (10 x 10 ms) to
     * deliver it. The writer is never joined (it may be blocked on the gate); exit ends it. */
    for (int i = 0; gate_on && i < 10 && !atomic_load(&gw_final_done); i++) gate_nap();
    print_stats();
    return 0;
}
