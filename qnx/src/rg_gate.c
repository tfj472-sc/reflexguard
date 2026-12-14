/*
 * rg_gate: the actuation gate (QNX 8.0 only). Described in docs/rg-gate.md, sections 1, 2, 4,
 * 5 and 8-10 (target test: 11). Every decision about what may reach the drive
 * is made by the portable core rg_gate_core.c (CBMC proofs on its C source; scope: section 13); this file is the
 * glue around it, built from the patterns of rg_resmgr.c (resource manager) and of
 * rg_guardd.c control_thread() (fixed-priority timer channel):
 *
 *   --dev (default /dev/rg_motor): one name on one dispatch_create() channel, a character
 *   node of mode 0240, owner --writer-uid (the guard: write only), group --reader-gid
 *   (status readers: read only), others nothing. OCBs come from a 16-slot static pool and
 *   each open() gets its own nonzero open_id, which is what the core binds as the writer.
 *     write()  one 80-byte RGC1 frame -> rg_gate_on_write(); write() returns 80 or the
 *              core's refusal as errno: EBADMSG (malformed), EINVAL (period/spec mismatch),
 *              ERANGE (unsafe), ETIMEDOUT (clock, stale or out of order), EBUSY (another
 *              writer is bound and alive)
 *     read()   EXPIRE, then a one-line text status ("GATE STATUS ...") at offset 0, EOF after
 *     close    close_ocb override: rg_gate_on_close(), then iofunc_close_ocb_default(); it
 *              also runs when a client dies (DISCONNECT on the dispatch_create() channel)
 *
 *   threads (each created with explicit attributes and all signals blocked at START_PRIO,
 *   then it pins itself, reads its runmask back, raises itself to its priority and reads
 *   policy and priority back; any mismatch makes main exit(1), so no gate thread above 60
 *   ever runs unpinned, unless --cpu -1 asks for an unpinned gate):
 *     lease     FIFO 66: private _NTO_CHF_FIXED_PRIORITY channel, timer pulse every P at
 *               priority 66 (copy of rg_guardd.c control_thread()); rg_gate_tick() each period
 *     output    FIFO 54: after every tick, and at once when an entry point dropped the output
 *               to zero (zero_edge) or on stop, evaluates rg_gate_output() and sends one
 *               72-byte RGM1 datagram on a UDP socket connected to --plant; a PASS is checked
 *               again just before send() and evaluated again if the thread was held after
 *               evaluating it (output_thread: out_stale, out_late)
 *     dispatch  FIFO base 64: dispatch_block()/dispatch_handler() on the dispatch_create()
 *               channel (resource managers, QNX 8.0 docs: docs/rg-gate.md section 14)
 *     main      unpinned, SLM's priority: setup, the event ring (every 100 ms), GATE STATS
 *               (every 1 s and at exit), SIGTERM/SIGINT/--seconds and the stop path
 *
 *   One mutex (gmu, the default priority-inheritance kind) guards the core state. Every
 *   clock read happens while it is held, immediately before the core call that uses it, so
 *   an accepted frame's refresh time can never be later than a later entry point's `now`.
 *   Nothing prints, sends or allocates while holding it. A failed clock read never reaches
 *   the core as a time (now_locked): at start-up it is a setup failure (exit 1); once the
 *   threads run it latches STOP at once, in the same gmu section, dated at the largest good
 *   reading, the output thread sends the FINAL datagram, and main takes the stop path.
 *
 * Setup order (docs/rg-gate.md sections 2 and 9): parse and validate (exit 2); as root dispatch_create, attach,
 * stop pulse and context; rg_priv_drop(max priority 66, high-resolution timer, no
 * PATHSPACE, no spawn, --run-as) (exit 1); UDP socket, connect(), semaphores; rg_gate_init
 * (LATCHED START, boot_epoch); then the lease, output and dispatch threads.
 * Stop (SIGTERM, SIGINT, --seconds, dispatch loop error, failed clock read): rg_gate_stop
 * (LATCHED STOP), one last RGM1 datagram with pub_kind FINAL, detach the name, stop the
 * threads, final GATE STATS; exit 0 (1 after a dispatch loop error or a failed clock read, so
 * SLM restarts the gate, which starts LATCHED again; a 2 s alarm backstop exits 1).
 *
 * Output lines (stdout, line-buffered): "GATE start", "GATE up", "GATE EV <kind> ..." for
 * every latch, bind, takeover, unlatch, react, hold end and drop to zero, "GATE STATS ..."
 * every second, and "GATE DIAG" / "GATE exit" at the end. Exit codes: 0 stop, 1 setup or
 * runtime failure (SLM restarts), 2 bad command line or configuration.
 *
 * Build (docs/rg-gate.md section 12; Makefile `qnx` target):
 *   qcc -Vgcc_ntox86_64 -O2 -Wall -ffp-contract=off -DRG_USE_SPEC -Igen -std=gnu11 -Wextra
 *       -Iqnx/src qnx/src/rg_gate.c qnx/src/rg_gate_core.c qnx/src/rg_privileges.c
 *       -o build/rg_gate -lsocket
 * Run (docs/rg-gate.md section 8), as root:
 *   rg_gate --dev /dev/rg_motor_SFX --period-us 10000 --lease-periods 2 --unlatch-decisions 2
 *           --writer-uid 1001 --reader-gid 1005 --plant A.B.C.D:47804 --cpu 2
 *           --run-as 1004:1004 --seconds 600
 */
#ifndef __QNX__
#error "rg_gate.c is QNX 8.0 only (iofunc/dispatch, pulses, runmasks); the host tests use rg_gate_core.c"
#endif

struct gate_ocb;
#define IOFUNC_OCB_T struct gate_ocb
#include <sys/iofunc.h>
#include <sys/dispatch.h>

#include <arpa/inet.h>
#include <errno.h>
#include <limits.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sched.h>
#include <semaphore.h>
#include <signal.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>

#include "rg_config.h"      /* gen/: RG_ROBOT_MAX_*, RG_PROPOSAL_MAX_AGE_NS, RG_WATCHDOG_TIMEOUT_NS, RG_SPEC_SHA256 */
#include "rg_gate_core.h"
#include "rg_privileges.h"
#include "rg_linkauth.h"     /* --plant-keyfile: RGM1 link tag (docs/auth-integration.md section 8) */

#define NS_PER_S        1000000000ull
#define LEASE_PRIO      66            /* above the unprivileged maximum (see rg_privileges.h), below the 70 ceiling */
#define DISPATCH_PRIO   64            /* the dispatch thread's base priority (docs/rg-gate.md section 9) */
#define OUT_PRIO        54
#define START_PRIO      54            /* every thread starts here (<= 60) and raises itself once pinned */
#define MAX_PRIO        LEASE_PRIO    /* rg_priv_drop: PRIORITY subrange 1..66 */
static rg_link_t plant_link;   /* --plant-keyfile: key and last t_ns sent (output thread only) */
static int plant_auth = 0;
#define TIMER_TOL_NS    10000L        /* TIMER_TOLERANCE 10 us (docs/rg-gate.md section 9), rg_guardd's default --tolerance-us */
#define LEASE_TICK_CODE (_PULSE_CODE_MINAVAIL)
#define LEASE_STOP_CODE (_PULSE_CODE_MINAVAIL + 1)
#define RX_ERR_MAX      10            /* consecutive failed receives/waits (not EINTR) before exit(1) */
#define NODE_MODE       0240          /* owner (writer uid) write, group (reader gid) read, others nothing */
#define MAX_OCB         16            /* static pool: at most this many open()s at once (then ENOMEM: ocb_alloc) */
#define STATUS_MAX      2048          /* status text per open (snapshot taken at offset 0) */
#define DEV_MAX         200           /* longest accepted --dev (bytes, without NUL) */
#define RING_N          256u          /* event ring entries (power of two) */
#define RING_CHUNK      32u           /* entries copied per gmu section when draining */
#define DEFAULT_DEV     "/dev/rg_motor"
#define DEFAULT_PORT    47804
#define STOP_WAIT_MS    200           /* stop path: wait for the FINAL datagram at most this long */
#define STOP_BACKSTOP_S 2u            /* stop path: hard exit(1) if it takes longer than this */
#define SEND_MAX_NS     1000000ull    /* output: a PASS held longer than min(this, P/10) is evaluated again */
#define CLOCK_SEC_MAX   ((UINT64_MAX - (NS_PER_S - 1u)) / NS_PER_S)   /* tv_sec beyond this does not fit u64 ns */

/* Extended OCB: the iofunc layer only knows the first member. */
struct gate_ocb {
    iofunc_ocb_t hdr;                 /* must stay first */
    int in_use;                       /* pool slot taken */
    uint32_t open_id;                 /* nonzero, unique among open OCBs; the core binds this */
    pid_t pid;                        /* the client: from the open message, then from each write */
    size_t status_len;                /* status: snapshot taken when reading at offset 0 */
    char status[STATUS_MAX];
};

/* ---------------------------------------------------------------- counters (relaxed atomics) */

enum {
    C_OPENS, C_OPEN_REJECTS, C_WRITES, C_WRITE_BADLEN, C_WRITE_XTYPE, C_BAD_MSG, C_STOP_REFUSED,
    C_READS, C_OUT_SENT, C_OUT_URGENT, C_OUT_FINAL, C_OUT_ERR, C_OUT_COALESCED, C_OUT_WAKE_ERR,
    C_TICK_PULSES, C_TICK_EARLY, C_TICK_MISSES, C_TICK_OVERRUNS, C_PRIO_BAD,
    C_OUT_STALE,   /* PASS evaluations not sent: the output thread was held after evaluating (output_thread) */
    C_OUT_LATE,    /* PASS datagrams whose send() returned more than send_max_ns after their send check */
    C_N
};
static atomic_uint cnt[C_N];
static void bump(int i) { atomic_fetch_add_explicit(&cnt[i], 1u, memory_order_relaxed); }
static void bump_n(int i, unsigned n) { atomic_fetch_add_explicit(&cnt[i], n, memory_order_relaxed); }
static unsigned cget(int i) { return (unsigned)atomic_load_explicit(&cnt[i], memory_order_relaxed); }

static atomic_llong tick_late_max_ns;      /* lease thread only writes it */
static atomic_int lease_prio_min = INT_MAX; /* lowest sched_curpriority seen by the per-tick check */
static atomic_int handler_prio_min = INT_MAX, handler_prio_max = -1;  /* write handlers (internal diagnostic) */
static atomic_int loop_err;                /* errno if the dispatch loop ended on an error */
static atomic_int clock_fatal;             /* errno of the first failed clock read once running (now_locked) */
static atomic_int out_pending;             /* one outstanding output wake at most */
static atomic_int urgent_pending;          /* the next datagram is URGENT */
static atomic_int out_final_done;          /* the FINAL datagram has been sent (or failed) */
static atomic_int disp_stop, lease_stop;
static volatile sig_atomic_t g_quit;

/* ---------------------------------------------------------------- state */

enum { SRC_INIT = 0, SRC_WRITE, SRC_CLOSE, SRC_TICK, SRC_READ, SRC_STOP, SRC_CLOCK };
static const char *src_name(int s) {
    static const char *const n[] = {"init", "write", "close", "tick", "read", "stop", "clock"};
    return s >= 0 && s <= SRC_CLOCK ? n[s] : "?";
}

/* One event-ring entry: what one core call did, with the state right after it. */
typedef struct {
    uint64_t t_ns, ticks, latch_ns, last_t_dec;
    rg_gate_event_t ev;
    uint32_t open_id, writer_epoch;
    int32_t pid, writer_pid;
    int16_t rc;
    uint8_t src, state, latch_reason, fresh;
} ev_rec_t;

/* Per-thread setup and read-back; written by the thread before it posts start_sem. */
typedef struct {
    const char *name;
    int prio;                         /* the priority it must run at */
    pthread_t tid;
    int started;                      /* pthread_create succeeded and not joined yet */
    int err;                          /* 0, or the errno of the failing step */
    const char *what;                 /* the failing step */
    unsigned rb_mask;                 /* runmask read back by the thread itself */
    int rb_policy, rb_prio;           /* policy and priority read back by the thread itself */
} thr_t;

static struct {
    /* configuration: written by main before any thread exists, read-only afterwards */
    rg_gate_cfg_t cfg;
    char dev[DEV_MAX + 1];
    int cpu, ncpu;
    unsigned runmask;                 /* 0 = unpinned (--cpu -1) */
    uid_t writer_uid;
    gid_t reader_gid;
    struct sockaddr_in plant;
    char plant_txt[64];
    long run_seconds;
    uint64_t send_max_ns;             /* min(SEND_MAX_NS, P/10): see output_thread */
    /* resource manager (rg_resmgr.c shape) */
    dispatch_t *dpp;
    dispatch_context_t *ctp;
    int id_dev, pulse_code, self_coid;
    resmgr_connect_funcs_t connect_funcs;
    resmgr_io_funcs_t io_funcs;
    iofunc_attr_t attr;
    iofunc_funcs_t ocb_funcs;
    iofunc_mount_t mount;
    /* threads */
    thr_t lease, out, disp;
    sem_t start_sem, out_sem;
    int sock;
    int lease_coid;                   /* lease channel connection (stop pulse); set before start_sem */
    /* guarded by gmu */
    rg_gate_t st;
    int stopping;                     /* STOP latched: no further core call, no further datagram but FINAL */
    pid_t writer_pid;                 /* pid of the bound writer's client, 0 = none */
    uint32_t pub_seq;                 /* RGM1 pub_seq of the last datagram (first is 1) */
    uint32_t clock_err;               /* failed clock reads (each one fatal: now_locked) */
    uint64_t clock_hw_ns;             /* largest good clock reading: a failed read dates STOP here */
    const char *clock_fail_at;        /* the first failed read once running (main's report): where, */
    uint64_t clock_fail_ns;           /* clock_hw_ns then, */
    int clock_fail_latched;           /* and whether it latched STOP (else the stop had begun) */
    uint32_t ring_w, ring_r, ev_dropped;
} g;

static pthread_mutex_t gmu = PTHREAD_MUTEX_INITIALIZER;       /* the core state, the ring, pub_seq */
static pthread_mutex_t names_mu = PTHREAD_MUTEX_INITIALIZER;  /* g.id_dev (main and the dispatch thread) */
static ev_rec_t ring[RING_N];                                  /* guarded by gmu */
static struct gate_ocb ocb_pool[MAX_OCB];                      /* dispatch thread only */
static uint32_t next_open_id;                                  /* dispatch thread only */

/* Runtime failure that leaves no gate function: print and exit(1) so SLM restarts the process. */
static void fatal(const char *what, int err) {
    fprintf(stderr, "rg_gate: %s: %s (%d); exiting (1)\n", what, strerror(err), err);
    fflush(stdout);
    fflush(stderr);
    exit(1);
}

static void sleep_ms(long ms) {
    struct timespec ts = {ms / 1000, (ms % 1000) * 1000000L};
    nanosleep(&ts, NULL);   /* EINTR (a signal) just ends the sleep early */
}

/* ---------------------------------------------------------------- event ring (gmu) */

static int ev_notable(const rg_gate_event_t *e) {
    return e->n_latch != 0 || e->bound || e->takeover || e->unlatched || e->react || e->hold_end || e->zero_edge;
}

/* caller holds gmu */
static void ring_push_locked(int src, uint64_t now, uint32_t open_id, pid_t pid, int rc, const rg_gate_event_t *e) {
    if (!ev_notable(e)) return;
    if (g.ring_w - g.ring_r >= RING_N) {
        if (g.ev_dropped != UINT32_MAX) g.ev_dropped++;
        return;
    }
    ev_rec_t *r = &ring[g.ring_w % RING_N];
    memset(r, 0, sizeof *r);
    r->t_ns = now;
    r->ticks = g.st.ticks;
    r->latch_ns = g.st.latch_ns;
    r->last_t_dec = g.st.last_counted_t_dec;
    r->ev = *e;
    r->open_id = open_id;
    r->writer_epoch = g.st.writer_epoch;
    r->pid = (int32_t)pid;
    r->writer_pid = (int32_t)g.writer_pid;
    r->rc = (int16_t)rc;
    r->src = (uint8_t)src;
    r->state = g.st.state;
    r->latch_reason = g.st.latch_reason;
    r->fresh = g.st.fresh;
    g.ring_w++;
}

/* caller holds gmu: keep the bound writer's pid for the status line */
static void track_writer_locked(const rg_gate_event_t *e, uint32_t open_id, pid_t pid) {
    if (e->writer == e->prev_writer) return;
    g.writer_pid = (e->writer != 0u && e->writer == open_id) ? pid : 0;
}

/* ---------------------------------------------------------------- output wake */

/* sem_post never blocks; safe from a handler and from the lease thread. At most one wake is
 * outstanding: later ones coalesce until the output thread has taken it. */
static void out_wake(int urgent) {
    if (urgent) atomic_store(&urgent_pending, 1);
    if (atomic_exchange(&out_pending, 1) != 0) { bump(C_OUT_COALESCED); return; }
    if (sem_post(&g.out_sem) == -1) {
        atomic_store(&out_pending, 0);
        bump(C_OUT_WAKE_ERR);
    }
}

/* ---------------------------------------------------------------- clock (gmu) */

/* Caller holds gmu (clock discipline, docs/rg-gate.md section 4). 0 and *t = CLOCK_MONOTONIC in ns (kept in
 * clock_hw_ns when it is the largest so far), or the errno of a failed read, counted in
 * clock_err, with *t untouched. A reading of 0 or a timespec out of range counts as failed
 * (ERANGE). Called directly only at start-up, where a failure is a setup failure (exit 1). */
static int clock_read_locked(uint64_t *t) {
    struct timespec ts;
    memset(&ts, 0, sizeof ts);
    int e = 0;
    uint64_t v = 0;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) e = errno != 0 ? errno : EIO;
    else if (ts.tv_sec < 0 || ts.tv_nsec < 0 || ts.tv_nsec >= (long)NS_PER_S || (uint64_t)ts.tv_sec > CLOCK_SEC_MAX) e = ERANGE;
    else v = (uint64_t)ts.tv_sec * NS_PER_S + (uint64_t)ts.tv_nsec;
    if (e == 0 && v == 0u) e = ERANGE;
    if (e != 0) {
        if (g.clock_err != UINT32_MAX) g.clock_err++;
        return e;
    }
    if (v > g.clock_hw_ns) g.clock_hw_ns = v;
    *t = v;
    return 0;
}

/* now_locked results: the read worked, or it failed and this call latched STOP (the caller
 * wakes the output thread once gmu is unlocked: out_wake(1), for the FINAL datagram), or it
 * failed while the stop had already begun (whoever began it has woken the output thread). */
enum { CLK_OK = 0, CLK_FAIL_LATCHED, CLK_FAIL_STOPPING };

/* Caller holds gmu; every clock read once the threads run (after rg_gate_init). CLK_OK and
 * *now = the clock; otherwise the read failed, and a failed read is never passed on as a time:
 * it is fatal and fails closed at once, in this gmu section. Unless the stop has begun, STOP is
 * latched (rg_gate_stop, event src clock) at clock_hw_ns, the largest good reading, so never
 * earlier than any `now` the core has seen, and g.stopping makes that the last state-changing
 * core call. clock_fatal (also set when the stop had begun) makes main take the stop path and
 * exit 1, like loop_err; no thread exits here. *now = clock_hw_ns then: the caller makes no
 * state-changing core call with it, only the pure rg_gate_output (LATCHED from now on). */
static int now_locked(uint64_t *now, const char *where) {
    const int e = clock_read_locked(now);
    if (e == 0) return CLK_OK;
    *now = g.clock_hw_ns;
    if (atomic_load(&clock_fatal) == 0) {   /* the first one: for main's report */
        g.clock_fail_at = where;
        g.clock_fail_ns = g.clock_hw_ns;
        g.clock_fail_latched = !g.stopping;
        atomic_store(&clock_fatal, e);
    }
    if (g.stopping) return CLK_FAIL_STOPPING;
    rg_gate_event_t ev;
    memset(&ev, 0, sizeof ev);
    rg_gate_stop(&g.st, &g.cfg, g.clock_hw_ns, &ev);
    g.stopping = 1;   /* same section: every later entry point sees STOP and leaves it alone */
    ring_push_locked(SRC_CLOCK, g.clock_hw_ns, 0u, (pid_t)-1, 0, &ev);
    return CLK_FAIL_LATCHED;
}

/* For main's timers and the output thread's late-send check: the same clock, also read under
 * gmu. On a failed read (*t = the last good time) STOP is latched and the output woken. */
static int now_gmu(uint64_t *t, const char *where) {
    pthread_mutex_lock(&gmu);
    const int r = now_locked(t, where);
    pthread_mutex_unlock(&gmu);
    if (r == CLK_FAIL_LATCHED) out_wake(1);
    return r;
}

/* ---------------------------------------------------------------- status text */

typedef struct {
    rg_gate_t st;
    rg_gate_out_t out;
    uint64_t now;
    pid_t writer_pid;
    uint32_t pub_seq, clock_err, ev_dropped;
    int stopping;
} snap_t;

/* caller holds gmu */
static void snap_locked(snap_t *s, uint64_t now) {
    s->st = g.st;
    s->now = now;
    rg_gate_output(&g.st, &g.cfg, now, &s->out);
    s->writer_pid = g.writer_pid;
    s->pub_seq = g.pub_seq;
    s->clock_err = g.clock_err;
    s->ev_dropped = g.ev_dropped;
    s->stopping = g.stopping;
}

typedef struct { char *p; size_t cap, len; } sbuf_t;

__attribute__((format(printf, 2, 3)))
static void sb_add(sbuf_t *b, const char *fmt, ...) {
    if (b->cap == 0 || b->len + 1 >= b->cap) return;
    size_t room = b->cap - b->len;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b->p + b->len, room, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    b->len += (size_t)n >= room ? room - 1 : (size_t)n;
}

static int prio_or_minus1(int v) { return v == INT_MAX ? -1 : v; }

/* One line (newline-terminated, truncated to cap - 1 bytes if it must be): the status read
 * and GATE STATS. Field names never change meaning; new fields are appended. */
static size_t format_line(char *buf, size_t cap, const char *head, const snap_t *s) {
    sbuf_t b = {buf, cap, 0};
    const rg_gate_t *t = &s->st;
    if (cap == 0) return 0;
    buf[0] = '\0';
    sb_add(&b, "%s t_ns=%llu state=%s latch_reason=%s out=%s valid_for_us=%llu fresh=%u k=%u",
           head, (unsigned long long)s->now, t->state == RG_GATE_LIVE ? "LIVE" : "LATCHED",
           rg_gate_latch_name(t->latch_reason), rg_gate_out_name(s->out.reason),
           (unsigned long long)(s->out.valid_for_ns / 1000u), (unsigned)t->fresh, (unsigned)g.cfg.unlatch_k);
    sb_add(&b, " writer=%u writer_pid=%d writer_epoch=%u boot_epoch=%u pub_seq=%u ticks=%llu",
           (unsigned)t->writer, (int)s->writer_pid, (unsigned)t->writer_epoch, (unsigned)t->boot_epoch,
           (unsigned)s->pub_seq, (unsigned long long)t->ticks);
    sb_add(&b, " accepted=%u latches=%u unlatches=%u fresh_ignored_old=%u latch_by=",
           (unsigned)t->accepted, (unsigned)t->latches_total, (unsigned)t->unlatches, (unsigned)t->fresh_ignored_old);
    for (int r = 1; r < RG_GATE_LATCH_N; r++)
        sb_add(&b, "%s%s:%u", r > 1 ? "," : "", rg_gate_latch_name(r), (unsigned)t->latches[r]);
    sb_add(&b, " refused_bad=%u refused_cfg=%u refused_unsafe=%u refused_clock=%u refused_stale=%u refused_order=%u",
           (unsigned)t->refused_bad, (unsigned)t->refused_cfg, (unsigned)t->refused_unsafe,
           (unsigned)t->refused_clock, (unsigned)t->refused_stale, (unsigned)t->refused_order);
    sb_add(&b, " foreign=%u foreign_bad=%u bad_open_id=%u takeovers=%u closes=%u closes_other=%u",
           (unsigned)t->foreign, (unsigned)t->foreign_bad, (unsigned)t->bad_open_id, (unsigned)t->takeovers,
           (unsigned)t->closes, (unsigned)t->closes_other);
    sb_add(&b, " clock_future=%u lag_min_ns=%lld lag_max_ns=%lld react_max=%u react_hist=",
           (unsigned)t->clock_future, (long long)t->lag_min_ns, (long long)t->lag_max_ns, (unsigned)t->react_max);
    for (int i = 0; i < RG_GATE_REACT_BINS; i++)
        sb_add(&b, "%s%d%s:%u", i > 0 ? "," : "", i, i == RG_GATE_REACT_BINS - 1 ? "+" : "", (unsigned)t->react[i]);
    sb_add(&b, " holds=%u hold_cycles_max=%u dec_seq=%u frame_cycle=%llu frame_flags=0x%04x range_age=%u guard_misses=%u",
           (unsigned)t->holds, (unsigned)t->hold_cycles_max, (unsigned)t->dec_seq,
           (unsigned long long)t->cmd_cycle, (unsigned)t->cmd_flags, (unsigned)t->range_age, (unsigned)t->guard_misses);
    sb_add(&b, " out_sent=%u out_urgent=%u out_final=%u out_err=%u out_coalesced=%u out_wake_err=%u",
           cget(C_OUT_SENT), cget(C_OUT_URGENT), cget(C_OUT_FINAL), cget(C_OUT_ERR), cget(C_OUT_COALESCED),
           cget(C_OUT_WAKE_ERR));
    sb_add(&b, " tick_pulses=%u tick_early=%u tick_misses=%u tick_overruns=%u tick_late_max_ns=%lld prio_bad=%u lease_prio_min=%d",
           cget(C_TICK_PULSES), cget(C_TICK_EARLY), cget(C_TICK_MISSES), cget(C_TICK_OVERRUNS),
           (long long)atomic_load(&tick_late_max_ns), cget(C_PRIO_BAD), prio_or_minus1(atomic_load(&lease_prio_min)));
    sb_add(&b, " lease_mask=0x%x lease_prio=%d out_mask=0x%x out_prio=%d dispatch_mask=0x%x dispatch_prio=%d cpu=%d",
           g.lease.rb_mask, g.lease.rb_prio, g.out.rb_mask, g.out.rb_prio, g.disp.rb_mask, g.disp.rb_prio, g.cpu);
    sb_add(&b, " opens=%u open_rejects=%u writes=%u write_badlen=%u write_xtype=%u bad_msg=%u stop_refused=%u reads=%u",
           cget(C_OPENS), cget(C_OPEN_REJECTS), cget(C_WRITES), cget(C_WRITE_BADLEN), cget(C_WRITE_XTYPE),
           cget(C_BAD_MSG), cget(C_STOP_REFUSED), cget(C_READS));
    sb_add(&b, " ev_dropped=%u clock_err=%u loop_err=%d stopping=%d",
           (unsigned)s->ev_dropped, (unsigned)s->clock_err, atomic_load(&loop_err), s->stopping);
    sb_add(&b, " period_us=%u lease_ns=%llu tol_ns=%llu hold_ns=%llu watchdog_ns=%llu spec_tag=0x%08x",
           (unsigned)g.cfg.period_us, (unsigned long long)g.cfg.lease_ns, (unsigned long long)g.cfg.tol_ns,
           (unsigned long long)g.cfg.hold_ns, (unsigned long long)g.cfg.watchdog_ns, (unsigned)g.cfg.spec_tag);
    sb_add(&b, " out_stale=%u out_late=%u send_max_ns=%llu\n", cget(C_OUT_STALE), cget(C_OUT_LATE),
           (unsigned long long)g.send_max_ns);
    if (b.len == 0 || buf[b.len - 1] != '\n') {   /* truncated: end the line anyway */
        if (cap < 2) { buf[0] = '\0'; return 0; }
        if (b.len > cap - 2) b.len = cap - 2;
        buf[b.len++] = '\n';
        buf[b.len] = '\0';
    }
    return b.len;
}

/* ---------------------------------------------------------------- OCB pool (dispatch thread) */

/* Nonzero and not held by any open OCB; never 0 (the core treats open_id 0 as BUSY). */
static uint32_t new_open_id(void) {
    for (int tries = 0; tries <= MAX_OCB + 1; tries++) {
        next_open_id++;
        if (next_open_id == 0u) continue;
        int clash = 0;
        for (int i = 0; i < MAX_OCB; i++)
            if (ocb_pool[i].in_use && ocb_pool[i].open_id == next_open_id) clash = 1;
        if (!clash) return next_open_id;
    }
    return 0u;   /* unreachable: at most MAX_OCB ids are in use */
}

static struct gate_ocb *ocb_alloc(resmgr_context_t *ctp, iofunc_attr_t *attr) {
    (void)attr;
    for (int i = 0; i < MAX_OCB; i++) {
        if (!ocb_pool[i].in_use) {
            uint32_t id = new_open_id();
            memset(&ocb_pool[i], 0, sizeof ocb_pool[i]);
            ocb_pool[i].in_use = 1;
            ocb_pool[i].open_id = id;
            ocb_pool[i].pid = ctp != NULL ? ctp->info.pid : (pid_t)-1;
            bump(C_OPENS);
            return &ocb_pool[i];
        }
    }
    /* open() fails: our allocator refuses a 17th concurrent open. It returns NULL with errno
     * set to ENOMEM; the errno that a client then sees was not observed on the target
     * (docs/rg-gate.md section 13, "Open limit"). */
    bump(C_OPEN_REJECTS);
    errno = ENOMEM;
    return NULL;
}

static void ocb_release(struct gate_ocb *ocb) {
    if (ocb != NULL) ocb->in_use = 0;
}

/* ---------------------------------------------------------------- handlers (dispatch thread) */

/* The core's return code as the writer's errno (rg_gate_core.h). */
static int rc_errno(int rc) {
    switch (rc) {
    case RG_GATE_RC_OK: return EOK;
    case RG_GATE_RC_BAD_FRAME: return EBADMSG;
    case RG_GATE_RC_CFG_MISMATCH: return EINVAL;
    case RG_GATE_RC_UNSAFE_CMD: return ERANGE;
    case RG_GATE_RC_CLOCK: return ETIMEDOUT;
    case RG_GATE_RC_STALE_FRAME: return ETIMEDOUT;
    case RG_GATE_RC_BUSY: return EBUSY;
    default: return EIO;
    }
}

/* Internal diagnostic (the GATE DIAG line; no test judges it): the priority a write handler runs at. */
static void handler_prio_sample(void) {
    int pol = -1;
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    if (pthread_getschedparam(pthread_self(), &pol, &sp) != 0) return;
    int cur = sp.sched_curpriority;
    if (cur < atomic_load(&handler_prio_min)) atomic_store(&handler_prio_min, cur);
    if (cur > atomic_load(&handler_prio_max)) atomic_store(&handler_prio_max, cur);
}

/* write(): one RGC1 frame. Every write reaches the core with len = the client's nbytes, so a
 * refused frame from the bound writer always latches; the payload is copied with
 * resmgr_msgget only when it is exactly 80 bytes (the core reads buf only then). */
static int gate_write(resmgr_context_t *ctp, io_write_t *msg, struct gate_ocb *ocb) {
    int st = iofunc_write_verify(ctp, msg, &ocb->hdr, NULL);
    if (st != EOK) return st;
    bump(C_WRITES);
    uint8_t buf[RG_GATE_CMD_LEN];
    memset(buf, 0, sizeof buf);
    size_t len = 0;
    int msg_err = 0;   /* errno for a write the core could not see whole (it still refuses it) */
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) {
        bump(C_WRITE_XTYPE);   /* pwrite & co: not a frame; len 0 -> BAD_FRAME */
        msg_err = ENOSYS;
    } else {
        uint64_t nbytes = (uint64_t)_IO_WRITE_GET_NBYTES(msg);
        if (nbytes != RG_GATE_CMD_LEN) {
            bump(C_WRITE_BADLEN);   /* refused unread: any length but 80 is BAD_FRAME */
            len = nbytes > 0xFFFFu ? (size_t)0xFFFFu : (size_t)nbytes;
        } else {
            /* The payload follows the io_write header; resmgr_msgget() copies it from the
             * receive buffer (or MsgRead()s it). Fewer bytes than announced = bad message. */
            ssize_t got = resmgr_msgget(ctp, buf, sizeof buf, sizeof msg->i);
            if (got != (ssize_t)sizeof buf) {
                int e = errno;
                bump(C_BAD_MSG);
                msg_err = (got == -1 && e != 0) ? e : EBADMSG;
                memset(buf, 0, sizeof buf);
                len = 0;
            } else {
                len = sizeof buf;
            }
        }
    }
    ocb->pid = ctp->info.pid;
    handler_prio_sample();
    rg_gate_event_t ev;
    memset(&ev, 0, sizeof ev);
    pthread_mutex_lock(&gmu);
    uint64_t now = 0;
    int clk = CLK_OK;
    if (!g.stopping) clk = now_locked(&now, "write");   /* a failed read latches STOP: refused below */
    if (g.stopping) {   /* STOP is latched and stays so: no frame reaches the core any more */
        pthread_mutex_unlock(&gmu);
        if (clk == CLK_FAIL_LATCHED) out_wake(1);   /* the FINAL datagram */
        bump(C_STOP_REFUSED);
        return EIO;
    }
    int rc = rg_gate_on_write(&g.st, &g.cfg, ocb->open_id, buf, len, now, &ev);
    track_writer_locked(&ev, ocb->open_id, ocb->pid);
    ring_push_locked(SRC_WRITE, now, ocb->open_id, ocb->pid, rc, &ev);
    pthread_mutex_unlock(&gmu);
    if (ev.zero_edge) out_wake(1);
    if (msg_err != 0) return msg_err;
    if (rc != RG_GATE_RC_OK) return rc_errno(rc);
    ocb->hdr.attr->flags |= IOFUNC_ATTR_MTIME | IOFUNC_ATTR_CTIME;
    _IO_SET_WRITE_NBYTES(ctp, (int)RG_GATE_CMD_LEN);
    return EOK;
}

/* Status snapshot at offset 0: EXPIRE first (a status read is an entry point), then the
 * state and the output at the same `now`. Formatted outside gmu. */
static void render_status(struct gate_ocb *o) {
    rg_gate_event_t ev;
    snap_t s;
    memset(&ev, 0, sizeof ev);
    memset(&s, 0, sizeof s);
    pthread_mutex_lock(&gmu);
    uint64_t now = 0;
    const int clk = now_locked(&now, "read");   /* failed: STOP latched, snapshot at the last good time */
    if (!g.stopping) {
        rg_gate_expire(&g.st, &g.cfg, now, &ev);
        ring_push_locked(SRC_READ, now, o->open_id, o->pid, 0, &ev);
    }
    snap_locked(&s, now);
    pthread_mutex_unlock(&gmu);
    if (ev.zero_edge || clk == CLK_FAIL_LATCHED) out_wake(1);
    o->status_len = format_line(o->status, sizeof o->status, "GATE STATUS", &s);
}

static int gate_read(resmgr_context_t *ctp, io_read_t *msg, struct gate_ocb *ocb) {
    int st = iofunc_read_verify(ctp, msg, &ocb->hdr, NULL);
    if (st != EOK) return st;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;
    bump(C_READS);
    if (ocb->hdr.offset == 0) render_status(ocb);   /* fresh snapshot for each pass from the start */
    size_t avail = 0;
    if (ocb->hdr.offset >= 0 && (uint64_t)ocb->hdr.offset < ocb->status_len)
        avail = ocb->status_len - (size_t)ocb->hdr.offset;
    uint64_t want = (uint64_t)_IO_READ_GET_NBYTES(msg);
    size_t n = want < avail ? (size_t)want : avail;
    if (n > 0) {
        ssize_t w = resmgr_msgwrite(ctp, ocb->status + ocb->hdr.offset, n, 0);
        if (w == -1) return errno;
        ocb->hdr.offset += (off_t)n;
        ocb->hdr.attr->flags |= IOFUNC_ATTR_ATIME;
    }
    _IO_SET_READ_NBYTES(ctp, (long)n);   /* 0 at the end of the text: EOF for cat */
    return _RESMGR_NPARTS(0);
}

/* close_ocb: the core first (the bound writer's close latches CLOSE_CLEAN or CLOSE_ABRUPT and
 * unbinds; any other close only counts), then the library default, which detaches the OCB
 * and hands it back to the pool. The OCB is not touched after the default. */
static int gate_close_ocb(resmgr_context_t *ctp, void *reserved, struct gate_ocb *ocb) {
    const uint32_t id = ocb->open_id;
    const pid_t pid = ocb->pid;
    rg_gate_event_t ev;
    memset(&ev, 0, sizeof ev);
    pthread_mutex_lock(&gmu);
    uint64_t now = 0;
    int clk = CLK_OK;
    if (!g.stopping) clk = now_locked(&now, "close");   /* a failed read latches STOP instead */
    if (!g.stopping) {
        rg_gate_on_close(&g.st, &g.cfg, id, now, &ev);
        track_writer_locked(&ev, id, pid);
        ring_push_locked(SRC_CLOSE, now, id, pid, 0, &ev);
    }
    pthread_mutex_unlock(&gmu);
    if (ev.zero_edge || clk == CLK_FAIL_LATCHED) out_wake(1);
    return iofunc_close_ocb_default(ctp, reserved, (void *)ocb);   /* hdr is the first member */
}

/* ---------------------------------------------------------------- thread setup */

/* In the new thread, at START_PRIO: pin (unless --cpu -1), read the runmask back, raise to
 * t->prio, read policy and priority back. 0, or -1 with t->err / t->what set. */
static int thread_setup(thr_t *t) {
    if (g.runmask != 0u && ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)g.runmask) == -1) {
        t->err = errno;
        t->what = "ThreadCtl(_NTO_TCTL_RUNMASK)";
        return -1;
    }
    /* Read the runmask back in this thread: _NTO_TCTL_RUNMASK_GET_AND_SET with a mask of 0, as
     * in rg_resmgr.c dispatch_main (ThreadCtl(), QNX 8.0 docs: docs/rg-gate.md section 14). */
    unsigned rm = 0u;
    if (ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET, &rm) == -1) {
        t->err = errno;
        t->what = "runmask read-back";
        return -1;
    }
    t->rb_mask = rm;
    if (g.runmask != 0u && rm != g.runmask) {
        t->err = EINVAL;
        t->what = "runmask read back differs from --cpu";
        return -1;
    }
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = t->prio;
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0) {
        t->err = rc;
        t->what = "pthread_setschedparam(SCHED_FIFO)";
        return -1;
    }
    int pol = -1;
    memset(&sp, 0, sizeof sp);
    rc = pthread_getschedparam(pthread_self(), &pol, &sp);
    if (rc != 0) {
        t->err = rc;
        t->what = "pthread_getschedparam";
        return -1;
    }
    t->rb_policy = pol;
    t->rb_prio = sp.sched_priority;
    if (pol != SCHED_FIFO || sp.sched_priority != t->prio) {
        t->err = EINVAL;
        t->what = "policy/priority read back differs";
        return -1;
    }
    return 0;
}

/* ---------------------------------------------------------------- lease thread (FIFO 66) */

/* Copy of rg_guardd.c ctl_account(): a tick counts at most once in tick_misses however late it
 * is; if it is one period late or more, the releases it overran are added to tick_overruns and
 * the schedule moves past them. */
static void tick_account(int64_t *release, int64_t late, int64_t period, int64_t deadline) {
    if (late > deadline) bump(C_TICK_MISSES);
    if (late > atomic_load(&tick_late_max_ns)) atomic_store(&tick_late_max_ns, late);
    if (late >= period) {
        int64_t k = late / period;
        *release += k * period;
        bump_n(C_TICK_OVERRUNS, k > (int64_t)UINT_MAX ? UINT_MAX : (unsigned)k);
    }
}

/* Per-tick self-check: SCHED_FIFO at LEASE_PRIO, and running at LEASE_PRIO or above now. */
static void lease_prio_check(void) {
    int pol = -1;
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    if (pthread_getschedparam(pthread_self(), &pol, &sp) != 0) { bump(C_PRIO_BAD); return; }
    int cur = sp.sched_curpriority;
    if (pol != SCHED_FIFO || sp.sched_priority != LEASE_PRIO || cur < LEASE_PRIO) bump(C_PRIO_BAD);
    if (cur < atomic_load(&lease_prio_min)) atomic_store(&lease_prio_min, cur);
}

static void *lease_thread(void *arg) {
    thr_t *t = arg;
    if (thread_setup(t) != 0) { sem_post(&g.start_sem); return NULL; }
    const int64_t period = (int64_t)g.cfg.period_ns, deadline = period / 2;
    /* As rg_guardd.c control_thread(): the pulse carries LEASE_PRIO explicitly, and the private
     * channel is created with _NTO_CHF_FIXED_PRIORITY (ChannelCreate(): docs/rg-gate.md section
     * 14). lease_prio_check() verifies the priority every tick. Any setup failure: main exits(1). */
    int chid = ChannelCreate(_NTO_CHF_PRIVATE | _NTO_CHF_FIXED_PRIORITY);
    if (chid == -1) { t->err = errno; t->what = "ChannelCreate"; sem_post(&g.start_sem); return NULL; }
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) { t->err = errno; t->what = "ConnectAttach"; sem_post(&g.start_sem); return NULL; }
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, LEASE_PRIO, LEASE_TICK_CODE, 0);
    timer_t tid;
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) != 0) {
        t->err = errno; t->what = "timer_create"; sem_post(&g.start_sem); return NULL;
    }
    struct itimerspec tol;
    memset(&tol, 0, sizeof tol);
    tol.it_value.tv_nsec = TIMER_TOL_NS;
    /* rg_guardd only warns here; in rg_gate every lease setup failure is fatal (exit 1) */
    if (timer_settime(tid, TIMER_TOLERANCE, &tol, NULL) != 0) {
        t->err = errno; t->what = "timer_settime(TIMER_TOLERANCE)"; sem_post(&g.start_sem); return NULL;
    }
    uint64_t t_first = 0;
    pthread_mutex_lock(&gmu);
    const int cerr = clock_read_locked(&t_first);   /* start-up: a failed read is a setup failure */
    pthread_mutex_unlock(&gmu);
    if (cerr != 0) { t->err = cerr; t->what = "clock_gettime(CLOCK_MONOTONIC)"; sem_post(&g.start_sem); return NULL; }
    int64_t release = (int64_t)t_first + period;
    struct itimerspec its;
    memset(&its, 0, sizeof its);
    its.it_value.tv_sec = release / (int64_t)NS_PER_S;
    its.it_value.tv_nsec = release % (int64_t)NS_PER_S;
    its.it_interval.tv_sec = period / (int64_t)NS_PER_S;
    its.it_interval.tv_nsec = period % (int64_t)NS_PER_S;
    if (timer_settime(tid, TIMER_ABSTIME, &its, NULL) != 0) {
        t->err = errno; t->what = "timer_settime(TIMER_ABSTIME)"; sem_post(&g.start_sem); return NULL;
    }
    g.lease_coid = coid;
    sem_post(&g.start_sem);

    struct _pulse p;
    int rx_err = 0;
    while (!atomic_load(&lease_stop)) {
        if (MsgReceivePulse(chid, &p, sizeof p, NULL) == -1) {
            int e = errno;   /* EINTR is not a failure; anything else repeated is */
            if (e != EINTR && ++rx_err >= RX_ERR_MAX) fatal("lease: MsgReceivePulse failed repeatedly", e);
            continue;
        }
        rx_err = 0;
        if (p.code == LEASE_STOP_CODE) break;
        if (p.code != LEASE_TICK_CODE) continue;
        bump(C_TICK_PULSES);
        lease_prio_check();
        rg_gate_event_t e;
        memset(&e, 0, sizeof e);
        int ticked = 0;
        pthread_mutex_lock(&gmu);
        uint64_t now = 0;
        const int clk = now_locked(&now, "tick");
        if (clk != CLK_OK) {   /* STOP latched: no tick, and this pulse's lateness is unknown */
            pthread_mutex_unlock(&gmu);
            release += period;   /* counted as on time, so no miss or overrun is made up later */
            if (clk == CLK_FAIL_LATCHED) out_wake(1);   /* the FINAL datagram */
            continue;
        }
        int64_t late = (int64_t)now - release;
        /* Our rule (as in rg_guardd.c control_thread): a tick pulse taken more than half a period
         * before the release this loop expects is counted in tick_early and dropped. It does not
         * tick the core, and `release` is left as it is: the next pulse is judged against it. */
        if (late < -deadline) {
            pthread_mutex_unlock(&gmu);
            bump(C_TICK_EARLY);
            continue;
        }
        tick_account(&release, late, period, deadline);
        release += period;
        if (!g.stopping) {
            rg_gate_tick(&g.st, &g.cfg, now, &e);
            ring_push_locked(SRC_TICK, now, 0u, (pid_t)-1, 0, &e);
            ticked = 1;
        }
        pthread_mutex_unlock(&gmu);
        if (ticked) out_wake(e.zero_edge);
    }
    timer_delete(tid);
    return NULL;
}

/* ---------------------------------------------------------------- output thread (FIFO 54) */

static uint8_t pub_kind_of(int final, int urgent) {
    return (uint8_t)(final ? RG_GATE_PUB_FINAL : urgent ? RG_GATE_PUB_URGENT : RG_GATE_PUB_TICK);
}

static void *output_thread(void *arg) {
    thr_t *t = arg;
    int ok = thread_setup(t) == 0;
    sem_post(&g.start_sem);
    if (!ok) return NULL;
    int wait_err = 0;
    for (;;) {
        if (sem_wait(&g.out_sem) == -1) {
            int e = errno;
            if (e != EINTR && ++wait_err >= RX_ERR_MAX) fatal("output: sem_wait failed repeatedly", e);
            continue;
        }
        wait_err = 0;
        atomic_store(&out_pending, 0);   /* before reading the state, so a later wake posts again */
        const int urgent = atomic_exchange(&urgent_pending, 0) != 0;
        rg_gate_out_t o;
        rg_gate_motor_t m;
        uint8_t dgram[RG_GATE_MOTOR_LEN + RG_LINK_TRAILER];   /* the tag only with --plant-keyfile */
        memset(&o, 0, sizeof o);
        memset(&m, 0, sizeof m);
        pthread_mutex_lock(&gmu);
        uint64_t now = 0;
        (void)now_locked(&now, "output");   /* failed: STOP latched (stopping), so this one is the FINAL */
        int final = g.stopping;
        uint8_t kind = pub_kind_of(final, urgent);
        rg_gate_output(&g.st, &g.cfg, now, &o);   /* evaluated at send time (docs/rg-gate.md section 5) */
        g.pub_seq++;
        rg_gate_motor_fill(&g.st, &o, g.pub_seq, kind, &m);
        pthread_mutex_unlock(&gmu);
        uint64_t now2 = 0;
        if (o.reason != RG_GATE_OUT_PASS) {
            rg_gate_motor_encode(&m, dgram);   /* a zero is harmless however late it arrives */
        } else {
            /* The plant counts valid_for from the datagram's arrival, so a PASS must leave soon
             * after its evaluation (docs/rg-gate.md sections 5 and 6). Check again right before send(), under gmu.
             * If this thread was held since the evaluation (preempted, SIGSTOP) for more than
             * send_max_ns, the PASS has run out, the stop has begun, or an entry point has
             * published a drop to zero since this wake (urgent_pending: a latch, a zone zero),
             * that PASS never leaves: evaluate again at now2 with the same pub_seq and send the
             * result (FINAL if stopping). Otherwise lower valid_for by the time since the
             * evaluation, so it counts from now2. What no check can see is a delay after it,
             * inside send() (io-sock) or in the few instructions before send(): out_late counts
             * PASS datagrams whose send() returned more than send_max_ns after the check. A
             * failed read here latches STOP (now_locked; now2 = the last good time): the
             * stopping branch below sends the FINAL instead. */
            pthread_mutex_lock(&gmu);
            (void)now_locked(&now2, "output");
            const uint64_t d = now2 >= now ? now2 - now : UINT64_MAX;   /* the clock went back: stale */
            const int zeroed = atomic_exchange(&urgent_pending, 0) != 0;   /* this datagram is that urgent one */
            if (zeroed || g.stopping || d > g.send_max_ns || d > o.valid_for_ns) {
                if (d > g.send_max_ns) bump(C_OUT_STALE);
                final = g.stopping;
                kind = pub_kind_of(final, urgent || zeroed);
                rg_gate_output(&g.st, &g.cfg, now2, &o);
                rg_gate_motor_fill(&g.st, &o, m.pub_seq, kind, &m);
            } else {
                const uint64_t us = (o.valid_for_ns - d) / 1000u;   /* = rg_gate_output(now2).valid_for */
                m.valid_for_us = us > UINT32_MAX ? UINT32_MAX : (uint32_t)us;
            }
            rg_gate_motor_encode(&m, dgram);
            pthread_mutex_unlock(&gmu);
        }
        const size_t dlen = plant_auth ? rg_link_sign(&plant_link, dgram, RG_GATE_MOTOR_LEN, rg_link_realtime_ns())
                                       : RG_GATE_MOTOR_LEN;
        ssize_t n = send(g.sock, dgram, dlen, 0);   /* only this thread can block on io-sock */
        if (n == (ssize_t)dlen) {
            bump(C_OUT_SENT);
            if (kind == RG_GATE_PUB_URGENT) bump(C_OUT_URGENT);
            if (kind == RG_GATE_PUB_FINAL) bump(C_OUT_FINAL);
            if (o.reason == RG_GATE_OUT_PASS) {
                uint64_t now3 = 0;   /* a failed read: STOP latched, this thread woken for the FINAL */
                if (now_gmu(&now3, "output") == CLK_OK && (now3 < now2 || now3 - now2 > g.send_max_ns)) bump(C_OUT_LATE);
            }
        } else {
            bump(C_OUT_ERR);
        }
        if (final) {
            atomic_store(&out_final_done, 1);
            break;
        }
    }
    return NULL;
}

/* ---------------------------------------------------------------- dispatch thread (FIFO 64) */

static int on_stop_pulse(message_context_t *ctp, int code, unsigned flags, void *handle) {
    (void)ctp; (void)code; (void)flags; (void)handle;
    return 0;   /* only wakes dispatch_block(); the loop then sees disp_stop */
}

/* Removes the name: new open()s fail, existing bindings are invalidated. Called by main on
 * the stop path and by the dispatch thread on a loop error. */
static void detach_name(void) {
    (void)pthread_mutex_lock(&names_mu);
    if (g.id_dev != -1) { (void)resmgr_detach(g.dpp, g.id_dev, _RESMGR_DETACH_ALL); g.id_dev = -1; }
    (void)pthread_mutex_unlock(&names_mu);
}

static void *dispatch_thread(void *arg) {
    thr_t *t = arg;
    int ok = thread_setup(t) == 0;   /* priority and runmask read back before any message */
    sem_post(&g.start_sem);
    if (!ok) return NULL;
    while (!atomic_load(&disp_stop)) {
        dispatch_context_t *c = dispatch_block(g.ctp);
        if (c == NULL) {
            int e = errno;
            if (e == EINTR) continue;       /* signals are blocked here; kept for safety */
            atomic_store(&loop_err, e != 0 ? e : EIO);
            break;
        }
        g.ctp = c;
        (void)dispatch_handler(c);
    }
    /* Ended on an error: nobody receives on the channel any more. Remove the name now so new
     * open()s fail at once; no frame arrives, so the lease latches; main sees loop_err and
     * exits(1) for an SLM restart (docs/rg-gate.md section 8, exit codes). */
    if (atomic_load(&loop_err) != 0) detach_name();
    return NULL;
}

/* ---------------------------------------------------------------- main helpers */

/* Explicit scheduling at START_PRIO (never inherited from main), all signals blocked in the new
 * thread (rg_resmgr.c:401-415). Waits for the thread's start report. 0, or an errno. */
static int start_thread(thr_t *t, void *(*fn)(void *)) {
    pthread_attr_t pa;
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = START_PRIO;
    int rc = pthread_attr_init(&pa);
    if (rc != 0) return rc;
    rc = pthread_attr_setinheritsched(&pa, PTHREAD_EXPLICIT_SCHED);
    if (rc == 0) rc = pthread_attr_setschedpolicy(&pa, SCHED_FIFO);
    if (rc == 0) rc = pthread_attr_setschedparam(&pa, &sp);
    if (rc == 0) {
        sigset_t all, old;
        sigfillset(&all);
        pthread_sigmask(SIG_SETMASK, &all, &old);   /* the new thread starts with all signals blocked */
        rc = pthread_create(&t->tid, &pa, fn, t);
        pthread_sigmask(SIG_SETMASK, &old, NULL);
    }
    pthread_attr_destroy(&pa);
    if (rc != 0) return rc;
    t->started = 1;
    int w;
    while ((w = sem_wait(&g.start_sem)) == -1 && errno == EINTR) {}
    if (w == -1) return errno != 0 ? errno : EIO;
    return 0;
}

static void print_event(const ev_rec_t *r) {
    const rg_gate_event_t *e = &r->ev;
    char tail[96];
    int tn = snprintf(tail, sizeof tail, "t_ns=%llu tick=%llu", (unsigned long long)r->t_ns, (unsigned long long)r->ticks);
    if (tn < 0) tail[0] = '\0';
    for (int i = 0; i < (int)e->n_latch && i < RG_GATE_EV_LATCH_MAX; i++) {
        if (r->src == SRC_WRITE)
            printf("GATE EV LATCH reason=%s src=%s open_id=%u pid=%d rc=%s state=%s %s\n",
                   rg_gate_latch_name(e->latch[i]), src_name(r->src), (unsigned)r->open_id, (int)r->pid,
                   rg_gate_rc_name(r->rc), r->state == RG_GATE_LIVE ? "LIVE" : "LATCHED", tail);
        else
            printf("GATE EV LATCH reason=%s src=%s open_id=%u pid=%d state=%s %s\n",
                   rg_gate_latch_name(e->latch[i]), src_name(r->src), (unsigned)r->open_id, (int)r->pid,
                   r->state == RG_GATE_LIVE ? "LIVE" : "LATCHED", tail);
    }
    if (e->takeover)
        printf("GATE EV TAKEOVER prev=%u writer=%u pid=%d epoch=%u %s\n", (unsigned)e->prev_writer,
               (unsigned)e->writer, (int)r->pid, (unsigned)r->writer_epoch, tail);
    if (e->bound)
        printf("GATE EV BIND writer=%u pid=%d epoch=%u takeover=%u %s\n", (unsigned)e->writer, (int)r->pid,
               (unsigned)r->writer_epoch, (unsigned)e->takeover, tail);
    if (e->unlatched) {
        char seqs[128];
        size_t sl = 0;
        seqs[0] = '\0';
        for (int i = 0; i < (int)e->n_unlatch_seq && i < (int)RG_GATE_K_MAX; i++) {
            int n = snprintf(seqs + sl, sizeof seqs - sl, "%s%u", i > 0 ? "," : "", (unsigned)e->unlatch_seq[i]);
            if (n < 0 || (size_t)n >= sizeof seqs - sl) break;
            sl += (size_t)n;
        }
        printf("GATE EV UNLATCH fresh=%u dec_seq=%s writer=%u pid=%d latch_ns=%llu last_t_dec=%llu %s\n",
               (unsigned)r->fresh, seqs, (unsigned)e->writer, (int)r->writer_pid,
               (unsigned long long)r->latch_ns, (unsigned long long)r->last_t_dec, tail);
    }
    if (e->react)
        printf("GATE EV REACT range_age=%u open_id=%u pid=%d %s\n", (unsigned)e->react_age, (unsigned)r->open_id,
               (int)r->pid, tail);
    if (e->hold_end)
        printf("GATE EV HOLD_END cycles=%u open_id=%u pid=%d %s\n", (unsigned)e->hold_cycles, (unsigned)r->open_id,
               (int)r->pid, tail);
    if (e->zero_edge)
        printf("GATE EV ZERO src=%s open_id=%u pid=%d latch_reason=%s %s\n", src_name(r->src), (unsigned)r->open_id,
               (int)r->pid, rg_gate_latch_name(r->latch_reason), tail);
}

/* main only: copies at most RING_CHUNK entries per gmu section, prints with gmu released */
static ev_rec_t ring_out[RING_CHUNK];
static void drain_ring(void) {
    for (;;) {
        uint32_t n;
        pthread_mutex_lock(&gmu);
        n = g.ring_w - g.ring_r;
        if (n > RING_CHUNK) n = RING_CHUNK;
        for (uint32_t i = 0; i < n; i++) ring_out[i] = ring[(g.ring_r + i) % RING_N];
        g.ring_r += n;
        pthread_mutex_unlock(&gmu);
        if (n == 0u) break;
        for (uint32_t i = 0; i < n; i++) print_event(&ring_out[i]);
    }
    fflush(stdout);
}

static char stats_buf[4096];   /* main only */
static void print_stats(const char *head) {
    snap_t s;
    memset(&s, 0, sizeof s);
    pthread_mutex_lock(&gmu);
    uint64_t now = 0;
    const int clk = now_locked(&now, "main");   /* failed: STOP latched, snapshot at the last good time */
    snap_locked(&s, now);
    pthread_mutex_unlock(&gmu);
    if (clk == CLK_FAIL_LATCHED) out_wake(1);
    (void)format_line(stats_buf, sizeof stats_buf, head, &s);
    fputs(stats_buf, stdout);
    fflush(stdout);
}

/* main only: one stderr line for a failed clock read (clock_fatal), printed once */
static void clock_report(void) {
    static int done;
    const int e = atomic_load(&clock_fatal);
    if (e == 0 || done) return;
    done = 1;
    pthread_mutex_lock(&gmu);
    const char *at = g.clock_fail_at;
    const unsigned long long t = (unsigned long long)g.clock_fail_ns;
    const int latched = g.clock_fail_latched;
    const unsigned n = (unsigned)g.clock_err;
    pthread_mutex_unlock(&gmu);
    if (latched)
        fprintf(stderr, "rg_gate: clock_gettime(CLOCK_MONOTONIC) failed (%s): %s (%d); STOP latched at the last good time"
                        " t_ns=%llu, clock_err=%u; stop path, exit (1)\n", at != NULL ? at : "?", strerror(e), e, t, n);
    else
        fprintf(stderr, "rg_gate: clock_gettime(CLOCK_MONOTONIC) failed (%s): %s (%d) after the stop path had latched"
                        " STOP; last good time t_ns=%llu, clock_err=%u; exit (1)\n", at != NULL ? at : "?", strerror(e), e, t, n);
    fflush(stderr);
}

static void on_signal(int sig) { (void)sig; g_quit = 1; }

/* Stop-path backstop: only async-signal-safe calls (write, _exit) in the handler. */
static void on_backstop(int sig) {
    static const char m[] = "GATE stop backstop: the stop path took too long; exiting (1)\n";
    (void)sig;
    ssize_t rc = write(STDOUT_FILENO, m, sizeof m - 1);
    (void)rc;
    _exit(1);
}

static void teardown(void) {
    if (g.self_coid != -1) { (void)ConnectDetach(g.self_coid); g.self_coid = -1; }
    if (g.pulse_code != -1) { (void)pulse_detach(g.dpp, g.pulse_code, 0); g.pulse_code = -1; }
    if (g.ctp != NULL) { dispatch_context_free(g.ctp); g.ctp = NULL; }
    if (g.dpp != NULL) { (void)dispatch_destroy(g.dpp); g.dpp = NULL; }
}

/* SIGTERM / SIGINT / --seconds / dispatch loop error / failed clock read (docs/rg-gate.md sections 4 and 10):
 * LATCHED(STOP), one last datagram (FINAL), then the name and the threads. Returns the exit
 * code: 1 whenever a clock read failed, also during this stop path. */
static int gate_stop(int code, const char *why) {
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_backstop;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGALRM, &sa, NULL);
    alarm(STOP_BACKSTOP_S);

    rg_gate_event_t ev;
    memset(&ev, 0, sizeof ev);
    pthread_mutex_lock(&gmu);
    uint64_t now = 0;
    /* Not if a failed clock read has latched STOP already; a failed read here latches it itself,
     * at the last good time (now_locked). Either way STOP is latched exactly once. */
    if (!g.stopping && now_locked(&now, "stop") == CLK_OK) {
        rg_gate_stop(&g.st, &g.cfg, now, &ev);
        g.stopping = 1;   /* same section: every later entry point sees STOP and leaves it alone */
        ring_push_locked(SRC_STOP, now, 0u, (pid_t)-1, 0, &ev);
    }
    pthread_mutex_unlock(&gmu);
    out_wake(1);
    for (int i = 0; i < STOP_WAIT_MS / 10 && !atomic_load(&out_final_done); i++) sleep_ms(10);

    /* names first, while the dispatch thread still runs (rg_resmgr_stop order) */
    detach_name();
    atomic_store(&disp_stop, 1);
    if (g.disp.started) {
        if (MsgSendPulse(g.self_coid, DISPATCH_PRIO, g.pulse_code, 0) == -1)
            (void)pthread_cancel(g.disp.tid);   /* fallback: MsgReceive() is a cancellation point */
        (void)pthread_join(g.disp.tid, NULL);
        g.disp.started = 0;
    }
    atomic_store(&lease_stop, 1);
    if (g.lease.started) {
        /* the stop pulse ends the wait at once; without it the next timer pulse (<= P) does */
        if (g.lease_coid != -1) (void)MsgSendPulse(g.lease_coid, LEASE_PRIO, LEASE_STOP_CODE, 0);
        (void)pthread_join(g.lease.tid, NULL);
        g.lease.started = 0;
    }
    /* the output thread ends after its FINAL datagram; one stuck in send() is left to exit() */
    if (g.out.started && atomic_load(&out_final_done)) {
        (void)pthread_join(g.out.tid, NULL);
        g.out.started = 0;
    }
    if (!g.disp.started) teardown();   /* dispatch_destroy: queued senders get an error */
    drain_ring();
    print_stats("GATE STATS");
    printf("GATE DIAG handler_curprio_min=%d handler_curprio_max=%d (internal: write handlers' priority)\n",
           prio_or_minus1(atomic_load(&handler_prio_min)), atomic_load(&handler_prio_max));
    if (atomic_load(&clock_fatal) != 0) {   /* a clock read failed, before or during the stop path */
        clock_report();
        code = 1;
    }
    /* final_sent: send() took the FINAL datagram (out_final); final_done: the output thread made
     * its FINAL attempt, whether send() succeeded or not */
    printf("GATE exit why=%s code=%d final_sent=%u final_done=%d\n", why, code, cget(C_OUT_FINAL),
           atomic_load(&out_final_done));
    fflush(stdout);
    alarm(0);   /* the stop path is done: no backstop */
    return code;
}

static void usage(const char *argv0) {
    fprintf(stderr,
            "usage: %s --plant A.B.C.D[:PORT] [--dev PATH] [--period-us N] [--lease-periods N]\n"
            "          [--unlatch-decisions K] [--writer-uid UID] [--reader-gid GID] [--cpu N|-1]\n"
            "          [--run-as UID:GID|NAME] [--seconds N] [--plant-keyfile PATH]\n"
            "  defaults: --dev %s --period-us 10000 --lease-periods 2 --unlatch-decisions 2\n"
            "            --writer-uid 1001 --reader-gid 1005 --cpu 2 --seconds 0 (forever), port %d\n"
            "  --run-as is required when started as root; --cpu refuses CPU 0 and the last CPU\n",
            argv0, DEFAULT_DEV, DEFAULT_PORT);
}

static int parse_long(const char *s, long lo, long hi, long *out) {
    if (s == NULL || *s == '\0') return -1;
    char *end = NULL;
    errno = 0;
    long v = strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v < lo || v > hi) return -1;
    *out = v;
    return 0;
}

/* "A.B.C.D" or "A.B.C.D:PORT" (port 1..65535, default DEFAULT_PORT). 0, or -1. */
static int parse_plant(const char *s, struct sockaddr_in *out, char *txt, size_t txtcap) {
    char host[64];
    size_t n = strlen(s);
    if (n == 0 || n >= sizeof host) return -1;
    memcpy(host, s, n + 1);
    long port = DEFAULT_PORT;
    char *colon = strrchr(host, ':');
    if (colon != NULL) {
        *colon = '\0';
        if (parse_long(colon + 1, 1, 65535, &port) != 0) return -1;
    }
    memset(out, 0, sizeof *out);
    out->sin_family = AF_INET;
    out->sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, host, &out->sin_addr) != 1) return -1;
    int w = snprintf(txt, txtcap, "%s:%ld", host, port);
    return (w < 0 || (size_t)w >= txtcap) ? -1 : 0;
}

static void init_attr(iofunc_attr_t *a, mode_t mode, uid_t uid, gid_t gid) {
    iofunc_attr_init(a, S_IFCHR | (mode & 0777), NULL, NULL);
    a->mount = &g.mount;   /* gives the iofunc layer our ocb_alloc/ocb_release */
    a->uid = uid;
    a->gid = gid;
}

/* Setup failure before or during thread start: no gate function, exit(1). */
static int setup_fail(const char *what, int err) {
    fprintf(stderr, "rg_gate: setup: %s: %s (%d); exiting (1)\n", what, strerror(err), err);
    fflush(stdout);
    fflush(stderr);
    return 1;
}

/* ---------------------------------------------------------------- main */

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    const char *dev = DEFAULT_DEV, *plant = NULL, *run_as = NULL, *plant_keyfile = NULL;
    long period_us = 10000, lease_periods = 2, unlatch_k = 2, writer_uid = 1001, reader_gid = 1005;
    long cpu = 2, run_seconds = 0;

    /* 1. Parse and validate (exit 2). */
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        const char *v = i + 1 < argc ? argv[i + 1] : NULL;
        int bad = 0;
        if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) { usage(argv[0]); return 0; }
        else if (strcmp(a, "--dev") == 0 && v) { dev = v; i++; }
        else if (strcmp(a, "--plant") == 0 && v) { plant = v; i++; }
        else if (strcmp(a, "--run-as") == 0 && v) { run_as = v; i++; }
        else if (strcmp(a, "--plant-keyfile") == 0 && v) { plant_keyfile = v; i++; }
        else if (strcmp(a, "--period-us") == 0 && v) { bad = parse_long(v, 0, 100000000L, &period_us); i++; }
        else if (strcmp(a, "--lease-periods") == 0 && v) { bad = parse_long(v, 0, 1000, &lease_periods); i++; }
        else if (strcmp(a, "--unlatch-decisions") == 0 && v) { bad = parse_long(v, 0, 1000, &unlatch_k); i++; }
        else if (strcmp(a, "--writer-uid") == 0 && v) { bad = parse_long(v, 0, INT32_MAX, &writer_uid); i++; }
        else if (strcmp(a, "--reader-gid") == 0 && v) { bad = parse_long(v, 0, INT32_MAX, &reader_gid); i++; }
        else if (strcmp(a, "--cpu") == 0 && v) { bad = parse_long(v, -1, 31, &cpu); i++; }
        else if (strcmp(a, "--seconds") == 0 && v) { bad = parse_long(v, 0, 31536000L, &run_seconds); i++; }
        else bad = 1;
        if (bad) {
            fprintf(stderr, "rg_gate: bad or unknown argument '%s'%s%s\n", a, v ? " " : "", v ? v : "");
            usage(argv[0]);
            return 2;
        }
    }
    size_t dlen = strlen(dev);
    if (dlen < 2 || dlen > DEV_MAX || dev[0] != '/' || dev[dlen - 1] == '/') {
        fprintf(stderr, "rg_gate: --dev must be an absolute path of 2..%d bytes without a trailing '/'\n", DEV_MAX);
        return 2;
    }
    memcpy(g.dev, dev, dlen + 1);
    if (plant == NULL || parse_plant(plant, &g.plant, g.plant_txt, sizeof g.plant_txt) != 0) {
        fprintf(stderr, "rg_gate: --plant A.B.C.D[:PORT] is required (IPv4 address, port 1..65535)\n");
        usage(argv[0]);
        return 2;
    }
    g.ncpu = _syspage_ptr->num_cpu;
    g.cpu = (int)cpu;
    if (cpu == -1) {
        g.runmask = 0u;   /* explicitly unpinned (small targets) */
    } else if (cpu <= 0 || cpu >= g.ncpu || cpu == g.ncpu - 1) {
        fprintf(stderr, "rg_gate: --cpu %ld refused: not CPU 0, not the last CPU (%d), below %d; -1 = unpinned\n",
                cpu, g.ncpu - 1, g.ncpu);
        return 2;
    } else {
        g.runmask = 1u << (unsigned)cpu;
    }
    g.writer_uid = (uid_t)writer_uid;
    g.reader_gid = (gid_t)reader_gid;
    g.run_seconds = run_seconds;
    /* Never from a frame: period, lease and K from the command line; caps, hold limit, watchdog
     * and the spec tag from gen/rg_config.h (docs/rg-gate.md section 8). Includes the start-up check L + P <= W. */
    int vrc = rg_gate_cfg_init(&g.cfg, (uint32_t)period_us, (uint32_t)lease_periods, (uint32_t)unlatch_k,
                               RG_ROBOT_MAX_SPEED_MPS + RG_GATE_CAP_TOL, RG_ROBOT_MAX_YAW_RATE_RADPS + RG_GATE_CAP_TOL,
                               RG_PROPOSAL_MAX_AGE_NS, RG_WATCHDOG_TIMEOUT_NS, rg_gate_spec_tag(RG_SPEC_SHA256));
    if (vrc != 0) {
        fprintf(stderr, "rg_gate: refusing to start: configuration: %s (%d)\n", rg_gate_cfg_error(vrc), vrc);
        return 2;
    }
    g.send_max_ns = g.cfg.period_ns / 10u < SEND_MAX_NS ? g.cfg.period_ns / 10u : SEND_MAX_NS;
    rg_priv_cfg_t pc;
    rg_priv_defaults(&pc);
    pc.max_priority = MAX_PRIO;
    pc.need_hires_timer = 1;
    pc.need_pathspace = 0;   /* the name is attached as root before the drop */
    pc.deny_spawn = 1;
    if (run_as != NULL && rg_priv_parse_user(run_as, &pc) != 0) return 2;
    if (run_as == NULL && geteuid() == 0) {
        fprintf(stderr, "rg_gate: --run-as UID:GID is required when started as root (never keeps root)\n");
        return 2;
    }
    if (plant_keyfile != NULL) {   /* read before the privilege drop, like rg_guardd's key files */
        if (rg_link_load_key(plant_keyfile, plant_link.key) != 0) {
            fprintf(stderr, "rg_gate: --plant-keyfile %s: expected one line of 64 hex characters\n", plant_keyfile);
            return 2;
        }
        plant_auth = 1;
        fprintf(stderr, "rg_gate: RGM1 datagrams carry a link tag (t_ns + HMAC, %d more bytes)\n", RG_LINK_TRAILER);
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    g.id_dev = g.pulse_code = g.self_coid = g.lease_coid = g.sock = -1;
    g.lease.name = "lease"; g.lease.prio = LEASE_PRIO;
    g.out.name = "output"; g.out.prio = OUT_PRIO;
    g.disp.name = "dispatch"; g.disp.prio = DISPATCH_PRIO;

    /* 2. As root: dispatch, attach, stop pulse, context (rg_resmgr.c rg_resmgr_start shape). */
    memset(ocb_pool, 0, sizeof ocb_pool);
    if ((g.dpp = dispatch_create()) == NULL) return setup_fail("dispatch_create", errno);
    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof rattr);
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;         /* an 80-byte frame arrives inside the receive buffer */
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &g.connect_funcs, _RESMGR_IO_NFUNCS, &g.io_funcs);
    g.io_funcs.read = gate_read;
    g.io_funcs.write = gate_write;
    g.io_funcs.close_ocb = gate_close_ocb;
    g.ocb_funcs.nfuncs = _IOFUNC_NFUNCS;
    g.ocb_funcs.ocb_calloc = ocb_alloc;
    g.ocb_funcs.ocb_free = ocb_release;
    g.mount.funcs = &g.ocb_funcs;
    init_attr(&g.attr, NODE_MODE, g.writer_uid, g.reader_gid);
    g.id_dev = resmgr_attach(g.dpp, &rattr, g.dev, _FTYPE_ANY, 0, &g.connect_funcs, &g.io_funcs, &g.attr);
    if (g.id_dev == -1) return setup_fail("resmgr_attach (needs root or PROCMGR_AID_PATHSPACE)", errno);
    g.pulse_code = pulse_attach(g.dpp, MSG_FLAG_ALLOC_PULSE, 0, on_stop_pulse, NULL);
    if (g.pulse_code == -1) return setup_fail("pulse_attach", errno);
    g.self_coid = message_connect(g.dpp, MSG_FLAG_SIDE_CHANNEL);
    if (g.self_coid == -1) return setup_fail("message_connect", errno);
    /* the context is sized for everything attached above, so allocate it last */
    if ((g.ctp = dispatch_context_alloc(g.dpp)) == NULL) return setup_fail("dispatch_context_alloc", errno);

    /* 3. Privileges: PRIORITY 1..66, HIGH_RESOLUTION_TIMER, no PATHSPACE, no spawn, --run-as. */
    if (rg_priv_drop(&pc) != 0) {
        fprintf(stderr, "rg_gate: privilege drop failed; exiting (1)\n");
        return 1;
    }
    rg_priv_report();

    /* 4. UDP socket connected to the plant, the semaphores. */
    g.sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (g.sock < 0) return setup_fail("socket", errno);
    if (connect(g.sock, (struct sockaddr *)&g.plant, sizeof g.plant) != 0) return setup_fail("connect --plant", errno);
    if (sem_init(&g.out_sem, 0, 0) == -1) return setup_fail("sem_init (output wake)", errno);
    if (sem_init(&g.start_sem, 0, 0) == -1) return setup_fail("sem_init (start)", errno);

    /* 5. LATCHED(START) with this boot's epoch. rg_gate_init dates START at t0, so a failed
     * read is a setup failure (exit 1), never a START at a time that was not read. */
    uint64_t t0 = 0;
    pthread_mutex_lock(&gmu);
    const int cerr = clock_read_locked(&t0);
    if (cerr != 0) {
        pthread_mutex_unlock(&gmu);
        return setup_fail("clock_gettime(CLOCK_MONOTONIC)", cerr);
    }
    rg_gate_init(&g.st, t0);
    {
        rg_gate_event_t ev0;   /* rg_gate_init has no event out: record its START latch for the log */
        memset(&ev0, 0, sizeof ev0);
        ev0.n_latch = 1;
        ev0.latch[0] = RG_GATE_LATCH_START;
        ring_push_locked(SRC_INIT, t0, 0u, (pid_t)-1, 0, &ev0);
    }
    const uint32_t boot_epoch = g.st.boot_epoch;
    pthread_mutex_unlock(&gmu);
    printf("GATE start pid=%d dev=%s mode=0%o writer_uid=%d reader_gid=%d plant=%s cpu=%d runmask=0x%x ncpu=%d"
           " period_us=%u lease_periods=%u lease_ns=%llu k=%u tol_ns=%llu hold_ns=%llu watchdog_ns=%llu"
           " vmax=%.6f wmax=%.6f spec_tag=0x%08x boot_epoch=%u seconds=%ld\n",
           (int)getpid(), g.dev, (unsigned)NODE_MODE, (int)g.writer_uid, (int)g.reader_gid, g.plant_txt, g.cpu,
           g.runmask, g.ncpu, (unsigned)g.cfg.period_us, (unsigned)g.cfg.lease_periods,
           (unsigned long long)g.cfg.lease_ns, (unsigned)g.cfg.unlatch_k, (unsigned long long)g.cfg.tol_ns,
           (unsigned long long)g.cfg.hold_ns, (unsigned long long)g.cfg.watchdog_ns, (double)g.cfg.vmax_mps,
           (double)g.cfg.wmax_radps, (unsigned)g.cfg.spec_tag, (unsigned)boot_epoch, g.run_seconds);

    /* 6. Threads, each reporting its read-backs; any failure or mismatch: exit(1). The dispatch
     * thread comes last, so no message is served before the lease and output threads run. */
    thr_t *order[3] = {&g.lease, &g.out, &g.disp};
    void *(*fns[3])(void *) = {lease_thread, output_thread, dispatch_thread};
    for (int i = 0; i < 3; i++) {
        int rc = start_thread(order[i], fns[i]);
        if (rc != 0) return setup_fail(order[i]->name, rc);
        if (order[i]->err != 0) {
            fprintf(stderr, "rg_gate: %s thread: %s: %s (%d); read-back mask=0x%x policy=%d prio=%d (want 0x%x FIFO %d);"
                            " exiting (1)\n", order[i]->name, order[i]->what ? order[i]->what : "?",
                    strerror(order[i]->err), order[i]->err, order[i]->rb_mask, order[i]->rb_policy,
                    order[i]->rb_prio, g.runmask, order[i]->prio);
            fflush(stdout);
            return 1;
        }
    }
    printf("GATE up pid=%d dev=%s lease=0x%x/%d output=0x%x/%d dispatch=0x%x/%d uid=%d gid=%d\n",
           (int)getpid(), g.dev, g.lease.rb_mask, g.lease.rb_prio, g.out.rb_mask, g.out.rb_prio,
           g.disp.rb_mask, g.disp.rb_prio, (int)getuid(), (int)getgid());
    drain_ring();

    /* 7. Supervise: events every 100 ms, GATE STATS every second. A failed clock read in any
     * thread has latched STOP and woken the output thread for the FINAL already; main sees
     * clock_fatal (like loop_err) and takes the stop path, exit 1. */
    uint64_t start = 0;
    (void)now_gmu(&start, "main");   /* failed: clock_fatal, seen on the first pass below */
    uint64_t next_stats = start + NS_PER_S;
    int code = 0;
    const char *why = "signal";
    for (;;) {
        sleep_ms(100);
        drain_ring();
        if (g_quit) { why = "signal"; break; }
        int le = atomic_load(&loop_err);
        if (le != 0) {
            fprintf(stderr, "rg_gate: dispatch loop ended: %s (%d); stopping, exit (1)\n", strerror(le), le);
            why = "loop_error";
            code = 1;
            break;
        }
        uint64_t now = 0;
        (void)now_gmu(&now, "main");
        if (atomic_load(&clock_fatal) != 0) {
            clock_report();
            why = "clock_error";
            code = 1;
            break;
        }
        if (g.run_seconds > 0 && now >= start && now - start >= (uint64_t)g.run_seconds * NS_PER_S) {
            why = "seconds";
            break;
        }
        if (now >= next_stats) {
            print_stats("GATE STATS");
            next_stats += NS_PER_S;
            if (next_stats <= now) next_stats = now + NS_PER_S;   /* main was late: no burst */
        }
    }
    return gate_stop(code, why);
}
