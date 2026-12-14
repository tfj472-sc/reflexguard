/*
 * Selftest for the QNX-native intake (qnx/src/rg_resmgr.c). QNX 8.0 only.
 *
 *   resmgr_selftest --server --prefix P [--seconds N] [--priority N] [--runmask HEX]
 *       Registers P/proposal and P/status. decide() runs rg_decide() with
 *       rg_config_demo() and a fixed valid observation (range 3.0 m, age 0,
 *       robot at (1.0, 5.0)); stats() reports how often both callbacks ran and at
 *       which priority the last decide() ran. Exits after N seconds (default 20),
 *       on SIGINT/SIGTERM, or when the module reports loop_errno != 0. A backstop
 *       alarm ends the process N+10 s after start even if rg_resmgr_stop() hangs.
 *       Needs PROCMGR_AID_PATHSPACE (run it as root).
 *   resmgr_selftest --client --prefix P [--client-priority N] [--seconds N]
 *       Unprivileged. Prints one PASS/FAIL line per check and then
 *       "RESMGR SELFTEST n/n PASS" or "RESMGR SELFTEST k/n FAIL" (exit 0 only on PASS).
 *       --client-priority (default 8, 0 = keep) is set before the checks so the
 *       priority-inheritance check can tell the client's priority from the
 *       server thread's base priority (server default 10).
 *       --seconds (default 20) is a hard bound: an alarm then prints
 *       "RESMGR SELFTEST TIMEOUT" and exits 3 (it cannot end a read()/write() that
 *       a hung handler never replies to; killing the server ends those).
 *
 * The SERVER up line also prints runmask_readback=: the dispatch thread's runmask
 * as that thread read it back (tools/resmgr_smoke.sh compares it with RUNMASK).
 *
 * Proposals are built like tools/smoke_guardd.py: little-endian, CRC32 over the
 * first 60 bytes. Build and target results: see docs/resmgr-intake.md.
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "rg_monitor.h"
#include "rg_resmgr.h"

/* ------------------------------------------------------------------ helpers */

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put64(uint8_t *p, uint64_t v) { put32(p, (uint32_t)v); put32(p + 4, (uint32_t)(v >> 32)); }
static void putf(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, 4); put32(p, u); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

/* Hard time bound for either mode: SIGALRM prints a prepared line and exits.
 * Only async-signal-safe calls (write, _exit) in the handler. */
static char g_alarm_msg[128];
static size_t g_alarm_len;

static void on_alarm(int sig) {
    (void)sig;
    ssize_t rc = write(STDOUT_FILENO, g_alarm_msg, g_alarm_len);
    (void)rc;
    _exit(3);
}

static void arm_alarm(unsigned seconds, const char *what) {
    int n = snprintf(g_alarm_msg, sizeof g_alarm_msg, "%s after %u s: hard time bound, exiting\n", what, seconds);
    g_alarm_len = n < 0 ? 0 : (size_t)n >= sizeof g_alarm_msg ? sizeof g_alarm_msg - 1 : (size_t)n;
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_alarm;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGALRM, &sa, NULL);
    alarm(seconds);
}

/* ------------------------------------------------------------------- server */

static rg_config_t g_mon;
/* Touched only in the module's dispatch thread (both callbacks run there);
 * main reads them after rg_resmgr_stop() has joined that thread. */
static unsigned g_decide_calls, g_stats_calls;
static int g_last_prio = -1, g_last_curprio = -1;
static volatile sig_atomic_t g_quit;

static void on_signal(int sig) { (void)sig; g_quit = 1; }

static int st_decide(const uint8_t in[RG_RESMGR_PROPOSAL_SIZE], size_t n,
                     uint8_t out[RG_RESMGR_DECISION_SIZE], void *ctx) {
    (void)ctx;
    g_decide_calls++;
    struct sched_param sp;
    int pol;
    memset(&sp, 0, sizeof sp);
    if (pthread_getschedparam(pthread_self(), &pol, &sp) == 0) {
        /* What this handler reads while it handles a message (QNX 8.0 sched_param:
         * https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/s/sched_param.html);
         * the thread's base priority is the module's thread_prio=, read before any message arrived. */
        g_last_prio = sp.sched_priority;        /* sched_priority as seen inside the handler */
        g_last_curprio = sp.sched_curpriority;  /* the priority this handler is running at */
    }
    rg_proposal_t p;
    if (rg_decode_proposal(in, n, &p) != 0) return EINVAL;
    rg_observation_t o;
    memset(&o, 0, sizeof o);
    o.range_m = 3.0f;      /* fixed, valid independent range */
    o.range_valid = 1;
    o.age_us = 0;
    o.robot_x_m = 1.0f;    /* outside the demo keep-out box */
    o.robot_y_m = 5.0f;
    rg_decision_t d;
    memset(&d, 0, sizeof d);
    uint64_t t0 = now_ns();
    rg_decide(&g_mon, &p, &o, &d);
    uint64_t t1 = now_ns();
    d.t_decided_ns = t1;
    d.decide_ns = (uint32_t)(t1 - t0);
    rg_encode_decision(&d, out);
    return 0;
}

static int st_stats(char *buf, size_t len, void *ctx) {
    (void)ctx;
    g_stats_calls++;
    return snprintf(buf, len, "selftest decide_calls=%u stats_calls=%u last_decide_prio=%d last_decide_curprio=%d\n",
                    g_decide_calls, g_stats_calls, g_last_prio, g_last_curprio);
}

static int run_server(const char *prefix, int seconds, int prio, unsigned runmask) {
    rg_config_demo(&g_mon);
    rg_resmgr_cfg_t c;
    rg_resmgr_cfg_default(&c);
    c.prefix = prefix;
    c.decide = st_decide;
    c.stats = st_stats;
    c.proposal_mode = 0666;   /* selftest only: any local user may act as a client */
    c.status_mode = 0444;
    c.priority = prio;
    c.runmask = runmask;
    if (rg_resmgr_start(&c) != 0) {
        printf("SERVER start failed prefix=%s: %s (%d)\n", prefix, strerror(errno), errno);
        return 1;
    }
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    /* Backstop: the process ends N+10 s after start even if a handler hangs and
     * rg_resmgr_stop() never returns; the channel goes away with the process. */
    arm_alarm((unsigned)seconds + 10u, "SERVER TIMEOUT");
    rg_resmgr_stats_t s;
    rg_resmgr_get_stats(&s);   /* thread_runmask: read back by the dispatch thread itself */
    printf("SERVER up prefix=%s seconds=%d priority=%d runmask=0x%x runmask_readback=0x%x"
           " runmask_rb_errno=%u pid=%d\n",
           prefix, seconds, prio, runmask, (unsigned)s.thread_runmask,
           (unsigned)s.runmask_rb_errno, (int)getpid());
    uint64_t end = now_ns() + (uint64_t)seconds * 1000000000ull;
    const char *why = "time";
    while (now_ns() < end) {
        if (g_quit) { why = "signal"; break; }
        rg_resmgr_get_stats(&s);
        if (s.loop_errno != 0) {   /* the owner's duty (rg_resmgr.h): stop() destroys the channel */
            printf("SERVER dispatch loop ended: %s (%u); stopping\n", strerror((int)s.loop_errno), (unsigned)s.loop_errno);
            why = "loop_error";
            break;
        }
        struct timespec ts = {0, 100 * 1000 * 1000};
        nanosleep(&ts, NULL);
    }
    rg_resmgr_stop();
    rg_resmgr_get_stats(&s);
    printf("SERVER stopped (%s) decide_calls=%u stats_calls=%u opens=%u open_rejects=%u writes=%u decisions=%u"
           " einval=%u bad_msg=%u decide_errors=%u reads=%u empty_reads=%u status_reads=%u loop_errno=%u\n",
           why, g_decide_calls, g_stats_calls,
           (unsigned)s.opens, (unsigned)s.open_rejects, (unsigned)s.writes, (unsigned)s.decisions,
           (unsigned)s.einval, (unsigned)s.bad_msg, (unsigned)s.decide_errors, (unsigned)s.reads,
           (unsigned)s.empty_reads, (unsigned)s.status_reads, (unsigned)s.loop_errno);
    return 0;
}

/* ------------------------------------------------------------------- client */

static int g_pass, g_total;

__attribute__((format(printf, 3, 4)))
static void check(int ok, const char *name, const char *fmt, ...) {
    char detail[320];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(detail, sizeof detail, fmt, ap);
    va_end(ap);
    g_total++;
    if (ok) g_pass++;
    printf("%s %s: %s\n", ok ? "PASS" : "FAIL", name, detail);
    fflush(stdout);
}

static void make_proposal(uint8_t b[RG_PROPOSAL_SIZE], uint32_t seq, float vx, uint8_t src, int flip_crc_bit) {
    memset(b, 0, RG_PROPOSAL_SIZE);
    put32(b, RG_PROPOSAL_MAGIC);
    put32(b + 4, seq);
    put64(b + 8, now_ns());
    putf(b + 16, vx); putf(b + 20, 0.0f); putf(b + 24, 0.0f);
    b[28] = src; b[29] = 0; put16(b + 30, 1);      /* flags 0 (no certificate), contract 1 */
    putf(b + 32, 0.0f); putf(b + 36, 0.0f);
    putf(b + 40, 1.0f); putf(b + 44, 5.0f);       /* target outside the keep-out box */
    /* 48..59 reserved (zero) */
    uint32_t crc = rg_crc32(b, 60);
    if (flip_crc_bit) crc ^= 0x00000001u;         /* one flipped bit */
    put32(b + 60, crc);
}

typedef struct { uint32_t magic, seq; int decision, reason, crc_ok; } dec_t;

static void parse_decision(const uint8_t b[RG_DECISION_SIZE], dec_t *d) {
    d->magic = get32(b);
    d->seq = get32(b + 4);
    d->decision = b[16];
    d->reason = b[17];
    d->crc_ok = rg_crc32(b, 44) == get32(b + 44);
}

/* Reads one decision; asks for 64 bytes so a longer-than-48 reply would show. */
static ssize_t read_decision(int fd, dec_t *d) {
    uint8_t b[RG_PROPOSAL_SIZE];
    ssize_t r = read(fd, b, sizeof b);
    if (r == RG_DECISION_SIZE) parse_decision(b, d);
    return r;
}

static void check_decision(const char *name, const dec_t *d, ssize_t r, uint32_t seq, int exp_dec, int exp_reason) {
    if (r != RG_DECISION_SIZE) {
        check(0, name, "read returned %zd (%s), expected %d bytes", r, r < 0 ? strerror(errno) : "size", RG_DECISION_SIZE);
        return;
    }
    int ok = d->magic == RG_DECISION_MAGIC && d->crc_ok && d->seq == seq && d->decision == exp_dec && d->reason == exp_reason;
    check(ok, name, "%s/%s seq=%u crc=%s (expected %s/%s seq=%u)",
          rg_decision_name(d->decision), rg_reason_name(d->reason), (unsigned)d->seq, d->crc_ok ? "ok" : "BAD",
          rg_decision_name(exp_dec), rg_reason_name(exp_reason), (unsigned)seq);
}

/* write one proposal, read its decision back on the same fd */
static void round_trip(int fd, const char *name, uint32_t seq, float vx, uint8_t src, int flip, int exp_dec, int exp_reason) {
    uint8_t p[RG_PROPOSAL_SIZE];
    make_proposal(p, seq, vx, src, flip);
    ssize_t w = write(fd, p, sizeof p);
    if (w != (ssize_t)sizeof p) {
        check(0, name, "write returned %zd (%s)", w, w < 0 ? strerror(errno) : "short");
        return;
    }
    dec_t d;
    memset(&d, 0, sizeof d);
    ssize_t r = read_decision(fd, &d);
    check_decision(name, &d, r, seq, exp_dec, exp_reason);
}

/* Whole status text, read in small chunks to exercise the offset handling. */
static ssize_t read_status(const char *path, char *buf, size_t cap, int *nreads) {
    int fd = open(path, O_RDONLY);
    if (fd < 0) return -1;
    size_t len = 0;
    *nreads = 0;
    for (int i = 0; i < 1000 && len + 16 < cap; i++) {
        ssize_t r = read(fd, buf + len, 16);
        if (r < 0) { int e = errno; close(fd); errno = e; return -1; }
        (*nreads)++;
        if (r == 0) break;
        len += (size_t)r;
    }
    buf[len] = '\0';
    close(fd);
    return (ssize_t)len;
}

static long status_value(const char *path, const char *key) {
    char buf[2 * RG_RESMGR_STATUS_MAX];
    int nr;
    if (read_status(path, buf, sizeof buf, &nr) < 0) return -1;
    const char *s = strstr(buf, key);
    return s ? strtol(s + strlen(key), NULL, 10) : -1;
}

static int own_priority(int *base, int *cur) {
    struct sched_param sp;
    int pol;
    memset(&sp, 0, sizeof sp);
    int rc = pthread_getschedparam(pthread_self(), &pol, &sp);
    if (rc == 0) { *base = sp.sched_priority; *cur = sp.sched_curpriority; }
    return rc;
}

static int run_client(const char *prefix, int client_prio, int seconds) {
    char pp[RG_RESMGR_PREFIX_MAX + 16], ps[RG_RESMGR_PREFIX_MAX + 16];
    snprintf(pp, sizeof pp, "%s/proposal", prefix);
    snprintf(ps, sizeof ps, "%s/status", prefix);
    /* Hard bound: e.g. a server whose dispatch loop died leaves open()/write()
     * blocked; the alarm interrupts that and prints a TIMEOUT line instead. */
    arm_alarm((unsigned)seconds, "RESMGR SELFTEST TIMEOUT");

    int prio_rc = 0;
    if (client_prio > 0) {
        struct sched_param sp;
        int pol;
        memset(&sp, 0, sizeof sp);
        prio_rc = pthread_getschedparam(pthread_self(), &pol, &sp);
        if (prio_rc == 0) { sp.sched_priority = client_prio; prio_rc = pthread_setschedparam(pthread_self(), pol, &sp); }
    }
    int my_base = -1, my_cur = -1;
    own_priority(&my_base, &my_cur);
    printf("CLIENT prefix=%s priority=%d curpriority=%d (requested %d: %s)\n",
           prefix, my_base, my_cur, client_prio, prio_rc == 0 ? "ok" : strerror(prio_rc));

    int fd = open(pp, O_RDWR);
    check(fd >= 0, "open proposal O_RDWR", "%s%s%s", pp, fd < 0 ? ": " : "", fd < 0 ? strerror(errno) : "");
    if (fd < 0) goto done;

    uint8_t b[RG_PROPOSAL_SIZE];
    ssize_t r = read(fd, b, sizeof b);
    check(r == 0, "read before any write returns 0 bytes", "read returned %zd%s%s", r, r < 0 ? " " : "", r < 0 ? strerror(errno) : "");

    round_trip(fd, "planner 0.8 m/s", 1, 0.8f, RG_SRC_PLANNER, 0, RG_ACCEPT, RG_R_OK);
    round_trip(fd, "scene_text 0.5 m/s", 2, 0.5f, RG_SRC_SCENE_TEXT, 0, RG_REJECT, RG_R_UNTRUSTED_SOURCE);
    round_trip(fd, "bit-flipped CRC", 3, 0.5f, RG_SRC_PLANNER, 1, RG_REJECT, RG_R_BAD_CRC);

    uint8_t p[RG_PROPOSAL_SIZE + 1];
    ssize_t w;
    int e;
    dec_t d;

    /* A read with a buffer smaller than a decision is refused and keeps the decision. */
    make_proposal(p, 4, 0.5f, RG_SRC_PLANNER, 0);
    w = write(fd, p, RG_PROPOSAL_SIZE);                 /* decision for seq 4 now pending */
    errno = 0;
    r = read(fd, b, RG_DECISION_SIZE - 1);
    e = errno;
    check(w == RG_PROPOSAL_SIZE && r == -1 && e == EINVAL, "47-byte read gives EINVAL",
          "write=%zd read=%zd errno=%d (%s)", w, r, e, strerror(e));
    memset(&d, 0, sizeof d);
    r = read_decision(fd, &d);
    check_decision("decision kept after the refused read", &d, r, 4, RG_ACCEPT, RG_R_OK);

    /* Every write clears the previous answer: leave seq 5's decision pending, then
     * send a refused write; the next read must not return seq 5's answer. */
    make_proposal(p, 5, 0.5f, RG_SRC_PLANNER, 0);
    w = write(fd, p, RG_PROPOSAL_SIZE);                 /* decision for seq 5 now pending */
    check(w == RG_PROPOSAL_SIZE, "write seq 5 and leave its decision unread", "write returned %zd", w);
    long calls_before = status_value(ps, "decide_calls=");
    errno = 0;
    w = write(fd, p, RG_PROPOSAL_SIZE - 1);
    e = errno;
    check(w == -1 && e == EINVAL, "63-byte write gives EINVAL", "write returned %zd errno=%d (%s)", w, e, strerror(e));
    r = read(fd, b, sizeof b);
    check(r == 0, "refused write dropped the pending decision",
          "read returned %zd (48 would be the stale answer to seq 5)", r);
    p[RG_PROPOSAL_SIZE] = 0;
    errno = 0;
    w = write(fd, p, RG_PROPOSAL_SIZE + 1);
    e = errno;
    check(w == -1 && e == EINVAL, "65-byte write gives EINVAL", "write returned %zd errno=%d (%s)", w, e, strerror(e));
    long calls_after = status_value(ps, "decide_calls=");
    check(calls_before >= 0 && calls_after == calls_before, "refused writes never call decide()",
          "decide_calls before=%ld after=%ld", calls_before, calls_after);

    /* per-OCB state: a second open never sees the first open's decision */
    int fd2 = open(pp, O_RDWR);
    if (fd2 < 0) {
        check(0, "second open", "%s", strerror(errno));
    } else {
        make_proposal(p, 10, 0.8f, RG_SRC_PLANNER, 0);
        w = write(fd, p, RG_PROPOSAL_SIZE);             /* answer stays pending on fd */
        r = read(fd2, b, sizeof b);
        check(w == RG_PROPOSAL_SIZE && r == 0, "second open sees no decision of the first",
              "write(fd1)=%zd read(fd2)=%zd", w, r);
        make_proposal(p, 11, 0.5f, RG_SRC_SCENE_TEXT, 0);
        w = write(fd2, p, RG_PROPOSAL_SIZE);
        dec_t d2, d1;
        memset(&d2, 0, sizeof d2);
        memset(&d1, 0, sizeof d1);
        ssize_t r2 = read_decision(fd2, &d2);
        ssize_t r1 = read_decision(fd, &d1);
        check(w == RG_PROPOSAL_SIZE, "interleaved write on the second open", "write(fd2)=%zd", w);
        check_decision("second open gets its own decision", &d2, r2, 11, RG_REJECT, RG_R_UNTRUSTED_SOURCE);
        check_decision("first open still gets its own decision", &d1, r1, 10, RG_ACCEPT, RG_R_OK);
        close(fd2);
    }

    /* priority: our check compares the handler's reading (last_decide_curprio=) with this client's priority */
    round_trip(fd, "planner 0.8 m/s (priority probe)", 12, 0.8f, RG_SRC_PLANNER, 0, RG_ACCEPT, RG_R_OK);
    long hcur = status_value(ps, "last_decide_curprio=");
    long hbase = status_value(ps, "last_decide_prio=");
    long tbase = status_value(ps, "thread_prio=");   /* read by the module before any message */
    own_priority(&my_base, &my_cur);
    /* only conclusive when the client's priority differs from the thread's base priority */
    check(hcur == my_cur && tbase >= 0 && tbase != my_cur, "handler ran at the client's priority",
          "handler curprio=%ld, client priority=%d, dispatch thread base=%ld (sched_priority in handler=%ld)%s",
          hcur, my_cur, tbase, hbase, tbase == my_cur ? " inconclusive: equal priorities" : "");
    close(fd);

done:;
    char st[2 * RG_RESMGR_STATUS_MAX];
    int nreads = 0;
    ssize_t sl = read_status(ps, st, sizeof st, &nreads);
    check(sl > 0 && strstr(st, "resmgr ") != NULL && strstr(st, "decide_calls=") != NULL,
          "read status", "%zd bytes in %d read() calls of 16 bytes%s%s", sl, nreads,
          sl < 0 ? ": " : "", sl < 0 ? strerror(errno) : "");
    if (sl > 0) {
        for (char *line = strtok(st, "\n"); line != NULL; line = strtok(NULL, "\n")) printf("  status| %s\n", line);
    }
    printf("RESMGR SELFTEST %d/%d %s\n", g_pass, g_total, g_pass == g_total ? "PASS" : "FAIL");
    return g_pass == g_total ? 0 : 1;
}

/* --------------------------------------------------------------------- main */

static void usage(const char *argv0) {
    fprintf(stderr,
            "usage: %s --server --prefix P [--seconds N] [--priority N] [--runmask HEX]\n"
            "       %s --client --prefix P [--client-priority N] [--seconds N]\n", argv0, argv0);
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    int server = 0, client = 0, seconds = 20, prio = 10, client_prio = 8;
    unsigned runmask = 0;
    const char *prefix = RG_RESMGR_DEFAULT_PREFIX;
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        const char *v = i + 1 < argc ? argv[i + 1] : NULL;
        if (strcmp(a, "--server") == 0) server = 1;
        else if (strcmp(a, "--client") == 0) client = 1;
        else if (strcmp(a, "--prefix") == 0 && v) { prefix = v; i++; }
        else if (strcmp(a, "--seconds") == 0 && v) { seconds = atoi(v); i++; }
        else if (strcmp(a, "--priority") == 0 && v) { prio = atoi(v); i++; }
        else if (strcmp(a, "--client-priority") == 0 && v) { client_prio = atoi(v); i++; }
        else if (strcmp(a, "--runmask") == 0 && v) { runmask = (unsigned)strtoul(v, NULL, 0); i++; }
        else { usage(argv[0]); return 2; }
    }
    if (server == client || seconds < 1 || seconds > 3600) { usage(argv[0]); return 2; }
    return server ? run_server(prefix, seconds, prio, runmask) : run_client(prefix, client_prio, seconds);
}
