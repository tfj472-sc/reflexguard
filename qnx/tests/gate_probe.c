/*
 * gate_probe: test helper for rg_gate on the QNX 8.0 target (docs/rg-gate.md, sections 2, 11
 * (T4, T5, T8), 13 and 14). QNX target only; it uses only POSIX calls and the portable
 * rg_gate_core.c (RGC1 encoder), no resource-manager API.
 *
 *   gate_probe [--as UID:GID] --write PATH [--period-us N] [--seconds N]
 *       open(PATH, O_WRONLY) and print the errno; then every P one valid RGC1 frame of class
 *       NO_DECISION (all components +0.0f, cycle 1, 2, 3, ..., t_cycle = this process's
 *       CLOCK_MONOTONIC read just before the write, the gate's period and spec tag), so it can
 *       bind or take over but never re-arm or move anything. Prints the first write result,
 *       every change of result and a summary each second; holds the fd until killed
 *       (SIGTERM/SIGINT: summary, close, exit 0; --seconds N > 0: the same after N s).
 *   gate_probe [--as UID:GID] --read PATH
 *       open(PATH, O_RDONLY), read the status text to EOF and print it.
 *   gate_probe [--as UID:GID] --open-rdwr PATH
 *       open(PATH, O_RDWR) and print the result (the node's owner has no read bit: EACCES).
 *   gate_probe --stall PID MS
 *       SIGSTOP PID, nanosleep MS ms, SIGCONT PID (retried), with every blockable signal
 *       blocked in between, so only SIGKILL of the probe can leave PID stopped. Run it as root
 *       to stop another uid's process.
 *   --as UID:GID  when started as root: setgroups({GID}), setgid, setuid (checked) before the
 *                 open; when not root it only accepts the current uid and gid.
 *
 * Every line starts with "PROBE". Exit 0 when the requested operation succeeded (for --write:
 * the open), 1 when it failed (the errno is printed), 2 for a bad command line or an --as that
 * could not be applied.
 *
 * Build (docs/rg-gate.md section 12; Makefile `qnx` target):
 *   qcc -Vgcc_ntox86_64 -O2 -Wall -ffp-contract=off -DRG_USE_SPEC -Igen -std=gnu11 -Wextra
 *       -Iqnx/src qnx/tests/gate_probe.c qnx/src/rg_gate_core.c -o build/gate_probe
 */
#include <errno.h>
#include <fcntl.h>
#include <grp.h>
#include <limits.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#include "rg_config.h"      /* gen/: RG_SPEC_SHA256, the spec the frames claim */
#include "rg_gate_core.h"

#define NS_PER_S 1000000000LL

static volatile sig_atomic_t g_quit;
static void on_signal(int sig) { (void)sig; g_quit = 1; }

static int64_t now_ns(void) {
    struct timespec t;
    memset(&t, 0, sizeof t);
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * NS_PER_S + t.tv_nsec;
}

static const char *errno_name(int e) {
    static const struct { int v; const char *n; } t[] = {
        {0, "OK"}, {EACCES, "EACCES"}, {EPERM, "EPERM"}, {EBUSY, "EBUSY"}, {EBADMSG, "EBADMSG"},
        {EINVAL, "EINVAL"}, {ERANGE, "ERANGE"}, {ETIMEDOUT, "ETIMEDOUT"}, {EBADF, "EBADF"},
        {ESRCH, "ESRCH"}, {ENOENT, "ENOENT"}, {ENFILE, "ENFILE"}, {ENOMEM, "ENOMEM"}, {EIO, "EIO"},
        {EINTR, "EINTR"}, {ENOSYS, "ENOSYS"}, {EPIPE, "EPIPE"}, {ENOTCONN, "ENOTCONN"}};
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++)
        if (t[i].v == e) return t[i].n;
    return "E?";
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

/* "UID:GID", both numeric and nonzero. */
static int parse_as(const char *s, uid_t *uid, gid_t *gid) {
    const char *colon = s != NULL ? strchr(s, ':') : NULL;
    char ubuf[32];
    long u, gl;
    if (colon == NULL) return -1;
    size_t n = (size_t)(colon - s);
    if (n == 0 || n >= sizeof ubuf) return -1;
    memcpy(ubuf, s, n);
    ubuf[n] = '\0';
    if (parse_long(ubuf, 1, INT32_MAX, &u) != 0 || parse_long(colon + 1, 1, INT32_MAX, &gl) != 0) return -1;
    *uid = (uid_t)u;
    *gid = (gid_t)gl;
    return 0;
}

static int become(uid_t uid, gid_t gid) {
    if (geteuid() == 0) {
        gid_t g1 = gid;
        if (setgroups(1, &g1) != 0) { printf("PROBE as: setgroups(%d) failed: %s\n", (int)gid, strerror(errno)); return -1; }
        if (setgid(gid) != 0) { printf("PROBE as: setgid(%d) failed: %s\n", (int)gid, strerror(errno)); return -1; }
        if (setuid(uid) != 0) { printf("PROBE as: setuid(%d) failed: %s\n", (int)uid, strerror(errno)); return -1; }
    }
    if (getuid() != uid || geteuid() != uid || getgid() != gid || getegid() != gid) {
        printf("PROBE as: cannot run as %d:%d (uid=%d euid=%d gid=%d egid=%d; only root can switch)\n",
               (int)uid, (int)gid, (int)getuid(), (int)geteuid(), (int)getgid(), (int)getegid());
        return -1;
    }
    return 0;
}

static int open_report(const char *path, int flags, const char *fname) {
    int fd = open(path, flags);
    int e = fd < 0 ? errno : 0;
    if (fd >= 0) printf("PROBE open path=%s mode=%s rc=ok fd=%d\n", path, fname, fd);
    else printf("PROBE open path=%s mode=%s rc=-1 errno=%d %s (%s)\n", path, fname, e, errno_name(e), strerror(e));
    fflush(stdout);
    errno = e;
    return fd;
}

/* ------------------------------------------------------------------ --write */

typedef struct { int e; unsigned long n; } res_t;   /* one result class: 0 = ok, else errno */
#define RES_MAX 8

static void res_add(res_t *r, int *nr, int e) {
    for (int i = 0; i < *nr; i++)
        if (r[i].e == e) { r[i].n++; return; }
    if (*nr < RES_MAX) { r[*nr].e = e; r[*nr].n = 1; (*nr)++; }
    else r[RES_MAX - 1].n++;   /* table full: counted with the last class */
}

static void res_print(const char *head, unsigned long writes, uint64_t cycle, const res_t *r, int nr) {
    printf("PROBE %s writes=%lu cycle=%llu", head, writes, (unsigned long long)cycle);
    for (int i = 0; i < nr; i++) printf(" %s=%lu", errno_name(r[i].e), r[i].n);
    printf("\n");
    fflush(stdout);
}

static int run_write(const char *path, long period_us, long seconds) {
    int fd = open_report(path, O_WRONLY, "O_WRONLY");
    if (fd < 0) return 1;
    const uint32_t tag = rg_gate_spec_tag(RG_SPEC_SHA256);
    const int64_t period = (int64_t)period_us * 1000;
    const int64_t t0 = now_ns();
    const int64_t end = seconds > 0 ? t0 + (int64_t)seconds * NS_PER_S : INT64_MAX;
    int64_t next = t0 + period, next_report = t0 + NS_PER_S;
    uint64_t cycle = 0;
    unsigned long writes = 0;
    int last = -1, nres = 0;
    res_t res[RES_MAX];
    memset(res, 0, sizeof res);
    printf("PROBE write path=%s period_us=%ld spec_tag=0x%08x seconds=%ld frames=NO_DECISION\n",
           path, period_us, (unsigned)tag, seconds);
    fflush(stdout);
    while (!g_quit && now_ns() < end) {
        struct timespec ts = {(time_t)(next / NS_PER_S), (long)(next % NS_PER_S)};
        int sr = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        if (sr == EINTR) continue;   /* a signal: g_quit decides */
        if (sr != 0) {
            printf("PROBE write: clock_nanosleep failed: %s; stopping\n", strerror(sr));
            break;
        }
        next += period;
        int64_t t = now_ns();
        if (next <= t) next = t + period;   /* late (stopped or starved): no burst of frames */
        rg_gate_cmd_t f;
        memset(&f, 0, sizeof f);
        f.flags = RG_GATE_F_NO_DECISION;
        f.cycle = ++cycle;
        f.t_cycle_ns = (uint64_t)now_ns();   /* stamped just before the write */
        f.t_decided_ns = 0;
        f.t_prop_ns = 0;
        f.dec_seq = 0;
        f.decision = 0xFF;
        f.reason = 0xFF;
        f.range_age = 0xFFFF;
        f.vx = 0.0f;
        f.vy = 0.0f;
        f.wz = 0.0f;
        f.range_m = -1.0f;
        f.period_us = (uint32_t)period_us;
        f.spec_tag = tag;
        f.ctl_misses = 0;
        uint8_t b[RG_GATE_CMD_LEN];
        rg_gate_cmd_encode(&f, b);
        ssize_t w = write(fd, b, sizeof b);
        int e = (w == (ssize_t)sizeof b) ? 0 : (w < 0 ? errno : EIO);
        writes++;
        res_add(res, &nres, e);
        if (e != last) {
            printf("PROBE write cycle=%llu t_ns=%lld rc=%s%s%s\n", (unsigned long long)cycle, (long long)now_ns(),
                   errno_name(e), e != 0 ? " " : "", e != 0 ? strerror(e) : "");
            fflush(stdout);
            last = e;
        }
        int64_t tr = now_ns();
        if (tr >= next_report) {
            res_print("summary", writes, cycle, res, nres);
            next_report += NS_PER_S;
            if (next_report <= tr) next_report = tr + NS_PER_S;   /* after a stop: one summary, not a burst */
        }
    }
    res_print("final", writes, cycle, res, nres);
    close(fd);
    return 0;
}

/* ------------------------------------------------------------------ --read, --open-rdwr */

static int run_read(const char *path) {
    int fd = open_report(path, O_RDONLY, "O_RDONLY");
    if (fd < 0) return 1;
    char buf[4096];
    size_t len = 0;
    int e = 0;
    for (int i = 0; i < 1000 && len + 1 < sizeof buf; i++) {
        ssize_t r = read(fd, buf + len, sizeof buf - 1 - len);
        if (r < 0) { e = errno; break; }
        if (r == 0) break;
        len += (size_t)r;
    }
    buf[len] = '\0';
    close(fd);
    if (e != 0) {
        printf("PROBE read path=%s rc=-1 errno=%d %s (%s) after %zu bytes\n", path, e, errno_name(e), strerror(e), len);
        return 1;
    }
    printf("PROBE read path=%s bytes=%zu\n", path, len);
    for (char *line = strtok(buf, "\n"); line != NULL; line = strtok(NULL, "\n")) printf("PROBE status| %s\n", line);
    return 0;
}

static int run_open_rdwr(const char *path) {
    int fd = open_report(path, O_RDWR, "O_RDWR");
    if (fd < 0) return 1;
    close(fd);
    return 0;
}

/* ------------------------------------------------------------------ --stall */

static int run_stall(long pid, long ms) {
    sigset_t all, old;
    sigfillset(&all);
    pthread_sigmask(SIG_SETMASK, &all, &old);   /* nothing but SIGKILL between STOP and CONT */
    int64_t t0 = now_ns();
    int stop_rc = kill((pid_t)pid, SIGSTOP);
    int stop_e = stop_rc != 0 ? errno : 0;
    int64_t t1 = now_ns(), t2 = t1;
    int cont_rc = -1, cont_e = 0;
    if (stop_rc == 0) {
        struct timespec req = {(time_t)(ms / 1000), (ms % 1000) * 1000000L}, rem;
        while (nanosleep(&req, &rem) == -1 && errno == EINTR) req = rem;
        for (int i = 0; i < 3; i++) {   /* SIGCONT must not be lost */
            cont_rc = kill((pid_t)pid, SIGCONT);
            if (cont_rc == 0) break;
            cont_e = errno;
            if (cont_e == ESRCH) break;
        }
        t2 = now_ns();
    }
    pthread_sigmask(SIG_SETMASK, &old, NULL);
    printf("PROBE stall pid=%ld ms=%ld stop=%s cont=%s stopped_ns=%lld t_stop_ns=%lld\n", pid, ms,
           stop_rc == 0 ? "ok" : errno_name(stop_e), stop_rc != 0 ? "skipped" : cont_rc == 0 ? "ok" : errno_name(cont_e),
           (long long)(t2 - t1), (long long)t0);
    return (stop_rc == 0 && cont_rc == 0) ? 0 : 1;
}

/* ------------------------------------------------------------------ main */

static void usage(const char *argv0) {
    fprintf(stderr,
            "usage: %s [--as UID:GID] --write PATH [--period-us N] [--seconds N]\n"
            "       %s [--as UID:GID] --read PATH\n"
            "       %s [--as UID:GID] --open-rdwr PATH\n"
            "       %s --stall PID MS\n", argv0, argv0, argv0, argv0);
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    const char *wpath = NULL, *rpath = NULL, *opath = NULL, *as = NULL;
    long period_us = 10000, seconds = 0, stall_pid = 0, stall_ms = 0;
    int stall = 0, modes = 0;
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        const char *v = i + 1 < argc ? argv[i + 1] : NULL;
        int bad = 0;
        if (strcmp(a, "--write") == 0 && v) { wpath = v; modes++; i++; }
        else if (strcmp(a, "--read") == 0 && v) { rpath = v; modes++; i++; }
        else if (strcmp(a, "--open-rdwr") == 0 && v) { opath = v; modes++; i++; }
        else if (strcmp(a, "--as") == 0 && v) { as = v; i++; }
        else if (strcmp(a, "--period-us") == 0 && v) { bad = parse_long(v, 1000, 100000, &period_us); i++; }
        else if (strcmp(a, "--seconds") == 0 && v) { bad = parse_long(v, 0, 86400, &seconds); i++; }
        else if (strcmp(a, "--stall") == 0 && v && i + 2 < argc) {
            bad = parse_long(v, 1, INT32_MAX, &stall_pid) || parse_long(argv[i + 2], 1, 60000, &stall_ms);
            stall = 1;
            modes++;
            i += 2;
        } else bad = 1;
        if (bad) { usage(argv[0]); return 2; }
    }
    if (modes != 1) { usage(argv[0]); return 2; }
    printf("PROBE pid=%d uid=%d gid=%d\n", (int)getpid(), (int)getuid(), (int)getgid());
    if (as != NULL) {
        uid_t uid;
        gid_t gid;
        if (parse_as(as, &uid, &gid) != 0) { usage(argv[0]); return 2; }
        if (become(uid, gid) != 0) return 2;
        printf("PROBE as uid=%d gid=%d\n", (int)getuid(), (int)getgid());
    }
    if (stall) return run_stall(stall_pid, stall_ms);
    if (rpath != NULL) return run_read(rpath);
    if (opath != NULL) return run_open_rdwr(opath);
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    return run_write(wpath, period_us, seconds);
}
