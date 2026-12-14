/*
 * rg_perceptd.c - time-budgeted perception stage (anti-sponge demo) for QNX 8.0.
 *
 * One periodic perception thread (SCHED_FIFO 30, period 100 ms, pinned off
 * CPU 0 and off the last CPU; one CPU, default 1) takes the next frame of detector candidates and
 * runs NMS on it:
 *
 *   --mode bounded (default)   rg_nms_bounded() under
 *        (a) the NMS work budget (max IoU computations, --nms-budget), and
 *        (b) a per-frame CPU-time budget (--cpu-budget-us) enforced by a timer
 *            on the thread's own CPU-time clock (pthread_getcpuclockid +
 *            timer_create + SIGEV_SIGNAL_THREAD_INIT). NMS runs "anytime":
 *            iterative deepening of the work budget, each completed pass is
 *            a better result (exact prefix of the full result). When the CPU
 *            budget fires the handler siglongjmp()s out of the pass in
 *            progress and the best COMPLETED result is published (truncated),
 *            or, if no pass completed, a "perception degraded" flag.
 *   --mode reference           rg_nms_reference(), the vulnerable O(n^2)
 *            baseline. The same CPU timer is armed, but it can only DETECT the
 *            overrun: the baseline cannot be stopped safely (it holds malloc'd
 *            memory), which is the point of the comparison.
 *
 * Frames: a CSV from tools/sponge_gen.py or tools/frames_mix.py (#PLAY lines),
 * loaded once at start-up into static buffers. No malloc in the periodic loop
 * (rg_nms_reference() mallocs internally; it is the baseline).
 *
 * Output: a STATS line every 5 s, a final SUMMARY, and one UDP datagram per
 * frame (48 bytes, layout below; default 127.0.0.1:47803).
 * `rg_perceptd --listen [--seconds N]` prints received datagrams.
 *
 * All numbers are counts/times of THIS program only (no OS comparison).
 *
 * Build (QNX SDP 8.0):
 *   qcc -Vgcc_ntox86_64 -O2 -Wall -std=gnu99 -Iqnx/src \
 *       qnx/src/rg_perceptd.c qnx/src/rg_nms.c -o rg_perceptd -lm -lsocket
 *
 * UDP datagram, 48 bytes, all fields little-endian:
 *   off size field
 *     0  4   magic       "RGP1" (bytes 'R','G','P','1')
 *     4  2   version     1
 *     6  2   flags       bit0 nms_truncated (work budget stopped NMS)
 *                        bit1 cpu_cutoff    (CPU-time budget fired)
 *                        bit2 degraded      (no result: perception degraded)
 *                        bit3 capped        (more candidates than K: sponge hint)
 *                        bit4 late          (finished after the deadline)
 *                        bit5 reference     (published by --mode reference)
 *     8  4   frame_id    release number (0,1,2,... one per period)
 *    12  4   src_frame   frame id in the CSV that was processed
 *    16  4   n_in        candidates offered to NMS
 *    20  4   n_out       boxes in the published result
 *    24  1   truncated   1 if the result is partial (bit0 or bit1)
 *    25  1   degraded    1 if no result could be produced in budget
 *    26  1   mode        0 bounded, 1 reference
 *    27  1   label       0 clean, 1 sponge, 2 other
 *    28  4   cpu_us      thread CPU time used by this frame (us)
 *    32  4   latency_us  completion time minus release time (us)
 *    36  4   iou_ops     IoU computations this frame (saturated at 2^32-1)
 *    40  8   t_done_ns   CLOCK_MONOTONIC at completion (ns)
 */
#define _GNU_SOURCE 1
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <setjmp.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#ifdef __QNXNTO__
#include <sys/neutrino.h>
#include <sys/syspage.h>
#endif

#include "rg_nms.h"
#include "rg_linkauth.h"   /* --keyfile: status link tag (docs/auth-integration.md section 8) */

#define NS_PER_SEC  1000000000LL
#define MAX_BOXES   (256u * 1024u)   /* total candidates over all frames */
#define MAX_FRAMES  1024u
#define MAX_SEQ     65536u           /* expanded playlist length */
#define MAX_LEVELS  16
#define PKT_LEN     48
static rg_link_t g_link;   /* --keyfile: status link key and last t_ns sent */
static int g_link_on = 0;
#define UDP_PORT    47803

/* ---------------- static frame store (filled once at start-up) --------- */
typedef struct { uint32_t off, n; int32_t id; uint8_t label; } frame_t;
static rg_box   g_boxes[MAX_BOXES];
static frame_t  g_frames[MAX_FRAMES];
static uint32_t g_nframes, g_nboxes;
static uint16_t g_seq[MAX_SEQ];
static uint32_t g_nseq;

/* ---------------- configuration ---------------------------------------- */
static int      g_mode_ref;              /* 0 bounded, 1 reference */
static long     g_seconds = 30;
static long     g_period_us = 100000;
static long     g_deadline_us = 40000;
static long     g_cpu_budget_us = 40000; /* spec/amr-warehouse.yaml perception_budget_us */
static uint64_t g_nms_budget = 8000;     /* IoU work budget per frame (0 = structural bound only) */
static uint64_t g_anytime_first = 2000;  /* first deepening level (0 = single pass) */
static uint32_t g_K = 300, g_M = 100;
static int      g_prio = 30;
static int      g_cpu = 1;               /* perception CPU (not 0, not the last) */
static int      g_udp_on = 1;
static char     g_udp_host[64] = "127.0.0.1";
static int      g_udp_port = UDP_PORT;
static int      g_log_frames;
static volatile int g_stop;

/* ---------------- statistics ------------------------------------------- */
typedef struct {
    long frames, on_time, late, dropped, cpu_cutoffs, nms_truncated, degraded, capped;
    long on_time_lbl[3], late_lbl[3], frames_lbl[3];
    uint64_t iou_ops, iou_max;
    long cpu_us_max, lat_us_max, wake_us_max;
    long udp_sent, udp_err;
    int pin_rc, prio_rc, timer_rc;
    unsigned runmask;
} stats_t;
static stats_t g_st;
static pthread_mutex_t g_st_mx = PTHREAD_MUTEX_INITIALIZER;

static int64_t ts_ns(const struct timespec *t) { return (int64_t)t->tv_sec * NS_PER_SEC + t->tv_nsec; }
static int64_t now_mono(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return ts_ns(&t); }
static void ns_ts(int64_t ns, struct timespec *t) { t->tv_sec = ns / NS_PER_SEC; t->tv_nsec = ns % NS_PER_SEC; }

/* ---------------- CSV loader ------------------------------------------- */
static uint8_t label_code(const char *s)
{
    if (!strncmp(s, "clean", 5)) return 0;
    if (!strncmp(s, "sponge", 6)) return 1;
    return 2;
}

static int load_frames(const char *path)
{
    static char line[512];
    static uint16_t play_id[MAX_SEQ];
    static uint32_t play_cnt[MAX_SEQ];
    uint32_t nplay = 0, i, k;
    long lineno = 0, bad = 0;
    FILE *f = fopen(path, "r");
    if (!f) { fprintf(stderr, "rg_perceptd: cannot open %s: %s\n", path, strerror(errno)); return -1; }
    while (fgets(line, sizeof line, f)) {
        lineno++;
        if (!strncmp(line, "#PLAY,", 6)) {
            int id, cnt;
            if (sscanf(line + 6, "%d,%d", &id, &cnt) == 2 && id >= 0 && cnt > 0 && nplay < MAX_SEQ) {
                play_id[nplay] = (uint16_t)id; play_cnt[nplay] = (uint32_t)cnt; nplay++;
            } else bad++;
            continue;
        }
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;
        if (line[0] == 'F' && line[1] == ',') {
            int id = 0; char lb[32] = "";
            if (g_nframes >= MAX_FRAMES) { fprintf(stderr, "rg_perceptd: > %u frames\n", MAX_FRAMES); fclose(f); return -1; }
            sscanf(line + 2, "%d,%31[^\r\n]", &id, lb);
            g_frames[g_nframes].off = g_nboxes; g_frames[g_nframes].n = 0;
            g_frames[g_nframes].id = id; g_frames[g_nframes].label = label_code(lb);
            g_nframes++;
            continue;
        }
        if (g_nframes == 0) { bad++; continue; }
        {
            float v[5]; char *p = line, *e; int okp = 1;
            for (k = 0; k < 5 && okp; k++) {           /* strtod also accepts nan/inf */
                v[k] = (float)strtod(p, &e);
                if (e == p || *e != ',') okp = 0;
                p = e + 1;
            }
            if (!okp) { if (bad++ < 5) fprintf(stderr, "rg_perceptd: bad line %ld\n", lineno); continue; }
            if (g_nboxes >= MAX_BOXES) { fprintf(stderr, "rg_perceptd: > %u boxes\n", MAX_BOXES); fclose(f); return -1; }
            g_boxes[g_nboxes].cx = v[0]; g_boxes[g_nboxes].cy = v[1];
            g_boxes[g_nboxes].w = v[2];  g_boxes[g_nboxes].h = v[3];
            g_boxes[g_nboxes].score = v[4]; g_boxes[g_nboxes].cls = (int32_t)strtol(p, NULL, 10);
            g_nboxes++;
            g_frames[g_nframes - 1].n++;
        }
    }
    fclose(f);
    if (g_nframes == 0) { fprintf(stderr, "rg_perceptd: no frames in %s\n", path); return -1; }
    /* expand playlist: #PLAY ids refer to F-line ids */
    g_nseq = 0;
    for (i = 0; i < nplay; i++) {
        uint32_t idx = MAX_FRAMES;
        for (k = 0; k < g_nframes; k++) if (g_frames[k].id == play_id[i]) { idx = k; break; }
        if (idx == MAX_FRAMES) { fprintf(stderr, "rg_perceptd: #PLAY id %u not found\n", play_id[i]); return -1; }
        for (k = 0; k < play_cnt[i] && g_nseq < MAX_SEQ; k++) g_seq[g_nseq++] = (uint16_t)idx;
    }
    if (g_nseq == 0)
        for (k = 0; k < g_nframes; k++) g_seq[g_nseq++] = (uint16_t)k;
    printf("rg_perceptd: loaded %u frames, %u candidates, playlist %u periods (%ld bad lines)\n",
           g_nframes, g_nboxes, g_nseq, bad);
    return 0;
}

/* ---------------- CPU-time budget (anytime cutoff) --------------------- */
static sigjmp_buf g_jb;
static volatile sig_atomic_t g_jmp_armed;   /* 1 only while inside a cancellable NMS pass */
static volatile sig_atomic_t g_budget_fired;

static void budget_handler(int sig, siginfo_t *si, void *ctx)
{
    (void)sig; (void)si; (void)ctx;
    g_budget_fired = 1;
    if (g_jmp_armed) {          /* only pure computation (rg_nms_bounded) is interrupted */
        g_jmp_armed = 0;
        siglongjmp(g_jb, 1);
    }
}

/* Double-buffered "best completed result": a pass writes the spare buffer,
 * then g_best flips with one store, so a cutoff never sees a half result. */
static uint32_t g_out[2][RG_NMS_MAX_K];
static rg_nms_stats g_out_st[2];
static volatile sig_atomic_t g_best = -1;
static uint64_t g_iou_cut;                  /* IoUs of completed passes (for accounting) */
static rg_nms_ws g_ws;
static uint32_t g_ref_out[RG_NMS_MAX_K];

/* ---------------- UDP ---------------------------------------------------- */
static void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, v & 0xffffu); put16(p + 2, v >> 16); }
static void put64(uint8_t *p, uint64_t v) { put32(p, (uint32_t)v); put32(p + 4, (uint32_t)(v >> 32)); }
static uint32_t get32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint32_t get16(const uint8_t *p) { return p[0] | (p[1] << 8); }

typedef struct {
    uint32_t frame_id, src_frame, n_in, n_out, cpu_us, latency_us, iou_ops;
    uint16_t flags; uint8_t truncated, degraded, mode, label; uint64_t t_done_ns;
} pkt_t;

static void pkt_encode(uint8_t *b, const pkt_t *p)
{
    memset(b, 0, PKT_LEN);
    b[0] = 'R'; b[1] = 'G'; b[2] = 'P'; b[3] = '1';
    put16(b + 4, 1); put16(b + 6, p->flags);
    put32(b + 8, p->frame_id); put32(b + 12, p->src_frame);
    put32(b + 16, p->n_in); put32(b + 20, p->n_out);
    b[24] = p->truncated; b[25] = p->degraded; b[26] = p->mode; b[27] = p->label;
    put32(b + 28, p->cpu_us); put32(b + 32, p->latency_us); put32(b + 36, p->iou_ops);
    put64(b + 40, p->t_done_ns);
}

/* ---------------- perception thread ------------------------------------ */
/* Pin to ONE CPU, never CPU 0 (system) and never the last CPU (control loop).
 * One CPU is our configuration (docs/perception-budget.md, Limits). */
static int pin_runmask(unsigned *mask_out)
{
    int ncpu = 1, cpu = g_cpu;
#ifdef __QNXNTO__
    ncpu = _syspage_ptr->num_cpu;
#endif
    *mask_out = 0;
    if (ncpu < 2) return 0;                         /* 1 CPU: nothing to pin */
    if (cpu <= 0 || cpu >= ncpu || (ncpu >= 3 && cpu == ncpu - 1)) cpu = 1;
    *mask_out = 1u << cpu;
#ifdef __QNXNTO__
    if (ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)*mask_out) == -1) return -errno;
#endif
    return 0;
}

static void *percept_thread(void *arg)
{
    clockid_t cid;
    timer_t tm;
    struct sigevent ev;
    int have_timer = 0, sock = -1;
    struct sockaddr_in dst;
    int64_t r0, release, wake_ns;
    uint64_t k = 0;
    (void)arg;

    g_st.pin_rc = pin_runmask(&g_st.runmask);

    if (pthread_getcpuclockid(pthread_self(), &cid) == 0) {
        memset(&ev, 0, sizeof ev);
#ifdef __QNXNTO__
        SIGEV_SIGNAL_THREAD_INIT(&ev, SIGUSR1, 0, SI_MINAVAIL);   /* deliver to THIS thread */
#else
        ev.sigev_notify = SIGEV_SIGNAL; ev.sigev_signo = SIGUSR1;
#endif
        if (timer_create(cid, &ev, &tm) == 0) have_timer = 1;
        else g_st.timer_rc = -errno;
    } else g_st.timer_rc = -1;

    if (g_udp_on) {
        sock = socket(AF_INET, SOCK_DGRAM, 0);
        memset(&dst, 0, sizeof dst);
        dst.sin_family = AF_INET; dst.sin_port = htons((uint16_t)g_udp_port);
        if (inet_pton(AF_INET, g_udp_host, &dst.sin_addr) != 1) { close(sock); sock = -1; }
    }

    r0 = now_mono() + g_period_us * 1000LL;
    release = r0;
    while (!g_stop) {
        const frame_t *fr;
        const rg_box *in;
        struct timespec ts, c0, c1;
        rg_nms_stats st;
        pkt_t pk;
        int cpu_cut = 0, degraded = 0, nms_trunc = 0, n_out = 0, late;
        uint64_t iou = 0;
        int64_t t1, lat_us, cpu_us, nowns;

        ns_ts(release, &ts);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR && !g_stop) {}
        if (g_stop) break;
        wake_ns = now_mono() - release;

        fr = &g_frames[g_seq[k % g_nseq]];
        in = &g_boxes[fr->off];
        memset(&st, 0, sizeof st);
        clock_gettime(cid, &c0);
        g_budget_fired = 0;
        if (have_timer && g_cpu_budget_us > 0) {
            struct itimerspec its; memset(&its, 0, sizeof its);
            ns_ts(ts_ns(&c0) + g_cpu_budget_us * 1000LL, &its.it_value);
            timer_settime(tm, TIMER_ABSTIME, &its, NULL);
        }

        if (g_mode_ref) {
            n_out = rg_nms_reference(in, fr->n, &(rg_nms_cfg){0.25f, 0.45f, g_K, g_M, 0},
                                     g_ref_out, &st);
            iou = st.iou_ops;
            cpu_cut = g_budget_fired;     /* overrun detected, but not stoppable */
        } else {
            /* anytime: iterative deepening of the IoU work budget */
            static uint64_t level[MAX_LEVELS];
            static int nlev;
            static volatile int li;
            uint64_t b = g_anytime_first;
            nlev = 0;
            if (b && (g_nms_budget == 0 || b < g_nms_budget))
                for (; nlev < MAX_LEVELS - 1 && (g_nms_budget == 0 || b < g_nms_budget); b *= 8)
                    level[nlev++] = b;
            level[nlev++] = g_nms_budget;                /* final level: the configured budget */
            g_best = -1; g_iou_cut = 0;
            if (sigsetjmp(g_jb, 1) == 0) {
                for (li = 0; li < nlev; li++) {
                    int spare = g_best == 0 ? 1 : 0;
                    rg_nms_cfg cfg = {0.25f, 0.45f, g_K, g_M, level[li]};
                    int32_t r;
                    g_jmp_armed = 1;
                    r = rg_nms_bounded(in, fr->n, &cfg, &g_ws, g_out[spare], &g_out_st[spare]);
                    g_jmp_armed = 0;
                    if (r < 0) break;
                    g_iou_cut += g_out_st[spare].iou_ops;
                    g_best = spare;                       /* publish: one store */
                    if (!g_out_st[spare].truncated) break;   /* full result reached */
                }
            } else {
                cpu_cut = 1;
            }
            g_jmp_armed = 0;
            if (g_best >= 0) {
                st = g_out_st[g_best];
                n_out = (int)st.n_out;
                /* without a cutoff the loop only ends truncated at the final
                 * (configured) budget; after a cutoff the partial result is
                 * reported as cpu_cutoff, not as an NMS work-budget stop */
                nms_trunc = st.truncated && !cpu_cut;
            } else {
                degraded = 1;          /* nothing completed within the CPU budget */
                st.n_in = fr->n;
            }
            iou = g_iou_cut;           /* IoUs of completed passes; an interrupted pass is not counted */
        }
        if (have_timer) {                                   /* disarm */
            struct itimerspec z; memset(&z, 0, sizeof z);
            timer_settime(tm, 0, &z, NULL);
        }
        clock_gettime(cid, &c1);
        t1 = now_mono();
        cpu_us = (ts_ns(&c1) - ts_ns(&c0)) / 1000;
        lat_us = (t1 - release) / 1000;
        late = lat_us > g_deadline_us;

        memset(&pk, 0, sizeof pk);
        pk.frame_id = (uint32_t)k; pk.src_frame = (uint32_t)fr->id;
        pk.n_in = fr->n; pk.n_out = n_out < 0 ? 0 : (uint32_t)n_out;
        pk.truncated = (uint8_t)(nms_trunc || (cpu_cut && !g_mode_ref && !degraded));
        pk.degraded = (uint8_t)degraded; pk.mode = (uint8_t)g_mode_ref; pk.label = fr->label;
        pk.cpu_us = (uint32_t)cpu_us; pk.latency_us = (uint32_t)(lat_us < 0 ? 0 : lat_us);
        pk.iou_ops = iou > 0xffffffffu ? 0xffffffffu : (uint32_t)iou;
        pk.flags = (uint16_t)((nms_trunc ? 1 : 0) | (cpu_cut ? 2 : 0) | (degraded ? 4 : 0) |
                              (st.capped ? 8 : 0) | (late ? 16 : 0) | (g_mode_ref ? 32 : 0));
        pk.t_done_ns = (uint64_t)t1;
        if (sock >= 0) {
            uint8_t buf[PKT_LEN + RG_LINK_TRAILER];   /* the tag only with --keyfile */
            pkt_encode(buf, &pk);
            size_t len = g_link_on ? rg_link_sign(&g_link, buf, PKT_LEN, rg_link_realtime_ns()) : PKT_LEN;
            if (sendto(sock, buf, len, 0, (struct sockaddr *)&dst, sizeof dst) == (ssize_t)len) g_st.udp_sent++;
            else g_st.udp_err++;
        }

        pthread_mutex_lock(&g_st_mx);
        g_st.frames++; g_st.frames_lbl[fr->label]++;
        if (late) { g_st.late++; g_st.late_lbl[fr->label]++; }
        else { g_st.on_time++; g_st.on_time_lbl[fr->label]++; }
        if (cpu_cut) g_st.cpu_cutoffs++;
        if (nms_trunc) g_st.nms_truncated++;
        if (degraded) g_st.degraded++;
        if (st.capped) g_st.capped++;
        g_st.iou_ops += iou;
        if (iou > g_st.iou_max) g_st.iou_max = iou;
        if (cpu_us > g_st.cpu_us_max) g_st.cpu_us_max = cpu_us;
        if (lat_us > g_st.lat_us_max) g_st.lat_us_max = lat_us;
        if (wake_ns / 1000 > g_st.wake_us_max) g_st.wake_us_max = wake_ns / 1000;
        pthread_mutex_unlock(&g_st_mx);

        if (g_log_frames)
            printf("FRAME id=%u src=%d n_in=%u n_out=%d iou=%llu cpu_us=%lld lat_us=%lld flags=0x%02x\n",
                   pk.frame_id, fr->id, fr->n, n_out, (unsigned long long)iou,
                   (long long)cpu_us, (long long)lat_us, pk.flags);

        /* next release: frames whose period passed while we were busy are
         * dropped (1-deep mailbox: only the newest camera frame is kept). */
        nowns = now_mono();
        {
            uint64_t next = k + 1;
            if (nowns > r0) {
                uint64_t newest = (uint64_t)((nowns - r0) / (g_period_us * 1000LL));
                if (newest > next) {
                    pthread_mutex_lock(&g_st_mx);
                    g_st.dropped += (long)(newest - next);
                    pthread_mutex_unlock(&g_st_mx);
                    next = newest;
                }
            }
            k = next;
            release = r0 + (int64_t)k * g_period_us * 1000LL;
        }
    }
    if (have_timer) timer_delete(tm);
    if (sock >= 0) close(sock);
    return NULL;
}

/* ---------------- reporting --------------------------------------------- */
static void print_stats(const char *tag, double t)
{
    stats_t s;
    pthread_mutex_lock(&g_st_mx);
    s = g_st;
    pthread_mutex_unlock(&g_st_mx);
    printf("%s t=%.0fs mode=%s frames=%ld on_time=%ld late=%ld dropped=%ld cpu_cutoffs=%ld "
           "nms_truncated=%ld degraded=%ld capped=%ld iou_ops=%llu iou_max=%llu cpu_us_max=%ld "
           "lat_us_max=%ld | clean on_time=%ld late=%ld | sponge on_time=%ld late=%ld | udp=%ld\n",
           tag, t, g_mode_ref ? "reference" : "bounded", s.frames, s.on_time, s.late, s.dropped,
           s.cpu_cutoffs, s.nms_truncated, s.degraded, s.capped,
           (unsigned long long)s.iou_ops, (unsigned long long)s.iou_max, s.cpu_us_max,
           s.lat_us_max, s.on_time_lbl[0], s.late_lbl[0], s.on_time_lbl[1], s.late_lbl[1],
           s.udp_sent);
    fflush(stdout);
}

/* ---------------- --listen: print received datagrams --------------------- */
static int listen_mode(void)
{
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in a;
    struct timeval tv = {1, 0};
    int64_t end = now_mono() + g_seconds * NS_PER_SEC;
    long n = 0;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET; a.sin_port = htons((uint16_t)g_udp_port); a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (s < 0 || bind(s, (struct sockaddr *)&a, sizeof a) != 0) { perror("bind"); return 1; }
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    printf("rg_perceptd --listen: UDP %d for %ld s\n", g_udp_port, g_seconds);
    while (now_mono() < end) {
        uint8_t b[256];
        ssize_t r = recv(s, b, sizeof b, 0);
        if (r < 0) continue;
        if (r != PKT_LEN || memcmp(b, "RGP1", 4)) { printf("bad datagram (%zd bytes)\n", r); continue; }
        n++;
        printf("PKT frame=%u src=%u n_in=%u n_out=%u trunc=%u degraded=%u mode=%u label=%u cpu_us=%u "
               "lat_us=%u iou=%u flags=0x%02x\n",
               get32(b + 8), get32(b + 12), get32(b + 16), get32(b + 20), b[24], b[25], b[26], b[27],
               get32(b + 28), get32(b + 32), get32(b + 36), get16(b + 6));
        fflush(stdout);
    }
    printf("listen: %ld datagrams\n", n);
    close(s);
    return 0;
}

static void usage(const char *p)
{
    fprintf(stderr,
        "usage: %s --frames FILE [--mode bounded|reference] [--seconds N]\n"
        "          [--period-ms N] [--deadline-ms N] [--cpu-budget-us N (0=off)]\n"
        "          [--nms-budget IOUS (0=structural bound only)] [--anytime-first IOUS (0=single pass)]\n"
        "          [--k N] [--m N] [--prio N] [--cpu N] [--udp HOST:PORT | --no-udp] [--log-frames]\n"
        "          [--keyfile PATH (status link tag)]\n"
        "       %s --listen [--port N] [--seconds N]\n", p, p);
}

int main(int argc, char **argv)
{
    const char *path = NULL;
    int i, listen = 0, rc;
    pthread_attr_t a;
    struct sched_param sp;
    struct sigaction sa;
    pthread_t th;
    int64_t t0, next_report;

    for (i = 1; i < argc; i++) {
        const char *o = argv[i], *v = i + 1 < argc ? argv[i + 1] : NULL;
        if (!strcmp(o, "--frames") && v) { path = v; i++; }
        else if (!strcmp(o, "--mode") && v) {
            if (!strcmp(v, "reference")) g_mode_ref = 1;
            else if (!strcmp(v, "bounded")) g_mode_ref = 0;
            else { usage(argv[0]); return 2; }
            i++;
        }
        else if (!strcmp(o, "--seconds") && v) { g_seconds = atol(v); i++; }
        else if (!strcmp(o, "--period-ms") && v) { g_period_us = atol(v) * 1000; i++; }
        else if (!strcmp(o, "--deadline-ms") && v) { g_deadline_us = atol(v) * 1000; i++; }
        else if (!strcmp(o, "--cpu-budget-us") && v) { g_cpu_budget_us = atol(v); i++; }
        else if (!strcmp(o, "--nms-budget") && v) { g_nms_budget = strtoull(v, NULL, 10); i++; }
        else if (!strcmp(o, "--anytime-first") && v) { g_anytime_first = strtoull(v, NULL, 10); i++; }
        else if (!strcmp(o, "--k") && v) { g_K = (uint32_t)atol(v); i++; }
        else if (!strcmp(o, "--m") && v) { g_M = (uint32_t)atol(v); i++; }
        else if (!strcmp(o, "--prio") && v) { g_prio = atoi(v); i++; }
        else if (!strcmp(o, "--cpu") && v) { g_cpu = atoi(v); i++; }
        else if (!strcmp(o, "--port") && v) { g_udp_port = atoi(v); i++; }
        else if (!strcmp(o, "--udp") && v) {
            const char *c = strrchr(v, ':');
            size_t hl = c ? (size_t)(c - v) : strlen(v);
            if (hl >= sizeof g_udp_host) { usage(argv[0]); return 2; }
            memcpy(g_udp_host, v, hl); g_udp_host[hl] = 0;
            if (c) g_udp_port = atoi(c + 1);
            i++;
        }
        else if (!strcmp(o, "--no-udp")) g_udp_on = 0;
        else if (!strcmp(o, "--log-frames")) g_log_frames = 1;
        else if (!strcmp(o, "--keyfile") && v) {   /* one line, 64 hex characters */
            if (rg_link_load_key(v, g_link.key) != 0) { fprintf(stderr, "rg_perceptd: %s: expected one line of 64 hex characters\n", v); return 2; }
            g_link_on = 1; i++;
        }
        else if (!strcmp(o, "--listen")) listen = 1;
        else { usage(argv[0]); return 2; }
    }
    if (g_seconds <= 0 || g_seconds > 3600 || g_period_us <= 0 || g_K == 0 || g_K > RG_NMS_MAX_K) {
        usage(argv[0]); return 2;
    }
    /* last-resort kill (default SIGALRM action): a stuck reference frame cannot outlive the run */
    alarm((unsigned)g_seconds + 20);
    if (listen) return listen_mode();
    if (!path) { usage(argv[0]); return 2; }
    if (load_frames(path) != 0) return 1;

    memset(&sa, 0, sizeof sa);
    sa.sa_sigaction = budget_handler; sa.sa_flags = SA_SIGINFO;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGUSR1, &sa, NULL);

    printf("rg_perceptd: mode=%s period_ms=%ld deadline_ms=%ld cpu_budget_us=%ld nms_budget=%llu "
           "anytime_first=%llu K=%u M=%u prio=%d udp=%s:%d%s seconds=%ld\n",
           g_mode_ref ? "reference" : "bounded", g_period_us / 1000, g_deadline_us / 1000,
           g_cpu_budget_us, (unsigned long long)g_nms_budget, (unsigned long long)g_anytime_first,
           g_K, g_M, g_prio, g_udp_host, g_udp_port, g_udp_on ? "" : " (off)", g_seconds);
    fflush(stdout);

    /* perception thread: EXPLICIT attributes (never inherit the creator's policy) */
    pthread_attr_init(&a);
    pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&a, SCHED_FIFO);
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = g_prio;
    pthread_attr_setschedparam(&a, &sp);
    rc = pthread_create(&th, &a, percept_thread, NULL);
    if (rc) {
        fprintf(stderr, "rg_perceptd: pthread_create(FIFO %d): %s (needs privileges?)\n", g_prio, strerror(rc));
        return 1;
    }
    pthread_attr_destroy(&a);
    /* main (reporting/stop) outranks the worker so it can always stop it; it
     * only sleeps and prints. Raised AFTER creating the worker. */
    sp.sched_priority = g_prio + 10;
    g_st.prio_rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    t0 = now_mono();
    next_report = t0 + 5 * NS_PER_SEC;
    while (now_mono() - t0 < g_seconds * NS_PER_SEC) {
        struct timespec ts;
        int64_t end = t0 + g_seconds * NS_PER_SEC, wake = next_report < end ? next_report : end;
        ns_ts(wake, &ts);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        if (now_mono() >= next_report) {
            print_stats("STATS", (now_mono() - t0) / 1e9);
            next_report += 5 * NS_PER_SEC;
        }
    }
    g_stop = 1;
    pthread_join(th, NULL);
    print_stats("SUMMARY", (now_mono() - t0) / 1e9);
    printf("SUMMARY pin_rc=%d runmask=0x%x timer_rc=%d main_prio_rc=%d wake_us_max=%ld udp_err=%ld\n",
           g_st.pin_rc, g_st.runmask, g_st.timer_rc, g_st.prio_rc, g_st.wake_us_max, g_st.udp_err);
    return 0;
}
