/*
 * ReflexGuard spike: our test program for the time-budget mechanisms of our design (QNX 8.0 APIs):
 *
 *  1. Core pinning of a 1 kHz control thread (ThreadCtl _NTO_TCTL_RUNMASK_GET_AND_SET)
 *  2. Per-thread CPU-time clock + timer to cap an "AI" thread's work budget
 *  3. A SCHED_SPORADIC probe thread with our attributes (a candidate only; not used by rg_guardd or rg_perceptd)
 *
 * Reports only counts/values of THIS program's own threads.
 */
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include <sys/procmgr.h>

#define NS_PER_SEC 1000000000LL

static atomic_int stop_all;
static atomic_long ai_budget_hits;
static atomic_long ai_iterations;

static int64_t ts_ns(const struct timespec *t) { return (int64_t)t->tv_sec * NS_PER_SEC + t->tv_nsec; }

static int pin_self_to_cpu(int cpu) {
    unsigned mask = 1u << cpu;
    /* QNX: set runmask of calling thread */
    if (ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)mask) == -1) return -errno;
    return 0;
}

/* ---------- 1 kHz control loop ---------- */
typedef struct { long cycles, misses; int64_t worst_late_ns; int pin_rc; int prio_set; long prio_bad; int prio_min, prio_max, policy; } ctl_stats_t;
static ctl_stats_t ctl = { .prio_min = 1000, .prio_max = -1, .policy = -1 };

/* once per cycle: this thread's policy, sched_priority and sched_curpriority (QNX 8.0 sched_param:
 * https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/s/sched_param.html) */
static void ctl_prio_sample(void) {
    int pol = -1; struct sched_param q; memset(&q, 0, sizeof q);
    if (pthread_getschedparam(pthread_self(), &pol, &q) != 0) { ctl.prio_bad++; return; }
    int cur = q.sched_curpriority < q.sched_priority ? q.sched_curpriority : q.sched_priority;
    if (pol != SCHED_FIFO || q.sched_priority != ctl.prio_set || q.sched_curpriority < ctl.prio_set) ctl.prio_bad++;
    if (cur < ctl.prio_min) ctl.prio_min = cur;
    if (q.sched_curpriority > ctl.prio_max) ctl.prio_max = q.sched_curpriority;
    ctl.policy = pol;
}

static long g_tolerance_us;
static long g_period_us = 1000;
static int64_t g_deadline_ns = 500000; /* the deadline the running loop counts misses against (period/2), printed with them */
/* lateness histogram buckets (us): <50,<100,<250,<500,<1000,<2000,>=2000 */
static long hist[7];
static void hist_add(int64_t late_ns){ int64_t u=late_ns/1000; int b= u<50?0:u<100?1:u<250?2:u<500?3:u<1000?4:u<2000?5:6; hist[b]++; } /* 0 = plain clock_nanosleep; >0 = explicit high-res timer */

/* A periodic timer with a small TIMER_TOLERANCE; the loop first asks for PROCMGR_AID_HIGH_RESOLUTION_TIMER.
 * QNX 8.0 timer tolerance: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/timing_tolerance.html */
static void control_loop_hrtimer(void) {
    const int64_t period = g_period_us * 1000LL, deadline = period / 2;
    g_deadline_ns = deadline;
    if (procmgr_ability(0, PROCMGR_ADN_ROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_HIGH_RESOLUTION_TIMER,
                        PROCMGR_AID_EOL) != 0)
        printf("procmgr_ability(HIGH_RESOLUTION_TIMER) failed: %s\n", strerror(errno));
    /* Our settings, as in rg_guardd.c control_thread(): the pulse carries this thread's own
     * priority (not SIGEV_PULSE_PRIO_INHERIT), and the private channel is created with
     * _NTO_CHF_FIXED_PRIORITY. QNX 8.0 ChannelCreate():
     * https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channelcreate.html */
    int pol0 = -1; struct sched_param q0; memset(&q0, 0, sizeof q0);
    pthread_getschedparam(pthread_self(), &pol0, &q0);
    ctl.prio_set = q0.sched_priority;
    int chid = ChannelCreate(_NTO_CHF_PRIVATE | _NTO_CHF_FIXED_PRIORITY);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev; SIGEV_PULSE_INIT(&ev, coid, q0.sched_priority, _PULSE_CODE_MINAVAIL, 0);
    timer_t tid;
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) != 0) { printf("timer_create: %s\n", strerror(errno)); return; }
    struct itimerspec tol = {0}; tol.it_value.tv_nsec = g_tolerance_us * 1000;
    if (timer_settime(tid, TIMER_TOLERANCE, &tol, NULL) != 0) printf("TIMER_TOLERANCE: %s\n", strerror(errno));
    struct timespec now; clock_gettime(CLOCK_MONOTONIC, &now);
    int64_t release = ts_ns(&now) + period;
    struct itimerspec its = {0};
    its.it_value.tv_sec = release / NS_PER_SEC; its.it_value.tv_nsec = release % NS_PER_SEC;
    its.it_interval.tv_nsec = period;
    timer_settime(tid, TIMER_ABSTIME, &its, NULL);
    struct _pulse p;
    while (!atomic_load(&stop_all)) {
        if (MsgReceivePulse(chid, &p, sizeof p, NULL) == -1) continue;
        clock_gettime(CLOCK_MONOTONIC, &now);
        int64_t late = ts_ns(&now) - release;
        release += period;
        ctl.cycles++;
        if (late > deadline) ctl.misses++;
        if (late > ctl.worst_late_ns) ctl.worst_late_ns = late;
        hist_add(late);
        ctl_prio_sample();
        volatile double x = 0; for (int i = 0; i < 2000; i++) x += i * 0.5;
    }
    timer_delete(tid);
}

static void *control_thread(void *arg) {
    int cpu = *(int *)arg;
    ctl.pin_rc = pin_self_to_cpu(cpu);
    if (g_tolerance_us > 0) { control_loop_hrtimer(); return NULL; }
    struct timespec next; clock_gettime(CLOCK_MONOTONIC, &next);
    const int64_t period = 1000000; /* 1 ms */
    const int64_t deadline = period / 2; /* our own deadline: wake within half a period (500 us) of release */
    g_deadline_ns = deadline;
    while (!atomic_load(&stop_all)) {
        int64_t n = ts_ns(&next) + period;
        next.tv_sec = n / NS_PER_SEC; next.tv_nsec = n % NS_PER_SEC;
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        struct timespec now; clock_gettime(CLOCK_MONOTONIC, &now);
        int64_t late = ts_ns(&now) - n;
        ctl.cycles++;
        if (late > deadline) ctl.misses++;
        if (late > ctl.worst_late_ns) ctl.worst_late_ns = late;
        /* tiny amount of "control" work */
        volatile double x = 0; for (int i = 0; i < 2000; i++) x += i * 0.5;
    }
    return NULL;
}

/* ---------- "AI" worker with CPU-time budget ---------- */
static __thread volatile sig_atomic_t budget_expired;
static void budget_handler(int sig, siginfo_t *si, void *ctx) { (void)sig; (void)si; (void)ctx; budget_expired = 1; }

static atomic_int ai_next_cpu = 1;
static int g_ncpu = 1;
static void *ai_thread(void *arg) {
    long budget_us = (long)(intptr_t)arg;
    /* AI workers stay off CPU 0 (system) and off the last CPU (control) */
    int span = g_ncpu - 2 > 0 ? g_ncpu - 2 : 1;
    int cpu = 1 + (atomic_fetch_add(&ai_next_cpu, 1) - 1) % span;
    pin_self_to_cpu(cpu);
    clockid_t cid;
    if (pthread_getcpuclockid(pthread_self(), &cid) != 0) { perror("pthread_getcpuclockid"); return NULL; }
    struct sigevent ev; memset(&ev, 0, sizeof ev);
    /* QNX: deliver the signal to the thread that created the timer */
    SIGEV_SIGNAL_THREAD_INIT(&ev, SIGUSR1, 0, SI_MINAVAIL);
    timer_t tm;
    if (timer_create(cid, &ev, &tm) != 0) { printf("timer_create(thread cpu clock) failed: %s\n", strerror(errno)); return NULL; }
    while (!atomic_load(&stop_all)) {
        /* one "frame": arm budget, do unbounded work (simulates sponge input), stop at budget */
        budget_expired = 0;
        struct itimerspec its = {0};
        struct timespec base; clock_gettime(cid, &base);
        int64_t exp = ts_ns(&base) + budget_us * 1000LL;
        its.it_value.tv_sec = exp / NS_PER_SEC; its.it_value.tv_nsec = exp % NS_PER_SEC;
        timer_settime(tm, TIMER_ABSTIME, &its, NULL);
        volatile double acc = 0;
        for (long i = 0; i < 2000000000L && !budget_expired && !atomic_load(&stop_all); i++) acc += i * 1e-9;
        if (budget_expired) atomic_fetch_add(&ai_budget_hits, 1);
        atomic_fetch_add(&ai_iterations, 1);
    }
    timer_delete(tm);
    return NULL;
}

static void *hog_thread(void *arg) { (void)arg; volatile double a = 0; while (!atomic_load(&stop_all)) a += 1.0; return NULL; }

int main(int argc, char **argv) {
    int secs = argc > 1 ? atoi(argv[1]) : 10;
    int ncpu = _syspage_ptr->num_cpu;
    g_ncpu = ncpu;
    printf("cpus=%d test_seconds=%d\n", ncpu, secs);
    fflush(stdout);
    /* Safety net: the whole test is killed if it overruns (SIGALRM default action). */
    alarm(secs + 10);
    /* main must outrank every worker or it cannot stop them */
    struct sched_param mp = { .sched_priority = 70 };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &mp);
    int load = argc > 2 ? atoi(argv[2]) : 1;
    g_tolerance_us = argc > 3 ? atol(argv[3]) : 0;
    g_period_us = argc > 4 ? atol(argv[4]) : 1000;
    printf("load=%d timer_tolerance_us=%ld period_us=%ld\n", load, g_tolerance_us, g_period_us);

    struct sigaction sa; memset(&sa, 0, sizeof sa);
    sa.sa_sigaction = budget_handler; sa.sa_flags = SA_SIGINFO;
    sigaction(SIGUSR1, &sa, NULL);

    /* control thread: FIFO prio 60, pinned to last CPU */
    pthread_attr_t a; pthread_attr_init(&a);
    pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&a, SCHED_FIFO);
    struct sched_param sp = { .sched_priority = 60 };
    pthread_attr_setschedparam(&a, &sp);
    int ctl_cpu = ncpu - 1;
    pthread_t tc; int rc = pthread_create(&tc, &a, control_thread, &ctl_cpu);
    if (rc) printf("control pthread_create: %s\n", strerror(rc));

    /* AI threads at FIFO prio 20 (lower), one per CPU, 40 ms CPU budget each frame */
    pthread_attr_t b; pthread_attr_init(&b);
    pthread_attr_setinheritsched(&b, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&b, SCHED_FIFO);
    struct sched_param sp2 = { .sched_priority = 20 };
    pthread_attr_setschedparam(&b, &sp2);
    /* CPU 0 is left to the system (sshd, io-sock); the last CPU belongs to control. */
    pthread_t ta[64]; int nai = ncpu - 2; if (nai < 1) nai = 1; if (nai > 64) nai = 64;
    if (!load) nai = 0;
    for (int i = 0; i < nai; i++) pthread_create(&ta[i], &b, ai_thread, (void *)(intptr_t)40000);
    /* plus best-effort hogs at default priority (they also try to run on the control CPU) */
    /* NB: explicit attrs — a NULL attr would inherit main's FIFO 70 and starve everything */
    pthread_attr_t h; pthread_attr_init(&h);
    pthread_attr_setinheritsched(&h, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&h, SCHED_RR);
    struct sched_param sp3 = { .sched_priority = 9 };
    pthread_attr_setschedparam(&h, &sp3);
    pthread_t th[64];
    for (int i = 0; load && i < ncpu && i < 64; i++) pthread_create(&th[i], &h, hog_thread, NULL);

    /* SCHED_SPORADIC probe */
    {
        pthread_attr_t s; pthread_attr_init(&s);
        pthread_attr_setinheritsched(&s, PTHREAD_EXPLICIT_SCHED);
        int r1 = pthread_attr_setschedpolicy(&s, SCHED_SPORADIC);
        struct sched_param ssp; memset(&ssp, 0, sizeof ssp);
        ssp.sched_priority = 12;
        ssp.sched_ss_low_priority = 5;
        ssp.sched_ss_max_repl = 5;
        ssp.sched_ss_repl_period.tv_nsec = 10000000; /* 10 ms */
        ssp.sched_ss_init_budget.tv_nsec = 2000000;  /* 2 ms */
        int r2 = pthread_attr_setschedparam(&s, &ssp);
        pthread_t tsp; int r3 = pthread_create(&tsp, &s, hog_thread, NULL);
        printf("SCHED_SPORADIC: setpolicy=%d setparam=%d create=%d (%s)\n", r1, r2, r3, r3 ? strerror(r3) : "ok");
        if (!r3) { sleep(1); int pol; struct sched_param q; pthread_getschedparam(tsp, &pol, &q);
            printf("SCHED_SPORADIC: running thread policy=%d (SPORADIC=%d) prio=%d\n", pol, SCHED_SPORADIC, q.sched_priority); }
    }

    sleep(secs);
    atomic_store(&stop_all, 1);
    pthread_join(tc, NULL);
    printf("control: pin_rc=%d cycles=%ld misses(>%ldus)=%ld worst_late_us=%.1f\n",
           ctl.pin_rc, ctl.cycles, (long)(g_deadline_ns / 1000), ctl.misses, ctl.worst_late_ns / 1000.0);
    printf("hist_us <50:%ld <100:%ld <250:%ld <500:%ld <1000:%ld <2000:%ld >=2000:%ld\n",hist[0],hist[1],hist[2],hist[3],hist[4],hist[5],hist[6]);
    if (g_tolerance_us > 0)
        printf("control_prio: set=%d policy=%s prio_min=%d prio_max=%d prio_bad_cycles=%ld (sampled every cycle)\n",
               ctl.prio_set, ctl.policy == SCHED_FIFO ? "FIFO" : ctl.policy == SCHED_RR ? "RR" : "other",
               ctl.prio_min, ctl.prio_max, ctl.prio_bad);
    printf("ai: frames=%ld budget_cutoffs=%ld\n", atomic_load(&ai_iterations), atomic_load(&ai_budget_hits));
    printf("RESULT %s\n", (ctl.pin_rc == 0 && ctl.misses == 0 && atomic_load(&ai_budget_hits) > 0) ? "PASS" : "CHECK");
    return 0;
}
