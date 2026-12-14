/*
 * ReflexGuard QNX-native intake (resource manager). See rg_resmgr.h for the API
 * and docs/resmgr-intake.md for the design. QNX 8.0 iofunc/dispatch API.
 *
 * Shape (deliberately small):
 *   - one dispatch_create() channel, two resmgr_attach() names:
 *       <prefix>/proposal  io_write: exactly 64 bytes -> decide() -> decision kept in the OCB
 *                          io_read : returns that 48-byte decision once (0 bytes if none)
 *       <prefix>/status    io_read : text snapshot (module counters + stats() text), offsets
 *   - an extended OCB (struct rg_ocb) holds the per-open state, so two clients
 *     never see each other's decisions; OCBs come from a static pool
 *     (RG_RESMGR_MAX_OCB), so open() does not allocate either
 *   - one dedicated dispatch thread, created with explicit scheduling attributes
 *     (PTHREAD_EXPLICIT_SCHED, policy + priority from the config), all signals blocked;
 *     it reads its policy, priority and runmask back at start (status, get_stats)
 *   - handlers do bounded work: no allocation, no blocking calls, no loops over input
 *   - each node has its own owner/group/mode (cfg), so a status reader's group need
 *     not be the proposers' group
 *   - rg_resmgr_stop() detaches the names, then wakes the thread with a pulse on a
 *     side-channel connection and joins it
 *   - if dispatch_block() fails, the thread records the errno (loop_errno), detaches
 *     both names itself (new open()s fail at once instead of blocking on a channel
 *     nobody receives on) and ends; the owner then calls rg_resmgr_stop()
 *
 * Only the dispatch thread touches the OCB pool and the OCBs; the counters are
 * relaxed atomics so rg_resmgr_get_stats() can be called from any thread.
 * detach_names() can run in either thread; names_mu serialises it.
 */
struct rg_ocb;
#define IOFUNC_OCB_T struct rg_ocb
#include <sys/iofunc.h>
#include <sys/dispatch.h>

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <semaphore.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/neutrino.h>
#include <sys/stat.h>

#include "rg_resmgr.h"

/* Extended OCB: the iofunc layer only knows the first member. */
struct rg_ocb {
    iofunc_ocb_t hdr;                          /* must stay first */
    int in_use;                                /* pool slot taken */
    int has_decision;                          /* proposal: decision[] answers the last write */
    uint8_t decision[RG_RESMGR_DECISION_SIZE];
    size_t status_len;                         /* status: snapshot taken when reading at offset 0 */
    char status[RG_RESMGR_STATUS_MAX];
};

enum {
    C_OPENS, C_OPEN_REJECTS, C_WRITES, C_DECISIONS, C_EINVAL, C_BAD_MSG,
    C_DECIDE_ERRORS, C_READS, C_EMPTY_READS, C_STATUS_READS, C_N
};
static atomic_uint cnt[C_N];
static void bump(int i) { atomic_fetch_add_explicit(&cnt[i], 1u, memory_order_relaxed); }
static uint32_t cget(int i) { return (uint32_t)atomic_load_explicit(&cnt[i], memory_order_relaxed); }

static struct rg_ocb ocb_pool[RG_RESMGR_MAX_OCB];

static struct {
    int running;
    rg_resmgr_cfg_t cfg;
    char prefix[RG_RESMGR_PREFIX_MAX + 1];
    char path_proposal[RG_RESMGR_PREFIX_MAX + 16];
    char path_status[RG_RESMGR_PREFIX_MAX + 16];
    dispatch_t *dpp;
    dispatch_context_t *ctp;
    int id_proposal, id_status, pulse_code, self_coid;
    resmgr_connect_funcs_t connect_funcs;
    resmgr_io_funcs_t io_proposal, io_status;
    iofunc_attr_t attr_proposal, attr_status;
    iofunc_funcs_t ocb_funcs;
    iofunc_mount_t mount;
    pthread_t tid;
    int thread_started;
    sem_t ready;
    int sem_ok;
    int thread_err;              /* set by the thread before it posts `ready` */
    int eff_policy, eff_prio;    /* what the dispatch thread really got (read back at its start) */
    unsigned eff_runmask;        /* its runmask, read back by the thread itself (0 = read-back failed) */
    int runmask_rb_errno;        /* errno of a failed runmask read-back, else 0 */
    atomic_int stop_req;
    atomic_int loop_err;         /* errno if the dispatch loop ended on an error */
} g;

/* Outside g (g is cleared by rg_resmgr_start()). Guards g.id_proposal / g.id_status. */
static pthread_mutex_t names_mu = PTHREAD_MUTEX_INITIALIZER;

/* ---------------------------------------------------------------- OCB pool */

static struct rg_ocb *ocb_alloc(resmgr_context_t *ctp, iofunc_attr_t *attr) {
    (void)ctp; (void)attr;
    for (int i = 0; i < RG_RESMGR_MAX_OCB; i++) {
        if (!ocb_pool[i].in_use) {
            memset(&ocb_pool[i], 0, sizeof ocb_pool[i]);
            ocb_pool[i].in_use = 1;
            bump(C_OPENS);
            return &ocb_pool[i];
        }
    }
    bump(C_OPEN_REJECTS);   /* open() fails: iofunc_ocb_attach() gets NULL */
    errno = ENFILE;
    return NULL;
}

static void ocb_release(struct rg_ocb *ocb) {
    if (ocb != NULL) ocb->in_use = 0;
}

/* ---------------------------------------------------------- <prefix>/proposal */

static int proposal_write(resmgr_context_t *ctp, io_write_t *msg, struct rg_ocb *ocb) {
    int st = iofunc_write_verify(ctp, msg, &ocb->hdr, NULL);
    if (st != EOK) return st;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;
    bump(C_WRITES);
    ocb->has_decision = 0;   /* any write invalidates the answer to the previous one */

    if ((uint64_t)_IO_WRITE_GET_NBYTES(msg) != RG_RESMGR_PROPOSAL_SIZE) {
        bump(C_EINVAL);
        return EINVAL;       /* decide() is not called */
    }
    /* The payload follows the io_write header; resmgr_msgget() copies it from the
     * receive buffer (or MsgRead()s it). Fewer bytes than announced = bad message. */
    uint8_t in[RG_RESMGR_PROPOSAL_SIZE];
    ssize_t got = resmgr_msgget(ctp, in, sizeof in, sizeof msg->i);
    if (got != (ssize_t)sizeof in) {
        bump(C_BAD_MSG);
        return got == -1 ? errno : EBADMSG;
    }
    uint8_t out[RG_RESMGR_DECISION_SIZE];
    int rc = g.cfg.decide(in, sizeof in, out, g.cfg.ctx);
    if (rc != 0) {
        bump(C_DECIDE_ERRORS);
        return rc > 0 ? rc : EIO;
    }
    memcpy(ocb->decision, out, sizeof out);
    ocb->has_decision = 1;
    bump(C_DECISIONS);
    ocb->hdr.attr->flags |= IOFUNC_ATTR_MTIME | IOFUNC_ATTR_CTIME;
    _IO_SET_WRITE_NBYTES(ctp, RG_RESMGR_PROPOSAL_SIZE);
    return EOK;
}

static int proposal_read(resmgr_context_t *ctp, io_read_t *msg, struct rg_ocb *ocb) {
    int st = iofunc_read_verify(ctp, msg, &ocb->hdr, NULL);
    if (st != EOK) return st;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;
    bump(C_READS);
    if (!ocb->has_decision) {          /* nothing written yet (or already read): 0 bytes, never blocks */
        bump(C_EMPTY_READS);
        _IO_SET_READ_NBYTES(ctp, 0);
        return _RESMGR_NPARTS(0);
    }
    uint64_t want = (uint64_t)_IO_READ_GET_NBYTES(msg);
    if (want == 0) {                   /* zero-length read: 0 bytes, decision stays pending */
        _IO_SET_READ_NBYTES(ctp, 0);
        return _RESMGR_NPARTS(0);
    }
    if (want < RG_RESMGR_DECISION_SIZE)
        return EINVAL;                 /* buffer too small; the decision stays pending */
    ssize_t w = resmgr_msgwrite(ctp, ocb->decision, RG_RESMGR_DECISION_SIZE, 0);
    if (w == -1) return errno;
    if (w != RG_RESMGR_DECISION_SIZE) return EFAULT;
    ocb->has_decision = 0;             /* one decision per write */
    ocb->hdr.attr->flags |= IOFUNC_ATTR_ATIME;
    _IO_SET_READ_NBYTES(ctp, RG_RESMGR_DECISION_SIZE);
    return _RESMGR_NPARTS(0);          /* data already placed with resmgr_msgwrite() */
}

/* ------------------------------------------------------------ <prefix>/status */

static const char *policy_name(int p) {
    return p == SCHED_FIFO ? "FIFO" : p == SCHED_RR ? "RR" : "other";
}

static void render_status(struct rg_ocb *o) {
    const size_t cap = sizeof o->status;
    int n = snprintf(o->status, cap,
                     "resmgr prefix=%s thread_policy=%s thread_prio=%d thread_runmask=0x%x"
                     " runmask_cfg=0x%x runmask_rb_errno=%d opens=%u open_rejects=%u"
                     " writes=%u decisions=%u einval=%u bad_msg=%u decide_errors=%u"
                     " reads=%u empty_reads=%u status_reads=%u\n",
                     g.prefix, policy_name(g.eff_policy), g.eff_prio, g.eff_runmask,
                     g.cfg.runmask, g.runmask_rb_errno,
                     (unsigned)cget(C_OPENS), (unsigned)cget(C_OPEN_REJECTS),
                     (unsigned)cget(C_WRITES), (unsigned)cget(C_DECISIONS),
                     (unsigned)cget(C_EINVAL), (unsigned)cget(C_BAD_MSG),
                     (unsigned)cget(C_DECIDE_ERRORS), (unsigned)cget(C_READS),
                     (unsigned)cget(C_EMPTY_READS), (unsigned)cget(C_STATUS_READS));
    size_t len = n < 0 ? 0 : (size_t)n >= cap ? cap - 1 : (size_t)n;
    if (g.cfg.stats != NULL && len + 1 < cap) {
        int m = g.cfg.stats(o->status + len, cap - len, g.cfg.ctx);
        if (m > 0) len += (size_t)m >= cap - len ? cap - len - 1 : (size_t)m;
    }
    o->status_len = len;
}

static int status_read(resmgr_context_t *ctp, io_read_t *msg, struct rg_ocb *ocb) {
    int st = iofunc_read_verify(ctp, msg, &ocb->hdr, NULL);
    if (st != EOK) return st;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;
    bump(C_STATUS_READS);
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

static int status_write(resmgr_context_t *ctp, io_write_t *msg, struct rg_ocb *ocb) {
    int st = iofunc_write_verify(ctp, msg, &ocb->hdr, NULL);
    return st != EOK ? st : ENOSYS;
}

/* ------------------------------------------------------------ dispatch thread */

static int on_stop_pulse(message_context_t *ctp, int code, unsigned flags, void *handle) {
    (void)ctp; (void)code; (void)flags; (void)handle;
    return 0;   /* only wakes dispatch_block(); the loop then sees stop_req */
}

static void detach_names(void);

static void *dispatch_main(void *arg) {
    (void)arg;
    int err = 0;
    if (g.cfg.runmask != 0u && ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)g.cfg.runmask) == -1)
        err = errno;
    /* Read the runmask back in this thread (ThreadCtl() acts on the calling thread):
     * _NTO_TCTL_RUNMASK_GET_AND_SET with 0 changes nothing and stores the current
     * mask, so status shows what the kernel applied, not only what was asked for.
     * Report-only: the owner compares it with cfg.runmask (rg_resmgr_get_stats()). */
    if (err == 0) {
        unsigned rm = 0u;
        if (ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET, &rm) == -1) g.runmask_rb_errno = errno;
        else g.eff_runmask = rm;
    }
    struct sched_param sp;
    int pol = -1;
    memset(&sp, 0, sizeof sp);
    if (pthread_getschedparam(pthread_self(), &pol, &sp) == 0) {
        g.eff_policy = pol;
        g.eff_prio = sp.sched_priority;
    }
    g.thread_err = err;
    sem_post(&g.ready);
    if (err != 0) return NULL;

    while (!atomic_load(&g.stop_req)) {
        dispatch_context_t *c = dispatch_block(g.ctp);
        if (c == NULL) {
            int e = errno;
            if (e == EINTR) continue;       /* signals are blocked here; kept for safety */
            atomic_store(&g.loop_err, e != 0 ? e : EIO);
            break;
        }
        g.ctp = c;
        (void)dispatch_handler(c);
    }
    /* Ended on an error: nobody receives on the channel any more. Remove the names
     * now so new open()s fail at once (ENOENT) instead of blocking; clients that
     * already hold a node open stay blocked until the owner sees loop_errno and
     * calls rg_resmgr_stop(), which destroys the channel. */
    if (atomic_load(&g.loop_err) != 0) detach_names();
    return NULL;
}

/* ----------------------------------------------------------------- lifecycle */

/* Removes both names: new open()s fail, existing bindings are invalidated.
 * Called by rg_resmgr_stop()/teardown() and by the dispatch thread on a loop error. */
static void detach_names(void) {
    (void)pthread_mutex_lock(&names_mu);
    if (g.id_status != -1) { (void)resmgr_detach(g.dpp, g.id_status, _RESMGR_DETACH_ALL); g.id_status = -1; }
    if (g.id_proposal != -1) { (void)resmgr_detach(g.dpp, g.id_proposal, _RESMGR_DETACH_ALL); g.id_proposal = -1; }
    (void)pthread_mutex_unlock(&names_mu);
}

static void teardown(void) {
    detach_names();
    if (g.self_coid != -1) { (void)ConnectDetach(g.self_coid); g.self_coid = -1; }
    if (g.pulse_code != -1) { (void)pulse_detach(g.dpp, g.pulse_code, 0); g.pulse_code = -1; }
    if (g.ctp != NULL) { dispatch_context_free(g.ctp); g.ctp = NULL; }
    if (g.dpp != NULL) { (void)dispatch_destroy(g.dpp); g.dpp = NULL; }
    if (g.sem_ok) { (void)sem_destroy(&g.ready); g.sem_ok = 0; }
}

void rg_resmgr_cfg_default(rg_resmgr_cfg_t *cfg) {
    if (cfg == NULL) return;
    memset(cfg, 0, sizeof *cfg);
    cfg->prefix = RG_RESMGR_DEFAULT_PREFIX;
    cfg->proposal_mode = 0660;
    cfg->proposal_uid = (uid_t)-1;
    cfg->proposal_gid = (gid_t)-1;
    cfg->status_mode = 0440;
    cfg->status_uid = (uid_t)-1;
    cfg->status_gid = (gid_t)-1;
    cfg->sched_policy = SCHED_FIFO;
    cfg->priority = 10;
    cfg->runmask = 0u;
}

static void init_attr(iofunc_attr_t *a, mode_t mode, uid_t uid, gid_t gid) {
    iofunc_attr_init(a, S_IFCHR | (mode & 0777), NULL, NULL);
    a->mount = &g.mount;   /* gives the iofunc layer our ocb_alloc/ocb_release */
    a->uid = uid;
    a->gid = gid;
}

int rg_resmgr_start(const rg_resmgr_cfg_t *cfg) {
    if (cfg == NULL || cfg->decide == NULL) { errno = EINVAL; return -1; }
    if (g.running) { errno = EBUSY; return -1; }
    const char *prefix = cfg->prefix != NULL ? cfg->prefix : RG_RESMGR_DEFAULT_PREFIX;
    size_t plen = strlen(prefix);
    if (plen < 2 || plen > RG_RESMGR_PREFIX_MAX || prefix[0] != '/' || prefix[plen - 1] == '/') {
        errno = EINVAL; return -1;
    }
    if (cfg->sched_policy != SCHED_FIFO && cfg->sched_policy != SCHED_RR) { errno = EINVAL; return -1; }
    int lo = sched_get_priority_min(cfg->sched_policy), hi = sched_get_priority_max(cfg->sched_policy);
    if (lo == -1 || hi == -1 || cfg->priority < lo || cfg->priority > hi) { errno = EINVAL; return -1; }

    /* fresh state */
    memset(&g, 0, sizeof g);
    memset(ocb_pool, 0, sizeof ocb_pool);
    for (int i = 0; i < C_N; i++) atomic_store_explicit(&cnt[i], 0u, memory_order_relaxed);
    g.id_proposal = g.id_status = g.pulse_code = g.self_coid = -1;
    g.eff_policy = -1; g.eff_prio = -1;
    g.cfg = *cfg;
    g.cfg.prefix = NULL;               /* do not keep the caller's pointer */
    memcpy(g.prefix, prefix, plen + 1);
    snprintf(g.path_proposal, sizeof g.path_proposal, "%s/proposal", prefix);
    snprintf(g.path_status, sizeof g.path_status, "%s/status", prefix);

    int rc;
    if ((g.dpp = dispatch_create()) == NULL) goto fail;

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof rattr);
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;         /* a 64-byte proposal arrives inside the receive buffer */

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &g.connect_funcs, _RESMGR_IO_NFUNCS, &g.io_proposal);
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &g.connect_funcs, _RESMGR_IO_NFUNCS, &g.io_status);
    g.io_proposal.read = proposal_read;
    g.io_proposal.write = proposal_write;
    g.io_status.read = status_read;
    g.io_status.write = status_write;

    g.ocb_funcs.nfuncs = _IOFUNC_NFUNCS;
    g.ocb_funcs.ocb_calloc = ocb_alloc;
    g.ocb_funcs.ocb_free = ocb_release;
    g.mount.funcs = &g.ocb_funcs;

    /* Separate owner/group per node: the readers' group (status) and the proposers'
     * group (proposal) can differ, so read access to status never implies write
     * access to proposals. Both names share one channel, so these bits are what
     * keeps a status reader from opening the proposal node. */
    uid_t euid = geteuid();
    gid_t egid = getegid();
    init_attr(&g.attr_proposal, cfg->proposal_mode,
              cfg->proposal_uid == (uid_t)-1 ? euid : cfg->proposal_uid,
              cfg->proposal_gid == (gid_t)-1 ? egid : cfg->proposal_gid);
    init_attr(&g.attr_status, cfg->status_mode,
              cfg->status_uid == (uid_t)-1 ? euid : cfg->status_uid,
              cfg->status_gid == (gid_t)-1 ? egid : cfg->status_gid);

    g.id_proposal = resmgr_attach(g.dpp, &rattr, g.path_proposal, _FTYPE_ANY, 0,
                                  &g.connect_funcs, &g.io_proposal, &g.attr_proposal);
    if (g.id_proposal == -1) goto fail;
    g.id_status = resmgr_attach(g.dpp, &rattr, g.path_status, _FTYPE_ANY, 0,
                                &g.connect_funcs, &g.io_status, &g.attr_status);
    if (g.id_status == -1) goto fail;
    g.pulse_code = pulse_attach(g.dpp, MSG_FLAG_ALLOC_PULSE, 0, on_stop_pulse, NULL);
    if (g.pulse_code == -1) goto fail;
    g.self_coid = message_connect(g.dpp, MSG_FLAG_SIDE_CHANNEL);
    if (g.self_coid == -1) goto fail;
    /* the context is sized for everything attached above, so allocate it last */
    if ((g.ctp = dispatch_context_alloc(g.dpp)) == NULL) goto fail;
    if (sem_init(&g.ready, 0, 0) == -1) goto fail;
    g.sem_ok = 1;

    /* Explicit scheduling: the thread never inherits the creator's policy/priority. */
    pthread_attr_t pa;
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = cfg->priority;
    if ((rc = pthread_attr_init(&pa)) != 0) { errno = rc; goto fail; }
    rc = pthread_attr_setinheritsched(&pa, PTHREAD_EXPLICIT_SCHED);
    if (rc == 0) rc = pthread_attr_setschedpolicy(&pa, cfg->sched_policy);
    if (rc == 0) rc = pthread_attr_setschedparam(&pa, &sp);
    if (rc == 0) {
        sigset_t all, old;
        sigfillset(&all);
        pthread_sigmask(SIG_SETMASK, &all, &old);   /* the new thread starts with all signals blocked */
        rc = pthread_create(&g.tid, &pa, dispatch_main, NULL);
        pthread_sigmask(SIG_SETMASK, &old, NULL);
    }
    pthread_attr_destroy(&pa);
    if (rc != 0) { errno = rc; goto fail; }
    g.thread_started = 1;
    while (sem_wait(&g.ready) == -1 && errno == EINTR) {}
    if (g.thread_err != 0) {
        (void)pthread_join(g.tid, NULL);
        g.thread_started = 0;
        errno = g.thread_err;
        goto fail;
    }
    g.running = 1;
    return 0;

fail:
    rc = errno != 0 ? errno : EIO;
    teardown();
    errno = rc;
    return -1;
}

void rg_resmgr_stop(void) {
    if (!g.running) return;
    /* 1. names first, while the dispatch thread still runs (a handler in progress finishes) */
    detach_names();
    /* 2. then the thread: the pulse wakes dispatch_block(), the loop sees stop_req */
    atomic_store(&g.stop_req, 1);
    if (g.thread_started) {
        if (MsgSendPulse(g.self_coid, g.cfg.priority, g.pulse_code, 0) == -1)
            (void)pthread_cancel(g.tid);   /* fallback: MsgReceive() is a cancellation point */
        (void)pthread_join(g.tid, NULL);
        g.thread_started = 0;
    }
    /* 3. the rest; dispatch_destroy() removes the channel, so queued senders get an error */
    teardown();
    g.running = 0;
}

void rg_resmgr_get_stats(rg_resmgr_stats_t *out) {
    if (out == NULL) return;
    memset(out, 0, sizeof *out);
    out->opens = cget(C_OPENS);
    out->open_rejects = cget(C_OPEN_REJECTS);
    out->writes = cget(C_WRITES);
    out->decisions = cget(C_DECISIONS);
    out->einval = cget(C_EINVAL);
    out->bad_msg = cget(C_BAD_MSG);
    out->decide_errors = cget(C_DECIDE_ERRORS);
    out->reads = cget(C_READS);
    out->empty_reads = cget(C_EMPTY_READS);
    out->status_reads = cget(C_STATUS_READS);
    out->loop_errno = (uint32_t)atomic_load(&g.loop_err);
    /* written by the dispatch thread before it posted `ready` (start waits for that) */
    out->thread_runmask = g.eff_runmask;
    out->runmask_rb_errno = (uint32_t)g.runmask_rb_errno;
}
