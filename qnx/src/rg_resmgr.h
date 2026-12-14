/*
 * ReflexGuard QNX-native intake: a small resource manager that publishes
 *
 *   <prefix>/proposal   write exactly 64 bytes (one proposal, wire format of
 *                       rg_monitor.h), then read the 48-byte decision for it
 *   <prefix>/status     read a text snapshot of counters (works with `cat`)
 *
 * <prefix> defaults to /dev/reflexguard. The module owns one dispatch thread
 * with explicit scheduling attributes. The proposal handler runs the caller's
 * decide callback inside the write() message handler; the next read() on the
 * same file descriptor returns that decision. That is two short message round
 * trips (write, then read), with no socket and no polling.
 *
 * QNX 8.0 only (iofunc/dispatch API). The header itself has no QNX resmgr
 * types, so it can be included by any translation unit.
 * Status: selftest run on the QNX 8.0 QEMU target on 2026-11-30 (plain and with a
 * runmask; see docs/resmgr-intake.md); not yet hooked into rg_guardd.
 */
#ifndef RG_RESMGR_H
#define RG_RESMGR_H
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

#define RG_RESMGR_PROPOSAL_SIZE 64
#define RG_RESMGR_DECISION_SIZE 48
#define RG_RESMGR_DEFAULT_PREFIX "/dev/reflexguard"
#define RG_RESMGR_PREFIX_MAX 200   /* longest accepted prefix (bytes, without NUL) */
#define RG_RESMGR_MAX_OCB 16       /* static pool: at most this many open()s at once */
#define RG_RESMGR_STATUS_MAX 1024  /* bytes of status text per open (snapshot) */

/*
 * Called in the dispatch thread for every 64-byte write to <prefix>/proposal.
 * Must be bounded and non-blocking. Fill out[] and return 0; any other return
 * fails the write (a positive value is used as the errno, otherwise EIO) and no
 * decision is stored for that write.
 */
typedef int (*rg_resmgr_decide_fn)(const uint8_t in[RG_RESMGR_PROPOSAL_SIZE], size_t n,
                                   uint8_t out[RG_RESMGR_DECISION_SIZE], void *ctx);

/*
 * Called in the dispatch thread when a reader of <prefix>/status starts at
 * offset 0. Write at most len bytes of text into buf (snprintf style) and return
 * the length; values >= len are clamped (truncated text), < 0 adds nothing.
 */
typedef int (*rg_resmgr_stats_fn)(char *buf, size_t len, void *ctx);

/*
 * Each node has its own owner, group and mode. Give the status node the
 * readers' group and the proposal node the proposers' group, so that being
 * allowed to read status never implies being allowed to write proposals.
 * Both names share one channel, so only these bits (checked at open()) keep a
 * status reader away from the proposal node (docs/resmgr-intake.md, Permissions).
 */
typedef struct {
    const char *prefix;          /* NULL = RG_RESMGR_DEFAULT_PREFIX; absolute, <= RG_RESMGR_PREFIX_MAX */
    rg_resmgr_decide_fn decide;  /* required */
    rg_resmgr_stats_fn stats;    /* optional (NULL: only the module's own counters) */
    void *ctx;                   /* passed to both callbacks */
    mode_t proposal_mode;        /* permission bits of <prefix>/proposal (default 0660) */
    uid_t proposal_uid;          /* owner of <prefix>/proposal; (uid_t)-1 = this process's euid */
    gid_t proposal_gid;          /* group of <prefix>/proposal (the proposers); (gid_t)-1 = egid */
    mode_t status_mode;          /* permission bits of <prefix>/status (default 0440) */
    uid_t status_uid;            /* owner of <prefix>/status; (uid_t)-1 = this process's euid */
    gid_t status_gid;            /* group of <prefix>/status (the readers); (gid_t)-1 = egid */
    int sched_policy;            /* dispatch thread policy: SCHED_FIFO (default) or SCHED_RR */
    int priority;                /* dispatch thread base priority, set explicitly (default 10) */
    unsigned runmask;            /* 0 = leave the runmask alone; else CPU bit mask for the thread
                                    (the thread reads it back: rg_resmgr_stats_t.thread_runmask).
                                    If the ThreadCtl() call that sets it fails, rg_resmgr_start()
                                    fails with that call's errno. Our configuration: one CPU that
                                    is neither CPU 0 nor the control loop's CPU, e.g. 0x2 (CPU 1)
                                    on the 6-CPU target (docs/resmgr-intake.md). */
} rg_resmgr_cfg_t;

typedef struct {
    uint32_t opens;          /* OCBs handed out */
    uint32_t open_rejects;   /* open()s refused because the OCB pool was full */
    uint32_t writes;         /* write messages on <prefix>/proposal */
    uint32_t decisions;      /* writes that ran decide() successfully */
    uint32_t einval;         /* writes refused for their size (not 64 bytes) */
    uint32_t bad_msg;        /* writes whose message carried fewer bytes than announced */
    uint32_t decide_errors;  /* decide() returned non-zero */
    uint32_t reads;          /* read messages on <prefix>/proposal */
    uint32_t empty_reads;    /* of those, reads with no pending decision (0 bytes) */
    uint32_t status_reads;   /* read messages on <prefix>/status */
    uint32_t loop_errno;     /* 0 while the dispatch loop runs; errno if it ended on an error */
    uint32_t thread_runmask; /* dispatch thread's runmask, read back by that thread at its start
                                (ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET) with 0 = query only);
                                0 if the read-back failed. Compare with cfg.runmask. */
    uint32_t runmask_rb_errno; /* errno of a failed read-back, else 0 */
} rg_resmgr_stats_t;

/* Defaults listed above; decide stays NULL and must be set by the caller. */
void rg_resmgr_cfg_default(rg_resmgr_cfg_t *cfg);

/*
 * Attaches <prefix>/proposal and <prefix>/status and starts the dispatch thread.
 * Needs PROCMGR_AID_PATHSPACE (root, or rg_privileges.c with need_pathspace = 1). Returns 0, or
 * -1 with errno set (EINVAL bad cfg, EBUSY already running, or the failing call's
 * errno); on failure nothing stays attached. One instance per process.
 */
int rg_resmgr_start(const rg_resmgr_cfg_t *cfg);

/*
 * Detaches both names, then stops and joins the dispatch thread, then destroys
 * the channel. Safe when not running.
 * The owner must also call it when rg_resmgr_get_stats() reports loop_errno != 0:
 * the dispatch loop has then ended and has already detached both names (new
 * open()s fail at once), but clients that still hold a node open would stay
 * blocked until this call destroys the channel and their sends fail.
 */
void rg_resmgr_stop(void);

/* Snapshot of the module counters (relaxed atomics; callable from any thread). */
void rg_resmgr_get_stats(rg_resmgr_stats_t *out);

#endif
