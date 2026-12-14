/*
 * ReflexGuard privilege helpers for QNX 8.0.
 *
 * Goal: rg_guardd keeps exactly the procnto abilities it needs, and nothing else:
 *   - PROCMGR_AID_PRIORITY              (SCHED_FIFO priorities above the unprivileged
 *                                        maximum, usually 63; we need up to 70)
 *   - PROCMGR_AID_HIGH_RESOLUTION_TIMER (timer tolerance below the clock period)
 * then switches to an unprivileged uid/gid and locks everything.
 * In mode A below, PROCMGR_AID_PATHSPACE is kept only when a caller sets need_pathspace, for a
 * resmgr_attach() after the drop. No caller does: rg_guardd attaches no path,
 * and rg_gate attaches /dev/rg_motor as root, before its drop. In mode B the policy decides:
 * reflexguard.policy still gives pathspace to rg_guardd_t, for the planned /dev/reflexguard intake.
 *
 * Two deployment modes are supported (see docs/qnx-integration.md):
 *
 *   A. No security policy (QSTI default, mkqnximage --secpol=no):
 *      SLM starts rg_guardd as root. rg_priv_drop() grants the needed abilities to
 *      the NONROOT domain and locks them, switches to cfg->uid/cfg->gid, then denies
 *      and locks setuid/setgid/able_priv (+ optionally spawn/fork) for non-root and
 *      denies+locks every remaining ROOT-domain ability.
 *
 *   B. Security policy (mkqnximage --secpol=secure):
 *      SLM starts rg_guardd already non-root with <SLM:type>rg_guardd_t</SLM:type>;
 *      the abilities come from qnx/config/secpol/reflexguard.policy ("nonroot").
 *      rg_priv_drop() then only performs the final deny+lock pass (best effort,
 *      because policy-assigned abilities may already be locked).
 *
 * Built with qcc on QNX; on other hosts every function is a no-op stub so the file
 * passes `cc -std=c99 -fsyntax-only` on macOS/Linux.
 *
 * References (QNX 8.0):
 *   procmgr_ability():  https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/procmgr_ability.html
 *   Abilities table:    https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/abilities_reference.html
 */
#ifndef RG_PRIVILEGES_H
#define RG_PRIVILEGES_H
#include <sys/types.h>

typedef struct {
    int   max_priority;      /* highest priority any rg_guardd thread uses (e.g. 70); 0 = no PRIORITY ability */
    int   need_hires_timer;  /* 1 = keep PROCMGR_AID_HIGH_RESOLUTION_TIMER */
    int   need_pathspace;    /* 1 = keep PROCMGR_AID_PATHSPACE (only for a resmgr_attach() after the drop); default 0 */
    int   deny_spawn;        /* 1 = also deny+lock spawn/fork for the daemon (it never starts children) */
    int   drop_to_user;      /* 1 = switch to uid/gid below (mode A); ignored if already non-root */
    uid_t uid;               /* target user  (must be != 0) */
    gid_t gid;               /* target group (must be != 0) */
} rg_priv_cfg_t;

/* Fills cfg with the ReflexGuard defaults (prio 70, hires timer, no pathspace, deny spawn,
 * no user switch until rg_priv_parse_user() sets one). */
void rg_priv_defaults(rg_priv_cfg_t *cfg);

/* Parses "uid:gid" (numeric) or "name" (looked up in /etc/passwd, primary group).
 * On success sets cfg->uid/gid, cfg->drop_to_user = 1 and returns 0; returns -1 and
 * prints a message to stderr on error (including uid 0 / gid 0, which are refused). */
int rg_priv_parse_user(const char *spec, rg_priv_cfg_t *cfg);

/* Performs the whole sequence described above. Call it once, early in main(),
 * before any thread is created. Returns 0 on success, -1 on a fatal error (the
 * caller must then exit: running with unknown privileges is not acceptable).
 * All diagnostics go to stderr, prefixed with "rg_privileges:". */
int rg_priv_drop(const rg_priv_cfg_t *cfg);

/* One-line summary of the current credentials, e.g. for the startup log. */
void rg_priv_report(void);

#endif
