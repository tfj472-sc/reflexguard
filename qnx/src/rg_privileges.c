/*
 * ReflexGuard privilege helpers — see rg_privileges.h for the design.
 *
 * QNX facts this file relies on (QNX 8.0 docs, procmgr_ability() entry):
 *   - procmgr_ability(pid, ability, ...) returns EOK on success or an errno value
 *     (it does NOT return -1/errno). The list ends with PROCMGR_AID_EOL.
 *   - Each entry ORs an identifier, operations (PROCMGR_AOP_ALLOW/DENY/SUBRANGE/LOCK)
 *     and domains (PROCMGR_ADN_ROOT = euid 0, PROCMGR_ADN_NONROOT = euid != 0).
 *   - A SUBRANGE entry is followed by two uint64_t (lower, upper); ALLOW must still
 *     be set in that domain; subranges only accumulate, never shrink.
 *   - Operations ORed into PROCMGR_AID_EOL apply to all *unlocked* abilities that
 *     were not listed.
 *   - ALLOW of a privileged ability needs PROCMGR_AID_ABLE_PRIV (root has it).
 *   - The documented examples DENY|LOCK the ROOT domain of the calling process
 *     (pid 0) without any extra ability.
 */
#include "rg_privileges.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifdef __QNX__
#include <stdint.h>
#include <pwd.h>
#include <grp.h>
#include <sys/procmgr.h>
#endif

#define TAG "rg_privileges: "

void rg_priv_defaults(rg_priv_cfg_t *cfg) {
    memset(cfg, 0, sizeof *cfg);
    cfg->max_priority = 70;   /* main/supervisor FIFO 70, see docs/timing-design.md */
    cfg->need_hires_timer = 1;
    cfg->need_pathspace = 0;  /* opt-in, for a resmgr_attach() after the drop; no caller needs it */
    cfg->deny_spawn = 1;
    cfg->drop_to_user = 0;
}

#ifdef __QNX__

static int parse_ulong(const char *s, unsigned long *out) {
    char *end = NULL;
    errno = 0;
    unsigned long v = strtoul(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0') return -1;
    *out = v;
    return 0;
}

int rg_priv_parse_user(const char *spec, rg_priv_cfg_t *cfg) {
    if (spec == NULL || *spec == '\0') {
        fprintf(stderr, TAG "empty user spec (expected uid:gid or user name)\n");
        return -1;
    }
    const char *colon = strchr(spec, ':');
    if (colon != NULL) {
        char ubuf[32];
        size_t n = (size_t)(colon - spec);
        unsigned long u, g;
        if (n == 0 || n >= sizeof ubuf) {
            fprintf(stderr, TAG "bad uid in '%s'\n", spec);
            return -1;
        }
        memcpy(ubuf, spec, n);
        ubuf[n] = '\0';
        if (parse_ulong(ubuf, &u) != 0 || parse_ulong(colon + 1, &g) != 0) {
            fprintf(stderr, TAG "'%s' is not numeric uid:gid\n", spec);
            return -1;
        }
        cfg->uid = (uid_t)u;
        cfg->gid = (gid_t)g;
    } else {
        struct passwd *pw = getpwnam(spec);
        if (pw == NULL) {
            fprintf(stderr, TAG "unknown user '%s' (not in /etc/passwd)\n", spec);
            return -1;
        }
        cfg->uid = pw->pw_uid;
        cfg->gid = pw->pw_gid;
    }
    if (cfg->uid == 0 || cfg->gid == 0) {
        fprintf(stderr, TAG "refusing to run as uid/gid 0 ('%s')\n", spec);
        return -1;
    }
    cfg->drop_to_user = 1;
    return 0;
}

static int check(int rc, const char *what) {
    if (rc != EOK) {
        fprintf(stderr, TAG "procmgr_ability(%s) failed: %s (%d)\n", what, strerror(rc), rc);
        return -1;
    }
    return 0;
}

/* Phase 1 (as root): give the NONROOT domain exactly what the daemon needs, and lock it. */
static int grant_needed_nonroot(const rg_priv_cfg_t *cfg) {
    if (cfg->max_priority > 0) {
        /* ALLOW and SUBRANGE as separate entries, as in the documented examples. */
        if (check(procmgr_ability(0,
                      PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_PRIORITY,
                      PROCMGR_ADN_NONROOT | PROCMGR_AOP_SUBRANGE | PROCMGR_AOP_LOCK | PROCMGR_AID_PRIORITY,
                      (uint64_t)1, (uint64_t)cfg->max_priority,
                      PROCMGR_AID_EOL),
                  "PRIORITY 1..max") != 0)
            return -1;
    }
    if (cfg->need_hires_timer) {
        if (check(procmgr_ability(0,
                      PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AOP_LOCK | PROCMGR_AID_HIGH_RESOLUTION_TIMER,
                      PROCMGR_AID_EOL),
                  "HIGH_RESOLUTION_TIMER") != 0)
            return -1;
    }
    if (cfg->need_pathspace) {
        if (check(procmgr_ability(0,
                      PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AOP_LOCK | PROCMGR_AID_PATHSPACE,
                      PROCMGR_AID_EOL),
                  "PATHSPACE") != 0)
            return -1;
    }
    return 0;
}

/* Phase 2 (as root): become cfg->uid/cfg->gid permanently. */
static int switch_user(const rg_priv_cfg_t *cfg) {
    gid_t gid = cfg->gid;
    if (setgroups(1, &gid) != 0) {
        fprintf(stderr, TAG "setgroups(%u) failed: %s\n", (unsigned)gid, strerror(errno));
        return -1;
    }
    if (setgid(cfg->gid) != 0) {
        fprintf(stderr, TAG "setgid(%u) failed: %s\n", (unsigned)cfg->gid, strerror(errno));
        return -1;
    }
    if (setuid(cfg->uid) != 0) {
        fprintf(stderr, TAG "setuid(%u) failed: %s\n", (unsigned)cfg->uid, strerror(errno));
        return -1;
    }
    if (getuid() != cfg->uid || geteuid() != cfg->uid || getgid() != cfg->gid || getegid() != cfg->gid) {
        fprintf(stderr, TAG "credentials did not change as requested (uid=%u euid=%u gid=%u egid=%u)\n",
                (unsigned)getuid(), (unsigned)geteuid(), (unsigned)getgid(), (unsigned)getegid());
        return -1;
    }
    return 0;
}

/* Phase 3: deny + lock what could be used to climb back or to act outside our role. */
static int lock_down(const rg_priv_cfg_t *cfg) {
    int rc = procmgr_ability(0,
                PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SETUID,
                PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SETGID,
                PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SPAWN_SETUID,
                PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SPAWN_SETGID,
                PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_ABLE_PRIV,
                /* Every remaining unlocked ROOT-domain ability: deny + lock (documented example). */
                PROCMGR_ADN_ROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_EOL);
    if (check(rc, "deny+lock setuid/setgid/spawn_setuid/spawn_setgid/able_priv, ROOT domain") != 0)
        return -1;

#ifndef RG_PRIV_NO_SPAWN_DENY
    /* rg_guardd never starts children. Constant names follow the "spawn"/"fork" rows of
     * the 8.0 Abilities Reference; build with -DRG_PRIV_NO_SPAWN_DENY if qcc rejects them. */
    if (cfg->deny_spawn) {
        rc = procmgr_ability(0,
                PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SPAWN,
                PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_FORK,
                PROCMGR_AID_EOL);
        if (check(rc, "deny+lock spawn/fork") != 0) return -1;
    }
#else
    (void)cfg;
#endif
    /* NOTE: we deliberately do NOT OR DENY into PROCMGR_AID_EOL for the NONROOT domain:
     * that would also remove the unprivileged defaults the daemon needs (e.g. connecting
     * to io-sock for sockets, creating its resmgr channel, mapping memory). */
    return 0;
}

int rg_priv_drop(const rg_priv_cfg_t *cfg) {
    if (cfg == NULL) return -1;
    if (cfg->max_priority < 0 || cfg->max_priority > 255) {
        fprintf(stderr, TAG "max_priority %d out of range 0..255\n", cfg->max_priority);
        return -1;
    }

    if (geteuid() == 0) {
        /* Mode A: started as root (no security policy). */
        if (!cfg->drop_to_user) {
            fprintf(stderr, TAG "running as root but no target user given; refusing to keep root "
                            "(pass uid:gid or a user name)\n");
            return -1;
        }
        if (grant_needed_nonroot(cfg) != 0) {
            fprintf(stderr, TAG "could not grant needed abilities to the non-root domain\n");
            return -1;
        }
        if (switch_user(cfg) != 0) return -1;
        if (lock_down(cfg) != 0) return -1;
        /* Paranoia: regaining root must be impossible now. */
        if (setuid(0) == 0 || geteuid() == 0) {
            fprintf(stderr, TAG "FATAL: process could regain uid 0 after drop\n");
            return -1;
        }
        return 0;
    }

    /* Mode B: started non-root, abilities come from the security policy type. */
    if (cfg->drop_to_user && (getuid() != cfg->uid || getgid() != cfg->gid)) {
        fprintf(stderr, TAG "already non-root (uid=%u gid=%u) and cannot switch to %u:%u; "
                        "set <SLM:user> to the target user instead\n",
                (unsigned)getuid(), (unsigned)getgid(), (unsigned)cfg->uid, (unsigned)cfg->gid);
        return -1;
    }
    if (lock_down(cfg) != 0) {
        /* Abilities assigned by a policy are normally locked already (unless the policy
         * says "unlock"), so EPERM here is expected and not fatal. */
        fprintf(stderr, TAG "warning: final lock pass incomplete; relying on the security policy\n");
    }
    return 0;
}

void rg_priv_report(void) {
    fprintf(stderr, TAG "uid=%u euid=%u gid=%u egid=%u\n",
            (unsigned)getuid(), (unsigned)geteuid(), (unsigned)getgid(), (unsigned)getegid());
}

#else /* !__QNX__ : host stubs so the daemon sources can be syntax-checked off-target */

int rg_priv_parse_user(const char *spec, rg_priv_cfg_t *cfg) {
    (void)spec;
    cfg->drop_to_user = 0;
    return 0;
}

int rg_priv_drop(const rg_priv_cfg_t *cfg) {
    (void)cfg;
    fprintf(stderr, TAG "not QNX: abilities/privilege drop skipped (stub)\n");
    return 0;
}

void rg_priv_report(void) {
    fprintf(stderr, TAG "uid=%u euid=%u (host stub)\n", (unsigned)getuid(), (unsigned)geteuid());
}

#endif
