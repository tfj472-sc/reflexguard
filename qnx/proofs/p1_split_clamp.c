/* P1 of p1_speed_bound.c, split in two by whether rg_decide clamps.
 *
 *   cbmc p1_split_clamp.c ../src/rg_monitor.c -I../src --unwind 9 --unwinding-assertions \
 *        -DP1_CASE=n -DSPLIT_CLAMP=0|1 --property main.assertion.2 --sat-solver cadical
 *
 * This file compiles p1_speed_bound.c unchanged (it is #included below). The only difference
 * is that its call to rg_decide goes through rg_decide_split, which calls rg_decide and then
 * assumes d.decision == RG_CLAMP (SPLIT_CLAMP=1) or d.decision != RG_CLAMP (SPLIT_CLAMP=0).
 *
 * Soundness: an assumption only removes executions. For one P1_CASE, the run with
 * SPLIT_CLAMP=1 keeps the executions of p1_speed_bound.c that end in CLAMP and the run with
 * SPLIT_CLAMP=0 keeps all the others, so together they keep every execution of
 * p1_speed_bound.c with that P1_CASE. A property that holds in both runs holds in
 * p1_speed_bound.c for that case. The assertions are those of p1_speed_bound.c with the same
 * names (main.assertion.2 is P1), because the assumption is in a function other than main.
 * Each run alone proves P1 only on its half: SPLIT_CLAMP=0 covers ACCEPT, REJECT and STOP.
 */
#include "rg_proof_common.h"
#ifndef SPLIT_CLAMP
#error "set -DSPLIT_CLAMP=1 (CLAMP only) or -DSPLIT_CLAMP=0 (every other decision)"
#endif

static void rg_decide_split(const rg_config_t *c, const rg_proposal_t *p, const rg_observation_t *o,
                            rg_decision_t *d) {
    rg_decide(c, p, o, d);
#if SPLIT_CLAMP
    __CPROVER_assume(d->decision == RG_CLAMP);
#else
    __CPROVER_assume(d->decision != RG_CLAMP);
#endif
}

#define rg_decide rg_decide_split
#include "p1_speed_bound.c"
