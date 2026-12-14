/* P1: for all proposals and observations under the demo config, the applied
 * linear speed |(vx,vy)| never exceeds min(zone(range), source cap, robot max),
 * up to a relative float epsilon of 1e-5 (covers sqrtf/div/mul rounding).
 * Checked on squares: speed^2 <= bound^2 * (1 + 1e-5)^2.
 * P1b: angular rate is never amplified or sign-flipped by the monitor. */
#include "rg_proof_common.h"
int main(void) {
    rg_config_t c; rg_config_demo(&c);
    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
#ifdef P1_CASE
    /* Exhaustive case split on the limit the demo config yields, so every run
     * sees a constant bound. C1-C4: valid finite range in a moving zone and a
     * trusted source; C5: everything else (bound 0). C1..C5 cover all inputs. */
    int moving_zone = o.range_valid && isfinite(o.range_m) && o.range_m >= 0.6f && p.source <= RG_SRC_PLANNER;
#if P1_CASE == 1
    __CPROVER_assume(moving_zone && o.range_m >= 2.5f && p.source == RG_SRC_OPERATOR);            /* lim 1.5 */
#elif P1_CASE == 2
    __CPROVER_assume(moving_zone && o.range_m >= 2.5f && p.source == RG_SRC_PLANNER);             /* lim 1.0 */
#elif P1_CASE == 3
    __CPROVER_assume(moving_zone && o.range_m >= 1.2f && o.range_m < 2.5f);                       /* lim 0.5 */
#elif P1_CASE == 4
    __CPROVER_assume(moving_zone && o.range_m < 1.2f);                                            /* lim 0.25 */
#else
    __CPROVER_assume(!moving_zone);                                                               /* lim 0 */
#endif
#endif
    rg_decision_t d; memset(&d, 0, sizeof d);
    rg_decide(&c, &p, &o, &d);

    /* applied components are never NaN/inf */
    __CPROVER_assert(isfinite(d.vx) && isfinite(d.vy) && isfinite(d.wz), "P1a: applied velocity is finite");

    double bound = dmin(dmin(spec_zone_limit(o.range_m), spec_source_limit(p.source)), SPEC_ROBOT_MAX);
    double eps = 1.0 + 1e-5;
    __CPROVER_assert(applied_speed_sq(&d) <= bound * bound * eps * eps,
                     "P1: applied speed <= min(zone, source, robot max) (rel. eps 1e-5)");
    /* P1b: angular-rate sanity. The monitor never adds or flips rotation:
     * ACCEPT passes wz through; CLAMP scales it by k in [0,1]; every other
     * decision zeroes it. (The demo spec has no absolute |wz| cap; see docs.) */
    double wq = p.wz, wa = d.wz;
    if (d.decision == RG_ACCEPT) __CPROVER_assert(d.wz == p.wz, "P1b: ACCEPT keeps wz");
    else if (d.decision == RG_CLAMP) __CPROVER_assert(wa * wa <= wq * wq && wa * wq >= 0.0, "P1b: CLAMP scales wz by k in [0,1]");
    else __CPROVER_assert(d.wz == 0.0f, "P1b: REJECT/STOP zero wz");
    return 0;
}
