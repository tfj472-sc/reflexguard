/* P7: rg_decide terminates within a constant number of loop iterations for
 * ANY config (arbitrary n_zones / n_keepout, including negative or huge),
 * proposal and observation: the zone loop runs at most RG_MAX_ZONES (8)
 * times and the keep-out loop at most RG_MAX_KEEPOUT (8) times, so
 * --unwind 9 --unwinding-assertions succeeds (and --unwind 8 must fail,
 * showing the bound is tight and the loops are real). Neither bound depends
 * on proposal or observation data. Also checked: memory safety for arbitrary
 * config (source index stays in range), decision/reason codes in range. */
#include "rg_proof_common.h"
int main(void) {
    rg_config_t c;
    c.robot_max_speed_mps = any_float(); c.proposal_max_age_ms = nondet_u32();
    c.lying_cert_margin_m = any_float();
    c.n_zones = nondet_int(); c.n_keepout = nondet_int();
    for (int i = 0; i < RG_MAX_ZONES; i++) { c.zones[i].min_distance_m = any_float(); c.zones[i].max_speed_mps = any_float(); }
    for (int i = 0; i < RG_MAX_KEEPOUT; i++) {
        c.keepout[i].x_min = any_float(); c.keepout[i].x_max = any_float();
        c.keepout[i].y_min = any_float(); c.keepout[i].y_max = any_float();
    }
    for (int i = 0; i < RG_N_SOURCES; i++) c.source_max_speed[i] = any_float();
    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
    rg_decision_t d;
    rg_decide(&c, &p, &o, &d);
    __CPROVER_assert(d.decision <= RG_STOP, "P7: decision code in range");
    __CPROVER_assert(d.reason <= RG_R_DEADLINE, "P7: reason code in range");
    __CPROVER_assert(d.seq == p.seq, "P7: seq echoed");
    return 0;
}
