/* P2: if the range sensor is flagged invalid, or range is NaN, +-inf or
 * negative, the decision is STOP with zero vx, vy, wz (whatever the proposal). */
#include "rg_proof_common.h"
int main(void) {
    rg_config_t c; rg_config_demo(&c);
    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
    rg_decision_t d; memset(&d, 0xA5, sizeof d);
    rg_decide(&c, &p, &o, &d);
    int bad = !o.range_valid || isnan(o.range_m) || isinf(o.range_m) || o.range_m < 0.0f;
    if (bad) {
        __CPROVER_assert(d.decision == RG_STOP, "P2: invalid range -> STOP");
        __CPROVER_assert(applied_is_zero(&d), "P2: invalid range -> zero velocity");
        __CPROVER_assert(d.reason == RG_R_SENSOR_INVALID, "P2: invalid range -> reason SENSOR_INVALID");
    }
    return 0;
}
