/* P8 (finding F1): the applied yaw rate never exceeds the robot's yaw-rate cap
 * (demo config: 1.5 rad/s, spec system.robot_max_yaw_rate_radps), for any proposal and
 * observation; and a clamp never flips the direction of rotation. Relative tolerance
 * 1e-5 for the rounding of k = wmax/|wz| and wz*k, as in P1. */
#include "rg_proof_common.h"
int main(void) {
    rg_config_t c; rg_config_demo(&c);
    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
    rg_decision_t d; memset(&d, 0xA5, sizeof d);
    rg_decide(&c, &p, &o, &d);
    double w = (double)d.wz, cap = 1.5 * (1.0 + 1e-5);
    __CPROVER_assert(w * w <= cap * cap, "P8: |applied wz| <= yaw cap");
    if (d.wz != 0.0f) __CPROVER_assert((double)d.wz * (double)p.wz > 0.0, "P8: rotation direction kept");
    return 0;
}
