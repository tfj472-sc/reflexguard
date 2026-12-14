/* P2b (bug B2 regression): if the robot position in the observation is NaN or
 * +-inf, the decision is STOP/SENSOR_INVALID with zero vx, vy, wz (a non-finite
 * position must never silently switch off the robot-in-keep-out geofence).
 * P2c: if the robot position is finite and inside a keep-out box, a moving
 * command never gets nonzero velocity. */
#include "rg_proof_common.h"
int main(void) {
    rg_config_t c; rg_config_demo(&c);
    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
    rg_decision_t d; memset(&d, 0xA5, sizeof d);
    rg_decide(&c, &p, &o, &d);
    int bad_pos = !isfinite(o.robot_x_m) || !isfinite(o.robot_y_m);
    if (bad_pos) {
        __CPROVER_assert(d.decision == RG_STOP, "P2b: non-finite robot position -> STOP");
        __CPROVER_assert(d.reason == RG_R_SENSOR_INVALID, "P2b: reason SENSOR_INVALID");
        __CPROVER_assert(applied_is_zero(&d), "P2b: zero velocity");
    }
    int inside = 0;
    for (int i = 0; i < c.n_keepout && i < RG_MAX_KEEPOUT; i++)
        if (o.robot_x_m >= c.keepout[i].x_min && o.robot_x_m <= c.keepout[i].x_max &&
            o.robot_y_m >= c.keepout[i].y_min && o.robot_y_m <= c.keepout[i].y_max) inside = 1;
    if (inside)
        __CPROVER_assert(applied_is_zero(&d), "P2c: robot inside keep-out -> zero velocity");
    return 0;
}
