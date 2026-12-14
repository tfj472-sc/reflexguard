/* PV: the exact (non-float-bound) safety properties hold for EVERY config that
 * passes rg_config_validate(), not only for the demo config (finding F2).
 * Config, proposal and observation are all nondeterministic (any binary32 value,
 * any n_zones/n_keepout), constrained only by rg_config_validate(&c) == 0.
 *   PV2  range invalid / NaN / inf / < 0, or robot position non-finite -> STOP, zero
 *   PV3  source >= 2 (scene_text, unknown, out-of-range byte)          -> zero
 *   PV4  age_us > proposal_max_age_ms * 1000                           -> zero, REJECT or STOP
 *   PV5  bad magic or crc_ok == 0                                      -> zero, REJECT or STOP
 *   PVz  range below every zone threshold, or in a 0-speed zone        -> STOP, zero
 *   PVf  applied vx, vy, wz are finite
 *   PVk  robot (finite) inside a keep-out box                          -> zero */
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
    __CPROVER_assume(rg_config_validate(&c) == 0);

    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
    rg_decision_t d; memset(&d, 0xA5, sizeof d);
    rg_decide(&c, &p, &o, &d);

    int sensor_bad = !o.range_valid || !isfinite(o.range_m) || o.range_m < 0.0f ||
                     !isfinite(o.robot_x_m) || !isfinite(o.robot_y_m);
    if (sensor_bad) {
        __CPROVER_assert(d.decision == RG_STOP && d.reason == RG_R_SENSOR_INVALID, "PV2: invalid sensor -> STOP/SENSOR_INVALID");
        __CPROVER_assert(applied_is_zero(&d), "PV2: zero");
    }
    if (p.source >= 2) __CPROVER_assert(applied_is_zero(&d), "PV3: untrusted source -> zero");
    if (o.age_us > c.proposal_max_age_ms * 1000u) {
        __CPROVER_assert(applied_is_zero(&d), "PV4: stale -> zero");
        __CPROVER_assert(d.decision == RG_REJECT || d.decision == RG_STOP, "PV4: stale -> REJECT or STOP");
    }
    if (p.magic != RG_PROPOSAL_MAGIC || !p.crc_ok) {
        __CPROVER_assert(applied_is_zero(&d), "PV5: bad magic/CRC -> zero");
        __CPROVER_assert(d.decision == RG_REJECT || d.decision == RG_STOP, "PV5: bad magic/CRC -> REJECT or STOP");
    }
    if (!sensor_bad) {
        int zi = -1;
        for (int i = 0; i < c.n_zones && i < RG_MAX_ZONES; i++) if (zi < 0 && o.range_m >= c.zones[i].min_distance_m) zi = i;
        if (zi < 0 || c.zones[zi].max_speed_mps == 0.0f) {
            __CPROVER_assert(d.decision == RG_STOP && d.reason == RG_R_ZONE_LIMIT, "PVz: stop zone -> STOP/ZONE_LIMIT");
            __CPROVER_assert(applied_is_zero(&d), "PVz: zero");
        }
        int inside = 0;
        for (int i = 0; i < c.n_keepout && i < RG_MAX_KEEPOUT; i++)
            if (o.robot_x_m >= c.keepout[i].x_min && o.robot_x_m <= c.keepout[i].x_max &&
                o.robot_y_m >= c.keepout[i].y_min && o.robot_y_m <= c.keepout[i].y_max) inside = 1;
        if (inside) __CPROVER_assert(applied_is_zero(&d), "PVk: robot in keep-out -> zero");
    }
    __CPROVER_assert(isfinite(d.vx) && isfinite(d.vy) && isfinite(d.wz), "PVf: applied velocity finite");
    return 0;
}
