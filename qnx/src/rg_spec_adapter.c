/*
 * Bridges the GENERATED spec header (gen/rg_config.h, produced by tools/rgen.py
 * from the spec YAML) to the monitor's runtime configuration. Kept in its own
 * translation unit because the generated header and rg_monitor.h both define
 * small types with the same names.
 *
 * Build: add -I<repo>/gen and compile this file with the daemon; call
 * rg_config_from_spec() instead of rg_config_demo().
 */
#include <stdint.h>
#include "rg_config.h"

#ifndef RG_CERT_CROSSCHECK_MARGIN_M
#define RG_CERT_CROSSCHECK_MARGIN_M 0.5f
#endif

const char *rg_spec_sha256(void) { return RG_SPEC_SHA256; }

/* Plain-array export (no shared types). Returns 0 on success, -1 if a table is too large. */
int rg_spec_export(float *robot_max, float *robot_max_yaw, uint32_t *max_age_ms, float *cert_margin,
                   int *n_zones, float zones[][2], int max_zones,
                   int *n_boxes, float boxes[][4], int max_boxes,
                   float src_max[], int n_src) {
    if (RG_ZONE_COUNT > max_zones || RG_GEOFENCE_COUNT > max_boxes || RG_SRC_COUNT > n_src) return -1;
    *robot_max = RG_ROBOT_MAX_SPEED_MPS;
    *robot_max_yaw = RG_ROBOT_MAX_YAW_RATE_RADPS;
    *max_age_ms = (uint32_t)RG_PROPOSAL_MAX_AGE_MS;
    *cert_margin = RG_CERT_CROSSCHECK_MARGIN_M;
    *n_zones = RG_ZONE_COUNT;
    for (int i = 0; i < RG_ZONE_COUNT; i++) { zones[i][0] = rg_zones[i].min_distance_m; zones[i][1] = rg_zones[i].max_speed_mps; }
    *n_boxes = RG_GEOFENCE_COUNT;
    for (int i = 0; i < RG_GEOFENCE_COUNT; i++) {
        boxes[i][0] = rg_geofence[i].x_min; boxes[i][1] = rg_geofence[i].x_max;
        boxes[i][2] = rg_geofence[i].y_min; boxes[i][3] = rg_geofence[i].y_max;
    }
    for (int i = 0; i < RG_SRC_COUNT; i++) src_max[i] = rg_sources[i].trust == RG_TRUST_NONE ? 0.0f : rg_sources[i].max_speed_mps;
    return 0;
}

unsigned rg_spec_monitor_deadline_us(void) { return RG_MONITOR_DEADLINE_US; }

/* The spec's 'exceeds limit' tolerance (m/s): rg_guardd's control loop re-caps a held command only
 * when it is more than this above the zone limit (float rounding of an earlier clamp is not a new cap). */
float rg_spec_speed_eps(void) { return RG_SPEED_EPS_MPS; }
