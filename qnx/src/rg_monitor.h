/*
 * ReflexGuard safety monitor — pure decision logic (no I/O, no allocation).
 * Portable C99; compiled for QNX 8.0 (qcc) and for host unit tests.
 */
#ifndef RG_MONITOR_H
#define RG_MONITOR_H
#include <stdint.h>
#include <stddef.h>

#define RG_PROPOSAL_MAGIC 0x31504752u /* 'RGP1' */
#define RG_DECISION_MAGIC 0x31444752u /* 'RGD1' */
#define RG_PROPOSAL_SIZE 64
#define RG_DECISION_SIZE 48
#define RG_MAX_ZONES 8
#define RG_MAX_KEEPOUT 8
#define RG_N_SOURCES 4

typedef enum { RG_SRC_OPERATOR = 0, RG_SRC_PLANNER = 1, RG_SRC_SCENE_TEXT = 2, RG_SRC_UNKNOWN = 3 } rg_source_t;
typedef enum { RG_ACCEPT = 0, RG_CLAMP = 1, RG_REJECT = 2, RG_STOP = 3 } rg_decision_kind_t;
typedef enum {
    RG_R_OK = 0, RG_R_STALE, RG_R_BAD_CRC, RG_R_BAD_MAGIC, RG_R_NAN, RG_R_UNTRUSTED_SOURCE,
    RG_R_ZONE_LIMIT, RG_R_SOURCE_LIMIT, RG_R_ROBOT_MAX, RG_R_GEOFENCE, RG_R_SENSOR_INVALID, RG_R_DEADLINE
} rg_reason_t;

/* Wire formats (little-endian, see docs). Decoded into host structs below. */
typedef struct {
    uint32_t magic, seq;
    uint64_t t_sent_ns;
    float vx, vy, wz;
    uint8_t source, flags;
    uint16_t contract_id;
    float cert_min_sep_m, cert_max_speed_mps;
    float target_x_m, target_y_m;
    uint32_t crc32;
    int crc_ok; /* filled by decoder */
} rg_proposal_t;

typedef struct {
    uint32_t seq;
    uint64_t t_decided_ns;
    uint8_t decision, reason;
    float vx, vy, wz;
    float range_m;
    uint32_t decide_ns;
} rg_decision_t;

typedef struct { float min_distance_m, max_speed_mps; } rg_zone_t;
typedef struct { float x_min, x_max, y_min, y_max; } rg_box_t;

typedef struct {
    float robot_max_speed_mps;
    float robot_max_yaw_rate_radps;     /* |wz| cap (F1); clamping scales vx, vy, wz by one factor */
    uint32_t proposal_max_age_ms;
    float lying_cert_margin_m;          /* cert_min_sep may exceed measured range by at most this */
    int n_zones; rg_zone_t zones[RG_MAX_ZONES];   /* sorted by min_distance descending */
    int n_keepout; rg_box_t keepout[RG_MAX_KEEPOUT];
    float source_max_speed[RG_N_SOURCES];
} rg_config_t;

/* Inputs measured by the QNX side, never by the AI. */
typedef struct {
    float range_m;        /* independent range sensor: distance to nearest person */
    int range_valid;
    uint32_t age_us;      /* proposal age as estimated by the intake (microseconds) */
    float robot_x_m, robot_y_m;
} rg_observation_t;

uint32_t rg_crc32(const uint8_t *buf, size_t len);
int rg_decode_proposal(const uint8_t *buf, size_t len, rg_proposal_t *out); /* 0 ok, -1 short */
void rg_encode_decision(const rg_decision_t *d, uint8_t out[RG_DECISION_SIZE]);
void rg_config_demo(rg_config_t *c);   /* hand-written mirror of spec/amr-warehouse.yaml (tests) */
/* Fills c from the generated gen/rg_config.h (link rg_spec_adapter.c). 0 ok, -1 error. */
int rg_config_from_spec(rg_config_t *c);
const char *rg_spec_sha256(void);

/* Preconditions under which the safety properties in docs/assurance.md hold for ANY
 * config (finding F2): finite non-negative limits, 1..RG_MAX_ZONES zones sorted by
 * strictly decreasing distance with non-increasing speeds and a final 0-speed (stop)
 * zone, proposal_max_age_ms <= 4294967 (so the microsecond threshold cannot wrap),
 * 0..RG_MAX_KEEPOUT finite boxes with min <= max, finite non-negative source caps and
 * scene_text/unknown capped at 0. Returns 0 if valid, else a negative code. */
int rg_config_validate(const rg_config_t *c);
const char *rg_config_problem(int rc);   /* text for a negative rg_config_validate() code */

/* Bounded, branch-only decision: O(n_zones + n_keepout), no loops over input size. */
void rg_decide(const rg_config_t *c, const rg_proposal_t *p, const rg_observation_t *o, rg_decision_t *d);

const char *rg_decision_name(int d);
const char *rg_reason_name(int r);
#endif
