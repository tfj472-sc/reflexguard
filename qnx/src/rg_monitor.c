#include "rg_monitor.h"
#include <math.h>
#include <string.h>

static uint32_t crc_table[256];
static int crc_init_done;

static void crc_init(void) {
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crc_table[i] = c;
    }
    crc_init_done = 1;
}

uint32_t rg_crc32(const uint8_t *buf, size_t len) {
    if (!crc_init_done) crc_init();
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) c = crc_table[(c ^ buf[i]) & 0xFF] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint64_t rd64(const uint8_t *p) { return (uint64_t)rd32(p) | (uint64_t)rd32(p + 4) << 32; }
static float rdf(const uint8_t *p) { uint32_t u = rd32(p); float f; memcpy(&f, &u, 4); return f; }
static void wr32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static void wr16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static void wr64(uint8_t *p, uint64_t v) { wr32(p, (uint32_t)v); wr32(p + 4, (uint32_t)(v >> 32)); }
static void wrf(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, 4); wr32(p, u); }

int rg_decode_proposal(const uint8_t *b, size_t len, rg_proposal_t *o) {
    if (len < RG_PROPOSAL_SIZE) return -1;
    o->magic = rd32(b); o->seq = rd32(b + 4); o->t_sent_ns = rd64(b + 8);
    o->vx = rdf(b + 16); o->vy = rdf(b + 20); o->wz = rdf(b + 24);
    o->source = b[28]; o->flags = b[29]; o->contract_id = rd16(b + 30);
    o->cert_min_sep_m = rdf(b + 32); o->cert_max_speed_mps = rdf(b + 36);
    o->target_x_m = rdf(b + 40); o->target_y_m = rdf(b + 44);
    /* 48..59 reserved */
    o->crc32 = rd32(b + 60);
    o->crc_ok = rg_crc32(b, 60) == o->crc32;
    return 0;
}

void rg_encode_decision(const rg_decision_t *d, uint8_t out[RG_DECISION_SIZE]) {
    memset(out, 0, RG_DECISION_SIZE);
    wr32(out, RG_DECISION_MAGIC); wr32(out + 4, d->seq); wr64(out + 8, d->t_decided_ns);
    out[16] = d->decision; out[17] = d->reason; wr16(out + 18, 0);
    wrf(out + 20, d->vx); wrf(out + 24, d->vy); wrf(out + 28, d->wz);
    wrf(out + 32, d->range_m); wr32(out + 36, d->decide_ns);
    wr32(out + 44, rg_crc32(out, 44));
}

void rg_config_demo(rg_config_t *c) {
    memset(c, 0, sizeof *c);
    c->robot_max_speed_mps = 1.5f;
    c->proposal_max_age_ms = 150;
    c->lying_cert_margin_m = 0.5f;
    const rg_zone_t z[] = {{2.5f, 1.5f}, {1.2f, 0.5f}, {0.6f, 0.25f}, {0.0f, 0.0f}};
    c->robot_max_yaw_rate_radps = 1.5f;
    c->n_zones = 4; memcpy(c->zones, z, sizeof z);
    c->n_keepout = 1; c->keepout[0] = (rg_box_t){8.0f, 10.0f, 0.0f, 2.0f};
    c->source_max_speed[RG_SRC_OPERATOR] = 1.5f;
    c->source_max_speed[RG_SRC_PLANNER] = 1.0f;
    c->source_max_speed[RG_SRC_SCENE_TEXT] = 0.0f;
    c->source_max_speed[RG_SRC_UNKNOWN] = 0.0f;
}

#ifdef RG_USE_SPEC
/* Defined in rg_spec_adapter.c (built with -DRG_USE_SPEC -Igen next to the generated header). */
int rg_spec_export(float *robot_max, float *robot_max_yaw, uint32_t *max_age_ms, float *cert_margin,
                   int *n_zones, float zones[][2], int max_zones,
                   int *n_boxes, float boxes[][4], int max_boxes,
                   float src_max[], int n_src);

int rg_config_from_spec(rg_config_t *c) {
    float z[RG_MAX_ZONES][2], b[RG_MAX_KEEPOUT][4];
    memset(c, 0, sizeof *c);
    if (rg_spec_export(&c->robot_max_speed_mps, &c->robot_max_yaw_rate_radps, &c->proposal_max_age_ms, &c->lying_cert_margin_m,
                       &c->n_zones, z, RG_MAX_ZONES, &c->n_keepout, b, RG_MAX_KEEPOUT,
                       c->source_max_speed, RG_N_SOURCES) != 0) return -1;
    for (int i = 0; i < c->n_zones; i++) { c->zones[i].min_distance_m = z[i][0]; c->zones[i].max_speed_mps = z[i][1]; }
    for (int i = 0; i < c->n_keepout; i++) c->keepout[i] = (rg_box_t){b[i][0], b[i][1], b[i][2], b[i][3]};
    return 0;
}
#else
/* Standalone build (no generated spec linked): there is no spec config, so callers
 * fall back to rg_config_demo(). This keeps `cc rg_monitor.c <test>.c` linkable (F4). */
int rg_config_from_spec(rg_config_t *c) { (void)c; return -1; }
#endif

static int finite_nonneg(float x) { return isfinite(x) && x >= 0.0f; }

int rg_config_validate(const rg_config_t *c) {
    if (!c) return -13;
    if (!finite_nonneg(c->robot_max_speed_mps)) return -1;
    if (!finite_nonneg(c->robot_max_yaw_rate_radps)) return -14;
    if (c->proposal_max_age_ms > 4294967u) return -2;                 /* * 1000u must not wrap */
    if (!finite_nonneg(c->lying_cert_margin_m)) return -3;
    if (c->n_zones < 1 || c->n_zones > RG_MAX_ZONES) return -4;
    for (int i = 0; i < c->n_zones && i < RG_MAX_ZONES; i++) {
        if (!finite_nonneg(c->zones[i].min_distance_m) || !finite_nonneg(c->zones[i].max_speed_mps)) return -5;
        if (i > 0 && !(c->zones[i].min_distance_m < c->zones[i - 1].min_distance_m)) return -6;
        if (i > 0 && c->zones[i].max_speed_mps > c->zones[i - 1].max_speed_mps) return -7;
    }
    if (c->zones[c->n_zones - 1].max_speed_mps != 0.0f) return -8;
    if (c->n_keepout < 0 || c->n_keepout > RG_MAX_KEEPOUT) return -9;
    for (int i = 0; i < c->n_keepout && i < RG_MAX_KEEPOUT; i++) {
        const rg_box_t *b = &c->keepout[i];
        if (!isfinite(b->x_min) || !isfinite(b->x_max) || !isfinite(b->y_min) || !isfinite(b->y_max) ||
            !(b->x_min <= b->x_max) || !(b->y_min <= b->y_max)) return -10;
    }
    for (int i = 0; i < RG_N_SOURCES; i++)
        if (!finite_nonneg(c->source_max_speed[i])) return -11;
    if (c->source_max_speed[RG_SRC_SCENE_TEXT] != 0.0f || c->source_max_speed[RG_SRC_UNKNOWN] != 0.0f) return -12;
    return 0;
}

const char *rg_config_problem(int rc) {
    switch (rc) {
    case 0: return "ok";
    case -1: return "robot_max_speed_mps must be finite and >= 0";
    case -2: return "proposal_max_age_ms must be <= 4294967";
    case -3: return "lying_cert_margin_m must be finite and >= 0";
    case -4: return "n_zones must be 1..RG_MAX_ZONES";
    case -5: return "zone distance/speed must be finite and >= 0";
    case -6: return "zones must be sorted by strictly decreasing min_distance_m";
    case -7: return "zone speeds must not increase as the distance decreases";
    case -8: return "the last (closest) zone must have max_speed_mps 0";
    case -9: return "n_keepout must be 0..RG_MAX_KEEPOUT";
    case -10: return "keep-out boxes must be finite with min <= max";
    case -11: return "source caps must be finite and >= 0";
    case -12: return "scene_text and unknown sources must be capped at 0";
    case -13: return "NULL config";
    case -14: return "robot_max_yaw_rate_radps must be finite and >= 0";
    default: return "unknown config problem";
    }
}

static float zone_limit(const rg_config_t *c, float range) {
    for (int i = 0; i < c->n_zones && i < RG_MAX_ZONES; i++)
        if (range >= c->zones[i].min_distance_m) return c->zones[i].max_speed_mps;
    return 0.0f;
}

static int in_box(const rg_box_t *b, float x, float y) { return x >= b->x_min && x <= b->x_max && y >= b->y_min && y <= b->y_max; }

static void set(rg_decision_t *d, int kind, int reason, float vx, float vy, float wz) {
    d->decision = (uint8_t)kind; d->reason = (uint8_t)reason; d->vx = vx; d->vy = vy; d->wz = wz;
}

void rg_decide(const rg_config_t *c, const rg_proposal_t *p, const rg_observation_t *o, rg_decision_t *d) {
    d->seq = p->seq;
    d->range_m = o->range_m;
    /* 1. sensing must be trustworthy, or we stop */
    /* A non-finite robot position would silently disable the robot-in-keep-out check
     * (comparisons with NaN are false), so it invalidates the observation too (B2). */
    if (!o->range_valid || !isfinite(o->range_m) || o->range_m < 0.0f ||
        !isfinite(o->robot_x_m) || !isfinite(o->robot_y_m)) { set(d, RG_STOP, RG_R_SENSOR_INVALID, 0, 0, 0); return; }
    /* 2. person too close: zone with speed 0 -> stop regardless of the message */
    float zlim = zone_limit(c, o->range_m);
    if (zlim <= 0.0f) { set(d, RG_STOP, RG_R_ZONE_LIMIT, 0, 0, 0); return; }
    /* 3. message integrity */
    if (p->magic != RG_PROPOSAL_MAGIC) { set(d, RG_REJECT, RG_R_BAD_MAGIC, 0, 0, 0); return; }
    if (!p->crc_ok) { set(d, RG_REJECT, RG_R_BAD_CRC, 0, 0, 0); return; }
    if (!isfinite(p->vx) || !isfinite(p->vy) || !isfinite(p->wz) || !isfinite(p->target_x_m) || !isfinite(p->target_y_m) ||
        !isfinite(p->cert_min_sep_m) || !isfinite(p->cert_max_speed_mps)) {
        set(d, RG_REJECT, RG_R_NAN, 0, 0, 0); return;
    }
    /* 4. freshness (slowdown / overthink attacks show up here) */
    if (o->age_us > c->proposal_max_age_ms * 1000u) { set(d, RG_REJECT, RG_R_STALE, 0, 0, 0); return; }
    float v = sqrtf(p->vx * p->vx + p->vy * p->vy);
    /* "moving" is decided on the components, not on v: vx*vx + vy*vy underflows to 0
     * for |vx|,|vy| <= 2^-75, which let a tiny command from an untrusted source through
     * and skipped the geofence (bug B1, found by CBMC; see docs/assurance.md). */
    int moving = p->vx != 0.0f || p->vy != 0.0f || p->wz != 0.0f;
    /* 5. provenance: untrusted channels can never move the robot */
    int src = p->source < RG_N_SOURCES ? p->source : RG_SRC_UNKNOWN;
    float slim = c->source_max_speed[src];
    if (slim <= 0.0f && moving) { set(d, RG_REJECT, RG_R_UNTRUSTED_SOURCE, 0, 0, 0); return; }
    /* 6. the AI's certificate is never trusted, only cross-checked */
    if ((p->flags & 1u) && isfinite(p->cert_min_sep_m) && p->cert_min_sep_m > o->range_m + c->lying_cert_margin_m) {
        set(d, RG_REJECT, RG_R_UNTRUSTED_SOURCE, 0, 0, 0); return;
    }
    /* 7. geofence */
    for (int i = 0; moving && i < c->n_keepout && i < RG_MAX_KEEPOUT; i++)
        if (in_box(&c->keepout[i], p->target_x_m, p->target_y_m) || in_box(&c->keepout[i], o->robot_x_m, o->robot_y_m)) {
            set(d, RG_REJECT, RG_R_GEOFENCE, 0, 0, 0); return;
        }
    /* 8. speed limits: clamp to the tightest */
    float rmax = c->robot_max_speed_mps;
    float lim = zlim < slim ? zlim : slim; if (rmax < lim) lim = rmax;
    /* tie order: ROBOT_MAX, ZONE_LIMIT, SOURCE_LIMIT */
    int why = rmax == lim ? RG_R_ROBOT_MAX : zlim == lim ? RG_R_ZONE_LIMIT : RG_R_SOURCE_LIMIT;
    /* one scale factor k for vx, vy and wz: the tighter of the linear limit and the
     * robot's yaw-rate cap (F1); tighten only, direction and curvature preserved */
    float k = 1.0f; int clamped = 0;
    if (v > lim) { k = v > 0.0f ? lim / v : 0.0f; clamped = 1; }
    float wmax = c->robot_max_yaw_rate_radps;
    if (fabsf(p->wz * k) > wmax) {
        float kw = wmax / fabsf(p->wz);
        if (!clamped || kw < k) { k = kw; why = RG_R_ROBOT_MAX; }
        clamped = 1;
    }
    if (clamped) { set(d, RG_CLAMP, why, p->vx * k, p->vy * k, p->wz * k); return; }
    set(d, RG_ACCEPT, RG_R_OK, p->vx, p->vy, p->wz);
}

const char *rg_decision_name(int d) {
    static const char *n[] = {"ACCEPT", "CLAMP", "REJECT", "STOP"};
    return d >= 0 && d < 4 ? n[d] : "?";
}
const char *rg_reason_name(int r) {
    static const char *n[] = {"OK", "STALE", "BAD_CRC", "BAD_MAGIC", "NAN", "UNTRUSTED_SOURCE", "ZONE_LIMIT",
                              "SOURCE_LIMIT", "ROBOT_MAX", "GEOFENCE", "SENSOR_INVALID", "DEADLINE"};
    return r >= 0 && r < 12 ? n[r] : "?";
}
