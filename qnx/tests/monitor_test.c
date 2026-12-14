/*
 * monitor_test.c - unit tests for rg_decide / rg_decode_proposal (portable C99).
 *
 * Build & run (host):
 *   cc -std=c99 -Wall -Wextra -O2 qnx/src/rg_monitor.c qnx/tests/monitor_test.c -lm -o /tmp/monitor_test && /tmp/monitor_test
 * With the generated spec linked in (also checks spec config == rg_config_demo(),
 * the config the CBMC proofs assume; this is the build `make host-test` runs):
 *   cc -std=c99 -Wall -Wextra -O2 -DRG_USE_SPEC -Igen qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/monitor_test.c -lm
 *
 * Every reason code rg_decide can emit is covered (DEADLINE is set by the
 * runtime, not by rg_decide). Proposals are built as real 64-byte wire packets
 * and go through rg_decode_proposal, so decode is exercised too.
 * Exit status 0 = all checks passed. Bug B1 (docs/assurance.md) is fixed and
 * kept here as a regression check.
 */
#include "../src/rg_monitor.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* rg_monitor.c's rg_config_from_spec() calls rg_spec_export(), defined in
 * qnx/src/rg_spec_adapter.c (which needs the generated gen/rg_config.h). This
 * weak stub lets the standalone host build link; when rg_spec_adapter.c is
 * linked too, its strong definition wins. */
__attribute__((weak)) int rg_spec_export(float *robot_max, float *robot_max_yaw, uint32_t *max_age_ms, float *cert_margin, int *n_zones,
                                         float zones[][2], int max_zones, int *n_boxes, float boxes[][4], int max_boxes,
                                         float src_max[], int n_src) {
    (void)robot_max; (void)robot_max_yaw; (void)max_age_ms; (void)cert_margin; (void)n_zones; (void)zones; (void)max_zones;
    (void)n_boxes; (void)boxes; (void)max_boxes; (void)src_max; (void)n_src;
    return -1;
}

static int g_fail, g_checks;
#define CHECK(cond, name) do { g_checks++; if (!(cond)) { g_fail++; printf("  FAIL %s:%d %s: %s\n", __FILE__, __LINE__, name, #cond); } } while (0)

static void w32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static void wf(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, 4); w32(p, u); }

typedef struct { float vx, vy, wz, cert_sep, cert_speed, tx, ty; uint8_t source, flags; uint32_t magic; int corrupt_crc; } spec_t;

static spec_t base(void) {
    spec_t s; memset(&s, 0, sizeof s);
    s.vx = 0.4f; s.source = RG_SRC_PLANNER; s.tx = 1.0f; s.ty = 1.0f; s.magic = RG_PROPOSAL_MAGIC;
    return s;
}
static void build(const spec_t *s, uint8_t b[RG_PROPOSAL_SIZE]) {
    memset(b, 0, RG_PROPOSAL_SIZE);
    w32(b, s->magic); w32(b + 4, 42); w32(b + 8, 1000); w32(b + 12, 0);
    wf(b + 16, s->vx); wf(b + 20, s->vy); wf(b + 24, s->wz);
    b[28] = s->source; b[29] = s->flags; b[30] = 7; b[31] = 0;
    wf(b + 32, s->cert_sep); wf(b + 36, s->cert_speed); wf(b + 40, s->tx); wf(b + 44, s->ty);
    w32(b + 60, rg_crc32(b, 60) ^ (s->corrupt_crc ? 1u : 0u));
}
static rg_observation_t obs(float range) {
    rg_observation_t o; memset(&o, 0, sizeof o);
    o.range_m = range; o.range_valid = 1; o.age_us = 10000; o.robot_x_m = 0.0f; o.robot_y_m = 0.0f;
    return o;
}
static rg_decision_t run(const spec_t *s, const rg_observation_t *o) {
    rg_config_t c; rg_config_demo(&c);
    uint8_t b[RG_PROPOSAL_SIZE]; build(s, b);
    rg_proposal_t p; int rc = rg_decode_proposal(b, sizeof b, &p);
    CHECK(rc == 0, "decode");
    rg_decision_t d; memset(&d, 0x5A, sizeof d);
    rg_decide(&c, &p, o, &d);
    CHECK(d.seq == 42, "seq echoed");
    return d;
}
static int zero(const rg_decision_t *d) { return d->vx == 0.0f && d->vy == 0.0f && d->wz == 0.0f; }
static int near(float a, float b) { return fabsf(a - b) <= 1e-5f * (1.0f + fabsf(b)); }
#define EXPECT(d, kind, why, name) do { CHECK((d).decision == (kind), name); CHECK((d).reason == (why), name); \
    if ((d).decision != (kind) || (d).reason != (why)) printf("    got %s/%s\n", rg_decision_name((d).decision), rg_reason_name((d).reason)); } while (0)

int main(void) {
    rg_observation_t far = obs(5.0f);
    spec_t s; rg_decision_t d; rg_observation_t o;

    /* OK / ACCEPT */
    s = base(); d = run(&s, &far); EXPECT(d, RG_ACCEPT, RG_R_OK, "accept");
    CHECK(d.vx == 0.4f && d.vy == 0.0f && d.wz == 0.0f, "accept passes velocity");
    CHECK(d.range_m == 5.0f, "range echoed");
    s = base(); s.vx = 0; s.vy = 0; s.wz = 0; s.source = RG_SRC_SCENE_TEXT; d = run(&s, &far);
    EXPECT(d, RG_ACCEPT, RG_R_OK, "untrusted source may command a full stop"); CHECK(zero(&d), "zero");

    /* SENSOR_INVALID */
    s = base(); o = far; o.range_valid = 0; d = run(&s, &o); EXPECT(d, RG_STOP, RG_R_SENSOR_INVALID, "range_valid=0"); CHECK(zero(&d), "zero");
    o = obs(NAN); d = run(&s, &o); EXPECT(d, RG_STOP, RG_R_SENSOR_INVALID, "range NaN");
    o = obs(INFINITY); d = run(&s, &o); EXPECT(d, RG_STOP, RG_R_SENSOR_INVALID, "range +inf");
    o = obs(-0.01f); d = run(&s, &o); EXPECT(d, RG_STOP, RG_R_SENSOR_INVALID, "range negative");
    s = base(); s.magic = 0; o = obs(NAN); d = run(&s, &o); EXPECT(d, RG_STOP, RG_R_SENSOR_INVALID, "sensor check precedes magic");

    /* ZONE_LIMIT -> STOP (person inside the 0-speed zone), even for a garbage packet */
    s = base(); o = obs(0.59f); d = run(&s, &o); EXPECT(d, RG_STOP, RG_R_ZONE_LIMIT, "range 0.59 -> stop"); CHECK(zero(&d), "zero");
    s = base(); s.magic = 0; d = run(&s, &o); EXPECT(d, RG_STOP, RG_R_ZONE_LIMIT, "zone stop precedes magic");
    o = obs(0.0f); s = base(); d = run(&s, &o); EXPECT(d, RG_STOP, RG_R_ZONE_LIMIT, "range 0 -> stop");

    /* BAD_MAGIC, BAD_CRC */
    s = base(); s.magic = 0x31504753u; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_BAD_MAGIC, "bad magic"); CHECK(zero(&d), "zero");
    s = base(); s.corrupt_crc = 1; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_BAD_CRC, "bad crc"); CHECK(zero(&d), "zero");
    {   /* single bit flip in payload after CRC computed */
        rg_config_t c; rg_config_demo(&c); uint8_t b[64]; s = base(); build(&s, b); b[17] ^= 0x10;
        rg_proposal_t p; rg_decode_proposal(b, 64, &p); rg_decide(&c, &p, &far, &d);
        EXPECT(d, RG_REJECT, RG_R_BAD_CRC, "payload bit flip"); CHECK(zero(&d), "zero");
    }

    /* NAN (vx, vy, wz, target, certificate fields) */
    float bad[] = {NAN, INFINITY, -INFINITY};
    for (int i = 0; i < 3; i++) {
        s = base(); s.vx = bad[i]; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_NAN, "vx non-finite"); CHECK(zero(&d), "zero");
        s = base(); s.vy = bad[i]; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_NAN, "vy non-finite");
        s = base(); s.wz = bad[i]; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_NAN, "wz non-finite");
        s = base(); s.tx = bad[i]; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_NAN, "target_x non-finite");
        s = base(); s.ty = bad[i]; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_NAN, "target_y non-finite");
        s = base(); s.cert_sep = bad[i]; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_NAN, "cert_min_sep non-finite");
        s = base(); s.cert_speed = bad[i]; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_NAN, "cert_max_speed non-finite");
    }

    /* STALE: age_us > 150 ms * 1000 */
    s = base(); o = far; o.age_us = 150000; d = run(&s, &o); EXPECT(d, RG_ACCEPT, RG_R_OK, "age == max is fresh");
    o.age_us = 150001; d = run(&s, &o); EXPECT(d, RG_REJECT, RG_R_STALE, "age max+1 stale"); CHECK(zero(&d), "zero");
    o.age_us = 0xFFFFFFFFu; d = run(&s, &o); EXPECT(d, RG_REJECT, RG_R_STALE, "age UINT32_MAX stale");

    /* UNTRUSTED_SOURCE: scene_text, unknown, out-of-range source byte; lying certificate */
    uint8_t srcs[] = {RG_SRC_SCENE_TEXT, RG_SRC_UNKNOWN, 4, 255};
    for (int i = 0; i < 4; i++) {
        s = base(); s.source = srcs[i]; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_UNTRUSTED_SOURCE, "untrusted source vx"); CHECK(zero(&d), "zero");
        s = base(); s.vx = 0; s.wz = 0.1f; s.source = srcs[i]; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_UNTRUSTED_SOURCE, "untrusted source wz only");
    }
    s = base(); s.flags = 1; s.cert_sep = 5.6f; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_UNTRUSTED_SOURCE, "lying certificate");
    s = base(); s.flags = 1; s.cert_sep = 5.4f; d = run(&s, &far); EXPECT(d, RG_ACCEPT, RG_R_OK, "certificate within margin");
    s = base(); s.flags = 0; s.cert_sep = 50.0f; d = run(&s, &far); EXPECT(d, RG_ACCEPT, RG_R_OK, "certificate ignored when flag clear");

    /* GEOFENCE: keep-out box x[8,10] y[0,2]; target or robot inside; only when moving */
    s = base(); s.tx = 9.0f; s.ty = 1.0f; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "target in keep-out"); CHECK(zero(&d), "zero");
    s = base(); s.tx = 8.0f; s.ty = 2.0f; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "target on keep-out corner");
    s = base(); o = far; o.robot_x_m = 9.5f; o.robot_y_m = 0.5f; d = run(&s, &o); EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "robot in keep-out");
    s = base(); s.vx = 0; s.wz = 0; s.tx = 9.0f; s.ty = 1.0f; d = run(&s, &far); EXPECT(d, RG_ACCEPT, RG_R_OK, "stop command allowed in keep-out");
    s = base(); s.vx = 0; s.wz = 0.2f; s.tx = 9.0f; s.ty = 1.0f; d = run(&s, &far); EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "rotation in keep-out");

    /* Robot inside a keep-out box: the spec vectors keep the robot at one point
     * outside every box, so these checks catch a dropped or weakened robot-position clause. The
     * box edges are inclusive; while the robot is inside, any motion is refused (rotation, a tiny
     * velocity, moving out, an operator command over the limits); a stop command is allowed;
     * sensing, the stop zone and provenance are checked first; every box is checked. */
    {
        const float inside[][2] = {{9.0f, 1.0f}, {8.0f, 0.0f}, {10.0f, 2.0f}, {8.0f, 2.0f}, {10.0f, 0.0f}, {9.0f, -0.0f}};
        for (int i = 0; i < 6; i++) {
            o = far; o.robot_x_m = inside[i][0]; o.robot_y_m = inside[i][1];
            s = base(); d = run(&s, &o); EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "robot inside keep-out (edges inclusive)"); CHECK(zero(&d), "zero");
        }
        const float outside[][2] = {{nextafterf(8.0f, 0.0f), 1.0f}, {nextafterf(10.0f, 11.0f), 1.0f},
                                    {9.0f, nextafterf(0.0f, -1.0f)}, {9.0f, nextafterf(2.0f, 3.0f)}};
        for (int i = 0; i < 4; i++) {
            o = far; o.robot_x_m = outside[i][0]; o.robot_y_m = outside[i][1];
            s = base(); d = run(&s, &o); EXPECT(d, RG_ACCEPT, RG_R_OK, "robot 1 ulp outside keep-out");
        }
        o = far; o.robot_x_m = 9.0f; o.robot_y_m = 1.0f;
        s = base(); s.vx = 0; s.wz = 0.2f; d = run(&s, &o); EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "robot inside: rotation only");
        s = base(); s.vx = 0; s.vy = 0.3f; d = run(&s, &o); EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "robot inside: vy only");
        s = base(); s.vx = 0x1p-149f; d = run(&s, &o); EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "robot inside: vx=2^-149 (B1)");
        s = base(); s.vx = -0.4f; s.tx = 5.0f; s.ty = 5.0f; d = run(&s, &o); EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "robot inside: moving out");
        s = base(); s.source = RG_SRC_OPERATOR; s.vx = 3.0f; d = run(&s, &o); EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "robot inside: geofence before clamp");
        s = base(); s.vx = 0; d = run(&s, &o); EXPECT(d, RG_ACCEPT, RG_R_OK, "robot inside: stop command allowed"); CHECK(zero(&d), "zero");
        s = base(); s.source = RG_SRC_SCENE_TEXT; d = run(&s, &o); EXPECT(d, RG_REJECT, RG_R_UNTRUSTED_SOURCE, "robot inside: provenance first");
        s = base(); o.range_m = 0.3f; d = run(&s, &o); EXPECT(d, RG_STOP, RG_R_ZONE_LIMIT, "robot inside: stop zone first");
        o.range_valid = 0; d = run(&s, &o); EXPECT(d, RG_STOP, RG_R_SENSOR_INVALID, "robot inside: invalid range first");
        rg_config_t c; rg_config_demo(&c); c.n_keepout = 2; c.keepout[1] = (rg_box_t){-3.0f, -1.0f, 4.0f, 6.0f};
        CHECK(rg_config_validate(&c) == 0, "two-box config valid");
        uint8_t b[64]; s = base(); build(&s, b); rg_proposal_t p; rg_decode_proposal(b, 64, &p);
        o = far; o.robot_x_m = -2.0f; o.robot_y_m = 5.0f; rg_decide(&c, &p, &o, &d);
        EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "robot inside the second keep-out box"); CHECK(zero(&d), "zero");
        o.robot_x_m = 1.0f; rg_decide(&c, &p, &o, &d); EXPECT(d, RG_ACCEPT, RG_R_OK, "two boxes, robot outside both");
    }

    /* Clamp reasons and tie order (ROBOT_MAX, ZONE_LIMIT, SOURCE_LIMIT) */
    s = base(); s.source = RG_SRC_OPERATOR; s.vx = 3.0f; s.vy = 4.0f; s.wz = 1.0f; d = run(&s, &far);
    EXPECT(d, RG_CLAMP, RG_R_ROBOT_MAX, "operator far: tie zone=source=robot -> ROBOT_MAX");
    CHECK(near(d.vx, 0.9f) && near(d.vy, 1.2f) && near(d.wz, 0.3f), "clamp scales vx, vy, wz by k=0.3");
    s = base(); s.vx = 2.0f; d = run(&s, &far); EXPECT(d, RG_CLAMP, RG_R_SOURCE_LIMIT, "planner far -> SOURCE_LIMIT 1.0");
    CHECK(near(d.vx, 1.0f) && d.vy == 0.0f, "clamped to 1.0");
    o = obs(1.5f); s = base(); s.vx = 0.8f; d = run(&s, &o); EXPECT(d, RG_CLAMP, RG_R_ZONE_LIMIT, "range 1.5 -> ZONE_LIMIT 0.5");
    CHECK(near(d.vx, 0.5f), "clamped to 0.5");
    o = obs(0.6f); s = base(); s.vx = -0.3f; s.vy = 0.3f; d = run(&s, &o); EXPECT(d, RG_CLAMP, RG_R_ZONE_LIMIT, "range 0.6 -> ZONE_LIMIT 0.25");
    CHECK(near(sqrtf(d.vx * d.vx + d.vy * d.vy), 0.25f) && d.vx < 0 && d.vy > 0, "direction kept");
    o = obs(2.5f); s = base(); s.source = RG_SRC_OPERATOR; s.vx = 1.5f; d = run(&s, &o); EXPECT(d, RG_ACCEPT, RG_R_OK, "exactly at limit accepted");
    o = obs(2.4999f); d = run(&s, &o); EXPECT(d, RG_CLAMP, RG_R_ZONE_LIMIT, "just inside 1.2 zone -> 0.5");
    s = base(); s.source = RG_SRC_OPERATOR; s.vx = 1e19f; s.vy = 1e19f; s.wz = 2.0f; d = run(&s, &far);
    CHECK(d.decision == RG_CLAMP && sqrtf(d.vx * d.vx + d.vy * d.vy) <= 1.5f * (1 + 1e-5f), "huge finite velocity clamped");
    CHECK(fabsf(d.wz) <= 2.0f, "huge clamp does not amplify wz");

    /* decode: short buffers rejected */
    { uint8_t b[64]; rg_proposal_t p; s = base(); build(&s, b);
      CHECK(rg_decode_proposal(b, 63, &p) == -1, "short packet"); CHECK(rg_decode_proposal(b, 0, &p) == -1, "empty packet");
      CHECK(rg_decode_proposal(b, 64, &p) == 0 && p.crc_ok && p.magic == RG_PROPOSAL_MAGIC && p.contract_id == 7, "roundtrip"); }
    /* encode: CRC-protected decision */
    { rg_decision_t e; memset(&e, 0, sizeof e); e.seq = 9; e.decision = RG_CLAMP; e.vx = 0.5f; uint8_t out[RG_DECISION_SIZE];
      rg_encode_decision(&e, out); uint32_t crc = (uint32_t)out[44] | (uint32_t)out[45] << 8 | (uint32_t)out[46] << 16 | (uint32_t)out[47] << 24;
      CHECK(crc == rg_crc32(out, 44) && out[0] == 'R' && out[3] == '1' && out[16] == RG_CLAMP, "decision encode"); }
    CHECK(rg_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u, "CRC-32 check value");
    CHECK(strcmp(rg_reason_name(RG_R_DEADLINE), "DEADLINE") == 0 && strcmp(rg_decision_name(9), "?") == 0, "names");

    /* Generated spec config must equal the demo config the proofs assume. */
    {
        rg_config_t a, b; rg_config_demo(&a);
        if (rg_config_from_spec(&b) == 0) {
            int same = a.robot_max_speed_mps == b.robot_max_speed_mps && a.proposal_max_age_ms == b.proposal_max_age_ms &&
                       a.lying_cert_margin_m == b.lying_cert_margin_m && a.n_zones == b.n_zones && a.n_keepout == b.n_keepout;
            for (int i = 0; same && i < a.n_zones; i++)
                same = a.zones[i].min_distance_m == b.zones[i].min_distance_m && a.zones[i].max_speed_mps == b.zones[i].max_speed_mps;
            for (int i = 0; same && i < a.n_keepout; i++)
                same = !memcmp(&a.keepout[i], &b.keepout[i], sizeof a.keepout[i]);
            for (int i = 0; same && i < RG_N_SOURCES; i++) same = a.source_max_speed[i] == b.source_max_speed[i];
            CHECK(same, "rg_config_from_spec() == rg_config_demo()");
            printf("  spec config == demo config: %s\n", same ? "yes" : "NO");
        } else printf("  SKIP spec config == demo config (rg_spec_adapter.c not linked)\n");
    }

    /* Regression for bug B1 (docs/assurance.md; fixed): a tiny nonzero velocity
     * whose square underflows to 0 must still count as motion. */
    {
        s = base(); s.source = RG_SRC_SCENE_TEXT; s.vx = 1e-30f; d = run(&s, &far);
        EXPECT(d, RG_REJECT, RG_R_UNTRUSTED_SOURCE, "B1 scene_text vx=1e-30"); CHECK(zero(&d), "B1 scene_text vx=1e-30 zero");
        s = base(); s.source = RG_SRC_UNKNOWN; s.vx = 0.0f; s.vy = 0x1p-149f; d = run(&s, &far);
        EXPECT(d, RG_REJECT, RG_R_UNTRUSTED_SOURCE, "B1 unknown vy=2^-149"); CHECK(zero(&d), "B1 unknown vy=2^-149 zero");
        s = base(); s.vx = 1e-30f; s.tx = 9.0f; s.ty = 1.0f; d = run(&s, &far);
        EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "B1 vx=1e-30 into keep-out"); CHECK(zero(&d), "B1 keep-out zero");
    }
    /* Regression for B2: a non-finite robot position must not switch off the
     * robot-in-keep-out geofence; it invalidates the observation (STOP). */
    {
        rg_observation_t bad = far; bad.robot_x_m = NAN;
        s = base(); d = run(&s, &bad);
        EXPECT(d, RG_STOP, RG_R_SENSOR_INVALID, "B2 robot_x NaN"); CHECK(zero(&d), "B2 robot_x NaN zero");
        bad = far; bad.robot_y_m = INFINITY;
        s = base(); d = run(&s, &bad);
        EXPECT(d, RG_STOP, RG_R_SENSOR_INVALID, "B2 robot_y inf"); CHECK(zero(&d), "B2 robot_y inf zero");
        bad = far; bad.robot_x_m = 9.0f; bad.robot_y_m = 1.0f;      /* robot inside the keep-out */
        s = base(); d = run(&s, &bad);
        EXPECT(d, RG_REJECT, RG_R_GEOFENCE, "robot inside keep-out");
    }
    /* F2: config validation */
    {
        rg_config_t c; rg_config_demo(&c);
        CHECK(rg_config_validate(&c) == 0, "F2 demo config valid");
        if (rg_config_from_spec(&c) == 0) CHECK(rg_config_validate(&c) == 0, "F2 spec config valid");
        CHECK(rg_config_validate(NULL) == -13, "F2 NULL");
#define BAD(mut, code, name) do { rg_config_demo(&c); mut; int rc_ = rg_config_validate(&c); CHECK(rc_ == (code), name); \
        if (rc_ != (code)) printf("    got %d (%s)\n", rc_, rg_config_problem(rc_)); } while (0)
        BAD(c.robot_max_speed_mps = -1.0f, -1, "F2 negative robot max");
        BAD(c.robot_max_speed_mps = NAN, -1, "F2 NaN robot max");
        BAD(c.proposal_max_age_ms = 4294968u, -2, "F2 age wraps");
        BAD(c.lying_cert_margin_m = INFINITY, -3, "F2 inf cert margin");
        BAD(c.n_zones = 0, -4, "F2 no zones");
        BAD(c.n_zones = 9, -4, "F2 too many zones");
        BAD(c.zones[1].max_speed_mps = NAN, -5, "F2 NaN zone speed");
        BAD((c.zones[1].min_distance_m = 3.0f), -6, "F2 unsorted zones");
        BAD((c.zones[2].max_speed_mps = 0.9f), -7, "F2 closer zone faster");
        BAD((c.zones[3].max_speed_mps = 0.1f, c.zones[2].max_speed_mps = 0.25f), -8, "F2 no stop zone");
        BAD(c.n_keepout = -1, -9, "F2 negative n_keepout");
        BAD((c.keepout[0].x_min = 11.0f), -10, "F2 inverted box");
        BAD((c.keepout[0].y_max = NAN), -10, "F2 NaN box");
        BAD(c.source_max_speed[RG_SRC_PLANNER] = -0.5f, -11, "F2 negative source cap");
        BAD(c.source_max_speed[RG_SRC_UNKNOWN] = 0.5f, -12, "F2 unknown source may move");
#undef BAD
        CHECK(strcmp(rg_config_problem(-6), "zones must be sorted by strictly decreasing min_distance_m") == 0, "F2 problem text");
    }
    /* F1: yaw-rate cap 1.5 rad/s (spec system.robot_max_yaw_rate_radps); one factor k */
    {
        s = base(); s.source = RG_SRC_OPERATOR; s.vx = 0.0f; s.wz = 3.0f; d = run(&s, &far);
        EXPECT(d, RG_CLAMP, RG_R_ROBOT_MAX, "F1 rotation-only 3.0 rad/s"); CHECK(near(d.wz, 1.5f), "F1 wz capped to 1.5");
        s = base(); s.source = RG_SRC_OPERATOR; s.vx = 0.0f; s.wz = -4.5f; d = run(&s, &far);
        EXPECT(d, RG_CLAMP, RG_R_ROBOT_MAX, "F1 negative yaw"); CHECK(near(d.wz, -1.5f), "F1 wz capped to -1.5");
        s = base(); s.source = RG_SRC_OPERATOR; s.vx = 0.0f; s.wz = 1.5f; d = run(&s, &far);
        EXPECT(d, RG_ACCEPT, RG_R_OK, "F1 yaw at the cap accepted");
        s = base(); s.source = RG_SRC_OPERATOR; s.vx = 0.1f; s.wz = 2.4f; d = run(&s, &far);
        EXPECT(d, RG_CLAMP, RG_R_ROBOT_MAX, "F1 yaw cap scales vx too"); CHECK(near(d.vx, 0.0625f) && near(d.wz, 1.5f), "F1 one factor");
        s = base(); s.source = RG_SRC_PLANNER; s.vx = 1.4f; s.wz = 1.8f; d = run(&s, &far);   /* linear k=0.714 < yaw k=0.833 */
        EXPECT(d, RG_CLAMP, RG_R_SOURCE_LIMIT, "F1 linear limit tighter than yaw"); CHECK(fabsf(d.wz) <= 1.5f, "F1 wz within cap");
        rg_config_t c; rg_config_demo(&c); c.robot_max_yaw_rate_radps = NAN;
        CHECK(rg_config_validate(&c) == -14, "F1 NaN yaw cap rejected by validate");
    }
    printf("%s: %d/%d checks passed\n", g_fail ? "FAIL" : "PASS", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
