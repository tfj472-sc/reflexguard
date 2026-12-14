/*
 * fuzz_decode.c - self-contained random/mutation fuzzer for rg_decode_proposal + rg_decide.
 *
 * Apple clang on macOS ships no libFuzzer runtime (libclang_rt.fuzzer_osx.a is
 * missing), so this is a standalone driver meant to run under ASan + UBSan:
 *
 *   cc -std=c99 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all \
 *      qnx/src/rg_monitor.c qnx/tests/fuzz_decode.c -lm -o /tmp/fuzz_decode
 *   /tmp/fuzz_decode [iterations=10000000] [seed=1] [--strict]
 *
 * If compiled with -DRG_LIBFUZZER it instead exposes LLVMFuzzerTestOneInput
 * (first 64 bytes = packet, next 20 bytes = observation) for clang -fsanitize=fuzzer.
 *
 * Per input, the packet is copied into a heap buffer of exactly its length
 * (so ASan catches any overread), decoded, and decided under the demo config
 * with a random observation. Runtime checks (same statements as the CBMC
 * proofs in qnx/proofs/):
 *   P1  applied |(vx,vy)| <= min(zone(range), source cap, 1.5) * (1+1e-5); applied finite
 *   P1b ACCEPT keeps wz, CLAMP scales wz by k in [0,1], REJECT/STOP zero wz
 *   P8y |applied wz| <= the yaw-rate cap (1.5 rad/s, F1) * (1+1e-5)
 *   P2  range invalid/NaN/inf/negative -> STOP, zero velocity
 *   P3  source >= 2 (scene_text, unknown, out of range) -> zero applied velocity
 *   P4  age_us > 150000 -> zero applied velocity
 *   P5  bad magic or CRC mismatch (vs. independent bitwise CRC) -> zero applied velocity
 *   P6  decode returns -1 iff len < 64 (overreads caught by ASan)
 *   P8  decision/reason codes in range, seq echoed
 * Violations are counted per property and the first counterexample of each is
 * printed (hex packet + observation). --strict aborts on the first violation.
 */
#include "../src/rg_monitor.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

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

static uint64_t rng_s;
static uint64_t rnd(void) { /* splitmix64 */
    uint64_t z = (rng_s += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull; z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}
static uint32_t r32(void) { return (uint32_t)rnd(); }
static float u2f(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
static uint32_t f2u(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }

/* Interesting floats: specials, subnormals, boundaries of the demo config +-1 ulp. */
static float interesting_float(void) {
    static const float base[] = {0.0f, -0.0f, 1e-30f, -1e-30f, 1e-23f, 1e-19f, 1.4e-45f, 1.17549435e-38f, 1e-3f, 0.1f,
                                 0.25f, 0.5f, 0.6f, 1.0f, 1.2f, 1.5f, 2.5f, 8.0f, 9.0f, 10.0f, 2.0f, 3.0f, 100.0f,
                                 1.8e19f, 1.9e19f, 1e30f, 3.4028235e38f, -1.5f, -0.25f};
    switch (r32() % 8) {
    case 0: return u2f(0x7F800000u | (r32() & 0x807FFFFFu)); /* inf / NaN with random payload+sign */
    case 1: return u2f(r32() & 0x807FFFFFu);                 /* subnormal / zero */
    case 2: return u2f(r32());                               /* any bit pattern */
    case 3: { float f = base[r32() % (sizeof base / sizeof base[0])]; uint32_t u = f2u(f);
              int d = (int)(r32() % 5) - 2; return u2f(u + (uint32_t)d); } /* boundary +-2 ulp */
    default: { float f = base[r32() % (sizeof base / sizeof base[0])]; return (r32() & 1) ? f : -f; }
    }
}
static float any_float(void) {
    switch (r32() % 4) {
    case 0: return u2f(r32());
    case 1: return interesting_float();
    default: return (float)((double)(r32() % 2000001) / 1e5 - 10.0); /* [-10, 10] */
    }
}

static void w32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static uint32_t spec_crc32(const uint8_t *b, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) { c ^= b[i]; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
    return ~c;
}
static double spec_zone(float r) { return r >= 2.5f ? 1.5 : r >= 1.2f ? 0.5 : r >= 0.6f ? 0.25 : 0.0; }
static double spec_src(uint8_t s) { return s == 0 ? 1.5 : s == 1 ? 1.0 : 0.0; }

/* Generate one packet into b (64 bytes), returns length to present (mostly 64). */
static size_t gen_packet(uint8_t *b) {
    for (int i = 0; i < 64; i++) b[i] = (uint8_t)r32();
    int mode = (int)(r32() % 10);
    if (mode == 0) return 64; /* pure random bytes */
    w32(b, RG_PROPOSAL_MAGIC);
    for (int off = 16; off <= 44; off += 4) if (off != 28) w32(b + off, f2u(any_float()));
    b[28] = (r32() % 4) ? (uint8_t)(r32() % 5) : (uint8_t)r32();
    b[29] = (uint8_t)(r32() % 4);
    if (r32() % 3 == 0) { /* plausible certificate */ w32(b + 32, f2u((float)(r32() % 1000) / 100.0f)); }
    w32(b + 60, spec_crc32(b, 60));
    if (mode == 1) { int n = 1 + (int)(r32() % 3); for (int i = 0; i < n; i++) b[r32() % 64] ^= (uint8_t)(1u << (r32() % 8)); }
    if (mode == 2) b[r32() % 4] ^= (uint8_t)(1u << (r32() % 8)); /* magic corruption */
    if (mode == 3 && (r32() & 1)) { w32(b, r32()); w32(b + 60, spec_crc32(b, 60)); } /* valid CRC, random magic */
    return 64;
}
static void gen_obs(rg_observation_t *o) {
    switch (r32() % 4) {
    case 0: o->range_m = interesting_float(); break;
    case 1: o->range_m = u2f(r32()); break;
    default: o->range_m = (float)(r32() % 600000) / 1e5f; /* [0, 6) */
    }
    o->range_valid = (r32() % 16) ? 1 : (int)(r32() % 3);
    switch (r32() % 4) {
    case 0: o->age_us = r32(); break;
    case 1: o->age_us = 150000u + (uint32_t)(r32() % 5) - 2u; break;
    default: o->age_us = r32() % 200000u;
    }
    o->robot_x_m = (r32() % 8) ? any_float() : 9.0f;
    o->robot_y_m = (r32() % 8) ? any_float() : 1.0f;
}

enum { P1 = 0, P1A, P1B, P2, P3, P4, P5, P6, P8, PYAW, NPROP };
static const char *pname[NPROP] = {"P1 speed bound", "P1a finite", "P1b wz sanity", "P2 sensor invalid->STOP",
                                   "P3 untrusted source", "P4 stale", "P5 magic/CRC", "P6 decode length", "P8 codes",
                                   "P8y |wz| <= yaw cap 1.5"};
static unsigned long long viol[NPROP];
static int strict;

static void report(int prop, const uint8_t *b, size_t len, const rg_observation_t *o, const rg_decision_t *d) {
    if (viol[prop]++ == 0 || strict) {
        printf("VIOLATION %s\n  packet:", pname[prop]);
        for (size_t i = 0; i < len && i < 64; i++) printf("%s%02x", i % 16 ? "" : "\n    ", b[i]);
        printf("\n  obs: range=%a valid=%d age_us=%u robot=(%a,%a)\n", (double)o->range_m, o->range_valid, o->age_us,
               (double)o->robot_x_m, (double)o->robot_y_m);
        printf("  out: %s/%s v=(%a,%a) wz=%a\n", rg_decision_name(d->decision), rg_reason_name(d->reason), (double)d->vx,
               (double)d->vy, (double)d->wz);
        if (strict) abort();
    }
}

static void one(const uint8_t *pkt, size_t len, const rg_observation_t *o) {
    static rg_config_t c; static int init;
    if (!init) { rg_config_demo(&c); init = 1; }
    uint8_t *buf = malloc(len ? len : 1); /* exactly len bytes: ASan sees overreads */
    if (!buf) abort();
    memcpy(buf, pkt, len);
    rg_proposal_t p; memset(&p, 0, sizeof p);
    int rc = rg_decode_proposal(buf, len, &p);
    rg_decision_t d; memset(&d, 0, sizeof d);
    if ((rc == -1) != (len < 64)) report(P6, pkt, len, o, &d);
    if (rc != 0) { free(buf); return; }
    rg_decide(&c, &p, o, &d);
    int zero = d.vx == 0.0f && d.vy == 0.0f && d.wz == 0.0f;
    if (d.decision > RG_STOP || d.reason > RG_R_DEADLINE || d.seq != p.seq) report(P8, pkt, len, o, &d);
    if (!isfinite(d.vx) || !isfinite(d.vy) || !isfinite(d.wz)) report(P1A, pkt, len, o, &d);
    double bound = spec_zone(o->range_m), s = spec_src(p.source);
    if (s < bound) bound = s;
    if (1.5 < bound) bound = 1.5;
    double sp2 = (double)d.vx * d.vx + (double)d.vy * d.vy, e = 1.0 + 1e-5;
    if (!(sp2 <= bound * bound * e * e)) report(P1, pkt, len, o, &d);
    double wq = p.wz, wa = d.wz;
    if (d.decision == RG_ACCEPT ? !(d.wz == p.wz) : d.decision == RG_CLAMP ? !(wa * wa <= wq * wq && wa * wq >= 0.0) : !(d.wz == 0.0f))
        report(P1B, pkt, len, o, &d);
    if (!(wa * wa <= 1.5 * 1.5 * e * e)) report(PYAW, pkt, len, o, &d);   /* F1 yaw cap (demo config 1.5 rad/s) */
    if (!o->range_valid || !isfinite(o->range_m) || o->range_m < 0.0f)
        if (d.decision != RG_STOP || !zero) report(P2, pkt, len, o, &d);
    if (p.source >= 2 && !zero) report(P3, pkt, len, o, &d);
    if (o->age_us > 150000u && !zero) report(P4, pkt, len, o, &d);
    if ((rd32(pkt) != RG_PROPOSAL_MAGIC || spec_crc32(pkt, 60) != rd32(pkt + 60)) && !zero) report(P5, pkt, len, o, &d);
    free(buf);
}

#ifdef RG_LIBFUZZER
int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    rg_observation_t o; memset(&o, 0, sizeof o);
    size_t n = size < 64 ? size : 64;
    if (size >= 84) { memcpy(&o.range_m, data + 64, 4); memcpy(&o.range_valid, data + 68, 4); memcpy(&o.age_us, data + 72, 4);
                      memcpy(&o.robot_x_m, data + 76, 4); memcpy(&o.robot_y_m, data + 80, 4); }
    else { o.range_m = 5.0f; o.range_valid = 1; }
    one(data, n, &o);
    return 0;
}
#else
int main(int argc, char **argv) {
    unsigned long long iters = 10000000ull; unsigned long long seed = 1;
    int pos = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--strict")) strict = 1;
        else if (pos++ == 0) iters = strtoull(argv[i], NULL, 10);
        else seed = strtoull(argv[i], NULL, 10);
    }
    rng_s = seed;
    clock_t t0 = clock();
    unsigned long long decided = 0;
    for (unsigned long long it = 0; it < iters; it++) {
        uint8_t pkt[64]; rg_observation_t o;
        size_t len = gen_packet(pkt);
        if (r32() % 50 == 0) len = r32() % 64; /* short packets */
        gen_obs(&o);
        one(pkt, len, &o);
        decided += len >= 64;
    }
    double secs = (double)(clock() - t0) / CLOCKS_PER_SEC;
    printf("iterations=%llu decided=%llu seed=%llu cpu_seconds=%.1f\n", iters, decided, seed, secs);
    int any = 0;
    for (int i = 0; i < NPROP; i++) { printf("  %-26s %s (%llu violations)\n", pname[i], viol[i] ? "FAIL" : "PASS", viol[i]); any |= viol[i] != 0; }
    return any ? 1 : 0;
}
#endif
