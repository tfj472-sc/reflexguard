/*
 * fuzz_util.h - shared helpers of the invariant fuzzers in tests/fuzz/ (header only, C99).
 *
 * The fuzzers are deterministic: a splitmix64 PRNG seeded from the command line, so a failure
 * is reproduced by its (iterations, seed) pair. They are standalone drivers (no libFuzzer) meant
 * to run under ASan + UBSan; each harness's header comment gives its build and run lines.
 */
#ifndef RG_FUZZ_UTIL_H
#define RG_FUZZ_UTIL_H
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t fz_state;
static inline void fz_seed(uint64_t s) { fz_state = s; }
static inline uint64_t fz_rnd(void) {   /* splitmix64 */
    uint64_t z = (fz_state += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}
static inline uint32_t fz_r32(void) { return (uint32_t)(fz_rnd() >> 32); }
static inline uint64_t fz_below(uint64_t n) { return n ? fz_rnd() % n : 0; }      /* 0..n-1 */
static inline int fz_chance(unsigned per_mille) { return fz_below(1000) < per_mille; }

static inline float fz_u2f(uint32_t u) { float f; memcpy(&f, &u, sizeof f); return f; }
static inline uint32_t fz_f2u(float f) { uint32_t u; memcpy(&u, &f, sizeof u); return u; }
static inline int fz_finite(float f) { return (fz_f2u(f) & 0x7F800000u) != 0x7F800000u; }
/* f moved by k units in the last place along the bit pattern (stays finite and keeps its sign) */
static inline float fz_ulps(float f, int k) {
    uint32_t u = fz_f2u(f), mag = u & 0x7FFFFFFFu;
    int64_t m = (int64_t)mag + k;
    if (m < 0) m = 0;
    if (m > 0x7F7FFFFF) m = 0x7F7FFFFF;
    return fz_u2f((u & 0x80000000u) | (uint32_t)m);
}
static inline float fz_uniform(float lo, float hi) { return lo + (hi - lo) * (float)((double)(fz_rnd() >> 40) / 16777216.0); }

/* An edge-biased float: zeros, subnormals, the 2^-75 / 2^-63 float-square thresholds, NaN, inf,
 * FLT_MAX, huge and tiny normals, random bit patterns, values near `near` (k ulps), and plain
 * values in [-scale, scale]. */
static inline float fz_float(const float *near, int n_near, float scale) {
    const float sgn = fz_chance(500) ? -1.0f : 1.0f;
    switch (fz_below(20)) {
    case 0: return sgn * 0.0f;
    case 1: return sgn * fz_u2f(1u + fz_r32() % 0x007FFFFFu);                         /* subnormal */
    case 2: return sgn * fz_ulps(ldexpf(1.0f, fz_chance(500) ? -75 : -63), (int)fz_below(9) - 4);
    case 3: return sgn * ldexpf(fz_uniform(1.0f, 2.0f), -(int)fz_below(126));          /* tiny normal */
    case 4: return fz_u2f(0x7F800001u | (fz_r32() & 0x807FFFFFu));                    /* NaN, any payload */
    case 5: return sgn * fz_u2f(0x7F800000u);                                          /* inf */
    case 6: return sgn * fz_ulps(FLT_MAX, -(int)fz_below(3));
    case 7: return sgn * ldexpf(fz_uniform(1.0f, 2.0f), (int)fz_below(128));            /* huge normal */
    case 8: return fz_u2f(fz_r32());                                                    /* any bits */
    case 9: case 10: case 11: case 12: case 13:
        if (n_near > 0) {
            float v = near[fz_below((uint64_t)n_near)];
            if (fz_chance(200)) v = -v;
            return fz_finite(v) ? fz_ulps(v, (int)fz_below(7) - 3) : v;
        }
        /* fall through */
    default: return fz_uniform(-scale, scale);
    }
}

/* CRC-32 (zlib), bitwise: an implementation independent of the table-driven ones under test */
static inline uint32_t fz_crc32(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return c ^ 0xFFFFFFFFu;
}
static inline void fz_put32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }

static inline void fz_hex(const char *label, const uint8_t *b, size_t n) {
    printf("    %s ", label);
    for (size_t i = 0; i < n; i++) printf("%02x", b[i]);
    printf("\n");
}

/* failure bookkeeping: count per property, print the first few counterexamples */
#define FZ_MAXP 32
static long fz_fail[FZ_MAXP];
static const char *fz_name[FZ_MAXP];
static int fz_np;
static inline int fz_prop(const char *name) { fz_name[fz_np] = name; return fz_np++; }
static inline int fz_bad(int prop, long iter, const char *what) {   /* returns 1 if the caller should print details */
    if (fz_fail[prop]++ >= 3) return 0;
    printf("  FAIL %s at iteration %ld: %s\n", fz_name[prop], iter, what);
    return 1;
}
static inline long fz_report(const char *tool, long iters, uint64_t seed) {
    long total = 0;
    for (int i = 0; i < fz_np; i++) {
        printf("  %-44s %s (%ld violations)\n", fz_name[i], fz_fail[i] ? "FAIL" : "PASS", fz_fail[i]);
        total += fz_fail[i];
    }
    printf("%s %ld iterations, seed %llu, %ld failures\n", tool, iters, (unsigned long long)seed, total);
    return total;
}
#endif
