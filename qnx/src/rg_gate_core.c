/*
 * ReflexGuard actuation gate core (see rg_gate_core.h): RGC1/RGM1 codecs, CRC-32, the
 * configuration check, the LATCHED/LIVE machine and the pure output function.
 * Portable C99: no I/O, no allocation, no libm; every loop is bounded.
 */
#include "rg_gate_core.h"
#include <string.h>

/* ---- helpers: saturating counters, masking narrowings, bit copies ---- */
static void inc32(uint32_t *x) { if (*x != UINT32_MAX) *x += 1u; }
static void inc64(uint64_t *x) { if (*x != UINT64_MAX) *x += 1u; }
static uint32_t sat32(uint64_t x) { return x > UINT32_MAX ? UINT32_MAX : (uint32_t)x; }
static uint16_t sat16(uint64_t x) { return x > 0xFFFFu ? (uint16_t)0xFFFFu : (uint16_t)x; }
static int64_t sat_i64(uint64_t x) { return x > (uint64_t)INT64_MAX ? INT64_MAX : (int64_t)x; }
static uint32_t low32(uint64_t x) { return (uint32_t)(x & 0xFFFFFFFFu); }
static uint16_t low16(uint32_t x) { return (uint16_t)(x & 0xFFFFu); }
static uint32_t f2u(float f) { uint32_t u; memcpy(&u, &f, sizeof u); return u; }
static float u2f(uint32_t u) { float f; memcpy(&f, &u, sizeof f); return f; }
/* binary32 is finite iff its exponent bits are not all ones */
static int finite_bits(uint32_t b) { return (b & 0x7F800000u) != 0x7F800000u; }

/* ---- little-endian, byte by byte ---- */
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v & 0xFFu); p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) {
    for (int i = 0; i < 4; i++) p[i] = (uint8_t)((v >> (8 * i)) & 0xFFu);
}
static void put64(uint8_t *p, uint64_t v) {
    for (int i = 0; i < 8; i++) p[i] = (uint8_t)((v >> (8 * i)) & 0xFFu);
}
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t get64(const uint8_t *p) { return (uint64_t)get32(p) | ((uint64_t)get32(p + 4) << 32); }

/* ---- CRC-32, zlib polynomial; the table is constant data (no lazy init) ---- */
static const uint32_t crc_table[256] = {
    0x00000000u, 0x77073096u, 0xee0e612cu, 0x990951bau, 0x076dc419u, 0x706af48fu,
    0xe963a535u, 0x9e6495a3u, 0x0edb8832u, 0x79dcb8a4u, 0xe0d5e91eu, 0x97d2d988u,
    0x09b64c2bu, 0x7eb17cbdu, 0xe7b82d07u, 0x90bf1d91u, 0x1db71064u, 0x6ab020f2u,
    0xf3b97148u, 0x84be41deu, 0x1adad47du, 0x6ddde4ebu, 0xf4d4b551u, 0x83d385c7u,
    0x136c9856u, 0x646ba8c0u, 0xfd62f97au, 0x8a65c9ecu, 0x14015c4fu, 0x63066cd9u,
    0xfa0f3d63u, 0x8d080df5u, 0x3b6e20c8u, 0x4c69105eu, 0xd56041e4u, 0xa2677172u,
    0x3c03e4d1u, 0x4b04d447u, 0xd20d85fdu, 0xa50ab56bu, 0x35b5a8fau, 0x42b2986cu,
    0xdbbbc9d6u, 0xacbcf940u, 0x32d86ce3u, 0x45df5c75u, 0xdcd60dcfu, 0xabd13d59u,
    0x26d930acu, 0x51de003au, 0xc8d75180u, 0xbfd06116u, 0x21b4f4b5u, 0x56b3c423u,
    0xcfba9599u, 0xb8bda50fu, 0x2802b89eu, 0x5f058808u, 0xc60cd9b2u, 0xb10be924u,
    0x2f6f7c87u, 0x58684c11u, 0xc1611dabu, 0xb6662d3du, 0x76dc4190u, 0x01db7106u,
    0x98d220bcu, 0xefd5102au, 0x71b18589u, 0x06b6b51fu, 0x9fbfe4a5u, 0xe8b8d433u,
    0x7807c9a2u, 0x0f00f934u, 0x9609a88eu, 0xe10e9818u, 0x7f6a0dbbu, 0x086d3d2du,
    0x91646c97u, 0xe6635c01u, 0x6b6b51f4u, 0x1c6c6162u, 0x856530d8u, 0xf262004eu,
    0x6c0695edu, 0x1b01a57bu, 0x8208f4c1u, 0xf50fc457u, 0x65b0d9c6u, 0x12b7e950u,
    0x8bbeb8eau, 0xfcb9887cu, 0x62dd1ddfu, 0x15da2d49u, 0x8cd37cf3u, 0xfbd44c65u,
    0x4db26158u, 0x3ab551ceu, 0xa3bc0074u, 0xd4bb30e2u, 0x4adfa541u, 0x3dd895d7u,
    0xa4d1c46du, 0xd3d6f4fbu, 0x4369e96au, 0x346ed9fcu, 0xad678846u, 0xda60b8d0u,
    0x44042d73u, 0x33031de5u, 0xaa0a4c5fu, 0xdd0d7cc9u, 0x5005713cu, 0x270241aau,
    0xbe0b1010u, 0xc90c2086u, 0x5768b525u, 0x206f85b3u, 0xb966d409u, 0xce61e49fu,
    0x5edef90eu, 0x29d9c998u, 0xb0d09822u, 0xc7d7a8b4u, 0x59b33d17u, 0x2eb40d81u,
    0xb7bd5c3bu, 0xc0ba6cadu, 0xedb88320u, 0x9abfb3b6u, 0x03b6e20cu, 0x74b1d29au,
    0xead54739u, 0x9dd277afu, 0x04db2615u, 0x73dc1683u, 0xe3630b12u, 0x94643b84u,
    0x0d6d6a3eu, 0x7a6a5aa8u, 0xe40ecf0bu, 0x9309ff9du, 0x0a00ae27u, 0x7d079eb1u,
    0xf00f9344u, 0x8708a3d2u, 0x1e01f268u, 0x6906c2feu, 0xf762575du, 0x806567cbu,
    0x196c3671u, 0x6e6b06e7u, 0xfed41b76u, 0x89d32be0u, 0x10da7a5au, 0x67dd4accu,
    0xf9b9df6fu, 0x8ebeeff9u, 0x17b7be43u, 0x60b08ed5u, 0xd6d6a3e8u, 0xa1d1937eu,
    0x38d8c2c4u, 0x4fdff252u, 0xd1bb67f1u, 0xa6bc5767u, 0x3fb506ddu, 0x48b2364bu,
    0xd80d2bdau, 0xaf0a1b4cu, 0x36034af6u, 0x41047a60u, 0xdf60efc3u, 0xa867df55u,
    0x316e8eefu, 0x4669be79u, 0xcb61b38cu, 0xbc66831au, 0x256fd2a0u, 0x5268e236u,
    0xcc0c7795u, 0xbb0b4703u, 0x220216b9u, 0x5505262fu, 0xc5ba3bbeu, 0xb2bd0b28u,
    0x2bb45a92u, 0x5cb36a04u, 0xc2d7ffa7u, 0xb5d0cf31u, 0x2cd99e8bu, 0x5bdeae1du,
    0x9b64c2b0u, 0xec63f226u, 0x756aa39cu, 0x026d930au, 0x9c0906a9u, 0xeb0e363fu,
    0x72076785u, 0x05005713u, 0x95bf4a82u, 0xe2b87a14u, 0x7bb12baeu, 0x0cb61b38u,
    0x92d28e9bu, 0xe5d5be0du, 0x7cdcefb7u, 0x0bdbdf21u, 0x86d3d2d4u, 0xf1d4e242u,
    0x68ddb3f8u, 0x1fda836eu, 0x81be16cdu, 0xf6b9265bu, 0x6fb077e1u, 0x18b74777u,
    0x88085ae6u, 0xff0f6a70u, 0x66063bcau, 0x11010b5cu, 0x8f659effu, 0xf862ae69u,
    0x616bffd3u, 0x166ccf45u, 0xa00ae278u, 0xd70dd2eeu, 0x4e048354u, 0x3903b3c2u,
    0xa7672661u, 0xd06016f7u, 0x4969474du, 0x3e6e77dbu, 0xaed16a4au, 0xd9d65adcu,
    0x40df0b66u, 0x37d83bf0u, 0xa9bcae53u, 0xdebb9ec5u, 0x47b2cf7fu, 0x30b5ffe9u,
    0xbdbdf21cu, 0xcabac28au, 0x53b39330u, 0x24b4a3a6u, 0xbad03605u, 0xcdd70693u,
    0x54de5729u, 0x23d967bfu, 0xb3667a2eu, 0xc4614ab8u, 0x5d681b02u, 0x2a6f2b94u,
    0xb40bbe37u, 0xc30c8ea1u, 0x5a05df1bu, 0x2d02ef8du
};

uint32_t rg_gate_crc32(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) c = crc_table[(c ^ p[i]) & 0xFFu] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

uint32_t rg_gate_crc32_table(uint8_t i) { return crc_table[i]; }

/* ---- spec tag, boot epoch ---- */
static int hexval(char ch) {
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    return -1;
}

uint32_t rg_gate_spec_tag(const char *hex) {
    if (!hex) return 0;
    uint32_t tag = 0;
    for (int i = 0; i < 64; i++) {           /* stops at the first non-hex byte, the NUL included */
        int v = hexval(hex[i]);
        if (v < 0) return 0;
        if (i < 8) tag = (tag << 4) | (uint32_t)v;
    }
    return hex[64] == '\0' ? tag : 0;
}

uint32_t rg_gate_boot_epoch(uint64_t now_ns) { return low32(now_ns / 1000000u) | 1u; }

/* ---- configuration ---- */
static int cap_ok(float v) { return finite_bits(f2u(v)) && v > 0.0f && v <= RG_GATE_CAP_MAX; }

int rg_gate_cfg_init(rg_gate_cfg_t *c, uint32_t period_us, uint32_t lease_periods, uint32_t unlatch_k,
                     float vmax_mps, float wmax_radps, uint64_t hold_ns, uint64_t watchdog_ns, uint32_t spec_tag) {
    if (!c) return -1;
    memset(c, 0, sizeof *c);
    c->period_us = period_us;
    c->lease_periods = lease_periods;
    c->unlatch_k = unlatch_k;
    c->spec_tag = spec_tag;
    c->period_ns = (uint64_t)period_us * 1000u;                  /* < 2^42 */
    if (lease_periods <= RG_GATE_LEASE_PERIODS_MAX)               /* else left 0: refused below */
        c->lease_ns = (uint64_t)lease_periods * c->period_ns + c->period_ns / 2u;
    c->tol_ns = c->period_ns / 2u < RG_GATE_TOL_NS ? c->period_ns / 2u : RG_GATE_TOL_NS;
    c->hold_ns = hold_ns;
    c->watchdog_ns = watchdog_ns;
    c->vmax_mps = vmax_mps;
    c->wmax_radps = wmax_radps;
    return rg_gate_cfg_validate(c);
}

int rg_gate_cfg_validate(const rg_gate_cfg_t *c) {
    if (!c) return -1;
    if (c->period_us < RG_GATE_PERIOD_US_MIN || c->period_us > RG_GATE_PERIOD_US_MAX ||
        c->period_ns != (uint64_t)c->period_us * 1000u) return -2;
    /* period_ns <= 1e8 from here on, so nothing below can overflow */
    if (c->lease_periods < RG_GATE_LEASE_PERIODS_MIN || c->lease_periods > RG_GATE_LEASE_PERIODS_MAX ||
        c->lease_ns != (uint64_t)c->lease_periods * c->period_ns + c->period_ns / 2u) return -3;
    if (c->unlatch_k < RG_GATE_K_MIN || c->unlatch_k > RG_GATE_K_MAX) return -4;
    if (c->tol_ns > c->period_ns / 2u) return -5;
    if (!cap_ok(c->vmax_mps) || !cap_ok(c->wmax_radps)) return -6;
    if (c->hold_ns < RG_GATE_HOLD_NS_MIN || c->hold_ns > RG_GATE_HOLD_NS_MAX) return -7;
    if (c->lease_ns + c->period_ns > c->watchdog_ns) return -8;
    if (c->spec_tag == 0u) return -9;
    return 0;
}

const char *rg_gate_cfg_error(int rc) {
    switch (rc) {
    case 0: return "ok";
    case -1: return "no configuration";
    case -2: return "period_us must be 1000..100000 (period_ns = period_us * 1000)";
    case -3: return "lease_periods must be 2..10 (lease_ns = lease_periods * P + P/2)";
    case -4: return "unlatch_k must be 1..8";
    case -5: return "tol_ns must be at most P/2";
    case -6: return "the speed and yaw caps must be finite and in (0, 100]";
    case -7: return "hold_ns must be in [1 ms, 60 s]";
    case -8: return "start-up check failed: lease + one period exceeds the watchdog timeout";
    case -9: return "spec_tag must not be 0 (rg_gate_spec_tag of RG_SPEC_SHA256)";
    default: return "unknown configuration error";
    }
}

/* ---- RGC1 codec and checks ---- */
void rg_gate_cmd_encode(const rg_gate_cmd_t *f, uint8_t out[RG_GATE_CMD_LEN]) {
    put32(out + 0, RG_GATE_CMD_MAGIC);
    put16(out + 4, (uint16_t)RG_GATE_CMD_VERSION);
    put16(out + 6, f->flags);
    put64(out + 8, f->cycle);
    put64(out + 16, f->t_cycle_ns);
    put64(out + 24, f->t_decided_ns);
    put64(out + 32, f->t_prop_ns);
    put32(out + 40, f->dec_seq);
    out[44] = f->decision;
    out[45] = f->reason;
    put16(out + 46, f->range_age);
    put32(out + 48, f2u(f->vx));
    put32(out + 52, f2u(f->vy));
    put32(out + 56, f2u(f->wz));
    put32(out + 60, f2u(f->range_m));
    put32(out + 64, f->period_us);
    put32(out + 68, f->spec_tag);
    put32(out + 72, f->ctl_misses);
    put32(out + 76, rg_gate_crc32(out, 76));
}

int rg_gate_cmd_decode(const uint8_t *b, size_t len, rg_gate_cmd_t *f) {
    memset(f, 0, sizeof *f);
    if (!b || len != RG_GATE_CMD_LEN) return RG_GATE_RC_BAD_FRAME;
    f->flags = get16(b + 6);
    f->cycle = get64(b + 8);
    f->t_cycle_ns = get64(b + 16);
    f->t_decided_ns = get64(b + 24);
    f->t_prop_ns = get64(b + 32);
    f->dec_seq = get32(b + 40);
    f->decision = b[44];
    f->reason = b[45];
    f->range_age = get16(b + 46);
    f->vx = u2f(get32(b + 48));
    f->vy = u2f(get32(b + 52));
    f->wz = u2f(get32(b + 56));
    f->range_m = u2f(get32(b + 60));
    f->period_us = get32(b + 64);
    f->spec_tag = get32(b + 68);
    f->ctl_misses = get32(b + 72);
    if (get32(b) != RG_GATE_CMD_MAGIC || get16(b + 4) != RG_GATE_CMD_VERSION ||
        (f->flags & RG_GATE_F_RESERVED) != 0u || get32(b + 76) != rg_gate_crc32(b, 76))
        return RG_GATE_RC_BAD_FRAME;
    return RG_GATE_RC_OK;
}

/* Flag rules of the RGC1 layout (design 3.7), plus cycle >= 1. */
static int frame_rules_ok(const rg_gate_cmd_t *f) {
    const unsigned fl = f->flags;
    const unsigned cls = fl & (RG_GATE_F_HELD | RG_GATE_F_NO_DECISION | RG_GATE_F_HOLD_FAILED);
    const unsigned rng = fl & (RG_GATE_F_SENSOR_ZERO | RG_GATE_F_RANGE_CAPPED | RG_GATE_F_ZONE_ZERO);
    const int zero = f->vx == 0.0f && f->vy == 0.0f && f->wz == 0.0f;   /* -0.0f is zero */
    if ((fl & RG_GATE_F_RESERVED) != 0u) return 0;
    if (cls != RG_GATE_F_HELD && cls != RG_GATE_F_NO_DECISION && cls != RG_GATE_F_HOLD_FAILED) return 0;
    if ((cls == RG_GATE_F_NO_DECISION) != (f->t_decided_ns == 0u)) return 0;
    if (cls == RG_GATE_F_NO_DECISION && f->t_prop_ns != 0u) return 0;
    if (rng != 0u && cls != RG_GATE_F_HELD) return 0;
    if (rng != 0u && rng != RG_GATE_F_SENSOR_ZERO && rng != RG_GATE_F_RANGE_CAPPED && rng != RG_GATE_F_ZONE_ZERO)
        return 0;
    if ((fl & RG_GATE_F_FINAL) != 0u && (cls == RG_GATE_F_HELD || rng != 0u)) return 0;
    /* only a HELD frame without SENSOR_ZERO, ZONE_ZERO and FINAL may carry a non-zero component */
    if ((cls != RG_GATE_F_HELD || (fl & (RG_GATE_F_SENSOR_ZERO | RG_GATE_F_ZONE_ZERO | RG_GATE_F_FINAL)) != 0u) && !zero)
        return 0;
    if (f->cycle == 0u) return 0;
    return 1;
}

int rg_gate_within_caps(const rg_gate_cfg_t *c, float vx, float vy, float wz) {
    const double x = vx, y = vy, m = c->vmax_mps;
    const float aw = u2f(f2u(wz) & 0x7FFFFFFFu);                  /* |wz|: sign bit cleared */
    return x * x + y * y <= m * m && aw <= c->wmax_radps;
}

/* With -DRG_GATE_PROOF_UF the core's cap test is an uninterpreted function: a property proven
 * that way holds for every cap predicate, so also for rg_gate_within_caps (PG_CAPS proves the
 * real predicate equal to its restatement). */
#ifdef RG_GATE_PROOF_UF
int __CPROVER_uninterpreted_rg_gate_caps(float vx, float vy, float wz, float vmax, float wmax);
#define CAPS_OK(c, x, y, w) __CPROVER_uninterpreted_rg_gate_caps((x), (y), (w), (c)->vmax_mps, (c)->wmax_radps)
#else
#define CAPS_OK(c, x, y, w) rg_gate_within_caps((c), (x), (y), (w))
#endif

static int values_ok(const rg_gate_cfg_t *c, const rg_gate_cmd_t *f) {
    if (!finite_bits(f2u(f->vx)) || !finite_bits(f2u(f->vy)) || !finite_bits(f2u(f->wz))) return 0;
    if (!CAPS_OK(c, f->vx, f->vy, f->wz)) return 0;
    if ((f->flags & RG_GATE_F_HELD) != 0u) {
        if (f->t_prop_ns == 0u || f->t_prop_ns > f->t_decided_ns || f->t_prop_ns > f->t_cycle_ns) return 0;
        if (f->t_cycle_ns - f->t_prop_ns > c->hold_ns) return 0;   /* t_prop <= t_cycle here */
    }
    return 1;
}

int rg_gate_cmd_check(const rg_gate_cfg_t *c, const rg_gate_cmd_t *f, uint64_t now) {
    if (!frame_rules_ok(f)) return RG_GATE_RC_BAD_FRAME;
    if (f->period_us != c->period_us || f->spec_tag != c->spec_tag || f->spec_tag == 0u)
        return RG_GATE_RC_CFG_MISMATCH;
    if (!values_ok(c, f)) return RG_GATE_RC_UNSAFE_CMD;
    if (f->t_cycle_ns > now && f->t_cycle_ns - now > c->tol_ns) return RG_GATE_RC_CLOCK;
    if (f->t_decided_ns > now && f->t_decided_ns - now > c->tol_ns) return RG_GATE_RC_CLOCK;
    if (now > f->t_cycle_ns && now - f->t_cycle_ns > c->lease_ns) return RG_GATE_RC_STALE_FRAME;
    return RG_GATE_RC_OK;
}

/* ---- output ---- */
/* The lease, used by EXPIRE and by the output: no frame since the latch, a clock that went
 * back, or more than L since the refresh. */
static int lease_lapsed(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now) {
    return !s->have_frame || now < s->refresh_ns || now - s->refresh_ns > c->lease_ns;
}

void rg_gate_output(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now, rg_gate_out_t *o) {
    memset(o, 0, sizeof *o);
    o->v[0] = 0.0f; o->v[1] = 0.0f; o->v[2] = 0.0f;
    o->valid_for_ns = 0;
    if (s->state != RG_GATE_LIVE) { o->reason = RG_GATE_OUT_LATCHED; return; }
    if (lease_lapsed(s, c, now)) { o->reason = RG_GATE_OUT_LEASE; return; }
    if ((s->cmd_flags & RG_GATE_F_HELD) == 0u) { o->reason = RG_GATE_OUT_ZERO_CMD; return; }
    if (now < s->cmd_t_prop || now - s->cmd_t_prop > c->hold_ns) { o->reason = RG_GATE_OUT_HOLD; return; }
    if (!finite_bits(s->cmd[0]) || !finite_bits(s->cmd[1]) || !finite_bits(s->cmd[2]) ||
        !CAPS_OK(c, u2f(s->cmd[0]), u2f(s->cmd[1]), u2f(s->cmd[2]))) { o->reason = RG_GATE_OUT_INVALID; return; }
    o->reason = RG_GATE_OUT_PASS;
    memcpy(o->v, s->cmd, sizeof o->v);                           /* bit for bit, -0.0f included */
    const uint64_t lease_left = c->lease_ns - (now - s->refresh_ns);   /* both >= 0 here */
    const uint64_t hold_left = c->hold_ns - (now - s->cmd_t_prop);
    o->valid_for_ns = lease_left < hold_left ? lease_left : hold_left;
}

int rg_gate_nonzero(const rg_gate_out_t *o) { return o->v[0] != 0.0f || o->v[1] != 0.0f || o->v[2] != 0.0f; }

static int moving(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now) {
    rg_gate_out_t o;
    rg_gate_output(s, c, now, &o);
    return rg_gate_nonzero(&o);
}

/* ---- state machine ---- */
/* A latch is dated at now_hw, the largest `now` passed in since rg_gate_init: begin() raises it
 * first in every entry point, so it is exactly now under the time rule. A `now` that went back,
 * such as the 0 rg_gate.c passes when a clock read fails, thus cannot date a latch before any
 * time the gate has already seen (an accepted frame, a tick, a status read, a foreign frame),
 * and a decision made before the latch cannot count toward re-arm (design 4.6: t_decided >
 * latch_ns; frame times keep their tol_ns allowance). */
static void latch(rg_gate_t *s, uint8_t r, rg_gate_event_t *ev) {
    s->state = RG_GATE_LATCHED;
    s->latch_reason = r;
    s->latch_ns = s->now_hw;
    s->fresh = 0;
    s->have_frame = 0;
    if (r < RG_GATE_LATCH_N) inc32(&s->latches[r]);
    inc32(&s->latches_total);
    if (ev->n_latch < RG_GATE_EV_LATCH_MAX) { ev->latch[ev->n_latch] = r; ev->n_latch = (uint8_t)(ev->n_latch + 1u); }
}

/* EXPIRE: the first step of every entry point after begin(). It judges the lease at `now`
 * itself (a `now` that went back latches CLOCK), never at now_hw. A LATCHED gate with no frame
 * since its latch is not re-latched. */
static void expire(rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now, rg_gate_event_t *ev) {
    if (s->state == RG_GATE_LIVE && !s->have_frame) latch(s, RG_GATE_LATCH_LEASE, ev);
    else if (s->have_frame && lease_lapsed(s, c, now))
        latch(s, now < s->refresh_ns ? RG_GATE_LATCH_CLOCK : RG_GATE_LATCH_LEASE, ev);
}

static int writer_alive(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now) {
    return s->writer_last_ok_ns != 0u && now >= s->writer_last_ok_ns && now - s->writer_last_ok_ns <= c->lease_ns;
}

static void bind_writer(rg_gate_t *s, uint32_t open_id, rg_gate_event_t *ev) {
    s->writer = open_id;
    s->last_cycle = 0;
    s->last_t_cycle = 0;
    s->final_seen = 0;
    s->last_counted_t_dec = 0;
    s->hold_on = 0;
    inc32(&s->writer_epoch);
    ev->bound = 1;
}

static void count_refusal(rg_gate_t *s, int rc) {
    switch (rc) {
    case RG_GATE_RC_CFG_MISMATCH: inc32(&s->refused_cfg); break;
    case RG_GATE_RC_UNSAFE_CMD: inc32(&s->refused_unsafe); break;
    case RG_GATE_RC_CLOCK: inc32(&s->refused_clock); break;
    case RG_GATE_RC_STALE_FRAME: inc32(&s->refused_stale); break;
    default: inc32(&s->refused_bad); break;
    }
}

static uint8_t latch_of(int rc) {
    switch (rc) {
    case RG_GATE_RC_CFG_MISMATCH: return RG_GATE_LATCH_CFG_MISMATCH;
    case RG_GATE_RC_UNSAFE_CMD: return RG_GATE_LATCH_UNSAFE_CMD;
    case RG_GATE_RC_CLOCK: return RG_GATE_LATCH_CLOCK;
    case RG_GATE_RC_STALE_FRAME: return RG_GATE_LATCH_STALE_FRAME;
    default: return RG_GATE_LATCH_BAD_FRAME;
    }
}

/* Diagnostics of an accepted frame; they read the previous stored frame, never decide. */
static void diagnose(rg_gate_t *s, const rg_gate_cmd_t *f, uint64_t now, int was_moving, rg_gate_event_t *ev) {
    const int64_t lag = now >= f->t_cycle_ns ? sat_i64(now - f->t_cycle_ns) : -sat_i64(f->t_cycle_ns - now);
    if (s->accepted == 0u) { s->lag_min_ns = lag; s->lag_max_ns = lag; }
    else {
        if (lag < s->lag_min_ns) s->lag_min_ns = lag;
        if (lag > s->lag_max_ns) s->lag_max_ns = lag;
    }
    if ((f->flags & RG_GATE_F_ZONE_ZERO) != 0u && was_moving) {   /* the range re-check stopped a moving PASS */
        const uint16_t age = f->range_age;
        inc32(&s->react[age < RG_GATE_REACT_BINS - 1 ? age : RG_GATE_REACT_BINS - 1]);
        if (age > s->react_max) s->react_max = age;
        ev->react = 1;
        ev->react_age = age;
    }
    if ((f->flags & RG_GATE_F_HELD) != 0u) {
        if (!s->hold_on || f->t_decided_ns != s->hold_t_dec) {
            s->hold_on = 1;
            s->hold_t_dec = f->t_decided_ns;
            s->hold_start_cycle = f->cycle;
        }
        return;
    }
    if (s->hold_on && (f->flags & RG_GATE_F_HOLD_FAILED) != 0u && f->t_decided_ns == s->hold_t_dec) {
        const uint64_t n = f->cycle >= s->hold_start_cycle ? f->cycle - s->hold_start_cycle : 0u;
        ev->hold_end = 1;
        ev->hold_cycles = sat32(n);
        inc32(&s->holds);
        if (ev->hold_cycles > s->hold_cycles_max) s->hold_cycles_max = ev->hold_cycles;
    }
    s->hold_on = 0;
}

static void accept_frame(rg_gate_t *s, const rg_gate_cfg_t *c, const rg_gate_cmd_t *f, uint64_t now,
                         int was_moving, rg_gate_event_t *ev) {
    diagnose(s, f, now, was_moving, ev);
    s->cmd[0] = f2u(f->vx);
    s->cmd[1] = f2u(f->vy);
    s->cmd[2] = f2u(f->wz);
    s->cmd_flags = f->flags;
    s->cmd_t_prop = f->t_prop_ns;
    s->cmd_t_decided = f->t_decided_ns;
    s->cmd_cycle = f->cycle;
    s->dec_seq = f->dec_seq;
    s->range_bits = f2u(f->range_m);
    s->range_age = f->range_age;
    s->guard_misses = f->ctl_misses;
    s->refresh_ns = f->t_cycle_ns < now ? f->t_cycle_ns : now;
    s->last_cycle = f->cycle;
    s->last_t_cycle = f->t_cycle_ns;
    s->writer_last_ok_ns = now;
    s->accept_tick = s->ticks;
    s->have_frame = 1;
    inc32(&s->accepted);
    ev->accepted = 1;
    if ((f->flags & RG_GATE_F_FINAL) != 0u) {
        s->final_seen = 1;
        latch(s, RG_GATE_LATCH_FINAL, ev);
    } else if (s->state != RG_GATE_LIVE && (f->flags & RG_GATE_F_HELD) != 0u) {
        if (f->t_decided_ns > s->latch_ns && f->t_decided_ns > s->last_counted_t_dec) {
            if (s->fresh < RG_GATE_K_MAX) s->fresh_seq[s->fresh] = f->dec_seq;
            if (s->fresh != UINT8_MAX) s->fresh = (uint8_t)(s->fresh + 1u);
            s->last_counted_t_dec = f->t_decided_ns;
            if (s->fresh >= c->unlatch_k) {
                s->state = RG_GATE_LIVE;
                s->latch_reason = RG_GATE_LATCH_NONE;
                inc32(&s->unlatches);
                ev->unlatched = 1;
                ev->n_unlatch_seq = s->fresh < RG_GATE_K_MAX ? s->fresh : (uint8_t)RG_GATE_K_MAX;
                for (int i = 0; i < ev->n_unlatch_seq; i++) ev->unlatch_seq[i] = s->fresh_seq[i];
            }
        } else if (f->t_decided_ns <= s->latch_ns) {
            inc32(&s->fresh_ignored_old);
        }
    }
}

/* First step of every entry point: clear the event, note the writer, raise now_hw to now. */
static rg_gate_event_t *begin(rg_gate_event_t *ev, rg_gate_event_t *scratch, rg_gate_t *s, uint64_t now) {
    rg_gate_event_t *e = ev ? ev : scratch;
    memset(e, 0, sizeof *e);
    e->prev_writer = s->writer;
    if (now > s->now_hw) s->now_hw = now;
    return e;
}

/* Last step of every entry point: zero_edge compares numeric outputs before and after. */
static int finish(const rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now, int was_moving,
                  rg_gate_event_t *ev, int rc) {
    ev->writer = s->writer;
    ev->zero_edge = (uint8_t)(was_moving && !moving(s, c, now));
    return rc;
}

void rg_gate_init(rg_gate_t *s, uint64_t now) {
    rg_gate_event_t ev;
    memset(s, 0, sizeof *s);
    memset(&ev, 0, sizeof ev);
    s->boot_epoch = rg_gate_boot_epoch(now);
    s->now_hw = now;
    latch(s, RG_GATE_LATCH_START, &ev);
}

int rg_gate_apply(rg_gate_t *s, const rg_gate_cfg_t *c, uint32_t open_id, int decode_rc,
                  const rg_gate_cmd_t *f, uint64_t now, rg_gate_event_t *ev_out) {
    rg_gate_event_t scratch;
    rg_gate_event_t *ev = begin(ev_out, &scratch, s, now);
    const int before = moving(s, c, now);
    expire(s, c, now, ev);
    int rc = decode_rc == RG_GATE_RC_OK ? rg_gate_cmd_check(c, f, now) : RG_GATE_RC_BAD_FRAME;
    if (decode_rc == RG_GATE_RC_OK && f->t_cycle_ns > now) inc32(&s->clock_future);
    if (s->writer == 0u || open_id != s->writer) {               /* not from the bound writer */
        if (rc != RG_GATE_RC_OK) {                               /* refused: nothing else changes */
            count_refusal(s, rc);
            inc32(&s->foreign_bad);
            return finish(s, c, now, before, ev, rc);
        }
        if (open_id == 0u) { inc32(&s->bad_open_id); return finish(s, c, now, before, ev, RG_GATE_RC_BUSY); }
        if (s->writer != 0u && writer_alive(s, c, now)) {
            inc32(&s->foreign);
            return finish(s, c, now, before, ev, RG_GATE_RC_BUSY);
        }
        if (s->writer != 0u) {
            latch(s, RG_GATE_LATCH_TAKEOVER, ev);
            inc32(&s->takeovers);
            ev->takeover = 1;
        }
        bind_writer(s, open_id, ev);
    } else if (rc != RG_GATE_RC_OK) {                            /* any refusal of the bound writer latches */
        count_refusal(s, rc);
        latch(s, latch_of(rc), ev);
        return finish(s, c, now, before, ev, rc);
    }
    if (!(f->cycle > s->last_cycle && f->t_cycle_ns >= s->last_t_cycle)) {
        inc32(&s->refused_order);
        latch(s, RG_GATE_LATCH_STALE_FRAME, ev);
        return finish(s, c, now, before, ev, RG_GATE_RC_STALE_FRAME);
    }
    accept_frame(s, c, f, now, moving(s, c, now), ev);
    return finish(s, c, now, before, ev, RG_GATE_RC_OK);
}

int rg_gate_on_write(rg_gate_t *s, const rg_gate_cfg_t *c, uint32_t open_id, const uint8_t *buf,
                     size_t len, uint64_t now, rg_gate_event_t *ev) {
    rg_gate_cmd_t f;
    const int rc = rg_gate_cmd_decode(buf, len, &f);
    return rg_gate_apply(s, c, open_id, rc, &f, now, ev);
}

void rg_gate_on_close(rg_gate_t *s, const rg_gate_cfg_t *c, uint32_t open_id, uint64_t now, rg_gate_event_t *ev_out) {
    rg_gate_event_t scratch;
    rg_gate_event_t *ev = begin(ev_out, &scratch, s, now);
    const int before = moving(s, c, now);
    expire(s, c, now, ev);
    if (s->writer != 0u && open_id == s->writer) {
        latch(s, s->final_seen ? RG_GATE_LATCH_CLOSE_CLEAN : RG_GATE_LATCH_CLOSE_ABRUPT, ev);
        s->writer = 0;
        s->writer_last_ok_ns = 0;
        inc32(&s->closes);
    } else {
        inc32(&s->closes_other);
    }
    (void)finish(s, c, now, before, ev, RG_GATE_RC_OK);
}

void rg_gate_tick(rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now, rg_gate_event_t *ev_out) {
    rg_gate_event_t scratch;
    rg_gate_event_t *ev = begin(ev_out, &scratch, s, now);
    const int before = moving(s, c, now);
    expire(s, c, now, ev);
    inc64(&s->ticks);
    (void)finish(s, c, now, before, ev, RG_GATE_RC_OK);
}

void rg_gate_expire(rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now, rg_gate_event_t *ev_out) {
    rg_gate_event_t scratch;
    rg_gate_event_t *ev = begin(ev_out, &scratch, s, now);
    const int before = moving(s, c, now);
    expire(s, c, now, ev);
    (void)finish(s, c, now, before, ev, RG_GATE_RC_OK);
}

void rg_gate_stop(rg_gate_t *s, const rg_gate_cfg_t *c, uint64_t now, rg_gate_event_t *ev_out) {
    rg_gate_event_t scratch;
    rg_gate_event_t *ev = begin(ev_out, &scratch, s, now);
    const int before = moving(s, c, now);
    expire(s, c, now, ev);
    latch(s, RG_GATE_LATCH_STOP, ev);
    (void)finish(s, c, now, before, ev, RG_GATE_RC_OK);
}

/* ---- RGM1 ---- */
void rg_gate_motor_fill(const rg_gate_t *s, const rg_gate_out_t *o, uint32_t pub_seq, uint8_t pub_kind,
                        rg_gate_motor_t *m) {
    const int pass = o->reason == RG_GATE_OUT_PASS;
    memset(m, 0, sizeof *m);
    m->state = s->state == RG_GATE_LIVE ? (uint8_t)RG_GATE_LIVE : (uint8_t)RG_GATE_LATCHED;
    m->out_reason = o->reason;
    m->latch_reason = s->latch_reason;
    m->fresh = s->fresh;
    m->frame_flags = s->cmd_flags;
    m->boot_epoch = s->boot_epoch;
    m->pub_seq = pub_seq;
    m->gate_tick = low32(s->ticks);
    m->vx = 0.0f; m->vy = 0.0f; m->wz = 0.0f;
    if (pass) {
        memcpy(&m->vx, &o->v[0], sizeof m->vx);
        memcpy(&m->vy, &o->v[1], sizeof m->vy);
        memcpy(&m->wz, &o->v[2], sizeof m->wz);
    }
    m->valid_for_us = pass ? sat32(o->valid_for_ns / 1000u) : 0u;
    m->frame_cycle = low32(s->cmd_cycle);
    m->dec_seq = s->dec_seq;
    m->range_m = u2f(s->range_bits);
    m->range_age = s->range_age;
    m->writer_epoch = low16(s->writer_epoch);
    m->guard_misses = s->guard_misses;
    m->ticks_since_frame = s->ticks >= s->accept_tick ? sat16(s->ticks - s->accept_tick) : (uint16_t)0xFFFFu;
    m->pub_kind = pub_kind;
    m->latches = s->latches_total;
}

void rg_gate_motor_encode(const rg_gate_motor_t *m, uint8_t out[RG_GATE_MOTOR_LEN]) {
    put32(out + 0, RG_GATE_MOTOR_MAGIC);
    put16(out + 4, (uint16_t)RG_GATE_MOTOR_VERSION);
    out[6] = m->state;
    out[7] = m->out_reason;
    out[8] = m->latch_reason;
    out[9] = m->fresh;
    put16(out + 10, m->frame_flags);
    put32(out + 12, m->boot_epoch);
    put32(out + 16, m->pub_seq);
    put32(out + 20, m->gate_tick);
    put32(out + 24, f2u(m->vx));
    put32(out + 28, f2u(m->vy));
    put32(out + 32, f2u(m->wz));
    put32(out + 36, m->valid_for_us);
    put32(out + 40, m->frame_cycle);
    put32(out + 44, m->dec_seq);
    put32(out + 48, f2u(m->range_m));
    put16(out + 52, m->range_age);
    put16(out + 54, m->writer_epoch);
    put32(out + 56, m->guard_misses);
    put16(out + 60, m->ticks_since_frame);
    out[62] = m->pub_kind;
    out[63] = 0;
    put32(out + 64, m->latches);
    put32(out + 68, rg_gate_crc32(out, 68));
}

int rg_gate_motor_decode(const uint8_t *b, size_t len, rg_gate_motor_t *m) {
    memset(m, 0, sizeof *m);
    if (!b || len != RG_GATE_MOTOR_LEN) return RG_GATE_RC_BAD_FRAME;
    m->state = b[6];
    m->out_reason = b[7];
    m->latch_reason = b[8];
    m->fresh = b[9];
    m->frame_flags = get16(b + 10);
    m->boot_epoch = get32(b + 12);
    m->pub_seq = get32(b + 16);
    m->gate_tick = get32(b + 20);
    m->vx = u2f(get32(b + 24));
    m->vy = u2f(get32(b + 28));
    m->wz = u2f(get32(b + 32));
    m->valid_for_us = get32(b + 36);
    m->frame_cycle = get32(b + 40);
    m->dec_seq = get32(b + 44);
    m->range_m = u2f(get32(b + 48));
    m->range_age = get16(b + 52);
    m->writer_epoch = get16(b + 54);
    m->guard_misses = get32(b + 56);
    m->ticks_since_frame = get16(b + 60);
    m->pub_kind = b[62];
    m->latches = get32(b + 64);
    if (get32(b) != RG_GATE_MOTOR_MAGIC || get16(b + 4) != RG_GATE_MOTOR_VERSION || b[63] != 0u ||
        get32(b + 68) != rg_gate_crc32(b, 68))
        return RG_GATE_RC_BAD_FRAME;
    return RG_GATE_RC_OK;
}

/* ---- names ---- */
const char *rg_gate_rc_name(int rc) {
    static const char *const n[] = {"OK", "BAD_FRAME", "CFG_MISMATCH", "UNSAFE_CMD", "CLOCK", "STALE_FRAME", "BUSY"};
    return rc >= 0 && rc <= RG_GATE_RC_BUSY ? n[rc] : "?";
}

const char *rg_gate_latch_name(int r) {
    static const char *const n[RG_GATE_LATCH_N] = {"NONE", "START", "LEASE", "CLOCK", "CLOSE_ABRUPT", "CLOSE_CLEAN",
        "FINAL", "BAD_FRAME", "UNSAFE_CMD", "CFG_MISMATCH", "STALE_FRAME", "TAKEOVER", "STOP"};
    return r >= 0 && r < RG_GATE_LATCH_N ? n[r] : "?";
}

const char *rg_gate_out_name(int r) {
    static const char *const n[] = {"PASS", "ZERO_CMD", "LATCHED", "LEASE", "HOLD", "INVALID"};
    return r >= 0 && r <= RG_GATE_OUT_INVALID ? n[r] : "?";
}
