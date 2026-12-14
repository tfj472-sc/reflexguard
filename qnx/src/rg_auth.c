/*
 * rg_auth.c -- SHA-256, HMAC-SHA256 and proposal tag sign/verify for ReflexGuard.
 * Written from FIPS 180-4 / RFC 2104 for this project; released to the public domain.
 * C99, no malloc, no I/O, no global mutable state (safe to call from any thread).
 */
#include "rg_auth.h"
#include <string.h>

/* ------------------------------------------------------------------ SHA-256 */
static const uint32_t K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};

#define ROR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))

static void sha256_block(uint32_t h[8], const uint8_t p[64]) {
    uint32_t w[64], a, b, c, d, e, f, g, hh;
    int i;
    for (i = 0; i < 16; i++)
        w[i] = (uint32_t)p[4 * i] << 24 | (uint32_t)p[4 * i + 1] << 16 | (uint32_t)p[4 * i + 2] << 8 | (uint32_t)p[4 * i + 3];
    for (i = 16; i < 64; i++) {
        uint32_t s0 = ROR(w[i - 15], 7) ^ ROR(w[i - 15], 18) ^ (w[i - 15] >> 3);
        uint32_t s1 = ROR(w[i - 2], 17) ^ ROR(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    a = h[0]; b = h[1]; c = h[2]; d = h[3]; e = h[4]; f = h[5]; g = h[6]; hh = h[7];
    for (i = 0; i < 64; i++) {
        uint32_t S1 = ROR(e, 6) ^ ROR(e, 11) ^ ROR(e, 25);
        uint32_t ch = (e & f) ^ (~e & g);
        uint32_t t1 = hh + S1 + ch + K[i] + w[i];
        uint32_t S0 = ROR(a, 2) ^ ROR(a, 13) ^ ROR(a, 22);
        uint32_t mj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + mj;
        hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
}

void rg_sha256_init(rg_sha256_ctx *c) {
    static const uint32_t iv[8] = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                                   0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    memcpy(c->h, iv, sizeof iv);
    c->nbytes = 0;
    c->nbuf = 0;
}

void rg_sha256_update(rg_sha256_ctx *c, const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    c->nbytes += len;
    if (c->nbuf) {
        size_t take = 64 - c->nbuf;
        if (take > len) take = len;
        memcpy(c->buf + c->nbuf, p, take);
        c->nbuf += take; p += take; len -= take;
        if (c->nbuf < 64) return;
        sha256_block(c->h, c->buf);
        c->nbuf = 0;
    }
    while (len >= 64) { sha256_block(c->h, p); p += 64; len -= 64; }
    if (len) { memcpy(c->buf, p, len); c->nbuf = len; }
}

void rg_sha256_final(rg_sha256_ctx *c, uint8_t out[32]) {
    uint64_t bits = c->nbytes * 8u;
    uint8_t pad[72];
    size_t padlen = (c->nbuf < 56) ? 56 - c->nbuf : 120 - c->nbuf;
    int i;
    memset(pad, 0, sizeof pad);
    pad[0] = 0x80;
    for (i = 0; i < 8; i++) pad[padlen + (size_t)i] = (uint8_t)(bits >> (56 - 8 * i));
    {
        uint64_t n = c->nbytes; /* update() would count the padding; restore afterwards */
        rg_sha256_update(c, pad, padlen + 8);
        c->nbytes = n;
    }
    for (i = 0; i < 8; i++) {
        out[4 * i] = (uint8_t)(c->h[i] >> 24); out[4 * i + 1] = (uint8_t)(c->h[i] >> 16);
        out[4 * i + 2] = (uint8_t)(c->h[i] >> 8); out[4 * i + 3] = (uint8_t)c->h[i];
    }
    memset(c, 0, sizeof *c);
}

void rg_sha256(const void *data, size_t len, uint8_t out[32]) {
    rg_sha256_ctx c;
    rg_sha256_init(&c);
    rg_sha256_update(&c, data, len);
    rg_sha256_final(&c, out);
}

void rg_hmac_sha256(const uint8_t *key, size_t key_len, const void *msg, size_t msg_len, uint8_t out[32]) {
    uint8_t k[64], pad[64], inner[32];
    rg_sha256_ctx c;
    size_t i;
    memset(k, 0, sizeof k);
    if (key_len > 64) rg_sha256(key, key_len, k);
    else if (key_len) memcpy(k, key, key_len);
    for (i = 0; i < 64; i++) pad[i] = (uint8_t)(k[i] ^ 0x36);
    rg_sha256_init(&c); rg_sha256_update(&c, pad, 64); rg_sha256_update(&c, msg, msg_len); rg_sha256_final(&c, inner);
    for (i = 0; i < 64; i++) pad[i] = (uint8_t)(k[i] ^ 0x5c);
    rg_sha256_init(&c); rg_sha256_update(&c, pad, 64); rg_sha256_update(&c, inner, 32); rg_sha256_final(&c, out);
    { volatile uint8_t *v = k; for (i = 0; i < 64; i++) v[i] = 0; }
    { volatile uint8_t *v = pad; for (i = 0; i < 64; i++) v[i] = 0; }
}

int rg_auth_ct_equal(const uint8_t *a, const uint8_t *b, size_t n) {
    volatile uint8_t acc = 0;
    size_t i;
    for (i = 0; i < n; i++) acc |= (uint8_t)(a[i] ^ b[i]);
    /* map 0 -> 1, nonzero -> 0 without a data-dependent branch */
    return (int)(1u & (((unsigned)acc - 1u) >> 8));
}

/* ------------------------------------------------------------------ keyring */
void rg_keyring_init(rg_keyring_t *kr) { if (kr) memset(kr, 0, sizeof *kr); }

void rg_keyring_wipe(rg_keyring_t *kr) {
    if (!kr) return;
    volatile uint8_t *v = (volatile uint8_t *)kr;
    for (size_t i = 0; i < sizeof *kr; i++) v[i] = 0;
}

int rg_keyring_set(rg_keyring_t *kr, uint8_t key_id, uint8_t source, const uint8_t *key, size_t len) {
    if (!kr || !key || key_id >= RG_AUTH_MAX_KEYS || len < RG_AUTH_KEY_MIN || len > RG_AUTH_KEY_MAX) return -1;
    /* scene-text-derived commands and unknown channels must never be able to authenticate */
    if (source != RG_AUTH_SRC_OPERATOR && source != RG_AUTH_SRC_PLANNER) return -2;
    rg_auth_key_t *s = &kr->slot[key_id];
    memset(s, 0, sizeof *s);
    memcpy(s->key, key, len);
    s->len = (uint8_t)len;
    s->source = source;
    s->in_use = 1;
    return 0;
}

static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static int is_space(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

int rg_keyring_parse_line(rg_keyring_t *kr, const char *line) {
    if (!kr || !line) return -1;
    const char *p = line;
    while (is_space(*p)) p++;
    if (*p == '\0' || *p == '#') return 1;
    /* key_id */
    unsigned id = 0; int nd = 0;
    while (*p >= '0' && *p <= '9' && nd < 4) { id = id * 10u + (unsigned)(*p - '0'); p++; nd++; }
    if (!nd || !is_space(*p) || id >= RG_AUTH_MAX_KEYS) return -1;
    while (is_space(*p)) p++;
    /* source */
    int src;
    if (!strncmp(p, "operator", 8) && is_space(p[8])) { src = RG_AUTH_SRC_OPERATOR; p += 8; }
    else if (!strncmp(p, "planner", 7) && is_space(p[7])) { src = RG_AUTH_SRC_PLANNER; p += 7; }
    else if (*p >= '0' && *p <= '9' && is_space(p[1])) { src = *p - '0'; p += 1; }
    else return -2; /* scene_text / unknown / anything else cannot hold a key */
    while (is_space(*p)) p++;
    /* hex key */
    uint8_t key[RG_AUTH_KEY_MAX]; size_t n = 0; int bad = 0;
    while (*p && !is_space(*p)) {
        int hi = hexval(p[0]), lo = p[1] ? hexval(p[1]) : -1;
        /* no early return: a plain memset of the dead local is removed by the optimiser (seen at
         * -O2), which left the decoded key bytes on the stack; fall through to the volatile wipe */
        if (hi < 0 || lo < 0 || n >= sizeof key) { bad = 1; break; }
        key[n++] = (uint8_t)(hi << 4 | lo); p += 2;
    }
    while (is_space(*p)) p++;
    int r = (bad || *p) ? -1 : rg_keyring_set(kr, (uint8_t)id, (uint8_t)src, key, n);
    { volatile uint8_t *v = key; for (size_t i = 0; i < sizeof key; i++) v[i] = 0; }
    return r;
}

/* ------------------------------------------------------------------ packets */
static uint32_t crc32_ieee(const uint8_t *p, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

/* Only a slot that rg_keyring_set() could have written is usable. rg_keyring_t is a public
 * struct, so a corrupted or hand-filled keyring must not make compute_tag() read past slot.key
 * (len > 64) or let a key vouch for scene_text/unknown. */
static int slot_usable(const rg_auth_key_t *s) {
    return s->in_use && s->len >= RG_AUTH_KEY_MIN && s->len <= RG_AUTH_KEY_MAX &&
           (s->source == RG_AUTH_SRC_OPERATOR || s->source == RG_AUTH_SRC_PLANNER);
}

static void compute_tag(const rg_auth_key_t *s, const uint8_t pkt[64], uint8_t tag[RG_AUTH_TAG_LEN]) {
    uint8_t mac[32];
    rg_hmac_sha256(s->key, s->len, pkt, RG_AUTH_MAC_LEN, mac);
    memcpy(tag, mac, RG_AUTH_TAG_LEN);
    { volatile uint8_t *v = mac; for (int i = 0; i < 32; i++) v[i] = 0; }
}

int rg_auth_sign(uint8_t pkt[64], const rg_keyring_t *kr, uint8_t key_id) {
    if (!pkt || !kr) return RG_AUTH_ERR_ARG;
    if (key_id >= RG_AUTH_MAX_KEYS || !slot_usable(&kr->slot[key_id])) return RG_AUTH_ERR_KEY_ID;
    const rg_auth_key_t *s = &kr->slot[key_id];
    if (pkt[28] != s->source) return RG_AUTH_ERR_SOURCE_MISMATCH; /* a key signs only its own label */
    pkt[RG_AUTH_OFF_KEY_ID] = key_id;
    pkt[RG_AUTH_OFF_FLAGS] = RG_AUTH_FLAG_TAG;
    pkt[RG_AUTH_OFF_RSVD] = 0;
    pkt[RG_AUTH_OFF_RSVD + 1] = 0;
    compute_tag(s, pkt, pkt + RG_AUTH_OFF_TAG);
    uint32_t c = crc32_ieee(pkt, 60);
    pkt[60] = (uint8_t)c; pkt[61] = (uint8_t)(c >> 8); pkt[62] = (uint8_t)(c >> 16); pkt[63] = (uint8_t)(c >> 24);
    return RG_AUTH_OK;
}

int rg_auth_verify(const uint8_t pkt[64], const rg_keyring_t *kr, int *source_out) {
    int dummy;
    if (!source_out) source_out = &dummy;
    *source_out = RG_AUTH_SRC_UNKNOWN;
    if (!pkt || !kr) return RG_AUTH_ERR_ARG;
    if (!(pkt[RG_AUTH_OFF_FLAGS] & RG_AUTH_FLAG_TAG)) return RG_AUTH_ERR_NO_TAG;
    uint8_t key_id = pkt[RG_AUTH_OFF_KEY_ID];
    if (key_id >= RG_AUTH_MAX_KEYS || !slot_usable(&kr->slot[key_id])) return RG_AUTH_ERR_KEY_ID;
    if (pkt[RG_AUTH_OFF_RSVD] | pkt[RG_AUTH_OFF_RSVD + 1]) return RG_AUTH_ERR_RESERVED;
    const rg_auth_key_t *s = &kr->slot[key_id];
    uint8_t want[RG_AUTH_TAG_LEN];
    compute_tag(s, pkt, want);
    int ok = rg_auth_ct_equal(want, pkt + RG_AUTH_OFF_TAG, RG_AUTH_TAG_LEN);
    { volatile uint8_t *v = want; for (int i = 0; i < RG_AUTH_TAG_LEN; i++) v[i] = 0; }
    if (!ok) return RG_AUTH_ERR_BAD_TAG;
    /* The tag is genuine; now the label must be the one this key is allowed to assert.
     * (The source byte is inside the MAC span, so it cannot have been altered in transit.) */
    if (pkt[28] != s->source) return RG_AUTH_ERR_SOURCE_MISMATCH;
    *source_out = s->source;
    return RG_AUTH_OK;
}

const char *rg_auth_status_name(int st) {
    switch (st) {
    case RG_AUTH_OK: return "AUTH_OK";
    case RG_AUTH_ERR_ARG: return "AUTH_ERR_ARG";
    case RG_AUTH_ERR_NO_TAG: return "AUTH_NO_TAG";
    case RG_AUTH_ERR_KEY_ID: return "AUTH_BAD_KEY_ID";
    case RG_AUTH_ERR_BAD_TAG: return "AUTH_BAD_TAG";
    case RG_AUTH_ERR_SOURCE_MISMATCH: return "AUTH_SOURCE_MISMATCH";
    case RG_AUTH_ERR_RESERVED: return "AUTH_RESERVED_NONZERO";
    default: return "AUTH_?";
    }
}
