/*
 * fuzz_auth.c - fuzzer of the authentication paths (qnx/src/rg_auth.c, qnx/src/rg_linkauth.c).
 *
 * Random and hand-corrupted keyrings, proposal packets, link datagrams and keyfile lines. Every
 * packet, datagram and line is a heap block of exactly its length (ASan sees any overread or
 * overwrite). Each result is compared with a restatement of the rules in rg_auth.h and
 * rg_linkauth.h whose HMAC comes from the system library where there is one (CommonCrypto on
 * macOS); elsewhere it is rg_hmac_sha256 itself, so there the tags are only self-consistent:
 *   A  rg_auth_verify == the restated rules (status and source_out) on signed, bit-flipped,
 *      re-keyed, re-labelled and random packets; a signed packet with any bit of bytes 0..59
 *      flipped, verified with a flipped key, or with its key bound to the other source, fails
 *   S  rg_auth_sign writes exactly bytes 48..63 (key_id, flag, reserved 0, tag, CRC) or nothing
 *   L  rg_link_sign / rg_link_verify == the restated rules (length, tag, strictly rising t_ns,
 *      window); a signed datagram with any bit flipped is refused, a replay is OLD, and the
 *      receiver's last_t_ns changes only on OK
 *   P  rg_keyring_parse_line == a token-based restatement; the keyring changes only on 0
 *   H  SHA-256 streamed in random pieces and HMAC-SHA256 with 0..200-byte keys == the oracle;
 *      rg_auth_ct_equal == (memcmp == 0)
 *
 *   cc -std=c99 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all \
 *      qnx/src/rg_auth.c qnx/src/rg_linkauth.c tests/fuzz/fuzz_auth.c -o build/fuzz_auth
 *   build/fuzz_auth [iterations=1000000] [seed=1]          exit 0 iff no violation
 */
#include "../../qnx/src/rg_auth.h"
#include "../../qnx/src/rg_linkauth.h"
#include "fuzz_util.h"

#if defined(__APPLE__) && !defined(FZ_SELF_ORACLE)   /* -DFZ_SELF_ORACLE tries the other branch */
#include <CommonCrypto/CommonDigest.h>
#include <CommonCrypto/CommonHMAC.h>
#define ORACLE "CommonCrypto"
static void o_hmac(const uint8_t *k, size_t kl, const uint8_t *m, size_t ml, uint8_t out[32]) { CCHmac(kCCHmacAlgSHA256, k, kl, m, ml, out); }
static void o_sha(const uint8_t *m, size_t ml, uint8_t out[32]) { CC_SHA256(m, (CC_LONG)ml, out); }
#else
#define ORACLE "rg_hmac_sha256 itself (self-consistency only)"
static void o_hmac(const uint8_t *k, size_t kl, const uint8_t *m, size_t ml, uint8_t out[32]) { rg_hmac_sha256(k, kl, m, ml, out); }
static void o_sha(const uint8_t *m, size_t ml, uint8_t out[32]) { rg_sha256(m, ml, out); }
#endif

static int P_A, P_S, P_L, P_P, P_H;
static long n_verify_ok, n_forged, n_link_ok, n_link_bad, n_parse_ok, n_parse_err;

static uint8_t *heap_copy(const void *p, size_t n) {
    uint8_t *b = malloc(n ? n : 1);
    if (!b) abort();
    if (n) memcpy(b, p, n);
    return b;
}
static void fill(uint8_t *p, size_t n) { for (size_t i = 0; i < n; i++) p[i] = (uint8_t)fz_r32(); }
static uint32_t g32le(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

/* ---- keyring ---- */
static int ref_usable(const rg_auth_key_t *s) {
    return s->in_use != 0 && s->len >= RG_AUTH_KEY_MIN && s->len <= RG_AUTH_KEY_MAX && s->source <= RG_AUTH_SRC_PLANNER;
}

static void random_keyring(rg_keyring_t *kr, long it) {
    rg_keyring_init(kr);
    for (uint8_t i = 0; i < RG_AUTH_MAX_KEYS; i++) {
        const uint64_t r = fz_below(100);
        if (r < 20) continue;   /* empty */
        uint8_t key[RG_AUTH_KEY_MAX];
        fill(key, sizeof key);
        const size_t len = fz_chance(200) ? (fz_chance(500) ? RG_AUTH_KEY_MIN : RG_AUTH_KEY_MAX) : RG_AUTH_KEY_MIN + fz_below(49);
        if (rg_keyring_set(kr, i, (uint8_t)fz_below(2), key, len) != 0) fz_bad(P_P, it, "rg_keyring_set refused a valid key");
        if (r >= 88) {   /* corrupted by hand: rg_keyring_t is a public struct */
            rg_auth_key_t *s = &kr->slot[i];
            switch (fz_below(4)) {
            case 0: s->len = (uint8_t)fz_r32(); break;
            case 1: s->source = (uint8_t)fz_r32(); break;
            case 2: s->in_use = (uint8_t)fz_below(3); break;
            default: s->len = (uint8_t)fz_below(RG_AUTH_KEY_MIN); break;
            }
        }
    }
}

/* ---- proposal tags ---- */
static int ref_verify(const uint8_t *pkt, const rg_keyring_t *kr, int *src) {
    *src = RG_AUTH_SRC_UNKNOWN;
    if (!(pkt[RG_AUTH_OFF_FLAGS] & RG_AUTH_FLAG_TAG)) return RG_AUTH_ERR_NO_TAG;
    const unsigned id = pkt[RG_AUTH_OFF_KEY_ID];
    if (id >= RG_AUTH_MAX_KEYS || !ref_usable(&kr->slot[id])) return RG_AUTH_ERR_KEY_ID;
    if (pkt[RG_AUTH_OFF_RSVD] != 0 || pkt[RG_AUTH_OFF_RSVD + 1] != 0) return RG_AUTH_ERR_RESERVED;
    uint8_t mac[32];
    o_hmac(kr->slot[id].key, kr->slot[id].len, pkt, RG_AUTH_MAC_LEN, mac);
    if (memcmp(mac, pkt + RG_AUTH_OFF_TAG, RG_AUTH_TAG_LEN) != 0) return RG_AUTH_ERR_BAD_TAG;
    if (pkt[28] != kr->slot[id].source) return RG_AUTH_ERR_SOURCE_MISMATCH;
    *src = kr->slot[id].source;
    return RG_AUTH_OK;
}

static void auth_case(long it) {
    rg_keyring_t kr;
    random_keyring(&kr, it);
    uint8_t *pkt = malloc(64);
    if (!pkt) abort();
    fill(pkt, 64);
    const uint8_t id = fz_chance(900) ? (uint8_t)fz_below(RG_AUTH_MAX_KEYS) : (uint8_t)fz_r32();
    pkt[28] = fz_chance(850) ? (uint8_t)fz_below(4) : (uint8_t)fz_r32();
    if (id < RG_AUTH_MAX_KEYS && fz_chance(600)) pkt[28] = kr.slot[id].source;   /* mostly its own label */
    uint8_t before[64];
    memcpy(before, pkt, 64);

    const rg_auth_key_t *s = id < RG_AUTH_MAX_KEYS ? &kr.slot[id] : NULL;
    const int want = !s || !ref_usable(s) ? RG_AUTH_ERR_KEY_ID : pkt[28] != s->source ? RG_AUTH_ERR_SOURCE_MISMATCH : RG_AUTH_OK;
    const int rs = rg_auth_sign(pkt, &kr, id);
    if (rs != want) fz_bad(P_S, it, "rg_auth_sign status differs from the rules");
    if (rs != RG_AUTH_OK && memcmp(pkt, before, 64) != 0) fz_bad(P_S, it, "rg_auth_sign changed a packet it refused");
    const int is_signed = rs == RG_AUTH_OK;
    if (is_signed) {
        uint8_t mac[32];
        o_hmac(s->key, s->len, pkt, RG_AUTH_MAC_LEN, mac);
        if (memcmp(pkt, before, 48) != 0 || pkt[48] != id || pkt[49] != RG_AUTH_FLAG_TAG || pkt[50] || pkt[51] ||
            memcmp(pkt + 52, mac, 8) != 0 || g32le(pkt + 60) != fz_crc32(pkt, 60))
            fz_bad(P_S, it, "rg_auth_sign did not write exactly key_id, flag, reserved 0, tag and CRC");
    }

    /* a mutation, then verify against the rules */
    rg_keyring_t kv = kr;
    int must_fail = 0, must_be = 1;   /* must_be: the expected status when signed (1 = none) */
    switch (fz_below(8)) {
    case 0: break;
    case 1: pkt[fz_below(60)] ^= (uint8_t)(1u << fz_below(8)); must_fail = is_signed; break;
    case 2: for (uint64_t j = 1 + fz_below(8); j > 0; j--) pkt[fz_below(64)] = (uint8_t)fz_r32(); break;
    case 3: pkt[60 + fz_below(4)] ^= (uint8_t)(1u << fz_below(8)); break;   /* the CRC is not verify's job */
    case 4:
        if (is_signed) { kv.slot[id].key[fz_below(s->len)] ^= (uint8_t)(1u << fz_below(8)); must_be = RG_AUTH_ERR_BAD_TAG; }
        break;
    case 5:
        if (is_signed) { kv.slot[id].source ^= 1u; must_be = RG_AUTH_ERR_SOURCE_MISMATCH; }
        break;
    case 6: pkt[49] |= RG_AUTH_FLAG_TAG; pkt[50] = 0; pkt[51] = 0; pkt[48] = (uint8_t)fz_below(RG_AUTH_MAX_KEYS); break;
    default: pkt[48] = (uint8_t)fz_r32(); must_fail = is_signed && pkt[48] != id && !(pkt[48] < RG_AUTH_MAX_KEYS &&
                 memcmp(&kr.slot[pkt[48]], &kr.slot[id], sizeof kr.slot[id]) == 0); break;
    }
    int src = -7, rsrc = -7;
    const int rv = rg_auth_verify(pkt, &kv, &src), ref = ref_verify(pkt, &kv, &rsrc);
    if ((rv != ref || src != rsrc) && fz_bad(P_A, it, "rg_auth_verify differs from the rules"))
        printf("    verify %s source %d, rules %s source %d\n", rg_auth_status_name(rv), src, rg_auth_status_name(ref), rsrc);
    n_verify_ok += rv == RG_AUTH_OK;
    n_forged += must_fail || must_be != 1;
    if (must_fail && rv == RG_AUTH_OK) fz_bad(P_A, it, "a signed packet changed in bytes 0..59 still verified");
    if (must_be != 1 && rv != must_be) fz_bad(P_A, it, "a wrong key or a re-labelled key did not give its status");
    free(pkt);
}

/* ---- link tags ---- */
static uint64_t le64(const uint8_t *p) { uint64_t t = 0; for (int i = 7; i >= 0; i--) t = t << 8 | p[i]; return t; }

static int ref_link_verify(uint64_t *last, const uint8_t key[32], const uint8_t *b, size_t n, size_t base, uint64_t now, int64_t win) {
    if (base > RG_LINK_MAX_BASE || n != base + RG_LINK_TRAILER) return RG_LINK_ERR_LEN;
    uint8_t mac[32];
    o_hmac(key, RG_LINK_KEY_LEN, b, base + 8, mac);
    if (memcmp(mac, b + base + 8, 8) != 0) return RG_LINK_ERR_TAG;
    const uint64_t t = le64(b + base);
    if (t <= *last) return RG_LINK_ERR_OLD;
    if (win >= 0 && (now > t ? now - t : t - now) > (uint64_t)win) return RG_LINK_ERR_SKEW;
    *last = t;
    return RG_LINK_OK;
}

static uint64_t some_time(void) {
    switch (fz_below(4)) {
    case 0: return fz_below(1000);
    case 1: return 1700000000000000000ull + fz_below(1ull << 50);
    case 2: return fz_rnd() >> 1;
    default: return UINT64_MAX - (1ull << 40) - fz_below(1ull << 40);   /* the sender's +1 never wraps here */
    }
}

static void link_case(long it) {
    rg_link_t tx, rx;
    fill(tx.key, RG_LINK_KEY_LEN);
    tx.last_t_ns = some_time();
    rx = tx;
    rx.last_t_ns = fz_chance(500) ? 0u : fz_chance(500) ? tx.last_t_ns : some_time();
    const size_t base = fz_chance(970) ? (size_t)fz_below(RG_LINK_MAX_BASE + 1) : RG_LINK_MAX_BASE + 1 + (size_t)fz_below(20);
    uint8_t *buf = malloc(base + RG_LINK_TRAILER);
    if (!buf) abort();
    fill(buf, base + RG_LINK_TRAILER);
    uint8_t *before = heap_copy(buf, base + RG_LINK_TRAILER);
    const uint64_t t_in = fz_chance(500) ? tx.last_t_ns + 1 + fz_below(1000) : fz_chance(500) ? tx.last_t_ns - fz_below(3) : some_time();
    const uint64_t last0 = tx.last_t_ns, t_out = t_in <= last0 ? last0 + 1 : t_in;
    const size_t rl = rg_link_sign(&tx, buf, base, t_in);
    if (base > RG_LINK_MAX_BASE) {
        if (rl != 0 || tx.last_t_ns != last0 || memcmp(buf, before, base + RG_LINK_TRAILER) != 0)
            fz_bad(P_L, it, "rg_link_sign took an over-long datagram");
    } else {
        uint8_t mac[32];
        o_hmac(tx.key, RG_LINK_KEY_LEN, buf, base + 8, mac);
        if (rl != base + RG_LINK_TRAILER || tx.last_t_ns != t_out || le64(buf + base) != t_out ||
            memcmp(buf + base + 8, mac, 8) != 0 || memcmp(buf, before, base) != 0)
            fz_bad(P_L, it, "rg_link_sign did not write t_ns (raised past the last) and the tag");
    }
    free(before);

    /* the receiver: a copy of exactly n bytes, maybe a flipped bit, a wrong length or base, a flipped key */
    size_t n = base + RG_LINK_TRAILER, vbase = base;
    const uint64_t m = fz_below(10);
    if (m == 0) n = (size_t)fz_below(base + RG_LINK_TRAILER + 3);
    else if (m == 1) vbase = fz_chance(500) ? base + 1 : (base ? base - 1 : 0);
    uint8_t *rb = malloc(n ? n : 1);
    if (!rb) abort();
    for (size_t j = 0; j < n; j++) rb[j] = j < base + RG_LINK_TRAILER ? buf[j] : (uint8_t)fz_r32();
    int must_fail = 0;
    if (m == 2 && n) { rb[fz_below(n)] ^= (uint8_t)(1u << fz_below(8)); must_fail = rl != 0; }
    if (m == 3) { rx.key[fz_below(RG_LINK_KEY_LEN)] ^= (uint8_t)(1u << fz_below(8)); must_fail = rl != 0; }
    const int64_t wins[5] = {-1, INT64_MIN, 0, INT64_MAX, 1000000000};
    int64_t win = fz_chance(300) ? wins[fz_below(5)] : (int64_t)fz_below(2000000000ull);
    uint64_t now = t_out + fz_below(2000000000ull) - fz_below(2000000000ull);
    if (fz_chance(200)) {   /* the window's edge */
        const uint64_t d = (uint64_t)(win > 0 ? win : 0) + fz_below(2);
        now = fz_chance(500) ? t_out + d : t_out - d;
    }
    uint64_t rlast = rx.last_t_ns;
    const uint64_t rlast0 = rx.last_t_ns;
    const int rv = rg_link_verify(&rx, rb, n, vbase, now, win), ref = ref_link_verify(&rlast, rx.key, rb, n, vbase, now, win);
    if ((rv != ref || rx.last_t_ns != rlast) && fz_bad(P_L, it, "rg_link_verify differs from the rules"))
        printf("    verify %d, rules %d, base %zu n %zu\n", rv, ref, vbase, n);
    if (rv != RG_LINK_OK && rx.last_t_ns != rlast0) fz_bad(P_L, it, "a refused datagram changed last_t_ns");
    n_link_ok += rv == RG_LINK_OK;
    n_link_bad += must_fail;
    if (must_fail && rv == RG_LINK_OK) fz_bad(P_L, it, "a datagram with a flipped bit or a wrong key verified");
    if (rv == RG_LINK_OK && rg_link_verify(&rx, rb, n, vbase, now, win) != RG_LINK_ERR_OLD) fz_bad(P_L, it, "a replay was not OLD");
    free(rb);
    free(buf);
}

/* ---- keyfile lines ---- */
static int sp(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }
static int hx(char c) { return (c >= '0' && c <= '9') ? c - '0' : (c >= 'a' && c <= 'f') ? c - 'a' + 10 : (c >= 'A' && c <= 'F') ? c - 'A' + 10 : -1; }

/* "KEY_ID SOURCE HEXKEY": 1..4 digits < 8, a source token (operator, planner or one digit),
 * one hex token of whole bytes; each token followed by whitespace except the key. */
static int ref_parse(const char *s, unsigned *id, int *src, uint8_t *key, size_t *len) {
    size_t i = 0, j;
    while (sp(s[i])) i++;
    if (s[i] == '\0' || s[i] == '#') return 1;
    for (j = i; s[j] && !sp(s[j]); j++) {}
    if (j - i > 4 || !s[j]) return -1;
    *id = 0;
    for (size_t k = i; k < j; k++) { if (s[k] < '0' || s[k] > '9') return -1; *id = *id * 10u + (unsigned)(s[k] - '0'); }
    if (*id >= RG_AUTH_MAX_KEYS) return -1;
    for (i = j; sp(s[i]); i++) {}
    for (j = i; s[j] && !sp(s[j]); j++) {}
    if (!s[j]) return -2;   /* the source token must be followed by whitespace */
    if (j - i == 8 && !strncmp(s + i, "operator", 8)) *src = 0;
    else if (j - i == 7 && !strncmp(s + i, "planner", 7)) *src = 1;
    else if (j - i == 1 && s[i] >= '0' && s[i] <= '9') *src = s[i] - '0';
    else return -2;
    for (i = j; sp(s[i]); i++) {}
    for (j = i; s[j] && !sp(s[j]); j++) {}
    const size_t L = j - i;
    if (L % 2 || L / 2 > RG_AUTH_KEY_MAX) return -1;
    for (size_t k = 0; k < L / 2; k++) {
        const int hi = hx(s[i + 2 * k]), lo = hx(s[i + 2 * k + 1]);
        if (hi < 0 || lo < 0) return -1;
        key[k] = (uint8_t)(hi << 4 | lo);
    }
    for (i = j; sp(s[i]); i++) {}
    if (s[i]) return -1;
    *len = L / 2;
    if (*len < RG_AUTH_KEY_MIN) return -1;
    return *src == 0 || *src == 1 ? 0 : -2;
}

static size_t put(char *d, size_t at, const char *s) { size_t n = strlen(s); memcpy(d + at, s, n); return at + n; }

static void parse_case(long it) {
    char line[400];
    size_t at = 0;
    const char *ws[4] = {" ", "\t", "  ", " \t "};
    const char *ids[8] = {"0", "7", "8", "0007", "00001", "12", "-1", "x"};
    const char *srcs[10] = {"operator", "planner", "0", "1", "2", "3", "scene_text", "unknown", "operatorx", "01"};
    const char *tails[7] = {"", "\n", "\r\n", " ", " # note", "x", "\t\n"};
    if (fz_chance(50)) at = put(line, at, fz_chance(500) ? "# a comment" : "  \t");
    else {
        if (fz_chance(300)) at = put(line, at, ws[fz_below(4)]);
        at = put(line, at, fz_chance(600) ? ids[fz_below(2)] : ids[fz_below(8)]);
        if (!fz_chance(20)) at = put(line, at, ws[fz_below(4)]);
        at = put(line, at, fz_chance(700) ? srcs[fz_below(4)] : srcs[fz_below(10)]);
        if (!fz_chance(20)) at = put(line, at, ws[fz_below(4)]);
        const size_t kb = fz_chance(800) ? RG_AUTH_KEY_MIN + (size_t)fz_below(49) : (size_t)fz_below(80);
        const int upper = fz_chance(300), odd = fz_chance(30);
        for (size_t k = 0; k < 2 * kb + (size_t)odd; k++) line[at++] = (upper ? "0123456789ABCDEF" : "0123456789abcdef")[fz_below(16)];
        if (fz_chance(30) && at) line[at - 1 - fz_below(at < 8 ? at : 8)] = (char)(1 + fz_below(255));
        at = put(line, at, tails[fz_chance(700) ? fz_below(3) : fz_below(7)]);
    }
    line[at] = '\0';
    if (fz_chance(150) && at) {   /* one more random edit */
        const size_t pos = (size_t)fz_below(at);
        switch (fz_below(3)) {
        case 0: line[pos] = (char)(1 + fz_below(255)); break;
        case 1: memmove(line + pos, line + pos + 1, at - pos); at--; break;
        default: memmove(line + pos + 1, line + pos, at - pos + 1); line[pos] = (char)(1 + fz_below(255)); at++; break;
        }
    }
    char *l = (char *)heap_copy(line, at + 1);
    rg_keyring_t kr, kr0;
    random_keyring(&kr, it);
    kr0 = kr;
    unsigned id = 0;
    int src = 0;
    uint8_t key[RG_AUTH_KEY_MAX] = {0};
    size_t len = 0;
    const int rc = rg_keyring_parse_line(&kr, l), ref = ref_parse(l, &id, &src, key, &len);
    if (rc != ref && fz_bad(P_P, it, "rg_keyring_parse_line differs from the rules")) {
        printf("    parse %d, rules %d, line:", rc, ref);
        for (size_t k = 0; k < at; k++) printf(" %02x", (unsigned char)l[k]);
        printf("\n");
    }
    n_parse_ok += rc == 0;
    n_parse_err += rc < 0;
    if (rc != 0 && memcmp(&kr, &kr0, sizeof kr) != 0) fz_bad(P_P, it, "a refused line changed the keyring");
    if (rc == 0 && ref == 0) {
        rg_auth_key_t want;
        memset(&want, 0, sizeof want);
        want.in_use = 1; want.source = (uint8_t)src; want.len = (uint8_t)len;
        memcpy(want.key, key, len);
        kr0.slot[id] = want;
        if (memcmp(&kr, &kr0, sizeof kr) != 0) fz_bad(P_P, it, "an accepted line did not set exactly its slot");
    }
    free(l);
}

/* ---- SHA-256, HMAC, ct_equal ---- */
static void hash_case(long it) {
    const size_t ml = (size_t)fz_below(301), kl = (size_t)fz_below(201);
    uint8_t *m = malloc(ml ? ml : 1), *k = malloc(kl ? kl : 1);
    if (!m || !k) abort();
    fill(m, ml); fill(k, kl);
    uint8_t a[32], b[32];
    rg_sha256_ctx c;
    rg_sha256_init(&c);
    for (size_t at = 0; at < ml;) {
        const size_t piece = fz_chance(300) ? ml - at : (size_t)fz_below(ml - at + 1);
        rg_sha256_update(&c, m + at, piece);
        at += piece;
    }
    rg_sha256_final(&c, a);
    o_sha(m, ml, b);
    if (memcmp(a, b, 32) != 0) fz_bad(P_H, it, "SHA-256 in pieces differs from the oracle");
    rg_hmac_sha256(k, kl, m, ml, a);
    o_hmac(k, kl, m, ml, b);
    if (memcmp(a, b, 32) != 0) fz_bad(P_H, it, "HMAC-SHA256 differs from the oracle");
    const size_t n = (size_t)fz_below(65);
    uint8_t *x = heap_copy(m, ml < n ? ml : n), *y = heap_copy(m, ml < n ? ml : n);
    const size_t nn = ml < n ? ml : n;
    if (nn && fz_chance(500)) y[fz_below(nn)] ^= (uint8_t)(1u << fz_below(8));
    if (rg_auth_ct_equal(x, y, nn) != (memcmp(x, y, nn) == 0)) fz_bad(P_H, it, "rg_auth_ct_equal differs from memcmp");
    free(x); free(y); free(m); free(k);
}

int main(int argc, char **argv) {
    const long iters = argc > 1 ? atol(argv[1]) : 1000000;
    const uint64_t seed = argc > 2 ? strtoull(argv[2], NULL, 10) : 1;
    fz_seed(seed);
    P_A = fz_prop("A  rg_auth_verify == rules, no forged accept");
    P_S = fz_prop("S  rg_auth_sign writes exactly 48..63");
    P_L = fz_prop("L  rg_link sign/verify == rules, replay OLD");
    P_P = fz_prop("P  rg_keyring_parse_line == rules");
    P_H = fz_prop("H  SHA-256 / HMAC / ct_equal == oracle");
    long n[4] = {0};
    for (long it = 0; it < iters; it++) {
        const uint64_t r = fz_below(100);
        if (r < 50) { auth_case(it); n[0]++; }
        else if (r < 80) { link_case(it); n[1]++; }
        else if (r < 95) { parse_case(it); n[2]++; }
        else { hash_case(it); n[3]++; }
    }
    printf("fuzz_auth: oracle %s; %ld packet, %ld link, %ld keyfile-line, %ld hash cases\n", ORACLE, n[0], n[1], n[2], n[3]);
    printf("fuzz_auth: %ld packets verified, %ld altered signed packets; %ld datagrams verified, %ld altered signed ones; "
           "%ld lines accepted, %ld refused\n", n_verify_ok, n_forged, n_link_ok, n_link_bad, n_parse_ok, n_parse_err);
    return fz_report("FUZZ_AUTH", iters, seed) ? 1 : 0;
}
