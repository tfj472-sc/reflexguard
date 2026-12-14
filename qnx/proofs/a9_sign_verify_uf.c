/* A9: rg_auth_sign and rg_auth_verify agree (round trip), and the MAC span covers every byte a
 * forger could change except the CRC. UF-MAC model (same copy of rg_auth.c as A3: only the body
 * of rg_hmac_sha256 is replaced; compute_tag/sign/verify/crc32/ct_equal are the real code).
 * The stub is an uninterpreted function with Ackermann constraints over its (at most 2) calls:
 * equal inputs (key slot address, len, 52 message bytes) give equal 32-byte outputs.
 *
 * Default (A9.1, completeness): for ANY 64-byte packet, ANY keyring satisfying KR_API and ANY
 *   key_id byte, if rg_auth_sign(pkt, kr, key_id) == OK then rg_auth_verify(pkt, kr) == OK and
 *   *source_out == slot[key_id].source == pkt[28]. Holds for every MAC function.
 *
 *  -DA9_TAMPER (A9.2, needs an idealised MAC): additionally assume the truncated MAC is
 *   injective (different inputs -> different first 8 bytes; a "perfect MAC" idealisation of
 *   HMAC-SHA256/64, which in reality collides with probability about 2^-64 per pair). The
 *   attacker sees one signed packet P and produces Q with ANY bytes 0..51 and 60..63 but can only
 *   reuse the tag it saw (it cannot compute MACs: Dolev-Yao), Q[52..59] == P[52..59].
 *   Claim: if Q[0..51] != P[0..51] then verify(Q) != OK -- every byte of the header, velocity,
 *   source label @28, key_id @48, flags @49 and reserved @50..51 is authenticated.
 *   Also: if Q differs from P only in bytes 60..63 (the CRC), verify(Q) == OK: verify does not
 *   check the CRC (by design; the monitor does, see P5/P5b) -- recorded as a proved fact.
 */
#include "rg_auth.h"
#include <string.h>
uint8_t nondet_u8(void);
int nondet_int(void);

#define MAXCALLS 2
static int ncalls;
static const uint8_t *ckp[MAXCALLS];
static size_t ckl[MAXCALLS];
static uint8_t cm[MAXCALLS][RG_AUTH_MAC_LEN], co[MAXCALLS][32];

/* Inputs are compared as (key address, key_len, 52 message bytes). The keyring is not modified
 * between the calls, so equal address => equal key bytes (functional consistency is sound).
 * Two different slot addresses only arise when byte 48 (key_id) differs, and byte 48 is part of
 * the message, so identifying the key by address does not strengthen the A9t injectivity
 * assumption. (Copying the key bytes through a pointer with a symbolic slot offset made the
 * query too large for the shared machine.) */
static int same_input(int c, int d) {
    if (ckp[c] != ckp[d] || ckl[c] != ckl[d]) return 0;
    int diff = 0;
    for (int i = 0; i < RG_AUTH_MAC_LEN; i++) diff |= cm[c][i] ^ cm[d][i];
    return diff == 0;
}

void rg_hmac_sha256(const uint8_t *key, size_t key_len, const void *msg, size_t msg_len, uint8_t out[32]) {
    __CPROVER_assert(ncalls < MAXCALLS, "UF: at most 2 MAC calls");
    __CPROVER_assert(key_len <= RG_AUTH_KEY_MAX && msg_len == RG_AUTH_MAC_LEN, "UF: called with key_len <= 64, msg_len == 52");
    __CPROVER_assert(__CPROVER_r_ok(key, key_len) && __CPROVER_r_ok(msg, msg_len), "UF: inputs readable");
    int c = ncalls++;
    const uint8_t *m = (const uint8_t *)msg;
    ckp[c] = key; ckl[c] = key_len;
    for (int i = 0; i < RG_AUTH_MAC_LEN; i++) cm[c][i] = m[i];
    for (int i = 0; i < 32; i++) co[c][i] = nondet_u8();
    for (int d = 0; d < c; d++) {
        if (same_input(c, d)) { for (int i = 0; i < 32; i++) __CPROVER_assume(co[c][i] == co[d][i]); }
#ifdef A9_TAMPER
        else {
            int td = 0;
            for (int i = 0; i < RG_AUTH_TAG_LEN; i++) td |= co[c][i] ^ co[d][i];
            __CPROVER_assume(td != 0);
        }
#endif
    }
    for (int i = 0; i < 32; i++) out[i] = co[c][i];
}

static int slot_api_ok(const rg_auth_key_t *s) {
    if (s->in_use == 0) {
        if (s->source || s->len) return 0;
        for (int j = 0; j < RG_AUTH_KEY_MAX; j++) if (s->key[j]) return 0;
        return 1;
    }
    if (s->in_use != 1 || s->source > RG_AUTH_SRC_PLANNER || s->len < RG_AUTH_KEY_MIN || s->len > RG_AUTH_KEY_MAX) return 0;
    for (int j = 0; j < RG_AUTH_KEY_MAX; j++) if (j >= s->len && s->key[j]) return 0;
    return 1;
}

int main(void) {
    rg_keyring_t kr;
    for (int i = 0; i < RG_AUTH_MAX_KEYS; i++) __CPROVER_assume(slot_api_ok(&kr.slot[i]));
    uint8_t pkt[64];
    uint8_t key_id = nondet_u8();
    int rs = rg_auth_sign(pkt, &kr, key_id);
    if (rs != RG_AUTH_OK) return 0;
    int src = -1;
#ifndef A9_TAMPER
    int rv = rg_auth_verify(pkt, &kr, &src);
    __CPROVER_assert(rv == RG_AUTH_OK, "A9.1: verify(sign(P)) == OK");
    __CPROVER_assert(src == kr.slot[key_id].source && src == pkt[28], "A9.1: source_out == key's source == pkt[28]");
#else
    uint8_t q[64]; /* nondet, then constrained */
    for (int i = RG_AUTH_OFF_TAG; i < RG_AUTH_OFF_TAG + RG_AUTH_TAG_LEN; i++) __CPROVER_assume(q[i] == pkt[i]);
    int rv = rg_auth_verify(q, &kr, &src);
    int qd = 0;
    for (int i = 0; i < RG_AUTH_MAC_LEN; i++) qd |= q[i] ^ pkt[i];
    if (qd != 0)
        __CPROVER_assert(rv != RG_AUTH_OK, "A9.2: any change to bytes 0..51 with the observed tag -> rejected");
    else
        __CPROVER_assert(rv == RG_AUTH_OK, "A9.2': bytes 0..59 equal (CRC bytes free) -> still OK (verify ignores the CRC)");
#endif
    return 0;
}
