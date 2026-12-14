/* A3: the verdict of rg_auth_verify depends on the tag bytes ONLY through a comparison with the
 * HMAC of (receiver's key for key_id, packet bytes 0..51).
 *
 * Default: UF-MAC model. run_proofs_auth.sh builds a copy of rg_auth.c in which only the body
 * of rg_hmac_sha256 is renamed away (perl s/^void rg_hmac_sha256\(/void rg_hmac_sha256_real(/);
 * every other line (compute_tag, ct_equal, verify) is the real code. The stub below records its
 * arguments and returns an ARBITRARY 32-byte value, i.e. an uninterpreted function applied once.
 * Anything proved therefore holds for every MAC function, in particular for HMAC-SHA256.
 * For ANY 64-byte packet and ANY keyring with KR_WF (in-use slots have len <= 64):
 *   (1) verify computes a MAC iff the cheap checks pass (flag, key_id < 8, slot in use,
 *       reserved == 0), at most once, and then exactly over
 *       (key = kr->slot[pkt[48]].key, key_len = slot.len, msg = pkt, msg_len = 52);
 *   (2) OK  <=>  cheap checks pass  AND  pkt[52..59] == MAC[0..7]  AND  pkt[28] == slot.source;
 *   (3) cheap checks pass and pkt[52..59] != MAC[0..7]  ->  RG_AUTH_ERR_BAD_TAG.
 *  -DA3_PATCHED: for the --patched run, "slot usable" also requires 16 <= len <= 64 and source 0/1.
 *
 *  -DA3_REAL: the REAL rg_auth.c (real SHA-256/HMAC), concrete key 0x40..0x5f in slot 1
 *   (planner, set through rg_keyring_set) and a concrete packet, all 8 tag bytes nondet:
 *   verify == OK  <=>  tag == the first 8 bytes of HMAC-SHA256 computed independently by
 *   Python's hmac module (constants below); every other tag value -> ERR_BAD_TAG.
 *   Python: key=bytes(range(0x40,0x60)); pkt[i]=(7i+3)&255, pkt[28]=1, pkt[48]=1, pkt[49]=1,
 *   pkt[50]=pkt[51]=0; hmac.new(key, pkt[:52], sha256).digest()[:8].
 */
#include "rg_auth.h"
#include <string.h>
uint8_t nondet_u8(void);
int nondet_int(void);

#ifndef A3_REAL
static int mac_calls;
static const uint8_t *mac_key;
static size_t mac_klen, mac_mlen;
static const void *mac_msg;
static uint8_t mac_out[32];
void rg_hmac_sha256(const uint8_t *key, size_t key_len, const void *msg, size_t msg_len, uint8_t out[32]) {
    __CPROVER_assert(__CPROVER_r_ok(key, key_len), "UF: key readable");
    __CPROVER_assert(__CPROVER_r_ok(msg, msg_len), "UF: msg readable");
    __CPROVER_assert(__CPROVER_w_ok(out, 32), "UF: out writable");
    mac_calls++; mac_key = key; mac_klen = key_len; mac_msg = msg; mac_mlen = msg_len;
    for (int i = 0; i < 32; i++) { uint8_t v = nondet_u8(); mac_out[i] = v; out[i] = v; }
}

int main(void) {
    rg_keyring_t kr; /* nondet */
    for (int i = 0; i < RG_AUTH_MAX_KEYS; i++)
        __CPROVER_assume(kr.slot[i].in_use == 0 || kr.slot[i].len <= RG_AUTH_KEY_MAX);
    uint8_t pkt[64]; /* nondet */
    int src;
    int rc = rg_auth_verify(pkt, &kr, &src);
    uint8_t id = pkt[48];
    int cheap = (pkt[49] & RG_AUTH_FLAG_TAG) && id < RG_AUTH_MAX_KEYS && kr.slot[id].in_use &&
#ifdef A3_PATCHED   /* with a1_slot_usable.diff a slot is usable only if len in [16,64], source 0/1 */
                kr.slot[id].len >= RG_AUTH_KEY_MIN && kr.slot[id].len <= RG_AUTH_KEY_MAX &&
                kr.slot[id].source <= RG_AUTH_SRC_PLANNER &&
#endif
                pkt[50] == 0 && pkt[51] == 0;
    __CPROVER_assert(mac_calls == (cheap ? 1 : 0), "A3.1a: MAC computed (once) iff the cheap checks pass");
    if (cheap) {
        __CPROVER_assert(mac_key == kr.slot[id].key && mac_klen == kr.slot[id].len,
                         "A3.1b: MAC key is the receiver's slot[pkt[48]] key and length");
        __CPROVER_assert(mac_msg == (const void *)pkt && mac_mlen == RG_AUTH_MAC_LEN,
                         "A3.1c: MAC message is exactly packet bytes 0..51");
        int tag_eq = memcmp(pkt + RG_AUTH_OFF_TAG, mac_out, RG_AUTH_TAG_LEN) == 0;
        __CPROVER_assert((rc == RG_AUTH_OK) == (tag_eq && pkt[28] == kr.slot[id].source),
                         "A3.2: OK <=> tag == MAC[0..7] and source byte == slot source");
        if (!tag_eq) __CPROVER_assert(rc == RG_AUTH_ERR_BAD_TAG, "A3.3: wrong tag -> ERR_BAD_TAG");
    } else {
        __CPROVER_assert(rc != RG_AUTH_OK, "A3.2': cheap check fails -> not OK");
    }
    return 0;
}
#else
static const uint8_t PY_TAG[8] = {0xe5, 0x82, 0x22, 0xd2, 0xf8, 0x75, 0xb8, 0x79};
int main(void) {
    rg_keyring_t kr; rg_keyring_init(&kr);
    uint8_t key[32];
    for (int i = 0; i < 32; i++) key[i] = (uint8_t)(0x40 + i);
    int r = rg_keyring_set(&kr, 1, RG_AUTH_SRC_PLANNER, key, 32);
    __CPROVER_assert(r == 0, "A3r: keyring_set ok");
    uint8_t pkt[64];
    for (int i = 0; i < 64; i++) pkt[i] = (uint8_t)(i * 7 + 3);
    pkt[28] = RG_AUTH_SRC_PLANNER; pkt[48] = 1; pkt[49] = RG_AUTH_FLAG_TAG; pkt[50] = 0; pkt[51] = 0;
    for (int i = 0; i < 8; i++) pkt[52 + i] = nondet_u8();  /* the tag: every 2^64 value */
    int src;
    int rc = rg_auth_verify(pkt, &kr, &src);
    int eq = memcmp(pkt + 52, PY_TAG, 8) == 0;
    __CPROVER_assert((rc == RG_AUTH_OK) == eq, "A3r: OK <=> tag == Python HMAC-SHA256[0..7]");
    __CPROVER_assert(eq || rc == RG_AUTH_ERR_BAD_TAG, "A3r: any other tag -> ERR_BAD_TAG");
    __CPROVER_assert(!eq || src == RG_AUTH_SRC_PLANNER, "A3r: OK -> source planner");
    return 0;
}
#endif
