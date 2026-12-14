/* A2: rg_auth_verify never reports an authenticated source unless every structural condition
 * of the protocol holds; in particular never for an out-of-range key_id, an empty slot, a wiped
 * or freshly initialised keyring, or a source byte other than the one the key is bound to.
 *
 * Default: ANY 64-byte packet, ANY keyring satisfying KR_API (the
 * invariant of every keyring built through init/set/parse_line/wipe, proved in A5/A6/A8):
 *   slot.in_use == 0 -> the slot is all zero;
 *   slot.in_use != 0 -> in_use == 1, source in {operator, planner}, 16 <= len <= 64, key[len..63] == 0.
 * If rg_auth_verify returns RG_AUTH_OK then
 *   (a) pkt[49] bit0 set, (b) key_id = pkt[48] < 8, (c) slot[key_id].in_use == 1,
 *   (d) pkt[50] == pkt[51] == 0, (e) pkt[28] == slot[key_id].source,
 *   (f) *source_out == pkt[28] and it is operator (0) or planner (1), never scene_text/unknown.
 * Contrapositive: for every key_id whose slot is empty, no packet authenticates.
 * Model: compiled with -DUF_MAC against the UF copy (rg_hmac_sha256 returns an ARBITRARY value),
 * so the claims hold for every MAC function, in particular HMAC-SHA256. (The real-SHA version
 * of the same query is far too large for the shared 16 GB machine.)
 * (Whether a packet tagged under a DIFFERENT key can verify is a cryptographic question about
 * HMAC-SHA256/64-bit truncation, not a model-checking one; see A3/A9 for what is proved instead.)
 *
 *  -DA2_WIPED  the keyring has ARBITRARY prior bytes and is then passed through rg_keyring_wipe
 *              (or rg_keyring_init, chosen nondeterministically): verify never returns OK and
 *              sign never returns OK and never modifies the packet.
 *  -DA2_RAW    arbitrary keyring bytes, only KR_WF (len <= 64 for in-use slots, for memory
 *              safety). Claim: OK -> *source_out is operator or planner. Expected to FAIL on the
 *              current code (verify trusts slot.source; a hand-filled slot with source 2 vouches
 *              for scene_text). Run on the UF-MAC copy (any MAC value), see run_proofs_auth.sh.
 */
#include "rg_auth.h"
#include <string.h>
uint8_t nondet_u8(void);
int nondet_int(void);

#ifdef UF_MAC
/* UF copy: any MAC value (sound for these structural claims, which must hold for every MAC) */
void rg_hmac_sha256(const uint8_t *key, size_t key_len, const void *msg, size_t msg_len, uint8_t out[32]) {
    (void)key; (void)key_len; (void)msg; (void)msg_len;
    for (int i = 0; i < 32; i++) out[i] = nondet_u8();
}
#endif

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
    rg_keyring_t kr; /* nondet */
    uint8_t pkt[64]; /* nondet */
    int src = 0x5a5a;
#if defined(A2_WIPED)
    if (nondet_int()) rg_keyring_wipe(&kr); else rg_keyring_init(&kr);
    uint8_t orig[64]; memcpy(orig, pkt, 64);
    int rc = rg_auth_verify(pkt, &kr, &src);
    __CPROVER_assert(rc != RG_AUTH_OK && src == RG_AUTH_SRC_UNKNOWN, "A2w: wiped/initialised keyring: verify never OK");
    int rs = rg_auth_sign(pkt, &kr, nondet_u8());
    __CPROVER_assert(rs == RG_AUTH_ERR_KEY_ID, "A2w: wiped/initialised keyring: sign -> ERR_KEY_ID");
    __CPROVER_assert(memcmp(pkt, orig, 64) == 0, "A2w: sign leaves the packet untouched");
#elif defined(A2_RAW)
    /* UF-MAC copy: the stub returns an arbitrary MAC, as a key holder could compute it */
    for (int i = 0; i < RG_AUTH_MAX_KEYS; i++)
        __CPROVER_assume(kr.slot[i].in_use == 0 || kr.slot[i].len <= RG_AUTH_KEY_MAX);
    uint8_t cex_key_id = pkt[48], cex_pkt_source = pkt[28], cex_slot_source = kr.slot[pkt[48] % 8].source;
    uint8_t cex_in_use = kr.slot[pkt[48] % 8].in_use, cex_len = kr.slot[pkt[48] % 8].len;
    (void)cex_key_id; (void)cex_pkt_source; (void)cex_slot_source; (void)cex_in_use; (void)cex_len;
    int rc = rg_auth_verify(pkt, &kr, &src);
    int cex_rc = rc, cex_src = src;
    (void)cex_rc; (void)cex_src;
    if (rc == RG_AUTH_OK)
        __CPROVER_assert(src == RG_AUTH_SRC_OPERATOR || src == RG_AUTH_SRC_PLANNER,
                         "A2r: raw keyring: OK -> source is operator or planner");
#else
    for (int i = 0; i < RG_AUTH_MAX_KEYS; i++) __CPROVER_assume(slot_api_ok(&kr.slot[i]));
    int rc = rg_auth_verify(pkt, &kr, &src);
    if (rc == RG_AUTH_OK) {
        uint8_t id = pkt[48];
        __CPROVER_assert(pkt[49] & RG_AUTH_FLAG_TAG, "A2a: OK -> tag flag set");
        __CPROVER_assert(id < RG_AUTH_MAX_KEYS, "A2b: OK -> key_id < 8");
        __CPROVER_assert(id < RG_AUTH_MAX_KEYS && kr.slot[id].in_use == 1, "A2c: OK -> slot in use (empty slot never authenticates)");
        __CPROVER_assert(pkt[50] == 0 && pkt[51] == 0, "A2d: OK -> reserved bytes zero");
        __CPROVER_assert(id < RG_AUTH_MAX_KEYS && pkt[28] == kr.slot[id].source, "A2e: OK -> source byte == key's bound source");
        __CPROVER_assert(src == pkt[28] && (src == RG_AUTH_SRC_OPERATOR || src == RG_AUTH_SRC_PLANNER),
                         "A2f: OK -> *source_out == pkt[28] in {operator, planner}");
    } else {
        __CPROVER_assert(src == RG_AUTH_SRC_UNKNOWN, "A2g: error -> *source_out == UNKNOWN");
    }
#endif
    return 0;
}
