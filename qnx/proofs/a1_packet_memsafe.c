/* A1: memory safety of rg_auth_verify / rg_auth_sign on the REAL rg_auth.c (real SHA-256 and
 * HMAC, no abstraction). Run with --bounds-check --pointer-check --signed-overflow-check
 * --undefined-shift-check (no --unsigned-overflow-check: SHA-256 and CRC-32 wrap on purpose).
 *
 * For ANY 64-byte packet (every byte nondet), ANY key_id byte (verify: pkt[48]; sign: argument),
 * pkt / keyring / source_out each NULL or not, and ANY keyring contents subject only to
 *   KR_WF: every slot with in_use != 0 has len <= RG_AUTH_KEY_MAX (64)
 * (in_use, source, len and all 64 key bytes otherwise arbitrary: empty slots may hold garbage,
 * an in-use slot may have len < 16 or any source byte; an all-zero = wiped keyring is included):
 *   - no out-of-bounds or invalid-pointer access, no signed overflow, no undefined shift;
 *   - the status is one of the 7 rg_auth_status_t codes (sign: only OK/ARG/KEY_ID/SOURCE_MISMATCH);
 *   - verify: *source_out == RG_AUTH_SRC_UNKNOWN on every error and == slot.source on OK;
 *     the packet is never modified;
 *   - sign: on error the packet is untouched; on OK bytes 0..47 are untouched, @48..51 are
 *     (key_id, 0x01, 0, 0), and OK happened only for an in-use slot whose source == pkt[28].
 * KR_WF holds for every keyring built only through the API (proved in A8 for rg_keyring_set,
 * A5 for rg_keyring_parse_line, A6 for init/wipe).
 *
 *  -DUF_MAC   compile against the UF copy of rg_auth.c (see run_proofs_auth.sh): rg_hmac_sha256 is
 *             replaced by the stub below, which ASSERTS the precondition under which the real
 *             rg_hmac_sha256 is memory safe (A7h: key readable for key_len bytes, key_len <= 64,
 *             msg readable for 52 bytes, out writable for 32 bytes) and returns an arbitrary MAC.
 *             A1(UF) + A7h together give A1 for the real code (assume-guarantee); the monolithic
 *             real-SHA query is also run (A1-real) but did not finish on the shared machine.
 *  -DA1_SIGN  check rg_auth_sign instead of rg_auth_verify.
 *  -DA1_RAW   drop KR_WF (arbitrary keyring bytes: memory corruption, or a caller that fills the
 *             public rg_keyring_t directly). Expected to FAIL: an in-use slot with len > 64 makes
 *             rg_hmac_sha256 read past slot.key (beyond the keyring object for slot 7; into the
 *             next slot for slots 0..6, which CBMC's object-level bounds check does not flag).
 */
#include "rg_auth.h"
#include <string.h>
uint8_t nondet_u8(void);
int nondet_int(void);

#ifdef UF_MAC
void rg_hmac_sha256(const uint8_t *key, size_t key_len, const void *msg, size_t msg_len, uint8_t out[32]) {
    __CPROVER_assert(key_len <= RG_AUTH_KEY_MAX, "UF pre: key_len <= 64 (no key-hashing path)");
    __CPROVER_assert(__CPROVER_r_ok(key, key_len), "UF pre: key[0..key_len) readable");
    __CPROVER_assert(msg_len == RG_AUTH_MAC_LEN && __CPROVER_r_ok(msg, msg_len), "UF pre: msg[0..52) readable");
    __CPROVER_assert(__CPROVER_w_ok(out, 32), "UF pre: out[0..32) writable");
    for (int i = 0; i < 32; i++) out[i] = nondet_u8();
}
#endif

int main(void) {
    rg_keyring_t kr;  /* uninitialised local: every byte is nondet in CBMC */
#ifndef A1_RAW
    for (int i = 0; i < RG_AUTH_MAX_KEYS; i++)
        __CPROVER_assume(kr.slot[i].in_use == 0 || kr.slot[i].len <= RG_AUTH_KEY_MAX);
#endif
    uint8_t pkt[64];  /* nondet */
    uint8_t orig[64];
    memcpy(orig, pkt, sizeof pkt);
    const rg_keyring_t *krp = nondet_int() ? &kr : NULL;
#ifdef A1_SIGN
    uint8_t *pp = nondet_int() ? pkt : NULL;
    uint8_t key_id = nondet_u8();
    /* named copies so that a counterexample trace shows them */
    uint8_t cex_key_id = key_id, cex_in_use = kr.slot[key_id % 8].in_use, cex_len = kr.slot[key_id % 8].len;
    uint8_t cex_slot_source = kr.slot[key_id % 8].source, cex_pkt_source = pkt[28];
    (void)cex_key_id; (void)cex_in_use; (void)cex_len; (void)cex_slot_source; (void)cex_pkt_source;
    int rc = rg_auth_sign(pp, krp, key_id);
    __CPROVER_assert(rc == RG_AUTH_OK || rc == RG_AUTH_ERR_ARG || rc == RG_AUTH_ERR_KEY_ID ||
                     rc == RG_AUTH_ERR_SOURCE_MISMATCH, "A1s: status is OK/ARG/KEY_ID/SOURCE_MISMATCH");
    if (!pp || !krp) __CPROVER_assert(rc == RG_AUTH_ERR_ARG, "A1s: NULL pkt or keyring -> ERR_ARG");
    if (rc != RG_AUTH_OK) {
        __CPROVER_assert(memcmp(pkt, orig, 64) == 0, "A1s: packet untouched on every error");
    } else {
        __CPROVER_assert(memcmp(pkt, orig, 48) == 0, "A1s: bytes 0..47 untouched on OK");
        __CPROVER_assert(pkt[48] == key_id && pkt[49] == RG_AUTH_FLAG_TAG && pkt[50] == 0 && pkt[51] == 0,
                         "A1s: key_id/flags/reserved written on OK");
        __CPROVER_assert(key_id < RG_AUTH_MAX_KEYS && kr.slot[key_id].in_use && orig[28] == kr.slot[key_id].source,
                         "A1s: OK only for an in-use slot bound to the packet's source byte");
    }
#else
    const uint8_t *pp = nondet_int() ? pkt : NULL;
    int src = 0x5a5a;
    int *sp = nondet_int() ? &src : NULL;
    /* named copies so that a counterexample trace shows them */
    uint8_t cex_key_id = pkt[48], cex_flags = pkt[49], cex_rsvd0 = pkt[50], cex_rsvd1 = pkt[51];
    uint8_t cex_in_use = kr.slot[pkt[48] % 8].in_use, cex_len = kr.slot[pkt[48] % 8].len;
    (void)cex_key_id; (void)cex_flags; (void)cex_rsvd0; (void)cex_rsvd1; (void)cex_in_use; (void)cex_len;
    int rc = rg_auth_verify(pp, krp, sp);
    __CPROVER_assert(rc <= 0 && rc >= -6, "A1: status is one of the 7 codes");
    if (!pp || !krp) __CPROVER_assert(rc == RG_AUTH_ERR_ARG, "A1: NULL pkt or keyring -> ERR_ARG");
    if (sp && rc != RG_AUTH_OK) __CPROVER_assert(src == RG_AUTH_SRC_UNKNOWN, "A1: *source_out = UNKNOWN on every error");
    if (sp && rc == RG_AUTH_OK) __CPROVER_assert(src == kr.slot[pkt[48]].source, "A1: *source_out = slot source on OK");
    __CPROVER_assert(memcmp(pkt, orig, 64) == 0, "A1: verify never modifies the packet");
#endif
    return 0;
}
