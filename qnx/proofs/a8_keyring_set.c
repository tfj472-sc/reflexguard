/* A8: rg_keyring_set is memory safe, follows its contract exactly, and preserves KR_API.
 * For ANY key_id byte, ANY source byte, ANY len <= A8_MAXLEN (72: covers 0, <16, 16..64 and >64) with the key a heap object
 * of exactly len bytes (or NULL), ANY prior keyring satisfying KR_API (or a NULL keyring):
 *   (a) no out-of-bounds/invalid access, no overflow (signed or unsigned), no undefined shift;
 *   (b) r == -1  <=>  kr NULL or key NULL or key_id >= 8 or len < 16 or len > 64;
 *       r == -2  <=>  not (a -1 case) and source not in {operator, planner};
 *       r == 0 otherwise;
 *   (c) r != 0  ->  keyring byte-for-byte unchanged;
 *   (d) r == 0  ->  slot[key_id] == {in_use 1, source, len, key[0..len-1], zeros}, every other
 *       slot unchanged, so KR_API still holds (inductive step for A2/A5's assumption);
 *   (e) the caller's key buffer is not modified.
 * key_id is split into 9 runs (-DA8_KID=0..7 and -DA8_KID_OOR for 8..255) because a write
 * through &kr->slot[key_id] with a symbolic key_id made one query too large for the machine.
 * With A6 (init/wipe give all-zero = KR_API) and A5 (parse_line keeps KR_API), every keyring
 * reachable through the public API satisfies KR_API (the key buffer never aliases the keyring
 * in this harness; see the A8 note in the results file for the aliasing case).
 */
#include "rg_auth.h"
#include <stdlib.h>
#include <string.h>
uint8_t nondet_u8(void);
size_t nondet_size(void);
int nondet_int(void);
#ifndef A8_MAXLEN
#define A8_MAXLEN 72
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

static int slot_eq(const rg_auth_key_t *a, const rg_auth_key_t *b) {
    int d = (a->in_use ^ b->in_use) | (a->source ^ b->source) | (a->len ^ b->len);
    for (int j = 0; j < RG_AUTH_KEY_MAX; j++) d |= a->key[j] ^ b->key[j];
    return d == 0;
}

int main(void) {
    rg_keyring_t kr;
    for (int i = 0; i < RG_AUTH_MAX_KEYS; i++) __CPROVER_assume(slot_api_ok(&kr.slot[i]));
    rg_keyring_t before = kr;
    size_t len = nondet_size();
    __CPROVER_assume(len <= A8_MAXLEN);
    uint8_t *buf = len ? malloc(len) : NULL;
    uint8_t *key = nondet_int() ? NULL : buf;   /* also a NULL key with any len */
    uint8_t copy[A8_MAXLEN];
    for (size_t i = 0; i < len; i++) if (key) copy[i] = key[i];
    uint8_t key_id = nondet_u8(), source = nondet_u8();
#if defined(A8_KID)
    __CPROVER_assume(key_id == A8_KID);   /* the runner covers 0..7 and >= 8 in separate runs */
#elif defined(A8_KID_OOR)
    __CPROVER_assume(key_id >= RG_AUTH_MAX_KEYS);
#endif
    int null_kr = nondet_int();
    int r = rg_keyring_set(null_kr ? NULL : &kr, key_id, source, key, len);
    int bad = null_kr || !key || key_id >= RG_AUTH_MAX_KEYS || len < RG_AUTH_KEY_MIN || len > RG_AUTH_KEY_MAX;
    int bad_src = source != RG_AUTH_SRC_OPERATOR && source != RG_AUTH_SRC_PLANNER;
    __CPROVER_assert(r == (bad ? -1 : bad_src ? -2 : 0), "A8b: return value follows the contract exactly");
    if (r != 0) {
        int same = 1;
        for (int i = 0; i < RG_AUTH_MAX_KEYS; i++) if (!slot_eq(&kr.slot[i], &before.slot[i])) same = 0;
        __CPROVER_assert(same, "A8c: error leaves keyring unchanged");
    }
    if (r == 0) {
        const rg_auth_key_t *s = &kr.slot[key_id];
        __CPROVER_assert(s->in_use == 1 && s->source == source && s->len == len, "A8d: slot header written");
        int kok = 1;
        for (size_t j = 0; j < RG_AUTH_KEY_MAX; j++)
            if (s->key[j] != (j < len ? copy[j] : 0)) kok = 0;
        __CPROVER_assert(kok, "A8d: slot key == caller key, zero tail");
        int others = 1, api = 1;
        for (int i = 0; i < RG_AUTH_MAX_KEYS; i++) {
            if (i != key_id && !slot_eq(&kr.slot[i], &before.slot[i])) others = 0;
            if (!slot_api_ok(&kr.slot[i])) api = 0;
        }
        __CPROVER_assert(others, "A8d: other slots unchanged");
        __CPROVER_assert(api, "A8d: KR_API preserved");
    }
    int kun = 1;
    for (size_t i = 0; i < len; i++) if (key && key[i] != copy[i]) kun = 0;
    __CPROVER_assert(kun, "A8e: caller key buffer not modified");
    free(buf);
    return 0;
}
