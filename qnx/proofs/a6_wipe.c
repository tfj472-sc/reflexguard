/* A6: rg_keyring_wipe zeroes the WHOLE keyring (all sizeof(rg_keyring_t) = 8 * 67 = 536 bytes:
 * in_use, source, len and all 64 key bytes of every slot) whatever it held before, and writes
 * nothing outside it (a guard object placed next to it is unchanged; --bounds-check
 * --pointer-check). rg_keyring_wipe(NULL) and rg_keyring_init(NULL) are no-ops; rg_keyring_init
 * also zeroes everything. Zero bytes = KR_API (all slots empty), so wipe/init establish the
 * invariant assumed in A2/A5/A8. The writes go through a volatile pointer, so a C compiler may
 * not elide them (CBMC checks the C semantics, not a particular compiler's output).
 * Run with --unwind 537 --unwinding-assertions.
 */
#include "rg_auth.h"
#include <string.h>
int nondet_int(void);

int main(void) {
    rg_keyring_t kr;      /* nondet: any prior contents (keys, garbage) */
    uint8_t guard[16];    /* nondet */
    uint8_t g0[16];
    memcpy(g0, guard, sizeof guard);
    int use_init = nondet_int();
    if (nondet_int()) { rg_keyring_wipe(NULL); rg_keyring_init(NULL); }
    if (use_init) rg_keyring_init(&kr); else rg_keyring_wipe(&kr);
    const uint8_t *b = (const uint8_t *)&kr;
    int all0 = 1;
    for (size_t i = 0; i < sizeof kr; i++) if (b[i] != 0) all0 = 0;
    __CPROVER_assert(all0, "A6: every byte of the keyring is zero after wipe/init");
    for (int s = 0; s < RG_AUTH_MAX_KEYS; s++)
        for (int j = 0; j < RG_AUTH_KEY_MAX; j++)
            __CPROVER_assert(kr.slot[s].key[j] == 0, "A6: every key byte of every slot is zero");
    __CPROVER_assert(memcmp(g0, guard, sizeof guard) == 0, "A6: nothing outside the keyring written");
    __CPROVER_assert(sizeof kr == 536, "A6: rg_keyring_t is 536 bytes (8 x (3 + 64))");
    return 0;
}
