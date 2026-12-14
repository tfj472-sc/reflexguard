/* auth_repro_1 (auth finding F1, AF1 in docs/assurance.md): concrete over-read in rg_auth_verify / rg_auth_sign when an
 * in-use keyring slot has len > 64. The keyring is a heap object of exactly sizeof(rg_keyring_t)
 * (536 bytes) so ASan sees the end of the object. Only reachable by filling the public struct by
 * hand (or corrupting it): rg_keyring_set rejects len > 64 (checked at the end).
 *   cc -g -fsanitize=address,undefined -I../src auth_repro_1.c ../src/rg_auth.c -o /tmp/r1 && /tmp/r1 verify|sign|api */
#include "rg_auth.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
int main(int argc, char **argv) {
    const char *mode = argc > 1 ? argv[1] : "verify";
    rg_keyring_t *kr = malloc(sizeof *kr);
    memset(kr, 0, sizeof *kr);
    uint8_t pkt[64]; memset(pkt, 0, sizeof pkt);
    printf("sizeof(rg_keyring_t)=%zu, slot 6 key offset=%zu\n", sizeof *kr,
           (size_t)((uint8_t *)kr->slot[6].key - (uint8_t *)kr));
    if (!strcmp(mode, "api")) {
        uint8_t key[255]; memset(key, 0x41, sizeof key);
        int r = rg_keyring_set(kr, 6, RG_AUTH_SRC_OPERATOR, key, 246);
        printf("rg_keyring_set(len=246) = %d (expect -1)\n", r);
        free(kr); return r == -1 ? 0 : 1;
    }
    if (!strcmp(mode, "sign")) {          /* CBMC cex: key_id 6, in_use 128, len 255, pkt[28] = source = 0 */
        kr->slot[6].in_use = 128; kr->slot[6].len = 255; kr->slot[6].source = 0;
        pkt[28] = 0;
        int r = rg_auth_sign(pkt, kr, 6);
        printf("sign = %d\n", r);
    } else {                              /* CBMC cex: pkt[48]=6, flags 255, rsvd 0, in_use 255, len 246 */
        kr->slot[6].in_use = 255; kr->slot[6].len = 246;
        pkt[48] = 6; pkt[49] = 255; pkt[50] = 0; pkt[51] = 0;
        int src = -1;
        int r = rg_auth_verify(pkt, kr, &src);
        printf("verify = %d src=%d\n", r, src);
    }
    free(kr);
    return 0;
}
