/* auth_repro_2 (auth finding F2, AF2 in docs/assurance.md): with a hand-filled slot {in_use 128, len 0, source 128}, anyone
 * can mint a tag (HMAC with the empty key) and verify returns OK with source_out = 128 (neither
 * operator nor planner). The API paths that build a keyring (rg_keyring_set, rg_keyring_parse_line)
 * refuse such a slot (checked below).
 *   cc -g -fsanitize=address,undefined -I../src auth_repro_2.c ../src/rg_auth.c -o /tmp/r2 && /tmp/r2 */
#include "rg_auth.h"
#include <stdio.h>
#include <string.h>
int main(void) {
    rg_keyring_t kr; rg_keyring_init(&kr);
    kr.slot[0].in_use = 128; kr.slot[0].len = 0; kr.slot[0].source = 128;
    uint8_t pkt[64]; memset(pkt, 0x77, sizeof pkt);
    pkt[28] = 128; pkt[48] = 0; pkt[49] = RG_AUTH_FLAG_TAG; pkt[50] = 0; pkt[51] = 0;
    uint8_t mac[32], dummy = 0;
    rg_hmac_sha256(&dummy, 0, pkt, RG_AUTH_MAC_LEN, mac);   /* attacker: no secret needed */
    memcpy(pkt + RG_AUTH_OFF_TAG, mac, RG_AUTH_TAG_LEN);
    int src = -1;
    int r = rg_auth_verify(pkt, &kr, &src);
    printf("forged verify = %d (%s) source_out=%d\n", r, rg_auth_status_name(r), src);
    /* API reachability */
    rg_keyring_t k2; rg_keyring_init(&k2);
    uint8_t key[64]; memset(key, 0x11, sizeof key);
    int a = rg_keyring_set(&k2, 0, 128, key, 0), b = rg_keyring_set(&k2, 0, 128, key, 16),
        c = rg_keyring_set(&k2, 0, RG_AUTH_SRC_OPERATOR, key, 0), d = rg_keyring_set(&k2, 0, 2, key, 16);
    int e = rg_keyring_parse_line(&k2, "0 operator \n"), f = rg_keyring_parse_line(&k2, "0 9 00112233445566778899aabbccddeeff\n"),
        g = rg_keyring_parse_line(&k2, "0 2 00112233445566778899aabbccddeeff\n"), h = rg_keyring_parse_line(&k2, "0 operator 0011\n");
    printf("set(src128,len0)=%d set(src128,len16)=%d set(op,len0)=%d set(src2,len16)=%d\n", a, b, c, d);
    printf("parse(empty key)=%d parse(src 9)=%d parse(src 2)=%d parse(2-byte key)=%d\n", e, f, g, h);
    int any = 0; for (int i = 0; i < 8; i++) any |= k2.slot[i].in_use;
    printf("API-built keyring has an in-use slot: %d\n", any);
    return 0;
}
