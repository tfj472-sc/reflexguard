/* Unit test of the link tag (qnx/src/rg_linkauth.c). The known-answer vector is also checked
 * in bridge/tests/test_linkauth.py (computed there with Python's hmac module). */
#include <stdio.h>
#include <string.h>
#include "../src/rg_linkauth.h"

static int fails = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

int main(void) {
    static const uint8_t kat_tag[8] = { 0xee, 0x8e, 0x3d, 0x3d, 0xc3, 0x3d, 0x82, 0xa5 };
    rg_link_t tx, rx;
    uint8_t b[RG_LINK_MAX_BASE + RG_LINK_TRAILER];
    memset(&tx, 0, sizeof tx);
    for (int i = 0; i < RG_LINK_KEY_LEN; i++) tx.key[i] = (uint8_t)i;
    rx = tx;
    memcpy(b, "ReflexGuard link", 16);
    /* known answer: key 00..1f, datagram "ReflexGuard link", t_ns 0x0102030405060708 */
    CHECK(rg_link_sign(&tx, b, 16, 0x0102030405060708ull) == 32);
    CHECK(b[16] == 0x08 && b[23] == 0x01);
    CHECK(memcmp(b + 24, kat_tag, 8) == 0);
    CHECK(rg_link_verify(&rx, b, 32, 16, 0, -1) == RG_LINK_OK);
    CHECK(rx.last_t_ns == 0x0102030405060708ull);
    /* replay of the same datagram: refused */
    CHECK(rg_link_verify(&rx, b, 32, 16, 0, -1) == RG_LINK_ERR_OLD);
    /* the sender raises a stamp that does not rise */
    CHECK(rg_link_sign(&tx, b, 16, 5) == 32 && tx.last_t_ns == 0x0102030405060709ull);
    CHECK(rg_link_verify(&rx, b, 32, 16, 0, -1) == RG_LINK_OK);
    /* wrong length, flipped bit, wrong key */
    CHECK(rg_link_sign(&tx, b, 16, 0) == 32);
    CHECK(rg_link_verify(&rx, b, 31, 16, 0, -1) == RG_LINK_ERR_LEN);
    CHECK(rg_link_verify(&rx, b, 16, 16, 0, -1) == RG_LINK_ERR_LEN);
    b[3] ^= 1;
    CHECK(rg_link_verify(&rx, b, 32, 16, 0, -1) == RG_LINK_ERR_TAG);
    b[3] ^= 1;
    rg_link_t other = rx; other.key[0] ^= 1;
    CHECK(rg_link_verify(&other, b, 32, 16, 0, -1) == RG_LINK_ERR_TAG);
    /* time window: |now - t| must be within it */
    uint64_t t = tx.last_t_ns;
    CHECK(rg_link_verify(&rx, b, 32, 16, t + 1001, 1000) == RG_LINK_ERR_SKEW);
    CHECK(rg_link_verify(&rx, b, 32, 16, t - 1001, 1000) == RG_LINK_ERR_SKEW);
    CHECK(rg_link_verify(&rx, b, 32, 16, t + 1000, 1000) == RG_LINK_OK);
    /* a too long base is refused on both sides */
    CHECK(rg_link_sign(&tx, b, RG_LINK_MAX_BASE + 1, 0) == 0);
    CHECK(rg_link_verify(&rx, b, RG_LINK_MAX_BASE + 1 + RG_LINK_TRAILER, RG_LINK_MAX_BASE + 1, 0, -1) == RG_LINK_ERR_LEN);
    /* key file: exactly 64 hex characters on the first line */
    uint8_t key[RG_LINK_KEY_LEN];
    const char *path = "build/linkauth_test_key.txt";
    FILE *f = fopen(path, "w");
    CHECK(f != NULL);
    if (f) { fputs("000102030405060708090a0b0c0d0e0f101112131415161718191A1B1C1D1E1F\n", f); fclose(f); }
    CHECK(rg_link_load_key(path, key) == 0 && memcmp(key, tx.key, sizeof key) == 0);
    f = fopen(path, "w");
    if (f) { fputs("000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f00\n", f); fclose(f); }
    CHECK(rg_link_load_key(path, key) == -1 && key[1] == 0);
    f = fopen(path, "w");
    if (f) { fputs("0001 2030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f\n", f); fclose(f); }
    CHECK(rg_link_load_key(path, key) == -1);
    remove(path);
    CHECK(rg_link_load_key("build/no_such_key_file", key) == -1);
    CHECK(rg_link_realtime_ns() > 1600000000ull * 1000000000ull);
    printf("linkauth_test: %d/%d checks passed\n", checks - fails, checks);
    return fails != 0;
}
