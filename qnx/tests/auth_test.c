/* Unit tests for rg_auth: FIPS 180-2 SHA-256 vectors, RFC 4231 HMAC-SHA256 test cases 1-7,
 * and proposal sign/verify behaviour (per-source binding, tamper, missing tag, wrong key).
 *
 * Build (repo root):
 *   cc -std=c99 -Wall -Wextra -O2 qnx/src/rg_auth.c qnx/tests/auth_test.c -o /tmp/auth_test && /tmp/auth_test
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/rg_auth.h"

static int fails, checks;

static void hex2bin(const char *h, uint8_t *out, size_t *n) {
    size_t i = 0;
    for (; h[2 * i] && h[2 * i + 1]; i++) { unsigned v; sscanf(h + 2 * i, "%2x", &v); out[i] = (uint8_t)v; }
    *n = i;
}

static void expect_hex(const char *name, const uint8_t *got, const char *want_hex) {
    uint8_t want[64]; size_t n;
    hex2bin(want_hex, want, &n);
    checks++;
    if (memcmp(got, want, n) != 0) {
        fails++;
        printf("FAIL %s\n  got  ", name);
        for (size_t i = 0; i < n; i++) printf("%02x", got[i]);
        printf("\n  want %s\n", want_hex);
    } else {
        printf("ok   %s\n", name);
    }
}

static void expect_int(const char *name, int got, int want) {
    checks++;
    if (got != want) { fails++; printf("FAIL %s: got %d (%s) want %d (%s)\n", name, got, rg_auth_status_name(got), want, rg_auth_status_name(want)); }
    else printf("ok   %s\n", name);
}

static void sha_tests(void) {
    uint8_t d[32];
    rg_sha256("", 0, d);
    expect_hex("sha256('')", d, "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    rg_sha256("abc", 3, d);
    expect_hex("sha256('abc')", d, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    const char *m56 = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    rg_sha256(m56, strlen(m56), d);
    expect_hex("sha256(56-byte)", d, "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    /* one million 'a', fed in odd-sized chunks to exercise buffering */
    rg_sha256_ctx c; uint8_t a[997]; memset(a, 'a', sizeof a);
    rg_sha256_init(&c);
    size_t left = 1000000;
    while (left) { size_t k = left < sizeof a ? left : sizeof a; rg_sha256_update(&c, a, k); left -= k; }
    rg_sha256_final(&c, d);
    expect_hex("sha256(1M x 'a')", d, "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
}

static void hmac_tests(void) {
    uint8_t k[131], m[200], d[32];
    /* RFC 4231 4.2 .. 4.8 */
    memset(k, 0x0b, 20);
    rg_hmac_sha256(k, 20, "Hi There", 8, d);
    expect_hex("RFC4231 TC1", d, "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7");
    rg_hmac_sha256((const uint8_t *)"Jefe", 4, "what do ya want for nothing?", 28, d);
    expect_hex("RFC4231 TC2", d, "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843");
    memset(k, 0xaa, 20); memset(m, 0xdd, 50);
    rg_hmac_sha256(k, 20, m, 50, d);
    expect_hex("RFC4231 TC3", d, "773ea91e36800e46854db8ebd09181a72959098b3ef8c122d9635514ced565fe");
    for (int i = 0; i < 25; i++) k[i] = (uint8_t)(i + 1);
    memset(m, 0xcd, 50);
    rg_hmac_sha256(k, 25, m, 50, d);
    expect_hex("RFC4231 TC4", d, "82558a389a443c0ea4cc819899f2083a85f0faa3e578f8077a2e3ff46729665b");
    memset(k, 0x0c, 20);
    rg_hmac_sha256(k, 20, "Test With Truncation", 20, d);
    expect_hex("RFC4231 TC5 (128-bit truncation)", d, "a3b6167473100ee06e0c796c2955552b");
    memset(k, 0xaa, 131);
    const char *t6 = "Test Using Larger Than Block-Size Key - Hash Key First";
    rg_hmac_sha256(k, 131, t6, strlen(t6), d);
    expect_hex("RFC4231 TC6", d, "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54");
    const char *t7 = "This is a test using a larger than block-size key and a larger than block-size data. "
                     "The key needs to be hashed before being used by the HMAC algorithm.";
    rg_hmac_sha256(k, 131, t7, strlen(t7), d);
    expect_hex("RFC4231 TC7", d, "9b09ffa71b942fcb27635fbcd5b0e944bfdc63644f0713938a7f51535c3a35e2");
}

static void ct_tests(void) {
    uint8_t a[8] = {1, 2, 3, 4, 5, 6, 7, 8}, b[8];
    memcpy(b, a, 8);
    expect_int("ct_equal same", rg_auth_ct_equal(a, b, 8), 1);
    for (int i = 0; i < 8; i++) {
        for (int bit = 0; bit < 8; bit++) {
            memcpy(b, a, 8); b[i] ^= (uint8_t)(1u << bit);
            if (rg_auth_ct_equal(a, b, 8) != 0) { fails++; printf("FAIL ct_equal byte %d bit %d\n", i, bit); }
            checks++;
        }
    }
    printf("ok   ct_equal detects every single-bit difference\n");
}

/* A planner proposal: seq 42, t 123456789, vx 0.5, source=planner, target (1,5). Key 0x40..0x5f, key_id 1.
 * The expected packet was produced independently with Python's hmac/zlib (see bridge/tests). */
static const char *KAT_PKT =
    "524750312a00000015cd5b07000000000000003f00000000000000000100010000000000000000000000803f0000a040"
    "0101000067453f9056e55589d28b9f94";

static void base_packet(uint8_t p[64], uint8_t source) {
    uint8_t tmp[64]; size_t n;
    hex2bin(KAT_PKT, tmp, &n);
    memcpy(p, tmp, 64);
    memset(p + 48, 0, 16); /* strip auth + crc */
    p[28] = source;
}

static void packet_tests(void) {
    rg_keyring_t kr; rg_keyring_init(&kr);
    uint8_t planner_key[32], operator_key[32];
    for (int i = 0; i < 32; i++) { planner_key[i] = (uint8_t)(0x40 + i); operator_key[i] = (uint8_t)(0xA0 + i); }
    expect_int("keyring: planner key in slot 1", rg_keyring_set(&kr, 1, RG_AUTH_SRC_PLANNER, planner_key, 32), 0);
    expect_int("keyring: operator key in slot 0", rg_keyring_set(&kr, 0, RG_AUTH_SRC_OPERATOR, operator_key, 32), 0);
    expect_int("keyring: scene_text may not hold a key", rg_keyring_set(&kr, 2, RG_AUTH_SRC_SCENE_TEXT, planner_key, 32), -2);
    expect_int("keyring: unknown may not hold a key", rg_keyring_set(&kr, 3, RG_AUTH_SRC_UNKNOWN, planner_key, 32), -2);
    expect_int("keyring: short key refused", rg_keyring_set(&kr, 4, RG_AUTH_SRC_PLANNER, planner_key, 8), -1);
    expect_int("keyring: key_id out of range", rg_keyring_set(&kr, RG_AUTH_MAX_KEYS, RG_AUTH_SRC_PLANNER, planner_key, 32), -1);

    uint8_t p[64]; int src;
    base_packet(p, RG_AUTH_SRC_PLANNER);
    expect_int("sign planner/key1", rg_auth_sign(p, &kr, 1), RG_AUTH_OK);
    expect_hex("signed packet matches Python KAT", p, KAT_PKT);
    expect_int("verify planner/key1", rg_auth_verify(p, &kr, &src), RG_AUTH_OK);
    expect_int("  -> source planner", src, RG_AUTH_SRC_PLANNER);

    /* the AI holds only the planner key: it cannot sign an operator-labelled packet ... */
    base_packet(p, RG_AUTH_SRC_OPERATOR);
    expect_int("sign operator label with planner key refused", rg_auth_sign(p, &kr, 1), RG_AUTH_ERR_SOURCE_MISMATCH);
    /* ... and if it computes the tag itself anyway, the receiver refuses the label */
    base_packet(p, RG_AUTH_SRC_PLANNER);
    rg_auth_sign(p, &kr, 1);
    {   /* re-tag an operator-labelled body with the planner key, bypassing sign()'s check */
        uint8_t mac[32];
        p[28] = RG_AUTH_SRC_OPERATOR;
        rg_hmac_sha256(planner_key, 32, p, RG_AUTH_MAC_LEN, mac);
        memcpy(p + 52, mac, 8);
    }
    expect_int("planner-keyed operator label rejected", rg_auth_verify(p, &kr, &src), RG_AUTH_ERR_SOURCE_MISMATCH);
    expect_int("  -> source unknown", src, RG_AUTH_SRC_UNKNOWN);
    /* forging key_id 0 (operator slot) with the planner key fails the tag */
    p[48] = 0;
    expect_int("planner key claiming operator key_id", rg_auth_verify(p, &kr, &src), RG_AUTH_ERR_BAD_TAG);

    /* operator path works with the operator key */
    base_packet(p, RG_AUTH_SRC_OPERATOR);
    expect_int("sign operator/key0", rg_auth_sign(p, &kr, 0), RG_AUTH_OK);
    expect_int("verify operator/key0", rg_auth_verify(p, &kr, &src), RG_AUTH_OK);
    expect_int("  -> source operator", src, RG_AUTH_SRC_OPERATOR);

    /* legacy / unsigned packets */
    base_packet(p, RG_AUTH_SRC_OPERATOR);
    expect_int("no tag", rg_auth_verify(p, &kr, &src), RG_AUTH_ERR_NO_TAG);
    expect_int("  -> source unknown", src, RG_AUTH_SRC_UNKNOWN);
    /* claims a tag, but it is zeros */
    p[49] = 1;
    expect_int("zero tag", rg_auth_verify(p, &kr, &src), RG_AUTH_ERR_BAD_TAG);
    /* empty key slot */
    p[48] = 5;
    expect_int("empty key slot", rg_auth_verify(p, &kr, &src), RG_AUTH_ERR_KEY_ID);
    p[48] = 200;
    expect_int("key_id out of range", rg_auth_verify(p, &kr, &src), RG_AUTH_ERR_KEY_ID);

    /* reserved u16 must be zero */
    base_packet(p, RG_AUTH_SRC_PLANNER); rg_auth_sign(p, &kr, 1); p[50] = 1;
    expect_int("reserved nonzero", rg_auth_verify(p, &kr, &src), RG_AUTH_ERR_RESERVED);

    /* any single-bit change inside the MAC span [0,52) or the tag breaks verification */
    int tamper_ok = 1;
    for (int bit = 0; bit < 60 * 8; bit++) {
        if (bit / 8 == 48 || bit / 8 == 49 || bit / 8 == 50 || bit / 8 == 51) continue; /* own codes above */
        base_packet(p, RG_AUTH_SRC_PLANNER); rg_auth_sign(p, &kr, 1);
        p[bit / 8] ^= (uint8_t)(1u << (bit % 8));
        int r = rg_auth_verify(p, &kr, &src);
        if (r == RG_AUTH_OK || src != RG_AUTH_SRC_UNKNOWN) { tamper_ok = 0; printf("  tamper bit %d accepted (%d)\n", bit, r); }
        checks++;
    }
    if (!tamper_ok) fails++;
    printf("%s every single-bit tamper of bytes 0..47 and 52..59 rejected\n", tamper_ok ? "ok  " : "FAIL");

    /* wrong key with the right key_id (e.g. key rotated on the receiver) */
    rg_keyring_t other; rg_keyring_init(&other);
    uint8_t k2[32]; memset(k2, 0x77, 32);
    rg_keyring_set(&other, 1, RG_AUTH_SRC_PLANNER, k2, 32);
    base_packet(p, RG_AUTH_SRC_PLANNER); rg_auth_sign(p, &kr, 1);
    expect_int("wrong key for key_id", rg_auth_verify(p, &other, &src), RG_AUTH_ERR_BAD_TAG);

    expect_int("NULL keyring", rg_auth_verify(p, NULL, &src), RG_AUTH_ERR_ARG);
    rg_keyring_wipe(&kr);
    expect_int("wiped keyring", rg_auth_verify(p, &kr, &src), RG_AUTH_ERR_KEY_ID);
}

static void parse_tests(void) {
    rg_keyring_t kr; rg_keyring_init(&kr);
    expect_int("parse: comment", rg_keyring_parse_line(&kr, "  # operator console key\n"), 1);
    expect_int("parse: blank", rg_keyring_parse_line(&kr, "\n"), 1);
    expect_int("parse: planner", rg_keyring_parse_line(&kr, "1 planner 404142434445464748494a4b4c4d4e4f505152535455565758595a5b5c5d5e5f\n"), 0);
    expect_int("parse: operator numeric", rg_keyring_parse_line(&kr, "0\t0\tA0A1A2A3A4A5A6A7A8A9AAABACADAEAF"), 0);
    expect_int("parse: scene_text refused", rg_keyring_parse_line(&kr, "2 scene_text 404142434445464748494a4b4c4d4e4f"), -2);
    expect_int("parse: source 2 refused", rg_keyring_parse_line(&kr, "2 2 404142434445464748494a4b4c4d4e4f"), -2);
    expect_int("parse: odd hex", rg_keyring_parse_line(&kr, "3 planner 404142434445464748494a4b4c4d4e4"), -1);
    expect_int("parse: short key", rg_keyring_parse_line(&kr, "3 planner 4041"), -1);
    expect_int("parse: bad id", rg_keyring_parse_line(&kr, "9 planner 404142434445464748494a4b4c4d4e4f"), -1);
    expect_int("parse: trailing junk", rg_keyring_parse_line(&kr, "3 planner 404142434445464748494a4b4c4d4e4f x"), -1);
    expect_int("parse: slot1 source", kr.slot[1].source, RG_AUTH_SRC_PLANNER);
    expect_int("parse: slot1 len", kr.slot[1].len, 32);
    expect_int("parse: slot0 len", kr.slot[0].len, 16);
    expect_int("parse: slot2 empty", kr.slot[2].in_use, 0);
    /* the parsed planner key reproduces the KAT */
    uint8_t p[64]; size_t n; hex2bin(KAT_PKT, p, &n);
    int src;
    expect_int("parse: KAT verifies with parsed keyring", rg_auth_verify(p, &kr, &src), RG_AUTH_OK);
}

int main(void) {
    parse_tests();
    sha_tests();
    hmac_tests();
    ct_tests();
    packet_tests();
    printf("%s: %d/%d checks passed\n", fails ? "FAILED" : "PASSED", checks - fails, checks);
    return fails ? 1 : 0;
}
