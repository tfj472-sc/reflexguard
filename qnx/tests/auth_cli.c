/* auth_cli -- verify hex-encoded 64-byte proposals against a keyring given on the command line.
 *
 *   auth_cli --key KEY_ID:SOURCE:HEXKEY [--key ...]  < packets.txt
 *
 * Each stdin line holds one packet as 128 hex digits. For each line prints
 *   "<STATUS> <code> <source> <crc_ok>"   e.g.  "AUTH_OK 0 1 1"  or  "AUTH_BAD_TAG -4 3 1"
 * where source is the authenticated source (3 = unknown on any failure).
 * Used by bridge/tests/test_auth.py to check that Python-signed packets verify in C.
 *
 * Build: cc -std=c99 -Wall -Wextra -O2 qnx/src/rg_auth.c qnx/tests/auth_cli.c -o auth_cli
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/rg_auth.h"

static int unhex(const char *h, uint8_t *out, size_t max, size_t *n) {
    size_t i = 0;
    while (h[2 * i] && h[2 * i] != '\n' && h[2 * i] != '\r') {
        unsigned v;
        if (i >= max || !h[2 * i + 1] || sscanf(h + 2 * i, "%2x", &v) != 1) return -1;
        out[i++] = (uint8_t)v;
    }
    *n = i;
    return 0;
}

static uint32_t crc32_ieee(const uint8_t *p, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

int main(int argc, char **argv) {
    rg_keyring_t kr;
    rg_keyring_init(&kr);
    for (int i = 1; i < argc; i += 2) {
        unsigned id, src; char hex[256]; uint8_t key[RG_AUTH_KEY_MAX]; size_t n;
        if (strcmp(argv[i], "--key") || i + 1 >= argc || sscanf(argv[i + 1], "%u:%u:%255s", &id, &src, hex) != 3 ||
            id > 255 || src > 255 || unhex(hex, key, sizeof key, &n) != 0 ||
            rg_keyring_set(&kr, (uint8_t)id, (uint8_t)src, key, n) != 0) {
            fprintf(stderr, "usage: %s --key KEY_ID:SOURCE:HEXKEY [...] < packets (bad arg near '%s')\n", argv[0], argv[i]);
            return 2;
        }
    }
    char line[512];
    while (fgets(line, sizeof line, stdin)) {
        uint8_t p[64]; size_t n;
        if (line[0] == '\n' || line[0] == '#') continue;
        if (unhex(line, p, sizeof p, &n) != 0 || n != 64) { printf("BAD_INPUT -100 3 0\n"); continue; }
        int src = -1;
        int st = rg_auth_verify(p, &kr, &src);
        uint32_t crc = (uint32_t)p[60] | (uint32_t)p[61] << 8 | (uint32_t)p[62] << 16 | (uint32_t)p[63] << 24;
        printf("%s %d %d %d\n", rg_auth_status_name(st), st, src, crc32_ieee(p, 60) == crc);
    }
    rg_keyring_wipe(&kr);
    return 0;
}
