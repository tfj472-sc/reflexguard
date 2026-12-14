/* ReflexGuard link tag (rg_linkauth.h; docs/auth-integration.md section 8). */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "rg_auth.h"
#include "rg_linkauth.h"

static void wipe(void *p, size_t n) { volatile uint8_t *v = (volatile uint8_t *)p; while (n--) *v++ = 0; }

static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

int rg_link_load_key(const char *path, uint8_t key[RG_LINK_KEY_LEN]) {
    char line[128];
    int ok = 0;
    FILE *f = fopen(path, "r");
    if (f) { ok = fgets(line, sizeof line, f) != NULL; fclose(f); }
    for (int k = 0; ok && k < RG_LINK_KEY_LEN; k++) {
        int hi = hexval(line[2 * k]), lo = hi < 0 ? -1 : hexval(line[2 * k + 1]);
        if (lo < 0) ok = 0; else key[k] = (uint8_t)(hi << 4 | lo);
    }
    if (ok) {   /* exactly 64 hex characters, then the end of the line */
        const char *e = line + 2 * RG_LINK_KEY_LEN;
        if (*e == '\r') e++;
        ok = *e == '\n' || *e == '\0';
    }
    wipe(line, sizeof line);
    if (!ok) wipe(key, RG_LINK_KEY_LEN);
    return ok ? 0 : -1;
}

uint64_t rg_link_realtime_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0 || ts.tv_sec < 0) return 0;
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

size_t rg_link_sign(rg_link_t *l, uint8_t *buf, size_t len, uint64_t t_ns) {
    uint8_t mac[32];
    if (len > RG_LINK_MAX_BASE) return 0;
    if (t_ns <= l->last_t_ns) t_ns = l->last_t_ns + 1;   /* the link's stamps always rise */
    l->last_t_ns = t_ns;
    for (int i = 0; i < 8; i++) buf[len + i] = (uint8_t)(t_ns >> (8 * i));
    rg_hmac_sha256(l->key, RG_LINK_KEY_LEN, buf, len + 8, mac);
    memcpy(buf + len + 8, mac, 8);
    return len + RG_LINK_TRAILER;
}

int rg_link_verify(rg_link_t *l, const uint8_t *buf, size_t n, size_t base, uint64_t now_ns, int64_t window_ns) {
    uint8_t mac[32];
    uint64_t t = 0;
    if (base > RG_LINK_MAX_BASE || n != base + RG_LINK_TRAILER) return RG_LINK_ERR_LEN;
    rg_hmac_sha256(l->key, RG_LINK_KEY_LEN, buf, base + 8, mac);
    if (!rg_auth_ct_equal(mac, buf + base + 8, 8)) return RG_LINK_ERR_TAG;
    for (int i = 7; i >= 0; i--) t = t << 8 | buf[base + i];
    if (t <= l->last_t_ns) return RG_LINK_ERR_OLD;
    if (window_ns >= 0) {
        uint64_t d = now_ns > t ? now_ns - t : t - now_ns;
        if (d > (uint64_t)window_ns) return RG_LINK_ERR_SKEW;
    }
    l->last_t_ns = t;
    return RG_LINK_OK;
}
