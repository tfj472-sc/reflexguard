/* A5: rg_keyring_parse_line on ANY NUL-terminated line of L <= A5_MAXLEN chars (default 96):
 * the line is a heap object of exactly L+1 bytes with line[L] == 0 and line[0..L-1] arbitrary
 * (so earlier NULs, bytes >= 0x80, tabs, CR/LF are all included). Any read past the object, i.e.
 * past the terminator, is a bounds failure. The prior keyring is ANY keyring satisfying KR_API
 * (see A2/A8), or NULL; line may be NULL.
 *   (a) memory safety: no out-of-bounds/invalid access (line, keyring, the stack key buffer),
 *       no signed or unsigned overflow, no undefined shift;
 *   (b) return value in {1, 0, -1, -2}; NULL keyring or NULL line -> -1;
 *   (c) r != 0  ->  the keyring is byte-for-byte unchanged (no partial write on rejection);
 *   (d) r == 0  ->  at most one slot changed, every slot satisfies KR_API afterwards (in
 *       particular the written slot has in_use 1, source operator/planner, 16 <= len <= 64,
 *       zero tail), so KR_API is preserved;
 *   (e) r == 1  <=>  after leading spaces/tabs/CR/LF the line is empty or starts with '#';
 *   (f) r == 0  ->  the first non-space character is a decimal digit (the key_id) and the line
 *       holds at least 2*16 hex digits (len >= 16 bytes was decoded from hex pairs).
 * Bound: L <= A5_MAXLEN. run_proofs_auth.sh runs -DA5_MAXLEN=40 (a success path then has a
 * 16..18-byte key). On 2026-11-30 (shared, swapping machine) neither L <= 96 (600 s) nor L <= 40
 * (840 s) finished; see results/proofs_auth_2026-11-30.txt for the bound that did. The "more than
 * 64 key bytes" path needs L >= 134 and is not covered by any A5 bound.
 */
#include "rg_auth.h"
#include <stdlib.h>
#include <string.h>
uint8_t nondet_u8(void);
size_t nondet_size(void);
int nondet_int(void);
#ifndef A5_MAXLEN
#define A5_MAXLEN 96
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
static int sp(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }
static int hx(char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'); }

int main(void) {
    size_t L = nondet_size();
    __CPROVER_assume(L <= A5_MAXLEN);
    char *line = malloc(L + 1);
    __CPROVER_assume(line != NULL);
    line[L] = '\0';                       /* line[0..L-1]: arbitrary bytes from malloc */
    rg_keyring_t kr;                      /* nondet, then constrained to KR_API */
    for (int i = 0; i < RG_AUTH_MAX_KEYS; i++) __CPROVER_assume(slot_api_ok(&kr.slot[i]));
    rg_keyring_t before = kr;
    int null_kr = nondet_int(), null_line = nondet_int();
    int r = rg_keyring_parse_line(null_kr ? NULL : &kr, null_line ? NULL : line);
    __CPROVER_assert(r == 1 || r == 0 || r == -1 || r == -2, "A5b: return value in {1,0,-1,-2}");
    if (null_kr || null_line) __CPROVER_assert(r == -1, "A5b: NULL keyring or line -> -1");
    if (r != 0) {
        int same = 1;
        for (int i = 0; i < RG_AUTH_MAX_KEYS; i++) if (!slot_eq(&kr.slot[i], &before.slot[i])) same = 0;
        __CPROVER_assert(same, "A5c: rejection/skip leaves keyring unchanged");
    }
    if (r == 0) {
        int changed = 0, ok = 1;
        for (int i = 0; i < RG_AUTH_MAX_KEYS; i++) {
            if (!slot_eq(&kr.slot[i], &before.slot[i])) changed++;
            if (!slot_api_ok(&kr.slot[i])) ok = 0;
        }
        __CPROVER_assert(changed <= 1, "A5d: success changes at most one slot");
        __CPROVER_assert(ok, "A5d: success keeps KR_API (in_use 1, operator/planner, 16..64, zero tail)");
    }
    if (!null_kr && !null_line) {
        size_t k = 0;
        while (k < L && sp(line[k])) k++;
        int blank = (line[k] == '\0' || line[k] == '#');
        __CPROVER_assert((r == 1) == blank, "A5e: r == 1 <=> blank line or '#' comment");
        if (r == 0) {
            __CPROVER_assert(line[k] >= '0' && line[k] <= '9', "A5f: success -> line starts with the decimal key_id");
            size_t nhex = 0;
            for (size_t i = 0; i < L; i++) if (hx(line[i])) nhex++;
            __CPROVER_assert(nhex >= 2 * RG_AUTH_KEY_MIN, "A5f: success -> at least 32 hex digits in the line");
        }
    }
    free(line);
    return 0;
}
