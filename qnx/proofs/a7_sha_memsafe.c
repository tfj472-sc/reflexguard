/* A7: bounded memory safety of the SHA-256 streaming code and of HMAC-SHA256 (REAL code).
 * (Functional correctness of SHA-256 = known-answer tests is left to qnx/tests/auth_test.c;
 * it is not a sensible CBMC query.)
 *
 * Default (A7_SHA): for EVERY total length L <= A7_MAXLEN and EVERY pair of split
 * points 0 <= s1 <= s2 <= L, hashing a heap buffer of exactly L bytes (NULL when L == 0) as
 * init; update(d, s1); update(d+s1, s2-s1); update(d+s2, L-s2); final(out)
 * performs no out-of-bounds/invalid access, no signed overflow, no undefined shift, and keeps
 * the context invariant after every update: nbuf < 64, nbuf == nbytes % 64, nbytes == bytes fed
 * so far; final writes out[0..31] only and zeroes the context. Data bytes are arbitrary.
 *
 *  -DA7_HMAC: rg_hmac_sha256(key, klen, msg, mlen, out) for EVERY klen <= A7_KMAX and
 *   mlen <= A7_MMAX (defaults 72 and 64; -DA7_M52 fixes mlen = 52, the compute_tag shape) on heap objects of exactly klen / mlen bytes (NULL when 0): no
 *   out-of-bounds access, for both the "key <= 64 bytes" and the "hash the key first" paths,
 *   and out[0..31] is the only thing written (out is a heap object of exactly 32 bytes).
 * run_proofs_auth.sh runs A7 with -DA7_MAXLEN=72 (every nbuf value 0..63 at final(), one- and
 * two-block padding, updates crossing a block boundary). On 2026-11-30 (shared, swapping machine)
 * neither L <= 130 (600 s) nor L <= 72 (840 s) finished; see the results file for what did.
 * A7h/A7H (HMAC) did finish.
 * Unwinding: rg_sha256_update.0 (the 64-byte block loop) needs at most 3 iterations here;
 * --unwindset rg_sha256_update.0:5 with --unwinding-assertions checks that.
 */
#include "rg_auth.h"
#include <stdlib.h>
#include <string.h>
size_t nondet_size(void);
#ifndef A7_MAXLEN
#define A7_MAXLEN 130
#endif

#ifndef A7_KMAX
#define A7_KMAX 72
#endif
#ifndef A7_MMAX
#define A7_MMAX 64
#endif

#ifndef A7_HMAC
static void inv(const rg_sha256_ctx *c, size_t fed) {
    __CPROVER_assert(c->nbuf < 64, "A7: nbuf < 64 after update");
    __CPROVER_assert(c->nbytes == fed, "A7: nbytes == bytes fed so far");
    __CPROVER_assert(c->nbuf == (size_t)(c->nbytes % 64u), "A7: nbuf == nbytes mod 64");
}
int main(void) {
    size_t L = nondet_size(), s1 = nondet_size(), s2 = nondet_size();
    __CPROVER_assume(L <= A7_MAXLEN && s1 <= s2 && s2 <= L);
    uint8_t *d = L ? malloc(L) : NULL;
    __CPROVER_assume(L == 0 || d != NULL);
    uint8_t *out = malloc(32);
    __CPROVER_assume(out != NULL);
    rg_sha256_ctx c;
    rg_sha256_init(&c);
    inv(&c, 0);
    rg_sha256_update(&c, d, s1);           inv(&c, s1);
    rg_sha256_update(&c, d ? d + s1 : d, s2 - s1); inv(&c, s2);
    rg_sha256_update(&c, d ? d + s2 : d, L - s2);  inv(&c, L);
    rg_sha256_final(&c, out);
    const uint8_t *cb = (const uint8_t *)&c;
    int z = 1;
    for (size_t i = 0; i < sizeof c; i++) if (cb[i]) z = 0;
    __CPROVER_assert(z, "A7: final zeroes the context");
    free(out); free(d);
    return 0;
}
#else
int main(void) {
    size_t kl = nondet_size(), ml = nondet_size();
    __CPROVER_assume(kl <= A7_KMAX && ml <= A7_MMAX);
#ifdef A7_M52
    __CPROVER_assume(ml == RG_AUTH_MAC_LEN);
#endif
    uint8_t *k = kl ? malloc(kl) : NULL;
    uint8_t *m = ml ? malloc(ml) : NULL;
    uint8_t *out = malloc(32);
    __CPROVER_assume((kl == 0 || k != NULL) && (ml == 0 || m != NULL) && out != NULL);
    rg_hmac_sha256(k, kl, m, ml, out);
    free(out); free(m); free(k);
    return 0;
}
#endif
