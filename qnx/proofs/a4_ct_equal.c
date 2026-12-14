/* A4: rg_auth_ct_equal(a, b, n) == (memcmp(a, b, n) == 0) for EVERY n <= A4_MAXN (8 = the tag
 * length) and EVERY content of a and b, where a and b are heap objects of exactly n bytes
 * (NULL when n == 0), so any read outside a[0..n-1] / b[0..n-1] is a bounds failure.
 * Also: the result is 0 or 1, the inputs are not modified, and an independent byte-loop oracle
 * agrees. Run with --unwind 9 --unwinding-assertions: the loop runs at most n <= 8 times.
 *
 * "No early exit" is shown by structure, not by this harness: run_proofs_auth.sh (A4s) extracts
 * the GOTO program of rg_auth_ct_equal and checks that its only conditional jump is the loop
 * guard "i < n" (i starts at 0, is incremented unconditionally), so for a fixed n the loop runs
 * exactly n times whatever the data; acc is volatile, so a compiler must keep all n
 * read-modify-writes. A4t (expected cbmc=fail) shows the bound is reached: with n = 8 and
 * --unwindset rg_auth_ct_equal.0:8 the unwinding assertion fails.
 */
#include "rg_auth.h"
#include <stdlib.h>
#include <string.h>
uint8_t nondet_u8(void);
size_t nondet_size(void);
#ifndef A4_MAXN
#define A4_MAXN 8
#endif

int main(void) {
    size_t n = nondet_size();
#ifdef A4_N
    __CPROVER_assume(n == A4_N);
#else
    __CPROVER_assume(n <= A4_MAXN);
#endif
    uint8_t *a = n ? malloc(n) : NULL;
    uint8_t *b = n ? malloc(n) : NULL;
    __CPROVER_assume(n == 0 || (a != NULL && b != NULL));
    uint8_t ca[A4_MAXN], cb[A4_MAXN];
    for (size_t i = 0; i < n; i++) { ca[i] = a[i]; cb[i] = b[i]; }
    int r = rg_auth_ct_equal(a, b, n);
    __CPROVER_assert(r == 0 || r == 1, "A4: result is 0 or 1");
    /* memcmp(NULL, NULL, 0) is UB (and flagged by CBMC's model), so n == 0 compares as equal */
    __CPROVER_assert(r == (n == 0 || memcmp(a, b, n) == 0), "A4: ct_equal == (memcmp == 0)");
    int spec = 1;
    for (size_t i = 0; i < n; i++) if (a[i] != b[i]) spec = 0;
    __CPROVER_assert(r == spec, "A4: ct_equal == independent byte-loop oracle");
    int same = 1;
    for (size_t i = 0; i < n; i++) if (a[i] != ca[i] || b[i] != cb[i]) same = 0;
    __CPROVER_assert(same, "A4: inputs not modified");
    free(a); free(b);
    return 0;
}
