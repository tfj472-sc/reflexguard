/* P6: memory safety of the wire codec (run with --bounds-check --pointer-check).
 *  P6_DECODE (default): rg_decode_proposal(buf, len) on a heap object of
 *    exactly len bytes, for every len in [0, RG_P6_MAXLEN] (incl. 0 and NULL
 *    when len == 0), never reads outside the object, and returns -1 iff
 *    len < 64. The function reads only b[0..63] when len >= 64, so lengths
 *    above the bound behave identically (it never indexes by len).
 *  P6_ENCODE: rg_encode_decision writes only out[0..47] for any decision.
 *  P6_CRC: rg_crc32(buf, n) stays in bounds for every n <= RG_P6_CRCMAX. */
#include "rg_proof_common.h"
#include <stdlib.h>
#ifndef RG_P6_MAXLEN
#define RG_P6_MAXLEN 4096
#endif
#ifndef RG_P6_CRCMAX
#define RG_P6_CRCMAX 128
#endif
int main(void) {
#if defined(P6_ENCODE)
    rg_decision_t d; memset(&d, 0, sizeof d);
    d.vx = any_float(); d.vy = any_float(); d.wz = any_float(); d.range_m = any_float();
    d.decision = nondet_u8(); d.reason = nondet_u8(); d.seq = nondet_u32(); d.t_decided_ns = nondet_u64();
    d.decide_ns = nondet_u32();
    uint8_t *out = malloc(RG_DECISION_SIZE);
    __CPROVER_assume(out != NULL);
    rg_encode_decision(&d, out);
    free(out);
#elif defined(P6_CRC)
    size_t n = nondet_size();
    __CPROVER_assume(n <= RG_P6_CRCMAX);
    uint8_t *b = malloc(n);
    __CPROVER_assume(b != NULL || n == 0);
    (void)rg_crc32(b, n);
    free(b);
#else
    size_t len = nondet_size();
    __CPROVER_assume(len <= RG_P6_MAXLEN);
    uint8_t *buf = len ? malloc(len) : NULL;
    __CPROVER_assume(buf != NULL || len == 0);
    rg_proposal_t p;
    int rc = rg_decode_proposal(buf, len, &p);
    __CPROVER_assert((rc == -1) == (len < RG_PROPOSAL_SIZE), "P6: returns -1 iff len < 64");
    free(buf);
#endif
    return 0;
}
