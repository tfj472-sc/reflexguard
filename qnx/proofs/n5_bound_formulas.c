/* N5: the bound formulas rg_nms_iou_bound() / rg_nms_heap_bound() of rg_nms.h.
 *
 * CBMC part (default; run with --unsigned-overflow-check --signed-overflow-check
 * --undefined-shift-check --conversion-check), for ALL uint32 inputs K, M, n:
 *   N5a  neither function wraps around or overflows (the subtraction in the IoU
 *        bound never underflows, no product overflows, no bad shift), and
 *        rg_floor_log2's loop runs at most 10 times (K is clamped first);
 *   N5b  rg_nms_iou_bound(K, M) == 0 iff min(M, min(K,1024)) < 2.
 *   (Equalities between two different polynomial forms are a multiplier-
 *    equivalence query, which bit-blasting does not finish: an attempt to prove
 *    N5c below in CBMC was stopped after 600 s. They are checked exhaustively
 *    instead, see N5x.)
 *
 * Native exhaustive part (-DN5_NATIVE, plain cc): for EVERY K, M in [0, 1100]
 * (which contains every distinct (Kc, Mc) after the clamp to 1024, plus 76
 * values above it on each axis) and K, M in {2^31, UINT32_MAX-1, UINT32_MAX}:
 *   N5c  rg_nms_iou_bound(K, M) == (Mc-1)(2Kc-Mc)/2 for Mc >= 2, else 0,
 *        with Kc = min(K,1024), Mc = min(M,Kc), computed in 128-bit arithmetic;
 *   N5d  == sum_{t=0}^{Mc-2} (Kc-1-t) computed by a loop (the header's argument);
 *   N5e  <= 1024*1023/2 = 523776, monotone non-decreasing in K and in M;
 *   N5f  rg_nms_heap_bound(n, K) == n(1+2L) + 2*Kc*L (L = floor(log2 Kc), 0 for
 *        Kc == 0), in 128-bit arithmetic, for every K in [0, 1100] and n in
 *        [0, 4096] u [2^32-4096, 2^32-1], and <= (2^32-1)*21 + 20480. */
#include "rg_nms.h"

#ifndef N5_NATIVE
uint32_t nondet_u32(void);
int main(void)
{
    uint32_t K = nondet_u32(), M = nondet_u32(), n = nondet_u32();
    uint32_t Kc = K < RG_NMS_MAX_K ? K : RG_NMS_MAX_K;
    uint32_t Mc = M < Kc ? M : Kc;
    uint64_t b = rg_nms_iou_bound(K, M);
    uint64_t h = rg_nms_heap_bound(n, K);
    __CPROVER_assert((b == 0u) == (Mc < 2u), "N5b: iou bound is 0 iff min(M,K) < 2");
    (void)h; /* N5a: the overflow / shift / unwinding checks inside both calls */
    return 0;
}
#else
#include <stdio.h>
typedef unsigned __int128 u128;
static unsigned long long fails = 0, checks = 0;
#define CHECK(c, ...) do { checks++; if (!(c)) { if (fails++ < 10) { printf("FAIL: " __VA_ARGS__); printf("\n"); } } } while (0)
static uint32_t clampK(uint32_t K) { return K < RG_NMS_MAX_K ? K : RG_NMS_MAX_K; }
static u128 spec_iou(uint32_t K, uint32_t M)
{
    uint32_t Kc = clampK(K), Mc = M < Kc ? M : Kc;
    if (Mc < 2u) return 0;
    return ((u128)(Mc - 1u) * (u128)(2u * (u128)Kc - Mc)) / 2u;
}
static u128 sum_iou(uint32_t K, uint32_t M)
{
    uint32_t Kc = clampK(K), Mc = M < Kc ? M : Kc, t;
    u128 s = 0;
    for (t = 0; t + 2u <= Mc; t++) s += (u128)(Kc - 1u - t);
    return s;
}
static u128 spec_heap(uint32_t n, uint32_t K)
{
    uint32_t Kc = clampK(K), L = 0;
    if (Kc == 0u) return 0;
    while ((2ull << L) <= Kc) L++;
    return (u128)n * (1u + 2u * (u128)L) + 2u * (u128)Kc * L;
}
int main(void)
{
    static const uint32_t big[] = { 2147483648u, 4294967294u, 4294967295u };
    uint32_t vals[1101 + 3];
    size_t nv = 0, a, b2;
    uint32_t K, M, n;
    for (K = 0; K <= 1100u; K++) vals[nv++] = K;
    for (a = 0; a < 3; a++) vals[nv++] = big[a];
    for (a = 0; a < nv; a++) {
        K = vals[a];
        for (b2 = 0; b2 < nv; b2++) {
            uint64_t v;
            M = vals[b2];
            v = rg_nms_iou_bound(K, M);
            CHECK((u128)v == spec_iou(K, M), "N5c K=%u M=%u got %llu", K, M, (unsigned long long)v);
            CHECK((u128)v == sum_iou(K, M), "N5d K=%u M=%u", K, M);
            CHECK(v <= 523776ull, "N5e max K=%u M=%u", K, M);
            if (a + 1 < nv) CHECK(rg_nms_iou_bound(vals[a + 1], M) >= v, "N5e mono K K=%u M=%u", K, M);
            if (b2 + 1 < nv) CHECK(rg_nms_iou_bound(K, vals[b2 + 1]) >= v, "N5e mono M K=%u M=%u", K, M);
        }
        for (n = 0; ; n++) {
            uint64_t h = rg_nms_heap_bound(n, K);
            CHECK((u128)h == spec_heap(n, K), "N5f n=%u K=%u", n, K);
            CHECK(h <= 4294967295ull * 21u + 20480u, "N5f max n=%u K=%u", n, K);
            if (n == 4096u) n = 4294967295u - 4096u;
            if (n == 4294967295u) break;
        }
    }
    printf("N5x native exhaustive: %llu checks, %llu failed\n", checks, fails);
    return fails ? 1 : 0;
}
#endif
