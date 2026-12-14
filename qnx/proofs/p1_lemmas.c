/* P1 float lemmas, proved separately so the solver only sees the arithmetic
 * (rg_decide's step 8 copied verbatim). LIM is one of the limits the demo
 * config can produce: 0.25, 0.5, 1.0, 1.5 (min of zone/source/robot values).
 *  L_ACCEPT: v = sqrtf(vx*vx+vy*vy) <= LIM  ==>  |(vx,vy)|^2 <= LIM^2 (1+1e-5)^2
 *  L_CLAMP : v > LIM, k = LIM/v          ==>  |(vx*k,vy*k)|^2 <= LIM^2 (1+1e-5)^2,
 *            and k in [0,1] (so wz*k never grows / flips)
 * vx, vy range over all finite floats (non-finite inputs are rejected earlier
 * by rg_decide; that is what P1 itself checks). */
#include "rg_proof_common.h"
#ifdef SQRT_ABSTRACT
/* Sound over-approximation of sqrtf: ANY non-negative result whose square is
 * within relative 2^-22 of x (IEEE sqrtf is correctly rounded, rel. error
 * <= 2^-24, so its square is within ~2^-23). The proof then holds for every
 * libm whose sqrtf is at least that accurate, and avoids bit-blasting CBMC's
 * exact sqrt model. Only used for finite x >= 0 (true here: x is a sum of
 * squares, possibly +inf on overflow, handled exactly). */
float sqrtf(float x) {
    if (isinf(x)) return x;
    float r = any_float();
    __CPROVER_assume(isfinite(r) && r >= 0.0f);
    double rr = (double)r * (double)r, xx = x;
    __CPROVER_assume(rr >= xx * (1.0 - 0x1p-22) && rr <= xx * (1.0 + 0x1p-22));
    return r;
}
#endif
#ifndef LIM
#define LIM 1.0f
#endif
int main(void) {
    float vx = any_float(), vy = any_float();
    __CPROVER_assume(isfinite(vx) && isfinite(vy));
    const float lim = LIM;
    float v = sqrtf(vx * vx + vy * vy);
    double e = 1.0 + 1e-5, b2 = (double)lim * lim * e * e;
#ifdef L_ACCEPT
    if (!(v > lim)) { double x = vx, y = vy; __CPROVER_assert(x * x + y * y <= b2, "L_ACCEPT"); }
#else
    if (v > lim) {
        float k = v > 0.0f ? lim / v : 0.0f;
        float ax = vx * k, ay = vy * k;
        double x = ax, y = ay;
        __CPROVER_assert(x * x + y * y <= b2, "L_CLAMP speed");
        __CPROVER_assert(k >= 0.0f && k <= 1.0f, "L_CLAMP k in [0,1]");
    }
#endif
    return 0;
}
