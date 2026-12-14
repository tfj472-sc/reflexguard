/*
 * rg_freshness.h - proposal age estimate of rg_guardd's intake (header only: no I/O, no locks,
 * no global state; the caller holds the lock that guards its rg_fresh_t).
 *
 * The guard and its senders share no clock. The intake learns a baseline, the smallest clock
 * offset off = arrival - t_sent seen in trusted proposals (the fastest delivery so far), and a
 * proposal's age is off - baseline. Network delay variation shows up as age. An AI slowdown shows up
 * only if the sender stamps t_sent when it captured its input; our senders stamp it when they send,
 * so a slowed-down model is not seen here (README "Known limits").
 *
 * Rules (against poisoned and future-dated stamps; the daemon's form of test vector RGV-055 "age negative is stale":
 * a lead of up to max_step_ns counts as faster delivery, age 0, so RGV-055's own 5 ms lead passes):
 *  - No signed overflow for any input: every difference uses __builtin_sub_overflow, and a
 *    result that does not fit int64_t is STALE.
 *  - t_sent >= 2^63 is STALE (2^63 ns is about 292 years of uptime). It never teaches the baseline.
 *  - "Not learned yet" is an explicit flag. The first trusted proposal with a valid offset sets
 *    the baseline; its age is 0.
 *  - A trusted proposal that arrived faster than any before lowers the baseline to its own offset
 *    (the baseline is the smallest trusted offset, as before these rules). If its offset is at
 *    most max_step_ns below the old baseline (rg_guardd passes proposal_max_age), its age is 0.
 *    If it is further below, its t_sent is later than the learned clock relation allows (a
 *    negative age): it is STALE, and the baseline still moves down to it.
 *  - An untrusted proposal never moves the baseline. It gets the age a trusted one would get
 *    (STALE further than max_step_ns below the baseline, 0 inside that window, and 0 while
 *    nothing is learned); it cannot move the robot (rg_decide() rejects it for its integrity or
 *    its source), and this keeps that rule, not STALE, as its reason.
 *  - The baseline never moves up. An age is >= 0, or RG_FRESH_STALE. A very large age is not
 *    clamped here: rg_fresh_age_us() saturates it, and rg_decide() finds it older than
 *    proposal_max_age_ms.
 * So these rules never pass a proposal as fresh that the plain minimum (min over trusted offsets,
 * age = off - min) would find stale: they only add STALE verdicts (freshness_test.c checks this
 * against that model). A baseline that is too high (the first trusted proposal after a start was
 * a replay or was delayed, or a sender clock stepped forward) comes down at the first faster
 * genuine proposal. Refusing to learn a far-below offset instead would keep such a baseline up,
 * and a baseline that is too high is the unsafe direction: it understates every age, so a replay
 * that arrived first would stay fresh. Lowering it only makes later ages larger.
 *  - Limits: one baseline is shared by all senders and never moves up. A sender whose clock is
 *    ahead of the one that set the baseline lowers it with its first proposal (STALE) and is fresh
 *    from then on, so a recording replayed from such a host passes as fresh, and the other senders
 *    can turn STALE. A sender whose clock steps backwards or restarts stays STALE
 *    until rg_guardd restarts. Until the first genuine proposal after a start arrives, a replayed
 *    packet that arrived first passes as fresh. Whoever may send
 *    trusted proposals (with rg_guardd --require-auth: a key holder; without it: any sender) can
 *    lower the baseline with one proposal stamped far ahead, which makes every later genuine
 *    proposal STALE until rg_guardd restarts: a denial of service (the robot stops), never a
 *    fresher verdict.
 *
 * C99 + __builtin_sub_overflow (GCC >= 5, clang >= 3.8). Tested by qnx/tests/freshness_test.c.
 */
#ifndef RG_FRESHNESS_H
#define RG_FRESHNESS_H
#include <stdint.h>

#define RG_FRESH_STALE (-1)          /* rg_fresh_age_ns(): no valid age, the proposal is STALE */
#define RG_FRESH_STALE_US 0xFFFFFFFFu /* rg_fresh_age_us() of a STALE proposal: older than any limit */

typedef struct {
    int64_t base_ns;   /* the baseline: smallest offset (arrival - t_sent) of a trusted proposal so far */
    int learned;       /* 0 until the first trusted proposal with a valid offset; base_ns is unused before */
} rg_fresh_t;

static inline void rg_fresh_init(rg_fresh_t *f) { f->base_ns = 0; f->learned = 0; }

/* Age in ns (>= 0) of a proposal that arrived at arrival_ns (guard clock) stamped t_sent_ns
 * (sender clock), or RG_FRESH_STALE. trusted != 0: it may teach the baseline. max_step_ns: the
 * plausibility window below the baseline (a negative value is taken as 0); it does not bound how far
 * a trusted proposal moves the baseline. */
static inline int64_t rg_fresh_age_ns(rg_fresh_t *f, int64_t arrival_ns, uint64_t t_sent_ns, int trusted,
                                      int64_t max_step_ns) {
    int64_t off, d;
    if (t_sent_ns > (uint64_t)INT64_MAX) return RG_FRESH_STALE;
    if (__builtin_sub_overflow(arrival_ns, (int64_t)t_sent_ns, &off)) return RG_FRESH_STALE;
    if (!f->learned) {
        if (trusted) { f->base_ns = off; f->learned = 1; }
        return 0;
    }
    if (__builtin_sub_overflow(off, f->base_ns, &d)) {
        /* does not fit: off is far above the baseline (a huge age) or far below it (and then, if
         * trusted, the new baseline, as for any faster delivery) */
        if (trusted && off < f->base_ns) f->base_ns = off;
        return RG_FRESH_STALE;
    }
    if (d >= 0) return d;
    if (trusted) f->base_ns = off;                  /* a faster delivery: the new baseline */
    if (max_step_ns < 0) max_step_ns = 0;
    return d < -max_step_ns ? RG_FRESH_STALE : 0;   /* -max_step_ns cannot overflow: max_step_ns >= 0 */
}

/* rg_observation_t.age_us: STALE -> RG_FRESH_STALE_US, otherwise microseconds saturated at it. */
static inline uint32_t rg_fresh_age_us(int64_t age_ns) {
    if (age_ns < 0) return RG_FRESH_STALE_US;
    return age_ns / 1000 >= (int64_t)RG_FRESH_STALE_US ? RG_FRESH_STALE_US : (uint32_t)(age_ns / 1000);
}

/* When the proposal was sent, on the guard's clock: arrival - age (arrival for age 0 or STALE).
 * INT64_MIN if that is below the int64_t range (only for negative arrival times). */
static inline int64_t rg_fresh_sent_ns(int64_t arrival_ns, int64_t age_ns) {
    int64_t t;
    if (age_ns <= 0) return arrival_ns;
    return __builtin_sub_overflow(arrival_ns, age_ns, &t) ? INT64_MIN : t;
}

/* rg_guardd --clock-sync-ms: t_ns is the sender's CLOCK_REALTIME and the clocks agree to within
 * skew_ns (PTP/NTP; an assumption, not checked here). age = now - t; STALE unless
 * -skew <= age <= limit + skew. Otherwise the age granted is max(0, age - skew), the most
 * favourable age the skew allows, so rg_decide() (STALE above the limit) and the hold window agree
 * with this rule. No learned state: one bad stamp affects only its own packet. */
static inline int64_t rg_fresh_sync_age_ns(uint64_t now_rt_ns, uint64_t t_ns, int64_t limit_ns, int64_t skew_ns) {
    int64_t age, hi;
    if (now_rt_ns > (uint64_t)INT64_MAX || t_ns > (uint64_t)INT64_MAX || limit_ns < 0 || skew_ns < 0) return RG_FRESH_STALE;
    age = (int64_t)now_rt_ns - (int64_t)t_ns;   /* both in [0, INT64_MAX]: no overflow */
    if (__builtin_add_overflow(limit_ns, skew_ns, &hi)) return RG_FRESH_STALE;
    if (age < -skew_ns || age > hi) return RG_FRESH_STALE;
    return age > skew_ns ? age - skew_ns : 0;
}
#endif
