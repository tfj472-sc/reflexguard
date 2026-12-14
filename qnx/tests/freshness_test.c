/*
 * freshness_test.c - unit tests for rg_guardd's proposal age estimate (qnx/src/rg_freshness.h):
 * (arrival, t_sent) sequences with clock skew in both directions, faster deliveries, slowdowns,
 * future-dated and poisoned stamps, a baseline that is too high after a
 * start (a replay or a delayed proposal first, a sender clock step), int64/uint64 extremes, and a
 * random check against a 128-bit model of the plain minimum (the rule before the stamp checks: the baseline
 * is the smallest trusted offset, age = offset - baseline, a negative age counts as 0). The
 * estimator must give that model's baseline, and that model's age or STALE: never a fresher verdict.
 *
 * Build & run (host; make host-test builds it with UBSan):
 *   cc -std=c99 -Wall -Wextra -O1 -ffp-contract=off -fsanitize=undefined -fno-sanitize-recover=all \
 *      qnx/tests/freshness_test.c -o build/freshness_test && build/freshness_test [iterations]
 * Exit status 0 = all checks passed.
 */
#include "../src/rg_freshness.h"
#include <stdio.h>
#include <stdlib.h>

static int g_fail, g_checks;
#define CHECK(cond, name) do { g_checks++; if (!(cond)) { g_fail++; printf("  FAIL %s:%d %s: %s\n", __FILE__, __LINE__, name, #cond); } } while (0)

#define MS 1000000LL                  /* ns */
#define S (1000 * MS)
#define STEP (150 * MS)               /* proposal_max_age_ms of the warehouse spec, in ns */
#define LIMIT_US 150000u              /* rg_decide(): STALE when age_us > proposal_max_age_ms * 1000 */
#define B63 0x8000000000000000ull

static int stale_for_decide(int64_t age) { return rg_fresh_age_us(age) > LIMIT_US; }

/* One sender, clock skew `skew` (guard clock = sender clock + skew), proposals every 10 ms. */
static void sequences(int64_t skew, const char *tag) {
    char n[160];
    rg_fresh_t f; rg_fresh_init(&f);
    int64_t t = 5 * S + (skew < 0 ? -skew : 0);          /* sender clock; the guard's clock t + skew stays > 0 */
    int64_t a, base, age;
#define NAME(s) (snprintf(n, sizeof n, "%s: %s", tag, s), n)
    /* first trusted proposal: delay 300 us, sets the baseline, age 0 */
    a = t + skew + 300000;
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)t, 1, STEP) == 0, NAME("first trusted proposal: age 0"));
    CHECK(f.learned && f.base_ns == skew + 300000, NAME("baseline = first offset"));
    /* slower delivery: 500 us -> age 200 us, baseline unchanged */
    t += 10 * MS; a = t + skew + 500000;
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)t, 1, STEP) == 200000, NAME("slower delivery: age = extra delay"));
    CHECK(f.base_ns == skew + 300000, NAME("slower delivery does not move the baseline"));
    /* faster delivery: 100 us -> new baseline, age 0 (as before the fix) */
    t += 10 * MS; a = t + skew + 100000;
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)t, 1, STEP) == 0, NAME("faster delivery: age 0"));
    CHECK(f.base_ns == skew + 100000, NAME("faster delivery lowers the baseline by 200 us"));
    /* a fresh proposal: age_us 0..150000 is not STALE */
    t += 10 * MS; a = t + skew + 150000;
    age = rg_fresh_age_ns(&f, a, (uint64_t)t, 1, STEP);
    CHECK(age == 50000 && rg_fresh_age_us(age) == 50 && !stale_for_decide(age), NAME("fresh: 50 us"));
    CHECK(rg_fresh_sent_ns(a, age) == t + skew + 100000, NAME("t_prop = send time on the guard's clock"));
    /* slowdown attack: 400 ms old when sent (smoke_guardd.py) */
    t += 10 * MS; a = t + skew + 100000;
    age = rg_fresh_age_ns(&f, a, (uint64_t)(t - 400 * MS), 1, STEP);
    CHECK(age == 400 * MS && stale_for_decide(age), NAME("400 ms old: STALE in rg_decide"));
    /* 80 ms old when sent (gate_host_smoke.py age trial): fresh, t_prop = its send time */
    age = rg_fresh_age_ns(&f, a, (uint64_t)(t - 80 * MS), 1, STEP);
    CHECK(age == 80 * MS && !stale_for_decide(age), NAME("80 ms old: fresh"));
    CHECK(rg_fresh_sent_ns(a, age) == t - 80 * MS + skew + 100000, NAME("80 ms old: t_prop"));
    /* exactly proposal_max_age old: fresh (rg_decide's limit is age_us > 150000) */
    age = rg_fresh_age_ns(&f, a, (uint64_t)(t - STEP), 1, STEP);
    CHECK(age == STEP && rg_fresh_age_us(age) == LIMIT_US && !stale_for_decide(age), NAME("150 ms old: still fresh"));
    age = rg_fresh_age_ns(&f, a + 1000, (uint64_t)(t - STEP), 1, STEP);
    CHECK(stale_for_decide(age), NAME("150 ms + 1 us old: STALE"));
    /* untrusted proposals: never teach; inside the window age 0, outside STALE */
    base = f.base_ns;
    t += 10 * MS; a = t + skew + 100000;
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)(t + 50 * MS), 0, STEP) == 0, NAME("untrusted 50 ms ahead (inside the window): age 0"));
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)(t + STEP + 1), 0, STEP) == RG_FRESH_STALE, NAME("untrusted STEP + 1 ns ahead: STALE"));
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)(t + 10 * S), 0, STEP) == RG_FRESH_STALE, NAME("untrusted 10 s ahead: STALE"));
    CHECK(f.base_ns == base, NAME("untrusted proposals do not move the baseline"));
    /* the window edge (the daemon's form of RGV-055; RGV-055's own 5 ms lead is inside it): exactly STEP
     * ahead of the learned clock relation is age 0, STEP + 1 ns
     * is STALE; both lower the baseline to their own offset, as any faster delivery does */
    t += 10 * MS; a = t + skew + 100000;
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)(t + STEP), 1, STEP) == 0, NAME("STEP ahead: age 0"));
    CHECK(f.base_ns == base - STEP, NAME("STEP ahead: the baseline moves down by STEP"));
    base = f.base_ns;
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)(t + 2 * STEP + 1), 1, STEP) == RG_FRESH_STALE, NAME("STEP + 1 ns further ahead: STALE"));
    CHECK(f.base_ns == base - STEP - 1, NAME("STEP + 1 ns further ahead: the baseline still moves down to it"));
    /* Future-dated: a trusted proposal stamped 10 s ahead is STALE (it was accepted with age 0 before the fix) and
     * lowers the baseline: genuine traffic after it is STALE (the documented limit, a denial of service) */
    base = f.base_ns;
    t += 10 * MS; a = t + skew + 100000;
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)(t + 10 * S), 1, STEP) == RG_FRESH_STALE, NAME("future-dated 10 s: STALE"));
    CHECK(f.base_ns == skew + 100000 - 10 * S, NAME("future-dated 10 s: the baseline moves down to it"));
    CHECK(rg_fresh_age_us(RG_FRESH_STALE) == RG_FRESH_STALE_US, NAME("STALE -> age_us 0xFFFFFFFF"));
    t += 10 * MS; a = t + skew + 100000;
    age = rg_fresh_age_ns(&f, a, (uint64_t)t, 1, STEP);
    CHECK(age == 10 * S && stale_for_decide(age), NAME("genuine traffic after it: STALE (10 s old), never fresher"));
#undef NAME
}

/* Poisoned stamps: the code review's failure scenario (a t_sent >= 2^63 overflowed the age arithmetic), replayed on the estimator. */
static void poison(void) {
    rg_fresh_t f; rg_fresh_init(&f);
    const int64_t skew = 228182 * S;                     /* guard clock ahead of the sender's */
    int64_t t = 1000 * S, a = t + skew + 400000;
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)t, 1, STEP) == 0, "poison: warm-up");
    int64_t base = f.base_ns;
    /* the attacker reads t_decided_ns and sends t_sent = guard clock - 50 ms + 2^63 (trusted: a vx=0 packet) */
    uint64_t p = (uint64_t)(a - 50 * MS) + B63;
    CHECK(rg_fresh_age_ns(&f, a, p, 1, STEP) == RG_FRESH_STALE, "poison: t_sent >= 2^63 is STALE");
    CHECK(rg_fresh_age_ns(&f, a, 0x80070bff4bc8dab8ull, 1, STEP) == RG_FRESH_STALE, "poison: the review's value is STALE");
    CHECK(rg_fresh_age_ns(&f, a, B63, 1, STEP) == RG_FRESH_STALE, "poison: t_sent = 2^63 is STALE");
    CHECK(rg_fresh_age_ns(&f, a, UINT64_MAX, 1, STEP) == RG_FRESH_STALE, "poison: t_sent = 2^64-1 is STALE");
    CHECK(f.base_ns == base && f.learned, "poison: baseline unchanged");
    /* after the poison attempt: 600 ms, 30 s and 1 h old proposals stay STALE, fresh ones stay fresh */
    t += 10 * S; a = t + skew + 400000;
    CHECK(stale_for_decide(rg_fresh_age_ns(&f, a, (uint64_t)(t - 600 * MS), 1, STEP)), "poison: 600 ms old -> STALE");
    CHECK(stale_for_decide(rg_fresh_age_ns(&f, a, (uint64_t)(t - 30 * S), 1, STEP)), "poison: 30 s old -> STALE");
    CHECK(stale_for_decide(rg_fresh_age_ns(&f, a, (uint64_t)(t - 3600 * S), 1, STEP)), "poison: 1 h old -> STALE");
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)t, 1, STEP) == 0, "poison: fresh proposal -> age 0");
    /* the same before any trusted proposal (bad CRC / untagged under --require-auth: untrusted) */
    rg_fresh_t g; rg_fresh_init(&g);
    CHECK(rg_fresh_age_ns(&g, a, (uint64_t)(a + 10 * S), 0, STEP) == 0 && !g.learned,
          "untrusted before learning, stamped 10 s ahead of the guard's clock: age 0, nothing learned (d91332b: signed overflow)");
    CHECK(rg_fresh_age_ns(&g, a, B63, 0, STEP) == RG_FRESH_STALE && !g.learned, "untrusted 2^63 before learning: STALE");
    CHECK(rg_fresh_age_ns(&g, a, B63, 1, STEP) == RG_FRESH_STALE && !g.learned, "trusted 2^63 before learning: STALE, not learned");
    CHECK(rg_fresh_age_ns(&g, a, (uint64_t)t, 1, STEP) == 0 && g.learned && g.base_ns == skew + 400000, "then a trusted proposal is learned");
    /* a key holder (or, without --require-auth, any sender) lowers the baseline with one trusted proposal far
     * ahead: it is STALE itself, and everything after it is older than before (denial of service), never fresher */
    CHECK(rg_fresh_age_ns(&g, a, (uint64_t)(t + 1000 * S), 1, STEP) == RG_FRESH_STALE && g.base_ns == skew + 400000 - 1000 * S,
          "1000 s ahead: STALE, the baseline moves down 1000 s");
    CHECK(stale_for_decide(rg_fresh_age_ns(&g, a, (uint64_t)t, 1, STEP)) &&
          stale_for_decide(rg_fresh_age_ns(&g, a, (uint64_t)(t - 5 * S), 1, STEP)),
          "after it: genuine and 5 s old proposals are STALE (more STALE, never fresher)");
}

/* Extremes of both clocks: no overflow (UBSan build), STALE where the offset does not fit. */
static void extremes(void) {
    rg_fresh_t f; rg_fresh_init(&f);
    CHECK(rg_fresh_age_ns(&f, INT64_MIN, (uint64_t)INT64_MAX, 1, STEP) == RG_FRESH_STALE && !f.learned,
          "INT64_MIN - INT64_MAX: STALE, not learned");
    CHECK(rg_fresh_age_ns(&f, INT64_MIN, 1, 1, STEP) == RG_FRESH_STALE && !f.learned, "INT64_MIN - 1: STALE");
    CHECK(rg_fresh_age_ns(&f, INT64_MIN, 0, 1, STEP) == 0 && f.learned && f.base_ns == INT64_MIN, "offset INT64_MIN is learned");
    CHECK(rg_fresh_age_ns(&f, INT64_MAX, 0, 1, STEP) == RG_FRESH_STALE && f.base_ns == INT64_MIN,
          "INT64_MAX - INT64_MIN does not fit: STALE (an age beyond int64), baseline unchanged");
    CHECK(rg_fresh_age_ns(&f, -1, 0, 1, STEP) == INT64_MAX && f.base_ns == INT64_MIN, "age INT64_MAX");
    CHECK(rg_fresh_age_us(INT64_MAX) == RG_FRESH_STALE_US, "age_us of INT64_MAX saturates");
    rg_fresh_init(&f);
    CHECK(rg_fresh_age_ns(&f, INT64_MAX, 0, 1, STEP) == 0 && f.base_ns == INT64_MAX, "offset INT64_MAX is learned");
    CHECK(rg_fresh_age_ns(&f, INT64_MIN, 0, 0, STEP) == RG_FRESH_STALE && f.base_ns == INT64_MAX,
          "untrusted: INT64_MIN - INT64_MAX does not fit: STALE, baseline unchanged");
    CHECK(rg_fresh_age_ns(&f, INT64_MAX - STEP, 0, 1, STEP) == 0 && f.base_ns == INT64_MAX - STEP, "STEP below INT64_MAX: age 0");
    CHECK(rg_fresh_age_ns(&f, INT64_MIN, 0, 1, STEP) == RG_FRESH_STALE && f.base_ns == INT64_MIN,
          "trusted: INT64_MIN - (INT64_MAX - STEP) does not fit: STALE, and the new baseline (smallest offset)");
    rg_fresh_init(&f);
    CHECK(rg_fresh_age_ns(&f, INT64_MAX, 0, 1, STEP) == 0, "offset INT64_MAX is learned (again)");
    CHECK(rg_fresh_age_ns(&f, INT64_MAX, (uint64_t)INT64_MAX, 1, STEP) == RG_FRESH_STALE && f.base_ns == 0,
          "offset 0, far below the baseline: STALE, the new baseline");
    rg_fresh_init(&f);
    CHECK(rg_fresh_age_ns(&f, 0, 0, 1, INT64_MAX) == 0 && f.base_ns == 0, "offset 0 is learned");
    CHECK(rg_fresh_age_ns(&f, INT64_MIN, 0, 1, INT64_MAX) == RG_FRESH_STALE && f.base_ns == INT64_MIN,
          "window INT64_MAX: INT64_MIN below the baseline is just outside, STALE, the new baseline");
    rg_fresh_init(&f);
    rg_fresh_age_ns(&f, 0, 0, 1, INT64_MAX);
    CHECK(rg_fresh_age_ns(&f, INT64_MIN + 1, 0, 1, INT64_MAX) == 0 && f.base_ns == INT64_MIN + 1,
          "window INT64_MAX: INT64_MAX below the baseline is inside, age 0");
    rg_fresh_init(&f);
    CHECK(rg_fresh_age_ns(&f, 0, (uint64_t)INT64_MAX, 1, STEP) == 0 && f.base_ns == -INT64_MAX, "offset -INT64_MAX is learned");
    CHECK(rg_fresh_age_ns(&f, 0, (uint64_t)INT64_MAX, 1, -5) == 0, "negative window taken as 0: equal offset is age 0");
    CHECK(rg_fresh_age_ns(&f, -1, (uint64_t)INT64_MAX, 1, -5) == RG_FRESH_STALE && f.base_ns == INT64_MIN,
          "negative window taken as 0: 1 ns below is STALE, the new baseline");
    rg_fresh_init(&f);                                /* the one window whose negation would overflow */
    rg_fresh_age_ns(&f, 0, 0, 1, INT64_MIN);
    CHECK(rg_fresh_age_ns(&f, -1, 0, 1, INT64_MIN) == RG_FRESH_STALE && f.base_ns == -1,
          "window INT64_MIN taken as 0: 1 ns below is STALE, the new baseline (no overflow)");
    /* age_us and t_prop conversions */
    CHECK(rg_fresh_age_us(0) == 0 && rg_fresh_age_us(999) == 0 && rg_fresh_age_us(1000) == 1, "age_us rounds down");
    CHECK(rg_fresh_age_us(4294967294999LL) == 4294967294u, "age_us just below saturation");
    CHECK(rg_fresh_age_us(4294967295000LL) == RG_FRESH_STALE_US, "age_us saturates");
    CHECK(rg_fresh_age_us(INT64_MIN) == RG_FRESH_STALE_US, "any negative age is STALE");
    CHECK(rg_fresh_sent_ns(100, 30) == 70 && rg_fresh_sent_ns(100, 0) == 100 && rg_fresh_sent_ns(100, RG_FRESH_STALE) == 100,
          "t_prop = arrival - age, arrival for 0 / STALE");
    CHECK(rg_fresh_sent_ns(INT64_MIN, 1) == INT64_MIN && rg_fresh_sent_ns(INT64_MIN + 5, 5) == INT64_MIN &&
          rg_fresh_sent_ns(INT64_MIN + 5, INT64_MAX) == INT64_MIN && rg_fresh_sent_ns(INT64_MAX, INT64_MAX) == 0,
          "t_prop at the extremes");
}

/* A baseline that is too high after a start comes down at the first faster genuine proposal (as before
 * the fix); the genuine proposal itself is STALE when it is more than the window below. */
static void restart(void) {
    const int64_t skew = 228182 * S, d0 = 300000;     /* guard clock ahead of the sender's; delivery 300 us */
    rg_fresh_t f;
    int64_t t, a, age;
    int ok;

    /* 1. start-up limit: a packet captured 5 s earlier is replayed and arrives first after a start */
    rg_fresh_init(&f);
    t = 1000 * S; a = t + skew + d0;
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)(t - 5 * S), 1, STEP) == 0 && f.base_ns == skew + d0 + 5 * S,
          "replay first: the baseline is learned 5 s too high, the replay gets age 0 (the start-up limit)");
    t += 10 * MS; a = t + skew + d0 + 5000;
    CHECK(rg_fresh_age_ns(&f, a, (uint64_t)t, 1, STEP) == RG_FRESH_STALE && f.base_ns == skew + d0 + 5000,
          "replay first: the first genuine proposal is STALE and lowers the baseline to its offset");
    t += 10 * MS; a = t + skew + d0 + 20000;
    age = rg_fresh_age_ns(&f, a, (uint64_t)t, 1, STEP);
    CHECK(age == 15000 && !stale_for_decide(age), "replay first: the next genuine proposal is fresh");
    CHECK(stale_for_decide(rg_fresh_age_ns(&f, a, (uint64_t)(t - 5 * S + 20 * MS), 1, STEP)),
          "replay first: the time-shifted replays are STALE from then on");

    /* 2. the same with replays inside the window first (each 1 us faster than the one before) */
    rg_fresh_init(&f);
    t = 1000 * S; a = t + skew + d0;
    rg_fresh_age_ns(&f, a, (uint64_t)(t - 5 * S), 1, STEP);
    ok = 1;
    for (int k = 1; k <= 8; k++) {
        t += 10 * MS; a = t + skew + d0;
        if (rg_fresh_age_ns(&f, a, (uint64_t)(t - 5 * S + 1000 * k), 1, STEP) != 0) ok = 0;
        if (f.base_ns != skew + d0 + 5 * S - 1000 * k) ok = 0;
    }
    t += 10 * MS; a = t + skew + d0 + 1000;
    CHECK(ok && rg_fresh_age_ns(&f, a, (uint64_t)t, 1, STEP) == RG_FRESH_STALE && f.base_ns == skew + d0 + 1000,
          "replays first, then one genuine proposal: STALE, the baseline comes down");
    t += 10 * MS; a = t + skew + d0 + 1000;
    CHECK(stale_for_decide(rg_fresh_age_ns(&f, a, (uint64_t)(t - 5 * S + 9000), 1, STEP)) &&
          rg_fresh_age_ns(&f, a, (uint64_t)t, 1, STEP) == 0, "then replays are STALE, genuine proposals fresh");

    /* 3. the first trusted proposal after a start was delayed: by 100 ms (inside the window), by 2 s */
    rg_fresh_init(&f);
    t = 1000 * S;
    rg_fresh_age_ns(&f, t + skew + d0 + 100 * MS, (uint64_t)t, 1, STEP);
    t += 10 * MS;
    CHECK(rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP) == 0 && f.base_ns == skew + d0,
          "first proposal delayed 100 ms: the next one has age 0 and lowers the baseline");
    rg_fresh_init(&f);
    t = 1000 * S;
    rg_fresh_age_ns(&f, t + skew + d0 + 2 * S, (uint64_t)t, 1, STEP);
    t += 10 * MS;
    CHECK(rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP) == RG_FRESH_STALE && f.base_ns == skew + d0,
          "first proposal delayed 2 s: the next one is STALE and lowers the baseline");
    t += 10 * MS;
    CHECK(rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP) == 0, "first proposal delayed 2 s: then fresh");

    /* 4. the sender's clock steps forward by 1 s */
    rg_fresh_init(&f);
    t = 1000 * S;
    rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP);
    t += 10 * MS;
    CHECK(rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)(t + S), 1, STEP) == RG_FRESH_STALE && f.base_ns == skew + d0 - S,
          "sender clock +1 s: the first proposal on the new clock is STALE and lowers the baseline");
    t += 10 * MS;
    CHECK(rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)(t + S), 1, STEP) == 0, "sender clock +1 s: then fresh on the new clock");
    CHECK(stale_for_decide(rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP)), "sender clock +1 s: a stamp of the old clock is 1 s old");

    /* 5. untrusted proposals far ahead never move the baseline */
    rg_fresh_init(&f);
    t = 1000 * S;
    rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP);
    ok = 1;
    for (int k = 1; k <= 16; k++) {
        t += 10 * MS;
        if (rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)(t + 10 * S), 0, STEP) != RG_FRESH_STALE) ok = 0;
    }
    t += 10 * MS;
    CHECK(ok && f.base_ns == skew + d0 && rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP) == 0,
          "16 untrusted proposals 10 s ahead: STALE, baseline unchanged, genuine fresh");

    /* 6. a restart during an AI slowdown: the first trusted proposal was stamped 500 ms back (the sims'
     *    back-dating), then fresh and 500 ms old proposals alternate */
    rg_fresh_init(&f);
    t = 1000 * S;
    rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)(t - 500 * MS), 1, STEP);
    t += 10 * MS;
    CHECK(rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP) == RG_FRESH_STALE && f.base_ns == skew + d0,
          "restart in a slowdown: the first fresh proposal is STALE and lowers the baseline");
    ok = 1;
    for (int k = 1; k <= 10; k++) {
        t += 10 * MS;
        if (!stale_for_decide(rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)(t - 500 * MS), 1, STEP))) ok = 0;
        t += 10 * MS;
        if (rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP) != 0) ok = 0;
    }
    CHECK(ok, "restart in a slowdown: then every 500 ms old proposal is STALE and every fresh one has age 0");

    /* 7. slow senders (1 Hz, 5 Hz) whose first proposal after a start was 400 ms late: exactly one STALE */
    for (int hz = 1; hz <= 5; hz += 4) {
        int stale = 0;
        rg_fresh_init(&f);
        t = 1000 * S;
        rg_fresh_age_ns(&f, t + skew + d0 + 400 * MS, (uint64_t)t, 1, STEP);
        for (int k = 1; k <= 10; k++) {
            t += S / hz;
            if (rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP) != 0) stale++;
        }
        CHECK(stale == 1 && f.base_ns == skew + d0, hz == 1 ? "1 Hz sender, first proposal 400 ms late: exactly 1 STALE"
                                                           : "5 Hz sender, first proposal 400 ms late: exactly 1 STALE");
    }

    /* 8. documented limits, asserted as they are today (README Known limits, docs/auth-integration.md section 4) */
    /* Start-up limit: a recording replayed at its own pace after a start, with no genuine traffic, stays fresh */
    rg_fresh_init(&f);
    t = 1000 * S;
    ok = 1;
    for (int k = 0; k < 20; k++) {                    /* captured 5 s earlier, replayed every 100 ms */
        int64_t r = rg_fresh_age_ns(&f, t + skew + d0 + (k % 3) * 1000, (uint64_t)(t - 5 * S), 1, STEP);
        if (r < 0 || stale_for_decide(r)) ok = 0;
        t += 100 * MS;
    }
    CHECK(ok, "start-up limit: a replay that arrives first after a start, with no genuine traffic, stays fresh");
    /* Shared-baseline limit: one baseline for all senders; a second sender whose clock is 600 s ahead: its first proposal is STALE
     * and lowers the baseline, its next ones are fresh, and the first sender is STALE from then on */
    rg_fresh_init(&f);
    t = 1000 * S;
    rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP);
    t += 10 * MS;
    CHECK(rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)(t + 600 * S), 1, STEP) == RG_FRESH_STALE,
          "shared-baseline limit: the first proposal of a sender 600 s ahead is STALE");
    t += 10 * MS;
    CHECK(rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)(t + 600 * S), 1, STEP) == 0 &&
          stale_for_decide(rg_fresh_age_ns(&f, t + skew + d0, (uint64_t)t, 1, STEP)),
          "shared-baseline limit: then that sender is fresh and the first sender is STALE (600 s old)");
}

#ifdef __SIZEOF_INT128__
/* Random sequences against a 128-bit model of the plain minimum: fully random values with the extremes
 * mixed in, and scenario sequences (an arrival clock that mostly runs forward; genuine, slower, faster
 * and far-ahead stamps; pauses; sender clock steps). */
static uint64_t rng_state = 0x9E3779B97F4A7C15ull;
static uint64_t rnd(void) { rng_state ^= rng_state << 13; rng_state ^= rng_state >> 7; rng_state ^= rng_state << 17; return rng_state; }
static int64_t pick_i64(void) {
    static const int64_t ex[] = { INT64_MIN, INT64_MIN + 1, -1, 0, 1, INT64_MAX - 1, INT64_MAX };
    uint64_t r = rnd();
    if (r % 8 == 0) return ex[(r >> 8) % 7];
    if (r % 8 == 1) return (int64_t)rnd();
    return (int64_t)(5000 * S + (int64_t)((r >> 8) % (2000 * MS)));
}
static uint64_t pick_u64(int64_t arrival) {
    static const uint64_t ex[] = { 0, 1, (uint64_t)INT64_MAX - 1, (uint64_t)INT64_MAX, B63, B63 + 1, UINT64_MAX };
    uint64_t r = rnd();
    if (r % 8 == 0) return ex[(r >> 8) % 7];
    if (r % 8 == 1) return rnd();
    if (arrival < 3000 * S || arrival > INT64_MAX / 2) return (r >> 8) % (400 * MS);
    return (uint64_t)(arrival - 2000 * S + (int64_t)((r >> 8) % (400 * MS)));   /* skew 2000 s, offsets within 400 ms */
}

/* scenario sequences: arrival clock sc_now, offset of the genuine sender sc_g */
static int64_t sc_now = 10000 * S, sc_g = 2000 * S;
static void pick_scenario(int64_t *a, uint64_t *ts) {
    uint64_t r = rnd(), q = rnd();
    unsigned m = (unsigned)((r >> 8) % 64);
    int64_t off;
    if (r % 64 == 0) { *a = pick_i64(); *ts = pick_u64(*a); return; }   /* the extremes now and then */
    sc_now += (int64_t)(q % (30 * MS));
    if (q % 512 == 0) sc_now += (int64_t)(rnd() % (3 * S));             /* a pause */
    if (q % 1024 == 1) sc_now -= (int64_t)(rnd() % S);                 /* an arrival before an earlier one */
    if (q % 2048 == 2) sc_g -= (int64_t)(rnd() % (6 * S));             /* the sender's clock steps forward */
    if (m < 32) off = sc_g + (int64_t)(rnd() % (2 * MS));              /* genuine, with jitter */
    else if (m < 48) off = sc_g + (int64_t)(rnd() % (6 * S));          /* slower: a replay */
    else if (m < 56) off = sc_g - (int64_t)(rnd() % (300 * MS));       /* around the window */
    else if (m < 63) off = sc_g + (int64_t)(rnd() % (400 * MS)) - 200 * MS;
    else off = sc_g - (int64_t)(rnd() % (12 * S));                     /* far ahead */
    *a = sc_now; *ts = (uint64_t)(sc_now - off);
}

/* The plain minimum in 128 bits (the rule before the stamp checks, without its overflows): a trusted proposal with a
 * valid stamp (t_sent < 2^63, offset within int64) lowers the baseline to its offset; age = offset - baseline,
 * a negative age (an untrusted proposal below the baseline) counts as 0, as d91332b clamped it. */
typedef struct { __int128 base; int learned; } mref_t;
static int mref_age(mref_t *m, int64_t a, uint64_t ts, int tr, __int128 *age) {   /* 0: no valid stamp */
    __int128 off = (__int128)a - (__int128)ts;
    if (ts > (uint64_t)INT64_MAX || off < INT64_MIN || off > INT64_MAX) return 0;
    if (tr && (!m->learned || off < m->base)) { m->base = off; m->learned = 1; }
    *age = m->learned ? off - m->base : 0;
    if (*age < 0) *age = 0;
    return 1;
}

static void random_check(long iters) {
    long fresh = 0, stale = 0, moves = 0, stricter = 0, bad = 0;
    rg_fresh_t f; rg_fresh_init(&f);
    mref_t m = { 0, 0 };
    for (long i = 0; i < iters; i++) {
        if (rnd() % 4096 == 0) { rg_fresh_init(&f); m.base = 0; m.learned = 0; }
        int64_t a; uint64_t ts;
        if ((i >> 12) & 1) pick_scenario(&a, &ts); else { a = pick_i64(); ts = pick_u64(a); }
        int tr = (int)(rnd() % 4 != 0);
        int64_t step = rnd() % 16 == 0 ? (int64_t)(rnd() % 3) - 1 : STEP;
        __int128 w = step < 0 ? 0 : step, off = (__int128)a - (__int128)ts, mage = 0;
        rg_fresh_t before = f;
        int valid = mref_age(&m, a, ts, tr, &mage);
        int64_t r = rg_fresh_age_ns(&f, a, ts, tr, step);
        /* the same baseline as the plain minimum */
        if (f.learned != m.learned || (m.learned && (__int128)f.base_ns != m.base)) {
            if (bad < 5) printf("  baseline mismatch: a=%lld t_sent=%llu trusted=%d -> %lld/%d\n", (long long)a,
                                (unsigned long long)ts, tr, (long long)f.base_ns, f.learned);
            bad++;
            m.base = f.base_ns; m.learned = f.learned;
        }
        /* its age, or STALE, and STALE only for an invalid stamp, an age beyond int64 or a stamp more than the
         * window ahead of the baseline before this proposal */
        if (r != RG_FRESH_STALE) {
            if (r < 0 || !valid || (__int128)r != mage) bad++;
        } else {
            int ahead = valid && before.learned && off - before.base_ns < -w;
            if (!(!valid || mage > INT64_MAX || ahead)) bad++;
            if (valid && mage <= LIMIT_US * 1000LL) stricter++;      /* the plain minimum found it fresh */
        }
        /* the properties themselves, independent of the model */
        if (before.learned && f.base_ns > before.base_ns) bad++;                       /* never up */
        if (before.learned && f.base_ns != before.base_ns && !(tr && (__int128)f.base_ns == off)) bad++;
        if (ts > (uint64_t)INT64_MAX && (r != RG_FRESH_STALE || f.base_ns != before.base_ns || f.learned != before.learned)) bad++;
        if (!tr && (f.base_ns != before.base_ns || f.learned != before.learned)) bad++;
        if (before.learned && f.base_ns != before.base_ns) moves++;
        if (r == RG_FRESH_STALE) stale++; else fresh++;
    }
    printf("random: %ld steps, %ld with an age, %ld STALE (%ld that the plain minimum passed as fresh), %ld baseline moves, %ld mismatches\n",
           iters, fresh, stale, stricter, moves, bad);
    CHECK(bad == 0, "random: the plain minimum's baseline, and its age or STALE (never fresher)");
    CHECK(stale > 0 && fresh > 0 && moves > 0 && stricter > 0, "random: the sequences reach every branch");
}
#endif

int main(int argc, char **argv) {
    long iters = argc > 1 ? atol(argv[1]) : 2000000;
    sequences(228182 * S, "guard clock ahead");          /* Mac host: CLOCK_MONOTONIC ahead of Python's */
    sequences(-300000 * S, "sender clock ahead");        /* negative offsets */
    sequences(0, "same clock");
    poison();
    extremes();
    restart();
#ifdef __SIZEOF_INT128__
    random_check(iters);
#else
    (void)iters;
    printf("random: skipped (no 128-bit integer type for the model)\n");
#endif
    {   /* --clock-sync-ms: absolute age on CLOCK_REALTIME, limit 150 ms, skew 5 ms */
        const uint64_t now = 1700000000ull * 1000000000ull;
        const int64_t L = 150000000, K = 5000000;
        CHECK(rg_fresh_sync_age_ns(now, now - 100000000, L, K) == 95000000, "sync: age - skew");
        CHECK(rg_fresh_sync_age_ns(now, now - 3000000, L, K) == 0, "sync: within the skew -> 0");
        CHECK(rg_fresh_sync_age_ns(now, now + 5000000, L, K) == 0, "sync: lead = skew -> 0");
        CHECK(rg_fresh_sync_age_ns(now, now + 5000001, L, K) == RG_FRESH_STALE, "sync: lead > skew -> STALE");
        CHECK(rg_fresh_sync_age_ns(now, now - 155000000, L, K) == L, "sync: limit + skew -> limit");
        CHECK(rg_fresh_sync_age_ns(now, now - 155000001, L, K) == RG_FRESH_STALE, "sync: older -> STALE");
        CHECK(rg_fresh_sync_age_ns(now, now + 10000000000ull, L, K) == RG_FRESH_STALE &&
              rg_fresh_sync_age_ns(now, now - 1000000, L, K) == 0, "sync: a far-future stamp stalls nothing");
        CHECK(rg_fresh_sync_age_ns(now, 1ull << 63, L, K) == RG_FRESH_STALE &&
              rg_fresh_sync_age_ns(now, now, INT64_MAX, K) == RG_FRESH_STALE, "sync: no overflow");
    }
    printf("FRESHNESS %d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
