/*
 * ReflexGuard advice table: untrusted advisors may only TIGHTEN the guard.
 *
 * An advisor is any source that knows something the range sensor cannot see: a VLM
 * that spots a wet floor or a cable, an image detector, a worker's phone app ("wet
 * floor here"), a warehouse system (planned work areas). Advisors are untrusted: they
 * can be wrong, or fooled by a printed sign. So the table is attenuation-only:
 *
 *  - two operations exist: add a keep-out box, or add a linear speed cap. Nothing an
 *    advisor sends can remove, shorten or relax advice, not even its own;
 *  - every entry has a TTL and stops applying when it expires, which returns the guard
 *    to the spec baseline and never below it;
 *  - a full table, or an advisor over its budget (active entries, total keep-out area),
 *    latches a safe STOP instead of evicting or silently dropping advice; only the
 *    operator clears the latch and the table;
 *  - rg_adv_tighten() runs after rg_decide() and is monotone by construction: its last
 *    step keeps every velocity component no larger than, and in the same direction as,
 *    the base decision.
 *
 * CBMC proves these properties for ANY table contents, any time and any float bit
 * pattern (NaN, inf): qnx/proofs/pa_advice.c, run with qnx/proofs/run_proofs_advice.sh.
 * Pure C99: no I/O, no allocation, loops bounded by RG_ADV_MAX.
 */
#ifndef RG_ADVICE_H
#define RG_ADVICE_H
#include "rg_monitor.h"

#ifndef RG_ADV_MAX
#define RG_ADV_MAX 16                     /* table capacity (entries) */
#endif
#define RG_ADV_SOURCES 8                  /* advisor ids 0..7, authenticated by the caller */
#define RG_ADV_MAX_TTL_MS 3600000u        /* policy limit on max_ttl_ms (1 h) */
#define RG_ADV_MAX_BOX_CM2 4000000000.0   /* a larger box (400,000 m^2) is malformed */
#define RG_ADV_MIN_CAP_MPS 0.001f         /* an active cap below 1 mm/s rejects motion */

/* Reason codes set only by the advice stage (rg_reason_t ends at RG_R_DEADLINE = 11). */
#define RG_R_ADVICE_KEEPOUT 12            /* robot or target inside an active advice keep-out */
#define RG_R_ADVICE_CAP 13                /* clamped or rejected by an active advice speed cap */
#define RG_R_ADVICE_LATCH 14              /* table full or advisor over budget: STOP until cleared */
#define RG_R_ADVICE_BAD_BASE 15           /* base decision not well formed: fail closed */

enum { RG_ADV_NONE = 0, RG_ADV_KEEPOUT = 1, RG_ADV_SPEED_CAP = 2 };          /* entry kinds */
enum { RG_ADV_OK = 0, RG_ADV_INVALID = 1, RG_ADV_BUDGET = 2, RG_ADV_FULL = 3 }; /* rg_adv_add() */
enum { RG_ADV_LATCH_NONE = 0, RG_ADV_LATCH_BUDGET = 1, RG_ADV_LATCH_FULL = 2 }; /* latch causes */

typedef struct {
    uint8_t kind;          /* RG_ADV_NONE, RG_ADV_KEEPOUT or RG_ADV_SPEED_CAP */
    uint8_t source;        /* advisor id */
    uint64_t expires_us;   /* the entry applies while now_us < expires_us */
    rg_box_t box;          /* RG_ADV_KEEPOUT: finite, min < max */
    uint32_t area_cm2;     /* RG_ADV_KEEPOUT: box area rounded up, counted against the budget */
    float cap_mps;         /* RG_ADV_SPEED_CAP: linear speed cap, finite and >= 0 */
} rg_adv_entry_t;

typedef struct {
    rg_adv_entry_t e[RG_ADV_MAX];
    uint8_t latched;       /* RG_ADV_LATCH_*: non-zero gives STOP until the operator clears */
    uint8_t latch_source;  /* advisor that caused the latch */
    uint32_t n_invalid, n_budget, n_full;   /* counters for the operator (wrap is harmless) */
} rg_adv_table_t;

typedef struct {
    uint32_t max_ttl_ms;                     /* 1 .. RG_ADV_MAX_TTL_MS */
    uint8_t max_entries[RG_ADV_SOURCES];     /* active entries per advisor; 0 = not an advisor */
    uint32_t max_area_cm2[RG_ADV_SOURCES];   /* total active keep-out area per advisor */
} rg_adv_policy_t;

void rg_adv_init(rg_adv_table_t *t);
int rg_adv_policy_validate(const rg_adv_policy_t *pol);       /* 0 ok, else negative */
int rg_adv_is_active(const rg_adv_entry_t *e, uint64_t now_us);

/* Store one piece of advice from advisor `source` (already authenticated by the caller)
 * at time now_us, valid for ttl_ms. Returns
 *   RG_ADV_OK       stored in a slot that held no active entry;
 *   RG_ADV_INVALID  malformed, or `source` is not an advisor: ignored and counted;
 *   RG_ADV_BUDGET   the advisor would exceed its budget: nothing stored, STOP latched;
 *   RG_ADV_FULL     no free slot: nothing stored or evicted, STOP latched.
 * It never changes or removes an entry that is active at now_us, and never clears the latch. */
int rg_adv_add(rg_adv_table_t *t, const rg_adv_policy_t *pol, uint8_t source, uint8_t kind,
               const rg_box_t *box, float cap_mps, uint32_t ttl_ms, uint64_t now_us);

/* Operator only: removes every entry and the latch (the counters stay for the record).
 * `caller` is the authenticated rg_source_t of the request; any caller other than
 * RG_SRC_OPERATOR changes nothing and gets -1. */
int rg_adv_clear(rg_adv_table_t *t, uint8_t caller);

/* Tightens a decision made by rg_decide() with the advice active at now_us. Never makes
 * it more permissive and never touches seq, times or range_m (proof PA1); STOP while
 * latched (PA2); exactly the base decision when nothing is active (PA3); REJECT when the
 * robot or the target is inside an active keep-out, or an active cap is below
 * RG_ADV_MIN_CAP_MPS; STOP when a position is not finite (PA7); a moving result keeps
 * vx^2 + vy^2 (exact squares in double) <= cap^2 for the smallest active cap (PA8).
 * Caps limit the linear speed only, not the yaw rate. Keep-outs are tested at the robot's
 * position and the proposal's target when the decision is made, like the base geofence.
 * Time rule: now_us must come from one monotonic guard clock, read when the call is made
 * and also used for rg_adv_add (never a time taken from a message). */
void rg_adv_tighten(const rg_adv_table_t *t, uint64_t now_us, const rg_proposal_t *p,
                    const rg_observation_t *o, rg_decision_t *d);

/* The guard's decision with advice: rg_decide(), then rg_adv_tighten(). */
void rg_decide_advised(const rg_config_t *c, const rg_adv_table_t *t, uint64_t now_us,
                       const rg_proposal_t *p, const rg_observation_t *o, rg_decision_t *d);

const char *rg_adv_reason_name(int r);
#endif
