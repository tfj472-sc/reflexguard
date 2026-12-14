/* P4: a proposal older than proposal_max_age_ms (150 ms = 150000 us, age_us) never yields a
 * nonzero applied velocity. */
#include "rg_proof_common.h"
int main(void) {
    rg_config_t c; rg_config_demo(&c);
    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
    rg_decision_t d; memset(&d, 0xA5, sizeof d);
    rg_decide(&c, &p, &o, &d);
    if (o.age_us > SPEC_MAX_AGE_US) {
        __CPROVER_assert(applied_is_zero(&d), "P4: stale -> zero applied velocity");
        __CPROVER_assert(d.decision == RG_REJECT || d.decision == RG_STOP, "P4: stale -> REJECT or STOP");
    }
    return 0;
}
