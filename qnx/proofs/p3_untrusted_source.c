/* P3: a proposal whose source is SCENE_TEXT, UNKNOWN or any byte >= 4 never
 * yields a nonzero applied velocity (vx, vy or wz). Exact, no epsilon. */
#include "rg_proof_common.h"
int main(void) {
    rg_config_t c; rg_config_demo(&c);
    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
    rg_decision_t d; memset(&d, 0xA5, sizeof d);
    rg_decide(&c, &p, &o, &d);
    if (p.source >= RG_SRC_SCENE_TEXT)
        __CPROVER_assert(applied_is_zero(&d), "P3: untrusted source -> zero applied velocity");
    return 0;
}
