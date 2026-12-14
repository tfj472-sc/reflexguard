/* P5 (decision level): bad magic or crc_ok == 0 never yields a nonzero applied
 * velocity, for any other field values. */
#include "rg_proof_common.h"
int main(void) {
    rg_config_t c; rg_config_demo(&c);
    rg_proposal_t p; any_proposal(&p);
    rg_observation_t o; any_observation(&o);
    rg_decision_t d; memset(&d, 0xA5, sizeof d);
    rg_decide(&c, &p, &o, &d);
    if (p.magic != RG_PROPOSAL_MAGIC || !p.crc_ok) {
        __CPROVER_assert(applied_is_zero(&d), "P5: bad magic/CRC -> zero applied velocity");
        __CPROVER_assert(d.decision == RG_REJECT || d.decision == RG_STOP, "P5: bad magic/CRC -> REJECT or STOP");
    }
    return 0;
}
