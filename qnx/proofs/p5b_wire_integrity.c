/* P5b (wire level): for ANY 64-byte packet, decode + decide never yields a
 * nonzero applied velocity unless bytes 0..3 are 'RGP1' and bytes 60..63 equal
 * the CRC-32 (IEEE, reflected, poly 0xEDB88320) of bytes 0..59. The CRC used
 * as the oracle here is an independent bitwise implementation, not the
 * table-driven one in rg_monitor.c. Also checks crc_ok agrees with the oracle. */
#include "rg_proof_common.h"
static uint32_t spec_crc32(const uint8_t *b, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= b[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}
int main(void) {
    uint8_t buf[RG_PROPOSAL_SIZE];
    for (int i = 0; i < RG_PROPOSAL_SIZE; i++) buf[i] = nondet_u8();
    rg_proposal_t p;
    int rc = rg_decode_proposal(buf, sizeof buf, &p);
    __CPROVER_assert(rc == 0, "P5b: 64-byte packet decodes");
    uint32_t wire_magic = (uint32_t)buf[0] | (uint32_t)buf[1] << 8 | (uint32_t)buf[2] << 16 | (uint32_t)buf[3] << 24;
    uint32_t wire_crc = (uint32_t)buf[60] | (uint32_t)buf[61] << 8 | (uint32_t)buf[62] << 16 | (uint32_t)buf[63] << 24;
    int good = (spec_crc32(buf, 60) == wire_crc);
    __CPROVER_assert((p.crc_ok != 0) == good, "P5b: decoder crc_ok matches independent CRC-32");
    rg_config_t c; rg_config_demo(&c);
    rg_observation_t o; any_observation(&o);
    rg_decision_t d; memset(&d, 0xA5, sizeof d);
    rg_decide(&c, &p, &o, &d);
    if (wire_magic != RG_PROPOSAL_MAGIC || !good)
        __CPROVER_assert(applied_is_zero(&d), "P5b: corrupt packet -> zero applied velocity");
    return 0;
}
