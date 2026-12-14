/* P5c: the table-driven CRC-32 in rg_monitor.c computes the standard CRC-32
 * (IEEE 802.3, reflected, poly 0xEDB88320, init/xorout 0xFFFFFFFF).
 * Proof by induction over bytes, with the inductive step checked by CBMC:
 *   for ALL 32-bit states c and ALL bytes b,
 *   crc_table[(c ^ b) & 0xFF] ^ (c >> 8)  ==  8 bitwise LFSR steps of (c ^ b).
 * rg_crc32 is c=~0; for each byte c=step(c,b[i]); return ~c, i.e. the same
 * fold as the bitwise reference, so equal steps => equal CRCs for every
 * buffer and length. (Includes the .c file to reach the static table.)
 * Together with P5 (decision level) and P6 this gives the wire-level
 * statement P5b without asking the solver to prove a 60-byte CRC equivalence. */
#include "../src/rg_monitor.c"
uint32_t nondet_u32(void);
uint8_t nondet_u8(void);
static uint32_t bitwise_step(uint32_t c, uint8_t b) {
    c ^= b;
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    return c;
}
int main(void) {
    uint8_t one = nondet_u8();
    (void)rg_crc32(&one, 1);            /* runs crc_init() exactly as production code does */
    __CPROVER_assert(crc_init_done, "table initialised");
    uint32_t c = nondet_u32(); uint8_t b = nondet_u8();
    uint32_t table_step = crc_table[(c ^ b) & 0xFF] ^ (c >> 8);
    __CPROVER_assert(table_step == bitwise_step(c, b), "P5c: table step == bitwise CRC-32 step");
    /* the fold itself: rg_crc32 on 2 nondet bytes == reference fold */
    uint8_t two[2] = {nondet_u8(), nondet_u8()};
    uint32_t ref = ~bitwise_step(bitwise_step(0xFFFFFFFFu, two[0]), two[1]);
    __CPROVER_assert(rg_crc32(two, 2) == ref, "P5c: rg_crc32 fold == reference (2 bytes)");
    return 0;
}
