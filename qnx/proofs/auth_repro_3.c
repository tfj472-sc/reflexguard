/* auth_repro_3 (auth finding F3, B3 in docs/assurance.md): does a key-file line with a malformed hex key leave the decoded
 * key bytes on the stack? rg_keyring_parse_line's error path does memset(key,0,64); return -1;
 * which an optimiser may drop as a dead store. After the call, a sibling frame of the same depth
 * scans its (uninitialised) stack for the decoded pattern.
 *   cc -O2 -I../src auth_repro_3.c ../src/rg_auth.c -o /tmp/r3 && /tmp/r3          (expect: FOUND for 'bad')
 *   cc -g -fsanitize=address,undefined -I../src auth_repro_3.c ../src/rg_auth.c ...  (sanitizer build) */
#include "rg_auth.h"
#include <stdio.h>
#include <string.h>
static const uint8_t PAT[16] = {0xde,0xad,0xbe,0xef,0x5a,0xa5,0xc3,0x3c,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88};
__attribute__((noinline)) static int do_parse(rg_keyring_t *kr, const char *line) { return rg_keyring_parse_line(kr, line); }
__attribute__((noinline)) static int scan(void) {
    volatile uint8_t buf[8192];   /* deliberately not initialised: reads the old stack contents */
    for (size_t i = 0; i + sizeof PAT <= sizeof buf; i++) {
        size_t j = 0;
        while (j < sizeof PAT && buf[i + j] == PAT[j]) j++;
        if (j == sizeof PAT) return (int)i;
    }
    return -1;
}
int main(void) {
    static const char *lines[] = {
        "0 operator deadbeef5aa5c33c1122334455667788zz\n",     /* non-hex digit -> memset + return -1 */
        "0 operator deadbeef5aa5c33c11223344556677880\n",      /* odd digit count -> memset + return -1 */
        "0 operator deadbeef5aa5c33c1122334455667788 junk\n",  /* trailing junk -> volatile wipe path, -1 */
        "0 operator deadbeef5aa5c33c1122334455667788\n",       /* valid 16-byte key -> volatile wipe, 0 */
    };
    static const char *name[] = {"bad hex digit", "odd digit count", "trailing junk", "valid line"};
    int leaks = 0;
    for (int k = 0; k < 4; k++) {
        rg_keyring_t kr; rg_keyring_init(&kr);
        int r = do_parse(&kr, lines[k]);
        int off = scan();
        printf("%-16s parse=%2d  decoded key on stack: %s", name[k], r, off >= 0 ? "FOUND" : "not found");
        if (off >= 0) printf(" (scan offset %d)", off);
        printf("\n");
        if (off >= 0 && k < 2) leaks++;
        rg_keyring_wipe(&kr);
    }
    printf("RESULT: %d of 2 malformed-key lines left the key on the stack\n", leaks);
    return 0;
}
