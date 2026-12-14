/*
 * ReflexGuard link tag: an opt-in HMAC trailer for the guard's other UDP links
 * (decisions :47801, rg_gate's RGM1 :47804, perception status :47803).
 * docs/auth-integration.md section 8.
 *
 *   datagram (unchanged) || u64 LE t_ns (sender's CLOCK_REALTIME) || tag[8]
 *   tag = first 8 bytes of HMAC-SHA256(key, datagram || the 8 t_ns bytes)
 *
 * A receiver with a key accepts a datagram only if its length is base + 16, the tag
 * verifies (constant-time compare), t_ns is strictly greater than the last t_ns accepted
 * on that link and, when a window is given, |now - t_ns| <= window. Everything else is
 * dropped. The sender raises t_ns to last + 1 when its clock has not advanced, so its
 * stamps always rise. The HMAC is rg_auth.c's. C99, no malloc.
 */
#ifndef RG_LINKAUTH_H
#define RG_LINKAUTH_H
#include <stddef.h>
#include <stdint.h>

#define RG_LINK_KEY_LEN  32
#define RG_LINK_TRAILER  16
#define RG_LINK_MAX_BASE 128   /* the largest datagram these helpers take */

enum { RG_LINK_OK = 0, RG_LINK_ERR_LEN = -1, RG_LINK_ERR_TAG = -2, RG_LINK_ERR_OLD = -3, RG_LINK_ERR_SKEW = -4 };

/* One link end: the key and the last t_ns sent (sender) or accepted (receiver). */
typedef struct { uint8_t key[RG_LINK_KEY_LEN]; uint64_t last_t_ns; } rg_link_t;

/* Reads the key file: one line of exactly 64 hex characters. 0 ok; -1 otherwise (key zeroed). */
int rg_link_load_key(const char *path, uint8_t key[RG_LINK_KEY_LEN]);

/* CLOCK_REALTIME in ns (0 if the clock cannot be read). */
uint64_t rg_link_realtime_ns(void);

/* Sender: writes t_ns and the tag at buf[len..len+16); buf must hold len + 16 bytes.
 * Returns len + 16, or 0 when len > RG_LINK_MAX_BASE (nothing written). */
size_t rg_link_sign(rg_link_t *l, uint8_t *buf, size_t len, uint64_t t_ns);

/* Receiver: RG_LINK_OK and last_t_ns = t_ns when all checks hold; window_ns < 0 skips the
 * time check. Otherwise a negative RG_LINK_ERR_* and nothing changes. */
int rg_link_verify(rg_link_t *l, const uint8_t *buf, size_t n, size_t base, uint64_t now_ns, int64_t window_ns);
#endif
