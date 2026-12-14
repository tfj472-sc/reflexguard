/*
 * ReflexGuard proposal authentication: per-source HMAC-SHA256 tags carried in the
 * 12 reserved bytes of the 64-byte proposal (wire size and CRC span unchanged).
 *
 *   @48 u8  key_id      index into the receiver's keyring
 *   @49 u8  auth_flags  bit0 = tag present
 *   @50 u16 reserved    must be 0 (covered by the tag)
 *   @52 u8  tag[8]      first 8 bytes of HMAC-SHA256(key[key_id], bytes 0..51)
 *   @60 u32 crc32       still over bytes 0..59 (transport integrity only)
 *
 * Each keyring slot binds a key to exactly ONE source label. A packet verifies only if
 * its tag is valid under key[key_id] AND its source byte (@28) equals the source that
 * key is provisioned for. So the AI/planner process, which holds only the planner key,
 * cannot mint operator-labelled proposals; scene-text-derived commands have no key.
 *
 * Self-contained: C99, no malloc, no I/O, no global state. Threat model: docs/auth-integration.md.
 */
#ifndef RG_AUTH_H
#define RG_AUTH_H
#include <stddef.h>
#include <stdint.h>

#define RG_AUTH_OFF_KEY_ID   48
#define RG_AUTH_OFF_FLAGS    49
#define RG_AUTH_OFF_RSVD     50
#define RG_AUTH_OFF_TAG      52
#define RG_AUTH_MAC_LEN      52   /* tag covers bytes [0,52) */
#define RG_AUTH_TAG_LEN      8
#define RG_AUTH_FLAG_TAG     0x01u
#define RG_AUTH_MAX_KEYS     8
#define RG_AUTH_KEY_MAX      64   /* HMAC block size; longer keys are rejected, not hashed */
#define RG_AUTH_KEY_MIN      16

/* Source labels (same numbering as rg_source_t in rg_monitor.h). */
#define RG_AUTH_SRC_OPERATOR   0
#define RG_AUTH_SRC_PLANNER    1
#define RG_AUTH_SRC_SCENE_TEXT 2
#define RG_AUTH_SRC_UNKNOWN    3

typedef enum {
    RG_AUTH_OK = 0,
    RG_AUTH_ERR_ARG = -1,             /* NULL pointer */
    RG_AUTH_ERR_NO_TAG = -2,          /* auth_flags bit0 clear (legacy / unsigned packet) */
    RG_AUTH_ERR_KEY_ID = -3,          /* key_id out of range or slot empty */
    RG_AUTH_ERR_BAD_TAG = -4,         /* HMAC mismatch (forged, wrong key, or modified) */
    RG_AUTH_ERR_SOURCE_MISMATCH = -5, /* valid tag but source byte != key's bound source */
    RG_AUTH_ERR_RESERVED = -6         /* reserved u16 @50 nonzero */
} rg_auth_status_t;

typedef struct {
    uint8_t in_use;
    uint8_t source;               /* the only source label this key may vouch for */
    uint8_t len;
    uint8_t key[RG_AUTH_KEY_MAX];
} rg_auth_key_t;

typedef struct {
    rg_auth_key_t slot[RG_AUTH_MAX_KEYS];
} rg_keyring_t;

/* ---- SHA-256 / HMAC-SHA256 (FIPS 180-4, RFC 2104) ---- */
typedef struct {
    uint32_t h[8];
    uint64_t nbytes;
    uint8_t buf[64];
    size_t nbuf;
} rg_sha256_ctx;

void rg_sha256_init(rg_sha256_ctx *c);
void rg_sha256_update(rg_sha256_ctx *c, const void *data, size_t len);
void rg_sha256_final(rg_sha256_ctx *c, uint8_t out[32]);
void rg_sha256(const void *data, size_t len, uint8_t out[32]);
/* Full HMAC; keys longer than 64 bytes are hashed first (RFC 2104), so RFC 4231 vectors pass. */
void rg_hmac_sha256(const uint8_t *key, size_t key_len, const void *msg, size_t msg_len, uint8_t out[32]);

/* Constant-time equality: 1 if equal, 0 otherwise. Time depends only on n. */
int rg_auth_ct_equal(const uint8_t *a, const uint8_t *b, size_t n);

/* ---- keyring ---- */
void rg_keyring_init(rg_keyring_t *kr);
/* 0 ok; -1 bad args / key too short or long; -2 source may not hold a key (scene_text, unknown). */
int rg_keyring_set(rg_keyring_t *kr, uint8_t key_id, uint8_t source, const uint8_t *key, size_t len);
void rg_keyring_wipe(rg_keyring_t *kr);
/* Parses one keyfile line "KEY_ID SOURCE HEXKEY" (e.g. "1 planner 4041...") into the keyring.
 * SOURCE is "operator"/"planner" or 0/1. Blank lines and '#' comments return 1 (skipped).
 * 0 ok, -1 syntax / key length, -2 source may not hold a key. No I/O: the caller reads the file. */
int rg_keyring_parse_line(rg_keyring_t *kr, const char *line);

/* ---- packets ---- */
/* Writes key_id/auth_flags/reserved/tag into pkt[48..59] and recomputes the CRC @60.
 * The source byte @28 must already be set. Returns RG_AUTH_OK or a negative status. */
int rg_auth_sign(uint8_t pkt[64], const rg_keyring_t *kr, uint8_t key_id);

/* Verifies the tag. On RG_AUTH_OK, *source_out = the key's bound source (== pkt[28]).
 * On any error, *source_out = RG_AUTH_SRC_UNKNOWN. Does not check magic/CRC/seq/age:
 * the caller does those (see docs/auth-integration.md). */
int rg_auth_verify(const uint8_t pkt[64], const rg_keyring_t *kr, int *source_out);

const char *rg_auth_status_name(int status);
#endif
