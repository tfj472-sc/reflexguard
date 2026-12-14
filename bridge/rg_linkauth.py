"""Link tag for the guard's other UDP links (docs/auth-integration.md section 8); the twin of
qnx/src/rg_linkauth.c.

  datagram (unchanged) || u64 LE t_ns (sender's CLOCK_REALTIME) || tag[8]
  tag = HMAC-SHA256(key, datagram || the 8 t_ns bytes)[:8]

A receiver with a key accepts a datagram only if it is base_len + 16 bytes long, the tag
verifies (constant-time), t_ns is strictly greater than the last t_ns it accepted and, when a
window is given, |now - t_ns| <= window.  Everything else is dropped and counted.
"""
import hashlib
import hmac
import struct
import time

TRAILER = 16


def load_key(path):
    """The key file: one line of exactly 64 hex characters (a 32-byte key)."""
    with open(path) as f:
        line = f.readline().rstrip("\r\n")
    if len(line) != 64:
        raise ValueError("%s: expected one line of 64 hex characters" % path)
    return bytes.fromhex(line)


def _tag(key, msg):
    return hmac.new(key, msg, hashlib.sha256).digest()[:8]


class LinkSigner:
    """Appends the trailer; t_ns defaults to time.time_ns() (CLOCK_REALTIME) and is raised to
    the last stamp + 1 when the clock has not advanced, so the link's stamps always rise."""

    def __init__(self, key):
        if len(key) != 32:
            raise ValueError("link key must be 32 bytes")
        self.key = bytes(key)
        self.last_t_ns = 0

    def sign(self, data, t_ns=None):
        t = time.time_ns() if t_ns is None else int(t_ns)
        if t <= self.last_t_ns:
            t = self.last_t_ns + 1
        self.last_t_ns = t
        msg = bytes(data) + struct.pack("<Q", t)
        return msg + _tag(self.key, msg)


class LinkVerifier:
    """check(data) returns the base datagram when the trailer holds, else None; drops counts
    each refusal by reason (len, tag, old, skew).  window_ns=None skips the time check."""

    def __init__(self, key, base_len, window_ns=None):
        if len(key) != 32:
            raise ValueError("link key must be 32 bytes")
        self.key, self.base_len, self.window_ns = bytes(key), base_len, window_ns
        self.last_t_ns = 0
        self.drops = {"len": 0, "tag": 0, "old": 0, "skew": 0}

    def check(self, data, now_ns=None):
        data = bytes(data)
        n = self.base_len
        if len(data) != n + TRAILER:
            why = "len"
        elif not hmac.compare_digest(_tag(self.key, data[:n + 8]), data[n + 8:]):
            why = "tag"
        else:
            t = struct.unpack_from("<Q", data, n)[0]
            now = time.time_ns() if now_ns is None else now_ns
            if t <= self.last_t_ns:
                why = "old"
            elif self.window_ns is not None and abs(now - t) > self.window_ns:
                why = "skew"
            else:
                self.last_t_ns = t
                return data[:n]
        self.drops[why] += 1
        return None
