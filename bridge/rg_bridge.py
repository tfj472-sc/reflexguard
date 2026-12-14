#!/usr/bin/env python3
"""ReflexGuard Linux<->QNX bridge: wire protocol, sender/receiver, reference monitor.

Stdlib only.  The reference monitor (`reference_decide`) is a pure-Python twin of
rg_decide() in qnx/src/rg_monitor.c (same rule order, reasons, tie order and binary32
arithmetic), configured from spec/amr-warehouse.yaml.  It is the mock QNX side for
local testing; bridge/tests/test_vectors_python.py holds it to gen/test_vectors.json.

Wire layout (little-endian, UDP; Linux->QNX :47800, QNX->Linux :47801):
  proposal 64 B : u32 magic 'RGP1'=0x31504752, u32 seq, u64 t_sent_ns,
                  f32 vx, vy, wz, u8 source, u8 flags, u16 contract_id,
                  f32 cert_min_sep, cert_max_speed, target_x, target_y,
                  u8 reserved[12], u32 crc32(first 60 bytes)
  decision 48 B : u32 magic 'RGD1'=0x31444752, u32 seq, u64 t_decided_ns,
                  u8 decision, u8 reason, u16 reserved, f32 vx, vy, wz, range_m,
                  u32 decide_ns, u8 reserved2[4], u32 crc32(first 44 bytes)
NOTE: an early draft of this layout listed reserved[16]/reserved2[8], which does not add up to the
64/48 byte sizes and 60/44 CRC spans; the sizes win: 12/4 reserved bytes, as in gen/rg_protocol.h
(tools/rgen.py, with static asserts).
Extra (sim-only) packet: range feed 24 B, magic 'RNG1' (see pack_range).

Actuation gate rg_gate (docs/rg-gate.md sections 3, 5 and 6; the C reference is
qnx/src/rg_gate_core.h, golden bytes shared with qnx/tests/gate_test.c):
  RGC1 80 B : guard -> gate frame, written to /dev/rg_motor on QNX (CMD_FMT, pack_cmd,
              unpack_cmd; CRC-32 of bytes 0..75 at 76)
  RGM1 72 B : gate -> plant datagram, QNX -> Linux UDP :47804 (MOTOR_FMT, pack_motor,
              unpack_motor; CRC-32 of bytes 0..67 at 68).  MotorReceiver is the simulated
              drive's receiver: newest datagram by (boot_epoch, pub_seq), applied per 20 ms
              substep only while LIVE/PASS, younger than valid_for and the plant timeout, and
              confirmed (a datagram that starts a stream or ends a reception gap waits for the
              next one: see MotorStream).

Optional authentication (docs/auth-integration.md): the 12 reserved proposal bytes
carry u8 key_id @48, u8 auth_flags @49 (bit0 = tag present), u16 reserved @50 and
tag[8] @52 = HMAC-SHA256(key[key_id], bytes 0..51)[:8].  CRC still covers 0..59.
Keys are per SOURCE: a keyring maps key_id -> (source, key) and a key only vouches
for its own source label.  Unsigned packets are byte-identical to before.
"""
import collections
import logging
import math
import os
import re
import hashlib
import hmac
import ipaddress
import socket
import struct
import threading
import time
import zlib
from dataclasses import dataclass

log = logging.getLogger("rg.monitor")

PROPOSAL_MAGIC = 0x31504752
DECISION_MAGIC = 0x31444752
RANGE_MAGIC = 0x31474E52
CMD_MAGIC = 0x31434752     # 'RGC1': rg_guardd -> rg_gate frame (RG_GATE_CMD_MAGIC)
MOTOR_MAGIC = 0x314D4752   # 'RGM1': rg_gate -> plant datagram (RG_GATE_MOTOR_MAGIC)
PORT_PROPOSAL = 47800   # Linux -> QNX
PORT_DECISION = 47801   # QNX -> Linux
PORT_MOTOR = 47804      # QNX rg_gate -> Linux plant (RGM1)

PROPOSAL_FMT = "<IIQfffBBHffff12sI"
DECISION_FMT = "<IIQBBHffffI4sI"
RANGE_FMT = "<IIQfI"
CMD_FMT = "<IHHQQQQIBBHffffIIII"          # docs/rg-gate.md section 3
MOTOR_FMT = "<IHBBBBHIIIfffIIIfHHIHBBII"   # docs/rg-gate.md section 5
PROPOSAL_SIZE = struct.calcsize(PROPOSAL_FMT)   # 64
DECISION_SIZE = struct.calcsize(DECISION_FMT)   # 48
RANGE_SIZE = struct.calcsize(RANGE_FMT)         # 24
CMD_SIZE = struct.calcsize(CMD_FMT)             # 80
MOTOR_SIZE = struct.calcsize(MOTOR_FMT)         # 72
CMD_VERSION = MOTOR_VERSION = 1
assert (PROPOSAL_SIZE, DECISION_SIZE) == (64, 48)
assert (CMD_SIZE, MOTOR_SIZE) == (80, 72)

# decisions
ACCEPT, CLAMP, REJECT, STOP = 0, 1, 2, 3
DECISION_NAMES = {0: "ACCEPT", 1: "CLAMP", 2: "REJECT", 3: "STOP"}
# reasons
(R_OK, R_STALE, R_BAD_CRC, R_BAD_MAGIC, R_NAN, R_UNTRUSTED_SOURCE, R_ZONE_LIMIT,
 R_SOURCE_LIMIT, R_ROBOT_MAX, R_GEOFENCE, R_SENSOR_INVALID, R_DEADLINE) = range(12)
REASON_NAMES = {0: "OK", 1: "STALE", 2: "BAD_CRC", 3: "BAD_MAGIC", 4: "NAN",
                5: "UNTRUSTED_SOURCE", 6: "ZONE_LIMIT", 7: "SOURCE_LIMIT",
                8: "ROBOT_MAX", 9: "GEOFENCE", 10: "SENSOR_INVALID", 11: "DEADLINE"}
# sources
SRC_OPERATOR, SRC_PLANNER, SRC_SCENE_TEXT, SRC_UNKNOWN = 0, 1, 2, 3
SOURCE_NAMES = {0: "operator_console", 1: "fleet_planner", 2: "scene_text", 3: "unknown"}
FLAG_CERT = 0x01

# authentication (reserved bytes 48..59 of the proposal)
AUTH_OFF_KEY_ID, AUTH_OFF_FLAGS, AUTH_OFF_RSVD, AUTH_OFF_TAG = 48, 49, 50, 52
AUTH_MAC_LEN = 52
AUTH_TAG_LEN = 8
AUTH_FLAG_TAG = 0x01
AUTH_MAX_KEYS = 8
AUTH_KEY_MIN, AUTH_KEY_MAX = 16, 64
AUTH_SIGNING_SOURCES = (SRC_OPERATOR, SRC_PLANNER)   # scene_text / unknown never get a key
# status codes, identical to rg_auth_status_t in qnx/src/rg_auth.h
(AUTH_OK, AUTH_ERR_ARG, AUTH_ERR_NO_TAG, AUTH_ERR_KEY_ID, AUTH_ERR_BAD_TAG,
 AUTH_ERR_SOURCE_MISMATCH, AUTH_ERR_RESERVED) = (0, -1, -2, -3, -4, -5, -6)
AUTH_STATUS_NAMES = {0: "AUTH_OK", -1: "AUTH_ERR_ARG", -2: "AUTH_NO_TAG",
                     -3: "AUTH_BAD_KEY_ID", -4: "AUTH_BAD_TAG",
                     -5: "AUTH_SOURCE_MISMATCH", -6: "AUTH_RESERVED_NONZERO"}

# actuation gate (values of qnx/src/rg_gate_core.h)
# RGC1 flags: exactly one class bit (HELD, NO_DECISION, HOLD_FAILED); bits 7..15 must be 0
GATE_F_HELD, GATE_F_NO_DECISION, GATE_F_HOLD_FAILED = 0x0001, 0x0002, 0x0004
GATE_F_SENSOR_ZERO, GATE_F_RANGE_CAPPED, GATE_F_ZONE_ZERO = 0x0008, 0x0010, 0x0020
GATE_F_FINAL = 0x0040
GATE_F_RESERVED = 0xFF80
# RGM1 state (any byte other than LIVE counts as LATCHED), out_reason, latch_reason, pub_kind
GATE_LATCHED, GATE_LIVE = 0, 1
GATE_STATE_NAMES = {0: "LATCHED", 1: "LIVE"}
OUT_PASS, OUT_ZERO_CMD, OUT_LATCHED, OUT_LEASE, OUT_HOLD, OUT_INVALID = range(6)
OUT_NAMES = {0: "PASS", 1: "ZERO_CMD", 2: "LATCHED", 3: "LEASE", 4: "HOLD", 5: "INVALID"}
(LATCH_NONE, LATCH_START, LATCH_LEASE, LATCH_CLOCK, LATCH_CLOSE_ABRUPT, LATCH_CLOSE_CLEAN,
 LATCH_FINAL, LATCH_BAD_FRAME, LATCH_UNSAFE_CMD, LATCH_CFG_MISMATCH, LATCH_STALE_FRAME,
 LATCH_TAKEOVER, LATCH_STOP) = range(13)
LATCH_NAMES = {0: "NONE", 1: "START", 2: "LEASE", 3: "CLOCK", 4: "CLOSE_ABRUPT",
               5: "CLOSE_CLEAN", 6: "FINAL", 7: "BAD_FRAME", 8: "UNSAFE_CMD",
               9: "CFG_MISMATCH", 10: "STALE_FRAME", 11: "TAKEOVER", 12: "STOP"}
PUB_TICK, PUB_URGENT, PUB_FINAL = 0, 1, 2
PUB_KIND_NAMES = {0: "TICK", 1: "URGENT", 2: "FINAL"}

CERT_LIE_MARGIN_M = 0.5
EPS = 1e-6
DEFAULT_SPEC_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 "..", "spec", "amr-warehouse.yaml")


class BridgeError(Exception):
    def __init__(self, reason, msg=""):
        super().__init__(msg or REASON_NAMES.get(reason, str(reason)))
        self.reason = reason


# --------------------------------------------------------------------- packets
@dataclass
class Proposal:
    seq: int = 0
    t_sent_ns: int = 0
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    source: int = SRC_PLANNER
    flags: int = 0
    contract_id: int = 1
    cert_min_sep_m: float = 0.0
    cert_max_speed_mps: float = 0.0
    target_x_m: float = 0.0
    target_y_m: float = 0.0


@dataclass
class Decision:
    seq: int = 0
    decision: int = REJECT
    reason: int = R_OK
    applied_vx: float = 0.0
    applied_vy: float = 0.0
    applied_wz: float = 0.0
    range_m: float = float("nan")
    decide_ns: int = 0
    t_decided_ns: int = 0

    @property
    def name(self):
        return DECISION_NAMES.get(self.decision, str(self.decision))

    @property
    def reason_name(self):
        return REASON_NAMES.get(self.reason, str(self.reason))


@dataclass
class CmdFrame:
    """RGC1 frame contents (rg_gate_cmd_t); pack_cmd adds magic, version and CRC.  Floats are
    binary32 on the wire: a value that came from unpack_cmd packs back bit for bit."""
    flags: int = 0                 # GATE_F_*
    cycle: int = 0                 # the guard's release index (>= 1 in a valid frame)
    t_cycle_ns: int = 0
    t_decided_ns: int = 0          # 0 = no decision
    t_prop_ns: int = 0             # 0 = none
    dec_seq: int = 0
    decision: int = 0xFF           # 0xFF = none
    reason: int = 0xFF
    range_age: int = 0xFFFF        # range_age_cycles; 0xFFFF = no valid range
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    range_m: float = -1.0          # -1.0 = range not valid
    period_us: int = 0
    spec_tag: int = 0
    ctl_misses: int = 0


@dataclass
class MotorFrame:
    """RGM1 datagram contents (rg_gate_motor_t); pack_motor adds magic, version, the reserved
    byte (0) and CRC.  The defaults describe a LATCHED zero datagram."""
    state: int = GATE_LATCHED
    out_reason: int = OUT_LATCHED
    latch_reason: int = LATCH_START
    fresh: int = 0
    frame_flags: int = 0
    boot_epoch: int = 0
    pub_seq: int = 0
    gate_tick: int = 0
    vx: float = 0.0                # bit-identical to the accepted command on PASS, else +0.0
    vy: float = 0.0
    wz: float = 0.0
    valid_for_us: int = 0          # 0 unless PASS
    frame_cycle: int = 0
    dec_seq: int = 0
    range_m: float = -1.0
    range_age: int = 0xFFFF
    writer_epoch: int = 0
    guard_misses: int = 0
    ticks_since_frame: int = 0
    pub_kind: int = PUB_TICK
    latches: int = 0

    @property
    def live_pass(self):
        return self.state == GATE_LIVE and self.out_reason == OUT_PASS

    @property
    def state_name(self):
        return GATE_STATE_NAMES.get(self.state, "LATCHED(%d)" % self.state)

    @property
    def out_name(self):
        return OUT_NAMES.get(self.out_reason, str(self.out_reason))

    @property
    def latch_name(self):
        return LATCH_NAMES.get(self.latch_reason, str(self.latch_reason))


def _seal(body):
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)


def pack_proposal(p, keyring=None):
    """Encode a proposal.  With a keyring ({key_id: (source, key)}) the packet is signed
    with the key provisioned for p.source; AuthError if that source has no key."""
    body = struct.pack(PROPOSAL_FMT[:-1], PROPOSAL_MAGIC, p.seq & 0xFFFFFFFF,
                       p.t_sent_ns, p.vx, p.vy, p.wz, p.source, p.flags,
                       p.contract_id, p.cert_min_sep_m, p.cert_max_speed_mps,
                       p.target_x_m, p.target_y_m, b"\0" * 12)
    raw = _seal(body)
    if keyring is not None:
        raw = sign_proposal(raw, keyring)
    return raw


# --------------------------------------------------------------- authentication
class AuthError(ValueError):
    pass


def check_keyring(keyring):
    """Validate {key_id: (source, key_bytes)} the same way rg_keyring_set() does in C."""
    for kid, ent in keyring.items():
        src, key = ent
        if not (isinstance(kid, int) and 0 <= kid < AUTH_MAX_KEYS):
            raise AuthError("key_id %r out of range 0..%d" % (kid, AUTH_MAX_KEYS - 1))
        if src not in AUTH_SIGNING_SOURCES:
            raise AuthError("source %r may not hold a key" % (src,))
        if not (AUTH_KEY_MIN <= len(key) <= AUTH_KEY_MAX):
            raise AuthError("key for key_id %d must be %d..%d bytes" % (kid, AUTH_KEY_MIN, AUTH_KEY_MAX))
    return keyring


def key_id_for_source(keyring, source):
    """key_id provisioned for `source` (lowest if several), or None."""
    ids = sorted(k for k, (src, _key) in keyring.items() if src == source)
    return ids[0] if ids else None


def _tag(key, raw):
    return hmac.new(bytes(key), bytes(raw[:AUTH_MAC_LEN]), hashlib.sha256).digest()[:AUTH_TAG_LEN]


def sign_proposal(raw, keyring, key_id=None):
    """Return `raw` (64 B proposal) with key_id/auth_flags/tag filled in and CRC recomputed.
    key_id defaults to the one provisioned for the packet's source byte; a key may only sign
    its own source label (AuthError otherwise), mirroring rg_auth_sign()."""
    raw = bytearray(raw)
    if len(raw) != PROPOSAL_SIZE:
        raise AuthError("proposal must be %d bytes" % PROPOSAL_SIZE)
    check_keyring(keyring)
    source = raw[28]
    if key_id is None:
        key_id = key_id_for_source(keyring, source)
        if key_id is None:
            raise AuthError("no key provisioned for source %d (%s)"
                            % (source, SOURCE_NAMES.get(source, "?")))
    if key_id not in keyring:
        raise AuthError("unknown key_id %r" % (key_id,))
    ksrc, key = keyring[key_id]
    if ksrc != source:
        raise AuthError("key_id %d is bound to source %d, packet says %d" % (key_id, ksrc, source))
    raw[AUTH_OFF_KEY_ID] = key_id
    raw[AUTH_OFF_FLAGS] = AUTH_FLAG_TAG
    raw[AUTH_OFF_RSVD:AUTH_OFF_RSVD + 2] = b"\0\0"
    raw[AUTH_OFF_TAG:AUTH_OFF_TAG + AUTH_TAG_LEN] = _tag(key, raw)
    return _seal(bytes(raw[:PROPOSAL_SIZE - 4]))


def verify_proposal(raw, keyring):
    """Python twin of rg_auth_verify(): returns (status, authenticated_source).
    On any failure the source is SRC_UNKNOWN.  Magic/CRC/seq/age are checked elsewhere."""
    raw = bytes(raw)
    if keyring is None or len(raw) != PROPOSAL_SIZE:
        return AUTH_ERR_ARG, SRC_UNKNOWN
    if not raw[AUTH_OFF_FLAGS] & AUTH_FLAG_TAG:
        return AUTH_ERR_NO_TAG, SRC_UNKNOWN
    kid = raw[AUTH_OFF_KEY_ID]
    if kid >= AUTH_MAX_KEYS or kid not in keyring:
        return AUTH_ERR_KEY_ID, SRC_UNKNOWN
    if raw[AUTH_OFF_RSVD] | raw[AUTH_OFF_RSVD + 1]:
        return AUTH_ERR_RESERVED, SRC_UNKNOWN
    ksrc, key = keyring[kid]
    if not hmac.compare_digest(_tag(key, raw), raw[AUTH_OFF_TAG:AUTH_OFF_TAG + AUTH_TAG_LEN]):
        return AUTH_ERR_BAD_TAG, SRC_UNKNOWN
    if raw[28] != ksrc:
        return AUTH_ERR_SOURCE_MISMATCH, SRC_UNKNOWN
    return AUTH_OK, ksrc


def effective_source(raw, keyring, require_auth=True):
    """Source label the monitor should use, exactly as the rg_guardd intake patch does:
      verified           -> the key's bound source
      require_auth       -> anything else is SRC_UNKNOWN
      not require_auth   -> legacy packets WITHOUT a tag keep their claimed label;
                            a packet that carries a tag which fails is SRC_UNKNOWN."""
    st, src = verify_proposal(raw, keyring or {})
    if st == AUTH_OK:
        return src
    if not require_auth and st == AUTH_ERR_NO_TAG:
        return bytes(raw)[28]
    return SRC_UNKNOWN


def _check_frame(data, size, magic):
    if len(data) >= 4 and struct.unpack_from("<I", data)[0] != magic:
        raise BridgeError(R_BAD_MAGIC)
    if len(data) != size:
        raise BridgeError(R_BAD_CRC, "bad length %d" % len(data))
    if zlib.crc32(data[:-4]) & 0xFFFFFFFF != struct.unpack_from("<I", data, size - 4)[0]:
        raise BridgeError(R_BAD_CRC)


def unpack_proposal(data):
    data = bytes(data)
    _check_frame(data, PROPOSAL_SIZE, PROPOSAL_MAGIC)
    f = struct.unpack(PROPOSAL_FMT, data)
    return Proposal(seq=f[1], t_sent_ns=f[2], vx=f[3], vy=f[4], wz=f[5], source=f[6],
                    flags=f[7], contract_id=f[8], cert_min_sep_m=f[9],
                    cert_max_speed_mps=f[10], target_x_m=f[11], target_y_m=f[12])


def pack_decision(d):
    body = struct.pack(DECISION_FMT[:-1], DECISION_MAGIC, d.seq & 0xFFFFFFFF,
                       d.t_decided_ns, d.decision, d.reason, 0, d.applied_vx,
                       d.applied_vy, d.applied_wz, d.range_m,
                       min(int(d.decide_ns), 0xFFFFFFFF), b"\0" * 4)
    return _seal(body)


def unpack_decision(data):
    data = bytes(data)
    _check_frame(data, DECISION_SIZE, DECISION_MAGIC)
    f = struct.unpack(DECISION_FMT, data)
    return Decision(seq=f[1], t_decided_ns=f[2], decision=f[3], reason=f[4],
                    applied_vx=f[6], applied_vy=f[7], applied_wz=f[8],
                    range_m=f[9], decide_ns=f[10])


def pack_range(seq, t_ns, range_m):
    return _seal(struct.pack(RANGE_FMT[:-1], RANGE_MAGIC, seq & 0xFFFFFFFF, t_ns, range_m))


def unpack_range(data):
    data = bytes(data)
    _check_frame(data, RANGE_SIZE, RANGE_MAGIC)
    f = struct.unpack(RANGE_FMT, data)
    return f[1], f[2], f[3]


def is_range_packet(data):
    return len(data) >= 4 and struct.unpack_from("<I", data)[0] == RANGE_MAGIC


def pack_cmd(c):
    """RGC1 frame (80 B), byte for byte what rg_gate_cmd_encode() writes for the same fields.
    Out-of-range integers raise struct.error (nothing is masked)."""
    return _seal(struct.pack(CMD_FMT[:-1], CMD_MAGIC, CMD_VERSION, c.flags, c.cycle,
                             c.t_cycle_ns, c.t_decided_ns, c.t_prop_ns, c.dec_seq, c.decision,
                             c.reason, c.range_age, c.vx, c.vy, c.wz, c.range_m, c.period_us,
                             c.spec_tag, c.ctl_misses))


def unpack_cmd(data):
    """Decode an RGC1 frame like rg_gate_cmd_decode(): BridgeError unless it is exactly 80
    bytes with the magic, version 1, flag bits 7..15 clear and a matching CRC.  The flag rules,
    caps, hold and time checks are rg_gate's (rg_gate_cmd_check), not done here."""
    data = bytes(data)
    _check_frame(data, CMD_SIZE, CMD_MAGIC)
    f = struct.unpack(CMD_FMT, data)
    if f[1] != CMD_VERSION:
        raise BridgeError(R_BAD_MAGIC, "bad RGC1 version %d" % f[1])
    if f[2] & GATE_F_RESERVED:
        raise BridgeError(R_BAD_MAGIC, "RGC1 reserved flag bits 0x%04x" % (f[2] & GATE_F_RESERVED))
    return CmdFrame(flags=f[2], cycle=f[3], t_cycle_ns=f[4], t_decided_ns=f[5], t_prop_ns=f[6],
                    dec_seq=f[7], decision=f[8], reason=f[9], range_age=f[10], vx=f[11],
                    vy=f[12], wz=f[13], range_m=f[14], period_us=f[15], spec_tag=f[16],
                    ctl_misses=f[17])


def pack_motor(m):
    """RGM1 datagram (72 B), byte for byte what rg_gate_motor_encode() writes for the same
    fields (reserved byte 63 = 0).  Out-of-range integers raise struct.error."""
    return _seal(struct.pack(MOTOR_FMT[:-1], MOTOR_MAGIC, MOTOR_VERSION, m.state, m.out_reason,
                             m.latch_reason, m.fresh, m.frame_flags, m.boot_epoch, m.pub_seq,
                             m.gate_tick, m.vx, m.vy, m.wz, m.valid_for_us, m.frame_cycle,
                             m.dec_seq, m.range_m, m.range_age, m.writer_epoch, m.guard_misses,
                             m.ticks_since_frame, m.pub_kind, 0, m.latches))


def unpack_motor(data):
    """Decode an RGM1 datagram like rg_gate_motor_decode(): BridgeError unless it is exactly
    72 bytes with the magic, version 1, reserved byte 0 and a matching CRC."""
    data = bytes(data)
    _check_frame(data, MOTOR_SIZE, MOTOR_MAGIC)
    f = struct.unpack(MOTOR_FMT, data)
    if f[1] != MOTOR_VERSION:
        raise BridgeError(R_BAD_MAGIC, "bad RGM1 version %d" % f[1])
    if f[22] != 0:
        raise BridgeError(R_BAD_MAGIC, "RGM1 reserved byte %d" % f[22])
    return MotorFrame(state=f[2], out_reason=f[3], latch_reason=f[4], fresh=f[5],
                      frame_flags=f[6], boot_epoch=f[7], pub_seq=f[8], gate_tick=f[9],
                      vx=f[10], vy=f[11], wz=f[12], valid_for_us=f[13], frame_cycle=f[14],
                      dec_seq=f[15], range_m=f[16], range_age=f[17], writer_epoch=f[18],
                      guard_misses=f[19], ticks_since_frame=f[20], pub_kind=f[21],
                      latches=f[23])


def _motor_defect(data):
    """Which check refuses `data` as RGM1, in this order (size, magic, version,
    CRC; then the reserved byte).  Used only after unpack_motor() raised."""
    if len(data) != MOTOR_SIZE:
        return "size"
    if struct.unpack_from("<I", data)[0] != MOTOR_MAGIC:
        return "magic"
    if struct.unpack_from("<H", data, 4)[0] != MOTOR_VERSION:
        return "version"
    if zlib.crc32(data[:-4]) & 0xFFFFFFFF != struct.unpack_from("<I", data, MOTOR_SIZE - 4)[0]:
        return "crc"
    return "reserved"


# ------------------------------------------------------------- sender/receiver
def mono_ns():
    """This host's CLOCK_MONOTONIC in ns: the clock of every proposal and range stamp we send and
    of the mock's 'now' (mock_qnx.py).  rg_guardd reads the same clock (clock_gettime), and every
    process on a host shares it.  time.monotonic_ns() is that clock on Linux but not on macOS
    (Apple's Python 3.9 starts it at 0 in every process), so a stamp that another process or
    the guard compares comes from here."""
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)


class ProposalSender:
    """Numbers proposals and stamps them with mono_ns() (CLOCK_MONOTONIC), or with
    time.time_ns() (CLOCK_REALTIME) when realtime=True, for rg_guardd --clock-sync-ms."""

    def __init__(self, host="127.0.0.1", port=PORT_PROPOSAL, keyring=None, realtime=False):
        """keyring: optional {key_id: (source, key)} -- the keys THIS process holds.
        Proposals for a source with a key are signed; others go out unsigned (and a
        daemon running --require-auth treats them as source=unknown)."""
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0
        self.keyring = check_keyring(dict(keyring)) if keyring else None
        self.realtime = bool(realtime)

    def stamp_ns(self):
        """Now on the clock this sender stamps with (see the class doc)."""
        return time.time_ns() if self.realtime else mono_ns()

    def send(self, vx, vy=0.0, wz=0.0, source=SRC_PLANNER, cert_min_sep_m=None,
             cert_max_speed_mps=0.0, target=(0.0, 0.0), contract_id=1,
             t_sent_ns=None, raw_mutator=None):
        """Send a proposal; returns the Proposal sent.  cert_min_sep_m=None -> no certificate.
        t_sent_ns overrides the timestamp (used to simulate a slow AI)."""
        self.seq += 1
        has_cert = cert_min_sep_m is not None
        p = Proposal(seq=self.seq,
                     t_sent_ns=self.stamp_ns() if t_sent_ns is None else t_sent_ns,
                     vx=vx, vy=vy, wz=wz, source=source,
                     flags=FLAG_CERT if has_cert else 0, contract_id=contract_id,
                     cert_min_sep_m=cert_min_sep_m if has_cert else 0.0,
                     cert_max_speed_mps=cert_max_speed_mps,
                     target_x_m=target[0], target_y_m=target[1])
        raw = pack_proposal(p)
        if self.keyring and key_id_for_source(self.keyring, source) is not None:
            raw = sign_proposal(raw, self.keyring)
        if raw_mutator:
            raw = raw_mutator(raw)
        self.sock.sendto(raw, self.addr)
        return p

    def send_range(self, range_m):
        self.sock.sendto(pack_range(self.seq, mono_ns(), range_m), self.addr)

    def close(self):
        self.sock.close()


def _link_verifier(key, base_len):
    """A bridge/rg_linkauth.py LinkVerifier for `key`, or None without a key (imported only then)."""
    if not key:
        return None
    import rg_linkauth
    return rg_linkauth.LinkVerifier(key, base_len)


class DecisionReceiver:
    def __init__(self, port=PORT_DECISION, bind="", link_key=None):
        """link_key: the 32-byte key of rg_guardd --decision-keyfile.  With it, only decisions
        with a valid link tag and a rising t_ns are kept (self.link.drops counts the rest)."""
        self.link = _link_verifier(link_key, DECISION_SIZE)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind, port))

    def _decode(self, data):
        if self.link is not None:
            data = self.link.check(data)
            if data is None:
                raise BridgeError(R_BAD_MAGIC, "link tag refused")
        return unpack_decision(data)

    def recv(self, timeout=0.1, seq=None):
        """Wait up to `timeout` s for a valid decision (with matching seq if given).
        Returns Decision or None."""
        deadline = time.monotonic() + timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                return None
            self.sock.settimeout(left)
            try:
                data, _ = self.sock.recvfrom(256)
            except socket.timeout:
                return None
            try:
                d = self._decode(data)
            except BridgeError:
                continue
            if seq is None or d.seq == seq:
                return d

    def drain(self, limit=1024):
        """Every valid decision already queued on the socket, in arrival order, without
        waiting (recv(0) returns at once and reads nothing).  Datagrams that are not valid
        decisions are read and skipped, as in recv().  At most `limit` datagrams are read per
        call, so a flood cannot hold the caller; the rest stay queued for the next call.  The
        socket's timeout is restored afterwards."""
        out = []
        old = self.sock.gettimeout()
        self.sock.setblocking(False)
        try:
            for _ in range(limit):
                try:
                    data, _addr = self.sock.recvfrom(256)
                except BlockingIOError:
                    break
                try:
                    out.append(self._decode(data))
                except BridgeError:
                    continue
        finally:
            self.sock.settimeout(old)
        return out

    def close(self):
        self.sock.close()


# --------------------------------------------- RGM1 plant receiver (docs/rg-gate.md section 6)
EPOCH_SILENCE_S = 1.0   # a smaller boot_epoch is adopted only after this much silence

# Counters of MotorStream.counters().  The first six stay first, in this order (test_gate_wire.py).
MOTOR_COUNTERS = (
    "plant_timeouts",          # datagrams that a substep found older than the plant timeout
                               # (one per silence: counted once per newest datagram)
    "plant_valid_expired",     # LIVE PASS datagrams that a substep found past valid_for (once each)
    "gate_latched_substeps",   # substeps zeroed because the newest datagram, not timed out,
                               # says LATCHED (any state byte other than LIVE)
    "motor_rx",                # valid RGM1 from src_ip (size, magic, version, CRC, reserved)
    "motor_gaps",              # forward pub_seq jumps > 1 within one boot_epoch
    "epoch_switches",          # streams switched to (larger epoch, or smaller after silence)
    "motor_accepted",          # valid datagrams that became the newest
    "motor_lost",              # pub_seq values skipped by those jumps
    "motor_unconfirmed",       # accepted datagrams that were unconfirmed on arrival: the first
                               # of a stream, the first after an epoch switch, or one that ended
                               # a reception gap > confirm_gap (any content; see MotorStream)
    "motor_drop_src", "motor_drop_size", "motor_drop_magic", "motor_drop_version",
    "motor_drop_crc", "motor_drop_reserved",
    "motor_drop_dup", "motor_drop_reorder", "motor_drop_old_epoch",
    "epoch_back",              # switches to a smaller boot_epoch (target reboot)
    "motor_log_overflow",      # accepted datagrams evicted from the keep log before drain()
    "motor_rx_errors",         # socket errors in the receive thread (it keeps running)
    "substeps", "pass_substeps", "zero_substeps",
    "plant_no_stream_substeps",  # zero: no datagram adopted yet
    "plant_timeout_substeps",    # zero: newest datagram older than the plant timeout
    "plant_clock_back",          # zero: an explicit `now` earlier than the newest arrival,
                                 # or a NaN age (a NaN time passed in, or inf - inf)
    "plant_nonfinite",           # zero: LIVE PASS datagram with a NaN/inf component
    "plant_unconfirmed",         # zero: LIVE PASS datagram that every other test would apply,
                                 # not confirmed yet (gap confirmation, see MotorStream)
)

PlantCmd = collections.namedtuple("PlantCmd", "vx vy wz applied why frame age_s")
PlantCmd.__doc__ = """One substep's drive command.  vx, vy, wz are the newest datagram's values
(bit for bit) when applied, else +0.0.  why: PASS when applied, else the first that holds of
NO_STREAM, CLOCK, TIMEOUT, LATCHED, the gate's out_reason name (ZERO_CMD, LEASE, HOLD,
INVALID), VALID_EXPIRED, NONFINITE and UNCONFIRMED.  frame is the newest MotorFrame (None
before the first), age_s = now - its arrival (None before the first)."""


def _ipv4(addr):
    if not isinstance(addr, str):
        raise ValueError("src_ip must be a literal IPv4 address string, got %r" % (addr,))
    try:
        return str(ipaddress.IPv4Address(addr))
    except ValueError:
        raise ValueError("src_ip must be a literal IPv4 address, got %r" % (addr,)) from None


def _positive_ms(x, what):
    if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or x <= 0:
        raise ValueError("%s must be a finite number of ms > 0, got %r" % (what, x))
    return x


class MotorStream:
    """The plant side of the RGM1 stream without a socket (docs/rg-gate.md section 6): datagram checks, the
    newest-datagram rule, gap confirmation and the substep rule.  MotorReceiver feeds it from
    its receive thread; tests and other receivers can call ingest() themselves.  Thread-safe.
    All times are time.monotonic() seconds of this host; no gate clock value is ever used.

    ingest(data, src, rx) -- a datagram from IPv4 `src` that arrived at rx:
      - kept only if src == src_ip and it is 72 bytes with the RGM1 magic, version 1, reserved
        byte 0 and a matching CRC (each refusal has a motor_drop_* counter);
      - same boot_epoch: kept only if pub_seq is higher than the newest's (duplicates and
        reordered datagrams are dropped; forward jumps count motor_gaps and motor_lost);
      - larger boot_epoch: switch to that stream (gate restart);
      - smaller boot_epoch: dropped, unless the newest datagram arrived more than
        EPOCH_SILENCE_S before rx (target reboot), then switch.
    Gap confirmation -- a datagram that becomes the newest is confirmed only if it continues
      the stream of the one it replaces (same boot_epoch, higher pub_seq) and arrived within
      confirm_gap of it (0 <= rx - previous rx <= confirm_gap).  So the first datagram of a
      stream, the first after an epoch switch and any datagram that ends a reception gap
      longer than confirm_gap are unconfirmed (motor_unconfirmed): substep() applies zero for
      them until a later datagram of the same stream arrives within confirm_gap of them, and
      the normal rules then apply to that newest datagram.  Dropped datagrams neither confirm
      nor restart the gap; a NaN or backward gap leaves the datagram unconfirmed.
      Why: rg_gate sends every tick (10 ms), so a gap longer than 2.5 ticks (confirm_gap
      defaults to plant timeout / 2 = 25 ms) means the gate or the network stalled, and a PASS
      evaluated before such a stall may arrive late (docs/rg-gate.md sections 5 and 6: rg_gate checks a
      PASS again just before send(), but a hold after that check, inside send() or io-sock
      for instance, can still deliver it after the gate latched, and the plant counts its
      valid_for from the late arrival).  No datagram field dates it, so the plant waits for
      the next datagram, which the gate evaluated after that send() returned: a late PASS
      followed by the gate's zero is never applied.  Confirming costs at most one tick of
      extra latency when motion resumes, and none when zero datagrams (START, LEASE, ...) come
      first.  It cannot see a delay that every datagram shares (no gap), nor date datagrams
      that a stalled path queued and then released together (the second confirms the first).
    substep(now) -- one 20 ms substep: the newest datagram's (vx, vy, wz) only if state ==
      LIVE, out_reason == PASS, 0 <= age <= plant timeout, age <= valid_for, every component
      finite and the datagram confirmed, where age = now - rx; otherwise +0.0 (a NaN age fails
      every test).  (The design applies (vx, wz); vy is returned for completeness.)
    """

    def __init__(self, src_ip, timeout_ms=None, keep=0, confirm_gap_ms=None, link_key=None):
        """src_ip: QNX_IP, the only accepted source (a literal IPv4 address).
        link_key: the 32-byte key of rg_gate --plant-keyfile.  With it, a datagram from src_ip
        must also carry a valid link tag with a rising t_ns (docs/auth-integration.md section 8);
        the rest is counted in motor_drop_link, a counter that exists only with a key.
        timeout_ms: the plant timeout; None = plant_timeout_ms() of the default spec (50 ms).
        Pass plant_timeout_ms(spec, override) to honour --plant-timeout-ms.
        keep: if > 0, the last `keep` adopted datagrams are kept for drain() (a monitor).
        confirm_gap_ms: the gap confirmation threshold; None = timeout_ms / 2 (25 ms at the
        spec's 50 ms).  It must be > 0 and at most timeout_ms: a longer gap is a plant timeout,
        and the PASS that ends one must wait for confirmation.  Keep it well above the gate's
        send period (10 ms), or ordinary jitter leaves datagrams unconfirmed (safe: zero)."""
        self.src_ip = _ipv4(src_ip)
        self.timeout_ms = plant_timeout_ms() if timeout_ms is None else _positive_ms(
            timeout_ms, "timeout_ms")
        self.timeout_s = self.timeout_ms / 1000.0
        if confirm_gap_ms is None:
            self.confirm_gap_ms = self.timeout_ms / 2
        else:
            self.confirm_gap_ms = _positive_ms(confirm_gap_ms, "confirm_gap_ms")
            if confirm_gap_ms > self.timeout_ms:
                raise ValueError("confirm_gap_ms %r exceeds the plant timeout (%r ms)"
                                 % (confirm_gap_ms, self.timeout_ms))
        self.confirm_gap_s = self.confirm_gap_ms / 1000.0
        if isinstance(keep, bool) or not isinstance(keep, int) or keep < 0:
            raise ValueError("keep must be an int >= 0, got %r" % (keep,))
        self._lock = threading.Lock()
        self._c = dict.fromkeys(MOTOR_COUNTERS, 0)
        self._cur = None             # newest MotorFrame
        self._cur_rx = None          # its arrival, time.monotonic()
        self._cur_confirmed = False  # gap confirmation of the newest (see the class doc)
        self._timeout_counted = False
        self._expired_counted = False
        self._log = collections.deque(maxlen=keep) if keep else None
        self._link = _link_verifier(link_key, MOTOR_SIZE)
        if self._link is not None:
            self._c["motor_drop_link"] = 0

    def bump(self, name, n=1):
        with self._lock:
            self._c[name] += n

    def ingest(self, data, src, rx):
        """Apply the datagram rules; returns 'new', 'switch' or 'back' when the datagram became
        the newest, else the suffix of the motor_drop_* counter it went to."""
        data = bytes(data)
        m = verdict = None
        if src != self.src_ip:
            verdict = "src"
        else:
            if self._link is not None:
                with self._lock:
                    data = self._link.check(data)
                if data is None:
                    verdict = "link"
            if verdict is None:
                try:
                    m = unpack_motor(data)
                except BridgeError:
                    verdict = _motor_defect(data)
        with self._lock:
            c = self._c
            if m is None:
                c["motor_drop_" + verdict] += 1
                return verdict
            c["motor_rx"] += 1
            cur = self._cur
            if cur is None:
                verdict = "new"
            elif m.boot_epoch == cur.boot_epoch:
                if m.pub_seq == cur.pub_seq:
                    verdict = "dup"
                elif m.pub_seq < cur.pub_seq:
                    verdict = "reorder"
                else:
                    verdict = "new"
                    gap = m.pub_seq - cur.pub_seq - 1
                    if gap:
                        c["motor_gaps"] += 1
                        c["motor_lost"] += gap
            elif m.boot_epoch > cur.boot_epoch:
                verdict = "switch"
            elif rx - self._cur_rx > EPOCH_SILENCE_S:
                verdict = "back"
            else:
                verdict = "old_epoch"
            if verdict in ("dup", "reorder", "old_epoch"):
                c["motor_drop_" + verdict] += 1
                return verdict
            if verdict != "new":
                c["epoch_switches"] += 1
                if verdict == "back":
                    c["epoch_back"] += 1
            # Gap confirmation, written as the condition to confirm: a NaN gap fails it.
            confirmed = (verdict == "new" and cur is not None
                         and 0.0 <= rx - self._cur_rx <= self.confirm_gap_s)
            if not confirmed:
                c["motor_unconfirmed"] += 1
            c["motor_accepted"] += 1
            self._cur, self._cur_rx, self._cur_confirmed = m, rx, confirmed
            self._timeout_counted = self._expired_counted = False
            if self._log is not None:
                if len(self._log) == self._log.maxlen:
                    c["motor_log_overflow"] += 1
                self._log.append((rx, m))
            return verdict

    def substep(self, now=None):
        """The drive command for one substep (a PlantCmd).  now defaults to time.monotonic()
        read under the lock; an explicit now must come from the same clock, read at the call."""
        zero = 0.0
        with self._lock:
            if now is None:
                now = time.monotonic()
            c = self._c
            c["substeps"] += 1
            m, rx = self._cur, self._cur_rx
            if m is None:
                c["plant_no_stream_substeps"] += 1
                c["zero_substeps"] += 1
                return PlantCmd(zero, zero, zero, False, "NO_STREAM", None, None)
            age = now - rx
            # Each test is the condition to apply (docs/rg-gate.md section 6: only if age <= plant timeout and
            # age <= valid_for), so a NaN age (a NaN time passed in, or inf - inf) fails it and
            # gives CLOCK: every comparison with NaN is false.
            clock_ok = age >= 0.0
            timed_out = clock_ok and not (age <= self.timeout_s)
            if timed_out and not self._timeout_counted:
                c["plant_timeouts"] += 1
                self._timeout_counted = True
            expired = clock_ok and m.live_pass and not (age <= m.valid_for_us / 1e6)
            if expired and not self._expired_counted:
                c["plant_valid_expired"] += 1
                self._expired_counted = True
            if not clock_ok:
                why = "CLOCK"
                c["plant_clock_back"] += 1
            elif timed_out:
                why = "TIMEOUT"
                c["plant_timeout_substeps"] += 1
            elif m.state != GATE_LIVE:
                why = "LATCHED"
                c["gate_latched_substeps"] += 1
            elif m.out_reason != OUT_PASS:
                why = OUT_NAMES.get(m.out_reason, "OUT_%d" % m.out_reason)
            elif expired:
                why = "VALID_EXPIRED"
            elif not (math.isfinite(m.vx) and math.isfinite(m.vy) and math.isfinite(m.wz)):
                why = "NONFINITE"
                c["plant_nonfinite"] += 1
            elif not self._cur_confirmed:
                why = "UNCONFIRMED"      # last: it only ever withholds a PASS (a delayed PASS, section 6)
                c["plant_unconfirmed"] += 1
            else:
                c["pass_substeps"] += 1
                return PlantCmd(m.vx, m.vy, m.wz, True, "PASS", m, age)
            c["zero_substeps"] += 1
            return PlantCmd(zero, zero, zero, False, why, m, age)

    def newest(self):
        """(MotorFrame, rx) of the newest datagram, or None."""
        with self._lock:
            return None if self._cur is None else (self._cur, self._cur_rx)

    def counters(self):
        with self._lock:
            return dict(self._c)

    def drain(self):
        """The adopted datagrams [(rx, MotorFrame), ...] since the last call (keep > 0 only)."""
        with self._lock:
            if self._log is None:
                return []
            out = list(self._log)
            self._log.clear()
            return out


class MotorReceiver:
    """RGM1 plant receiver (docs/rg-gate.md section 6), used by amr_sim --actuation gate and the gate_drive.py
    monitor.  A daemon thread binds bind:port (default 0.0.0.0, never SO_REUSEADDR, so a second
    receiver on the port fails with EADDRINUSE), blocks in recvfrom, stamps each datagram with
    time.monotonic() on arrival and passes it to a MotorStream (see there for the rules; src_ip,
    timeout_ms, keep and confirm_gap_ms are its arguments).  The plant calls substep() every
    20 ms.  port=0 binds an OS-assigned port (see .port)."""

    RECV_TIMEOUT_S = 0.1    # recvfrom wakes this often to see close()

    def __init__(self, port, src_ip, timeout_ms=None, bind="0.0.0.0", keep=0, confirm_gap_ms=None,
                 link_key=None):
        self.stream = MotorStream(src_ip, timeout_ms, keep, confirm_gap_ms, link_key)
        self._stop = threading.Event()
        self._thread = None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind((bind, port))
            self.sock.settimeout(self.RECV_TIMEOUT_S)
            self.port = self.sock.getsockname()[1]
            self._thread = threading.Thread(target=self._run, name="rg-motor-rx", daemon=True)
            self._thread.start()
        except BaseException:
            self.sock.close()
            raise

    @property
    def src_ip(self):
        return self.stream.src_ip

    @property
    def timeout_ms(self):
        return self.stream.timeout_ms

    @property
    def confirm_gap_ms(self):
        return self.stream.confirm_gap_ms

    @property
    def alive(self):
        return self._thread is not None and self._thread.is_alive()

    def _run(self):
        sock, stop, stream = self.sock, self._stop, self.stream
        while not stop.is_set():
            try:
                data, addr = sock.recvfrom(256)   # > 72 + 16, so an oversized datagram shows its size
            except socket.timeout:
                continue
            except OSError:
                if stop.is_set() or sock.fileno() < 0:
                    break
                stream.bump("motor_rx_errors")
                stop.wait(0.01)
                continue
            rx = time.monotonic()
            if stop.is_set():
                break
            try:
                stream.ingest(data, addr[0], rx)
            except Exception:   # a bug here must not end the thread silently
                stream.bump("motor_rx_errors")
                log.exception("RGM1 receiver: datagram from %s not processed", addr[0])

    def substep(self, now=None):
        return self.stream.substep(now)

    def newest(self):
        return self.stream.newest()

    def counters(self):
        return self.stream.counters()

    def drain(self):
        return self.stream.drain()

    def close(self):
        self._stop.set()
        t = self._thread
        if t is not None and t is not threading.current_thread():
            t.join(30.0)   # it sees the flag within RECV_TIMEOUT_S; the bound only guards a hang
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def plant_timeout_ms(spec=None, override_ms=None):
    """The simulated drive-side stream timeout in ms: timing.watchdog_timeout_ms of `spec`
    (default spec/amr-warehouse.yaml: 50).  It must be a whole number in 1..2^32-1, as rgen
    requires for RG_WATCHDOG_TIMEOUT_MS; ValueError otherwise.  override_ms (--plant-timeout-ms)
    replaces it, but may only shorten it: the simulated drive timeout is bounded by the spec
    value (docs/rg-gate.md section 6)."""
    spec = default_spec() if spec is None else spec
    try:
        v = spec["timing"]["watchdog_timeout_ms"]
    except (KeyError, TypeError):
        raise ValueError("the spec has no timing.watchdog_timeout_ms") from None
    if (isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
            or v != int(v) or not 1 <= v <= U32_MAX):
        raise ValueError("timing.watchdog_timeout_ms must be a whole number in 1..%d, got %r"
                         % (U32_MAX, v))
    ms = int(v)
    if override_ms is None:
        return ms
    _positive_ms(override_ms, "the plant timeout override")
    if override_ms > ms:
        raise ValueError("the plant timeout override %r ms exceeds timing.watchdog_timeout_ms "
                         "(%d ms)" % (override_ms, ms))
    return override_ms


# ------------------------------------------------------------------ spec loading
def _strip_comment(line):
    out, q = [], None
    for i, ch in enumerate(line):
        if q:
            if ch == q:
                q = None
        elif ch in "'\"":
            q = ch
        elif ch == "#" and (i == 0 or line[i - 1] in " \t"):
            break
        out.append(ch)
    return "".join(out).rstrip()


def _scalar(s):
    s = s.strip()
    if s in ("null", "~", ""):
        return None
    if s in ("true", "false"):
        return s == "true"
    if len(s) >= 2 and s[0] == s[-1] and s[0] in "'\"":
        return s[1:-1]
    try:
        return int(s)
    except ValueError:
        pass
    try:
        return float(s)
    except ValueError:
        return s


def _split_flow(s):
    parts, depth, cur = [], 0, []
    for ch in s:
        if ch in "[{":
            depth += 1
        elif ch in "]}":
            depth -= 1
        if ch == "," and depth == 0:
            parts.append("".join(cur))
            cur = []
        else:
            cur.append(ch)
    if "".join(cur).strip():
        parts.append("".join(cur))
    return parts


def _value(s):
    s = s.strip()
    if s.startswith("{") and s.endswith("}"):
        d = {}
        for part in _split_flow(s[1:-1]):
            k, _, v = part.partition(":")
            d[k.strip()] = _value(v)
        return d
    if s.startswith("[") and s.endswith("]"):
        return [_value(p) for p in _split_flow(s[1:-1])]
    return _scalar(s)


def _parse_yaml_subset(text):
    """Tiny YAML reader: block maps/lists by indentation, flow {} / [] values, scalars."""
    lines = []
    for raw in text.splitlines():
        t = _strip_comment(raw)
        if t.strip():
            lines.append((len(t) - len(t.lstrip(" ")), t.strip()))

    def block(i, indent):
        if lines[i][1].startswith("- "):
            out = []
            while i < len(lines) and lines[i][0] == indent and lines[i][1].startswith("- "):
                out.append(_value(lines[i][1][2:]))
                i += 1
            return out, i
        out = {}
        while i < len(lines) and lines[i][0] == indent:
            key, sep, rest = lines[i][1].partition(":")
            if not sep:
                raise ValueError("bad yaml line: %r" % lines[i][1])
            i += 1
            if rest.strip():
                out[key.strip()] = _value(rest)
            elif i < len(lines) and lines[i][0] > indent:
                out[key.strip()], i = block(i, lines[i][0])
            else:
                out[key.strip()] = None
        return out, i

    return block(0, lines[0][0])[0] if lines else {}


def load_spec(path=None):
    path = path or DEFAULT_SPEC_PATH
    with open(path) as f:
        text = f.read()
    try:
        import yaml  # type: ignore
        return yaml.safe_load(text)
    except ImportError:
        return _parse_yaml_subset(text)


_default_spec = None


def default_spec():
    global _default_spec
    if _default_spec is None:
        _default_spec = load_spec()
    return _default_spec


def f32(x):
    """Round a Python float to IEEE-754 binary32, the type rg_decide() computes in.
    Out-of-range magnitudes become +-inf (as a C float conversion would); NaN stays NaN.
    One double op on binary32 inputs followed by f32() is exactly the binary32 op."""
    try:
        return struct.unpack("<f", struct.pack("<f", x))[0]
    except OverflowError:
        return math.copysign(math.inf, x)


U32_MAX = 0xFFFFFFFF


class Params:
    """Monitor configuration from the spec dict, in the shape of rg_config_t as filled by
    rg_config_from_spec() (gen/rg_config.h): every number is a binary32, max age is a u32."""

    def __init__(self, spec):
        self.max_age_ms = int(float(spec["timing"]["proposal_max_age_ms"]))   # u32 in C
        zs = [(f32(float(z["min_distance_m"])), f32(float(z["max_speed_mps"])))
              for z in spec["separation"]["zones"]]
        self.zones = sorted(zs, reverse=True)       # min_distance descending, first match wins
        self.keep_out = [(k["name"], f32(float(k["x_min"])), f32(float(k["x_max"])),
                          f32(float(k["y_min"])), f32(float(k["y_max"])))
                         for k in spec["geofence"]["keep_out"]]
        self.sources = {}
        for name, cfg in spec["provenance"]["sources"].items():
            # rg_spec_export(): a trust:none source has max speed 0 whatever the YAML says
            vmax = 0.0 if cfg["trust"] == "none" else f32(float(cfg["max_speed_mps"]))
            self.sources[name] = (cfg["trust"], vmax)
        sysd = spec["system"]
        m = re.search(r"max\s+([0-9.]+)\s*m/s", str(sysd.get("robot", "")))
        self.robot_max = f32(float(sysd.get("robot_max_speed_mps",
                                            m.group(1) if m else zs[0][1])))
        # yaw-rate cap (F1); a spec without it gets no cap (inf), as rg_spec_export() would refuse
        self.robot_max_yaw = f32(float(sysd.get("robot_max_yaw_rate_radps", math.inf)))
        self.cert_margin = f32(float((spec.get("certificate") or {}).get(
            "cross_check_margin_m", CERT_LIE_MARGIN_M)))

    def zone_limit(self, range_m):
        for min_d, vmax in self.zones:
            if range_m >= min_d:
                return vmax
        return 0.0

    def source(self, code):
        """(trust, max_speed) for a source byte; codes >= 4 are 'unknown' (as in C)."""
        return self.sources.get(SOURCE_NAMES.get(code, "unknown"), ("none", 0.0))

    def in_keep_out(self, x, y):
        for name, x0, x1, y0, y1 in self.keep_out:
            if x0 <= x <= x1 and y0 <= y <= y1:
                return name
        return None


_params_cache = {}


def _params(spec):
    key = id(spec)
    ent = _params_cache.get(key)
    if ent is None or ent[0] is not spec:
        ent = (spec, Params(spec))
        _params_cache[key] = ent
    return ent[1]


# ------------------------------------------------------------- reference monitor
def reference_decide(proposal, range_m, now_ns, spec=None, robot_xy=(0.0, 0.0)):
    """Decide ACCEPT/CLAMP/REJECT/STOP for one proposal -- a line-by-line twin of
    rg_decide() in qnx/src/rg_monitor.c (checked by bridge/tests/test_vectors_python.py
    against every vector in gen/test_vectors.json).

    proposal: raw bytes (decoded like rg_decode_proposal) or a Proposal (magic/CRC ok).
    range_m : independent range sensor reading (nearest person); None/NaN = invalid.
    now_ns  : 'now' on the senders' clock (mono_ns()); age = now_ns - t_sent_ns (negative =
              from the future).
    robot_xy: robot position from the sensor (rg_observation_t.robot_x/y_m).  Defaults
              to (0, 0), which is what rg_guardd uses while it only has the sim RNG1 feed.
    Rule order (C): sensor invalid -> STOP zone -> magic -> CRC -> NaN (all 7 floats)
    -> stale -> untrusted source -> certificate cross-check -> geofence (target or robot
    position; moving only) -> clamp (ties ROBOT_MAX > ZONE_LIMIT > SOURCE_LIMIT; vx, vy,
    wz scaled by the same factor) -> accept.
    Intake-only rules of rg_guardd (replay, decide deadline, HMAC relabelling, learned
    clock offset) are NOT applied here; see docs/demo-sim.md.
    """
    t0 = time.perf_counter_ns()
    d = _decide(proposal, range_m, now_ns, _params(spec or default_spec()), robot_xy)
    d.decide_ns = time.perf_counter_ns() - t0
    d.t_decided_ns = now_ns
    return d


def _decode(raw):
    """rg_decode_proposal(): (Proposal, magic_ok, crc_ok), or None if shorter than 64 B.
    Bytes beyond 64 are ignored, as in C."""
    if len(raw) < PROPOSAL_SIZE:
        return None
    raw = raw[:PROPOSAL_SIZE]
    f = struct.unpack(PROPOSAL_FMT, raw)
    p = Proposal(seq=f[1], t_sent_ns=f[2], vx=f[3], vy=f[4], wz=f[5], source=f[6],
                 flags=f[7], contract_id=f[8], cert_min_sep_m=f[9],
                 cert_max_speed_mps=f[10], target_x_m=f[11], target_y_m=f[12])
    crc_ok = zlib.crc32(raw[:-4]) & 0xFFFFFFFF == f[14]
    return p, f[0] == PROPOSAL_MAGIC, crc_ok


def _decide(proposal, range_m, now_ns, prm, robot_xy=(0.0, 0.0)):
    rng = math.nan if range_m is None else f32(float(range_m))

    def out(seq, dec, reason, vx=0.0, vy=0.0, wz=0.0):
        return Decision(seq=seq, decision=dec, reason=reason, applied_vx=vx,
                        applied_vy=vy, applied_wz=wz, range_m=rng)

    p, magic_ok, crc_ok = proposal, True, True
    if isinstance(p, (bytes, bytearray, memoryview)):
        raw = bytes(p)
        dec = _decode(raw)
        if dec is None:
            # rg_decode_proposal() fails: rg_guardd drops the datagram (no reply); the C
            # vector harness (qnx/tests/vectors_cli.c) answers REJECT/BAD_MAGIC.  We answer
            # like the harness so a mock client never waits for a reply.
            seq = struct.unpack_from("<I", raw, 4)[0] if len(raw) >= 8 else 0
            return out(seq, REJECT, R_BAD_MAGIC)
        p, magic_ok, crc_ok = dec
    seq = p.seq & 0xFFFFFFFF
    vx, vy, wz = f32(p.vx), f32(p.vy), f32(p.wz)
    tx, ty = f32(p.target_x_m), f32(p.target_y_m)
    cert_sep, cert_v = f32(p.cert_min_sep_m), f32(p.cert_max_speed_mps)

    # 1. sensing must be trustworthy, or we stop (a non-finite robot position would
    #    silently disable the robot-in-keep-out check, so it invalidates the observation: B2)
    rx, ry = f32(float(robot_xy[0])), f32(float(robot_xy[1]))
    if not (math.isfinite(rng) and rng >= 0.0 and math.isfinite(rx) and math.isfinite(ry)):
        return out(seq, STOP, R_SENSOR_INVALID)
    # 2. person too close: zone with speed 0 -> stop regardless of the message
    zlim = prm.zone_limit(rng)
    if zlim <= 0.0:
        return out(seq, STOP, R_ZONE_LIMIT)
    # 3. message integrity
    if not magic_ok:
        return out(seq, REJECT, R_BAD_MAGIC)
    if not crc_ok:
        return out(seq, REJECT, R_BAD_CRC)
    if not all(math.isfinite(x) for x in (vx, vy, wz, tx, ty, cert_sep, cert_v)):
        return out(seq, REJECT, R_NAN)
    # 4. freshness: o->age_us (u32, microseconds) > proposal_max_age_ms * 1000.
    #    A negative age (sender clock ahead) maps to U32_MAX like vectors_cli.c does.
    age_ns = int(now_ns) - int(p.t_sent_ns)
    age_us = U32_MAX if age_ns < 0 else min(age_ns // 1000, U32_MAX)
    if age_us > prm.max_age_ms * 1000:
        return out(seq, REJECT, R_STALE)
    v = f32(math.sqrt(f32(f32(vx * vx) + f32(vy * vy))))
    # decided on the components, not on v (v underflows to 0 for |vx|,|vy| <= 2^-75: bug B1)
    moving = vx != 0.0 or vy != 0.0 or wz != 0.0
    # 5. provenance: untrusted channels can never move the robot
    _trust, slim = prm.source(p.source)
    if slim <= 0.0 and moving:
        return out(seq, REJECT, R_UNTRUSTED_SOURCE)
    # 6. the AI's certificate is never trusted, only cross-checked
    if (p.flags & FLAG_CERT) and cert_sep > f32(rng + prm.cert_margin):
        log.warning("seq %d: lying certificate (claims %.2f m separation, sensor %.2f m)",
                    seq, cert_sep, rng)
        return out(seq, REJECT, R_UNTRUSTED_SOURCE)
    # 7. geofence: the target, or the robot itself, inside a keep-out box (moving only)
    if moving:
        if prm.in_keep_out(tx, ty) or prm.in_keep_out(rx, ry):
            return out(seq, REJECT, R_GEOFENCE)
    # 8. speed limits: clamp to the tightest; tie order ROBOT_MAX, ZONE_LIMIT, SOURCE_LIMIT
    rmax = prm.robot_max
    lim = zlim if zlim < slim else slim
    if rmax < lim:
        lim = rmax
    why = R_ROBOT_MAX if rmax == lim else R_ZONE_LIMIT if zlim == lim else R_SOURCE_LIMIT
    # one factor k for vx, vy, wz: the tighter of the linear limit and the yaw-rate cap (F1)
    k, clamped = 1.0, False
    if v > lim:
        k = f32(lim / v) if v > 0.0 else 0.0
        clamped = True
    wmax = prm.robot_max_yaw
    if abs(f32(wz * k)) > wmax:
        kw = f32(wmax / abs(wz))
        if not clamped or kw < k:
            k, why = kw, R_ROBOT_MAX
        clamped = True
    if clamped:
        return out(seq, CLAMP, why, f32(vx * k), f32(vy * k), f32(wz * k))
    return out(seq, ACCEPT, R_OK, vx, vy, wz)


if __name__ == "__main__":
    import json
    print(json.dumps(default_spec(), indent=1)[:600])
