"""Authenticated range-sensor datagrams for rg_guardd --sensor-keyfile ('RNS1', 40 bytes).

  0 magic 'RNS1' | 4 u32 seq (must increase) | 8 u64 t_ns | 16 f32 range_m | 20 f32 robot_x_m
  24 f32 robot_y_m | 28 u32 reserved (0) | 32 tag[8] = HMAC-SHA256(key, bytes 0..31)[:8]

The key belongs to the SENSOR side only (on real hardware the sensor is wired to the QNX
side). The AI host must never hold it: then it cannot overwrite the range it is judged
against (tools/attack_range_spoof.py). qnx/config/demo-sensor-key.txt is a DEMO key.
"""
import hashlib
import hmac
import struct

RNS1_SIZE = 40
RNS1_MAGIC = b"RNS1"


def load_sensor_key(path):
    """First line of the key file: 64 hex characters (32 bytes)."""
    with open(path) as f:
        key = bytes.fromhex(f.readline().strip())
    if len(key) != 32:
        raise ValueError("sensor key must be 32 bytes (64 hex characters)")
    return key


def pack_sensor_auth(seq, t_ns, range_m, robot_x_m, robot_y_m, key):
    body = RNS1_MAGIC + struct.pack("<IQfffI", seq & 0xFFFFFFFF, t_ns, range_m, robot_x_m, robot_y_m, 0)
    return body + hmac.new(key, body, hashlib.sha256).digest()[:8]


def verify_sensor_auth(pkt, key):
    """(seq, range_m, x, y) if the tag is valid, else None (the guard's check, for tests)."""
    if len(pkt) != RNS1_SIZE or pkt[:4] != RNS1_MAGIC:
        return None
    if not hmac.compare_digest(hmac.new(key, pkt[:32], hashlib.sha256).digest()[:8], pkt[32:40]):
        return None
    seq, _t, r, x, y, _z = struct.unpack("<IQfffI", pkt[4:32])
    return seq, r, x, y
