"""rg_gate wire codecs (RGC1, RGM1) and the RGM1 plant receiver (docs/rg-gate.md sections 3, 5 and 6).

Run:  python3 -m unittest discover -s bridge/tests -v      (from the repo root)

- Golden bytes are the hex constants of qnx/tests/gate_test.c (S11, produced by the C encoder);
  a test re-reads that file so the two copies cannot drift apart.
- CrossLanguageTests builds the C codecs of qnx/src/rg_gate_core.c (when a C compiler is on
  PATH) and checks them against pack_cmd/pack_motor on frames whose fields all differ.
- The datagram, gap confirmation and substep rules are tested on MotorStream with synthetic
  arrival times and `now` values, so no assertion depends on how fast or loaded this machine
  is.  A lone datagram is never applied (it starts a stream), so the substep tests that want a
  PASS applied let a zero datagram of the same stream arrive just before it.
- Socket tests use only 127.0.0.1 and OS-assigned ports. They wait for counters with a
  generous deadline (a hang guard, never a timing assertion).
"""
import dataclasses
import errno
import math
import os
import random
import re
import select
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..", "..")
sys.path.insert(0, os.path.join(HERE, ".."))
import rg_bridge as rg  # noqa: E402

# qnx/tests/gate_test.c GOLD_RGC1 / GOLD_RGM1, copied exactly
GOLD_RGC1 = ("524743310100110015cd5b0700000000005039278c040000805f3e248c04000000c9a5238c040000"
             "92100000010601000000003f00000080000080be0000e03f102700004830b555030000007f70f271")
GOLD_RGM1 = ("52474d31010001000002110041e201004d000000e11000000000003f00000080000080bea8610000"
             "15cd5b07921000000000e03f010003000300000001000000050000005041e291")

F32_MAX = struct.unpack("<f", b"\xff\xff\x7f\x7f")[0]
F32_TINY = struct.unpack("<f", b"\x01\x00\x00\x00")[0]      # smallest subnormal
F32_SUBN = struct.unpack("<f", b"\xff\xff\x7f\x00")[0]      # largest subnormal
INF, NAN = float("inf"), float("nan")
SRC = "10.11.12.13"          # QNX_IP of the MotorStream rule tests
WAIT_S = 10.0                # socket tests: deadline for a datagram to be processed


def fbits(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


def crc_bitwise(data):
    """CRC-32 (zlib: reflected 0xEDB88320, init and final xor 0xFFFFFFFF), bit by bit."""
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xEDB88320 if crc & 1 else crc >> 1
    return crc ^ 0xFFFFFFFF


def reseal(raw):
    raw = bytes(raw)
    return raw[:-4] + struct.pack("<I", zlib.crc32(raw[:-4]) & 0xFFFFFFFF)


def patched(raw, off, fmt, value):
    b = bytearray(raw)
    struct.pack_into(fmt, b, off, value)
    return reseal(b)


def gold_cmd():
    return rg.CmdFrame(flags=rg.GATE_F_HELD | rg.GATE_F_RANGE_CAPPED, cycle=123456789,
                       t_cycle_ns=5000000000000, t_decided_ns=4999950000000,
                       t_prop_ns=4999940000000, dec_seq=4242, decision=1, reason=6, range_age=1,
                       vx=0.5, vy=-0.0, wz=-0.25, range_m=1.75, period_us=10000,
                       spec_tag=0x55b53048, ctl_misses=3)


def gold_motor():
    return rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS, latch_reason=rg.LATCH_NONE,
                         fresh=2, frame_flags=rg.GATE_F_HELD | rg.GATE_F_RANGE_CAPPED,
                         boot_epoch=123457, pub_seq=77, gate_tick=4321, vx=0.5, vy=-0.0,
                         wz=-0.25, valid_for_us=25000, frame_cycle=123456789, dec_seq=4242,
                         range_m=1.75, range_age=1, writer_epoch=3, guard_misses=3,
                         ticks_since_frame=1, pub_kind=rg.PUB_TICK, latches=5)


def distinct_motor():
    """An RGM1 frame whose fields are all non-zero and all differ from the other fields of the
    same width, so swapping any two of them changes the bytes.  The golden frame cannot show
    such a swap: out_reason, latch_reason and pub_kind are all 0 in it, and range_age and
    ticks_since_frame are both 1."""
    return rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_HOLD, latch_reason=rg.LATCH_TAKEOVER,
                         fresh=3, frame_flags=rg.GATE_F_HELD | rg.GATE_F_ZONE_ZERO,
                         boot_epoch=0x2B3C4D5F, pub_seq=4097, gate_tick=0xABCDEF, vx=-0.125,
                         vy=2.5, wz=0.375, valid_for_us=18000, frame_cycle=0xC0FFEE,
                         dec_seq=0xBEEF, range_m=-1.0, range_age=0xFFFF, writer_epoch=0x0102,
                         guard_misses=42, ticks_since_frame=7, pub_kind=rg.PUB_FINAL, latches=9)


def random_f32(rnd):
    while True:   # any finite binary32 pattern (NaN payloads are not portable in struct)
        b = rnd.getrandbits(32)
        if (b >> 23) & 0xFF != 0xFF:
            return struct.unpack("<f", struct.pack("<I", b))[0]


def random_cmd(rnd):
    """An RGC1 frame with every field random over its width (flag bits 7..15 clear)."""
    u, f32 = rnd.getrandbits, lambda: random_f32(rnd)
    return rg.CmdFrame(flags=u(7), cycle=u(64), t_cycle_ns=u(64), t_decided_ns=u(64),
                       t_prop_ns=u(64), dec_seq=u(32), decision=u(8), reason=u(8),
                       range_age=u(16), vx=f32(), vy=f32(), wz=f32(), range_m=f32(),
                       period_us=u(32), spec_tag=u(32), ctl_misses=u(32))


def random_motor(rnd):
    """An RGM1 frame with every field random over its width."""
    u, f32 = rnd.getrandbits, lambda: random_f32(rnd)
    return rg.MotorFrame(state=u(8), out_reason=u(8), latch_reason=u(8), fresh=u(8),
                         frame_flags=u(16), boot_epoch=u(32), pub_seq=u(32), gate_tick=u(32),
                         vx=f32(), vy=f32(), wz=f32(), valid_for_us=u(32), frame_cycle=u(32),
                         dec_seq=u(32), range_m=f32(), range_age=u(16), writer_epoch=u(16),
                         guard_misses=u(32), ticks_since_frame=u(16), pub_kind=u(8),
                         latches=u(32))


def live(seq=1, epoch=1001, vx=0.5, vy=0.0, wz=0.25, valid_for_us=25000, **kw):
    """A LIVE PASS datagram, as rg_gate sends while it passes a command."""
    return rg.pack_motor(rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS,
                                       latch_reason=rg.LATCH_NONE, boot_epoch=epoch, pub_seq=seq,
                                       vx=vx, vy=vy, wz=wz, valid_for_us=valid_for_us, **kw))


def latched(seq=1, epoch=1001, reason=rg.LATCH_START, **kw):
    return rg.pack_motor(rg.MotorFrame(state=rg.GATE_LATCHED, out_reason=rg.OUT_LATCHED,
                                       latch_reason=reason, boot_epoch=epoch, pub_seq=seq, **kw))


def wait_for(cond, timeout=WAIT_S):
    deadline = time.monotonic() + timeout
    while not cond():
        if time.monotonic() > deadline:
            return cond()
        time.sleep(0.005)
    return True


class FrameAsserts:
    def assertSameFrame(self, a, b):
        """Field by field; floats by their binary32 bits (so -0.0 != +0.0)."""
        self.assertIs(type(a), type(b))
        for fld in dataclasses.fields(a):
            x, y = getattr(a, fld.name), getattr(b, fld.name)
            if isinstance(fld.default, float):
                self.assertEqual(fbits(x), fbits(y), fld.name)
            else:
                self.assertEqual(x, y, fld.name)


# ------------------------------------------------------------------------- codecs
class LayoutTests(unittest.TestCase):
    def test_formats_sizes_and_constants(self):
        self.assertEqual(rg.CMD_FMT, "<IHHQQQQIBBHffffIIII")
        self.assertEqual(rg.MOTOR_FMT, "<IHBBBBHIIIfffIIIfHHIHBBII")
        self.assertEqual((rg.CMD_SIZE, rg.MOTOR_SIZE), (80, 72))
        self.assertEqual(rg.PORT_MOTOR, 47804)
        self.assertEqual(struct.pack("<I", rg.CMD_MAGIC), b"RGC1")
        self.assertEqual(struct.pack("<I", rg.MOTOR_MAGIC), b"RGM1")
        self.assertEqual((rg.CMD_VERSION, rg.MOTOR_VERSION), (1, 1))

    def test_offsets_of_the_design_tables(self):
        # docs/rg-gate.md sections 3 and 5: offsets of a few fields, read back from packed frames
        raw = rg.pack_cmd(rg.CmdFrame(flags=0x41, cycle=7, dec_seq=9, range_age=0x1234,
                                      period_us=10000, spec_tag=0xABCD1234, ctl_misses=5))
        self.assertEqual(struct.unpack_from("<HHQ", raw, 4), (1, 0x41, 7))
        self.assertEqual(struct.unpack_from("<I", raw, 40)[0], 9)
        self.assertEqual(struct.unpack_from("<BBH", raw, 44), (0xFF, 0xFF, 0x1234))
        self.assertEqual(struct.unpack_from("<III", raw, 64), (10000, 0xABCD1234, 5))
        raw = rg.pack_motor(rg.MotorFrame(state=1, out_reason=4, latch_reason=11, fresh=2,
                                          frame_flags=0x22, boot_epoch=0x10001, pub_seq=3,
                                          valid_for_us=999, ticks_since_frame=7,
                                          pub_kind=rg.PUB_URGENT, latches=12))
        self.assertEqual(struct.unpack_from("<HBBBBHII", raw, 4), (1, 1, 4, 11, 2, 0x22, 0x10001, 3))
        self.assertEqual(struct.unpack_from("<I", raw, 36)[0], 999)
        self.assertEqual(struct.unpack_from("<HBBI", raw, 60), (7, rg.PUB_URGENT, 0, 12))

    def test_values_match_the_c_header(self):
        path = os.path.join(ROOT, "qnx", "src", "rg_gate_core.h")
        if not os.path.exists(path):
            self.skipTest("qnx/src/rg_gate_core.h not found")
        with open(path) as f:
            h = f.read()
        defs = {k: int(v, 0) for k, v in re.findall(r"#define\s+(RG_GATE_\w+)\s+(0x[0-9A-Fa-f]+|\d+)u?\b", h)}
        self.assertEqual(defs["RG_GATE_CMD_MAGIC"], rg.CMD_MAGIC)
        self.assertEqual(defs["RG_GATE_CMD_VERSION"], rg.CMD_VERSION)
        self.assertEqual(defs["RG_GATE_CMD_LEN"], rg.CMD_SIZE)
        self.assertEqual(defs["RG_GATE_MOTOR_MAGIC"], rg.MOTOR_MAGIC)
        self.assertEqual(defs["RG_GATE_MOTOR_VERSION"], rg.MOTOR_VERSION)
        self.assertEqual(defs["RG_GATE_MOTOR_LEN"], rg.MOTOR_SIZE)
        for name in ("HELD", "NO_DECISION", "HOLD_FAILED", "SENSOR_ZERO", "RANGE_CAPPED",
                     "ZONE_ZERO", "FINAL", "RESERVED"):
            self.assertEqual(defs["RG_GATE_F_" + name], getattr(rg, "GATE_F_" + name), name)
        def enum(prefix):   # name -> value of the RG_GATE_<prefix>_* enumerators
            return {k: int(v) for k, v in re.findall(r"\bRG_GATE_%s_([A-Z_]+)\s*=\s*(\d+)" % prefix, h)}
        latch = enum("LATCH")
        latch.pop("N")
        self.assertEqual({v: k for k, v in latch.items()}, rg.LATCH_NAMES)
        self.assertEqual({v: k for k, v in enum("OUT").items()}, rg.OUT_NAMES)
        self.assertEqual({v: k for k, v in enum("PUB").items()}, rg.PUB_KIND_NAMES)
        states = dict(re.findall(r"\bRG_GATE_(LATCHED|LIVE)\s*=\s*(\d+)", h))
        self.assertEqual({int(v): k for k, v in states.items()}, rg.GATE_STATE_NAMES)


class GoldenTests(unittest.TestCase, FrameAsserts):
    def test_golden_hex_is_the_c_test_constant(self):
        path = os.path.join(ROOT, "qnx", "tests", "gate_test.c")
        if not os.path.exists(path):
            self.skipTest("qnx/tests/gate_test.c not found")
        with open(path) as f:
            src = f.read()
        for name, ours in (("GOLD_RGC1", GOLD_RGC1), ("GOLD_RGM1", GOLD_RGM1)):
            m = re.search(r"%s\[\]\s*=\s*((?:\s*\"[0-9a-f]*\")+)\s*;" % name, src)
            self.assertIsNotNone(m, name)
            self.assertEqual("".join(re.findall(r"\"([0-9a-f]*)\"", m.group(1))), ours, name)

    def test_rgc1_golden_bytes(self):
        gold = bytes.fromhex(GOLD_RGC1)
        self.assertEqual(rg.pack_cmd(gold_cmd()), gold)
        self.assertSameFrame(rg.unpack_cmd(gold), gold_cmd())
        self.assertEqual(rg.pack_cmd(rg.unpack_cmd(gold)), gold)
        self.assertEqual(fbits(rg.unpack_cmd(gold).vy), 0x80000000)        # -0.0 kept
        self.assertEqual(struct.unpack_from("<I", gold, 76)[0], crc_bitwise(gold[:76]))

    def test_rgm1_golden_bytes(self):
        gold = bytes.fromhex(GOLD_RGM1)
        self.assertEqual(rg.pack_motor(gold_motor()), gold)
        self.assertSameFrame(rg.unpack_motor(gold), gold_motor())
        self.assertEqual(rg.pack_motor(rg.unpack_motor(gold)), gold)
        self.assertEqual(gold[63], 0)
        self.assertEqual(struct.unpack_from("<I", gold, 68)[0], crc_bitwise(gold[:68]))
        m = rg.unpack_motor(gold)
        self.assertTrue(m.live_pass)
        self.assertEqual((m.state_name, m.out_name, m.latch_name), ("LIVE", "PASS", "NONE"))

    def test_crc_check_value(self):
        self.assertEqual(crc_bitwise(b"123456789"), 0xCBF43926)
        self.assertEqual(zlib.crc32(b"123456789"), 0xCBF43926)
        rnd = random.Random(7)
        for n in (0, 1, 68, 76, 200):
            data = bytes(rnd.getrandbits(8) for _ in range(n))
            self.assertEqual(zlib.crc32(data) & 0xFFFFFFFF, crc_bitwise(data))


class RoundTripTests(unittest.TestCase, FrameAsserts):
    def test_extremes(self):
        U64, U32, U16, U8 = 2**64 - 1, 2**32 - 1, 2**16 - 1, 255
        c = rg.CmdFrame(flags=0x7F, cycle=U64, t_cycle_ns=U64, t_decided_ns=U64 - 1,
                        t_prop_ns=1, dec_seq=U32, decision=U8, reason=0, range_age=U16,
                        vx=-0.0, vy=F32_TINY, wz=-F32_MAX, range_m=INF, period_us=U32,
                        spec_tag=U32, ctl_misses=U32)
        self.assertSameFrame(rg.unpack_cmd(rg.pack_cmd(c)), c)
        m = rg.MotorFrame(state=U8, out_reason=U8, latch_reason=U8, fresh=U8, frame_flags=U16,
                          boot_epoch=U32, pub_seq=U32, gate_tick=U32, vx=F32_SUBN, vy=-INF,
                          wz=F32_MAX, valid_for_us=U32, frame_cycle=U32, dec_seq=U32,
                          range_m=-0.0, range_age=U16, writer_epoch=U16, guard_misses=U32,
                          ticks_since_frame=U16, pub_kind=U8, latches=U32)
        self.assertSameFrame(rg.unpack_motor(rg.pack_motor(m)), m)
        self.assertSameFrame(rg.unpack_cmd(rg.pack_cmd(rg.CmdFrame())), rg.CmdFrame())
        self.assertSameFrame(rg.unpack_motor(rg.pack_motor(rg.MotorFrame())), rg.MotorFrame())

    def test_random_frames(self):
        rnd = random.Random(20261130)
        for _ in range(300):
            c = random_cmd(rnd)
            raw = rg.pack_cmd(c)
            self.assertEqual(len(raw), 80)
            self.assertSameFrame(rg.unpack_cmd(raw), c)
            self.assertEqual(rg.pack_cmd(rg.unpack_cmd(raw)), raw)
            m = random_motor(rnd)
            raw = rg.pack_motor(m)
            self.assertEqual(len(raw), 72)
            self.assertSameFrame(rg.unpack_motor(raw), m)
            self.assertEqual(rg.pack_motor(rg.unpack_motor(raw)), raw)

    def test_decode_does_not_judge_values(self):
        # finiteness and caps are rg_gate's checks (RGC1) and the plant rule's (RGM1)
        self.assertTrue(math.isnan(rg.unpack_cmd(rg.pack_cmd(rg.CmdFrame(vx=NAN))).vx))
        self.assertTrue(math.isnan(rg.unpack_motor(rg.pack_motor(rg.MotorFrame(wz=NAN))).wz))

    def test_out_of_range_fields_are_not_masked(self):
        for bad in (dict(cycle=2**64), dict(dec_seq=-1), dict(flags=0x10000), dict(decision=256)):
            with self.assertRaises(struct.error):
                rg.pack_cmd(rg.CmdFrame(**bad))
        for bad in (dict(pub_seq=2**32), dict(frame_cycle=2**32), dict(state=-1)):
            with self.assertRaises(struct.error):
                rg.pack_motor(rg.MotorFrame(**bad))


class RefusalTests(unittest.TestCase):
    def test_sizes(self):
        for gold, unpack in ((bytes.fromhex(GOLD_RGC1), rg.unpack_cmd),
                             (bytes.fromhex(GOLD_RGM1), rg.unpack_motor)):
            n = len(gold)
            for raw in (b"", gold[:1], gold[:4], gold[:n - 1], gold + b"\0", gold[:n - 1] + b"\0\0",
                        gold + gold):
                with self.assertRaises(rg.BridgeError):
                    unpack(raw)

    def test_magic(self):
        cmd, mot = bytes.fromhex(GOLD_RGC1), bytes.fromhex(GOLD_RGM1)
        with self.assertRaises(rg.BridgeError):
            rg.unpack_cmd(patched(cmd, 0, "<I", rg.MOTOR_MAGIC))
        with self.assertRaises(rg.BridgeError):
            rg.unpack_motor(patched(mot, 0, "<I", rg.CMD_MAGIC))
        for raw in (cmd, rg.pack_decision(rg.Decision())):
            with self.assertRaises(rg.BridgeError):
                rg.unpack_motor(raw)
        with self.assertRaises(rg.BridgeError):
            rg.unpack_cmd(mot)

    def test_version(self):
        for v in (0, 2, 0xFFFF):
            with self.assertRaises(rg.BridgeError):
                rg.unpack_cmd(patched(bytes.fromhex(GOLD_RGC1), 4, "<H", v))
            with self.assertRaises(rg.BridgeError):
                rg.unpack_motor(patched(bytes.fromhex(GOLD_RGM1), 4, "<H", v))

    def test_rgc1_reserved_flag_bits(self):
        gold = bytes.fromhex(GOLD_RGC1)
        for bit in range(7, 16):
            with self.assertRaises(rg.BridgeError):
                rg.unpack_cmd(patched(gold, 6, "<H", 0x0011 | (1 << bit)))
        self.assertEqual(rg.unpack_cmd(patched(gold, 6, "<H", 0x7F)).flags, 0x7F)   # rules are rg_gate's

    def test_rgm1_reserved_byte(self):
        gold = bytes.fromhex(GOLD_RGM1)
        for v in (1, 0x80, 0xFF):
            with self.assertRaises(rg.BridgeError):
                rg.unpack_motor(patched(gold, 63, "<B", v))

    def test_every_single_bit_error(self):
        for gold, unpack in ((bytes.fromhex(GOLD_RGC1), rg.unpack_cmd),
                             (bytes.fromhex(GOLD_RGM1), rg.unpack_motor)):
            for i in range(len(gold)):
                for k in range(8):
                    b = bytearray(gold)
                    b[i] ^= 1 << k
                    with self.assertRaises(rg.BridgeError, msg=(len(gold), i, k)):
                        unpack(bytes(b))


# A driver for the C codecs.  stdin: one frame per line, 'C' and the 16 rg_gate_cmd_t fields or
# 'M' and the 21 rg_gate_motor_t fields, in struct order (the CmdFrame/MotorFrame field order),
# as decimal integers, a float as its binary32 bits.  stdout, one line per frame: the encoded
# bytes in hex, the decoder's return code for them, and the encoding of the decoded struct.
C_CODEC_CLI = r"""
#include "rg_gate_core.h"
#include <stdio.h>
#include <string.h>

static float f32(unsigned long long x) { uint32_t u = (uint32_t)x; float f; memcpy(&f, &u, sizeof f); return f; }
static void hex(const uint8_t *b, size_t n) { for (size_t i = 0; i < n; i++) printf("%02x", b[i]); }

int main(void) {
    char k[2];
    unsigned long long x[21];
    while (scanf("%1s", k) == 1) {
        int n = k[0] == 'C' ? 16 : k[0] == 'M' ? 21 : 0;
        if (n == 0) return 2;
        for (int i = 0; i < n; i++)
            if (scanf("%llu", &x[i]) != 1) return 3;
        if (k[0] == 'C') {
            rg_gate_cmd_t f, d;
            uint8_t b[RG_GATE_CMD_LEN], b2[RG_GATE_CMD_LEN];
            memset(&f, 0, sizeof f);
            f.flags = (uint16_t)x[0]; f.cycle = x[1]; f.t_cycle_ns = x[2]; f.t_decided_ns = x[3];
            f.t_prop_ns = x[4]; f.dec_seq = (uint32_t)x[5]; f.decision = (uint8_t)x[6];
            f.reason = (uint8_t)x[7]; f.range_age = (uint16_t)x[8]; f.vx = f32(x[9]);
            f.vy = f32(x[10]); f.wz = f32(x[11]); f.range_m = f32(x[12]);
            f.period_us = (uint32_t)x[13]; f.spec_tag = (uint32_t)x[14]; f.ctl_misses = (uint32_t)x[15];
            rg_gate_cmd_encode(&f, b);
            int rc = rg_gate_cmd_decode(b, sizeof b, &d);
            rg_gate_cmd_encode(&d, b2);
            hex(b, sizeof b); printf(" %d ", rc); hex(b2, sizeof b2); printf("\n");
        } else {
            rg_gate_motor_t m, d;
            uint8_t b[RG_GATE_MOTOR_LEN], b2[RG_GATE_MOTOR_LEN];
            memset(&m, 0, sizeof m);
            m.state = (uint8_t)x[0]; m.out_reason = (uint8_t)x[1]; m.latch_reason = (uint8_t)x[2];
            m.fresh = (uint8_t)x[3]; m.frame_flags = (uint16_t)x[4]; m.boot_epoch = (uint32_t)x[5];
            m.pub_seq = (uint32_t)x[6]; m.gate_tick = (uint32_t)x[7]; m.vx = f32(x[8]);
            m.vy = f32(x[9]); m.wz = f32(x[10]); m.valid_for_us = (uint32_t)x[11];
            m.frame_cycle = (uint32_t)x[12]; m.dec_seq = (uint32_t)x[13]; m.range_m = f32(x[14]);
            m.range_age = (uint16_t)x[15]; m.writer_epoch = (uint16_t)x[16];
            m.guard_misses = (uint32_t)x[17]; m.ticks_since_frame = (uint16_t)x[18];
            m.pub_kind = (uint8_t)x[19]; m.latches = (uint32_t)x[20];
            rg_gate_motor_encode(&m, b);
            int rc = rg_gate_motor_decode(b, sizeof b, &d);
            rg_gate_motor_encode(&d, b2);
            hex(b, sizeof b); printf(" %d ", rc); hex(b2, sizeof b2); printf("\n");
        }
    }
    return 0;
}
"""


def _find_cc():
    for cc in (os.environ.get("CC"), "cc", "gcc", "clang"):
        if cc and shutil.which(cc):
            return cc
    return None


@unittest.skipUnless(_find_cc(), "no C compiler on PATH")
class CrossLanguageTests(unittest.TestCase):
    """The C codecs of qnx/src/rg_gate_core.c against pack_cmd/pack_motor, field by field.  The
    golden frames alone do not tie the C layout to this one where same-width fields hold equal
    values (see distinct_motor), and gate_test.c checks C against itself."""

    @classmethod
    def setUpClass(cls):
        core = os.path.join(ROOT, "qnx", "src", "rg_gate_core.c")
        if not os.path.exists(core):
            raise unittest.SkipTest("qnx/src/rg_gate_core.c not found")
        tmp = tempfile.mkdtemp(prefix="rg_gate_wire_")
        cls.addClassCleanup(shutil.rmtree, tmp, True)
        src, cls.cli = os.path.join(tmp, "codec_cli.c"), os.path.join(tmp, "codec_cli")
        with open(src, "w") as f:
            f.write(C_CODEC_CLI)
        r = subprocess.run([_find_cc(), "-std=c99", "-O2", "-Wall", "-Wextra", "-I",
                            os.path.dirname(core), core, src, "-o", cls.cli],
                           capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError("cannot build the C codec driver:\n" + r.stderr)

    def c_codec(self, frames):
        """[(C encoding, C decoder's rc for it, C encoding of the decoded struct)] per frame."""
        lines = []
        for fr in frames:
            vals = [fbits(getattr(fr, f.name)) if isinstance(f.default, float) else getattr(fr, f.name)
                    for f in dataclasses.fields(fr)]
            lines.append(("C " if isinstance(fr, rg.CmdFrame) else "M ") + " ".join(map(str, vals)))
        out = subprocess.run([self.cli], input="\n".join(lines) + "\n", capture_output=True,
                             text=True, check=True).stdout.splitlines()
        self.assertEqual(len(out), len(frames))
        return [(enc, int(rc), again) for enc, rc, again in (line.split() for line in out)]

    def test_c_and_python_codecs_agree_on_every_field(self):
        rnd = random.Random(20261201)
        frames = [gold_cmd(), gold_motor(), distinct_motor()]
        for _ in range(200):
            frames += [random_cmd(rnd), random_motor(rnd)]
        for fr, (enc, rc, again) in zip(frames, self.c_codec(frames)):
            want = (rg.pack_cmd(fr) if isinstance(fr, rg.CmdFrame) else rg.pack_motor(fr)).hex()
            self.assertEqual(enc, want, fr)                  # the C encoder writes our layout
            self.assertEqual((rc, again), (0, want), fr)     # the C decoder reads it back


# ------------------------------------------------------ plant rules (no socket)
class DatagramRuleTests(unittest.TestCase):
    def setUp(self):
        self.s = rg.MotorStream(SRC)

    def c(self, name):
        return self.s.counters()[name]

    def seq(self):
        n = self.s.newest()
        return None if n is None else (n[0].boot_epoch, n[0].pub_seq)

    def test_first_datagram_is_adopted(self):
        self.assertIsNone(self.s.newest())
        self.assertEqual(self.s.ingest(live(seq=5), SRC, 10.0), "new")
        frame, rx = self.s.newest()
        self.assertEqual((frame.pub_seq, rx), (5, 10.0))
        self.assertEqual((self.c("motor_rx"), self.c("motor_accepted"), self.c("epoch_switches")), (1, 1, 0))

    def test_drops_before_the_rules(self):
        gold = bytes.fromhex(GOLD_RGM1)
        cases = [("src", gold, "10.11.12.14"), ("src", gold, "127.0.0.1"),
                 ("size", b"", SRC), ("size", gold[:71], SRC), ("size", gold + b"\0", SRC),
                 ("size", bytes(256), SRC), ("size", bytes.fromhex(GOLD_RGC1), SRC),
                 ("magic", patched(gold, 0, "<I", rg.CMD_MAGIC), SRC),
                 ("version", patched(gold, 4, "<H", 2), SRC),
                 ("crc", gold[:20] + bytes([gold[20] ^ 1]) + gold[21:], SRC),
                 ("crc", gold[:-1] + bytes([gold[-1] ^ 0x80]), SRC),
                 ("reserved", patched(gold, 63, "<B", 1), SRC)]
        for want, raw, src in cases:
            with self.subTest(want=want, n=len(raw), src=src):
                self.assertEqual(self.s.ingest(raw, src, 10.0), want)
        counts = self.s.counters()
        for name in ("src", "size", "magic", "version", "crc", "reserved"):
            self.assertEqual(counts["motor_drop_" + name], sum(1 for w, _, _ in cases if w == name), name)
        self.assertEqual((counts["motor_rx"], counts["motor_accepted"]), (0, 0))
        self.assertIsNone(self.s.newest())
        self.assertEqual(self.s.substep(10.0).why, "NO_STREAM")

    def test_same_epoch_keeps_the_highest_pub_seq(self):
        s = self.s
        self.assertEqual(s.ingest(live(seq=5), SRC, 1.0), "new")
        self.assertEqual(s.ingest(live(seq=6), SRC, 1.01), "new")
        self.assertEqual(s.ingest(live(seq=6), SRC, 1.02), "dup")
        self.assertEqual(s.ingest(live(seq=4), SRC, 1.03), "reorder")
        self.assertEqual(s.ingest(live(seq=9), SRC, 1.04), "new")           # 7 and 8 missing
        self.assertEqual(s.ingest(live(seq=8), SRC, 1.05), "reorder")       # late: dropped
        self.assertEqual(s.ingest(live(seq=10), SRC, 1.06), "new")
        self.assertEqual(s.ingest(live(seq=14), SRC, 1.07), "new")          # 11..13 missing
        self.assertEqual(self.seq(), (1001, 14))
        self.assertEqual(s.newest()[1], 1.07)
        k = s.counters()
        self.assertEqual((k["motor_gaps"], k["motor_lost"]), (2, 5))
        self.assertEqual((k["motor_drop_dup"], k["motor_drop_reorder"]), (1, 2))
        self.assertEqual((k["motor_rx"], k["motor_accepted"], k["epoch_switches"]), (8, 5, 0))

    def test_a_duplicate_does_not_replace_the_newest(self):
        self.s.ingest(live(seq=3, vx=0.5), SRC, 1.0)
        self.s.ingest(live(seq=3, vx=0.9), SRC, 2.0)     # same pub_seq, other content
        frame, rx = self.s.newest()
        self.assertEqual((frame.vx, rx), (0.5, 1.0))

    def test_larger_epoch_switches_at_any_pub_seq(self):
        s = self.s
        s.ingest(live(seq=500, epoch=1001), SRC, 1.0)
        self.assertEqual(s.ingest(latched(seq=1, epoch=2001), SRC, 1.1), "switch")
        self.assertEqual(self.seq(), (2001, 1))
        self.assertEqual(s.ingest(live(seq=501, epoch=1001), SRC, 1.2), "old_epoch")
        self.assertEqual(s.ingest(latched(seq=3, epoch=2001), SRC, 1.3), "new")
        k = s.counters()
        self.assertEqual((k["epoch_switches"], k["epoch_back"], k["motor_drop_old_epoch"]), (1, 0, 1))
        self.assertEqual((k["motor_gaps"], k["motor_lost"]), (1, 1))          # 2 missing in 2001 only

    def test_smaller_epoch_only_after_more_than_1s_of_silence(self):
        s = self.s
        s.ingest(live(seq=40, epoch=9001), SRC, 10.0)
        self.assertEqual(s.ingest(latched(seq=1, epoch=7), SRC, 10.5), "old_epoch")
        self.assertEqual(s.ingest(latched(seq=2, epoch=7), SRC, 11.0), "old_epoch")   # exactly 1 s
        self.assertEqual(s.ingest(latched(seq=3, epoch=7), SRC, 11.0 + 2**-20), "back")
        self.assertEqual(self.seq(), (7, 3))
        k = s.counters()
        self.assertEqual((k["epoch_switches"], k["epoch_back"], k["motor_drop_old_epoch"]), (1, 1, 2))
        # the old (larger) epoch is a larger boot_epoch again: switch (the plant rule of docs/rg-gate.md section 6, literally)
        self.assertEqual(s.ingest(live(seq=41, epoch=9001), SRC, 11.5), "switch")
        self.assertEqual(s.counters()["epoch_switches"], 2)

    def test_silence_runs_from_the_newest_accepted_datagram(self):
        s = self.s
        s.ingest(live(seq=5, epoch=9001), SRC, 10.0)
        s.ingest(live(seq=6, epoch=9001), SRC, 10.9)                      # refreshes
        self.assertEqual(s.ingest(latched(seq=1, epoch=7), SRC, 11.5), "old_epoch")
        s.ingest(live(seq=6, epoch=9001), SRC, 11.8)                      # duplicate: no refresh
        s.ingest(live(seq=2, epoch=9001), SRC, 11.85)                     # reordered: no refresh
        self.assertEqual(s.ingest(latched(seq=2, epoch=7), SRC, 11.95), "back")   # 1.05 s after 10.9

    def test_keep_log_for_a_monitor(self):
        s = rg.MotorStream(SRC, keep=2)
        self.assertEqual(s.drain(), [])
        s.ingest(live(seq=1), SRC, 1.0)
        s.ingest(live(seq=1), SRC, 1.1)        # duplicate: not logged
        s.ingest(live(seq=2), SRC, 1.2)
        s.ingest(live(seq=3), SRC, 1.3)
        log = s.drain()
        self.assertEqual([(rx, m.pub_seq) for rx, m in log], [(1.2, 2), (1.3, 3)])
        self.assertEqual(s.counters()["motor_log_overflow"], 1)
        self.assertEqual(s.drain(), [])
        self.assertEqual(self.s.drain(), [])   # keep=0: no log

    def test_constructor_checks(self):
        for bad in ("qnx", "", "::1", None, 167772165, "10.0.0.256", "010.0.0.1", "10.0.0.1:47804"):
            with self.assertRaises(ValueError, msg=bad):
                rg.MotorStream(bad)
        for bad in (0, -1, NAN, INF, True, "50"):
            with self.assertRaises(ValueError, msg=bad):
                rg.MotorStream(SRC, timeout_ms=bad)
        for bad in (-1, True, 1.5):
            with self.assertRaises(ValueError, msg=bad):
                rg.MotorStream(SRC, keep=bad)
        self.assertEqual(rg.MotorStream("10.0.2.15").src_ip, "10.0.2.15")


class SubstepRuleTests(unittest.TestCase, FrameAsserts):
    RX = 512.0              # exact binary values, so the edges are exact
    EDGE = 0.03125          # 31.25 ms = 2**-5 s
    TINY = 2**-20
    PRIME = 2**-10          # ~1 ms: below every confirm_gap used here (>= 15.625 ms)

    def stream(self, timeout_ms=None):
        return rg.MotorStream(SRC, timeout_ms=timeout_ms)

    def confirmed(self, s, raw, rx):
        """Feed `raw` to the fresh stream `s` at rx as a confirmed datagram: a LATCHED zero of
        the same stream (the previous pub_seq) arrives PRIME s before it."""
        m = rg.unpack_motor(raw)
        self.assertIsNone(s.newest())
        s.ingest(latched(seq=m.pub_seq - 1, epoch=m.boot_epoch), SRC, rx - self.PRIME)
        self.assertEqual(s.ingest(raw, SRC, rx), "new")
        self.assertEqual(s.counters()["motor_unconfirmed"], 1)       # the zero only

    def test_no_stream_is_zero_but_not_a_timeout(self):
        s = self.stream()
        cmd = s.substep(1.0)
        self.assertEqual((cmd.vx, cmd.vy, cmd.wz, cmd.applied, cmd.why), (0.0, 0.0, 0.0, False, "NO_STREAM"))
        self.assertIsNone(cmd.frame)
        k = s.counters()
        self.assertEqual((k["plant_timeouts"], k["plant_no_stream_substeps"], k["zero_substeps"]), (0, 1, 1))

    def test_live_pass_is_applied_bit_for_bit(self):
        for vx, vy, wz in ((0.5, -0.0, -0.25), (-0.0, 0.0, F32_TINY), (F32_SUBN, -F32_TINY, -0.0)):
            s = self.stream()
            raw = live(vx=vx, vy=vy, wz=wz)
            self.confirmed(s, raw, self.RX)
            cmd = s.substep(self.RX + 0.01)
            self.assertTrue(cmd.applied)
            self.assertEqual(cmd.why, "PASS")
            self.assertEqual([fbits(x) for x in (cmd.vx, cmd.vy, cmd.wz)],
                             [fbits(x) for x in (vx, vy, wz)])
            self.assertSameFrame(cmd.frame, rg.unpack_motor(raw))
            self.assertEqual(cmd.age_s, (self.RX + 0.01) - self.RX)
            self.assertEqual(s.counters()["pass_substeps"], 1)

    def test_zero_unless_live_and_pass(self):
        cases = [(rg.GATE_LATCHED, rg.OUT_LATCHED, "LATCHED"), (rg.GATE_LATCHED, rg.OUT_PASS, "LATCHED"),
                 (2, rg.OUT_PASS, "LATCHED"), (0xFF, rg.OUT_PASS, "LATCHED"),
                 (rg.GATE_LIVE, rg.OUT_ZERO_CMD, "ZERO_CMD"), (rg.GATE_LIVE, rg.OUT_LEASE, "LEASE"),
                 (rg.GATE_LIVE, rg.OUT_HOLD, "HOLD"), (rg.GATE_LIVE, rg.OUT_INVALID, "INVALID"),
                 (rg.GATE_LIVE, rg.OUT_LATCHED, "LATCHED"), (rg.GATE_LIVE, 9, "OUT_9")]
        for state, out, why in cases:
            with self.subTest(state=state, out=out):
                s = self.stream()
                # a non-zero command with valid_for: only state and out_reason forbid it
                s.ingest(rg.pack_motor(rg.MotorFrame(state=state, out_reason=out, boot_epoch=3,
                                                     pub_seq=1, vx=0.7, wz=0.3,
                                                     valid_for_us=25000)), SRC, self.RX)
                cmd = s.substep(self.RX)
                self.assertEqual((cmd.vx, cmd.vy, cmd.wz, cmd.applied, cmd.why), (0.0, 0.0, 0.0, False, why))
                self.assertEqual(fbits(cmd.vx), 0)
                k = s.counters()
                self.assertEqual(k["gate_latched_substeps"], 1 if state != rg.GATE_LIVE else 0)
                self.assertEqual((k["plant_timeouts"], k["plant_valid_expired"]), (0, 0))
                self.assertEqual(k["plant_unconfirmed"], 0)          # a zero keeps its reason

    def test_latched_substeps_are_counted_per_substep(self):
        s = self.stream()
        s.ingest(latched(seq=1, reason=rg.LATCH_CLOSE_ABRUPT), SRC, self.RX)
        for i in range(3):
            self.assertEqual(s.substep(self.RX + 0.01 * i).why, "LATCHED")
        self.assertEqual(s.counters()["gate_latched_substeps"], 3)

    def test_valid_for_edge(self):
        s = self.stream(timeout_ms=62.5)
        self.confirmed(s, live(valid_for_us=31250), self.RX)             # valid_for = 2**-5 s
        self.assertTrue(s.substep(self.RX).applied)
        self.assertTrue(s.substep(self.RX + self.EDGE).applied)          # age == valid_for
        cmd = s.substep(self.RX + self.EDGE + self.TINY)
        self.assertEqual((cmd.applied, cmd.why, cmd.vx), (False, "VALID_EXPIRED", 0.0))
        self.assertEqual(s.substep(self.RX + 0.05).why, "VALID_EXPIRED")
        k = s.counters()
        self.assertEqual((k["plant_valid_expired"], k["plant_timeouts"]), (1, 0))    # once per datagram

    def test_valid_for_zero_and_expiry_per_datagram(self):
        s = self.stream()
        self.confirmed(s, live(seq=1, valid_for_us=0), self.RX)
        self.assertTrue(s.substep(self.RX).applied)                       # age 0 <= 0
        self.assertEqual(s.substep(self.RX + self.TINY).why, "VALID_EXPIRED")
        s.ingest(live(seq=2, valid_for_us=25000), SRC, self.RX + 0.01)
        self.assertTrue(s.substep(self.RX + 0.02).applied)
        self.assertEqual(s.substep(self.RX + 0.04).why, "VALID_EXPIRED")
        self.assertEqual(s.counters()["plant_valid_expired"], 2)

    def test_timeout_edge(self):
        s = self.stream(timeout_ms=31.25)                                 # 2**-5 s
        self.confirmed(s, live(valid_for_us=62500), self.RX)
        self.assertTrue(s.substep(self.RX + self.EDGE).applied)          # age == timeout
        cmd = s.substep(self.RX + self.EDGE + self.TINY)
        self.assertEqual((cmd.applied, cmd.why), (False, "TIMEOUT"))
        self.assertEqual(s.counters()["plant_timeouts"], 1)

    def test_timeouts_are_counted_once_per_silence(self):
        s = self.stream()                                                 # 50 ms, from the spec
        s.ingest(live(seq=1, valid_for_us=10**6), SRC, 100.0)
        for t in (100.06, 100.08, 100.5):
            self.assertEqual(s.substep(t).why, "TIMEOUT")
        self.assertEqual(s.counters()["plant_timeouts"], 1)
        s.ingest(live(seq=2, valid_for_us=10**6), SRC, 101.0)            # ends the silence:
        self.assertEqual(s.substep(101.005).why, "UNCONFIRMED")          # it waits for seq 3
        s.ingest(live(seq=3, valid_for_us=10**6), SRC, 101.01)
        self.assertTrue(s.substep(101.02).applied)
        self.assertEqual(s.substep(101.07).why, "TIMEOUT")
        k = s.counters()
        self.assertEqual((k["plant_timeouts"], k["plant_timeout_substeps"]), (2, 4))

    def test_timeout_applies_whatever_the_gate_said(self):
        s = self.stream()
        s.ingest(latched(seq=1), SRC, 100.0)
        self.assertEqual(s.substep(100.01).why, "LATCHED")
        self.assertEqual(s.substep(100.06).why, "TIMEOUT")
        k = s.counters()
        self.assertEqual((k["plant_timeouts"], k["gate_latched_substeps"]), (1, 1))

    def test_default_timeout_is_the_spec_watchdog(self):
        s = self.stream()
        self.assertEqual(s.timeout_ms, 50)
        self.assertEqual(s.timeout_ms, rg.plant_timeout_ms())
        self.confirmed(s, live(valid_for_us=10**6), 100.0)
        self.assertTrue(s.substep(100.049).applied)
        self.assertEqual(s.substep(100.051).why, "TIMEOUT")

    def test_valid_for_and_timeout_both_bound_a_dead_gate(self):
        # docs/rg-gate.md section 6: after the last LIVE datagram the drive stops at rx + valid_for, and in
        # any case at rx + timeout
        s = self.stream()
        self.confirmed(s, live(valid_for_us=25000), 100.0)
        whys = [s.substep(100.0 + 0.02 * i).why for i in range(5)]       # 0, 20, 40, 60, 80 ms
        self.assertEqual(whys, ["PASS", "PASS", "VALID_EXPIRED", "TIMEOUT", "TIMEOUT"])
        k = s.counters()
        self.assertEqual((k["plant_valid_expired"], k["plant_timeouts"]), (1, 1))

    def test_nonfinite_command_is_never_applied(self):
        for vx, vy, wz in ((NAN, 0.0, 0.0), (0.5, 0.0, INF), (0.5, -INF, 0.0)):
            s = self.stream()
            s.ingest(live(vx=vx, vy=vy, wz=wz), SRC, self.RX)
            cmd = s.substep(self.RX)
            self.assertEqual((cmd.applied, cmd.why, cmd.vx, cmd.vy, cmd.wz), (False, "NONFINITE", 0.0, 0.0, 0.0))
            self.assertEqual(s.counters()["plant_nonfinite"], 1)

    def test_now_before_the_arrival_fails_closed(self):
        s = self.stream()
        s.ingest(live(), SRC, self.RX)
        cmd = s.substep(self.RX - self.TINY)
        self.assertEqual((cmd.applied, cmd.why), (False, "CLOCK"))
        self.assertEqual(s.counters()["plant_clock_back"], 1)

    def test_a_non_finite_time_fails_closed(self):
        # the plant rule applies only if age <= timeout and age <= valid_for: a NaN age (a NaN time
        # from a caller, or inf - inf) satisfies neither, so it is zero, as a clock fault (not
        # counted as a timeout or an expiry); an age of +inf is past both, -inf is before rx
        cases = [(self.RX, NAN, "CLOCK"), (NAN, self.RX, "CLOCK"), (NAN, NAN, "CLOCK"),
                 (INF, INF, "CLOCK"), (-INF, -INF, "CLOCK"), (self.RX, -INF, "CLOCK"),
                 (INF, self.RX, "CLOCK"), (self.RX, INF, "TIMEOUT"), (-INF, self.RX, "TIMEOUT")]
        for rx, now, why in cases:
            with self.subTest(rx=rx, now=now):
                s = self.stream()
                s.ingest(live(), SRC, rx)
                cmd = s.substep(now)
                self.assertEqual((cmd.vx, cmd.vy, cmd.wz, cmd.applied, cmd.why), (0.0, 0.0, 0.0, False, why))
                k = s.counters()
                self.assertEqual((k["pass_substeps"], k["zero_substeps"]), (0, 1))
                self.assertEqual(k["plant_clock_back"], 1 if why == "CLOCK" else 0)
                if why == "CLOCK":
                    self.assertEqual((k["plant_timeouts"], k["plant_valid_expired"]), (0, 0))
        s = self.stream()
        s.ingest(live(seq=1), SRC, NAN)
        self.assertEqual(s.substep().why, "CLOCK")                       # the default now too
        s.ingest(live(seq=2), SRC, self.RX)                               # a real stamp, but its gap
        self.assertEqual(s.substep(self.RX + 0.01).why, "UNCONFIRMED")   # from NaN confirms nothing
        s.ingest(live(seq=3), SRC, self.RX + 0.005)                       # two real stamps drive again
        self.assertTrue(s.substep(self.RX + 0.01).applied)

    def test_newest_after_an_epoch_switch_drives(self):
        s = self.stream()
        s.ingest(live(seq=900, epoch=5, vx=0.5), SRC, 100.0)
        s.ingest(latched(seq=1, epoch=9), SRC, 100.01)
        self.assertEqual(s.substep(100.02).why, "LATCHED")
        s.ingest(live(seq=2, epoch=9, vx=0.25), SRC, 100.03)
        self.assertEqual(s.substep(100.04).vx, 0.25)

    def test_substep_counters_add_up(self):
        s = self.stream()
        s.substep(99.0)                                                   # NO_STREAM
        self.confirmed(s, live(seq=1), 100.0)
        s.substep(100.0)                                                  # PASS
        s.substep(100.04)                                                 # VALID_EXPIRED
        s.substep(100.2)                                                  # TIMEOUT
        s.ingest(live(seq=2), SRC, 100.3)
        s.substep(100.31)                                                 # UNCONFIRMED
        k = s.counters()
        self.assertEqual((k["substeps"], k["pass_substeps"], k["zero_substeps"]), (5, 1, 4))
        self.assertEqual((k["plant_no_stream_substeps"], k["plant_timeout_substeps"],
                          k["plant_unconfirmed"]), (1, 1, 1))


class GapConfirmationTests(unittest.TestCase):
    """Gap confirmation (MotorStream; docs/rg-gate.md section 6): a datagram
    that starts a stream, follows an epoch switch or ends a reception gap longer than
    confirm_gap is applied only after a later datagram of its stream arrives within
    confirm_gap of it.  The gate sends every 10 ms; the default confirm_gap is 25 ms."""
    T = 512.0               # exact binary value
    TINY = 2**-20
    HELD_S = 0.3            # how long the gate's output thread was held in these scenarios

    def stream(self, **kw):
        return rg.MotorStream(SRC, **kw)

    def healthy(self, s, n, t0=None, **kw):
        """n LIVE PASS datagrams of epoch 1001, pub_seq 1..n, one per 10 ms from t0; returns the
        arrival of the last."""
        t0 = self.T if t0 is None else t0
        for i in range(n):
            self.assertEqual(s.ingest(live(seq=i + 1, **kw), SRC, t0 + 0.01 * i), "new")
        return t0 + 0.01 * (n - 1)

    def test_default_is_half_the_plant_timeout(self):
        s = self.stream()
        self.assertEqual((s.timeout_ms, s.confirm_gap_ms, s.confirm_gap_s), (50, 25, 0.025))
        self.assertEqual(s.confirm_gap_ms, rg.plant_timeout_ms() / 2)
        self.assertEqual(self.stream(timeout_ms=80).confirm_gap_ms, 40)    # follows an override
        self.assertEqual(self.stream(timeout_ms=62.5).confirm_gap_s, 2**-5)
        self.assertEqual(self.stream(confirm_gap_ms=12.5).confirm_gap_ms, 12.5)
        self.assertEqual(self.stream(confirm_gap_ms=50).confirm_gap_ms, 50)      # up to the timeout
        self.assertEqual(self.stream(timeout_ms=20, confirm_gap_ms=20).confirm_gap_s, 0.02)
        for bad in (0, -1, NAN, INF, -INF, True, False, "25", 50.5, 51):
            with self.assertRaises(ValueError, msg=bad):
                self.stream(confirm_gap_ms=bad)
        with self.assertRaises(ValueError):
            self.stream(timeout_ms=20, confirm_gap_ms=25)                 # above the plant timeout

    def test_a_healthy_stream_waits_for_its_first_datagram_only(self):
        s = self.stream()
        whys = []
        for i in range(10):
            t = self.T + 0.01 * i
            s.ingest(live(seq=i + 1, vx=0.5 + i / 64), SRC, t)
            cmd = s.substep(t + 0.005)
            whys.append(cmd.why)
            if cmd.applied:
                self.assertEqual(cmd.vx, 0.5 + i / 64)                    # the newest datagram's
        self.assertEqual(whys, ["UNCONFIRMED"] + ["PASS"] * 9)
        # jitter up to confirm_gap and URGENT datagrams between ticks still confirm
        t = self.T + 0.09
        for seq, gap in ((11, 0.002), (12, 0.008), (13, 0.024), (14, 0.016), (15, 0.0)):
            t += gap
            s.ingest(live(seq=seq), SRC, t)
            whys.append(s.substep(t).why)
        self.assertEqual(whys[10:], ["PASS"] * 5)
        k = s.counters()
        self.assertEqual((k["motor_unconfirmed"], k["plant_unconfirmed"], k["pass_substeps"]), (1, 1, 14))

    def test_the_edge_is_confirm_gap_inclusive(self):
        s = self.stream(timeout_ms=62.5)                                  # confirm_gap = 2**-5 s
        g = 2**-5
        s.ingest(live(seq=1), SRC, self.T)
        s.ingest(live(seq=2), SRC, self.T + g)                            # gap == confirm_gap
        self.assertTrue(s.substep(self.T + g).applied)
        s.ingest(live(seq=3), SRC, self.T + 2 * g + self.TINY)            # gap > confirm_gap
        cmd = s.substep(self.T + 2 * g + self.TINY)
        self.assertEqual((cmd.applied, cmd.why, cmd.vx, cmd.frame.pub_seq), (False, "UNCONFIRMED", 0.0, 3))
        k = s.counters()
        self.assertEqual((k["motor_unconfirmed"], k["plant_unconfirmed"], k["pass_substeps"]), (2, 1, 1))

    def test_a_late_pass_after_a_gap_is_not_applied(self):
        # a PASS delayed after the gate's last check (docs/rg-gate.md section 6, gap confirmation)
        # arrives after a gap; with nothing behind it, it is never applied (its own valid_for and
        # the timeout end it)
        s = self.stream()
        last = self.healthy(s, 3)
        self.assertTrue(s.substep(last + 0.005).applied)
        self.assertEqual(s.substep(last + 0.1).why, "TIMEOUT")              # the stall
        late = last + self.HELD_S
        self.assertEqual(s.ingest(live(seq=4, vx=0.9, valid_for_us=25000), SRC, late), "new")
        cmds = [s.substep(late + d) for d in (0.0, 0.005, 0.015, 0.02, 0.03, 0.06)]
        self.assertEqual([c.why for c in cmds], ["UNCONFIRMED"] * 4 + ["VALID_EXPIRED", "TIMEOUT"])
        self.assertEqual({(c.vx, c.vy, c.wz, c.applied) for c in cmds}, {(0.0, 0.0, 0.0, False)})
        self.assertEqual(cmds[0].frame.pub_seq, 4)
        k = s.counters()
        self.assertEqual((k["pass_substeps"], k["plant_unconfirmed"], k["motor_unconfirmed"]), (1, 4, 2))
        self.assertEqual((k["plant_valid_expired"], k["plant_timeouts"]), (2, 2))   # seq 3 and seq 4

    def test_the_next_datagram_of_the_stream_confirms(self):
        s = self.stream()
        late = self.healthy(s, 2) + self.HELD_S
        s.ingest(live(seq=3, vx=0.75), SRC, late)                         # ends a 300 ms gap
        self.assertEqual(s.substep(late + 0.005).why, "UNCONFIRMED")
        # dropped datagrams do not confirm it: a duplicate, a reordered one, an older epoch
        self.assertEqual(s.ingest(live(seq=3, vx=0.75), SRC, late + 0.006), "dup")
        self.assertEqual(s.ingest(live(seq=2), SRC, late + 0.007), "reorder")
        self.assertEqual(s.ingest(live(seq=9, epoch=1000), SRC, late + 0.008), "old_epoch")
        self.assertEqual(s.substep(late + 0.009).why, "UNCONFIRMED")
        s.ingest(live(seq=4, vx=0.25), SRC, late + 0.01)                  # the next tick
        cmd = s.substep(late + 0.015)
        self.assertEqual((cmd.applied, cmd.vx, cmd.frame.pub_seq), (True, 0.25, 4))   # the newest's
        # nor do they restart the gap: seq 5 comes 30 ms after seq 4, 10 ms after its duplicate
        self.assertEqual(s.ingest(live(seq=4), SRC, late + 0.03), "dup")
        s.ingest(live(seq=5), SRC, late + 0.04)
        self.assertEqual(s.substep(late + 0.045).why, "UNCONFIRMED")
        s.ingest(live(seq=7, vx=0.125), SRC, late + 0.06)                 # seq 6 lost: it still confirms
        cmd = s.substep(late + 0.065)
        self.assertEqual((cmd.applied, cmd.vx), (True, 0.125))
        k = s.counters()
        self.assertEqual((k["motor_unconfirmed"], k["plant_unconfirmed"], k["pass_substeps"]), (3, 3, 2))
        self.assertEqual((k["motor_drop_dup"], k["motor_drop_reorder"], k["motor_drop_old_epoch"]), (2, 1, 1))

    def test_a_late_pass_followed_by_the_gates_zero_is_never_applied(self):
        # rg_gate's send-hold case: the held PASS arrives after the latch and the zero follows
        # 0.01 ms later (LATCHED, an URGENT LIVE zero, or a ZONE_ZERO PASS of zero bits)
        def gate_zero(out_reason, **kw):
            return rg.pack_motor(rg.MotorFrame(state=rg.GATE_LIVE, out_reason=out_reason,
                                               latch_reason=rg.LATCH_NONE, boot_epoch=1001,
                                               pub_seq=5, pub_kind=rg.PUB_URGENT, **kw))
        zeros = [("LATCHED", latched(seq=5, reason=rg.LATCH_CLOSE_ABRUPT, pub_kind=rg.PUB_URGENT)),
                 ("LEASE", gate_zero(rg.OUT_LEASE)), ("ZERO_CMD", gate_zero(rg.OUT_ZERO_CMD)),
                 ("PASS", gate_zero(rg.OUT_PASS, valid_for_us=25000,
                                    frame_flags=rg.GATE_F_HELD | rg.GATE_F_ZONE_ZERO))]
        for why, zero in zeros:
            with self.subTest(zero=why):
                s = self.stream()
                late = self.healthy(s, 3) + self.HELD_S
                s.ingest(live(seq=4, vx=0.9, wz=0.4), SRC, late)            # the held PASS
                cmds = [s.substep(late)]                                     # a substep in between
                self.assertEqual(s.ingest(zero, SRC, late + 0.00001), "new")
                cmds += [s.substep(late + d) for d in (0.00001, 0.01, 0.02)]
                self.assertEqual([c.why for c in cmds], ["UNCONFIRMED"] + [why] * 3)
                self.assertEqual([(fbits(c.vx), fbits(c.vy), fbits(c.wz)) for c in cmds], [(0, 0, 0)] * 4)
                self.assertEqual({c.frame.pub_seq for c in cmds[1:]}, {5})
                k = s.counters()
                self.assertEqual(k["plant_unconfirmed"], 1)
                self.assertEqual(k["pass_substeps"], 3 if why == "PASS" else 0)   # zero bits only

    def test_the_first_datagram_of_a_stream_waits_for_the_next(self):
        s = self.stream()
        s.ingest(live(seq=1), SRC, self.T)
        cmd = s.substep(self.T)
        self.assertEqual((cmd.applied, cmd.why, cmd.vx, cmd.age_s), (False, "UNCONFIRMED", 0.0, 0.0))
        s.ingest(live(seq=2), SRC, self.T + 0.01)
        self.assertTrue(s.substep(self.T + 0.01).applied)
        k = s.counters()
        self.assertEqual((k["motor_unconfirmed"], k["plant_unconfirmed"], k["plant_timeouts"]), (1, 1, 0))
        # the gate's own start: START zeros, then the first PASS one tick later costs nothing
        s = self.stream()
        s.ingest(latched(seq=1), SRC, self.T)
        self.assertEqual(s.substep(self.T).why, "LATCHED")                # a zero keeps its reason
        s.ingest(latched(seq=2), SRC, self.T + 0.01)
        s.ingest(live(seq=3), SRC, self.T + 0.02)
        self.assertTrue(s.substep(self.T + 0.02).applied)                 # the first PASS drives
        k = s.counters()
        self.assertEqual((k["motor_unconfirmed"], k["plant_unconfirmed"], k["gate_latched_substeps"]), (1, 0, 1))

    def test_an_epoch_switch_starts_a_new_stream(self):
        s = self.stream()
        last = self.healthy(s, 2, epoch=5000)
        self.assertTrue(s.substep(last).applied)
        # a larger boot_epoch 10 ms later (gate restart): no gap, but a new stream
        t = last + 0.01
        self.assertEqual(s.ingest(live(seq=1, epoch=6000, vx=0.25), SRC, t), "switch")
        self.assertEqual(s.substep(t).why, "UNCONFIRMED")
        self.assertEqual(s.ingest(live(seq=3, epoch=5000), SRC, t + 0.005), "old_epoch")   # no help
        self.assertEqual(s.substep(t + 0.006).why, "UNCONFIRMED")
        s.ingest(live(seq=2, epoch=6000, vx=0.25), SRC, t + 0.01)
        cmd = s.substep(t + 0.01)
        self.assertEqual((cmd.applied, cmd.vx, cmd.frame.boot_epoch), (True, 0.25, 6000))
        # a smaller boot_epoch after more than 1 s of silence (target reboot): the same
        t += 1.5
        self.assertEqual(s.ingest(live(seq=1, epoch=7, vx=0.125), SRC, t), "back")
        self.assertEqual(s.substep(t).why, "UNCONFIRMED")
        s.ingest(live(seq=2, epoch=7, vx=0.125), SRC, t + 0.01)
        self.assertEqual(s.substep(t + 0.01).vx, 0.125)
        k = s.counters()
        self.assertEqual((k["epoch_switches"], k["motor_unconfirmed"], k["plant_unconfirmed"]), (2, 3, 3))

    def test_a_backward_or_nan_gap_is_not_a_confirmation(self):
        # the confirm test is 0 <= gap <= confirm_gap: a caller's clock fault leaves it unconfirmed
        for prev, rx in ((self.T, self.T - 0.001), (NAN, self.T), (self.T, NAN), (-INF, self.T), (INF, INF)):
            with self.subTest(prev=prev, rx=rx):
                s = self.stream()
                s.ingest(live(seq=1), SRC, prev)
                self.assertEqual(s.ingest(live(seq=2), SRC, rx), "new")
                self.assertEqual(s.counters()["motor_unconfirmed"], 2)
        s = self.stream()
        s.ingest(live(seq=1), SRC, self.T)
        s.ingest(live(seq=2), SRC, self.T - 0.001)                        # arrived "before" seq 1
        self.assertEqual(s.substep(self.T).why, "UNCONFIRMED")
        s.ingest(live(seq=3), SRC, self.T + 0.005)
        self.assertTrue(s.substep(self.T + 0.005).applied)

    def test_counters(self):
        # motor_unconfirmed: per accepted datagram, whatever it says.  plant_unconfirmed: per
        # substep, only when every other test would apply the datagram (any other reason wins)
        self.assertEqual(rg.MOTOR_COUNTERS[:6], ("plant_timeouts", "plant_valid_expired",
                                                 "gate_latched_substeps", "motor_rx", "motor_gaps",
                                                 "epoch_switches"))
        self.assertEqual(len(set(rg.MOTOR_COUNTERS)), len(rg.MOTOR_COUNTERS))
        s = self.stream()
        whys = []
        s.ingest(latched(seq=1), SRC, self.T)                             # first: a zero
        whys.append(s.substep(self.T).why)
        s.ingest(live(seq=2), SRC, self.T + 0.1)                          # after a gap: a PASS
        whys += [s.substep(self.T + 0.1 + d).why for d in (-self.TINY, 0.0, 0.01, 0.03, 0.2)]
        s.ingest(live(seq=3, vx=NAN), SRC, self.T + 0.4)                  # after a gap: non-finite
        whys.append(s.substep(self.T + 0.4).why)
        s.ingest(rg.pack_motor(rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_HOLD,
                                             boot_epoch=1001, pub_seq=4)), SRC, self.T + 0.8)
        whys.append(s.substep(self.T + 0.8).why)                          # after a gap: a HOLD zero
        s.ingest(live(seq=5), SRC, self.T + 0.81)                         # confirmed
        whys.append(s.substep(self.T + 0.81).why)
        self.assertEqual(whys, ["LATCHED", "CLOCK", "UNCONFIRMED", "UNCONFIRMED", "VALID_EXPIRED",
                                "TIMEOUT", "NONFINITE", "HOLD", "PASS"])
        k = s.counters()
        self.assertEqual((k["motor_accepted"], k["motor_unconfirmed"], k["plant_unconfirmed"]), (5, 4, 2))
        self.assertEqual((k["substeps"], k["pass_substeps"], k["zero_substeps"]), (9, 1, 8))
        self.assertEqual((k["gate_latched_substeps"], k["plant_clock_back"], k["plant_timeout_substeps"],
                          k["plant_nonfinite"], k["plant_valid_expired"]), (1, 1, 1, 1, 1))


# ------------------------------------------------------------- the real receiver
class MotorReceiverTests(unittest.TestCase, FrameAsserts):
    def receiver(self, src_ip="127.0.0.1", **kw):
        r = rg.MotorReceiver(0, src_ip, bind="127.0.0.1", **kw)
        self.addCleanup(r.close)
        return r

    def sender(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(s.close)
        return s

    def test_receives_and_stamps_on_arrival(self):
        # timeout 60 s, so confirm_gap 30 s: the second datagram confirms however loaded we are
        r, tx = self.receiver(timeout_ms=60000), self.sender()
        self.assertNotEqual(r.port, 0)
        self.assertEqual((r.src_ip, r.timeout_ms, r.confirm_gap_ms), ("127.0.0.1", 60000, 30000))
        raws = [live(seq=n, vx=0.5, vy=-0.0, wz=-0.25, valid_for_us=60 * 10**6) for n in (1, 2)]
        t0 = time.monotonic()
        tx.sendto(raws[0], ("127.0.0.1", r.port))
        self.assertTrue(wait_for(lambda: r.counters()["motor_rx"] == 1))
        t1 = time.monotonic()
        frame, rx = r.newest()
        self.assertSameFrame(frame, rg.unpack_motor(raws[0]))
        self.assertTrue(t0 <= rx <= t1, (t0, rx, t1))     # stamped on this host's monotonic clock
        self.assertEqual(r.substep(rx + 0.01).why, "UNCONFIRMED")       # it starts the stream
        tx.sendto(raws[1], ("127.0.0.1", r.port))
        self.assertTrue(wait_for(lambda: r.counters()["motor_rx"] == 2))
        frame, rx2 = r.newest()
        self.assertEqual(frame.pub_seq, 2)
        self.assertGreaterEqual(rx2, rx)
        cmd = r.substep(rx2 + 0.01)
        self.assertEqual((cmd.applied, cmd.vx, fbits(cmd.vy), cmd.wz), (True, 0.5, 0x80000000, -0.25))

    def test_substep_reads_the_clock_itself(self):
        r, tx = self.receiver(timeout_ms=60000), self.sender()   # 60 s: independent of load
        self.assertEqual(r.substep().why, "NO_STREAM")
        tx.sendto(live(seq=1, valid_for_us=60 * 10**6), ("127.0.0.1", r.port))
        self.assertTrue(wait_for(lambda: r.counters()["motor_rx"] == 1))
        self.assertEqual(r.substep().why, "UNCONFIRMED")
        tx.sendto(live(seq=2, valid_for_us=60 * 10**6), ("127.0.0.1", r.port))
        self.assertTrue(wait_for(lambda: r.counters()["motor_rx"] == 2))
        cmd = r.substep()
        self.assertTrue(cmd.applied)
        self.assertGreaterEqual(cmd.age_s, 0.0)

    def test_confirm_gap_is_passed_through(self):
        r = self.receiver()
        self.assertEqual((r.timeout_ms, r.confirm_gap_ms), (50, 25))       # the spec's 50 ms / 2
        r = self.receiver(timeout_ms=80)
        self.assertEqual((r.timeout_ms, r.confirm_gap_ms), (80, 40))
        r = self.receiver(confirm_gap_ms=12.5)
        self.assertEqual((r.confirm_gap_ms, r.stream.confirm_gap_ms, r.stream.confirm_gap_s),
                         (12.5, 12.5, 0.0125))

    def test_drops_on_the_wire(self):
        r, tx = self.receiver(keep=8), self.sender()
        gold = bytes.fromhex(GOLD_RGM1)
        bad = {"size": [b"", gold[:71], gold + b"\0", bytes(300), bytes.fromhex(GOLD_RGC1)],
               "magic": [patched(gold, 0, "<I", rg.CMD_MAGIC)],
               "version": [patched(gold, 4, "<H", 0)],
               "crc": [gold[:30] + bytes([gold[30] ^ 4]) + gold[30 + 1:]],
               "reserved": [patched(gold, 63, "<B", 7)]}
        for raws in bad.values():
            for raw in raws:
                tx.sendto(raw, ("127.0.0.1", r.port))
        tx.sendto(gold, ("127.0.0.1", r.port))
        want = {"motor_drop_" + k: len(v) for k, v in bad.items()}
        want["motor_rx"] = 1

        def done():
            k = r.counters()
            return all(k[n] == v for n, v in want.items())
        self.assertTrue(wait_for(done), r.counters())
        self.assertEqual(r.counters()["motor_drop_src"], 0)
        self.assertSameFrame(r.newest()[0], gold_motor())
        self.assertEqual([m.pub_seq for _rx, m in r.drain()], [77])

    def test_only_src_ip_is_accepted(self):
        r, tx = self.receiver(src_ip="192.0.2.1"), self.sender()   # TEST-NET-1: never this host
        for seq in (1, 2, 3):
            tx.sendto(live(seq=seq), ("127.0.0.1", r.port))
        self.assertTrue(wait_for(lambda: r.counters()["motor_drop_src"] == 3), r.counters())
        self.assertEqual(r.counters()["motor_rx"], 0)
        self.assertIsNone(r.newest())
        self.assertEqual(r.substep().why, "NO_STREAM")

    def test_no_so_reuseaddr_and_the_port_is_exclusive(self):
        r = self.receiver()
        self.assertEqual(r.sock.getsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR), 0)
        with self.assertRaises(OSError) as ctx:
            rg.MotorReceiver(r.port, "127.0.0.1", bind="127.0.0.1")
        self.assertEqual(ctx.exception.errno, errno.EADDRINUSE)
        self.assertTrue(r.alive)                                   # the first one is unaffected

    def test_close_stops_the_daemon_thread(self):
        r = rg.MotorReceiver(0, "127.0.0.1", bind="127.0.0.1")
        self.addCleanup(r.close)                                   # also if an assertion fails
        self.assertTrue(r.alive)
        self.assertTrue(r._thread.daemon)
        r.close()
        self.assertFalse(r.alive)
        self.assertEqual(r.sock.fileno(), -1)
        r.close()                                                  # idempotent
        with rg.MotorReceiver(0, "127.0.0.1", bind="127.0.0.1") as r2:
            self.assertTrue(r2.alive)
        self.assertFalse(r2.alive)

    def test_bad_arguments_are_refused(self):
        with self.assertRaises(ValueError):
            rg.MotorReceiver(0, "not-an-ip", bind="127.0.0.1")
        with self.assertRaises(ValueError):
            rg.MotorReceiver(0, "127.0.0.1", timeout_ms=0, bind="127.0.0.1")
        for bad in (0, NAN, True, 51):                     # 51 ms: above the 50 ms plant timeout
            with self.assertRaises(ValueError, msg=bad):
                rg.MotorReceiver(0, "127.0.0.1", bind="127.0.0.1", confirm_gap_ms=bad)


# ----------------------------------------------------------- DecisionReceiver.drain
class DecisionDrainTests(unittest.TestCase):
    def setUp(self):
        self.r = rg.DecisionReceiver(0, bind="127.0.0.1")
        self.addCleanup(self.r.close)
        self.r.sock.settimeout(WAIT_S)     # hang guard: a drain() that blocked would raise, not hang
        self.port = self.r.sock.getsockname()[1]
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(self.tx.close)

    def send(self, *seqs):
        for s in seqs:
            self.tx.sendto(rg.pack_decision(rg.Decision(seq=s, decision=rg.ACCEPT)), ("127.0.0.1", self.port))

    def collect(self, n, **kw):
        got = []
        wait_for(lambda: got.extend(self.r.drain(**kw)) or len(got) >= n)
        return got

    def test_returns_every_valid_decision_in_order(self):
        self.send(1, 2)
        self.tx.sendto(b"junk", ("127.0.0.1", self.port))
        self.tx.sendto(rg.pack_proposal(rg.Proposal(seq=3)), ("127.0.0.1", self.port))
        self.send(3, 4, 5)
        got = self.collect(5)
        self.assertEqual([d.seq for d in got], [1, 2, 3, 4, 5])
        self.assertEqual(self.r.drain(), [])

    def test_recv0_reads_nothing_and_drain_reads_what_is_queued(self):
        self.send(7)
        self.assertTrue(wait_for(lambda: bool(select.select([self.r.sock], [], [], 0)[0])))
        self.assertIsNone(self.r.recv(0))                      # unchanged: returns at once
        self.assertEqual([d.seq for d in self.collect(1)], [7])

    def test_never_blocks_and_restores_the_timeout(self):
        self.r.sock.settimeout(None)                           # a blocking socket
        out = []
        t = threading.Thread(target=lambda: out.append(self.r.drain()), daemon=True)
        t.start()
        t.join(WAIT_S)                                         # hang guard only
        self.assertFalse(t.is_alive(), "drain() blocked on an empty socket")
        self.assertEqual(out, [[]])
        self.assertIsNone(self.r.sock.gettimeout())
        self.r.sock.settimeout(0.25)
        self.r.drain()
        self.assertEqual(self.r.sock.gettimeout(), 0.25)

    def test_recv_still_works_after_drain(self):
        self.r.drain()
        self.send(11)
        d = self.r.recv(WAIT_S, seq=11)
        self.assertEqual(d.seq, 11)

    def test_limit_bounds_one_call(self):
        self.send(1, 2, 3)
        got = []

        def step():
            batch = self.r.drain(limit=1)
            self.assertLessEqual(len(batch), 1)
            got.extend(batch)
            return len(got) >= 3
        self.assertTrue(wait_for(step))
        self.assertEqual([d.seq for d in got], [1, 2, 3])

    def test_reuseaddr_of_the_existing_class_is_unchanged(self):
        self.assertNotEqual(self.r.sock.getsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR), 0)


# ----------------------------------------------------------------- plant timeout
class PlantTimeoutTests(unittest.TestCase):
    def spec(self, v):
        return {"timing": {"watchdog_timeout_ms": v}}

    def test_reads_timing_watchdog_timeout_ms(self):
        self.assertEqual(rg.plant_timeout_ms(), 50)
        self.assertEqual(rg.plant_timeout_ms(rg.default_spec()), 50)
        self.assertEqual(rg.plant_timeout_ms(rg.load_spec(os.path.join(ROOT, "spec", "hospital-amr.yaml"))), 80)
        self.assertEqual(rg.plant_timeout_ms(self.spec(80)), 80)
        self.assertEqual(rg.plant_timeout_ms(self.spec(50.0)), 50)
        self.assertIsInstance(rg.plant_timeout_ms(self.spec(50.0)), int)

    def test_the_subset_yaml_reader_gives_the_same_value(self):
        with open(rg.DEFAULT_SPEC_PATH) as f:
            self.assertEqual(rg.plant_timeout_ms(rg._parse_yaml_subset(f.read())), 50)

    def test_refuses_what_rgen_refuses(self):
        for v in (0, -5, 50.5, NAN, INF, "50", True, None, 2**32):
            with self.assertRaises(ValueError, msg=v):
                rg.plant_timeout_ms(self.spec(v))
        for spec in ({}, {"timing": {}}, {"timing": None}):
            with self.assertRaises(ValueError, msg=spec):
                rg.plant_timeout_ms(spec)

    def test_override_may_only_shorten(self):
        self.assertEqual(rg.plant_timeout_ms(None, 20), 20)
        self.assertEqual(rg.plant_timeout_ms(None, 50), 50)
        self.assertEqual(rg.plant_timeout_ms(self.spec(80), 37.5), 37.5)
        for v in (50.5, 51, 0, -1, NAN, INF, True, "20"):
            with self.assertRaises(ValueError, msg=v):
                rg.plant_timeout_ms(None, v)

    def test_receiver_default_is_the_spec_value(self):
        self.assertEqual(rg.MotorStream(SRC).timeout_ms, rg.plant_timeout_ms())
        self.assertEqual(rg.MotorStream(SRC).confirm_gap_ms, rg.plant_timeout_ms() / 2)


if __name__ == "__main__":
    unittest.main()
