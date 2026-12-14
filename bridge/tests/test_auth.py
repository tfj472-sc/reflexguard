"""Tests for optional proposal authentication (per-source HMAC-SHA256 tags).

Run:  python3 -m unittest discover -s bridge/tests -v      (from the repo root)

The C cross-check (Python-signed packets verify in qnx/src/rg_auth.c) builds
qnx/tests/auth_cli.c with the host C compiler; it is skipped if none is found.
"""
import hashlib
import hmac
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, ".."))
import rg_bridge as rg  # noqa: E402

NOW = 10_000_000_000
OPERATOR_KEY = bytes(range(0xA0, 0xC0))   # 32 B, test-only
PLANNER_KEY = bytes(range(0x40, 0x60))    # 32 B, test-only
# what the QNX daemon holds
DAEMON_KEYRING = {0: (rg.SRC_OPERATOR, OPERATOR_KEY), 1: (rg.SRC_PLANNER, PLANNER_KEY)}
# what the AI / fleet-planner process holds: ONLY the planner key
PLANNER_KEYRING = {1: (rg.SRC_PLANNER, PLANNER_KEY)}

# Same packet as KAT_PKT in qnx/tests/auth_test.c
KAT_HEX = ("524750312a00000015cd5b07000000000000003f00000000000000000100010000000000000000000000803f0000a040"
           "0101000067453f9056e55589d28b9f94")


def prop(**kw):
    d = dict(seq=1, t_sent_ns=NOW, vx=0.5, vy=0.0, wz=0.0, source=rg.SRC_PLANNER,
             flags=0, target_x_m=1.0, target_y_m=5.0)
    d.update(kw)
    return rg.Proposal(**d)


def forge_operator_with_planner_key(seq=7):
    """What a compromised AI could do: label a packet 'operator' and tag it with the
    only key it has, bypassing sign_proposal()'s own refusal."""
    raw = bytearray(rg.pack_proposal(prop(seq=seq, source=rg.SRC_OPERATOR, vx=1.4)))
    raw[48], raw[49] = 1, 1
    raw[52:60] = hmac.new(PLANNER_KEY, bytes(raw[:52]), hashlib.sha256).digest()[:8]
    return bytes(raw[:60]) + struct.pack("<I", zlib.crc32(bytes(raw[:60])) & 0xFFFFFFFF)


class PythonAuthTests(unittest.TestCase):
    def test_unsigned_packets_unchanged(self):
        raw = rg.pack_proposal(prop())
        self.assertEqual(raw[48:60], b"\0" * 12)
        self.assertEqual(rg.verify_proposal(raw, DAEMON_KEYRING), (rg.AUTH_ERR_NO_TAG, rg.SRC_UNKNOWN))

    def test_known_answer(self):
        p = prop(seq=42, t_sent_ns=123456789, contract_id=1)
        self.assertEqual(rg.pack_proposal(p, PLANNER_KEYRING).hex(), KAT_HEX)

    def test_sign_verify_roundtrip_and_layout(self):
        raw = rg.pack_proposal(prop(), PLANNER_KEYRING)
        self.assertEqual(len(raw), 64)
        self.assertEqual((raw[48], raw[49], raw[50:52]), (1, 1, b"\0\0"))
        self.assertEqual(rg.verify_proposal(raw, DAEMON_KEYRING), (rg.AUTH_OK, rg.SRC_PLANNER))
        # still a valid frame for the existing decoder and CRC check
        self.assertEqual(rg.unpack_proposal(raw), prop())
        self.assertEqual(rg.reference_decide(raw, 5.0, NOW).decision, rg.ACCEPT)

    def test_planner_key_cannot_sign_operator_label(self):
        with self.assertRaises(rg.AuthError):
            rg.pack_proposal(prop(source=rg.SRC_OPERATOR), PLANNER_KEYRING)
        with self.assertRaises(rg.AuthError):
            rg.sign_proposal(rg.pack_proposal(prop(source=rg.SRC_OPERATOR)), DAEMON_KEYRING, key_id=1)
        raw = forge_operator_with_planner_key()
        self.assertEqual(rg.verify_proposal(raw, DAEMON_KEYRING),
                         (rg.AUTH_ERR_SOURCE_MISMATCH, rg.SRC_UNKNOWN))
        raw = bytearray(raw); raw[48] = 0    # claim the operator slot instead
        self.assertEqual(rg.verify_proposal(bytes(raw), DAEMON_KEYRING)[0], rg.AUTH_ERR_BAD_TAG)

    def test_scene_text_gets_no_key(self):
        with self.assertRaises(rg.AuthError):
            rg.check_keyring({2: (rg.SRC_SCENE_TEXT, PLANNER_KEY)})
        with self.assertRaises(rg.AuthError):
            rg.check_keyring({3: (rg.SRC_UNKNOWN, PLANNER_KEY)})
        with self.assertRaises(rg.AuthError):
            rg.check_keyring({1: (rg.SRC_PLANNER, b"short")})
        with self.assertRaises(rg.AuthError):
            rg.pack_proposal(prop(source=rg.SRC_SCENE_TEXT), DAEMON_KEYRING)

    def test_tamper_detected(self):
        good = rg.pack_proposal(prop(), PLANNER_KEYRING)
        for byte in list(range(0, 48)) + list(range(52, 60)):
            raw = bytearray(good); raw[byte] ^= 0x01
            st, src = rg.verify_proposal(bytes(raw), DAEMON_KEYRING)
            self.assertNotEqual(st, rg.AUTH_OK, byte)
            self.assertEqual(src, rg.SRC_UNKNOWN)
        raw = bytearray(good); raw[50] = 1
        self.assertEqual(rg.verify_proposal(bytes(raw), DAEMON_KEYRING)[0], rg.AUTH_ERR_RESERVED)
        raw = bytearray(good); raw[48] = 6
        self.assertEqual(rg.verify_proposal(bytes(raw), DAEMON_KEYRING)[0], rg.AUTH_ERR_KEY_ID)
        wrong = {1: (rg.SRC_PLANNER, b"\x77" * 32)}
        self.assertEqual(rg.verify_proposal(good, wrong)[0], rg.AUTH_ERR_BAD_TAG)

    def test_effective_source_policy(self):
        signed = rg.pack_proposal(prop(source=rg.SRC_OPERATOR), DAEMON_KEYRING)
        legacy_op = rg.pack_proposal(prop(source=rg.SRC_OPERATOR))
        forged = forge_operator_with_planner_key()
        self.assertEqual(rg.effective_source(signed, DAEMON_KEYRING, True), rg.SRC_OPERATOR)
        self.assertEqual(rg.effective_source(legacy_op, DAEMON_KEYRING, True), rg.SRC_UNKNOWN)
        self.assertEqual(rg.effective_source(forged, DAEMON_KEYRING, True), rg.SRC_UNKNOWN)
        # without --require-auth: legacy keeps its label, a failed tag still does not
        self.assertEqual(rg.effective_source(legacy_op, DAEMON_KEYRING, False), rg.SRC_OPERATOR)
        self.assertEqual(rg.effective_source(forged, DAEMON_KEYRING, False), rg.SRC_UNKNOWN)

    def test_forged_operator_gets_zero_motion_from_reference_monitor(self):
        """End-to-end policy: relabel with the effective source, then decide -> no motion."""
        forged = forge_operator_with_planner_key()
        p = rg.unpack_proposal(forged)
        p.source = rg.effective_source(forged, DAEMON_KEYRING, require_auth=True)
        d = rg.reference_decide(p, 5.0, NOW)
        self.assertEqual((d.decision, d.reason), (rg.REJECT, rg.R_UNTRUSTED_SOURCE))
        self.assertEqual((d.applied_vx, d.applied_vy, d.applied_wz), (0.0, 0.0, 0.0))

    def test_sender_signs_only_sources_it_has_keys_for(self):
        import socket
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(("127.0.0.1", 0)); rx.settimeout(1.0)
        s = rg.ProposalSender("127.0.0.1", rx.getsockname()[1], keyring=PLANNER_KEYRING)
        try:
            s.send(0.4, source=rg.SRC_PLANNER)
            raw, _ = rx.recvfrom(256)
            self.assertEqual(rg.verify_proposal(raw, DAEMON_KEYRING), (rg.AUTH_OK, rg.SRC_PLANNER))
            s.send(0.0, source=rg.SRC_SCENE_TEXT)       # no key: goes out unsigned
            raw, _ = rx.recvfrom(256)
            self.assertEqual(rg.verify_proposal(raw, DAEMON_KEYRING)[0], rg.AUTH_ERR_NO_TAG)
        finally:
            s.close(); rx.close()


def _find_cc():
    for cc in (os.environ.get("CC"), "cc", "gcc", "clang"):
        if cc and shutil.which(cc):
            return cc
    return None


@unittest.skipUnless(_find_cc(), "no C compiler on PATH")
class CrossLanguageTests(unittest.TestCase):
    """Python-signed packets must verify in the C implementation (and fail the same way)."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix="rg_auth_")
        cls.cli = os.path.join(cls.tmp, "auth_cli")
        subprocess.run([_find_cc(), "-std=c99", "-Wall", "-Wextra", "-O2",
                        os.path.join(ROOT, "qnx", "src", "rg_auth.c"),
                        os.path.join(ROOT, "qnx", "tests", "auth_cli.c"), "-o", cls.cli],
                       check=True, capture_output=True)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def _c_verify(self, packets, keyring=DAEMON_KEYRING):
        args = [self.cli]
        for kid, (src, key) in sorted(keyring.items()):
            args += ["--key", "%d:%d:%s" % (kid, src, key.hex())]
        out = subprocess.run(args, input="".join(p.hex() + "\n" for p in packets),
                             capture_output=True, text=True, check=True).stdout.split("\n")
        res = []
        for line in out:
            if line:
                _name, st, src, crc_ok = line.split()
                res.append((int(st), int(src), int(crc_ok)))
        return res

    def test_c_agrees_with_python(self):
        import random
        rnd = random.Random(4231)
        packets = []
        for i in range(200):
            src = rnd.choice([rg.SRC_OPERATOR, rg.SRC_PLANNER])
            p = prop(seq=i + 1, t_sent_ns=rnd.getrandbits(63), vx=rnd.uniform(-2, 2),
                     vy=rnd.uniform(-1, 1), wz=rnd.uniform(-1, 1), source=src,
                     target_x_m=rnd.uniform(-10, 10), target_y_m=rnd.uniform(-10, 10))
            raw = rg.pack_proposal(p, DAEMON_KEYRING)
            kind = i % 5
            if kind == 1:                                   # tamper one byte
                b = bytearray(raw); b[rnd.choice(list(range(0, 48)) + list(range(52, 60)))] ^= 0x10
                raw = bytes(b)
            elif kind == 2:                                 # strip the tag (legacy)
                raw = rg.pack_proposal(p)
            packets.append(raw)
        packets.append(forge_operator_with_planner_key())
        packets.append(bytes.fromhex(KAT_HEX))
        c = self._c_verify(packets)
        self.assertEqual(len(c), len(packets))
        for raw, (st, src, crc_ok) in zip(packets, c):
            self.assertEqual((st, src), rg.verify_proposal(raw, DAEMON_KEYRING), raw.hex())
        ok = sum(1 for st, _s, _c in c if st == rg.AUTH_OK)
        self.assertEqual(ok, 200 - 40 - 40 + 1)              # kinds 0,3,4 + KAT
        self.assertEqual(c[-2][:2], (rg.AUTH_ERR_SOURCE_MISMATCH, rg.SRC_UNKNOWN))
        self.assertEqual(c[-1], (rg.AUTH_OK, rg.SRC_PLANNER, 1))

    def test_wrong_keyring_in_c(self):
        raw = rg.pack_proposal(prop(), PLANNER_KEYRING)
        self.assertEqual(self._c_verify([raw], {1: (rg.SRC_PLANNER, b"\x77" * 32)})[0][:2],
                         (rg.AUTH_ERR_BAD_TAG, rg.SRC_UNKNOWN))
        self.assertEqual(self._c_verify([raw], {0: (rg.SRC_OPERATOR, OPERATOR_KEY)})[0][:2],
                         (rg.AUTH_ERR_KEY_ID, rg.SRC_UNKNOWN))


if __name__ == "__main__":
    unittest.main()
