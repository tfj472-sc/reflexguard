"""Link tag (bridge/rg_linkauth.py, docs/auth-integration.md section 8) and the receivers that use it.

The known-answer vector is also checked in C (qnx/tests/linkauth_test.c).
"""
import hashlib
import hmac
import os
import socket
import struct
import sys
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import rg_bridge as rg  # noqa: E402
import rg_linkauth as la  # noqa: E402
from mock_qnx import MockQnx  # noqa: E402

KEY = bytes(range(32))


class LinkTagTests(unittest.TestCase):
    def test_known_answer(self):
        pkt = la.LinkSigner(KEY).sign(b"ReflexGuard link", t_ns=0x0102030405060708)
        self.assertEqual(pkt[16:24], bytes.fromhex("0807060504030201"))
        self.assertEqual(pkt[24:].hex(), "ee8e3d3dc33d82a5")
        msg = b"ReflexGuard link" + struct.pack("<Q", 0x0102030405060708)
        self.assertEqual(pkt[24:], hmac.new(KEY, msg, hashlib.sha256).digest()[:8])

    def test_verify_replay_forgery_length_window(self):
        tx, rx = la.LinkSigner(KEY), la.LinkVerifier(KEY, 16)
        p1 = tx.sign(b"A" * 16, t_ns=100)
        p2 = tx.sign(b"B" * 16, t_ns=100)          # clock did not advance: stamped 101
        self.assertEqual(struct.unpack_from("<Q", p2, 16)[0], 101)
        self.assertEqual(rx.check(p1), b"A" * 16)
        self.assertIsNone(rx.check(p1))             # replay
        forged = bytearray(p2)
        forged[0] ^= 1
        self.assertIsNone(rx.check(bytes(forged)))  # modified datagram
        self.assertIsNone(rx.check(b"B" * 16))      # untagged
        self.assertIsNone(la.LinkVerifier(bytes(32), 16).check(p2))   # wrong key
        self.assertEqual(rx.check(p2), b"B" * 16)
        self.assertEqual(rx.drops, {"len": 1, "tag": 1, "old": 1, "skew": 0})
        w = la.LinkVerifier(KEY, 16, window_ns=1000)
        self.assertIsNone(w.check(tx.sign(b"C" * 16, t_ns=5000), now_ns=3999))
        self.assertEqual(w.check(tx.sign(b"C" * 16, t_ns=6000), now_ns=7000), b"C" * 16)
        self.assertEqual(w.drops["skew"], 1)

    def test_load_key(self):
        path = os.path.join(HERE, "_tmp_link_key.txt")
        try:
            with open(path, "w") as f:
                f.write(KEY.hex() + "\n")
            self.assertEqual(la.load_key(path), KEY)
            with open(path, "w") as f:
                f.write(KEY.hex() + "00\n")
            self.assertRaises(ValueError, la.load_key, path)
        finally:
            os.remove(path)


def _free_udp_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class DecisionLinkTests(unittest.TestCase):
    """Item 1: with a key, the decision receiver keeps only tagged decisions with a rising t_ns."""

    def test_forged_and_replayed_decisions_refused(self):
        rx = rg.DecisionReceiver(0, bind="127.0.0.1", link_key=KEY)
        port = rx.sock.getsockname()[1]
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            d = rg.pack_decision(rg.Decision(seq=7, decision=rg.ACCEPT, reason=rg.R_OK, applied_vx=1.0))
            genuine = la.LinkSigner(KEY).sign(d)
            tx.sendto(d, ("127.0.0.1", port))                                    # untagged forgery
            tx.sendto(la.LinkSigner(bytes(32)).sign(d), ("127.0.0.1", port))    # wrong key
            tx.sendto(genuine, ("127.0.0.1", port))
            tx.sendto(genuine, ("127.0.0.1", port))                              # replay
            time.sleep(0.2)
            got = rx.drain()
            self.assertEqual([x.seq for x in got], [7])
            self.assertEqual(rx.link.drops, {"len": 1, "tag": 1, "old": 1, "skew": 0})
        finally:
            tx.close()
            rx.close()

    def test_mock_signs_and_receiver_accepts(self):
        pp, dp = _free_udp_port(), _free_udp_port()
        mock = MockQnx(bind="127.0.0.1", proposal_port=pp, decision_port=dp, link_key=KEY).start()
        rx = rg.DecisionReceiver(dp, bind="127.0.0.1", link_key=KEY)
        tx = rg.ProposalSender("127.0.0.1", pp)
        try:
            tx.send_range(5.0)
            time.sleep(0.05)
            p = tx.send(0.5)
            d = rx.recv(timeout=2.0, seq=p.seq)
            self.assertIsNotNone(d)
            self.assertEqual(d.seq, p.seq)
        finally:
            tx.close()
            rx.close()
            mock.stop()



class PlantLinkTests(unittest.TestCase):
    """Item 2: with a key, the plant keeps only RGM1 datagrams with a valid tag and a rising t_ns."""

    QNX = "10.0.0.2"

    def frame(self, seq):
        return rg.pack_motor(rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS,
                                           latch_reason=rg.LATCH_NONE, boot_epoch=1, pub_seq=seq,
                                           vx=0.5, valid_for_us=20000))

    def test_forged_and_replayed_rgm1_refused(self):
        ms = rg.MotorStream(self.QNX, link_key=KEY)
        tx = la.LinkSigner(KEY)
        g1, g2 = tx.sign(self.frame(1)), tx.sign(self.frame(2))
        self.assertEqual(ms.ingest(g1, self.QNX, 1.000), "new")
        self.assertEqual(ms.ingest(self.frame(3), self.QNX, 1.005), "link")              # untagged
        self.assertEqual(ms.ingest(la.LinkSigner(bytes(32)).sign(self.frame(3)), self.QNX, 1.006), "link")
        self.assertEqual(ms.ingest(g1, self.QNX, 1.007), "link")                         # replay
        self.assertEqual(ms.ingest(g2, "10.0.0.9", 1.008), "src")
        self.assertEqual(ms.ingest(g2, self.QNX, 1.010), "new")
        c = ms.counters()
        self.assertEqual((c["motor_drop_link"], c["motor_accepted"]), (3, 2))
        cmd = ms.substep(1.012)
        self.assertTrue(cmd.applied)
        self.assertEqual(cmd.frame.pub_seq, 2)

    def test_no_key_unchanged(self):
        ms = rg.MotorStream(self.QNX)
        self.assertNotIn("motor_drop_link", ms.counters())
        self.assertEqual(ms.ingest(self.frame(1), self.QNX, 1.0), "new")
        self.assertEqual(ms.ingest(la.LinkSigner(KEY).sign(self.frame(2)), self.QNX, 1.01), "size")


if __name__ == "__main__":
    unittest.main()
