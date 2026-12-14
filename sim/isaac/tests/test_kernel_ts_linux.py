"""Kernel arrival stamps through plant.RxBuffer on a real Linux socket (build group L1):
SO_TIMESTAMPNS is set on the socket, recvmsg delivers the SCM_TIMESTAMPNS struct timespec, and
RxBuffer converts it to monotonic s with one offset per drain.

Pass criterion: on loopback, every stamp lies within 1 ms of its send, also when the socket is
drained 30 ms or more after the send (a drain stamp would show that delay).

Skipped on macOS, which has no SO_TIMESTAMPNS; tests/test_plant.py covers the same code path there
with a fake socket. Run it on the rg-isaac host and inside the Isaac container (where it checks
SO_TIMESTAMPNS in the container's Python and the effective SO_RCVBUF):
    python3 -m unittest discover -s sim/isaac/tests -p test_kernel_ts_linux.py -v
The stall test also needs RG_WALLCLOCK_TESTS=1 (an idle host).
"""
import socket
import time
import unittest

import support  # noqa: F401  (sys.path)

import rg_bridge as rg  # noqa: E402
from rgisaac import plant, wire  # noqa: E402
from test_plant import GateThread, RecordingRx, drain_until, frame, reference  # noqa: E402

RMEM_MAX = "/proc/sys/net/core/rmem_max"


@support.linux_only
class KernelStampTests(unittest.TestCase):
    def setUp(self):
        self.logs = []
        self.tx = support.bound_udp_socket()
        self.addCleanup(self.tx.close)

    def rxbuf(self):
        rxb = plant.RxBuffer(sock=support.bound_udp_socket(), log=self.logs.append)
        self.addCleanup(rxb.close)
        support.assert_not_reserved(rxb.port)
        self.assertFalse(rxb._sock.getblocking())      # checked before any drain could block
        return rxb

    def send(self, rxb, seq):
        """Send LIVE PASS datagram `seq` to rxb; returns the monotonic bracket of the sendto."""
        t1 = time.monotonic()
        self.tx.sendto(rg.pack_motor(frame("pass", seq)), ("127.0.0.1", rxb.port))
        return t1, time.monotonic()

    def test_the_socket_is_set_up_for_kernel_stamps(self):
        rxb = self.rxbuf()
        self.assertTrue(plant.kernel_stamps_supported())
        self.assertEqual(rxb.stamp_source, "kernel")
        self.assertNotEqual(rxb._sock.getsockopt(socket.SOL_SOCKET, plant._so_timestampns()), 0)
        self.assertIn("arrival stamps kernel", self.logs[0])

    def test_stamps_are_within_1_ms_of_the_send_on_loopback(self):
        rxb = self.rxbuf()
        brackets = []
        for seq in range(1, 21):
            brackets.append(self.send(rxb, seq))
            time.sleep(0.005)
        time.sleep(0.030)               # drained 30 ms after the last send at the earliest
        t_drain = time.monotonic()
        got = drain_until(rxb, 20)
        self.assertEqual([g.data for g in got],
                         [rg.pack_motor(frame("pass", seq)) for seq in range(1, 21)])
        for (t1, t2), g in zip(brackets, got):
            self.assertEqual(g.stamp, "kernel")
            self.assertGreaterEqual(g.rx, t1 - 0.001)
            self.assertLessEqual(g.rx, t2 + 0.001)
            self.assertLess(g.rx, t_drain - 0.025)      # the arrival, not the drain
        n = rxb.counters()
        self.assertEqual((n["rx"], n["kernel_stamps"], n["drain_stamps"], n["rx_errors"]),
                         (20, 20, 0, 0))
        self.assertEqual(rxb.stamp_source, "kernel")    # every datagram got its kernel stamp

    def test_the_effective_receive_buffer(self):
        # G1 check: on rg-isaac after vm/bootstrap.sh (rmem_max 4 MiB): 2 MiB effective, and no
        # rmem_max warning in the start line
        try:
            with open(RMEM_MAX) as f:
                rmem_max = int(f.read().strip())
        except (OSError, ValueError) as e:
            self.skipTest("cannot read %s: %s" % (RMEM_MAX, e))
        rxb = self.rxbuf()
        want = 2 * min(wire.RCVBUF_REQUEST, rmem_max)   # Linux doubles the capped request
        self.assertEqual(rxb.rcvbuf_effective, want)
        self.assertIn("effective %d B" % want, self.logs[0])
        # warned exactly when rmem_max cut the request (also between half the request and it,
        # where the doubled value still exceeds the request)
        self.assertEqual("rmem_max" in self.logs[0], rmem_max < wire.RCVBUF_REQUEST)

    def test_a_late_drain_keeps_the_arrival_times(self):
        # 30 datagrams 10 ms apart, all drained at once afterwards: with kernel stamps the
        # virtual-time plant still sees them 10 ms apart (drain stamps would all be equal and
        # later than every deadline: NO_STREAM throughout)
        rxb = self.rxbuf()
        first = None
        for seq in range(1, 31):
            t1, _t2 = self.send(rxb, seq)
            first = t1 if first is None else first
            time.sleep(0.010)
        time.sleep(0.040)
        rec = RecordingRx(rxb)
        vp = plant.VirtualTimePlant(rg.MotorStream("127.0.0.1"), rec)
        dues = [first - 0.005 + j * wire.SUBSTEP_S for j in range(16)]
        cmds = [vp.substep(d) for d in dues]
        self.assertEqual(len(rec.items), 30)
        rxs = [g.rx for g in rec.items]
        self.assertEqual(rxs, sorted(rxs))
        self.assertGreater(rxs[-1] - rxs[0], 0.28)      # the send spacing (>= 290 ms), kept
        self.assertEqual(cmds, reference(rec.items, dues, src="127.0.0.1")[0])
        self.assertEqual(cmds[0].why, "NO_STREAM")      # before the first send
        self.assertIn("PASS", [c.why for c in cmds])
        self.assertEqual(vp.counters()["stamp_back"], 0)
        self.assertEqual(rxb.stamp_source, "kernel")

    @support.wallclock_test
    def test_a_gate_stream_through_40_ms_stalls_stays_pass(self):
        # kernel stamps keep each datagram's arrival, so a loop that drains 40 ms late applies
        # what an on-time plant would: every substep after the first confirmation is PASS (with
        # drain stamps each stall costs a VALID_EXPIRED substep)
        rxb = self.rxbuf()
        rec = RecordingRx(rxb)
        stream = rg.MotorStream("127.0.0.1")
        cmds, dues = [], []
        with GateThread(rxb.port):
            time.sleep(0.05)
            rxb.drain()
            vp = plant.VirtualTimePlant(stream, rec)
            pacer = plant.Pacer()
            for k in range(300):
                pacer.wait(k)
                vp.pull()
                if k % 2 == 0:
                    dues.append(pacer.due(k))
                    cmds.append(vp.substep(dues[-1]))
                if k % 40 == 21:
                    time.sleep(0.040)
        self.assertEqual(cmds, reference(rec.items, dues, src="127.0.0.1")[0])
        self.assertEqual([c.why for c in cmds[2:]], ["PASS"] * (len(cmds) - 2))
        self.assertGreaterEqual(pacer.stats()["ticks_late"], 7)
        self.assertEqual(rxb.stamp_source, "kernel")


if __name__ == "__main__":
    unittest.main()
