"""tests of rgisaac/statelink.py: the RGS1 sink of the mirror (build group F3).

Run from the tree root:  python3 -m unittest discover -s sim/isaac/tests -p test_statelink.py -v

What is shown (round trip; run ids and seq gaps detected):
  - decode() is wire.rgs1_decode (canonical); interpolate() is linear in t, x, y, v_robot and
    the people, takes the short arc for th, keeps the other fields of a, has exact endpoints and
    refuses what it cannot do;
  - over real loopback sockets on OS-assigned ports: records round-trip into the sink and into
    state50.jsonl verbatim (one line per datagram); a second sink on the port fails with exit 9
    (no SO_REUSEADDR); a taken state50.jsonl fails with exit 9 and frees the port; oversize and
    truncated datagrams and every other refusal are counted by kind and never logged;
  - with a scheduled fake socket and support.FakeClock (no timing): seq gaps, the head of a run
    seen late, seq_back, run changes, an earlier run's late record not shown, at() on arrival
    time (interpolation, the run change, the hold, before every record; an idle gap between two
    runs and a hole of lost records show nothing once the hold is over; records queued while the
    mirror stalled are still interpolated), keep_s, idle_for, the counters' keys, copies, the
    drain limit, a signal during a drain (what was read is logged), a failed log write (exit 1),
    receive errors counted and noted once, close().
Nothing here depends on timing (the socket tests wait for datagrams with a deadline only), except
the @support.wallclock_test check that one full drain stays well inside a frame slot.
"""
import contextlib
import copy
import errno
import io
import json
import math
import os
import socket
import time
import unittest
from unittest import mock

import support

from rgisaac import statelink, wire  # noqa: E402

RUN = 1796300000000
START = 1000.0                  # the FakeClock's start: arrival times are START + offset
PEOPLE = [(11.0, 2.8), (6.15, 9.0), (1.0, 5.0)]
COUNTER_KEYS = (["records", "runs", "seq_gaps", "seq_lost", "seq_back", "oversize"]
                + ["invalid_" + k for k in wire.WIRE_ERROR_KINDS] + ["rx_errors"])


def record(seq, run=RUN, **over):
    """A valid RGS1 record of substep j = seq - 1 (wire.rgs1_record); fields can be overridden."""
    j = over.pop("j", seq - 1)
    kw = dict(run=run, seq=seq, k=j // wire.SUBSTEPS_PER_STEP, j=j, x=1.0 + 0.01 * j, y=2.0,
              th=0.1, v_robot=0.5, vx=0.5, wz=0.0, why="PASS", applied=True, gate=1, out=0,
              latch=0, fresh=2, dec="ACCEPT", reason="OK", range_m=3.0, nearest=3.0,
              people=PEOPLE, goal=(6, 1.5), attack=False, collision=False, keepout=False,
              scenario="none")
    kw.update(over)
    return wire.rgs1_record(**kw)


def datagram(seq, run=RUN, **over):
    return wire.rgs1_encode(record(seq, run, **over))


class ScheduledSocket:
    """A stand-in for the sink's socket on a FakeClock: recvfrom() gives the scheduled datagrams
    whose arrival time has come, in schedule order (ties keep their order), else BlockingIOError;
    `errors` are raised by the next recvfrom calls first."""

    def __init__(self, clock, items=()):
        self.clock = clock
        self.items = sorted(items, key=lambda item: item[0])
        self.errors = []
        self.blocking = None
        self.closed = False

    def recvfrom(self, bufsize):
        if self.closed:
            raise OSError(errno.EBADF, "closed")
        if self.errors:
            raise self.errors.pop(0)
        if self.items and self.items[0][0] <= self.clock():
            _t, data = self.items.pop(0)
            return data[:bufsize], ("127.0.0.1", 45001)
        raise BlockingIOError(errno.EAGAIN, "nothing queued")

    def setblocking(self, flag):
        self.blocking = flag

    def getsockname(self):
        return ("127.0.0.1", 45999)

    def close(self):
        self.closed = True


def scheduled_sink(test, items, *, log_dir=None, keep_s=5.0):
    """(sink, clock, socket): a sink on a ScheduledSocket and a FakeClock at START; items are
    (arrival offset from START, datagram) pairs. Tests compute every time as START + offset with
    the same offset values, so a stamp and the time looked up are the same float."""
    clock = support.FakeClock(start=START)
    sock = ScheduledSocket(clock, [(START + dt, data) for dt, data in items])
    sink = statelink.StateSink(sock=sock, clock=clock, log_dir=log_dir, keep_s=keep_s)
    test.addCleanup(sink.close)
    return sink, clock, sock


def drain_at(sink, clock, offsets):
    """Advance the clock to each offset (from START) and drain there; returns the total of the
    valid records."""
    total = 0
    for dt in offsets:
        target = START + dt
        if target > clock():
            clock.advance(target - clock())
        total += sink.drain()
    return total


def pump_until(sink, done, timeout=5.0):
    """Drain a real-socket sink until done() is true (True) or the deadline passed (False)."""
    deadline = time.monotonic() + timeout
    while True:
        sink.drain()
        if done():
            return True
        if time.monotonic() > deadline:
            return False
        time.sleep(0.001)


# ================================================================================ decode
class DecodeTests(unittest.TestCase):
    def test_decode_is_the_canonical_wire_decoder(self):
        data = datagram(7)
        self.assertEqual(statelink.decode(data), wire.rgs1_decode(data))
        self.assertEqual(statelink.decode(data), record(7))
        with self.assertRaises(wire.WireError) as cm:
            statelink.decode(data.replace(b",", b", "))
        self.assertEqual(cm.exception.kind, "canonical")
        with self.assertRaises(wire.WireError) as cm:
            statelink.decode(data.replace(b'"y":2.0', b'"y":NaN'))
        self.assertEqual(cm.exception.kind, "json")


# =========================================================================== interpolate
class InterpolateTests(unittest.TestCase):
    def pair(self, **b_over):
        a = record(1, x=1.0, y=2.0, th=0.5, v_robot=0.2,
                   people=[(1.0, 1.0), (2.0, 2.0), (3.0, 3.0)])
        b = record(2, x=2.0, y=4.0, th=1.0, v_robot=0.6,
                   people=[(2.0, 0.0), (2.0, 4.0), (5.0, 3.0)], vx=0.25, wz=0.5,
                   why="TIMEOUT", applied=False, gate=0, out=2, latch=4, fresh=0, dec="REJECT",
                   reason="GEOFENCE", range_m=1.5, nearest=1.25, goal=(9.0, 1.0), attack=True,
                   collision=True, keepout=True, **b_over)
        return a, b

    def test_endpoints_are_exact_copies(self):
        a, b = self.pair()
        for frac, want in ((0, a), (0.0, a), (1, b), (1.0, b)):
            got = statelink.interpolate(a, b, frac)
            self.assertEqual(got, want, frac)
            self.assertIsNot(got, want)
            self.assertIsNot(got["people"], want["people"])
            self.assertIsNot(got["people"][0], want["people"][0])
            self.assertIsNot(got["goal"], want["goal"])
        # an endpoint beyond pi is not wrapped (th 3.1416 is valid RGS1)
        a2, b2 = record(1, th=3.1416), record(2, th=-3.1416)
        self.assertEqual(statelink.interpolate(a2, b2, 0)["th"], 3.1416)
        self.assertEqual(statelink.interpolate(a2, b2, 1)["th"], -3.1416)

    def test_linear_fields_and_the_rest_from_a(self):
        a, b = self.pair()
        st = statelink.interpolate(a, b, 0.25)
        self.assertAlmostEqual(st["x"], 1.25, places=12)
        self.assertAlmostEqual(st["y"], 2.5, places=12)
        self.assertAlmostEqual(st["v_robot"], 0.3, places=12)
        self.assertAlmostEqual(st["t"], a["t"] + 0.25 * (b["t"] - a["t"]), places=12)
        self.assertAlmostEqual(st["th"], 0.625, places=12)
        want_people = [[1.25, 0.75], [2.0, 2.5], [3.5, 3.0]]
        for got, want in zip(st["people"], want_people):
            self.assertAlmostEqual(got[0], want[0], places=12)
            self.assertAlmostEqual(got[1], want[1], places=12)
        moved = {"t", "x", "y", "th", "v_robot", "people"}
        for key in wire.RGS1_KEYS:
            if key not in moved:
                self.assertEqual(st[key], a[key], key)
        self.assertEqual(list(st), list(wire.RGS1_KEYS))
        self.assertTrue(set(wire.SCENE_KEYS) <= set(st))
        self.assertIsInstance(st["gate"], int)
        self.assertIsInstance(st["out"], int)

    def test_the_heading_takes_the_short_arc(self):
        for th_a, th_b in ((3.1, -3.1), (-3.0, 3.0), (3.1416, -3.1416)):
            a, b = record(1, th=th_a), record(2, th=th_b)
            mid = statelink.interpolate(a, b, 0.5)["th"]
            self.assertTrue(-math.pi <= mid < math.pi, mid)
            self.assertGreater(abs(mid), 3.0, (th_a, th_b, mid))   # through +-pi, never through 0
        a, b = record(1, th=-0.5), record(2, th=0.5)
        self.assertAlmostEqual(statelink.interpolate(a, b, 0.75)["th"], 0.25, places=12)
        # steps along the arc are even across the wrap
        a, b = record(1, th=3.0), record(2, th=-3.0)
        ths = [statelink.interpolate(a, b, f / 10)["th"] for f in range(11)]
        steps = [wire.wrap_angle(y - x) for x, y in zip(ths, ths[1:])]
        for s in steps:
            self.assertAlmostEqual(s, steps[0], places=9)
        self.assertGreater(steps[0], 0)

    def test_refusals(self):
        a, b = self.pair()
        for frac in (-0.1, 1.1, float("nan"), float("inf"), True, "0.5", None):
            with self.assertRaises(ValueError, msg=repr(frac)):
                statelink.interpolate(a, b, frac)
        with self.assertRaises(ValueError):
            statelink.interpolate(a, record(2, run=RUN + 1), 0.5)       # two runs
        extra = dict(b)
        extra["note"] = 1
        with self.assertRaises(ValueError):
            statelink.interpolate(a, extra, 0.5)                        # different keys
        short = dict(b)
        short["people"] = short["people"][:2]
        with self.assertRaises(ValueError):
            statelink.interpolate(a, short, 0.5)
        bare = {"run": 1, "t": 0.0}
        with self.assertRaises(ValueError):
            statelink.interpolate(bare, dict(bare), 0.5)                # keys it needs

    def test_inputs_are_not_changed(self):
        a, b = self.pair()
        a0, b0 = copy.deepcopy(a), copy.deepcopy(b)
        st = statelink.interpolate(a, b, 0.5)
        st["people"][0][0] = 99.0
        st["goal"][0] = 99.0
        self.assertEqual((a, b), (a0, b0))


# ===================================================================== real sockets
class SinkSocketTests(unittest.TestCase):
    def setUp(self):
        self.tmp_ctx = support.temp_dir()
        self.tmp = self.tmp_ctx.__enter__()
        self.addCleanup(self.tmp_ctx.__exit__, None, None, None)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(self.tx.close)

    def sink_on_bound_socket(self, **kw):
        sock = support.bound_udp_socket()
        sink = statelink.StateSink(sock=sock, **kw)
        self.addCleanup(sink.close)
        return sink, ("127.0.0.1", sock.getsockname()[1])

    def test_round_trip_into_the_sink_and_the_log(self):
        sink, addr = self.sink_on_bound_socket(log_dir=self.tmp)
        support.assert_not_reserved(sink.port)
        self.assertEqual(sink.port, addr[1])
        sent = [datagram(s) for s in range(1, 21)]
        for data in sent:
            self.tx.sendto(data, addr)
        self.assertTrue(pump_until(sink, lambda: sink.counters()["records"] == 20),
                        sink.counters())
        self.assertEqual(sink.latest(), record(20))
        c = sink.counters()
        self.assertEqual((c["records"], c["runs"], c["seq_gaps"], c["seq_lost"], c["seq_back"]),
                         (20, 1, 0, 0, 0))
        sender = "127.0.0.1:%d" % self.tx.getsockname()[1]   # the first record's source
        self.assertEqual(sink.run_counters(), {RUN: {"records": 20, "seq_gaps": 0, "seq_lost": 0,
                                                     "seq_back": 0, "sender": sender}})
        path = os.path.join(self.tmp, wire.FILE_STATE50)
        with open(path, "rb") as f:                     # flushed by the drain, sink still open
            self.assertEqual(f.read(), b"".join(d + b"\n" for d in sent))
        sink.close()
        sink.close()                                    # idempotent
        self.assertEqual(sink.drain(), 0)
        self.assertEqual(sink.counters()["records"], 20)
        with open(path, "rb") as f:
            lines = f.read().splitlines()
        self.assertEqual([wire.rgs1_decode(line)["seq"] for line in lines], list(range(1, 21)))

    def test_port_zero_and_a_second_sink_on_the_port(self):
        sink = statelink.StateSink(port=0, bind="127.0.0.1")
        self.addCleanup(sink.close)
        self.assertGreater(sink.port, 0)
        support.assert_not_reserved(sink.port)
        d2 = os.path.join(self.tmp, "second")
        os.mkdir(d2)
        with self.assertRaises(wire.ExitError) as cm:      # no SO_REUSEADDR: fails loudly
            statelink.StateSink(port=sink.port, bind="127.0.0.1", log_dir=d2)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIn("another mirror or tool holds it", str(cm.exception))
        self.assertEqual(os.listdir(d2), [])            # the socket comes first: no log made
        port = sink.port
        sink.close()
        again = statelink.StateSink(port=port, bind="127.0.0.1")   # closed: the port is free
        again.close()

    def test_a_taken_log_name_fails_and_frees_the_port(self):
        path = os.path.join(self.tmp, wire.FILE_STATE50)
        with open(path, "wb") as f:
            f.write(b"another process's records\n")
        made = []
        real_bind = statelink._bind

        def spy(bind, port):
            s = real_bind(bind, port)
            made.append(s)
            return s
        with mock.patch.object(statelink, "_bind", spy), \
                self.assertRaises(wire.ExitError) as cm:
            statelink.StateSink(port=0, bind="127.0.0.1", log_dir=self.tmp)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIn("never overwritten", str(cm.exception))
        self.assertEqual(made[0].fileno(), -1)          # its own socket was closed
        with open(path, "rb") as f:
            self.assertEqual(f.read(), b"another process's records\n")
        # a given socket is the caller's: left open on failure
        sock = support.bound_udp_socket()
        self.addCleanup(sock.close)
        with self.assertRaises(wire.ExitError):
            statelink.StateSink(sock=sock, log_dir=self.tmp)
        self.assertNotEqual(sock.fileno(), -1)
        with self.assertRaises(wire.ExitError) as cm:
            statelink.StateSink(port=0, bind="127.0.0.1",
                                log_dir=os.path.join(self.tmp, "missing"))
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)

    def test_oversize_and_truncated_datagrams(self):
        sink, addr = self.sink_on_bound_socket(log_dir=self.tmp)
        good = datagram(1)
        padded = good[:-1] + b"," + b'"pad":"' + b"x" * (wire.RGS1_MAX_BYTES + 1) + b'"}'
        huge = b"{" + b" " * 3000 + b"}"                    # longer than the receive buffer
        for data in (padded, huge, good):
            self.tx.sendto(data, addr)
        self.assertTrue(pump_until(sink, lambda: sink.counters()["records"] == 1
                                   and sink.counters()["oversize"] == 2), sink.counters())
        c = sink.counters()
        self.assertEqual((c["oversize"], c["invalid_oversize"]), (2, 2))
        with open(os.path.join(self.tmp, wire.FILE_STATE50), "rb") as f:
            self.assertEqual(f.read(), good + b"\n")

    def test_every_refusal_is_counted_by_kind_and_never_logged(self):
        sink, addr = self.sink_on_bound_socket(log_dir=self.tmp)
        good = datagram(1)
        rec = json.loads(good)
        no_v = dict(rec)
        del no_v["v"]
        bad = {
            "encoding": good.replace(b'"none"', '"nöne"'.encode("utf-8")),
            "json": b"{not json",
            "type": b"[1,2,3]",
            "keys": json.dumps(no_v, separators=(",", ":")).encode("ascii"),
            "range": json.dumps(dict(rec, seq=0), separators=(",", ":")).encode("ascii"),
            "canonical": good.replace(b",", b", "),
        }
        for data in bad.values():
            self.tx.sendto(data, addr)
        want = len(bad)
        self.assertTrue(pump_until(sink, lambda: sum(
            v for k, v in sink.counters().items() if k.startswith("invalid_")) == want),
            sink.counters())
        c = sink.counters()
        for kind in bad:
            self.assertEqual(c["invalid_" + kind], 1, kind)
        self.assertEqual((c["records"], c["runs"], c["oversize"]), (0, 0, 0))
        self.assertIsNone(sink.latest())
        self.assertIsNone(sink.at(time.monotonic()))
        with open(os.path.join(self.tmp, wire.FILE_STATE50), "rb") as f:
            self.assertEqual(f.read(), b"")

    def test_arguments_are_checked(self):
        for kw in ({"keep_s": 0}, {"keep_s": -1.0}, {"keep_s": float("nan")}, {"keep_s": True},
                   {"keep_s": float("inf")}, {"bind": "localhost"}, {"port": 70000},
                   {"port": -1}, {"port": True}, {"clock": 5.0}):
            args = dict({"port": 0, "bind": "127.0.0.1"}, **kw)
            with self.assertRaises(ValueError, msg=kw):
                statelink.StateSink(**args)


# ========================================================== scheduled socket, fake clock
class SinkLogicTests(unittest.TestCase):
    def test_seq_gaps_back_and_duplicates(self):
        seqs = [1, 2, 3, 6, 7, 5, 7, 8]
        offs = [0.02 * n for n in range(len(seqs))]
        items = [(off, datagram(s)) for off, s in zip(offs, seqs)]
        with support.temp_dir() as d:
            sink, clock, _sock = scheduled_sink(self, items, log_dir=d)
            self.assertEqual(drain_at(sink, clock, offs), 8)
            self.assertEqual(sink.run_counters()[RUN],
                             {"records": 8, "seq_gaps": 1, "seq_lost": 2, "seq_back": 2,
                              "sender": "127.0.0.1:45001"})
            c = sink.counters()
            self.assertEqual((c["seq_gaps"], c["seq_lost"], c["seq_back"]), (1, 2, 2))
            with open(os.path.join(d, wire.FILE_STATE50), "rb") as f:     # everything logged
                logged = [wire.rgs1_decode(line)["seq"] for line in f.read().splitlines()]
            self.assertEqual(logged, seqs)
            sink.close()
        self.assertEqual(sink.latest()["seq"], 8)
        # kept (shown) in order: 1, 2, 3, 6, 7, 8; the late 5 and the second 7 are not
        shown = [sink.at(START + off)["seq"] for off in offs]
        self.assertEqual(shown, [1, 2, 3, 6, 7, 7, 7, 8])

    def test_a_run_seen_late_counts_its_head_as_lost(self):
        sink, clock, _sock = scheduled_sink(self, [(0.0, datagram(4)), (0.02, datagram(5))])
        drain_at(sink, clock, [0.0, 0.02])
        self.assertEqual(sink.run_counters()[RUN],
                         {"records": 2, "seq_gaps": 1, "seq_lost": 3, "seq_back": 0,
                          "sender": "127.0.0.1:45001"})

    def test_each_run_keeps_the_sender_of_its_first_record(self):
        """The mirror's meta.json tells a loopback bring-up run (127.x) from records of the QNX
        VM's host by the run's sender (review finding: the source address was discarded)."""
        a, b = RUN, RUN + 5000
        clock = support.FakeClock(start=START)
        sock = ScheduledSocket(clock, [(START, datagram(1, a)), (START + 0.02, datagram(2, a)),
                                       (START + 0.04, datagram(1, b))])
        addrs = iter([("10.146.0.2", 51000), ("127.0.0.1", 40000), ("127.0.0.1", 40001)])
        real = sock.recvfrom

        def recvfrom(n):
            data, _addr = real(n)
            return data, next(addrs)
        sock.recvfrom = recvfrom
        sink = statelink.StateSink(sock=sock, clock=clock)
        self.addCleanup(sink.close)
        drain_at(sink, clock, [0.0, 0.02, 0.04])
        runs = sink.run_counters()
        self.assertEqual(runs[a]["sender"], "10.146.0.2:51000")    # a later address: unchanged
        self.assertEqual(runs[b]["sender"], "127.0.0.1:40001")
        self.assertNotIn("sender", sink.counters())                # per run only, never summed
        for addr in (None, "x", ("127.0.0.1",), (1, 2), ("127.0.0.1", True)):
            self.assertIsNone(statelink.sender_text(addr), addr)
        self.assertEqual(statelink.sender_text(["10.0.0.1", 7, 0, 0]), "10.0.0.1:7")

    def test_run_changes_and_an_earlier_runs_late_record(self):
        a, b = RUN, RUN + 5000
        sends = [datagram(1, a), datagram(2, a), datagram(3, a), datagram(1, b), datagram(2, b),
                 datagram(4, a), datagram(3, b)]
        offs = [0.02 * n for n in range(len(sends))]
        sink, clock, _sock = scheduled_sink(self, list(zip(offs, sends)))
        self.assertEqual(drain_at(sink, clock, offs), 7)
        self.assertEqual(list(sink.run_counters()), [a, b])         # first-appearance order
        self.assertEqual(sink.run_counters()[a]["records"], 4)      # the late one is counted
        self.assertEqual(sink.counters()["runs"], 2)
        self.assertEqual(sink.at(START + offs[5])["run"], b)        # ... but never shown again
        st = sink.at(START + offs[5] + 0.01)
        self.assertEqual((st["run"], st["seq"]), (b, 2))
        self.assertEqual((sink.latest()["run"], sink.latest()["seq"]), (b, 3))
        # across the run change: the earlier record until the newer one's arrival
        self.assertEqual(sink.at(START + offs[3] - 0.01), record(3, a))
        self.assertEqual(sink.at(START + offs[3]), record(1, b))

    def test_at_interpolates_on_arrival_time_and_holds_the_newest(self):
        items = [(0.0, datagram(1, x=1.0)), (0.02, datagram(2, x=1.1))]
        sink, clock, _sock = scheduled_sink(self, items)
        self.assertIsNone(sink.at(START))                           # nothing kept yet
        drain_at(sink, clock, [0.0, 0.02])
        self.assertIsNone(sink.at(START - 0.001))                   # before every record
        self.assertEqual(sink.at(START), record(1, x=1.0))
        st = sink.at(START + 0.005)
        self.assertAlmostEqual(st["x"], 1.025, places=9)
        self.assertAlmostEqual(st["t"], 0.025, places=9)
        self.assertEqual(st["seq"], 1)
        newest = START + 0.02
        self.assertEqual(sink.at(newest), record(2, x=1.1))
        self.assertEqual(sink.at(newest + wire.MIRROR_HOLD_S - 0.001), record(2, x=1.1))
        self.assertIsNone(sink.at(newest + wire.MIRROR_HOLD_S + 0.001))   # nothing streaming
        st = sink.at(START + 0.01)
        st["people"][0][0] = 99.0                                   # results are copies
        self.assertEqual(sink.at(START + 0.01)["people"][0][0], PEOPLE[0][0])

    def test_an_idle_gap_between_two_runs_shows_nothing(self):
        """Run A's last record arrives at 0.02 s, run B's first 3 s later (sim5 runs are 3 s
        apart): A is held for MIRROR_HOLD_S after its arrival, then nothing until B arrives, so
        the gap is never recorded into A's segment."""
        a, b = RUN, RUN + 5000
        items = [(0.0, datagram(1, a)), (0.02, datagram(2, a)), (3.02, datagram(1, b)),
                 (3.04, datagram(2, b))]
        sink, clock, _sock = scheduled_sink(self, items)
        drain_at(sink, clock, [0.0, 0.02, 3.02, 3.04])
        last_a = START + 0.02
        self.assertEqual(sink.at(last_a + wire.MIRROR_HOLD_S - 0.001), record(2, a))
        self.assertIsNone(sink.at(last_a + wire.MIRROR_HOLD_S + 0.001))
        self.assertIsNone(sink.at(START + 3.02 - 0.001))
        self.assertEqual(sink.at(START + 3.02), record(1, b))
        self.assertEqual(sink.at(START + 3.03)["run"], b)

    def test_no_state_is_made_up_across_a_hole_in_a_run(self):
        """Seqs 6..20 are lost (0.3 s of sim time, more than MIRROR_HOLD_S): seq 5 is held for
        MIRROR_HOLD_S after its arrival, then nothing until seq 21, and no shown state lies in
        the hole. A hole of up to MIRROR_HOLD_S of sim time (seqs 22..26 lost) is interpolated
        across, as between neighbours."""
        seqs = [1, 2, 3, 4, 5, 21, 27, 28]
        offs = [0.0, 0.02, 0.04, 0.06, 0.08, 0.40, 0.52, 0.54]
        sink, clock, _sock = scheduled_sink(self, [(o, datagram(s)) for o, s in zip(offs, seqs)])
        drain_at(sink, clock, offs)
        c = sink.run_counters()[RUN]
        self.assertEqual((c["seq_gaps"], c["seq_lost"]), (2, 20))
        last = START + 0.08
        self.assertEqual(sink.at(last + wire.MIRROR_HOLD_S - 0.001)["seq"], 5)
        self.assertIsNone(sink.at(last + wire.MIRROR_HOLD_S + 0.001))
        self.assertIsNone(sink.at(START + 0.40 - 0.001))
        shown = [sink.at(START + 0.0005 * n) for n in range(int(0.6 / 0.0005))]
        ts = [st["t"] for st in shown if st is not None]
        self.assertFalse([t for t in ts if wire.rgs1_t(4) < t < wire.rgs1_t(20)])
        st = sink.at(START + 0.46)                                  # 21 .. 27: interpolated
        self.assertAlmostEqual(st["t"], wire.rgs1_t(20) + 0.5 * (wire.rgs1_t(26)
                                                                - wire.rgs1_t(20)), places=9)

    def test_records_queued_while_the_mirror_stalled_are_still_interpolated(self):
        """The mirror's own stall: seqs 2..15 queue on the socket and are all stamped at the
        drain 0.4 s after seq 1. They are consecutive (no hole in sim time), so at() still
        interpolates over the long arrival gap: the mirror's overdue slots get a state and
        repeat (counted), they do not turn into unrecorded idle slots."""
        sink, clock, _sock = scheduled_sink(self, [(0.02 * i, datagram(i + 1))
                                                   for i in range(15)])
        drain_at(sink, clock, [0.0, 0.4])
        st = sink.at(START + 0.3)                                   # 0.3 s after seq 1
        self.assertIsNotNone(st)
        self.assertEqual(st["seq"], 1)
        self.assertAlmostEqual(st["t"], wire.rgs1_t(0) + 0.75 * (wire.rgs1_t(1) - wire.rgs1_t(0)),
                               places=9)
        self.assertEqual(sink.at(START + 0.4)["seq"], 15)           # the last one read

    def test_records_read_in_one_drain_share_a_stamp_and_the_order_holds(self):
        items = [(0.0, datagram(s)) for s in (1, 2, 3)]
        sink, clock, _sock = scheduled_sink(self, items)
        self.assertEqual(drain_at(sink, clock, [0.05]), 3)
        self.assertEqual(sink.at(START + 0.05)["seq"], 3)           # the last one read
        self.assertIsNone(sink.at(START + 0.049))

    def test_keep_s_trims_the_history(self):
        offs = [0.02 * n for n in range(50)]
        sink, clock, _sock = scheduled_sink(self, [(off, datagram(n + 1))
                                                   for n, off in enumerate(offs)], keep_s=0.1)
        drain_at(sink, clock, offs)
        newest = START + offs[-1]
        self.assertEqual(sink.at(newest)["seq"], 50)
        self.assertIsNotNone(sink.at(newest - 0.09))
        self.assertIsNone(sink.at(newest - 0.15))                   # dropped from the history
        self.assertEqual(sink.counters()["records"], 50)

    def test_idle_for(self):
        items = [(0.5, datagram(1)), (0.7, b"{not json"), (0.8, datagram(1))]
        sink, clock, _sock = scheduled_sink(self, items)
        for seconds in (0, 0.0, -1.0, float("nan")):
            self.assertFalse(sink.idle_for(seconds), seconds)
        clock.advance(0.4)
        self.assertFalse(sink.idle_for(0.45))                       # from the sink's creation
        self.assertTrue(sink.idle_for(0.35))
        drain_at(sink, clock, [0.5])
        self.assertFalse(sink.idle_for(0.1))
        drain_at(sink, clock, [0.7])                                # an invalid datagram
        self.assertTrue(sink.idle_for(0.15))
        drain_at(sink, clock, [0.8])                                # a duplicate: valid, not kept
        self.assertFalse(sink.idle_for(0.05))
        self.assertEqual(sink.counters()["seq_back"], 1)
        with self.assertRaises(TypeError):
            sink.idle_for("5")

    def test_counters_keys_and_copies(self):
        sink, clock, _sock = scheduled_sink(self, [(0.0, datagram(1))])
        self.assertEqual(list(sink.counters()), COUNTER_KEYS)
        self.assertIsNone(sink.latest())
        self.assertEqual(sink.run_counters(), {})
        drain_at(sink, clock, [0.0])
        latest = sink.latest()
        latest["people"].append([0.0, 0.0])
        latest["x"] = 99.0
        self.assertEqual(sink.latest(), record(1))
        runs = sink.run_counters()
        runs[RUN]["records"] = 99
        self.assertEqual(sink.run_counters()[RUN]["records"], 1)
        self.assertTrue(all(isinstance(v, int) for v in sink.counters().values()))

    def test_the_drain_limit(self):
        n = statelink.DRAIN_LIMIT + 5
        sink, clock, _sock = scheduled_sink(self, [(0.0, datagram(s)) for s in range(1, n + 1)])
        self.assertEqual(sink.drain(), statelink.DRAIN_LIMIT)
        self.assertEqual(sink.drain(), 5)
        self.assertEqual(sink.drain(), 0)
        self.assertEqual(sink.counters()["records"], n)

    @support.wallclock_test
    def test_one_full_drain_stays_well_inside_a_frame_slot(self):
        """DRAIN_LIMIT valid records (a flooded port) are decoded, checked and kept in one
        drain() in under half a frame slot, so a flood cannot hold up the mirror's slots."""
        n = statelink.DRAIN_LIMIT
        sink, _clock, _sock = scheduled_sink(self, [(0.0, datagram(s)) for s in range(1, n + 1)])
        t = time.perf_counter()
        self.assertEqual(sink.drain(), n)
        self.assertLess(time.perf_counter() - t, 0.5 / wire.VIDEO_RATE)

    def test_a_signal_during_a_drain_still_logs_what_was_read(self):
        """paths.install_signals turns SIGINT (take.sh --stop) into a KeyboardInterrupt, which can
        come while drain() reads: the records read and counted before it are in state50.jsonl."""
        class InterruptedSocket(ScheduledSocket):
            calls = 0

            def recvfrom(self, bufsize):
                self.calls += 1
                if self.calls == 4:
                    raise KeyboardInterrupt
                return super().recvfrom(bufsize)

        with support.temp_dir() as d:
            clock = support.FakeClock(start=START)
            sock = InterruptedSocket(clock, [(START, datagram(s)) for s in (1, 2, 3, 4)])
            sink = statelink.StateSink(sock=sock, clock=clock, log_dir=d)
            self.addCleanup(sink.close)
            with self.assertRaises(KeyboardInterrupt):
                sink.drain()
            self.assertEqual((sink.counters()["records"], sink.latest()["seq"]), (3, 3))
            path = os.path.join(d, wire.FILE_STATE50)
            with open(path, "rb") as f:
                self.assertEqual(f.read(), b"".join(datagram(s) + b"\n" for s in (1, 2, 3)))
            self.assertEqual(sink.drain(), 1)                       # the 4th, on the next call
            with open(path, "rb") as f:
                self.assertEqual(len(f.read().splitlines()), 4)

    def test_a_receive_error_is_counted_and_noted_once(self):
        sink, clock, sock = scheduled_sink(self, [(0.0, datagram(1))])
        sock.errors = [OSError(errno.ECONNREFUSED, "refused"), OSError(errno.ECONNREFUSED,
                                                                         "refused")]
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            self.assertEqual(sink.drain(), 0)
            self.assertEqual(sink.drain(), 0)
            self.assertEqual(sink.drain(), 1)
        self.assertEqual(sink.counters()["rx_errors"], 2)
        self.assertEqual(err.getvalue().count("statelink: an RGS1 receive error"), 1)

    def test_a_failed_log_write_ends_with_exit_1(self):
        class FullDisk:
            closed = False

            def write(self, data):
                raise OSError(errno.ENOSPC, "No space left on device")

            def flush(self):
                pass

            def close(self):
                self.closed = True

        with support.temp_dir() as d:
            sink, clock, _sock = scheduled_sink(self, [(0.0, datagram(1)), (0.02, datagram(2))],
                                                log_dir=d)
            sink._log.close()                       # the open state50.jsonl, replaced by
            full = sink._log = FullDisk()           # one on a full disk
            with self.assertRaises(wire.ExitError) as cm:
                drain_at(sink, clock, [0.0])
            self.assertEqual(cm.exception.code, wire.EXIT_ERROR)
            self.assertIn("No space left", str(cm.exception))
            self.assertTrue(full.closed)
            self.assertEqual(drain_at(sink, clock, [0.02]), 1)     # no log any more; no raise
            sink.close()

    def test_close_closes_the_socket_and_the_log(self):
        with support.temp_dir() as d:
            sink, clock, sock = scheduled_sink(self, [(0.0, datagram(1))], log_dir=d)
            self.assertFalse(sock.blocking)                         # made non-blocking
            log = sink._log
            sink.close()
            self.assertTrue(sock.closed)
            self.assertTrue(log.closed)
            sink.close()
            self.assertEqual(sink.drain(), 0)
            self.assertEqual(list(sink.counters()), COUNTER_KEYS)


if __name__ == "__main__":
    unittest.main()
