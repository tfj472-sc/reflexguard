"""tests of fake_gate.py: the fake guard, the fake gate, the script, the log and the control role.

Run from the tree root:  python3 -m unittest discover -s sim/isaac/tests -p test_fake_gate.py -v

What is shown (CONTRACT.md section 6):
  - decisions equal rg_bridge.reference_decide (range valid 200 ms, robot at (0, 0)); the
    150 ms hold; REJECT/STOP leave nothing held;
  - the gate starts LATCHED START and re-arms after 2 ACCEPT/CLAMP decisions; 10 Hz accepted
    proposals then keep it LIVE PASS continuously, and rg_bridge.MotorStream applies PASS on
    every substep after the re-arm;
  - kill9 latches CLOSE_ABRUPT at once, the guard comes back R s later, and the gate re-arms
    after 2 ACCEPT/CLAMP decisions; `steady,kill9` acts per session (a 3 s gap starts one; the
    last token repeats; the gate is not reset between sessions);
  - LATCHED LEASE only when the alive guard's refresh stops for more than 25 ms;
  - the gate thread's loop itself: one RGM1 per 10 ms on an absolute grid, missed periods
    skipped and counted after a stall (never a burst), and the LEASE latch a long stall causes;
  - the RGM1 fields and bytes, the --jsonl lines, the counters, the threads and their stop;
    the guard and gate threads leave every note and log line to the writer thread;
  - amr_sim --actuation gate (a process) runs against the fake, as in the bring-up's L0
    loopback (every port OS-assigned, RG_STATE_UDP removed);
  - main(): --seconds, a signal (128 + N), the control role (DONE ok, the first failing batch's
    code, no ACK, the --seconds backstop), usage errors (2), setup errors (9).
Most tests drive the fake without its threads, on support.FakeClock, through its per-period
and per-datagram steps (_tick, _on_datagram, and _gate_loop with a clock-advancing event), so
nothing depends on timing; real loopback sockets on OS-assigned ports carry the datagrams. The
threaded tests assert no timing; the two tests whose results depend on the wall clock are
@support.wallclock_test. Decisions always go to a socket of the test (new_gate), never to the
fake's default port 47801.
"""
import argparse
import json
import os
import signal
import subprocess
import threading
import time
import unittest
from unittest import mock

import support

import rg_bridge as rg  # noqa: E402
from rgisaac import wire  # noqa: E402

fake_gate = support.load_entry("fake_gate")

P = wire.FAKE_GATE_PERIOD_S
SRC = ("127.0.0.1", 45001)      # where the proposals of the in-process tests come from (unbound)
NAMES = (lambda f: (rg.GATE_STATE_NAMES.get(f.state), rg.OUT_NAMES.get(f.out_reason),
                    rg.LATCH_NAMES.get(f.latch_reason)))
LIVE_PASS = ("LIVE", "PASS", "NONE")


def new_gate(test, **kw):
    """A FakeGate on an OS-assigned proposal port outside 47800-47821 (retried if the port was
    taken between the check and the bind); stopped at cleanup. Without decisions_to its RGD1
    datagrams go to a socket of this test (bound here, closed at cleanup), never to the
    fake's default (the proposal's source IP, port 47801: a reserved port, where a real
    receiver may listen); a test of that default passes decisions_to=None and sends nothing."""
    if "decisions_to" not in kw:
        sink = support.bound_udp_socket()
        test.addCleanup(sink.close)
        kw["decisions_to"] = sink.getsockname()
    for _ in range(20):
        port = support.free_udp_port()
        try:
            fg = fake_gate.FakeGate(listen=("127.0.0.1", port), **kw)
        except wire.ExitError:
            continue
        test.addCleanup(fg.stop)
        return fg
    raise AssertionError("no free proposal port after 20 tries")


class Rig:
    """The fake on a FakeClock, without threads: propose() is the guard's datagram path,
    tick() one gate period (then the clock advances 10 ms). Every RGM1 frame is kept with its
    time and fed to an rg_bridge.MotorStream (arrival = its send time); a substep is sampled
    after every second tick."""

    def __init__(self, test, script=(("steady",),), epoch=0x1001, jsonl=None, decisions=True):
        self.test = test
        self.fc = support.FakeClock(start=1000.0)
        self.notes = []
        self.plant = support.bound_udp_socket(timeout=2.0)
        test.addCleanup(self.plant.close)
        self.dec = support.bound_udp_socket(timeout=2.0) if decisions else None
        if self.dec is not None:
            test.addCleanup(self.dec.close)
        self.fg = new_gate(test, plant=self.plant.getsockname(),
                           decisions_to=None if self.dec is None else self.dec.getsockname(),
                           script=script, epoch=epoch, clock=self.fc,
                           ns_clock=self.fc.monotonic_ns, jsonl=jsonl, log=self.notes.append)
        self.seq = 0
        self.k = 0
        self.frames = []        # (t, MotorFrame)
        self.decisions = []     # (t, Decision)
        self.proposals = []     # t of every proposal
        self.stream = rg.MotorStream("127.0.0.1")
        self.cmds = []          # (t, PlantCmd)

    def tick(self):
        t = self.fc()
        f = self.fg._tick()
        self.frames.append((t, f))
        self.stream.ingest(rg.pack_motor(f), "127.0.0.1", t)
        if self.k % 2 == 1:
            self.cmds.append((t, self.stream.substep(now=t + 0.001)))
        self.k += 1
        self.fc.advance(P)
        return f

    def raw(self, vx=0.5, wz=0.0, age_s=0.0, source=rg.SRC_PLANNER, target=(3.0, 1.0)):
        self.seq += 1
        p = rg.Proposal(seq=self.seq, t_sent_ns=self.fc.monotonic_ns() - int(age_s * 1e9), vx=vx,
                        wz=wz, source=source, target_x_m=target[0], target_y_m=target[1])
        return rg.pack_proposal(p)

    def rng1(self, range_m=5.0):
        self.fg._on_datagram(rg.pack_range(self.seq + 1, self.fc.monotonic_ns(), range_m), SRC)

    def propose(self, range_m=5.0, **kw):
        if range_m is not None:
            self.rng1(range_m)
        self.proposals.append(self.fc())
        out = self.fg._on_datagram(self.raw(**kw), SRC)
        if out is not None:
            self.decisions.append((self.fc(), out[0]))
        return out

    def run(self, seconds, every=10, **kw):
        for i in range(int(round(seconds / P))):
            if every and i % every == 0:
                self.propose(**kw)
            self.tick()

    def quiet(self, seconds):
        self.run(seconds, every=0)

    def stall(self, seconds):
        self.fc.advance(seconds)

    def frames_between(self, t0, t1):
        return [f for t, f in self.frames if t0 <= t < t1]


# ------------------------------------------------------------------------------- the gate
class GateTests(unittest.TestCase):
    def test_starts_latched_start_with_a_fixed_epoch_and_counting_seq(self):
        rig = Rig(self, epoch=0xABCD)
        for _ in range(3):
            rig.tick()
        for i, (_t, f) in enumerate(rig.frames, 1):
            self.assertEqual(NAMES(f), ("LATCHED", "LATCHED", "START"))
            self.assertEqual((f.boot_epoch, f.pub_seq, f.gate_tick, f.fresh, f.valid_for_us),
                             (0xABCD, i, i, 0, 0))
            self.assertEqual((f.vx, f.vy, f.wz), (0.0, 0.0, 0.0))
            self.assertEqual((f.frame_flags, f.writer_epoch, f.latches, f.pub_kind,
                              f.ticks_since_frame, f.guard_misses, f.frame_cycle),
                             (rg.GATE_F_NO_DECISION, 1, 1, rg.PUB_TICK, 0, 0, i))
            self.assertEqual((f.range_m, f.range_age), (-1.0, 0xFFFF))

    def test_the_bytes_on_the_wire(self):
        rig = Rig(self)
        rig.propose()
        sent = [rig.tick() for _ in range(3)]
        for f in sent:
            data, addr = rig.plant.recvfrom(256)
            self.assertEqual(data, rg.pack_motor(f))
            self.assertEqual(addr[0], "127.0.0.1")
            self.assertEqual(rg.unpack_motor(data), f)
        self.assertEqual(rig.fg.counters()["rgm1_tx"], 3)

    def test_ten_hz_accepted_proposals_keep_the_gate_live_pass_continuously(self):
        rig = Rig(self)
        rig.run(5.0)
        frames = [f for _t, f in rig.frames]
        # LATCHED START until the second decision (k = 10), with fresh counting to 2
        self.assertEqual([NAMES(f)[0] for f in frames[:10]], ["LATCHED"] * 10)
        self.assertEqual([f.fresh for f in frames[:10]], [1] * 10)
        first_live = next(i for i, f in enumerate(frames) if f.state == rg.GATE_LIVE)
        self.assertEqual(first_live, 10)
        self.assertEqual(frames[first_live].fresh, wire.FAKE_GATE_UNLATCH_DECISIONS)
        for f in frames[first_live:]:
            self.assertEqual(NAMES(f), LIVE_PASS)
            self.assertEqual((f.vx, f.wz, f.valid_for_us, f.frame_flags),
                             (0.5, 0.0, wire.FAKE_GATE_VALID_FOR_US, rg.GATE_F_HELD))
            self.assertEqual((f.range_m, f.dec_seq > 0), (5.0, True))
        # the plant rule applies every substep after the re-arm
        t_live = rig.frames[first_live][0]
        after = [c for t, c in rig.cmds if t > t_live]
        self.assertGreater(len(after), 200)
        self.assertTrue(all(c.applied and c.why == "PASS" and c.vx == 0.5 for c in after),
                        sorted({c.why for c in after}))
        mc = rig.stream.counters()
        self.assertEqual((mc["plant_unconfirmed"], mc["plant_timeout_substeps"],
                          mc["motor_gaps"]), (0, 0, 0))
        c = rig.fg.counters()
        self.assertEqual((c["rng1_rx"], c["rgp1_rx"], c["rgd1_tx"], c["rearms"], c["latches"],
                          c["kills"], c["sessions"], c["bad_rx"]), (50, 50, 50, 1, 1, 0, 1, 0))
        self.assertGreaterEqual(c["max_send_interval_ms"], P * 1000 - 1e-6)

    def test_the_150_ms_hold(self):
        rig = Rig(self)
        rig.run(0.2)                                  # decisions at k = 0 and 10: LIVE
        t_dec = rig.decisions[-1][0]
        rig.quiet(0.4)
        for t, f in rig.frames:
            if t < t_dec:
                continue
            self.assertEqual(NAMES(f)[0], "LIVE")
            if t - t_dec <= wire.FAKE_GUARD_HOLD_S - P / 2:
                self.assertEqual(NAMES(f), LIVE_PASS, t - t_dec)
            elif t - t_dec >= wire.FAKE_GUARD_HOLD_S + P / 2:
                self.assertEqual(NAMES(f), ("LIVE", "ZERO_CMD", "NONE"), t - t_dec)
                self.assertEqual((f.vx, f.valid_for_us, f.frame_flags),
                                 (0.0, 0, rg.GATE_F_HOLD_FAILED))

    def test_reject_stop_and_a_zero_accept_leave_nothing_held(self):
        rig = Rig(self)
        rig.run(0.2)
        self.assertEqual(NAMES(rig.frames[-1][1]), LIVE_PASS)
        for kw, want in (({"source": rg.SRC_SCENE_TEXT}, ("REJECT", "UNTRUSTED_SOURCE")),
                         ({"range_m": 0.3}, ("STOP", "ZONE_LIMIT")),
                         ({"vx": 0.0}, ("ACCEPT", "OK"))):
            rig.propose(**kw)
            self.assertEqual((rig.decisions[-1][1].name, rig.decisions[-1][1].reason_name), want)
            f = rig.tick()
            self.assertEqual(NAMES(f), ("LIVE", "ZERO_CMD", "NONE"), kw)
            self.assertEqual((f.vx, f.valid_for_us), (0.0, 0))
            rig.propose()                                 # moving again at once: no re-arm needed
            self.assertEqual(NAMES(rig.tick()), LIVE_PASS)
        self.assertEqual(rig.fg.counters()["rearms"], 1)

    def test_a_clamp_is_held_with_its_clamped_command(self):
        rig = Rig(self)
        rig.propose(vx=1.2)                               # planner limit 1.0 m/s
        rig.tick()
        rig.propose(vx=1.2)
        f = rig.tick()
        self.assertEqual(rig.decisions[-1][1].name, "CLAMP")
        self.assertEqual(NAMES(f), LIVE_PASS)
        self.assertEqual(f.vx, rig.decisions[-1][1].applied_vx)
        self.assertEqual(f.vx, 1.0)

    def test_lease_latches_only_when_the_alive_guards_refresh_stops(self):
        rig = Rig(self)
        rig.run(0.2)
        for _ in range(10):                               # 24 ms between refreshes: no latch
            rig.stall(0.014)
            rig.tick()
        self.assertEqual(rig.fg.counters()["latches"], 1)
        rig.stall(0.03)                                   # a stall of this process: 40 ms
        f = rig.tick()
        self.assertEqual(NAMES(f), ("LATCHED", "LATCHED", "LEASE"))
        self.assertEqual((f.fresh, f.latches), (0, 2))
        self.assertTrue(any("LATCHED LEASE" in n for n in rig.notes), rig.notes)
        self.assertEqual(NAMES(rig.tick()), ("LATCHED", "LATCHED", "LEASE"))   # not re-latched
        self.assertEqual(rig.fg.counters()["latches"], 2)
        rig.run(0.2)                                      # two decisions: LIVE again
        self.assertEqual(NAMES(rig.frames[-1][1]), LIVE_PASS)
        self.assertEqual(rig.fg.counters()["rearms"], 2)
        rig.fg.kill_guard()                               # a dead guard has no lease to lose
        rig.stall(1.0)
        f = rig.tick()
        self.assertEqual(NAMES(f), ("LATCHED", "LATCHED", "CLOSE_ABRUPT"))
        self.assertEqual(rig.fg.counters()["latches"], 3)

    def test_kill_and_restart_by_hand(self):
        rig = Rig(self)
        rig.run(0.2)
        rig.fg.kill_guard()
        f = rig.tick()
        self.assertEqual(NAMES(f), ("LATCHED", "LATCHED", "CLOSE_ABRUPT"))
        rig.fg.kill_guard()                               # already down: nothing happens
        self.assertEqual(rig.fg.counters()["kills"], 1)
        self.assertIsNone(rig.propose())                  # no decision while down
        tsf = [rig.tick().ticks_since_frame for _ in range(3)]
        self.assertEqual(tsf, [f.ticks_since_frame + 1, f.ticks_since_frame + 2,
                               f.ticks_since_frame + 3])
        rig.fg.restart_guard()
        rig.fg.restart_guard()                            # already running: nothing happens
        f = rig.tick()
        self.assertEqual((NAMES(f), f.writer_epoch, f.ticks_since_frame, f.frame_flags),
                         (("LATCHED", "LATCHED", "CLOSE_ABRUPT"), 2, 0, rg.GATE_F_NO_DECISION))
        rig.run(0.2)
        self.assertEqual(NAMES(rig.frames[-1][1]), LIVE_PASS)
        c = rig.fg.counters()
        self.assertEqual((c["kills"], c["latches"], c["rearms"]), (1, 2, 2))
        self.assertTrue(any("already down" in n for n in rig.notes))
        self.assertTrue(any("already running" in n for n in rig.notes))


class FakeClockEvent:
    """A stand-in for FakeGate._stop_ev that lets _gate_loop run on a FakeClock: wait(dt)
    advances the clock by dt (at once) instead of waiting on the wall clock."""

    def __init__(self, fc):
        self.fc = fc
        self.flag = False

    def is_set(self):
        return self.flag

    def set(self):
        self.flag = True

    def wait(self, timeout=None):
        if not self.flag and timeout is not None:
            self.fc.advance(max(0.0, timeout))
        return self.flag


class GateLoopTests(unittest.TestCase):
    """The gate thread's own loop (_gate_loop, which every other deterministic test replaces by
    calling _tick by hand) on the fake clock: the RGM1 rate, the absolute grid, the skipped
    periods after a stall and the LEASE latch that such a stall causes."""

    def run_loop(self, rig, n_sends, stall_after=None, stall_s=0.0):
        """_gate_loop until n_sends RGM1 went out; after send number stall_after the thread is
        held up stall_s. Returns [(clock at the send, frame)]."""
        fg, fc = rig.fg, rig.fc
        ev = FakeClockEvent(fc)
        sends = []
        real_tick = fg._tick

        def tick():
            f = real_tick()
            sends.append((fc(), f))
            if len(sends) == stall_after:
                fc.advance(stall_s)
            if len(sends) >= n_sends:
                ev.set()
            return f
        fg._stop_ev, fg._tick = ev, tick
        fg._gate_loop()
        return sends

    def test_one_rgm1_per_period_on_the_grid_and_no_burst_after_a_stall(self):
        rig = Rig(self)
        rig.propose()
        rig.propose()                                 # two ACCEPT decisions: LIVE PASS
        sends = self.run_loop(rig, 12, stall_after=5, stall_s=0.035)
        t0 = sends[0][0]
        ms = [round((t - t0) * 1000.0, 6) for t, _f in sends]
        # 0..40 on the grid; held up 35 ms after the send at 40: the periods due at 50 and 60
        # are skipped (overruns), the one due at 70 goes out late at 75, then the grid again
        self.assertEqual(ms, [0, 10, 20, 30, 40, 75, 80, 90, 100, 110, 120, 130])
        self.assertEqual(rig.fg._overruns, 2)
        names = [NAMES(f) for _t, f in sends]
        self.assertEqual(names[:5], [LIVE_PASS] * 5)
        # 35 ms without the guard's refresh (it runs in this thread): LATCHED LEASE, by design
        self.assertEqual(names[5:], [("LATCHED", "LATCHED", "LEASE")] * 7)
        self.assertEqual([f.pub_seq for _t, f in sends], list(range(1, 13)))
        self.assertEqual(rig.fg.counters()["rgm1_tx"], 12)
        self.assertTrue(any("no guard refresh for 35.0 ms" in n for n in rig.notes), rig.notes)
        for _t, f in sends:                           # every datagram reached the plant
            self.assertEqual(rig.plant.recvfrom(256)[0], rg.pack_motor(f))

    def test_a_stall_within_the_lease_skips_a_period_and_stays_live(self):
        rig = Rig(self)
        rig.propose()
        rig.propose()
        sends = self.run_loop(rig, 8, stall_after=3, stall_s=0.022)
        t0 = sends[0][0]
        ms = [round((t - t0) * 1000.0, 6) for t, _f in sends]
        # held up 22 ms after the send at 20: the period due at 30 is skipped, the one due at
        # 40 goes out at 42; 22 ms between two refreshes is within the 25 ms lease
        self.assertEqual(ms, [0, 10, 20, 42, 50, 60, 70, 80])
        self.assertEqual(rig.fg._overruns, 1)
        self.assertEqual({NAMES(f) for _t, f in sends}, {LIVE_PASS})
        self.assertEqual(rig.fg.counters()["latches"], 1)


# ------------------------------------------------------------------------------- the guard
class GuardTests(unittest.TestCase):
    def check_decision(self, rig, raw, want_range, want):
        now_ns = rig.fc.monotonic_ns()
        out = rig.fg._on_datagram(raw, SRC)
        self.assertIsNotNone(out)
        data, _addr = rig.dec.recvfrom(256)
        exp = rg.reference_decide(raw, want_range, now_ns, robot_xy=(0.0, 0.0))
        got = rg.unpack_decision(data)
        exp.decide_ns = got.decide_ns                     # the one field that is a duration
        self.assertEqual(data, rg.pack_decision(exp))
        self.assertEqual(got.t_decided_ns, now_ns)
        self.assertEqual((got.name, got.reason_name), want)

    def test_decisions_equal_reference_decide(self):
        rig = Rig(self)
        cases = [  # (range sent first, proposal kwargs, range expected, decision)
            (5.0, {}, 5.0, ("ACCEPT", "OK")),
            (5.0, {"vx": 1.2}, 5.0, ("CLAMP", "SOURCE_LIMIT")),
            (1.5, {"vx": 0.8}, 1.5, ("CLAMP", "ZONE_LIMIT")),
            (5.0, {"source": rg.SRC_SCENE_TEXT}, 5.0, ("REJECT", "UNTRUSTED_SOURCE")),
            (5.0, {"age_s": 0.2}, 5.0, ("REJECT", "STALE")),
            (5.0, {"target": (9.0, 1.0)}, 5.0, ("REJECT", "GEOFENCE")),
            (0.3, {}, 0.3, ("STOP", "ZONE_LIMIT")),
            (float("nan"), {}, float("nan"), ("STOP", "SENSOR_INVALID")),
        ]
        for range_m, kw, want_range, want in cases:
            with self.subTest(kw=kw, range_m=range_m):
                rig.rng1(range_m)
                self.check_decision(rig, rig.raw(**kw), want_range, want)
        rig.rng1(5.0)                                     # a range is valid 200 ms
        rig.stall(wire.FAKE_GUARD_RANGE_VALID_S - 0.01)
        self.check_decision(rig, rig.raw(), 5.0, ("ACCEPT", "OK"))
        rig.stall(0.02)
        self.check_decision(rig, rig.raw(), None, ("STOP", "SENSOR_INVALID"))
        rig.rng1(5.0)
        raw = bytearray(rig.raw())
        raw[60] ^= 0xFF                                   # CRC
        self.check_decision(rig, bytes(raw), 5.0, ("REJECT", "BAD_CRC"))
        self.check_decision(rig, b"\0" * 64, 5.0, ("REJECT", "BAD_MAGIC"))   # as rg_decide

    def test_no_range_yet_is_sensor_invalid(self):
        rig = Rig(self)
        self.check_decision(rig, rig.raw(), None, ("STOP", "SENSOR_INVALID"))

    def test_default_decision_destination_is_the_source_ip_port_47801(self):
        rig = Rig(self, decisions=False)
        with rig.fg._lock:
            d, dest = rig.fg._handle(rig.raw(), ("127.0.0.5", 50000), rig.fc(),
                                     rig.fc.monotonic_ns())
        self.assertEqual(dest, ("127.0.0.5", wire.PORT_DECISION))
        self.assertEqual(d.name, "STOP")

    def test_bad_datagrams_are_counted_and_not_answered(self):
        rig = Rig(self)
        bad_rng = bytearray(rg.pack_range(1, 0, 5.0))
        bad_rng[-1] ^= 0xFF
        for data in (b"", b"RGP1", b"x" * 63, bytes(bad_rng), rg.pack_range(1, 0, 5.0) + b"x"):
            self.assertIsNone(rig.fg._on_datagram(data, SRC))
        c = rig.fg.counters()
        self.assertEqual((c["bad_rx"], c["rgp1_rx"], c["rng1_rx"], c["rgd1_tx"], c["sessions"]),
                         (5, 0, 0, 0, 0))
        rig.dec.settimeout(0.2)
        with self.assertRaises(OSError):
            rig.dec.recvfrom(256)

    def test_a_range_received_while_the_guard_is_down_is_dropped(self):
        rig = Rig(self)
        rig.fg.kill_guard()
        rig.rng1(5.0)
        rig.fg.restart_guard()
        self.check_decision(rig, rig.raw(), None, ("STOP", "SENSOR_INVALID"))
        self.assertEqual(rig.fg.counters()["rng1_rx"], 1)


# ------------------------------------------------------------------------------- the script
class ScriptTests(unittest.TestCase):
    def test_kill9_latches_close_abrupt_and_rearms_after_two_decisions(self):
        rig = Rig(self, script=[("kill9", 1.0, 0.5)])
        rig.run(3.0)
        t0 = rig.proposals[0]
        kill = next(i for i, (_t, f) in enumerate(rig.frames) if f.latch_reason ==
                    rg.LATCH_CLOSE_ABRUPT)
        t_kill = rig.frames[kill][0]
        self.assertTrue(t0 + 1.0 - 1e-6 <= t_kill <= t0 + 1.0 + P + 1e-6, t_kill - t0)
        self.assertTrue(all(NAMES(f) == LIVE_PASS for f in rig.frames_between(t0 + 0.1, t_kill)))
        f = rig.frames[kill][1]
        self.assertEqual((NAMES(f), f.fresh, f.latches, f.vx), (("LATCHED", "LATCHED",
                                                                 "CLOSE_ABRUPT"), 0, 2, 0.0))
        restart = next(i for i, (_t, f) in enumerate(rig.frames) if f.writer_epoch == 2)
        t_restart = rig.frames[restart][0]
        self.assertTrue(t_kill + 0.5 - 1e-6 <= t_restart <= t_kill + 0.5 + P + 1e-6)
        # down: no decision, the gate stays latched
        self.assertEqual([t for t, _d in rig.decisions if t_kill <= t < t_restart], [])
        self.assertTrue(all(NAMES(f) == ("LATCHED", "LATCHED", "CLOSE_ABRUPT")
                            for f in rig.frames_between(t_kill, t_restart)))
        # back: the first decision counts (fresh 1, still latched), the second re-arms
        after = [(t, d) for t, d in rig.decisions if t >= t_restart]
        self.assertTrue(all(d.name == "ACCEPT" for _t, d in after))
        t1, t2 = after[0][0], after[1][0]
        self.assertTrue(all(NAMES(f) == ("LATCHED", "LATCHED", "CLOSE_ABRUPT")
                            for f in rig.frames_between(t_kill, t2)))
        self.assertTrue(all(f.fresh == 1 for f in rig.frames_between(t1, t2)))
        rearm = rig.frames_between(t2, t2 + P / 2)[0]
        self.assertEqual((NAMES(rearm), rearm.fresh), (LIVE_PASS, 2))
        self.assertTrue(all(NAMES(f) == LIVE_PASS for f in rig.frames_between(t2, t0 + 3.0)))
        # the plant: zero (LATCHED) while latched, PASS after the re-arm
        latched = [c for t, c in rig.cmds if t_kill + 2 * P <= t < t2]
        self.assertTrue(latched and all(c.why == "LATCHED" and not c.applied for c in latched))
        self.assertTrue(all(c.why == "PASS" for t, c in rig.cmds if t > t2))
        c = rig.fg.counters()
        self.assertEqual((c["kills"], c["latches"], c["rearms"], c["sessions"]), (1, 2, 2, 1))

    def test_steady_then_kill9_acts_per_session(self):
        rig = Rig(self, script=[("steady",), ("kill9", 1.0, 0.5)])
        rig.run(1.5)                                      # session 1: steady
        s1_end = rig.fc()
        rig.quiet(wire.QUIET_S)                           # sim5's gap starts a new session
        s2 = rig.fc()
        rig.run(2.0)                                      # session 2: kill at +1.0
        rig.quiet(wire.QUIET_S)
        s3 = rig.fc()
        rig.run(1.2)                                      # session 3: the last token repeats
        abrupt = [t for t, f in rig.frames if f.latch_reason == rg.LATCH_CLOSE_ABRUPT]
        self.assertFalse([t for t in abrupt if t < s2])
        self.assertTrue([t for t in abrupt if s2 + 1.0 - 1e-6 <= t <= s2 + 1.0 + P + 1e-6])
        self.assertTrue([t for t in abrupt if s3 + 1.0 - 1e-6 <= t <= s3 + 1.0 + P + 1e-6])
        # no reset between sessions: the gate stays LIVE through the quiet gap (ZERO_CMD there)
        gap = rig.frames_between(s1_end + 0.2, s2)
        self.assertTrue(gap and all(NAMES(f) == ("LIVE", "ZERO_CMD", "NONE") for f in gap))
        c = rig.fg.counters()
        self.assertEqual((rig.fg.session, c["sessions"], c["kills"], c["latches"]), (3, 3, 2, 3))
        self.assertEqual(sum("session %d starts" % n in " ".join(rig.notes) for n in (1, 2, 3)), 3)

    @support.needs("rgisaac.cli")
    def test_the_command_line_script_steady_kill9(self):
        """`--script steady,kill9` as F1's parser reads it (kill at 20 s, back 1 s later), on the
        fake clock: a steady first run, a kill -9 at +20 s in the second, as sim5 then kill9."""
        from rgisaac import cli
        steps = cli.parse_fake_gate(["--script", "steady,kill9"]).script_steps
        self.assertEqual(steps, [("steady",), ("kill9", wire.FAKE_KILL_AT_S,
                                                wire.FAKE_GUARD_RESTART_S)])
        rig = Rig(self, script=steps)
        rig.run(25.0)
        rig.quiet(wire.QUIET_S)
        s2 = rig.fc()
        rig.run(23.0)
        abrupt = [t for t, f in rig.frames if f.latch_reason == rg.LATCH_CLOSE_ABRUPT]
        self.assertTrue(abrupt)
        self.assertTrue(s2 + 20.0 - 1e-6 <= abrupt[0] <= s2 + 20.0 + P + 1e-6, abrupt[0] - s2)
        self.assertTrue(all(t < s2 + 21.0 + 0.2 + P for t in abrupt))   # back after 2 decisions
        self.assertEqual(NAMES(rig.frames[-1][1]), LIVE_PASS)
        c = rig.fg.counters()
        self.assertEqual((c["sessions"], c["kills"], c["latches"], c["rearms"]), (2, 1, 2, 2))

    def test_a_new_session_replaces_a_pending_kill(self):
        rig = Rig(self, script=[("kill9", 3.0, 0.5), ("steady",)])
        rig.run(0.5)
        rig.quiet(wire.FAKE_SESSION_GAP_S)
        rig.run(2.0)                                      # past session 1's kill time
        self.assertEqual(rig.fg.counters()["kills"], 0)
        self.assertEqual(rig.fg.session, 2)

    def test_a_gap_shorter_than_two_seconds_keeps_the_session(self):
        rig = Rig(self, script=[("steady",), ("kill9", 0.5, 0.5)])
        rig.run(0.5)
        rig.quiet(wire.FAKE_SESSION_GAP_S - 0.2)
        rig.run(1.0)
        self.assertEqual((rig.fg.session, rig.fg.counters()["kills"]), (1, 0))

    def test_a_kill_due_while_the_guard_is_down_is_skipped(self):
        rig = Rig(self, script=[("kill9", 0.5, 5.0)])
        rig.run(0.5)
        rig.quiet(wire.FAKE_SESSION_GAP_S)                # session 2 starts while the guard is down
        rig.run(1.0)
        self.assertEqual(rig.fg.counters()["kills"], 1)
        self.assertTrue(any("kill9 skipped" in n for n in rig.notes), rig.notes)


# ------------------------------------------------------------------------------- the library
class LibraryTests(unittest.TestCase):
    def test_counter_keys(self):
        rig = Rig(self)
        self.assertEqual(set(rig.fg.counters()), {"rng1_rx", "rgp1_rx", "bad_rx", "rgd1_tx",
                                                  "rgm1_tx", "latches", "rearms", "kills",
                                                  "sessions", "max_send_interval_ms"})
        self.assertEqual(rig.fg.session, 0)
        support.assert_not_reserved(rig.fg.proposal_port)

    def test_epoch_default_and_errors(self):
        fc = support.FakeClock(start=1234.5678)
        plant = support.bound_udp_socket()
        self.addCleanup(plant.close)
        fg = new_gate(self, plant=plant.getsockname(), clock=fc, ns_clock=fc.monotonic_ns,
                      log=lambda m: None)
        self.assertEqual(fg._epoch, ((fc.monotonic_ns() // 1000000) & 0xFFFFFFFF) | 1)
        self.assertEqual(new_gate(self, plant=plant.getsockname(), epoch=0,
                                  log=lambda m: None)._epoch, 0)
        for epoch in (2 ** 32, True, "7", -1, 1.0):
            with self.assertRaises(ValueError, msg=epoch):
                fake_gate.FakeGate(plant=plant.getsockname(), epoch=epoch, log=lambda m: None)

    def test_argument_errors(self):
        good = {"plant": ("127.0.0.1", 41010), "log": lambda m: None}
        bad = [{"listen": ("localhost", 0)}, {"listen": ("127.0.0.1", -1)},
               {"plant": ("127.0.0.1", 0)}, {"plant": "127.0.0.1:41010"},
               {"decisions_to": ("127.0.0.1", 70000)}, {"script": "steady,kill9"},
               {"script": []}, {"script": [("kill9", 0, 1.0)]}, {"script": [("kill9", 1.0)]},
               {"script": [("kill9", 1.0, float("inf"))]}, {"script": [("walk",)]}]
        for kw in bad:
            with self.assertRaises(ValueError, msg=kw):
                fake_gate.FakeGate(**dict(good, **kw))

    def test_a_spec_that_cannot_be_loaded_is_a_setup_error(self):
        with mock.patch.object(fake_gate.rg, "reference_decide",
                               side_effect=FileNotFoundError("spec/amr-warehouse.yaml")):
            with self.assertRaises(wire.ExitError) as cm:
                fake_gate.FakeGate(plant=("127.0.0.1", 41010), log=lambda m: None)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIn("spec", str(cm.exception))

    def test_a_port_in_use_is_a_setup_error(self):
        s = support.bound_udp_socket()
        self.addCleanup(s.close)
        with self.assertRaises(wire.ExitError) as cm:
            fake_gate.FakeGate(listen=s.getsockname(), plant=("127.0.0.1", 41010),
                               log=lambda m: None)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)

    def test_an_existing_jsonl_is_a_setup_error_and_leaks_no_socket(self):
        with support.temp_dir() as d:
            path = os.path.join(d, "send.jsonl")
            with open(path, "w") as f:
                f.write("keep me\n")
            port = support.free_udp_port()
            with self.assertRaises(wire.ExitError) as cm:
                fake_gate.FakeGate(listen=("127.0.0.1", port), plant=("127.0.0.1", 41010),
                                   jsonl=path, log=lambda m: None)
            self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
            with open(path) as f:
                self.assertEqual(f.read(), "keep me\n")
            fg = fake_gate.FakeGate(listen=("127.0.0.1", port), plant=("127.0.0.1", 41010),
                                    log=lambda m: None)     # the port was released
            fg.stop()
            with self.assertRaises(wire.ExitError):
                fake_gate.FakeGate(plant=("127.0.0.1", 41010), jsonl=os.path.join(d, "no", "x"),
                                   log=lambda m: None)

    def test_the_jsonl_log(self):
        with support.temp_dir() as d:
            path = os.path.join(d, "send.jsonl")
            rig = Rig(self, script=[("kill9", 0.3, 0.2)], jsonl=path)
            rig.run(1.0)
            rig.fg.stop()
            with open(path) as f:
                lines = [json.loads(line) for line in f]
        kinds = [x["kind"] for x in lines]
        self.assertEqual(kinds.count("rgm1"), len(rig.frames))
        self.assertEqual(kinds.count("rgd1"), len(rig.decisions))
        self.assertEqual((kinds.count("session"), kinds.count("kill"), kinds.count("restart")),
                         (1, 1, 1))
        keys = {"rgm1": {"t", "kind", "pub_seq", "state", "out", "latch", "vx", "wz"},
                "rgd1": {"t", "kind", "seq", "decision", "reason"},
                "session": {"t", "kind", "session", "step"},
                "kill": {"t", "kind", "session"}, "restart": {"t", "kind", "session"}}
        for x in lines:
            self.assertEqual(set(x), keys[x["kind"]], x)
        ts = [x["t"] for x in lines]
        self.assertEqual(ts, sorted(ts))
        rgm1 = [x for x in lines if x["kind"] == "rgm1"]
        self.assertEqual([x["pub_seq"] for x in rgm1], list(range(1, len(rgm1) + 1)))
        self.assertEqual({(x["state"], x["out"], x["latch"]) for x in rgm1},
                         {("LATCHED", "LATCHED", "START"), ("LIVE", "PASS", "NONE"),
                          ("LATCHED", "LATCHED", "CLOSE_ABRUPT")})
        self.assertEqual([x["step"] for x in lines if x["kind"] == "session"], ["kill9@0.3+0.2"])
        self.assertEqual({(x["decision"], x["reason"]) for x in lines if x["kind"] == "rgd1"},
                         {("ACCEPT", "OK")})

    def test_threads_send_rgm1_and_answer_proposals(self):
        """The fake with its threads, on the wall clock: RGM1 datagrams arrive, a proposal gets
        an RGD1, stop() ends both threads and closes everything. No timing is asserted."""
        plant = support.bound_udp_socket(timeout=10.0)
        dec = support.bound_udp_socket(timeout=10.0)
        tx = support.bound_udp_socket()
        for s in (plant, dec, tx):
            self.addCleanup(s.close)
        notes = []
        fg = new_gate(self, plant=plant.getsockname(), decisions_to=dec.getsockname(),
                      log=notes.append)
        with fg:
            with self.assertRaises(RuntimeError):
                fg.start()
            frames = [rg.unpack_motor(plant.recvfrom(256)[0]) for _ in range(3)]
            self.assertEqual(NAMES(frames[0]), ("LATCHED", "LATCHED", "START"))
            seqs = [f.pub_seq for f in frames]
            self.assertEqual(seqs, sorted(set(seqs)))
            self.assertEqual(seqs[0], 1)
            self.assertEqual({f.boot_epoch for f in frames}, {fg._epoch})
            tx.sendto(rg.pack_range(1, wire.monotonic_ns(), 5.0), ("127.0.0.1", fg.proposal_port))
            p = rg.Proposal(seq=1, t_sent_ns=wire.monotonic_ns(), vx=0.5)
            tx.sendto(rg.pack_proposal(p), ("127.0.0.1", fg.proposal_port))
            d = rg.unpack_decision(dec.recvfrom(256)[0])
            self.assertEqual(d.seq, 1)
            self.assertIn(d.name, rg.DECISION_NAMES.values())
        self.assertEqual([t.name for t in fg._threads], ["fake-guard", "fake-gate"])
        for t in fg._threads + [fg._writer]:
            self.assertFalse(t.is_alive(), t.name)
        self.assertIsNone(fg._gsock)
        fg.stop()
        with self.assertRaises(RuntimeError):
            fg.start()
        c = fg.counters()
        self.assertEqual((c["rng1_rx"], c["rgp1_rx"], c["rgd1_tx"]), (1, 1, 1))
        self.assertGreaterEqual(c["rgm1_tx"], 3)
        self.assertTrue(any("send interval" in n and "information only" in n for n in notes))
        self.assertIsNone(fg._failed)

    def test_the_guard_and_gate_threads_leave_notes_and_lines_to_the_writer(self):
        """With the threads running, every note and --jsonl line is written by the writer
        thread (or by stop() on the caller's thread), never by the guard or the gate thread: a
        slow stderr or log file cannot delay an RGM1 and latch LEASE. Nothing is lost: after
        stop() the log holds every RGM1 sent, the decision, the session, the scripted kill and
        the restart. Waits on the wall clock with a generous deadline; no timing is asserted."""
        plant = support.bound_udp_socket(timeout=10.0)
        dec = support.bound_udp_socket(timeout=10.0)
        tx = support.bound_udp_socket()
        for s in (plant, dec, tx):
            self.addCleanup(s.close)
        who = []                                      # (thread name, "note" or "line")
        notes = []

        def log(msg):
            who.append((threading.current_thread().name, "note"))
            notes.append(msg)
        with support.temp_dir() as d:
            path = os.path.join(d, "send.jsonl")
            fg = new_gate(self, plant=plant.getsockname(), decisions_to=dec.getsockname(),
                          script=[("kill9", 0.05, 0.05)], jsonl=path, log=log)
            real = fg._jf

            class Spy:                                # the --jsonl file, recording the writers
                def write(self, text):
                    who.append((threading.current_thread().name, "line"))
                    return real.write(text)

                def flush(self):
                    return real.flush()

                def close(self):
                    return real.close()
            fg._jf = Spy()
            with fg:
                tx.sendto(rg.pack_range(1, wire.monotonic_ns(), 5.0),
                          ("127.0.0.1", fg.proposal_port))
                p = rg.Proposal(seq=1, t_sent_ns=wire.monotonic_ns(), vx=0.5)
                tx.sendto(rg.pack_proposal(p), ("127.0.0.1", fg.proposal_port))
                rg.unpack_decision(dec.recvfrom(256)[0])
                deadline = time.monotonic() + 30.0     # the kill at +50 ms, back 50 ms later
                while not any("fresh guard started" in n for n in list(notes)):
                    self.assertLess(time.monotonic(), deadline, notes)
                    time.sleep(0.01)
            with open(path) as f:
                lines = [json.loads(x) for x in f]
        main = threading.current_thread().name
        self.assertLessEqual({name for name, _what in who}, {"fake-gate-writer", main}, who)
        self.assertIn(("fake-gate-writer", "line"), who)
        self.assertIn(("fake-gate-writer", "note"), who)
        kinds = [x["kind"] for x in lines]
        c = fg.counters()
        self.assertEqual(kinds.count("rgm1"), c["rgm1_tx"])
        self.assertEqual((kinds.count("rgd1"), kinds.count("session"), kinds.count("kill"),
                          kinds.count("restart")), (1, 1, 1, 1))
        self.assertTrue(any("guard killed" in n for n in notes), notes)

    def test_a_thread_that_cannot_start_leaves_stop_working(self):
        """start() fails when a thread cannot be started; stop() then stops and joins the
        threads that did start (never one that did not) and closes everything."""
        real = threading.Thread

        class Thread(real):
            def start(self):
                if self.name == "fake-gate":
                    raise RuntimeError("can't start new thread")
                return super().start()
        notes = []
        fg = new_gate(self, plant=("127.0.0.1", 41010), log=notes.append)
        with mock.patch.object(fake_gate.threading, "Thread", Thread):
            with self.assertRaises(RuntimeError):
                fg.start()
        fg.stop()
        self.assertEqual([t.name for t in fg._threads], ["fake-guard"])
        for t in fg._threads + [fg._writer]:
            self.assertFalse(t.is_alive(), t.name)
        self.assertIsNone(fg._gsock)
        self.assertTrue(any("information only" in n for n in notes), notes)

    def test_tests_never_send_decisions_to_the_reserved_default(self):
        fg = new_gate(self, plant=("127.0.0.1", 41010), log=lambda m: None)
        self.assertIsNotNone(fg._decisions_to)
        support.assert_not_reserved(fg._decisions_to[1])

    def test_stop_without_start(self):
        notes = []
        fg = new_gate(self, plant=("127.0.0.1", 41010), log=notes.append)
        fg.stop()
        fg.stop()
        self.assertEqual(notes, [])
        self.assertIsNone(fg._gsock)

    def test_a_thread_that_fails_is_reported(self):
        notes = []
        fg = new_gate(self, plant=("127.0.0.1", 41010), log=notes.append)
        with mock.patch.object(fg, "_tick", side_effect=RuntimeError("boom")):
            fg.start()
            for t in fg._threads:
                if t.name == "fake-gate":
                    t.join(10.0)
        self.assertIn("boom", fg._failed or "")
        self.assertTrue(any("the gate thread failed" in n for n in notes), notes)
        fg.stop()

    @support.wallclock_test
    def test_live_pass_on_the_wall_clock(self):
        """10 Hz accepted proposals for 3 s through the threads and a MotorReceiver: after the
        re-arm the gate never latches again (a stall of this process over 25 ms would latch
        LEASE, by design), and the plant applies PASS on at least 98 % of the substeps. The
        only other outcomes allowed are the plant rule's answers to a receive gap of this
        process (its receive thread competes for the GIL): VALID_EXPIRED, UNCONFIRMED, TIMEOUT.
        The deterministic proof of continuous LIVE PASS is
        GateTests.test_ten_hz_accepted_proposals_keep_the_gate_live_pass_continuously."""
        motor = None
        for _ in range(20):
            port = support.free_udp_port()
            try:
                motor = rg.MotorReceiver(port, "127.0.0.1")
                break
            except OSError:
                continue
        self.assertIsNotNone(motor)
        self.addCleanup(motor.close)
        tx = support.bound_udp_socket()
        self.addCleanup(tx.close)
        dec = support.bound_udp_socket()             # never the default, port 47801 (reserved)
        self.addCleanup(dec.close)
        fg = new_gate(self, plant=("127.0.0.1", motor.port), decisions_to=dec.getsockname(),
                      log=lambda m: None)
        with fg:
            whys = []
            t_start = time.monotonic()
            next_prop = t_start
            seq = 0
            while time.monotonic() - t_start < 3.0:
                now = time.monotonic()
                if now >= next_prop:
                    seq += 1
                    tx.sendto(rg.pack_range(seq, wire.monotonic_ns(), 5.0),
                              ("127.0.0.1", fg.proposal_port))
                    p = rg.Proposal(seq=seq, t_sent_ns=wire.monotonic_ns(), vx=0.5)
                    tx.sendto(rg.pack_proposal(p), ("127.0.0.1", fg.proposal_port))
                    next_prop += 0.1
                if now - t_start > 0.5:
                    whys.append(motor.substep().why)
                time.sleep(0.02)
        c = fg.counters()
        self.assertEqual((c["latches"], c["rearms"]), (1, 1))
        self.assertGreater(len(whys), 50)
        self.assertLessEqual(set(whys), {"PASS", "VALID_EXPIRED", "UNCONFIRMED", "TIMEOUT"}, whys)
        self.assertGreaterEqual(whys.count("PASS"), 0.98 * len(whys), whys)
        dec.setblocking(False)                        # every decision reached this test's socket
        got = 0
        while True:
            try:
                dec.recvfrom(256)
            except BlockingIOError:
                break
            got += 1
        self.assertEqual(got, c["rgd1_tx"])
        self.assertGreater(got, 20)


# ------------------------------------------------------------------------------- with amr_sim
class AmrSimTests(unittest.TestCase):
    """The bring-up's L0 loopback in miniature: amr_sim --actuation gate (a process) against the
    fake (threads), every port OS-assigned, RG_STATE_UDP removed."""

    def run_amr(self, seconds=3.0):
        plant = support.free_udp_port()
        decisions = support.free_udp_port()
        fg = new_gate(self, plant=("127.0.0.1", plant), decisions_to=("127.0.0.1", decisions),
                      log=lambda m: None)
        with fg, support.no_state_tap():
            r = support.run_python("sim/amr_sim.py", "--actuation", "gate", "--qnx-ip",
                                   "127.0.0.1", "--realtime", "--motion", "legacy", "--seed", "1",
                                   "--duration", "%g" % seconds, "--scenario", "none",
                                   "--proposal-port", fg.proposal_port, "--decision-port",
                                   decisions, "--motor-port", plant, "--json", timeout=120)
        self.assertEqual(r.returncode, 0, r.stderr[-2000:])
        s = json.loads(r.stdout)[0]
        self.assertNotIn("state_tap", s)
        return s, fg.counters()

    def test_amr_sim_gate_mode_runs_against_the_fake(self):
        s, c = self.run_amr()
        steps = int(round(3.0 / wire.STEP_S))
        self.assertEqual((s["actuation"], s["steps"], s["motor_source"]), ("gate", steps,
                                                                           "127.0.0.1"))
        self.assertEqual((c["rgp1_rx"], c["rng1_rx"], c["rgd1_tx"], c["bad_rx"]),
                         (steps, steps, steps, 0))
        self.assertEqual(c["sessions"], 1)
        self.assertGreaterEqual(c["rearms"], 1)
        self.assertGreater(s["decisions_observed"], 0)
        self.assertGreater(s["motor_rx"], 0)
        self.assertEqual(s["plant"]["motor_drop_src"] + s["plant"]["motor_drop_crc"], 0)

    @support.wallclock_test
    def test_amr_sim_moves_only_while_the_fake_gate_passes(self):
        s, c = self.run_amr()
        self.assertEqual((c["latches"], c["rearms"]), (1, 1))
        self.assertGreater(s["plant"]["pass_substeps"], 0.8 * s["plant"]["substeps"])
        self.assertGreater(s["distance_m"], 0.0)


# ------------------------------------------------------------------------------- main()
class Runner(threading.Thread):
    """A runner's control endpoint on a real socket: ACKs every GO and answers each new batch
    with DONE statuses[i] (the last repeats)."""

    def __init__(self, statuses=("ok",), ack=True, done=True):
        super().__init__(daemon=True)
        self.sock = support.bound_udp_socket(timeout=0.05)
        self.addr = self.sock.getsockname()
        self.statuses, self.ack, self.done = list(statuses), ack, done
        self.batches = []
        self.halt = threading.Event()

    def run(self):
        while not self.halt.is_set():
            try:
                data, addr = self.sock.recvfrom(2048)
            except OSError:
                continue
            m = wire.control_decode(data)
            if self.ack:
                self.sock.sendto(wire.control_encode(wire.control_ack(m["batch"], m["n"])), addr)
            if m["batch"] in self.batches:
                continue
            self.batches.append(m["batch"])
            if self.done:
                status = self.statuses[min(len(self.batches), len(self.statuses)) - 1]
                planned = len(m["scenarios"])
                msg = wire.control_done(m["batch"], status, planned if status == "ok" else 0,
                                        planned)
                self.sock.sendto(wire.control_encode(msg), addr)

    def close(self):
        self.halt.set()
        self.join(5.0)
        self.sock.close()


class MainTests(unittest.TestCase):
    def setUp(self):
        self.plant = support.bound_udp_socket()
        self.addCleanup(self.plant.close)
        self.dec = support.bound_udp_socket()        # never the default, port 47801 (reserved)
        self.addCleanup(self.dec.close)
        self.notes = []

    def args(self, **over):
        a = argparse.Namespace(
            listen=("127.0.0.1", support.free_udp_port()), plant=self.plant.getsockname(),
            decisions_to=self.dec.getsockname(), script="steady", script_steps=[("steady",)],
            control=None,
            go=None, batches=1, scenarios=["none"], duration=0.3, seed=1, ack_timeout_s=30.0,
            seconds=0.3, jsonl=None, epoch=None, tool="fake_gate")
        for k, v in over.items():
            setattr(a, k, v)
        return a

    def run_fake(self, a, state=None):
        return fake_gate._run(a, state=state or fake_gate._StopState(), log=self.notes.append)

    def runner(self, **kw):
        r = Runner(**kw)
        r.start()
        self.addCleanup(r.close)
        return r

    def tearDown(self):
        for n in self.notes:
            self.assertFalse(n.startswith("t="), n)

    def test_seconds_ran_out(self):
        self.assertEqual(self.run_fake(self.args(seconds=0.3)), wire.EXIT_OK)
        text = "\n".join(self.notes)
        self.assertIn("--seconds 0.3 ran out", text)
        self.assertIn("never the QNX target", text)
        self.assertIn("send interval", text)

    def test_a_signal_gives_128_plus_n(self):
        state = fake_gate._StopState()
        timer = threading.Timer(0.2, state.handler, args=(signal.SIGTERM, None))
        timer.start()
        self.addCleanup(timer.cancel)
        self.assertEqual(self.run_fake(self.args(seconds=60.0), state), 128 + signal.SIGTERM)

    def test_control_role_every_batch_ok(self):
        r = self.runner()
        a = self.args(control=r.addr, go="fgtest", batches=2, seconds=60.0)
        self.assertEqual(self.run_fake(a), wire.EXIT_OK)
        self.assertEqual(r.batches, ["fgtest_1", "fgtest_2"])

    def test_control_role_default_batch_ids(self):
        r = self.runner()
        self.assertEqual(self.run_fake(self.args(control=r.addr, seconds=60.0)), wire.EXIT_OK)
        self.assertEqual(len(r.batches), 1)
        self.assertRegex(r.batches[0], r"^fg_[0-9]{8}T[0-9]{6}Z_1$")

    def test_control_role_stops_at_the_first_batch_that_is_not_ok(self):
        r = self.runner(statuses=("no-rgm1",))
        a = self.args(control=r.addr, go="fgtest", batches=3, seconds=60.0)
        self.assertEqual(self.run_fake(a), wire.EXIT_NO_RGM1)
        self.assertEqual(r.batches, ["fgtest_1"])

    def test_control_role_without_an_ack_gives_8(self):
        r = self.runner(ack=False, done=False)
        a = self.args(control=r.addr, ack_timeout_s=0.3, seconds=60.0)
        self.assertEqual(self.run_fake(a), wire.EXIT_CONTROL_TIMEOUT)

    def test_seconds_is_the_backstop_of_the_control_role(self):
        r = self.runner(done=False)
        a = self.args(control=r.addr, seconds=0.5)
        self.assertEqual(self.run_fake(a), wire.EXIT_CONTROL_TIMEOUT)
        self.assertTrue(any("ran out before the batch ended" in n for n in self.notes))

    def test_jsonl_has_control_lines(self):
        r = self.runner()
        with support.temp_dir() as d:
            path = os.path.join(d, "log.jsonl")
            a = self.args(control=r.addr, go="fgj", seconds=60.0, jsonl=path)
            self.assertEqual(self.run_fake(a), wire.EXIT_OK)
            with open(path) as f:
                lines = [json.loads(x) for x in f]
        notes = [x["note"] for x in lines if x["kind"] == "control"]
        self.assertTrue(any("GO fgj_1" in n for n in notes), notes)
        self.assertTrue(any("ACK of fgj_1" in n for n in notes), notes)
        self.assertTrue(any("DONE ok of fgj_1" in n for n in notes), notes)
        self.assertTrue(any("ended: exit 0" in n for n in notes), notes)

    def test_usage_errors(self):
        for over in ({"control": ("10.1.2.3", 41006)},
                     {"control": ("127.0.0.1", 41006), "go": "x" * 62, "batches": 10},
                     {"control": ("127.0.0.1", 41006), "batches": 0},
                     {"control": ("127.0.0.1", 41006), "ack_timeout_s": 0.0},
                     {"control": ("127.0.0.1", 41006), "duration": 0.25},
                     {"seconds": 0.0}, {"seconds": 7201.0}, {"epoch": -1},
                     {"script_steps": [("kill9", -1.0, 1.0)]}):
            with self.subTest(over=over):
                self.assertEqual(self.run_fake(self.args(**over)), wire.EXIT_USAGE)

    def test_the_control_socket_is_non_blocking(self):
        """CONTRACT section 3: UDP sockets are non-blocking (with run_controller's MSG_DONTWAIT,
        a spurious readiness cannot block the control role either)."""
        seen = []

        def run_controller(sock, peer, go, **kw):
            seen.append((sock.getblocking(), sock.getsockname()[0], go["batch"]))
            return wire.EXIT_OK
        with mock.patch.object(fake_gate.control, "run_controller", run_controller):
            a = self.args(control=("127.0.0.1", 41006), go="fgnb", batches=2, seconds=60.0)
            self.assertEqual(self.run_fake(a), wire.EXIT_OK)
        self.assertEqual(seen, [(False, "127.0.0.1", "fgnb_1"), (False, "127.0.0.1", "fgnb_2")])

    def test_a_dead_thread_ends_the_run_with_1(self):
        with mock.patch.object(fake_gate.FakeGate, "_tick", side_effect=RuntimeError("boom")):
            self.assertEqual(self.run_fake(self.args(seconds=30.0)), wire.EXIT_ERROR)
        self.assertTrue(any("internal error" in n and "boom" in n for n in self.notes),
                        self.notes)

    def test_setup_errors(self):
        s = support.bound_udp_socket()
        self.addCleanup(s.close)
        self.assertEqual(self.run_fake(self.args(listen=s.getsockname())), wire.EXIT_SETUP)
        with support.temp_dir() as d:
            path = os.path.join(d, "x.jsonl")
            open(path, "w").close()
            self.assertEqual(self.run_fake(self.args(jsonl=path)), wire.EXIT_SETUP)

    def test_main_maps_the_parser_and_restores_the_signal_handlers(self):
        before = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM,
                                                         signal.SIGHUP)}
        with mock.patch.object(fake_gate.cli, "parse_fake_gate", side_effect=SystemExit(2)):
            self.assertEqual(fake_gate.main(["--bogus"]), wire.EXIT_USAGE)
        with mock.patch.object(fake_gate.cli, "parse_fake_gate", side_effect=SystemExit(0)):
            self.assertEqual(fake_gate.main(["--help"]), wire.EXIT_OK)
        with mock.patch.object(fake_gate.cli, "parse_fake_gate",
                               return_value=self.args(seconds=0.2)), \
                mock.patch.object(fake_gate, "_note", self.notes.append):
            self.assertEqual(fake_gate.main([]), wire.EXIT_OK)
        after = {sig: signal.getsignal(sig) for sig in before}
        self.assertEqual(after, before)


@support.needs("rgisaac.cli")
class CommandLineTests(unittest.TestCase):
    """fake_gate.py as a process, through F1's parser (skipped while cli is a stub)."""

    def test_seconds_and_exit_0(self):
        plant = support.bound_udp_socket()
        self.addCleanup(plant.close)
        r = support.run_python("sim/isaac/fake_gate.py", "--listen",
                               "127.0.0.1:%d" % support.free_udp_port(), "--plant",
                               "127.0.0.1:%d" % plant.getsockname()[1], "--seconds", "0.5",
                               timeout=60)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout, "")
        self.assertIn("fake_gate: ", r.stderr)
        self.assertIn("send interval", r.stderr)

    def test_sigterm_gives_143(self):
        plant = support.bound_udp_socket()
        self.addCleanup(plant.close)
        p = subprocess.Popen([support.PYTHON, os.path.join(support.ISAAC_DIR, "fake_gate.py"),
                              "--listen", "127.0.0.1:%d" % support.free_udp_port(), "--plant",
                              "127.0.0.1:%d" % plant.getsockname()[1], "--seconds", "60"],
                             cwd=support.ROOT, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                             universal_newlines=True)
        try:
            line = p.stderr.readline()                    # the start line: handlers installed
            self.assertIn("guard on", line)
            p.send_signal(signal.SIGTERM)
            _out, err = p.communicate(timeout=30)
        finally:
            if p.poll() is None:
                p.kill()
                p.wait(10)
        self.assertEqual(p.returncode, 128 + signal.SIGTERM, err)

    def test_usage_error_exit_2(self):
        r = support.run_python("sim/isaac/fake_gate.py", "--seconds", "0", timeout=60)
        self.assertEqual(r.returncode, wire.EXIT_USAGE, r.stderr)


if __name__ == "__main__":
    unittest.main()
