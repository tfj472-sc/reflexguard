"""amr_sim --actuation gate against an in-process fake target (docs/rg-gate.md sections 6 and 13).

Run:  python3 -m unittest discover -s bridge/tests -v      (from the repo root)

GateRunTests makes ONE realtime gate-mode run of DURATION s (wall clock: the plant samples the
RGM1 stream every 20 ms) against FakeTarget on 127.0.0.1, with OS-assigned ports only (never
47800-47804).  FakeTarget stands in for the QNX side:
  - like rg_guardd, it takes the sim's RNG1 and proposals on the proposal port and answers each
    proposal on the decision port: REJECT/GEOFENCE (zero velocity) for the first N_REJECT, then
    ACCEPT at DEC_VX.  In gate mode decisions only feed the planner and the CSV, so the robot
    drives under REJECTs while the stream says PASS and stands still under ACCEPTs while it
    does not; the REJECT/GEOFENCE run still makes the planner give up its goal;
  - like rg_gate, it publishes RGM1 datagrams in PHASES: LIVE PASS at (VX, WZ), LATCHED zeros,
    silence, a new boot_epoch with LIVE PASS, LIVE HOLD that carries a non-zero vx, LIVE PASS
    whose valid_for has run out on arrival, LIVE PASS 45 ms apart (never confirmed), LIVE PASS
    again.  Phase times are sim times, and the sim's own steps time them, not the wall clock:
    the newest proposal's seq tells FakeTarget which step the sim is in.
The run's MotorStream, MotorReceiver, Robot and GateDrive are subclassed in place
(unittest.mock.patch) so that every datagram adopted, every plant command, every robot.step()
call and every substep's start lag is recorded.  The assertions compare them with the
publisher's send log and with the run's own counters, CSV and status lines.  Load: when the
machine stalls the sim, or the whole process, the sim's substep grid moves (late_substeps) and
the phases move with it, and time is compared only with tolerances that include the run's own
measured lag, so such stalls slow the test down but do not fail it.  The run shows this on
itself: its GateDrive makes the sim's thread lose STALL_S before substep STALL_AT, which moves
the grid by about 130 ms before the LATCHED phase.  Not covered: CPU-bound Python threads in
this process.  They hold the GIL, so the fake publisher misses its 10 ms period by more than the
plant's 25 ms valid_for and confirmation gap allow, and the sim misses its 20 ms grid; the
plant then zeroes, as it should, and the motion and pacing checks fail.  The plant rules
themselves are unit-tested on synthetic times in test_gate_wire.py; this file shows that
amr_sim moves the robot by them and by nothing else.
GateCliTests runs the command line once (1 s).  GateDriveUnitTests checks the substep grid and
the per-substep order (drain, feedback, plant command) on a fake clock.  GateRefusalTests checks
the refusals and that every socket and the receive thread close, also after a failure mid-run.
The whole file takes about 6 s.
"""
import collections
import contextlib
import csv
import errno
import io
import json
import os
import random
import re
import shutil
import socket
import statistics
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, "sim"))
import rg_bridge as rg  # noqa: E402
import amr_sim  # noqa: E402

SUB = amr_sim.SUB
SUBDT = amr_sim.DT / amr_sim.SUB
DURATION = 3.6                   # s: 36 steps, 180 substeps
E1, E2 = 1001, 2002              # boot_epochs: E2 > E1 is a gate restart
VX, WZ = 0.5, -0.125             # the gate's PASS command (exact in binary32)
DEC_VX, DEC_WZ = 1.0, 0.75       # the ACCEPT decisions' velocity: must never reach the drive
N_REJECT = 12                    # proposals 1..12 get REJECT/GEOFENCE
STALL_AT, STALL_S = 32, 0.150    # GateRunTests: the sim's thread loses 150 ms before substep 32
LIVE = dict(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS, latch_reason=rg.LATCH_NONE, vx=VX, wz=WZ)
LATCHED = dict(state=rg.GATE_LATCHED, out_reason=rg.OUT_LATCHED, latch_reason=rg.LATCH_CLOSE_ABRUPT)
PHASES = [  # name, start and end (sim time s, whole steps), period s, sleep before each datagram,
            # boot_epoch, frame fields
    ("live1", 0.00, 0.80, 0.010, False, E1, dict(LIVE, valid_for_us=25000)),
    ("latched", 0.80, 1.20, 0.010, False, E1, LATCHED),
    # 1.20 .. 1.60: silence (longer than the 50 ms plant timeout)
    ("live2", 1.60, 2.10, 0.010, False, E2, dict(LIVE, valid_for_us=25000)),
    ("hold", 2.10, 2.40, 0.010, False, E2, dict(LIVE, out_reason=rg.OUT_HOLD, valid_for_us=25000)),
    ("expired", 2.40, 2.70, 0.010, False, E2, dict(LIVE, valid_for_us=1)),
    ("sparse", 2.70, 3.10, 0.045, True, E2, dict(LIVE, valid_for_us=50000)),
    ("live3", 3.10, DURATION + 0.5, 0.010, False, E2, dict(LIVE, valid_for_us=25000)),  # past the end
]
LIVE_PHASES = ("live1", "live2", "live3")
STATUS_RE = re.compile(r"^t=(\d+\.\d) drive (\d+\.\d\d) m/s(?: \(([A-Z_]+)\))? v -?\d+\.\d\d m/s "
                       r"\| gate (none|LIVE [A-Z_]+|LATCHED[A-Z_()0-9 ]*) \| latched (\d+) "
                       r"\| timeouts (\d+)$")


def bits(*xs):
    return struct.pack("<%dd" % len(xs), *xs)


def decide(seq):
    """The fake guard's answer to proposal `seq`."""
    if seq <= N_REJECT:
        return rg.Decision(seq=seq, decision=rg.REJECT, reason=rg.R_GEOFENCE)
    return rg.Decision(seq=seq, decision=rg.ACCEPT, reason=rg.R_OK, applied_vx=DEC_VX,
                       applied_wz=DEC_WZ)


def step_at(t):
    """The sim step that starts at sim time t (s); phase bounds must be whole steps."""
    k = round(t / amr_sim.DT)
    assert abs(k * amr_sim.DT - t) < 1e-9, "phase bound %r s is not a whole step" % t
    return k


class FakeTarget:
    """The QNX side of a gate run on 127.0.0.1: rg_guardd's proposal port (RNG1 and proposals
    in, one decision per proposal out to decision_port) and rg_gate's RGM1 publisher (to
    motor_port).  The sim's own steps time the publisher's phases, not the wall clock: the sim
    sends one proposal per step, on its substep grid, so the newest proposal's seq - 1 is the
    step k the sim is in, and the publisher is in the phase whose [start, end) holds k * DT
    (none: silent).  When the sim or the whole process stalls, the grid moves (late_substeps)
    and the phases move with it.  Within a phase the datagrams go out on the wall clock, one
    every `period` s, as rg_gate sends one every tick; a phase change wakes the publisher, so
    a phase's first datagram goes out as soon as its step's proposal arrives (lead phases:
    `period` s after it).  All times are this process's time.monotonic(), the sim's clock."""

    def __init__(self, phases, motor_port, decision_port):
        self.phases = [(step_at(ph[1]), step_at(ph[2]), ph) for ph in phases]
        self.motor_addr = ("127.0.0.1", motor_port)
        self.decision_addr = ("127.0.0.1", decision_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.proposal_port = self.sock.getsockname()[1]
        self.dec_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.motor_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.step = None        # the sim's step: the newest proposal's seq - 1 (None before)
        self.sent = []          # (t_send, boot_epoch, pub_seq, phase), in sending order
        self.phase_of = {}      # (boot_epoch, pub_seq) -> phase
        self.inbox = []         # (t_rx, "range", (seq, t_ns, range_m)) or (t_rx, "proposal", Proposal)
        self.replies = []       # the decisions sent
        self.bad = 0            # datagrams that were neither RNG1 nor a valid proposal
        self._cv = threading.Condition()    # guards step; notified on every new step and on close
        self._stop = threading.Event()
        self._threads = [threading.Thread(target=f, daemon=True) for f in (self._serve, self._publish)]
        for t in self._threads:
            t.start()

    def phase_at(self, k):
        """The PHASES entry of step k (None before the first proposal or between phases)."""
        if k is not None:
            for k0, k1, ph in self.phases:
                if k0 <= k < k1:
                    return ph
        return None

    def _serve(self):
        while not self._stop.is_set():
            try:
                data, _addr = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                break
            now = time.monotonic()
            if rg.is_range_packet(data):
                self.inbox.append((now, "range", rg.unpack_range(data)))
                continue
            try:
                p = rg.unpack_proposal(data)
            except rg.BridgeError:
                self.bad += 1
                continue
            self.inbox.append((now, "proposal", p))
            d = decide(p.seq)
            self.dec_tx.sendto(rg.pack_decision(d), self.decision_addr)
            self.replies.append(d)
            with self._cv:      # the sim has started step seq - 1
                if self.step is None or p.seq - 1 > self.step:
                    self.step = p.seq - 1
                    self._cv.notify_all()

    def _hold(self, ph, timeout):
        """Wait up to timeout s; return early when the sim's step leaves phase ph, or on close."""
        with self._cv:
            self._cv.wait_for(lambda: self._stop.is_set() or self.phase_at(self.step) is not ph,
                              timeout)

    def _publish(self):
        seqs = collections.Counter()
        while not self._stop.is_set():
            with self._cv:
                ph = self.phase_at(self.step)
            if ph is None:          # before the first proposal, in the silence, after the end
                self._hold(None, 0.05)
                continue
            name, _start, _end, period, lead, epoch, fields = ph
            if lead:                # every datagram of this phase ends a gap of >= period
                self._hold(ph, period)
                with self._cv:
                    if self.phase_at(self.step) is not ph:
                        continue
            seqs[epoch] += 1
            n = seqs[epoch]
            raw = rg.pack_motor(rg.MotorFrame(boot_epoch=epoch, pub_seq=n, gate_tick=n,
                                              frame_cycle=3 * n + 7, **fields))
            self.phase_of[(epoch, n)] = name
            self.sent.append((time.monotonic(), epoch, n, name))
            self.motor_tx.sendto(raw, self.motor_addr)
            if not lead:
                self._hold(ph, period)

    def close(self):
        self._stop.set()
        with self._cv:
            self._cv.notify_all()
        for t in self._threads:
            t.join(5.0)
        for s in (self.sock, self.dec_tx, self.motor_tx):
            s.close()


def recording_classes():
    """MotorStream, MotorReceiver and Robot subclasses that record what the run does with them
    (patch rg.MotorStream too: MotorReceiver builds its stream from the module's name)."""
    made = {"stream": [], "receiver": [], "robot": []}

    class RecordingStream(rg.MotorStream):
        def __init__(self, *a, **kw):
            super().__init__(*a, **kw)
            self.ingested = {}                   # (boot_epoch, pub_seq) -> (rx, time adopted)
            made["stream"].append(self)

        def ingest(self, data, src, rx):
            verdict = super().ingest(data, src, rx)
            if verdict in ("new", "switch", "back"):
                m = rg.unpack_motor(data)
                self.ingested[(m.boot_epoch, m.pub_seq)] = (rx, time.monotonic())
            return verdict

    class RecordingReceiver(rg.MotorReceiver):
        def __init__(self, *a, **kw):
            self.log = []                        # (time.monotonic() at the call, PlantCmd)
            super().__init__(*a, **kw)
            made["receiver"].append(self)

        def substep(self, now=None):
            t = time.monotonic()
            cmd = super().substep(now)
            self.log.append((t, cmd))
            return cmd

    class RecordingRobot(amr_sim.Robot):
        def __init__(self):
            super().__init__()
            self.calls = []                      # (cmd_vx, cmd_wz, dt) of every step()
            made["robot"].append(self)

        def step(self, cmd_vx, cmd_wz, dt):
            self.calls.append((cmd_vx, cmd_wz, dt))
            super().step(cmd_vx, cmd_wz, dt)

    return RecordingStream, RecordingReceiver, RecordingRobot, made


def stalling_drive(stall_at, stall_s):
    """A GateDrive subclass that makes the sim's thread lose stall_s s before substep stall_at,
    as a loaded machine would, and records each substep's start lag after its deadline (patch
    amr_sim.GateDrive with it); and the list of the instances it made."""
    made = []

    class StallingDrive(amr_sim.GateDrive):
        def __init__(self, *a, **kw):
            super().__init__(*a, **kw)
            self.lags = {}                       # substep j -> start lag after its deadline (s)
            made.append(self)

        def wait(self, j):
            if j == stall_at:
                time.sleep(stall_s)
            due = None if self.origin is None else self.origin + j * self.dt
            super().wait(j)
            self.lags[j] = 0.0 if due is None else self.clock() - due

    return StallingDrive, made


def read_csv(path):
    with open(path, newline="") as f:
        first = f.readline()
        rows = list(csv.reader(f))
    assert first.startswith("# meta ")
    return json.loads(first[7:]), rows[0], rows[1:]


class GateRunTests(unittest.TestCase):
    @classmethod
    def _run_once(cls, attempt):
        """One gate run against a new FakeTarget on new ports; returns (made, drives)."""
        cls.csv_path = os.path.join(cls.tmp, "gate%d.csv" % attempt)
        decision_port, cls.motor_port = amr_sim.free_port(), amr_sim.free_port()
        cls.fake = FakeTarget(PHASES, cls.motor_port, decision_port)
        Stream, Receiver, Robot, made = recording_classes()
        Drive, drives = stalling_drive(STALL_AT, STALL_S)
        cls.status = io.StringIO()
        try:
            with mock.patch.object(rg, "MotorStream", Stream), \
                    mock.patch.object(rg, "MotorReceiver", Receiver), \
                    mock.patch.object(amr_sim, "Robot", Robot), \
                    mock.patch.object(amr_sim, "GateDrive", Drive):
                t = time.monotonic()
                cls.s = amr_sim.run("none", True, qnx_ip="127.0.0.1", seed=1, duration=DURATION,
                                    csv_path=cls.csv_path, proposal_port=cls.fake.proposal_port,
                                    decision_port=decision_port, realtime=True, motion="legacy",
                                    actuation="gate", motor_port=cls.motor_port,
                                    status=cls.status)
                cls.wall = time.monotonic() - t
        finally:
            cls.fake.close()
        return made, drives

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix="rg_amr_gate_")
        # free_port() closes the port it found and the sim binds it later without SO_REUSEADDR, so
        # another socket can take it in between (EADDRINUSE, seen on macOS): retry on new ports.
        for attempt in range(3):
            try:
                made, drives = cls._run_once(attempt)
                break
            except OSError as e:
                if e.errno != errno.EADDRINUSE or attempt == 2:
                    raise
        (cls.stream,), (cls.receiver,), (cls.robot,), (cls.drive,) = (
            made["stream"], made["receiver"], made["robot"], drives)
        cls.log = cls.receiver.log
        cls.meta, cls.header, cls.rows = read_csv(cls.csv_path)
        cls.col = {c: i for i, c in enumerate(cls.header)}
        # "the next substep" after a datagram was adopted comes at most one substep plus the
        # run's own worst start lag (but the injected stall's) later; one more substep and 5 ms
        # cover the step's work before its first substep (propose, send) and scheduling noise
        # between the sleep and the call
        lag = max(v for j, v in cls.drive.lags.items() if j != STALL_AT)
        cls.slack = 2 * SUBDT + lag + 0.005

    def adopted(self, phase, which):
        """(rx, time adopted) of the first (which=0) or last (-1) datagram of `phase`."""
        sent = [(e, n) for _, e, n, ph in self.fake.sent if ph == phase]
        return self.stream.ingested[sent[which]]

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def phase(self, cmd):
        f = cmd.frame
        return None if f is None else self.fake.phase_of[(f.boot_epoch, f.pub_seq)]

    def value(self, k, name):
        return self.rows[k][self.col[name]]

    def info(self):
        return "summary %s; wall %.3f s" % ({k: v for k, v in self.s.items() if k != "plant"},
                                             self.wall)

    # ------------------------------------------------------------------ pacing
    def test_substeps_are_paced_by_the_wall_clock_and_the_run_is_short(self):
        steps = int(round(DURATION / amr_sim.DT))
        self.assertEqual(self.s["steps"], steps)
        self.assertEqual(len(self.log), steps * SUB)
        ts = [t for t, _ in self.log]
        gaps = [b - a for a, b in zip(ts, ts[1:])]
        self.assertGreater(min(gaps), 0.0)
        self.assertTrue(0.015 <= statistics.median(gaps) <= 0.025, statistics.median(gaps))
        for k in range(0, len(ts), SUB):         # 5 samples spread over each step, never a burst
            self.assertGreaterEqual(ts[k + SUB - 1] - ts[k], 2 * SUBDT, k)
        self.assertGreaterEqual(self.wall, (len(ts) - 1) * SUBDT - 0.005)
        self.assertLess(self.wall, DURATION * 1.5 + 1.0, self.info())
        # the injected stall: its substep started late by the stall less one substep, and the
        # grid moved to it (late_substeps) instead of catching up
        self.assertGreaterEqual(self.drive.lags[STALL_AT], STALL_S - SUBDT - 0.001, self.info())
        self.assertGreaterEqual(self.s["late_substeps"], 1, self.info())
        self.assertGreaterEqual(self.s["max_substep_lag_ms"], 1000 * (STALL_S - SUBDT) - 1)
        self.assertFalse(self.receiver.alive)    # the receive thread was closed
        self.assertEqual(self.receiver.sock.fileno(), -1)

    def test_proposals_and_rng1_go_out_as_in_decision_mode(self):
        steps = len(self.rows)
        self.assertEqual(self.fake.bad, 0)
        self.assertEqual([kind for _, kind, _ in self.fake.inbox], ["range", "proposal"] * steps)
        ranges = [v for _, kind, v in self.fake.inbox if kind == "range"]
        props = [v for _, kind, v in self.fake.inbox if kind == "proposal"]
        self.assertEqual([p.seq for p in props], list(range(1, steps + 1)))
        self.assertEqual([r[0] for r in ranges], list(range(steps)))   # RNG1 carries the last seq
        for k, (rng1, p) in enumerate(zip(ranges, props)):
            self.assertAlmostEqual(rng1[2], float(self.value(k, "range_m")), delta=1e-4)
            self.assertAlmostEqual(p.vx, float(self.value(k, "req_vx")), delta=1e-4)
            self.assertAlmostEqual(p.wz, float(self.value(k, "req_wz")), delta=1e-4)
            self.assertEqual(p.source, rg.SRC_PLANNER)
        tp = [t for t, kind, _ in self.fake.inbox if kind == "proposal"]
        self.assertTrue(0.09 <= statistics.median(b - a for a, b in zip(tp, tp[1:])) <= 0.11)
        # no extra RNG draws: per step the sensor noise, then the planner's perception noise
        rng = random.Random(1)
        for k in range(steps):
            noise = rng.gauss(0, amr_sim.SENSOR_SIGMA)
            rng.gauss(0, 0.05)
            got = float(self.value(k, "range_m")) - float(self.value(k, "nearest_m"))
            self.assertAlmostEqual(got, noise, delta=2e-4, msg=k)

    # ------------------------------------------------------- what moves the robot
    def test_only_the_plant_command_moves_the_robot(self):
        calls = self.robot.calls
        self.assertEqual(len(calls), len(self.log))
        for (t, cmd), (vx, wz, dt) in zip(self.log, calls):
            self.assertEqual(dt, SUBDT)
            self.assertEqual(bits(vx, wz), bits(cmd.vx, cmd.wz))
            if cmd.applied:          # motion only from a confirmed LIVE PASS, bit for bit
                self.assertEqual(cmd.why, "PASS")
                self.assertTrue(cmd.frame.live_pass)
                self.assertEqual((vx, wz), (VX, WZ))
                self.assertIn(self.phase(cmd), LIVE_PHASES + ("sparse",))
            else:                    # every other substep commands +0.0
                self.assertEqual(bits(vx, wz), bits(0.0, 0.0), cmd.why)
        self.assertTrue(any(c.applied for _, c in self.log))
        self.assertNotIn(DEC_VX, [vx for vx, _, _ in calls])

    def test_motion_while_live(self):
        for ph in LIVE_PHASES:
            cmds = [c for _, c in self.log if self.phase(c) == ph]
            self.assertGreaterEqual(len(cmds), 10, ph)
            share = sum(c.applied for c in cmds) / len(cmds)
            self.assertGreaterEqual(share, 0.7, (ph, collections.Counter(c.why for c in cmds)))
        x0, x8 = float(self.value(0, "x")), float(self.value(8, "x"))   # pose at 0.0 s and 0.8 s
        self.assertGreater(x8 - x0, 0.15)

    def test_zero_within_one_substep_after_the_first_latched_datagram(self):
        _rx, t_adopt = self.adopted("latched", 0)
        j0 = next(j for j, (_, c) in enumerate(self.log)
                  if c.frame is not None and c.frame.state != rg.GATE_LIVE)
        self.assertLess(self.log[j0 - 1][0], t_adopt)   # j0 is the first substep after it ...
        self.assertLessEqual(self.log[j0][0] - t_adopt, self.slack, self.info())  # ... in time
        j2 = next(j for j, (_, c) in enumerate(self.log)
                  if c.frame is not None and c.frame.boot_epoch == E2)
        whys = collections.Counter(c.why for _, c in self.log[j0:j2])
        self.assertFalse(any(c.applied for _, c in self.log[j0:j2]))
        self.assertEqual(set(whys), {"LATCHED", "TIMEOUT"})
        self.assertEqual(whys["LATCHED"], self.s["gate_latched_substeps"])
        self.assertGreaterEqual(whys["LATCHED"], 10)

    def test_plant_timeout_during_the_silence(self):
        last = [(e, n) for _, e, n, ph in self.fake.sent if ph == "latched"][-1]
        rx_last, _ = self.stream.ingested[last]
        win = [c for t, c in self.log if t >= rx_last + 0.051 and c.frame is not None
               and (c.frame.boot_epoch, c.frame.pub_seq) == last]       # silence: still newest
        self.assertGreaterEqual(len(win), 10)
        self.assertEqual({c.why for c in win}, {"TIMEOUT"})
        self.assertTrue(all(c.age_s > self.receiver.timeout_ms / 1000.0 for c in win))
        self.assertGreaterEqual(self.s["plant_timeouts"], 1)

    def test_motion_again_after_the_epoch_switch(self):
        self.assertEqual(self.s["epoch_switches"], 1)
        e2_first = [c for _, c in self.log
                    if c.frame is not None and (c.frame.boot_epoch, c.frame.pub_seq) == (E2, 1)]
        self.assertFalse(any(c.applied for c in e2_first))   # a new stream's first datagram waits
        self.assertLessEqual({c.why for c in e2_first}, {"UNCONFIRMED", "VALID_EXPIRED", "TIMEOUT"})
        self.assertGreaterEqual(self.s["plant"]["motor_unconfirmed"], 2)   # E1's and E2's first
        _rx, t2 = self.stream.ingested[(E2, 2)]          # the datagram that confirms the stream
        after = [(t, c) for t, c in self.log if t > t2 and self.phase(c) == "live2"]
        self.assertTrue(any(c.applied for _, c in after[:3]), [c.why for _, c in after[:3]])

    def test_zero_on_hold_expired_and_unconfirmed(self):
        by = collections.defaultdict(collections.Counter)
        for _, c in self.log:
            by[self.phase(c)][c.why] += 1
            if self.phase(c) in ("hold", "expired"):
                self.assertFalse(c.applied)
        self.assertLessEqual(set(by["hold"]), {"HOLD", "TIMEOUT"})    # its vx 0.5 is not applied
        self.assertGreaterEqual(by["hold"]["HOLD"], 5)
        self.assertLessEqual(set(by["expired"]), {"VALID_EXPIRED", "TIMEOUT"})
        self.assertGreaterEqual(by["expired"]["VALID_EXPIRED"], 5)
        self.assertLessEqual(set(by["sparse"]), {"UNCONFIRMED", "TIMEOUT", "PASS"})
        self.assertGreaterEqual(by["sparse"]["UNCONFIRMED"], 3)
        self.assertGreaterEqual(1 - by["sparse"]["PASS"] / sum(by["sparse"].values()), 0.8,
                                by["sparse"])
        self.assertGreaterEqual(self.s["plant_valid_expired"], 5)

    # ---------------------------------------------------------------- counters
    def test_counters_are_those_of_the_plant_that_moved_the_robot(self):
        p, n = self.s["plant"], len(self.log)
        whys = collections.Counter(c.why for _, c in self.log)
        self.assertEqual(p["substeps"], n)
        self.assertEqual(p["pass_substeps"], whys["PASS"])
        self.assertEqual(p["zero_substeps"], n - whys["PASS"])
        self.assertEqual(p["gate_latched_substeps"], whys["LATCHED"])
        self.assertEqual(p["plant_timeout_substeps"], whys["TIMEOUT"])
        self.assertEqual(p["plant_unconfirmed"], whys["UNCONFIRMED"])
        self.assertEqual(p["plant_no_stream_substeps"], whys["NO_STREAM"])
        self.assertEqual((p["plant_clock_back"], whys["CLOCK"], p["plant_nonfinite"]), (0, 0, 0))
        key = lambda c: (c.frame.boot_epoch, c.frame.pub_seq)  # noqa: E731
        timeout_s = self.receiver.stream.timeout_s
        self.assertEqual(p["plant_timeouts"],
                         len({key(c) for _, c in self.log if c.frame and c.age_s > timeout_s}))
        self.assertEqual(p["plant_valid_expired"],
                         len({key(c) for _, c in self.log if c.frame and c.frame.live_pass
                              and c.age_s > c.frame.valid_for_us / 1e6}))
        for k in ("plant_timeouts", "plant_valid_expired", "gate_latched_substeps", "motor_rx",
                  "motor_gaps", "epoch_switches"):
            self.assertEqual(self.s[k], p[k], k)
        # every datagram sent was received, valid and adopted in sending order; the last few
        # may still be in flight when the run reads its counters
        sent = [(e, n) for _, e, n, _ in self.fake.sent]
        t_end = self.log[-1][0]
        settled = sum(t < t_end - 0.05 for t, _, _, _ in self.fake.sent)
        self.assertTrue(settled <= p["motor_rx"] <= len(sent), (settled, p["motor_rx"], len(sent)))
        self.assertEqual(p["motor_accepted"], p["motor_rx"])
        self.assertEqual(list(self.stream.ingested)[:p["motor_rx"]], sent[:p["motor_rx"]])
        self.assertEqual((p["motor_gaps"], p["motor_lost"], p["epoch_back"]), (0, 0, 0))
        self.assertEqual(sum(v for k, v in p.items() if k.startswith("motor_drop_")), 0)
        self.assertEqual(p["motor_rx_errors"], 0)
        self.assertEqual((self.s["plant_timeout_ms"], self.s["confirm_gap_ms"]), (50, 25.0))
        self.assertEqual((self.s["motor_source"], self.s["motor_port"]), ("127.0.0.1", self.motor_port))
        self.assertEqual(self.s["actuation"], "gate")

    # -------------------------------------------------------- decisions observed
    def test_decisions_are_observed_for_feedback_and_the_csv_only(self):
        sent = len(self.fake.replies)
        seen = self.s["decisions_observed"]
        self.assertTrue(sent - 1 <= seen <= sent, (seen, sent))   # the last may come after the run
        self.assertEqual(self.s["decisions"], {"REJECT": N_REJECT, "ACCEPT": seen - N_REJECT})
        self.assertEqual(self.s["non_accept_by_reason"], {"REJECT/GEOFENCE": N_REJECT})
        self.assertIn("not applied", self.s["decisions_note"])
        self.assertEqual(sum(int(self.value(k, "decisions_rx")) for k in range(len(self.rows))), seen)
        dec = ["%s/%s" % (self.value(k, "decision"), self.value(k, "reason"))
               for k in range(len(self.rows))]
        n_none = sum(d == "NONE/-" for d in dec)
        self.assertLessEqual(n_none, 1)
        self.assertEqual(dec[:n_none], ["NONE/-"] * n_none)             # only before the first
        first_accept = dec.index("ACCEPT/OK")
        self.assertIn(first_accept, (N_REJECT, N_REJECT + 1))
        self.assertEqual(set(dec[n_none:first_accept]), {"REJECT/GEOFENCE"})
        self.assertEqual(set(dec[first_accept:]), {"ACCEPT/OK"})
        # planner feedback still works: 10 REJECT/GEOFENCE in a row abandon the goal
        goals = [(float(self.value(k, "goal_x")), float(self.value(k, "goal_y")))
                 for k in range(len(self.rows))]
        change = next(k for k, g in enumerate(goals) if g != goals[0])
        self.assertEqual(goals[0], amr_sim.GOALS[0])
        self.assertIn(change, (10, 11))
        self.assertEqual(set(goals[change:]), {tuple(float(v) for v in amr_sim.GOALS[1])})

    # --------------------------------------------------------------------- CSV
    def test_csv_gate_columns(self):
        self.assertEqual(self.header[-len(amr_sim.GATE_COLUMNS):], amr_sim.GATE_COLUMNS)
        self.assertEqual(len(self.rows), len(self.log) // SUB)
        for k, row in enumerate(self.rows):
            for c in amr_sim.GATE_COLUMNS:
                float(row[self.col[c]])                       # numeric only
            sub = [c for _, c in self.log[k * SUB:(k + 1) * SUB]]
            last, f = sub[-1], sub[-1].frame
            mean_vx, mean_wz = (sum(c.vx for c in sub) / SUB, sum(c.wz for c in sub) / SUB)
            want = {"motor_vx": round(last.vx, 4), "motor_wz": round(last.wz, 4),
                    "applied_vx": round(mean_vx, 4), "applied_wz": round(mean_wz, 4),
                    "zero_substeps": sum(not c.applied for c in sub),
                    "gate_state": -1 if f is None else int(f.state == rg.GATE_LIVE),
                    "gate_out_reason": -1 if f is None else f.out_reason,
                    "gate_latch_reason": -1 if f is None else f.latch_reason,
                    "frame_cycle_lo": -1 if f is None else 3 * f.pub_seq + 7,
                    "stream_age_ms": -1 if f is None else round(last.age_s * 1000.0, 2)}
            got = {c: float(row[self.col[c]]) for c in want}
            self.assertEqual(got, {c: float(v) for c, v in want.items()}, k)
        self.assertEqual(sum(int(r[self.col["zero_substeps"]]) for r in self.rows),
                         self.s["plant"]["zero_substeps"])
        for key, want in (("actuation", "gate"), ("plant_timeout_ms", 50), ("confirm_gap_ms", 25.0),
                          ("motor_source", "127.0.0.1"), ("motor_port", self.motor_port)):
            self.assertEqual(self.meta[key], want, key)
        self.assertEqual(self.meta["summary"]["motor_rx"], self.s["motor_rx"])
        # the HTML renderer float()s every column but source/decision/reason
        import render_html
        _meta, cols, rows = render_html.load(self.csv_path)
        self.assertEqual(cols, self.header)
        render_html.render(self.csv_path, os.path.join(self.tmp, "gate.html"))

    def test_status_lines_and_text_summary(self):
        lines = self.status.getvalue().splitlines()
        self.assertEqual(len(lines), len(self.rows) // amr_sim.GATE_STATUS_STEPS)
        latched = []
        for i, ln in enumerate(lines):
            m = STATUS_RE.match(ln)
            self.assertIsNotNone(m, ln)
            self.assertEqual(m.group(1), "%.1f" % (0.5 * (i + 1)))
            latched.append(int(m.group(5)))
            # the line describes the step's last substep: its command and its newest datagram
            cmd = self.log[(i + 1) * amr_sim.GATE_STATUS_STEPS * SUB - 1][1]
            drive = "%.2f m/s" % cmd.vx if cmd.applied else "0.00 m/s (%s)" % cmd.why
            self.assertIn("drive %s v " % drive, ln)
            f = cmd.frame
            gate = ("none" if f is None else "LIVE " + f.out_name if f.state == rg.GATE_LIVE
                    else "%s %s" % (f.state_name, f.latch_name))
            self.assertIn("| gate %s |" % gate, ln)
        self.assertEqual(latched, sorted(latched))
        self.assertLessEqual(latched[-1], self.s["gate_latched_substeps"])
        text = "\n".join(lines)
        for part in ("gate LIVE PASS", "gate LATCHED CLOSE_ABRUPT", "(TIMEOUT)"):
            self.assertIn(part, text)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            amr_sim.print_summary(self.s)
        text = out.getvalue()
        self.assertIn("decisions (observed, not applied): ACCEPT=", text)
        for head in ("actuation         : gate, RGM1 from 127.0.0.1 on UDP %d" % self.motor_port,
                     "plant             : timeouts %d" % self.s["plant_timeouts"],
                     "motor stream      : rx %d" % self.s["motor_rx"], "pacing            : "):
            self.assertIn(head, text)


class GateCliTests(unittest.TestCase):
    """The command line: gate options reach run(), the JSON on stdout stays parseable (status
    lines go to stderr), --plant-timeout-ms shortens the timeout and halves into the gap."""

    def test_cli_gate_run(self):
        tmp = tempfile.mkdtemp(prefix="rg_amr_gate_cli_")
        self.addCleanup(shutil.rmtree, tmp, True)
        decision_port, motor_port = amr_sim.free_port(), amr_sim.free_port()
        fake = FakeTarget([("live", 0.0, 0.6, 0.010, False, E1, dict(LIVE, valid_for_us=25000)),
                           ("latched", 0.6, 1.2, 0.010, False, E1, LATCHED)],
                          motor_port, decision_port)
        self.addCleanup(fake.close)
        path = os.path.join(tmp, "cli.csv")
        cmd = [sys.executable, os.path.join(ROOT, "sim", "amr_sim.py"), "--scenario", "none",
               "--motion", "legacy", "--duration", "1.0", "--actuation", "gate",
               "--qnx-ip", "127.0.0.1", "--realtime", "--proposal-port", str(fake.proposal_port),
               "--decision-port", str(decision_port), "--motor-port", str(motor_port),
               "--plant-timeout-ms", "40", "--json", "--csv", path]
        p = subprocess.run(cmd, capture_output=True, text=True, cwd=tmp, timeout=120)
        self.assertEqual(p.returncode, 0, p.stderr)
        (s,) = json.loads(p.stdout)
        self.assertEqual((s["actuation"], s["motor_source"], s["motor_port"]),
                         ("gate", "127.0.0.1", motor_port))
        self.assertEqual((s["plant_timeout_ms"], s["confirm_gap_ms"]), (40.0, 20.0))
        self.assertGreater(s["plant"]["pass_substeps"], 0)
        self.assertGreater(s["gate_latched_substeps"], 0)
        self.assertEqual(s["decisions"].get("REJECT"), min(N_REJECT, s["decisions_observed"]))
        lines = [ln for ln in p.stderr.splitlines() if ln.startswith("t=")]
        self.assertEqual([ln[:6] for ln in lines], ["t=0.5 ", "t=1.0 "], p.stderr)
        self.assertTrue(all(STATUS_RE.match(ln) for ln in lines), lines)
        self.assertNotIn("Traceback", p.stderr)
        _meta, header, rows = read_csv(path)
        self.assertEqual(header[-len(amr_sim.GATE_COLUMNS):], amr_sim.GATE_COLUMNS)
        self.assertEqual(len(rows), 10)


class GateDriveUnitTests(unittest.TestCase):
    """GateDrive on a fake clock and fake stream/decision sources (no sockets, no waiting)."""

    def fake_clock(self, oversleep=0.0):
        t = {"now": 100.0, "slept": []}

        def sleep(s):
            self.assertGreater(s, 0.0)
            t["slept"].append(s)
            t["now"] += s + oversleep
        return t, (lambda: t["now"]), sleep

    def test_deadlines_are_20_ms_apart_never_early_and_never_caught_up(self):
        t, clock, sleep = self.fake_clock()
        d = amr_sim.GateDrive(None, None, None, clock=clock, sleep=sleep)
        d.wait(0)                                   # the run's first substep sets the grid
        self.assertEqual((d.origin, t["slept"]), (100.0, []))
        t["now"] += 0.005                           # 5 ms of work
        d.wait(1)
        self.assertAlmostEqual(t["now"], 100.020, places=9)
        self.assertAlmostEqual(sum(t["slept"]), 0.015, places=9)
        t["now"] += 0.019                           # 1 ms before substep 2: sleeps 1 ms
        d.wait(2)
        self.assertAlmostEqual(t["now"], 100.040, places=9)
        self.assertAlmostEqual(sum(t["slept"]), 0.016, places=9)
        t["now"] += 0.030                           # 10 ms late for substep 3: no sleep, grid kept
        n = len(t["slept"])
        d.wait(3)
        self.assertEqual((len(t["slept"]), d.late), (n, 0))
        self.assertAlmostEqual(d.max_lag, 0.010, places=9)
        d.wait(4)                                   # substep 4 is still due at 100.080
        self.assertAlmostEqual(t["now"], 100.080, places=9)
        t["now"] += 0.075                           # a stall: 55 ms past substep 5's deadline
        d.wait(5)
        self.assertEqual(d.late, 1)                 # the grid moves to now, no burst to catch up
        self.assertAlmostEqual(d.max_lag, 0.055, places=9)
        d.wait(6)
        self.assertAlmostEqual(t["now"], 100.155 + 0.020, places=9)

    def test_a_sleep_that_returns_early_is_repeated(self):
        t, clock, _ = self.fake_clock()
        calls = []

        def short_sleep(s):
            calls.append(s)
            t["now"] += s / 2 if len(calls) == 1 else s     # the first returns halfway
        d = amr_sim.GateDrive(None, None, None, clock=clock, sleep=short_sleep)
        d.wait(0)
        d.wait(1)
        self.assertGreaterEqual(t["now"], d.origin + SUBDT)
        self.assertEqual(len(calls), 2)
        self.assertAlmostEqual(calls[1], SUBDT / 2, places=9)

    def test_sample_drains_decisions_then_takes_the_plant_command(self):
        order = []
        batches = [[rg.Decision(seq=1, decision=rg.REJECT, reason=rg.R_GEOFENCE)], [],
                   [rg.Decision(seq=2, decision=rg.ACCEPT, applied_vx=1.0),
                    rg.Decision(seq=3, decision=rg.STOP, reason=rg.R_ZONE_LIMIT)], [], []]
        frame = rg.unpack_motor(rg.pack_motor(rg.MotorFrame(**dict(LIVE, valid_for_us=25000),
                                                           boot_epoch=E1, pub_seq=9,
                                                           frame_cycle=34)))
        cmds = [rg.PlantCmd(0.0, 0.0, 0.0, False, "NO_STREAM", None, None),
                rg.PlantCmd(0.0, 0.0, 0.0, False, "UNCONFIRMED", frame, 0.004),
                rg.PlantCmd(VX, 0.0, WZ, True, "PASS", frame, 0.012),
                rg.PlantCmd(VX, 0.0, WZ, True, "PASS", frame, 0.031),
                rg.PlantCmd(VX, 0.0, WZ, True, "PASS", frame, 0.0123456)]

        class Receiver:
            def drain(self):
                order.append("drain")
                return batches.pop(0)

        class Motor:
            def substep(self):
                order.append("substep")
                return cmds.pop(0)

        class Planner:
            def feedback(self, dec, reason):
                order.append((dec, reason))

        t, clock, sleep = self.fake_clock()
        d = amr_sim.GateDrive(Motor(), Receiver(), Planner(), clock=clock, sleep=sleep)
        d.wait(0)
        got = [d.sample(j) for j in range(SUB)]
        self.assertEqual(got, [(0.0, 0.0), (0.0, 0.0), (VX, WZ), (VX, WZ), (VX, WZ)])
        self.assertEqual(order, ["drain", (rg.REJECT, rg.R_GEOFENCE), "substep", "drain",
                                 "substep", "drain", (rg.ACCEPT, rg.R_OK),
                                 (rg.STOP, rg.R_ZONE_LIMIT), "substep", "drain", "substep",
                                 "drain", "substep"])
        self.assertEqual(d.decision, ("STOP", "ZONE_LIMIT"))       # the latest observed
        self.assertEqual((d.observed, d.counts), (3, {"REJECT": 1, "ACCEPT": 1, "STOP": 1}))
        self.assertEqual(d.reasons, {("REJECT", "GEOFENCE"): 1, ("STOP", "ZONE_LIMIT"): 1})
        (mvx, mwz), cols = d.end_step()
        self.assertEqual((mvx, mwz), (3 * VX / SUB, 3 * WZ / SUB))
        self.assertEqual(cols, [VX, WZ, 1, rg.OUT_PASS, rg.LATCH_NONE, 34, 12.35, 2, 3])
        self.assertEqual((d.zero, d.dec_rx, d.sum_vx), (0, 0, 0.0))   # reset for the next step


class GateRefusalTests(unittest.TestCase):
    """Gate mode refuses what it cannot do, before it binds anything, and closes what it bound."""

    def test_run_refuses_bad_arguments(self):
        ok = dict(qnx_ip="127.0.0.1", realtime=True, actuation="gate", duration=0.1,
                  proposal_port=amr_sim.free_port(), decision_port=amr_sim.free_port(),
                  motor_port=amr_sim.free_port())
        bad = [dict(actuation="motor"),                          # unknown actuation
               dict(qnx_ip=None),                                # the mock has no gate
               dict(realtime=False),                             # the stream needs the wall clock
               dict(guard=False),
               dict(plant_timeout_ms=60),                        # longer than the spec's 50 ms
               dict(plant_timeout_ms=0),
               dict(qnx_ip="localhost"),                         # not an IPv4 address
               dict(actuation="decision", plant_timeout_ms=40)]  # gate only
        for b in bad:
            with self.subTest(b), self.assertRaises(ValueError):
                amr_sim.run("none", **dict(ok, **b))

    def bind(self, port):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(s.close)
        s.bind(("0.0.0.0", port))               # no SO_REUSEADDR: fails while anyone holds it
        return s

    def test_a_busy_motor_port_fails_before_anything_else_is_bound(self):
        motor_port, decision_port = amr_sim.free_port(), amr_sim.free_port()
        self.bind(motor_port)
        with self.assertRaises(OSError) as ctx:
            amr_sim.run("none", qnx_ip="127.0.0.1", realtime=True, actuation="gate", duration=0.1,
                        proposal_port=amr_sim.free_port(), decision_port=decision_port,
                        motor_port=motor_port)
        self.assertEqual(ctx.exception.errno, errno.EADDRINUSE)
        self.bind(decision_port)                # the decision socket was never opened

    def test_an_exception_mid_run_closes_every_socket(self):
        _Stream, Receiver, _Robot, made = recording_classes()
        motor_port, decision_port = amr_sim.free_port(), amr_sim.free_port()

        class BrokenStatus(io.StringIO):
            def write(self, text):
                raise RuntimeError("status sink failed")

        with mock.patch.object(rg, "MotorReceiver", Receiver), \
                self.assertRaisesRegex(RuntimeError, "status sink failed"):
            amr_sim.run("none", qnx_ip="127.0.0.1", realtime=True, actuation="gate", duration=1.0,
                        proposal_port=amr_sim.free_port(), decision_port=decision_port,
                        motor_port=motor_port, status=BrokenStatus())
        (r,) = made["receiver"]
        self.assertEqual(len(r.log), amr_sim.GATE_STATUS_STEPS * SUB)  # failed at the 1st status
        self.assertFalse(r.alive)
        self.bind(motor_port)
        self.bind(decision_port)

    def test_cli_refusals(self):
        base = ["amr_sim.py", "--actuation", "gate", "--qnx-ip", "127.0.0.1", "--realtime"]
        cases = [
            (["amr_sim.py", "--actuation", "gate", "--realtime"], "needs --qnx-ip"),
            (["amr_sim.py", "--actuation", "gate", "--qnx-ip", "127.0.0.1"], "needs --realtime"),
            (["amr_sim.py", "--actuation", "gate", "--qnx-ip", "qnx.local", "--realtime"],
             "IPv4 address"),
            (base + ["--guard", "both"], "needs --guard on"),
            (base + ["--plant-timeout-ms", "60"], "--plant-timeout-ms"),
            (base + ["--plant-timeout-ms", "nan"], "--plant-timeout-ms"),
            (base + ["--motor-port", "70000"], "--motor-port"),
            (["amr_sim.py", "--motor-port", "5000"], "only apply to --actuation gate"),
            (["amr_sim.py", "--plant-timeout-ms", "40"], "only apply to --actuation gate"),
            (["amr_sim.py", "--actuation", "motor"], "invalid choice"),
        ]
        for argv, msg in cases:
            err = io.StringIO()
            with self.subTest(argv), mock.patch.object(sys, "argv", argv), \
                    contextlib.redirect_stderr(err), self.assertRaises(SystemExit) as ctx:
                amr_sim.main()
            self.assertEqual(ctx.exception.code, 2, argv)
            self.assertIn(msg, err.getvalue(), argv)

    def test_help_names_the_gate_options(self):
        out = io.StringIO()
        with mock.patch.object(sys, "argv", ["amr_sim.py", "--help"]), \
                contextlib.redirect_stdout(out), self.assertRaises(SystemExit):
            amr_sim.main()
        for opt in ("--actuation {decision,gate}", "--motor-port", "--plant-timeout-ms"):
            self.assertIn(opt, out.getvalue())


if __name__ == "__main__":
    unittest.main()
