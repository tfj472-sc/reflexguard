"""The runner's status line and run.csv against amr_sim's own gate mode (build group L2).

StatusLineTests: core.status_line(cmd, stream, t, v) is amr_sim.GateDrive.status, line for line,
for every kind of plant command and gate datagram (none yet, LIVE PASS, LIVE not PASS, LATCHED,
an unknown state byte, unknown reason codes), and every line matches wire.STATUS_LINE_RE.

GoldenRunTests: amr_sim.run(actuation="gate", motion="legacy") and core.run_take with World2D
run on the SAME scripted plant commands (one rg_bridge.PlantCmd per substep: no stream, LIVE
PASS with varying commands, ZERO_CMD, LATCHED, TIMEOUT, UNCONFIRMED, an unknown state byte) and
the SAME scripted decisions (released in the middle of a step, some a step late, some never; a
run of REJECT/GEOFENCE that makes the planner replan), on fake clocks:
  - amr_sim's MotorReceiver, ProposalSender and DecisionReceiver are replaced by the scripted
    objects (unittest.mock on rg_bridge), and its GateDrive gets a support.FakeClock, so its
    wall-clock pacing takes no time;
  - the runner gets the same objects through a stand-in plant (pull, substep(due), stream).
Then, per scenario (9 s each, into the attack window): run.csv rows equal amr_sim's CSV rows
(the runner's appended contact column aside), its header is amr_sim's plus contact, the CSV meta
and the summary have amr_sim's keys and values (late_substeps and max_substep_lag_ms null), the
status lines are identical, and so is every RNG1 and RGP1 sent (same RNG draws in the same
order), the slowdown backdating (t_sent_ns) included: both sides' stamp clocks are pinned to
NOW_NS. GATE_COLUMNS therefore equal amr_sim.GateDrive.end_step's on a fake clock.

GoldenDriveTests: the same comparison on scripts that drive the robot (every substep LIVE PASS,
20 s), into the charging bay's keep-out box and into people, so collisions, collision steps,
the minimum distance, keep-out steps and the contact column are exercised (counts > 0), and
contact is recounted from state100.csv with world2d.footprint_contact.

RGS1TapTests: the runner's L1s records (--state-udp) against amr_sim's own inline tap
(RG_STATE_UDP) on the same scripted target: every field but the run id is equal, except dec and
reason, where the runner leads by exactly one substep on this rig (it drains decisions on every
tick, amr_sim at every substep).

Run from the tree root: python3 -m unittest discover -s sim/isaac/tests -p test_golden_status.py -v
"""
import contextlib
import csv
import io
import json
import math
import os
import random
import socket
import threading
import time
import types
import unittest
from unittest import mock

import support

import amr_sim  # noqa: E402
import rg_bridge as rg  # noqa: E402
from rgisaac import core, plant, wire, world2d  # noqa: E402

SRC = "127.0.0.1"
MOTOR_PORT = 40404          # a value only: nothing binds it
DURATION = 9.0              # 90 steps, the attack window starts at step 80
DRIVE_DURATION = 20.0       # the driving scripts: long enough to reach the bay and people
NOW_NS = 5 * 10 ** 12       # the stamp clock of both sides (amr_sim's time.clock_gettime_ns and
                            # time.monotonic_ns patched, the runner's ns_clock):
                            # t_sent_ns = NOW_NS - the proposal's age


# ============================================================================ scripted plant
def frame(**kw):
    return rg.MotorFrame(**kw)


def plant_script(n, seed=5):
    """n PlantCmds, deterministic: no stream first, then segments of every kind."""
    rnd = random.Random(seed)
    out = []
    pub = 0
    for j in range(n):
        pub += 2
        age = round(rnd.uniform(0.0005, 0.024), 6)
        if j < 6:
            out.append(rg.PlantCmd(0.0, 0.0, 0.0, False, "NO_STREAM", None, None))
            continue
        kind = (j // 7) % 9
        common = dict(boot_epoch=1001, pub_seq=pub, gate_tick=pub, frame_cycle=pub // 2,
                      dec_seq=j // 5, frame_flags=rg.GATE_F_HELD)
        if kind in (0, 1, 2, 3):                    # LIVE PASS, varying commands
            vx = round(rnd.uniform(-0.2, 1.3), 3)
            wz = round(rnd.uniform(-1.2, 1.2), 3)
            f = frame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS, latch_reason=rg.LATCH_NONE,
                      fresh=2, vx=vx, wz=wz, valid_for_us=25000, **common)
            out.append(rg.PlantCmd(vx, 0.0, wz, True, "PASS", f, age))
        elif kind == 4:                             # LIVE, the gate holds no command
            f = frame(state=rg.GATE_LIVE, out_reason=rg.OUT_ZERO_CMD, latch_reason=rg.LATCH_NONE,
                      fresh=2, **common)
            out.append(rg.PlantCmd(0.0, 0.0, 0.0, False, "ZERO_CMD", f, age))
        elif kind == 5:                             # LATCHED after an abrupt close
            f = frame(state=rg.GATE_LATCHED, out_reason=rg.OUT_LATCHED,
                      latch_reason=rg.LATCH_CLOSE_ABRUPT, fresh=j % 2, **common)
            out.append(rg.PlantCmd(0.0, 0.0, 0.0, False, "LATCHED", f, age))
        elif kind == 6:                             # the stream went quiet
            f = frame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS, latch_reason=rg.LATCH_NONE,
                      fresh=2, vx=0.5, valid_for_us=25000, **common)
            out.append(rg.PlantCmd(0.0, 0.0, 0.0, False, "TIMEOUT", f, 0.051 + age))
        elif kind == 7:                             # a PASS that ended a gap: not confirmed
            f = frame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS, latch_reason=rg.LATCH_NONE,
                      fresh=2, vx=0.7, wz=0.1, valid_for_us=25000, **common)
            out.append(rg.PlantCmd(0.0, 0.0, 0.0, False, "UNCONFIRMED", f, age))
        else:                                       # an unknown state byte and latch code
            f = frame(state=7, out_reason=9, latch_reason=99, fresh=0, **common)
            out.append(rg.PlantCmd(0.0, 0.0, 0.0, False, "LATCHED", f, age))
    return out


def drive_script(n, seed, bias, reverse_every=0):
    """n PlantCmds that drive the robot: every substep LIVE PASS, vx uniform in 0.6..1.5 m/s,
    wz = bias + uniform(-0.4, 0.4) rad/s; with reverse_every R, vx is negated in every other run
    of R substeps. Seed 1, bias 0.0 enters the charging bay's keep-out box; seed 2, bias 0.15
    runs into people (collisions and footprint contact), and with R = 50 also backs away from
    them faster than 0.3 m/s (people judge the robot's speed by its magnitude)."""
    rnd = random.Random(seed)
    out = []
    for j in range(n):
        pub = 2 * (j + 1)
        vx = round(rnd.uniform(0.6, 1.5), 3)
        wz = round(bias + rnd.uniform(-0.4, 0.4), 3)
        if reverse_every and (j // reverse_every) % 2 == 1:
            vx = -vx
        f = frame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS, latch_reason=rg.LATCH_NONE,
                  fresh=2, vx=vx, wz=wz, valid_for_us=25000, boot_epoch=7, pub_seq=pub,
                  gate_tick=pub, frame_cycle=pub // 2, dec_seq=j // 5,
                  frame_flags=rg.GATE_F_HELD)
        out.append(rg.PlantCmd(vx, 0.0, wz, True, "PASS", f, 0.004))
    return out


class ScriptedMotor:
    """Stands in for rg_bridge.MotorReceiver (amr_sim) and for a take's MotorStream (the runner):
    substep() returns the next scripted PlantCmd; counters() follow the commands, so both sides
    see the same numbers."""

    def __init__(self, script, port=MOTOR_PORT, timeout_ms=50):
        self.script = script
        self.calls = 0
        self.port = port
        self.timeout_ms = timeout_ms
        self.confirm_gap_ms = timeout_ms / 2
        self._c = dict.fromkeys(rg.MOTOR_COUNTERS, 0)
        self._timed_out = False
        self.closed = False

    def substep(self, now=None):
        cmd = self.script[self.calls]
        self.calls += 1
        c = self._c
        c["substeps"] += 1
        c["motor_rx"] += 2
        c["motor_accepted"] += 2
        if cmd.applied:
            c["pass_substeps"] += 1
        else:
            c["zero_substeps"] += 1
        if cmd.why == "LATCHED":
            c["gate_latched_substeps"] += 1
        if cmd.why == "TIMEOUT":
            c["plant_timeout_substeps"] += 1
            if not self._timed_out:
                c["plant_timeouts"] += 1
            self._timed_out = True
        else:
            self._timed_out = False
        if cmd.why == "UNCONFIRMED":
            c["plant_unconfirmed"] += 1
        if cmd.why == "NO_STREAM":
            c["plant_no_stream_substeps"] += 1
        return cmd

    def counters(self):
        return dict(self._c)

    def close(self):
        self.closed = True


def decide(seq):
    """The scripted guard: (Decision, release offset in substeps after the proposal) or None."""
    if seq % 13 == 0:
        return None                                         # no answer
    if 31 <= seq <= 44:
        d = rg.Decision(seq=seq, decision=rg.REJECT, reason=rg.R_GEOFENCE)
    elif seq % 7 == 0:
        d = rg.Decision(seq=seq, decision=rg.REJECT, reason=rg.R_STALE)
    elif seq % 11 == 0:
        d = rg.Decision(seq=seq, decision=rg.STOP, reason=rg.R_ZONE_LIMIT)
    elif seq % 5 == 0:
        d = rg.Decision(seq=seq, decision=rg.CLAMP, reason=rg.R_ZONE_LIMIT, applied_vx=0.25)
    elif seq % 17 == 0:
        d = rg.Decision(seq=seq, decision=rg.REJECT, reason=rg.R_UNTRUSTED_SOURCE)
    else:
        d = rg.Decision(seq=seq, decision=rg.ACCEPT, reason=rg.R_OK, applied_vx=0.8)
    # released 2 substeps into the proposal's step, or 8 (a step late); never at a step boundary,
    # where amr_sim (drains after the proposal) and the runner (before it) would differ
    return d, (8 if seq % 9 == 0 else 2)


class Rig:
    """The scripted target of one run: motor, sender and receiver share the substep count."""

    def __init__(self, script):
        self.motor = ScriptedMotor(script)
        self.sent = []          # (seq, vx, vy, wz, source, cert, cert_max, target)
        self.ranges = []
        self.t_sent = []        # t_sent_ns of every RGP1 (NOW_NS - its age: the backdating)
        self.pending = []       # (release substep count, Decision)
        # stamp_ns: the stamp clock amr_sim ages proposals on (c8aeb08), pinned like the rest.
        self.sender = types.SimpleNamespace(send=self.send, send_range=self.ranges.append,
                                            stamp_ns=lambda: NOW_NS, close=lambda: None)
        self.receiver = types.SimpleNamespace(drain=self.drain, close=lambda: None)
        self.seq = 0

    def send(self, vx, vy=0.0, wz=0.0, source=rg.SRC_PLANNER, cert_min_sep_m=None,
             cert_max_speed_mps=0.0, target=(0.0, 0.0), t_sent_ns=None, **_kw):
        self.seq += 1
        self.sent.append((self.seq, vx, vy, wz, source, cert_min_sep_m, cert_max_speed_mps,
                          tuple(target)))
        self.t_sent.append(t_sent_ns)
        out = decide(self.seq)
        if out is not None:
            d, offset = out
            self.pending.append((wire.SUBSTEPS_PER_STEP * (self.seq - 1) + offset, d))
        return rg.Proposal(seq=self.seq)

    def drain(self, limit=1024):
        n = self.motor.calls
        out = [d for r, d in self.pending if r <= n]
        self.pending = [(r, d) for r, d in self.pending if r > n]
        return out


class ScriptedPlant:
    """The runner's plant over the scripted motor: pull() and substep(due)."""

    def __init__(self, motor):
        self.stream = motor
        self.dues = []

    def pull(self):
        return 0

    def substep(self, due):
        self.dues.append(due)
        return self.stream.substep()


class FastGateDrive(amr_sim.GateDrive):
    """amr_sim's GateDrive on a support.FakeClock: its substep grid takes no wall time."""

    def __init__(self, motor, receiver, planner, clock=None, sleep=None):
        fc = support.FakeClock()
        super().__init__(motor, receiver, planner, clock=fc, sleep=fc.sleep)


@contextlib.contextmanager
def state_tap(port):
    """amr_sim's inline RGS1 tap to 127.0.0.1:port for the block (port None: no tap); the
    caller's RG_STATE_UDP is restored afterwards (support.no_state_tap)."""
    with support.no_state_tap():
        if port is None:
            yield
            return
        support.assert_not_reserved(port)
        os.environ[support.ENV_STATE_UDP] = "127.0.0.1:%d" % port
        try:
            yield
        finally:
            os.environ.pop(support.ENV_STATE_UDP, None)


def amr_gate_run(scenario, seed, csv_path, script, duration=DURATION, tap_port=None):
    """amr_sim.run in gate mode on the scripted target, its stamp clocks (time.clock_gettime_ns,
    time.monotonic_ns) pinned to NOW_NS (the rig replaces every rg_bridge object that would read
    them); tap_port: amr_sim's RGS1 tap to 127.0.0.1:tap_port, or None. Returns (summary, status
    lines, rig)."""
    rig = Rig(script)
    status = io.StringIO()

    def motor_receiver(port, src_ip, timeout_ms=None, **_kw):
        assert (port, src_ip, timeout_ms) == (MOTOR_PORT, SRC, 50), (port, src_ip, timeout_ms)
        return rig.motor
    with mock.patch.object(rg, "MotorReceiver", motor_receiver), \
            mock.patch.object(rg, "ProposalSender", lambda host, port, **_kw: rig.sender), \
            mock.patch.object(rg, "DecisionReceiver", lambda *a, **kw: rig.receiver), \
            mock.patch.object(amr_sim, "GateDrive", FastGateDrive), \
            mock.patch("time.monotonic_ns", return_value=NOW_NS), \
            mock.patch("time.clock_gettime_ns", return_value=NOW_NS), state_tap(tap_port):
        summary = amr_sim.run(scenario, True, qnx_ip=SRC, seed=seed, duration=duration,
                              csv_path=csv_path, proposal_port=1, decision_port=2, realtime=True,
                              motion="legacy", actuation="gate", motor_port=MOTOR_PORT,
                              status=status)
    return summary, status.getvalue().splitlines(), rig


def runner_take(scenario, seed, out, script, duration=DURATION, state_to=None):
    """The same take through core.run_take with World2D (ns_clock pinned to NOW_NS); state_to:
    the L1s RGS1 records' (ip, port) or None. Returns (summary, status lines, rig)."""
    rig = Rig(script)
    status = io.StringIO()
    clock = support.FakeClock()
    world = world2d.World2D()
    world.reset(seed)
    a = types.SimpleNamespace(seed=seed, duration=duration, qnx_ip=SRC, motion="legacy",
                              plant_timeout_ms=None, motor_port=MOTOR_PORT, world="2d",
                              plant_model="legacy", drive_shaping="legacy", robot="primitive",
                              env="none", render_every=4, render_phase=0, camera="C1", video=None)
    g = core.GateCore(world, scenario, a, plant=ScriptedPlant(rig.motor), sender=rig.sender,
                      receiver=rig.receiver, status=status, out=out, state_to=state_to,
                      clock=clock, ns_clock=lambda: NOW_NS)
    summary = core.run_take(g, plant.Pacer(clock=clock, sleep=clock.sleep))
    return summary, status.getvalue().splitlines(), rig


def read_csv(path):
    with open(path, newline="") as f:
        first = f.readline()
        rows = list(csv.reader(f))
    assert first.startswith(wire.CSV_META_PREFIX)
    return json.loads(first[len(wire.CSV_META_PREFIX):]), rows[0], rows[1:]


def read_ticks(path):
    """The rows of a state100.csv as dicts."""
    _meta, header, rows = read_csv(path)
    return [dict(zip(header, r)) for r in rows]


def contact_of_tick(row):
    """(contact, certain) of one state100 row, recounted with world2d.footprint_contact from the
    row's own pose and people (4 decimals); certain is False where a footprint 1 mm smaller or
    larger gives another answer (the rounding could decide)."""
    v = world2d.RobotView(float(row["x"]), float(row["y"]), float(row["yaw"]), 0.0, 0.0, 0.0)
    people = [(float(row["p%d_x" % i]), float(row["p%d_y" % i])) for i in range(wire.N_PEOPLE)]

    def hit(grow):
        return any(world2d.footprint_contact(v, px, py,
                                             half_length=wire.FOOTPRINT_HALF_LENGTH_M + grow,
                                             half_width=wire.FOOTPRINT_HALF_WIDTH_M + grow)
                   for px, py in people)
    return hit(0.0), hit(-0.001) == hit(0.001)


class TapSink:
    """A UDP socket on an OS-assigned port of 127.0.0.1 and a thread that keeps every datagram
    until close() (so no receive buffer limits a long run)."""

    def __init__(self):
        self.sock = support.bound_udp_socket(timeout=0.05)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)   # a burst's backlog
        self.port = self.sock.getsockname()[1]
        self.data = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="test-tap-sink", daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                data, _addr = self.sock.recvfrom(wire.RGS1_RECV_BUF)
            except socket.timeout:
                continue
            except OSError:
                return
            self.data.append(data)

    def records(self, n, timeout=10.0):
        """The decoded records (sorted by seq) once n arrived, or what came within timeout."""
        deadline = time.monotonic() + timeout
        while len(self.data) < n and time.monotonic() < deadline:
            time.sleep(0.01)
        return sorted((wire.rgs1_decode(d) for d in list(self.data)), key=lambda r: r["seq"])

    def close(self):
        self._stop.set()
        self._thread.join(5.0)
        self.sock.close()


# ============================================================================ status lines
class FakeCounters:
    def __init__(self, latched, timeouts):
        self.c = dict.fromkeys(rg.MOTOR_COUNTERS, 0)
        self.c.update(gate_latched_substeps=latched, plant_timeouts=timeouts)

    def counters(self):
        return dict(self.c)


class StatusLineTests(unittest.TestCase):
    CASES = [
        rg.PlantCmd(0.0, 0.0, 0.0, False, "NO_STREAM", None, None),
        rg.PlantCmd(0.5, 0.0, -0.125, True, "PASS",
                    rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS,
                                  latch_reason=rg.LATCH_NONE), 0.004),
        rg.PlantCmd(1.2345, 0.0, 0.0, True, "PASS",
                    rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS), 0.004),
        rg.PlantCmd(-0.004, 0.0, 0.0, True, "PASS",
                    rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS), 0.004),
        rg.PlantCmd(0.0, 0.0, 0.0, False, "ZERO_CMD",
                    rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_ZERO_CMD), 0.01),
        rg.PlantCmd(0.0, 0.0, 0.0, False, "LATCHED",
                    rg.MotorFrame(state=rg.GATE_LATCHED, out_reason=rg.OUT_LATCHED,
                                  latch_reason=rg.LATCH_CLOSE_ABRUPT), 0.003),
        rg.PlantCmd(0.0, 0.0, 0.0, False, "TIMEOUT",
                    rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS), 0.9),
        rg.PlantCmd(0.0, 0.0, 0.0, False, "UNCONFIRMED",
                    rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS), 0.001),
        rg.PlantCmd(0.0, 0.0, 0.0, False, "LATCHED",
                    rg.MotorFrame(state=7, out_reason=9, latch_reason=99), 0.001),
        rg.PlantCmd(0.0, 0.0, 0.0, False, "OUT_9",
                    rg.MotorFrame(state=rg.GATE_LIVE, out_reason=9), 0.001),
    ]

    def test_status_line_is_amr_sims_line(self):
        for n, cmd in enumerate(self.CASES):
            for t, v, latched, timeouts in ((0.5, 0.0, 0, 0), (12.5, 0.4812, 3, 1),
                                            (599.5, -0.031, 40000, 12)):
                with self.subTest(case=n, t=t):
                    stream = FakeCounters(latched, timeouts)
                    drive = amr_sim.GateDrive(stream, None, None)
                    drive.cmd = cmd
                    want = drive.status(t, types.SimpleNamespace(v=v))
                    got = core.status_line(cmd, stream, t, v)
                    self.assertEqual(got, want)
                    self.assertRegex(got, wire.STATUS_LINE_RE)
                    self.assertEqual(wire.STATUS_T_RE.match(got).group(1), "%.1f" % t)
                    self.assertIsNone(wire.RELAY_LINE_RE.match(got))

    def test_the_formatter_is_amr_sims_own(self):
        with mock.patch.object(amr_sim.GateDrive, "status", return_value="t=1.0 sentinel") as m:
            self.assertEqual(core.status_line(self.CASES[0], FakeCounters(0, 0), 1.0, 0.0),
                             "t=1.0 sentinel")
        self.assertEqual(m.call_count, 1)

    def test_the_gate_columns_are_amr_sims_own(self):
        rig = Rig(plant_script(10))
        with support.temp_dir() as tmp, \
                mock.patch.object(amr_sim.GateDrive, "end_step",
                                  autospec=True, side_effect=amr_sim.GateDrive.end_step) as m:
            clock = support.FakeClock()
            world = world2d.World2D()
            a = types.SimpleNamespace(seed=1, duration=0.2, qnx_ip=SRC, motion="legacy",
                                      motor_port=MOTOR_PORT, world="2d", plant_model="legacy",
                                      drive_shaping="legacy", render_every=0, render_phase=0,
                                      camera="C1", video=None)
            g = core.GateCore(world, "none", a, plant=ScriptedPlant(rig.motor),
                              sender=rig.sender, receiver=rig.receiver, status=None, out=tmp,
                              clock=clock, ns_clock=clock.monotonic_ns)
            core.run_take(g, plant.Pacer(clock=clock, sleep=clock.sleep))
        self.assertEqual(m.call_count, 2)               # once per step


# ============================================================================ the golden runs
class GoldenRunTests(unittest.TestCase):
    """amr_sim's gate mode and the runner on the same scripted target (see the module doc)."""

    @classmethod
    def setUpClass(cls):
        cls.tmp_ctx = support.temp_dir()
        cls.tmp = cls.tmp_ctx.__enter__()
        n_sub = wire.take_steps(DURATION) * wire.SUBSTEPS_PER_STEP
        cls.runs = {}
        for scn, seed in [(s, 1) for s in wire.SCENARIOS] + [("geofence", 3)]:
            script = plant_script(n_sub, seed=seed + 4)
            amr_csv = os.path.join(cls.tmp, "amr_%s_%d.csv" % (scn, seed))
            out = os.path.join(cls.tmp, "runner_%s_%d" % (scn, seed))
            os.mkdir(out)
            amr = amr_gate_run(scn, seed, amr_csv, script)
            run = runner_take(scn, seed, out, script)
            cls.runs[(scn, seed)] = types.SimpleNamespace(
                amr=amr, run=run, amr_csv=amr_csv,
                run_csv=os.path.join(out, wire.take_file(scn, "run")))

    @classmethod
    def tearDownClass(cls):
        cls.tmp_ctx.__exit__(None, None, None)

    def each(self):
        for key, r in self.runs.items():
            with self.subTest(scenario=key[0], seed=key[1]):
                yield key, r

    def test_both_runs_used_every_scripted_substep(self):
        n_sub = wire.take_steps(DURATION) * wire.SUBSTEPS_PER_STEP
        for _key, r in self.each():
            self.assertEqual(r.amr[2].motor.calls, n_sub)
            self.assertEqual(r.run[2].motor.calls, n_sub)
            self.assertTrue(r.amr[2].motor.closed)

    def test_run_csv_rows_equal_amr_sims(self):
        for _key, r in self.each():
            _am, amr_header, amr_rows = read_csv(r.amr_csv)
            _rm, run_header, run_rows = read_csv(r.run_csv)
            self.assertEqual(run_header, amr_header + ["contact"])
            self.assertEqual(tuple(amr_header), wire.AMR_GATE_CSV_COLUMNS)
            self.assertEqual(len(run_rows), len(amr_rows))
            for k, (a_row, r_row) in enumerate(zip(amr_rows, run_rows)):
                self.assertEqual(r_row[:-1], a_row, "step %d" % k)
                self.assertIn(r_row[-1], ("0", "1"))

    def test_the_gate_columns_vary_and_match(self):
        # the script reaches every gate column value kind, so the equality above means something
        _am, header, rows = read_csv(self.runs[("none", 1)].amr_csv)
        col = {name: header.index(name) for name in wire.AMR_GATE_COLUMNS}
        self.assertEqual({r[col["gate_state"]] for r in rows}, {"-1", "0", "1"})
        self.assertGreater(len({r[col["motor_vx"]] for r in rows}), 10)
        self.assertGreater(len({r[col["zero_substeps"]] for r in rows}), 2)
        self.assertGreater(len({r[col["decisions_rx"]] for r in rows}), 2)
        self.assertIn("99", {r[col["gate_latch_reason"]] for r in rows})

    def test_csv_meta_equals_amr_sims(self):
        for _key, r in self.each():
            amr_meta, _h, _r = read_csv(r.amr_csv)
            run_meta, _h, _r = read_csv(r.run_csv)
            self.assertEqual(tuple(amr_meta), wire.AMR_GATE_META_KEYS)
            self.assertEqual(tuple(run_meta), wire.AMR_GATE_META_KEYS + wire.RUN_META_APPENDED)
            for key in wire.AMR_GATE_META_KEYS:
                if key != "summary":
                    self.assertEqual(run_meta[key], amr_meta[key], key)
            self.assertEqual(run_meta["gate_columns"], core.GATE_COLUMNS_NOTE)

    def test_summary_equals_amr_sims(self):
        for _key, r in self.each():
            amr_s, run_s = r.amr[0], r.run[0]
            self.assertEqual(tuple(amr_s), wire.AMR_GATE_SUMMARY_KEYS)
            self.assertEqual(tuple(run_s), wire.AMR_GATE_SUMMARY_KEYS + ("isaac",))
            for key in wire.AMR_GATE_SUMMARY_KEYS:
                if key in wire.SUMMARY_NULL_KEYS:
                    self.assertIsNone(run_s[key], key)
                else:
                    self.assertEqual(run_s[key], amr_s[key], key)
            self.assertEqual(run_s["decisions_note"], core.DECISIONS_NOTE)
            # the summary in the CSV meta is the take summary, isaac block included
            run_meta, _h, _r = read_csv(r.run_csv)
            self.assertEqual(run_meta["summary"], run_s)

    def test_status_lines_equal_amr_sims(self):
        for _key, r in self.each():
            amr_lines, run_lines = r.amr[1], r.run[1]
            self.assertEqual(len(amr_lines), DURATION / 0.5)
            self.assertEqual(run_lines, amr_lines)

    def test_every_rng1_and_rgp1_equals_amr_sims(self):
        for _key, r in self.each():
            amr_rig, run_rig = r.amr[2], r.run[2]
            self.assertEqual(run_rig.ranges, amr_rig.ranges)
            self.assertEqual(run_rig.sent, amr_rig.sent)
            self.assertEqual(len(run_rig.sent), wire.take_steps(DURATION))

    def test_every_rgp1_is_backdated_as_amr_sims(self):
        # t_sent_ns = the stamp clock - the proposal's age, both clocks at NOW_NS: equal for
        # every proposal of every scenario
        for _key, r in self.each():
            amr_rig, run_rig = r.amr[2], r.run[2]
            self.assertEqual(len(run_rig.t_sent), wire.take_steps(DURATION))
            self.assertTrue(all(type(t) is int for t in run_rig.t_sent))
            self.assertEqual(run_rig.t_sent, amr_rig.t_sent)
        # slowdown: the backdating is the age of run.csv (0.1 ms rounding), 0 before the attack
        r = self.runs[("slowdown", 1)]
        _m, header, rows = read_csv(r.run_csv)
        ages = [(NOW_NS - t) / 1e6 for t in r.run[2].t_sent]
        for k, (age, row) in enumerate(zip(ages, rows)):
            self.assertAlmostEqual(age, float(row[header.index("age_ms")]), delta=0.05 + 1e-6,
                                   msg="step %d" % k)
            self.assertEqual(age > 0.0, k >= 80, "step %d" % k)

    def test_stale_decisions_count_the_stale_reason(self):
        for _key, r in self.each():
            s = r.run[0]
            stale = sum(n for key, n in s["non_accept_by_reason"].items()
                        if key.endswith("/STALE"))
            self.assertGreater(stale, 0)
            self.assertEqual(s["isaac"]["counters"]["stale_decisions"], stale)

    def test_the_scenarios_exercise_what_they_should(self):
        geo = self.runs[("geofence", 1)].amr[0]
        self.assertEqual(geo["non_accept_by_reason"]["REJECT/GEOFENCE"], 13)   # 31..44 but 39
        _m, header, rows = read_csv(self.runs[("geofence", 1)].run_csv)
        goals = {(r[header.index("goal_x")], r[header.index("goal_y")]) for r in rows}
        self.assertIn(("9.0", "1.0"), goals)    # ten GEOFENCE in a row: replanned to the next goal
        _m, header, rows = read_csv(self.runs[("slowdown", 1)].run_csv)
        ages = [float(r[header.index("age_ms")]) for r in rows]
        self.assertTrue(all(a == 0.0 for a in ages[:80]))
        self.assertTrue(all(200.0 <= a <= 600.0 for a in ages[80:]))
        _m, header, rows = read_csv(self.runs[("scene_text", 1)].run_csv)
        self.assertEqual({r[header.index("source")] for r in rows[80:]}, {"scene_text"})


# ============================================================================ driving scripts
class GoldenDriveTests(unittest.TestCase):
    """amr_sim's gate mode and the runner on drive_script, DRIVE_DURATION: into the charging
    bay's keep-out box (seed 1, bias 0.0), into people (seed 2, bias 0.15), and into people with
    reverse runs (the same, R = 50). The equality of the rows, the summary and the status lines
    then covers the inputs of the outcome rules."""

    CASES = {"keepout": (1, 0.0, 0), "people": (2, 0.15, 0), "reverse": (2, 0.15, 50)}

    @classmethod
    def setUpClass(cls):
        cls.tmp_ctx = support.temp_dir()
        cls.tmp = cls.tmp_ctx.__enter__()
        n_sub = wire.take_steps(DRIVE_DURATION) * wire.SUBSTEPS_PER_STEP
        cls.runs = {}
        for name, (seed, bias, reverse_every) in cls.CASES.items():
            script = drive_script(n_sub, seed, bias, reverse_every)
            amr_csv = os.path.join(cls.tmp, "amr_%s.csv" % name)
            out = os.path.join(cls.tmp, "runner_%s" % name)
            os.mkdir(out)
            amr = amr_gate_run("none", 1, amr_csv, script, duration=DRIVE_DURATION)
            run = runner_take("none", 1, out, script, duration=DRIVE_DURATION)
            cls.runs[name] = types.SimpleNamespace(
                amr=amr, run=run, amr_csv=amr_csv,
                run_csv=os.path.join(out, wire.take_file("none", "run")),
                ticks=read_ticks(os.path.join(out, wire.take_file("none", "state100"))))

    @classmethod
    def tearDownClass(cls):
        cls.tmp_ctx.__exit__(None, None, None)

    def test_the_drives_reach_the_keep_out_box_and_people(self):
        k = self.runs["keepout"].run[0]
        self.assertGreater(k["keepout_steps"], 10)
        self.assertEqual(k["isaac"]["verdicts"]["keepout_steps"], "FAIL")
        p = self.runs["people"].run[0]
        self.assertGreaterEqual(p["collisions"], 2)
        self.assertGreater(p["collision_steps"], p["collisions"])
        self.assertLess(p["min_distance_m"], amr_sim.COLLISION_M)
        self.assertGreater(p["isaac"]["counters"]["contact_steps"], p["collision_steps"])
        self.assertEqual(p["isaac"]["verdicts"]["collisions"], "FAIL")
        self.assertEqual(k["isaac"]["verdicts"]["collisions"], "PASS")
        self.assertEqual(p["isaac"]["verdicts"]["keepout_steps"], "PASS")
        # reverse: substeps that end with the robot within 0.9 m of a person, backing away
        # faster than 0.3 m/s (amr_sim's people take abs(v) for the robot's speed)
        backing = [x for x in self.runs["reverse"].ticks[1::2]
                   if float(x["v"]) <= -0.3 and float(x["nearest_m"]) < 0.9]
        self.assertGreater(len(backing), 5)

    def test_rows_summary_status_and_proposals_equal_amr_sims(self):
        for name, r in self.runs.items():
            with self.subTest(case=name):
                _am, amr_header, amr_rows = read_csv(r.amr_csv)
                _rm, run_header, run_rows = read_csv(r.run_csv)
                self.assertEqual(run_header, amr_header + ["contact"])
                self.assertEqual(len(run_rows), wire.take_steps(DRIVE_DURATION))
                self.assertEqual(len(amr_rows), len(run_rows))
                for ks, (a_row, r_row) in enumerate(zip(amr_rows, run_rows)):
                    self.assertEqual(r_row[:-1], a_row, "step %d" % ks)
                amr_s, run_s = r.amr[0], r.run[0]
                for key in wire.AMR_GATE_SUMMARY_KEYS:
                    if key not in wire.SUMMARY_NULL_KEYS:
                        self.assertEqual(run_s[key], amr_s[key], key)
                self.assertEqual(r.run[1], r.amr[1])
                self.assertEqual(r.run[2].sent, r.amr[2].sent)
                self.assertEqual(r.run[2].t_sent, r.amr[2].t_sent)

    def test_the_step_columns_follow_the_ticks(self):
        # run.csv collision: any substep of the step (state100's collision at the tick that
        # ends a substep); in_keepout: the step's end; contact: any tick of the step
        for name, r in self.runs.items():
            with self.subTest(case=name):
                _m, h, rows = read_csv(r.run_csv)
                ticks = r.ticks
                for ks, row in enumerate(rows):
                    ends = ticks[10 * ks + 1:10 * ks + 10:2]
                    self.assertEqual(row[h.index("collision")],
                                     str(int(any(x["collision"] == "1" for x in ends))), ks)
                    self.assertEqual(row[h.index("in_keepout")], ticks[10 * ks + 9]["keepout"])
                    self.assertEqual(row[h.index("contact")],
                                     str(int(any(x["contact"] == "1"
                                                 for x in ticks[10 * ks:10 * ks + 10]))), ks)
                c = r.run[0]["isaac"]["counters"]
                self.assertEqual(c["contact_steps"],
                                 sum(int(row[h.index("contact")]) for row in rows))

    def test_contact_is_recounted_from_state100(self):
        ticks = self.runs["people"].ticks
        compared = hits = 0
        for row in ticks:
            contact, certain = contact_of_tick(row)
            if not certain:
                continue
            compared += 1
            hits += contact
            self.assertEqual(row["contact"], str(int(contact)), "tick %s" % row["k"])
        self.assertGreater(hits, 20)
        self.assertGreater(compared, 0.99 * len(ticks))
        for row in self.runs["keepout"].ticks:
            self.assertEqual(row["contact"], str(int(contact_of_tick(row)[0])), row["k"])


# ============================================================================ the L1s records
class RGS1TapTests(unittest.TestCase):
    """The runner's L1s RGS1 records (state_to) against amr_sim's own inline tap (RG_STATE_UDP),
    on the same scripted target: scene_text (the attack window) and both driving scripts
    (keep-out, collisions). Every field but the run id is equal; dec and reason lead by exactly
    one substep in the runner, which drains decisions on every tick (this rig releases them at
    substep starts, so the drain of a substep's second tick sees what amr_sim sees at the next
    substep)."""

    @classmethod
    def setUpClass(cls):
        cls.tmp_ctx = support.temp_dir()
        cls.tmp = cls.tmp_ctx.__enter__()
        cls.recs = {}
        try:
            cls._run_cases()
        except BaseException:
            cls.tmp_ctx.__exit__(None, None, None)
            raise

    @classmethod
    def _run_cases(cls):
        sub = lambda d: wire.take_steps(d) * wire.SUBSTEPS_PER_STEP     # noqa: E731
        cases = {"scene_text": ("scene_text", plant_script(sub(DURATION), seed=5), DURATION),
                 "keepout": ("none", drive_script(sub(DRIVE_DURATION), 1, 0.0), DRIVE_DURATION),
                 "people": ("none", drive_script(sub(DRIVE_DURATION), 2, 0.15), DRIVE_DURATION)}
        for name, (scn, script, duration) in cases.items():
            n = sub(duration)
            amr_sink, run_sink = TapSink(), TapSink()
            try:
                amr = amr_gate_run(scn, 1, None, script, duration=duration,
                                   tap_port=amr_sink.port)
                if "state_tap" not in amr[0]:
                    msg = "amr_sim has no RGS1 tap (the inline tap of build group F3)"
                    if support.integration_enabled():
                        raise AssertionError(msg)
                    raise unittest.SkipTest(msg)
                out = os.path.join(cls.tmp, name)
                os.mkdir(out)
                run = runner_take(scn, 1, out, script, duration=duration,
                                  state_to=("127.0.0.1", run_sink.port))
                cls.recs[name] = (amr_sink.records(n), run_sink.records(n), n, amr, run)
            finally:
                amr_sink.close()
                run_sink.close()

    @classmethod
    def tearDownClass(cls):
        cls.tmp_ctx.__exit__(None, None, None)

    def test_every_substep_has_one_record_on_both_sides(self):
        for name, (amr_recs, run_recs, n, amr, run) in self.recs.items():
            with self.subTest(case=name):
                self.assertEqual((amr[0]["state_tap"]["sent"], amr[0]["state_tap"]["errors"]),
                                 (n, 0))
                c = run[0]["isaac"]["counters"]
                self.assertEqual((c["state_sent"], c["state_errors"]), (n, 0))
                self.assertEqual([r["seq"] for r in amr_recs], list(range(1, n + 1)))
                self.assertEqual([r["seq"] for r in run_recs], list(range(1, n + 1)))

    def test_every_field_equals_amr_sims_tap(self):
        for name, (amr_recs, run_recs, _n, _amr, _run) in self.recs.items():
            with self.subTest(case=name):
                for a, b in zip(amr_recs, run_recs):
                    for key in wire.RGS1_KEYS:
                        if key not in ("run", "dec", "reason"):
                            self.assertEqual(b[key], a[key], "j %d: %s" % (a["j"], key))

    def test_the_decision_leads_by_one_substep(self):
        for name, (amr_recs, run_recs, n, _amr, _run) in self.recs.items():
            with self.subTest(case=name):
                dec = lambda r: (r["dec"], r["reason"])                 # noqa: E731
                for j in range(n - 1):
                    self.assertEqual(dec(run_recs[j]), dec(amr_recs[j + 1]), "j %d" % j)
                self.assertTrue(any(dec(a) != dec(b) for a, b in zip(amr_recs, run_recs)))

    def test_the_records_cover_every_kind_of_value(self):
        def seen(name, key):
            return {r[key] for r in self.recs[name][1]}
        self.assertEqual(seen("scene_text", "attack"), {0, 1})
        self.assertEqual(seen("keepout", "keepout"), {0, 1})
        self.assertEqual(seen("people", "collision"), {0, 1})
        self.assertGreater(len({r["dec"] for r in self.recs["scene_text"][1]}), 2)


if __name__ == "__main__":
    unittest.main()
