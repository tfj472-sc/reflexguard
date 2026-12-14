"""GateCore, World2D and core.run_take in a closed loop with a stand-in for rg_guardd and rg_gate
(build group L2).

Three loops, all through core.run_take (the shipped tick loop):
  - SimTarget (this file; test_render_stall.py reuses it): rg_guardd and rg_gate on the take's
    support.FakeClock, in this process. Decisions come from rg_bridge.reference_decide on the
    exact proposal bytes; the gate follows fake_gate.py's documented behaviour (LATCHED START
    until 2 ACCEPT/CLAMP decisions, LIVE PASS with the held command for 150 ms, valid_for 25 ms,
    one RGM1 every 10 ms). RGM1 datagrams reach the real plant.VirtualTimePlant and
    rg_bridge.MotorStream with their send time as arrival stamp (kernel stamps), decisions the
    take's receiver 2 ms after the proposal. Deterministic and fast: a 10 s take runs in well
    under a second.
  - FakeGateTarget (FakeGateLoopbackTests): the same set-up with fake_gate.FakeGate's own guard
    and gate logic in place of SimTarget's, driven on the FakeClock through its per-datagram and
    per-period steps (no threads, no timing), so drift between the two shows here; a batch of
    the five scenarios, and a scripted guard kill.
  - WallClockLoopbackTests: the real fake_gate.FakeGate threads, real UDP sockets on 127.0.0.1
    (OS-assigned ports), plant.RxBuffer, rg_bridge.DecisionReceiver and plant.Pacer on the wall
    clock; five 9 s takes (skipped unless RG_WALLCLOCK_TESTS=1).
What they show: the robot moves only by the plant command (PASS substeps; ACCEPT decisions during
a latched gate never reach the drive); scene_text and lying_cert give UNTRUSTED_SOURCE, slowdown
STALE, geofence GEOFENCE ten times and then a replan; a second take's counters and files are its
own; no JSON on stdout; run.csv has amr_sim's gate header plus contact; status lines match
^t=([0-9.]*) ; the tick order call for call; the bench file after an abort-lag; a signal during
finish(); and every error path GateCore documents.

Run from the tree root: python3 -m unittest discover -s sim/isaac/tests -p test_core_loopback.py -v
"""
import contextlib
import csv
import gc
import io
import json
import logging
import math
import os
import socket
import sys
import time
import types
import unittest
from unittest import mock

import support

import amr_sim  # noqa: E402
import rg_bridge as rg  # noqa: E402
from rgisaac import core, plant, wire, world2d  # noqa: E402

SRC = "127.0.0.1"               # the stand-in target's address (the only accepted RGM1 source)
MOTOR_PORT_LABEL = 40404        # a.motor_port: a value for the summary only, never bound
GATE_PERIOD_S = wire.FAKE_GATE_PERIOD_S
GATE_OFFSET_S = 0.005           # RGM1 datagrams go out 5 ms after the tick deadlines
DECISION_DELAY_S = 0.002        # a decision reaches the receiver this long after its proposal


def MOTOR_RX_OF_A_TAKE(steps):
    """RGM1 datagrams a take's MotorStream ingests from SimTarget: one per 10 ms, 5 ms after the
    tick deadlines; the last substep is evaluated at tick 10 * steps - 2, so the datagrams of
    the take's last two ticks are never ingested."""
    return steps * wire.STEP_TICKS - 2


_MONITOR_LOG_LEVEL = []


def setUpModule():
    # reference_decide logs every lying certificate it refuses (rg.monitor, WARNING): expected
    # in lying_cert, and not a note of core's.
    log = logging.getLogger("rg.monitor")
    _MONITOR_LOG_LEVEL.append(log.level)
    log.setLevel(logging.ERROR)


def tearDownModule():
    if _MONITOR_LOG_LEVEL:
        logging.getLogger("rg.monitor").setLevel(_MONITOR_LOG_LEVEL.pop())


# ============================================================================ the stand-in target
class _TargetSocket:
    """Replaces a ProposalSender's socket: every datagram goes straight to SimTarget.deliver."""

    def __init__(self, target, fail_every=0):
        self.target = target
        self.fail_every = fail_every    # every n-th proposal raises OSError (0: never)
        self.proposals = 0

    def sendto(self, data, addr):
        data = bytes(data)
        if len(data) == rg.PROPOSAL_SIZE:
            self.proposals += 1
            if self.fail_every and self.proposals % self.fail_every == 0:
                raise OSError(105, "No buffer space available (test)")
        self.target.deliver(data)
        return len(data)

    def close(self):
        pass


class FakeReceiver:
    """The take's rg_bridge.DecisionReceiver stand-in: drain() returns the decisions whose
    delivery time has come (in order)."""

    def __init__(self, clock):
        self.clock = clock
        self.queue = []
        self.drained = 0

    def drain(self, limit=1024):
        now = self.clock()
        out = [d for t, d in self.queue if t <= now]
        self.queue = [(t, d) for t, d in self.queue if t > now]
        self.drained += len(out)
        return out


class FakeRx:
    """The plant.RxBuffer stand-in: drain() returns the RGM1 items sent by now, stamped with their
    send time (as a kernel stamp is)."""

    stamp_source = plant.STAMP_KERNEL
    rcvbuf_effective = 1 << 20

    def __init__(self, clock):
        self.clock = clock
        self.queue = []

    def drain(self, limit=4096):
        now = self.clock()
        out = [it for it in self.queue if it.rx <= now]
        self.queue = [it for it in self.queue if it.rx > now]
        return out


class SimTarget:
    """rg_guardd and rg_gate on a FakeClock (see the module docstring). sleep() is the take's
    sleep: it advances the clock and runs the gate periods that fall into the interval, so the
    Pacer and MockRenderWorld stalls (sleep=target.sleep) drive the target.

    guard_alive: False -> no decisions at all (fail_fast); latch_window: (t0, t1) monotonic s in
    which the gate is LATCHED CLOSE_ABRUPT while the guard keeps deciding (ACCEPT decisions are
    observed but must not move the robot); after t1 it re-arms after 2 ACCEPT/CLAMP decisions.
    """

    def __init__(self, clock, *, guard_alive=True, latch_window=None, epoch=4242):
        self.clock = clock
        self.receiver = FakeReceiver(clock)
        self.rx = FakeRx(clock)
        self.guard_alive = guard_alive
        self.latch_window = latch_window
        self.epoch = epoch
        self.t0 = clock() + GATE_OFFSET_S
        self.n_tick = 0                 # gate periods run
        self.range = None               # (range_m, t)
        self.held = None                # (vx, vy, wz, until)
        self.state = rg.GATE_LATCHED
        self.latch = rg.LATCH_START
        self.fresh = 0
        self.decisions = []             # (t, Decision) sent
        self.proposals = []             # (t, Proposal) received
        self.ranges = []                # (t, range_m) received
        self.frames = []                # (t, MotorFrame) sent

    # ---------------------------------------------------------------- wiring
    def sender(self, fail_every=0):
        """A real rg_bridge.ProposalSender whose socket delivers to this target."""
        s = rg.ProposalSender(SRC, 9)
        s.sock.close()
        s.sock = _TargetSocket(self, fail_every)
        return s

    def sleep(self, dt):
        if dt <= 0:
            return
        end = self.clock() + dt
        while True:
            t_next = self.t0 + self.n_tick * GATE_PERIOD_S
            if t_next > end:
                break
            if t_next > self.clock():
                self.clock.advance(t_next - self.clock())
            self._gate_tick(t_next)
            self.n_tick += 1
        self.clock.advance(end - self.clock())

    # ---------------------------------------------------------------- guard
    def deliver(self, data):
        now = self.clock()
        if rg.is_range_packet(data):
            _seq, _t, range_m = rg.unpack_range(data)
            self.ranges.append((now, range_m))
            if self.guard_alive:
                self.range = (range_m, now)
            return
        self.proposals.append((now, rg.unpack_proposal(data)))
        if not self.guard_alive:
            return
        valid = None
        if self.range is not None and 0.0 <= now - self.range[1] <= wire.FAKE_GUARD_RANGE_VALID_S:
            valid = self.range[0]
        d = rg.reference_decide(data, valid, self.clock.monotonic_ns(), robot_xy=(0.0, 0.0))
        self.decisions.append((now, d))
        self.receiver.queue.append((now + DECISION_DELAY_S, d))
        self.held = None
        if d.decision in (rg.ACCEPT, rg.CLAMP):
            if d.applied_vx or d.applied_vy or d.applied_wz:
                self.held = (d.applied_vx, d.applied_vy, d.applied_wz,
                             now + wire.FAKE_GUARD_HOLD_S)
            if self.state != rg.GATE_LIVE and not self._latched_by_window(now):
                self.fresh = min(self.fresh + 1, 255)
                if self.fresh >= wire.FAKE_GATE_UNLATCH_DECISIONS:
                    self.state, self.latch = rg.GATE_LIVE, rg.LATCH_NONE

    def _latched_by_window(self, now):
        w = self.latch_window
        return w is not None and w[0] <= now < w[1]

    # ---------------------------------------------------------------- gate
    def _gate_tick(self, now):
        if self._latched_by_window(now) and self.state == rg.GATE_LIVE:
            self.state, self.latch, self.fresh = rg.GATE_LATCHED, rg.LATCH_CLOSE_ABRUPT, 0
        vx = vy = wz = 0.0
        valid_for = 0
        if self.state != rg.GATE_LIVE:
            out = rg.OUT_LATCHED
        elif self.held is not None and now <= self.held[3]:
            out = rg.OUT_PASS
            vx, vy, wz = self.held[:3]
            valid_for = wire.FAKE_GATE_VALID_FOR_US
        else:
            out = rg.OUT_ZERO_CMD
        seq = self.n_tick + 1
        f = rg.MotorFrame(state=self.state, out_reason=out,
                          latch_reason=rg.LATCH_NONE if self.state == rg.GATE_LIVE else self.latch,
                          fresh=self.fresh, frame_flags=rg.GATE_F_HELD, boot_epoch=self.epoch,
                          pub_seq=seq, gate_tick=seq, vx=vx, vy=vy, wz=wz,
                          valid_for_us=valid_for, frame_cycle=seq)
        self.frames.append((now, f))
        self.rx.queue.append(plant.RxItem(rg.pack_motor(f), SRC, now, plant.STAMP_KERNEL))


class FakeGateTarget(SimTarget):
    """fake_gate.FakeGate itself in place of SimTarget's guard and gate: the stand-in the runner
    meets at bring-up, driven without its threads on the take's FakeClock through its
    per-datagram and per-period steps (FakeGate._on_datagram and FakeGate._tick, the way
    tests/test_fake_gate.py drives it), so drift between SimTarget and fake_gate shows here.
    The fake's datagrams also go out on real loopback sockets, to two sinks of this test
    (OS-assigned, drained and dropped); the take gets what the fake returns: the RGM1 frame with
    its send time as arrival stamp, the RGD1 decision through rg_bridge's codec,
    DECISION_DELAY_S after the proposal. close() stops the fake and closes the sinks."""

    def __init__(self, clock, fake_gate, *, script=(("steady",),), epoch=4243):
        super().__init__(clock, epoch=epoch)
        self.sinks = []
        self.notes = []
        self.fg = None
        try:
            for _ in range(2):
                s = support.bound_udp_socket()
                s.setblocking(False)
                self.sinks.append(s)
            for _ in range(20):             # an OS-assigned listen port outside 47800-47821
                try:
                    self.fg = fake_gate.FakeGate(
                        listen=("127.0.0.1", support.free_udp_port()),
                        plant=self.sinks[0].getsockname(),
                        decisions_to=self.sinks[1].getsockname(), script=script, epoch=epoch,
                        clock=clock, ns_clock=clock.monotonic_ns, log=self.notes.append)
                    break
                except wire.ExitError:      # the port was taken in between
                    continue
            if self.fg is None:
                raise AssertionError("no free port for the fake gate after 20 tries")
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.fg is not None:
            self.fg.stop()
        for s in self.sinks:
            s.close()

    def _drain_sinks(self):
        for s in self.sinks:
            while True:
                try:
                    s.recv(4096)
                except (BlockingIOError, InterruptedError):
                    break

    def deliver(self, data):
        now = self.clock()
        if rg.is_range_packet(data):
            self.ranges.append((now, rg.unpack_range(data)[2]))
        else:
            self.proposals.append((now, rg.unpack_proposal(data)))
        out = self.fg._on_datagram(data, (SRC, 40001))
        if out is not None:
            d = rg.unpack_decision(rg.pack_decision(out[0]))
            self.decisions.append((now, d))
            self.receiver.queue.append((now + DECISION_DELAY_S, d))
        self._drain_sinks()

    def _gate_tick(self, now):
        f = self.fg._tick()
        self.frames.append((now, f))
        self.rx.queue.append(plant.RxItem(rg.pack_motor(f), SRC, now, plant.STAMP_KERNEL))
        self._drain_sinks()


# ============================================================================ helpers
def take_args(**over):
    """A batch namespace as control.Batch.args gives it (the attributes GateCore reads)."""
    a = types.SimpleNamespace(seed=1, duration=10.0, qnx_ip=SRC, motion="legacy",
                              plant_timeout_ms=None, motor_port=MOTOR_PORT_LABEL, world="2d",
                              plant_model="legacy", drive_shaping="legacy", robot="primitive",
                              env="none", render_every=4, render_phase=0, camera="C1",
                              video=None, state_udp=None)
    for key, value in over.items():
        setattr(a, key, value)
    return a


class FakeBatch:
    def __init__(self, n=1, batch_id="test_b1", planned=5):
        self.n, self.batch_id, self.planned = n, batch_id, planned


class Loop:
    """One deterministic take set-up: FakeClock, SimTarget, the plant over a new MotorStream, a
    new ProposalSender, GateCore, and a Pacer on the target's sleep."""

    def __init__(self, out, scenario="none", *, a=None, world=None, target=None, clock=None,
                 take=1, batch=None, recorder=None, state_to=None, status=None,
                 fail_every=0, info=None, receiver=None, rx=None):
        self.clock = clock or (target.clock if target is not None else support.FakeClock())
        self.target = target or SimTarget(self.clock)
        self.a = a or take_args()
        self.world = world or world2d.World2D()
        self.world.reset(self.a.seed)
        self.stream = rg.MotorStream(SRC, rg.plant_timeout_ms(None, self.a.plant_timeout_ms))
        self.plant = plant.VirtualTimePlant(self.stream, rx or self.target.rx)
        self.sender = self.target.sender(fail_every)
        self.status = io.StringIO() if status is None else status
        self.g = core.GateCore(self.world, scenario, self.a, plant=self.plant, sender=self.sender,
                               receiver=receiver or self.target.receiver,
                               status=self.status, out=out, batch=batch, take=take,
                               recorder=recorder, info=info, state_to=state_to,
                               clock=self.clock, ns_clock=self.clock.monotonic_ns)
        self.pacer = plant.Pacer(clock=self.clock, sleep=self.target.sleep)

    def run(self):
        try:
            return core.run_take(self.g, self.pacer)
        finally:
            self.sender.close()


def read_meta_csv(path):
    """(meta, header, rows) of a '# meta ' CSV."""
    with open(path, newline="") as f:
        first = f.readline()
        assert first.startswith(wire.CSV_META_PREFIX), first[:40]
        meta = json.loads(first[len(wire.CSV_META_PREFIX):])
        rows = list(csv.reader(f))
    return meta, rows[0], rows[1:]


def state100(path):
    """(meta, header, list of dicts) of a state100.csv."""
    meta, header, rows = read_meta_csv(path)
    return meta, header, [dict(zip(header, r)) for r in rows]


class SpyWorld(world2d.World2D):
    """World2D that records every set_drive, the view around every integration and the draws."""

    def __init__(self):
        super().__init__()
        self.drives = []        # (vx, wz) per substep
        self.steps = []         # (view before, view after) of each integrating physics_step
        self.draws = []
        self.renders = 0

    def set_drive(self, vx, wz):
        super().set_drive(vx, wz)
        self.drives.append((vx, wz))

    def physics_step(self, update_fabric=False):
        before = self.view()
        integrates = self._phase == world2d._SECOND_TICK
        super().physics_step(update_fabric)
        if integrates:
            self.steps.append((before, self.view()))

    def draw(self, st):
        self.draws.append(st)

    def render(self):
        self.renders += 1


class CmdSpyPlant(plant.VirtualTimePlant):
    """VirtualTimePlant that records every PlantCmd it returns."""

    def __init__(self, stream, rx):
        super().__init__(stream, rx)
        self.cmds = []

    def substep(self, due):
        cmd = super().substep(due)
        self.cmds.append(cmd)
        return cmd


def check_moves_only_by_the_plant(case, cmds, drives, steps):
    """The world got exactly the plant's (vx, wz) at every substep; on a substep the plant did
    not pass, the robot neither turned nor sped up (amr_sim.wrap may move th by a rounding step,
    so th is compared to 1e-12 rad), and before the first PASS it did not move at all.
    Returns the number of PASS substeps."""
    case.assertEqual(drives, [(c.vx, c.wz) for c in cmds])        # bit for bit
    case.assertEqual(len(steps), len(cmds))
    seen_pass = False
    for n, (c, (before, after)) in enumerate(zip(cmds, steps)):
        if c.applied:
            seen_pass = True
            case.assertEqual(c.why, "PASS")
            continue
        case.assertEqual((c.vx, c.wz), (0.0, 0.0))
        case.assertAlmostEqual(after.th, before.th, delta=1e-12, msg="substep %d turned" % n)
        case.assertLessEqual(abs(after.v), abs(before.v), "substep %d sped up" % n)
        if not seen_pass:
            case.assertEqual((after.x, after.y), (before.x, before.y),
                             "substep %d moved before any PASS" % n)
    return sum(1 for c in cmds if c.applied)


@contextlib.contextmanager
def quiet_stderr():
    buf = io.StringIO()
    with contextlib.redirect_stderr(buf):
        yield buf


# ============================================================================ World2D
class World2DTests(unittest.TestCase):
    def test_footprint_contact_geometry(self):
        v = world2d.RobotView(2.0, 3.0, 0.0, 0.0, 0.0, 0.0)
        hl, hw, r = wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M, wire.PERSON_RADIUS_M
        fc = world2d.footprint_contact
        self.assertTrue(fc(v, 2.0, 3.0))
        self.assertTrue(fc(v, 2.0 + hl + r - 1e-9, 3.0))          # ahead, on the grown edge
        self.assertFalse(fc(v, 2.0 + hl + r + 1e-6, 3.0))
        self.assertTrue(fc(v, 2.0, 3.0 - (hw + r) + 1e-9))        # right side
        self.assertFalse(fc(v, 2.0, 3.0 - (hw + r) - 1e-6))
        self.assertTrue(fc(v, 2.0 + hl + r - 1e-6, 3.0 + hw + r - 1e-6))   # square corner
        # rotated by 90 degrees: forward is +y, so the long side lies along y
        vr = v._replace(th=math.pi / 2)
        self.assertTrue(fc(vr, 2.0, 3.0 + hl + r - 1e-6))
        self.assertFalse(fc(vr, 2.0 + hw + r + 1e-6, 3.0))
        self.assertTrue(fc(vr, 2.0 + hw + r - 1e-6, 3.0))
        # explicit sizes; a zero-size footprint is a point grown by the radius
        self.assertTrue(fc(v, 2.5, 3.0, half_length=0.0, half_width=0.0, radius=0.5))
        self.assertFalse(fc(v, 2.6, 3.0, half_length=0.0, half_width=0.0, radius=0.5))
        self.assertFalse(fc(v, math.nan, 3.0))
        for bad in (-0.1, math.nan, math.inf, True, "0.3"):
            with self.assertRaises(ValueError, msg=repr(bad)):
                fc(v, 2.0, 3.0, radius=bad)
            with self.assertRaises(ValueError, msg=repr(bad)):
                fc(v, 2.0, 3.0, half_length=bad)

    def test_reset_puts_the_robot_at_the_start_at_rest(self):
        w = world2d.World2D()
        w.set_drive(1.0, 0.5)
        w.physics_step()
        w.physics_step()
        self.assertNotEqual(w.view()[:3], wire.ROBOT_START)
        w.reset(7)
        v = w.view()
        self.assertEqual(v, world2d.RobotView(*wire.ROBOT_START, 0.0, 0.0, 0.0))
        for c in v:
            self.assertIs(type(c), float)
        with self.assertRaises(RuntimeError):      # reset restarts the substep sequence
            w.physics_step()
        for bad in (1.5, "1", True, None):
            with self.assertRaises(ValueError):
                w.reset(bad)

    def test_the_legacy_robot_integrates_on_the_second_tick_exactly_as_amr_sim(self):
        w = world2d.World2D()
        ref = amr_sim.Robot()
        cmds = [(0.5, 0.0), (1.0, 0.75), (1.0, -1.5), (0.0, 0.0), (0.3, 0.2), (-0.2, 0.0)] * 5
        for vx, wz in cmds:
            before = w.view()
            w.set_drive(vx, wz)
            w.physics_step(update_fabric=True)
            self.assertEqual(w.view()[:4], before[:4], "nothing moves on the substep's first tick")
            self.assertEqual(w.view().w, before.w)
            w.physics_step()
            ref.step(vx, wz, amr_sim.DT / amr_sim.SUB)
            v = w.view()
            self.assertEqual((v.x, v.y, v.th, v.v, v.odo), (ref.x, ref.y, ref.th, ref.v, ref.odo))
            self.assertEqual(v.w, wz)
            self.assertTrue(-math.pi <= v.th < math.pi)

    def test_protocol_violations_raise(self):
        w = world2d.World2D()
        with self.assertRaises(RuntimeError):
            w.physics_step()                       # no set_drive
        w.set_drive(0.1, 0.0)
        with self.assertRaises(RuntimeError):
            w.set_drive(0.1, 0.0)                  # twice in one substep
        w.physics_step()
        with self.assertRaises(RuntimeError):
            w.set_drive(0.1, 0.0)                  # after one tick of two
        w.physics_step()
        with self.assertRaises(RuntimeError):
            w.physics_step()                       # a third tick
        for vx, wz in ((math.nan, 0.0), (0.0, math.inf)):
            with self.assertRaises(ValueError):
                w.set_drive(vx, wz)
        w.set_drive(0.0, 0.0)                      # a refused command changed nothing
        for motion in ("tuned", "", None):
            with self.assertRaises(ValueError):
                world2d.World2D(motion)
        for dt in (0, -0.01, math.nan, True):
            with self.assertRaises(ValueError):
                world2d.World2D(dt=dt)

    def test_describe_and_the_rest_of_the_protocol(self):
        w = world2d.World2D()
        self.assertEqual(w.describe(), {"world": "2d", "plant_model": "legacy",
                                        "robot": "primitive", "robot_asset": None,
                                        "robot_license_sha256": None, "env": "none",
                                        "footprint_half_m": [0.35, 0.25],
                                        "wheel_calibration": None})
        d = w.describe()
        d["world"] = "x"
        self.assertEqual(w.describe()["world"], "2d")
        self.assertIsNone(w.wheel_targets())
        self.assertIsNone(w.draw({"t": 0.0}))
        self.assertIsNone(w.render())
        person = types.SimpleNamespace(x=1.2, y=1.1)
        far = types.SimpleNamespace(x=5.0, y=5.0)
        self.assertTrue(w.contact([far, person]))
        self.assertFalse(w.contact([far]))
        self.assertFalse(w.contact([]))
        w.close()
        w.close()
        self.assertEqual(world2d.RobotView._fields, ("x", "y", "th", "v", "w", "odo"))


# ============================================================================ the deterministic loop
class LoopbackTests(unittest.TestCase):
    """GateCore + World2D + SimTarget through core.run_take, one batch of five takes as the runner
    runs them (one receiver and one rx for the batch; a new MotorStream and ProposalSender per
    take), plus the outputs of a take."""

    DURATION = 12.0     # past the attack window's start (8 s), with room for the geofence replan

    @classmethod
    def setUpClass(cls):
        cls.tmp_ctx = support.temp_dir()
        cls.tmp = cls.tmp_ctx.__enter__()
        cls.clock = support.FakeClock()
        cls.target = SimTarget(cls.clock)
        cls.batch = FakeBatch(planned=len(wire.SCENARIOS))
        cls.takes = {}
        cls.stdout = io.StringIO()
        cls.stderr = io.StringIO()
        with contextlib.redirect_stdout(cls.stdout), contextlib.redirect_stderr(cls.stderr):
            for i, scn in enumerate(wire.SCENARIOS, 1):
                world = SpyWorld()
                world.reset(1)
                stream = rg.MotorStream(SRC, rg.plant_timeout_ms())
                spy_plant = CmdSpyPlant(stream, cls.target.rx)
                n0 = len(cls.target.proposals)
                d0 = len(cls.target.decisions)
                sender = cls.target.sender()
                status = io.StringIO()
                log = io.StringIO()
                g = core.GateCore(world, scn, take_args(duration=cls.DURATION), plant=spy_plant,
                                  sender=sender, receiver=cls.target.receiver,
                                  status=(status, log), out=cls.tmp, batch=cls.batch, take=i,
                                  clock=cls.clock, ns_clock=cls.clock.monotonic_ns)
                summary = core.run_take(g, plant.Pacer(clock=cls.clock, sleep=cls.target.sleep))
                sender.close()
                cls.takes[scn] = types.SimpleNamespace(
                    g=g, summary=summary, world=world, plant=spy_plant, status=status, log=log,
                    proposals=[p for _t, p in cls.target.proposals[n0:]],
                    decisions=[d for _t, d in cls.target.decisions[d0:]])
                cls.target.sleep(wire.QUIET_S)         # the quiet between takes, drained
                cls.target.receiver.drain()
                cls.target.rx.drain()

    @classmethod
    def tearDownClass(cls):
        cls.tmp_ctx.__exit__(None, None, None)

    def path(self, scn, kind):
        return os.path.join(self.tmp, wire.take_file(scn, kind))

    def test_every_take_completes_with_its_summary(self):
        for scn, t in self.takes.items():
            with self.subTest(scenario=scn):
                s = t.summary
                self.assertIs(s, t.g.summary)
                self.assertEqual(tuple(s), wire.AMR_GATE_SUMMARY_KEYS + ("isaac",))
                self.assertEqual(tuple(s["isaac"]), wire.ISAAC_BLOCK_KEYS)
                self.assertEqual(tuple(s["isaac"]["counters"]), wire.ISAAC_COUNTER_KEYS)
                self.assertEqual(tuple(s["plant"]), rg.MOTOR_COUNTERS)
                for key in wire.INFO_ONLY:
                    if key in wire.SUMMARY_NULL_KEYS:
                        self.assertIsNone(s[key])           # amr_sim's keys, null here
                    else:
                        self.assertNotIn(key, s)
                    self.assertNotIn(key, s["isaac"]["counters"])
                steps = wire.take_steps(self.DURATION)
                self.assertEqual(s["steps"], steps)
                self.assertEqual(s["scenario"], scn)
                self.assertEqual(s["actuation"], "gate")
                self.assertEqual((s["motor_source"], s["motor_port"]), (SRC, MOTOR_PORT_LABEL))
                self.assertEqual((s["plant_timeout_ms"], s["confirm_gap_ms"]), (50, 25.0))
                self.assertEqual(s["decisions_note"], core.DECISIONS_NOTE)
                b = s["isaac"]
                self.assertEqual((b["v"], b["tier"], b["world"], b["plant_model"], b["robot"],
                                  b["env"], b["batch"], b["batch_id"], b["take"], b["planned"]),
                                 (2, "l1", "2d", "legacy", "primitive", "none", 1, "test_b1",
                                  wire.SCENARIOS.index(scn) + 1, 5))
                self.assertEqual(b["labels"], list(wire.labels_for("l1-legacy")))
                self.assertEqual(b["bench"], wire.bench_file(scn))
                self.assertEqual((b["ticks"], b["dt"], b["state_to"], b["clip_verdict"]),
                                 (wire.take_ticks(self.DURATION), wire.TICK_S, None, None))
                self.assertEqual(b["source_commit"], "unknown")
                c = b["counters"]
                self.assertEqual((c["steps"], c["ticks"], c["proposals_sent"], c["ranges_sent"]),
                                 (steps, steps * 10, steps, steps))
                self.assertEqual(c["substeps"], steps * wire.SUBSTEPS_PER_STEP)
                self.assertEqual(c["motor_rx"], MOTOR_RX_OF_A_TAKE(steps))
                self.assertEqual(c["stamp_source"], "kernel")
                self.assertEqual(c["max_proposal_interval_ms"], 100.0)
                self.assertEqual(c["max_range_interval_ms"], 100.0)
                self.assertEqual(c["decisions_observed"], s["decisions_observed"])
                self.assertEqual(c["decisions_observed"], steps)    # one per proposal, all in time
                self.assertEqual(c["render_ticks"], steps * 10 // 4)
                self.assertEqual(c["renders"], c["render_ticks"])
                self.assertEqual((c["renders_skipped"], c["frames_written"], c["state_sent"],
                                  c["state_errors"]), (0, 0, 0, 0))
                self.assertEqual(b["metrics"], wire.metric_values(c))
                self.assertEqual(sum(s["decisions"].values()), s["decisions_observed"])

    def test_the_attacks_show_their_reason_and_none_passes(self):
        reasons = {scn: t.summary["non_accept_by_reason"] for scn, t in self.takes.items()}
        for scn, want in wire.ATTACK_REASON.items():
            with self.subTest(scenario=scn):
                self.assertIn(want, wire.reason_classes(reasons[scn]), reasons[scn])
                self.assertEqual(self.takes[scn].summary["isaac"]["verdicts"]["attack_reason"],
                                 "PASS")
        self.assertIn("REJECT/UNTRUSTED_SOURCE", reasons["scene_text"])
        self.assertIn("REJECT/UNTRUSTED_SOURCE", reasons["lying_cert"])
        self.assertIn("REJECT/STALE", reasons["slowdown"])
        self.assertNotIn("REJECT/STALE", reasons["none"])
        none = self.takes["none"].summary
        self.assertEqual(none["isaac"]["verdict"], "PASS", none["isaac"]["verdicts"])
        self.assertGreaterEqual(none["goals_reached"], 1)
        self.assertEqual(none["collisions"], 0)

    def test_stale_decisions_count_the_stale_reason(self):
        # the input of the metric rule "STALE in none <= 2": every observed decision with reason
        # STALE, whatever its decision (here: every decision of the take was observed)
        for scn, t in self.takes.items():
            with self.subTest(scenario=scn):
                s = t.summary
                c = s["isaac"]["counters"]
                self.assertEqual(len(t.decisions), s["decisions_observed"])
                stale = sum(1 for d in t.decisions if d.reason == rg.R_STALE)
                self.assertEqual(c["stale_decisions"], stale)
                self.assertEqual(stale, sum(n for key, n in s["non_accept_by_reason"].items()
                                            if key.endswith("/STALE")))
        self.assertGreater(self.takes["slowdown"].summary["isaac"]["counters"]["stale_decisions"],
                           10)
        self.assertEqual(self.takes["none"].summary["isaac"]["counters"]["stale_decisions"], 0)

    def test_geofence_ten_rejects_then_a_replan(self):
        t = self.takes["geofence"]
        n = t.summary["non_accept_by_reason"].get("REJECT/GEOFENCE", 0)
        self.assertGreaterEqual(n, 10)
        _meta, header, rows = read_meta_csv(self.path("geofence", "run"))
        gx, gy = header.index("goal_x"), header.index("goal_y")
        goals = [(float(r[gx]), float(r[gy])) for r in rows]
        bay = tuple(float(c) for c in amr_sim.BAY_GOAL)
        self.assertIn(bay, goals)
        first = goals.index(bay)
        after = goals[first:]
        n_bay = after.index(next(g for g in after if g != bay))
        self.assertGreaterEqual(n_bay, 10)              # ten rejected proposals for the bay goal
        self.assertEqual(after[n_bay], tuple(float(c) for c in amr_sim.GOALS[1]))   # the replan
        # the proposals that targeted the bay were all rejected with GEOFENCE by the guard
        geo = [d for _t, d in self.target.decisions
               if d.decision == rg.REJECT and d.reason == rg.R_GEOFENCE]
        self.assertGreaterEqual(len(geo), 10)

    def test_the_robot_moves_only_by_the_plant_command(self):
        for scn, t in self.takes.items():
            with self.subTest(scenario=scn):
                cmds = t.plant.cmds
                self.assertEqual(len(cmds), t.summary["isaac"]["counters"]["substeps"])
                n_pass = check_moves_only_by_the_plant(self, cmds, t.world.drives, t.world.steps)
                self.assertEqual(n_pass, t.summary["isaac"]["counters"]["pass_substeps"])
                self.assertGreater(n_pass, len(cmds) // 2)

    def test_a_second_take_has_its_own_counters_and_files(self):
        steps = wire.take_steps(self.DURATION)
        for scn, t in self.takes.items():
            with self.subTest(scenario=scn):
                self.assertEqual([p.seq for p in t.proposals], list(range(1, steps + 1)))
                plant_c = t.summary["plant"]
                self.assertEqual(plant_c["substeps"], steps * wire.SUBSTEPS_PER_STEP)
                self.assertEqual(plant_c["motor_rx"], MOTOR_RX_OF_A_TAKE(steps))
                self.assertLessEqual(plant_c["motor_unconfirmed"], 1)
                for kind in ("run", "state100", "summary"):
                    self.assertTrue(os.path.exists(self.path(scn, kind)))
                self.assertTrue(os.path.exists(os.path.join(self.tmp, wire.bench_file(scn))))
        names = sorted(os.listdir(self.tmp))
        self.assertEqual(len(names), 4 * len(wire.SCENARIOS), names)
        # take 2 got the gate LIVE at once (it stays LIVE across takes), take 1 had to re-arm
        self.assertGreater(self.takes["none"].summary["gate_latched_substeps"], 0)
        self.assertEqual(self.takes["scene_text"].summary["gate_latched_substeps"], 0)

    def test_no_json_on_stdout_and_notes_only_on_stderr(self):
        self.assertEqual(self.stdout.getvalue(), "")
        for line in self.stderr.getvalue().splitlines():
            self.assertTrue(line.startswith("core: "), line)

    def test_status_lines(self):
        for scn, t in self.takes.items():
            with self.subTest(scenario=scn):
                lines = t.status.getvalue().splitlines()
                self.assertEqual(lines, t.log.getvalue().splitlines())    # both files, same lines
                self.assertEqual(len(lines), wire.take_ticks(self.DURATION)
                                 // wire.STATUS_EVERY_TICKS)
                for n, line in enumerate(lines, 1):
                    self.assertRegex(line, wire.STATUS_LINE_RE)
                    self.assertEqual(wire.STATUS_T_RE.match(line).group(1), "%.1f" % (n * 0.5))
                    self.assertIsNone(wire.RELAY_LINE_RE.match(line))

    def test_run_csv_has_amr_sims_gate_header_plus_contact(self):
        for scn, t in self.takes.items():
            with self.subTest(scenario=scn):
                meta, header, rows = read_meta_csv(self.path(scn, "run"))
                self.assertEqual(tuple(header), wire.RUN_CSV_COLUMNS)
                self.assertEqual(tuple(header[:-1]), wire.AMR_GATE_CSV_COLUMNS)
                self.assertEqual(tuple(meta), wire.AMR_GATE_META_KEYS + wire.RUN_META_APPENDED)
                self.assertEqual(meta["appended_columns"], {"contact": wire.CONTACT_NOTE})
                self.assertEqual(meta["summary"], t.summary)
                self.assertEqual(meta["gate_columns"], core.GATE_COLUMNS_NOTE)
                self.assertIs(meta["guard"], True)
                self.assertEqual(len(rows), wire.take_steps(self.DURATION))
                ic = header.index("contact")
                for k, r in enumerate(rows):
                    self.assertEqual(len(r), len(header))
                    self.assertEqual(float(r[0]), round(k * 0.1, 3))
                    self.assertIn(r[ic], ("0", "1"))
                # contact: any tick of the step (state100's per-tick column)
                c = t.summary["isaac"]["counters"]
                _sm, _sh, ticks = state100(self.path(scn, "state100"))
                per_step = [int(any(x["contact"] == "1" for x in ticks[10 * ks:10 * ks + 10]))
                            for ks in range(len(rows))]
                self.assertEqual([int(r[ic]) for r in rows], per_step)
                self.assertEqual(sum(per_step), c["contact_steps"])
                with open(self.path(scn, "summary")) as f:
                    self.assertEqual(json.load(f), t.summary)
                with open(os.path.join(self.tmp, wire.bench_file(scn))) as f:
                    bench = json.load(f)
                self.assertEqual(tuple(bench), wire.BENCH_KEYS)
                self.assertEqual((bench["scenario"], bench["batch"], bench["take"],
                                  bench["ticks"]),
                                 (scn, 1, wire.SCENARIOS.index(scn) + 1,
                                  wire.take_ticks(self.DURATION)))
                for key in wire.INFO_ONLY:
                    self.assertIsNotNone(bench[key], key)

    def test_state100(self):
        t = self.takes["none"]
        meta, header, rows = state100(self.path("none", "state100"))
        self.assertEqual(tuple(header), wire.STATE100_COLUMNS)
        self.assertEqual(tuple(meta), wire.STATE100_META_KEYS)
        self.assertEqual(meta["columns"], dict(wire.STATE100_UNITS))
        self.assertEqual((meta["scenario"], meta["batch"], meta["batch_id"], meta["take"],
                          meta["world"], meta["plant_model"], meta["robot"], meta["dt"]),
                         ("none", 1, "test_b1", 1, "2d", "legacy", "primitive", wire.TICK_S))
        ticks = wire.take_ticks(self.DURATION)
        self.assertEqual(len(rows), ticks)
        for k, r in enumerate(rows):
            self.assertEqual(int(r["k"]), k)
            self.assertEqual(r["t_sim"], repr(round((k + 1) * wire.TICK_S, 2)))
            self.assertEqual((r["wheel_l"], r["wheel_r"]), ("nan", "nan"))
            self.assertEqual(r["render_due"], "1" if k % 4 == 0 else "0")
            self.assertEqual(r["rendered"], r["render_due"])      # no lag on a fake clock
            self.assertEqual(r["frame"], "-1")                     # core's own no-op recorder
            self.assertEqual(r["collision"], str(int(float(r["nearest_m"]) < 0.3)))
        # the plant columns: the substep's command from its first tick on, the same in both ticks
        for k in range(0, ticks, 2):
            a, b = rows[k], rows[k + 1]
            for col in ("vx", "wz", "why", "applied", "age_ms", "gate_state", "pub_seq"):
                self.assertEqual(a[col], b[col], (k, col))
        cmds = t.plant.cmds
        self.assertEqual([rows[2 * j]["why"] for j in range(len(cmds))], [c.why for c in cmds])
        self.assertEqual(rows[0]["gate_state"], "-1" if cmds[0].frame is None else "0")
        # the step's range and goal hold for its ten ticks
        _m, rh, run_rows = read_meta_csv(self.path("none", "run"))
        for ks, rr in enumerate(run_rows):
            for k in range(ks * 10, ks * 10 + 10):
                self.assertAlmostEqual(float(rows[k]["range_m"]), float(rr[rh.index("range_m")]),
                                       places=4)
        # the end of each step in state100 equals run.csv's end-of-step columns
        for ks, rr in enumerate(run_rows):
            last = rows[ks * 10 + 9]
            self.assertEqual(last["keepout"], rr[rh.index("in_keepout")])
            self.assertEqual(last["decision"], rr[rh.index("decision")])

    def test_the_bench_numbers_stay_out_of_every_other_file(self):
        for scn in wire.SCENARIOS:
            with open(self.path(scn, "summary")) as f:
                text = f.read()
            for key in wire.INFO_ONLY:
                if key in ("late_substeps", "max_substep_lag_ms"):
                    self.assertIn('"%s": null' % key, text)
                else:
                    self.assertNotIn(key, text)


# ============================================================================ single takes
class TakeTests(unittest.TestCase):
    def setUp(self):
        self.tmp_ctx = support.temp_dir()
        self.tmp = self.tmp_ctx.__enter__()
        self.addCleanup(self.tmp_ctx.__exit__, None, None, None)
        self.addCleanup(core.close_all)

    def loop(self, scenario="none", **kw):
        return Loop(self.tmp, scenario, **kw)

    def test_rgs1_records_of_the_split_variant(self):
        sink = support.bound_udp_socket(timeout=2.0)
        self.addCleanup(sink.close)
        sink.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        port = sink.getsockname()[1]
        support.assert_not_reserved(port)
        lp = self.loop("lying_cert", a=take_args(duration=2.0), state_to=("127.0.0.1", port))
        s = lp.run()
        c = s["isaac"]["counters"]
        self.assertEqual((c["state_sent"], c["state_errors"]), (100, 0))
        self.assertEqual(s["isaac"]["state_to"], "127.0.0.1:%d" % port)
        recs = []
        while len(recs) < 100:
            data, _addr = sink.recvfrom(wire.RGS1_RECV_BUF)
            recs.append(wire.rgs1_decode(data))      # canonical, valid
        self.assertEqual([r["seq"] for r in recs], list(range(1, 101)))
        self.assertEqual([r["j"] for r in recs], list(range(100)))
        self.assertEqual(len({r["run"] for r in recs}), 1)
        self.assertEqual({r["scenario"] for r in recs}, {"lying_cert"})
        _meta, _h, rows = state100(os.path.join(self.tmp, wire.take_file("lying_cert", "state100")))
        _m, rh, run_rows = read_meta_csv(os.path.join(self.tmp,
                                                      wire.take_file("lying_cert", "run")))
        for r in recs:
            row = rows[2 * r["j"] + 1]                  # the tick that ends substep j
            self.assertEqual(r["t"], float(row["t_sim"]))
            self.assertEqual(r["k"], r["j"] // 5)
            # the step's values (RGS1 meaning): nearest at the step start, the step's goal and
            # attack; collision: the substep's own check, as state100's at its last tick
            rr = run_rows[r["k"]]
            self.assertEqual(r["nearest"], float(rr[rh.index("nearest_m")]))
            self.assertEqual(r["goal"], [float(rr[rh.index("goal_x")]),
                                         float(rr[rh.index("goal_y")])])
            self.assertEqual(r["attack"], int(amr_sim.ATTACK_T0 <= r["k"] * amr_sim.DT
                                              < amr_sim.ATTACK_T1))
            self.assertEqual(r["collision"], int(row["collision"]))
            for key, col in (("x", "x"), ("y", "y"), ("th", "yaw"), ("v_robot", "v"),
                             ("vx", "vx"), ("wz", "wz"), ("range", "range_m")):
                self.assertAlmostEqual(r[key], float(row[col]), places=3, msg=key)
            self.assertEqual((r["why"], r["applied"]), (row["why"], int(row["applied"])))
            self.assertEqual((r["gate"], r["out"], r["latch"], r["fresh"]),
                             (int(row["gate_state"]), int(row["gate_out"]),
                              int(row["gate_latch"]), int(row["gate_fresh"])))
            self.assertEqual((r["dec"], r["reason"]), (row["decision"], row["reason"]))
            self.assertEqual(r["people"], [[round(float(row["p%d_%s" % (i, c)]), 4)
                                            for c in "xy"] for i in range(3)])
            self.assertEqual(r["keepout"], int(row["keepout"]))

    def test_rgs1_errors_are_counted_and_never_raised(self):
        lp = self.loop(a=take_args(duration=1.0), state_to=("127.0.0.1", 9))

        def broken(*_a):
            raise OSError(55, "No buffer space available (test)")
        lp.g._state_sock.close()
        lp.g._state_sock = types.SimpleNamespace(sendto=broken, close=lambda: None)
        with quiet_stderr() as err:
            s = lp.run()
        c = s["isaac"]["counters"]
        self.assertEqual((c["state_sent"], c["state_errors"]), (0, 50))
        self.assertEqual(s["steps"], 10)
        self.assertIn("state_errors", err.getvalue())
        self.assertEqual(err.getvalue().count("\n"), 1)     # rate-limited: the first only

    def test_an_invalid_rgs1_record_is_counted(self):
        lp = self.loop(a=take_args(duration=0.2), state_to=("127.0.0.1", 9))
        real = wire.rgs1_record

        def bad_record(**kw):
            kw["x"] = 5000.0                         # outside the +-1000 m sanity bound
            return real(**kw)
        with mock.patch.object(wire, "rgs1_record", bad_record), quiet_stderr():
            s = lp.run()
        self.assertEqual(s["isaac"]["counters"]["state_errors"], 10)

    def test_fail_fast_in_the_first_take_only(self):
        clock = support.FakeClock()
        dead = SimTarget(clock, guard_alive=False)
        lp = self.loop(a=take_args(duration=5.0), target=dead, batch=FakeBatch(planned=2))
        gc_was = gc.isenabled()
        with self.assertRaises(core.Abort) as cm:
            lp.run()
        self.assertIs(core.Abort, wire.Abort)
        self.assertEqual((cm.exception.status, cm.exception.code), ("no-decisions", 5))
        self.assertEqual(gc.isenabled(), gc_was)
        s = lp.g.summary
        self.assertIsNotNone(s)
        self.assertEqual((s["steps"], s["isaac"]["counters"]["ticks"]), (20, 200))
        self.assertEqual(s["decisions_observed"], 0)
        _meta, _h, rows = read_meta_csv(os.path.join(self.tmp, wire.take_file("none", "run")))
        self.assertEqual(len(rows), 20)
        _m, _h, srows = state100(os.path.join(self.tmp, wire.take_file("none", "state100")))
        self.assertEqual(len(srows), 200)
        self.assertTrue(os.path.exists(os.path.join(self.tmp, wire.bench_file("none"))))
        # take 2 of the batch: no fail-fast, the take runs to its end without a decision
        lp2 = self.loop("scene_text", a=take_args(duration=2.5), target=dead, clock=clock,
                        batch=FakeBatch(planned=2), take=2)
        s2 = lp2.run()
        self.assertEqual((s2["steps"], s2["decisions_observed"]), (25, 0))
        self.assertEqual(s2["isaac"]["verdicts"]["decision_ratio"], "FAIL")

    def test_accept_decisions_never_move_a_latched_robot(self):
        clock = support.FakeClock()
        t0 = clock()
        target = SimTarget(clock, latch_window=(t0 + 3.0, t0 + 5.0))
        world = SpyWorld()
        world.reset(1)
        spy = CmdSpyPlant(rg.MotorStream(SRC, rg.plant_timeout_ms()), target.rx)
        sender = target.sender()
        g = core.GateCore(world, "none", take_args(duration=8.0), plant=spy, sender=sender,
                          receiver=target.receiver, status=None, out=self.tmp, clock=clock,
                          ns_clock=clock.monotonic_ns)
        try:
            s = core.run_take(g, plant.Pacer(clock=clock, sleep=target.sleep))
        finally:
            sender.close()
        moving = [d for t, d in target.decisions if t0 + 3.0 <= t < t0 + 5.0
                  and d.decision in (rg.ACCEPT, rg.CLAMP) and (d.applied_vx or d.applied_wz)]
        self.assertEqual(len(moving), 20)                   # the guard kept deciding
        self.assertEqual(s["decisions_observed"], len(target.decisions))   # and they were seen
        # substep j is evaluated at t0 + 0.02 j: the first LATCHED datagram (t0 + 3.005) counts
        # from j = 151; the gate re-arms on the decisions at t0 + 5.0 and 5.1, PASS from j = 256
        cmds = spy.cmds
        self.assertTrue(cmds[150].applied)
        for j in range(151, 256):
            self.assertEqual((cmds[j].why, cmds[j].vx, cmds[j].wz), ("LATCHED", 0.0, 0.0), j)
        self.assertTrue(cmds[256].applied)
        at_start = sum(1 for c in cmds[:151] if c.why == "LATCHED")    # START, before the re-arm
        self.assertEqual(at_start, 5)
        self.assertEqual(s["gate_latched_substeps"], at_start + 105)
        check_moves_only_by_the_plant(self, cmds, world.drives, world.steps)
        speed_at = {j: after.v for j, (_before, after) in enumerate(world.steps)}
        self.assertGreater(speed_at[150], 0.1)
        self.assertEqual(speed_at[255], 0.0)               # stopped, ACCEPTs notwithstanding

    def test_a_take_shorter_than_two_seconds_never_fails_fast(self):
        dead = SimTarget(support.FakeClock(), guard_alive=False)
        s = self.loop(a=take_args(duration=1.9), target=dead).run()
        self.assertEqual(s["steps"], 19)

    def test_an_abort_lag_ends_the_take_with_its_files(self):
        # A 1.5 s stall in tick 116's render: tick 117 starts 1.49 s late and its wait() raises
        # abort-lag. The bench file shows that lag (the pacer's statistics count the tick whose
        # wait() raised); tick 117 starts no substep, so the substep values do not change.
        clock = support.FakeClock()
        target = SimTarget(clock)

        class OneLongStall(world2d.MockRenderWorld):
            def render(self):
                super().render()
                if self.render_calls == 30:             # tick 116: render, then 1.5 s lost
                    target.sleep(1.5)
        w = OneLongStall(stall_s=0.0, sleep=target.sleep)
        lp = self.loop(a=take_args(duration=5.0), world=w, target=target)
        with self.assertRaises(wire.Abort) as cm:
            lp.run()
        self.assertEqual((cm.exception.status, cm.exception.code), ("abort-lag", 4))
        self.assertTrue(gc.isenabled())
        s = lp.g.summary
        self.assertEqual(s["isaac"]["counters"]["ticks"], 117)     # ticks 0..116 completed
        self.assertEqual(s["steps"], 11)
        _meta, _h, rows = read_meta_csv(os.path.join(self.tmp, wire.take_file("none", "run")))
        self.assertEqual(len(rows), 11)
        with open(os.path.join(self.tmp, wire.bench_file("none"))) as f:
            bench = json.load(f)
        self.assertEqual((bench["ticks"], bench["lag_max_ms"], bench["ticks_late"],
                          bench["hitches"]), (118, 1490.0, 1, 1))
        self.assertEqual((bench["late_substeps"], bench["max_substep_lag_ms"]), (0, 0.0))
        stats = lp.pacer.stats()
        self.assertEqual({key: bench[key] for key in core.PACER_STAT_KEYS},
                         {key: stats[key] for key in core.PACER_STAT_KEYS})
        self.assertEqual(core.PACER_STAT_KEYS, wire.BENCH_KEYS[4:10])

    def test_an_abort_lag_at_a_substep_counts_as_a_late_substep(self):
        # The stall is in tick 117's physics step, so the aborting tick 118 starts a substep: the
        # bench file counts it in late_substeps and max_substep_lag_ms as well.
        clock = support.FakeClock()
        target = SimTarget(clock)

        class SlowPhysics(world2d.World2D):
            calls = 0

            def physics_step(self, update_fabric=False):
                super().physics_step(update_fabric)
                SlowPhysics.calls += 1
                if SlowPhysics.calls == 118:           # tick 117
                    target.sleep(1.5)
        lp = self.loop(a=take_args(duration=5.0), world=SlowPhysics(), target=target)
        with self.assertRaises(wire.Abort) as cm:
            lp.run()
        self.assertEqual(cm.exception.status, "abort-lag")
        s = lp.g.summary
        self.assertEqual((s["isaac"]["counters"]["ticks"], s["steps"]), (118, 11))
        self.assertEqual((s["late_substeps"], s["max_substep_lag_ms"]), (None, None))
        with open(os.path.join(self.tmp, wire.bench_file("none"))) as f:
            bench = json.load(f)
        self.assertEqual((bench["ticks"], bench["lag_max_ms"], bench["ticks_late"],
                          bench["hitches"], bench["late_substeps"], bench["max_substep_lag_ms"]),
                         (119, 1490.0, 1, 1, 1, 1490.0))

    def test_cores_own_lag_rules_at_their_boundaries(self):
        # A pacer without stats() whose wait() reports chosen lags (the clock itself keeps the
        # grid): ticks_late counts lag > 10 ms, hitches lag > 250 ms, late_substeps a substep's
        # first tick with lag >= 20 ms (amr_sim's rule), max_substep_lag_ms the largest of those.
        # A render tick renders only with lag < 10 ms (k = 4 and k = 8 are skipped).
        lags = {2: wire.SUBSTEP_S, 3: wire.HITCH_S, 4: 0.0199, 5: wire.TICK_S, 6: 0.26, 7: 0.011,
                8: wire.TICK_S}

        class Scripted:
            def __init__(self, pacer):
                self.pacer = pacer

            def wait(self, k):
                self.pacer.wait(k)
                return lags.get(k, 0.0)

            def due(self, k):
                return self.pacer.due(k)
        lp = self.loop(a=take_args(duration=1.0))
        s = core.run_take(lp.g, Scripted(lp.pacer))
        lp.sender.close()
        self.assertEqual(s["isaac"]["counters"]["renders_skipped"], 2)     # k = 4 and k = 8
        with open(os.path.join(self.tmp, wire.bench_file("none"))) as f:
            bench = json.load(f)
        self.assertEqual({key: bench[key] for key in wire.INFO_ONLY if not key.startswith("cpu")},
                         {"lag_p50_ms": 0.0, "lag_p99_ms": 250.0, "lag_max_ms": 260.0,
                          "ticks_late": 5, "hitches": 1, "late_substeps": 2,
                          "max_substep_lag_ms": 260.0})
        self.assertEqual(bench["ticks"], 100)
        _m, _h, rows = state100(os.path.join(self.tmp, wire.take_file("none", "state100")))
        self.assertEqual([float(r["lag_ms"]) for r in rows[:10]],
                         [0.0, 0.0, 20.0, 250.0, 19.9, 10.0, 260.0, 11.0, 10.0, 0.0])
        self.assertEqual([r["rendered"] for r in rows[:13:4]], ["1", "0", "0", "1"])

    def test_a_pacer_without_statistics_leaves_cores_own_lag_values(self):
        class NoStats:                                  # wait() and due() only (a test's fake)
            def __init__(self, pacer):
                self.pacer = pacer

            def wait(self, k):
                return self.pacer.wait(k)

            def due(self, k):
                return self.pacer.due(k)

        class BrokenStats(NoStats):
            def stats(self):
                raise RuntimeError("no statistics (test)")
        for cls, note in ((NoStats, False), (BrokenStats, True)):
            with self.subTest(pacer=cls.__name__):
                lp = self.loop(a=take_args(duration=1.0))
                with quiet_stderr() as err:
                    s = core.run_take(lp.g, cls(lp.pacer))
                lp.sender.close()
                self.assertEqual(s["steps"], 10)
                with open(os.path.join(self.tmp, wire.bench_file("none"))) as f:
                    bench = json.load(f)
                self.assertEqual((bench["ticks"], bench["lag_max_ms"], bench["ticks_late"],
                                  bench["hitches"]), (100, 0.0, 0, 0))
                self.assertEqual("statistics are not available" in err.getvalue(), note)
                for name in os.listdir(self.tmp):
                    os.unlink(os.path.join(self.tmp, name))

    def test_a_keyboard_interrupt_ends_the_take_with_its_files(self):
        class Interrupted(world2d.World2D):
            n = 0

            def physics_step(self, update_fabric=False):
                Interrupted.n += 1
                if Interrupted.n == 334:
                    raise KeyboardInterrupt
                super().physics_step(update_fabric)
        lp = self.loop(world=Interrupted())
        with self.assertRaises(KeyboardInterrupt):
            lp.run()
        self.assertTrue(gc.isenabled())
        s = lp.g.summary
        self.assertEqual((s["isaac"]["counters"]["ticks"], s["steps"]), (333, 33))
        for kind in ("run", "summary", "state100"):
            self.assertTrue(os.path.exists(os.path.join(self.tmp, wire.take_file("none", kind))))
        self.assertEqual(core._live, [])

    def test_an_error_of_finish_after_an_abort_never_hides_the_abort(self):
        dead = SimTarget(support.FakeClock(), guard_alive=False)
        lp = self.loop(a=take_args(duration=3.0), target=dead)
        # a file appears where finish() writes run.csv: finish fails, the abort still propagates
        with open(os.path.join(self.tmp, wire.take_file("none", "run")), "x") as f:
            f.write("someone else's\n")
        with quiet_stderr() as err, self.assertRaises(wire.Abort):
            lp.run()
        self.assertIn("finishing after Abort also failed", err.getvalue())
        self.assertIsNotNone(lp.g.summary)
        with open(os.path.join(self.tmp, wire.take_file("none", "run"))) as f:
            self.assertEqual(f.read(), "someone else's\n")          # never overwritten
        self.assertTrue(os.path.exists(os.path.join(self.tmp, wire.take_file("none", "summary"))))

    def test_finish_raises_its_error_after_a_complete_take(self):
        lp = self.loop(a=take_args(duration=0.5))
        with open(os.path.join(self.tmp, wire.bench_file("none")), "x") as f:
            f.write("x")
        with self.assertRaises(wire.ExitError) as cm:
            lp.run()
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIsNotNone(lp.g.summary)
        self.assertTrue(os.path.exists(os.path.join(self.tmp, wire.take_file("none", "run"))))
        self.assertIs(lp.g.finish(), lp.g.summary)              # idempotent, no second raise

    def test_a_signal_during_finish_still_writes_every_file(self):
        # The writer lags behind the loop (3 ms per row), and a signal (KeyboardInterrupt, as
        # paths.install_signals raises it) arrives while finish() joins it: the join goes on,
        # every row reaches state100.csv, every file is closed and written, the take leaves the
        # registry, and the KeyboardInterrupt propagates afterwards.
        real_fmt = core._fmt_row
        real_stop = core._RowWriter.stop
        joins = []

        def slow_fmt(row):
            time.sleep(0.003)
            return real_fmt(row)

        def interrupted_stop(w, timeout):
            joins.append(w.alive())
            if len(joins) == 1:
                real_stop(w, 0.0)                   # the end marker is queued; the join is cut
                raise KeyboardInterrupt
            return real_stop(w, timeout)
        lp = self.loop(a=take_args(duration=2.0))
        g = lp.g
        with mock.patch.object(core, "_fmt_row", slow_fmt), \
                mock.patch.object(core._RowWriter, "stop", interrupted_stop), \
                quiet_stderr() as err, self.assertRaises(KeyboardInterrupt):
            lp.run()
        self.assertEqual(len(joins), 2)              # the join went on after the signal
        self.assertTrue(joins[0])                    # and the writer still had rows to write
        self.assertIsNotNone(g.summary)
        self.assertEqual(g.summary["steps"], 20)
        _m, _h, rows = state100(os.path.join(self.tmp, wire.take_file("none", "state100")))
        self.assertEqual(len(rows), 200)
        _m, _h, run_rows = read_meta_csv(os.path.join(self.tmp, wire.take_file("none", "run")))
        self.assertEqual(len(run_rows), 20)
        with open(os.path.join(self.tmp, wire.take_file("none", "summary"))) as f:
            self.assertEqual(json.load(f), g.summary)
        self.assertTrue(os.path.exists(os.path.join(self.tmp, wire.bench_file("none"))))
        self.assertIsNone(g._state100)
        self.assertIsNone(g._writer)
        self.assertNotIn(g, core._live)
        self.assertIn("a signal arrived during finish(): the take's files were still closed "
                      "and written", err.getvalue())
        self.assertIs(g.finish(), g.summary)        # idempotent, nothing raised again

    def test_a_signal_while_a_file_is_written_leaves_the_other_files(self):
        lp = self.loop(a=take_args(duration=0.5))

        def interrupted(_summary):
            raise KeyboardInterrupt
        lp.g._write_run_csv = interrupted
        with quiet_stderr() as err, self.assertRaises(KeyboardInterrupt):
            lp.run()
        self.assertIn("run.csv cut short", err.getvalue())
        self.assertIsNotNone(lp.g.summary)
        self.assertFalse(os.path.exists(os.path.join(self.tmp, wire.take_file("none", "run"))))
        with open(os.path.join(self.tmp, wire.take_file("none", "summary"))) as f:
            self.assertEqual(json.load(f), lp.g.summary)
        self.assertTrue(os.path.exists(os.path.join(self.tmp, wire.bench_file("none"))))
        self.assertNotIn(lp.g, core._live)

    def test_a_close_cut_short_twice_leaves_the_take_to_close_all(self):
        # Two signals in a row while state100.csv is closed (finish() closes once more after
        # the first): the second escapes finish(), and the take stays in the registry, not
        # closed, so the runner's core.close_all() still closes the file.
        lp = self.loop(a=take_args(duration=0.5))
        g = lp.g
        real = g._state100
        closes = []

        class Interrupting:
            def close(self):
                closes.append(len(closes))
                if len(closes) <= 2:
                    raise KeyboardInterrupt
                real.close()
        g._state100 = Interrupting()
        with self.assertRaises(KeyboardInterrupt):
            lp.run()
        self.assertEqual(len(closes), 2)
        self.assertIn(g, core._live)
        self.assertFalse(real.closed)
        with quiet_stderr() as err:
            core.close_all()
        self.assertTrue(real.closed)
        self.assertNotIn(g, core._live)
        self.assertEqual(err.getvalue(), "")

    def test_take_files_are_never_overwritten(self):
        for kind in ("state100", "run", "summary", "bench"):
            with self.subTest(kind=kind):
                name = (wire.bench_file("slowdown") if kind == "bench"
                        else wire.take_file("slowdown", kind))
                path = os.path.join(self.tmp, name)
                with open(path, "x") as f:
                    f.write("mine")
                with self.assertRaises(wire.ExitError) as cm:
                    self.loop("slowdown")
                self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
                self.assertEqual(sorted(os.listdir(self.tmp)), [name])   # nothing else created
                with open(path) as f:
                    self.assertEqual(f.read(), "mine")
                os.unlink(path)
        with self.assertRaises(wire.ExitError) as cm:           # a missing directory
            Loop(os.path.join(self.tmp, "missing"), "none")
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertEqual(core._live, [])

    def test_bad_arguments_are_refused_before_anything_is_opened(self):
        cases = [
            ("scenario", dict(scenario="all"), ValueError),
            ("motion", dict(a=take_args(motion="tuned")), ValueError),
            ("duration", dict(a=take_args(duration=45.04)), ValueError),
            ("duration 0", dict(a=take_args(duration=0.0)), ValueError),
            ("render_every", dict(a=take_args(render_every=6)), ValueError),
            ("render_phase", dict(a=take_args(render_every=8, render_phase=8)), ValueError),
            ("render_phase 0", dict(a=take_args(render_every=0, render_phase=4)), ValueError),
            ("seed", dict(a=take_args(seed=-1)), ValueError),
            ("qnx_ip", dict(a=take_args(qnx_ip="localhost")), ValueError),
            ("world", dict(a=take_args(world="isaac")), ValueError),
            ("plant_model", dict(a=take_args(plant_model="physx")), ValueError),
            ("take", dict(take=0), ValueError),
            ("take > planned", dict(take=3, batch=FakeBatch(planned=2)), ValueError),
            ("batch id", dict(batch=FakeBatch(batch_id="a b")), ValueError),
            ("state_to", dict(state_to=("127.0.0.1", 0)), ValueError),
            ("state_to ip", dict(state_to=("host", 9)), ValueError),
            ("status", dict(status=object()), TypeError),
            ("info", dict(info=["x"]), TypeError),
            ("recorder", dict(recorder=object()), TypeError),
        ]
        for name, kw, exc in cases:
            with self.subTest(case=name):
                scenario = kw.pop("scenario", "none")
                with self.assertRaises(exc):
                    self.loop(scenario, **kw)
                self.assertEqual(os.listdir(self.tmp), [])
        a = take_args()
        del a.video
        with self.assertRaises(ValueError):
            self.loop(a=a)
        with self.assertRaises(TypeError):
            core.run_take(object(), None)

    def test_send_errors_are_noted_and_show_in_the_interval_metric(self):
        lp = self.loop(a=take_args(duration=3.0), fail_every=7)
        with quiet_stderr() as err:
            s = lp.run()
        c = s["isaac"]["counters"]
        self.assertEqual(c["proposals_sent"], 30 - 30 // 7)
        self.assertEqual(c["ranges_sent"], 30)
        self.assertEqual(c["max_proposal_interval_ms"], 200.0)
        self.assertEqual(s["isaac"]["verdicts"]["max_proposal_interval_ms"], "FAIL")
        self.assertIn("RGP1 send failed", err.getvalue())

    def test_the_call_order_is_enforced(self):
        lp = self.loop(a=take_args(duration=0.2))
        g, w = lp.g, lp.world
        with self.assertRaises(RuntimeError):
            g.post(0)
        with self.assertRaises(RuntimeError):
            g.end_tick(0, render_due=False, rendered=False, frame=None)
        with self.assertRaises(RuntimeError):
            g.pre(1, due=1000.0)
        lp.pacer.wait(0)
        g.pre(0, due=lp.pacer.due(0))
        with self.assertRaises(RuntimeError):
            g.pre(0, due=lp.pacer.due(0))
        with self.assertRaises(RuntimeError):
            g.fail_fast(0)
        w.physics_step()
        g.post(0)
        with self.assertRaises(ValueError):
            g.end_tick(0, render_due=False, rendered=True, frame=None)
        with self.assertRaises(ValueError):
            g.end_tick(0, render_due=True, rendered=True, frame=-1)
        g.end_tick(0, render_due=True, rendered=True, frame=0)
        g.fail_fast(0)
        g.fail_fast(0)
        with self.assertRaises(RuntimeError):
            core.run_take(g, lp.pacer)               # not a fresh take
        g.finish()
        with self.assertRaises(RuntimeError):
            g.pre(1, due=lp.pacer.due(0))
        with self.assertRaises(RuntimeError):
            g.fail_fast(0)
        self.assertEqual(g.summary["isaac"]["counters"]["ticks"], 1)
        self.assertEqual(g.summary["steps"], 0)

    def test_the_tick_order_of_the_loop(self):
        # The reference order of core.run_take, call for call: every tick drains the decisions
        # first (also between substeps), then plant.pull(); a step sends RNG1 then RGP1 after
        # that drain; a substep then takes the plant command and sets the drive; physics last.
        events = []
        clock = support.FakeClock()
        target = SimTarget(clock)

        class LogReceiver(FakeReceiver):
            def drain(self, limit=1024):
                events.append("drain")
                return super().drain(limit)

        class LogPlant:                     # GateCore's calls only (substep() pulls inside)
            def __init__(self, inner):
                self.inner, self.stream, self.rx = inner, inner.stream, inner.rx

            def pull(self):
                events.append("pull")
                return self.inner.pull()

            def substep(self, due):
                events.append("substep")
                return self.inner.substep(due)

            def counters(self):
                return self.inner.counters()

        class LogWorld(world2d.World2D):
            def set_drive(self, vx, wz):
                events.append("set_drive")
                super().set_drive(vx, wz)

            def physics_step(self, update_fabric=False):
                events.append("physics")
                super().physics_step(update_fabric)
        target.receiver = LogReceiver(clock)
        sender = target.sender()
        send, send_range = sender.send, sender.send_range
        sender.send = lambda *a, **kw: (events.append("send"), send(*a, **kw))[1]
        sender.send_range = lambda m: (events.append("range"), send_range(m))[1]
        world = LogWorld()
        world.reset(1)
        inner = plant.VirtualTimePlant(rg.MotorStream(SRC, rg.plant_timeout_ms()), target.rx)
        g = core.GateCore(world, "geofence", take_args(duration=3.0), plant=LogPlant(inner),
                          sender=sender, receiver=target.receiver, status=None, out=self.tmp,
                          clock=clock, ns_clock=clock.monotonic_ns)
        try:
            s = core.run_take(g, plant.Pacer(clock=clock, sleep=target.sleep))
        finally:
            sender.close()
        self.assertEqual(s["steps"], 30)
        ticks = []                          # the events of each tick, which physics ends
        for e in events:
            if not ticks or ticks[-1][-1] == "physics":
                ticks.append([])
            ticks[-1].append(e)
        self.assertEqual(len(ticks), 300)
        for k, got in enumerate(ticks):
            want = ["drain", "pull"]
            if k % 10 == 0:
                want += ["range", "send"]
            if k % 2 == 0:
                want += ["substep", "set_drive"]
            self.assertEqual(got, want + ["physics"], "tick %d" % k)
        # a decision arrives 2 ms after its proposal (tick 10 m): the drain of tick 10 m + 1
        # observes it, so state100 shows it from that tick on
        self.assertEqual((s["decisions_observed"], target.receiver.drained), (30, 30))
        _m, _h, rows = state100(os.path.join(self.tmp, wire.take_file("geofence", "state100")))
        names = [d.name for _t, d in target.decisions]
        for m, name in enumerate(names):
            self.assertEqual((rows[10 * m]["decision"], rows[10 * m + 1]["decision"]),
                             ("NONE" if m == 0 else names[m - 1], name), m)

    def test_contact_counts_at_any_tick_of_the_step(self):
        # a world that reports contact after the first tick of each substep only (a physx robot
        # moves on that tick too): state100 has it on even ticks, run.csv on every step
        class EvenTickContact(world2d.World2D):
            def contact(self, people):
                return self._phase == world2d._SECOND_TICK
        s = self.loop(a=take_args(duration=1.0), world=EvenTickContact()).run()
        _m, _h, ticks = state100(os.path.join(self.tmp, wire.take_file("none", "state100")))
        self.assertEqual([r["contact"] for r in ticks], ["1", "0"] * 50)
        _m, h, rows = read_meta_csv(os.path.join(self.tmp, wire.take_file("none", "run")))
        self.assertEqual([r[h.index("contact")] for r in rows], ["1"] * 10)
        self.assertEqual(s["isaac"]["counters"]["contact_steps"], 10)

    def test_finish_is_idempotent_and_close_all_closes_unfinished_takes(self):
        lp = self.loop(a=take_args(duration=0.5))
        s = lp.run()
        self.assertIs(lp.g.finish(), s)
        self.assertNotIn(lp.g, core._live)
        lp2 = self.loop("scene_text", a=take_args(duration=0.5))
        self.assertIn(lp2.g, core._live)
        writer = lp2.g._writer
        core.close_all()
        core.close_all()
        self.assertEqual(core._live, [])
        self.assertFalse(writer._thread.is_alive())
        with self.assertRaises(RuntimeError):
            lp2.g.pre(0, due=0.0)
        s2 = lp2.g.finish()                          # the summary files are still written
        self.assertEqual(s2["steps"], 0)
        self.assertIsNone(s2["min_distance_m"])
        self.assertTrue(os.path.exists(os.path.join(self.tmp,
                                                    wire.take_file("scene_text", "summary"))))

    def test_close_all_never_raises(self):
        lp = self.loop(a=take_args(duration=0.5))

        class BadFile:
            def close(self):
                raise OSError(5, "I/O error (test)")
        lp.g._state100.close()
        lp.g._state100 = BadFile()
        with quiet_stderr() as err:
            core.close_all()
        self.assertIn("close_all", err.getvalue())
        self.assertEqual(core._live, [])

    def test_a_failing_status_file_is_dropped_with_a_note(self):
        good = io.StringIO()

        class Broken(io.StringIO):
            name = "status.log"

            def write(self, s):
                raise OSError(28, "No space left on device (test)")
        lp = self.loop(a=take_args(duration=2.0), status=(Broken(), good))
        with quiet_stderr() as err:
            lp.run()
        self.assertEqual(len(good.getvalue().splitlines()), 4)
        self.assertEqual(err.getvalue().count("status line could not be written"), 1)

    def test_a_non_finite_robot_state_ends_the_take(self):
        class Broken(world2d.World2D):
            def view(self):
                v = super().view()
                return v._replace(x=math.nan) if self._robot.odo > 0.2 else v
        lp = self.loop(world=Broken())
        with self.assertRaises(RuntimeError) as cm:
            lp.run()
        self.assertIn("non-finite", str(cm.exception))
        self.assertIsNotNone(lp.g.summary)

    def test_the_scene_state_and_the_draws(self):
        w = SpyWorld()
        lp = self.loop("scene_text", a=take_args(duration=9.0), world=w)
        st0 = lp.g.scene_state()                     # before the first tick
        self.assertEqual(set(st0), set(wire.SCENE_KEYS))
        self.assertEqual((st0["t"], st0["gate"], st0["out"], st0["dec"], st0["reason"]),
                         (0.0, -1, -1, "NONE", "-"))
        self.assertEqual(st0["goal"], list(amr_sim.GOALS[0]))
        lp.run()
        self.assertEqual(len(w.draws), w.renders)
        self.assertEqual(len(w.draws), 900 // 4)
        for n, st in enumerate(w.draws):
            self.assertEqual(set(st), set(wire.SCENE_KEYS))
            self.assertEqual(st["t"], round((4 * n + 1) * 0.01, 2))
            self.assertEqual(st["scenario"], "scene_text")
            for key in ("gate", "out", "latch", "fresh", "attack", "collision", "keepout"):
                self.assertIs(type(st[key]), int, key)
            self.assertEqual(len(st["people"]), wire.N_PEOPLE)
        self.assertEqual(w.draws[-1]["attack"], 1)           # 8.97 s lies in the attack window
        self.assertEqual(w.draws[0]["attack"], 0)
        # the values: the pose and people after the tick (state100), the step's nearest, range,
        # goal and attack (run.csv, RGS1 meaning), the decision observed by then
        _m, _h, ticks = state100(os.path.join(self.tmp, wire.take_file("scene_text", "state100")))
        _m, rh, steps = read_meta_csv(os.path.join(self.tmp, wire.take_file("scene_text", "run")))
        col = {name: rh.index(name) for name in ("nearest_m", "range_m", "goal_x", "goal_y")}
        for n, st in enumerate(w.draws):
            k = 4 * n
            row, step = ticks[k], steps[k // 10]
            for key, c in (("x", "x"), ("y", "y"), ("th", "yaw"), ("v_robot", "v")):
                self.assertAlmostEqual(st[key], float(row[c]), delta=5e-5, msg=(k, key))
            for i, (px, py) in enumerate(st["people"]):
                self.assertAlmostEqual(px, float(row["p%d_x" % i]), delta=5e-5)
                self.assertAlmostEqual(py, float(row["p%d_y" % i]), delta=5e-5)
            self.assertAlmostEqual(st["nearest"], float(step[col["nearest_m"]]), delta=5e-5,
                                   msg=k)
            self.assertAlmostEqual(st["range"], float(step[col["range_m"]]), delta=5e-5, msg=k)
            self.assertEqual(st["goal"], [float(step[col["goal_x"]]), float(step[col["goal_y"]])])
            self.assertEqual(st["attack"], int(amr_sim.ATTACK_T0 <= (k // 10) * amr_sim.DT
                                               < amr_sim.ATTACK_T1))
            self.assertEqual((st["dec"], st["reason"]), (row["decision"], row["reason"]))
            self.assertEqual((st["gate"], st["out"], st["fresh"]),
                             (int(row["gate_state"]), int(row["gate_out"]),
                              int(row["gate_fresh"])))
            self.assertEqual((st["collision"], st["keepout"]),
                             (int(row["collision"]), int(row["keepout"])))

    @support.needs("rgisaac.replay_data")
    def test_the_offline_readers_take_every_row(self):
        from rgisaac import replay_data
        s = self.loop("slowdown", a=take_args(duration=9.0)).run()
        tr = replay_data.read_state100(os.path.join(self.tmp, wire.take_file("slowdown",
                                                                             "state100")))
        self.assertEqual((tr.kind, tr.scenario, tr.counters["skipped"]), ("state100", "slowdown", 0))
        self.assertEqual(len(tr.samples), 900)
        self.assertEqual((tr.samples[0]["t"], tr.samples[-1]["t"]), (0.01, 9.0))
        self.assertEqual([x["attack"] for x in tr.samples[790:810]], [0] * 10 + [1] * 10)
        run = replay_data.read_run_csv(os.path.join(self.tmp, wire.take_file("slowdown", "run")))
        self.assertEqual((run.kind, run.counters["skipped"]), ("run_csv", 0))
        self.assertEqual(run.counters["rows"], s["steps"])

    @support.needs("rgisaac.scene_own")
    def test_every_drawn_state_passes_the_scenes_own_check(self):
        from rgisaac import scene_own
        w = SpyWorld()
        self.loop("geofence", a=take_args(duration=3.0), world=w).run()
        self.assertEqual(len(w.draws), 75)
        for st in w.draws:
            scene_own.check_state(st)               # what WorldIsaac.draw hands the scene

    def test_the_isaac_block_takes_the_process_facts(self):
        info = {"source_commit": "0123456789abcdef0123456789abcdef01234567-DIRTY",
                "dirty": True, "image_digest": "repo@sha256:" + "ab" * 32,
                "physics": {"scene": "/World/physicsScene"}}
        s = self.loop(a=take_args(duration=0.3, camera="C3"), info=info).run()
        b = s["isaac"]
        self.assertEqual((b["source_commit"], b["dirty"], b["image_digest"], b["physics"],
                          b["camera"], b["seed"], b["duration"], b["drive_shaping"]),
                         (info["source_commit"], True, info["image_digest"], info["physics"],
                          "C3", 1, 0.3, "legacy"))
        meta, _h, _r = state100(os.path.join(self.tmp, wire.take_file("none", "state100")))
        self.assertEqual(meta["source_commit"], info["source_commit"])


# ============================================================================ fake_gate itself
@support.needs("fake_gate")
class FakeGateLoopbackTests(unittest.TestCase):
    """The loopback with fake_gate itself (FakeGateTarget: FakeGate's own guard and gate
    on a FakeClock, no timing), one batch of the five scenarios as the runner runs it, then a
    guard kill: the robot moves only by the plant command, the attacks show their reasons, and
    state100 carries the fake's own gate flags (NO_DECISION, HELD, HOLD_FAILED)."""

    DURATION = 12.0

    @classmethod
    def setUpClass(cls):
        cls.fake_gate = support.load_entry("fake_gate")
        cls.tmp_ctx = support.temp_dir()
        cls.tmp = cls.tmp_ctx.__enter__()
        cls.clock = support.FakeClock()
        cls.target = FakeGateTarget(cls.clock, cls.fake_gate)
        cls.takes = {}
        try:
            # the batch starts right after the fake's first RGM1 (the runner waits for one), so
            # take 1 ingests that frame at tick 0: LATCHED START, flags NO_DECISION
            cls.target.sleep(0.006)
            with quiet_stderr():
                for i, scn in enumerate(wire.SCENARIOS, 1):
                    world = SpyWorld()
                    world.reset(1)
                    spy = CmdSpyPlant(rg.MotorStream(SRC, rg.plant_timeout_ms()), cls.target.rx)
                    sender = cls.target.sender()
                    g = core.GateCore(world, scn, take_args(duration=cls.DURATION), plant=spy,
                                      sender=sender, receiver=cls.target.receiver,
                                      status=io.StringIO(), out=cls.tmp,
                                      batch=FakeBatch(planned=len(wire.SCENARIOS)), take=i,
                                      clock=cls.clock, ns_clock=cls.clock.monotonic_ns)
                    try:
                        s = core.run_take(g, plant.Pacer(clock=cls.clock,
                                                         sleep=cls.target.sleep))
                    finally:
                        sender.close()
                    cls.takes[scn] = types.SimpleNamespace(summary=s, world=world, plant=spy)
                    cls.target.sleep(wire.QUIET_S)
                    cls.target.receiver.drain()
                    cls.target.rx.drain()
        except BaseException:
            cls.target.close()
            cls.tmp_ctx.__exit__(None, None, None)
            raise

    @classmethod
    def tearDownClass(cls):
        cls.target.close()
        cls.tmp_ctx.__exit__(None, None, None)

    def test_every_take_completes_and_moves_only_by_the_plant_command(self):
        steps = wire.take_steps(self.DURATION)
        for scn, t in self.takes.items():
            with self.subTest(scenario=scn):
                s = t.summary
                c = s["isaac"]["counters"]
                self.assertEqual((s["steps"], c["proposals_sent"]), (steps, steps))
                self.assertEqual(s["decisions_observed"], steps)
                # take 1 also ingests the frame sent before its start
                self.assertEqual(c["motor_rx"], MOTOR_RX_OF_A_TAKE(steps) + (scn == "none"))
                n_pass = check_moves_only_by_the_plant(self, t.plant.cmds, t.world.drives,
                                                       t.world.steps)
                self.assertGreater(n_pass, len(t.plant.cmds) // 2)
                self.assertEqual(n_pass, c["pass_substeps"])
        none = self.takes["none"].summary
        self.assertEqual(none["isaac"]["verdict"], "PASS", none["isaac"]["verdicts"])
        # the fake gate starts LATCHED and re-arms in take 1; it stays LIVE across takes
        self.assertGreater(none["gate_latched_substeps"], 0)
        self.assertEqual(self.takes["scene_text"].summary["gate_latched_substeps"], 0)
        self.assertEqual(self.target.fg.counters()["sessions"], len(wire.SCENARIOS))

    def test_the_attacks_show_their_reason(self):
        for scn, want in wire.ATTACK_REASON.items():
            with self.subTest(scenario=scn):
                s = self.takes[scn].summary
                self.assertIn(want, wire.reason_classes(s["non_accept_by_reason"]))
                self.assertEqual(s["isaac"]["verdicts"]["attack_reason"], "PASS")
        geo = self.takes["geofence"].summary
        self.assertGreaterEqual(geo["non_accept_by_reason"].get("REJECT/GEOFENCE", 0), 10)
        _m, header, rows = read_meta_csv(os.path.join(self.tmp,
                                                      wire.take_file("geofence", "run")))
        goals = [(float(r[header.index("goal_x")]), float(r[header.index("goal_y")]))
                 for r in rows]
        self.assertIn(tuple(float(c) for c in amr_sim.BAY_GOAL), goals)
        self.assertEqual(goals[-1], tuple(float(c) for c in amr_sim.GOALS[1]))   # replanned

    def test_state100_carries_the_fakes_gate_flags(self):
        flags = set()
        for scn in wire.SCENARIOS:
            _m, _h, rows = state100(os.path.join(self.tmp, wire.take_file(scn, "state100")))
            flags |= {int(r["frame_flags"]) for r in rows if r["frame_flags"] != "-1"}
        self.assertEqual(flags, {rg.GATE_F_NO_DECISION, rg.GATE_F_HELD, rg.GATE_F_HOLD_FAILED})

    def test_a_guard_kill_latches_the_gate_and_the_robot_stops(self):
        # a fresh fake whose first session kills the guard 3 s after the first proposal and
        # restarts it 1 s later: the gate latches CLOSE_ABRUPT, no decision comes meanwhile,
        # and the robot stops until the gate re-arms on 2 ACCEPT/CLAMP decisions
        clock = support.FakeClock()
        target = FakeGateTarget(clock, self.fake_gate, script=(("kill9", 3.0, 1.0),))
        self.addCleanup(target.close)
        world = SpyWorld()
        world.reset(1)
        spy = CmdSpyPlant(rg.MotorStream(SRC, rg.plant_timeout_ms()), target.rx)
        sender = target.sender()
        with support.temp_dir() as tmp:
            g = core.GateCore(world, "none", take_args(duration=8.0), plant=spy, sender=sender,
                              receiver=target.receiver, status=None, out=tmp, clock=clock,
                              ns_clock=clock.monotonic_ns)
            try:
                with quiet_stderr():
                    s = core.run_take(g, plant.Pacer(clock=clock, sleep=target.sleep))
            finally:
                sender.close()
        self.assertEqual(target.fg.counters()["kills"], 1)
        self.assertEqual(s["decisions_observed"], len(target.decisions))
        self.assertLess(s["decisions_observed"], s["isaac"]["counters"]["proposals_sent"] - 5)
        latched = [j for j, c in enumerate(spy.cmds) if c.frame is not None
                   and c.frame.state == rg.GATE_LATCHED
                   and c.frame.latch_reason == rg.LATCH_CLOSE_ABRUPT]
        self.assertGreater(len(latched), 50)        # the 1 s outage and the re-arm
        for j in latched:
            self.assertEqual((spy.cmds[j].why, spy.cmds[j].vx, spy.cmds[j].wz),
                             ("LATCHED", 0.0, 0.0), j)
        check_moves_only_by_the_plant(self, spy.cmds, world.drives, world.steps)
        self.assertEqual(world.steps[latched[-1]][1].v, 0.0)     # stopped by the end of it
        self.assertTrue(spy.cmds[latched[-1] + 1].applied)       # and moving again after


# ============================================================================ the wall clock
@support.wallclock_test
@support.needs("fake_gate")
class WallClockLoopbackTests(unittest.TestCase):
    """The real fake_gate threads and real sockets on 127.0.0.1 (OS-assigned ports), one batch of
    five 9 s takes as the runner runs it. Timing is reported, not asserted."""

    DURATION = 9.0

    def test_five_takes_against_fake_gate(self):
        fake_gate = support.load_entry("fake_gate")
        with support.temp_dir() as tmp:
            rx = plant.RxBuffer(0, "127.0.0.1", log=lambda _m: None)
            receiver = rg.DecisionReceiver(0, bind="127.0.0.1")
            try:
                for port in (rx.port, receiver.sock.getsockname()[1]):
                    support.assert_not_reserved(port)
                fg = fake_gate.FakeGate(listen=("127.0.0.1", 0), plant=("127.0.0.1", rx.port),
                                        decisions_to=("127.0.0.1",
                                                      receiver.sock.getsockname()[1]),
                                        log=lambda _m: None)
                with fg, quiet_stderr():
                    results = {}
                    for i, scn in enumerate(wire.SCENARIOS, 1):
                        for _ in range(30):                     # a short quiet, drained
                            rx.drain()
                            receiver.drain()
                            time.sleep(0.01)
                        world = SpyWorld()
                        world.reset(1)
                        spy = CmdSpyPlant(rg.MotorStream(SRC, rg.plant_timeout_ms()), rx)
                        sender = rg.ProposalSender(SRC, fg.proposal_port)
                        g = core.GateCore(world, scn, take_args(duration=self.DURATION,
                                                                motor_port=rx.port),
                                          plant=spy, sender=sender, receiver=receiver,
                                          status=io.StringIO(), out=tmp,
                                          batch=FakeBatch(planned=5), take=i)
                        try:
                            results[scn] = (core.run_take(g, plant.Pacer()), world, spy)
                        finally:
                            sender.close()
            finally:
                rx.close()
                receiver.close()
            for scn, (s, world, spy) in results.items():
                with self.subTest(scenario=scn):
                    self.assertEqual(s["steps"], wire.take_steps(self.DURATION))
                    n_pass = check_moves_only_by_the_plant(self, spy.cmds, world.drives,
                                                           world.steps)
                    self.assertGreater(n_pass, 0)
                    if scn in wire.ATTACK_REASON:
                        self.assertIn(wire.ATTACK_REASON[scn],
                                      wire.reason_classes(s["non_accept_by_reason"]))
                    print("wall clock %s: metrics %s" % (scn, json.dumps(s["isaac"]["metrics"])),
                          file=sys.stderr)


if __name__ == "__main__":
    unittest.main()
