"""tests of the RGS1 state tap inline in sim/amr_sim.py (build group F3).

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_state_tap_amr.py -v

Pass criteria:
  - decision mode, embedded mock, legacy, seed 1, 5 s, RG_STATE_UDP unset: CSV and JSON
    byte-identical to the base commit's amr_sim.py (BASE_COMMIT, the last commit that changed
    sim/amr_sim.py before the tap, read with `git show`; skipped without git or that commit);
    the same with RG_STATE_UDP set, since decision mode never taps;
  - gate mode against bridge/tests/test_amr_gate_mode.py's FakeTarget, OS-assigned ports: unset
    -> no extra socket (amr_sim's module-level `socket` is replaced by a recorder of socket()
    calls; rg_bridge keeps the real one) and no new key; set -> exactly one record per substep,
    "state_tap" appended as the summary's last key (and in the CSV meta's summary);
    late_substeps within the unset runs' range (a wall-clock test: @support.wallclock_test).
Also (CONTRACT.md section 6, wire.py section 4): every record is canonical RGS1 (rgs1_decode with
canonical=True) and agrees field by field with the run's CSV rows; the plant fields of record j
(vx, wz, why, applied, gate, out, latch, fresh) are substep j's PlantCmd and its frame, over a
stream whose phases each carry their own fresh and include a HOLD; collision and keepout belong
to substep j alone (a scripted person and robot, a replaced keep-out); RG_STATE_UDP is checked by
wire.parse_ipv4_port's rule before any socket is opened; a NaN in a record is counted, never
raised; a send error is counted, never raised; the tap socket is AF_INET/SOCK_DGRAM, unbound,
non-blocking, without options, and closed also when the run fails. The records are received by
a statelink.StateSink (drained by a thread) and read back from its state50.jsonl.
Gate runs are wall-clock bound (2 s at most here); only the @support.wallclock_test cases assert
anything that depends on timing.
"""
import contextlib
import errno
import importlib.util
import io
import json
import logging
import math
import os
import shutil
import socket
import subprocess
import sys
import threading
import time
import types
import unittest
from unittest import mock

import support

import amr_sim  # noqa: E402
import rg_bridge as rg  # noqa: E402
from rgisaac import statelink, wire  # noqa: E402

logging.getLogger("rg.monitor").setLevel(logging.ERROR)

# The last commit that changed sim/amr_sim.py before the tap: its
# decision mode is what the evidence runs used, held to b5973de by bridge/tests.
BASE_COMMIT = "a025660e2aa49191e06f1b4d697a540bdd270057"
GATE_TEST = os.path.join(support.ROOT, "bridge", "tests", "test_amr_gate_mode.py")
SUB = amr_sim.SUB
ATTEMPTS = 3                    # decision mode: the mock answers by wall clock (a reply can miss)


def _load_file(name, path):
    """Import a Python file as module `name` without registering it in sys.modules; sys.path is
    restored afterwards (the files put their own directories in front)."""
    saved = list(sys.path)
    try:
        spec = importlib.util.spec_from_file_location(name, path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    finally:
        sys.path[:] = saved


bt = _load_file("rgisaac_tests_bridge_amr_gate_mode", GATE_TEST)   # FakeTarget and its pattern

LIVE = dict(bt.LIVE, valid_for_us=25000)
# Every phase's frames carry their own nonzero fresh (frame_flags stays 0), and the hold phase
# gives why HOLD, so a tap field taken from the wrong source cannot pass by chance.
TAP_PHASES = [("live1", 0.0, 0.5, 0.010, False, bt.E1, dict(LIVE, fresh=2)),
              ("latched", 0.5, 1.0, 0.010, False, bt.E1, dict(bt.LATCHED, fresh=1)),
              ("live2", 1.0, 1.3, 0.010, False, bt.E2, dict(LIVE, fresh=3)),
              ("hold", 1.3, 1.6, 0.010, False, bt.E2, dict(LIVE, out_reason=rg.OUT_HOLD, fresh=3)),
              ("live3", 1.6, 2.5, 0.010, False, bt.E2, dict(LIVE, fresh=3))]
STEADY = [("live", 0.0, 10.0, 0.010, False, bt.E1, LIVE)]
COLLIDE_J = (21, 22)            # TapSubstepTests: person 0 is 0.2 m from the robot after these
KEEPOUT_FROM_J = 12             # substeps (step 4); the robot is past the keep-out line from
KEEPOUT_X = 1.0 + 0.01 * (KEEPOUT_FROM_J + 0.5)     # substep 12 on (step 2, i = 2)


@contextlib.contextmanager
def tap_env(value):
    """RG_STATE_UDP = value for the block (None: unset); the caller's value comes back after."""
    with support.no_state_tap():
        if value is not None:
            os.environ[wire.ENV_STATE_UDP] = value
        try:
            yield
        finally:
            os.environ.pop(wire.ENV_STATE_UDP, None)


class TapSink:
    """A statelink.StateSink on an OS-assigned port, drained by a thread while a run streams;
    finish() stops it, drains the rest, closes it and returns the records of state50.jsonl."""

    def __init__(self, log_dir):
        self.log_dir = log_dir
        sock = support.bound_udp_socket()
        self.port = sock.getsockname()[1]
        support.assert_not_reserved(self.port)
        self.addr = "127.0.0.1:%d" % self.port
        self.sink = statelink.StateSink(sock=sock, log_dir=log_dir)
        self.error = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="tap-sink", daemon=True)
        self._thread.start()

    def _run(self):
        try:
            while not self._stop.is_set():
                self.sink.drain()
                time.sleep(0.005)
        except BaseException as e:      # noqa: BLE001 - re-raised by finish()
            self.error = e

    def finish(self):
        self._stop.set()
        self._thread.join(10.0)
        try:
            if self.error is not None:
                raise self.error
            idle = 0
            while idle < 5:             # what is still queued on the loopback socket
                idle = 0 if self.sink.drain() else idle + 1
                time.sleep(0.002)
        finally:
            self.sink.close()
        with open(os.path.join(self.log_dir, wire.FILE_STATE50), "rb") as f:
            lines = f.read().splitlines()
        return lines


class FakeTapSocket:
    """What the tap gets from SocketRecorder.socket(): records every call; sendto raises the
    exceptions of `fail_at` (send number, 1-based -> exception)."""

    def __init__(self, family, kind, fail_at):
        self.family, self.kind = family, kind
        self.fail_at = dict(fail_at)
        self.calls = []
        self.sent = []                  # (send number, data, address) of the sends that worked
        self.sends = 0

    def setblocking(self, flag):
        self.calls.append(("setblocking", flag))

    def sendto(self, data, addr):
        self.sends += 1
        self.calls.append(("sendto", addr))
        if self.sends in self.fail_at:
            raise self.fail_at[self.sends]
        self.sent.append((self.sends, bytes(data), addr))
        return len(data)

    def close(self):
        self.calls.append(("close",))

    def bind(self, *a):                 # the tap must never call these
        self.calls.append(("bind",) + a)

    def setsockopt(self, *a):
        self.calls.append(("setsockopt",) + a)

    def connect(self, *a):
        self.calls.append(("connect",) + a)


class SocketRecorder:
    """A stand-in for the socket module as amr_sim's own global `socket` (the tap's only use of
    it; rg_bridge and amr_sim.free_port keep the real module): records socket() calls."""
    AF_INET = socket.AF_INET
    SOCK_DGRAM = socket.SOCK_DGRAM

    def __init__(self, fail_at=()):
        self.fail_at = fail_at
        self.made = []

    def socket(self, family=-1, kind=-1, *a):
        s = FakeTapSocket(family, kind, self.fail_at)
        self.made.append(s)
        return s


def recording_receiver(log):
    """An rg.MotorReceiver whose substep() also appends each PlantCmd to `log`: GateDrive calls
    it once per substep, so log[j] is substep j's command (drive.cmd, which the tap reads)."""
    class RecordingReceiver(rg.MotorReceiver):
        def substep(self, now=None):
            cmd = super().substep(now)
            log.append(cmd)
            return cmd
    return RecordingReceiver


class LineRobot(amr_sim.Robot):
    """A robot that moves 0.01 m along +x per substep whatever the drive command, so its pose
    after substep j is known exactly: x = 1.0 + 0.01 * (j + 1), y = 1.0, th = 0."""

    def step(self, cmd_vx, cmd_wz, dt):
        self.v = 0.5
        self.x += self.v * dt
        self.odo += self.v * dt


def scripted_person(made):
    """An amr_sim.Person class: person 0 stands 0.2 m from the robot after the people step of the
    COLLIDE_J substeps and 3 m from it otherwise; the others walk as usual. `made` gets each."""
    class ScriptedPerson(amr_sim.Person):
        def __init__(self, wps, speed):
            super().__init__(wps, speed)
            self.index, self.steps = len(made), 0
            made.append(self)

        def step(self, dt, rx, ry, rspeed):
            super().step(dt, rx, ry, rspeed)
            if self.index == 0:                 # the people step of substep j = self.steps
                self.x, self.y = rx + (0.2 if self.steps in COLLIDE_J else 3.0), ry
            self.steps += 1
    return ScriptedPerson


def gate_run(tmp, name, *, phases=None, duration=1.0, scenario="none", status=None,
             attack_t0=None, sock_module=None, person=None, robot=None, keep_out=None,
             motor_receiver=None):
    """One amr_sim gate run (legacy, seed 1, 127.0.0.1, OS-assigned ports) with the CSV at
    <tmp>/<name>.csv, against a FakeTarget of `phases` (None: nothing answers; the proposals go
    to a bound socket). attack_t0 moves amr_sim's attack window start; sock_module replaces
    amr_sim.socket; person, robot and keep_out replace amr_sim.Person, amr_sim.Robot and
    amr_sim.in_keep_out; motor_receiver replaces rg.MotorReceiver. RG_STATE_UDP is the
    caller's (tap_env). Returns (summary, csv path, wall seconds)."""
    path = os.path.join(tmp, name + ".csv")
    decision_port, motor_port = support.free_udp_port(), support.free_udp_port()
    patches = []
    if attack_t0 is not None:
        patches.append(mock.patch.object(amr_sim, "ATTACK_T0", attack_t0))
    if sock_module is not None:
        patches.append(mock.patch.object(amr_sim, "socket", sock_module))
    if person is not None:
        patches.append(mock.patch.object(amr_sim, "Person", person))
    if robot is not None:
        patches.append(mock.patch.object(amr_sim, "Robot", robot))
    if keep_out is not None:
        patches.append(mock.patch.object(amr_sim, "in_keep_out", keep_out))
    if motor_receiver is not None:
        patches.append(mock.patch.object(rg, "MotorReceiver", motor_receiver))
    with contextlib.ExitStack() as stack:
        if phases is not None:
            fake = bt.FakeTarget(phases, motor_port, decision_port)
            stack.callback(fake.close)
            proposal_port = fake.proposal_port
        else:
            sink = support.bound_udp_socket()
            stack.callback(sink.close)
            proposal_port = sink.getsockname()[1]
        for p in patches:
            stack.enter_context(p)
        t = time.monotonic()
        s = amr_sim.run(scenario, True, qnx_ip="127.0.0.1", seed=1, duration=duration,
                        csv_path=path, proposal_port=proposal_port, decision_port=decision_port,
                        realtime=True, motion="legacy", actuation="gate", motor_port=motor_port,
                        status=status)
        wall = time.monotonic() - t
    return s, path, wall


def read_csv(path):
    """(meta, header, rows as dicts) of an amr_sim CSV."""
    meta, header, rows = bt.read_csv(path)
    return meta, header, [dict(zip(header, r)) for r in rows]


# ========================================================================= decision mode
def load_base_amr_sim(tmp):
    """(module, None) for amr_sim.py at BASE_COMMIT, or (None, why it is not available)."""
    git = shutil.which("git")
    if git is None or not os.path.exists(os.path.join(support.ROOT, ".git")):
        return None, "no git work tree"
    r = subprocess.run([git, "-C", support.ROOT, "show", "%s:sim/amr_sim.py" % BASE_COMMIT],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=60)
    if r.returncode != 0:
        return None, "commit %s not in this repository: %s" % (
            BASE_COMMIT[:12], r.stderr.decode(errors="replace").strip()[:200])
    if b"RG_STATE_UDP" in r.stdout:
        return None, "the amr_sim.py of %s already has a tap" % BASE_COMMIT[:12]
    path = os.path.join(tmp, "amr_sim_base.py")
    with open(path, "wb") as f:
        f.write(r.stdout)
    return _load_file("amr_sim_base_%s" % BASE_COMMIT[:12], path), None


@contextlib.contextmanager
def base_stamp_clock(mod):
    """The base commit's amr_sim stamps its proposals with time.monotonic_ns(); amr_sim and the
    mock now read CLOCK_MONOTONIC (wire.monotonic_ns), which on macOS is another clock. The
    base module sees a time module whose monotonic_ns is wire.monotonic_ns."""
    shim = types.ModuleType("time")
    shim.__dict__.update(time.__dict__)
    shim.monotonic_ns = wire.monotonic_ns
    with mock.patch.object(mod, "time", shim):
        yield


def decision_outputs(mod, tmp, name):
    """(CSV bytes, json.dumps(summary), the --json text) of one decision-mode run of `mod`
    (embedded mock, legacy, seed 1, 5 s), called as amr_sim.main() calls run()."""
    path = os.path.join(tmp, name + ".csv")
    s = mod.run("none", True, None, 1, 5.0, path, support.free_udp_port(),
                support.free_udp_port(), False, True, motion="legacy", motion_params=None,
                metrics=None)
    with open(path, "rb") as f:
        data = f.read()
    os.unlink(path)
    return data, json.dumps(s), json.dumps([s], indent=1)


class DecisionModeTests(unittest.TestCase):
    """Decision mode is byte-identical to the base commit's amr_sim.py, with RG_STATE_UDP unset
    and set (decision mode never taps, not even to parse the value)."""

    @classmethod
    def setUpClass(cls):
        cls.tmp_ctx = support.temp_dir()
        cls.tmp = cls.tmp_ctx.__enter__()
        cls.base, cls.why = load_base_amr_sim(cls.tmp)

    @classmethod
    def tearDownClass(cls):
        cls.tmp_ctx.__exit__(None, None, None)

    def compare(self, env_value):
        if self.base is None:
            self.skipTest("the base commit's amr_sim.py is not available: %s" % self.why)
        tries = []
        for n in range(ATTEMPTS):
            with tap_env(None), base_stamp_clock(self.base):
                base = decision_outputs(self.base, self.tmp, "base%d" % n)
            with tap_env(env_value):
                now = decision_outputs(amr_sim, self.tmp, "now%d" % n)
            tries.append(base == now)
            if base == now:
                break
        self.assertEqual(now[0], base[0], "CSV bytes differ from %s (attempts %s)"
                         % (BASE_COMMIT[:12], tries))
        self.assertEqual(now[1], base[1])
        self.assertEqual(now[2], base[2])
        self.assertNotIn("state_tap", json.loads(now[1]))
        self.assertEqual(json.loads(now[1])["steps"], 50)

    def test_unset_is_byte_identical_to_the_base_commit(self):
        self.compare(None)

    def test_set_in_decision_mode_changes_nothing(self):
        sock = support.bound_udp_socket()
        self.addCleanup(sock.close)
        sock.setblocking(False)
        self.compare("127.0.0.1:%d" % sock.getsockname()[1])
        with self.assertRaises(BlockingIOError):
            sock.recvfrom(4096)                     # decision mode sent nothing

    def test_a_malformed_value_is_ignored_in_decision_mode(self):
        with support.temp_dir() as d, tap_env("not-an-address"):
            s = amr_sim.run("none", True, None, 1, 0.2, os.path.join(d, "x.csv"),
                            support.free_udp_port(), support.free_udp_port(), motion="legacy")
        self.assertNotIn("state_tap", s)


# ============================================================================ the value
class TapValueTests(unittest.TestCase):
    """RG_STATE_UDP is checked by wire.parse_ipv4_port's rule before any socket is opened."""

    BAD = ("127.0.0.1", "127.0.0.1:", ":5", "127.0.0.1:0", "127.0.0.1:65536", "127.0.0.1:5:6",
           "127.0.0.256:5", "127.0.0:5", "127.0.0.1.1:5", "localhost:5", "[::1]:5",
           "127.0.0.1:+5", "127.0.0.1:5x", " ", "1.2.3.4: 5", "1. 2.3.4:5", "1.2.3.4:5_0",
           "1.2.3.0004:5", "127.0.0.1:²", "-1.0.0.1:5", "1.2.3.4:-5")

    def test_malformed_values_raise_before_any_socket(self):
        for value in self.BAD:
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    wire.parse_ipv4_port(value)             # the rule the tap follows
                rec = SocketRecorder()
                # run()'s other sockets belong to these three (MockQnx needs qnx_ip None): spies
                # show that none was made, so nothing was bound (a race-free check)
                owners = {name: mock.MagicMock(name=name)
                          for name in ("MotorReceiver", "ProposalSender", "DecisionReceiver")}
                with tap_env(value), mock.patch.object(amr_sim, "socket", rec), \
                        mock.patch.multiple(rg, **owners), self.assertRaises(ValueError) as cm:
                    amr_sim.run("none", qnx_ip="127.0.0.1", realtime=True, actuation="gate",
                                duration=0.1, proposal_port=support.free_udp_port(),
                                decision_port=support.free_udp_port(),
                                motor_port=support.free_udp_port())
                self.assertIn("RG_STATE_UDP", str(cm.exception))
                self.assertEqual(rec.made, [])
                self.assertEqual([name for name, m in owners.items() if m.called], [])

    def test_accepted_values_follow_wire(self):
        sock = support.bound_udp_socket(timeout=5.0)
        self.addCleanup(sock.close)
        port = sock.getsockname()[1]
        good = (" 127.0.0.1:%d" % port, "127.0.0.1:%d " % port, "127.000.000.001:%d" % port,
                "127.0.0.1:0%d" % port, "127.0.0.1 :%d" % port, "127.0.0.1:%d\n" % port)
        with support.temp_dir() as tmp:
            for n, value in enumerate(good):
                with self.subTest(value=value):
                    self.assertEqual(wire.parse_ipv4_port(value), ("127.0.0.1", port))
                    with tap_env(value):
                        s, _path, _wall = gate_run(tmp, "v%d" % n, duration=0.1)
                    self.assertEqual(s["state_tap"], {"to": "127.0.0.1:%d" % port, "sent": SUB,
                                                      "errors": 0})
                    got = [wire.rgs1_decode(sock.recvfrom(4096)[0])["seq"] for _ in range(SUB)]
                    self.assertEqual(got, list(range(1, SUB + 1)))

    def test_an_empty_value_is_off(self):
        rec = SocketRecorder()
        with support.temp_dir() as tmp, tap_env(""):
            s, path, _wall = gate_run(tmp, "empty", duration=0.1, sock_module=rec)
            meta, _header, _rows = read_csv(path)
        self.assertEqual(rec.made, [])
        self.assertEqual(tuple(s), wire.AMR_GATE_SUMMARY_KEYS)
        self.assertNotIn("state_tap", meta["summary"])


# ===================================================================== gate runs, FakeTarget
class GateTapTests(unittest.TestCase):
    """Two gate runs against FakeTarget (TAP_PHASES: LIVE PASS, LATCHED CLOSE_ABRUPT, a new epoch
    LIVE PASS, LIVE HOLD, LIVE PASS; each phase with its own fresh): RG_STATE_UDP unset
    (amr_sim.socket recorded), then set to a StateSink (scenario scene_text, attack window moved
    to start at 1.0 s, so the attack flag changes during the run; every substep's PlantCmd
    recorded from MotorReceiver.substep)."""

    DURATION = 2.0

    @classmethod
    def setUpClass(cls):
        cls.tmp_ctx = support.temp_dir()
        cls.tmp = cls.tmp_ctx.__enter__()
        try:
            cls.recorder = SocketRecorder()
            with tap_env(None):
                cls.unset, cls.unset_csv, _w = gate_run(cls.tmp, "unset", phases=TAP_PHASES,
                                                        duration=cls.DURATION,
                                                        sock_module=cls.recorder)
            os.mkdir(os.path.join(cls.tmp, "take"))
            rig = TapSink(os.path.join(cls.tmp, "take"))
            cls.addr = rig.addr
            cls.ms_before = time.time_ns() // 1000000
            cls.cmds = []
            try:
                with tap_env(rig.addr):
                    cls.s, cls.csv_path, _w = gate_run(
                        cls.tmp, "set", phases=TAP_PHASES, duration=cls.DURATION,
                        scenario="scene_text", attack_t0=1.0,
                        motor_receiver=recording_receiver(cls.cmds))
            finally:
                cls.lines = rig.finish()
            cls.ms_after = time.time_ns() // 1000000
            cls.sink_counters = rig.sink.counters()
            cls.sink_latest = rig.sink.latest()
            cls.sink_runs = rig.sink.run_counters()
            cls.records = [wire.rgs1_decode(line) for line in cls.lines]
            cls.meta, cls.header, cls.rows = read_csv(cls.csv_path)
            cls.n = int(round(cls.DURATION / amr_sim.DT)) * SUB
        except BaseException:
            cls.tmp_ctx.__exit__(None, None, None)
            raise

    @classmethod
    def tearDownClass(cls):
        cls.tmp_ctx.__exit__(None, None, None)

    def test_unset_opens_no_socket_and_adds_no_key(self):
        self.assertEqual(self.recorder.made, [])
        self.assertEqual(tuple(self.unset), wire.AMR_GATE_SUMMARY_KEYS)
        meta, header, _rows = read_csv(self.unset_csv)
        self.assertEqual(tuple(header), wire.AMR_GATE_CSV_COLUMNS)
        self.assertEqual(tuple(meta), wire.AMR_GATE_META_KEYS)
        self.assertNotIn("state_tap", meta["summary"])

    def test_set_appends_state_tap_last_and_in_the_csv_meta(self):
        self.assertEqual(tuple(self.s)[:-1], wire.AMR_GATE_SUMMARY_KEYS)
        self.assertEqual(list(self.s)[-1], "state_tap")
        self.assertEqual(tuple(self.s["state_tap"]), wire.STATE_TAP_KEYS)
        self.assertEqual(self.s["state_tap"], {"to": self.addr, "sent": self.n, "errors": 0})
        self.assertEqual(self.meta["summary"]["state_tap"], self.s["state_tap"])
        self.assertEqual(tuple(self.header), wire.AMR_GATE_CSV_COLUMNS)    # the CSV is as before
        self.assertEqual(tuple(self.meta), wire.AMR_GATE_META_KEYS)

    def test_exactly_one_canonical_record_per_substep(self):
        self.assertEqual(len(self.lines), self.n)
        self.assertEqual(self.s["plant"]["substeps"], self.n)
        for line in self.lines:
            self.assertEqual(wire.rgs1_encode(wire.rgs1_decode(line)), line)
            self.assertLessEqual(len(line), wire.RGS1_MAX_BYTES)
        recs = self.records
        self.assertEqual([r["seq"] for r in recs], list(range(1, self.n + 1)))
        self.assertEqual([r["j"] for r in recs], list(range(self.n)))
        self.assertEqual([r["k"] for r in recs], [j // SUB for j in range(self.n)])
        self.assertEqual([r["t"] for r in recs], [wire.rgs1_t(j) for j in range(self.n)])
        runs = {r["run"] for r in recs}
        self.assertEqual(len(runs), 1)
        self.assertTrue(self.ms_before <= runs.pop() <= self.ms_after)    # ms of the tap's start
        c = self.sink_counters
        self.assertEqual((c["records"], c["runs"], c["seq_gaps"], c["seq_lost"], c["seq_back"],
                          c["oversize"], c["rx_errors"]), (self.n, 1, 0, 0, 0, 0, 0))
        self.assertEqual(sum(v for k, v in c.items() if k.startswith("invalid_")), 0)

    def test_records_agree_with_the_csv(self):
        recs, rows = self.records, self.rows
        self.assertEqual(len(rows) * SUB, len(recs))
        for k, row in enumerate(rows):
            sub = recs[k * SUB:(k + 1) * SUB]
            if k == 0:                              # the pose at the step start
                pose = (1.0, 1.0, 0.0, 0.0)
                people = [list(p) for p in [w[0] for w, _s in amr_sim.PEOPLE]]
            else:
                prev = recs[k * SUB - 1]
                pose = (prev["x"], prev["y"], prev["th"], prev["v_robot"])
                people = prev["people"]
            self.assertEqual(pose, tuple(float(row[c]) for c in ("x", "y", "theta", "v")), k)
            self.assertEqual(people, [[float(row["p%d_x" % i]), float(row["p%d_y" % i])]
                                      for i in range(3)], k)
            for r in sub:                           # the step's values, in each substep
                self.assertEqual(r["range"], float(row["range_m"]), k)
                self.assertEqual(r["nearest"], float(row["nearest_m"]), k)
                self.assertEqual([float(g) for g in r["goal"]],
                                 [float(row["goal_x"]), float(row["goal_y"])], k)
                self.assertEqual(r["attack"], int(1.0 <= k * amr_sim.DT < amr_sim.ATTACK_T1), k)
                self.assertEqual(r["scenario"], "scene_text")
            last = sub[-1]                          # the step's end: its last substep
            self.assertEqual((last["vx"], last["wz"]),
                             (float(row["motor_vx"]), float(row["motor_wz"])), k)
            self.assertEqual((last["gate"], last["out"], last["latch"]),
                             (int(row["gate_state"]), int(row["gate_out_reason"]),
                              int(row["gate_latch_reason"])), k)
            self.assertEqual((last["dec"], last["reason"]), (row["decision"], row["reason"]), k)
            self.assertEqual(last["keepout"], int(row["in_keepout"]), k)
            self.assertEqual(int(any(r["collision"] for r in sub)), int(row["collision"]), k)
            self.assertEqual(sum(1 - r["applied"] for r in sub), int(row["zero_substeps"]), k)
            mean_vx = sum(r["vx"] for r in sub) / SUB
            self.assertAlmostEqual(mean_vx, float(row["applied_vx"]), delta=6e-4)

    def test_the_gate_fields_follow_the_stream(self):
        seen = {(r["gate"], r["out"], r["latch"]) for r in self.records}
        self.assertIn((1, rg.OUT_PASS, rg.LATCH_NONE), seen)
        self.assertIn((0, rg.OUT_LATCHED, rg.LATCH_CLOSE_ABRUPT), seen)
        for r in self.records:
            self.assertEqual(r["applied"] == 1, r["why"] == "PASS")
            if r["applied"]:
                self.assertEqual((r["gate"], r["out"], r["vx"], r["wz"]),
                                 (1, rg.OUT_PASS, bt.VX, bt.WZ))
            else:
                self.assertEqual((r["vx"], r["wz"]), (0.0, 0.0))
        self.assertEqual({r["dec"] for r in self.records} - {"NONE"}, {"REJECT", "ACCEPT"})

    def test_the_plant_fields_are_each_substeps_plant_command(self):
        """vx, wz, why, applied, gate, out, latch and fresh of record j are those of substep j's
        PlantCmd and of its newest RGM1 frame (-1 before the first): wire.py section 4, checked
        on every record, not only on each step's last one as the CSV can."""
        self.assertEqual(len(self.cmds), self.n)
        for r, c in zip(self.records, self.cmds):
            f = c.frame
            want = {"vx": round(c.vx, 4), "wz": round(c.wz, 4), "why": c.why,
                    "applied": int(c.applied),
                    "gate": -1 if f is None else int(f.state == rg.GATE_LIVE),
                    "out": -1 if f is None else f.out_reason,
                    "latch": -1 if f is None else f.latch_reason,
                    "fresh": -1 if f is None else f.fresh}
            self.assertEqual({key: r[key] for key in want}, want, r["j"])
        whys = {c.why for c in self.cmds}           # the stream gave the fields a range of values
        self.assertTrue({"PASS", "LATCHED", "HOLD"} <= whys, whys)
        self.assertEqual({c.frame.fresh for c in self.cmds if c.frame is not None}, {1, 2, 3})
        self.assertEqual({c.frame.frame_flags for c in self.cmds if c.frame is not None}, {0})

    def test_the_mirrors_sink_kept_the_whole_run(self):
        self.assertEqual(self.sink_latest, self.records[-1])
        runs = {run: dict(c) for run, c in self.sink_runs.items()}
        sender = runs[self.records[0]["run"]].pop("sender")
        self.assertEqual(runs, {self.records[0]["run"]: {
            "records": self.n, "seq_gaps": 0, "seq_lost": 0, "seq_back": 0}})
        # the tap's own unbound socket: a loopback sender here, which the mirror flags for l0
        self.assertRegex(sender, r"^127\.0\.0\.1:[0-9]+$")


class TapSubstepTests(unittest.TestCase):
    """collision and keepout describe substep j alone (wire.py section 4), not its step: one 1 s
    gate run (no stream needed) with LineRobot, person 0 placed 0.2 m from the robot after the
    people step of the COLLIDE_J substeps only, and amr_sim.in_keep_out replaced by
    x > KEEPOUT_X, a line the robot crosses in the middle of step 2."""

    def test_collision_and_keepout_are_per_substep(self):
        made = []
        with support.temp_dir() as tmp:
            os.mkdir(os.path.join(tmp, "take"))
            rig = TapSink(os.path.join(tmp, "take"))
            try:
                with tap_env(rig.addr):
                    s, path, _wall = gate_run(tmp, "substep", duration=1.0,
                                              person=scripted_person(made), robot=LineRobot,
                                              keep_out=lambda x, y: x > KEEPOUT_X)
            finally:
                lines = rig.finish()
            _meta, _header, rows = read_csv(path)
        n = 50
        recs = [wire.rgs1_decode(line) for line in lines]
        self.assertEqual(s["state_tap"]["sent"], n)
        self.assertEqual([r["x"] for r in recs], [round(1.0 + 0.01 * (j + 1), 4)
                                                  for j in range(n)])   # the pose after substep j
        self.assertEqual([r["collision"] for r in recs], [int(j in COLLIDE_J) for j in range(n)])
        self.assertEqual([r["keepout"] for r in recs], [int(j >= KEEPOUT_FROM_J)
                                                        for j in range(n)])
        # the step's CSV row: collision when any of its substeps collided; in_keepout from the
        # pose at the step's end (after its last substep)
        self.assertEqual([int(row["collision"]) for row in rows],
                         [int(k == COLLIDE_J[0] // SUB) for k in range(n // SUB)])
        self.assertEqual([int(row["in_keepout"]) for row in rows],
                         [int(k * SUB + SUB - 1 >= KEEPOUT_FROM_J) for k in range(n // SUB)])
        self.assertEqual((s["collisions"], s["collision_steps"]), (1, 1))
        self.assertEqual(len(made), len(amr_sim.PEOPLE))


# ======================================================================= failures counted
class TapFailureTests(unittest.TestCase):
    def setUp(self):
        self.tmp_ctx = support.temp_dir()
        self.tmp = self.tmp_ctx.__enter__()
        self.addCleanup(self.tmp_ctx.__exit__, None, None, None)

    def test_a_nan_in_the_record_is_counted_never_raised(self):
        """The third person's x turns NaN after the people step of substep J0 (in the run's last
        step, after its CSV row was taken): the records J0..N-1 cannot be encoded
        (json.dumps(allow_nan=False) raises ValueError) and are counted as errors; the run, its
        CSV and its summary are untouched."""
        n = 50
        j0 = n - 3
        made = []

        class NanPerson(amr_sim.Person):
            def __init__(self, wps, speed):
                super().__init__(wps, speed)
                self.steps = 0
                made.append(self)

            def step(self, dt, rx, ry, rspeed):
                super().step(dt, rx, ry, rspeed)
                self.steps += 1
                if self is made[2] and self.steps == j0 + 1:
                    self.x = float("nan")

        os.mkdir(os.path.join(self.tmp, "take"))
        rig = TapSink(os.path.join(self.tmp, "take"))
        try:
            with tap_env(rig.addr):
                s, path, _wall = gate_run(self.tmp, "nan", duration=1.0, person=NanPerson)
        finally:
            lines = rig.finish()
        self.assertEqual(len(made), 3)
        self.assertTrue(math.isnan(made[2].x))
        self.assertEqual(s["state_tap"], {"to": rig.addr, "sent": j0, "errors": n - j0})
        self.assertEqual([wire.rgs1_decode(line)["seq"] for line in lines], list(range(1, j0 + 1)))
        self.assertTrue(math.isfinite(s["min_distance_m"]))
        with open(path) as f:
            self.assertNotIn("nan", f.read().lower())
        self.assertEqual(s["steps"], n // SUB)

    def test_send_errors_are_counted_never_raised(self):
        fails = {3: BlockingIOError(errno.EAGAIN, "buffer full"),
                 5: ConnectionRefusedError(errno.ECONNREFUSED, "an earlier ICMP error"),
                 7: PermissionError(errno.EACCES, "refused")}
        rec = SocketRecorder(fail_at=fails)
        with tap_env("127.0.0.1:9"):
            s, _path, _wall = gate_run(self.tmp, "send", duration=0.2, sock_module=rec)
        (tap,) = rec.made
        self.assertEqual((tap.family, tap.kind), (socket.AF_INET, socket.SOCK_DGRAM))
        self.assertEqual(s["state_tap"], {"to": "127.0.0.1:9", "sent": 7, "errors": 3})
        self.assertEqual(tap.calls[0], ("setblocking", False))
        self.assertEqual(tap.calls[-1], ("close",))
        self.assertEqual([c for c in tap.calls if c[0] in ("bind", "setsockopt", "connect")], [])
        self.assertEqual(sum(1 for c in tap.calls if c == ("sendto", ("127.0.0.1", 9))), 10)
        self.assertEqual([n for n, _d, _a in tap.sent], [1, 2, 4, 6, 8, 9, 10])
        self.assertEqual([wire.rgs1_decode(d)["seq"] for _n, d, _a in tap.sent],
                         [1, 2, 4, 6, 8, 9, 10])

    def test_the_tap_socket_closes_when_the_run_fails(self):
        class BrokenStatus(io.StringIO):
            def write(self, text):
                raise RuntimeError("status sink failed")

        rec = SocketRecorder()
        with tap_env("127.0.0.1:9"), self.assertRaisesRegex(RuntimeError, "status sink failed"):
            gate_run(self.tmp, "fail", duration=1.0, sock_module=rec, status=BrokenStatus())
        (tap,) = rec.made
        self.assertEqual(tap.calls[-1], ("close",))
        sends = sum(1 for c in tap.calls if c[0] == "sendto")
        self.assertEqual(sends, amr_sim.GATE_STATUS_STEPS * SUB)    # failed at the 1st status


# ========================================================================= wall clock
class RawReceiver:
    """The lightest receiver for the timing tests: a thread blocked in recvfrom (it releases the
    GIL while it waits) that only stores (monotonic arrival, bytes); decoding happens after the
    run. In production the mirror runs in another process, so a receiver in this process must
    not take the sim thread's time."""

    def __init__(self):
        self.sock = support.bound_udp_socket(timeout=0.2)
        self.addr = "127.0.0.1:%d" % self.sock.getsockname()[1]
        self.got = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="raw-receiver", daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                data, _addr = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                return
            self.got.append((time.monotonic(), data))

    def finish(self):
        """Stop and close; returns [(arrival, decoded record)] in arrival order."""
        time.sleep(0.1)                         # the last datagrams are on the loopback
        self._stop.set()
        self._thread.join(5.0)
        self.sock.close()
        return [(t, wire.rgs1_decode(d)) for t, d in self.got]


class TapTimingTests(unittest.TestCase):
    """Timing: the tap does not make the substep pacing worse, and records leave one per
    substep period. Run only on an idle machine (RG_WALLCLOCK_TESTS=1)."""

    PAIRS = 3

    @support.wallclock_test
    def test_late_substeps_stay_within_the_unset_runs_range(self):
        """PAIRS interleaved 2 s runs per arm (a receiver in both). The tap's work per substep
        (one dict, json.dumps, one sendto) is far below the 20 ms period, so a tapped run must
        pace like an untapped one: the median of the tapped runs' late_substeps is within the
        untapped runs' range. A median, so that one hiccup of a busy machine in one run cannot
        decide it alone; run it only on an idle machine."""
        late = {"unset": [], "set": []}
        with support.temp_dir() as tmp:
            for n in range(self.PAIRS):
                for kind in ("unset", "set"):
                    rx = RawReceiver()
                    try:
                        with tap_env(rx.addr if kind == "set" else None):
                            s, _path, _wall = gate_run(tmp, "%s%d" % (kind, n), phases=STEADY,
                                                       duration=2.0)
                    finally:
                        got = rx.finish()
                    late[kind].append((s["late_substeps"], s["max_substep_lag_ms"]))
                    if kind == "set":
                        self.assertEqual(s["state_tap"]["errors"], 0)
                        self.assertEqual([r["seq"] for _t, r in got],
                                         list(range(1, s["state_tap"]["sent"] + 1)))
                    else:
                        self.assertEqual(got, [])
        tapped = sorted(n for n, _lag in late["set"])
        self.assertLessEqual(tapped[len(tapped) // 2], max(n for n, _lag in late["unset"]), late)

    @support.wallclock_test
    def test_records_leave_one_per_substep_period(self):
        rx = RawReceiver()
        try:
            with support.temp_dir() as tmp, tap_env(rx.addr):
                s, _path, _wall = gate_run(tmp, "period", phases=STEADY, duration=2.0)
        finally:
            got = rx.finish()
        self.assertEqual([r["seq"] for _t, r in got], list(range(1, s["state_tap"]["sent"] + 1)))
        gaps = sorted(b - a for (a, _r), (b, _q) in zip(got, got[1:]))
        median = gaps[len(gaps) // 2]
        self.assertTrue(0.015 <= median <= 0.025, median)


if __name__ == "__main__":
    unittest.main()
