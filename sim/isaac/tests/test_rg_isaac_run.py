"""rg_isaac_run.py, the L1 runner (build group L5): its main flow through paths.run_main, the
pre-Kit checks, the Kit branch with fake Isaac modules, and whole batches with --world 2d against
fake_gate on 127.0.0.1 (OS-assigned ports only).

  - BeforeKitTests: usage errors (2) leave nothing behind; a taken --outdir (9) is never touched;
    a port in use (RGM1, decisions, control) exits 9 without a Kit launch and closes the sockets
    already bound; --start-on now binds no --control-port; --json-out and --video rules; a
    foreign amr_sim ahead of ours on sys.path exits 9 before Kit (a fresh interpreter).
  - KitBranchTests: support.FakeKitApp and fake isaacsim modules, scene_isaac and world_isaac
    replaced by fakes (a World2D underneath), the real Recorder with a fake camera: the set-up
    order (physx: setup_simulation(dt=0.01, device="cpu"), enable_fabric(True), play, the
    physics check, then the world), --render-every 0 builds no camera, exits 6 and 9 of the
    set-up, a foreign module (before Kit, and one Kit's start swaps), a GO that came during
    Kit's start is dropped, a stopped timeline is played again before a take (and one that
    cannot be: DONE error), and a whole take with a video FIFO (and one whose ffmpeg goes away:
    exit 1).
  - BatchTests: real sockets and fake_gate.FakeGate threads, takes of 0.2-2.1 s, the quiet before
    each take shortened: --start-on now end to end (files, meta.json, summary list, status lines,
    RGS1 with --state-udp, nothing on stdout); a quiet, then the reset, before each take; serve
    mode over two GO batches (the GO's scenarios, duration and seed rule; ACK and DONE from the
    control port); what queued unread is dropped: a GO and RGM1 from the set-up, a GO of another
    batch from the last take; serve mode goes on after no-decisions and no-rgm1; no-decisions
    outside serve mode (5); abort-lag ends a serve-mode runner (4); a signal during a take or as
    a batch begins (DONE interrupted, 130) and right after a batch (0); a summary list that
    cannot be written (DONE error, 1).
  - WallClockTests (RG_WALLCLOCK_TESTS=1): rg_isaac_run.py and fake_gate.py as processes, the GO
    path with fake_gate's controller role, and the README's --start-on now loopback.
Only exit codes, file structure and counts that do not depend on timing are asserted outside
WallClockTests; the take metrics (and so the verdicts) are not.

Run from the tree root: python3 -m unittest discover -s sim/isaac/tests -p test_rg_isaac_run.py -v
"""
import contextlib
import csv
import io
import json
import logging
import os
import select
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import types
import unittest
from unittest import mock

import support

import rg_bridge as rg  # noqa: E402,F401  (loaded before any sys.modules patch)
from rgisaac import (control, core, paths, plant, recorder, scene_isaac, wire,  # noqa: E402
                     world2d, world_isaac)

run = support.load_entry("rg_isaac_run")
fake_gate = support.load_entry("fake_gate")
SIGNALS = tuple(getattr(signal, n) for n in ("SIGINT", "SIGTERM", "SIGHUP") if hasattr(signal, n))
RES = (64, 48)                  # --res W H of the Kit tests: frames of 48 x 64 x 3 bytes
QUIET = 0.05                    # wire.QUIET_S while a test runs (the runner reads it per take)
FACTS = {"scene": wire.PHYSICS_SCENE_PRIM, "steps_per_second": wire.PHYSICS_STEPS_PER_S,
         "dt": wire.PHYSICS_DT, "device": "cpu", "deactivated_scenes": []}
_MONITOR_LOG_LEVEL = []


def setUpModule():
    # reference_decide (fake_gate's guard) logs every lying certificate at WARNING: expected
    log = logging.getLogger("rg.monitor")
    _MONITOR_LOG_LEVEL.append(log.level)
    log.setLevel(logging.ERROR)


def tearDownModule():
    if _MONITOR_LOG_LEVEL:
        logging.getLogger("rg.monitor").setLevel(_MONITOR_LOG_LEVEL.pop())


def free_ports():
    """Distinct OS-assigned UDP ports for the runner's RGM1, decision and control sockets."""
    out = {}
    while len(out) < 3:
        p = support.free_udp_port()
        if p not in out.values():
            out[("motor", "decision", "control")[len(out)]] = p
    for p in out.values():
        support.assert_not_reserved(p)
    return out


def read_json(*parts):
    with open(os.path.join(*parts)) as f:
        return json.load(f)


def csv_rows(path):
    """(meta dict or None, header, rows) of a run.csv or state100.csv."""
    with open(path, newline="") as f:
        lines = f.read().splitlines()
    meta = None
    if lines and lines[0].startswith(wire.CSV_META_PREFIX):
        meta = json.loads(lines[0][len(wire.CSV_META_PREFIX):])
        lines = lines[1:]
    rows = list(csv.reader(lines))
    return meta, rows[0], rows[1:]


def bind_check(port):
    """True when 0.0.0.0:port can be bound now (the runner closed its socket)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("0.0.0.0", port))
        return True
    except OSError:
        return False
    finally:
        s.close()


@contextlib.contextmanager
def fake_target(ports, decisions_to=None):
    """fake_gate.FakeGate (threads) as the runner's guard and gate on 127.0.0.1: its guard on an
    OS-assigned port, RGM1 every 10 ms to the runner's motor port, decisions to the runner's
    decision port (or to decisions_to)."""
    fg = fake_gate.FakeGate(listen=("127.0.0.1", 0), plant=("127.0.0.1", ports["motor"]),
                            decisions_to=decisions_to or ("127.0.0.1", ports["decision"]),
                            log=lambda _m: None)
    with fg:
        yield fg


class Controller(threading.Thread):
    """control.run_controller for each GO in turn (the relay's role), from its own socket on
    127.0.0.1; after the last batch (or a failure) `after` is called. rcs and peers (the
    controller ports) per batch."""

    def __init__(self, control_port, gos, *, after=None, between=None, max_seconds=60.0):
        super().__init__(daemon=True)
        self.control_port = control_port
        self.gos = gos
        self.after = after
        self.between = between          # called after each batch with its index
        self.max_seconds = max_seconds
        self.rcs = []
        self.ports = []
        self.notes = []
        self.error = None

    def run(self):
        try:
            for i, go in enumerate(self.gos):
                sock = support.bound_udp_socket()
                try:
                    sock.setblocking(False)
                    self.ports.append(sock.getsockname()[1])
                    self.rcs.append(control.run_controller(
                        sock, ("127.0.0.1", self.control_port), go, ack_timeout_s=30.0,
                        max_seconds=self.max_seconds, log=self.notes.append))
                finally:
                    sock.close()
                if self.between is not None:
                    self.between(i)
        except BaseException as e:      # noqa: BLE001 - reported by the test
            self.error = e
        finally:
            if self.after is not None:
                self.after()


def stopping_render(event):
    """World2D.render that raises KeyboardInterrupt (a signal, as paths.install_signals turns it)
    once `event` is set: the next pump of a serve-mode runner waiting for a GO stops it."""
    real = world2d.World2D.render

    def render(self):
        if event.is_set():
            raise KeyboardInterrupt
        return real(self)
    return render


SETTLE_S = 0.2                  # loopback delivery is asynchronous on macOS: time for datagrams
                                # sent during the runner's set-up to reach its socket queues


def send_go(sock, port, batch, scenarios=("none",), duration=0.3, seed=1):
    """One GO (n = 1) from `sock` to the runner's control port on 127.0.0.1."""
    sock.sendto(wire.control_encode(wire.control_go(batch, list(scenarios), duration, seed)),
                ("127.0.0.1", port))


def send_rgm1(sock, port, count):
    """`count` valid RGM1 datagrams (LATCHED, pub_seq 1..count) from `sock` to the motor port:
    each passes the batch's RGM1 check (source 127.0.0.1 = --qnx-ip, rg_bridge.unpack_motor)."""
    for i in range(1, count + 1):
        sock.sendto(rg.pack_motor(rg.MotorFrame(pub_seq=i, gate_tick=i)), ("127.0.0.1", port))


def assert_nothing_received(test, sock):
    """`sock` (non-blocking) holds no datagram: the runner never answered it."""
    sock.setblocking(False)
    try:
        data, addr = sock.recvfrom(4096)
    except BlockingIOError:
        return
    test.fail("the runner answered a controller that had given up: %r from %s" % (data, addr))


class RunnerCase(unittest.TestCase):
    def setUp(self):
        self.saved = {s: signal.getsignal(s) for s in SIGNALS}
        self.addCleanup(self.restore_signals)
        self.tmp_ctx = support.temp_dir()
        self.tmp = self.tmp_ctx.__enter__()
        self.addCleanup(self.tmp_ctx.__exit__, None, None, None)
        self.out = os.path.join(self.tmp, "take")
        self.stderr = self.stdout = ""

    def restore_signals(self):
        for s, h in self.saved.items():
            signal.signal(s, h)

    def main(self, *argv):
        err, out = io.StringIO(), io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(out):
            rc = run.main([str(x) for x in argv])
        self.stderr, self.stdout = err.getvalue(), out.getvalue()
        return rc

    def argv(self, out, ports, *, proposal=None, world="2d", extra=()):
        argv = ["--qnx-ip", "127.0.0.1", "--world", world, "--outdir", out,
                "--motor-port", ports["motor"], "--decision-port", ports["decision"],
                "--control-port", ports["control"],
                "--proposal-port", support.free_udp_port() if proposal is None else proposal,
                "--abort-lag-s", "60"]           # a loaded host never aborts a test take
        if world == "isaac":
            argv += ["--res", RES[0], RES[1]]
        return argv + list(extra)

    def meta(self, out=None):
        return read_json(out or self.out, wire.FILE_META)

    def status_lines(self):
        return [ln for ln in self.stderr.splitlines() if ln.startswith("t=")]

    def assert_no_stub(self):
        self.assertIsNone(support.stub_group("rg_isaac_run"))


# =============================================================================== before Kit
@support.needs("rgisaac.cli", "rgisaac.paths", "rgisaac.control", "rgisaac.plant")
class LabelSourceTests(unittest.TestCase):
    """The labels of a batch follow its GO and controller (review finding: takes against
    fake_gate carried the QNX labels): only a GO with the target binaries' proof (as
    qnx_batch.sh --l1 sends it) from a remote controller, with a remote --qnx-ip, gets the L1
    labels of the plant model; everything else is "fake"."""

    PROOF = {"commit": "0123456789abcdef0123456789abcdef01234567", "sfx": "isb1203101500",
             "bins": {"rg_gate": "ab" * 32, "rg_guardd": "cd" * 32}}

    def batch(self, go_extra=None, peer=("10.146.0.2", 47821), proof=True):
        kw = dict(self.PROOF) if proof else {}
        kw.update(go_extra or {})
        go = wire.control_go("l1_20261207T101500Z", ["none"], 45.0, 1, **kw)
        return types.SimpleNamespace(n=1, batch_id=go["batch"], dir="/x/batch01", go=go,
                                     peer=peer, status="ok", takes=1, planned=1)

    def args(self, qnx_ip="10.146.0.2", plant_model="physx", start_on="go"):
        return types.SimpleNamespace(qnx_ip=qnx_ip, plant_model=plant_model, start_on=start_on)

    def test_only_a_proven_remote_batch_gets_the_qnx_labels(self):
        self.assertEqual(run._label_source(self.args(), self.batch()), "l1-physx")
        self.assertEqual(run._label_source(self.args(plant_model="legacy"), self.batch()),
                         "l1-legacy")
        fake = (
            (self.args(), self.batch(proof=False)),                         # fake_gate's GO
            (self.args(), self.batch(peer=("127.0.0.1", 47821))),           # loopback controller
            (self.args(qnx_ip="127.0.0.1"), self.batch()),                  # gate on this host
            (self.args(), self.batch({"commit": "unknown"})),               # no COMMIT file
            (self.args(), self.batch({"commit": "0123456-DIRTY"})),         # a dev tree
            (self.args(), self.batch({"bins": {"rg_gate": "ab" * 32}})),    # one binary only
            (self.args(), types.SimpleNamespace(go=None, peer=None)),       # --start-on now
        )
        for a, b in fake:
            with self.subTest(go=b.go, peer=b.peer, qnx_ip=a.qnx_ip):
                self.assertEqual(run._label_source(a, b), "fake")
                self.assertTrue(run._fake_reason(a, b))

    def test_before_any_batch_and_in_the_batch_record(self):
        self.assertEqual(run._label_source(self.args()), "l1-physx")
        self.assertEqual(run._label_source(self.args(start_on="now")), "fake")
        self.assertEqual(run._label_source(self.args(qnx_ip="127.0.0.1")), "fake")
        rec = run.batch_record(self.batch(), "l1-physx")
        self.assertEqual(list(rec), ["n", "batch_id", "dir", "go", "peer", "status", "takes",
                                     "planned", "label_source"])
        self.assertEqual((rec["peer"], rec["label_source"]), ("10.146.0.2:47821", "l1-physx"))
        self.assertIn("loopback", run._fake_reason(self.args(qnx_ip="127.0.0.1"), self.batch()))
        self.assertIn("proof", run._fake_reason(self.args(), self.batch(proof=False)))


class BeforeKitTests(RunnerCase):
    def test_usage_errors_exit_2_before_anything_is_written(self):
        base = ["--qnx-ip", "127.0.0.1", "--outdir", self.out]
        for argv in ([], ["--outdir", self.out], ["--qnx-ip", "127.0.0.1"],
                     base + ["--world", "2d", "--plant-model", "physx"],
                     base + ["--world", "2d", "--video", os.path.join(self.tmp, "v.fifo")],
                     base + ["--duration", "45.04"], base + ["--render-every", "6"],
                     base + ["--serve", "--start-on", "now"], base + ["--motor-port", "0"],
                     ["--qnx-ip", "127.0.0.1", "--outd", self.out]):      # no abbreviations
            with self.subTest(argv=argv):
                self.assertEqual(self.main(*argv), wire.EXIT_USAGE, self.stderr)
                self.assertFalse(os.path.exists(self.out))
        self.assertEqual(self.main("--help"), 0)
        self.assertIn("usage: rg_isaac_run.py", self.stdout)
        self.assertIn("the L1 runner", self.stdout)          # the docstring is the description
        refused = os.path.join(support.ROOT, "results", "runner_test_take")
        self.assertEqual(self.main("--qnx-ip", "127.0.0.1", "--outdir", refused), wire.EXIT_USAGE)
        self.assertFalse(os.path.exists(refused))
        self.assert_no_stub()

    def test_a_taken_outdir_exits_9_and_is_never_touched(self):
        for name in (wire.FILE_META, wire.FILE_SUMMARY, wire.FILE_STATUS_LOG, "batch01"):
            with self.subTest(taken=name):
                out = os.path.join(self.tmp, "taken_" + name)
                os.mkdir(out)
                path = os.path.join(out, name)
                if name.startswith("batch"):
                    os.mkdir(path)
                else:
                    with open(path, "w") as f:
                        f.write("theirs\n")
                rc = self.main(*self.argv(out, free_ports()))
                self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
                self.assertEqual(os.listdir(out), [name])
                if not name.startswith("batch"):
                    with open(path) as f:
                        self.assertEqual(f.read(), "theirs\n")

    def test_a_port_in_use_exits_9_before_kit_and_closes_the_others(self):
        for which in ("motor", "decision", "control"):
            with self.subTest(port=which):
                out = os.path.join(self.tmp, "busy_" + which)
                busy = support.bound_udp_socket("0.0.0.0")
                try:
                    ports = free_ports()
                    ports[which] = busy.getsockname()[1]
                    with support.fake_isaacsim() as app_cls:
                        rc = self.main(*self.argv(out, ports, world="isaac"))
                        self.assertEqual(app_cls.instances, [])          # no Kit launch
                finally:
                    busy.close()
                self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
                meta = self.meta(out)
                self.assertEqual((meta["exit_code"], meta["tier"], meta["tool"]),
                                 (wire.EXIT_SETUP, "l1", run.PROG))
                self.assertIsNotNone(meta["utc_end"])
                with open(os.path.join(out, wire.FILE_TOOL_PID)) as f:
                    self.assertEqual(f.read(), "%d\n" % os.getpid())
                self.assertFalse(os.path.exists(os.path.join(out, wire.FILE_STATUS_LOG)))
                for other, port in ports.items():
                    self.assertTrue(bind_check(port), "%s port %d still bound" % (other, port))

    def test_start_on_now_binds_no_control_port_and_no_rgm1_exits_7(self):
        busy = support.bound_udp_socket("0.0.0.0")
        self.addCleanup(busy.close)
        ports = free_ports()
        ports["control"] = busy.getsockname()[1]       # taken: --start-on now never binds it
        with mock.patch.object(wire, "RGM1_WAIT_S", 0.3), mock.patch.object(wire, "QUIET_S", QUIET):
            rc = self.main(*self.argv(self.out, ports, extra=["--start-on", "now"]))
        self.assertEqual(rc, wire.EXIT_NO_RGM1, self.stderr)
        meta = self.meta()
        self.assertEqual(meta["exit_code"], wire.EXIT_NO_RGM1)
        (b,) = meta["batches"]
        self.assertTrue(b.pop("batch_id").startswith("now_"))
        self.assertEqual(b, {"n": 1, "dir": "batch01", "go": None, "peer": None,
                             "status": "no-rgm1", "takes": 0, "planned": 1,
                             "label_source": "fake"})
        self.assertEqual(os.listdir(os.path.join(self.out, "batch01")), [])
        self.assertFalse(os.path.exists(os.path.join(self.out, wire.FILE_SUMMARY)))
        self.assertIn("run: exit 7 (no-rgm1)", self.stderr)

    def test_json_out_rules(self):
        theirs = os.path.join(self.tmp, "theirs.json")
        with open(theirs, "w") as f:
            f.write("[]\n")
        cases = (("existing", theirs, wire.EXIT_SETUP),
                 ("no directory", os.path.join(self.tmp, "nodir", "s.json"), wire.EXIT_SETUP),
                 ("status.log", "{out}/" + wire.FILE_STATUS_LOG, wire.EXIT_USAGE),
                 ("meta.json", "{out}/" + wire.FILE_META, wire.EXIT_USAGE),
                 ("frames.csv", "{out}/" + wire.FILE_FRAMES, wire.EXIT_USAGE),
                 ("a batch directory", "{out}/batch01", wire.EXIT_USAGE))
        for what, path, code in cases:
            with self.subTest(json_out=what):
                out = os.path.join(self.tmp, "j_" + what.replace(" ", "_"))
                rc = self.main(*self.argv(out, free_ports(),
                                          extra=["--json-out", path.format(out=out)]))
                self.assertEqual(rc, code, self.stderr)
                self.assertEqual(self.meta(out)["exit_code"], code)
                self.assertEqual(sorted(os.listdir(out)), [wire.FILE_META, wire.FILE_TOOL_PID])
        with open(theirs) as f:
            self.assertEqual(f.read(), "[]\n")              # never overwritten

    def test_video_must_be_an_existing_fifo(self):
        plain = os.path.join(self.tmp, "live.fifo")
        with open(plain, "w") as f:
            f.write("not a fifo\n")
        for what, path in (("a regular file", plain),
                           ("no such path", os.path.join(self.tmp, "none.fifo"))):
            with self.subTest(video=what):
                out = os.path.join(self.tmp, "v_" + what.replace(" ", "_"))
                with support.fake_isaacsim() as app_cls:
                    rc = self.main(*self.argv(out, free_ports(), world="isaac",
                                              extra=["--video", path]))
                    self.assertEqual(app_cls.instances, [])
                self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
                self.assertIn("--video", self.stderr)
                self.assertEqual(self.meta(out)["exit_code"], wire.EXIT_SETUP)
        with open(plain) as f:
            self.assertEqual(f.read(), "not a fifo\n")

    def test_a_foreign_amr_sim_ahead_on_sys_path_exits_9_before_kit(self):
        # A fresh interpreter whose sys.path holds a working copy of amr_sim.py ahead of this
        # tree's sim/isaac, sim and bridge (_setup_path finds those and leaves the order). The
        # runner must import amr_sim before Kit and refuse it (assert_own only checks loaded
        # modules), instead of running the body on it. The shadow directory's fake isaacsim
        # leaves a marker when SimulationApp is created: no Kit launch may happen.
        shadow = os.path.join(self.tmp, "shadow")
        os.makedirs(os.path.join(shadow, "isaacsim"))
        shutil.copy(os.path.join(support.SIM_DIR, "amr_sim.py"), shadow)
        marker = os.path.join(self.tmp, "kit_started")
        with open(os.path.join(shadow, "isaacsim", "__init__.py"), "w") as f:
            f.write("class SimulationApp:\n"
                    "    def __init__(self, config=None):\n"
                    "        open(%r, 'w').close()\n"
                    "\n"
                    "    def close(self, wait_for_replicator=True, skip_cleanup=False, "
                    "exit_code=0):\n"
                    "        pass\n" % marker)
        code = ("import json, sys\n"
                "shadow, ours, argv = json.loads(sys.argv[1])\n"
                "sys.path[:0] = [shadow] + ours\n"
                "from rgisaac import wire\n"
                "wire.RGM1_WAIT_S = 0.3\n"
                "import rg_isaac_run\n"
                "sys.exit(rg_isaac_run.main(argv))\n")
        foreign = os.path.realpath(os.path.join(shadow, "amr_sim.py"))
        for world in ("2d", "isaac"):
            with self.subTest(world=world):
                out = os.path.join(self.tmp, "shadowed_" + world)
                ports = free_ports()
                argv = [str(x) for x in self.argv(out, ports, world=world,
                                                  extra=["--start-on", "now"])]
                payload = json.dumps([shadow, [support.ISAAC_DIR, support.SIM_DIR,
                                               support.BRIDGE_DIR], argv])
                env = dict(os.environ)
                for name in ("PYTHONPATH", support.ENV_STATE_UDP):
                    env.pop(name, None)
                p = subprocess.run([support.PYTHON, "-c", code, payload], cwd=self.tmp, env=env,
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                   universal_newlines=True, timeout=60)
                self.assertEqual(p.returncode, wire.EXIT_SETUP, p.stderr[-3000:])
                self.assertIn("amr_sim loaded from %s, not from" % foreign, p.stderr)
                self.assertEqual(p.stdout, "")
                self.assertFalse(os.path.exists(marker), "Kit was started")
                self.assertEqual(self.meta(out)["exit_code"], wire.EXIT_SETUP)
                self.assertEqual(sorted(os.listdir(out)), [wire.FILE_META, wire.FILE_TOOL_PID])
                for port in ports.values():
                    self.assertTrue(bind_check(port))


# =============================================================================== Kit (faked)
class FakeFrame:
    def __init__(self, shape, fill=0):
        self.shape = tuple(shape)
        self.dtype = "uint8"
        n = 1
        for d in self.shape:
            n *= d
        self._data = bytes([fill % 256]) * n

    def tobytes(self):
        return self._data


class FakeKit:
    """The Isaac side of the runner, faked: the isaacsim modules the body imports (SimulationApp =
    support.FakeKitApp), scene_isaac.build/describe/check_physics, world_isaac.WorldIsaac (a
    World2D underneath, so takes run) and recorder.make_sensor (frames of fill = render count).
    events: the calls in order (the world's reset included). stop_after: render() raises
    KeyboardInterrupt once it ran this many times (the next pump: the GO wait's first after the
    warm-up's renders). on_build: called during scene_isaac.build (Kit's start: the runner's
    sockets are bound, nothing reads them). fail_replay: play() raises from its second call on."""

    def __init__(self, test, *, stop_after=None, frame_shape=None, no_frames=False,
                 fail_setup=False, check_raises=False, on_render=None, on_build=None,
                 fail_replay=False):
        self.events = []
        self.renders = 0
        self.plays = 0
        self.stop_after = stop_after
        self.frame_shape = frame_shape
        self.no_frames = no_frames
        self.fail_setup = fail_setup
        self.check_raises = check_raises
        self.on_render = on_render
        self.on_build = on_build
        self.fail_replay = fail_replay
        self.plant_model = None
        self.playing = False
        self.world = None
        names = ("isaacsim", "isaacsim.core", "isaacsim.core.simulation_manager",
                 "isaacsim.core.experimental", "isaacsim.core.experimental.utils",
                 "isaacsim.core.experimental.utils.app", "isaacsim.core.version")
        mods = {n: types.ModuleType(n) for n in names}
        for n in names[1:]:
            parent, _dot, child = n.rpartition(".")
            setattr(mods[parent], child, mods[n])
        mods["isaacsim"].SimulationApp = support.FakeKitApp
        kit = self

        class SimulationManager:
            @staticmethod
            def setup_simulation(dt=None, device=None):
                kit.events.append(("setup_simulation", dt, device))
                if kit.fail_setup:
                    raise RuntimeError("device refused (test)")

            @staticmethod
            def enable_fabric(enable):
                kit.events.append(("enable_fabric", enable))

        mods["isaacsim.core.simulation_manager"].SimulationManager = SimulationManager
        mods["isaacsim.core.experimental.utils.app"].play = self.play
        mods["isaacsim.core.experimental.utils.app"].is_playing = self.is_playing
        mods["isaacsim.core.version"].get_version = lambda: ("6.2.0", "", "6", "2", "0", "", "",
                                                             "")
        support.FakeKitApp.instances = []
        patches = [mock.patch.dict(sys.modules, mods),
                   mock.patch.object(scene_isaac, "build", self.build),
                   mock.patch.object(scene_isaac, "describe", self.describe),
                   mock.patch.object(scene_isaac, "check_physics", self.check_physics),
                   mock.patch.object(world_isaac, "WorldIsaac", self.world_class()),
                   mock.patch.object(recorder, "make_sensor", self.make_sensor)]
        for p in patches:
            p.start()
            test.addCleanup(p.stop)

    def play(self, *, commit=True):
        self.events.append(("play", commit))
        self.plays += 1
        if self.fail_replay and self.plays > 1:
            raise RuntimeError("the timeline cannot be played (test)")
        self.playing = True

    def is_playing(self):
        return self.playing

    def build(self, a, robot_mode=None):
        self.plant_model = a.plant_model
        self.events.append(("build", robot_mode, a.plant_model, a.env, a.robot, a.camera,
                            tuple(a.res)))
        if self.on_build is not None:
            self.on_build()
        return types.SimpleNamespace(camera_path=wire.CAMERA_PRIM, camera=a.camera)

    def describe(self, h):
        return {"env": "warehouse", "robot": "differential_base",
                "robot_mode": "physx" if self.plant_model == "physx" else "kinematic",
                "assets": [{"role": "env", "path": wire.ENV_ASSETS["warehouse"],
                            "license_sha256": None}], "asset_root": "/fake/assets"}

    def check_physics(self, h):
        self.events.append(("check_physics",))
        if self.check_raises:
            raise wire.ExitError(wire.EXIT_SETUP, "physics not as configured (test)")
        return dict(FACTS) if self.plant_model == "physx" else None

    def render(self):
        if self.stop_after is not None and self.renders >= self.stop_after:
            raise KeyboardInterrupt
        self.renders += 1
        if self.on_render is not None:
            self.on_render(self.renders)

    def world_class(self):
        kit = self

        class FakeWorldIsaac(world2d.World2D):
            def __init__(self, h, model="physx", shaping="legacy", *, dt=wire.PHYSICS_DT):
                kit.events.append(("world", model, shaping))
                super().__init__("legacy", dt=dt)
                self.model = model
                self.draws = 0
                kit.world = self

            def describe(self):
                d = super().describe()
                d.update({"world": "isaac", "plant_model": self.model,
                          "robot": "differential_base",
                          "robot_asset": wire.ROBOT_ASSETS["differential_base"],
                          "env": "warehouse",
                          "wheel_calibration": ({"wheel_radius_m": 0.1, "wheel_base_m": 0.4,
                                                 "source": "asset"}
                                                if self.model == "physx" else None)})
                return d

            def draw(self, st):
                self.draws += 1

            def reset(self, seed):
                kit.events.append(("reset", seed))
                return super().reset(seed)

            def render(self):
                kit.render()
        return FakeWorldIsaac

    def make_sensor(self, camera_path, res_hw, **kw):
        self.events.append(("sensor", camera_path, tuple(res_hw)))
        kit = self

        class Sensor:
            def get_data(self, annotator):
                if kit.no_frames or kit.renders == 0:
                    return None, {}
                shape = kit.frame_shape or (res_hw[0], res_hw[1], 3)
                return FakeFrame(shape, fill=kit.renders), {}

            def detach_annotators(self, names):
                kit.events.append(("detach", tuple(names)))
        return Sensor()


class FifoReader(threading.Thread):
    """Reads a FIFO (opened for reading, non-blocking, before the runner's writer opens it) until
    stop() and the end of the data; .bytes is the total. close_now() closes the read end (the
    ffmpeg that went away)."""

    def __init__(self, path):
        super().__init__(daemon=True)
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self.bytes = 0
        self._stop_ev = threading.Event()
        self._lock = threading.Lock()
        self.closed = False

    def run(self):
        while True:
            with self._lock:
                if self.closed:
                    return
                ready, _w, _x = select.select([self.fd], [], [], 0.02)
                data = b""
                if ready:
                    try:
                        data = os.read(self.fd, 1 << 16)
                    except BlockingIOError:
                        data = b""
                self.bytes += len(data)
            if not data:
                if self._stop_ev.is_set():
                    return
                time.sleep(0.005)

    def stop(self):
        self._stop_ev.set()
        self.join(10)
        self.close_now()

    def close_now(self):
        with self._lock:
            if not self.closed:
                self.closed = True
                os.close(self.fd)


@support.needs("rgisaac.cli", "rgisaac.paths", "rgisaac.control", "rgisaac.plant",
               "rgisaac.core", "rgisaac.recorder", "rgisaac.scene_isaac", "rgisaac.world_isaac",
               "fake_gate")
class KitBranchTests(RunnerCase):
    def test_physx_set_up_in_order_and_an_idle_signal_exits_0(self):
        kit = FakeKit(self, stop_after=wire.WARMUP_FRAMES)
        rc = self.main(*self.argv(self.out, free_ports(), world="isaac",
                                  extra=["--cpu-threads", "4"]))
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        (app,) = support.FakeKitApp.instances
        self.assertEqual(app.config, wire.kit_config(wire.LIVE_RENDERER, RES, 4))
        self.assertEqual(app.closes, [wire.EXIT_OK])
        self.assertEqual(kit.events[:7], [
            ("build", None, "physx", "warehouse", "differential_base", "C1", RES),
            ("setup_simulation", wire.PHYSICS_DT, wire.PHYSICS_DEVICE),
            ("enable_fabric", True), ("play", True), ("check_physics",),
            ("world", "physx", "legacy"), ("sensor", wire.CAMERA_PRIM, (RES[1], RES[0]))])
        self.assertIn(("detach", (wire.CAMERA_ANNOTATOR,)), kit.events)    # rec.close
        self.assertEqual(kit.renders, wire.WARMUP_FRAMES)   # then the GO wait's first pump
        meta = self.meta()
        self.assertEqual(meta["exit_code"], 0)
        self.assertEqual(meta["physics"], FACTS)
        self.assertEqual(meta["wheel_calibration"]["source"], "asset")
        self.assertEqual((meta["renderer"], meta["res_hw"], meta["camera"]),
                         (wire.LIVE_RENDERER, [RES[1], RES[0]], "C1"))
        # --qnx-ip 127.0.0.1: the gate runs on this host, so the process is labelled fake
        # before any batch (review finding: loopback takes carried the QNX labels)
        self.assertEqual(meta["labels"], list(wire.labels_for("fake")))
        self.assertEqual(meta["isaacsim_version"], "6.2.0")
        self.assertEqual((meta["scene"]["robot"], meta["asset_root"]),
                         ("differential_base", "/fake/assets"))
        self.assertEqual(meta["assets"][0]["role"], "env")
        self.assertEqual(meta["batches"], [])
        self.assertEqual(meta["recording"]["first_frame"], [RES[1], RES[0], 3])
        self.assertEqual(meta["recording"]["frames_written"], 0)
        with open(os.path.join(self.out, wire.FILE_FRAMES)) as f:
            self.assertEqual(f.read(), ",".join(wire.FRAMES_COLUMNS) + "\n")
        self.assertIn("stopped by a signal while waiting for a GO", self.stderr)
        self.assertIn("run: exit 0 (ok)", self.stderr)
        self.assertEqual(self.stdout, "")

    def test_the_legacy_model_skips_the_physics_set_up(self):
        kit = FakeKit(self, stop_after=wire.WARMUP_FRAMES)
        rc = self.main(*self.argv(self.out, free_ports(), world="isaac",
                                  extra=["--plant-model", "legacy"]))
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        self.assertEqual([e[0] for e in kit.events[:5]],
                         ["build", "play", "check_physics", "world", "sensor"])
        self.assertEqual(kit.events[3], ("world", "legacy", "legacy"))
        meta = self.meta()
        self.assertIsNone(meta["physics"])
        self.assertIsNone(meta["wheel_calibration"])
        self.assertEqual(meta["labels"], list(wire.labels_for("fake")))     # loopback --qnx-ip

    def test_render_every_0_builds_no_camera(self):
        kit = FakeKit(self, stop_after=0)               # the first render is the GO wait's pump
        rc = self.main(*self.argv(self.out, free_ports(), world="isaac",
                                  extra=["--render-every", "0"]))
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        self.assertNotIn("sensor", [e[0] for e in kit.events])
        self.assertFalse(os.path.exists(os.path.join(self.out, wire.FILE_FRAMES)))
        meta = self.meta()
        self.assertEqual((meta["camera"], meta["res_hw"]), (None, None))
        self.assertEqual(meta["recording"]["video"], None)
        self.assertEqual(meta["recording"]["first_frame"], None)

    def test_a_wrong_first_frame_exits_6(self):
        FakeKit(self, frame_shape=(RES[1], RES[0], 4))
        rc = self.main(*self.argv(self.out, free_ports(), world="isaac"))
        self.assertEqual(rc, wire.EXIT_FIRST_FRAME, self.stderr)
        self.assertEqual(support.FakeKitApp.instances[0].closes, [wire.EXIT_FIRST_FRAME])
        self.assertEqual(self.meta()["exit_code"], wire.EXIT_FIRST_FRAME)

    def test_no_frame_after_the_warm_up_exits_6(self):
        kit = FakeKit(self, no_frames=True)
        rc = self.main(*self.argv(self.out, free_ports(), world="isaac"))
        self.assertEqual(rc, wire.EXIT_FIRST_FRAME, self.stderr)
        self.assertEqual(kit.renders, wire.WARMUP_FRAMES + wire.WARMUP_EXTRA_MAX)
        self.assertIn("no camera frame", self.stderr)

    def test_physics_not_as_configured_exits_9(self):
        kit = FakeKit(self, check_raises=True)
        rc = self.main(*self.argv(self.out, free_ports(), world="isaac"))
        self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
        self.assertNotIn("world", [e[0] for e in kit.events])
        self.assertEqual(self.meta()["exit_code"], wire.EXIT_SETUP)
        self.assertEqual(support.FakeKitApp.instances[0].closes, [wire.EXIT_SETUP])

    def test_a_refused_physics_set_up_exits_9(self):
        kit = FakeKit(self, fail_setup=True)
        rc = self.main(*self.argv(self.out, free_ports(), world="isaac"))
        self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
        self.assertIn("physics set-up failed", self.stderr)
        self.assertIn("RuntimeError: device refused (test)", self.stderr)   # the traceback
        self.assertNotIn("play", [e[0] for e in kit.events])

    def test_a_video_fifo_without_ffmpeg_exits_9(self):
        fifo = os.path.join(self.tmp, "live.fifo")
        os.mkfifo(fifo)
        FakeKit(self)
        rc = self.main(*self.argv(self.out, free_ports(), world="isaac", extra=["--video", fifo]))
        self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
        self.assertIn("cannot be written", self.stderr)
        self.assertEqual(support.FakeKitApp.instances[0].closes, [wire.EXIT_SETUP])
        self.assertTrue(os.path.exists(fifo))           # never removed or replaced

    def test_a_foreign_module_exits_9_before_kit(self):
        kit = FakeKit(self)
        ports = free_ports()
        with mock.patch.dict(sys.modules, {"mock_qnx": types.ModuleType("mock_qnx")}):
            rc = self.main(*self.argv(self.out, ports, world="isaac"))
        self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
        self.assertIn("mock_qnx loaded from <no file>", self.stderr)
        self.assertEqual(support.FakeKitApp.instances, [])  # no Kit launch
        self.assertEqual(kit.events, [])
        self.assertEqual(self.meta()["exit_code"], wire.EXIT_SETUP)
        self.assertEqual(sorted(os.listdir(self.out)), [wire.FILE_META, wire.FILE_TOOL_PID])
        for port in ports.values():
            self.assertTrue(bind_check(port))           # never bound

    def test_a_module_swapped_while_kit_starts_exits_9_before_the_body(self):
        # run_main's own check after SimulationApp still applies to the modules loaded before
        # Kit: here Kit's start replaces mock_qnx (which amr_sim imported) with another module.
        kit = FakeKit(self)

        class SwappingApp(support.FakeKitApp):
            def __init__(self, config=None):
                super().__init__(config)
                sys.modules["mock_qnx"] = types.ModuleType("mock_qnx")

        ports = free_ports()
        with mock.patch.dict(sys.modules):              # puts the real mock_qnx back afterwards
            sys.modules["isaacsim"].SimulationApp = SwappingApp
            rc = self.main(*self.argv(self.out, ports, world="isaac"))
        self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
        self.assertIn("mock_qnx loaded from <no file>", self.stderr)
        self.assertEqual(kit.events, [])                # the body never ran
        self.assertEqual(support.FakeKitApp.instances[0].closes, [wire.EXIT_SETUP])
        self.assertEqual(self.meta()["exit_code"], wire.EXIT_SETUP)
        for port in ports.values():
            self.assertTrue(bind_check(port))           # closed after run_main

    def test_a_go_that_came_during_kits_start_is_dropped(self):
        # A controller that sent one GO while Kit started and then gave up: the GO wait after
        # the warm-up must not answer it (stop_after: its first pump stops the runner).
        stale = support.bound_udp_socket()
        self.addCleanup(stale.close)
        ports = free_ports()

        def during_build():
            send_go(stale, ports["control"], "t_kit_stale")
            time.sleep(SETTLE_S)
        kit = FakeKit(self, stop_after=wire.WARMUP_FRAMES, on_build=during_build)
        rc = self.main(*self.argv(self.out, ports, world="isaac", extra=["--serve"]))
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        self.assertEqual(kit.renders, wire.WARMUP_FRAMES)
        meta = self.meta()
        self.assertEqual(meta["batches"], [])
        self.assertEqual(meta["counters"]["control"]["ack_tx"], 0)
        self.assertEqual(meta["counters"]["flushed"]["go"], 1)
        self.assertIn("dropped what queued unread during the set-up: 1 GO (batch t_kit_stale "
                      "from 127.0.0.1:%d (1))" % stale.getsockname()[1], self.stderr)
        assert_nothing_received(self, stale)

    def run_with_stopped_timeline(self, **kw):
        """One --start-on now take of 0.3 s on FakeKit whose timeline stops at the warm-up's last
        render; returns the FakeKit."""
        holder = {}

        def stop_timeline(n):
            if n == wire.WARMUP_FRAMES:
                holder["kit"].playing = False
        kit = FakeKit(self, on_render=stop_timeline, **kw)
        holder["kit"] = kit
        ports = free_ports()
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET):
            self.rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                           world="isaac",
                                           extra=["--start-on", "now", "--duration", "0.3"]))
        return kit

    def test_a_stopped_timeline_is_played_again_before_the_take(self):
        kit = self.run_with_stopped_timeline()
        self.assertEqual(self.rc, wire.EXIT_OK, self.stderr)
        kinds = [e[0] for e in kit.events]
        plays = [i for i, k in enumerate(kinds) if k == "play"]
        self.assertEqual(len(plays), 2)
        self.assertLess(plays[1], kinds.index("reset"))  # played again before the take's reset
        self.assertGreater(plays[1], kinds.index("sensor"))  # after the set-up's play
        meta = self.meta()
        self.assertEqual(meta["counters"]["timeline_replays"], 1)
        self.assertEqual(meta["batches"][0]["status"], "ok")
        self.assertIn("the timeline had stopped before a take: played again", self.stderr)

    def test_a_timeline_that_cannot_be_played_again_ends_with_done_error(self):
        kit = self.run_with_stopped_timeline(fail_replay=True)
        self.assertEqual(self.rc, wire.EXIT_ERROR, self.stderr)
        self.assertNotIn("reset", [e[0] for e in kit.events])   # no take started
        self.assertIn("RuntimeError: the timeline cannot be played (test)", self.stderr)
        meta = self.meta()
        self.assertEqual(meta["exit_code"], wire.EXIT_ERROR)
        self.assertEqual([(b["status"], b["takes"]) for b in meta["batches"]], [("error", 0)])
        self.assertEqual(meta["counters"]["timeline_replays"], 0)
        self.assertEqual(support.FakeKitApp.instances[0].closes, [wire.EXIT_ERROR])

    def test_without_the_isaac_modules_exits_1(self):
        with support.fake_isaacsim() as app_cls:
            rc = self.main(*self.argv(self.out, free_ports(), world="isaac"))
            self.assertEqual(app_cls.instances[0].closes, [wire.EXIT_ERROR])
        self.assertEqual(rc, wire.EXIT_ERROR, self.stderr)
        self.assertEqual(self.meta()["exit_code"], wire.EXIT_ERROR)

    def take_with_video(self, on_render=None):
        """One 0.5 s physx take with --video on a FIFO read by a FifoReader; returns (rc,
        reader). self.kit is the FakeKit."""
        fifo = os.path.join(self.tmp, "live.fifo")
        os.mkfifo(fifo)
        reader = FifoReader(fifo)
        self.addCleanup(reader.close_now)
        reader.start()
        self.kit = FakeKit(self, on_render=on_render and (lambda n: on_render(n, reader)))
        ports = free_ports()
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET):
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port, world="isaac",
                                      extra=["--video", fifo, "--start-on", "now",
                                             "--duration", "0.5"]))
        reader.stop()
        return rc, reader

    def test_a_whole_take_with_a_video(self):
        rc, reader = self.take_with_video()
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        self.assertEqual([e for e in self.kit.events if e[0] in ("play", "reset")],
                         [("play", True), ("reset", wire.DEFAULT_SEED)])   # still playing
        meta = self.meta()
        self.assertEqual(meta["counters"]["timeline_replays"], 0)
        rec = meta["recording"]
        slots = 13                                      # ticks 0, 4, ..., 48 of 50
        self.assertFalse(rec["video_failed"])
        self.assertEqual(rec["frames_written"] + rec["frames_dropped"], slots)
        self.assertEqual(reader.bytes, rec["frames_written"] * RES[0] * RES[1] * 3)
        (seg,) = meta["segments"]
        self.assertEqual(seg["segment"], "b01.1.none")
        self.assertEqual(seg["frames_written"], rec["frames_written"])
        _m, header, rows = csv_rows(os.path.join(self.out, wire.FILE_FRAMES))
        self.assertEqual(tuple(header), wire.FRAMES_COLUMNS)
        self.assertEqual(len(rows), rec["frames_written"])
        self.assertTrue(all(r[3] == "b01.1.none" for r in rows))
        (s,) = read_json(self.out, wire.FILE_SUMMARY)
        block = s["isaac"]
        self.assertEqual((block["world"], block["plant_model"], block["physics"]),
                         ("isaac", "physx", FACTS))
        self.assertEqual(block["counters"]["frames_written"], rec["frames_written"])
        self.assertIn(block["clip_verdict"], ("PASS", "FAIL"))   # a video: the clip is judged
        self.assertEqual(block["labels"], list(wire.labels_for("fake")))   # --start-on now
        self.assertEqual(support.FakeKitApp.instances[0].closes, [wire.EXIT_OK])

    def test_a_video_whose_reader_goes_away_ends_with_exit_1(self):
        def close_at_first_render(n, reader):
            if n == 1:                                  # the FIFO is open: the warm-up starts
                reader.close_now()
        rc, _reader = self.take_with_video(on_render=close_at_first_render)
        self.assertEqual(rc, wire.EXIT_ERROR, self.stderr)
        meta = self.meta()
        self.assertTrue(meta["recording"]["video_failed"])
        self.assertEqual(meta["batches"][0]["status"], "ok")      # the take itself went on
        (s,) = read_json(self.out, wire.FILE_SUMMARY)
        self.assertEqual(s["steps"], 5)
        self.assertIn("failed", self.stderr)


# =============================================================================== batches (2D)
@support.needs("rgisaac.cli", "rgisaac.paths", "rgisaac.control", "rgisaac.plant",
               "rgisaac.core", "rgisaac.world2d", "rgisaac.recorder", "fake_gate")
class BatchTests(RunnerCase):
    def test_start_on_now_one_take_end_to_end(self):
        ports = free_ports()
        state = support.bound_udp_socket(timeout=0.5)
        self.addCleanup(state.close)
        state_to = "127.0.0.1:%d" % state.getsockname()[1]
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET):
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                      extra=["--start-on", "now", "--duration", "0.5",
                                             "--seed", "3", "--state-udp", state_to,
                                             "--realtime"]))
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        self.assertEqual(self.stdout, "")               # no JSON (nothing at all) on stdout
        meta = self.meta()
        self.assertEqual((meta["exit_code"], meta["tier"], meta["tool"], meta["pid"]),
                         (0, "l1", run.PROG, os.getpid()))
        self.assertEqual((meta["renderer"], meta["res_hw"], meta["camera"], meta["physics"]),
                         (None, None, None, None))
        self.assertEqual(meta["labels"], list(wire.labels_for("fake")))   # no GO, loopback
        self.assertEqual(list(meta), list(wire.META_KEYS))
        (b,) = meta["batches"]
        self.assertEqual(b["label_source"], "fake")
        self.assertIn('its takes are labelled "%s" (--start-on now: no GO' % wire.LABEL_FAKE,
                      self.stderr)
        batch_id = b["batch_id"]
        self.assertTrue(batch_id.startswith("now_"))
        self.assertEqual((b["n"], b["dir"], b["go"], b["peer"], b["status"], b["takes"],
                          b["planned"]), (1, "batch01", None, None, "ok", 1, 1))
        self.assertEqual(meta["counters"]["takes"], 1)
        self.assertEqual(meta["counters"]["summaries"], 1)
        self.assertEqual(meta["counters"]["rx"]["stamp_source"],
                         "kernel" if plant.kernel_stamps_supported() else "drain")
        flushed = meta["counters"]["flushed"]
        self.assertEqual(list(flushed), list(run.FLUSHED_KEYS))
        self.assertEqual((flushed["go"], flushed["control_other"]), (0, 0))
        self.assertEqual(meta["recording"]["video"], None)
        self.assertEqual(meta["segments"], [])
        # the summary list and the take's files
        (s,) = read_json(self.out, wire.FILE_SUMMARY)
        self.assertEqual(s, read_json(self.out, "batch01", "none_summary.json"))
        self.assertEqual(list(s), list(wire.AMR_GATE_SUMMARY_KEYS) + ["isaac"])
        block = s["isaac"]
        commit, dirty = paths.source_commit(support.ROOT)
        self.assertEqual(
            (block["world"], block["plant_model"], block["batch"], block["batch_id"],
             block["take"], block["planned"], block["seed"], block["duration"], block["ticks"],
             block["state_to"], block["source_commit"], block["dirty"], block["physics"]),
            ("2d", "legacy", 1, batch_id, 1, 1, 3, 0.5, 50, state_to, commit, dirty, None))
        self.assertEqual(block["labels"], list(wire.labels_for("fake")))
        c = block["counters"]
        self.assertEqual((c["steps"], c["ticks"], c["substeps"], c["state_sent"],
                          c["state_errors"]), (5, 50, 25, 25, 0))
        self.assertEqual(sorted(os.listdir(os.path.join(self.out, "batch01"))),
                         ["bench_none.json", "none_run.csv", "none_state100.csv",
                          "none_summary.json"])
        _m, header, rows = csv_rows(os.path.join(self.out, "batch01", "none_run.csv"))
        self.assertEqual(tuple(header), wire.RUN_CSV_COLUMNS)
        self.assertEqual(len(rows), 5)
        _m, header, rows = csv_rows(os.path.join(self.out, "batch01", "none_state100.csv"))
        self.assertEqual(tuple(header), wire.STATE100_COLUMNS)
        self.assertEqual(len(rows), 50)
        # status lines: stderr and status.log
        with open(os.path.join(self.out, wire.FILE_STATUS_LOG)) as f:
            log = f.read().splitlines()
        self.assertEqual(log[0], wire.status_take_header(1, 1, "none", 3, 0.5, batch_id))
        self.assertEqual(log[1:], self.status_lines())
        self.assertEqual(len(log[1:]), 1)               # t=0.5
        for line in log[1:]:
            self.assertRegex(line, wire.STATUS_LINE_RE)
        # the RGS1 records of --state-udp (L1s)
        records = []
        try:
            while len(records) < 25:
                records.append(wire.rgs1_decode(state.recv(wire.RGS1_RECV_BUF)))
        except socket.timeout:
            pass
        self.assertEqual([r["seq"] for r in records], list(range(1, 26)))
        self.assertEqual([r["j"] for r in records], list(range(25)))
        self.assertEqual({(r["run"], r["scenario"]) for r in records},
                         {(records[0]["run"], "none")})
        with open(os.path.join(self.out, wire.FILE_TOOL_PID)) as f:
            self.assertEqual(f.read(), "%d\n" % os.getpid())

    def test_go_batches_in_serve_mode(self):
        ports = free_ports()
        stop = threading.Event()
        gos = [wire.control_go("t_serve_1", ["none"], 0.3, 3),
               wire.control_go("t_serve_2", ["geofence", "slowdown"], 0.2, 4)]
        ctl = Controller(ports["control"], gos, after=stop.set)
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET), \
                mock.patch.object(world2d.World2D, "render", stopping_render(stop)):
            ctl.start()
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                      extra=["--serve", "--seed", "7", "--duration", "45",
                                             "--scenario", "all"]))
            ctl.join(30)
        self.assertIsNone(ctl.error)
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        # DONE ok twice; the controller takes ACK and DONE only from (127.0.0.1, control port)
        self.assertEqual(ctl.rcs, [wire.EXIT_OK, wire.EXIT_OK], ctl.notes)
        meta = self.meta()
        self.assertEqual(meta["exit_code"], 0)
        # the GO accepted is recorded; it may be a resend (n > 1) when the first one came
        # before the runner had bound its control port
        for b in meta["batches"]:
            self.assertGreaterEqual(b["go"]["n"], 1)
        got = [(b["n"], b["batch_id"], b["dir"], dict(b["go"], n=1), b["peer"], b["status"],
                b["takes"], b["planned"]) for b in meta["batches"]]
        self.assertEqual(got, [
            (1, "t_serve_1", "batch01", gos[0], "127.0.0.1:%d" % ctl.ports[0], "ok", 1, 1),
            (2, "t_serve_2", "batch02", gos[1], "127.0.0.1:%d" % ctl.ports[1], "ok", 2, 2)])
        # fake_gate-style GOs (no commit, no binaries) from a loopback controller: fake labels
        self.assertEqual([b["label_source"] for b in meta["batches"]], ["fake", "fake"])
        self.assertEqual(meta["labels"], list(wire.labels_for("fake")))
        for summary in read_json(self.out, wire.FILE_SUMMARY):
            self.assertEqual(summary["isaac"]["labels"], list(wire.labels_for("fake")))
        counters = meta["counters"]["control"]
        self.assertEqual((counters["batches"], counters["done_tx"]), (2, 2 * wire.DONE_REPEAT))
        self.assertGreaterEqual(counters["ack_tx"], 2)
        # the GO's scenarios, duration and seed, not the command line's
        summaries = read_json(self.out, wire.FILE_SUMMARY)
        self.assertEqual([(s["isaac"]["batch_id"], s["isaac"]["batch"], s["isaac"]["take"],
                           s["scenario"], s["isaac"]["seed"], s["isaac"]["duration"], s["steps"])
                          for s in summaries],
                         [("t_serve_1", 1, 1, "none", 3, 0.3, 3),
                          ("t_serve_2", 2, 1, "geofence", 4, 0.2, 2),
                          ("t_serve_2", 2, 2, "slowdown", 4, 0.2, 2)])
        self.assertEqual(sorted(os.listdir(os.path.join(self.out, "batch02"))),
                         ["bench_geofence.json", "bench_slowdown.json", "geofence_run.csv",
                          "geofence_state100.csv", "geofence_summary.json", "slowdown_run.csv",
                          "slowdown_state100.csv", "slowdown_summary.json"])
        with open(os.path.join(self.out, wire.FILE_STATUS_LOG)) as f:
            headers = [ln for ln in f.read().splitlines() if ln.startswith("#")]
        self.assertEqual(headers, [
            wire.status_take_header(1, 1, "none", 3, 0.3, "t_serve_1"),
            wire.status_take_header(2, 1, "geofence", 4, 0.2, "t_serve_2"),
            wire.status_take_header(2, 2, "slowdown", 4, 0.2, "t_serve_2")])
        self.assertIn("stopped by a signal while waiting for a GO", self.stderr)

    def test_each_take_starts_after_its_quiet_then_a_reset(self):
        ports = free_ports()
        events = []
        real_quiet = control.Batch.quiet
        real_reset = world2d.World2D.reset

        def quiet(batch, seconds, *, pump, drain):
            events.append(("quiet", batch.n, seconds, pump, tuple(drain)))
            return real_quiet(batch, seconds, pump=pump, drain=drain)

        def reset(world, seed):
            events.append(("reset", world, seed))
            return real_reset(world, seed)
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET), \
                mock.patch.object(control.Batch, "quiet", quiet), \
                mock.patch.object(world2d.World2D, "reset", reset):
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                      extra=["--start-on", "now", "--scenario", "all",
                                             "--duration", "0.2", "--seed", "5"]))
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        self.assertEqual([e[0] for e in events], ["quiet", "reset"] * len(wire.SCENARIOS))
        world = events[1][1]
        for kind, a, b, *rest in events:
            if kind == "quiet":                         # wire.QUIET_S, pumped and drained
                pump, drain = rest
                self.assertEqual((a, b), (1, QUIET))
                self.assertIs(pump.__self__, world)
                self.assertIs(pump.__func__, world2d.World2D.render)
                self.assertEqual([type(d) for d in drain], [plant.RxBuffer, rg.DecisionReceiver])
            else:
                self.assertEqual((a, b), (world, 5))
        self.assertEqual([s["scenario"] for s in read_json(self.out, wire.FILE_SUMMARY)],
                         list(wire.SCENARIOS))

    def test_a_go_that_queued_during_the_set_up_starts_no_batch(self):
        # A controller sent one GO while the runner set up (its sockets bound, nothing reading
        # them) and gave up; its socket stays open to show that no ACK ever comes. A live
        # controller that starts at the GO wait's first pump gets its first GO answered.
        ports = free_ports()
        stale = support.bound_udp_socket()
        self.addCleanup(stale.close)
        stop = threading.Event()
        live = Controller(ports["control"], [wire.control_go("t_live", ["none"], 0.3, 2)],
                          after=stop.set)
        real_init, real_render = world2d.World2D.__init__, world2d.World2D.render

        def set_up(world, *args, **kw):                 # the body's set-up (--world 2d)
            send_go(stale, ports["control"], "t_stale", ["geofence"], 0.5, 9)
            time.sleep(SETTLE_S)
            real_init(world, *args, **kw)

        def render(world):
            if live.ident is None:
                live.start()                            # the first pump: the runner waits now
            if stop.is_set():
                raise KeyboardInterrupt
            return real_render(world)
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET), \
                mock.patch.object(world2d.World2D, "__init__", set_up), \
                mock.patch.object(world2d.World2D, "render", render):
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                      extra=["--serve"]))
            if live.ident is not None:
                live.join(30)
        self.assertIsNone(live.error)
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        self.assertEqual(live.rcs, [wire.EXIT_OK], live.notes)
        meta = self.meta()
        self.assertEqual([(b["batch_id"], b["go"]["n"], b["status"], b["takes"])
                          for b in meta["batches"]], [("t_live", 1, "ok", 1)])
        self.assertEqual(meta["counters"]["flushed"]["go"], 1)
        self.assertIn("dropped what queued unread during the set-up: 1 GO (batch t_stale from "
                      "127.0.0.1:%d (1))" % stale.getsockname()[1], self.stderr)
        assert_nothing_received(self, stale)
        (s,) = read_json(self.out, wire.FILE_SUMMARY)
        self.assertEqual((s["scenario"], s["isaac"]["batch_id"], s["isaac"]["seed"]),
                         ("none", "t_live", 2))

    def test_rgm1_that_queued_during_the_set_up_does_not_pass_the_rgm1_check(self):
        # A gate sent RGM1 during the set-up and stopped; a live controller's first GO came
        # then too. Both are dropped: the controller's next GO is ACKed, and with no gate the
        # batch ends no-rgm1 (7) instead of running a take on the stale datagrams.
        ports = free_ports()
        gate = support.bound_udp_socket()
        self.addCleanup(gate.close)
        ctl = Controller(ports["control"], [wire.control_go("t_nogate", ["none"], 0.3, 1)])
        real_init = world2d.World2D.__init__

        def set_up(world, *args, **kw):
            ctl.start()
            for _ in range(500):                        # its first GO has gone out
                if ctl.notes:
                    break
                time.sleep(0.01)
            send_rgm1(gate, ports["motor"], 20)
            time.sleep(SETTLE_S)
            real_init(world, *args, **kw)
        with mock.patch.object(wire, "QUIET_S", QUIET), \
                mock.patch.object(wire, "RGM1_WAIT_S", 0.3), \
                mock.patch.object(world2d.World2D, "__init__", set_up):
            rc = self.main(*self.argv(self.out, ports))
            if ctl.ident is not None:
                ctl.join(30)
        self.assertIsNone(ctl.error)
        self.assertEqual(rc, wire.EXIT_NO_RGM1, self.stderr)
        self.assertEqual(ctl.rcs, [wire.EXIT_NO_RGM1], ctl.notes)
        meta = self.meta()
        (b,) = meta["batches"]
        self.assertEqual((b["batch_id"], b["status"], b["takes"]), ("t_nogate", "no-rgm1", 0))
        self.assertGreaterEqual(b["go"]["n"], 2)        # the first GO was dropped
        flushed = meta["counters"]["flushed"]
        self.assertEqual((flushed["go"], flushed["rgm1"]), (1, 20))
        self.assertEqual(os.listdir(os.path.join(self.out, "batch01")), [])
        self.assertFalse(os.path.exists(os.path.join(self.out, wire.FILE_SUMMARY)))

    def test_the_flush_reads_the_control_socket_until_it_is_empty(self):
        # control.POLL_LIMIT shrunk to 4: a read of only refused datagrams comes back empty
        # while more are queued, so the flush must read on (by the refusal count) to reach the
        # GO behind them. With FLUSH_READS shrunk to 2, a longer queue is noted as a flood.
        cases = (("reads on", None, [b"junk %d" % i for i in range(6)], "t_behind",
                  {"go": 1, "control_other": 7, "rgm1": 0, "decisions": 0}),
                 ("a flood", 2, [b"junk %d" % i for i in range(12)], None,
                  {"go": 0, "control_other": 8, "rgm1": 0, "decisions": 0}))
        for what, reads, junk, go, flushed in cases:
            with self.subTest(case=what):
                out = os.path.join(self.tmp, "flush_" + what.replace(" ", "_"))
                ports = free_ports()
                sender = support.bound_udp_socket()
                self.addCleanup(sender.close)
                real_init = world2d.World2D.__init__

                def set_up(world, *args, **kw):
                    for data in junk:
                        sender.sendto(data, ("127.0.0.1", ports["control"]))
                    if go is not None:                  # a valid ACK (refused by a runner
                        sender.sendto(wire.control_encode(wire.control_ack("t_x", 1)),
                                      ("127.0.0.1", ports["control"]))   # only as unexpected)
                        send_go(sender, ports["control"], go)
                    time.sleep(SETTLE_S)
                    real_init(world, *args, **kw)

                def render(world):
                    raise KeyboardInterrupt             # the GO wait's first pump: stop (idle)
                patches = [mock.patch.object(control, "POLL_LIMIT", 4),
                           mock.patch.object(world2d.World2D, "__init__", set_up),
                           mock.patch.object(world2d.World2D, "render", render)]
                if reads is not None:
                    patches.append(mock.patch.object(run, "FLUSH_READS", reads))
                with contextlib.ExitStack() as stack:
                    for p in patches:
                        stack.enter_context(p)
                    rc = self.main(*self.argv(out, ports, extra=["--serve"]))
                self.assertEqual(rc, wire.EXIT_OK, self.stderr)
                meta = self.meta(out)
                self.assertEqual(meta["batches"], [])
                self.assertEqual(meta["counters"]["flushed"], flushed)
                if reads is None:
                    self.assertNotIn("still not empty", self.stderr)
                else:
                    self.assertIn("the control socket was still not empty after 2 reads: the "
                                  "rest is read as new", self.stderr)
                assert_nothing_received(self, sender)

    def test_a_go_of_another_batch_during_the_last_take_is_never_answered(self):
        # During the batch's only take another controller sends one GO and gives up (its socket
        # stays open). The take reads no control datagram; after the DONE the runner must drop
        # that GO instead of starting a batch for a controller that is gone.
        ports = free_ports()
        other = support.bound_udp_socket()
        self.addCleanup(other.close)
        stop = threading.Event()
        ctl = Controller(ports["control"], [wire.control_go("t_run", ["none"], 0.5, 1)],
                         after=stop.set)
        real_step = world2d.World2D.physics_step
        steps = [0]

        def step(world, update_fabric=False):
            steps[0] += 1
            if steps[0] == 10:
                send_go(other, ports["control"], "t_other")
            return real_step(world, update_fabric)
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET), \
                mock.patch.object(world2d.World2D, "physics_step", step), \
                mock.patch.object(world2d.World2D, "render", stopping_render(stop)):
            ctl.start()
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                      extra=["--serve"]))
            ctl.join(30)
        self.assertIsNone(ctl.error)
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        self.assertEqual(ctl.rcs, [wire.EXIT_OK], ctl.notes)
        meta = self.meta()
        self.assertEqual([(b["batch_id"], b["status"], b["takes"]) for b in meta["batches"]],
                         [("t_run", "ok", 1)])
        self.assertEqual(meta["counters"]["flushed"]["go"], 1)
        self.assertIn("dropped what queued unread during batch 1: 1 GO (batch t_other from "
                      "127.0.0.1:%d (1))" % other.getsockname()[1], self.stderr)
        assert_nothing_received(self, other)

    def test_a_signal_right_after_a_batch_exits_0(self):
        ports = free_ports()
        ctl = Controller(ports["control"], [wire.control_go("t_after", ["none"], 0.3, 1)])
        real_write = run.Runner.write_meta
        calls = [0]

        def write_meta(runner):
            calls[0] += 1
            real_write(runner)
            if calls[0] == 2:                           # the rewrite after batch 1 (the first
                raise KeyboardInterrupt                 # one is before the GO wait)
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET), \
                mock.patch.object(run.Runner, "write_meta", write_meta):
            ctl.start()
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                      extra=["--serve"]))
            ctl.join(30)
        self.assertIsNone(ctl.error)
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        self.assertEqual(ctl.rcs, [wire.EXIT_OK], ctl.notes)     # DONE ok
        meta = self.meta()
        self.assertEqual(meta["exit_code"], wire.EXIT_OK)
        self.assertEqual([(b["status"], b["takes"]) for b in meta["batches"]], [("ok", 1)])
        self.assertIn("a signal after batch 1 ended: stopping, no batch is running (exit 0)",
                      self.stderr)
        self.assertIn("run: exit 0 (ok)", self.stderr)

    def test_a_signal_as_a_batch_begins_sends_done_interrupted(self):
        # The signal lands after the batch generator handed the batch over and before its
        # `with` began (Batch.__enter__ raises as a signal would there): DONE interrupted and
        # 130, not the generator's "left without DONE" error.
        ports = free_ports()
        ctl = Controller(ports["control"], [wire.control_go("t_begin", ["none"], 0.3, 1)])

        def enter(batch):
            raise KeyboardInterrupt
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET), \
                mock.patch.object(control.Batch, "__enter__", enter):
            ctl.start()
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                      extra=["--serve"]))
            ctl.join(30)
        self.assertIsNone(ctl.error)
        self.assertEqual(rc, wire.signal_exit_code(signal.SIGINT), self.stderr)
        self.assertEqual(ctl.rcs, [wire.EXIT_INTERRUPTED], ctl.notes)
        meta = self.meta()
        self.assertEqual(meta["exit_code"], wire.signal_exit_code(signal.SIGINT))
        self.assertEqual([(b["status"], b["takes"]) for b in meta["batches"]],
                         [("interrupted", 0)])
        self.assertEqual(meta["counters"]["control"]["done_tx"], wire.DONE_REPEAT)
        self.assertEqual(os.listdir(os.path.join(self.out, "batch01")), [])

    def test_a_bad_go_gets_done_bad_go_and_the_runner_waits_on(self):
        ports = free_ports()
        stop = threading.Event()
        peer = support.bound_udp_socket(timeout=1.0)
        self.addCleanup(peer.close)
        go = wire.control_go("t_bad", ["none"], 0.5, 1)
        bad = json.dumps(dict(go, duration=45.04), separators=(",", ":")).encode("ascii")
        replies = []

        def controller():
            try:
                for _ in range(100):                    # the runner binds before Kit: resend
                    peer.sendto(bad, ("127.0.0.1", ports["control"]))
                    try:
                        data, addr = peer.recvfrom(control.RECV_BYTES)
                    except socket.timeout:
                        continue
                    replies.append((wire.control_decode(data), addr))
                    break
                for _ in range(wire.DONE_REPEAT - 1):  # the repeats of the same DONE
                    data, addr = peer.recvfrom(control.RECV_BYTES)
                    replies.append((wire.control_decode(data), addr))
            except Exception as e:                      # noqa: BLE001 - asserted below
                replies.append((e, None))
            finally:
                stop.set()
        t = threading.Thread(target=controller, daemon=True)
        with mock.patch.object(world2d.World2D, "render", stopping_render(stop)):
            t.start()
            rc = self.main(*self.argv(self.out, ports, extra=["--serve"]))
            t.join(30)
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        self.assertEqual(len(replies), wire.DONE_REPEAT, replies)
        for msg, addr in replies:
            self.assertEqual((msg["type"], msg["batch"], msg["status"], msg["takes"]),
                             ("DONE", "t_bad", "bad-go", 0))
            self.assertEqual(addr[1], ports["control"])          # from the control port
        meta = self.meta()
        self.assertEqual(meta["batches"], [])                      # no batch, no ACK
        self.assertGreaterEqual(meta["counters"]["control"]["bad_go"], 1)
        self.assertEqual(meta["counters"]["control"]["ack_tx"], 0)

    def test_serve_mode_goes_on_after_no_decisions_and_no_rgm1(self):
        ports = free_ports()
        dead = support.bound_udp_socket()               # the decisions go here: never read
        self.addCleanup(dead.close)
        stop = threading.Event()
        gos = [wire.control_go("t_nodec", ["none"], 2.1, 1),
               wire.control_go("t_norgm1", ["none"], 0.2, 1)]
        target = {}

        def between(i):
            if i == 0:
                target["fg"].stop()                     # no RGM1 for the second batch, and
                time.sleep(0.3)                         # the runner's GO wait drains the last ones
        ctl = Controller(ports["control"], gos, after=stop.set, between=between)
        with fake_target(ports, decisions_to=dead.getsockname()) as fg, \
                mock.patch.object(wire, "QUIET_S", QUIET), \
                mock.patch.object(wire, "RGM1_WAIT_S", 0.3), \
                mock.patch.object(world2d.World2D, "render", stopping_render(stop)):
            target["fg"] = fg
            ctl.start()
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                      extra=["--serve"]))
            ctl.join(30)
        self.assertIsNone(ctl.error)
        self.assertEqual(rc, wire.EXIT_OK, self.stderr)
        self.assertEqual(ctl.rcs, [wire.EXIT_NO_DECISIONS, wire.EXIT_NO_RGM1], ctl.notes)
        meta = self.meta()
        self.assertEqual([(b["status"], b["takes"]) for b in meta["batches"]],
                         [("no-decisions", 0), ("no-rgm1", 0)])
        (s,) = read_json(self.out, wire.FILE_SUMMARY)  # the aborted take, with what it ran
        self.assertEqual((s["steps"], s["decisions_observed"], s["isaac"]["ticks"]), (20, 0, 210))
        _m, _h, rows = csv_rows(os.path.join(self.out, "batch01", "none_run.csv"))
        self.assertEqual(len(rows), 20)
        self.assertEqual(os.listdir(os.path.join(self.out, "batch02")), [])

    def test_no_decisions_outside_serve_mode_exits_5(self):
        ports = free_ports()
        dead = support.bound_udp_socket()
        self.addCleanup(dead.close)
        with fake_target(ports, decisions_to=dead.getsockname()) as fg, \
                mock.patch.object(wire, "QUIET_S", QUIET):
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                      extra=["--start-on", "now", "--duration", "2.1"]))
        self.assertEqual(rc, wire.EXIT_NO_DECISIONS, self.stderr)
        meta = self.meta()
        self.assertEqual(meta["exit_code"], wire.EXIT_NO_DECISIONS)
        self.assertEqual(meta["batches"][0]["status"], "no-decisions")
        (s,) = read_json(self.out, wire.FILE_SUMMARY)
        self.assertEqual(s["steps"], 20)
        self.assertIn("run: exit 5 (no-decisions)", self.stderr)

    def test_abort_lag_ends_a_serve_mode_runner_with_4(self):
        ports = free_ports()
        real_pacer = plant.Pacer

        def jumpy_pacer(dt, abort_lag_s):
            calls = [0]

            def clock():                                # 2 s ahead after 20 reads: one late tick
                calls[0] += 1
                return time.monotonic() + (2.0 if calls[0] > 20 else 0.0)
            return real_pacer(dt=dt, abort_lag_s=abort_lag_s, clock=clock, sleep=time.sleep)
        ctl = Controller(ports["control"], [wire.control_go("t_lag", ["none", "geofence"], 1.0, 1)])
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET), \
                mock.patch.object(plant, "Pacer", jumpy_pacer):
            ctl.start()
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                      extra=["--serve", "--abort-lag-s", "1.0"]))
            ctl.join(30)
        self.assertEqual(rc, wire.EXIT_LAG_ABORT, self.stderr)
        self.assertEqual(ctl.rcs, [wire.EXIT_LAG_ABORT], ctl.notes)
        meta = self.meta()
        self.assertEqual(meta["exit_code"], wire.EXIT_LAG_ABORT)
        self.assertEqual([(b["status"], b["takes"], b["planned"]) for b in meta["batches"]],
                         [("abort-lag", 0, 2)])
        (s,) = read_json(self.out, wire.FILE_SUMMARY)
        self.assertLess(s["isaac"]["counters"]["ticks"], 100)
        bench = read_json(self.out, "batch01", "bench_none.json")
        self.assertEqual(list(bench), list(wire.BENCH_KEYS))
        self.assertGreater(bench["lag_max_ms"], 1000.0)
        self.assertFalse(os.path.exists(os.path.join(self.out, "batch01", "geofence_run.csv")))
        self.assertIn("run: exit 4 (abort-lag)", self.stderr)

    def test_a_signal_during_a_take_sends_done_interrupted_and_exits_130(self):
        ports = free_ports()
        real_step = world2d.World2D.physics_step
        calls = [0]

        def interrupted_step(self, update_fabric=False):
            calls[0] += 1
            if calls[0] == 25:
                raise KeyboardInterrupt                 # as paths.install_signals raises it
            return real_step(self, update_fabric)
        ctl = Controller(ports["control"], [wire.control_go("t_sig", ["none"], 1.0, 1)])
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET), \
                mock.patch.object(world2d.World2D, "physics_step", interrupted_step):
            ctl.start()
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port))
            ctl.join(30)
        self.assertEqual(rc, wire.signal_exit_code(signal.SIGINT), self.stderr)
        self.assertEqual(ctl.rcs, [wire.EXIT_INTERRUPTED], ctl.notes)
        meta = self.meta()
        self.assertEqual(meta["exit_code"], 130)
        self.assertEqual([(b["status"], b["takes"]) for b in meta["batches"]],
                         [("interrupted", 0)])
        (s,) = read_json(self.out, wire.FILE_SUMMARY)  # the take's files were still written
        self.assertEqual(s["isaac"]["counters"]["ticks"], 24)
        self.assertTrue(os.path.exists(os.path.join(self.out, "batch01", "none_run.csv")))

    def test_a_summary_list_that_cannot_be_written_ends_with_done_error(self):
        ports = free_ports()
        sumdir = os.path.join(self.tmp, "sumdir")
        os.mkdir(sumdir)
        real_step = world2d.World2D.physics_step

        def step_and_remove(self, update_fabric=False):
            if os.path.isdir(sumdir):
                os.rmdir(sumdir)                        # gone before the list is written
            return real_step(self, update_fabric)
        with fake_target(ports) as fg, mock.patch.object(wire, "QUIET_S", QUIET), \
                mock.patch.object(world2d.World2D, "physics_step", step_and_remove):
            rc = self.main(*self.argv(self.out, ports, proposal=fg.proposal_port,
                                      extra=["--start-on", "now", "--duration", "0.3",
                                             "--json-out", os.path.join(sumdir, "s.json")]))
        self.assertEqual(rc, wire.EXIT_ERROR, self.stderr)
        meta = self.meta()
        self.assertEqual(meta["exit_code"], wire.EXIT_ERROR)
        self.assertEqual(meta["batches"][0]["status"], "error")
        self.assertEqual(meta["counters"]["summary_write_errors"], 1)
        self.assertIn("could not be written", self.stderr)
        self.assertTrue(os.path.exists(os.path.join(self.out, "batch01", "none_summary.json")))


# =============================================================================== wall clock
@support.wallclock_test
@support.needs("fake_gate", "rgisaac.control", "rgisaac.core")
class WallClockTests(RunnerCase):
    """rg_isaac_run.py --world 2d and fake_gate.py as processes on 127.0.0.1, OS-assigned ports."""

    def popen(self, script, *args):
        return subprocess.Popen([support.PYTHON, os.path.join(support.ISAAC_DIR, script)]
                                + [str(x) for x in args], cwd=support.ROOT,
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                universal_newlines=True)

    def finish(self, *procs, timeout=120):
        results = []
        try:
            for p in procs:
                out, err = p.communicate(timeout=timeout)
                results.append((p.returncode, out, err))
        finally:
            for p in procs:
                if p.poll() is None:
                    p.kill()
                    p.communicate()
        return results

    def check_take(self, scenarios, duration):
        summaries = read_json(self.out, wire.FILE_SUMMARY)
        self.assertEqual([s["scenario"] for s in summaries], scenarios)
        for s in summaries:
            self.assertEqual(s["steps"], wire.take_steps(duration))
            self.assertGreater(s["decisions_observed"], 0)
            self.assertGreater(s["distance_m"], 0.0)     # moved, by PASS substeps only
            print("wall clock %s: metrics %s" % (s["scenario"],
                                                 json.dumps(s["isaac"]["metrics"])),
                  file=sys.stderr)

    def test_the_runner_and_fake_gate_as_processes_over_go(self):
        ports = free_ports()
        listen = support.free_udp_port()
        runner = self.popen("rg_isaac_run.py", *self.argv(self.out, ports, proposal=listen))
        time.sleep(0.5)
        fg = self.popen("fake_gate.py", "--listen", "127.0.0.1:%d" % listen,
                        "--plant", "127.0.0.1:%d" % ports["motor"],
                        "--decisions-to", "127.0.0.1:%d" % ports["decision"],
                        "--control", "127.0.0.1:%d" % ports["control"], "--go", "wc",
                        "--scenarios", "none,geofence", "--duration", "4", "--seconds", "120")
        (f_rc, _fo, f_err), (r_rc, r_out, r_err) = self.finish(fg, runner)
        self.assertEqual(f_rc, 0, f_err[-2000:])
        self.assertEqual(r_rc, 0, r_err[-2000:])
        self.assertEqual(r_out, "")
        meta = self.meta()
        self.assertEqual([(b["batch_id"], b["status"], b["takes"]) for b in meta["batches"]],
                         [("wc_1", "ok", 2)])
        self.check_take(["none", "geofence"], 4.0)
        for line in (ln for ln in r_err.splitlines() if ln.startswith("t=")):
            self.assertRegex(line, wire.STATUS_LINE_RE)

    def test_the_readme_loopback_with_start_on_now(self):
        ports = free_ports()
        listen = support.free_udp_port()
        fg = self.popen("fake_gate.py", "--listen", "127.0.0.1:%d" % listen,
                        "--plant", "127.0.0.1:%d" % ports["motor"],
                        "--decisions-to", "127.0.0.1:%d" % ports["decision"], "--seconds", "120")
        try:
            time.sleep(0.5)
            runner = self.popen("rg_isaac_run.py", *self.argv(
                self.out, ports, proposal=listen,
                extra=["--start-on", "now", "--scenario", "none", "--duration", "3"]))
            ((r_rc, r_out, r_err),) = self.finish(runner)
        finally:
            if fg.poll() is None:
                fg.send_signal(signal.SIGINT)           # by its PID: it ends with 130
            f_out, f_err = fg.communicate(timeout=30)
        self.assertEqual(r_rc, 0, r_err[-2000:])
        self.assertEqual(r_out, "")
        self.assertEqual(fg.returncode, wire.signal_exit_code(signal.SIGINT), f_err[-2000:])
        self.check_take(["none"], 3.0)


if __name__ == "__main__":
    unittest.main()
