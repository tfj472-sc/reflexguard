"""tests/test_replay_data_entry.py -- rg_isaac_replay.py, the offline pass: the part before Kit and
the exit path, with fake Isaac modules (a fake `isaacsim` whose SimulationApp records
close(exit_code=...), app_utils.play, RenderingManager.render, the version), a fake scene
(scene_isaac's documented functions patched) and a fake camera sensor, run through the real
cli.parse_replay and paths.run_main (build group F4; the file belongs to F4 through the
tests/test_replay_data_ prefix).

Pass criteria: the video has exactly one frame per frame slot of the plan, in order, each the
image rendered after that slot's state was posed (scene_isaac.update -> render -> grab), with
frames.csv and meta.json's segments, recording and inputs (sha256) to match; a first slot without
camera data repeats the warm-up image (which shows that slot's state); the camera sensor is built
with (H, W) from --res W H and the Kit window with (W, H) (a non-square resolution, so a swap
fails); the contact sheet writes one PNG per pose after the documented renders; an unreadable
input exits 9 and an empty --t0/--t1 window exits 2, both before Kit and recorded in meta.json; a
FIFO without a reader exits 9, a failing video 1, a missing frame 6, a signal 130, each through
app.close(exit_code) and meta.json. The signal dispositions run_main installs are restored, and
every FIFO reader thread is joined, after every test.
"""
import contextlib
import csv
import hashlib
import io
import json
import os
import signal
import struct
import sys
import threading
import types
import unittest
import zlib
from unittest import mock

import support  # noqa: F401  (sys.path)

from rgisaac import recorder, replay_data, scene_isaac, scene_own, wire  # noqa: E402

replay = support.load_entry("rg_isaac_replay")

RES = (32, 16)                  # --res W H: small, and not square, so a W/H swap shows
RES_HW = (16, 32)               # (H, W): what the camera sensor must be built with
SIGNALS = tuple(getattr(signal, n) for n in ("SIGINT", "SIGTERM", "SIGHUP", "SIGPIPE")
                if hasattr(signal, n))


def code_of(t):
    """The fill byte the fake renderer gives the image of a state at sim time t."""
    return int(round(t * wire.VIDEO_RATE)) % 251 + 1


# ------------------------------------------------------------------------------ fakes
class FakeFrame:
    def __init__(self, res_hw, fill, shape=None, dtype="uint8"):
        h, w = res_hw
        self.shape = (h, w, 3) if shape is None else shape
        self.dtype = dtype
        n = 1
        for d in self.shape:
            n *= d
        self._data = bytes([fill % 256]) * n

    def tobytes(self):
        return self._data


class FakeArray:
    def __init__(self, frame):
        self.frame = frame

    def numpy(self):
        return self.frame


class FakeWorld:
    """The fake stage, Kit pump and camera: update() poses a state, render() makes the posed
    state (and the number of camera poses set) the camera's image, get_data() returns it at the
    resolution the sensor was built with (like CameraSensor: (height, width) -> (H, W, 3))."""

    def __init__(self, none_at=(), no_frame_after_pose=None, bad_shape=False, bad_at=()):
        self.latest = None
        self.rendered = None
        self.renders = 0
        self.reads = 0
        self.none_at = set(none_at)             # read numbers (1-based) that give no data
        self.no_frame_after_pose = no_frame_after_pose
        self.bad_shape = bad_shape
        self.bad_at = set(bad_at)               # read numbers (1-based) that give a wrong shape
        self.updates = []
        self.poses = []
        self.events = []
        self.renders_per_pose = []
        self.interrupt_at_update = None
        self.sensors = []

    # scene_isaac's documented functions
    def build(self, a, robot_mode=None):
        self.events.append(("build", robot_mode, a.env, a.robot, a.camera, tuple(a.res)))
        return types.SimpleNamespace(camera_path=wire.CAMERA_PRIM, camera=a.camera)

    def describe(self, h):
        return {"env": "warehouse", "robot": "differential_base", "robot_mode": "kinematic",
                "assets": [{"role": "env", "path": wire.ENV_ASSETS["warehouse"],
                            "license_sha256": None}], "asset_root": "/fake/assets"}

    def update(self, h, st, robot=True):
        if self.interrupt_at_update is not None and len(self.updates) == self.interrupt_at_update:
            raise KeyboardInterrupt
        self.latest = st
        self.updates.append(st)
        self.events.append(("update", st["t"]))

    def set_camera_pose(self, h, eye, target):
        self.poses.append((list(eye), list(target)))
        self.renders_per_pose.append(0)
        self.events.append(("pose", len(self.poses)))

    # Kit
    def play(self, *, commit=True):
        self.events.append(("play", commit))

    def render(self):
        self.renders += 1
        if self.renders_per_pose:
            self.renders_per_pose[-1] += 1
        self.rendered = (self.latest, len(self.poses))

    @staticmethod
    def get_version():
        return ("6.2.0", "", "", "6", "2", "0", "", "")

    # the sensor
    def make_sensor(self, camera_path, res_hw, **kw):
        self.events.append(("sensor", camera_path, tuple(res_hw)))
        sensor = FakeSensor(self, tuple(res_hw))
        self.sensors.append(sensor)
        return sensor

    def get_data(self, res_hw):
        self.reads += 1
        if self.rendered is None or self.reads in self.none_at:
            return None, {}
        st, n_poses = self.rendered
        if self.no_frame_after_pose is not None and n_poses >= self.no_frame_after_pose:
            return None, {}
        fill = 100 + n_poses if st is None or self.poses else code_of(st["t"])
        bad = self.bad_shape or self.reads in self.bad_at
        shape = (res_hw[0], res_hw[1], 4) if bad else None
        return FakeArray(FakeFrame(res_hw, fill, shape=shape)), {}


class FakeSensor:
    def __init__(self, world, res_hw):
        self.world = world
        self.res_hw = res_hw                    # (height, width), as CameraSensor takes it
        self.detached = []

    def get_data(self, annotator):
        assert annotator == wire.CAMERA_ANNOTATOR
        return self.world.get_data(self.res_hw)

    def detach_annotators(self, names):
        self.detached.append(list(names))


def install_kit(test, world):
    """Fake isaacsim modules, scene_isaac functions and the sensor builder for one test."""
    names = ("isaacsim", "isaacsim.core", "isaacsim.core.experimental",
             "isaacsim.core.experimental.utils", "isaacsim.core.experimental.utils.app",
             "isaacsim.core.rendering_manager", "isaacsim.core.version")
    mods = {n: types.ModuleType(n) for n in names}
    for n in names[1:]:
        parent, _dot, child = n.rpartition(".")
        setattr(mods[parent], child, mods[n])
    mods["isaacsim"].SimulationApp = support.FakeKitApp
    mods["isaacsim.core.experimental.utils.app"].play = world.play
    mods["isaacsim.core.rendering_manager"].RenderingManager = type(
        "RenderingManager", (), {"render": staticmethod(world.render)})
    mods["isaacsim.core.version"].get_version = world.get_version
    support.FakeKitApp.instances = []
    patches = [mock.patch.dict(sys.modules, mods),
               mock.patch.object(scene_isaac, "build", world.build),
               mock.patch.object(scene_isaac, "describe", world.describe),
               mock.patch.object(scene_isaac, "update", world.update),
               mock.patch.object(scene_isaac, "set_camera_pose", world.set_camera_pose),
               mock.patch.object(recorder, "make_sensor", world.make_sensor)]
    for p in patches:
        p.start()
        test.addCleanup(p.stop)


# ------------------------------------------------------------------------------ inputs
def write_gate_csv(path, steps, scenario="slowdown"):
    """A gate CSV of `steps` rows whose robot moves along x (amr_sim's header and meta keys)."""
    meta = dict.fromkeys(wire.AMR_GATE_META_KEYS)
    meta.update({"scenario": scenario, "guard": True, "dt": 0.1,
                 "attack": None if scenario == "none" else list(wire.ATTACK_WINDOW_S),
                 "actuation": "gate", "motion": "legacy", "seed": 1, "summary": {}})
    with open(path, "w", newline="") as f:
        f.write(wire.CSV_META_PREFIX + json.dumps(meta) + "\n")
        w = csv.writer(f)
        w.writerow(wire.AMR_GATE_CSV_COLUMNS)
        for k in range(steps):
            v = dict.fromkeys(wire.AMR_GATE_CSV_COLUMNS, 0)
            v.update({"t": round(k * 0.1, 3), "x": round(1.0 + 0.05 * k, 4), "y": 1.0,
                      "theta": 0.0, "v": 0.5, "nearest_m": 4.0, "range_m": 4.0,
                      "source": "fleet_planner", "goal_x": 6, "goal_y": 1.5,
                      "decision": "ACCEPT", "reason": "-", "p0_x": 11.0, "p0_y": 2.8,
                      "p1_x": 6.15, "p1_y": 9.0, "p2_x": 1.0, "p2_y": 5.0, "gate_state": 1})
            w.writerow([v[c] for c in wire.AMR_GATE_CSV_COLUMNS])
    return path


def write_state50(path, runs):
    """state50.jsonl with one run per (run id, substeps) entry."""
    with open(path, "wb") as f:
        for run, substeps in runs:
            for j in range(substeps):
                rec = wire.rgs1_record(
                    run=run, seq=j + 1, k=j // 5, j=j, x=1.0 + 0.01 * j, y=1.0, th=0.0,
                    v_robot=0.5, vx=0.5, wz=0.0, why="PASS", applied=True, gate=1, out=0, latch=0,
                    fresh=2, dec="ACCEPT", reason="-", range_m=4.0, nearest=4.0,
                    people=[(11.0, 2.8), (6.15, 9.0), (1.0, 5.0)], goal=(6, 1.5), attack=False,
                    collision=False, keepout=False, scenario="none")
                f.write(wire.rgs1_encode(rec) + b"\n")
    return path


class FifoReader:
    """The ffmpeg side of a FIFO: opened before the tool (so the tool's non-blocking open finds
    a reader), read in a thread until the writer closes it. Before any writer came, a read
    returns end of file at once; the thread then waits (up to join()) instead of closing.
    Tests create it with ReplayMainTests.fifo_reader, which also joins it at cleanup (so a test
    whose main() raised never leaves the thread polling); the thread is a daemon as a backstop.
    join() may be called again."""

    def __init__(self, path, stop_after=None):
        os.mkfifo(path)
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        os.set_blocking(self.fd, True)
        self.data = bytearray()
        self.stop_after = stop_after            # bytes to read before closing (ffmpeg dies)
        self.wrote = False                      # a writer delivered at least one byte
        self.done = threading.Event()           # the tool has ended: end of file is final
        self.thread = threading.Thread(target=self._run, name="test-fifo-reader", daemon=True)
        self.thread.start()

    def _run(self):
        final = False                           # done was seen: the next end of file is final
        with os.fdopen(self.fd, "rb", buffering=0) as f:
            while True:
                want = 1 << 16
                if self.stop_after is not None:
                    want = min(want, self.stop_after - len(self.data))
                    if want <= 0:
                        return
                chunk = f.read(want)
                if chunk:
                    self.wrote = True
                    self.data.extend(chunk)
                    continue
                if self.wrote or final:
                    return
                final = self.done.wait(0.005)   # then one more read drains what was written

    def join(self):
        self.done.set()
        self.thread.join(20)
        assert not self.thread.is_alive(), "the FIFO reader never saw the end of the video"


def read_rows(path):
    with open(path, newline="") as f:
        return list(csv.reader(f))[1:]


def sha256(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


# ============================================================================== pure helpers
class HelperTests(unittest.TestCase):
    def test_check_poses(self):
        good = [{"name": "C1", "eye": [0, 0, 5], "target": [1, 1, 0], "note": "x"}]
        self.assertEqual(replay.check_poses(good),
                         [{"name": "C1", "eye": [0.0, 0.0, 5.0], "target": [1.0, 1.0, 0.0]}])
        self.assertEqual(replay.check_poses(scene_own.contact_poses())[0]["name"], "C1")
        bad = [[], "C1", [1], [{"name": "a b", "eye": [0, 0, 1], "target": [0, 0, 0]}],
               [{"name": "a", "eye": [0, 0], "target": [0, 0, 0]}],
               [{"name": "a", "eye": [0, 0, float("nan")], "target": [0, 0, 0]}],
               [{"name": "a", "eye": [0, 0, True], "target": [0, 0, 0]}],
               [{"name": "a", "eye": [0, 0, 1], "target": [0, 0, 1]}],
               [{"name": "A", "eye": [0, 0, 1], "target": [0, 0, 0]},
                {"name": "a", "eye": [0, 0, 2], "target": [0, 0, 0]}]]
        for poses in bad:
            with self.subTest(poses=poses), self.assertRaises(ValueError):
                replay.check_poses(poses)

    def test_plan_frames_and_the_contact_time(self):
        with support.temp_dir() as tmp:
            tracks, records = replay.read_inputs(
                [write_gate_csv(os.path.join(tmp, "a.csv"), 11),
                 write_state50(os.path.join(tmp, "state50.jsonl"), [(5, 25), (6, 10)])],
                "auto", replay_data)
        self.assertEqual([t.segment for t in tracks], ["i1.slowdown", "i2.none", "i3.none"])
        self.assertEqual([r["kind"] for r in records], ["run_csv", "state50"])
        self.assertEqual([r["rows"] for r in records], [11, 35])
        plan = replay.plan_frames(tracks, 0.0, None, replay_data, wire)
        self.assertEqual([len(s) for _t, s in plan], [26, 13, 5])
        self.assertEqual(plan[1][1][:2], [0.02, 0.06])
        plan = replay.plan_frames(tracks, 0.1, 0.2, replay_data, wire)
        self.assertEqual([s for _t, s in plan], [[0.1, 0.14, 0.18]] * 2 + [[0.1, 0.14, 0.18]])
        with self.assertRaises(wire.ExitError) as cm:
            replay.plan_frames(tracks, 0.3, None, replay_data, wire)     # i3 ends at 0.2 s
        self.assertEqual(cm.exception.code, wire.EXIT_USAGE)
        self.assertEqual(replay.contact_time(tracks[0], 0.0, None, wire), 0.5)
        self.assertEqual(replay.contact_time(tracks[0], 0.2, 0.4, wire), 0.30000000000000004)
        with self.assertRaises(wire.ExitError):
            replay.contact_time(tracks[0], 2.0, None, wire)

    def test_wait_for_room(self):
        clock = support.FakeClock()
        depth = wire.QUEUE_DEPTH

        class Rec:
            def __init__(self, backlog, failed=False):
                self.backlog = list(backlog)
                self.failed = failed

            def counters(self):
                q = self.backlog.pop(0) if len(self.backlog) > 1 else self.backlog[0]
                return {"frames_queued": q, "video_failed": self.failed}

        replay.wait_for_room(Rec([depth - 1]), wire, clock=clock, sleep=clock.sleep)
        self.assertEqual(clock.sleeps, [])          # room at once
        replay.wait_for_room(Rec([depth, depth, depth - 1]), wire, clock=clock, sleep=clock.sleep)
        self.assertEqual(len(clock.sleeps), 2)      # waited until the writer took one frame
        replay.wait_for_room(Rec([depth], failed=True), wire, clock=clock, sleep=clock.sleep)
        with self.assertRaises(wire.ExitError) as cm:
            replay.wait_for_room(Rec([depth]), wire, stall_s=1.0, poll_s=0.25, clock=clock,
                                 sleep=clock.sleep)
        self.assertEqual(cm.exception.code, wire.EXIT_ERROR)
        # progress every 1.0 s with a 1.0 s stall limit: each shrink of the backlog restarts it
        slow = Rec([depth + 1, depth + 1, depth, depth, depth - 1])
        replay.wait_for_room(slow, wire, stall_s=1.0, poll_s=0.5, clock=clock, sleep=clock.sleep)


# ============================================================================== main()
@support.needs("rgisaac.cli", "rgisaac.paths")
class ReplayMainTests(unittest.TestCase):
    def setUp(self):
        self.saved = {s: signal.getsignal(s) for s in SIGNALS}
        self.addCleanup(self.restore_signals)
        self.tmp_ctx = support.temp_dir()
        self.tmp = self.tmp_ctx.__enter__()
        self.addCleanup(self.tmp_ctx.__exit__, None, None, None)
        self.out = os.path.join(self.tmp, "take")
        self.stderr = ""

    def restore_signals(self):
        for s, h in self.saved.items():
            signal.signal(s, h)

    def main(self, *argv):
        err, out = io.StringIO(), io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(out):
            rc = replay.main([str(a) for a in argv])
        self.stderr = err.getvalue()
        self.stdout = out.getvalue()
        return rc

    def meta(self):
        with open(os.path.join(self.out, wire.FILE_META)) as f:
            return json.load(f)

    def video_args(self, inputs, fifo, *extra):
        return list(inputs) + ["--source", "evidence", "--outdir", self.out, "--video", fifo,
                               "--res", RES[0], RES[1]] + list(extra)

    def fifo_reader(self, path, **kw):
        """A FifoReader that is joined at cleanup whatever happens in the test."""
        reader = FifoReader(path, **kw)
        self.addCleanup(reader.join)
        return reader

    def test_a_video_has_one_frame_per_slot_in_order(self):
        world = FakeWorld()
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "sim5_slowdown.csv"), 11)
        fifo = os.path.join(self.tmp, wire.OFFLINE_VIDEO["fifo"])
        reader = self.fifo_reader(fifo)
        rc = self.main(*self.video_args([csv_in], fifo))
        reader.join()
        self.assertEqual(rc, 0, self.stderr)
        app, = support.FakeKitApp.instances
        self.assertEqual(app.closes, [0])
        self.assertEqual(app.config, wire.kit_config(wire.OFFLINE_RENDERER, RES, 16, extra_args=[
            "--/rtx/post/dlss/execMode=%d" % wire.OFFLINE_DLSS_MODE]))
        self.assertEqual((app.config["width"], app.config["height"]), (32, 16))   # --res W H
        self.assertEqual(world.sensors[0].res_hw, (16, 32))     # CameraSensor takes (H, W)
        self.assertIn(("sensor", wire.CAMERA_PRIM, RES_HW), world.events)
        slots = replay_data.frame_times(0.0, 1.0)
        self.assertEqual(len(slots), 26)
        frame = wire.frame_bytes(RES_HW)
        self.assertEqual(len(reader.data), 26 * frame)
        for n, t in enumerate(slots):               # each image is that slot's state, in order
            self.assertEqual(reader.data[n * frame:(n + 1) * frame], bytes([code_of(t)]) * frame)
        track = replay_data.read_run_csv(csv_in)
        self.assertEqual([st["t"] for st in world.updates], [0.0] + slots)
        self.assertEqual(world.updates[1:], [track.at(t) for t in slots])   # deterministic
        self.assertEqual(world.events[0], ("build", "kinematic", "warehouse", "differential_base",
                                           "C1", RES))
        self.assertEqual(world.events[1], ("play", True))
        self.assertEqual(world.renders, wire.WARMUP_FRAMES + 26)
        rows = read_rows(os.path.join(self.out, wire.FILE_FRAMES))
        self.assertEqual(rows, [[str(n), "grab", "%.3f" % t, "i1.slowdown"]
                                for n, t in enumerate(slots)])
        meta = self.meta()
        self.assertEqual(tuple(meta), wire.META_KEYS)
        self.assertEqual((meta["exit_code"], meta["tier"], meta["tool"]), (0, "f1", replay.PROG))
        self.assertEqual(meta["inputs"], [{"path": os.path.abspath(csv_in), "kind": "run_csv",
                                           "sha256": sha256(csv_in), "rows": 11}])
        self.assertEqual(meta["labels"], list(wire.labels_for("evidence", offline=True)))
        self.assertEqual(meta["segments"], [{
            "segment": "i1.slowdown", "first_frame": 0, "last_frame": 25, "sim_t_first": 0.0,
            "sim_t_last": 1.0, "frames_written": 26, "frames_repeated": 0, "frames_held": 0,
            "frames_dropped": 0}])
        rec = meta["recording"]
        self.assertEqual((rec["frames_written"], rec["frames_dropped"], rec["frames_discarded"],
                          rec["video_failed"], rec["video"], rec["first_frame"]),
                         (26, 0, 0, False, fifo, [16, 32, 3]))
        self.assertEqual((meta["isaacsim_version"], meta["asset_root"], meta["res_hw"],
                          meta["renderer"], meta["camera"]),
                         ("6.2.0", "/fake/assets", list(RES_HW), wire.OFFLINE_RENDERER, "C1"))
        self.assertEqual(meta["counters"]["frame_slots"], 26)
        with open(os.path.join(self.out, wire.FILE_TOOL_PID)) as f:
            self.assertEqual(f.read(), "%d\n" % os.getpid())
        self.assertIn("video: 26 frames in 1 segments", self.stderr)

    def test_several_inputs_and_a_window(self):
        world = FakeWorld()
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "kill9.csv"), 31, scenario="none")
        jsonl = write_state50(os.path.join(self.tmp, "state50.jsonl"), [(11, 60), (12, 60)])
        fifo = os.path.join(self.tmp, wire.OFFLINE_VIDEO["fifo"])
        reader = self.fifo_reader(fifo)
        rc = self.main(*self.video_args([csv_in, jsonl], fifo, "--t0", "0.5", "--t1", "1.0"))
        reader.join()
        self.assertEqual(rc, 0, self.stderr)
        rows = read_rows(os.path.join(self.out, wire.FILE_FRAMES))
        self.assertEqual([r[3] for r in rows], ["i1.none"] * 13 + ["i2.none"] * 13
                         + ["i3.none"] * 13)
        self.assertEqual([r[2] for r in rows[:2]], ["0.500", "0.540"])
        self.assertEqual(len(reader.data), 39 * wire.frame_bytes(RES_HW))
        meta = self.meta()
        self.assertEqual([s["segment"] for s in meta["segments"]],
                         ["i1.none", "i2.none", "i3.none"])
        self.assertEqual([s["first_frame"] for s in meta["segments"]], [0, 13, 26])
        self.assertEqual([i["kind"] for i in meta["inputs"]], ["run_csv", "state50"])
        self.assertEqual([t["run"] for t in meta["counters"]["tracks"]], [None, 11, 12])

    def test_no_camera_data_repeats_the_previous_image(self):
        world = FakeWorld(none_at={3})              # read 1: warm-up; 2, 3: slots 0 and 1
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 3)
        fifo = os.path.join(self.tmp, "render.fifo")
        reader = self.fifo_reader(fifo)
        rc = self.main(*self.video_args([csv_in], fifo))
        reader.join()
        self.assertEqual(rc, 0, self.stderr)
        rows = read_rows(os.path.join(self.out, wire.FILE_FRAMES))
        self.assertEqual([r[1:3] for r in rows[:3]], [["grab", "0.000"], ["repeat", "0.000"],
                                                      ["grab", "0.080"]])
        frame = wire.frame_bytes(RES_HW)
        self.assertEqual(reader.data[frame:2 * frame], bytes([code_of(0.0)]) * frame)
        self.assertEqual(self.meta()["recording"]["none_data"], 1)
        self.assertIn("1 frame slots repeat the previous image", self.stderr)

    def test_no_camera_data_for_the_first_slot_repeats_the_warm_up_image(self):
        # The warm-up shows the first slot's state, so the first slot repeats that checked image
        # (its sim time unknown to the recorder: nan) and the video still has every slot.
        world = FakeWorld(none_at={2})              # read 1: warm-up; read 2: slot 0
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 3)
        fifo = os.path.join(self.tmp, "render.fifo")
        reader = self.fifo_reader(fifo)
        rc = self.main(*self.video_args([csv_in], fifo))
        reader.join()
        self.assertEqual(rc, 0, self.stderr)
        slots = replay_data.frame_times(0.0, 0.2)
        rows = read_rows(os.path.join(self.out, wire.FILE_FRAMES))
        self.assertEqual(rows, [["0", "repeat", "nan", "i1.slowdown"]]
                         + [[str(n), "grab", "%.3f" % t, "i1.slowdown"]
                            for n, t in enumerate(slots) if n])
        frame = wire.frame_bytes(RES_HW)
        self.assertEqual(bytes(reader.data), b"".join(bytes([code_of(t)]) * frame
                                                      for t in slots))
        meta = self.meta()
        self.assertEqual((meta["recording"]["none_data"], meta["recording"]["frames_dropped"],
                          meta["recording"]["frames_written"]), (1, 0, len(slots)))
        self.assertEqual((meta["segments"][0]["sim_t_first"], meta["segments"][0]["sim_t_last"]),
                         (None, 0.2))
        self.assertIn("1 frame slots repeat the previous image", self.stderr)

    def test_a_fifo_without_a_reader_exits_9_through_kit(self):
        world = FakeWorld()
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 3)
        fifo = os.path.join(self.tmp, "render.fifo")
        os.mkfifo(fifo)
        rc = self.main(*self.video_args([csv_in], fifo))
        self.assertEqual(rc, wire.EXIT_SETUP)
        self.assertEqual(support.FakeKitApp.instances[0].closes, [wire.EXIT_SETUP])
        meta = self.meta()
        self.assertEqual(meta["exit_code"], wire.EXIT_SETUP)
        self.assertTrue(meta["recording"]["video_failed"])
        self.assertEqual(world.renders, 0)          # nothing rendered for a lost video

    def test_ffmpeg_going_away_exits_1(self):
        world = FakeWorld()
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 31)
        fifo = os.path.join(self.tmp, "render.fifo")
        reader = self.fifo_reader(fifo, stop_after=5 * wire.frame_bytes(RES_HW))
        rc = self.main(*self.video_args([csv_in], fifo))
        reader.join()
        self.assertEqual(rc, wire.EXIT_ERROR, self.stderr)
        meta = self.meta()
        self.assertEqual(meta["exit_code"], wire.EXIT_ERROR)
        self.assertTrue(meta["recording"]["video_failed"])
        self.assertGreaterEqual(meta["recording"]["frames_written"], 5)
        self.assertIn("broken pipe", self.stderr)

    def test_a_wrong_first_frame_exits_6(self):
        world = FakeWorld(bad_shape=True)
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 3)
        fifo = os.path.join(self.tmp, "render.fifo")
        reader = self.fifo_reader(fifo)
        rc = self.main(*self.video_args([csv_in], fifo))
        reader.join()
        self.assertEqual(rc, wire.EXIT_FIRST_FRAME)
        self.assertEqual(self.meta()["exit_code"], wire.EXIT_FIRST_FRAME)
        self.assertEqual(bytes(reader.data), b"")

    def test_a_wrong_frame_after_the_warm_up_exits_1(self):
        world = FakeWorld(bad_at={3})               # read 1: warm-up; 2, 3: slots 0 and 1
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 3)
        fifo = os.path.join(self.tmp, "render.fifo")
        reader = self.fifo_reader(fifo)
        rc = self.main(*self.video_args([csv_in], fifo))
        reader.join()
        self.assertEqual(rc, wire.EXIT_ERROR, self.stderr)
        frame = wire.frame_bytes(RES_HW)
        self.assertEqual(len(reader.data), 6 * frame)           # every slot, still aligned
        self.assertEqual(reader.data[frame:2 * frame], bytes([code_of(0.0)]) * frame)
        meta = self.meta()
        self.assertEqual((meta["exit_code"], meta["recording"]["write_errors"]), (1, 1))
        self.assertIn("write errors 1", self.stderr)

    def test_a_signal_during_the_render_exits_130(self):
        world = FakeWorld()
        world.interrupt_at_update = 5               # the 5th slot's update
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 11)
        fifo = os.path.join(self.tmp, "render.fifo")
        reader = self.fifo_reader(fifo)
        rc = self.main(*self.video_args([csv_in], fifo))
        reader.join()
        self.assertEqual(rc, wire.signal_exit_code(signal.SIGINT))
        meta = self.meta()
        self.assertEqual(meta["exit_code"], 130)
        self.assertEqual(meta["recording"]["frames_written"], 4)    # the cleanup recorded it
        self.assertEqual(len(read_rows(os.path.join(self.out, wire.FILE_FRAMES))), 4)
        self.assertEqual(len(reader.data), 4 * wire.frame_bytes(RES_HW))

    def test_the_contact_sheet(self):
        world = FakeWorld()
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 11)
        poses = [{"name": "C1", "eye": [-3, -4, 7.5], "target": [6, 5, 0]},
                 {"name": "wide_2", "eye": [0, 0, 9], "target": [6, 5, 0]}]
        pose_file = os.path.join(self.tmp, "poses.json")
        with open(pose_file, "w") as f:
            json.dump(poses, f)
        rc = self.main(csv_in, "--source", "evidence", "--outdir", self.out, "--contact-sheet",
                       "--poses", pose_file, "--res", RES[0], RES[1])
        self.assertEqual(rc, 0, self.stderr)
        self.assertEqual(world.poses, [([-3.0, -4.0, 7.5], [6.0, 5.0, 0.0]),
                                       ([0.0, 0.0, 9.0], [6.0, 5.0, 0.0])])
        self.assertEqual([st["t"] for st in world.updates], [0.5])   # the window's middle
        self.assertEqual(world.renders_per_pose, [wire.WARMUP_FRAMES,
                                                  replay.CONTACT_SETTLE_RENDERS])
        self.assertEqual(world.events.count(("sensor", wire.CAMERA_PRIM, RES_HW)), 1)
        for n, pose in enumerate(poses, 1):
            path = os.path.join(self.out, wire.CONTACT_DIR, pose["name"] + ".png")
            with open(path, "rb") as f:
                blob = f.read()
            self.assertEqual(blob[:8], b"\x89PNG\r\n\x1a\n")
            self.assertEqual(struct.unpack(">II", blob[16:24]), RES)    # IHDR: width, height
            row = b"\x00" + bytes([100 + n]) * (RES[0] * 3)            # filter 0, then W pixels
            self.assertEqual(zlib_rows(blob), row * RES[1])            # the image after pose n
        meta = self.meta()
        self.assertEqual(meta["exit_code"], 0)
        self.assertEqual(meta["counters"]["contact"]["stills"], 2)
        self.assertEqual(meta["counters"]["contact"]["sim_t"], 0.5)
        self.assertEqual(meta["res_hw"], list(RES_HW))
        self.assertEqual(world.sensors[0].detached, [[wire.CAMERA_ANNOTATOR]])
        self.assertFalse(os.path.exists(os.path.join(self.out, wire.FILE_FRAMES)))

    def test_the_default_poses_and_a_pose_without_a_frame(self):
        world = FakeWorld(no_frame_after_pose=2)
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 11)
        rc = self.main(csv_in, "--source", "evidence", "--outdir", self.out, "--contact-sheet",
                       "--res", RES[0], RES[1])
        self.assertEqual(rc, wire.EXIT_FIRST_FRAME)
        self.assertEqual(len(world.poses), 2)       # scene_own.contact_poses() order
        self.assertEqual(world.poses[0], (scene_own.contact_poses()[0]["eye"],
                                          scene_own.contact_poses()[0]["target"]))
        self.assertEqual(world.renders_per_pose[1],
                         wire.WARMUP_FRAMES + wire.WARMUP_EXTRA_MAX)   # the per-pose budget
        meta = self.meta()
        self.assertEqual((meta["exit_code"], meta["counters"]["contact"]["stills"]), (6, 1))

    def test_an_unreadable_input_exits_9_before_kit(self):
        world = FakeWorld()
        install_kit(self, world)
        bad = os.path.join(self.tmp, "bad.csv")
        with open(bad, "w") as f:
            f.write("not a run log\n")
        fifo = os.path.join(self.tmp, "render.fifo")
        rc = self.main(*self.video_args([bad], fifo))
        self.assertEqual(rc, wire.EXIT_SETUP)
        self.assertEqual(support.FakeKitApp.instances, [])          # Kit never started
        meta = self.meta()
        self.assertEqual(meta["exit_code"], wire.EXIT_SETUP)
        self.assertIsNotNone(meta["utc_end"])
        self.assertTrue(os.path.exists(os.path.join(self.out, wire.FILE_TOOL_PID)))
        self.assertIn("bad.csv", self.stderr)

    def test_a_body_module_that_cannot_be_imported_exits_9_before_kit(self):
        """The body's modules (amr_sim first) are imported before Kit, so run_main's assert_own
        covers them (test_contract checks the hand-over in a fresh interpreter)."""
        install_kit(self, FakeWorld())
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 11)
        with mock.patch.dict(sys.modules, {"amr_sim": None}):        # import amr_sim fails
            rc = self.main(*self.video_args([csv_in], os.path.join(self.tmp, "render.fifo")))
        self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
        self.assertEqual(support.FakeKitApp.instances, [])          # Kit never started
        self.assertEqual(self.meta()["exit_code"], wire.EXIT_SETUP)
        self.assertIn("cannot import the replay's modules", self.stderr)

    def test_an_empty_window_exits_2_before_kit(self):
        world = FakeWorld()
        install_kit(self, world)
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 11)
        rc = self.main(*self.video_args([csv_in], os.path.join(self.tmp, "render.fifo"),
                                        "--t0", "5"))
        self.assertEqual(rc, wire.EXIT_USAGE)
        self.assertEqual(support.FakeKitApp.instances, [])
        self.assertEqual(self.meta()["exit_code"], wire.EXIT_USAGE)

    def test_a_taken_outdir_exits_9_and_is_left_alone(self):
        world = FakeWorld()
        install_kit(self, world)
        os.makedirs(self.out)
        with open(os.path.join(self.out, wire.FILE_META), "w") as f:
            f.write("{\"other\": 1}\n")
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 3)
        rc = self.main(*self.video_args([csv_in], os.path.join(self.tmp, "render.fifo")))
        self.assertEqual(rc, wire.EXIT_SETUP)
        self.assertEqual(self.meta(), {"other": 1})
        self.assertFalse(os.path.exists(os.path.join(self.out, wire.FILE_TOOL_PID)))

    def test_usage_errors_and_help(self):
        self.assertEqual(self.main("--help"), 0)
        self.assertIn("Exit codes", self.stdout)
        csv_in = write_gate_csv(os.path.join(self.tmp, "a.csv"), 3)
        self.assertEqual(self.main(csv_in, "--source", "evidence", "--outdir", self.out),
                         wire.EXIT_USAGE)          # neither --video nor --contact-sheet
        self.assertFalse(os.path.exists(self.out))


def zlib_rows(blob):
    """The decompressed IDAT payload of a PNG made by recorder.write_png."""
    pos = 8
    while pos < len(blob):
        (n,) = struct.unpack(">I", blob[pos:pos + 4])
        if blob[pos + 4:pos + 8] == b"IDAT":
            return zlib.decompress(blob[pos + 8:pos + 8 + n])
        pos += 12 + n
    raise AssertionError("no IDAT chunk")


if __name__ == "__main__":
    unittest.main()
