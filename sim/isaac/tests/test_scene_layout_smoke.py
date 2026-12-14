"""Tests of smoke_g1.py without Isaac Sim: the report writer (one key per check, errors recorded
and the next check run, no timing values in report.json, atomic rewrites, write failures), the
plain-Python checks (sockets, signals: the self-SIGINT only while install_signals' handler is
still in place), the numeric frame comparison with its noise floor and latency verdict, the
kinematic verdict, and with fake Isaac modules the physics check's scene paths, the deps entries,
the calibration check's set-up order and verdict (the physx facts read before the drives), its
look run (the runner's tick order, the start state or the view drawn, the start drawn before
the noise renders so the first draw's change of our layer is no move, the verdict and what it
proposes, missing frames, the robot put back when the run raises) and its fidelity sub-step
(information only), the --physx-robot switches in every build, the stepping check's readings
(none between a step and its renders), and fresh()'s fabric reset; and main(): the pre-Kit
refusals (usage 2, output taken 9, no Kit started), a whole run of the Kit-free checks through
the real cli and paths modules with a fake `isaacsim` (meta.json, tool.pid, the three reports,
SimulationApp's config, exit 0 through app.close, the self-SIGINT arriving as
KeyboardInterrupt), the exit code 1 when the report cannot be written, and what main() hands to
paths.run_main (checked against a fake run_main).

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_scene_layout_smoke.py -v
"""
import ast
import hashlib
import json
import math
import os
import signal
import sys
import types
import unittest
from unittest import mock

import support  # noqa: F401  (sys.path)

from rgisaac import scene_own, wire, world2d  # noqa: E402

smoke = support.load_entry("smoke_g1")
SIGNALS = [getattr(signal, n) for n in ("SIGINT", "SIGTERM", "SIGHUP", "SIGPIPE") if hasattr(signal, n)]


def save_signals():
    return {s: signal.getsignal(s) for s in SIGNALS}


def restore_signals(saved):
    for s, h in saved.items():
        if h is not None:
            signal.signal(s, h)


def read_json(path):
    with open(path) as f:
        return json.load(f)


def read_text(path):
    with open(path) as f:
        return f.read()


# =============================================================================== the report
class ReportTests(unittest.TestCase):
    def setUp(self):
        self._dir = support.temp_dir()
        self.d = self._dir.__enter__()
        self.report = smoke.Report(self.d, header={"tool": "smoke_g1.py"})
        self.report.create()

    def tearDown(self):
        self._dir.__exit__(None, None, None)

    def files(self):
        return (read_json(os.path.join(self.d, wire.FILE_REPORT_JSON)),
                read_json(os.path.join(self.d, wire.FILE_BENCH_SMOKE)),
                read_text(os.path.join(self.d, wire.FILE_REPORT_TXT)))

    def test_create_claims_the_names(self):
        rep, bench, txt = self.files()
        self.assertEqual(rep, {})
        self.assertEqual(bench, {"v": 1})
        self.assertIn("no check", txt)
        with self.assertRaises(FileExistsError):
            smoke.Report(self.d).create()

    def test_a_failing_check_is_recorded_and_the_next_one_runs(self):
        def good(facts):
            facts["answer"] = (4, 2)
            facts["nan"] = float("nan")

        def bad(facts):
            facts["partial"] = True
            raise RuntimeError("the robot asset has no wheels")

        def setup(facts):
            raise wire.ExitError(wire.EXIT_SETUP, "the asset did not load")

        self.assertTrue(self.report.run("robot", good))
        self.assertFalse(self.report.run("occupancy", bad))
        self.assertFalse(self.report.run("camera", setup))
        rep, bench, txt = self.files()
        self.assertEqual(list(rep), ["robot", "occupancy", "camera"])
        for r in rep.values():
            self.assertEqual(set(r), {"ok", "facts", "error"})
        self.assertEqual(rep["robot"], {"ok": True, "facts": {"answer": [4, 2], "nan": "nan"},
                                        "error": None})
        self.assertEqual(rep["occupancy"]["facts"], {"partial": True})
        self.assertEqual(rep["occupancy"]["error"], "RuntimeError: the robot asset has no wheels")
        self.assertEqual(rep["camera"]["error"], "exit 9 (setup): the asset did not load")
        self.assertEqual(set(bench["checks"]), {"robot", "occupancy", "camera"})
        self.assertIn("== occupancy: FAILED", txt)
        self.assertIn("traceback:", txt)
        self.assertIn("== robot: OK", txt)
        self.assertIn("== bench (information only)", txt)
        self.assertEqual([n for n in os.listdir(self.d) if ".tmp" in n], [])

    def test_an_interrupt_is_recorded_and_raised(self):
        def interrupted(facts):
            facts["before"] = 1
            raise KeyboardInterrupt

        with self.assertRaises(KeyboardInterrupt):
            self.report.run("camera", interrupted)
        rep, _bench, _txt = self.files()
        self.assertEqual(rep["camera"]["ok"], False)
        self.assertIn("interrupted", rep["camera"]["error"])
        self.assertEqual(rep["camera"]["facts"], {"before": 1})

    def test_a_failed_sub_step_keeps_its_traceback_in_the_text_report(self):
        s = smoke.Smoke(types.SimpleNamespace(envs=[], robots=[]), self.report, {}, {})
        s.current = "robot"

        def check(facts):
            s.sub(facts, "asset", lambda: 1 / 0)
            s.sub(facts, "build", lambda: "built")
            s.finish(facts)

        self.assertFalse(self.report.run("robot", check))
        rep, _bench, txt = self.files()
        self.assertEqual(rep["robot"]["facts"]["build"], "built")
        self.assertIn("ZeroDivisionError", rep["robot"]["facts"]["asset_error"])
        self.assertIn("traceback of robot.asset:", txt)
        self.assertIn("1 / 0", txt)
        self.assertNotIn("traceback", json.dumps(rep))

    def test_blocks_go_to_the_text_report_only(self):
        self.report.block("occupancy map: warehouse", ["#..", "legend: x"])
        self.report.run("deps", lambda facts: None)
        rep, _bench, txt = self.files()
        self.assertIn("== occupancy map: warehouse", txt)
        self.assertNotIn("occupancy map", json.dumps(rep))

    def test_a_failed_write_is_reported(self):
        with open(os.devnull, "w") as null, mock.patch("sys.stderr", null), \
                mock.patch.object(wire, "write_json_atomic", side_effect=OSError("disk full")):
            self.assertFalse(self.report.write())
        self.assertTrue(self.report.write_failed)

    def test_the_timing_check_puts_only_the_bench_name_into_report_json(self):
        """In the source: check_timing assigns nothing to facts but facts["bench"]; its numbers
        go to report.bench (bench_smoke.json)."""
        with open(os.path.join(support.ISAAC_DIR, "smoke_g1.py")) as f:
            tree = ast.parse(f.read())
        fn = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "check_timing"][0]
        keys = []
        for node in ast.walk(fn):
            if isinstance(node, ast.Subscript) and isinstance(node.value, ast.Name) \
                    and node.value.id == "facts":
                keys.append(ast.literal_eval(node.slice))
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) \
                    and isinstance(node.func.value, ast.Name) and node.func.value.id == "facts":
                self.fail("check_timing calls facts.%s" % node.func.attr)
        self.assertEqual(keys, ["bench"])
        self.assertEqual(smoke.TIMING_ITERATIONS > 0, True)


class HelperTests(unittest.TestCase):
    def test_jsonable(self):
        class Thing:
            def __str__(self):
                return "thing"
        x = {1: (1, 2.5), "s": {3, 1}, "f": float("inf"), "o": Thing(), "n": None, "b": True,
             "nested": [[float("nan")]]}
        got = smoke.jsonable(x)
        self.assertEqual(json.loads(json.dumps(got, allow_nan=False)), got)
        self.assertEqual(got, {"1": [1, 2.5], "s": [1, 3], "f": "inf", "o": "thing", "n": None,
                               "b": True, "nested": [["nan"]]})

    @support.needs_numpy
    def test_jsonable_numpy(self):
        import numpy as np
        got = smoke.jsonable({"a": np.zeros((2, 2), dtype=np.uint8), "s": np.float32(1.5),
                              "i": np.int64(7)})
        self.assertEqual(got, {"a": [[0, 0], [0, 0]], "s": 1.5, "i": 7})

    def test_stats(self):
        self.assertEqual(smoke.stats_ms([]), {"n": 0, "p50_ms": None, "p99_ms": None, "max_ms": None})
        s = smoke.stats_ms([i / 1000.0 for i in range(1, 101)])
        self.assertEqual(s, {"n": 100, "p50_ms": 50.0, "p99_ms": 99.0, "max_ms": 100.0})

    def test_describe_error(self):
        self.assertEqual(smoke.describe_error(wire.ExitError(wire.EXIT_FIRST_FRAME, "no frame")),
                         "exit 6 (first-frame): no frame")
        self.assertEqual(smoke.describe_error(ValueError("x")), "ValueError: x")

    def test_signal_snapshot(self):
        snap = smoke.signal_snapshot()
        for name in smoke.SMOKE_SIGNALS:
            if getattr(signal, name, None) is None:
                continue
            self.assertIn(snap[name]["python"].split(" ")[0].split(".")[0],
                          ("SIG_DFL", "SIG_IGN", "None", "signal", "rgisaac", "unittest", "_signal",
                           "builtins", "?") + tuple(sys.modules))
            if sys.platform.startswith("linux"):
                self.assertIsInstance(snap[name]["c_handler"], str)
            else:
                self.assertIsNone(snap[name]["c_handler"])
        self.assertEqual(snap["SIGINT"]["python"], smoke._handler_name(signal.getsignal(signal.SIGINT)))
        self.assertEqual(smoke._handler_name(signal.SIG_IGN), "SIG_IGN")
        self.assertEqual(smoke._handler_name(signal.SIG_DFL), "SIG_DFL")
        json.dumps(snap, allow_nan=False)

    def test_sockets(self):
        facts, bench = {}, {}
        if sys.platform.startswith("linux"):
            smoke.socket_facts(facts, bench)
            self.assertTrue(facts["kernel_stamp"])
            self.assertIn("stamp_age_ms", bench["sockets"])
        else:
            with self.assertRaises(RuntimeError):
                smoke.socket_facts(facts, bench)
            self.assertIsNone(facts["kernel_stamp"])
        self.assertEqual(facts["rcvbuf_requested"], wire.RCVBUF_REQUEST)
        self.assertGreater(facts["rcvbuf_effective"], 0)
        self.assertNotIn("stamp_age_ms", facts)              # timing stays in the bench

    def test_the_synthetic_scene_state_is_complete(self):
        s = smoke.Smoke(types.SimpleNamespace(envs=[], robots=[]), None, {}, {})
        st = s.scene_state(3.0, 2.0, 0.5, scenario="scene_text")
        self.assertEqual(set(st), set(wire.SCENE_KEYS))
        scene_own.check_state(st)
        self.assertEqual(wire.halo(st["gate"], st["out"]), "green")
        self.assertAlmostEqual(st["nearest"], min(math.hypot(px - 3.0, py - 2.0) for px, py in st["people"]))
        self.assertEqual(s.env0(), "none")
        self.assertIsNone(s.physx_robot())
        s.a = types.SimpleNamespace(envs=["warehouse"], robots=["primitive", "nova_carter"])
        self.assertEqual((s.env0(), s.physx_robot()), ("warehouse", "primitive"))
        self.assertEqual(s.asset_robot(), "nova_carter")
        s.a.robots = ["nova_carter", "differential_base"]
        self.assertEqual((s.physx_robot(), s.asset_robot()), ("differential_base", "differential_base"))

    def test_every_build_gets_the_physx_robot_switches(self):
        """ns() carries --physx-robot (parse_smoke always sets it); build uses it only for our
        primitive robot in robot mode physx (scene_isaac.physx_switches_of)."""
        from rgisaac import scene_isaac
        twin = wire.physx_robot_switches([("look", "twin")])
        s = smoke.Smoke(types.SimpleNamespace(envs=[], robots=["primitive"], physx_robot=twin),
                        None, {}, {})
        a = s.ns("none", "primitive", "physx")
        self.assertEqual((a.physx_robot, a.res, a.camera), (twin, smoke.KIT_RES, "C1"))
        self.assertEqual(scene_isaac.physx_switches_of(a, a.robot, "physx"), twin)
        for robot, model, mode in (("primitive", "legacy", "kinematic"),
                                   ("differential_base", "physx", "physx")):
            b = s.ns("none", robot, model)
            self.assertEqual(b.physx_robot, twin)
            self.assertIsNone(scene_isaac.physx_switches_of(b, robot, mode))
        s.a = types.SimpleNamespace(envs=[], robots=["primitive"])     # a namespace without it
        a = s.ns("none", "primitive", "physx")
        self.assertIsNone(a.physx_robot)
        self.assertEqual(scene_isaac.physx_switches_of(a, a.robot, "physx"),
                         wire.PHYSX_ROBOT_DEFAULTS)


# =============================================================================== frames
@support.needs_numpy
class FrameCompareTests(unittest.TestCase):
    """Frames are compared numerically against a noise floor: an unchanged scene that renders to
    other bytes (anti-aliasing) is not a change; a moved object is."""

    def frames(self):
        import numpy as np
        rng = np.random.default_rng(7)
        base = rng.integers(40, 200, size=(72, 128, 3), dtype=np.uint8)
        noisy = (base.astype(np.int16) + rng.integers(-3, 4, size=base.shape)).astype(np.uint8)
        moved = noisy.copy()
        moved[10:30, 20:60] = 255                                   # a body in a new place
        return base, noisy, moved

    def test_frame_delta(self):
        import numpy as np
        base, noisy, moved = self.frames()
        self.assertEqual(smoke.frame_delta(base, base), {"mad": 0.0, "changed": 0.0})
        d = smoke.frame_delta(noisy, moved)
        self.assertAlmostEqual(d["changed"], 20 * 40 / (72 * 128), places=5)
        self.assertGreater(d["mad"], 0.0)
        rgba = np.concatenate([base, np.zeros(base.shape[:2] + (1,), np.uint8)], axis=2)
        other = rgba.copy()
        other[:, :, 3] = 255                                        # alpha is ignored
        self.assertEqual(smoke.frame_delta(rgba, other)["changed"], 0.0)
        self.assertIsNone(smoke.frame_delta(None, base))
        self.assertIsNone(smoke.frame_delta(base, None))
        for a, b in ((base, base[:10]), (base[:, :, 0], base[:, :, 0]), (base[:, :, :2], base[:, :, :2])):
            with self.assertRaises(ValueError):
                smoke.frame_delta(a, b)

    def test_noise_is_not_a_change_but_a_move_is(self):
        base, noisy, moved = self.frames()
        self.assertNotEqual(hashlib.sha1(base.tobytes()).digest(),      # what a hash compare saw
                            hashlib.sha1(noisy.tobytes()).digest())
        floor = smoke.noise_floor([smoke.frame_delta(base, noisy), None])
        self.assertIsNotNone(floor)
        self.assertFalse(smoke.changed(smoke.frame_delta(base, noisy), floor))
        self.assertTrue(smoke.changed(smoke.frame_delta(noisy, moved), floor))
        self.assertIsNone(smoke.noise_floor([None]))
        self.assertIsNone(smoke.changed(None, floor))
        self.assertIsNone(smoke.changed({"mad": 0.0, "changed": 0.0}, None))
        # the floor scales the threshold; a tiny change never counts
        self.assertFalse(smoke.changed({"mad": 1.0, "changed": 0.01}, 0.005))
        self.assertTrue(smoke.changed({"mad": 1.0, "changed": 0.03}, 0.005))
        self.assertFalse(smoke.changed({"mad": 1.0, "changed": smoke.CHANGE_MIN_FRACTION}, 0.0))

    def test_latency_verdict(self):
        big, small, none = {"mad": 9, "changed": 0.05}, {"mad": 0.1, "changed": 0.0001}, None
        self.assertEqual(smoke.latency_verdict(big, small, 0.0001), 0)      # the current frame
        self.assertEqual(smoke.latency_verdict(small, big, 0.0001), 1)      # one render late
        self.assertEqual(smoke.latency_verdict(small, small, 0.0001), "never")
        self.assertEqual(smoke.latency_verdict(big, big, 0.0001), "unclear")
        settling = {"mad": 1, "changed": 0.005}                              # anti-aliasing settles
        self.assertEqual(smoke.latency_verdict(big, settling, 0.0001), 0)
        self.assertEqual(smoke.latency_verdict(none, big, 0.0001), "unclear")
        self.assertEqual(smoke.latency_verdict(big, small, None), "unclear")


class KinematicVerdictTests(unittest.TestCase):
    def poses(self, root=(3.0, 2.0, 0.1), yaw=0.5, link=(3.1, 2.0, 0.2), usd_z=1.5, rigid_z=1.5):
        return {"links": {"/World/Robot/base": list(link)}, "root": list(root), "yaw": yaw,
                "control_usd_z": usd_z, "control_rigid_z": rigid_z}

    def test_a_robot_that_stays_while_the_control_body_falls(self):
        a, b, c = self.poses(), self.poses(), self.poses(usd_z=1.3, rigid_z=1.3)
        over_renders, over_steps = smoke.kinematic_drift(a, b), smoke.kinematic_drift(b, c)
        self.assertEqual((over_renders["root_m"], over_renders["links_m"], over_renders["yaw_rad"]),
                         (0.0, 0.0, 0.0))
        self.assertAlmostEqual(over_steps["control_usd_dz"], -0.2)
        self.assertEqual(smoke.kinematic_problems(over_renders, over_steps), [])

    def test_what_is_wrong(self):
        a = self.poses()
        moved = smoke.kinematic_drift(a, self.poses(root=(3.0, 2.0, 0.05), usd_z=1.3))
        problems = smoke.kinematic_problems(moved, moved)
        self.assertTrue(any("robot moved over the renders" in p for p in problems), problems)
        turned = smoke.kinematic_drift(a, self.poses(yaw=0.6, link=(3.2, 2.0, 0.2), usd_z=1.3))
        self.assertEqual(len(smoke.kinematic_problems(turned, turned)), 4)       # yaw, link x2
        # the control body did not fall in USD (fabric on, or no physics): nothing is proven
        still = smoke.kinematic_drift(a, self.poses(rigid_z=1.3))
        problems = smoke.kinematic_problems(still, still)
        self.assertEqual(len(problems), 1)
        self.assertIn("cannot see physics motion", problems[0])
        missing = smoke.kinematic_drift(a, self.poses(usd_z=None))
        self.assertIsNone(missing["control_usd_dz"])
        self.assertEqual(len(smoke.kinematic_problems(missing, missing)), 1)


# =============================================================================== signals
class SelfSignalTests(unittest.TestCase):
    """'signals' sends itself a SIGINT only while SIGINT's handler is still the one
    install_signals set; otherwise the signal could end Kit before the later checks."""

    def setUp(self):
        self.saved = save_signals()

    def tearDown(self):
        restore_signals(self.saved)

    def run_check(self, ours, kill):
        s = smoke.Smoke(types.SimpleNamespace(envs=[], robots=[]), None,
                        {"installed": True, "sigint_installed": ours}, {})
        facts = {}
        with mock.patch.object(smoke, "SELF_SIGNAL_TEST", True), \
                mock.patch.object(smoke, "SELF_SIGNAL_WAIT_S", 0.05), \
                mock.patch.object(smoke.os, "kill", kill):
            try:
                s.check_signals(facts)
            except RuntimeError:
                facts["_raised"] = True
        return facts

    def current(self):
        return {"python": smoke._handler_name(signal.getsignal(signal.SIGINT)),
                "c_handler": smoke._c_handler(signal.SIGINT)}

    def test_no_signal_when_the_handler_was_replaced(self):
        sent = []
        ours = dict(self.current(), python="rgisaac.paths._on_signal_of_another_kind")
        facts = self.run_check(ours, lambda pid, sig: sent.append(sig))
        self.assertEqual(sent, [])
        self.assertIn("skipped", facts["self_sigint"])
        self.assertEqual(facts["_failed"], ["sigint_handler_replaced"])
        self.assertTrue(facts["_raised"])
        self.assertEqual(facts["sigint_at_install"], ours)

    def test_the_signal_when_the_handler_is_ours(self):
        sent = []

        def kill(pid, sig):                     # the handler's effect: KeyboardInterrupt
            sent.append((pid, sig))
            raise KeyboardInterrupt
        facts = self.run_check(self.current(), kill)
        self.assertEqual(sent, [(os.getpid(), signal.SIGINT)])
        self.assertTrue(facts["self_sigint"]["keyboard_interrupt"])
        self.assertNotIn("_raised", facts)

    def test_an_unreadable_handler_sends_nothing(self):
        sent = []
        facts = self.run_check({"error": "OSError: no"}, lambda pid, sig: sent.append(sig))
        self.assertEqual(sent, [])
        self.assertEqual(facts["_failed"], ["sigint_handler_replaced"])


# =============================================================================== fake Isaac
def fake_modules(**named):
    """sys.modules entries for fake Isaac and USD modules: keyword = dotted name with '__' for
    '.', value = its attributes; parent packages are made as well."""
    mods = {}
    for key, attrs in named.items():
        name = key.replace("__", ".")
        parts = name.split(".")
        for i in range(1, len(parts) + 1):
            mods.setdefault(".".join(parts[:i]), types.ModuleType(".".join(parts[:i])))
        for attr, value in attrs.items():
            setattr(mods[name], attr, value)
    for name, mod in mods.items():
        if "." in name:
            parent, child = name.rsplit(".", 1)
            setattr(mods[parent], child, mod)
    return mods


def fake_frame_delta(a, b):
    """frame_delta for the look run's fake pictures (no numpy): equal pictures are no change,
    any other pair a change of 2 % of the pixels; None when either is None."""
    if a is None or b is None:
        return None
    return {"mad": 0.0, "changed": 0.0} if a == b else {"mad": 5.0, "changed": 0.02}


class FakeSimulationManager:
    fabric = False
    calls = []

    @classmethod
    def enable_fabric(cls, enable):
        cls.calls.append(("enable_fabric", enable))
        cls.fabric = bool(enable)

    @classmethod
    def is_fabric_enabled(cls):
        return cls.fabric

    @classmethod
    def setup_simulation(cls, dt=None, device=None):
        cls.calls.append(("setup_simulation", dt, device))


class FakeIsaacTests(unittest.TestCase):
    def setUp(self):
        FakeSimulationManager.fabric = False
        FakeSimulationManager.calls = []

    def smoke(self, **a):
        report = types.SimpleNamespace(tracebacks={}, bench={})
        return smoke.Smoke(types.SimpleNamespace(**dict({"envs": ["warehouse"], "robots":
                                                         ["differential_base"]}, **a)),
                           report, {}, {})

    def test_fresh_restores_kits_own_fabric_setting(self):
        app = {"is_stopped": lambda: True, "stop": lambda commit=True: None, "update_app": lambda: None}
        mods = fake_modules(isaacsim__core__simulation_manager={"SimulationManager": FakeSimulationManager},
                            isaacsim__core__experimental__utils__app=app)
        with mock.patch.dict(sys.modules, mods):
            s = self.smoke()
            self.assertIs(s.record_fabric_default(), False)
            self.assertIs(s.set_fabric(True), True)                 # a check turned it on
            s.fresh()                                               # the next check starts clean
            self.assertIs(FakeSimulationManager.fabric, False)
        s = self.smoke()                                            # without Isaac: a text
        self.assertTrue(s.record_fabric_default().startswith("unknown: "))

    def test_the_physics_check_lists_the_scenes_through_physx_scene(self):
        """get_physics_scene_paths is a static method of PhysicsScene and PhysxScene in 6.2 (not
        of SimulationManager); the check passes the stage it built."""
        good = {"scene": wire.PHYSICS_SCENE_PRIM, "steps_per_second": 100, "dt": 0.01,
                "device": "cpu", "deactivated_scenes": []}
        h = types.SimpleNamespace(env="warehouse", deactivated_scenes=[],
                                  stage=types.SimpleNamespace(GetPseudoRoot=lambda: None))

        class PhysxScene:
            @staticmethod
            def get_physics_scene_paths(stage=None):
                return [wire.PHYSICS_SCENE_PRIM] if stage is h.stage else []

        usd = types.SimpleNamespace(PrimRange=lambda root, pred: [],
                                    TraverseInstanceProxies=lambda pred: pred,
                                    PrimAllPrimsPredicate=None)
        mods = fake_modules(isaacsim__core__simulation_manager={
            "SimulationManager": FakeSimulationManager, "PhysxScene": PhysxScene},
            pxr={"Usd": usd, "UsdPhysics": types.SimpleNamespace(Scene=object)})
        s = self.smoke()
        from rgisaac import scene_isaac
        facts = {}
        with mock.patch.dict(sys.modules, mods), \
                mock.patch.object(scene_isaac, "build", lambda a, robot_mode=None: h), \
                mock.patch.object(scene_isaac, "read_physics_facts", lambda handles: dict(good)), \
                mock.patch.object(smoke.Smoke, "fresh", lambda self: None), \
                mock.patch.object(smoke.Smoke, "play", lambda self: None):
            s.check_physics(facts)
        self.assertEqual(facts["scene_paths"], [wire.PHYSICS_SCENE_PRIM])
        self.assertEqual(facts["verdict"], "as configured")
        self.assertIs(facts["fabric"], True)                        # as the physx runner
        self.assertEqual(s.meta["physics"], good)
        self.assertIn(("setup_simulation", wire.PHYSICS_DT, wire.PHYSICS_DEVICE),
                      FakeSimulationManager.calls)

    def test_deps_lists_every_entry_with_its_licence(self):
        """The credits need every dependency entry with its folder's LICENSE (or the nearest
        one above it)."""
        with support.temp_dir() as root:
            rel = "/Isaac/Environments/Simple_Warehouse/warehouse.usd"
            env_dir = os.path.join(root, "Isaac", "Environments", "Simple_Warehouse")
            props = os.path.join(root, "Isaac", "Props")
            os.makedirs(env_dir)
            os.makedirs(os.path.join(props, "Shelf"))
            for folder, text in ((env_dir, b"env licence"), (props, b"props licence")):
                with open(os.path.join(folder, "LICENSE"), "wb") as f:
                    f.write(text)
            names = [root + rel, root + "/Isaac/Props/Shelf/shelf.usd", "relative_name.usd"]
            layers = [types.SimpleNamespace(realPath=names[0], identifier="x"),
                      types.SimpleNamespace(realPath="", identifier=names[1])]
            utils = types.SimpleNamespace(
                ComputeAllDependencies=lambda url: (layers, [names[2]], ["missing.usd"]))
            with mock.patch.dict(sys.modules, fake_modules(pxr={"UsdUtils": utils})):
                out = self.smoke()._deps(root, rel)
        by = {e["path"]: e for e in out["entries"]}
        self.assertEqual(sorted(by), sorted(names))
        self.assertEqual((by[names[0]]["folder"], by[names[0]]["license_sha256"]),
                         (env_dir, hashlib.sha256(b"env licence").hexdigest()))
        self.assertEqual((by[names[1]]["folder"], by[names[1]]["license_sha256"]),     # nearest
                         (os.path.join(props, "Shelf"), hashlib.sha256(b"props licence").hexdigest()))
        self.assertEqual((by[names[2]]["folder"], by[names[2]]["license_sha256"]), (None, None))
        self.assertEqual(out["unresolved"], ["missing.usd"])
        self.assertEqual((out["layers"], out["assets"]), (2, 1))
        self.assertEqual(out["license_sha256"], hashlib.sha256(b"env licence").hexdigest())

    # the calibration drives ----------------------------------------------------------------
    CAL_OK = {"robot": "differential_base", "ok": True,
              "geometry": {"wheel_radius_m": 0.1, "wheel_base_m": 0.4, "source": "asset"},
              "drive": {"forward_m": 1.98, "ok": True}, "turn": {"measured_deg": 179.0, "ok": True},
              "proposed": {"wheel_radius_m": 0.1003, "wheel_base_m": 0.4001},
              "note": "copy 'proposed' into world_isaac.WHEEL_CALIBRATION['differential_base'] "
                      "and drive again"}

    REST_OK = {"substeps": 100, "drift_m": 0.0, "turn_rad": 0.0, "ok": True}
    PARITY_OK = {"substeps": 310, "max_pos_m": 0.03, "max_th_rad": 0.08, "max_v": 0.05,
                 "stop_m": [0.409, 0.407], "ok": True}
    PHYSX = {"dof_names": ["left_wheel_joint", "right_wheel_joint"],
             "link_masses": [20.0, 1.0, 1.0]}        # the fake world's physx_facts()
    LOOK_STEP_M = 0.005                 # the fake world's move per physics_step (1 m in the run)
    TICK_CALLS = ("set_drive", "physics_step", "draw", "render", "frame")   # the look run's ticks

    def calibration(self, report=None, robots=("differential_base",), raises=None, *,
                    physx_robot=None, image="physics", parity=None, parity_raises=None,
                    missing=()):
        """check_calibration against fakes of scene_isaac, world_isaac and SimulationManager:
        (facts, the calls in order); a check's exception is put into facts["_finished"].

        physx_robot: the smoke's --physx-robot switches (what parse_smoke sets); the fake build
        resolves h.physx_robot from the namespace it gets (scene_isaac.physx_switches_of). The
        fake world moves LOOK_STEP_M along +x per physics_step (from wire.ROBOT_START after
        reset). The Smoke's sensor, warm, noise, frame, still and release are fakes: a frame is
        the picture `image` gives ("physics": the world's x, so the parts follow physics;
        "drawn": the x of the last draw, as a twin; "frozen": always the same; "overlays":
        whether anything was drawn yet, the first draw's change of our layer with the robot
        never seen; "overlays_late": the same, shown from the first update_fabric step after a
        draw on, as a Fabric sync would), compared by fake_frame_delta against a noise floor of
        1e-4. missing: what the sensor does not give: "loop" (every frame of the run),
        "loop_but_first" (every frame of the run after its first), "frame0" (the last noise
        frame), "floor" (the noise floor). rest_check and parity_check are fakes too: `parity`
        replaces parity_check's result, `parity_raises` is raised by it."""
        from rgisaac import scene_isaac, world_isaac
        calls = FakeSimulationManager.calls = []
        h = types.SimpleNamespace(env="none", camera_path=wire.CAMERA_PRIM, physx_robot=None)
        x0, y0, th0 = wire.ROBOT_START
        scene = {"x": x0, "drawn": x0, "draws": 0, "synced": False, "reads": 0}
        step_m = self.LOOK_STEP_M
        physx = self.PHYSX

        class FakeWorld:
            def __init__(self, handles, model, shaping):
                calls.append(("world", handles is h, model, shaping))

            def reset(self, seed):
                calls.append(("reset", seed))
                scene["x"] = x0

            def set_drive(self, vx, wz):
                calls.append(("set_drive", vx, wz))

            def physics_step(self, update_fabric=False):
                calls.append(("physics_step", update_fabric))
                scene["x"] += step_m
                if update_fabric and scene["draws"]:
                    scene["synced"] = True

            def view(self):
                return world2d.RobotView(scene["x"], y0, th0, 0.5, 0.0, scene["x"] - x0)

            def draw(self, st):
                calls.append(("draw", st["x"], st["y"], st["th"]))
                scene["drawn"] = st["x"]
                scene["draws"] += 1

            def render(self):
                calls.append(("render",))

            def physx_facts(self):
                calls.append(("physx_facts",))
                return dict(physx)

            def close(self):
                calls.append(("close",))

        def picture():
            return ("picture", {"physics": scene["x"], "drawn": scene["drawn"], "frozen": 0.0,
                                "overlays": scene["draws"] > 0,
                                "overlays_late": scene["synced"]}[image])

        def loop_frame():
            scene["reads"] += 1
            if "loop" in missing or ("loop_but_first" in missing and scene["reads"] > 1):
                return None
            return picture()

        def calibrate(world):
            calls.append(("calibrate", isinstance(world, FakeWorld)))
            if raises is not None:
                raise raises
            return dict(report if report is not None else self.CAL_OK)

        def build(a, robot_mode=None):
            calls.append(("build", a.env, a.robot, a.plant_model, robot_mode))
            h.physx_robot = scene_isaac.physx_switches_of(
                a, a.robot, scene_isaac.resolve_robot_mode(a, robot_mode))
            return h

        def check_physics(handles):
            calls.append(("check_physics", handles is h))
            return {"scene": wire.PHYSICS_SCENE_PRIM, "steps_per_second": 100, "dt": 0.01,
                    "device": "cpu", "deactivated_scenes": []}

        def rest_check(world, **kw):
            calls.append(("rest", isinstance(world, FakeWorld)))
            return dict(self.REST_OK)

        def parity_check(world, ref, **kw):
            calls.append(("parity", isinstance(world, FakeWorld), isinstance(ref, world2d.World2D)))
            if parity_raises is not None:
                raise parity_raises
            return dict(parity if parity is not None else self.PARITY_OK)

        def set_camera_pose(handles, eye, target):
            calls.append(("set_camera_pose", handles is h, tuple(eye), tuple(target)))

        mods = fake_modules(isaacsim__core__simulation_manager={
            "SimulationManager": FakeSimulationManager})
        s = self.smoke(robots=list(robots), physx_robot=physx_robot)
        facts = {}
        with mock.patch.dict(sys.modules, mods), \
                mock.patch.object(scene_isaac, "build", build), \
                mock.patch.object(scene_isaac, "check_physics", check_physics), \
                mock.patch.object(scene_isaac, "set_camera_pose", set_camera_pose), \
                mock.patch.object(world_isaac, "WorldIsaac", FakeWorld), \
                mock.patch.object(world_isaac, "calibrate", calibrate), \
                mock.patch.object(world_isaac, "rest_check", rest_check), \
                mock.patch.object(world_isaac, "parity_check", parity_check), \
                mock.patch.object(smoke, "frame_delta", fake_frame_delta), \
                mock.patch.multiple(
                    smoke.Smoke, fresh=lambda self: calls.append(("fresh",)),
                    play=lambda self: calls.append(("play",)),
                    sensor=lambda self, path, res_hw, **kw: calls.append(
                        ("sensor", path, tuple(res_hw))) or "the sensor",
                    warm=lambda self, sensor: calls.append(("warm",)) or (picture(), 0, 1, 0),
                    noise=lambda self, sensor: calls.append(("noise",)) or (
                        None if "floor" in missing else 1e-4, [],
                        None if "frame0" in missing else picture()),
                    frame=lambda self, sensor: calls.append(("frame",)) or loop_frame(),
                    still=lambda self, name, frame: calls.append(("still", name))
                    or "stills/%s.png" % name,
                    release=lambda self, sensor: calls.append(("release",))):
            try:
                s.check_calibration(facts)
                facts["_finished"] = True
            except Exception as e:
                facts["_finished"] = "%s: %s" % (type(e).__name__, e)
        return facts, calls

    def outline(self, calls):
        """The calls without the look run's per-tick ones."""
        return [c for c in calls if c[0] not in self.TICK_CALLS]

    def test_calibration_drives_on_the_physx_stage_the_runner_builds(self):
        facts, calls = self.calibration()
        self.assertIs(facts["_finished"], True, facts)
        self.assertEqual(self.outline(calls), [
            ("fresh",), ("build", "none", "differential_base", "physx", None),
            ("setup_simulation", wire.PHYSICS_DT, wire.PHYSICS_DEVICE),
            ("enable_fabric", True), ("play",), ("check_physics", True),
            ("world", True, "physx", "none"), ("physx_facts",), ("calibrate", True),
            # look: from the start at rest, the camera at the side, the start drawn (filtered
            # out here, with the ticks), the sensor warm, then the ticks; the robot back at the
            # start, the stills
            ("reset", wire.DEFAULT_SEED),
            ("set_camera_pose", True, smoke.LOOK_EYE, smoke.LOOK_TARGET),
            ("sensor", wire.CAMERA_PRIM, wire.LIVE_RES_HW), ("warm",), ("noise",), ("release",),
            ("reset", wire.DEFAULT_SEED), ("still", "look_start"), ("still", "look_end"),
            ("close",),
            # fidelity: a new world with the runner's default shaping
            ("world", True, "physx", "legacy"), ("rest", True), ("parity", True, True),
            ("close",)])
        self.assertEqual(facts["physx"], self.PHYSX)       # read before the drives
        self.assertEqual(facts["proposed"], self.CAL_OK["proposed"])
        self.assertEqual((facts["robot"], facts["env"], facts["fabric"], facts["physx_robot"]),
                         ("differential_base", "none", True, None))
        self.assertEqual(facts["physics"]["steps_per_second"], 100)
        self.assertEqual(facts["look"], {
            "look": "links", "physics_moved_m": 1.0, "end": [2.0, 1.0, 0.0],
            "delta": {"mad": 5.0, "changed": 0.02}, "noise_floor": 1e-4, "look_moved": True,
            "renders": 50, "changed_renders": 50, "none_frames": 0,
            "stills": {"start": "stills/look_start.png", "end": "stills/look_end.png"}})
        self.assertEqual(facts["fidelity"], {"rest": self.REST_OK, "parity": self.PARITY_OK,
                                             "within_loose_bounds": True})
        self.assertNotIn("_failed", facts)
        json.dumps(smoke.jsonable(facts), allow_nan=False)

    def test_the_look_run_ticks_in_the_runners_order(self):
        """core.run_take's tick: set_drive on a substep's first tick, physics_step with
        update_fabric on render ticks only (k % 4 == 0), then on those draw, render and the
        frame read; with look "links" every draw is the start state (only physics moves a
        pixel). No other call between the first step and the last frame. The start state is
        drawn once before, right after the camera moved and before the sensor warms up."""
        facts, calls = self.calibration(robots=("primitive",))
        self.assertIs(facts["_finished"], True, facts)
        self.assertEqual((facts["physx_robot"], facts["look"]["look"]),
                         (wire.PHYSX_ROBOT_DEFAULTS, "links"))
        x0, y0, th0 = wire.ROBOT_START
        expected = []
        for k in range(smoke.LOOK_TICKS):
            if k % 2 == 0:
                expected.append(("set_drive", smoke.LOOK_SPEED_MPS, 0.0))
            expected.append(("physics_step", k % 4 == 0))
            if k % 4 == 0:
                expected += [("draw", x0, y0, th0), ("render",), ("frame",)]
        first, last = calls.index(("noise",)) + 1, calls.index(("release",))
        self.assertEqual(calls[first:last], expected)
        camera = calls.index(("set_camera_pose", True, smoke.LOOK_EYE, smoke.LOOK_TARGET))
        self.assertEqual(calls[camera + 1:camera + 3],
                         [("draw", x0, y0, th0), ("sensor", wire.CAMERA_PRIM, wire.LIVE_RES_HW)])
        steps = [c[1] for c in calls if c[0] == "physics_step"]
        self.assertEqual(steps, [k % 4 == 0 for k in range(200)])
        self.assertEqual(calls.count(("set_drive", 0.5, 0.0)), 100)
        self.assertEqual(sum(1 for c in calls if c[0] == "set_drive"), 100)
        self.assertEqual(sum(1 for c in calls if c[0] == "draw"), 51)
        self.assertEqual(calls.count(("render",)), 50)
        self.assertEqual(calls.count(("frame",)), 50)

    def test_frames_that_do_not_change_fail_the_look_run(self):
        """The parts on the links not rendered at the physics pose: the frames stay the same
        while physics moved the robot 1 m. The facts stay, fidelity still runs."""
        facts, calls = self.calibration(robots=("primitive",), image="frozen")
        self.assertEqual(facts["_finished"], "RuntimeError: sub-steps failed: look")
        self.assertEqual(facts["_failed"], ["look"])
        self.assertIn("look=twin", facts["look_error"])
        self.assertIn("frames show no move", facts["look_error"])
        look = facts["look"]
        self.assertEqual((look["look_moved"], look["physics_moved_m"], look["changed_renders"]),
                         (False, 1.0, 0))
        self.assertEqual(sorted(look["stills"]), ["end", "start"])
        self.assertEqual(calls[-4:], [("world", True, "physx", "legacy"), ("rest", True),
                                      ("parity", True, True), ("close",)])
        self.assertIs(facts["fidelity"]["within_loose_bounds"], True)
        # an asset robot has no look switch: no rerun is proposed
        facts, _calls = self.calibration(image="frozen")
        self.assertIn("frames show no move", facts["look_error"])
        self.assertNotIn("look=twin", facts["look_error"])

    def test_the_first_draws_change_of_our_layer_is_not_a_move(self):
        """The first draw turns the halo green and shows the range line in front of the
        camera. Frames that change only with it, at once or from the next update_fabric step
        on (a Fabric sync), while the robot is never seen, fail the look run: the start is
        drawn before the noise renders, and look_moved compares the run's first and last
        frames."""
        for image, changed_renders in (("overlays", 0), ("overlays_late", 1)):
            facts, calls = self.calibration(robots=("primitive",), image=image)
            self.assertEqual(facts["_finished"], "RuntimeError: sub-steps failed: look", image)
            look = facts["look"]
            self.assertEqual((look["look_moved"], look["physics_moved_m"],
                              look["changed_renders"]), (False, 1.0, changed_renders), image)
            self.assertIn("frames show no move", facts["look_error"])
            self.assertIn("look=twin", facts["look_error"])
            self.assertLess(calls.index(("draw",) + tuple(wire.ROBOT_START)),
                            calls.index(("warm",)))

    def test_missing_frames_give_no_verdict_and_no_rerun(self):
        """No frame in the run, only its first, or no noise floor: look_moved None and the
        error names the sensor, neither look=twin nor the twin's writes. Without the last noise
        frame the run's own frames still decide (the start still is missing)."""
        for physx_robot, image in ((None, "physics"), ({"look": "twin"}, "drawn")):
            for missing, nones in ((("loop",), 50), (("loop_but_first",), 49), (("floor",), 0)):
                facts, _calls = self.calibration(robots=("primitive",), physx_robot=physx_robot,
                                                 image=image, missing=missing)
                self.assertEqual(facts["_finished"], "RuntimeError: sub-steps failed: look")
                look = facts["look"]
                self.assertEqual((look["look_moved"], look["physics_moved_m"]), (None, 1.0))
                self.assertIn("the sensor gave too few frames to judge", facts["look_error"])
                self.assertNotIn("look=twin", facts["look_error"])
                self.assertNotIn("twin's pose writes", facts["look_error"])
                self.assertEqual(look["none_frames"], nones, missing)
        facts, _calls = self.calibration(robots=("primitive",), missing=("frame0",))
        self.assertIs(facts["_finished"], True, facts)
        self.assertIs(facts["look"]["look_moved"], True)
        self.assertEqual(sorted(facts["look"]["stills"]), ["end"])

    def test_a_robot_that_physics_does_not_move_fails_the_look_run(self):
        self.LOOK_STEP_M = 0.001                            # 0.2 m in the run
        facts, _calls = self.calibration(robots=("primitive",))
        self.assertEqual(facts["_finished"], "RuntimeError: sub-steps failed: look")
        self.assertIn("physics moved the robot 0.200 m", facts["look_error"])
        self.assertNotIn("look=twin", facts["look_error"])  # the drive, not the look
        self.assertIs(facts["look"]["look_moved"], True)

    def test_the_twin_is_drawn_at_the_views_pose(self):
        facts, calls = self.calibration(robots=("primitive",), physx_robot={"look": "twin"},
                                        image="drawn")
        self.assertIs(facts["_finished"], True, facts)
        self.assertEqual((facts["physx_robot"]["look"], facts["look"]["look"]), ("twin", "twin"))
        x0, y0, th0 = wire.ROBOT_START
        draws = [c[1:] for c in calls if c[0] == "draw"]
        self.assertEqual(len(draws), 51)
        self.assertEqual(draws.pop(0), (x0, y0, th0))      # the start, before the noise renders
        for j, (x, y, th) in enumerate(draws):              # render tick k = 4 j, after k + 1 steps
            self.assertAlmostEqual(x, x0 + self.LOOK_STEP_M * (4 * j + 1))
            self.assertEqual((y, th), (y0, th0))
        self.assertEqual(facts["look"]["changed_renders"], 50)
        # a twin whose writes do not show
        facts, _calls = self.calibration(robots=("primitive",), physx_robot={"look": "twin"},
                                         image="frozen")
        self.assertIn("the twin's pose writes do not show", facts["look_error"])
        self.assertNotIn("look=twin", facts["look_error"])

    def test_parity_out_of_bounds_is_information_only(self):
        far = dict(self.PARITY_OK, max_pos_m=1.08, stop_m=[0.2034, 0.4067], ok=False)
        facts, _calls = self.calibration(robots=("primitive",), parity=far)
        self.assertIs(facts["_finished"], True, facts)
        self.assertEqual(facts["fidelity"], {"rest": self.REST_OK, "parity": far,
                                             "within_loose_bounds": False})

    def test_a_parity_exception_fails_the_check_on_fidelity(self):
        facts, calls = self.calibration(robots=("primitive",), parity_raises=RuntimeError(
            "world: the robot prim is 0.150 m below its start height: it fell"))
        self.assertEqual(facts["_finished"], "RuntimeError: sub-steps failed: fidelity")
        self.assertIn("it fell", facts["fidelity_error"])
        self.assertEqual(facts["fidelity"], {"rest": self.REST_OK})   # what ran stays
        self.assertEqual(calls[-2:], [("parity", True, True), ("close",)])   # closed anyway

    def test_calibration_out_of_tolerance_fails_with_the_note(self):
        bad = dict(self.CAL_OK, ok=False, proposed=None,
                   note="the robot did not turn counter-clockwise (-179.000 deg)")
        facts, calls = self.calibration(report=bad)
        self.assertEqual(facts["_finished"], "RuntimeError: the calibration drives are out of "
                                             "tolerance: the robot did not turn counter-clockwise "
                                             "(-179.000 deg)")
        self.assertIsNone(facts["proposed"])                # the report stays in the facts
        self.assertIs(facts["look"]["look_moved"], True)    # the sub-steps ran all the same
        self.assertIs(facts["fidelity"]["within_loose_bounds"], True)
        self.assertEqual(calls[-1], ("close",))

    def test_calibration_closes_the_world_when_a_drive_raises(self):
        facts, calls = self.calibration(raises=ValueError("a drive raised"))
        self.assertEqual(facts["_finished"], "ValueError: a drive raised")
        self.assertEqual(calls[-2:], [("calibrate", True), ("close",)])
        self.assertNotIn("look", facts)
        self.assertNotIn("fidelity", facts)
        # PhysX's view of the robot stays: what a tilt, "fell" or "lifted" calls for
        facts, _calls = self.calibration(robots=("primitive",), raises=RuntimeError(
            "world: the robot is tilted by 40.0 degrees (more than 30)"))
        self.assertIn("tilted by 40.0 degrees", facts["_finished"])
        self.assertEqual(facts["physx"], self.PHYSX)

    @support.needs_numpy
    def test_the_look_run_and_fidelity_keep_the_world_protocol(self):
        """calibrate, _look_run, close and _fidelity as check_calibration runs them, with the
        real WorldIsaac over test_world_isaac's fake articulation: its substep sequence, its
        start check after each reset and a new world's root-link check hold (it raises
        otherwise: the look run leaves the robot at the start, or the fidelity world could not
        be built 1 m from it); each tick of the run is one SimulationManager.step, with
        update_fabric on render ticks only; draw poses no robot prim."""
        import test_world_isaac as twi
        from rgisaac import scene_isaac, world_isaac
        x0, y0, th0 = wire.ROBOT_START
        for look in ("links", "twin"):
            fake = twi.FakeIsaac(offset=(0.0, 0.0, 0.0, 0.0))
            h = twi.handles("physx", robot="primitive",
                            physx_robot=wire.physx_robot_switches({"look": look}),
                            wheel_geometry={"wheel_radius_m": twi.R_MODEL,
                                            "wheel_base_m": twi.B_MODEL,
                                            "left_dof": "left_wheel_joint",
                                            "right_dof": "right_wheel_joint"})
            spy = twi.UpdateSpy()

            def picture(fake=fake):
                return ("picture", round(fake.prim[0], 6))

            s = self.smoke(robots=["primitive"])
            with fake.installed(), mock.patch.object(scene_isaac, "update", spy), \
                    mock.patch.object(scene_isaac, "set_camera_pose", lambda hh, e, t: None), \
                    mock.patch.object(smoke, "frame_delta", fake_frame_delta), \
                    mock.patch.multiple(
                        smoke.Smoke, sensor=lambda self, path, res_hw, **kw: "the sensor",
                        warm=lambda self, sensor: (picture(), 0, 1, 0),
                        noise=lambda self, sensor: (1e-4, [], picture()),
                        frame=lambda self, sensor: picture(),
                        still=lambda self, name, frame: "stills/%s.png" % name,
                        release=lambda self, sensor: None):
                world = world_isaac.WorldIsaac(h, "physx", "none")
                cal = world_isaac.calibrate(world)
                before = len(fake.steps)
                got = s._look_run(h, world)
                steps = fake.steps[before:]
                at_end = world.view()
                world.close()
                fid = s._fidelity(h)
            self.assertTrue(cal["ok"], cal)
            self.assertEqual(steps, [k % 4 == 0 for k in range(smoke.LOOK_TICKS)])
            self.assertEqual(fake.renders, 50)              # world.render() on render ticks
            self.assertEqual((got["look"], got["physics_moved_m"], got["look_moved"],
                              got["renders"], got["changed_renders"]), (look, 1.0, True, 50, 50))
            self.assertEqual(at_end[:3], (x0, y0, th0))     # back at the start
            self.assertEqual([robot for _st, robot in spy.calls], [False] * 51)
            drawn = [st["x"] for st, _robot in spy.calls]
            self.assertEqual(drawn.pop(0), x0)              # the start, before the noise renders
            if look == "links":
                self.assertEqual(drawn, [x0] * 50)
            else:
                for j, x in enumerate(drawn):               # the view after 4 j + 1 steps
                    self.assertAlmostEqual(x, x0 + 0.005 * (4 * j + 1), places=5)
            self.assertEqual(len(fake.robots), 2)           # the fidelity world: a new one
            self.assertEqual((fid["rest"]["ok"], fid["parity"]["ok"],
                              fid["within_loose_bounds"]), (True, True, True), fid)
            json.dumps(smoke.jsonable({"look": got, "fidelity": fid}), allow_nan=False)

    @support.needs_numpy
    def test_a_look_run_that_raises_puts_the_robot_back(self):
        """A frame read that raises in the run (a frame of another shape) after the robot drove
        0.185 m or 0.785 m: the look run puts it back at the start all the same, so the
        fidelity world is built where build put it (no root-offset note, no refusal) and its
        checks pass; calibrate, _look_run, close and _fidelity as check_calibration runs them,
        with the real WorldIsaac over test_world_isaac's fake articulation."""
        import test_world_isaac as twi
        from rgisaac import scene_isaac, world_isaac
        for at in (10, 40):                                 # the render tick whose read raises
            fake = twi.FakeIsaac(offset=(0.0, 0.0, 0.0, 0.0))
            h = twi.handles("physx", robot="primitive", physx_robot=wire.physx_robot_switches(),
                            wheel_geometry={"wheel_radius_m": twi.R_MODEL,
                                            "wheel_base_m": twi.B_MODEL,
                                            "left_dof": "left_wheel_joint",
                                            "right_dof": "right_wheel_joint"})
            reads = []

            def picture(fake=fake):
                return ("picture", round(fake.prim[0], 6))

            def frame(self, sensor, reads=reads, at=at, picture=picture):
                reads.append(picture())
                if len(reads) == at:
                    raise ValueError("a frame of another shape")
                return reads[-1]

            s = self.smoke(robots=["primitive"])
            facts = {}
            with fake.installed(), twi.quiet_stderr() as err, \
                    mock.patch.object(scene_isaac, "update", twi.UpdateSpy()), \
                    mock.patch.object(scene_isaac, "set_camera_pose", lambda hh, e, t: None), \
                    mock.patch.object(smoke, "frame_delta", fake_frame_delta), \
                    mock.patch.multiple(
                        smoke.Smoke, sensor=lambda self, path, res_hw, **kw: "the sensor",
                        warm=lambda self, sensor: (picture(), 0, 1, 0),
                        noise=lambda self, sensor: (1e-4, [], picture()),
                        frame=frame, still=lambda self, name, frame: "stills/%s.png" % name,
                        release=lambda self, sensor: None):
                world = world_isaac.WorldIsaac(h, "physx", "none")
                world_isaac.calibrate(world)
                s.sub(facts, "look", lambda: s._look_run(h, world))
                at_end = world.view()
                world.close()
                s.sub(facts, "fidelity", lambda: s._fidelity(h))
            self.assertAlmostEqual(reads[-1][1], 1.0 + 0.005 * (4 * (at - 1) + 1), places=5)
            self.assertEqual(facts["_failed"], ["look"], at)
            self.assertEqual(facts["look_error"], "ValueError: a frame of another shape")
            self.assertEqual(at_end[:3], wire.ROBOT_START)
            self.assertNotIn("fidelity_error", facts)
            self.assertNotIn("root link", err.getvalue())
            self.assertIs(facts["fidelity"]["within_loose_bounds"], True, facts["fidelity"])

    def test_calibration_needs_a_physx_robot(self):
        facts, calls = self.calibration(robots=())
        self.assertTrue(facts["_finished"].startswith("RuntimeError: no physx robot"), facts)
        self.assertEqual(calls, [])                         # nothing was built

    def test_calibration_drives_our_articulated_robot(self):
        facts, calls = self.calibration(robots=("differential_base", "primitive"))
        self.assertIs(facts["_finished"], True, facts)
        self.assertEqual(calls[1], ("build", "none", "primitive", "physx", None))


@support.needs_numpy
class FakeKitCheckTests(unittest.TestCase):
    """check_stepping and check_kinematic end to end against a fake renderer whose image follows
    the scene (robot, person 0, camera, the falling body), with a little pixel noise: their code
    paths run before G1, and their verdicts come out right for a sensor that returns the current
    frame, one that is one render late, a robot that drifts and a write that never shows."""

    def setUp(self):
        import numpy as np
        self.np = np
        self.rng = np.random.default_rng(3)
        self.world = {"robot_x": 3.0, "person_x": 4.0, "eye_x": 4.8, "body_z": 2.0}
        self.stills = []
        self.lag, self.images, self.drift_per_step, self.robot_writes_show = 0, [], 0.0, True
        self.usd_writes_wait, self.pending = False, None    # USD op writes held until a flush
        self.events = []                # "step", "render", "rigid_z", "usd_z" in order
        FakeSimulationManager.fabric = False
        FakeSimulationManager.calls = []

    # the fake scene ------------------------------------------------------------------------
    def draw(self):
        np, w = self.np, self.world
        img = np.full((72, 128, 3), 60, np.int16)
        for col, row, value in ((w["robot_x"] * 10, 40, 200), (w["person_x"] * 10, 20, 150),
                                (90, 60 - w["body_z"] * 20, 250)):
            c, r = int(round(col)) % 118, int(round(row)) % 62
            img[r:r + 10, c:c + 10] = value
        img = np.roll(img, int(round(w["eye_x"] * 10)), axis=1)
        img += self.rng.integers(-2, 3, size=img.shape)                  # render noise
        return img.clip(0, 255).astype(np.uint8)

    def render(self, _smoke=None):
        self.events.append("render")
        self.images.append(self.draw())

    def read_z(self, kind):
        """The body's height as a reading of `kind` ("rigid_z" or "usd_z") gives it."""
        self.events.append(kind)
        return self.world["body_z"]

    def sensor(self):
        test = self

        class Sensor:
            def get_data(self, annotator, out=None):
                if len(test.images) <= test.lag:
                    return None, {}
                return test.images[-1 - test.lag], {}
        return Sensor()

    def handles(self):
        test, np = self, self.np

        class View:
            def get_world_poses(self):
                return np.array([[test.world["robot_x"], 2.0, 0.1]]), np.array([[1.0, 0.0, 0.0, 0.0]])

            def set_world_poses(self, positions, orientations):
                if test.pending is not None:     # an XformPrim write syncs held USD writes
                    test.world["person_x"], test.pending = test.pending, None
                if test.robot_writes_show:
                    test.world["robot_x"] = positions[0][0]

        return types.SimpleNamespace(stage=types.SimpleNamespace(GetPrimAtPath=lambda path: path),
                                     camera_path=wire.CAMERA_PRIM, own="own",
                                     robot_z=0.1, robot_physics_disabled=["/World/Robot/base"],
                                     _robot_view=View())

    def step(self, steps=1, callback=None, update_fabric=False):
        if update_fabric and not FakeSimulationManager.fabric:
            raise ValueError("fabric is not enabled")                    # as the 6.2 docs say
        self.events.append("step")
        self.world["body_z"] -= 0.01 * steps
        self.world["robot_x"] += self.drift_per_step * steps

    def run_check(self, name):
        from rgisaac import scene_isaac, scene_own
        test, h = self, self.handles()
        xformable = types.SimpleNamespace(ComputeLocalToWorldTransform=lambda tc: types.SimpleNamespace(
            ExtractTranslation=lambda: (test.world["robot_x"], 2.0, 0.1)))
        pxr = {"Usd": types.SimpleNamespace(TimeCode=types.SimpleNamespace(Default=lambda: 0)),
               "UsdGeom": types.SimpleNamespace(Xformable=lambda prim: xformable),
               "UsdPhysics": types.SimpleNamespace(RigidBodyAPI=object)}
        mods = fake_modules(isaacsim__core__simulation_manager={"SimulationManager": FakeSimulationManager},
                            pxr=pxr)

        def set_eye(eye):
            test.world["eye_x"] = eye[0]

        def seen(st):     # the fake camera sees the first mannequin (KIN_PEOPLE[0])
            return st["people"][0][0]

        def own_update(own, st):
            if test.usd_writes_wait:
                test.pending = seen(st)
            else:
                test.world["person_x"] = seen(st)

        def update(handles, st, robot=True):
            test.world["robot_x"], test.world["person_x"] = st["x"], seen(st)

        s = smoke.Smoke(types.SimpleNamespace(envs=[], robots=["primitive"]),
                        types.SimpleNamespace(tracebacks={}, bench={}), {}, {})
        facts = {}
        with mock.patch.dict(sys.modules, mods), \
                mock.patch.object(FakeSimulationManager, "step", staticmethod(self.step), create=True), \
                mock.patch.object(scene_isaac, "build", lambda a, robot_mode=None: h), \
                mock.patch.object(scene_isaac, "make_physics_scene", lambda stage: wire.PHYSICS_SCENE_PRIM), \
                mock.patch.object(scene_isaac, "update", update), \
                mock.patch.object(scene_isaac, "set_camera_pose", lambda hh, eye, target: set_eye(eye)), \
                mock.patch.object(scene_isaac, "write_camera_pose",
                                  lambda stage, path, eye, target: set_eye(eye)), \
                mock.patch.object(scene_own, "update", own_update), \
                mock.patch.multiple(smoke.Smoke, fresh=lambda self: None, play=lambda self: None,
                                    render=lambda self: test.render(),
                                    sensor=lambda self, path, res_hw, **kw: test.sensor(),
                                    count_prims=lambda self, stage, root, want: [],
                                    add_body=staticmethod(lambda stage, path, xyz: path),
                                    usd_z=staticmethod(lambda stage, path: test.read_z("usd_z")),
                                    rigid_z=staticmethod(lambda path: test.read_z("rigid_z")),
                                    still=lambda self, name, frame: test.stills.append(name)
                                    or "stills/%s.png" % name):
            try:
                getattr(s, "check_" + name)(facts)
                facts["_finished"] = True
            except RuntimeError as e:
                facts["_finished"] = str(e)
        return facts

    # the checks ---------------------------------------------------------------------------
    def test_stepping_with_the_current_frame(self):
        facts = self.run_check("stepping")
        self.assertIs(facts["_finished"], True, facts)
        self.assertEqual(facts["renders_to_show_step"], 0)
        self.assertTrue(facts["fell"])
        self.assertIs(facts["render_alone_moved_the_body"], False)
        self.assertIs(facts["fabric"], True)
        self.assertEqual(facts["renders_to_show_step_without_fabric_update"], 0)
        json.dumps(smoke.jsonable(facts), allow_nan=False)

    def test_stepping_one_render_late(self):
        self.lag = 1
        facts = self.run_check("stepping")
        self.assertEqual(facts["renders_to_show_step"], 1)
        self.assertIs(facts["_finished"], True, facts)

    def test_stepping_reads_no_pose_between_a_step_and_its_renders(self):
        """A reading makes a wrapper (RigidPrim), and at G1 the only step that did not show had
        one made between it and its render: each step is now followed by the two renders of
        its frames, and the heights after the steps are read after those."""
        facts = self.run_check("stepping")
        self.assertIs(facts["_finished"], True, facts)
        ev = self.events
        steps = [i for i, e in enumerate(ev) if e == "step"]
        self.assertEqual(len(steps), 2, ev)
        for i in steps:
            self.assertEqual(ev[i + 1:i + 3], ["render", "render"], ev)
        between = ev[steps[0] + 3:steps[1]]
        self.assertEqual(between, ["rigid_z", "usd_z"])     # z_after_steps, usd_z_after_steps
        self.assertEqual(ev[steps[1] + 3:], ["rigid_z"])    # z_after_steps_no_fabric_update
        self.assertAlmostEqual(facts["z_after_steps"], 2.0 - 0.01 * smoke.STEPS)
        self.assertAlmostEqual(facts["usd_z_after_steps"], 2.0 - 0.01 * smoke.STEPS)
        self.assertTrue(facts["fell"])

    def test_kinematic_all_well(self):
        facts = self.run_check("kinematic")
        self.assertIs(facts["_finished"], True, facts)
        self.assertEqual(facts["problems"], [])
        self.assertIs(facts["fabric"], False)                       # the drift readings need it
        self.assertIs(facts["fabric_on"], True)
        self.assertAlmostEqual(facts["over_steps"]["control_usd_dz"], -0.01 * smoke.STEPS)
        for key in ("shows_fabric_off", "shows_fabric_on"):
            self.assertEqual({k: facts[key][k]["renders_to_show"] for k in ("mannequin", "robot", "camera")},
                             {"mannequin": 0, "robot": 0, "camera": 0}, key)
        json.dumps(smoke.jsonable(facts), allow_nan=False)

    def test_kinematic_with_a_drifting_robot(self):
        self.drift_per_step = 0.001
        facts = self.run_check("kinematic")
        self.assertTrue(any("robot moved over the physics steps" in p for p in facts["problems"]))
        self.assertIn("sub-steps failed", facts["_finished"])

    def test_kinematic_with_a_robot_write_that_never_shows(self):
        self.robot_writes_show = False
        facts = self.run_check("kinematic")
        self.assertEqual(facts["shows_fabric_off"]["robot"]["renders_to_show"], "never")
        self.assertIn("shows_fabric_off: the robot write did not show", facts["problems"])
        self.assertIn("sub-steps failed", facts["_finished"])

    def test_kinematic_with_usd_writes_that_wait_for_an_xformprim_write(self):
        # G1 (2026-12-05): the mannequin's USD op write never showed. The flush probe writes the
        # robot's unchanged pose through its XformPrim: if the move shows then, USD op writes
        # wait for a Fabric sync (what a physx run, which writes no robot pose, would miss)
        self.usd_writes_wait = True
        facts = self.run_check("kinematic")
        for key in ("shows_fabric_off", "shows_fabric_on"):
            self.assertEqual(facts[key]["mannequin"]["renders_to_show"], "never", key)
            self.assertEqual(facts[key]["mannequin_flush"]["renders_to_show"], 0, key)
            self.assertEqual(sorted(facts[key]["stills"]), ["after_flush", "after_mannequin", "before"])
        self.assertTrue(any("until an XformPrim write" in p and "Fabric sync" in p
                            for p in facts["problems"]), facts["problems"])
        self.assertFalse(any("mannequin_flush" in p.split(":")[1] for p in facts["problems"]
                             if ":" in p and p.split(":")[1].strip().startswith("the mannequin_flush")))
        self.assertIn("sub-steps failed", facts["_finished"])
        self.assertEqual(len(self.stills), 6)                       # 3 stills x fabric off, on


# =============================================================================== main
class MainTestBase(unittest.TestCase):
    def setUp(self):
        self._dir = support.temp_dir()
        self.d = self._dir.__enter__()
        self.out = os.path.join(self.d, "g1")
        self.saved_signals = save_signals()
        self.saved_install = None

    def tearDown(self):
        restore_signals(self.saved_signals)
        self._dir.__exit__(None, None, None)

    def main(self, *args):
        with open(os.devnull, "w") as null, mock.patch.object(smoke, "SELF_SIGNAL_TEST", False), \
                mock.patch("sys.stderr", null), mock.patch("sys.stdout", null):
            return smoke.main(list(args))


@support.needs("rgisaac.cli", "rgisaac.paths")
class MainTests(MainTestBase):
    def test_a_run_of_the_kit_free_checks(self):
        from rgisaac import paths
        original = paths.install_signals
        with support.fake_isaacsim() as app_cls:
            rc = self.main("--out", self.out, "--only", "signals,sockets", "--cpu-threads", "4")
        self.assertEqual(rc, 0)
        self.assertIs(paths.install_signals, original)             # the wrapper is gone again
        self.assertEqual(len(app_cls.instances), 1)
        app = app_cls.instances[0]
        self.assertEqual(app.config, wire.kit_config(wire.LIVE_RENDERER, (1280, 720), 4))
        self.assertEqual(app.closes, [0])
        meta = read_json(os.path.join(self.out, wire.FILE_META))
        self.assertEqual(list(meta), list(wire.META_KEYS))
        self.assertEqual((meta["tier"], meta["tool"], meta["exit_code"]), ("smoke", "smoke_g1.py", 0))
        self.assertEqual(meta["argv"], ["--out", self.out, "--only", "signals,sockets",
                                        "--cpu-threads", "4"])
        self.assertEqual((meta["renderer"], meta["res_hw"]), (wire.LIVE_RENDERER, [720, 1280]))
        self.assertEqual(meta["counters"]["checks"], 2)
        with open(os.path.join(self.out, wire.FILE_TOOL_PID)) as f:
            self.assertEqual(f.read(), "%d\n" % os.getpid())
        rep = read_json(os.path.join(self.out, wire.FILE_REPORT_JSON))
        self.assertEqual(list(rep), ["signals", "sockets"])             # the --only order
        sig = rep["signals"]
        self.assertTrue(sig["ok"], sig)
        self.assertTrue(sig["facts"]["install_signals_observed"])
        self.assertIsNotNone(sig["facts"]["after_simulation_app"])
        after = sig["facts"]["after_install_signals"]
        self.assertIn("_on_signal", after["SIGTERM"]["python"])
        self.assertEqual(after["SIGPIPE"]["python"], "SIG_IGN")
        self.assertEqual(rep["sockets"]["ok"], sys.platform.startswith("linux"))
        bench = read_json(os.path.join(self.out, wire.FILE_BENCH_SMOKE))
        self.assertIn("kit_ready_s", bench)
        self.assertEqual(set(bench["checks"]), {"signals", "sockets"})
        txt = read_text(os.path.join(self.out, wire.FILE_REPORT_TXT))
        self.assertIn("== signals: OK", txt)
        self.assertIn("isaacsim_version", txt)
        self.assertIn("fabric_default: unknown: ", txt)                 # no Isaac here
        self.assertEqual(sig["facts"]["sigint_at_install"]["python"], "rgisaac.paths._on_signal")

    def test_the_self_sigint_arrives_as_keyboard_interrupt(self):
        """The whole path with SELF_SIGNAL_TEST on: install_signals' handler is in place, so the
        signal is sent and arrives as KeyboardInterrupt; the run still ends with 0."""
        with support.fake_isaacsim() as app_cls, open(os.devnull, "w") as null, \
                mock.patch.object(smoke, "SELF_SIGNAL_WAIT_S", 0.5), \
                mock.patch("sys.stderr", null), mock.patch("sys.stdout", null):
            rc = smoke.main(["--out", self.out, "--only", "signals"])
        self.assertEqual(rc, 0)
        self.assertEqual(app_cls.instances[0].closes, [0])
        sig = read_json(os.path.join(self.out, wire.FILE_REPORT_JSON))["signals"]
        self.assertTrue(sig["ok"], sig)
        self.assertEqual(sig["facts"]["self_sigint"]["keyboard_interrupt"], True)
        self.assertEqual(sig["facts"]["self_sigint"]["last_signal"], int(signal.SIGINT))

    def test_refusals_before_kit(self):
        with support.fake_isaacsim() as app_cls:
            os.makedirs(self.out)
            with open(os.path.join(self.out, wire.FILE_META), "w") as f:
                f.write("{}")
            self.assertEqual(self.main("--out", self.out, "--only", "sockets"), wire.EXIT_SETUP)
            other = os.path.join(self.d, "g1b")
            os.makedirs(os.path.join(other, smoke.STILLS_DIR))
            self.assertEqual(self.main("--out", other, "--only", "sockets"), wire.EXIT_SETUP)
            self.assertFalse(os.path.exists(os.path.join(other, wire.FILE_TOOL_PID)))
            results = os.path.join(support.ROOT, "results", "smoke_g1_must_not_exist")
            self.assertEqual(self.main("--out", results), wire.EXIT_USAGE)
            self.assertFalse(os.path.exists(results))
            self.assertEqual(self.main("--out", self.d, "--only", "nope"), wire.EXIT_USAGE)
            self.assertEqual(self.main("--only", "sockets"), wire.EXIT_USAGE)       # no --outdir
            self.assertEqual(self.main("--help"), 0)
            self.assertEqual(app_cls.instances, [])                  # Kit never started

    def test_a_check_module_that_cannot_be_imported_exits_9_before_kit(self):
        """The checks' modules (amr_sim first) are imported before Kit, so run_main's
        assert_own covers them (test_contract checks which, in a fresh interpreter)."""
        with support.fake_isaacsim() as app_cls, mock.patch.dict(sys.modules, {"amr_sim": None}):
            self.assertEqual(self.main("--out", self.out, "--only", "sockets"), wire.EXIT_SETUP)
            self.assertEqual(app_cls.instances, [])                  # Kit never started
        self.assertFalse(os.path.exists(self.out))                   # refused before the outputs

    def test_a_report_that_cannot_be_written_is_exit_1(self):
        with support.fake_isaacsim() as app_cls, \
                mock.patch.object(smoke.Report, "write", lambda self: False):
            rc = self.main("--out", self.out, "--only", "signals")
        self.assertEqual(rc, wire.EXIT_ERROR)
        self.assertEqual(app_cls.instances[0].closes, [wire.EXIT_ERROR])
        self.assertEqual(read_json(os.path.join(self.out, wire.FILE_META))["exit_code"], wire.EXIT_ERROR)


@support.needs("rgisaac.cli")
class MainAgainstAFakeRunMainTests(MainTestBase):
    """What main() hands to paths.run_main (its documented API), with paths' other functions
    replaced by fakes of theirs: kit config, here/root, meta path, the install_signals wrapper."""

    def test_the_hand_over(self):
        from rgisaac import paths
        seen = {}
        installed = []

        def fake_check_outdir(path, root, *, create=True):
            os.makedirs(path, exist_ok=True)
            return os.path.abspath(path)

        def fake_write_pid(outdir):
            p = os.path.join(outdir, wire.FILE_TOOL_PID)
            with open(p, "x") as f:
                f.write("%d\n" % os.getpid())
            return p

        def fake_run_main(body, *, here, root, kit_config=None, meta=None, meta_path=None, log=None):
            seen.update(here=here, root=root, kit_config=kit_config, meta_path=meta_path,
                        tier=meta["tier"])
            paths.install_signals()                            # what run_main does after Kit
            ctx = types.SimpleNamespace(app=None, meta=meta, meta_path=meta_path, cleanup=[])
            rc = body(ctx)
            for fn in reversed(ctx.cleanup):
                fn()
            return rc

        with mock.patch.object(paths, "check_outdir", fake_check_outdir), \
                mock.patch.object(paths, "write_pid", fake_write_pid), \
                mock.patch.object(paths, "source_commit", lambda root: ("abc1234", False)), \
                mock.patch.object(paths, "install_signals", lambda: installed.append(1)), \
                mock.patch.object(paths, "run_main", fake_run_main):
            rc = self.main("--out", self.out, "--only", "signals", "--renderer",
                           wire.OFFLINE_RENDERER)
            self.assertEqual(installed, [1])
        self.assertEqual(rc, 0)
        self.assertEqual(os.path.realpath(seen["here"]), os.path.realpath(support.ISAAC_DIR))
        self.assertEqual(os.path.realpath(seen["root"]), os.path.realpath(support.ROOT))
        self.assertEqual(seen["kit_config"], wire.kit_config(wire.OFFLINE_RENDERER, (1280, 720),
                                                             wire.CPU_THREADS_DEFAULT))
        self.assertEqual(seen["meta_path"], os.path.join(self.out, wire.FILE_META))
        self.assertEqual(seen["tier"], "smoke")
        rep = read_json(os.path.join(self.out, wire.FILE_REPORT_JSON))
        self.assertTrue(rep["signals"]["facts"]["install_signals_observed"])
        self.assertEqual(read_json(seen["meta_path"])["source_commit"], "abc1234")


if __name__ == "__main__":
    unittest.main()
