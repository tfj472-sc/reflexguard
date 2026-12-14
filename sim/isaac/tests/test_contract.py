"""Contract tests of sim/isaac: wire.py is self-consistent and matches amr_sim and rg_bridge; every
module and entry script imports on a host without Isaac Sim (and without loading numpy); every
file has an owner and the stub markers match it; the cli flag tables are consistent; RGS1 and
control messages round-trip; the backstops, frame slots and metrics follow their rules; the
public-repository rules hold for every file under sim/isaac; every shell test under
sim/isaac/tests runs.

Run from the tree root:  python3 -m unittest discover -s sim/isaac/tests -v
One short gate-mode amr_sim run (0.5 s of wall clock, OS-assigned ports, RG_STATE_UDP removed)
pins the amr_sim facts; it asserts no timing.
"""
import ast
import io
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import unittest
from unittest import mock

import support  # noqa: F401  (sys.path)

import amr_sim  # noqa: E402
import rg_bridge as rg  # noqa: E402
from rgisaac import cli, wire  # noqa: E402

RGISAAC_DIR = os.path.join(support.ISAAC_DIR, "rgisaac")
ALL_MODULES = sorted(n[:-3] for n in os.listdir(RGISAAC_DIR)
                     if n.endswith(".py") and n != "__init__.py")
KIT_TOOLS = ("rg_isaac_run", "rg_isaac_mirror", "rg_isaac_replay", "smoke_g1", "smoke_cam")


def tap_bytes(rec_values):
    """An RGS1 datagram made the way the inline amr_sim tap makes it (no wire import): a dict
    literal in RGS1 key order with round() applied, json.dumps compact, ASCII."""
    v = rec_values
    record = {"v": 1, "run": v["run"], "seq": v["seq"], "k": v["k"], "j": v["j"],
              "t": round((v["j"] + 1) * (amr_sim.DT / amr_sim.SUB), 3),
              "x": round(v["x"], 4), "y": round(v["y"], 4), "th": round(v["th"], 4),
              "v_robot": round(v["v_robot"], 4), "vx": round(v["vx"], 4), "wz": round(v["wz"], 4),
              "why": v["why"], "applied": int(v["applied"]), "gate": v["gate"], "out": v["out"],
              "latch": v["latch"], "fresh": v["fresh"], "dec": v["dec"], "reason": v["reason"],
              "range": round(v["range_m"], 4), "nearest": round(v["nearest"], 4),
              "people": [[round(x, 4), round(y, 4)] for x, y in v["people"]],
              "goal": [round(v["goal"][0], 2), round(v["goal"][1], 2)],
              "attack": int(v["attack"]), "collision": int(v["collision"]),
              "keepout": int(v["keepout"]), "scenario": v["scenario"]}
    return json.dumps(record, separators=(",", ":"), allow_nan=False).encode("ascii")


RAW = {"run": 1733212345678, "seq": 1234, "k": 246, "j": 1233, "x": 6.123456789,
       "y": -0.000049, "th": -3.14159, "v_robot": 0.4987654, "vx": 0.5, "wz": -0.125,
       "why": "PASS", "applied": True, "gate": 1, "out": 0, "latch": 0, "fresh": 2,
       "dec": "REJECT", "reason": "UNTRUSTED_SOURCE", "range_m": 2.718281828,
       "nearest": 2.70001, "people": [(11, 2.8), (6.15, 9.0000004), (1.000001, 5.0)],
       "goal": (6, 1.5), "attack": True, "collision": False, "keepout": False,
       "scenario": "lying_cert"}


def raw_record(**over):
    kw = dict(RAW)
    kw.update(over)
    return wire.rgs1_record(**kw)


def _p(*parts):
    return "".join(parts)


# =============================================================================== wire constants
class WireConstantsTests(unittest.TestCase):
    def test_ports_match_rg_bridge(self):
        self.assertEqual(wire.PORT_PROPOSAL, rg.PORT_PROPOSAL)
        self.assertEqual(wire.PORT_DECISION, rg.PORT_DECISION)
        self.assertEqual(wire.PORT_MOTOR, rg.PORT_MOTOR)
        self.assertEqual((wire.PORT_SENSOR, wire.PORT_PERCEPT), (47802, 47803))
        self.assertEqual((wire.PORT_STATE, wire.PORT_CONTROL), (47820, 47821))
        ports = list(wire.PORTS.values())
        self.assertEqual(len(ports), len(set(ports)))
        for p in ports:
            self.assertIn(p, wire.RESERVED_PORTS)
        self.assertEqual(list(wire.RESERVED_PORTS), list(support.RESERVED_PORTS))
        self.assertEqual((wire.RESERVED_PORTS[0], wire.RESERVED_PORTS[-1]), (47800, 47821))

    def test_addresses_and_environment_names(self):
        self.assertEqual(wire.DEFAULT_ISAAC_IP, "10.146.0.10")
        self.assertEqual(wire.DEFAULT_QNX_IP, "192.168.122.146")
        self.assertIsNone(wire.DEFAULT_HOST_VPC_IP)
        self.assertIsNone(wire.DEFAULT_HOST_BR_IP)
        names = [wire.ENV_ISAAC_IP, wire.ENV_HOST_VPC_IP, wire.ENV_HOST_BR_IP, wire.ENV_QNX_IP,
                 wire.ENV_STATE_UDP, wire.ENV_WALLCLOCK_TESTS, wire.ENV_INTEGRATION,
                 wire.ENV_GCLOUD_CONFIG, wire.ENV_ISAAC_VM, wire.ENV_ISAAC_ZONE,
                 wire.ENV_IMAGE_DIGEST, wire.ENV_DRIVER_VERSION, wire.ENV_ASSET_ROOT, wire.ENV_HUB,
                 wire.ENV_HUB_IMAGE, wire.ENV_CPUSET]
        self.assertEqual(len(names), len(set(names)))
        self.assertEqual(wire.ENV_WALLCLOCK_TESTS, support.ENV_WALLCLOCK)
        self.assertEqual(wire.ENV_INTEGRATION, support.ENV_INTEGRATION)
        self.assertEqual(wire.ENV_STATE_UDP, support.ENV_STATE_UDP)
        self.assertEqual(wire.env_ipv4(wire.ENV_ISAAC_IP, {}), wire.DEFAULT_ISAAC_IP)
        self.assertIsNone(wire.env_ipv4(wire.ENV_HOST_VPC_IP, {}))
        self.assertEqual(wire.env_ipv4(wire.ENV_HOST_BR_IP, {wire.ENV_HOST_BR_IP: "192.168.122.1"}),
                         "192.168.122.1")
        self.assertEqual(wire.env_ipv4(wire.ENV_QNX_IP, {wire.ENV_QNX_IP: "  "}), wire.DEFAULT_QNX_IP)
        with self.assertRaises(ValueError):
            wire.env_ipv4(wire.ENV_ISAAC_IP, {wire.ENV_ISAAC_IP: "rg-isaac"})

    def test_exit_codes(self):
        names = [n for n, _doc in wire.EXIT_CODES.values()]
        self.assertEqual(len(names), len(set(names)))
        consts = {k: v for k, v in vars(wire).items() if k.startswith("EXIT_") and isinstance(v, int)}
        for name, code in consts.items():
            if name not in ("EXIT_SIGNAL_BASE", "EXIT_SIGNAL_MAX"):
                self.assertIn(code, wire.EXIT_CODES, name)
        self.assertEqual((wire.EXIT_USAGE, wire.EXIT_LOCK_BUSY, wire.EXIT_LAG_ABORT,
                          wire.EXIT_NO_DECISIONS, wire.EXIT_FIRST_FRAME, wire.EXIT_NO_RGM1,
                          wire.EXIT_CONTROL_TIMEOUT, wire.EXIT_SETUP, wire.EXIT_TARGET,
                          wire.EXIT_NO_CAPACITY, wire.EXIT_OUTPUT_CHECK, wire.EXIT_SKIP),
                         (2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 77))
        self.assertEqual(wire.EXIT_INTERRUPTED, wire.EXIT_SIGNAL_BASE + signal.SIGINT)
        for status in wire.DONE_STATUSES:
            self.assertIn(wire.done_exit_code(status), wire.EXIT_CODES)
        self.assertTrue(set(wire.SERVE_CONTINUES) <= set(wire.DONE_STATUSES))
        self.assertEqual(wire.DONE_EXIT["no-rgm1"], wire.EXIT_NO_RGM1)
        self.assertEqual(wire.DONE_EXIT["no-decisions"], wire.EXIT_NO_DECISIONS)
        self.assertEqual(wire.DONE_EXIT["abort-lag"], wire.EXIT_LAG_ABORT)
        with self.assertRaises(ValueError):
            wire.done_exit_code("later")
        e = wire.Abort("no-decisions", "none by t = 2 s")
        self.assertIsInstance(e, wire.ExitError)
        self.assertEqual((e.status, e.code, str(e)), ("no-decisions", 5, "none by t = 2 s"))
        with self.assertRaises(ValueError):
            wire.Abort("tired")

    def test_signal_exit_codes(self):
        for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
            code = wire.signal_exit_code(sig)
            self.assertEqual(code, 128 + sig)
            self.assertTrue(wire.is_signal_exit(code))
            e = wire.ExitError(code)            # documented: 128 + N
            self.assertEqual(e.code, code)
            name = "interrupted" if code == wire.EXIT_INTERRUPTED else "signal-%d" % sig
            self.assertEqual(wire.exit_name(code), name)
        for bad in (42, 128, 193, -1, True):
            with self.assertRaises(ValueError, msg=repr(bad)):
                wire.ExitError(bad)
        for bad in (0, 65):
            with self.assertRaises(ValueError):
                wire.signal_exit_code(bad)
        self.assertEqual(wire.exit_name(wire.EXIT_NO_CAPACITY), "no-capacity")

    def test_time_grid_and_world_match_amr_sim(self):
        self.assertEqual(wire.STEP_S, amr_sim.DT)
        self.assertEqual(wire.SUBSTEPS_PER_STEP, amr_sim.SUB)
        self.assertEqual(wire.SUBSTEP_S, amr_sim.DT / amr_sim.SUB)
        self.assertAlmostEqual(wire.STEP_TICKS * wire.TICK_S, wire.STEP_S, places=12)
        self.assertAlmostEqual(wire.SUBSTEP_TICKS * wire.TICK_S, wire.SUBSTEP_S, places=12)
        self.assertEqual(wire.STEP_TICKS, wire.SUBSTEP_TICKS * wire.SUBSTEPS_PER_STEP)
        self.assertEqual([wire.substep_ends(k) for k in range(4)], [False, True, False, True])
        self.assertTrue(wire.substep_ends(wire.STEP_TICKS - 1))    # a step's last tick ends a substep
        self.assertEqual(wire.STATUS_EVERY_STEPS, amr_sim.GATE_STATUS_STEPS)
        self.assertEqual(wire.STATUS_EVERY_TICKS, amr_sim.GATE_STATUS_STEPS * wire.STEP_TICKS)
        self.assertEqual(wire.SCENARIOS, tuple(amr_sim.SCENARIOS))
        self.assertEqual(set(wire.ATTACK_REASON), set(wire.SCENARIOS) - {"none"})
        for reason in wire.ATTACK_REASON.values():
            self.assertIn(reason, rg.REASON_NAMES.values())
        self.assertEqual(wire.ATTACK_WINDOW_S, (amr_sim.ATTACK_T0, amr_sim.ATTACK_T1))
        self.assertEqual(wire.COLLISION_M, amr_sim.COLLISION_M)
        self.assertEqual(wire.MANNEQUIN_RING_M, amr_sim.COLLISION_M)
        self.assertEqual(wire.SENSOR_MAX_M, amr_sim.SENSOR_MAX)
        self.assertEqual(wire.SENSOR_SIGMA_M, amr_sim.SENSOR_SIGMA)
        r = amr_sim.Robot()
        self.assertEqual(wire.ROBOT_START, (r.x, r.y, r.th))
        self.assertEqual(wire.N_PEOPLE, len(amr_sim.PEOPLE))
        self.assertEqual((wire.DRIVE_SHAPING_ACCEL, wire.DRIVE_SHAPING_DECEL),
                         (amr_sim.ACCEL, amr_sim.DECEL))
        zones = sorted((float(z["min_distance_m"]) for z in rg.default_spec()["separation"]["zones"]
                        if float(z["min_distance_m"]) > 0), reverse=True)
        self.assertEqual(tuple(zones), wire.SEPARATION_RINGS_M)
        self.assertLessEqual(wire.FOOTPRINT_HALF_LENGTH_M, 0.35)
        self.assertEqual(wire.PHYSICS_DT, wire.TICK_S)
        self.assertEqual(wire.PHYSICS_STEPS_PER_S * wire.PHYSICS_DT, 1.0)
        for a in (-7.0, -math.pi, 0.0, 3.0, math.pi, 9.5):
            self.assertAlmostEqual(wire.wrap_angle(a), amr_sim.wrap(a), places=12)
        # fake gate timing against the plant rule and rg_gate's lease (2 P + P/2)
        self.assertEqual(rg.plant_timeout_ms(), 50)
        self.assertEqual(wire.FAKE_GATE_VALID_FOR_US, 25000)
        self.assertAlmostEqual(wire.FAKE_GATE_LEASE_S, 2.5 * wire.FAKE_GATE_PERIOD_S)
        self.assertLess(wire.FAKE_GATE_PERIOD_S * 1000, rg.plant_timeout_ms() / 2)
        self.assertGreater(wire.FAKE_SESSION_GAP_S, wire.STEP_S)
        self.assertLess(wire.FAKE_SESSION_GAP_S, wire.QUIET_S)    # sim5's 3 s gap starts a session

    def test_whole_step_durations(self):
        self.assertEqual(wire.take_steps(45.0), 450)
        self.assertEqual(wire.take_ticks(45.0), 4500)
        self.assertEqual(wire.check_whole_steps(0.1), 1)
        self.assertEqual(wire.check_whole_steps(0.3), 3)
        self.assertEqual(wire.check_whole_steps(599.9), 5999)
        self.assertEqual(wire.check_whole_steps(600), 6000)
        for bad in (0.0, 0.04, 0.25, 45.04, 45.05, -1.0, float("nan"), float("inf"), 600.1, True,
                    "45", None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                wire.check_whole_steps(bad)

    def test_scenarios_from_arg(self):
        self.assertEqual(wire.scenarios_from_arg("all"), list(wire.SCENARIOS))
        self.assertEqual(wire.scenarios_from_arg("geofence,none"), ["geofence", "none"])
        for bad in ("", "none,", "none,none", "walk", "all,none", None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                wire.scenarios_from_arg(bad)

    def test_column_and_key_lists(self):
        for seq in (wire.RGS1_KEYS, wire.RUN_CSV_COLUMNS, wire.STATE100_COLUMNS,
                    wire.FRAMES_COLUMNS, wire.AMR_GATE_SUMMARY_KEYS, wire.AMR_GATE_META_KEYS,
                    wire.ISAAC_BLOCK_KEYS, wire.ISAAC_COUNTER_KEYS, wire.META_KEYS,
                    wire.STATE100_META_KEYS, wire.SCENE_KEYS, wire.WHY_NAMES, wire.BENCH_KEYS,
                    wire.SEGMENT_KEYS, wire.MIRROR_SEGMENT_KEYS, wire.QNX_BATCH_META_KEYS,
                    wire.PHYSICS_FACT_KEYS, wire.FRAME_KINDS, wire.PROCESS_OWN_NAMES):
            self.assertEqual(len(seq), len(set(seq)), seq)
        self.assertTrue(set(wire.SCENE_KEYS) <= set(wire.RGS1_KEYS))
        self.assertEqual(wire.AMR_GATE_COLUMNS, tuple(amr_sim.GATE_COLUMNS))
        self.assertEqual(wire.RUN_CSV_COLUMNS[-1], "contact")
        # every run.csv column takes effect either at the step start or at its end, never both
        start, end = set(wire.RUN_CSV_START_COLUMNS), set(wire.RUN_CSV_END_COLUMNS)
        self.assertFalse(start & end)
        self.assertEqual(start | end, set(wire.RUN_CSV_COLUMNS))
        self.assertEqual(set(wire.STATE100_UNITS), set(wire.STATE100_COLUMNS))
        self.assertTrue(set(wire.RGS1_ROUND) <= set(wire.RGS1_KEYS))
        # every PlantCmd.why name MotorStream can return is a WHY name
        for name in rg.OUT_NAMES.values():
            if name != "LATCHED":
                self.assertIn(name, wire.WHY_NAMES)
        self.assertIn("LATCHED", wire.WHY_NAMES)
        rule_names = [r[0] for r in wire.METRIC_RULES]
        self.assertEqual(set(rule_names), set(wire.metric_values({})))
        # timing of the process is information only: never a counter of the summary
        self.assertTrue(set(wire.INFO_ONLY) <= set(wire.BENCH_KEYS))
        self.assertFalse(set(wire.INFO_ONLY) & set(wire.ISAAC_COUNTER_KEYS))
        self.assertTrue(set(wire.SUMMARY_NULL_KEYS) <= set(wire.AMR_GATE_SUMMARY_KEYS))
        self.assertTrue(set(wire.SUMMARY_NULL_KEYS) <= set(wire.BENCH_KEYS))
        self.assertEqual(wire.MIRROR_SEGMENT_KEYS[:len(wire.SEGMENT_KEYS)], wire.SEGMENT_KEYS)
        for name, _op, _limit in wire.MIRROR_RULES:
            self.assertIn(name, wire.mirror_values({}))
        self.assertEqual(set(wire.meta_skeleton("l1", "x.py", [])), set(wire.META_KEYS))
        self.assertEqual(wire.meta_skeleton("smoke", "x.py", [])["pid"], os.getpid())
        block = wire.isaac_block_skeleton()
        self.assertEqual(list(block), list(wire.ISAAC_BLOCK_KEYS))
        self.assertEqual(list(block["counters"]), list(wire.ISAAC_COUNTER_KEYS))
        self.assertEqual(list(wire.bench_skeleton("none", 1, 1)), list(wire.BENCH_KEYS))

    def test_meta_argv_shows_the_home_directory_as_tilde(self):
        """meta.json's argv: each item through cli.mask_home, so an absolute --outdir under the
        home directory (or under its realpath) is recorded with ~; anything else as given, and
        the caller's list is left alone."""
        with support.temp_dir() as home, mock.patch.dict(os.environ, {"HOME": home}):
            real = os.path.realpath(home)
            argv = ["--outdir", os.path.join(home, "rg", "out"), "--seed", "1",
                    "--json-out=" + os.path.join(real, "s.json"), home + "2/x", "rel/x", home]
            given = list(argv)
            meta = wire.meta_skeleton("l1", "rg_isaac_run.py", argv)
        self.assertEqual(meta["argv"], ["--outdir", "~/rg/out", "--seed", "1",
                                        "--json-out=~/s.json", home + "2/x", "rel/x", "~"])
        self.assertEqual(argv, given)

    def test_monotonic_ns_is_one_clock_for_every_process(self):
        """wire.monotonic_ns is CLOCK_MONOTONIC: a child process reads a value between two
        reads of this one (time.monotonic_ns of Apple's python3 3.9 starts at 0 in each)."""
        code = ("import sys; sys.path[:0] = [%r]; from rgisaac import wire; "
                "print(wire.monotonic_ns())" % support.ISAAC_DIR)
        before = wire.monotonic_ns()
        out = subprocess.run([support.PYTHON, "-c", code], stdout=subprocess.PIPE,
                             stderr=subprocess.PIPE, universal_newlines=True, timeout=60)
        after = wire.monotonic_ns()
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertTrue(before <= int(out.stdout) <= after, (before, out.stdout, after))

    def test_recording_constants(self):
        self.assertEqual(wire.ffmpeg_size(wire.LIVE_RES_HW), "1280x720")
        self.assertEqual(wire.ffmpeg_size(wire.OFFLINE_RES_HW), "1920x1080")
        self.assertEqual(wire.frame_shape(wire.LIVE_RES_HW), (720, 1280, 3))
        self.assertEqual(wire.frame_bytes(wire.LIVE_RES_HW), 720 * 1280 * 3)
        self.assertEqual(wire.res_hw_from_wh((1280, 720)), wire.LIVE_RES_HW)
        # one frame slot per FRAME_TICKS ticks = VIDEO_RATE frames per s of sim time
        self.assertAlmostEqual(wire.FRAME_TICKS * wire.TICK_S * wire.VIDEO_RATE, 1.0)
        self.assertEqual(wire.RENDER_EVERY_DEFAULT % wire.FRAME_TICKS, 0)
        self.assertEqual((wire.QUEUE_DEPTH, wire.WARMUP_FRAMES, wire.CAMERA_TICK_RATE), (8, 60, 0))
        self.assertEqual(wire.CAMERAS[0], wire.LIVE_CAMERA)
        self.assertIn(wire.LIVE_RENDERER, wire.RENDERERS)
        self.assertIn(wire.OFFLINE_RENDERER, wire.RENDERERS)

    def test_render_schedule_and_frame_slots(self):
        for ok in (0, 4, 8, 12, 40):
            self.assertEqual(wire.check_render_every(ok), ok)
        for bad in (1, 2, 3, 5, 6, -4, True, 4.0, None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                wire.check_render_every(bad)
        ticks = range(40)
        self.assertEqual([k for k in ticks if wire.render_due(k, 0, 0)], [])
        self.assertEqual([k for k in ticks if wire.render_due(k, 4, 0)], list(range(0, 40, 4)))
        self.assertEqual([k for k in ticks if wire.render_due(k, 8, 2)], [2, 10, 18, 26, 34])
        self.assertEqual([k for k in ticks if wire.frame_slot_due(k, 2)], list(range(2, 40, 4)))
        # every render tick is a frame slot, and every take of whole steps fills whole slots
        for every in (4, 8, 12):
            for phase in range(every):
                for k in ticks:
                    if wire.render_due(k, every, phase):
                        self.assertTrue(wire.frame_slot_due(k, phase))
        self.assertEqual(wire.take_ticks(45.0) % wire.FRAME_TICKS, 0)
        self.assertEqual(wire.take_ticks(0.2) // wire.FRAME_TICKS, 5)    # 25 slots per s

    def test_kit_config(self):
        cfg = wire.kit_config(wire.LIVE_RENDERER, (1280, 720), 16)
        self.assertEqual(cfg, {"headless": True, "disable_viewport_updates": True, "width": 1280,
                               "height": 720, "renderer": "RaytracedLighting",
                               "limit_cpu_threads": 16, "extra_args": list(wire.KIT_EXTRA_ARGS)})
        dlss = wire.kit_config(wire.OFFLINE_RENDERER, (1920, 1080), 4,
                               extra_args=["--/rtx/post/dlss/execMode=2"])
        self.assertEqual(dlss["extra_args"][-1], "--/rtx/post/dlss/execMode=2")
        self.assertEqual(dlss["extra_args"][:2], list(wire.KIT_EXTRA_ARGS))
        with self.assertRaises(ValueError):
            wire.kit_config("Storm", (1280, 720), 16)

    def test_backstops(self):
        # five 45 s takes: the relay counts 390 s from the ACK; target lines equal gate_test.sh's
        self.assertEqual(wire.relay_max_seconds(5, 45.0),
                         wire.RGM1_WAIT_S + 5 * (wire.QUIET_S + 45.0) + wire.BATCH_SLACK_S)
        self.assertEqual(wire.relay_max_seconds(5, 45.0), 390.0)
        self.assertEqual((wire.guard_seconds(5, 45.0), wire.gate_seconds(5, 45.0)), (600, 900))
        self.assertEqual(wire.l0_timeout_s(45.0), 150)
        # a long batch outlives the floors: the guard covers the ACK wait and the relay's backstop
        n, d = 5, 120.0
        self.assertGreaterEqual(wire.guard_seconds(n, d),
                                wire.ACK_TIMEOUT_S + wire.relay_max_seconds(n, d))
        self.assertGreater(wire.gate_seconds(n, d), wire.guard_seconds(n, d))
        n, d = 5, wire.MAX_TAKE_S
        self.assertGreaterEqual(wire.guard_seconds(n, d), n * (d + wire.QUIET_S))
        self.assertGreater(wire.l0_timeout_s(d), d)
        for bad in ((0, 45.0), (1, 0.0), (1, float("nan"))):
            with self.assertRaises(ValueError):
                wire.relay_max_seconds(*bad)

    def test_names(self):
        self.assertEqual(wire.take_dir_name("l1", "none_physx", "20261207T101500Z"),
                         "20261207T101500Z_l1_none_physx")
        self.assertRegex(wire.take_dir_name("f1", "sim5"), wire.TAKE_DIR_RE)
        self.assertRegex(wire.take_dir_name("l1s", "split"), wire.TAKE_DIR_RE)
        for bad in (("l2", "x"), ("l1", ""), ("l1", "a b"), ("l1", "x" * 41), ("l1", "x\n")):
            with self.assertRaises(ValueError, msg=bad):
                wire.take_dir_name(*bad)
        with self.assertRaises(ValueError):                         # \Z, not $
            wire.make_batch_id("l1", "20261207T101500Z\n")
        for pattern in (wire.BATCH_ID_RE, wire.COMMIT_RE, wire.SFX_RE, wire.SHA256_RE,
                        wire.TAKE_NAME_RE, wire.TAKE_DIR_RE, wire.BATCH_DIR_RE, wire.INPUT_NAME_RE):
            self.assertTrue(pattern.pattern.endswith("\\Z"), pattern.pattern)
        self.assertEqual(wire.batch_dir_name(1), "batch01")
        self.assertEqual(wire.batch_dir_name(12), "batch12")
        self.assertRegex(wire.batch_dir_name(100), wire.BATCH_DIR_RE)
        with self.assertRaises(ValueError):
            wire.batch_dir_name(0)
        self.assertEqual(wire.take_file("none", "run"), "none_run.csv")
        self.assertEqual(wire.take_file("geofence", "state100"), "geofence_state100.csv")
        self.assertEqual(wire.take_file("slowdown", "summary"), "slowdown_summary.json")
        self.assertEqual(wire.bench_file("none"), "bench_none.json")
        self.assertTrue(wire.FILE_BENCH_SMOKE.startswith("bench"))
        self.assertTrue(wire.FILE_REPORT_JSON.startswith("report"))
        self.assertEqual(wire.l0_file("scene_text", "amr_json"), "scene_text_amr.json")
        with self.assertRaises(ValueError):
            wire.take_file("all", "run")
        self.assertEqual(wire.qnx_batch_dir_name("l0", "20261207T101500Z"), "20261207T101500Z_l0")
        self.assertRegex(wire.make_batch_id("l1"), wire.BATCH_ID_RE)
        self.assertRegex(wire.utc_stamp(0), r"^19700101T000000Z$")
        self.assertEqual(wire.utc_iso(0), "1970-01-01T00:00:00Z")
        self.assertIn(wire.FILE_TOOL_PID, wire.PROCESS_OWN_NAMES)

    def test_container_layout(self):
        hosts = [h for h, _c, _m in wire.CONTAINER_MOUNTS]
        paths = [c for _h, c, _m in wire.CONTAINER_MOUNTS]
        self.assertEqual(len(hosts), len(set(hosts)))
        self.assertEqual(len(paths), len(set(paths)))
        for host, path, mode in wire.CONTAINER_MOUNTS:
            self.assertTrue(host.startswith("~/"), host)
            self.assertTrue(path.startswith("/"), path)
            self.assertIn(mode, ("rw", "ro"))
        mounts = {c: (h, m) for h, c, m in wire.CONTAINER_MOUNTS}
        self.assertEqual(mounts[wire.CONTAINER_SRC_ROOT], (wire.VM_SRC_ROOT, "ro"))
        self.assertEqual(mounts[wire.CONTAINER_OUT_ROOT], (wire.VM_OUT_ROOT, "rw"))
        self.assertEqual(mounts[wire.CONTAINER_IN_ROOT], (wire.VM_IN_ROOT, "ro"))
        self.assertEqual(mounts["/var/cache/hub"], (wire.VM_HUB_CACHE, "rw"))
        for cache in ("/isaac-sim/.cache", "/isaac-sim/.nv/ComputeCache", "/isaac-sim/kit/cache",
                      "/isaac-sim/.nvidia-omniverse/logs", "/isaac-sim/.nvidia-omniverse/config",
                      "/isaac-sim/.local/share/ov/data", "/isaac-sim/.local/share/ov/pkg"):
            self.assertTrue(mounts[cache][0].startswith(wire.VM_DOCKER_ROOT + "/"), cache)
        self.assertTrue(set(hosts) <= set(wire.VM_HOST_DIRS))
        self.assertIn(wire.VM_TAKES_ROOT, wire.VM_HOST_DIRS)
        self.assertIn(wire.VM_LIVE_DIR, wire.VM_HOST_DIRS)
        self.assertTrue(wire.HUB_IMAGE.startswith("nvcr.io/nvidia/omniverse/hub_workstation_cache:"))
        self.assertEqual(wire.CONTAINER_UID, 1234)
        self.assertRegex("sim5_run-1", wire.INPUT_NAME_RE)

    def test_outputs_never_under_results(self):
        root = support.ROOT
        self.assertIsNotNone(wire.outdir_refused(os.path.join(root, "results"), root))
        self.assertIsNotNone(wire.outdir_refused(os.path.join(root, "results", "x", "y"), root))
        self.assertIsNotNone(wire.outdir_refused(os.path.join(root, "sim", "..", "results", "z"), root))
        self.assertIsNone(wire.outdir_refused(os.path.join(root, "results_x"), root))
        with support.temp_dir() as d:
            self.assertIsNone(wire.outdir_refused(d, root))
            link = os.path.join(d, "r")
            os.symlink(os.path.join(root, "results"), link)
            self.assertIsNotNone(wire.outdir_refused(os.path.join(link, "take"), root))
            self.assertEqual(wire.outdir_conflicts(os.path.join(d, "missing")), [])
            for name in ("live.fifo", "ffmpeg.log", "meta.json", "tool.pid", "batch01"):
                open(os.path.join(d, name), "w").close()
            self.assertEqual(wire.outdir_conflicts(d), ["batch01", "meta.json", "tool.pid"])

    def test_labels(self):
        self.assertEqual(wire.labels_for("l1-physx"), (wire.LABEL_L1_PHYSX, wire.LABEL_RANGE_L1))
        self.assertEqual(wire.labels_for("l1-legacy"), (wire.LABEL_L1_LEGACY, wire.LABEL_RANGE_L1))
        self.assertEqual(wire.labels_for("l0"), (wire.LABEL_L0,))
        self.assertEqual(wire.labels_for("evidence", offline=True),
                         (wire.LABEL_EVIDENCE, wire.LABEL_RANGE_L0, wire.LABEL_AFTERWARDS))
        self.assertEqual(wire.labels_for("mock"), (wire.LABEL_MOCK,))
        self.assertEqual(wire.labels_for("fake", offline=True),
                         (wire.LABEL_FAKE, wire.LABEL_AFTERWARDS))
        self.assertIn("NOT verified as QNX", wire.LABEL_FAKE)
        with self.assertRaises(ValueError):
            wire.labels_for("l2")
        self.assertTrue(set(wire.MIRROR_SOURCES) <= set(wire.LABEL_SOURCES))
        self.assertIn("fake", wire.MIRROR_SOURCES)
        self.assertIn("QNX 8.0 target (QEMU)", wire.LABEL_L1_PHYSX)
        self.assertIn("rg_gate's motor datagrams", wire.LABEL_L1_PHYSX)
        self.assertTrue(wire.LABEL_L0.endswith(wire.LABEL_RANGE_L0))
        for source in wire.LABEL_SOURCES:
            for text in wire.labels_for(source, offline=True):
                text.encode("ascii")
                self.assertEqual(forbidden_in(text), [], text)

    def test_the_l1_label_source_needs_the_targets_proof(self):
        """A runner batch is labelled as the QNX target's only with a GO that carries a clean
        commit and both binaries' sha256 (qnx_batch.sh --l1 through the relay), from a remote
        controller, with a remote RGM1 source; fake_gate's GO, loopback and --start-on now give
        "fake" (review finding: fake-gate takes passed as QNX runs)."""
        proof = {"commit": "a" * 40, "sfx": "isb1", "bins": {"rg_gate": "0" * 64,
                                                             "rg_guardd": "1" * 64}}
        go = wire.control_go("b1", ["none"], 45.0, 1, **proof)
        L = wire.l1_label_source
        self.assertTrue(wire.go_proves_target(go))
        self.assertEqual(L("physx", qnx_ip="10.146.0.2", go=go, peer=("10.146.0.2", 47821)),
                         "l1-physx")
        self.assertEqual(L("legacy", qnx_ip="10.146.0.2", go=go, peer="10.146.0.2"),
                         "l1-legacy")
        for kw in ({"go": None, "peer": None},                                   # no GO
                   {"go": wire.control_go("b1", ["none"], 45.0, 1), "peer": "10.0.0.2"},
                   {"go": go, "peer": ("127.0.0.1", 47821)},
                   {"go": go, "peer": "127.9.9.9"},
                   {"go": go, "peer": None},
                   {"go": go, "peer": "rg-isaac"},                               # no literal
                   {"go": dict(go, commit="unknown"), "peer": "10.0.0.2"},
                   {"go": dict(go, commit="a" * 7 + "-DIRTY"), "peer": "10.0.0.2"},
                   {"go": dict(go, bins={"rg_gate": "0" * 64}), "peer": "10.0.0.2"},
                   {"go": dict(go, bins={"rg_gate": "0" * 64, "rg_guardd": None}),
                    "peer": "10.0.0.2"}):
            with self.subTest(**{k: str(v) for k, v in kw.items()}):
                self.assertEqual(L("physx", qnx_ip="10.146.0.2", **kw), "fake")
        self.assertEqual(L("physx", qnx_ip="127.0.0.1", go=go, peer="10.0.0.2"), "fake")
        with self.assertRaises(ValueError):
            L("primitive", qnx_ip="10.146.0.2", go=go, peer="10.0.0.2")
        self.assertTrue(wire.is_loopback_ip("127.0.0.1"))
        self.assertTrue(wire.is_loopback_ip(" 127.10.0.1 "))
        self.assertFalse(wire.is_loopback_ip("10.146.0.10"))
        with self.assertRaises(ValueError):
            wire.is_loopback_ip("localhost")
        self.assertEqual(wire.MIRROR_SEGMENT_KEYS[-1], "sender")

    def test_halo(self):
        self.assertEqual(wire.halo(1, 0), "green")
        self.assertEqual(wire.halo(1, 4), "amber")
        self.assertEqual(wire.halo(0, 2), "red")
        self.assertEqual(wire.halo(-1, -1), "red")

    def test_quaternions(self):
        self.assertEqual(wire.yaw_to_quat_wxyz(0.0), (1.0, 0.0, 0.0, 0.0))
        w, x, y, z = wire.yaw_to_quat_wxyz(math.pi / 2)
        self.assertAlmostEqual(w, math.sqrt(0.5))
        self.assertAlmostEqual(z, math.sqrt(0.5))
        self.assertEqual((x, y), (0.0, 0.0))
        for th in (-3.0, -1.0, 0.0, 0.25, 1.5, 3.1):
            self.assertAlmostEqual(wire.quat_wxyz_to_yaw(wire.yaw_to_quat_wxyz(th)), th, places=12)
            q = wire.yaw_to_quat_wxyz(th)
            self.assertAlmostEqual(sum(c * c for c in q), 1.0, places=12)
        for th in (math.pi, -math.pi, 3 * math.pi, 7.0):
            yaw = wire.quat_wxyz_to_yaw(wire.yaw_to_quat_wxyz(th))
            self.assertTrue(-math.pi <= yaw < math.pi, (th, yaw))
            self.assertAlmostEqual(math.cos(yaw), math.cos(th), places=9)
            self.assertAlmostEqual(math.sin(yaw), math.sin(th), places=9)
        # the negated quaternion is the same rotation
        q = wire.yaw_to_quat_wxyz(1.2)
        self.assertAlmostEqual(wire.quat_wxyz_to_yaw([-c for c in q]), 1.2, places=12)

    def test_physx_robot_switches(self):
        S, d = wire.physx_robot_switches, wire.PHYSX_ROBOT_DEFAULTS
        for none in ((), None, {}, []):
            self.assertEqual(S(none), d)
        self.assertIsNot(S(), d)                                     # a new dict each call
        self.assertEqual(list(S([("damping", "5")])), list(d))       # in the defaults' order
        self.assertEqual(set(wire.PHYSX_ROBOT_CHOICES) | set(wire.PHYSX_ROBOT_RANGES), set(d))
        self.assertEqual(set(wire.PHYSX_ROBOT_CHOICES) & set(wire.PHYSX_ROBOT_RANGES), set())
        for name, choices in wire.PHYSX_ROBOT_CHOICES.items():
            self.assertIn(d[name], choices)
            for value in choices:
                self.assertEqual(S([(name, value)])[name], value)
        for name, (lo, hi) in wire.PHYSX_ROBOT_RANGES.items():
            self.assertTrue(lo <= d[name] <= hi, name)
            self.assertIsInstance(d[name], float)
            for value, want in ((lo, lo), (hi, hi), (str(hi), hi), (" %g " % lo, lo),
                                (int(hi), hi)):                       # bounds included
                got = S([(name, value)])[name]
                self.assertEqual((got, type(got)), (want, float), (name, value))
        merged = S([("look", "twin"), ("gap_mm", "3")])
        self.assertEqual(merged, dict(d, look="twin", gap_mm=3.0))
        self.assertEqual(S({"damping": 5730, "combine": "multiply"}),
                         dict(d, damping=5730.0, combine="multiply"))
        self.assertEqual(S(merged), merged)                          # resolved switches pass again
        self.assertEqual(json.loads(json.dumps(merged, allow_nan=False)), merged)
        for bad in ([("hide", "1")], [("look", "twin"), ("look", "links")], [("look", "both")],
                    [("root", "Chassis")], [("combine", "average")], [("flush", True)],
                    [("gap_mm", "11")], [("gap_mm", -0.5)], [("damping", "0")],
                    [("damping", "nan")], [("damping", float("inf"))], [("gap_mm", "3mm")],
                    [("gap_mm", True)], [("gap_mm", None)], [("gap_mm", 10 ** 400)],
                    [("look",)], {"Look": "twin"}, {1: "twin"}):
            with self.assertRaises(ValueError, msg=repr(bad)):
                S(bad)
        self.assertEqual(wire.LOOK_PRIM.rsplit("/", 1)[0], wire.WORLD_PRIM)
        self.assertNotIn(wire.LOOK_PRIM, (wire.ROBOT_PRIM, wire.OWN_PRIM, wire.PEOPLE_PRIM))

    def test_ipv4_parsing(self):
        self.assertEqual(wire.parse_ipv4("10.146.0.010"), "10.146.0.10")
        self.assertEqual(wire.parse_ipv4_port("127.0.0.1:47820"), ("127.0.0.1", 47820))
        self.assertEqual(wire.parse_ipv4_port("127.0.0.1:0", allow_zero=True), ("127.0.0.1", 0))
        for bad in ("localhost:1", "1.2.3:4", "1.2.3.256:4", "1.2.3.4", "1.2.3.4:0",
                    "1.2.3.4:65536", "1.2.3.4:x", "[::1]:5", ":5", None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                wire.parse_ipv4_port(bad)

    def test_write_json_atomic(self):
        with support.temp_dir() as d:
            path = os.path.join(d, "summary.json")
            wire.write_json_atomic(path, [{"a": 1}])
            wire.write_json_atomic(path, [{"a": 1}, {"b": [1.5, None]}])
            with open(path) as f:
                text = f.read()
            self.assertEqual(json.loads(text), [{"a": 1}, {"b": [1.5, None]}])
            self.assertTrue(text.endswith("\n"))
            self.assertEqual(os.listdir(d), ["summary.json"])
            with self.assertRaises(ValueError):
                wire.write_json_atomic(path, {"x": float("nan")})
            self.assertEqual(os.listdir(d), ["summary.json"])


# =============================================================================== amr_sim facts
class AmrFactsTests(unittest.TestCase):
    """One gate-mode amr_sim run (legacy, 0.5 s, nothing answering) and one decision-mode run with
    the embedded mock, on OS-assigned ports and without the caller's RG_STATE_UDP: the headers,
    keys and status line wire.py copies."""

    @classmethod
    def setUpClass(cls):
        cls.tmp_ctx = support.temp_dir()
        cls.tmp = cls.tmp_ctx.__enter__()
        sink = support.bound_udp_socket()
        try:
            cls.status = io.StringIO()
            cls.gate_csv = os.path.join(cls.tmp, "gate.csv")
            with support.no_state_tap():
                cls.gate = amr_sim.run("none", True, qnx_ip="127.0.0.1", seed=1, duration=0.5,
                                       csv_path=cls.gate_csv, proposal_port=sink.getsockname()[1],
                                       decision_port=support.free_udp_port(), realtime=True,
                                       motion="legacy", actuation="gate",
                                       motor_port=support.free_udp_port(), status=cls.status)
        finally:
            sink.close()
        cls.dec_csv = os.path.join(cls.tmp, "dec.csv")
        with support.no_state_tap():
            cls.dec = amr_sim.run("none", True, None, 1, 0.2, cls.dec_csv,
                                  support.free_udp_port(), support.free_udp_port(), motion="legacy")

    @classmethod
    def tearDownClass(cls):
        cls.tmp_ctx.__exit__(None, None, None)

    @staticmethod
    def read(path):
        with open(path) as f:
            first = f.readline()
            header = f.readline().strip().split(",")
        assert first.startswith(wire.CSV_META_PREFIX)
        return json.loads(first[len(wire.CSV_META_PREFIX):]), header

    def test_gate_csv_header_and_meta(self):
        meta, header = self.read(self.gate_csv)
        self.assertEqual(tuple(header), wire.AMR_GATE_CSV_COLUMNS)
        self.assertEqual(tuple(meta), wire.AMR_GATE_META_KEYS)
        self.assertEqual(wire.RUN_CSV_COLUMNS, tuple(header) + wire.RUN_CSV_APPENDED)

    def test_decision_csv_header(self):
        _meta, header = self.read(self.dec_csv)
        self.assertEqual(tuple(header), wire.AMR_BASE_COLUMNS)

    def test_gate_summary_keys(self):
        self.assertEqual(tuple(self.gate), wire.AMR_GATE_SUMMARY_KEYS)
        self.assertNotIn("state_tap", self.gate)
        self.assertEqual(tuple(self.gate["plant"]), rg.MOTOR_COUNTERS)
        self.assertEqual(self.gate["steps"], wire.take_steps(0.5))

    def test_status_line_format(self):
        lines = self.status.getvalue().splitlines()
        self.assertEqual(len(lines), 1, lines)
        self.assertRegex(lines[0], wire.STATUS_LINE_RE)
        self.assertEqual(wire.STATUS_T_RE.match(lines[0]).group(1), "0.5")
        self.assertIsNone(wire.RELAY_LINE_RE.match(lines[0]))
        self.assertIsNone(wire.STATUS_LINE_RE.match(
            "t=1.0 relay leg1 10/10 leg2 10/10 drop 0 ctl acked"))
        self.assertTrue(wire.status_take_header(1, 2, "none", 1, 45.0, "l1_x").startswith("#"))


# =============================================================================== imports, owners
class ImportTests(unittest.TestCase):
    def test_every_module_imports_with_a_docstring(self):
        self.assertEqual(sorted(ALL_MODULES), sorted(__import__("rgisaac").__all__))
        for name in ALL_MODULES:
            mod = __import__("rgisaac." + name, fromlist=["_"])
            self.assertTrue((mod.__doc__ or "").strip(), name)
        for name in support.ENTRY_SCRIPTS:
            mod = support.load_entry(name)
            self.assertTrue((mod.__doc__ or "").strip(), name)
            self.assertTrue(callable(getattr(mod, "main", None)), name)

    def test_no_isaac_and_no_numpy_at_import_time(self):
        """A fresh interpreter imports every module and entry script: no Isaac Sim, Omniverse,
        USD, Warp or numpy module may be loaded by that (they belong inside functions)."""
        code = ("import sys\n"
                "sys.path[:0] = [%r, %r, %r]\n"
                "import importlib\n"
                "for m in %r: importlib.import_module('rgisaac.' + m)\n"
                "for m in %r: importlib.import_module(m)\n"
                "bad = sorted(m for m in sys.modules if m.split('.')[0] in %r)\n"
                "print(','.join(bad))\n") % (support.ISAAC_DIR, support.SIM_DIR,
                                             support.BRIDGE_DIR, ALL_MODULES,
                                             support.ENTRY_SCRIPTS,
                                             support.ISAAC_MODULE_ROOTS + ("numpy",))
        out = subprocess.run([support.PYTHON, "-c", code], cwd=support.ROOT,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                             universal_newlines=True, timeout=120)
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertEqual(out.stdout.strip(), "", "loaded at import time: %s" % out.stdout)

    def test_entry_scripts_put_the_tree_first(self):
        for name in support.ENTRY_SCRIPTS:
            mod = support.load_entry(name)
            self.assertEqual(os.path.realpath(mod.HERE), os.path.realpath(support.ISAAC_DIR), name)
            self.assertEqual(os.path.realpath(mod.ROOT), os.path.realpath(support.ROOT), name)

    def test_every_file_has_one_owner(self):
        missing = []
        for d, dirs, files in os.walk(support.ISAAC_DIR):
            dirs[:] = [x for x in dirs if x != "__pycache__"]
            for name in files:
                if not name.endswith((".py", ".sh", ".md", ".png")):
                    continue
                rel = os.path.relpath(os.path.join(d, name), support.ISAAC_DIR).replace(os.sep, "/")
                if support.owner_of(rel) is None:
                    missing.append(rel)
        self.assertEqual(missing, [], "files without a build group (support.OWNERS)")
        for group in support.OWNERS.values():
            self.assertIn(group, support.GROUPS)
        self.assertEqual(support.owner_of("tests/test_cli_relay.py"), "F1")
        self.assertEqual(support.owner_of("tests/test_vm_dry_take.sh"), "F6")
        self.assertIsNone(support.owner_of("tests/test_unplanned.py"))

    def test_stub_markers_match_their_owners(self):
        names = [("rgisaac/%s.py" % m, "rgisaac." + m) for m in ALL_MODULES]
        names += [("%s.py" % m, m) for m in support.ENTRY_SCRIPTS]
        for rel, mod_name in names:
            group = support.stub_group(mod_name)
            if group is not None:
                self.assertEqual(group, support.OWNERS[rel], rel)
        self.assertIsNone(support.stub_group("rgisaac.wire"))

    def test_no_stub_remains_in_the_integration_run(self):
        """Every group's module is implemented, except those of an optional group (reported by
        the next test)."""
        if not support.integration_enabled():
            self.skipTest("set %s=1 for the integration run" % support.ENV_INTEGRATION)
        stubs = [m for m in ["rgisaac." + n for n in ALL_MODULES] + list(support.ENTRY_SCRIPTS)
                 if support.stub_group(m) and support.stub_group(m) not in support.OPTIONAL_GROUPS]
        self.assertEqual(stubs, [])

    def test_optional_stubs_are_reported_in_the_integration_run(self):
        """A stub of an optional group (support.OPTIONAL_GROUPS) is named in a skip."""
        if not support.integration_enabled():
            self.skipTest("set %s=1 for the integration run" % support.ENV_INTEGRATION)
        self.assertEqual(support.OPTIONAL_GROUPS, ("P",))
        optional = ["%s (group %s, optional)" % (m, support.stub_group(m))
                    for m in ["rgisaac." + n for n in ALL_MODULES] + list(support.ENTRY_SCRIPTS)
                    if support.stub_group(m) in support.OPTIONAL_GROUPS]
        if optional:
            self.skipTest("still a stub: %s" % ", ".join(optional))

    def test_kit_tools_use_the_one_exit_path(self):
        """Every Kit tool's code (not only its docstring) calls paths.run_main once implemented."""
        for name in KIT_TOOLS:
            if support.stub_group(name):
                continue
            with open(os.path.join(support.ISAAC_DIR, name + ".py")) as f:
                tree = ast.parse(f.read())
            calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
                     and isinstance(n.func, ast.Attribute) and n.func.attr == "run_main"]
            self.assertTrue(calls, "%s.py never calls paths.run_main" % name)

    def test_kit_tools_load_their_body_modules_before_run_main(self):
        """Section 2: paths.assert_own checks only loaded modules, so each Kit tool imports its
        body's modules before it hands over to run_main. A fresh interpreter per tool, with
        run_main replaced by a probe that lists what is loaded at the hand-over."""
        common = {"amr_sim", "mock_qnx", "rg_bridge", "rgisaac.recorder"}
        scene = common | {"rgisaac.scene_own", "rgisaac.scene_isaac"}
        with support.temp_dir() as d:
            inp = os.path.join(d, "in.jsonl")
            with open(inp, "wb") as f:
                for j in range(10):
                    f.write(wire.rgs1_encode(raw_record(seq=j + 1, j=j, k=j // 5)) + b"\n")
            cases = (
                ("rg_isaac_run", ["--world", "2d", "--qnx-ip", "127.0.0.1", "--start-on", "now",
                                  "--proposal-port", support.free_udp_port(),
                                  "--decision-port", support.free_udp_port(),
                                  "--motor-port", support.free_udp_port()],
                 common | {"rgisaac.core", "rgisaac.world2d"}),
                ("rg_isaac_mirror", ["--bind", "127.0.0.1",
                                     "--state-port", support.free_udp_port()], scene),
                ("rg_isaac_replay", [inp, "--source", "evidence", "--contact-sheet"], scene),
                ("smoke_g1", ["--only", "sockets"], scene | {"rgisaac.world_isaac"}),
                ("smoke_cam", ["--cam-model", "yolox_s.onnx"],
                 scene | {"rgisaac.camgeom", "rgisaac.camworker", "rgisaac.detector"}),
            )
            for tool, args, want in cases:
                with self.subTest(tool=tool):
                    argv = [str(a) for a in args] + (
                        [] if tool == "smoke_cam" else ["--outdir", os.path.join(d, tool)])
                    code = ("import sys\n"
                            "sys.path[:0] = [%r, %r, %r]\n"
                            "from rgisaac import paths\n"
                            "seen = []\n"
                            "def probe(body, **kw):\n"
                            "    seen.extend(sys.modules)\n"
                            "    return 0\n"
                            "paths.run_main = probe\n"
                            "import %s as tool\n"
                            "rc = tool.main(%r)\n"
                            "print(' '.join(seen))\n"
                            "sys.exit(rc)\n") % (support.ISAAC_DIR, support.SIM_DIR,
                                                 support.BRIDGE_DIR, tool, argv)
                    env = dict(os.environ)
                    env.pop(support.ENV_STATE_UDP, None)
                    r = subprocess.run([support.PYTHON, "-c", code], cwd=support.ROOT, env=env,
                                       stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                       universal_newlines=True, timeout=120)
                    self.assertEqual(r.returncode, 0, r.stderr[-2000:])
                    loaded = set(r.stdout.split())
                    self.assertEqual(sorted(want - loaded), [], "loaded only in the body")
                    self.assertEqual(sorted(m for m in loaded if m.split(".")[0] in
                                            support.ISAAC_MODULE_ROOTS + ("numpy",)), [])


# =============================================================================== cli tables
EXPECTED_RUN_FLAGS = ("--actuation", "--qnx-ip", "--realtime", "--motion", "--seed", "--duration",
                      "--scenario", "--proposal-port", "--decision-port", "--motor-port",
                      "--plant-timeout-ms", "--world", "--plant-model", "--drive-shaping",
                      "--robot", "--physx-robot", "--env", "--render-every", "--render-phase",
                      "--res", "--renderer", "--cpu-threads", "--video", "--outdir", "--json-out",
                      "--serve", "--start-on", "--control-port", "--abort-lag-s", "--camera",
                      "--state-udp", "--range-source", "--cam-model", "--cam-ort-dir",
                      "--people-look")


class CliTableTests(unittest.TestCase):
    def test_tables_are_consistent(self):
        self.assertEqual(set(cli.FLAGS), set(cli.PROGS))
        for tool, flags in cli.FLAGS.items():
            opts = [o for f in flags for o in f.opts]
            self.assertEqual(len(opts), len(set(opts)), tool)
            dests = [f.dest for f in flags]
            self.assertEqual(len(dests), len(set(dests)), tool)
            for f in flags:
                self.assertIn(f.kind, cli.KINDS, (tool, f.dest))
                self.assertTrue(f.help is not None, (tool, f.dest))
                if f.env is not None:
                    self.assertTrue(f.env.startswith("RG_"), (tool, f.dest))
                    self.assertIn(f.env, vars(wire).values(), (tool, f.dest))
                if f.kind == "bool":
                    self.assertIs(f.default, False, (tool, f.dest))
                if f.choices is not None and f.default is not None:
                    items = f.default.split(",") if f.kind == "list" else [f.default]
                    for item in items:
                        self.assertIn(item, f.choices, (tool, f.dest))
                if f.required and f.env is None:
                    self.assertIsNone(f.default, (tool, f.dest))
                (f.help or "") % ()       # a valid %-format string (argparse expands it)

    def test_runner_flags(self):
        opts = {o for f in cli.RUN_FLAGS for o in f.opts}
        self.assertEqual(opts, set(EXPECTED_RUN_FLAGS))
        d = {f.dest: f for f in cli.RUN_FLAGS}
        self.assertEqual((d["proposal_port"].default, d["decision_port"].default,
                          d["motor_port"].default, d["control_port"].default),
                         (47800, 47801, 47804, 47821))
        self.assertEqual((d["render_every"].default, d["render_phase"].default, d["res"].default,
                          d["cpu_threads"].default, d["abort_lag_s"].default,
                          d["start_on"].default, d["renderer"].default),
                         (4, 0, (1280, 720), 16, 1.0, "go", "RaytracedLighting"))
        wire.check_render_every(d["render_every"].default)
        self.assertEqual(d["state_udp"].kind, "hostport")
        self.assertIsNone(d["state_udp"].default)
        # the robot-camera range is opt-in: the defaults are the take as before
        self.assertEqual((d["range_source"].default, d["cam_model"].default,
                          d["cam_ort_dir"].default, d["people_look"].default),
                         ("truth", None, None, "capsule"))

    def test_other_tools(self):
        mirror = {f.dest: f for f in cli.MIRROR_FLAGS}
        self.assertEqual(mirror["state_port"].default, wire.PORT_STATE)
        self.assertAlmostEqual(mirror["delay_ms"].default, 60.0)
        self.assertEqual((mirror["source"].default, mirror["source"].choices),
                         ("l0", wire.MIRROR_SOURCES))
        replay = {f.dest: f for f in cli.REPLAY_FLAGS}
        self.assertEqual(replay["res"].default, (1920, 1080))
        self.assertEqual(replay["renderer"].default, wire.OFFLINE_RENDERER)
        self.assertEqual((replay["contact_sheet"].kind, replay["poses"].kind), ("bool", "path"))
        relay = {f.dest: f for f in cli.RELAY_FLAGS}
        self.assertEqual(relay["vpc_ip"].env, wire.ENV_HOST_VPC_IP)
        self.assertEqual(relay["br_ip"].env, wire.ENV_HOST_BR_IP)
        self.assertEqual(relay["isaac_ip"].default, wire.DEFAULT_ISAAC_IP)
        self.assertEqual(relay["qnx_ip"].default, wire.DEFAULT_QNX_IP)
        fake = {f.dest: f.default for f in cli.FAKE_GATE_FLAGS}
        self.assertEqual(wire.parse_ipv4_port(fake["listen"]), ("127.0.0.1", wire.PORT_PROPOSAL))
        self.assertEqual(wire.parse_ipv4_port(fake["plant"]), ("127.0.0.1", wire.PORT_MOTOR))
        for check in ("physics", "signals", "camera", "timing"):
            self.assertIn(check, cli.SMOKE_CHECKS)
        overlay = {f.dest: f for f in cli.OVERLAY_FLAGS}
        self.assertEqual(overlay["segment"].kind, "str")
        for flags in cli.FLAGS.values():
            for f in flags:
                if f.dest == "duration":
                    wire.check_whole_steps(f.default)


# =============================================================================== RGS1
class Rgs1Tests(unittest.TestCase):
    def test_round_trip_and_canonical_bytes(self):
        rec = raw_record()
        self.assertEqual(tuple(rec), wire.RGS1_KEYS)
        data = wire.rgs1_encode(rec)
        self.assertEqual(wire.rgs1_decode(data), rec)
        self.assertEqual(wire.rgs1_encode(wire.rgs1_decode(data)), data)
        self.assertLessEqual(len(data), wire.RGS1_MAX_BYTES)
        self.assertEqual(rec["t"], 24.68)
        self.assertEqual(rec["y"], -0.0)
        self.assertEqual(rec["goal"], [6, 1.5])

    def test_the_tap_recipe_is_canonical(self):
        data = tap_bytes(RAW)
        self.assertEqual(wire.rgs1_decode(data), raw_record())
        self.assertEqual(data, wire.rgs1_encode(raw_record()))
        for j in (0, 1, 4, 5, 4999, 22499):
            self.assertEqual(round((j + 1) * (amr_sim.DT / amr_sim.SUB), 3), wire.rgs1_t(j))

    def test_a_non_finite_value_raises_valueerror_in_the_tap_recipe(self):
        """Why the tap's try covers Exception, not only OSError: json.dumps(allow_nan=False)
        raises ValueError for a NaN, and that must be counted, never raised into amr_sim."""
        with self.assertRaises(ValueError):
            tap_bytes(dict(RAW, x=float("nan")))
        with self.assertRaises(ValueError):
            raw_record(x=float("inf"))

    def test_worst_case_size(self):
        rec = raw_record(run=wire.MAX_SAFE_INT, seq=wire.MAX_SAFE_INT, k=wire.MAX_SAFE_INT // 5,
                         j=wire.MAX_SAFE_INT // 5 * 5, x=-999.12345, y=-999.12345, th=-3.1416,
                         v_robot=-99.12345, vx=-99.12345, wz=-99.12345, why="VALID_EXPIRED",
                         applied=False, gate=0, out=255, latch=255, fresh=255,
                         dec="REJECT", reason="UNTRUSTED_SOURCE", range_m=9.87654,
                         nearest=999.12345, people=[(-999.12345, -999.12345)] * 3,
                         goal=(-999.123, -999.123), scenario="scene_text")
        self.assertLess(len(wire.rgs1_encode(rec)), 700)

    def test_no_datagram_record(self):
        rec = raw_record(why="NO_STREAM", applied=False, gate=-1, out=-1, latch=-1, fresh=-1,
                         dec="NONE", reason="-", k=0, j=0)
        self.assertEqual(wire.rgs1_decode(wire.rgs1_encode(rec)), rec)
        self.assertEqual(rec["t"], 0.02)

    def refused(self, data, kind):
        with self.assertRaises(wire.WireError) as cm:
            wire.rgs1_decode(data)
        self.assertEqual(cm.exception.kind, kind, cm.exception)

    def mutated(self, **changes):
        rec = dict(raw_record())
        rec.update(changes)
        return json.dumps(rec, separators=(",", ":")).encode("ascii")

    def test_refusals(self):
        good = wire.rgs1_encode(raw_record())
        self.refused(good + b" " * (wire.RGS1_MAX_BYTES - len(good) + 1), "oversize")
        self.refused(good.replace(b"lying_cert", "lying_cért".encode("utf-8")), "encoding")
        self.refused(b"{not json", "json")
        self.refused(good.replace(b'"x":6.1235', b'"x":NaN'), "json")
        self.refused(good.replace(b'"x":6.1235', b'"x":Infinity'), "json")
        self.refused(b"[1,2,3]", "type")
        self.refused(good.replace(b'"v":1,', b""), "keys")
        self.refused(good[:-1] + b',"extra":0}', "keys")
        self.refused(self.mutated(applied=True), "type")
        self.refused(self.mutated(seq=0), "range")
        self.refused(self.mutated(t=24.7), "range")
        self.refused(self.mutated(j=1240), "range")
        self.refused(self.mutated(why="PASS", applied=0), "range")
        self.refused(self.mutated(why="WALK"), "range")
        self.refused(self.mutated(dec="NONE\n"), "range")         # \Z, not $: no trailing newline
        self.refused(self.mutated(reason="STALE\n"), "range")
        self.refused(self.mutated(gate=-1), "range")
        self.refused(self.mutated(people=[[1.0, 2.0]] * 2), "type")
        self.refused(self.mutated(scenario="all"), "range")
        self.refused(self.mutated(range=10.5), "range")
        self.refused(good.replace(b",", b", "), "canonical")
        reordered = dict(raw_record())
        reordered = {"run": reordered.pop("run"), **reordered}
        self.refused(json.dumps(reordered, separators=(",", ":")).encode("ascii"), "canonical")
        with self.assertRaises(TypeError):
            wire.rgs1_decode("text")
        self.assertEqual(wire.rgs1_decode(good.replace(b",", b", "), canonical=False), raw_record())


# =============================================================================== control
class ControlTests(unittest.TestCase):
    def go(self, **over):
        kw = {"batch": "l1_20261207T101500Z", "scenarios": ["none", "geofence"],
              "duration": 45.0, "seed": 1, "n": 1, "commit": "7e132ec" + "0" * 33,
              "sfx": "isb1207101500", "bins": {"rg_guardd": "a" * 64, "rg_gate": "b" * 64}}
        kw.update(over)
        batch, scenarios, duration, seed = (kw.pop(k) for k in ("batch", "scenarios", "duration",
                                                                 "seed"))
        return wire.control_go(batch, scenarios, duration, seed, **kw)

    def test_round_trips(self):
        for msg in (self.go(), self.go(n=7, commit=None, sfx=None, bins=None),
                    self.go(commit="7e132ec-DIRTY", bins={"rg_gate": None}),
                    wire.control_ack("l1_x", 3),
                    wire.control_done("l1_x", "ok", 2, 2),
                    wire.control_done("fg_1", "no-rgm1", 0, 5, "no RGM1 from 127.0.0.1 in 30 s")):
            data = wire.control_encode(msg)
            self.assertLessEqual(len(data), wire.CONTROL_MAX_BYTES)
            back = wire.control_decode(data)
            self.assertEqual(back, msg)
            self.assertEqual(tuple(back), wire.CONTROL_KEYS[msg["type"]])
        data = wire.control_encode(self.go())
        self.assertLess(data.index(b'"rg_gate"'), data.index(b'"rg_guardd"'))

    def test_done_detail_is_sanitised(self):
        msg = wire.control_done("b", "error", 0, 1, "café\n" + "x" * 300)
        self.assertEqual(len(msg["detail"]), wire.DETAIL_MAX)
        self.assertTrue(msg["detail"].startswith("caf??"))

    def refused(self, msg, kind):
        with self.assertRaises(wire.WireError) as cm:
            wire.control_decode(json.dumps(msg, separators=(",", ":")).encode("ascii"))
        self.assertEqual(cm.exception.kind, kind, cm.exception)

    def test_refusals(self):
        go = self.go()
        self.refused(dict(go, proto="rgs1"), "range")
        self.refused(dict(go, v=2), "range")
        self.refused(dict(go, type="HELLO"), "keys")
        self.refused(dict(go, batch="bad id"), "range")
        self.refused(dict(go, batch="abc\n"), "range")              # \Z, not $: no trailing newline
        self.refused(dict(go, sfx="isb1\n"), "range")
        self.refused(dict(go, n=0), "range")
        self.refused(dict(go, scenarios=["walk"]), "range")
        self.refused(dict(go, scenarios=["none", "none"]), "range")
        self.refused(dict(go, scenarios=[]), "range")
        self.refused(dict(go, duration=0.04), "range")
        self.refused(dict(go, duration=0.25), "range")      # not a whole number of steps
        self.refused(dict(go, duration=45.04), "range")
        self.refused(dict(go, duration=601), "range")
        self.refused(dict(go, seed=-1), "range")
        self.refused(dict(go, commit="HEAD"), "range")
        self.refused(dict(go, bins={"rg_monitor": None}), "keys")
        self.refused(dict(go, bins={"rg_gate": "abc"}), "range")
        go_extra = dict(go)
        go_extra["extra"] = 1
        self.refused(go_extra, "keys")
        done = wire.control_done("b", "ok", 1, 1)
        self.refused(dict(done, takes=2), "range")
        self.refused(dict(done, status="later"), "range")
        self.refused(dict(done, detail="a\tb"), "range")
        with self.assertRaises(wire.WireError):
            wire.control_decode(b" " + wire.control_encode(done))

    def test_control_timing(self):
        self.assertEqual((wire.GO_RESEND_S, wire.RGM1_WAIT_S, wire.QUIET_S, wire.FAIL_FAST_S),
                         (1.0, 30.0, 3.0, 2.0))
        self.assertEqual((wire.DONE_REPEAT, wire.DONE_REPEAT_GAP_S), (3, 0.05))
        self.assertLess(wire.KIT_PUMP_S, wire.GO_RESEND_S)


# =============================================================================== metrics
def good_summary(scenario="none", **counters):
    c = {"steps": 450, "motor_rx": 4500, "substeps": 2250, "plant_timeout_substeps": 0,
         "plant_unconfirmed": 2, "gate_latched_substeps": 5, "decisions_observed": 449,
         "proposals_sent": 450, "stale_decisions": 0, "max_proposal_interval_ms": 101.0,
         "max_range_interval_ms": 101.0, "render_ticks": 1125, "renders_skipped": 3}
    c.update(counters)
    reasons = {"REJECT/" + wire.ATTACK_REASON[scenario]: 10} if scenario in wire.ATTACK_REASON else {}
    return {"scenario": scenario, "collisions": 0, "keepout_steps": 0, "goals_reached": 2,
            "non_accept_by_reason": reasons, "isaac": {"counters": c}}


class MetricsTests(unittest.TestCase):
    def test_a_good_take_passes(self):
        for sc in wire.SCENARIOS:
            j = wire.judge_take(good_summary(sc))
            self.assertEqual(j["verdict"], "PASS", (sc, j["verdicts"]))
            self.assertIsNone(j["clip_verdict"])
        self.assertEqual(wire.judge_take(good_summary(), clip=True)["clip_verdict"], "PASS")

    def test_each_rule_fails_alone(self):
        cases = {"max_proposal_interval_ms": {"max_proposal_interval_ms": 141.0},
                 "max_range_interval_ms": {"max_range_interval_ms": 201.0},
                 "motor_rx_ratio": {"motor_rx": 4049},
                 "timeout_substep_ratio": {"plant_timeout_substeps": 113},
                 "unconfirmed_substep_ratio": {"plant_unconfirmed": 23},
                 "latched_substep_ratio": {"gate_latched_substeps": 226},
                 "decision_ratio": {"decisions_observed": 427},
                 "stale_decisions": {"stale_decisions": 3}}
        for rule, counters in cases.items():
            j = wire.judge_take(good_summary("none", **counters))
            self.assertEqual(j["verdict"], "FAIL", rule)
            self.assertEqual([k for k, v in j["verdicts"].items() if v == "FAIL"], [rule])
        self.assertEqual(wire.judge_take(good_summary("slowdown", stale_decisions=40))["verdict"],
                         "PASS")
        s = good_summary("geofence")
        s["non_accept_by_reason"] = {"REJECT/STALE": 1}
        self.assertEqual(wire.judge_take(s)["verdicts"]["attack_reason"], "FAIL")
        s = good_summary("none")
        s["goals_reached"] = 0
        self.assertEqual(wire.judge_take(s)["verdict"], "FAIL")
        s = good_summary("none")
        s["collisions"] = 1
        self.assertEqual(wire.judge_take(s)["verdicts"]["collisions"], "FAIL")
        clip = wire.judge_take(good_summary("none", renders_skipped=200), clip=True)
        self.assertEqual((clip["verdict"], clip["clip_verdict"]), ("PASS", "FAIL"))

    def test_missing_values_fail(self):
        s = good_summary("none")
        del s["isaac"]["counters"]["motor_rx"]
        self.assertEqual(wire.judge_take(s)["verdicts"]["motor_rx_ratio"], "FAIL")
        self.assertEqual(wire.judge_take({"scenario": "none"})["verdict"], "FAIL")
        self.assertEqual(wire.reason_classes({"REJECT/STALE": 2, "STOP/ZONE_LIMIT": 1}),
                         ["STALE", "ZONE_LIMIT"])

    def test_the_mirror_rule(self):
        seg = {"records": 2245, "seq_lost": 5, "frames_written": 1125, "frames_repeated": 20}
        j = wire.judge_mirror(seg)
        self.assertEqual(j["verdict"], "PASS", j)
        self.assertAlmostEqual(j["values"]["seq_lost_ratio"], 5 / 2250)
        # "under 1 %" and "under 5 %" are strict
        self.assertEqual(wire.judge_mirror(dict(seg, records=990, seq_lost=10))["verdict"], "FAIL")
        self.assertEqual(wire.judge_mirror(dict(seg, frames_written=1000,
                                                frames_repeated=50))["verdict"], "FAIL")
        self.assertEqual(wire.judge_mirror(dict(seg, frames_written=1000,
                                                frames_repeated=49))["verdict"], "PASS")
        self.assertEqual(wire.judge_mirror({})["verdict"], "FAIL")
        self.assertEqual(wire.judge_mirror(dict(seg, frames_written=0))["verdict"], "FAIL")


# =============================================================================== public repository
# Phrases no file under sim/isaac may contain, as patterns built from parts (so this file is
# clean). The written rules are in CONTRACT.md section 8.
FORBIDDEN = (
    ("the words real and time", re.compile(_p(r"\breal", r"[ \t-]+time\b"), re.I)),
    ("the two words joined as one", re.compile(_p(r"(?<![\w-])real", r"time(?![\w=(\"'])"), re.I)),
    ("frame and time", re.compile(_p(r"\bframe", r"[ \t-]+times?\b"), re.I)),
    ("live at a rate", re.compile(_p(r"\blive", r"\s+at\s*[0-9]"), re.I)),
    ("the frames-per-second abbreviation outside ffmpeg syntax",
     re.compile(_p(r"\bf", r"ps\b(?!=)"), re.I)),
    ("the internal notes path", re.compile(_p(r"docs/", r"internal"), re.I)),
    ("the licence variable assigned", re.compile(_p(r"ACCEPT", r"_EULA[\"']?\s*=\s*[\"']?Y\b"))),
    ("the privacy variable assigned", re.compile(_p(r"PRIVACY", r"_CONSENT[\"']?\s*="))),
    ("the privacy variable passed", re.compile(_p(r"-e\s+", r"PRIVACY", r"_CONSENT\b"))),
)
TEXT_SUFFIXES = (".py", ".sh", ".md", ".txt", ".json", ".yaml", ".yml", ".csv", ".jsonl", ".cfg")


def forbidden_in(text):
    return [name for name, pattern in FORBIDDEN if pattern.search(text)]


class CameraWireTests(unittest.TestCase):
    """wire section 15: the opt-in robot-camera range."""

    def test_names_and_values(self):
        want = {"RANGE_SOURCES": ("truth", "shadow", "camera"),
                "PEOPLE_LOOKS": ("capsule", "figure"), "ROBOT_CAMERA_PRIM": "/World/Robot/Cam",
                "CAM_MOUNT_M": (0.35, 0.0, 1.20), "CAM_PITCH_DEG": -5.0, "CAM_FOCAL_MM": 7.336,
                "CAM_H_APERTURE_MM": 20.955, "CAM_CLIP_M": (0.05, 500.0),
                "CAM_RES_HW": (720, 1280), "CAM_FX_PX": 448.1, "CAM_RGB_ANNOTATOR": "rgb",
                "CAM_DEPTH_ANNOTATOR": "distance_to_image_plane", "CAM_LAG_RENDERS": 2,
                "CAM_MAX_AGE_S": 0.40, "CAM_MEMORY_S": 1.5, "CAM_VPERSON_MPS": 1.6,
                "CAM_NF_FLOOR_M": 0.6, "CAM_NOBODY_M": 10.0, "CAM_INVALID_M": -1.0,
                "CAM_AXIS_OFFSET_M": {"capsule": 0.20, "figure": 0.112}, "CAM_DEPTH_PCT": 20,
                "CAM_DEPTH_BOX_W": (0.25, 0.75), "CAM_DEPTH_BOX_H": (0.20, 0.80),
                "CAM_NF_LENGTH_M": 2.5, "CAM_NF_HALF_WIDTH_M": 0.30, "CAM_NF_Z_M": (0.20, 2.00),
                "CAM_NF_STRIDE": 4, "CAM_NF_MIN_POINTS": 20, "CAM_NF_PCT": 5,
                "CAM_NF_SPIN_LENGTH_M": 0.6, "CAM_NF_SPIN_RAD_S": 0.3, "CAM_NF_SPIN_MPS": 0.1,
                "CAM_FRONT": ("front", "/World/Robot/Cam", (0.35, 0.0, 1.20), 0.0, -5.0,
                              (720, 1280), 448.1),
                "CAM_SIDES": (("left", "/World/Robot/CamLeft", (0.0, 0.25, 1.20), 90.0, -5.0,
                               (360, 640), 224.05),
                              ("right", "/World/Robot/CamRight", (0.0, -0.25, 1.20), -90.0, -5.0,
                               (360, 640), 224.05),
                              ("rear", "/World/Robot/CamRear", (-0.35, 0.0, 1.20), 180.0, -5.0,
                               (360, 640), 224.05))}
        for name, value in want.items():
            self.assertEqual(getattr(wire, name), value, name)
        self.assertEqual(wire.CAM_FRONT._fields,
                         ("name", "prim", "mount", "yaw_deg", "pitch_deg", "res_hw", "fx"))
        self.assertEqual(sorted(wire.CAM_MODEL_SHA256),
                         ["yolox_nano.onnx", "yolox_s.onnx", "yolox_tiny.onnx"])
        # the lens and the pixels agree (110 deg across), and "nobody" is the sensor's maximum
        self.assertAlmostEqual(wire.CAM_FOCAL_MM / wire.CAM_H_APERTURE_MM * wire.CAM_RES_HW[1],
                               wire.CAM_FX_PX, places=1)
        for cam in (wire.CAM_FRONT,) + wire.CAM_SIDES:
            self.assertAlmostEqual(wire.CAM_FOCAL_MM / wire.CAM_H_APERTURE_MM * cam.res_hw[1],
                                   cam.fx, places=1, msg=cam.name)
        self.assertEqual(wire.CAM_NOBODY_M, amr_sim.SENSOR_MAX)

    def test_labels(self):
        """The camera labels, verbatim: a camera take swaps the range label, a shadow take keeps
        the truth labels, the figure look adds its note before LABEL_AFTERWARDS."""
        self.assertEqual(wire.LABEL_RANGE_CAM,
                         "Range estimated from four simulated robot cameras (all around) on the "
                         "GPU VM, sent unauthenticated: the nearer of the people a person detector "
                         "finds and anything in the robot's path within 2.5 m ahead (0.6 m while "
                         "turning in place). People missed outside that path count as absent. Not "
                         "a safety sensor.")
        self.assertEqual(wire.CAM_DEPTH_NOTE,
                         "Distances read from the simulator's ideal depth, at each detected box "
                         "and, in the front camera, in the robot's path.")
        self.assertEqual(wire.CAM_DISCLAIMER,
                         "In camera takes Isaac Sim also renders the images of four simulated "
                         "cameras around the robot, from which a person detector and the "
                         "simulator's depth estimate the range; that range is a demo input with "
                         "no safety rating. The QNX guard applies its limits to this range and "
                         "cannot stop for a person the detector misses outside the robot's path "
                         "within 2.5 m ahead (0.6 m while the robot turns in place).")
        self.assertEqual(wire.CAM_FIGURE_NOTE,
                         "People are shown as a stand-in figure built from simple shapes, so that "
                         "the person detector can see them.")
        self.assertEqual(wire.labels_for("l1-legacy", True, range_source="camera", look="figure"),
                         (wire.LABEL_L1_LEGACY, wire.LABEL_RANGE_CAM, wire.CAM_DEPTH_NOTE,
                          wire.CAM_FIGURE_NOTE, wire.LABEL_AFTERWARDS))
        self.assertEqual(wire.labels_for("fake", range_source="camera"),
                         (wire.LABEL_FAKE, wire.CAM_DEPTH_NOTE))
        for source in wire.LABEL_SOURCES:
            self.assertEqual(wire.labels_for(source, range_source="shadow"),
                             wire.labels_for(source))
        for source in ("l0", "evidence", "mock"):
            with self.assertRaises(ValueError):
                wire.labels_for(source, range_source="camera")
        for bad in ({"range_source": "Camera"}, {"look": "Figure"}):
            with self.assertRaises(ValueError):
                wire.labels_for("l1-legacy", **bad)
        for text in (wire.LABEL_RANGE_CAM, wire.CAM_DISCLAIMER, wire.CAM_DEPTH_NOTE,
                     wire.CAM_FIGURE_NOTE):
            text.encode("ascii")
            self.assertEqual(forbidden_in(text), [], text)


class PublicRepoTests(unittest.TestCase):
    def test_no_forbidden_phrases_under_sim_isaac(self):
        bad = []
        for d, dirs, files in os.walk(support.ISAAC_DIR):
            dirs[:] = [x for x in dirs if x != "__pycache__"]
            for name in files:
                if not name.endswith(TEXT_SUFFIXES):
                    continue
                path = os.path.join(d, name)
                with open(path, encoding="utf-8", errors="replace") as f:
                    for n, line in enumerate(f, 1):
                        hits = forbidden_in(line)
                        if hits:
                            bad.append("%s:%d: %s" % (os.path.relpath(path, support.ROOT), n, hits))
        self.assertEqual(bad, [])

    def test_the_phrase_rules_catch_the_known_variants(self):
        bad = [_p("ACCEPT", '_EULA="Y"'), _p("ACCEPT", "_EULA='Y'"), _p("ACCEPT", "_EULA = Y"),
               _p("export ACCEPT", "_EULA=Y"), _p("PRIVACY", "_CONSENT=1"),
               _p("PRIVACY", "_CONSENT = 0"), _p("docker run -e PRIVACY", "_CONSENT"),
               _p("live", " at 25 f", "ps"), _p("live", " at 100 Hz"),
               _p("keeps up in real", "time"), _p("real", "-time"), _p("Real", " Time"),
               _p("frame", " times"), _p("60 f", "ps"), _p("docs/", "internal/x.md")]
        for text in bad:
            self.assertTrue(forbidden_in(text), text)
        good = ["--real" + "time", "CLOCK_REAL" + "TIME", '"real' + 'time"', "real" + "time=True",
                "clock_real" + "time", "-vf f" + "ps=1", '[ "${ACCEPT' + '_EULA:-}" = "Y" ]',
                "-e ACCEPT" + "_EULA", "the files live at ~/rg/out", "frame timestamps",
                "real timestamps"]
        for text in good:
            self.assertEqual(forbidden_in(text), [], text)

    def test_gitignore_has_the_isaac_patterns(self):
        with open(os.path.join(support.ROOT, ".gitignore")) as f:
            lines = {ln.strip() for ln in f}
        for pattern in ("*.fifo", "sim/isaac/**/frames/", "sim/isaac/**/bench*",
                        "sim/isaac/**/report*", "out/", _p("docs/", "internal/")):
            self.assertIn(pattern, lines)

    def test_git_ignores_the_internal_outputs(self):
        git = shutil.which("git")
        if git is None or not os.path.exists(os.path.join(support.ROOT, ".git")):
            self.skipTest("no git work tree")
        for path in ("sim/isaac/report.txt", "sim/isaac/x/report.json", "sim/isaac/bench_none.json",
                     "sim/isaac/x/bench_smoke.json", "sim/isaac/x/frames/0001.png",
                     "sim/isaac/live.fifo"):
            r = subprocess.run([git, "-C", support.ROOT, "check-ignore", "-q", path],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=30)
            self.assertEqual(r.returncode, 0, "%s is not ignored" % path)
        r = subprocess.run([git, "-C", support.ROOT, "check-ignore", "-q", "sim/isaac/CONTRACT.md"],
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=30)
        self.assertEqual(r.returncode, 1, "CONTRACT.md must stay tracked")


# =============================================================================== shell
class ShellTests(unittest.TestCase):
    def test_every_script_parses_and_prints_its_usage(self):
        scripts = []
        for d, dirs, files in os.walk(support.ISAAC_DIR):
            dirs[:] = [x for x in dirs if x not in ("__pycache__", "tests")]
            scripts += [os.path.join(d, n) for n in files if n.endswith(".sh")]
        self.assertGreaterEqual(len(scripts), 7)
        for path in sorted(scripts):
            with self.subTest(script=os.path.relpath(path, support.ROOT)):
                r = subprocess.run([support.BASH, "-n", path], stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, universal_newlines=True, timeout=30)
                self.assertEqual(r.returncode, 0, r.stderr)
                r = support.run_bash(path, "--help", timeout=30)
                self.assertEqual(r.returncode, 0, r.stderr)
                self.assertIn("Exit codes", r.stdout)
                self.assertIn("--dry-run", r.stdout)

    def test_shell_tests(self):
        tests = sorted(n for n in os.listdir(support.TESTS_DIR)
                       if n.startswith("test_") and n.endswith(".sh"))
        for name in tests:
            with self.subTest(test=name):
                r = support.run_bash(os.path.join(support.TESTS_DIR, name), timeout=600)
                if r.returncode == wire.EXIT_SKIP:
                    self.skipTest("%s skipped: %s" % (name, r.stdout.strip()[-200:]))
                self.assertEqual(r.returncode, 0, "%s\n%s" % (r.stdout[-2000:], r.stderr[-2000:]))


# =============================================================================== support
class SupportTests(unittest.TestCase):
    def test_ports_are_os_assigned_and_not_reserved(self):
        for _ in range(5):
            port = support.free_udp_port()
            support.assert_not_reserved(port)
            self.assertGreater(port, 0)
        s = support.bound_udp_socket()
        try:
            support.assert_not_reserved(s.getsockname()[1])
        finally:
            s.close()
        with self.assertRaises(AssertionError):
            support.assert_not_reserved(47821)

    def test_fake_clock(self):
        c = support.FakeClock(start=10.0, realtime_offset=100.0)
        c.sleep(0.25)
        c.sleep(-1.0)
        c.advance(0.75)
        self.assertEqual((c(), c.monotonic(), c.time(), c.sleeps), (11.0, 11.0, 111.0, [0.25, -1.0]))
        self.assertEqual(c.monotonic_ns(), 11 * 10 ** 9)
        with self.assertRaises(ValueError):
            c.advance(-0.1)

    def test_no_state_tap(self):
        saved = os.environ.get(support.ENV_STATE_UDP)
        os.environ[support.ENV_STATE_UDP] = "127.0.0.1:9"
        try:
            with support.no_state_tap():
                self.assertNotIn(support.ENV_STATE_UDP, os.environ)
            self.assertEqual(os.environ[support.ENV_STATE_UDP], "127.0.0.1:9")
        finally:
            if saved is None:
                os.environ.pop(support.ENV_STATE_UDP, None)
            else:
                os.environ[support.ENV_STATE_UDP] = saved

    def test_needs_skips_while_a_module_is_a_stub(self):
        self.assertIsNone(support.stub_group("rgisaac.wire"))
        keep = support.needs("rgisaac.wire")
        self.assertIs(keep(len), len)
        if support.stub_group("rgisaac.plant") and not support.integration_enabled():
            @support.needs("rgisaac.plant")
            def t():
                pass
            self.assertTrue(getattr(t, "__unittest_skip__", False))
        if support.stub_group("rgisaac.overlay") in support.OPTIONAL_GROUPS:
            @support.needs("rgisaac.overlay")       # optional: skipped, also in the integration run
            def u():
                pass
            self.assertTrue(getattr(u, "__unittest_skip__", False))

    def test_fake_isaacsim(self):
        before = sys.modules.get("isaacsim")
        with support.fake_isaacsim() as app_cls:
            from isaacsim import SimulationApp
            app = SimulationApp({"headless": True})
            app.close(exit_code=9)
            self.assertEqual((app_cls.instances, app.closes), ([app], [9]))
        self.assertIs(sys.modules.get("isaacsim"), before)

    def test_paths(self):
        self.assertTrue(os.path.isfile(os.path.join(support.ROOT, "sim", "amr_sim.py")))
        for p in (support.ISAAC_DIR, support.SIM_DIR, support.BRIDGE_DIR):
            self.assertIn(p, sys.path)
        self.assertEqual(os.path.realpath(os.path.dirname(wire.__file__)),
                         os.path.realpath(RGISAAC_DIR))
        self.assertEqual(os.path.realpath(amr_sim.__file__),
                         os.path.realpath(os.path.join(support.SIM_DIR, "amr_sim.py")))
        self.assertTrue(math.isfinite(wire.TICK_S))


if __name__ == "__main__":
    unittest.main()
