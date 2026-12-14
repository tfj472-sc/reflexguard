"""Tests of rgisaac.cli (build group F1): every tool's parser built from its flag table, the
defaults and the values each parse_* adds, every cross-flag check (exit 2 through parser.error),
and the README against wire.py and the scripts: labels, exit codes, credits, the licence
documents vm/container.sh prints, and every tool command line it shows (each passes its parser,
with the --outdir, --video and --res that vm/take.sh adds).

The cases the contract names: --duration 45.04 and --render-every 6 refused, --robot primitive
--plant-model physx accepted (our own articulation; --physx-robot only there), the replay needs
exactly one of --video and --contact-sheet.

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_cli.py -v
Nothing here binds a socket or creates anything under the tree's results/ (the parsers never
create directories). The relay's environment is passed explicitly, except in the tests of its
os.environ default, which replace os.environ for their block only (unittest.mock.patch.dict).
"""
import argparse
import ast
import contextlib
import io
import json
import os
import re
import shlex
import subprocess
import sys
import unittest
from unittest import mock

import support

from rgisaac import cli, paths, wire  # noqa: E402

SHA = "0123456789abcdef0123456789abcdef01234567"
SHA256 = "0123456789abcdef" * 4
RESULTS = os.path.join(support.ROOT, "results")


def parse_quietly(fn, argv, **kw):
    """(namespace or None, SystemExit code or None, stderr text)."""
    err, out = io.StringIO(), io.StringIO()
    with contextlib.redirect_stderr(err), contextlib.redirect_stdout(out):
        try:
            return fn(argv, **kw), None, err.getvalue()
        except SystemExit as e:
            return None, e.code, err.getvalue() + out.getvalue()


class CliCase(unittest.TestCase):
    def setUp(self):
        tmp = support.temp_dir()
        self.dir = tmp.__enter__()
        self.addCleanup(tmp.__exit__, None, None, None)
        self.out = os.path.join(self.dir, "take")

    def ok(self, fn, argv, **kw):
        a, code, err = parse_quietly(fn, argv, **kw)
        self.assertIsNone(code, "refused %r: %s" % (argv, err))
        return a

    def refused(self, fn, argv, phrase, **kw):
        a, code, err = parse_quietly(fn, argv, **kw)
        self.assertEqual(code, wire.EXIT_USAGE, "accepted %r" % (argv,))
        self.assertIn(phrase, err, argv)
        return err

    def file(self, name, text=""):
        path = os.path.join(self.dir, name)
        with open(path, "w") as f:
            f.write(text)
        return path


# =============================================================================== the builder
class BuildParserTests(unittest.TestCase):
    def test_every_tool_builds_with_its_prog_and_entry_docstring(self):
        for tool in cli.FLAGS:
            p = cli.build_parser(tool, environ={})
            self.assertIsInstance(p, argparse.ArgumentParser)
            self.assertEqual(p.prog, cli.PROGS[tool])
            path = (os.path.join(support.ISAAC_DIR, "rgisaac", "overlay.py") if tool == "overlay"
                    else os.path.join(support.ISAAC_DIR, cli.PROGS[tool]))
            with open(path) as f:
                doc = ast.get_docstring(ast.parse(f.read()))
            self.assertTrue(doc, path)
            self.assertEqual(p.description, doc)
            text = p.format_help()
            for f in cli.FLAGS[tool]:
                self.assertIn(f.opts[0] if f.opts[0].startswith("-") else (f.metavar or f.dest),
                              text, (tool, f.dest))
        with self.assertRaises(KeyError):
            cli.build_parser("rg_isaac_nothing")

    def test_help_shows_defaults_and_exits_0(self):
        text = " ".join(cli.build_parser("run", environ={}).format_help().split())
        for shown in ("(default: 4)", "(default: 45.0)", "(default: (1280, 720))",
                      "(default: RaytracedLighting)", "(default: 47821)"):
            self.assertIn(shown, text)
        _a, code, out = parse_quietly(cli.parse, ["--help"])
        self.assertEqual(code, 0)
        self.assertIn("usage: rg_isaac_run.py", out)

    def test_errors_exit_with_the_usage_code(self):
        _a, code, err = parse_quietly(cli.parse, ["--bogus"])
        self.assertEqual(code, wire.EXIT_USAGE)
        self.assertIn("rg_isaac_run.py: error:", err)

    def test_abbreviations_are_refused(self):
        a, code, err = parse_quietly(cli.parse, ["--qnx-ip", "127.0.0.1", "--outdir", "/tmp/x",
                                                 "--dur", "10"])
        self.assertEqual(code, wire.EXIT_USAGE)
        self.assertIn("unrecognized arguments: --dur", err)

    def test_string_defaults_are_converted_like_input(self):
        fg = cli.build_parser("fake_gate", environ={}).parse_args([])
        self.assertEqual((fg.listen, fg.plant), (("127.0.0.1", 47800), ("127.0.0.1", 47804)))
        self.assertEqual(fg.scenarios, ["none"])
        sm = cli.build_parser("smoke", environ={}).parse_args(["--outdir", "/tmp/x"])
        self.assertEqual(sm.only, list(cli.SMOKE_CHECKS))
        self.assertEqual(sm.robots, list(cli.ROBOT_CHOICES))
        mi = cli.build_parser("mirror", environ={}).parse_args(["--out", "/tmp/x"])
        self.assertEqual((mi.bind, mi.res), ("0.0.0.0", (1280, 720)))

    def test_the_tree_root_is_paths_tree_root(self):
        self.assertEqual(cli._ROOT, paths.tree_root())

    def test_cli_imports_no_isaac_and_rg_bridge_only_inside_parse(self):
        code = ("import sys\n"
                "sys.path[:0] = [%r, %r, %r]\n"
                "from rgisaac import cli\n"
                "before = 'rg_bridge' in sys.modules\n"
                "cli.parse_mirror(['--outdir', '/tmp/rg_cli_probe'])\n"
                "mirror = 'rg_bridge' in sys.modules\n"
                "cli.parse(['--qnx-ip', '127.0.0.1', '--outdir', '/tmp/rg_cli_probe'])\n"
                "after = 'rg_bridge' in sys.modules\n"
                "open('none_run.csv', 'w').close()\n"
                "cli.parse_overlaps(['none_run.csv'])\n"
                "overlaps = 'rgisaac.overlaps' in sys.modules\n"
                "bad = sorted(m for m in sys.modules if m.split('.')[0] in %r)\n"
                "print(before, mirror, after, overlaps, ','.join(bad))\n"
                % (support.ISAAC_DIR, support.SIM_DIR, support.BRIDGE_DIR,
                   support.ISAAC_MODULE_ROOTS + ("numpy",)))
        r = subprocess.run([support.PYTHON, "-c", code], cwd=self.tmp(), stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, universal_newlines=True, timeout=120)
        self.assertEqual(r.returncode, 0, r.stderr)
        # the overlap scan's parser needs no module of group P (an optional group)
        self.assertEqual(r.stdout.split(), ["False", "False", "True", "False"])

    def test_rg_bridge_missing_exits_setup(self):
        code = ("import sys\n"
                "sys.path[:0] = [%r]\n"
                "from rgisaac import cli\n"
                "cli.parse(['--qnx-ip', '127.0.0.1', '--outdir', '/tmp/rg_cli_probe'])\n"
                % support.ISAAC_DIR)
        r = subprocess.run([support.PYTHON, "-c", code], cwd=self.tmp(), stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, universal_newlines=True, timeout=120)
        self.assertEqual(r.returncode, wire.EXIT_SETUP, r.stderr)
        self.assertIn("cannot import rg_bridge", r.stderr)

    def tmp(self):
        ctx = support.temp_dir()
        d = ctx.__enter__()
        self.addCleanup(ctx.__exit__, None, None, None)
        return d


# =============================================================================== the runner
class RunnerTests(CliCase):
    def base(self, *more):
        return ["--qnx-ip", "127.0.0.1", "--outdir", self.out] + list(more)

    def test_defaults_and_added_values(self):
        a = self.ok(cli.parse, self.base())
        self.assertEqual(a.tool, "run")
        self.assertEqual((a.actuation, a.motion, a.world, a.robot, a.env),
                         ("gate", "legacy", "isaac", "differential_base", "warehouse"))
        self.assertEqual((a.seed, a.duration, a.scenario, a.scenarios), (1, 45.0, "none", ["none"]))
        self.assertEqual((a.proposal_port, a.decision_port, a.motor_port, a.control_port),
                         (47800, 47801, 47804, 47821))
        self.assertEqual((a.res, a.res_hw), ((1280, 720), (720, 1280)))
        self.assertIsInstance(a.res, tuple)
        self.assertEqual((a.render_every, a.render_phase, a.cpu_threads, a.abort_lag_s),
                         (4, 0, 16, 1.0))
        self.assertEqual((a.plant_model, a.drive_shaping, a.renderer, a.camera),
                         ("physx", "legacy", "RaytracedLighting", "C1"))
        self.assertEqual((a.start_on, a.serve, vars(a)["realtime"], a.video, a.state_udp,
                          a.plant_timeout_ms), ("go", False, False, None, None, None))
        self.assertEqual(a.outdir, self.out)
        self.assertEqual(a.json_out, os.path.join(self.out, wire.FILE_SUMMARY))
        self.assertEqual((a.steps, a.ticks), (450, 4500))
        self.assertFalse(os.path.exists(self.out))           # parsing creates nothing

    def test_contract_cases(self):
        self.refused(cli.parse, self.base("--duration", "45.04"), "not a whole number")
        self.refused(cli.parse, self.base("--render-every", "6"), "--render-every must be 0 or")
        self.assertEqual(self.ok(cli.parse, self.base("--robot", "primitive", "--plant-model",
                                                      "physx")).plant_model, "physx")

    def test_plant_model_resolution(self):
        cases = ((["--world", "2d"], "legacy"), (["--robot", "primitive"], "legacy"),
                 (["--robot", "nova_carter"], "physx"), (["--plant-model", "legacy"], "legacy"),
                 (["--world", "2d", "--plant-model", "legacy"], "legacy"),
                 (["--robot", "primitive", "--plant-model", "legacy"], "legacy"))
        for more, expect in cases:
            self.assertEqual(self.ok(cli.parse, self.base(*more)).plant_model, expect, more)

    def test_physx_robot_switches(self):
        """--physx-robot: repeatable NAME=VALUE for our articulated primitive robot only
        (--robot primitive --plant-model physx), merged into wire.PHYSX_ROBOT_DEFAULTS; None
        for every other robot or plant model."""
        prim = ("--robot", "primitive", "--plant-model", "physx")
        a = self.ok(cli.parse, self.base(*prim, "--physx-robot", "look=twin",
                                         "--physx-robot", "gap_mm=3"))
        self.assertEqual(a.physx_robot, dict(wire.PHYSX_ROBOT_DEFAULTS, look="twin", gap_mm=3.0))
        self.assertEqual(self.ok(cli.parse, self.base(*prim)).physx_robot,
                         wire.PHYSX_ROBOT_DEFAULTS)
        a = self.ok(cli.parse, self.base(*prim, "--physx-robot", " damping = 5730 "))
        self.assertEqual(a.physx_robot["damping"], 5730.0)
        for more in ((), ("--robot", "primitive"), ("--robot", "primitive", "--plant-model",
                                                    "legacy"),
                     ("--plant-model", "physx"), ("--world", "2d")):
            self.assertIsNone(self.ok(cli.parse, self.base(*more)).physx_robot, more)
        R = self.refused
        for pair, phrase in (("hide=1", "unknown physx robot switch 'hide'"),
                             ("look=both", "look must be one of links, twin"),
                             ("gap_mm=11", "gap_mm must be in 0..10"),
                             ("damping=0", "damping must be in 1..100000"),
                             # the value as given, not rounded onto the bound it misses
                             ("damping=100000.0000001", "1..100000, got '100000.0000001'"),
                             ("gap_mm=10.0000001", "0..10, got '10.0000001'"),
                             ("damping=nan", "damping must be a finite number"),
                             ("gap_mm=x", "gap_mm must be a number"),
                             ("look", "expected NAME=VALUE")):
            R(cli.parse, self.base(*prim, "--physx-robot", pair), phrase)
        R(cli.parse, self.base(*prim, "--physx-robot", "look=twin", "--physx-robot",
                               "look=links"), "look given more than once")
        only = "--physx-robot applies to --robot primitive --plant-model physx only"
        for more in ((), ("--robot", "differential_base", "--plant-model", "physx"),
                     ("--robot", "primitive"), ("--robot", "primitive", "--plant-model", "legacy"),
                     ("--robot", "nova_carter")):
            R(cli.parse, self.base(*more, "--physx-robot", "look=twin"), only)
        for flags in (cli.RUN_FLAGS, cli.SMOKE_FLAGS):
            (f,) = [f for f in flags if f.dest == "physx_robot"]
            self.assertEqual((f.opts, f.kind, f.default), (("--physx-robot",), "kv", None))
            self.assertNotIn("%", f.help)

    def test_accepted_values(self):
        a = self.ok(cli.parse, self.base("--scenario", "all", "--duration", "0.1", "--seed",
                                         str(2 ** 31 - 1), "--res", "1920", "1080",
                                         "--state-udp", "10.146.0.20:47820", "--realtime",
                                         "--render-every", "8", "--render-phase", "7",
                                         "--plant-timeout-ms", "25", "--json-out", "rel.json"))
        self.assertEqual(a.scenarios, list(wire.SCENARIOS))
        self.assertEqual((a.steps, a.ticks), (1, 10))
        self.assertEqual((a.res, a.res_hw), ((1920, 1080), (1080, 1920)))
        self.assertEqual(a.state_udp, ("10.146.0.20", 47820))
        self.assertEqual(a.json_out, os.path.abspath("rel.json"))
        self.assertEqual(self.ok(cli.parse, ["--qnx-ip", "010.146.000.002", "--outdir",
                                             self.out]).qnx_ip, "10.146.0.2")
        a = self.ok(cli.parse, self.base("--render-every", "0", "--render-phase", "3"))
        self.assertEqual((a.render_every, a.render_phase), (0, 3))
        a = self.ok(cli.parse, self.base("--serve", "--start-on", "go", "--world", "2d"))
        self.assertTrue(a.serve)

    def test_every_check(self):
        R = self.refused
        R(cli.parse, ["--outdir", self.out], "--qnx-ip")                           # required
        R(cli.parse, ["--qnx-ip", "127.0.0.1"], "--outdir")
        R(cli.parse, self.base()[:1] + ["qnx-dev"] + self.base()[2:], "not an IPv4 address")
        for flag in ("--proposal-port", "--decision-port", "--motor-port", "--control-port"):
            R(cli.parse, self.base(flag, "0"), "%s must be in 1..65535" % flag)
            R(cli.parse, self.base(flag, "65536"), "%s must be in 1..65535" % flag)
        R(cli.parse, self.base("--plant-timeout-ms", "60"), "exceeds timing.watchdog_timeout_ms")
        R(cli.parse, self.base("--plant-timeout-ms", "0"), "--plant-timeout-ms")
        R(cli.parse, self.base("--plant-timeout-ms", "nan"), "not a finite number")
        for d in ("0", "0.25", "600.1", "-1", "inf"):
            R(cli.parse, self.base("--duration", d), "--duration")
        R(cli.parse, self.base("--seed", "-1"), "--seed must be in 0..")
        R(cli.parse, self.base("--seed", str(2 ** 31)), "--seed must be in 0..")
        R(cli.parse, self.base("--seed", "1.5"), "not an integer")
        for every in ("1", "2", "-4", "10"):
            R(cli.parse, self.base("--render-every", every), "--render-every must be 0 or")
        R(cli.parse, self.base("--render-phase", "4"), "--render-phase must be in 0..3")
        R(cli.parse, self.base("--render-phase", "-1"), "--render-phase must be in 0..3")
        R(cli.parse, self.base("--render-every", "8", "--render-phase", "8"), "in 0..7")
        R(cli.parse, self.base("--render-every", "0", "--render-phase", "4"), "in 0..3")
        R(cli.parse, self.base("--render-every", "0", "--video", "/tmp/live.fifo"),
          "--render-every 0")
        for w, h in (("1281", "720"), ("1280", "721"), ("14", "720"), ("7682", "720"),
                     ("1280", "4322"), ("1280", "14")):
            R(cli.parse, self.base("--res", w, h), "--res W H")
        R(cli.parse, self.base("--res", "1280"), "expected 2 arguments")
        R(cli.parse, self.base("--cpu-threads", "0"), "--cpu-threads must be >= 1")
        R(cli.parse, self.base("--abort-lag-s", "0"), "--abort-lag-s must be > 0")
        R(cli.parse, self.base("--abort-lag-s", "nan"), "not a finite number")
        R(cli.parse, self.base("--serve", "--start-on", "now"), "--serve needs --start-on go")
        R(cli.parse, self.base("--world", "2d", "--plant-model", "physx"), "--world 2d")
        R(cli.parse, self.base("--world", "2d", "--video", "/tmp/live.fifo"), "--world 2d")
        R(cli.parse, self.base("--state-udp", "10.146.0.20:0"), "port out of range")
        R(cli.parse, self.base("--state-udp", "10.146.0.20"), "expected IPV4:PORT")
        R(cli.parse, self.base("--actuation", "decision"), "invalid choice")
        R(cli.parse, self.base("--motion", "tuned"), "invalid choice")
        R(cli.parse, self.base("--scenario", "walk"), "invalid choice")
        R(cli.parse, self.base("--outdir", ""), "empty path")

    def test_outputs_never_under_results(self):
        self.refused(cli.parse, ["--qnx-ip", "127.0.0.1", "--outdir", os.path.join(RESULTS, "t")],
                     "outputs never go under results/")
        self.refused(cli.parse, self.base("--json-out", os.path.join(RESULTS, "s.json")),
                     "--json-out: outputs never go under results/")
        self.refused(cli.parse, self.base("--video", os.path.join(RESULTS, "live.fifo")),
                     "--video: outputs never go under results/")
        self.assertFalse(os.path.exists(os.path.join(RESULTS, "t")))


# =============================================================================== the mirror
class MirrorTests(CliCase):
    def test_defaults_and_added_values(self):
        a = self.ok(cli.parse_mirror, ["--out", self.out])
        self.assertEqual(a.tool, "mirror")
        self.assertEqual((a.state_port, a.bind, a.source), (47820, "0.0.0.0", "l0"))
        self.assertEqual(a.labels, wire.labels_for("l0"))
        self.assertAlmostEqual(a.delay_s, 0.060)
        self.assertEqual((a.res, a.res_hw, a.outdir), ((1280, 720), (720, 1280), self.out))
        self.assertEqual((a.idle_exit_s, a.max_seconds), (0.0, 0.0))
        a = self.ok(cli.parse_mirror, ["--outdir", self.out, "--source", "l1-physx",
                                       "--delay-ms", "0"])
        self.assertEqual(a.labels, wire.labels_for("l1-physx"))
        self.assertEqual(a.delay_s, 0.0)

    def test_every_check(self):
        R = self.refused
        base = ["--outdir", self.out]
        R(cli.parse_mirror, [], "--outdir")
        R(cli.parse_mirror, base + ["--state-port", "0"], "--state-port must be in 1..65535")
        R(cli.parse_mirror, base + ["--delay-ms", "-1"], "--delay-ms must be >= 0")
        R(cli.parse_mirror, base + ["--idle-exit-s", "-0.5"], "--idle-exit-s must be >= 0")
        R(cli.parse_mirror, base + ["--max-seconds", "-1"], "--max-seconds must be >= 0")
        R(cli.parse_mirror, base + ["--res", "1279", "720"], "--res W H")
        R(cli.parse_mirror, base + ["--cpu-threads", "0"], "--cpu-threads must be >= 1")
        R(cli.parse_mirror, base + ["--source", "evidence"], "invalid choice")
        R(cli.parse_mirror, base + ["--bind", "any"], "not an IPv4 address")
        R(cli.parse_mirror, ["--outdir", os.path.join(RESULTS, "m")], "under results/")
        R(cli.parse_mirror, base + ["--video", os.path.join(RESULTS, "live.fifo")],
          "--video: outputs never go under results/")


# =============================================================================== the replay
class ReplayTests(CliCase):
    def setUp(self):
        super().setUp()
        self.csv = self.file("sim5_none.csv", "# meta {}\n")

    def base(self, *more, video=True):
        return ([self.csv, "--source", "evidence", "--outdir", self.out]
                + (["--video", "/tmp/render.fifo"] if video else []) + list(more))

    def poses(self, obj, name="poses.json"):
        return self.file(name, obj if isinstance(obj, str) else json.dumps(obj))

    def test_defaults_and_added_values(self):
        a = self.ok(cli.parse_replay, self.base())
        self.assertEqual(a.tool, "replay")
        self.assertEqual((a.inputs, a.kind, a.source), ([self.csv], "auto", "evidence"))
        self.assertEqual(a.labels, wire.labels_for("evidence", offline=True))
        self.assertEqual(a.labels[-1], wire.LABEL_AFTERWARDS)
        self.assertEqual((a.res, a.res_hw), ((1920, 1080), (1080, 1920)))
        self.assertEqual((a.renderer, a.dlss, a.camera), (wire.OFFLINE_RENDERER, 2, "C1"))
        self.assertEqual((a.t0, a.t1, a.contact_sheet, a.pose_list), (0.0, None, False, None))
        self.assertEqual(a.outdir, self.out)

    def test_exactly_one_of_video_and_contact_sheet(self):
        self.refused(cli.parse_replay, self.base(video=False),
                     "exactly one of --video and --contact-sheet")
        self.refused(cli.parse_replay, self.base("--contact-sheet"),
                     "exactly one of --video and --contact-sheet")
        a = self.ok(cli.parse_replay, self.base("--contact-sheet", video=False))
        self.assertTrue(a.contact_sheet)
        self.assertIsNone(a.pose_list)
        self.assertIsNone(self.ok(cli.parse_replay, self.base()).pose_list)

    def test_inputs(self):
        jsonl = self.file("state50.jsonl")
        state100 = self.file("none_state100.csv")
        a = self.ok(cli.parse_replay, [self.csv, jsonl, state100, "--source", "l0", "--outdir",
                                       self.out, "--video", "/tmp/f"])
        self.assertEqual(a.inputs, [self.csv, jsonl, state100])
        missing = os.path.join(self.dir, "missing.csv")
        self.refused(cli.parse_replay, [missing] + self.base()[1:], "no such file")
        self.refused(cli.parse_replay, [self.dir] + self.base()[1:], "no such file")
        txt = self.file("log.txt")
        self.refused(cli.parse_replay, [txt] + self.base()[1:], "--kind auto needs")
        self.ok(cli.parse_replay, [txt] + self.base("--kind", "run_csv")[1:])
        # --kind auto ignores letter case, as replay_data.detect_kind does (review finding)
        upper = [self.file("KILL9.CSV"), self.file("STATE50.JSONL"),
                 self.file("NONE_STATE100.CSV")]
        a = self.ok(cli.parse_replay, upper + self.base()[1:])
        self.assertEqual(a.inputs, upper)
        self.refused(cli.parse_replay, [self.file("log.TXT")] + self.base()[1:],
                     "--kind auto needs")
        csv_dir = os.path.join(self.dir, "logs.CSV")      # the directory's name never counts
        os.mkdir(csv_dir)
        run = os.path.join(csv_dir, "run")
        open(run, "w").close()
        self.refused(cli.parse_replay, [run] + self.base()[1:], "--kind auto needs")
        self.refused(cli.parse_replay, self.base("--kind", "csv"), "invalid choice")
        self.refused(cli.parse_replay, ["--source", "l0", "--outdir", self.out, "--video", "/x"],
                     "the following arguments are required: INPUT")

    def test_times(self):
        self.ok(cli.parse_replay, self.base("--t0", "1", "--t1", "2.5"))
        self.refused(cli.parse_replay, self.base("--t0", "-1"), "--t0 must be >= 0")
        self.refused(cli.parse_replay, self.base("--t0", "5", "--t1", "5"), "--t1 must be greater")
        self.refused(cli.parse_replay, self.base("--t0", "5", "--t1", "4"), "--t1 must be greater")
        self.refused(cli.parse_replay, self.base("--t1", "inf"), "not a finite number")

    def test_poses(self):
        good = [{"name": "C1_left-2", "eye": [1, 2, 3.5], "target": [6, 5, 0]},
                {"name": "top", "eye": [6, 5, 20], "target": [6, 5.0001, 0]}]
        a = self.ok(cli.parse_replay, self.base("--contact-sheet", "--poses", self.poses(good),
                                                video=False))
        self.assertEqual(a.pose_list, [{"name": "C1_left-2", "eye": [1.0, 2.0, 3.5],
                                        "target": [6.0, 5.0, 0.0]},
                                       {"name": "top", "eye": [6.0, 5.0, 20.0],
                                        "target": [6.0, 5.0001, 0.0]}])
        self.assertTrue(all(isinstance(c, float) for p in a.pose_list for c in p["eye"]))
        self.refused(cli.parse_replay, self.base("--poses", self.poses(good)),
                     "--poses needs --contact-sheet")
        one = {"name": "a", "eye": [0, 0, 1], "target": [1, 0, 0]}
        bad = {
            "not json": "{name",
            "nan": '[{"name": "a", "eye": [NaN, 0, 1], "target": [1, 0, 0]}]',
            "infinity": '[{"name": "a", "eye": [Infinity, 0, 1], "target": [1, 0, 0]}]',
            "huge": '[{"name": "a", "eye": [1e400, 0, 1], "target": [1, 0, 0]}]',
            "empty list": [],
            "object": one,
            "missing key": [{"name": "a", "eye": [0, 0, 1]}],
            "extra key": [dict(one, fov=60)],
            "space in name": [dict(one, name="a b")],
            "long name": [dict(one, name="x" * 41)],
            "newline in name": [dict(one, name="a\n")],
            "name not str": [dict(one, name=7)],
            "repeated name": [one, dict(one, target=[2, 0, 0])],
            # contact/C1.png and contact/c1.png would collide on a Mac disk (review finding)
            "repeated name, letter case ignored": [dict(one, name="C1"),
                                                   dict(one, name="c1", target=[2, 0, 0])],
            "huge integer": '[{"name": "a", "eye": [1%s, 0, 1], "target": [1, 0, 0]}]'
                            % ("0" * 400),
            "two coordinates": [dict(one, eye=[0, 0])],
            "string coordinate": [dict(one, eye=[0, "0", 1])],
            "bool coordinate": [dict(one, target=[True, 0, 0])],
            "null coordinate": [dict(one, target=[None, 0, 0])],
            "same point": [dict(one, eye=[1, 0, 0])],
        }
        for what, obj in bad.items():
            path = self.poses(obj, name="bad.json")
            err = self.refused(cli.parse_replay, self.base("--contact-sheet", "--poses", path,
                                                           video=False), "--poses %s" % path)
            self.assertTrue(err, what)
            if what == "repeated name, letter case ignored":
                self.assertIn("pose name 'c1' is repeated (letter case ignored)", err)
        self.refused(cli.parse_replay, self.base("--contact-sheet", "--poses",
                                                 os.path.join(self.dir, "none.json"),
                                                 video=False), "No such file")

    def test_other_checks(self):
        self.refused(cli.parse_replay, self.base("--res", "1920", "1081"), "--res W H")
        self.refused(cli.parse_replay, self.base("--cpu-threads", "0"), "--cpu-threads")
        self.refused(cli.parse_replay, self.base("--dlss", "4"), "invalid choice")
        self.refused(cli.parse_replay, [self.csv, "--outdir", self.out, "--video", "/x"],
                     "--source")
        self.refused(cli.parse_replay, [self.csv, "--source", "l0", "--outdir",
                                        os.path.join(RESULTS, "f1"), "--video", "/x"],
                     "under results/")
        self.refused(cli.parse_replay, self.base()[:-2] + ["--video",
                                                           os.path.join(RESULTS, "r.fifo")],
                     "--video: outputs never go under results/")
        a = self.ok(cli.parse_replay, [self.csv, "--source", "mock", "--out", self.out,
                                       "--video", "/x"])
        self.assertEqual(a.labels, (wire.LABEL_MOCK, wire.LABEL_AFTERWARDS))


# =============================================================================== the relay
class RelayTests(CliCase):
    ENV = {"RG_HOST_VPC_IP": "10.146.0.2", "RG_HOST_BR_IP": "192.168.122.1"}

    def relay(self, argv, env=None):
        return parse_quietly(cli.parse_relay, argv, environ=self.ENV if env is None else env)

    def ok_relay(self, argv, env=None):
        a, code, err = self.relay(argv, env)
        self.assertIsNone(code, "refused %r: %s" % (argv, err))
        return a

    def refused_relay(self, argv, phrase, env=None):
        a, code, err = self.relay(argv, env)
        self.assertEqual(code, wire.EXIT_USAGE, "accepted %r" % (argv,))
        self.assertIn(phrase, err, argv)

    def test_addresses_from_the_environment(self):
        a = self.ok_relay(["--go", "l1_20261207T101500Z"])
        self.assertEqual(a.tool, "relay")
        self.assertEqual((a.vpc_ip, a.br_ip, a.isaac_ip, a.qnx_ip),
                         ("10.146.0.2", "192.168.122.1", "10.146.0.10", "192.168.122.146"))
        env = dict(self.ENV, RG_ISAAC_IP="10.146.0.11", RG_QNX_IP="192.168.122.147")
        a = self.ok_relay(["--go", "b"], env)
        self.assertEqual((a.isaac_ip, a.qnx_ip), ("10.146.0.11", "192.168.122.147"))
        a = self.ok_relay(["--go", "b", "--vpc-ip", "10.146.0.3", "--qnx-ip", "192.168.122.5"])
        self.assertEqual((a.vpc_ip, a.qnx_ip), ("10.146.0.3", "192.168.122.5"))
        a = self.ok_relay(["--go", "b", "--vpc-ip", "10.0.0.1", "--br-ip", "10.0.0.2"], env={})
        self.assertEqual((a.vpc_ip, a.br_ip), ("10.0.0.1", "10.0.0.2"))

    def test_addresses_default_from_os_environ(self):
        """Without environ, parse_relay reads os.environ (review finding: every other test passes
        environ, so a parser that ignored os.environ went unnoticed)."""
        clean = {k: v for k, v in os.environ.items() if not k.startswith("RG_")}
        env = dict(clean, RG_HOST_VPC_IP="10.146.0.2", RG_HOST_BR_IP="192.168.122.1",
                   RG_QNX_IP="192.168.122.147")
        with mock.patch.dict(os.environ, env, clear=True):
            a, code, err = parse_quietly(cli.parse_relay, ["--go", "b"])
        self.assertIsNone(code, err)
        self.assertEqual((a.vpc_ip, a.br_ip, a.isaac_ip, a.qnx_ip),
                         ("10.146.0.2", "192.168.122.1", wire.DEFAULT_ISAAC_IP, "192.168.122.147"))
        with mock.patch.dict(os.environ, clean, clear=True):
            a, code, err = parse_quietly(cli.parse_relay, ["--go", "b"])
        self.assertEqual(code, wire.EXIT_USAGE)
        self.assertIn("the following arguments are required: --vpc-ip, --br-ip", err)
        with mock.patch.dict(os.environ, dict(env, RG_ISAAC_IP="rg-isaac"), clear=True):
            a, code, err = parse_quietly(cli.parse_relay, ["--go", "b"])
        self.assertEqual(code, wire.EXIT_USAGE)
        self.assertIn("environment variable RG_ISAAC_IP='rg-isaac'", err)

    def test_missing_or_bad_environment(self):
        self.refused_relay(["--go", "b"], "--vpc-ip", env={"RG_HOST_BR_IP": "192.168.122.1"})
        self.refused_relay(["--go", "b"], "--br-ip",
                           env={"RG_HOST_VPC_IP": "10.146.0.2", "RG_HOST_BR_IP": "  "})
        bad = dict(self.ENV, RG_ISAAC_IP="rg-isaac")
        self.refused_relay(["--go", "b"], "environment variable RG_ISAAC_IP='rg-isaac'", env=bad)
        self.ok_relay(["--go", "b", "--isaac-ip", "10.146.0.10"], env=bad)    # not used
        self.refused_relay(["--go", "b"], "environment variable RG_HOST_VPC_IP",
                           env=dict(self.ENV, RG_HOST_VPC_IP="10.146.0"))

    def test_defaults_and_derived_values(self):
        a = self.ok_relay(["--go", "b", "--scenarios", "all"])
        self.assertEqual(a.scenarios, list(wire.SCENARIOS))
        self.assertEqual((a.duration, a.seed, a.commit, a.sfx, a.bins), (45.0, 1, None, None, None))
        self.assertEqual(a.max_seconds, wire.relay_max_seconds(5, 45.0))
        self.assertEqual(a.max_seconds, 390.0)
        a = self.ok_relay(["--go", "b", "--duration", "10", "--max-seconds", "100"])
        self.assertEqual((a.scenarios, a.max_seconds), (["none"], 100.0))
        a = self.ok_relay(["--go", "b", "--duration", "10"])
        self.assertEqual(a.max_seconds, wire.relay_max_seconds(1, 10.0))
        self.assertEqual((a.ack_timeout_s, a.status_every_s, a.leg3, a.leg4, a.pid_file),
                         (wire.ACK_TIMEOUT_S, wire.RELAY_STATUS_PERIOD_S, False, False, None))

    def test_go_commit_sfx_and_bins(self):
        a = self.ok_relay(["--go", "b", "--commit", SHA + "-DIRTY", "--sfx", "isb1207101500",
                           "--bin-sha", "rg_gate=" + SHA256, "--bin-sha", "rg_guardd=" + SHA256,
                           "--seed", str(2 ** 31 - 1)])
        self.assertEqual(a.bins, {"rg_gate": SHA256, "rg_guardd": SHA256})
        self.assertEqual((a.commit, a.sfx), (SHA + "-DIRTY", "isb1207101500"))
        self.assertEqual(self.ok_relay(["--go", "b", "--commit", "unknown"]).commit, "unknown")
        self.assertEqual(self.ok_relay(["--go", "b", "--bin-sha", "rg_gate=" + SHA256]).bins,
                         {"rg_gate": SHA256})
        go = wire.control_go(a.go, a.scenarios, a.duration, a.seed, commit=a.commit, sfx=a.sfx,
                             bins=a.bins)                    # what the relay builds from them
        self.assertEqual(wire.control_decode(wire.control_encode(go)), go)
        R = self.refused_relay
        R([], "--go")
        for go_id in ("a b", "x" * 65, "a/b", "a\n"):
            R(["--go", go_id], "--go must match")
        R(["--go", "b", "--commit", SHA.upper()], "--commit must match")
        R(["--go", "b", "--commit", "123456"], "--commit must match")
        R(["--go", "b", "--commit", SHA + "\n"], "--commit must match")
        R(["--go", "b", "--sfx", "a-b"], "--sfx must match")
        R(["--go", "b", "--sfx", "x" * 25], "--sfx must match")
        R(["--go", "b", "--bin-sha", "rg_monitor=" + SHA256], "unknown binary")
        R(["--go", "b", "--bin-sha", "rg_gate=" + SHA256.upper()], "not a sha256")
        R(["--go", "b", "--bin-sha", "rg_gate=" + SHA256[:-1]], "not a sha256")
        R(["--go", "b", "--bin-sha", "rg_gate"], "expected NAME=VALUE")
        R(["--go", "b", "--bin-sha", "rg_gate=" + SHA256, "--bin-sha", "rg_gate=" + SHA256],
          "given more than once")

    def test_numbers(self):
        R = self.refused_relay
        R(["--go", "b", "--duration", "45.04"], "not a whole number")
        R(["--go", "b", "--seed", "-1"], "--seed must be in 0..")
        R(["--go", "b", "--seed", str(2 ** 31)], "--seed must be in 0..")
        R(["--go", "b", "--max-seconds", "0"], "--max-seconds must be > 0")
        R(["--go", "b", "--ack-timeout-s", "0"], "--ack-timeout-s must be > 0")
        R(["--go", "b", "--status-every-s", "-1"], "--status-every-s must be > 0")
        R(["--go", "b", "--scenarios", "none,none"], "repeated scenario")
        R(["--go", "b", "--scenarios", "all,none"], "unknown scenario")

    def test_addresses_are_distinct_and_exact(self):
        R = self.refused_relay
        R(["--go", "b", "--br-ip", "10.146.0.2"], "--vpc-ip and --br-ip are both 10.146.0.2")
        R(["--go", "b", "--qnx-ip", "10.146.0.10"], "--isaac-ip and --qnx-ip are both")
        R(["--go", "b", "--isaac-ip", "192.168.122.1"], "--br-ip and --isaac-ip are both")
        R(["--go", "b", "--vpc-ip", "0.0.0.0"], "--vpc-ip may not be 0.0.0.0")
        R(["--go", "b", "--qnx-ip", "0.0.0.0"], "--qnx-ip may not be 0.0.0.0")
        R(["--go", "b", "--pid-file", os.path.join(RESULTS, "relay.pid")],
          "--pid-file: outputs never go under results/")


# =============================================================================== the fake gate
class FakeGateTests(CliCase):
    def test_defaults(self):
        a = self.ok(cli.parse_fake_gate, [])
        self.assertEqual(a.tool, "fake_gate")
        self.assertEqual((a.listen, a.plant, a.decisions_to, a.control),
                         (("127.0.0.1", 47800), ("127.0.0.1", 47804), None, None))
        self.assertEqual((a.script, a.script_steps), ("steady", [("steady",)]))
        self.assertEqual((a.seconds, a.batches, a.go, a.epoch, a.jsonl), (1800.0, 1, None, None,
                                                                          None))

    def test_script_grammar(self):
        cases = {
            "steady,kill9": [("steady",),
                             ("kill9", wire.FAKE_KILL_AT_S, wire.FAKE_GUARD_RESTART_S)],
            "kill9@5": [("kill9", 5.0, wire.FAKE_GUARD_RESTART_S)],
            "kill9@20+1.5, steady": [("kill9", 20.0, 1.5), ("steady",)],
            "kill9@.5+2": [("kill9", 0.5, 2.0)],
        }
        for text, steps in cases.items():
            self.assertEqual(self.ok(cli.parse_fake_gate, ["--script", text]).script_steps, steps,
                             text)
        for text in ("", "steady,,kill9", "kill9@0", "kill9@-1", "kill9@5+0", "kill9+1",
                     "kill9@", "kill9@x", "kill9@5+", "kill10", "kill9@1e1", "kill9@nan",
                     "STEADY", "steady,walk", "kill9@5+1+1"):
            self.refused(cli.parse_fake_gate, ["--script", text], "--script")

    def test_control_role(self):
        a = self.ok(cli.parse_fake_gate, ["--control", "127.0.0.1:47821", "--go", "fg_test",
                                          "--batches", "2", "--scenarios", "all",
                                          "--duration", "10", "--seed", "7"])
        self.assertEqual((a.control, a.go, a.batches, a.scenarios, a.duration, a.seed),
                         (("127.0.0.1", 47821), "fg_test", 2, list(wire.SCENARIOS), 10.0, 7))
        R = self.refused
        R(cli.parse_fake_gate, ["--go", "fg"], "need --control")
        R(cli.parse_fake_gate, ["--batches", "2"], "need --control")
        R(cli.parse_fake_gate, ["--batches", "0"], "--batches must be >= 1")
        R(cli.parse_fake_gate, ["--control", "127.0.0.1:47821", "--go", "a b"], "--go must match")
        R(cli.parse_fake_gate, ["--control", "127.0.0.1:47821", "--go", "x" * 63],
          "the batch id <--go>_<n> must match")
        self.ok(cli.parse_fake_gate, ["--control", "127.0.0.1:47821", "--go", "x" * 62])
        R(cli.parse_fake_gate, ["--control", "127.0.0.1"], "expected IPV4:PORT")

    def test_numbers_and_outputs(self):
        R = self.refused
        self.ok(cli.parse_fake_gate, ["--seconds", "7200", "--epoch", str(2 ** 32 - 1)])
        R(cli.parse_fake_gate, ["--seconds", "0"], "--seconds must be in (0, 7200]")
        R(cli.parse_fake_gate, ["--seconds", "7200.5"], "--seconds must be in (0, 7200]")
        R(cli.parse_fake_gate, ["--duration", "45.04"], "not a whole number")
        R(cli.parse_fake_gate, ["--seed", "-1"], "--seed must be in 0..")
        R(cli.parse_fake_gate, ["--ack-timeout-s", "0"], "--ack-timeout-s must be > 0")
        R(cli.parse_fake_gate, ["--epoch", str(2 ** 32)], "--epoch must be in 0..")
        R(cli.parse_fake_gate, ["--epoch", "-1"], "--epoch must be in 0..")
        R(cli.parse_fake_gate, ["--listen", "127.0.0.1:0"], "port out of range")
        R(cli.parse_fake_gate, ["--jsonl", os.path.join(RESULTS, "fg.jsonl")],
          "--jsonl: outputs never go under results/")


# =============================================================================== smoke, overlay
class SmokeTests(CliCase):
    def test_defaults_and_checks(self):
        a = self.ok(cli.parse_smoke, ["--out", self.out])
        self.assertEqual(a.tool, "smoke")
        self.assertEqual(a.checks, list(cli.SMOKE_CHECKS))
        self.assertEqual(a.robots, ["differential_base", "primitive", "nova_carter"])
        self.assertEqual(a.envs, ["warehouse", "warehouse_multiple_shelves"])
        self.assertEqual((a.outdir, a.renderer, a.pump_s, a.cpu_threads),
                         (self.out, wire.LIVE_RENDERER, 180.0, 16))
        a = self.ok(cli.parse_smoke, ["--outdir", self.out, "--only", "deps,robot",
                                      "--robots", "differential_base", "--envs", "warehouse",
                                      "--pump-s", "0"])
        self.assertEqual((a.checks, a.robots, a.envs), (["deps", "robot"], ["differential_base"],
                                                        ["warehouse"]))
        self.assertEqual(self.ok(cli.parse_smoke, ["--out", self.out, "--only", "all"]).checks,
                         list(cli.SMOKE_CHECKS))

    def test_physx_robot_switches_are_always_filled(self):
        """The smoke's physx checks pick our articulated primitive robot when --robots has it
        (Smoke.physx_robot), so --physx-robot is accepted with any --robots and the defaults
        fill what it does not name."""
        a = self.ok(cli.parse_smoke, ["--out", self.out])
        self.assertEqual(a.physx_robot, wire.PHYSX_ROBOT_DEFAULTS)
        a = self.ok(cli.parse_smoke, ["--out", self.out, "--only", "calibration", "--robots",
                                      "primitive", "--physx-robot", "root=robot",
                                      "--physx-robot", "damping=5730"])
        self.assertEqual(a.physx_robot, dict(wire.PHYSX_ROBOT_DEFAULTS, root="robot",
                                             damping=5730.0))
        a = self.ok(cli.parse_smoke, ["--out", self.out, "--robots", "differential_base",
                                      "--physx-robot", "flush=decor"])
        self.assertEqual(a.physx_robot["flush"], "decor")
        R = self.refused
        base = ["--outdir", self.out]
        R(cli.parse_smoke, base + ["--physx-robot", "flush=all"], "flush must be one of off, decor")
        R(cli.parse_smoke, base + ["--physx-robot", "combine=max"], "combine must be one of")
        R(cli.parse_smoke, base + ["--physx-robot", "gap_mm=3", "--physx-robot", "gap_mm=4"],
          "given more than once")
        R(cli.parse_smoke, base + ["--physx-robot", "=3"], "expected NAME=VALUE")

    def test_refusals(self):
        R = self.refused
        base = ["--outdir", self.out]
        R(cli.parse_smoke, [], "--outdir")
        R(cli.parse_smoke, base + ["--only", "all,camera"], "'all' cannot be combined")
        R(cli.parse_smoke, base + ["--only", "camera,camera"], "repeated name")
        R(cli.parse_smoke, base + ["--only", "camera,"], "empty name")
        R(cli.parse_smoke, base + ["--only", "gpu"], "unknown name 'gpu'")
        R(cli.parse_smoke, base + ["--robots", "all"], "unknown name 'all'")
        R(cli.parse_smoke, base + ["--envs", "full_warehouse"], "unknown name")
        R(cli.parse_smoke, base + ["--pump-s", "-1"], "--pump-s must be >= 0")
        R(cli.parse_smoke, base + ["--cpu-threads", "0"], "--cpu-threads must be >= 1")
        R(cli.parse_smoke, ["--outdir", os.path.join(RESULTS, "g1")], "under results/")


class OverlayTests(CliCase):
    def setUp(self):
        super().setUp()
        self.csv = self.file("none_run.csv")
        self.video = self.file("live.mp4")
        self.frames = self.file("frames.csv")
        self.outmp4 = os.path.join(self.dir, "hud.mp4")

    def base(self, *more):
        return [self.csv, "--video", self.video, "--source", "l1-physx", "--out", self.outmp4] \
            + list(more)

    def test_accepted(self):
        a = self.ok(cli.parse_overlay, self.base())
        self.assertEqual(a.tool, "overlay")
        self.assertEqual(a.labels, wire.labels_for("l1-physx"))
        self.assertFalse(a.dry_run)
        a = self.ok(cli.parse_overlay, self.base("--offline", "--frames", self.frames,
                                                 "--segment", "b01.2.slowdown", "--dry-run"))
        self.assertEqual(a.labels, wire.labels_for("l1-physx", offline=True))
        self.assertEqual((a.segment, a.dry_run), ("b01.2.slowdown", True))

    def test_refusals(self):
        R = self.refused
        missing = os.path.join(self.dir, "missing")
        R(cli.parse_overlay, [missing] + self.base()[1:], "RUN_CSV %s: no such file" % missing)
        R(cli.parse_overlay, [self.csv, "--video", missing, "--source", "l0", "--out", self.outmp4],
          "--video %s: no such file" % missing)
        R(cli.parse_overlay, self.base("--frames", missing), "--frames %s: no such file" % missing)
        R(cli.parse_overlay, [self.csv, "--video", self.video, "--source", "l0", "--out",
                              os.path.join(self.dir, ".", "live.mp4")],
          "--out must differ from --video")
        R(cli.parse_overlay, [self.csv, "--video", self.video, "--source", "l0", "--out",
                              self.csv], "--out must differ from RUN_CSV")
        R(cli.parse_overlay, self.base("--segment", "b01.1.none"), "--segment needs --frames")
        R(cli.parse_overlay, [self.csv, "--video", self.video, "--source", "l0"], "--out")
        R(cli.parse_overlay, [self.csv, "--video", self.video, "--out", self.outmp4], "--source")
        R(cli.parse_overlay, [self.csv, "--video", self.video, "--source", "l0", "--out",
                              os.path.join(RESULTS, "hud.mp4")], "--out: outputs never go under")


class OverlapsTests(CliCase):
    def test_accepted(self):
        log = self.file("none_state100.csv")
        a = self.ok(cli.parse_overlaps, [log])
        self.assertEqual((a.tool, a.logs, a.threshold, a.fail_above, a.json),
                         ("overlaps", [log], 0.05, None, False))
        state50 = self.file("state50.JSONL")
        a = self.ok(cli.parse_overlaps, [log, state50, "--threshold", "0", "--fail-above", "0.1",
                                         "--json"])
        self.assertEqual((a.logs, a.threshold, a.fail_above, a.json),
                         ([log, state50], 0.0, 0.1, True))

    def test_refusals(self):
        R = self.refused
        log = self.file("sim5_none.csv")
        missing = os.path.join(self.dir, "missing.csv")
        R(cli.parse_overlaps, [], "the following arguments are required: LOG")
        with mock.patch.dict(os.environ, {"HOME": "/nonexistent-home"}):
            R(cli.parse_overlaps, [missing], "LOG %s: no such file" % missing)
        R(cli.parse_overlaps, [self.dir], "no such file")
        R(cli.parse_overlaps, [self.file("frames.txt")], "not a *.csv or *.jsonl name")
        R(cli.parse_overlaps, [log, "--threshold", "-0.01"], "--threshold must be >= 0")
        R(cli.parse_overlaps, [log, "--threshold", "nan"], "not a finite number")
        R(cli.parse_overlaps, [log, "--fail-above", "-1"], "--fail-above must be >= 0")
        R(cli.parse_overlaps, [log, "--fail", "1"], "unrecognized arguments: --fail")
        with mock.patch.dict(os.environ, {"HOME": self.dir}):   # a LOG is shown with ~
            errs = [R(cli.parse_overlaps, [missing], "LOG ~/missing.csv: no such file")]
            # argparse's own errors too: an unknown argument, a path given as a number
            errs.append(R(cli.parse_overlaps, [log, "--bogus", log],
                          "unrecognized arguments: --bogus ~/sim5_none.csv"))
            errs.append(R(cli.parse_overlaps, [log, "--threshold", log],
                          "argument --threshold: not a number: '~/sim5_none.csv'"))
            errs.append(R(cli.parse_overlaps, [log, "--fail-above", missing],
                          "argument --fail-above: not a number: '~/missing.csv'"))
            # only the overlap scan's parser masks: another tool shows a path as given
            other = R(cli.parse_fake_gate, ["--bogus", log], "unrecognized arguments")
        for err in errs:
            for hidden in (self.dir, os.path.realpath(self.dir)):
                self.assertNotIn(hidden, err)
        self.assertIn("--bogus %s" % log, other)

    def test_mask_home(self):
        h = "/home/u"
        cases = {"/home/u/x.csv": "~/x.csv", "/home/u": "~", "/home/u/": "~/",
                 "/home/user2/x.csv": "/home/user2/x.csv",
                 "/backup/home/u/x.csv": "/backup/home/u/x.csv",
                 "cannot read '/home/u/a b.csv': no": "cannot read '~/a b.csv': no",
                 "[Errno 2] No such file: /home/u/x, /home/u/y": "[Errno 2] No such file: ~/x, ~/y",
                 "x=/home/u/y": "x=~/y", "rel/x.csv": "rel/x.csv", "../x.csv": "../x.csv"}
        for text, want in cases.items():
            self.assertEqual(cli.mask_home(text, home=h), want, text)
        self.assertEqual(cli.mask_home("/home/u/x", home="/home/u/"), "~/x")
        for home in ("", "/"):
            self.assertEqual(cli.mask_home("/home/u/x", home=home), "/home/u/x")
        with mock.patch.dict(os.environ, {"HOME": h}):
            self.assertEqual(cli.mask_home("/home/u/x"), "~/x")
        # the home's realpath too (a temporary directory may lie behind a symlink)
        real = os.path.realpath(self.dir)
        self.assertEqual(cli.mask_home(os.path.join(real, "x"), home=self.dir), "~/x")
        self.assertEqual(cli.mask_home(os.path.join(self.dir, "x"), home=self.dir), "~/x")


class CameraCliTests(CliCase):
    """The robot-camera range's flags (wire section 15): opt-in, and refused where they cannot
    work."""
    MODEL = "/in/yolox/yolox_s.onnx"

    def base(self, *more):
        return ["--qnx-ip", "127.0.0.1", "--outdir", self.out, "--robot", "primitive"] + list(more)

    def test_defaults_and_the_camera_modes(self):
        a = self.ok(cli.parse, self.base())
        self.assertEqual((a.range_source, a.cam_model, a.cam_ort_dir, a.people_look),
                         ("truth", None, None, "capsule"))
        self.assertEqual(self.ok(cli.parse, self.base("--people-look", "figure")).people_look,
                         "figure")
        for mode, look in (("shadow", "capsule"), ("camera", "figure")):
            a = self.ok(cli.parse, self.base("--range-source", mode, "--cam-model", self.MODEL,
                                             "--cam-ort-dir", "/out/ort", "--people-look", look))
            self.assertEqual((a.range_source, a.cam_model, a.cam_ort_dir, a.people_look),
                             (mode, self.MODEL, "/out/ort", look))

    def test_camera_mode_refuses_the_capsule_people(self):
        """The detector misses the capsules, so camera mode would send "nobody" next to them;
        shadow mode only logs the camera range and keeps them."""
        cam = ("--range-source", "camera", "--cam-model", self.MODEL)
        for look in ((), ("--people-look", "capsule")):
            self.refused(cli.parse, self.base(*(cam + look)),
                         "--range-source camera needs --people-look figure")
        a = self.ok(cli.parse, self.base("--range-source", "shadow", "--cam-model", self.MODEL))
        self.assertEqual((a.range_source, a.people_look), ("shadow", "capsule"))

    def test_refusals(self):
        need = "need --range-source shadow or camera"
        self.refused(cli.parse, self.base("--cam-model", self.MODEL), need)
        self.refused(cli.parse, self.base("--cam-ort-dir", "/out/ort"), need)
        self.refused(cli.parse, self.base("--range-source", "shadow"), "needs --cam-model")
        self.refused(cli.parse, self.base("--range-source", "radar"), "invalid choice")
        self.refused(cli.parse, self.base("--world", "2d", "--people-look", "figure"),
                     "--people-look figure needs --world isaac")
        cam = ("--range-source", "camera", "--cam-model", self.MODEL)
        self.refused(cli.parse, self.base("--range-source", "camera", "--cam-model",
                                          "/in/other.onnx"), "not a pinned model file")
        for more, phrase in ((("--world", "2d"), "needs --world isaac"),
                             (("--robot", "nova_carter"), "needs --robot primitive"),
                             (("--plant-model", "physx"), "needs --robot primitive"),
                             (("--render-every", "8"), "needs --render-every 4"),
                             (("--render-phase", "1"), "needs --render-every 4"),
                             (("--state-udp", "127.0.0.1:9"), "needs no --state-udp")):
            self.refused(cli.parse, self.base(*(cam + more)), phrase)

    def test_smoke_cam(self):
        a = self.ok(cli.parse_smoke_cam, ["--cam-model", self.MODEL])
        self.assertEqual((a.tool, a.cam_model, a.cam_ort_dir), ("smoke_cam", self.MODEL, None))
        self.refused(cli.parse_smoke_cam, [], "--cam-model")
        self.refused(cli.parse_smoke_cam, ["--cam-model", "/in/other.onnx"],
                     "not a pinned model file")


# =============================================================================== the README
def collapsed(text):
    return " ".join(text.split())


def readme_command_lines(text):
    """The command lines of the README's code blocks: continuation lines joined, comments (from
    ' #' on) removed, blank lines dropped."""
    lines, in_block, cur = [], False, ""
    for raw in text.splitlines():
        if raw.lstrip().startswith("```"):
            in_block, cur = not in_block, ""
            continue
        if not in_block:
            continue
        line = raw.rstrip()
        if line.endswith("\\"):
            cur += line[:-1] + " "
            continue
        line = (cur + line).split(" #", 1)[0].strip()
        cur = ""
        if line:
            lines.append(" ".join(line.split()))
    return lines


PARSERS = {"run": cli.parse, "mirror": cli.parse_mirror, "replay": cli.parse_replay,
           "relay": cli.parse_relay, "fake_gate": cli.parse_fake_gate, "smoke": cli.parse_smoke,
           "overlay": cli.parse_overlay, "overlaps": cli.parse_overlaps,
           "smoke_cam": cli.parse_smoke_cam}
TAKE_SH = "sim/isaac/vm/take.sh"
TAKE_TOOLS = {"l1": "run", "l0": "mirror", "l1s": "mirror", "f1": "replay", "smoke": "smoke"}
# README placeholders and what the parsers get instead (a new placeholder must be added here)
PLACEHOLDERS = {"<QNX VM host's VPC address>": "10.146.0.2", "<GPU VM address>": "10.146.0.10",
                "<src>": "src", "<run id>": "1796300000000"}
# A command's prefixes the README uses in front of a tool: an environment assignment of the
# command alone (never an export) and a CPU pin.
_PREFIX_RE = re.compile(r"^(?:[A-Z_][A-Z0-9_]*=\S+ )*(?:taskset -c [0-9,-]+ )?")


def g1_comments(root):
    """[(path relative to sim/isaac, the comment from "G1 check" on, continuation comment lines
    joined, whitespace collapsed)] of every .py and .sh under sim/isaac but tests/."""
    out = []
    for d, dirs, files in os.walk(root):
        dirs[:] = sorted(x for x in dirs if x not in ("__pycache__", "tests"))
        for name in sorted(files):
            if not name.endswith((".py", ".sh")):
                continue
            path = os.path.join(d, name)
            with open(path, encoding="utf-8") as f:
                lines = f.read().splitlines()
            for i, line in enumerate(lines):
                if "G1 check" not in line:
                    continue
                block = [line[line.index("G1 check"):]]
                for more in lines[i + 1:]:
                    text = more.strip()
                    if not text.startswith("#") or "G1 check" in text:
                        break
                    block.append(text.lstrip("#").strip())
                out.append((os.path.relpath(path, root).replace(os.sep, "/"),
                            " ".join(" ".join(block).split())))
    return out


def take_sh_tool_argv(args, outdir):
    """(tier, tool, argv): the tool's command line as vm/take.sh builds it from its own
    arguments (its usage header, step 5): --outdir, --video unless --no-video (smoke never),
    --res unless smoke (default 1280 720, f1 1920 1080), then TOOL_ARGS."""
    tier, res, video, tool_args, i = None, None, True, [], 0
    while i < len(args):
        a = args[i]
        if a == "--":
            tool_args = args[i + 1:]
            break
        if a in ("--tier", "--name", "--src", "--codec", "--min-free-gb"):
            tier = args[i + 1] if a == "--tier" else tier
            i += 2
        elif a == "--res":
            res = (args[i + 1], args[i + 2])
            i += 3
        elif a in ("--no-video", "--dry-run"):
            video = video and a != "--no-video"
            i += 1
        else:
            raise AssertionError("a take.sh argument this test does not know: %r" % a)
    hw = wire.OFFLINE_RES_HW if tier == "f1" else wire.LIVE_RES_HW
    fifo = (wire.OFFLINE_VIDEO if tier == "f1" else wire.LIVE_VIDEO)["fifo"]
    argv = ["--outdir", outdir]
    if video and tier != "smoke":
        argv += ["--video", os.path.join(outdir, fifo)]
    if tier != "smoke":
        argv += ["--res"] + [str(v) for v in (res or (hw[1], hw[0]))]
    return tier, TAKE_TOOLS[tier], argv + tool_args


class ReadmeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(os.path.join(support.ISAAC_DIR, "README.md"), encoding="utf-8") as f:
            cls.text = f.read()
        cls.flat = collapsed(cls.text)
        cls.commands = readme_command_lines(cls.text)

    def tool_command_lines(self, d):
        """[(kind, tool, argv, tier)] for every take.sh example (kind "take") and every direct
        tool command (kind "direct") of the README, placeholders replaced (input files made in
        d)."""
        csv = os.path.join(d, "sim5_none.csv")
        with open(csv, "w") as f:
            f.write("# meta {}\n")
        take = os.path.join(d, "take")
        os.makedirs(os.path.join(take, "batch01"))
        for name in ("batch01/none_run.csv", "batch01/none_state100.csv", "live.mp4",
                     "frames.csv", "state50.jsonl", "render.mp4"):
            open(os.path.join(take, name), "w").close()
        runner_take = os.path.join(d, "runner_take")
        os.makedirs(os.path.join(runner_take, "batch01"))
        rerender = os.path.join(runner_take, "batch01", "none_run.csv")
        open(rerender, "w").close()
        inputs = os.path.join(d, "inputs")
        os.makedirs(inputs)
        open(os.path.join(inputs, "kill9.csv"), "w").close()
        subs = dict(PLACEHOLDERS, **{"/in/<inputs>/<run>.csv": csv, "<take>": take,
                                     "/out/takes/<take dir>/batch01/none_run.csv": rerender,
                                     "<inputs>/kill9.csv": os.path.join(inputs, "kill9.csv")})
        progs = {prog: tool for tool, prog in cli.PROGS.items()}
        found = []
        for line in self.commands:
            if line.startswith(TAKE_SH + " ") and " --stop " not in line + " ":
                kind = "take"
            elif "python3 -m rgisaac.overlay " in line:
                kind = "direct"
            elif _PREFIX_RE.sub("", line, count=1).startswith("python3 sim/isaac/"):
                kind = "direct"
                line = _PREFIX_RE.sub("", line, count=1)
            else:
                continue
            for key, value in subs.items():
                line = line.replace(key, value)
            self.assertNotIn("<", line, "a README placeholder this test does not know")
            words = shlex.split(line)
            if kind == "take":
                tier, tool, argv = take_sh_tool_argv(words[1:], os.path.join(d, "out"))
            elif words[0] == "python3" and words[1].startswith("sim/isaac/"):
                tier, tool, argv = None, progs[os.path.basename(words[1])], words[2:]
            else:
                at = words.index("rgisaac.overlay")
                tier, tool, argv = None, "overlay", words[at + 1:]
            found.append((kind, tool, argv, tier))
        return found

    def test_every_tool_command_line_parses(self):
        """Each take.sh example, given the --outdir, --video and --res take.sh adds, and each
        direct tool command passes its tool's parser (review finding: the L1s runner needs
        --no-video, because --render-every 0 refuses --video)."""
        with support.temp_dir() as d:
            found = self.tool_command_lines(d)
            for kind, tool, argv, tier in found:
                kw = {"environ": {}} if tool == "relay" else {}
                a, code, err = parse_quietly(PARSERS[tool], argv, **kw)
                expect = 0 if "--help" in argv else None
                self.assertEqual(code, expect, "%s %s %r: %s" % (kind, tool, argv, err))
        kinds = [(kind, tool) for kind, tool, _argv, _tier in found]
        for tool in ("run", "mirror", "replay", "smoke"):
            self.assertIn(("take", tool), kinds)
        for tool in ("run", "fake_gate", "relay", "overlay", "overlaps"):
            self.assertIn(("direct", tool), kinds)

    def test_every_g1_check_comment_has_one_checklist_line(self):
        """Review finding: 42 of the code's 74 "G1 check:" comments had no counterpart in the
        README. Each comment (tests excluded) is matched by exactly one checklist line, same
        file and a phrase that occurs in it, and each line by exactly one comment."""
        comments = g1_comments(support.ISAAC_DIR)
        self.assertGreaterEqual(len(comments), 74)
        section = self.text.split("### Every assumption the code marks", 1)[1]
        section = section.split("\n## ", 1)[0]
        items = re.findall(r"(?m)^- \[ \] `([^`]+)` \(`([^`]+)`\): \S", section)
        self.assertEqual(len(items), len(section.split("\n- [ ] ")) - 1, "a malformed line")
        for path, key in items:
            self.assertTrue(os.path.isfile(os.path.join(support.ISAAC_DIR, path)), path)
        for path, text in comments:
            hits = [key for p, key in items if p == path and key in text]
            self.assertEqual(len(hits), 1, "%s: %r matches %r" % (path, text[:90], hits))
        for path, key in items:
            hits = [text for p, text in comments if p == path and key in text]
            self.assertEqual(len(hits), 1, "the line %s (%s) matches %d comments"
                             % (path, key, len(hits)))
        self.assertEqual(len(items), len(comments))
        for table in ("ENV_PLACEMENT", "CAMERA_PRESETS", "WHEEL_CALIBRATION"):
            self.assertIn(table, self.text.split("### Writing the findings back", 1)[1]
                          .split("### Every assumption", 1)[0])

    def test_the_loopbacks_give_exact_commands_in_their_start_order(self):
        """Review finding: no command lines or start order for the fake_gate loopbacks. The L0
        loopback: the mirror (--source fake) before the fake gate, before amr_sim with the tap set
        on its own command line; the L1 loopback: the serve-mode runner before the fake gate's
        controller; each waits for the note the README names."""
        block = self.text.split("## Bring-up loopbacks", 1)[1].split("\n## ", 1)[0]
        lines = readme_command_lines(block)

        def at(pred, what):
            for i, line in enumerate(lines):
                if pred(line):
                    return i
            self.fail("no %s line in the loopback section" % what)
        mirror = at(lambda c: c.startswith(TAKE_SH + " --tier l0 ") and "--source fake" in c,
                    "fake-source mirror")
        gate = at(lambda c: c.startswith("taskset -c 7 python3 sim/isaac/fake_gate.py")
                  and "--control" not in c, "fake gate")
        amr = at(lambda c: c.startswith("RG_STATE_UDP=127.0.0.1:47820 python3 sim/amr_sim.py"),
                 "amr_sim with the tap")
        self.assertLess(mirror, gate)
        self.assertLess(gate, amr)
        runner = at(lambda c: c.startswith(TAKE_SH + " --tier l1 ") and "--serve" in c,
                    "serve-mode runner")
        controller = at(lambda c: "fake_gate.py --control 127.0.0.1:47821" in c, "controller")
        self.assertLess(runner, controller)
        self.assertIn('wait for "mirror: listening for RGS1', block)
        self.assertIn('wait for "run: ready: waiting for GO on UDP 47821', block)
        self.assertNotIn("export RG_STATE_UDP", self.text)

    def test_the_amr_sim_lines_pass_amr_sims_own_checks(self):
        """Every amr_sim command line of the README parses with amr_sim's own parser and passes
        its gate-mode checks (run() is replaced: nothing runs), with the tap set per command."""
        import amr_sim
        found = 0
        for line in self.commands:
            if "python3 sim/amr_sim.py" not in line:
                continue
            words = shlex.split(_PREFIX_RE.sub("", line, count=1)
                                .replace("<take dir>", "take"))
            self.assertEqual(words[:2], ["python3", "sim/amr_sim.py"], line)
            self.assertTrue(line.startswith("RG_STATE_UDP="), line)
            wire.parse_ipv4_port(line.split(" ", 1)[0].split("=", 1)[1])
            calls = []

            def fake_run(*args, **kw):
                calls.append((args, kw))
                return {}
            with mock.patch.object(amr_sim, "run", fake_run), \
                    mock.patch.object(sys, "argv", ["amr_sim.py"] + words[2:]), \
                    contextlib.redirect_stdout(io.StringIO()), \
                    contextlib.redirect_stderr(io.StringIO()):
                amr_sim.main()
            self.assertEqual(len(calls), 1, line)
            self.assertEqual(calls[0][1].get("actuation"), "gate", line)
            found += 1
        self.assertGreaterEqual(found, 2)

    def test_the_asset_cache_decision_has_both_paths(self):
        """Review finding: NVIDIA's 6.2 container page describes the Hub Workstation Cache as
        meant for a local workstation, not a cloud VM. The owner chose no cache, so the README
        states that choice with what NVIDIA's 6.2 page says about running without Hub (reconnect
        warnings, then no caching; file reuse not stated) and keeps the other paths' commands
        (pull the cache image, RG_HUB=1; NVIDIA's asset pack)."""
        step = self.text.split("**5. The image, pinned by digest, and the asset cache:**", 1)[1]
        step = step.split("**6. NVIDIA's licence", 1)[0]
        flat = collapsed(step)
        for phrase in ("This project runs with no cache",
                       "No cache (the default, and this project's choice)",
                       "about ten seconds", "runs without caching",
                       "do not say whether downloaded asset files are reused",
                       "docker pull nvcr.io/nvidia/omniverse/hub_workstation_cache:2.2.0",
                       "`RG_HUB=1` in front of `sim/isaac/vm/container.sh up`", "kit_ready_s",
                       "A local mirror", "Assets Complete Pack", "no script that fetches them"):
            self.assertIn(phrase, flat)

    def test_the_upload_checks_name_the_proof_of_a_qnx_take(self):
        """Review finding: fake-gate takes passed the video rule. The checks before an upload
        name the batch's label_source, GO proof and peer (L1) and the run's sender (L0)."""
        rule = collapsed(self.text.split("**Before a take is uploaded**", 1)[1]
                         .split("## Credits", 1)[0])
        for phrase in ("`label_source` of `l1-physx` or `l1-legacy`", "`bins` hold both sha256",
                       "a `peer` outside 127.0.0.0/8", "`sender` in meta.json's `segments`",
                       "`counters.loopback_runs` is empty", "not the fake or mock label"):
            self.assertIn(phrase, rule)

    def test_l1s_shows_the_mirror_and_the_runner_take(self):
        with support.temp_dir() as d:
            takes = [(tier, argv) for kind, _tool, argv, tier in self.tool_command_lines(d)
                     if kind == "take"]

        def value(argv, flag):
            return argv[argv.index(flag) + 1] if flag in argv else None
        self.assertTrue(any(tier == "l1s" and value(argv, "--source") in ("l1-physx", "l1-legacy")
                            for tier, argv in takes), takes)
        split = [argv for tier, argv in takes if tier == "l1" and
                 value(argv, "--render-every") == "0" and "--state-udp" in argv]
        self.assertTrue(split, takes)
        self.assertTrue(all("--video" not in argv for argv in split))

    def test_the_g2_examples_name_our_primitive_robot(self):
        """G2 pre-flight finding: the runner, the mirror and the replay default to --robot
        differential_base, and G2 runs our primitive robot, so every runner, mirror and replay
        example but the bring-up loopbacks (--source fake, --qnx-ip 127.0.0.1) and the network
        check (--world 2d) passes --robot primitive, and the README says so."""
        with support.temp_dir() as d:
            found = self.tool_command_lines(d)

        def value(argv, flag):
            return argv[argv.index(flag) + 1] if flag in argv else None
        g2 = [argv for kind, tool, argv, _tier in found
              if kind == "take" and tool in ("run", "mirror", "replay")
              and value(argv, "--source") != "fake" and value(argv, "--qnx-ip") != "127.0.0.1"
              and value(argv, "--world") != "2d"]
        self.assertGreaterEqual(len(g2), 8, g2)
        for argv in g2:
            self.assertEqual(value(argv, "--robot"), "primitive", argv)
        self.assertIn("every G2 runner, mirror, replay and re-render command passes `--robot "
                      "primitive`", self.flat)

    def test_the_licence_documents_are_those_container_sh_prints(self):
        """The owner's licence step names every document vm/container.sh prints before it asks
        (review finding: two of four were missing)."""
        with open(os.path.join(support.ISAAC_DIR, "vm", "container.sh"), encoding="utf-8") as f:
            script = f.read()
        printed = script.split("links() {", 1)[1].split("\nEOF\n", 1)[0]
        urls = re.findall(r"https://[^\s)]+", printed)
        self.assertGreaterEqual(len(urls), 4, printed)
        step = self.text.split("**6. NVIDIA's licence", 1)[1].split("**7. Takes.**", 1)[0]
        for url in urls:
            self.assertIn(url, step)

    def test_gcloud_commands_name_the_configuration_and_the_nat_comes_first(self):
        """The VM has no external IP: its NAT gateway is created before it (review finding: no
        NAT command), and every gcloud command names its configuration (CONTRACT section 7)."""
        gcloud = [c for c in self.commands if c.startswith("gcloud ")]
        for c in gcloud:
            self.assertIn('--configuration="$RG_GCLOUD_CONFIG"', c)

        def first(prefix):
            return next(i for i, c in enumerate(gcloud) if c.startswith(prefix))
        self.assertLess(first("gcloud compute routers create "),
                        first("gcloud compute routers nats create "))
        self.assertLess(first("gcloud compute routers nats create "),
                        first("gcloud compute instances create "))
        nat = gcloud[first("gcloud compute routers nats create ")]
        self.assertIn('--region="${RG_ISAAC_ZONE%-*}"', nat)
        self.assertIn("--min-ports-per-vm=1024", nat)
        for prefix in ("gcloud compute routers nats delete ", "gcloud compute routers delete "):
            first(prefix)                               # the teardown deletes them again

    def test_asset_credits_follow_the_licence_file(self):
        """The credit names the licence of the asset folder's LICENSE file: CC BY 4.0 is one
        case, NVIDIA's Additional Software and Materials License the other (review finding: the
        template stated CC BY 4.0 for every asset)."""
        credits = collapsed(re.sub(r"(?m)^> ?", "",
                                   self.text.split("## Credits: third-party", 1)[1]))
        self.assertIn("Licensed under `<the licence named in the asset folder's LICENSE file, "
                      "with its link>`", credits)
        self.assertEqual(credits.count("Licensed under CC BY 4.0"), 1)
        self.assertIn("When the LICENSE file is CC BY 4.0, the licence part reads: Licensed "
                      "under CC BY 4.0, https://creativecommons.org/licenses/by/4.0/", credits)
        self.assertIn("When it names the NVIDIA Isaac Sim Additional Software and Materials "
                      "License", credits)
        self.assertIn("https://docs.isaacsim.omniverse.nvidia.com/6.2.0/common/"
                      "license-isaac-sim-additional.html", credits)

    def test_the_asset_cache_note_gives_its_intended_use(self):
        """RG_HUB is off by default, next to what NVIDIA's container page says the cache is for
        (review finding)."""
        para = collapsed(next(p for p in self.text.split("\n- ") if "`RG_HUB=1`" in p))
        for phrase in ("off by default", "local workstation", "cloud deployments",
                       "`RG_HUB` stays unset unless the owner decides otherwise"):
            self.assertIn(phrase, para)

    def test_a_second_stop_is_documented(self):
        """NVIDIA's 6.2 known issues: a standalone script may need Ctrl-C twice."""
        self.assertIn("run `vm/take.sh --stop <take dir>` again", self.flat)

    def test_every_label_and_scene_text_appears_verbatim(self):
        for source in wire.LABEL_SOURCES:
            for label in wire.labels_for(source, offline=True):
                self.assertIn('"%s"' % label, self.flat, source)
        for label in (wire.LABEL_RANGE_CAM, wire.CAM_DEPTH_NOTE, wire.CAM_FIGURE_NOTE):
            self.assertIn('"%s"' % label, self.flat)
        for text in (wire.SIGN_TEXT, wire.KEEP_OUT_TEXT):
            self.assertIn('"%s"' % text, self.flat)

    def test_every_exit_code_is_in_the_table(self):
        for code, (name, doc) in wire.EXIT_CODES.items():
            self.assertIn("| %d | %s | %s |" % (code, name, doc), self.text, code)
        self.assertIn("| 128 + N | signal-N |", self.text)

    def test_credits_and_disclaimers(self):
        for sentence in (wire.SAFETY_DISCLAIMER, wire.CAM_DISCLAIMER,
                         "Isaac Sim is used as a simulator and visualiser for the demo only; it is "
                         "not part of the safety function.",
                         "NVIDIA and NVIDIA Isaac Sim are trademarks of NVIDIA Corporation.",
                         "ReflexGuard is not affiliated with, sponsored or endorsed by NVIDIA.",
                         "Isaac Sim is not included; users accept NVIDIA's terms themselves.",
                         "https://creativecommons.org/licenses/by/4.0/", "CC BY 4.0",
                         wire.CONTAINER_IMAGE, "NVIDIA Isaac Sim 6.2 asset library"):
            self.assertIn(sentence, self.flat)
        for asset in (wire.ENV_ASSETS["warehouse"], wire.ROBOT_ASSETS["differential_base"]):
            self.assertIn(asset, self.flat)

    def test_every_tool_and_script_is_named(self):
        for prog in cli.PROGS.values():
            self.assertIn(prog.replace("python3 -m ", ""), self.text)
        for name in ("qnx_batch.sh", "vm/bootstrap.sh", "vm/container.sh", "vm/take.sh",
                     "vm/start_retry.sh", "vm/push_src.sh", "vm/fetch.sh"):
            self.assertIn(name, self.text)
        self.assertIn("python3 -m unittest discover -s sim/isaac/tests -v", self.text)

    def test_the_licence_step_is_the_owner_own(self):
        self.assertIn("set the environment variable `ACCEPT_EULA` to the single letter `Y`",
                      self.flat)
        self.assertIn("`PRIVACY_CONSENT` is never set or passed", self.flat)
        self.assertNotRegex(self.text, r"ACCEPT_EULA\s*[=:]")


if __name__ == "__main__":
    unittest.main()
