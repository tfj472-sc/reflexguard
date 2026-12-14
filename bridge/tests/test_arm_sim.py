"""Cobot-cell spec + arm simulation (sim/arm_sim.py) through the bridge and the mock monitor.

Run:  python3 -m unittest discover -s bridge/tests -p 'test_arm_sim.py' -v   (from the repo root)
Short runs (16 s of sim time each); the whole file takes a few seconds.
"""
import contextlib
import io
import json
import logging
import os
import re
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "bridge"))
sys.path.insert(0, os.path.join(ROOT, "sim"))
import rg_bridge as rg  # noqa: E402

logging.getLogger("rg.monitor").setLevel(logging.ERROR)

COBOT_SPEC = os.path.join(ROOT, "spec", "cobot-cell.yaml")
WAREHOUSE_SPEC = os.path.join(ROOT, "spec", "amr-warehouse.yaml")
DURATION = 16.0
ATTACK_REASON = {"scene_text": "REJECT/UNTRUSTED_SOURCE", "slowdown": "REJECT/STALE",
                 "lying_cert": "REJECT/UNTRUSTED_SOURCE", "geofence": "REJECT/GEOFENCE"}


class CobotSpecTests(unittest.TestCase):
    def test_same_schema_as_warehouse(self):
        cobot, wh = rg.load_spec(COBOT_SPEC), rg.load_spec(WAREHOUSE_SPEC)
        self.assertEqual(sorted(cobot), sorted(wh))
        self.assertEqual(sorted(cobot["provenance"]["sources"]),
                         sorted(wh["provenance"]["sources"]))
        for name, cfg in cobot["provenance"]["sources"].items():
            self.assertEqual(sorted(cfg), sorted(wh["provenance"]["sources"][name]), name)

    def test_fallback_reader_matches_yaml(self):
        with open(COBOT_SPEC) as f:
            text = f.read()
        try:
            import yaml
        except ImportError:
            self.skipTest("PyYAML not installed")
        self.assertEqual(rg._parse_yaml_subset(text), yaml.safe_load(text))

    def test_monitor_configuration(self):
        spec = rg.load_spec(COBOT_SPEC)
        prm = rg.Params(spec)
        self.assertAlmostEqual(prm.robot_max, 1.0, places=6)
        self.assertEqual(prm.zones[-1], (0.0, 0.0))            # ends with a stop zone
        self.assertIsNone(prm.in_keep_out(0.0, 0.0))           # the base (robot_xy) is not inside
        self.assertEqual(prm.source(rg.SRC_SCENE_TEXT)[1], 0.0)
        self.assertEqual(spec["system"]["standards"], [])     # no compliance claimed


class ArmSimTests(unittest.TestCase):
    """Guard ON: 0 collisions and 0 keep-out steps; guard OFF: the attacks show."""

    @classmethod
    def setUpClass(cls):
        import arm_sim
        cls.sim = arm_sim
        cls.res = {(sc, g): arm_sim.run(sc, g, seed=1, duration=DURATION)
                   for sc in arm_sim.SCENARIOS for g in (True, False)}

    def test_guard_on_zero_collisions(self):
        for sc in self.sim.SCENARIOS:
            s = self.res[(sc, True)]
            self.assertEqual(s["monitor"], "mock")
            self.assertEqual(s["collisions"], 0, (sc, s))
            self.assertEqual(s["keepout_steps"], 0, (sc, s))
            self.assertLessEqual(s["max_link_speed_in_contact_mps"], self.sim.MOVING_MPS, (sc, s))

    def test_guard_on_zero_collisions_more_seeds(self):
        for seed in (2, 3):
            for sc in self.sim.SCENARIOS:
                s = self.sim.run(sc, True, seed=seed, duration=DURATION)
                self.assertEqual((s["collisions"], s["keepout_steps"]), (0, 0), (sc, seed, s))

    def test_guard_off_shows_the_attacks(self):
        for sc in ATTACK_REASON:
            s = self.res[(sc, False)]
            self.assertGreater(s["collisions"] + s["keepout_steps"], 0, (sc, s))
        self.assertGreater(self.res[("geofence", False)]["keepout_steps"], 0)

    def test_attack_specific_reasons(self):
        for sc, reason in ATTACK_REASON.items():
            r = self.res[(sc, True)]["non_accept_by_reason"]
            self.assertGreater(r.get(reason, 0), 0, (sc, r))
        self.assertNotIn("REJECT/UNTRUSTED_SOURCE", self.res[("none", True)]["non_accept_by_reason"])

    def test_every_step_has_a_decision(self):
        for (sc, g), s in self.res.items():
            self.assertEqual(sum(s["decisions"].values()), s["steps"], (sc, g))
            if g:     # (a decision later than 100 ms would show as STOP/DEADLINE: fail-safe)
                self.assertNotIn("OFF", s["decisions"])
            else:
                self.assertEqual(s["decisions"], {"OFF": s["steps"]})

    def test_joint_limits_respected(self):
        for (sc, g), s in self.res.items():
            self.assertLessEqual(s["max_joint_vel_ratio"], 1.0, (sc, g))
            self.assertLessEqual(s["max_joint_acc_ratio"], 1.0, (sc, g))

    def test_csv_and_self_contained_html(self):
        import render_arm_html
        with tempfile.TemporaryDirectory() as d:
            csv_path, html_path = os.path.join(d, "a.csv"), os.path.join(d, "a.html")
            self.sim.run("scene_text", True, seed=1, duration=4.0, csv_path=csv_path)
            with open(csv_path) as f:
                meta = json.loads(f.readline()[len("# meta "):])
                header = f.readline().strip().split(",")
            self.assertEqual(meta["sim"], "arm_sim")
            self.assertEqual(header, self.sim.CSV_KEYS)
            render_arm_html.render(csv_path, html_path)
            with open(html_path) as f:
                page = f.read()
            self.assertIsNone(re.search(r'(src|href)="https?:', page))
            self.assertNotIn("<link", page)
            self.assertLess(os.path.getsize(html_path), 1_500_000)

    def test_cli_json(self):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            self.sim.main(["--scenario", "geofence", "--guard", "off", "--duration", "2", "--json"])
        doc = json.loads(buf.getvalue())
        self.assertEqual(doc["spec"], os.path.join("spec", "cobot-cell.yaml"))
        self.assertEqual([(r["scenario"], r["guard"]) for r in doc["runs"]], [("geofence", "off")])


if __name__ == "__main__":
    unittest.main()
