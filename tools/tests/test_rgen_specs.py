"""Safety-as-Code generality: tools/rgen.py is not tied to the warehouse spec.

For each example spec (the list `make spec-check-all` runs) and for synthetic specs at
the schema limits (2 and 8 zones, 0 and 8 keep-out boxes, a box over the harness robot
position, slots that leave a CLAMP reason unreachable, an 'unknown' slot with a trust
level but speed 0, limits that differ by about one binary32 step, values with 17
significant digits):
  * generation is deterministic,
  * the vectors cover every decision/reason class the spec makes reachable, and the
    others are listed as skipped,
  * the Python reference monitor (bridge/rg_bridge.reference_decide, via
    tools/check_vectors.py --python) agrees on 100 % of the vectors,
  * the C monitor (vectors_cli built against the generated header) agrees too, when a
    C compiler is available.
Invalid specs must be refused with a SpecError that names the problem.

Run:  python3 -m unittest discover -s tools/tests -v      (from the repo root)
"""
import copy
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import rgen  # noqa: E402
import yaml  # noqa: E402  (rgen needs PyYAML anyway)

CHECK = os.path.join(ROOT, "tools", "check_vectors.py")
FILES = ["rg_config.h", "rg_protocol.h", "bridge_contract.json",
         "test_vectors.json", "evidence.md", "cost_report.md"]
# Example specs, as in the Makefile's spec-check-all: name -> classes the spec makes impossible.
# cobot-cell: set() is what its generated vectors show (gen-specs/cobot-cell/test_vectors.json:
# 109 vectors cover all 12 classes, skipped_classes is empty).
EXAMPLES = {"amr-warehouse": set(), "hospital-amr": set(), "cobot-cell": set()}
CC = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")


def read(path, mode="r"):
    with open(path, mode) as fh:
        return fh.read()


def spec_path(name):
    return os.path.join(ROOT, "spec", name + ".yaml")


def load_dict(name):
    with open(spec_path(name)) as fh:
        return yaml.safe_load(fh)


def classes(doc):
    return {"%s/%s" % (v["expected"]["decision"], v["expected"]["reason"]) for v in doc["vectors"]}


def check_tool(args):
    r = subprocess.run([sys.executable, CHECK] + args, capture_output=True, text=True)
    return r.returncode, r.stdout + r.stderr


class GenCase:
    """Generate one spec into a temp dir, and check it against both monitors."""

    def __init__(self, tc, tmp, tag, path):
        self.tc, self.tag, self.path = tc, tag, path
        self.out = os.path.join(tmp, tag)
        rgen.generate(path, self.out)
        self.doc = json.loads(read(os.path.join(self.out, "test_vectors.json")))

    def assert_classes(self, skipped):
        k = classes(self.doc)
        listed = {e["class"] for e in self.doc.get("skipped_classes", [])}
        self.tc.assertEqual(listed, set(skipped), self.tag)
        self.tc.assertEqual(k, set(rgen.CLASSES) - set(skipped), self.tag)
        if skipped:
            ev = read(os.path.join(self.out, "evidence.md"))
            for cl in skipped:
                self.tc.assertIn(cl, ev, self.tag)

    def assert_python(self):
        rc, out = check_tool(["--vectors", os.path.join(self.out, "test_vectors.json"),
                              "--python", self.path])
        n = self.doc["count"]
        self.tc.assertIn("PYVECTORS %d/%d match" % (n, n), out, self.tag + "\n" + out)
        self.tc.assertEqual(rc, 0, out)

    def assert_c(self):
        if not CC:
            return
        exe = os.path.join(self.out, "vectors_cli")
        src = [os.path.join(ROOT, "qnx", "src", f) for f in ("rg_monitor.c", "rg_spec_adapter.c")]
        r = subprocess.run([CC, "-std=c99", "-O2", "-DRG_USE_SPEC", "-I", self.out] + src
                           + [os.path.join(ROOT, "qnx", "tests", "vectors_cli.c"), "-o", exe, "-lm"],
                           capture_output=True, text=True)
        self.tc.assertEqual(r.returncode, 0, r.stderr)
        rc, out = check_tool(["--vectors", os.path.join(self.out, "test_vectors.json"), exe])
        n = self.doc["count"]
        self.tc.assertIn("VECTORS %d/%d match" % (n, n), out, self.tag + "\n" + out)
        self.tc.assertEqual(rc, 0, out)


class ExampleSpecsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix="rgen_specs_")

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_examples(self):
        for name, skipped in EXAMPLES.items():
            with self.subTest(spec=name):
                a = GenCase(self, self.tmp, name + "_a", spec_path(name))
                b = GenCase(self, self.tmp, name + "_b", spec_path(name))
                for f in FILES:
                    self.assertEqual(read(os.path.join(a.out, f), "rb"),
                                     read(os.path.join(b.out, f), "rb"), name + " " + f)
                a.assert_classes(skipped)
                a.assert_python()
                a.assert_c()

    def test_hospital_is_a_different_domain(self):
        h = rgen.load_spec(spec_path("hospital-amr"))
        w = rgen.load_spec(spec_path("amr-warehouse"))
        self.assertNotEqual(len(h.zones), len(w.zones))
        self.assertLessEqual(len(h.zones), rgen.MAX_ZONES)
        self.assertEqual(h.zones[-1], (0.0, 0.0))
        self.assertGreaterEqual(len(h.boxes), 2)
        self.assertLess(h.robot_max, w.robot_max)
        self.assertEqual([n for n, _, _ in h.sources], rgen.SOURCES)

    def test_cobot_is_a_different_domain(self):
        # robot-arm cell: TCP speed against the distance from a hand to the nearest arm link,
        # on a table with a clamp fixture, not an AMR in a warehouse aisle
        c = rgen.load_spec(spec_path("cobot-cell"))
        w = rgen.load_spec(spec_path("amr-warehouse"))
        self.assertNotEqual(c.zones, w.zones)
        self.assertEqual(c.zones[-1], (0.0, 0.0))
        # full speed from 0.70 m (hand to arm link) instead of 2.5 m (person to AMR)
        self.assertLess(c.zones[0][0], w.zones[0][0] / 2)
        self.assertLess(c.zones[0][1], w.zones[0][1])
        self.assertLess(c.robot_max, w.robot_max)
        self.assertLess(c.robot_max_yaw, w.robot_max_yaw)
        self.assertNotEqual([v for _, _, v in c.sources], [v for _, _, v in w.sources])
        self.assertNotEqual((c.a_max, c.mech_ms, c.margin), (w.a_max, w.mech_ms, w.margin))
        self.assertNotEqual(c.boxes, w.boxes)
        self.assertGreaterEqual(len(c.boxes), 1)
        self.assertEqual([n for n, _, _ in c.sources], rgen.SOURCES)

    def test_labels_only_when_present(self):
        out = os.path.join(self.tmp, "labels")
        rgen.generate(spec_path("hospital-amr"), out)
        bc = json.loads(read(os.path.join(out, "bridge_contract.json")))
        labels = {s["name"]: s.get("label") for s in bc["limits"]["sources"]}
        self.assertEqual(labels["operator_console"], "nurse station console")
        self.assertIsNone(labels["unknown"])
        self.assertIn("operator_console (nurse station console)=high",
                      read(os.path.join(out, "evidence.md")))
        out_w = os.path.join(self.tmp, "labels_w")
        rgen.generate(spec_path("amr-warehouse"), out_w)
        self.assertNotIn('"label"', read(os.path.join(out_w, "bridge_contract.json")))


def zones(*pairs):
    return [{"min_distance_m": d, "max_speed_mps": v} for d, v in pairs]


def box(name, x0, x1, y0, y1):
    return {"name": name, "x_min": x0, "x_max": x1, "y_min": y0, "y_max": y1}


def synthetic():
    """(tag, spec dict, classes it makes impossible)."""
    out = []
    s = load_dict("hospital-amr")                      # 2 zones, empty keep-out list
    s["separation"]["zones"] = zones((1.5, 0.8), (0.0, 0.0))
    s["provenance"]["sources"]["fleet_planner"]["max_speed_mps"] = 0.5
    s["geofence"] = {"keep_out": []}
    # robot max 1.0 > the only moving zone's 0.8: the robot max never binds
    out.append(("two_zones_no_keepout", s, {"REJECT/GEOFENCE"}))   # CLAMP/ROBOT_MAX: reached by the yaw cap (F1)
    s = load_dict("amr-warehouse")                     # 8 zones, 8 boxes, one over (1,5) and (5,5)
    s["separation"]["zones"] = zones((6.0, 1.5), (5.0, 1.3), (4.0, 1.1), (3.0, 0.9), (2.0, 0.7),
                                     (1.2, 0.5), (0.6, 0.25), (0.0, 0.0))
    s["geofence"]["keep_out"] = [box("hall", 0.0, 6.0, 4.0, 6.0)] + [
        box("bay-%d" % i, 10.0 + 3 * i, 11.0 + 3 * i, 0.0, 2.0) for i in range(7)]
    out.append(("eight_zones_eight_boxes_robot_moved", s, set()))
    s = load_dict("amr-warehouse")                     # planner untrusted, slow operator
    s["provenance"]["sources"]["operator_console"]["max_speed_mps"] = 0.5
    s["provenance"]["sources"]["fleet_planner"] = {"trust": "none", "max_speed_mps": 0.0}
    out.append(("slow_operator_untrusted_planner", s, set()))   # CLAMP/ROBOT_MAX: reached by the yaw cap (F1)
    s = load_dict("amr-warehouse")                     # trusted slot with speed 0, fast robot
    s["provenance"]["sources"]["fleet_planner"]["max_speed_mps"] = 0.0
    s["system"]["robot_max_speed_mps"] = 3.0
    out.append(("planner_speed_zero_robot_faster_than_zones", s,
                {"CLAMP/SOURCE_LIMIT"}))   # CLAMP/ROBOT_MAX: reached by the yaw cap (F1)
    s = load_dict("amr-warehouse")                     # only slot 2 may move: needs witness vectors
    src = s["provenance"]["sources"]
    src["operator_console"] = {"trust": "none", "max_speed_mps": 0.0}
    src["fleet_planner"] = {"trust": "none", "max_speed_mps": 0.0}
    src["scene_text"] = {"trust": "low", "max_speed_mps": 0.8}
    out.append(("only_slot_2_trusted", s, set()))   # CLAMP/ROBOT_MAX: reached by the yaw cap (F1)
    s = load_dict("amr-warehouse")                     # 'unknown' (also ids >= 4) with trust but speed 0
    s["provenance"]["sources"]["unknown"] = {"trust": "low", "max_speed_mps": 0.0}
    out.append(("unknown_trust_low_speed_zero", s, set()))
    s = load_dict("amr-warehouse")                     # limits about one binary32 step apart
    s["provenance"]["sources"]["fleet_planner"]["max_speed_mps"] = 0.5000001   # zone 1.2 m: 0.5
    s["certificate"]["cross_check_margin_m"] = 1e-7
    out.append(("near_ties_binary32", s, set()))
    s = load_dict("amr-warehouse")                     # 17 significant digits: '%.9g' of the double
    s["separation"]["zones"][1]["max_speed_mps"] = 0.6410303414156786   # is nearer the next float
    s["geofence"]["keep_out"][0]["x_max"] = 18.633585940373607
    out.append(("full_precision_values", s, set()))
    s = load_dict("hospital-amr")                      # speed limits at the accepted bounds
    s["system"]["robot_max_speed_mps"] = rgen.SPEED_MAX
    s["separation"]["zones"][0]["max_speed_mps"] = rgen.SPEED_MAX
    s["separation"]["zones"][3]["max_speed_mps"] = 1.1e-6           # just above SPEED_EPS
    s["provenance"]["sources"]["operator_console"]["max_speed_mps"] = rgen.SPEED_MAX
    s["provenance"]["sources"]["fleet_planner"]["max_speed_mps"] = 1.1e-6
    out.append(("speed_limits_at_the_bounds", s, set()))
    return out


class SyntheticSpecsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix="rgen_synth_")

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_synthetic_specs(self):
        for tag, s, skipped in synthetic():
            with self.subTest(spec=tag):
                p = os.path.join(self.tmp, tag + ".yaml")
                with open(p, "w") as fh:
                    yaml.safe_dump(s, fh, sort_keys=False)
                g = GenCase(self, self.tmp, tag, p)
                g.assert_classes(skipped)
                g.assert_python()
                g.assert_c()

    def test_witness_vectors_fill_gaps(self):
        tag, s, _ = synthetic()[4]
        p = os.path.join(self.tmp, "witness.yaml")
        with open(p, "w") as fh:
            yaml.safe_dump(s, fh, sort_keys=False)
        vs = rgen.build_vectors(rgen.load_spec(p))
        added = {"%s/%s" % (v["expected"]["decision"], v["expected"]["reason"])
                 for v in vs if v["name"].startswith("coverage:")}
        self.assertEqual(added, {"CLAMP/ZONE_LIMIT", "CLAMP/SOURCE_LIMIT"})

    def test_harness_robot_moved_out_of_keepout(self):
        tag, s, _ = synthetic()[1]
        p = os.path.join(self.tmp, "robot.yaml")
        with open(p, "w") as fh:
            yaml.safe_dump(s, fh, sort_keys=False)
        c = rgen.load_spec(p)
        self.assertIsNotNone(c.in_box(*rgen.HARNESS_ROBOT_XY))
        self.assertIsNone(c.in_box(*c.harness_robot_xy))
        self.assertIsNone(c.in_box(*c.default_target_xy))
        rgen.generate(p, os.path.join(self.tmp, "robot_out"))
        doc = json.loads(read(os.path.join(self.tmp, "robot_out", "test_vectors.json")))
        self.assertEqual(doc["harness_robot_xy"], list(c.harness_robot_xy))

    def vectors_of(self, index):
        tag, s, _ = synthetic()[index]
        p = os.path.join(self.tmp, "v_%s.yaml" % tag)
        with open(p, "w") as fh:
            yaml.safe_dump(s, fh, sort_keys=False)
        return {v["name"]: "%s/%s" % (v["expected"]["decision"], v["expected"]["reason"])
                for v in rgen.build_vectors(rgen.load_spec(p))}

    def test_out_of_range_ids_use_the_unknown_slot(self):
        # as rg_decide(): ids >= 4 take slot 3, here trust low but speed 0, so still untrusted
        got = self.vectors_of(5)
        for sid in (4, 7, 255):
            self.assertEqual(got["out-of-range source id %d" % sid], "REJECT/UNTRUSTED_SOURCE")
        self.assertEqual(got["out-of-range source zero command"], "ACCEPT/OK")

    def test_reference_model_compares_in_binary32_like_rg_decide(self):
        # planner limit 0.5000001 is one binary32 step above the 0.5 m/s zone: rg_decide()
        # clamps 0.50000006 m/s; a 1e-6 tolerance in the model expected ACCEPT here (and
        # REJECT for the in-margin certificate with a 1e-7 m margin, compared in double)
        got = self.vectors_of(6)
        self.assertEqual(got["fleet_planner limit and zone limit, zone is tighter"], "CLAMP/ZONE_LIMIT")
        self.assertEqual(got["certificate within cross-check margin accepted"], "ACCEPT/OK")

    def test_float_literals_read_back_as_binary32(self):
        # '%.9g' of the double 0.6410303414156786 is 0.641030341, nearer to the float below
        # f32(x); rg_config.h must hold the literal the C compiler reads back as f32(x)
        self.assertEqual(rgen.cf(0.6410303414156786), "0.641030371f")
        self.assertEqual(rgen.cf(18.633585940373607), "18.6335869f")
        for x in (0.6410303414156786, 18.633585940373607, 0.5000001, 1e-7, 0.1, 1.5, 0.0315, 2.0):
            self.assertEqual(rgen.f32(float(rgen.cf(x)[:-1])), rgen.f32(x), x)
        self.assertEqual(rgen.cf(1.5), "1.5f")                      # short form kept when exact


class InvalidSpecsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix="rgen_bad_")

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def refused(self, mutate, pattern):
        s = load_dict("hospital-amr")
        mutate(s)
        p = os.path.join(self.tmp, "bad.yaml")
        with open(p, "w") as fh:
            yaml.safe_dump(s, fh, sort_keys=False)
        with self.assertRaisesRegex(rgen.SpecError, pattern):
            rgen.load_spec(p)
        return p

    def test_zones_not_ending_at_zero(self):
        self.refused(lambda s: s["separation"]["zones"].pop(),
                     re.escape("must end with min_distance_m: 0.0"))

    def test_last_zone_not_a_stop_zone(self):
        def m(s):
            s["separation"]["zones"][-1]["max_speed_mps"] = 0.1
        self.refused(m, "must end with a stop zone")

    def test_speed_increasing_towards_person(self):
        def m(s):
            s["separation"]["zones"][2]["max_speed_mps"] = 0.9   # 0.8 m zone faster than 1.2 m zone
        self.refused(m, "must not increase as distance decreases")

    def test_duplicate_distance(self):
        def m(s):
            s["separation"]["zones"][1]["min_distance_m"] = s["separation"]["zones"][0]["min_distance_m"]
        self.refused(m, "duplicate zone min_distance_m 2")

    def test_too_many_zones(self):
        def m(s):
            s["separation"]["zones"] = zones(*[(float(9 - i), 0.1 * (9 - i)) for i in range(9)]
                                             + [(0.0, 0.0)])
        self.refused(m, re.escape("2..8 zones"))

    def test_unknown_source_slot(self):
        def m(s):
            src = s["provenance"]["sources"]
            src["nurse_station"] = src.pop("operator_console")
        self.refused(m, re.escape("unknown: ['nurse_station'], missing: ['operator_console']"))

    def test_keepout_inverted(self):
        def m(s):
            s["geofence"]["keep_out"][0]["x_min"] = 40.0     # x_max is 38
        self.refused(m, "geofence box mri-suite inverted: x_min 40 > x_max 38")

    def test_too_many_keepouts(self):
        def m(s):
            s["geofence"]["keep_out"] = [box("b%d" % i, 50.0 + i, 50.5 + i, 0.0, 1.0) for i in range(9)]
        self.refused(m, re.escape("0..8 boxes"))

    def test_fractional_max_age(self):
        def m(s):
            s["timing"]["proposal_max_age_ms"] = 120.5
        self.refused(m, "whole number of ms")

    def test_label_with_quote(self):
        def m(s):
            s["provenance"]["sources"]["fleet_planner"]["label"] = 'say "go"'
        self.refused(m, "fleet_planner.label")

    def test_trusted_unknown_slot(self):
        # rg_decide() maps every source id >= 4 to 'unknown'; trusting it lets them move the robot
        def m(s):
            s["provenance"]["sources"]["unknown"] = {"trust": "low", "max_speed_mps": 0.5}
        self.refused(m, re.escape("provenance.sources.unknown must have trust none or max_speed_mps 0"))

    def test_geofence_keep_out_required(self):
        # bridge/rg_bridge.py Params() reads spec["geofence"]["keep_out"] directly
        def no_section(s):
            del s["geofence"]
        def null_list(s):
            s["geofence"]["keep_out"] = None
        for mutate in (no_section, null_list):
            with self.subTest(mutate.__name__):
                self.refused(mutate, re.escape("geofence.keep_out must be a list of 0..8 boxes; "
                                               "write 'geofence: {keep_out: []}' for none"))

    def test_keepout_box_not_a_mapping(self):
        def m(s):
            s["geofence"]["keep_out"][0] = [30.0, 38.0, 0.0, 8.0]
        self.refused(m, "every box must be a mapping")

    def test_speed_limits_zero_or_in_range(self):
        # 0 < limit <= SPEED_EPS (checked in binary32) and limit > SPEED_MAX are refused
        def zone(i, v):
            return lambda s: s["separation"]["zones"][i].update(max_speed_mps=v)

        def slot(n, v):
            return lambda s: s["provenance"]["sources"][n].update(max_speed_mps=v)

        def robot(v):
            return lambda s: s["system"].update(robot_max_speed_mps=v)
        for mutate, pattern in (
                (zone(3, 1e-7), "max_speed_mps 1e-07 at >= 0.5 m must be 0 (a stop zone) or in (1e-06, 30]"),
                (zone(3, 1e-6), "max_speed_mps 1e-06 at >= 0.5 m must be 0"),   # binary32 1e-6 < 1e-6
                (zone(0, 31.0), "max_speed_mps 31 at >= 2 m must be 0"),
                (slot("fleet_planner", 5e-7), "fleet_planner.max_speed_mps 5e-07 must be 0"),
                (slot("operator_console", 1e39), "operator_console.max_speed_mps 1e+39 must be 0"),
                (robot(5e-7), "robot max speed must be in (1e-06, 30] m/s"),
                (robot(1e20), "robot max speed must be in (1e-06, 30] m/s")):
            with self.subTest(pattern):
                self.refused(mutate, re.escape(pattern))

    def test_numbers_out_of_range(self):
        # values that become rg_config.h literals ("nan.0f" does not compile) or binary32 floats
        def put(path, value):
            def m(s):
                d = s
                for k in path[:-1]:
                    d = d[k]
                d[path[-1]] = value
            return m
        for path, value, pattern in (
                (("timing", "control_period_us"), 0, "timing.control_period_us must be a whole number in 1..4294967295"),
                (("timing", "watchdog_timeout_ms"), -5, "timing.watchdog_timeout_ms must be a whole number"),
                (("certificate", "cross_check_margin_m"), -0.1, "certificate.cross_check_margin_m must be a finite number >= 0"),
                (("stop", "max_decel_mps2"), float("nan"), "stop.max_decel_mps2 must be a finite number >= 0"),
                (("stop", "mechanical_latency_ms"), float("inf"), "stop.mechanical_latency_ms must be a finite number >= 0"),
                (("separation", "intrusion_margin_m"), -0.3, "separation.intrusion_margin_m must be a finite number >= 0"),
                (("separation", "zones", 0, "min_distance_m"), 1e39, "separation.zones values must be finite numbers within the binary32"),
                (("geofence", "keep_out", 0, "x_max"), 1e39, "geofence box mri-suite: x_max must be a finite number within the binary32"),
                (("timing", "proposal_max_age_ms"), "fast", "could not convert string to float: 'fast'")):
            with self.subTest(pattern):
                self.refused(put(path, value), re.escape(pattern))

    def test_keepout_too_large_for_binary32(self):
        # the box covers the harness points (1, 5) and (5, 5); x_max + 1 m = 30000001 rounds
        # back onto x_max in binary32, so no vector point outside every box exists
        def m(s):
            s["geofence"]["keep_out"] = [box("huge", -5.0, 3.0e7, 0.0, 10.0)]
        self.refused(m, "rounds into box huge in binary32")

    def test_cli_exit_code(self):
        p = self.refused(lambda s: s["separation"]["zones"].pop(), "min_distance_m")
        r = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "rgen.py"), p, "-o",
                            os.path.join(self.tmp, "never")], capture_output=True, text=True)
        self.assertEqual(r.returncode, 2)
        self.assertIn("rgen: spec error:", r.stderr)
        self.assertFalse(os.path.exists(os.path.join(self.tmp, "never")))


if __name__ == "__main__":
    unittest.main()
