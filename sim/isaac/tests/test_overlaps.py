"""Tests of rgisaac/overlaps.py and rg_isaac_overlaps.py, the scan for people inside racks (build
group P).

Run from the tree root:  python3 -m unittest discover -s sim/isaac/tests -p test_overlaps.py -v

What is shown, on synthetic logs whose answers follow from the geometry (a body of radius 0.2 m,
rack 0 the footprint x 2..5, y 3..4, people moving in straight lines between samples):
  - a person entering a rack: start and end at the crossings between two samples, the peak from
    the signed distance (the radius plus the centre's depth), the time above the threshold, the
    centre inside;
  - a graze below the threshold: an episode with no time above it and no window; a lower
    --threshold gives the exact time above it, through the rounded corners of the grown rack;
  - a pass by a corner between two samples: an episode no sample shows, peaking at the closest
    approach;
  - two racks and two people: one episode per person and rack, the windows their union;
  - a log without shelves in its meta (or null): amr_sim.SHELVES; malformed shelves refused;
    shelves that differ from amr_sim's are noted;
  - a state100 log of the same path: the same episodes as the run CSV; a mirror's state50.jsonl:
    one report per run;
  - the home directory is shown as ~ in the table, the JSON, every note and every usage error
    (argparse's own included), and nothing else is rewritten;
  - main(): exit 0, 1 with --fail-above (the report still printed), 2 for usage, 9 for a log that
    cannot be read (nothing printed); the library's threshold default is the command line's; the
    entry script runs from another directory.
"""
import contextlib
import csv
import inspect
import io
import json
import math
import os
import unittest
from unittest import mock

import support

import amr_sim  # noqa: E402
from rgisaac import cli, overlaps, wire  # noqa: E402

R = wire.PERSON_RADIUS_M
RACKS = [[2, 3, 5, 4], [2, 6, 5, 7], [7, 4.2, 10, 5.2], [7, 7, 10, 8]]   # amr_sim's, as in a meta
REST = ((11.0, 9.5), (1.0, 9.5))       # resting people, far from every rack
EPS = 1e-6


# ------------------------------------------------------------------------------ paths
def entering(t):
    """p0 walks into rack 0 from the south at x 3.5 and back: y 2.0 + 0.3 t up to 3.2 at t = 4,
    then down again. overlap = y - 2.8: an episode from t = 8/3 to 16/3, peak 0.4 at t = 4 (the
    centre 0.2 m inside), above 0.05 m from 2.8333 to 5.1667."""
    y = 2.0 + 0.3 * t if t <= 4.0 else 3.2 - 0.3 * (t - 4.0)
    return [(3.5, y), REST[0], REST[1]]


def grazing(t):
    """p0 walks east along y 2.83, 0.17 m south of rack 0, from x 1 at 0.5 m/s: an overlap of
    0.03 m along the face, 0 at |dx| = sqrt(0.2^2 - 0.17^2) past the corners."""
    return [(1.0 + 0.5 * t, 2.83), REST[0], REST[1]]


def two_racks(t):
    """p0 walks north at x 3.5 from y 2 at 0.5 m/s, through rack 0 (y 3..4) and rack 1 (y 6..7);
    p1 walks east at y 4.7 from x 6 at 1 m/s through rack 2 (x 7..10, y 4.2..5.2) and rests at
    x 11 from t = 5."""
    return [(3.5, 2.0 + 0.5 * t), (min(6.0 + t, 11.0), 4.7), REST[1]]


# ------------------------------------------------------------------------------ logs
def run_csv_row(t, people):
    """One gate CSV row (wire.RUN_CSV_COLUMNS) at t with the people at `people`."""
    v = dict.fromkeys(wire.RUN_CSV_COLUMNS, 0)
    v.update({"t": round(t, 3), "x": 1.0, "y": 1.0, "nearest_m": 3.0, "range_m": 3.0,
              "source": "fleet_planner", "goal_x": 6, "goal_y": 1.5, "decision": "ACCEPT",
              "reason": "OK", "gate_state": 1})
    for i, (x, y) in enumerate(people):
        v["p%d_x" % i], v["p%d_y" % i] = round(x, 6), round(y, 6)
    return [v[c] for c in wire.RUN_CSV_COLUMNS]


def write_run_csv(path, path_fn, times, **meta):
    """A runner-style run.csv: meta {"scenario": "none", "shelves": RACKS} updated by `meta` (a
    value None removes the key), one row per t of `times`."""
    m = {"scenario": "none", "shelves": RACKS}
    m.update(meta)
    m = {k: v for k, v in m.items() if v is not None}
    with open(path, "w", newline="") as f:
        f.write(wire.CSV_META_PREFIX + json.dumps(m) + "\n")
        w = csv.writer(f, lineterminator="\n")
        w.writerow(wire.RUN_CSV_COLUMNS)
        for t in times:
            w.writerow(run_csv_row(t, path_fn(t)))
    return path


def write_state100(path, path_fn, n_ticks, scenario="none"):
    """A runner-style state100.csv (its meta has no shelves): tick k at t_sim (k + 1) * 0.01."""
    meta = {"v": 1, "columns": dict(wire.STATE100_UNITS), "scenario": scenario, "seed": 1,
            "duration": n_ticks * wire.TICK_S, "dt": wire.TICK_S, "batch": 1, "batch_id": "t",
            "take": 1, "world": "2d", "plant_model": "legacy", "robot": "primitive",
            "source_commit": "unknown"}
    with open(path, "w", newline="") as f:
        f.write(wire.CSV_META_PREFIX + json.dumps(meta) + "\n")
        w = csv.writer(f, lineterminator="\n")
        w.writerow(wire.STATE100_COLUMNS)
        for k in range(n_ticks):
            t = round((k + 1) * wire.TICK_S, 2)
            v = dict.fromkeys(wire.STATE100_COLUMNS, 0)
            v.update({"k": k, "t_sim": t, "x": 1.0, "y": 1.0, "why": "PASS", "gate_state": 1,
                      "decision": "ACCEPT", "reason": "OK", "range_m": 3.0, "nearest_m": 3.0,
                      "goal_x": 6, "goal_y": 1.5, "frame": -1})
            for i, (x, y) in enumerate(path_fn(t)):
                v["p%d_x" % i], v["p%d_y" % i] = round(x, 6), round(y, 6)
            w.writerow([v[c] for c in wire.STATE100_COLUMNS])
    return path


def rgs1_line(run, j, people):
    rec = wire.rgs1_record(run=run, seq=j + 1, k=j // wire.SUBSTEPS_PER_STEP, j=j, x=1.0, y=1.0,
                           th=0.0, v_robot=0.0, vx=0.0, wz=0.0, why="PASS", applied=True, gate=1,
                           out=0, latch=0, fresh=2, dec="ACCEPT", reason="OK", range_m=3.0,
                           nearest=3.0, people=people, goal=(6, 1.5), attack=False,
                           collision=False, keepout=False, scenario="none")
    return wire.rgs1_encode(rec)


def steps(t1, dt=wire.STEP_S):
    return [k * dt for k in range(int(round(t1 / dt)) + 1)]


def run_main(argv, env=None):
    """(exit code, stdout, stderr) of overlaps.main(argv), with os.environ updated by env."""
    out, err = io.StringIO(), io.StringIO()
    with mock.patch.dict(os.environ, env or {}), contextlib.redirect_stdout(out), \
            contextlib.redirect_stderr(err):
        rc = overlaps.main(argv)
    return rc, out.getvalue(), err.getvalue()


class Case(unittest.TestCase):
    def setUp(self):
        tmp = support.temp_dir()
        self.dir = tmp.__enter__()
        self.addCleanup(tmp.__exit__, None, None, None)

    def at(self, name):
        return os.path.join(self.dir, name)

    def one(self, path, **kw):
        reports = overlaps.scan_log(path, **kw)
        self.assertEqual(len(reports), 1)
        return reports[0]

    def assertEpisode(self, e, person, rack, start, end, peak, above, inside, peak_t=None):
        self.assertEqual((e["person"], e["rack"]), (person, rack))
        self.assertAlmostEqual(e["start_s"], start, delta=EPS)
        self.assertAlmostEqual(e["end_s"], end, delta=EPS)
        self.assertAlmostEqual(e["peak_m"], peak, delta=EPS)
        self.assertAlmostEqual(e["above_s"], above, delta=EPS)
        self.assertIs(e["centre_inside"], inside)
        self.assertAlmostEqual(e["centre_sd_m"], R - e["peak_m"], delta=1e-12)
        if peak_t is not None:
            self.assertAlmostEqual(e["peak_t_s"], peak_t, delta=EPS)


# =============================================================================== geometry
class GeometryTests(unittest.TestCase):
    def test_the_rack_distance_is_signed(self):
        rack = (2.0, 3.0, 5.0, 4.0)
        self.assertAlmostEqual(overlaps.rack_sd(3.5, 2.5, rack), 0.5)         # south of it
        self.assertAlmostEqual(overlaps.rack_sd(5.3, 4.4, rack), 0.5)         # by its NE corner
        self.assertEqual(overlaps.rack_sd(2.0, 3.5, rack), 0.0)               # on the outline
        self.assertAlmostEqual(overlaps.rack_sd(3.5, 3.2, rack), -0.2)        # inside, near y0
        self.assertAlmostEqual(overlaps.rack_sd(4.9, 3.5, rack), -0.1)        # inside, near x1
        self.assertAlmostEqual(overlaps.rack_sd(3.5, 3.5, rack), -0.5)        # the centre line
        # the overlap keeps growing past the radius once the centre is inside (the distance is
        # signed)
        self.assertAlmostEqual(overlaps.overlap_m(3.5, 3.49, rack), 0.69)
        self.assertAlmostEqual(overlaps.overlap_m(3.5, 2.9, rack, radius=0.2), 0.1)

    def test_rack_lists_are_checked(self):
        self.assertEqual(overlaps.check_racks([[2, 3, 5, 4]]), [(2.0, 3.0, 5.0, 4.0)])
        self.assertEqual(overlaps.check_racks([]), [])
        for bad in ([[2, 3, 5]], [[5, 3, 2, 4]], [[2, 4, 5, 4]], [[2, 3, 5, float("nan")]],
                    [[2, 3, True, 4]], [["2", 3, 5, 4]], {"a": 1}, "racks"):
            with self.assertRaises(ValueError, msg=bad):
                overlaps.check_racks(bad)
        self.assertEqual(overlaps.default_racks(),
                         [tuple(float(v) for v in s) for s in amr_sim.SHELVES])
        self.assertEqual(overlaps.racks_of({"shelves": [[0, 0, 1, 1]]}),
                         ([(0.0, 0.0, 1.0, 1.0)], "meta"))
        for meta in ({}, {"shelves": None}):
            self.assertEqual(overlaps.racks_of(meta), (overlaps.default_racks(), "amr_sim"))


# =============================================================================== episodes
class EpisodeTests(Case):
    def test_entering_a_rack(self):
        rep = self.one(write_run_csv(self.at("none_run.csv"), entering, steps(8.0)))
        self.assertEqual((rep["kind"], rep["run"], rep["scenario"]), ("run_csv", None, "none"))
        self.assertEqual((rep["t0_s"], rep["t1_s"], rep["racks_from"]), (0.0, 8.0, "meta"))
        self.assertEqual(rep["racks"], [[float(v) for v in r] for r in RACKS])
        self.assertEqual(len(rep["episodes"]), 1)
        # the crossings lie between the samples 2.6 and 2.7, and 5.3 and 5.4
        self.assertEpisode(rep["episodes"][0], "p0", 0, 8 / 3, 16 / 3, 0.4, 7 / 3, True,
                           peak_t=4.0)
        self.assertAlmostEqual(rep["episodes"][0]["centre_sd_m"], -0.2, delta=EPS)
        self.assertEqual(len(rep["windows"]), 1)
        self.assertAlmostEqual(rep["windows"][0][0], 2.85 / 0.3 - 2.0 / 0.3, delta=EPS)
        self.assertAlmostEqual(rep["windows"][0][1], 4.0 + 0.35 / 0.3, delta=EPS)
        self.assertAlmostEqual(rep["above_s"], 7 / 3, delta=EPS)
        self.assertAlmostEqual(rep["peak_m"], 0.4, delta=EPS)
        # the threshold moves only the time above it
        rep = self.one(self.at("none_run.csv"), threshold=0.25)
        self.assertEpisode(rep["episodes"][0], "p0", 0, 8 / 3, 16 / 3, 0.4, 2 * 0.15 / 0.3, True)
        rep = self.one(self.at("none_run.csv"), threshold=0.0)
        self.assertAlmostEqual(rep["episodes"][0]["above_s"], 8 / 3, delta=EPS)
        rep = self.one(self.at("none_run.csv"), threshold=0.5)
        self.assertEqual((rep["episodes"][0]["above_s"], rep["windows"], rep["above_s"]),
                         (0.0, [], 0))

    def test_a_graze_below_the_threshold(self):
        path = write_run_csv(self.at("none_run.csv"), grazing, steps(10.0))
        rep = self.one(path)
        corner = math.sqrt(R ** 2 - 0.17 ** 2)          # past the corner, |dx| where it touches
        self.assertEqual(len(rep["episodes"]), 1)
        self.assertEpisode(rep["episodes"][0], "p0", 0, (1.0 - corner) / 0.5,
                           (4.0 + corner) / 0.5, R - 0.17, 0.0, False)
        self.assertEqual((rep["windows"], rep["above_s"]), ([], 0))
        self.assertAlmostEqual(rep["episodes"][0]["centre_sd_m"], 0.17, delta=EPS)
        # a lower threshold: the time above it ends past the corners, on the rounded corners
        rep = self.one(path, threshold=0.02)
        inner = math.sqrt((R - 0.02) ** 2 - 0.17 ** 2)
        self.assertAlmostEqual(rep["episodes"][0]["above_s"], (3.0 + 2 * inner) / 0.5, delta=EPS)
        self.assertEqual(len(rep["windows"]), 1)
        self.assertAlmostEqual(rep["windows"][0][0], (1.0 - inner) / 0.5, delta=EPS)
        self.assertAlmostEqual(rep["windows"][0][1], (4.0 + inner) / 0.5, delta=EPS)

    def test_a_corner_passed_between_two_samples(self):
        """p0 crosses x + y = 9.2 past rack 0's NE corner (5, 4) between two samples 1 s apart:
        no sample overlaps, the path comes within 0.1 * sqrt(2) of the corner at t = 0.5."""
        pts = {0.0: (4.0, 5.2), 1.0: (6.2, 3.0), 2.0: (8.4, 0.8)}
        path = write_run_csv(self.at("none_run.csv"), lambda t: [pts[t], REST[0], REST[1]],
                             [0.0, 1.0, 2.0])
        for t, (x, y) in pts.items():
            for rack in RACKS:
                self.assertGreater(overlaps.rack_sd(x, y, rack), R)   # no sample shows it
        rep = self.one(path)
        speed = 2.2 * math.sqrt(2.0)                     # m per s along the line
        half = math.sqrt(R ** 2 - 0.02) / speed          # time from the closest approach to R
        self.assertEqual(len(rep["episodes"]), 1)
        above = 2 * math.sqrt((R - 0.05) ** 2 - 0.02) / speed
        self.assertEpisode(rep["episodes"][0], "p0", 0, 0.5 - half, 0.5 + half,
                           R - 0.1 * math.sqrt(2.0), above, False, peak_t=0.5)
        self.assertEqual(len(rep["windows"]), 1)
        self.assertAlmostEqual(rep["above_s"], above, delta=EPS)

    def test_two_racks_and_two_people(self):
        rep = self.one(write_run_csv(self.at("none_run.csv"), two_racks, steps(12.0)))
        eps = rep["episodes"]
        self.assertEqual([(e["person"], e["rack"]) for e in eps],
                         [("p1", 2), ("p0", 0), ("p0", 1)])            # sorted by start
        self.assertEpisode(eps[0], "p1", 2, 0.8, 4.2, 0.7, 4.15 - 0.85, True)
        self.assertTrue(1.5 - EPS <= eps[0]["peak_t_s"] <= 3.5 + EPS)  # a plateau 0.5 m deep
        self.assertEpisode(eps[1], "p0", 0, 1.6, 4.4, 0.7, 2.6, True, peak_t=3.0)
        self.assertEpisode(eps[2], "p0", 1, 7.6, 10.4, 0.7, 2.6, True, peak_t=9.0)
        # the windows: the union over every person and rack, in order
        self.assertEqual(len(rep["windows"]), 2)
        for got, want in zip(rep["windows"], [(0.85, 4.3), (7.7, 10.3)]):
            self.assertAlmostEqual(got[0], want[0], delta=EPS)
            self.assertAlmostEqual(got[1], want[1], delta=EPS)
        self.assertAlmostEqual(rep["above_s"], 3.45 + 2.6, delta=EPS)

    def test_nobody_near_a_rack(self):
        rep = self.one(write_run_csv(self.at("none_run.csv"), lambda t: [REST[0]] * 3,
                                     steps(1.0)))
        self.assertEqual((rep["episodes"], rep["windows"], rep["above_s"], rep["peak_m"]),
                         ([], [], 0, None))

    def test_a_single_sample(self):
        rep = self.one(write_run_csv(self.at("none_run.csv"), entering, [4.0]))
        self.assertEpisode(rep["episodes"][0], "p0", 0, 4.0, 4.0, 0.4, 0.0, True)
        self.assertEqual(rep["windows"], [(4.0, 4.0)])


# =============================================================================== log kinds
class LogKindTests(Case):
    def test_a_log_without_shelves_in_its_meta(self):
        for name, meta in (("none_run.csv", {"shelves": None}),
                           ("sim5_none.csv", {"shelves": None, "actuation": "gate"})):
            with self.subTest(name=name):
                rep = self.one(write_run_csv(self.at(name), entering, steps(8.0), **meta))
                self.assertEqual(rep["racks_from"], "amr_sim")
                self.assertEqual(rep["racks"], [list(r) for r in overlaps.default_racks()])
                self.assertEpisode(rep["episodes"][0], "p0", 0, 8 / 3, 16 / 3, 0.4, 7 / 3, True)
        with open(self.at("none_run.csv")) as f:
            text = f.read()
        with open(self.at("null_run.csv"), "w") as f:            # "shelves": null
            f.write(text.replace('{"scenario": "none"', '{"shelves": null, "scenario": "none"', 1))
        self.assertEqual(self.one(self.at("null_run.csv"))["racks_from"], "amr_sim")

    def test_malformed_or_other_shelves(self):
        path = write_run_csv(self.at("none_run.csv"), entering, steps(8.0),
                             shelves=[[2, 3, 5]])
        with self.assertRaisesRegex(ValueError, r"shelves\[0\]"):
            overlaps.scan_log(path)
        rc, out, err = run_main([path])
        self.assertEqual((rc, out), (wire.EXIT_SETUP, ""))
        self.assertIn("shelves[0]", err)
        # shelves that differ from amr_sim's are used, with a note
        path = write_run_csv(self.at("moved_run.csv"), entering, steps(8.0),
                             shelves=[[2, 3.1, 5, 4]])
        rc, out, err = run_main([path])
        self.assertEqual(rc, wire.EXIT_OK)
        self.assertIn("differ from amr_sim.SHELVES", err)
        self.assertIn("1 rack from the log's meta", out)

    def test_a_state100_log_gives_the_run_csvs_episodes(self):
        run = self.one(write_run_csv(self.at("none_run.csv"), entering, steps(8.0)))
        st = self.one(write_state100(self.at("none_state100.csv"), entering, 800))
        self.assertEqual((st["kind"], st["racks_from"]), ("state100", "amr_sim"))
        self.assertAlmostEqual(st["t0_s"], 0.01)
        self.assertEqual(len(st["episodes"]), 1)
        for key in ("start_s", "end_s", "peak_m", "peak_t_s", "above_s", "centre_sd_m"):
            self.assertAlmostEqual(st["episodes"][0][key], run["episodes"][0][key], delta=EPS,
                                   msg=key)
        st2 = self.one(write_state100(self.at("two_state100.csv"), two_racks, 1200))
        self.assertEqual([(e["person"], e["rack"]) for e in st2["episodes"]],
                         [("p1", 2), ("p0", 0), ("p0", 1)])

    def test_a_state50_log_gives_one_report_per_run(self):
        path = self.at("state50.jsonl")
        with open(path, "wb") as f:
            for j in range(200):                    # run 1: entering, t = (j + 1) * 0.02
                f.write(rgs1_line(1796300000001, j, entering((j + 1) * 0.02)) + b"\n")
            for j in range(10):                     # run 2: nobody near a rack
                f.write(rgs1_line(1796300000002, j, [REST[0]] * 3) + b"\n")
        reps = overlaps.scan_log(path)
        self.assertEqual([(r["kind"], r["run"], r["racks_from"]) for r in reps],
                         [("state50", 1796300000001, "amr_sim"),
                          ("state50", 1796300000002, "amr_sim")])
        self.assertEpisode(reps[0]["episodes"][0], "p0", 0, 8 / 3, 4.0, 0.4, 4.0 - 2.85 / 0.3
                           + 2.0 / 0.3, True)      # the run ends at t = 4.0, at the peak
        self.assertEqual(reps[1]["episodes"], [])
        rc, out, _err = run_main([path])
        self.assertEqual(rc, 0)
        self.assertIn("(run 1796300000001): state50", out)


# =============================================================================== paths shown
class HomeTests(Case):
    def test_the_home_directory_never_reaches_the_output(self):
        os.makedirs(self.at("takes"))
        log = write_run_csv(self.at(os.path.join("takes", "none_run.csv")), entering, steps(8.0))
        env = {"HOME": self.dir}
        hidden = (self.dir, os.path.realpath(self.dir))
        rc, out, err = run_main([log], env)
        self.assertEqual(rc, 0, err)
        self.assertIn("~/takes/none_run.csv: run_csv", out)
        rc, out_json, err = run_main([log, "--json"], env)
        self.assertEqual(json.loads(out_json)["logs"][0]["log"], "~/takes/none_run.csv")
        with open(self.at(os.path.join("takes", "bad_run.csv")), "w") as f:
            f.write("t,x\n0,0\n")                       # no meta line: cannot be read
        rc, out_bad, err_bad = run_main([log, self.at(os.path.join("takes", "bad_run.csv"))],
                                        env)
        self.assertEqual((rc, out_bad), (wire.EXIT_SETUP, ""))
        self.assertIn("cannot read ~/takes/bad_run.csv", err_bad)
        rc, out_missing, err_missing = run_main([self.at("missing.csv")], env)
        self.assertEqual(rc, wire.EXIT_USAGE)
        self.assertIn("LOG ~/missing.csv: no such file", err_missing)
        texts = [out, out_json, err, out_bad, err_bad, out_missing, err_missing]
        # argparse's own usage errors quote what was given: an unknown argument, a refused value
        for argv, phrase in (([log, "--bogus", log], "unrecognized arguments: --bogus "
                                                     "~/takes/none_run.csv"),
                             ([log, "--threshold", log], "argument --threshold: not a number: "
                                                         "'~/takes/none_run.csv'"),
                             ([log, "--fail-above", log], "argument --fail-above: not a number: "
                                                          "'~/takes/none_run.csv'"),
                             ([log, "--json=" + log], "argument --json: ignored explicit "
                                                      "argument '~/takes/none_run.csv'")):
            rc, out_usage, err_usage = run_main(argv, env)
            self.assertEqual((rc, out_usage), (wire.EXIT_USAGE, ""), argv)
            self.assertIn(phrase, err_usage, argv)
            texts += [out_usage, err_usage]
        for text in texts:
            for h in hidden:
                self.assertNotIn(h, text)
        # a relative path is shown as given, never made absolute
        rc, out, err = run_main([os.path.relpath(log)], env)
        self.assertEqual(rc, 0, err)
        self.assertIn(os.path.relpath(log) + ": run_csv", out)


# =============================================================================== main
class MainTests(Case):
    def setUp(self):
        super().setUp()
        self.log = write_run_csv(self.at("none_run.csv"), entering, steps(8.0))

    def test_the_table(self):
        rc, out, err = run_main([self.log])
        self.assertEqual((rc, err), (wire.EXIT_OK, ""))
        lines = out.splitlines()
        self.assertIn("body radius 0.200 m", lines[0])
        self.assertIn("0.050 m inside", lines[0])
        self.assertIn("none_run.csv: run_csv, scenario none, sim t 0.00-8.00 s, 4 racks from "
                      "the log's meta", out)
        row = [ln for ln in lines if ln.strip().startswith("p0")]
        self.assertEqual(len(row), 1)
        self.assertEqual(row[0].split()[:7], ["p0", "0", "2.67", "5.33", "0.400", "4.00", "2.33"])
        self.assertIn("yes, 0.200 m deep", row[0])
        self.assertIn("windows with a body more than 0.050 m inside: 2.83-5.17 s (2.33 s in all)",
                      out)
        quiet = write_run_csv(self.at("quiet_run.csv"), lambda t: [REST[0]] * 3, steps(1.0))
        rc, out, _err = run_main([quiet, "--threshold", "0.1"])
        self.assertEqual(rc, 0)
        self.assertIn("no body overlaps a rack", out)

    def test_json(self):
        rc, out, _err = run_main([self.log, self.log, "--json", "--threshold", "0.1"])
        self.assertEqual(rc, 0)
        self.assertTrue(out.endswith("}\n"))
        d = json.loads(out)
        self.assertEqual((d["person_radius_m"], d["threshold_m"], d["fail_above_m"]),
                         (R, 0.1, None))
        self.assertEqual(len(d["logs"]), 2)
        log = d["logs"][0]
        self.assertEqual(log["log"], cli.mask_home(self.log))
        self.assertEqual(list(log), ["log", "kind", "run", "scenario", "t0_s", "t1_s",
                                     "racks_from", "racks", "episodes", "windows", "above_s",
                                     "peak_m"])
        self.assertEqual(log["episodes"], [{"person": "p0", "rack": 0, "start_s": 2.667,
                                            "end_s": 5.333, "peak_m": 0.4, "peak_t_s": 4.0,
                                            "above_s": 2.0, "centre_inside": True,
                                            "centre_sd_m": -0.2}])
        self.assertEqual(log["windows"], [[3.0, 5.0]])
        self.assertEqual((log["above_s"], log["peak_m"]), (2.0, 0.4))

    def test_fail_above(self):
        rc, out, err = run_main([self.log, "--fail-above", "0.3"])
        self.assertEqual(rc, wire.EXIT_ERROR)
        self.assertIn("2.67", out)                                   # the report is printed
        self.assertIn("1 of 1 episodes peak above --fail-above 0.3 m; the largest: 0.400 m, "
                      "p0 in rack 0 at t=4.00 s", err)
        for argv in ([self.log, "--fail-above", "0.5"], [self.log, "--json", "--fail-above",
                                                         "0.45"]):
            rc, out, err = run_main(argv)
            self.assertEqual((rc, err), (wire.EXIT_OK, ""), argv)
        rc, out, _err = run_main([self.log, "--json", "--fail-above", "0"])
        self.assertEqual((rc, json.loads(out)["fail_above_m"]), (wire.EXIT_ERROR, 0.0))

    def test_one_threshold_default(self):
        """The library's default threshold is the command line's (cli.OVERLAPS_FLAGS), 0.05 m."""
        self.assertEqual(cli.parse_overlaps([self.log]).threshold, overlaps.THRESHOLD_M)
        self.assertEqual(overlaps.THRESHOLD_M, 0.05)
        for fn in (overlaps.scan_log, overlaps.scan_track):
            self.assertEqual(inspect.signature(fn).parameters["threshold"].default,
                             overlaps.THRESHOLD_M, fn.__name__)
        rc, out, _err = run_main([self.log, "--json"])
        self.assertEqual((rc, json.loads(out)["threshold_m"]), (0, overlaps.THRESHOLD_M))

    def test_usage_and_setup_errors(self):
        for argv, phrase in (([], "LOG"),
                             ([self.log, "--threshold", "-0.1"], "--threshold must be >= 0"),
                             ([self.log, "--fail-above", "-1"], "--fail-above must be >= 0"),
                             ([self.log, "--thresh", "0.1"], "unrecognized arguments"),
                             ([self.at("missing_run.csv")], "no such file"),
                             ([self.dir], "no such file")):
            rc, out, err = run_main(argv)
            self.assertEqual((rc, out), (wire.EXIT_USAGE, ""), argv)
            self.assertIn(phrase, err, argv)
        txt = self.at("none_run.txt")
        with open(txt, "w") as f:
            f.write("x")
        rc, _out, err = run_main([txt])
        self.assertEqual(rc, wire.EXIT_USAGE)
        self.assertIn("not a *.csv or *.jsonl name", err)
        rc, out, _err = run_main(["--help"])
        self.assertEqual(rc, wire.EXIT_OK)
        # a log that cannot be read: exit 9, nothing reported, each failure noted
        bad = self.at("bad_run.csv")
        with open(bad, "w") as f:
            f.write("# meta {\"scenario\": \"none\"}\nt,x\n0,0\n")
        empty = self.at("empty_state100.csv")
        open(empty, "w").close()
        rc, out, err = run_main([self.log, bad, empty])
        self.assertEqual((rc, out), (wire.EXIT_SETUP, ""))
        self.assertIn("cannot read %s" % cli.mask_home(bad), err)    # TMPDIR may be under ~
        self.assertIn("cannot read %s" % cli.mask_home(empty), err)
        self.assertIn("2 of 3 logs cannot be read: nothing reported (exit 9)", err)


class EntryScriptTests(Case):
    def test_the_entry_script_runs_from_another_directory(self):
        log = write_run_csv(self.at("none_run.csv"), entering, steps(8.0))
        r = support.run_python(os.path.join(support.ISAAC_DIR, "rg_isaac_overlaps.py"),
                               "none_run.csv", "--fail-above", "0.3", cwd=self.dir)
        self.assertEqual(r.returncode, wire.EXIT_ERROR, r.stderr)
        self.assertIn("none_run.csv: run_csv", r.stdout)
        self.assertIn("overlaps: 1 of 1 episodes peak above", r.stderr)
        self.assertNotIn(log, r.stdout + r.stderr)         # given relative, shown relative
        r = support.run_python(os.path.join(support.ISAAC_DIR, "rg_isaac_overlaps.py"),
                               "--help", cwd=self.dir)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("usage: rg_isaac_overlaps.py", r.stdout)
        self.assertIn("--fail-above", r.stdout)


if __name__ == "__main__":
    unittest.main()
