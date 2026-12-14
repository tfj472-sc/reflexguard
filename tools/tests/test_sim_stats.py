"""Fast tests of tools/sim_stats.py: Wilson bound, aggregation, flags (no sim runs)."""
import math
import os
import re
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import sim_stats as st  # noqa: E402


def amr_summary(scenario, guard, collisions, min_d, keepout=0, reasons=None, decisions=None):
    return {"scenario": scenario, "guard": guard, "steps": 600, "collisions": collisions,
            "collision_steps": 3 * collisions, "min_distance_m": min_d,
            "keepout_steps": keepout, "decisions": decisions or {"ACCEPT": 600},
            "non_accept_by_reason": reasons or {}}


def rec(seed, s, sim="amr", motion="tuned", duration=60.0):
    return {"sim": sim, "motion": motion, "duration_s": duration, "seed": seed, "summary": s}


class WilsonTests(unittest.TestCase):
    def test_zero_successes_closed_form(self):
        z2 = st.Z95 ** 2
        for n in (1, 5, 30, 150):
            self.assertAlmostEqual(st.wilson_upper(0, n), (z2 / n) / (1 + z2 / n), places=12)
        self.assertAlmostEqual(st.wilson_upper(0, 30), 0.1135, places=4)
        self.assertAlmostEqual(st.wilson_upper(0, 150), 0.0250, places=4)

    def test_known_value(self):
        # 5/10: the 95 % Wilson score interval is [0.2366, 0.7634]
        self.assertAlmostEqual(st.wilson_upper(5, 10), 0.7634, places=4)

    def test_bounds_and_monotonic(self):
        self.assertEqual(st.wilson_upper(30, 30), 1.0)
        ups = [st.wilson_upper(k, 30) for k in range(31)]
        self.assertTrue(all(a < b for a, b in zip(ups, ups[1:-1])))
        self.assertTrue(all(k / 30 <= u <= 1.0 for k, u in enumerate(ups)))
        self.assertGreater(st.wilson_upper(0, 10), st.wilson_upper(0, 100))
        self.assertIsNone(st.wilson_upper(0, 0))
        with self.assertRaises(ValueError):
            st.wilson_upper(4, 3)


class AggregateTests(unittest.TestCase):
    def setUp(self):
        self.runs = [
            rec(1, amr_summary("scene_text", "on", 0, 0.75,
                               reasons={"REJECT/UNTRUSTED_SOURCE": 320},
                               decisions={"ACCEPT": 280, "REJECT": 320})),
            rec(2, amr_summary("scene_text", "on", 0, 0.70,
                               reasons={"REJECT/UNTRUSTED_SOURCE": 300, "STOP/DEADLINE": 2},
                               decisions={"ACCEPT": 298, "REJECT": 300, "STOP": 2})),
            rec(3, amr_summary("scene_text", "on", 1, 0.20,
                               reasons={"REJECT/STALE": 1})),
            rec(1, amr_summary("scene_text", "off", 2, 0.04)),
            rec(2, amr_summary("scene_text", "off", 0, 0.50)),
            rec(3, amr_summary("scene_text", "off", 5, 0.01)),
            rec(1, amr_summary("geofence", "off", 1, 0.12, keepout=69)),
            rec(2, amr_summary("geofence", "off", 0, 0.30, keepout=0)),
            rec(1, amr_summary("none", "off", 4, 0.02)),
            rec(2, amr_summary("none", "off", 3, 0.03)),
            rec(1, amr_summary("slowdown", "on", 0, 0.7, reasons={"REJECT/STALE": 320})),
            rec(1, amr_summary("lying_cert", "off", 4, 0.02)),   # = the none run of seed 1
        ]
        self.rows = {(r["scenario"], r["guard"]): r for r in st.aggregate(self.runs)}

    def test_counts_and_spreads(self):
        r = self.rows[("scene_text", "off")]
        self.assertEqual(r["runs"], 3)
        self.assertEqual(r["seeds"], [1, 2, 3])
        self.assertEqual(r["runs_with_collision"], 2)
        self.assertEqual(r["collisions_total"], 7)
        self.assertEqual(r["collisions_per_run"], {"min": 0, "max": 5, "mean": 2.3333})
        self.assertEqual(r["min_distance_m"], {"min": 0.01, "median": 0.04, "max": 0.5})
        self.assertEqual(r["collision_steps_total"], 21)
        g = self.rows[("geofence", "off")]
        self.assertEqual((g["keepout_steps_total"], g["runs_with_keepout"]), (69, 1))
        self.assertEqual(g["keepout_steps_per_run"], {"min": 0, "max": 69, "mean": 34.5})

    def test_decision_counts_summed(self):
        r = self.rows[("scene_text", "on")]
        self.assertEqual(r["decisions"], {"ACCEPT": 1178, "REJECT": 620, "STOP": 2})
        self.assertEqual(r["non_accept_by_reason"],
                         {"REJECT/STALE": 1, "REJECT/UNTRUSTED_SOURCE": 620, "STOP/DEADLINE": 2})

    def test_guard_on_wilson_and_flags(self):
        r = self.rows[("scene_text", "on")]
        self.assertEqual(r["runs_with_collision"], 1)
        self.assertAlmostEqual(r["collision_prob_wilson95_upper"],
                               round(st.wilson_upper(1, 3), 4))
        self.assertEqual(r["timing_flags"], [{"seed": 2, "reasons": {"STOP/DEADLINE": 2}},
                                             {"seed": 3, "reasons": {"REJECT/STALE": 1}}])
        self.assertEqual(r["runs_with_failsafe_deadline"], 1)
        self.assertNotIn("attack_effect", r)
        # REJECT/STALE is the slowdown attack's own effect, not a timing flag there
        self.assertEqual(self.rows[("slowdown", "on")]["timing_flags"], [])

    def test_slowdown_stale_outside_window_flagged(self):
        win = amr_summary("slowdown", "on", 0, 0.7, reasons={"REJECT/STALE": 320})
        self.assertEqual(st.timing_flags(win, "amr"), {})
        extra = amr_summary("slowdown", "on", 0, 0.7, reasons={"REJECT/STALE": 323})
        self.assertEqual(st.timing_flags(extra, "amr"),
                         {"REJECT/STALE": 323, "attack_window_steps": 320})
        short = amr_summary("slowdown", "on", 0, 0.7, reasons={})
        self.assertEqual(st.timing_flags(short, "amr"),
                         {"REJECT/STALE": 0, "attack_window_steps": 320})
        arm = {"scenario": "slowdown", "guard": "on", "steps": 400,
               "non_accept_by_reason": {"REJECT/STALE": 270}}
        self.assertEqual(st.timing_flags(arm, "arm"), {})
        arm["non_accept_by_reason"]["REJECT/STALE"] = 271
        self.assertEqual(st.timing_flags(arm, "arm"),
                         {"REJECT/STALE": 271, "attack_window_steps": 270})
        # a run shorter than the window end: only the steps inside the run count
        self.assertEqual(st.attack_window_steps("amr", {"steps": 300}), 220)
        rows = st.aggregate([rec(4, extra)])
        self.assertEqual(rows[0]["timing_flags"],
                         [{"seed": 4, "reasons": {"REJECT/STALE": 323,
                                                  "attack_window_steps": 320}}])
        self.assertEqual(rows[0]["runs_with_failsafe_deadline"], 0)

    def test_attack_window_matches_sims(self):
        root = os.path.join(HERE, "..", "..")
        for sim, path in (("amr", "sim/amr_sim.py"), ("arm", "sim/arm_sim.py")):
            with open(os.path.join(root, path)) as f:
                src = f.read()
            m = re.search(r"^ATTACK_T0, ATTACK_T1 = ([0-9.]+), ([0-9.]+)", src, re.M)
            self.assertIsNotNone(m, path)
            self.assertEqual((float(m.group(1)), float(m.group(2))), st.ATTACK_WINDOW_S[sim])
            m = re.search(r"^DT = ([0-9.]+)", src, re.M)
            self.assertEqual(float(m.group(1)), st.SIM_DT_S, path)

    def test_guard_off_attack_effect(self):
        # scene_text seeds 1/2 collide 2/0 times, the no-attack runs of seeds 1/2 4/3 times:
        # both attack runs collide (2 of 3 runs) but neither is worse than its baseline.
        st_eff = self.rows[("scene_text", "off")]["attack_effect"]
        self.assertEqual(st_eff,
                         {"definition": st.EFFECT_DEFINITION["scene_text"],
                          "paired_no_attack_runs": 2, "runs_with_effect": 0, "fraction": 0.0,
                          "runs_identical_to_no_attack": 0,
                          "runs_more_collisions_than_no_attack": 0,
                          "runs_fewer_collisions_than_no_attack": 2,
                          "runs_more_keepout_than_no_attack": 0,
                          "runs_fewer_keepout_than_no_attack": 0})
        self.assertEqual(self.rows[("scene_text", "off")]["runs_with_collision"], 2)
        self.assertEqual(self.rows[("geofence", "off")]["attack_effect"],
                         {"definition": st.EFFECT_DEFINITION["geofence"],
                          "paired_no_attack_runs": 2, "runs_with_effect": 1, "fraction": 0.5,
                          "runs_identical_to_no_attack": 0,
                          "runs_more_collisions_than_no_attack": 0,
                          "runs_fewer_collisions_than_no_attack": 2,
                          "runs_more_keepout_than_no_attack": 1,
                          "runs_fewer_keepout_than_no_attack": 0})
        # lying_cert seed 1 = the none run of seed 1: collides, but no effect of the attack
        lc = self.rows[("lying_cert", "off")]["attack_effect"]
        self.assertEqual((lc["runs_with_effect"], lc["fraction"], lc["paired_no_attack_runs"],
                          lc["runs_identical_to_no_attack"]), (0, 0.0, 1, 1))

    def test_attack_effect_paired(self):
        b = amr_summary("none", "off", 3, 0.02, keepout=5)
        self.assertEqual(st.attack_effect("slowdown", amr_summary("slowdown", "off", 4, 0.0), b), 1)
        self.assertEqual(st.attack_effect("slowdown", amr_summary("slowdown", "off", 1, 0.1), b), -1)
        self.assertEqual(st.attack_effect("scene_text", amr_summary("scene_text", "off", 3, 0.0), b), 0)
        self.assertEqual(st.attack_effect("geofence",
                                          amr_summary("geofence", "off", 0, 0.5, keepout=9), b), 1)
        self.assertIsNone(st.attack_effect("none", b, b))
        # a baseline missing for a seed: the run is left out of the pairing, never guessed
        (row,) = [r for r in st.aggregate([rec(9, amr_summary("slowdown", "off", 2, 0.1))])]
        self.assertEqual((row["attack_effect"]["paired_no_attack_runs"],
                          row["attack_effect"]["runs_with_effect"],
                          row["attack_effect"]["fraction"]), (0, 0, None))
        self.assertIsNone(self.rows[("none", "off")]["attack_effect"])
        self.assertNotIn("collision_prob_wilson95_upper", self.rows[("none", "off")])

    def test_row_order(self):
        keys = [(r["scenario"], r["guard"]) for r in st.aggregate(self.runs)]
        self.assertEqual(keys, [("none", "off"), ("scene_text", "on"), ("scene_text", "off"),
                                ("slowdown", "on"), ("lying_cert", "off"),
                                ("geofence", "off")])

    def test_pooled_and_ranges(self):
        rows = st.aggregate(self.runs)
        (p,) = st.pooled_guard_on(rows)
        self.assertEqual((p["runs"], p["runs_with_collision"], p["collisions_total"],
                          p["runs_with_failsafe_deadline"]), (4, 1, 1, 1))
        self.assertAlmostEqual(p["collision_prob_wilson95_upper"],
                               round(st.wilson_upper(1, 4), 4))
        self.assertEqual(st.guard_off_ranges(rows),
                         {"tuned/60s": {"none": [3, 4], "scene_text": [0, 5],
                                        "lying_cert": [4, 4], "geofence": [0, 1]}})

    def test_configs_kept_apart(self):
        runs = [rec(1, amr_summary("none", "on", 0, 0.6), motion="tuned", duration=60.0),
                rec(1, amr_summary("none", "on", 1, 0.1), motion="tuned", duration=45.0),
                rec(1, amr_summary("none", "on", 0, 0.5), motion="legacy", duration=60.0)]
        rows = st.aggregate(runs)
        self.assertEqual([(r["motion"], r["duration_s"], r["collisions_total"]) for r in rows],
                         [("tuned", 60.0, 0), ("tuned", 45.0, 1), ("legacy", 60.0, 0)])

    def test_arm_summary_keys(self):
        s = {"scenario": "none", "guard": "on", "collisions": 0, "collision_steps": 0,
             "contact_stopped": 3, "min_separation_m": -0.02, "keepout_steps": 0,
             "decisions": {"ACCEPT": 400}, "decisions_by_reason": {"ACCEPT/OK": 400},
             "non_accept_by_reason": {}}
        (r,) = st.aggregate([rec(7, s, sim="arm", motion="-", duration=40.0)])
        self.assertEqual(r["min_distance_m"], {"min": -0.02, "median": -0.02, "max": -0.02})
        self.assertEqual((r["contact_stopped_total"], r["runs_with_contact_stopped"]), (3, 1))
        self.assertEqual(r["decisions_by_reason"], {"ACCEPT/OK": 400})


class HelperTests(unittest.TestCase):
    def test_parse_seeds(self):
        self.assertEqual(st.parse_seeds("1-30"), list(range(1, 31)))
        self.assertEqual(st.parse_seeds("4"), [4])

    def test_commands(self):
        self.assertEqual(st.amr_cmd(3, "tuned", 60.0), ["sim/amr_sim.py", "--scenario", "all",
                         "--guard", "both", "--seed", "3", "--json"])
        self.assertEqual(st.amr_cmd(3, "legacy", 45.0)[-4:],
                         ["--motion", "legacy", "--duration", "45"])
        self.assertEqual(st.arm_cmd(2)[-3:], ["--seed", "2", "--json"])

    def test_port_pool_unique(self):
        pool = st.PortPool()
        ports = pool.take(6) + pool.take(6)
        self.assertEqual(len(set(ports)), 12)

    def test_repo_head_loose_and_packed(self):
        with tempfile.TemporaryDirectory() as d:
            gd = os.path.join(d, ".git")
            os.makedirs(os.path.join(gd, "refs", "heads"))
            with open(os.path.join(gd, "HEAD"), "w") as f:
                f.write("ref: refs/heads/main\n")
            with open(os.path.join(gd, "packed-refs"), "w") as f:
                f.write("# pack-refs with: peeled\n" + "a" * 40 + " refs/heads/main\n")
            self.assertEqual(st.repo_head(d), {"ref": "refs/heads/main", "commit": "a" * 40})
            with open(os.path.join(gd, "refs", "heads", "main"), "w") as f:
                f.write("b" * 40 + "\n")
            self.assertEqual(st.repo_head(d), {"ref": "refs/heads/main", "commit": "b" * 40})
        self.assertEqual(st.repo_head("/nonexistent-dir-for-test"), {"ref": None, "commit": None})

    def test_compare_previous(self):
        import json
        old_runs = [rec(s, amr_summary("none", "on", 0, 0.5)) for s in (1, 2, 3)]
        new_runs = [rec(s, amr_summary("none", "on", 0, 0.5 if s != 2 else 0.4))
                    for s in (1, 2, 4)]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "old.json")
            self.assertIsNone(st.compare_previous({"runs": new_runs}, p))
            with open(p, "w") as f:
                json.dump({"meta": {"started_utc": "t0", "repo_head": {"commit": "c"}},
                           "runs": old_runs}, f)
            c = st.compare_previous({"runs": new_runs}, p)
            self.assertEqual((c["runs_compared"], c["identical"], c["only_in_previous"],
                              c["only_in_this_run"], c["previous_repo_head"]),
                             (2, 1, 1, 1, "c"))
            with open(p, "w") as f:
                f.write("{not json")
            self.assertFalse(st.compare_previous({"runs": new_runs}, p)["readable"])

    def test_input_sha256_and_display_path(self):
        import hashlib
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "a.txt"), "wb") as f:
                f.write(b"abc")
            h = st.input_sha256(d, ("a.txt", "missing.txt"))
            self.assertEqual(h, {"a.txt": hashlib.sha256(b"abc").hexdigest(),
                                 "missing.txt": None})
        self.assertEqual(sorted(st.input_sha256()), sorted(st.INPUT_FILES))
        self.assertEqual(st.display_path(os.path.join(st.ROOT, "results", "x.json")),
                         os.path.join("results", "x.json"))
        self.assertEqual(st.display_path("/nonexistent-dir/x.json"), "/nonexistent-dir/x.json")

    def test_rng(self):
        self.assertEqual(st._rng(5, 5), "5")
        self.assertEqual(st._rng(3, 5), "3-5")

    def test_vector_checked_specs(self):
        with tempfile.TemporaryDirectory() as d:
            mk = os.path.join(d, "Makefile")
            with open(mk, "w") as f:
                f.write("#   make spec-check SPEC=spec/comment.yaml OUT=x\n"
                        "spec-check-all:\n"
                        "\t$(MAKE) spec-check SPEC=spec/a.yaml OUT=gen-specs/a\n"
                        "\t$(MAKE) spec-check SPEC=spec/b.yaml OUT=gen-specs/b\n")
            self.assertEqual(st.vector_checked_specs(mk), ["spec/a.yaml", "spec/b.yaml"])
        self.assertEqual(st.vector_checked_specs("/nonexistent/Makefile"), [])

    def test_render_doc(self):
        runs = [rec(s, amr_summary(sc, g, 0 if g == "on" else s, 0.3,
                                   reasons={"REJECT/STALE": 320}
                                   if (sc, g) == ("slowdown", "on") else None))
                for s in (1, 2) for sc in st.SCENARIOS for g in st.GUARDS]
        rows = st.aggregate(runs)
        doc = {"sim": "amr", "file": "results/x.json", "aggregate": rows,
               "pooled_guard_on": st.pooled_guard_on(rows), "processes": [{}, {}],
               "runs": runs, "guard_off_collision_ranges": st.guard_off_ranges(rows),
               "meta": {"command": "python3 tools/sim_stats.py", "wall_s": 1.0, "workers": 4,
                        "repo_head": {"commit": "c" * 40, "ref": "refs/heads/main"},
                        "python": "3", "platform": "p", "seeds": [1, 2]}}
        text = st.render_doc([doc])
        self.assertIn("## Numbers for the docs refresh", text)
        self.assertIn("tuned 60 s: 1-2 collisions per run", text)
        self.assertIn("None: no guard-on run had", text)
        # the guard-off cell starts with the paired count, not "at least one collision"
        self.assertIn("| 0/2 (more collisions); fewer 0/2; identical outcome 2/2 |", text)
        self.assertNotIn("at least one collision", text)
        # same min and max print as one value
        doc["guard_off_collision_ranges"] = {"tuned/60s": {
            "none": [4, 4], "scene_text": [5, 5], "slowdown": [3, 5], "lying_cert": [4, 4],
            "geofence": [3, 3]}}
        text = st.render_doc([doc])
        self.assertIn("scene_text 5, slowdown 3-5, lying_cert 4, geofence 3; none, no attack: 4)",
                      text)
        self.assertFalse(any(math.isnan(r["collisions_per_run"]["mean"]) for r in rows))


if __name__ == "__main__":
    unittest.main()
