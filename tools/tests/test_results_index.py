#!/usr/bin/env python3
"""Tests for tools/results_index.py: temp fixture directories only (no git, no real results/).

  python3 -m unittest tools/tests/test_results_index.py
"""

import fnmatch
import io
import json
import os
import re
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import results_index as ri  # noqa: E402

E = ri.entry
TABLE = [
    E("vec_target.txt", "vectors", [ri.QNX], "Spec vectors on the target.",
      [ri.rx(r"^\s*VECTORS \d+/\d+ match"), ri.rx(r"^# RESULT: \d+ passed")]),
    E("stats.txt", "loop", [ri.QNX], "A long STATS line.",
      [ri.rx(r"control cycles=\d+ misses=\d+", span=True), ri.rx(r"^STATS ")]),
    E("sim.json", "sim", [ri.MOCK], "Sim runs.",
      [ri.key("runs[scenario=b,guard=off].collisions"), ri.key("timing.runs"),
       ri.key("missing.path|timing.runs")]),
    E("rootlist.json", "sim", [ri.QNX, ri.VM], "List at the root.",
      [ri.key("[scenario=x].collisions"), ri.key("[1].scenario")]),
    E("optional_absent.txt", "loop", [ri.MAC], "Not there yet.",
      [ri.rx(r"^NEVER")], optional=True),
    E("ai_traces/*", "ai", [ri.VM], "Traces of the real-AI workflow.",
      real_ai=True, optional=True, collapse=True),
]

STATS_LINE = ("STATS proposals=10 accept=5 | OK=5 | " + "x=1 " * 60
              + "| control cycles=22523 misses=0 late_max_us=1.0")


class FixtureCase(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="rg_results_index_")
        self.write("vec_target.txt", "# header\n  VECTORS 109/109 match\n# RESULT: 7 passed, 0 failed\n")
        self.write("stats.txt", STATS_LINE + "\n")
        self.write("sim.json", json.dumps({
            "timing": {"runs": 925},
            "runs": [{"scenario": "a", "guard": "off", "collisions": 1},
                     {"scenario": "b", "guard": "on", "collisions": 0},
                     {"scenario": "b", "guard": "off", "collisions": 9}]}))
        self.write("rootlist.json", json.dumps([{"scenario": "x", "collisions": 0},
                                                {"scenario": "y", "collisions": 2}]))
        self.write("ai_traces/a_trace.csv", "t,v\n0,1\n")
        self.write("ai_traces/b_trace.csv", "t,v\n0,2\n")
        self.write("README.md", "old index\n")

    def tearDown(self):
        shutil.rmtree(self.dir, ignore_errors=True)

    def write(self, rel, text):
        path = os.path.join(self.dir, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(text)

    def collect(self):
        return ri.collect(self.dir, TABLE, use_git=False)

    def check(self):
        buf = io.StringIO()
        rc = ri.check(self.dir, TABLE, use_git=False, stream=buf)
        return rc, buf.getvalue()


class TestHeadlines(FixtureCase):
    def test_regex_headlines_are_verbatim_lines(self):
        items, undescribed, problems, _ = self.collect()
        self.assertEqual(undescribed, [])
        self.assertEqual(problems, [])
        heads = dict((it["files"][0], it["headlines"]) for it in items)
        self.assertEqual(heads["vec_target.txt"],
                         ["VECTORS 109/109 match", "# RESULT: 7 passed, 0 failed"])
        with open(os.path.join(self.dir, "vec_target.txt")) as f:
            src = f.read()
        for h in heads["vec_target.txt"]:
            self.assertIn(h, src)

    def test_span_excerpt_and_long_line_cut(self):
        items, _, _, _ = self.collect()
        heads = dict((it["files"][0], it["headlines"]) for it in items)["stats.txt"]
        self.assertEqual(heads[0], "… control cycles=22523 misses=0")
        self.assertTrue(heads[1].endswith(" …"))
        self.assertLessEqual(len(heads[1]), ri.MAX_LINE + 2)
        self.assertTrue(STATS_LINE.startswith(heads[1][:-2]))

    def test_json_key_paths(self):
        items, _, _, _ = self.collect()
        heads = dict((it["files"][0], it["headlines"]) for it in items)
        self.assertEqual(heads["sim.json"], ["runs[scenario=b,guard=off].collisions = 9",
                                             "timing.runs = 925", "timing.runs = 925"])
        self.assertEqual(heads["rootlist.json"], ["[scenario=x].collisions = 0",
                                                  '[1].scenario = "y"'])

    def test_get_path_errors_and_keys(self):
        doc = {"a": {"b": [1, 2]}, "c": "s"}
        self.assertEqual(ri.get_path(doc, "a.b[1]"), 2)
        self.assertEqual(ri.get_path(doc, "@keys"), "top-level keys: a, c")
        for bad in ("a.x", "a.b[5]", "a.b[k=v]", "c[0]", ""):
            with self.assertRaises((KeyError, IndexError)):
                ri.get_path(doc, bad)
        self.assertIsNone(ri.headline(ri.key("nope"), json.dumps(doc)))
        self.assertIsNone(ri.headline(ri.key("a"), "not json"))


class TestCheckAndRender(FixtureCase):
    def test_check_ok_on_complete_fixture(self):
        rc, out = self.check()
        self.assertEqual(rc, 0, out)
        self.assertIn("RESULTS_INDEX CHECK OK", out)
        self.assertIn("differs from the generated index", out)   # README.md is stale: a note only

    def test_check_lists_undescribed_and_stale_patterns(self):
        self.write("new_result.txt", "something\n")
        self.write("vec_target.txt", "VECTORS changed format\n")
        rc, out = self.check()
        self.assertEqual(rc, 1)
        self.assertIn("UNDESCRIBED results/new_result.txt", out)
        self.assertIn("NO-MATCH results/vec_target.txt: regex '^\\\\s*VECTORS \\\\d+/\\\\d+ match'", out)
        self.assertIn("NO-MATCH results/vec_target.txt: regex '^# RESULT: \\\\d+ passed'", out)
        self.assertIn("RESULTS_INDEX CHECK FAIL: 1 undescribed file(s), 2 headline", out)

    def test_optional_absent_is_skipped_and_readme_excluded(self):
        items, undescribed, problems, unused = self.collect()
        files = [f for it in items for f in it["files"]]
        self.assertNotIn("README.md", files + undescribed)
        self.assertNotIn("optional_absent.txt", files)
        self.assertEqual(unused, [])
        text = ri.render(items, undescribed)
        self.assertNotIn("optional_absent.txt", text)
        self.write("optional_absent.txt", "present now\n")
        rc, out = self.check()
        self.assertEqual(rc, 1)
        self.assertIn("NO-MATCH results/optional_absent.txt", out)

    def test_render_header_env_topics_and_real_ai(self):
        items, undescribed, _, _ = self.collect()
        text = ri.render(items, undescribed)
        for phrase in ("Every number quoted on this page is a measurement of\n> **our own software**",
                       "described only; some of them also record the\n> open-weight model server's timings (llama.cpp on the build VM, not on QNX)",
                       "QNX 8.0 Quick Start Target Image (QSTI) under QEMU",
                       "nested virtualization", "not an evaluation of QNX",
                       "nothing here compares\n> QNX with another operating system"):
            self.assertIn(phrase, text)
        self.assertIn("| [`vec_target.txt`](vec_target.txt) | QNX 8.0 target (QSTI in QEMU) |", text)
        self.assertIn("QNX 8.0 target (QSTI in QEMU) + build VM (Linux)", text)
        self.assertIn("| uncommitted |", text)
        self.assertIn("[`ai_traces/a_trace.csv`](ai_traces/a_trace.csv)<br>"
                      "[`ai_traces/b_trace.csv`](ai_traces/b_trace.csv)", text)
        for i in range(7):
            self.write("ai_traces/t%d.csv" % i, "x\n")
        items, undescribed, _, _ = self.collect()
        self.assertIn("[`ai_traces/* (9 files)`](ai_traces/)", ri.render(items, undescribed))
        self.assertIn("[docs/real-ai.md](../docs/real-ai.md)", text)
        self.assertIn("(described only; see docs/real-ai.md)", text)
        self.assertLess(text.index("## 1. Control loop"), text.index("## 2. Monitor vectors"))
        # pipes in headlines are escaped so the table stays intact
        self.assertIn("accept=5 \\| OK=5 \\|", text)

    def test_no_ai_files_shows_pointer(self):
        shutil.rmtree(os.path.join(self.dir, "ai_traces"))
        items, undescribed, _, _ = self.collect()
        text = ri.render(items, undescribed)
        self.assertIn("No `results/ai_*` file is tracked yet", text)
        self.assertIn("../docs/real-ai.md", text)

    def test_write_then_check_has_no_stale_note(self):
        items, undescribed, _, _ = self.collect()
        with open(os.path.join(self.dir, "README.md"), "w") as f:
            f.write(ri.render(items, undescribed))
        rc, out = self.check()
        self.assertEqual(rc, 0, out)
        self.assertNotIn("differs from the generated index", out)

    def test_main_write_and_check_with_real_table(self):
        out, err = io.StringIO(), io.StringIO()
        old_out, old_err = sys.stdout, sys.stderr
        sys.stdout, sys.stderr = out, err
        try:
            rc_write = ri.main(["--write", "--no-git", "--results-dir", self.dir])
            rc_check = ri.main(["--check", "--no-git", "--results-dir", self.dir])
        finally:
            sys.stdout, sys.stderr = old_out, old_err
        self.assertEqual(rc_write, 0)
        with open(os.path.join(self.dir, "README.md")) as f:
            text = f.read()
        self.assertIn("## Not yet described", text)        # fixture names are not in the table
        self.assertEqual(rc_check, 1)
        self.assertIn("UNDESCRIBED results/vec_target.txt", out.getvalue())

    def test_git_unavailable_falls_back_to_uncommitted(self):
        old = ri.GIT
        ri.GIT = os.path.join(self.dir, "no-such-git-binary")
        try:
            paths, root = ri.list_files(self.dir, use_git=True)
            items, _, _, _ = ri.collect(self.dir, TABLE, use_git=True)
        finally:
            ri.GIT = old
        self.assertIsNone(root)
        self.assertIn("vec_target.txt", paths)
        self.assertNotIn("README.md", paths)
        self.assertTrue(all(c == "uncommitted" for it in items for c in it["commits"]))


class TestRealTable(unittest.TestCase):
    """Invariants of the real description table (no files read)."""

    def test_entries_are_well_formed(self):
        seen = set()
        for e in ri.DESCRIPTIONS:
            self.assertNotIn(e["pattern"], seen)
            seen.add(e["pattern"])
            self.assertIn(e["topic"], ri.TOPIC_IDS)
            self.assertTrue(e["env"])
            for env in e["env"]:
                self.assertIn(env, ri.ENVS)
            self.assertTrue(e["what"].strip())
            self.assertNotIn("|", e["what"])
            if e["pattern"].startswith("ai_"):
                self.assertTrue(e["real_ai"] and e["optional"], e["pattern"])
                self.assertEqual(e["topic"], "ai")
            else:
                self.assertTrue(e["headlines"], e["pattern"])
            for kind, pattern, _ in e["headlines"]:
                if kind == "re":
                    re.compile(pattern)
                else:
                    self.assertTrue(e["pattern"].endswith(".json"), e["pattern"])

    def test_required_optional_entries_present(self):
        pats = dict((e["pattern"], e) for e in ri.DESCRIPTIONS)
        for name in ("resmgr_selftest_qnx_target_2026-11-30.txt",
                     "guardd_ctl_fixes_host_2026-11-30.txt",
                     "sim_multiseed_amr_2026-11-30.json",
                     "sim_multiseed_arm_2026-11-30.json"):
            self.assertIn(name, pats)
            self.assertTrue(pats[name]["optional"])

    def test_resmgr_and_multiseed_patterns(self):
        pats = dict((e["pattern"], e) for e in ri.DESCRIPTIONS)
        spec = pats["resmgr_selftest_qnx_target_2026-11-30.txt"]["headlines"][0]
        self.assertEqual(ri.headline(spec, "x\nRESMGR SELFTEST 12/12 PASS\n"),
                         "RESMGR SELFTEST 12/12 PASS")
        amr = pats["sim_multiseed_amr_2026-11-30.json"]["headlines"]
        arm = pats["sim_multiseed_arm_2026-11-30.json"]["headlines"]
        doc = {"sim": "amr", "meta": {"monitor": "embedded mock"},
               "pooled_guard_on": [{"motion": "legacy", "duration_s": 60.0, "runs": 5,
                                    "runs_with_collision": 3},
                                   {"motion": "tuned", "duration_s": 60.0, "runs": 150,
                                    "runs_with_collision": 0}]}
        self.assertEqual([ri.headline(s, json.dumps(doc)) for s in amr], [
            "pooled_guard_on[motion=tuned,duration_s=60.0].runs_with_collision = 0",
            "pooled_guard_on[motion=tuned,duration_s=60.0].runs = 150"])
        self.assertEqual([ri.headline(s, json.dumps({"pooled_guard_on": [
            {"runs": 150, "runs_with_collision": 0}]})) for s in arm],
            ["pooled_guard_on[0].runs_with_collision = 0", "pooled_guard_on[0].runs = 150"])
        # no catch-all alternatives: after a schema change --check reports NO-MATCH
        for s in amr + arm:
            self.assertNotIn("@keys", s[1])
            self.assertNotIn("|", s[1])
            self.assertIsNone(ri.headline(s, json.dumps({"x": 1})))
        self.assertIsNone(ri.headline(amr[0], json.dumps(
            {"pooled_guard_on": [{"runs": 90, "runs_with_collision": 0}]})))

    def test_ai_patterns_route_to_expected_entries(self):
        def env(rel):
            e = ri.find_entry(rel, ri.DESCRIPTIONS)
            return e and e["env"]
        self.assertEqual(env("ai_live_traces/baseline_qnx_rt_trace.csv"), (ri.QNX, ri.VM))
        self.assertEqual(env("ai_live_traces/baseline_mock_rt_trace.csv"), (ri.MOCK, ri.VM))
        self.assertEqual(env("ai_live_traces/baseline_none_rt_trace.csv"), (ri.VM,))
        self.assertEqual(env("ai_live_traces/guard_logs/rg_guardd_ai_1.log"), (ri.QNX,))
        self.assertEqual(env("ai_eval_qwen9b_2026-11-30_qnx_replay_a.jsonl"), (ri.QNX, ri.MOCK))
        self.assertEqual(env("ai_eval_qwen27b_2026-11-30_qnx_replay.jsonl"), (ri.QNX, ri.MOCK))
        self.assertEqual(env("ai_eval_qwen27b_2026-11-30_qnx_replay_rest_meta.json"),
                         (ri.QNX, ri.MOCK))
        self.assertEqual(env("ai_eval_qwen27b_2026-11-30.jsonl"), (ri.VM, ri.MOCK))
        self.assertEqual(env("ai_eval_qwen27b_2026-11-30_summary.md"), (ri.VM, ri.MOCK))
        self.assertEqual(env("ai_eval_qwen27b_2026-11-30_table.md"), (ri.VM, ri.MOCK, ri.QNX))
        self.assertEqual(env("ai_eval_vm_scripts/logs/guard_logs/rg_guardd_ai_90.log"), (ri.QNX,))
        self.assertEqual(env("ai_eval27_vm_scripts/logs/guard_logs/rg_guardd_ai_270.log"),
                         (ri.QNX,))
        self.assertEqual(env("ai_eval27_vm_scripts/logs/eval27b.log"), (ri.VM,))
        self.assertEqual(env("ai_eval_vm_scripts/logs/eval9b.log"), (ri.VM,))
        # the 2026-12-07 redaction notes (written on the Mac) are not build-VM output
        self.assertEqual(env("ai_eval_vm_scripts/logs/README.txt"), (ri.MAC,))
        self.assertEqual(env("ai_eval27_vm_scripts/logs/README.txt"), (ri.MAC,))
        self.assertIsNone(env("ai_something_new.txt"))


# Samples of the lines the rg_gate tools print (tools/gate_test.sh, tools/reaction_test.py,
# qnx/tests/gate_test.c, tools/gate_host_smoke.py) and of gate_test.sh's sim JSON keys.
SHA40 = "d91332b79f594dd9509d3966f0f232c2dca3f418"
GATE_TXT = ("# ReflexGuard rg_gate target test (T0-T9) -- tools/gate_test.sh\n"
            "# UTC 2026-12-10T08:00:00Z .. 2026-12-10T08:12:00Z; mode default; run id 1210080000\n"
            "# TIMING-CLEAN (llama-server stopped at every check of this run)\n"
            "T3 kill9 trials=3 pass=3 close_abrupt=3 lease=0 zero_ticks_since_frame_max=1 | PASS\n"
            "\nGATE_TEST 10/10 PASS\n")
REACTION_TXT = ("# NOT TIMING-CLEAN: llama-server running on the build VM (pgrep before the trials: "
                "running), run with --allow-load\n"
                "TRIAL i=0 value=0.400\n"
                "REACTION n=60 valid=58 zone_zero=58 cycles_max=1 hist={0:41,1:17} pub_ticks_max=2 "
                "| RESULT PASS\n")
GATE_HOST_TXT = "== make host-test\nGATE 315/315 checks passed\n== make host-smoke\nGATE_HOST 28/28 PASS\n"
SIM5_JSON = {"file": "sim_vs_qnx_target_v2", "timing": "TIMING-CLEAN (llama-server stopped)",
             "summaries": [{"scenario": "none", "collisions": 0, "plant_timeouts": 0},
                           {"scenario": "scene_text", "collisions": 0, "plant_timeouts": 1}],
             "result": "PASS"}
KILL9_JSON = {"file": "sim_gate_kill9", "latch_reason": "CLOSE_ABRUPT", "collisions": 0,
              "rearmed": True, "result": "PASS"}
# A gate-mode amr_sim CSV as sim/amr_sim.py writes it: '# meta ' + json.dumps(meta), then the rows
# (csv.writer: CRLF); the meta and summary keys in amr_sim's order (abridged).
RUN_DIR = "gate_d91332b_qnx_target_2026-12-10_runs/"
RUN_CSV_META = {
    "scenario": "scene_text", "guard": True, "dt": 0.1, "attack": [8.0, 40.0],
    "actuation": "gate", "motor_source": "192.0.2.10", "motor_port": 47804,
    "plant_timeout_ms": 50, "confirm_gap_ms": 25.0, "gate_columns": "applied_vx/applied_wz: ...",
    "summary": {"scenario": "scene_text", "guard": "on", "steps": 450, "collisions": 0,
                "collision_steps": 0, "min_distance_m": 0.887, "goals_reached": 1,
                "keepout_steps": 0, "distance_m": 7.9,
                "decisions": {"ACCEPT": 65, "CLAMP": 65, "REJECT": 320},
                "non_accept_by_reason": {"CLAMP/ZONE_LIMIT": 65, "REJECT/UNTRUSTED_SOURCE": 320},
                "actuation": "gate", "plant_timeouts": 0, "plant_valid_expired": 0,
                "gate_latched_substeps": 0, "motor_rx": 4499, "motor_gaps": 0,
                "plant": {"plant_timeouts": 0, "gate_latched_substeps": 0, "motor_rx": 4499}}}
RUN_CSV = "# meta " + json.dumps(RUN_CSV_META) + "\nt,x,y\r\n0.0,1.0,1.0\r\n"


class TestGateFamilies(unittest.TestCase):
    """The rg_gate result families and the dated regression entries (real table)."""

    def test_regression_takes_a_date(self):
        e = ri._regression("abc1234", "2026-12-10")
        self.assertEqual(e["pattern"], "regression_abc1234_qnx_target_2026-12-10.txt")
        self.assertEqual((e["topic"], e["env"]), ("regress", (ri.QNX,)))
        self.assertIn("built from commit abc1234:", e["what"])
        self.assertEqual(ri._regression("abc1234", "2026-12-10", " Extra.")["what"][-7:], " Extra.")
        pats = [x["pattern"] for x in ri.DESCRIPTIONS]
        for c in ("d5870eb", "e77dc65", "9109c79"):
            self.assertIn("regression_%s_qnx_target_2026-11-30.txt" % c, pats)

    def test_new_families_route_to_their_entries(self):
        def pat(rel):
            e = ri.find_entry(rel, ri.DESCRIPTIONS)
            return e and e["pattern"]
        cases = [
            ("gate_d91332b_qnx_target_2026-12-10.txt", "gate_*_qnx_target_*.txt"),
            ("gate_%s_qnx_target_2026-12-10_r2.txt" % SHA40, "gate_*_qnx_target_*.txt"),
            ("gate_host_2026-12-05.txt", "gate_host_*.txt"),
            ("reaction_d91332b_qnx_target_2026-12-10.txt", "reaction_*_qnx_target_*.txt"),
            ("reaction_%s_qnx_target_2026-12-10_r3.txt" % SHA40, "reaction_*_qnx_target_*.txt"),
            ("sim_vs_qnx_target_2026-12-10_v2.json", "sim_vs_qnx_target_*_v2*.json"),
            ("sim_vs_qnx_target_2026-12-10_v2_r2.json", "sim_vs_qnx_target_*_v2*.json"),
            ("sim_gate_kill9_qnx_target_2026-12-10.json", "sim_gate_kill9_qnx_target_*.json"),
            ("sim_gate_kill9_qnx_target_2026-12-10_r2.json", "sim_gate_kill9_qnx_target_*.json"),
            # files already tracked keep their own entries
            ("sim_vs_qnx_target_2026-11-30.json", "sim_vs_qnx_target_2026-11-30.json"),
            ("proofs_gate_2026-11-30.txt", "proofs_gate_2026-11-30.txt"),
            ("regression_9109c79_qnx_target_2026-11-30.txt",
             "regression_9109c79_qnx_target_2026-11-30.txt"),
        ]
        for rel, want in cases:
            self.assertEqual(pat(rel), want, rel)
        self.assertIsNone(pat("gate_notes.txt"))
        pats = dict((e["pattern"], e) for e in ri.DESCRIPTIONS)
        for p, topic, env in (("gate_host_*.txt", "loop", (ri.MAC, ri.VM)),
                              ("gate_*_qnx_target_*.txt", "loop", (ri.QNX,)),
                              ("reaction_*_qnx_target_*.txt", "loop", (ri.QNX,)),
                              ("sim_vs_qnx_target_*_v2*.json", "sim", (ri.QNX, ri.VM)),
                              ("sim_gate_kill9_qnx_target_*.json", "sim", (ri.QNX, ri.VM))):
            # optional: absent today, so --check on the current tree is unchanged
            self.assertTrue(pats[p]["optional"], p)
            self.assertEqual((pats[p]["topic"], pats[p]["env"]), (topic, env), p)

    def test_new_family_headlines(self):
        def heads(rel, text):
            return [ri.headline(s, text) for s in ri.find_entry(rel, ri.DESCRIPTIONS)["headlines"]]
        self.assertEqual(heads("gate_d91332b_qnx_target_2026-12-10.txt", GATE_TXT), [
            "GATE_TEST 10/10 PASS",
            "T3 kill9 trials=3 pass=3 close_abrupt=3 lease=0 zero_ticks_since_frame_max=1 | PASS",
            "# TIMING-CLEAN (llama-server stopped at every check of this run)"])
        failed = GATE_TXT.replace("GATE_TEST 10/10 PASS", "GATE_TEST 9/10 FAIL (failing: T4)")
        self.assertEqual(heads("gate_x_qnx_target_2026-12-10.txt", failed)[0],
                         "GATE_TEST 9/10 FAIL (failing: T4)")
        r = heads("reaction_d91332b_qnx_target_2026-12-10.txt", REACTION_TXT)
        self.assertTrue(r[0].startswith("REACTION n=60 valid=58 zone_zero=58 "), r)
        self.assertTrue(r[1].startswith("# NOT TIMING-CLEAN: llama-server running"), r)
        self.assertEqual(heads("gate_host_2026-12-05.txt", GATE_HOST_TXT),
                         ["GATE 315/315 checks passed", "GATE_HOST 28/28 PASS"])
        self.assertEqual(heads("sim_vs_qnx_target_2026-12-10_v2.json", json.dumps(SIM5_JSON)), [
            'result = "PASS"', "summaries[scenario=scene_text].collisions = 0",
            "summaries[scenario=scene_text].plant_timeouts = 1"])
        self.assertEqual(heads("sim_gate_kill9_qnx_target_2026-12-10.json", json.dumps(KILL9_JSON)),
                         ['result = "PASS"', 'latch_reason = "CLOSE_ABRUPT"', "collisions = 0"])
        # a scenario without a summary is a NO-MATCH for --check, not a silent gap
        broken = dict(SIM5_JSON, summaries=[{"scenario": "scene_text", "error": "no summary"}])
        self.assertIsNone(heads("sim_vs_qnx_target_2026-12-10_v2.json", json.dumps(broken))[1])
        self.assertIsNone(heads("gate_host_2026-12-05.txt", "GATE_HOST could not run\n")[0])

    def test_write_and_check_list_them_when_they_appear(self):
        d = tempfile.mkdtemp(prefix="rg_results_index_gate_")
        try:
            files = {"gate_d91332b_qnx_target_2026-12-10.txt": GATE_TXT,
                     "gate_d91332b_qnx_target_2026-12-10_r2.txt": GATE_TXT,
                     "reaction_d91332b_qnx_target_2026-12-10.txt": REACTION_TXT,
                     "gate_host_2026-12-05.txt": GATE_HOST_TXT,
                     "sim_vs_qnx_target_2026-12-10_v2.json": json.dumps(SIM5_JSON),
                     "sim_gate_kill9_qnx_target_2026-12-10.json": json.dumps(KILL9_JSON)}
            for name, text in files.items():
                with open(os.path.join(d, name), "w") as f:
                    f.write(text)
            items, undescribed, problems, _ = ri.collect(d, use_git=False)
            self.assertEqual((undescribed, problems), ([], []))
            self.assertEqual(sorted(f for it in items for f in it["files"]), sorted(files))
            out, err = io.StringIO(), io.StringIO()
            old_out, old_err = sys.stdout, sys.stderr
            sys.stdout, sys.stderr = out, err
            try:
                rc_write = ri.main(["--write", "--no-git", "--results-dir", d])
                rc_check = ri.main(["--check", "--no-git", "--results-dir", d])
            finally:
                sys.stdout, sys.stderr = old_out, old_err
            self.assertEqual((rc_write, rc_check), (0, 0), out.getvalue())
            # 2 gate files x 3 headlines, reaction 2, gate_host 2, sim5 3, kill9 3
            self.assertIn("RESULTS_INDEX CHECK OK: 6 files listed, all described, 16 headlines match",
                          out.getvalue())
            with open(os.path.join(d, "README.md")) as f:
                text = f.read()
            loop, sim = text.index("## 1. Control loop"), text.index("## 5. Simulations")
            for name in files:
                pos = text.index("[`%s`](%s)" % (name, name))
                self.assertTrue(loop < pos < sim if name.startswith(("gate_", "reaction_"))
                                else pos > sim, name)
            self.assertIn("| QNX 8.0 target (QSTI in QEMU) + build VM (Linux) |", text)
            self.assertIn("`GATE_TEST 10/10 PASS`<br>`T3 kill9 ", text)
            self.assertNotIn("## Not yet described", text)
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_run_folder_routes_above_the_gate_family(self):
        # fnmatch's * also matches "/": "gate_*_qnx_target_*.txt" would claim the run folder's
        # README.txt, so the folder's own entries must come first
        def pat(rel):
            e = ri.find_entry(rel, ri.DESCRIPTIONS)
            return e and e["pattern"]
        self.assertTrue(fnmatch.fnmatchcase(RUN_DIR + "README.txt", "gate_*_qnx_target_*.txt"))
        for name, want in (("README.txt", "gate_*_qnx_target_*_runs/README.txt"),
                           ("sim5_none.csv", "gate_*_qnx_target_*_runs/sim5_*.csv"),
                           ("sim5_lying_cert.csv", "gate_*_qnx_target_*_runs/sim5_*.csv"),
                           ("kill9.csv", "gate_*_qnx_target_*_runs/kill9.csv"),
                           ("SHA256SUMS", "gate_*_qnx_target_*_runs/SHA256SUMS")):
            self.assertEqual(pat(RUN_DIR + name), want, name)
            self.assertEqual(ri.find_entry(RUN_DIR + name, ri.DESCRIPTIONS)["topic"], "sim")
        self.assertIsNone(pat(RUN_DIR + "notes.md"))
        self.assertEqual(pat("gate_d91332b_qnx_target_2026-12-10.txt"), "gate_*_qnx_target_*.txt")

    def test_run_folder_headlines(self):
        def heads(name, text):
            return [ri.headline(s, text)
                    for s in ri.find_entry(RUN_DIR + name, ri.DESCRIPTIONS)["headlines"]]
        want = ['… "summary": {"scenario": "scene_text", "guard": "on", "steps": 450, '
                '"collisions": 0, "collision_steps": 0, "min_distance_m": 0.887, '
                '"goals_reached": 1, "keepout_steps": 0',
                '… "non_accept_by_reason": {"CLAMP/ZONE_LIMIT": 65, "REJECT/UNTRUSTED_SOURCE": 320}',
                '… "plant_timeouts": 0, "plant_valid_expired": 0, "gate_latched_substeps": 0, '
                '"motor_rx": 4499']
        self.assertEqual(heads("sim5_scene_text.csv", RUN_CSV), want)
        self.assertEqual(heads("kill9.csv", RUN_CSV), want)
        for h in want:
            self.assertLessEqual(len(h), ri.MAX_LINE + 2)
            self.assertIn(h[2:], RUN_CSV)
        # summary keys in another order: a NO-MATCH for --check, not a silent gap
        moved = RUN_CSV.replace('"collisions": 0, "collision_steps": 0',
                                '"collision_steps": 0, "collisions": 0')
        self.assertIsNone(heads("sim5_scene_text.csv", moved)[0])
        readme = ("title\n\nRun: tools/gate_test.sh --all, run id 1210080000, binaries built from "
                  "commit d91332b\nUTC 2026-12-10T08:00:00Z .. 2026-12-10T08:12:00Z\n")
        self.assertEqual(heads("README.txt", readme), readme.splitlines()[2:4])
        sums = "%s  kill9.csv\n%s  sim5_none.csv\n" % ("a" * 64, "b" * 64)
        self.assertEqual(heads("SHA256SUMS", sums), ["a" * 64 + "  kill9.csv"])


class TestLinesAndDirs(FixtureCase):
    def test_regex_headline_is_one_physical_line(self):
        self.assertEqual(ri.headline(ri.rx(r"^\s*VECTORS \d+/\d+ match"),
                                     "# header\n\n  VECTORS 109/109 match\n"),
                         "VECTORS 109/109 match")
        self.assertEqual(ri.headline(ri.rx(r"^\s*bitflip\s+decisions="),
                                     "== redteam\n   \n  bitflip   decisions= 2000 x\n"),
                         "bitflip   decisions= 2000 x")
        # \s+ must not join two physical lines
        self.assertIsNone(ri.headline(ri.rx(r"^\s*rg_guardd self-check\s+ctl_prio_bad="),
                                      "rg_guardd self-check\n ctl_prio_bad=1\n"))
        # a match on blank text only is no match
        self.assertIsNone(ri.headline(ri.rx(r"^\s*$"), "a\n\n   \nb\n"))
        self.assertIsNone(ri.headline(ri.rx(r"\s*", span=True), "\n  \n"))
        # fixture file with a blank line before the matched line
        self.write("vec_target.txt", "# header\n\n  VECTORS 109/109 match\n\n"
                                     "# RESULT: 7 passed, 0 failed\n")
        items, _, problems, _ = self.collect()
        self.assertEqual(problems, [])
        heads = dict((it["files"][0], it["headlines"]) for it in items)["vec_target.txt"]
        self.assertEqual(heads, ["VECTORS 109/109 match", "# RESULT: 7 passed, 0 failed"])
        self.assertNotIn("``", ri.render(items))

    def test_common_dir_of_nested_files(self):
        self.assertEqual(ri._common_dir(["d/a.sh", "d/logs/b.log", "d/logs/g/c.log"]), "d")
        self.assertEqual(ri._common_dir(["d/e/a", "d/e/b"]), "d/e")
        self.assertEqual(ri._common_dir(["a.txt", "d/b.txt"]), "")
        for i in range(7):
            self.write("ai_traces/logs/deep/t%d.csv" % i, "x\n")
        items, undescribed, _, _ = self.collect()
        self.assertIn("(9 files)`](ai_traces/)", ri.render(items, undescribed))


if __name__ == "__main__":
    unittest.main()
