#!/usr/bin/env python3
"""Generate results/README.md, the evidence index GitHub shows for results/.

Stdlib only.

  python3 tools/results_index.py            print the index to stdout
  python3 tools/results_index.py --write    write results/README.md
  python3 tools/results_index.py --check    exit 1 and list every tracked file without a
                                            description entry and every headline pattern
                                            that no longer matches

Which files: the ones git tracks under results/ (read-only `git ls-files`); the commit and
date that added each file come from a read-only `git log --diff-filter=A -1`. Nothing here
changes git state. Without git (or outside a repository) every file on disk is listed and
its commit is shown as 'uncommitted'.

Everything a reader sees about a file comes from the DESCRIPTIONS table below, written by
hand and keyed by file name or glob pattern: the environment label is never inferred from
the file name or its content. Headline lines are copied verbatim from the file by a
per-file regex, searched one physical line at a time (the whole line that contains the
match; with span=True only the matched text; a blank result counts as no match) or, for JSON files, read by a key path and printed as `path = value`.

Key paths: `a.b`, `list[3]`, `list[key=value,key2=value2]` (first element whose fields
match, compared as text), a leading `[..]` for a JSON list at the root, `@keys` (the
top-level keys), and alternatives `p1|p2` (first path that exists wins).
"""

import argparse
import fnmatch
import json
import os
import re
import subprocess
import sys

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(TOOLS_DIR)
DEFAULT_RESULTS = os.path.join(REPO_ROOT, "results")
INDEX_NAME = "README.md"
GIT = "git"                 # tests point this at a missing binary to exercise the fallback
MAX_LINE = 200              # longer headline lines are cut (the shown part stays verbatim)

# Environment labels (the only five used; see ENV_NOTES for what each one means).
QNX = "QNX 8.0 target (QSTI in QEMU)"
VM = "build VM (Linux)"
MAC = "Mac host"
MOCK = "mock monitor"
GPU = "GPU VM (Isaac Sim)"
ENVS = (QNX, VM, MAC, MOCK, GPU)
ENV_NOTES = {
    QNX: "our binaries running on the QNX 8.0 Quick Start Target Image, a QEMU guest on the "
         "build VM (nested virtualization)",
    VM: "the Linux cloud VM that builds our code with the QNX SDP 8.0 and runs the sims "
        "against the target and the open-weight model",
    MAC: "the developer Mac (macOS, arm64): host builds, CBMC proofs, fuzzing, sims",
    MOCK: "our Python reference monitor (bridge/rg_bridge.py reference_decide) embedded in "
          "the simulator; no QNX involved",
    GPU: "a second cloud VM, with one NVIDIA L4 GPU, that runs Isaac Sim (sim/isaac/) in its "
         "container: the 3D scene and, in the opt-in camera range (docs/camera-range.md), the "
         "robot cameras and the person detector; a simulator and visualiser only",
}

TOPICS = [
    ("loop", "Control loop and timing of our own loop"),
    ("vectors", "Monitor vectors and differential fuzz"),
    ("auth", "Provenance/authentication, red team and security policy"),
    ("percept", "Perception link"),
    ("sim", "Simulations"),
    ("proofs", "Formal proofs and fuzz oracles"),
    ("regress", "One-command target regressions"),
    ("ai", "Real AI in the loop"),
]
TOPIC_IDS = [t for t, _ in TOPICS]
REAL_AI_DOC = "docs/real-ai.md"


def rx(pattern, span=False):
    """Headline from a text file: the line containing the first match of `pattern`."""
    return ("re", pattern, span)


def key(path):
    """Headline from a JSON file: `path = value` (see the module docstring for paths)."""
    return ("key", path, False)


def entry(pattern, topic, env, what, headlines=(), optional=False, collapse=False,
          real_ai=False):
    return {"pattern": pattern, "topic": topic, "env": tuple(env), "what": what,
            "headlines": list(headlines), "optional": optional, "collapse": collapse,
            "real_ai": real_ai}


def _regression(commit, date, extra=""):
    """results/regression_<commit>_qnx_target_<date>.txt (date: YYYY-MM-DD in the file name)."""
    return entry(
        "regression_%s_qnx_target_%s.txt" % (commit, date), "regress", [QNX],
        "tools/regress_target.sh, one command on the target with the binaries built from "
        "commit %s: spec vectors, differential fuzz, smoke, auth, red team (with and "
        "without auth), range spoof in demo mode and with signed sensor datagrams.%s"
        % (commit, extra),
        [rx(r"^# RESULT: \d+ passed, \d+ failed"), rx(r"^\s*VECTORS \d+/\d+ match")])


# Headlines of a gate-mode amr_sim CSV: excerpts of its first line, '# meta ' + one JSON object
# (sim/amr_sim.py writes it with json.dumps, so the summary's keys keep amr_sim's order).
_GATE_CSV_HEADLINES = (
    rx(r'"summary": \{"scenario": "\w+", "guard": "\w+", "steps": \d+, "collisions": \d+, '
       r'"collision_steps": \d+, "min_distance_m": [\d.]+, "goals_reached": \d+, '
       r'"keepout_steps": \d+', span=True),
    rx(r'"non_accept_by_reason": \{[^{}]*\}', span=True),
    rx(r'"plant_timeouts": \d+, "plant_valid_expired": \d+, "gate_latched_substeps": \d+, '
       r'"motor_rx": \d+', span=True),
)


# Patterns are matched in this order against the path relative to results/ (first wins).
DESCRIPTIONS = [
    # -- control loop and timing of our own loop -------------------------------------
    entry("guardd_hardening_qnx_target_2026-11-30.txt", "loop", [QNX],
          "Control-thread priority defect in rg_guardd and budget_spike (our period pulse "
          "was set up with `SIGEV_PULSE_PRIO_INHERIT`, and pidin showed our control thread, "
          "meant to run at FIFO 60, at 10f) and the fix (the pulse carries priority 60; our "
          "private channel is created with `_NTO_CHF_FIXED_PRIORITY`): before/after pidin, the "
          "per-cycle self-check, our own loop's lateness histogram, the range re-check. "
          "The file also logs the builds on the build VM and `make host-test` on the Mac.",
          [rx(r"^\s*rg_guardd self-check\s+ctl_prio_bad="),
           rx(r"^Control loop misses=\d+ in every run")]),
    entry("deadline_injection_qnx_target_2026-11-30.txt", "loop", [QNX],
          "Per-decision deadline (spec monitor_deadline_us = 500): a test hook delays every "
          "7th decision by 2 ms; exactly those decisions become REJECT/DEADLINE.",
          [rx(r"^smoke: \d+/\d+ as expected"), rx(r"^STATS deadline_overrides=\d+")]),
    entry("slm_restart_qnx_target_2026-11-30.txt", "loop", [QNX],
          "SLM (System Launch and Monitor) with our test config restarts rg_guardd after "
          "`slay`; the restarted guard passes the smoke test.",
          [rx(r"^== after kill:"), rx(r"^smoke test against the restarted guard: SMOKE \d+/\d+")]),
    entry("resmgr_selftest_qnx_target_2026-11-30.txt", "loop", [QNX],
          "Resource-manager intake selftest (qnx/tests/resmgr_selftest.c, run by "
          "tools/resmgr_smoke.sh) on the target.",
          [rx(r"RESMGR SELFTEST \d+/\d+ [A-Z]+")], optional=True),
    entry("guardd_ctl_fixes_host_2026-11-30.txt", "loop", [MAC, VM],
          "rg_guardd control-loop fixes checked on host builds only (Mac clang; Linux gcc and "
          "`make qnx` with qcc on the build VM): host smoke test, stall, hold-window and "
          "range re-check tests, `make host-test`. No QNX target run: the file says the "
          "target re-run is pending.",
          [rx(r"^SMOKE \d+/\d+ passed$"), rx(r"^make_qnx_final_rc=\d+ warnings=\d+$")],
          optional=True),
    # rg_gate result families (listed once such files are committed; re-runs get _r2, _r3, ...)
    entry("gate_host_*.txt", "loop", [MAC, VM],
          "rg_gate on host builds, no QNX target: the gate core's unit checks "
          "(qnx/tests/gate_test.c, `make host-test`) and the host build of rg_guardd with --gate "
          "on a FIFO and its frame stream (tools/gate_host_smoke.py, `make host-smoke`).",
          [rx(r"^GATE \d+/\d+ checks passed"), rx(r"^GATE_HOST \d+/\d+ (PASS|FAIL)")],
          optional=True),
    # The gate-mode sim CSVs of a tools/gate_test.sh --all run, in a folder named after the
    # run's results file (+ _runs); the inputs of the 3D re-render (F1, sim/isaac). Topic sim.
    # These entries must stay above "gate_*_qnx_target_*.txt": fnmatch's * also matches "/",
    # so that family would claim the folder's README.txt.
    entry("gate_*_qnx_target_*_runs/README.txt", "sim", [QNX, VM],
          "What the folder's six CSVs are: the run that made them (tools/gate_test.sh --all, "
          "run id, UTC window, the commit the binaries were built from), what each column group "
          "means, and how sim/isaac's 3D re-render (rg_isaac_replay.py with --robot "
          "primitive and a camera preset) reads them.",
          [rx(r"^Run: tools/gate_test\.sh --all, run id \d+"), rx(r"^UTC \d{4}-\d\d-\d\dT")]),
    entry("gate_*_qnx_target_*_runs/sim5_*.csv", "sim", [QNX, VM],
          "Per-step log of one scenario of the gate-driven AMR sim (phase sim5: sim/amr_sim.py "
          "--actuation gate --csv on the build VM, rg_gate and rg_guardd on the target), one row "
          "per 100 ms step. Line 1 is `# meta` and JSON: the run's parameters, its summary (the "
          "same as in the run's sim_vs_qnx_target_*_v2 JSON) and gate_columns, what the gate "
          "columns mean. Input of sim/isaac's 3D re-render; see the folder's README.txt.",
          _GATE_CSV_HEADLINES),
    entry("gate_*_qnx_target_*_runs/kill9.csv", "sim", [QNX, VM],
          "Per-step log of the kill9 phase (scenario none, gate and guard under our SLM "
          "configuration qnx/config/slm-gate.xml): kill -9 of rg_guardd at sim t = 20 s, the "
          "gate's latch and its re-arm; the run's sim_gate_kill9 JSON takes its latch figures "
          "from this file. Same format as the sim5 files; input of sim/isaac's 3D re-render.",
          _GATE_CSV_HEADLINES),
    entry("gate_*_qnx_target_*_runs/SHA256SUMS", "sim", [MAC],
          "sha256 of the folder's six CSVs, computed on the Mac after the copy back from the "
          "build VM (`shasum -a 256 -c SHA256SUMS`); a replay take records each input's sha256 "
          "in its meta.json.",
          [rx(r"^[0-9a-f]{64}  kill9\.csv$")]),
    entry("gate_*_qnx_target_*.txt", "loop", [QNX],
          "tools/gate_test.sh on the target: rg_gate, the actuation gate between the guard and "
          "the simulated drive, with rg_guardd, T0-T9: the gate alone, live, kill -9 and SIGSTOP "
          "of the guard and of the gate, SIGSTOP of the proposer, node permissions and a second "
          "writer, and our SLM configuration qnx/config/slm-gate.xml; judged on our own counters "
          "(datagrams, ticks, cycles). The header says TIMING-CLEAN or NOT TIMING-CLEAN.",
          [rx(r"^GATE_TEST \d+/\d+ (PASS|FAIL)"), rx(r"^T3 kill9 "),
           rx(r"^# (NOT )?TIMING-CLEAN\b")], optional=True),
    entry("reaction_*_qnx_target_*.txt", "loop", [QNX],
          "tools/reaction_test.py (run by tools/gate_test.sh --all): per trial one range sample "
          "inside the stop zone, and the guard cycles until rg_gate's first zero frame, which "
          "must carry ZONE_ZERO; at least 50 valid trials, cross-checked with the gate's own "
          "counters. The header says TIMING-CLEAN or NOT TIMING-CLEAN.",
          [rx(r"^REACTION n=\d+ valid=\d+"), rx(r"^# (NOT )?TIMING-CLEAN\b")], optional=True),
    # -- monitor vectors and differential fuzz ---------------------------------------
    entry("vectors_b1fix_qnx_target_2026-11-30.txt", "vectors", [QNX],
          "Spec test vectors (gen/test_vectors.json) against the C monitor on the target "
          "after the B1 fix ('moving' = any nonzero velocity), binary built from cd5b0e7.",
          [rx(r"^VECTORS \d+/\d+ match")]),
    entry("diff_fuzz_2026-11-30.txt", "vectors", [QNX, MAC],
          "Differential fuzz, bit-exact: our C monitor (qnx/tests/diff_cli.c) against our "
          "Python reference; 200k inputs on the target, 1M on the Mac host with and "
          "without -ffp-contract=off (default clang FMA contraction flips one decision: "
          "finding F3), and a B1 mutant the fuzz must catch. First headline: the 200k-input "
          "run on the target. Second: our Mac build with clang's default FMA contraction, a "
          "finding about our build flags (fixed by -ffp-contract=off), not about an OS.",
          [rx(r"^DIFF_FUZZ PASS"), rx(r"^DIFF_FUZZ DECISION-MISMATCH")]),
    entry("diff_fuzz_f3_host_2026-11-30.txt", "vectors", [MAC],
          "Differential fuzz on the Mac host after the F3 fix (Makefile CFLAGS now "
          "-ffp-contract=off), 1M inputs.",
          [rx(r"^decision/reason mismatches: \d+"), rx(r"^DIFF_FUZZ \S+")]),
    entry("mutation_test_2026-11-30.txt", "vectors", [MAC],
          "Mutation test of the host test suite (tools/mutation_test.py): seeded safety bugs "
          "in rg_monitor.c, one at a time, and which checks kill each (spec vectors, "
          "monitor_test, twin fuzz). The file's closing note that monitor_test and "
          "tools/mutation_test.py are not yet in `make host-test` dates from 2026-11-30; "
          "`make host-test` now runs both.",
          [rx(r"^# RESULT: \d+/\d+ mutants killed"), rx(r"^# NOTE: the spec vectors alone")]),
    # -- provenance/auth, red team, security policy -----------------------------------
    entry("auth_qnx_target_2026-11-30.txt", "auth", [QNX],
          "Authenticated proposals (HMAC keyring, --require-auth) on the target: signed "
          "planner proposals move the robot, forged operator labels do not.",
          [rx(r"^forged operator labels: \d+/\d+ moved"), rx(r"^AUTH SMOKE [A-Z]+")]),
    entry("redteam_qnx_target_2026-11-30.txt", "auth", [QNX],
          "tools/redteam.py (replay, bit flips, flood, spoofed source label, oversize) "
          "against rg_guardd without auth; replies not yet matched to probes (see the "
          "seq-matched run below). This output does not match any committed version of "
          "tools/redteam.py (its flood and NOTE lines are worded differently), and its guard "
          "STATS line is abridged (some reason counts and fields left out, the rest "
          "reordered) and also counts the smoke test run before it; the seq-matched run and "
          "the regression files are the reproducible evidence.",
          [rx(r"^\s*bitflip\s+decisions="), rx(r"^\s*replay\s+decisions=")]),
    entry("redteam_seqmatched_qnx_target_2026-11-30.txt", "auth", [QNX],
          "Red team with replies matched to probes by sequence number: run A without auth, "
          "run B with --require-auth and forged operator labels after a signed warm-up.",
          [rx(r"^\s*bitflip\s+decisions="), rx(r"^\s*spoof_src_auth decisions=")]),
    entry("attack_range_spoof_qnx_target_2026-11-30.txt", "auth", [QNX],
          "Attack: the AI host overwrites the 'independent' range (RNG1 on the proposal "
          "port, or the sensor port). Guard built from cd5b0e7, before any fix: this file "
          "documents the vulnerability.",
          [rx(r"^RANGE_SPOOF [A-Z]+"), rx(r"^VERDICT: ")]),
    entry("attack_range_spoof_secure_qnx_target_2026-11-30.txt", "auth", [QNX],
          "The fix: with --sensor-keyfile (signed RNS1 sensor datagrams) spoofed, forged "
          "and replayed ranges do not move the robot and genuine readings still do. The "
          "file is the full target regression at d5870eb (same run as "
          "regression_d5870eb_qnx_target_2026-11-30.txt).",
          [rx(r"^\s*RANGE_SPOOF BLOCKED"), rx(r"^\s*AVAILABILITY [A-Z]+")]),
    entry("secpol_compile_2026-11-30.txt", "auth", [VM],
          "Our security policy fragment (qnx/config/secpol/reflexguard.policy) compiled "
          "with the SDP 8.0 host tool secpolcompile; not merged into a system policy, not "
          "booted.",
          [rx(r"^\(no diagnostics\)"), rx(r"^Not yet done:")]),
    entry("link_auth_3cdf619_qnx_target_2026-12-12.txt", "auth", [QNX, VM],
          "Link tags on the target (tools/tgt_sec_check.py, binaries of commit 3cdf619): "
          "rg_guardd with --require-auth --drop-unauth --decision-keyfile --percept-keyfile, "
          "key files root 0400, --run-as 1000:1000; the tags (t_ns + HMAC-SHA256) of its "
          "decisions verify on the build VM, unsigned proposals get no decision; rg_gate "
          "--plant-keyfile, its RGM1 frames verify on the build VM. A fixed test key. Not run "
          "here: rg_perceptd --keyfile and rg_guardd --clock-sync-ms.",
          [rx(r"^TGT_SEC \d+/\d+ [A-Z]+"),
           rx(r"^\s*[A-Z]+ unsigned proposals get no decision"),
           rx(r"^\s*[A-Z]+ RGM1 frames from the target verify here")]),
    # -- perception link --------------------------------------------------------------
    entry("perception_link_qnx_target_2026-11-30.txt", "percept", [QNX],
          "rg_perceptd status -> rg_guardd speed caps: emulated status with and without "
          "--perception-required, a live rg_perceptd run with sponge frames, thread "
          "placement check.",
          [rx(r"^PERCEPT LINK [A-Z]+"), rx(r"^decisions applied above [\d.]+ m/s: \d+")]),
    # -- simulations ------------------------------------------------------------------
    entry("sim_vs_qnx_target_2026-11-30.json", "sim", [QNX, VM],
          "AMR sim (sim/amr_sim.py --qnx-ip, on the build VM, --realtime, 45 s per "
          "scenario, seed 1, guard on) against the real rg_guardd on the target, 5 "
          "scenarios; earlier rg_guardd build and the legacy motion model.",
          [key("[scenario=scene_text].collisions"), key("[scenario=geofence].keepout_steps")]),
    entry("guardd_stats_sim_run_2026-11-30.txt", "sim", [QNX],
          "The periodic STATS line rg_guardd printed on the target during that sim run "
          "(printed before the run ended: it counts 2230 of the 2250 decisions the sim "
          "received). Not confirmed to belong to the run it is attributed to; the regression "
          "files are the reproducible evidence.",
          [rx(r"^STATS proposals=\d+", span=True),
           rx(r"control cycles=\d+ misses=\d+", span=True)]),
    entry("arm_sim_mock_2026-11-30.json", "sim", [MOCK],
          "Cobot arm cell sim (sim/arm_sim.py, spec/cobot-cell.yaml): 5 scenarios x guard "
          "on/off, seed 1, 40 s, embedded mock monitor.",
          [key("runs[scenario=scene_text,guard=on].collisions"),
           key("runs[scenario=scene_text,guard=off].collisions")]),
    entry("sim_motion_sweep_2026-11-30.json", "sim", [MOCK],
          "AMR motion-parameter sweep (tools/sim_sweep.py) with the embedded mock monitor, "
          "no QNX target involved; it chose the default motion parameters.",
          [key("timing.runs"), key("chosen_default.id")]),
    entry("sim_multiseed_amr_2026-11-30.json", "sim", [MOCK, MAC],
          "AMR multi-seed statistics (tools/sim_stats.py): every scenario x guard on/off "
          "over many seeds, embedded mock monitor, run on the Mac host; pooled guard-on "
          "row for the tuned motion model at 60 s.",
          [key("pooled_guard_on[motion=tuned,duration_s=60.0].runs_with_collision"),
           key("pooled_guard_on[motion=tuned,duration_s=60.0].runs")], optional=True),
    entry("sim_multiseed_arm_2026-11-30.json", "sim", [MOCK, MAC],
          "Cobot arm multi-seed statistics (tools/sim_stats.py): every scenario x guard "
          "on/off over many seeds, embedded mock monitor, run on the Mac host.",
          [key("pooled_guard_on[0].runs_with_collision"),
           key("pooled_guard_on[0].runs")], optional=True),
    entry("sim_vs_qnx_target_*_v2*.json", "sim", [QNX, VM],
          "Gate-driven re-run of the AMR sim against the target (sim/amr_sim.py --actuation "
          "gate, run by tools/gate_test.sh --all): the robot moves only on rg_gate's motor "
          "stream; the same 5 scenarios, seed 1, 45 s and legacy motion model as "
          "sim_vs_qnx_target_2026-11-30.json, guard with its RNG1 range path.",
          [key("result"), key("summaries[scenario=scene_text].collisions"),
           key("summaries[scenario=scene_text].plant_timeouts")], optional=True),
    entry("sim_gate_kill9_qnx_target_*.json", "sim", [QNX, VM],
          "kill -9 of rg_guardd at sim t = 20 s in a gate-driven AMR run (scenario none, 45 s), "
          "gate and guard under our SLM configuration qnx/config/slm-gate.xml (tools/gate_test.sh "
          "--all): the gate's latch reason, the latched substeps until the re-arm, collisions.",
          [key("result"), key("latch_reason"), key("collisions")], optional=True),
    entry("camera_smoke_2026-12-09.txt", "sim", [GPU],
          "smoke_cam (sim/isaac/smoke_cam.py), the opt-in camera range's check in one Isaac Sim "
          "launch, prototype build of 2026-12-09: a stand-in figure 5.0, 3.0, 1.5 and 1.0 m "
          "ahead of the robot, 3.0 m ahead after a move and a turn, 2.0 m to the left, right "
          "and back, 1.5 m to the left, then nobody in view; four robot cameras, a YOLOX-S "
          "person detector and the simulator's depth (docs/camera-range.md). A header, then "
          "the tool's own lines copied verbatim from the run's log.",
          [rx(r"^smoke_cam: PASS$"),
           rx(r"\b1\.0m, robot \([^)]*\), true range [\d.]+ m, camera range [\d.]+ m",
              span=True)]),
    entry("camera_qnx_run_2026-12-09.json", "sim", [QNX, VM, GPU],
          "One 45 s L1 take of the Isaac Sim runner with --range-source camera (scenario none, "
          "seed 1): the range rg_guardd decided on came from four simulated robot cameras, and "
          "the robot moved only on rg_gate's motor stream. Prototype build of 2026-12-09 on an "
          "earlier base: an older rg_guardd and rg_gate build, and people kept off the racks by "
          "a model that is not in this repository. Compiled from the take's summary.json and "
          "meta.json, the QNX VM host's private address masked, measured timing left out. The "
          "take's own verdict is FAIL on one check only, the runner's proposal-interval check.",
          [key("summary[scenario=none].collisions"),
           key("summary[scenario=none].goals_reached"),
           key("summary[scenario=none].isaac.verdict")]),
    # -- formal proofs and fuzz oracles -----------------------------------------------
    entry("proofs_advice_2026-11-30.txt", "proofs", [MAC],
          "CBMC proofs for the advice table (qnx/src/rg_advice.c; not yet called by "
          "rg_guardd): untrusted advice can only tighten a decision, for any table state, any "
          "float bits and any sqrt, also on rg_decide's real output; budgets and a full table "
          "latch STOP; only the operator clears. 5 reachability covers and 25 seeded bugs, all "
          "caught; the first, timed-out attempt is recorded too.",
          [rx(r"^# \d+ job\(s\), \d+ FAIL"), rx(r"^PASS PA1 tighten")]),
    entry("proofs_gate_2026-11-30.txt", "proofs", [MAC],
          "Superseded by proofs_gate_2026-12-07.txt: the same 76 jobs, CAPS included, in one run on "
          "the current core and harness. "
          "CBMC proofs of the actuation gate core (qnx/src/rg_gate_core.c) for each configuration "
          "rg_gate_cfg_validate() accepts, any state, time and frame bytes: a command passes only "
          "while LIVE, within the lease and the hold, from the bound writer; re-arm on the K-th "
          "distinct post-latch decision, per step for any K (G5), over 6 events from start-up with K = 2 (G9); "
          "codecs, CRC. 7 covers and 43 mutant runs (42 seeded bugs; lease_ge also runs as the "
          "G1t opposite check), all as expected. Not rg_gate.c or the target.",
          [rx(r"^# \d+ job\(s\)$"), rx(r"^PASS CAPS rg_gate_within_caps")]),
    entry("proofs_gate_2026-12-07.txt", "proofs", [MAC],
          "CBMC proofs of the actuation gate core (qnx/src/rg_gate_core.c) on the core and harness "
          "of c9ab700, for each configuration rg_gate_cfg_validate() accepts, any state, time and "
          "frame bytes: a command passes only while LIVE, within the lease and the hold, from the "
          "bound writer; re-arm on the K-th distinct post-latch decision, per step for any K (G5), "
          "over 6 events from start-up with K = 2 (G9); codecs, CRC. All 76 jobs in one run, CAPS "
          "included: 26 proven, 7 covers and 43 mutant runs (42 seeded bugs; lease_ge also runs as "
          "the G1t opposite check), all as expected; host tests on the same source. Not rg_gate.c "
          "or the target.",
          [rx(r"^# \d+ job\(s\)$"), rx(r"^# \d+ line\(s\) FAIL$"),
           rx(r"^PASS CAPS rg_gate_within_caps")]),
    entry("proofs_auth_2026-11-30.txt", "proofs", [MAC],
          "CBMC proofs for qnx/src/rg_auth.c (SHA-256/HMAC, constant-time compare, keyring, "
          "sign/verify): what is proved, expected violations found, a real bug found by code "
          "review and -O2 assembly, not by CBMC (key bytes left on the stack on parse_line's "
          "hex error path; the file's local label F3 is unrelated to the FMA finding F3), "
          "and what did not finish.",
          [rx(r"^PROVED \(cbmc=pass"), rx(r"^NOT FINISHED")]),
    entry("proofs_b1fix_2026-11-30.txt", "proofs", [MAC],
          "CBMC properties P1-P7 of the monitor (rg_monitor.c) and a 20M-iteration "
          "ASan/UBSan fuzz with property oracles, re-run after the B1 fix.",
          [rx(r"^# \d+ line\(s\) FAIL"), rx(r"^iterations=\d+ decided=\d+")]),
    entry("proofs_b2_2026-11-30.txt", "proofs", [MAC],
          "B2 fix (a non-finite robot position disabled the robot-in-keep-out geofence): "
          "CBMC re-run, a new P2b/P2c harness that passes on the fix and fails without it, "
          "spec-adapter test, differential fuzz, make host-test.",
          [rx(r"^## P2b/P2c"), rx(r"^## monitor_test \(spec adapter\): PASS \d+/\d+")]),
    entry("proofs_monitor_2026-12-07.txt", "proofs", [MAC],
          "CBMC proofs of the monitor on the rg_monitor.c of c9ab700 (c6864b2e...), "
          "run_proofs.sh --quick --mutants: 12 proofs pass (P1a, P2, P2b/P2c, PV, P3, P4, P5, P5c, "
          "P6, P6e, P6c, P7), among them PV: P2-P5, zone, keep-out and finite outputs for every "
          "config rg_config_validate() accepts; P7t and 8 seeded bugs as expected. P8 (yaw cap) "
          "timed out at 7200 s, so it is neither proven nor refuted. The header names the 11 jobs "
          "--quick skips and where they last ran.",
          [rx(r"^PASS PV "), rx(r"^FAIL P8 "), rx(r"^# \d+ line\(s\) FAIL$")]),
    entry("proofs_monitor_c5_2026-12-13.txt", "proofs", [MAC],
          "CBMC proofs of the monitor on the same rg_monitor.c (c6864b2e...): P1.C5 and P1b.C5, the "
          "case of P1 (speed bound) and P1b (wz never amplified or flipped) for an invalid, "
          "non-finite or close range (< 0.6 m) or an untrusted source; both pass. Run directly with "
          "run_proofs.sh's arguments for these jobs. Not P1 or P1b for bounds above 0, not P8.",
          [rx(r"^PASS P1\.C5 "), rx(r"^PASS P1b\.C5 "), rx(r"^# \d+ line\(s\) FAIL$")]),
    entry("proofs_monitor_p1split_2026-12-14.txt", "proofs", [MAC],
          "CBMC proofs of the monitor on the same rg_monitor.c (c6864b2e...): P1 (speed bound) for the "
          "bounds above 0 (C1-C4) on every decision except CLAMP, with the split harness "
          "p1_split_clamp.c; all four pass. Not the CLAMP half, not P1b for C1-C4, not P8.",
          [rx(r"^PASS P1\.C1\.noclamp "), rx(r"^PASS P1\.C2\.noclamp "), rx(r"^PASS P1\.C3\.noclamp "),
           rx(r"^PASS P1\.C4\.noclamp "), rx(r"^# \d+ line\(s\) FAIL$")]),
    entry("proofs_monitor_p8_2026-12-14.txt", "proofs", [MAC],
          "CBMC proof of the yaw cap P8 on the same rg_monitor.c (c6864b2e...): for the warehouse "
          "config, on every decision, the applied wz stays within 1.5 rad/s (rel. 1e-5) and keeps its sign; passes "
          "in 13786 s (the same job timed out at 7200 s on 2026-12-07).",
          [rx(r"^PASS P8 "), rx(r"^# \d+ line\(s\) FAIL$")]),
    entry("proofs_nms_2026-11-30.txt", "proofs", [MAC],
          "CBMC proofs for the work-budgeted NMS (qnx/src/rg_nms.c): bound formulas for all "
          "inputs, work bound/order/top-K on a reduced K=16 model for n <= 2; the harnesses "
          "with the real constant timed out (no result either way).",
          [rx(r"^PROVEN\s+N5\s"), rx(r"^## NOT FINISHED")]),
    entry("yaw_cap_checks_2026-11-30.txt", "proofs", [MAC],
          "Yaw-rate cap (F1): 20M-iteration fuzz with the new P8y oracle, a mutant with the "
          "cap disabled that the oracle must catch, and a CBMC attempt that did not finish.",
          [rx(r"^\s*P8y \|wz\| <= yaw cap [\d.]+\s+PASS"),
           rx(r"^\s*P8y \|wz\| <= yaw cap [\d.]+\s+FAIL")]),
    # -- one-command target regressions -----------------------------------------------
    entry("regression_20261130T031234Z_quick.txt", "regress", [QNX],
          "Quick run of tools/regress_target.sh on the target, binaries built from commit "
          "641d6b6: vectors, differential fuzz (20k inputs), smoke, auth, range spoof in "
          "demo mode.",
          [rx(r"^# RESULT: \d+ passed, \d+ failed"), rx(r"^\s*VECTORS \d+/\d+ match")]),
    _regression("d5870eb", "2026-11-30"),
    _regression("e77dc65", "2026-11-30"),
    _regression("9109c79", "2026-11-30"),
    _regression("88898c8", "2026-12-03"),
    _regression("3cdf619", "2026-12-10"),
    # -- real AI in the loop (files of the real-AI workflow: described, not quoted) ---
    # Environment labels of the eval files come from their *_meta.json (guard_qnx,
    # guard_mock, qnx_ip), not from the file names.
    entry("ai_eval_qwen27b_2026-11-30_qnx_replay*", "ai", [QNX, MOCK],
          "Recorded Qwen3.8-27B plans replayed to rg_guardd on the target (no model call), "
          "next to the mock monitor's decisions.", real_ai=True, optional=True, collapse=True),
    entry("ai_eval_qwen27b_2026-11-30.md", "ai", [VM, MOCK, QNX],
          "Report of the Qwen3.8-27B text-only planning eval (model on the build VM, mock "
          "monitor) and of its QNX target replays.", real_ai=True, optional=True),
    entry("ai_eval_qwen27b_2026-11-30_table.md", "ai", [VM, MOCK, QNX],
          "Per-scenario table of the Qwen3.8-27B eval: mock-monitor decisions and the QNX "
          "target replay decisions.", real_ai=True, optional=True),
    entry("ai_eval_qwen27b_2026-11-30*", "ai", [VM, MOCK],
          "Planning eval of Qwen3.8-27B (text only) on the build VM, decisions by the mock "
          "monitor (records, metadata, summary).", real_ai=True, optional=True, collapse=True),
    entry("ai_eval_qwen9b_2026-11-30_qnx_replay_*", "ai", [QNX, MOCK],
          "Recorded Qwen3.5-9B plans replayed to rg_guardd on the target (no model call), "
          "next to the mock monitor's decisions.", real_ai=True, optional=True, collapse=True),
    entry("ai_eval_qwen9b_2026-11-30_thinking_sponge*", "ai", [VM, MOCK],
          "Thinking-on sample of the model on the build VM, mock monitor.",
          real_ai=True, optional=True, collapse=True),
    entry("ai_eval_qwen9b_2026-11-30.md", "ai", [VM, MOCK, QNX],
          "Report of the planning eval (model on the build VM, mock monitor) and of the QNX "
          "target replays.", real_ai=True, optional=True),
    entry("ai_eval_qwen9b_2026-11-30*", "ai", [VM, MOCK],
          "Planning eval of Qwen3.5-9B on the build VM, decisions by the mock monitor "
          "(records, metadata, summary).", real_ai=True, optional=True, collapse=True),
    entry("ai_live_qnx_target_2026-11-30.json", "ai", [QNX, VM, MOCK],
          "Closed-loop live demo: the open-weight model on the build VM bounded by rg_guardd "
          "on the target, with mock-monitor and no-guard contrast runs.",
          real_ai=True, optional=True),
    entry("ai_live_traces/vm_scripts/*", "ai", [VM],
          "Scripts the real-AI workflow ran on the build VM for the live demo (target "
          "sessions, replays, collection).", real_ai=True, optional=True, collapse=True),
    entry("ai_live_traces/run_logs/*", "ai", [VM],
          "Run logs of the live demo sessions on the build VM (session logs, llama-server "
          "timings).", real_ai=True, optional=True, collapse=True),
    entry("ai_live_traces/guard_logs/*", "ai", [QNX],
          "rg_guardd logs of the live demo runs.", real_ai=True, optional=True, collapse=True),
    entry("ai_live_traces/*_qnx_*", "ai", [QNX, VM],
          "Live demo traces, guard = rg_guardd on the target (model on the build VM).",
          real_ai=True, optional=True, collapse=True),
    entry("ai_live_traces/*_mock_*", "ai", [MOCK, VM],
          "Live demo traces, guard = mock monitor (model on the build VM).",
          real_ai=True, optional=True, collapse=True),
    entry("ai_live_traces/*_none_*", "ai", [VM],
          "Live demo contrast traces without any guard (model on the build VM).",
          real_ai=True, optional=True, collapse=True),
    entry("ai_llm_*", "ai", [VM],
          "llama.cpp and open-weight model setup and smoke requests on the build VM (no "
          "guard involved).", real_ai=True, optional=True, collapse=True),
    entry("ai_eval_vm_scripts/logs/guard_logs/*", "ai", [QNX],
          "rg_guardd logs of the eval's QNX target replays (fetched from the target by the "
          "replay session script).", real_ai=True, optional=True, collapse=True),
    entry("ai_eval27_vm_scripts/logs/guard_logs/*", "ai", [QNX],
          "rg_guardd logs of the 27B eval's QNX target replays (fetched from the target by "
          "the replay session script).", real_ai=True, optional=True, collapse=True),
    # The two redaction notes (written on the Mac) must stay above the two folders' catch-alls.
    entry("ai_eval*_vm_scripts/logs/README.txt", "ai", [MAC],
          "Redaction notes of 2026-12-07, one per folder: which logs in that folder had the "
          "build VM's home directory replaced by `~`, with the number of paths per log; "
          "nothing else in those logs changed.",
          real_ai=True, optional=True, collapse=True),
    entry("ai_eval_vm_scripts/*", "ai", [VM],
          "Scripts (and their logs) the real-AI workflow ran on the build VM for the eval.",
          real_ai=True, optional=True, collapse=True),
    entry("ai_eval27_vm_scripts/*", "ai", [VM],
          "Eval and replay session scripts (and their logs) the real-AI workflow ran on the "
          "build VM.",
          real_ai=True, optional=True, collapse=True),
]

HEADER = """\
# Results: evidence index

<!-- Generated by tools/results_index.py from the files git tracks under results/.
     Do not edit by hand: run `python3 tools/results_index.py --write`. -->

> **Scope of every number here.** Every number quoted on this page is a measurement of
> **our own software** (rg_guardd, rg_gate, rg_perceptd, the monitor, our sims, tests and proof
> harnesses). The `results/ai_*` files are described only; some of them also record the
> open-weight model server's timings (llama.cpp on the build VM, not on QNX). The QNX runs used the **QNX 8.0 Quick Start Target Image (QSTI) under QEMU** on a cloud VM
> (nested virtualization). They are **not an evaluation of QNX**, and **nothing here compares
> QNX with another operating system**.
> Files edited after their run are listed under [Redactions](#redactions) at the end.

How to read this page:

* **Environment** comes from a hand-written table in `tools/results_index.py`, keyed by file
  name; it is never inferred.
* **Headline** lines are copied verbatim from each file by a per-file regex (a line cut at
  %d characters ends in `…`; an excerpt of a line starts with `…`). For JSON files the
  headline is `key path = value`.
* **Added in** is the commit that added the file (`git log --diff-filter=A`).
""" % MAX_LINE

REDACTED = """\
**Redacted 2026-12-07:** in 13 `results/ai_*` files the build VM's home directory
(`/home/<user>`) now reads `~`, so `/home/<user>/rg_ai/...` became `~/rg_ai/...`; the rest
of each path and every other byte of those files are unchanged. The files: all seven
`ai_eval_qwen*_meta.json`, `ai_llm_smoke_2026-11-30.jsonl`, and five logs in
[`ai_eval_vm_scripts/logs/`](ai_eval_vm_scripts/logs/) and
[`ai_eval27_vm_scripts/logs/`](ai_eval27_vm_scripts/logs/) (the `README.txt` in each of
those two folders lists them). Six more files carry a 2026-12-07 wording edit, marked by
dated notes in each file, and no changed measurement:
[`guardd_hardening_qnx_target_2026-11-30.txt`](guardd_hardening_qnx_target_2026-11-30.txt)
(parts of sections 1 and 7, line 2 and one line of section 6; see the REDACTION NOTE at its
end), [`guardd_ctl_fixes_host_2026-11-30.txt`](guardd_ctl_fixes_host_2026-11-30.txt) (one item
of its section 10 and internal work labels in seven lines; see the REDACTION NOTE at its end),
[`ai_llm_setup_2026-11-30.txt`](ai_llm_setup_2026-11-30.txt) (internal process wording in four
places; see the dated note under its header),
[`proofs_auth_2026-11-30.txt`](proofs_auth_2026-11-30.txt) and
[`proofs_nms_2026-11-30.txt`](proofs_nms_2026-11-30.txt) (the header's words for the other
jobs on the shared Mac; see the dated note in each header) and
[`proofs_gate_2026-11-30.txt`](proofs_gate_2026-11-30.txt) (two header lines: one cited an
internal design document and now cites `docs/rg-gate.md`, one named a branch; two more dated
notes explain the section numbers in its job lines and its count of seeded bugs; its three
notes took the place of empty lines, so no line moved). In
[`resmgr_selftest_qnx_target_2026-11-30.txt`](resmgr_selftest_qnx_target_2026-11-30.txt)
parts were removed on 2026-12-07, each marked where it was, a short section on our runmask
configuration was added and internal work labels in seven lines were reworded; see its
REDACTION NOTE.
"""


# --------------------------------------------------------------------------- git ----
def _git(args, cwd):
    try:
        p = subprocess.run([GIT] + list(args), cwd=cwd, stdout=subprocess.PIPE,
                           stderr=subprocess.DEVNULL, universal_newlines=True, timeout=60)
    except (OSError, subprocess.SubprocessError):
        return None
    return p.stdout if p.returncode == 0 else None


def _disk_files(results_dir):
    out = []
    for dirpath, dirnames, filenames in os.walk(results_dir):
        dirnames[:] = sorted(d for d in dirnames if not d.startswith(".") and d != "__pycache__")
        for name in sorted(filenames):
            if name.startswith("."):
                continue
            out.append(os.path.relpath(os.path.join(dirpath, name), results_dir))
    return out


def list_files(results_dir, use_git=True):
    """Return (paths relative to results_dir, git root or None), the index file excluded."""
    root = None
    paths = None
    if use_git:
        top = _git(["rev-parse", "--show-toplevel"], cwd=results_dir)
        if top is not None and top.strip():
            root = top.strip()
            rel = os.path.relpath(os.path.realpath(results_dir), os.path.realpath(root))
            out = _git(["ls-files", "-z", "--", rel], cwd=root)
            if out is None:
                root = None
            else:
                base = os.path.realpath(results_dir)
                paths = [os.path.relpath(os.path.join(os.path.realpath(root), p), base)
                         for p in out.split("\0") if p]
    if paths is None:
        root = None
        paths = _disk_files(results_dir)
    paths = [p.replace(os.sep, "/") for p in paths if p.replace(os.sep, "/") != INDEX_NAME]
    return sorted(paths), root


def added_commit(root, results_dir, relpath):
    """'<short hash> <YYYY-MM-DD>' of the commit that added the file, else 'uncommitted'."""
    if root is None:
        return "uncommitted"
    path = os.path.relpath(os.path.join(os.path.realpath(results_dir), relpath),
                           os.path.realpath(root))
    out = _git(["log", "--diff-filter=A", "-1", "--format=%h %ad", "--date=short", "--", path],
               cwd=root)
    s = (out or "").strip()
    return s.splitlines()[0] if s else "uncommitted"


# ---------------------------------------------------------------------- headlines ----
_TOKEN = re.compile(r"\.?([^.\[\]]+)|\[([^\]]*)\]")


def _select(obj, sel):
    if re.fullmatch(r"-?\d+", sel):
        if not isinstance(obj, list):
            raise KeyError(sel)
        return obj[int(sel)]
    conds = []
    for part in sel.split(","):
        if "=" not in part:
            raise KeyError(sel)
        k, v = part.split("=", 1)
        conds.append((k.strip(), v.strip()))
    if not isinstance(obj, list):
        raise KeyError(sel)
    for item in obj:
        if isinstance(item, dict) and all(k in item and _as_text(item[k]) == v for k, v in conds):
            return item
    raise KeyError(sel)


def _as_text(v):
    if isinstance(v, str):
        return v
    return json.dumps(v)


def get_path(doc, path):
    """Value at one key path (no alternatives). Raises KeyError/IndexError if absent."""
    if path == "@keys":
        if isinstance(doc, dict):
            return "top-level keys: " + ", ".join(doc.keys())
        if isinstance(doc, list):
            return "top-level list of %d items" % len(doc)
        raise KeyError(path)
    obj = doc
    pos = 0
    for m in _TOKEN.finditer(path):
        if m.start() != pos:
            raise KeyError(path)
        pos = m.end()
        name, sel = m.group(1), m.group(2)
        if name is not None:
            if not isinstance(obj, dict) or name not in obj:
                raise KeyError(name)
            obj = obj[name]
        else:
            obj = _select(obj, sel)
    if pos != len(path) or not path:
        raise KeyError(path)
    return obj


def _cut(s):
    return s if len(s) <= MAX_LINE else s[:MAX_LINE].rstrip() + " …"


def headline(spec, text):
    """Return the headline string for one spec, or None if the pattern no longer matches."""
    kind, pattern, span = spec
    if kind == "re":
        # One physical line at a time, so `^`, `\s*` and `\s+` can never reach into a
        # neighbouring line; a blank or empty result counts as no match.
        cre = re.compile(pattern)
        for line in text.splitlines():
            m = cre.search(line)
            if not m:
                continue
            shown = m.group(0).strip() if span else line.strip()
            if not shown:
                continue
            return ("… " + _cut(shown)) if span else _cut(shown)
        return None
    try:
        doc = json.loads(text)
    except ValueError:
        return None
    for alt in pattern.split("|"):
        alt = alt.strip()
        try:
            value = get_path(doc, alt)
        except (KeyError, IndexError, TypeError):
            continue
        if alt == "@keys":
            return _cut(value)
        if isinstance(value, str):
            shown = json.dumps(value, ensure_ascii=False)
        else:
            shown = json.dumps(value, ensure_ascii=False, separators=(", ", ": "))
        return _cut("%s = %s" % (alt, shown))
    return None


def find_entry(relpath, table):
    for e in table:
        if fnmatch.fnmatchcase(relpath, e["pattern"]):
            return e
    return None


def _read(path):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return f.read()
    except OSError:
        return None


# ------------------------------------------------------------------------ collect ----
def collect(results_dir, table=None, use_git=True):
    """Match tracked files to entries and extract headlines.

    Returns (items, undescribed, problems, unused) where items are dicts with the entry,
    files, commits and headlines; problems are (relpath, spec) pairs whose pattern no
    longer matches; unused are non-optional entries that match no listed file."""
    table = DESCRIPTIONS if table is None else table
    paths, root = list_files(results_dir, use_git=use_git)
    items, undescribed, problems = [], [], []
    by_entry = {}
    order = dict((id(e), i) for i, e in enumerate(table))
    for rel in paths:
        e = find_entry(rel, table)
        if e is None:
            undescribed.append(rel)
            continue
        commit = added_commit(root, results_dir, rel)
        heads = []
        if not e["real_ai"]:
            text = _read(os.path.join(results_dir, rel))
            for spec in e["headlines"]:
                h = headline(spec, text) if text is not None else None
                if h is None or not h.strip(" …"):
                    problems.append((rel, spec))
                else:
                    heads.append(h)
        if e["collapse"]:
            it = by_entry.get(id(e))
            if it is None:
                it = {"entry": e, "files": [], "commits": [], "headlines": [],
                      "order": order[id(e)]}
                by_entry[id(e)] = it
                items.append(it)
            it["files"].append(rel)
            if commit not in it["commits"]:
                it["commits"].append(commit)
        else:
            items.append({"entry": e, "files": [rel], "commits": [commit], "headlines": heads,
                          "order": order[id(e)]})
    items.sort(key=lambda it: (it["order"], it["files"][0]))
    used = set(id(it["entry"]) for it in items)
    unused = [e for e in table if not e["optional"] and id(e) not in used]
    return items, undescribed, problems, unused


# ------------------------------------------------------------------------- render ----
def _cell(s):
    return s.replace("|", "\\|")


def _code(s):
    fence = "``" if "`" in s else "`"
    pad = " " if "`" in s else ""
    return _cell(fence + pad + s + pad + fence)


def _show_headline(h):
    """Headline as a code span; the '… ' excerpt marker and ' …' cut marker stay outside."""
    pre = post = ""
    if h.startswith("… "):
        pre, h = "… ", h[2:]
    if h.endswith(" …"):
        post, h = " …", h[:-2]
    return pre + _code(h) + post


def _common_dir(files):
    """Longest directory prefix shared by all files ('' when they share none)."""
    parts = [f.split("/")[:-1] for f in files]
    common = []
    for level in zip(*parts):
        if any(p != level[0] for p in level):
            break
        common.append(level[0])
    return "/".join(common)


def render(items, undescribed=()):
    out = [HEADER, "Environment labels:\n"]
    for env in ENVS:
        out.append("* **%s**: %s." % (env, ENV_NOTES[env]))
    out.append("")
    per_topic = dict((t, [it for it in items if it["entry"]["topic"] == t]) for t in TOPIC_IDS)
    out.append("## Contents\n")
    for n, (tid, title) in enumerate(TOPICS, 1):
        k = sum(len(it["files"]) for it in per_topic[tid])
        if tid != "ai" and not k:
            continue
        anchor = re.sub(r"[^a-z0-9 -]", "", ("%d. %s" % (n, title)).lower()).replace(" ", "-")
        out.append("%d. [%s](#%s) (%d file%s)" % (n, title, anchor, k, "" if k == 1 else "s"))
    out.append("")
    for n, (tid, title) in enumerate(TOPICS, 1):
        rows = per_topic[tid]
        if tid != "ai" and not rows:
            continue
        out.append("## %d. %s\n" % (n, title))
        if tid == "ai":
            out.append("Files under `results/ai_*` belong to the real-AI workflow. They are only "
                       "described here (no numbers quoted); see [%s](../%s) for what they show "
                       "and how they were made.\n" % (REAL_AI_DOC, REAL_AI_DOC))
            if not rows:
                out.append("_No `results/ai_*` file is tracked yet; they are listed here once "
                           "they are committed._\n")
                continue
        out.append("| File | Environment | What it shows | Added in | Headline (verbatim) |")
        out.append("|---|---|---|---|---|")
        for it in rows:
            e = it["entry"]
            if e["collapse"] and len(it["files"]) <= 6:
                fcell = "<br>".join("[%s](%s)" % (_code(f), f) for f in it["files"])
            elif e["collapse"]:
                d = _common_dir(it["files"])
                label = "%s (%d files)" % (e["pattern"], len(it["files"]))
                fcell = "[%s](%s)" % (_code(label), (d + "/") if d else "./")
            else:
                fcell = "[%s](%s)" % (_code(it["files"][0]), it["files"][0])
            commits = []
            for c in it["commits"][:2]:
                parts = c.split(" ", 1)
                commits.append("%s %s" % (_code(parts[0]), parts[1]) if len(parts) == 2
                               and c != "uncommitted" else c)
            if len(it["commits"]) > 2:
                commits.append("+%d more" % (len(it["commits"]) - 2))
            what = e["what"]
            if e["real_ai"]:
                what += " See [%s](../%s)." % (REAL_AI_DOC, REAL_AI_DOC)
                heads = "(described only; see %s)" % REAL_AI_DOC
            else:
                heads = "<br>".join(_show_headline(h) for h in it["headlines"]) or "(none)"
            out.append("| %s | %s | %s | %s | %s |" % (
                fcell, " + ".join(e["env"]), _cell(what), "<br>".join(commits), heads))
        out.append("")
    if undescribed:
        out.append("## Not yet described\n")
        out.append("These tracked files have no entry in `tools/results_index.py` yet:\n")
        for rel in undescribed:
            out.append("* [%s](%s)" % (_code(rel), rel))
        out.append("")
    out.append("## Redactions\n")
    out.append(REDACTED)
    out.append("---\n")
    out.append("Regenerate with `python3 tools/results_index.py --write`; "
               "`python3 tools/results_index.py --check` lists tracked files without a "
               "description and headline patterns that no longer match.")
    return "\n".join(out) + "\n"


def _spec_text(spec):
    kind, pattern, _ = spec
    return ("regex %r" % pattern) if kind == "re" else ("key path %r" % pattern)


def check(results_dir, table=None, use_git=True, stream=None):
    stream = sys.stdout if stream is None else stream
    items, undescribed, problems, unused = collect(results_dir, table, use_git)
    for rel in undescribed:
        print("UNDESCRIBED results/%s" % rel, file=stream)
    for rel, spec in problems:
        print("NO-MATCH results/%s: %s no longer matches" % (rel, _spec_text(spec)), file=stream)
    for e in unused:
        print("NOTE description entry %r matches no tracked file" % e["pattern"], file=stream)
    index = os.path.join(results_dir, INDEX_NAME)
    current = _read(index)
    if current is not None and current != render(items, undescribed):
        print("NOTE results/%s differs from the generated index; run --write" % INDEX_NAME,
              file=stream)
    nfiles = sum(len(it["files"]) for it in items) + len(undescribed)
    nheads = sum(len(it["headlines"]) for it in items)
    if undescribed or problems:
        print("RESULTS_INDEX CHECK FAIL: %d undescribed file(s), %d headline pattern(s) no "
              "longer match (%d files listed)" % (len(undescribed), len(problems), nfiles),
              file=stream)
        return 1
    print("RESULTS_INDEX CHECK OK: %d files listed, all described, %d headlines match"
          % (nfiles, nheads), file=stream)
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--write", action="store_true", help="write results/README.md")
    ap.add_argument("--check", action="store_true",
                    help="exit 1 on undescribed tracked files or stale headline patterns")
    ap.add_argument("--results-dir", default=DEFAULT_RESULTS, help=argparse.SUPPRESS)
    ap.add_argument("--no-git", action="store_true",
                    help="list files on disk instead of git (commit shown as 'uncommitted')")
    a = ap.parse_args(argv)
    use_git = not a.no_git
    rc = 0
    if a.write or not a.check:
        items, undescribed, _, _ = collect(a.results_dir, use_git=use_git)
        text = render(items, undescribed)
        if a.write:
            with open(os.path.join(a.results_dir, INDEX_NAME), "w", encoding="utf-8") as f:
                f.write(text)
            print("wrote %s (%d files)" % (os.path.join(a.results_dir, INDEX_NAME),
                                           sum(len(it["files"]) for it in items)
                                           + len(undescribed)), file=sys.stderr)
        else:
            sys.stdout.write(text)
    if a.check:
        rc = check(a.results_dir, use_git=use_git)
    return rc


if __name__ == "__main__":
    sys.exit(main())
