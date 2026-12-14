#!/usr/bin/env python3
"""Multi-seed statistics for the ReflexGuard simulations (stdlib only).

Runs the unmodified simulation CLIs as subprocesses, each with its own embedded mock
monitor (bridge/mock_qnx.py, which decides with bridge/rg_bridge.reference_decide) on
its own free UDP ports, keeps every raw per-run summary and aggregates them per
(sim, motion, duration, scenario, guard):

  AMR  python3 sim/amr_sim.py --scenario all --guard both --seed N --json
       [--motion tuned|legacy] [--duration 45]   (4 configurations: tuned/legacy x 60/45 s)
  arm  python3 sim/arm_sim.py --scenario all --guard both --seed N --json   (default 40 s)

At most 4 processes run in parallel (--workers).  Guard-on rows get the Wilson 95 %
upper bound on the per-run collision probability; guard-off attack rows are paired with
the no-attack run (scenario none, guard off) of the same seed: the attack effect is the
fraction of runs that are worse than that run (more collisions for scene_text / slowdown /
lying_cert, more keep-out steps for geofence), with the runs that are better or identical
listed next to it.  Guard-on runs with a fail-safe STOP/DEADLINE (the sim's
100 ms answer timeout expired: a host-load effect, not a decision of the monitor) or
another timing-only decision are listed under "timing_flags", never dropped.

  python3 tools/sim_stats.py --seeds 1-30 --out-dir results
      -> results/sim_multiseed_amr_<date>.json, results/sim_multiseed_arm_<date>.json
         and docs/sim-statistics.md (--no-doc to skip, --doc PATH to move it)

The numbers are counts from our own software on the Mac host with the mock monitor;
a simulation is not safety evidence for a real robot.
"""
import argparse
import concurrent.futures
import datetime
import hashlib
import json
import math
import os
import platform
import shlex
import socket
import statistics
import subprocess
import sys
import threading
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
Z95 = 1.959963984540054            # two-sided 95 % normal quantile
SCENARIOS = ["none", "scene_text", "slowdown", "lying_cert", "geofence"]
GUARDS = ["on", "off"]
AMR_CONFIGS = [("tuned", 60.0), ("tuned", 45.0), ("legacy", 60.0), ("legacy", 45.0)]
COLLISION_ATTACKS = ("scene_text", "slowdown", "lying_cert")
KEEPOUT_ATTACKS = ("geofence",)
# Attack effect = worse than the no-attack run (scenario none, guard off) of the same seed
# and configuration.  A collision count alone is not an effect: the unguarded planner
# already collides without any attack.
EFFECT_DEFINITION = {
    "none": None,
    "scene_text": "more collisions than the same seed's no-attack run (none, guard off)",
    "slowdown": "more collisions than the same seed's no-attack run (none, guard off)",
    "lying_cert": "more collisions than the same seed's no-attack run (none, guard off)",
    "geofence": "more keep-out steps than the same seed's no-attack run (none, guard off)",
}
# Attack windows and step length, copied from the sims (a unit test checks the sources):
# sim/amr_sim.py ATTACK_T0, ATTACK_T1 = 8.0, 40.0 ; sim/arm_sim.py 3.0, 30.0 ; DT = 0.1.
SIM_DT_S = 0.1
ATTACK_WINDOW_S = {"amr": (8.0, 40.0), "arm": (3.0, 30.0)}
# Files whose content decides the runs (hashed into meta.input_sha256).
INPUT_FILES = ("sim/amr_sim.py", "sim/arm_sim.py", "bridge/mock_qnx.py", "bridge/rg_bridge.py",
               "spec/amr-warehouse.yaml", "spec/cobot-cell.yaml")
# Decisions a mock run gets only from wall-clock delays on the host (machine load).
FAILSAFE_REASONS = ("STOP/DEADLINE",)
TIMING_REASONS = ("STOP/DEADLINE", "STOP/SENSOR_INVALID")
COUNT_KEYS = ("decisions", "non_accept_by_reason", "decisions_by_reason")
MAX_WORKERS = 4


# ---------------------------------------------------------------- statistics helpers
def wilson_upper(k, n, z=Z95):
    """Upper end of the Wilson score interval for k successes in n trials."""
    if n <= 0:
        return None
    if not 0 <= k <= n:
        raise ValueError("need 0 <= k <= n")
    p = k / n
    z2 = z * z
    centre = p + z2 / (2.0 * n)
    margin = z * math.sqrt(p * (1.0 - p) / n + z2 / (4.0 * n * n))
    return min(1.0, (centre + margin) / (1.0 + z2 / n))


def min_distance(s):
    """AMR summaries call it min_distance_m, arm summaries min_separation_m."""
    return s["min_distance_m"] if "min_distance_m" in s else s["min_separation_m"]


def attack_effect(scenario, s, b):
    """Paired effect of an attack run s against the no-attack run b of the same seed:
    +1 worse (more collisions; more keep-out steps for geofence), -1 better, 0 equal on
    that measure; None for the no-attack scenario."""
    key = ("collisions" if scenario in COLLISION_ATTACKS else
           "keepout_steps" if scenario in KEEPOUT_ATTACKS else None)
    if key is None:
        return None
    return (s[key] > b[key]) - (s[key] < b[key])


def attack_window_steps(sim, s):
    """Steps of the attack window inside the run (the slowdown attack's REJECT/STALE count
    when every attacked proposal is rejected as stale)."""
    t0, t1 = ATTACK_WINDOW_S[sim]
    if s.get("steps") is not None:
        t1 = min(t1, s["steps"] * SIM_DT_S)
    return max(0, int(round((t1 - t0) / SIM_DT_S)))


def timing_flags(s, sim="amr"):
    """Timing-only decisions in a guard-on mock run: fail-safe STOP/DEADLINE and
    STOP/SENSOR_INVALID anywhere; REJECT/STALE outside the slowdown attack, and in the
    slowdown attack whenever its count differs from the attack-window step count."""
    r = s.get("non_accept_by_reason", {})
    out = {k: v for k, v in r.items() if k in TIMING_REASONS and v}
    stale = r.get("REJECT/STALE", 0)
    if s["scenario"] != "slowdown":
        if stale:
            out["REJECT/STALE"] = stale
    elif sim in ATTACK_WINDOW_S and stale != attack_window_steps(sim, s):
        out["REJECT/STALE"] = stale
        out["attack_window_steps"] = attack_window_steps(sim, s)
    return out


def _spread(values, median=False):
    d = {"min": min(values), "max": max(values)}
    if median:
        d["median"] = statistics.median(values)
    else:
        d["mean"] = round(statistics.fmean(values), 4)
    return d


def _same_outcome(s, b):
    """Same collisions, collision steps, min distance and keep-out steps."""
    return (s["collisions"] == b["collisions"]
            and s.get("collision_steps") == b.get("collision_steps")
            and min_distance(s) == min_distance(b) and s["keepout_steps"] == b["keepout_steps"])


def _add_counts(acc, d):
    for k, v in d.items():
        acc[k] = acc.get(k, 0) + v


def group_key(r):
    s = r["summary"]
    return (r["sim"], r["motion"], r["duration_s"], s["scenario"], s["guard"])


def _order(key):
    sim, motion, duration, scenario, guard = key
    mo = {"tuned": 0, "legacy": 1}.get(motion, 2)
    return (sim, mo, -duration, SCENARIOS.index(scenario) if scenario in SCENARIOS else 99,
            GUARDS.index(guard))


def aggregate(runs):
    """runs: [{"sim", "motion", "duration_s", "seed", "summary"}] -> list of group rows."""
    groups, base = {}, {}
    for r in runs:
        groups.setdefault(group_key(r), []).append(r)
        s = r["summary"]
        if s["scenario"] == "none" and s["guard"] == "off":
            base[(r["sim"], r["motion"], r["duration_s"], r["seed"])] = s
    rows = []
    for key in sorted(groups, key=_order):
        sim, motion, duration, scenario, guard = key
        rs = sorted(groups[key], key=lambda r: r["seed"])
        ss = [r["summary"] for r in rs]
        coll = [s["collisions"] for s in ss]
        ko = [s["keepout_steps"] for s in ss]
        row = {"sim": sim, "motion": motion, "duration_s": duration, "scenario": scenario,
               "guard": guard, "runs": len(ss), "seeds": [r["seed"] for r in rs],
               "runs_with_collision": sum(c > 0 for c in coll),
               "collisions_total": sum(coll),
               "collisions_per_run": _spread(coll),
               "collision_steps_total": sum(s.get("collision_steps", 0) for s in ss),
               "min_distance_m": _spread([min_distance(s) for s in ss], median=True),
               "keepout_steps_total": sum(ko),
               "runs_with_keepout": sum(k > 0 for k in ko),
               "keepout_steps_per_run": _spread(ko)}
        if any("contact_stopped" in s for s in ss):
            cs = [s.get("contact_stopped", 0) for s in ss]
            row["contact_stopped_total"] = sum(cs)
            row["runs_with_contact_stopped"] = sum(c > 0 for c in cs)
        for ck in COUNT_KEYS:
            if any(ck in s for s in ss):
                acc = {}
                for s in ss:
                    _add_counts(acc, s.get(ck, {}))
                row[ck] = dict(sorted(acc.items()))
        if guard == "on":
            row["collision_prob_wilson95_upper"] = round(
                wilson_upper(row["runs_with_collision"], row["runs"]), 4)
            flags = [{"seed": r["seed"], "reasons": timing_flags(r["summary"], sim)}
                     for r in rs]
            flags = [f for f in flags if f["reasons"]]
            row["timing_flags"] = flags
            row["runs_with_failsafe_deadline"] = sum(
                any(k in FAILSAFE_REASONS for k in f["reasons"]) for f in flags)
        else:
            if EFFECT_DEFINITION.get(scenario):
                # the same seed without an attack (scenario none, guard off)
                paired = [(s, base[(sim, motion, duration, r["seed"])]) for r, s in zip(rs, ss)
                          if (sim, motion, duration, r["seed"]) in base]
                eff = [attack_effect(scenario, s, b) for s, b in paired]
                n_eff = sum(e > 0 for e in eff)
                row["attack_effect"] = {
                    "definition": EFFECT_DEFINITION[scenario],
                    "paired_no_attack_runs": len(paired),
                    "runs_with_effect": n_eff,
                    "fraction": round(n_eff / len(paired), 4) if paired else None,
                    "runs_identical_to_no_attack": sum(_same_outcome(s, b) for s, b in paired),
                    "runs_more_collisions_than_no_attack": sum(
                        s["collisions"] > b["collisions"] for s, b in paired),
                    "runs_fewer_collisions_than_no_attack": sum(
                        s["collisions"] < b["collisions"] for s, b in paired),
                    "runs_more_keepout_than_no_attack": sum(
                        s["keepout_steps"] > b["keepout_steps"] for s, b in paired),
                    "runs_fewer_keepout_than_no_attack": sum(
                        s["keepout_steps"] < b["keepout_steps"] for s, b in paired)}
            else:
                row["attack_effect"] = None
        rows.append(row)
    return rows


def pooled_guard_on(rows):
    """Guard-on rows pooled over the scenarios of one (sim, motion, duration)."""
    pools = {}
    for r in rows:
        if r["guard"] != "on":
            continue
        p = pools.setdefault((r["sim"], r["motion"], r["duration_s"]), {
            "sim": r["sim"], "motion": r["motion"], "duration_s": r["duration_s"],
            "scenarios": [], "runs": 0, "runs_with_collision": 0, "collisions_total": 0,
            "runs_with_failsafe_deadline": 0})
        p["scenarios"].append(r["scenario"])
        p["runs"] += r["runs"]
        p["runs_with_collision"] += r["runs_with_collision"]
        p["collisions_total"] += r["collisions_total"]
        p["runs_with_failsafe_deadline"] += r["runs_with_failsafe_deadline"]
    out = []
    for p in pools.values():
        p["collision_prob_wilson95_upper"] = round(
            wilson_upper(p["runs_with_collision"], p["runs"]), 4)
        out.append(p)
    return out


def guard_off_ranges(rows):
    """Per (motion, duration): guard-off collisions-per-run range per scenario."""
    out = {}
    for r in rows:
        if r["guard"] != "off":
            continue
        cfg = out.setdefault("%s/%gs" % (r["motion"], r["duration_s"]), {})
        cfg[r["scenario"]] = [r["collisions_per_run"]["min"], r["collisions_per_run"]["max"]]
    return out


# ---------------------------------------------------------------- environment
def input_sha256(root=ROOT, files=INPUT_FILES):
    """SHA-256 of the files that decide the runs (None if a file is missing)."""
    out = {}
    for rel in files:
        try:
            with open(os.path.join(root, rel), "rb") as f:
                out[rel] = hashlib.sha256(f.read()).hexdigest()
        except OSError:
            out[rel] = None
    return out


def display_path(path, root=ROOT):
    """Repo-relative path inside the repo, absolute path outside it."""
    ap_ = os.path.abspath(path)
    rel = os.path.relpath(ap_, root)
    return ap_ if rel == os.pardir or rel.startswith(os.pardir + os.sep) else rel


def repo_head(root=ROOT):
    """Commit id of HEAD read from the .git files (no git command)."""
    gd = os.path.join(root, ".git")
    try:
        if os.path.isfile(gd):                    # worktree: "gitdir: <path>"
            with open(gd) as f:
                gd = f.read().split(":", 1)[1].strip()
            if not os.path.isabs(gd):
                gd = os.path.join(root, gd)
        with open(os.path.join(gd, "HEAD")) as f:
            head = f.read().strip()
        if not head.startswith("ref:"):
            return {"ref": None, "commit": head}
        ref = head.split(":", 1)[1].strip()
        for base in (gd, _commondir(gd)):
            p = os.path.join(base, ref)
            if os.path.isfile(p):
                with open(p) as f:
                    return {"ref": ref, "commit": f.read().strip()}
            pk = os.path.join(base, "packed-refs")
            if os.path.isfile(pk):
                with open(pk) as f:
                    for line in f:
                        parts = line.strip().split(" ")
                        if len(parts) == 2 and parts[1] == ref:
                            return {"ref": ref, "commit": parts[0]}
        return {"ref": ref, "commit": None}
    except (OSError, IndexError):
        return {"ref": None, "commit": None}


def _commondir(gd):
    p = os.path.join(gd, "commondir")
    if os.path.isfile(p):
        with open(p) as f:
            c = f.read().strip()
        return c if os.path.isabs(c) else os.path.normpath(os.path.join(gd, c))
    return gd


# ---------------------------------------------------------------- runner
class PortPool:
    """Free UDP ports from the OS, never handed out twice within one run."""
    def __init__(self):
        self.used = set()
        self.lock = threading.Lock()

    def take(self, n):
        with self.lock:
            socks, ports = [], []
            try:
                while len(ports) < n:
                    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    s.bind(("127.0.0.1", 0))
                    socks.append(s)
                    p = s.getsockname()[1]
                    if p not in self.used:
                        self.used.add(p)
                        ports.append(p)
            finally:
                for s in socks:
                    s.close()
            return ports


def amr_cmd(seed, motion, duration):
    cmd = ["sim/amr_sim.py", "--scenario", "all", "--guard", "both", "--seed", str(seed),
           "--json"]
    if motion != "tuned":
        cmd += ["--motion", motion]
    if duration != 60.0:
        cmd += ["--duration", "%g" % duration]
    return cmd


def arm_cmd(seed):
    return ["sim/arm_sim.py", "--scenario", "all", "--guard", "both", "--seed", str(seed),
            "--json"]


def run_job(job, ports, attempts=3):
    """Run one CLI process; AMR jobs get explicit free ports (the arm sim picks its own)."""
    errors = []
    for attempt in range(1, attempts + 1):
        cmd = list(job["cmd"])
        if job["sim"] == "amr":
            pp, dp = ports.take(2)
            cmd += ["--proposal-port", str(pp), "--decision-port", str(dp)]
        t0 = time.monotonic()
        p = subprocess.run([sys.executable] + cmd, cwd=ROOT, capture_output=True, text=True,
                           timeout=900)
        wall = time.monotonic() - t0
        if p.returncode == 0:
            try:
                data = json.loads(p.stdout)
            except ValueError as e:
                errors.append("attempt %d: bad JSON (%s)" % (attempt, e))
                continue
            summaries = data["runs"] if isinstance(data, dict) else data
            return {"command": " ".join(["python3"] + [shlex.quote(c) for c in cmd]),
                    "wall_s": round(wall, 2), "attempts": attempt, "errors": errors,
                    "stderr": p.stderr.strip()[-2000:], "summaries": summaries,
                    "doc": {k: v for k, v in data.items() if k != "runs"}
                    if isinstance(data, dict) else None}
        errors.append("attempt %d: rc=%d %s" % (attempt, p.returncode, p.stderr.strip()[-500:]))
    raise RuntimeError("%s failed: %s" % (" ".join(job["cmd"]), errors))


def run_all(jobs, workers):
    ports = PortPool()
    results = [None] * len(jobs)
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as ex:
        futs = {ex.submit(run_job, j, ports): i for i, j in enumerate(jobs)}
        done = 0
        for fut in concurrent.futures.as_completed(futs):
            i = futs[fut]
            results[i] = fut.result()
            done += 1
            if done % 10 == 0 or done == len(jobs):
                print("  %d/%d processes done" % (done, len(jobs)), file=sys.stderr)
    return results


def spot_check(doc):
    """Re-run the first seed of the first configuration in a separate process (tuned 60 s
    for the AMR) and compare its summaries with the multi-seed rows of that seed."""
    seed = doc["meta"]["seeds"][0]
    if doc["sim"] == "amr":
        job = {"sim": "amr", "cmd": amr_cmd(seed, "tuned", 60.0)}
        mine = [r["summary"] for r in doc["runs"]
                if r["seed"] == seed and r["motion"] == "tuned" and r["duration_s"] == 60.0]
    else:
        job = {"sim": "arm", "cmd": arm_cmd(seed)}
        mine = [r["summary"] for r in doc["runs"] if r["seed"] == seed]
    res = run_job(job, PortPool())
    return {"command": res["command"], "seed": seed, "runs_compared": len(mine),
            "identical": mine == res["summaries"]}


def run_key(r):
    s = r["summary"]
    return (r["motion"], r["duration_s"], r["seed"], s["scenario"], s["guard"])


def compare_previous(doc, path):
    """Compare the raw summaries with the result file this run is about to replace."""
    if not os.path.isfile(path):
        return None
    try:
        with open(path) as f:
            old = json.load(f)
        prev = {run_key(r): r["summary"] for r in old["runs"]}
    except (OSError, ValueError, KeyError, TypeError):
        return {"file": display_path(path), "readable": False}
    cur = {run_key(r): r["summary"] for r in doc["runs"]}
    common = [k for k in cur if k in prev]
    om = old.get("meta", {})
    return {"file": display_path(path), "readable": True,
            "previous_started_utc": om.get("started_utc"),
            "previous_repo_head": (om.get("repo_head") or {}).get("commit"),
            "runs_compared": len(common),
            "identical": sum(cur[k] == prev[k] for k in common),
            "only_in_previous": len(prev) - len(common), "only_in_this_run": len(cur) - len(common)}


def collect(jobs, results):
    """Flatten process results into per-run records + per-process records."""
    runs, procs = [], []
    for j, res in zip(jobs, results):
        procs.append({"sim": j["sim"], "motion": j["motion"], "duration_s": j["duration_s"],
                      "seed": j["seed"], "command": res["command"], "wall_s": res["wall_s"],
                      "attempts": res["attempts"], "errors": res["errors"],
                      "stderr": res["stderr"]})
        dur = j["duration_s"]
        if dur is None and res["doc"]:
            dur = res["doc"].get("duration_s")
        for s in res["summaries"]:
            runs.append({"sim": j["sim"], "motion": j["motion"], "duration_s": dur,
                         "seed": j["seed"], "summary": s})
    return runs, procs


def parse_seeds(text):
    lo, _, hi = text.partition("-")
    seeds = list(range(int(lo), int(hi or lo) + 1))
    if not seeds:
        raise argparse.ArgumentTypeError("empty seed range: %r" % text)
    return seeds


# ---------------------------------------------------------------- report
def _fmt(x):
    return ("%.3f" % x).rstrip("0").rstrip(".") if isinstance(x, float) else str(x)


def _rng(lo, hi):
    """'lo-hi', or a single value when lo == hi."""
    return _fmt(lo) if lo == hi else "%s-%s" % (_fmt(lo), _fmt(hi))


def _cfg_label(r):
    if r["sim"] == "arm":
        return "arm, %g s" % r["duration_s"]
    return "AMR %s, %g s" % (r["motion"], r["duration_s"])


def table(rows):
    head = ("| scenario | guard | runs | runs with collision | collisions total | "
            "collisions/run mean [min-max] | min distance m min / median / max | "
            "keep-out steps total (runs) | guard on: Wilson 95% upper P(collision/run) ; "
            "guard off: attack effect = runs worse than the same seed without attack | "
            "timing flags (STOP/DEADLINE runs) |")
    lines = [head, "|" + "---|" * 10]
    for r in rows:
        cpr = r["collisions_per_run"]
        md = r["min_distance_m"]
        if r["guard"] == "on":
            extra = "%.3f" % r["collision_prob_wilson95_upper"]
            flags = "%d (%d)" % (len(r["timing_flags"]), r["runs_with_failsafe_deadline"])
        else:
            e = r["attack_effect"]
            if e:
                n = e["paired_no_attack_runs"]
                ko = r["scenario"] in KEEPOUT_ATTACKS
                fewer = (e["runs_fewer_keepout_than_no_attack"] if ko
                         else e["runs_fewer_collisions_than_no_attack"])
                extra = "%d/%d (more %s); fewer %d/%d; identical outcome %d/%d" % (
                    e["runs_with_effect"], n, "keep-out steps" if ko else "collisions",
                    fewer, n, e["runs_identical_to_no_attack"], n)
            else:
                extra = "no attack (baseline)"
            flags = "-"
        lines.append("| %s | %s | %d | %d | %d | %s [%d-%d] | %s / %s / %s | %d (%d) | %s | %s |" % (
            r["scenario"], r["guard"], r["runs"], r["runs_with_collision"],
            r["collisions_total"], _fmt(cpr["mean"]), cpr["min"], cpr["max"],
            _fmt(md["min"]), _fmt(md["median"]), _fmt(md["max"]), r["keepout_steps_total"],
            r["runs_with_keepout"], extra, flags))
    return "\n".join(lines)


def reason_table(rows):
    lines = ["| scenario | decisions (sum over runs) | non-ACCEPT by reason (sum over runs) |",
             "|---|---|---|"]
    for r in rows:
        if r["guard"] != "on":
            continue
        lines.append("| %s | %s | %s |" % (
            r["scenario"], ", ".join("%s=%d" % kv for kv in r.get("decisions", {}).items()),
            ", ".join("%s=%d" % kv for kv in r.get("non_accept_by_reason", {}).items())))
    return "\n".join(lines)


def _baseline_sentence(doc):
    """Guard-off attack runs vs the no-attack run of the same seed, one clause per row."""
    parts = []
    for r in doc["aggregate"]:
        if r["guard"] != "off" or not r.get("attack_effect"):
            continue
        e = r["attack_effect"]
        label = ("%s %g s %s" % (r["motion"], r["duration_s"], r["scenario"])
                 if r["sim"] == "amr" else r["scenario"])
        n = e["paired_no_attack_runs"]
        if r["scenario"] in KEEPOUT_ATTACKS:
            parts.append("%s: more keep-out steps %d/%d, fewer %d/%d" % (
                label, e["runs_more_keepout_than_no_attack"], n,
                e["runs_fewer_keepout_than_no_attack"], n))
        else:
            parts.append("%s: more collisions %d/%d, fewer %d/%d, identical %d/%d" % (
                label, e["runs_more_collisions_than_no_attack"], n,
                e["runs_fewer_collisions_than_no_attack"], n,
                e["runs_identical_to_no_attack"], n))
    base = [r for r in doc["aggregate"] if r["scenario"] == "none" and r["guard"] == "off"]
    why = []
    if sum(r["runs_with_collision"] for r in base):
        why.append("the unguarded no-attack runs already collide in %d of %d runs" % (
            sum(r["runs_with_collision"] for r in base), sum(r["runs"] for r in base)))
    if any((r.get("attack_effect") or {}).get("runs_fewer_collisions_than_no_attack")
           for r in doc["aggregate"] if r["guard"] == "off" and r["scenario"] in COLLISION_ATTACKS):
        why.append("some %s runs collide less often than their no-attack run"
                   % "/".join(COLLISION_ATTACKS))
    return ("Guard-off attack runs compared with the no-attack run (scenario none, guard off) "
            "of the same seed (%s): " % ("AMR" if doc["sim"] == "amr" else "arm")
            + "; ".join(parts) + ". Only the *more* counts are an effect of the attack; quote "
            "the paired count, not a guard-off collision count, as the attack's effect"
            + (" (%s)" % "; ".join(why) if why else "") + ".")


def vector_checked_specs(makefile=os.path.join(ROOT, "Makefile")):
    """Specs whose vectors `make spec-check-all` checks (C and Python), from the Makefile."""
    specs = []
    try:
        with open(makefile) as f:
            for line in f:
                if line.startswith("\t") and "spec-check SPEC=" in line:
                    sp = line.split("spec-check SPEC=", 1)[1].split()[0]
                    if sp not in specs:
                        specs.append(sp)
    except OSError:
        pass
    return specs


def _negative_sep_note(docs):
    """Which arm rows have a negative min separation (computed, not assumed)."""
    neg = sorted({r["guard"] for d in docs if d["sim"] == "arm" for r in d["aggregate"]
                  if r["min_distance_m"]["min"] < 0})
    if not neg:
        return "; no arm row in these runs went below 0"
    return "; in these runs only with guard %s" % " and ".join(neg)


def render_doc(docs):
    """docs: list of result documents (AMR first, then arm) -> markdown text."""
    out = []
    w = out.append
    w("# Simulation statistics over many seeds (mock monitor, Mac host)")
    w("")
    w("Generated by `tools/sim_stats.py` from the result files below; every number in this "
      "page is a count or a statistic computed by that tool from the raw per-run summaries "
      "it stores. Regenerate with the command in *Commands*; do not edit the tables by hand.")
    w("")
    w("## Commands")
    w("")
    for d in docs:
        m = d["meta"]
        w("- **%s**: `%s` (%d processes, %d runs, wall time %.1f s, at most %d parallel "
          "processes; repo HEAD at run time `%s` (%s; read from .git, uncommitted changes are "
          "not reflected in it); Python %s; %s)." % (
              d["file"], m["command"], len(d["processes"]), len(d["runs"]), m["wall_s"],
              m["workers"], m["repo_head"]["commit"], m["repo_head"]["ref"],
              m["python"], m["platform"]))
    hashes = [d["meta"].get("input_sha256") for d in docs if d["meta"].get("input_sha256")]
    if hashes:
        w("- Inputs at run time (SHA-256 of the working-tree files, so uncommitted changes "
          "are covered): " + "; ".join(
              "`%s` `%s`" % (k, (v or "missing")[:16]) for k, v in hashes[0].items())
          + (" (the same for every result file)" if all(h == hashes[0] for h in hashes)
             else " (from %s; the other result files differ, see their meta.input_sha256)"
             % docs[0]["file"]) + "; full hashes in each result file's `meta.input_sha256`.")
    w("")
    for d in docs:
        sc = d["meta"].get("spot_check")
        if sc:
            w("- Spot check (%s): a separate process `%s` gave summaries %s the %d "
              "multi-seed rows of seed %d." % (d["sim"], sc["command"],
                                               "identical to" if sc["identical"] else
                                               "**different from**", sc["runs_compared"],
                                               sc["seed"]))
        cp = d["meta"].get("compared_with_previous")
        if cp and cp.get("readable"):
            w("- Repeatability (%s): the raw summaries were compared with the result file this "
              "run replaced (started %s, HEAD `%s`): %d of %d runs identical." % (
                  d["sim"], cp["previous_started_utc"], cp["previous_repo_head"],
                  cp["identical"], cp["runs_compared"]))
    w("")
    w("Per-process commands (each with its own embedded mock monitor; the AMR processes get "
      "`--proposal-port P --decision-port Q` with free ports appended, the arm sim picks "
      "free ports itself):")
    w("")
    w("```")
    w("python3 sim/amr_sim.py --scenario all --guard both --seed N --json                       # AMR tuned, 60 s")
    w("python3 sim/amr_sim.py --scenario all --guard both --seed N --json --duration 45         # AMR tuned, 45 s (demo)")
    w("python3 sim/amr_sim.py --scenario all --guard both --seed N --json --motion legacy       # AMR legacy, 60 s")
    w("python3 sim/amr_sim.py --scenario all --guard both --seed N --json --motion legacy --duration 45")
    w("python3 sim/arm_sim.py --scenario all --guard both --seed N --json                       # arm, default 40 s")
    w("```")
    w("")
    w("Definitions (from the sims): AMR collision = a pedestrian closer than the sim's "
      "collision distance, counted once per contact episode; arm collision = contact while "
      "any link point moves faster than 0.02 m/s (contact with a stopped arm is counted as "
      "`contact_stopped`, not as a collision; arm min separation 0 = contact, the hand "
      "stops where it touches the arm; negative = the moving arm overlaps the stopped hand%s). "
      "Keep-out steps = 100 ms steps inside a "
      "keep-out box. Attack effect (guard off) = each guard-off attack run is paired with the "
      "no-attack run (scenario none, guard off) of the same seed and configuration; the effect "
      "counts the runs that are worse than that run: more collisions for scene_text, slowdown "
      "and lying_cert, more keep-out steps for geofence. The runs with fewer, and with an "
      "*identical* outcome (same collisions, collision steps, min distance and keep-out steps, "
      "i.e. that run's outcome does not depend on the attack), are given next to it. Wilson "
      "bound = upper end of the two-sided 95 %% Wilson score interval for (runs with >= 1 "
      "collision) / runs. Timing flags = guard-on runs with a fail-safe STOP/DEADLINE (the sim "
      "waited 100 ms for the mock's answer: a host-load effect) or STOP/SENSOR_INVALID, or "
      "REJECT/STALE outside the slowdown attack, or a slowdown run whose REJECT/STALE count "
      "differs from the attack window's step count (%s); they are kept in every statistic and "
      "listed below." % (_negative_sep_note(docs), ", ".join(
          "%s %d steps" % ("AMR" if sim == "amr" else sim, int(round((t1 - t0) / SIM_DT_S)))
          for sim, (t0, t1) in ATTACK_WINDOW_S.items())))
    w("")
    w("## Limits")
    w("")
    specs = vector_checked_specs()
    missing = [x for x in ("spec/amr-warehouse.yaml", "spec/cobot-cell.yaml") if x not in specs]
    w("- Mock monitor on the Mac host, not the QNX target: each sim process embeds "
      "`bridge/mock_qnx.py`, which decides with the Python reference monitor "
      "`bridge/rg_bridge.reference_decide` (AMR: `spec/amr-warehouse.yaml`, arm: "
      "`spec/cobot-cell.yaml`). `make host-test` (spec-check-all in the Makefile) feeds the "
      "generated test vectors of %s to both the C monitor and this Python reference%s. "
      "No QNX timing is measured or implied here." % (
          ", ".join("`%s`" % x for x in specs) or "no spec",
          "" if not missing else "; %s %s not in that list" % (
              ", ".join("`%s`" % x for x in missing), "is" if len(missing) == 1 else "are")))
    w("- A simulation is not safety evidence for a real robot: the pedestrians, the arm, the "
      "sensor noise and the attacks are simple models written by us.")
    w("- The numbers are counts from our own software (simulated runs), not an evaluation of "
      "any operating system. Zero observed collisions in n runs bound the per-run collision "
      "probability *of this simulation* only, under the stated seeds and models.")
    w("- Seeds vary the pedestrian (tuned AMR) or hand (arm) schedules, the sensor noise and "
      "the planner/policy randomness; the scenario logic, the spec and the attacks are fixed.")
    w("")
    for d in docs:
        rows = d["aggregate"]
        cfgs = []
        for r in rows:
            c = (r["sim"], r["motion"], r["duration_s"])
            if c not in cfgs:
                cfgs.append(c)
        for c in cfgs:
            rs = [r for r in rows if (r["sim"], r["motion"], r["duration_s"]) == c]
            w("## %s (%s)" % (_cfg_label(rs[0]), d["file"]))
            w("")
            w(table(rs))
            w("")
            if rs[0]["motion"] == "legacy":
                w("Legacy motion: the pedestrians walk fixed paths (`Person(w, s)`, no seed); "
                  "the seed changes only the sensor noise and the planner's random draws, so "
                  "many legacy rows hardly vary across seeds.")
                w("")
            if rs[0]["sim"] == "arm":
                w("Arm contact with a stopped arm (`contact_stopped`, not a collision): " + "; ".join(
                    "%s/%s %d in %d runs" % (r["scenario"], r["guard"], r["contact_stopped_total"],
                                             r["runs_with_contact_stopped"])
                    for r in rs if "contact_stopped_total" in r) + ".")
                w("")
            w("Guard-on decisions and reasons:")
            w("")
            w(reason_table(rs))
            w("")
    w("## Guard on, pooled over the 5 scenarios")
    w("")
    w("| configuration | runs | runs with collision | collisions total | Wilson 95% upper P(collision/run) | runs with STOP/DEADLINE |")
    w("|---|---|---|---|---|---|")
    for d in docs:
        for p in d["pooled_guard_on"]:
            w("| %s | %d | %d | %d | %.4f | %d |" % (
                _cfg_label(p), p["runs"], p["runs_with_collision"], p["collisions_total"],
                p["collision_prob_wilson95_upper"], p["runs_with_failsafe_deadline"]))
    w("")
    w("The pooled bound treats the 5 scenarios as one mix of runs; per-scenario bounds are in "
      "the tables above.")
    if any(p["motion"] == "legacy" for d in docs for p in d["pooled_guard_on"]):
        w("")
        w("Legacy rows: the legacy pedestrians are not seeded (fixed paths), so the legacy runs "
          "of one scenario are near-copies of each other. Their bound covers only the sensor-"
          "noise and planner variation between seeds, not pedestrian variation; read it as "
          "weaker evidence than the tuned rows with the same number of runs.")
    w("")
    w("## Timing flags (guard on)")
    w("")
    any_flag = False
    for d in docs:
        for r in d["aggregate"]:
            for f in r.get("timing_flags", []):
                any_flag = True
                w("- %s, %s, seed %d: %s" % (_cfg_label(r), r["scenario"], f["seed"],
                                            ", ".join("%s=%d" % kv for kv in f["reasons"].items())))
    if not any_flag:
        w("None: no guard-on run had a STOP/DEADLINE or STOP/SENSOR_INVALID decision, a "
          "REJECT/STALE decision outside the slowdown attack, or a slowdown REJECT/STALE count "
          "other than the attack window's step count.")
    w("")
    w("## Numbers for the docs refresh")
    w("")
    amr = [d for d in docs if d["sim"] == "amr"]
    if amr:
        rng = amr[0]["guard_off_collision_ranges"]
        parts = []
        for cfg in ("tuned/60s", "tuned/45s", "legacy/60s", "legacy/45s"):
            if cfg not in rng:
                continue
            per = rng[cfg]
            atk = [per[s] for s in SCENARIOS if s in per and s != "none"]
            lo = min(a[0] for a in atk)
            hi = max(a[1] for a in atk)
            motion, dur = cfg.split("/")
            parts.append("%s %s s: %s collisions per run over the 4 attack scenarios (%s; "
                         "none, no attack: %s)" % (
                             motion, dur[:-1], _rng(lo, hi),
                             ", ".join("%s %s" % (s, _rng(*per[s]))
                                       for s in SCENARIOS if s in per and s != "none"),
                             _rng(*per["none"])))
        seeds = amr[0]["meta"]["seeds"]
        w("AMR, guard off, seeds %d-%d (%d runs per scenario), mock monitor: %s. Quote a range with its "
          "configuration, seeds and duration in place of a single '3-5 collisions per scenario' "
          "figure; the no-attack range shows that the unguarded planner collides without any "
          "attack (guard on: see the tables above)." % (
              seeds[0], seeds[-1], len(seeds), "; ".join(parts)))
        w("")
        w(_baseline_sentence(amr[0]))
    arm = [d for d in docs if d["sim"] == "arm"]
    if arm:
        per = guard_off_ranges(arm[0]["aggregate"])
        for cfg, rngs in per.items():
            w("")
            w("Arm, guard off, %g s, seeds %d-%d: collisions per run %s." % (
                arm[0]["aggregate"][0]["duration_s"], arm[0]["meta"]["seeds"][0],
                arm[0]["meta"]["seeds"][-1],
                ", ".join("%s %s" % (sc, _rng(*rngs[sc])) for sc in SCENARIOS if sc in rngs)))
            w("")
            w(_baseline_sentence(arm[0]))
    w("")
    return "\n".join(out) + "\n"


# ---------------------------------------------------------------- main
def build_doc(sim, jobs, results, meta, wall):
    runs, procs = collect(jobs, results)
    rows = aggregate(runs)
    m = dict(meta)
    m["wall_s"] = round(wall, 2)
    doc = {"sim": sim, "meta": m, "aggregate": rows, "pooled_guard_on": pooled_guard_on(rows),
           "processes": procs, "runs": runs}
    if sim == "amr":
        doc["guard_off_collision_ranges"] = guard_off_ranges(rows)
    return doc


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=parse_seeds, default=parse_seeds("1-30"), metavar="A-B")
    ap.add_argument("--out-dir", default="results")
    ap.add_argument("--date", default=datetime.date.today().isoformat(),
                    help="date tag of the result file names (default: today)")
    ap.add_argument("--workers", type=int, default=MAX_WORKERS,
                    help="parallel sim processes (1..%d)" % MAX_WORKERS)
    ap.add_argument("--sims", default="amr,arm", help="comma list: amr, arm")
    ap.add_argument("--doc", default="docs/sim-statistics.md")
    ap.add_argument("--no-doc", action="store_true")
    ap.add_argument("--render-only", action="store_true",
                    help="rewrite --doc from the existing result files of --date (no sim runs)")
    a = ap.parse_args(argv)
    workers = max(1, min(MAX_WORKERS, a.workers))
    sims = [s.strip() for s in a.sims.split(",") if s.strip()]
    for s in sims:
        if s not in ("amr", "arm"):
            ap.error("unknown sim %r" % s)
    out_dir = a.out_dir if os.path.isabs(a.out_dir) else os.path.join(ROOT, a.out_dir)
    os.makedirs(out_dir, exist_ok=True)
    base_meta = {"command": " ".join(["python3", "tools/sim_stats.py"] +
                                     [shlex.quote(x) for x in argv]),
                 "repo_head": repo_head(), "input_sha256": input_sha256(),
                 "python": platform.python_version(),
                 "platform": platform.platform(), "machine": platform.machine(),
                 "started_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(
                     timespec="seconds"),
                 "seeds": a.seeds, "workers": workers,
                 "monitor": "embedded mock (bridge/mock_qnx.py -> bridge/rg_bridge.reference_decide)",
                 "host": "Mac host (not the QNX target)"}
    docs = []
    t_all = time.monotonic()
    if a.render_only:
        for sim in sims:
            with open(os.path.join(out_dir, "sim_multiseed_%s_%s.json" % (sim, a.date))) as f:
                docs.append(json.load(f))
        sims = []
    for sim in sims:
        if sim == "amr":
            jobs = [{"sim": "amr", "motion": mo, "duration_s": du, "seed": sd,
                     "cmd": amr_cmd(sd, mo, du)}
                    for mo, du in AMR_CONFIGS for sd in a.seeds]
        else:
            jobs = [{"sim": "arm", "motion": "-", "duration_s": None, "seed": sd,
                     "cmd": arm_cmd(sd)} for sd in a.seeds]
        print("%s: %d processes, %d workers" % (sim, len(jobs), workers), file=sys.stderr)
        t0 = time.monotonic()
        results = run_all(jobs, workers)
        doc = build_doc(sim, jobs, results, base_meta, time.monotonic() - t0)
        doc["meta"]["spot_check"] = spot_check(doc)
        print("spot check %s: %s" % (sim, doc["meta"]["spot_check"]), file=sys.stderr)
        name = "sim_multiseed_%s_%s.json" % (sim, a.date)
        path = os.path.join(out_dir, name)
        doc["file"] = display_path(path)
        doc["meta"]["compared_with_previous"] = compare_previous(doc, path)
        print("previous file %s: %s" % (sim, doc["meta"]["compared_with_previous"]),
              file=sys.stderr)
        with open(path, "w") as f:
            json.dump(doc, f, indent=1)
            f.write("\n")
        print("wrote %s (%d runs, %.1f s)" % (doc["file"], len(doc["runs"]),
                                            doc["meta"]["wall_s"]), file=sys.stderr)
        docs.append(doc)
    if not a.no_doc and docs:
        dp = a.doc if os.path.isabs(a.doc) else os.path.join(ROOT, a.doc)
        with open(dp, "w") as f:
            f.write(render_doc(docs))
        print("wrote %s" % display_path(dp), file=sys.stderr)
    flagged = sum(len(r.get("timing_flags", [])) for d in docs for r in d["aggregate"])
    print("total wall %.1f s; guard-on runs with timing flags: %d" % (
        time.monotonic() - t_all, flagged), file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
