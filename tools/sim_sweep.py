#!/usr/bin/env python3
"""Parameter sweep for the tuned AMR motion model (sim/amr_sim.py --motion tuned).

Stage 1 (screen): every config of a grid over the drive jerk limit, the in-place heading
gain, the pursuit lookahead, the cruise speed and the angle at which an in-place turn
hands over to pursuit, on all 5 scenarios, guard on, embedded
mock monitor, seed 1, pedestrians at the default variation level.
Stage 2 (validate): the 3 best feasible configs, full duration, all 5 scenarios, seeds
1-3, at 4 pedestrian-variation levels (constant / low / default / high), plus guard off
(seed 1, default pedestrians) to check that the attacks still show without the guard.

Feasible = guard on: 0 collisions, 0 keep-out steps and min distance > 0.3 m in every
scenario (the bridge/tests ScenarioTests criteria) and no timing anomaly (a mock run
never needs a fail-safe STOP/DEADLINE or STOP/SENSOR_INVALID, and never a REJECT/STALE
outside the slowdown attack: those come only from wall-clock delays under machine load;
such runs are retried with new ports).  Score (lower = better),
each term divided by its median over the feasible stage-1 configs:
  rms_jerk + yaw_rate_sign_changes_per_min + rms_yaw_accel + seconds_per_goal
(means over the 5 scenarios; seconds_per_goal = total sim time / total goals).
The default is the best-scoring config that passes stage 2 (0 guard-on collisions in
every validation run at the default pedestrian level, guard off still colliding in all 5
scenarios and entering the keep-out box in geofence).  Pedestrian variation is an
environment property: it is varied for robustness in stage 2 but never optimised.

  python3 tools/sim_sweep.py --workers 4 --out results/sim_motion_sweep_2026-11-30.json

Each run uses its own free UDP ports (amr_sim.free_port()); <= 4 worker processes.
"""
import argparse
import datetime
import itertools
import json
import logging
import multiprocessing as mp
import os
import statistics
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sim"))
import amr_sim  # noqa: E402

GRID = {   # swept tuned-motion parameters (all others: amr_sim.TUNED_DEFAULTS)
    "jerk_mps3": [1.0, 2.0, 3.0, 5.0],
    "k_heading": [1.5, 2.5, 4.0],
    "lookahead_m": [0.6, 1.0, 1.5],
    "cruise_mps": [0.8, 1.0],
    "turn_exit_rad": [0.2, 0.5],
}
PED_LEVELS = {   # stage-2 robustness levels (overrides of the pedestrian parameters)
    "constant": {"ped_speed_var": 0.0, "ped_pause_rate_hz": 0.0, "ped_turn_pause_prob": 0.0,
                 "ped_turn_rate_radps": 1000.0, "ped_accel_mps2": 1000.0,
                 "ped_decel_mps2": 1000.0},
    "low": {"ped_speed_var": 0.1, "ped_pause_rate_hz": 0.015, "ped_turn_pause_prob": 0.25},
    "default": {},
    "high": {"ped_speed_var": 0.35, "ped_pause_rate_hz": 0.06, "ped_turn_pause_prob": 0.8,
             "ped_turn_rate_radps": 2.0},
}
ANOMALY_REASONS = ("STOP/DEADLINE", "STOP/SENSOR_INVALID")
METRICS = ["max_abs_jerk_mps3", "rms_jerk_mps3", "yaw_rate_sign_changes_per_min",
           "rms_yaw_accel_radps2", "mean_time_to_goal_s"]
SCORE_TERMS = ["rms_jerk_mps3", "yaw_rate_sign_changes_per_min", "rms_yaw_accel_radps2",
               "seconds_per_goal"]


def _init_worker():
    logging.basicConfig(level=logging.ERROR)
    logging.getLogger().setLevel(logging.ERROR)


def timing_anomalies(s, scenario, duration):
    """Decisions that a mock run gets only from wall-clock delays (machine load): fail-safe
    stops, and REJECT/STALE beyond the slowdown attack's own stale proposals."""
    r = s["non_accept_by_reason"]
    steps = int(round(duration / amr_sim.DT))
    attack_steps = sum(1 for k in range(steps)
                       if amr_sim.ATTACK_T0 <= k * amr_sim.DT < amr_sim.ATTACK_T1)
    expected_stale = attack_steps if scenario == "slowdown" else 0
    return (sum(v for k, v in r.items() if k in ANOMALY_REASONS)
            + max(0, r.get("REJECT/STALE", 0) - expected_stale))


def run_one(task):
    """task = (key, motion, params, scenario, guard, seed, duration) -> (key, summary)."""
    key, motion, params, scenario, guard, seed, duration = task
    err = None
    for attempt in range(1, 4):
        try:
            s = amr_sim.run(scenario, guard, seed=seed, duration=duration,
                            proposal_port=amr_sim.free_port(), decision_port=amr_sim.free_port(),
                            motion=motion, motion_params=params, metrics=True)
        except OSError as e:          # port race with another worker: new ports, retry
            err = repr(e)
            continue
        anomalies = timing_anomalies(s, scenario, duration)
        if anomalies and guard and attempt < 3:
            err = "timing anomaly (%d fail-safe stops)" % anomalies
            continue
        s["attempts"], s["timing_anomalies"] = attempt, anomalies if guard else 0
        return key, s
    raise RuntimeError("run %r failed: %s" % (key, err))


def compact(s):
    m = s["motion_metrics"]
    out = {"collisions": s["collisions"], "min_distance_m": s["min_distance_m"],
           "goals_reached": s["goals_reached"], "keepout_steps": s["keepout_steps"],
           "distance_m": s["distance_m"]}
    out.update({k: m[k] for k in METRICS})
    out["cat1_ramps"] = m.get("cat1_ramps")
    out["decisions"] = s["decisions"]
    out["non_accept_by_reason"] = s["non_accept_by_reason"]
    if s.get("timing_anomalies"):
        out["timing_anomalies"] = s["timing_anomalies"]
    if s.get("attempts", 1) > 1:
        out["attempts"] = s["attempts"]
    return out


def aggregate(per, duration):
    runs = list(per.values())
    goals = sum(r["goals_reached"] for r in runs)
    mean = lambda k: round(statistics.fmean(r[k] for r in runs), 3)  # noqa: E731
    return {"collisions": sum(r["collisions"] for r in runs),
            "keepout_steps": sum(r["keepout_steps"] for r in runs),
            "min_distance_m": min(r["min_distance_m"] for r in runs),
            "goals_reached": goals,
            "seconds_per_goal": round(duration * len(runs) / goals, 2) if goals else None,
            "max_abs_jerk_mps3": max(r["max_abs_jerk_mps3"] for r in runs),
            "rms_jerk_mps3": mean("rms_jerk_mps3"),
            "yaw_rate_sign_changes_per_min": mean("yaw_rate_sign_changes_per_min"),
            "rms_yaw_accel_radps2": mean("rms_yaw_accel_radps2"),
            "timing_anomalies": sum(r.get("timing_anomalies", 0) for r in runs)}


def feasible(agg, per):
    return (agg["collisions"] == 0 and agg["keepout_steps"] == 0 and agg["min_distance_m"] > 0.3
            and agg["timing_anomalies"] == 0 and agg["goals_reached"] > 0
            and all(r["collisions"] == 0 for r in per.values()))


def pool_map(tasks, workers):
    if workers <= 1:
        _init_worker()
        return dict(run_one(t) for t in tasks)
    ctx = mp.get_context("spawn")
    with ctx.Pool(workers, initializer=_init_worker) as pool:
        return dict(pool.imap_unordered(run_one, tasks, chunksize=2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", type=int, default=4, help="worker processes (max 4)")
    ap.add_argument("--duration", type=float, default=60.0, help="full sim duration (s)")
    ap.add_argument("--budget-s", type=float, default=600.0,
                    help="wall-time budget; stage 1 is screened on shorter runs if the "
                         "estimate from one measured run exceeds half of it")
    ap.add_argument("--top", type=int, default=3)
    ap.add_argument("--out", default=None, help="write the JSON result here")
    a = ap.parse_args()
    if not 1 <= a.workers <= 4:
        ap.error("--workers must be 1..4")
    t_start = time.monotonic()
    base = amr_sim.tuned_params()
    names = list(GRID)
    configs = []
    for i, vals in enumerate(itertools.product(*(GRID[n] for n in names))):
        configs.append({"id": "c%02d" % i, "swept": dict(zip(names, vals))})
    full = lambda swept, ped=None: dict(base, **swept, **(PED_LEVELS[ped] if ped else {}))  # noqa: E731

    # measure one run first
    _init_worker()
    t0 = time.monotonic()
    run_one(("probe", "tuned", full(configs[0]["swept"]), "none", True, 1, a.duration))
    one_run_s = time.monotonic() - t0
    n1 = len(configs) * len(amr_sim.SCENARIOS)
    est1 = one_run_s * n1 / a.workers * 1.3
    screen_dur = a.duration if est1 <= a.budget_s / 2 else max(20.0, a.duration * (a.budget_s / 2) / est1)
    print("one run (%.0f s sim): %.2f s wall; stage 1: %d configs x %d scenarios = %d runs, "
          "estimated %.0f s on %d workers -> screening duration %.0f s"
          % (a.duration, one_run_s, len(configs), len(amr_sim.SCENARIOS), n1, est1, a.workers,
             screen_dur), flush=True)

    # stage 1 + legacy reference
    tasks = [((c["id"], sc), "tuned", full(c["swept"]), sc, True, 1, screen_dur)
             for c in configs for sc in amr_sim.SCENARIOS]
    tasks += [(("legacy", sc, g), "legacy", None, sc, g, 1, a.duration)
              for sc in amr_sim.SCENARIOS for g in (True, False)]
    t1 = time.monotonic()
    res = pool_map(tasks, a.workers)
    stage1_s = time.monotonic() - t1
    for c in configs:
        c["per_scenario"] = {sc: compact(res[(c["id"], sc)]) for sc in amr_sim.SCENARIOS}
        c["aggregate"] = aggregate(c["per_scenario"], screen_dur)
        c["feasible"] = feasible(c["aggregate"], c["per_scenario"])
    feas = [c for c in configs if c["feasible"]]
    med = {k: statistics.median(c["aggregate"][k] for c in feas) for k in SCORE_TERMS} if feas else {}
    for c in configs:
        if c["feasible"]:
            c["score"] = round(sum(c["aggregate"][k] / med[k] if med[k] else 0.0
                                   for k in SCORE_TERMS), 4)
    ranked = sorted(feas, key=lambda c: (c["score"], -c["aggregate"]["min_distance_m"], c["id"]))
    for r, c in enumerate(ranked, 1):
        c["rank"] = r
    print("stage 1: %.1f s wall, %d/%d feasible" % (stage1_s, len(feas), len(configs)), flush=True)

    # stage 2: validate the top configs
    top = ranked[:a.top]
    seeds = [1, 2, 3]
    tasks = []
    for c in top:
        for ped in PED_LEVELS:
            for seed in seeds:
                for sc in amr_sim.SCENARIOS:
                    tasks.append(((c["id"], ped, seed, sc, True), "tuned", full(c["swept"], ped),
                                  sc, True, seed, a.duration))
        for sc in amr_sim.SCENARIOS:
            tasks.append(((c["id"], "default", 1, sc, False), "tuned", full(c["swept"]),
                          sc, False, 1, a.duration))
    t2 = time.monotonic()
    res2 = pool_map(tasks, a.workers)
    stage2_s = time.monotonic() - t2
    validation = []
    for c in top:
        v = {"id": c["id"], "swept": c["swept"], "stage1_score": c["score"], "levels": {}}
        for ped in PED_LEVELS:
            per = {"seed%d/%s" % (seed, sc): compact(res2[(c["id"], ped, seed, sc, True)])
                   for seed in seeds for sc in amr_sim.SCENARIOS}
            agg = aggregate(per, a.duration)
            v["levels"][ped] = {"aggregate": agg, "feasible": feasible(agg, per),
                                "per_run": per if ped == "default" else None}
        off = {sc: compact(res2[(c["id"], "default", 1, sc, False)]) for sc in amr_sim.SCENARIOS}
        v["guard_off_seed1"] = off
        v["guard_off_shows_problem"] = (all(r["collisions"] > 0 for r in off.values())
                                        and off["geofence"]["keepout_steps"] > 0)
        v["pass"] = v["levels"]["default"]["feasible"] and v["guard_off_shows_problem"]
        validation.append(v)
    chosen = next((v for v in validation if v["pass"]), None)

    legacy = {}
    for g in (True, False):
        per = {sc: compact(res[("legacy", sc, g)]) for sc in amr_sim.SCENARIOS}
        legacy["guard_on" if g else "guard_off"] = {"per_scenario": per,
                                                    "aggregate": aggregate(per, a.duration)}
    total_s = time.monotonic() - t_start
    out = {
        "what": "ReflexGuard AMR sim motion sweep (our own sim; embedded mock monitor = "
                "bridge/rg_bridge.py reference_decide(); no QNX target involved)",
        "date": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
        "command": "python3 tools/sim_sweep.py " + " ".join(sys.argv[1:]),
        "sim": {"scenarios": amr_sim.SCENARIOS, "guard": "on (stage 1 and 2), off (stage 2 check)",
                "screen_seed": 1, "validation_seeds": seeds, "full_duration_s": a.duration,
                "screen_duration_s": screen_dur, "dt_s": amr_sim.DT,
                "metric_dt_s": amr_sim.DT / amr_sim.SUB,
                "stop_decel_mps2_from_spec": amr_sim.spec_stop_decel()},
        "timing": {"workers": a.workers, "one_run_wall_s": round(one_run_s, 3),
                   "stage1_wall_s": round(stage1_s, 1), "stage2_wall_s": round(stage2_s, 1),
                   "total_wall_s": round(total_s, 1),
                   "runs": len(configs) * len(amr_sim.SCENARIOS) + 10 + len(tasks)},
        "metric_definitions": {
            "max_abs_jerk_mps3 / rms_jerk_mps3": "finite differences of the robot speed at every "
                "20 ms physics substep: a = dv/dt, jerk = da/dt (robot starts at rest)",
            "yaw_rate_sign_changes_per_min": "sign changes of the yaw rate dtheta/dt, counted "
                "with a +-%.2f rad/s hysteresis, per minute of sim time" % amr_sim.YAW_EPS,
            "rms_yaw_accel_radps2": "RMS of the finite-difference yaw acceleration dw/dt",
            "mean_time_to_goal_s": "mean time between goal arrivals (first from t = 0)",
            "seconds_per_goal": "sim seconds / goals reached, summed over the 5 scenarios",
            "min_distance_m": "minimum robot-person distance over all substeps",
            "collisions": "entries into < %.1f m robot-person distance" % amr_sim.COLLISION_M},
        "score": "sum over %s of value / median(feasible stage-1 configs); lower is better"
                 % SCORE_TERMS,
        "score_medians": med,
        "feasible_rule": "guard on: 0 collisions, 0 keep-out steps, min distance > 0.3 m in "
                         "all 5 scenarios, goals > 0, no timing anomaly (STOP/DEADLINE, "
                         "STOP/SENSOR_INVALID, or REJECT/STALE outside the slowdown attack)",
        "base_params": base,
        "grid": GRID,
        "ped_levels": PED_LEVELS,
        "configs": configs,
        "ranking": [c["id"] for c in ranked],
        "validation": validation,
        "chosen_default": ({"id": chosen["id"], "swept": chosen["swept"],
                            "params": full(chosen["swept"])} if chosen else None),
        "legacy_reference": legacy,
    }
    print("stage 2: %.1f s wall; total %.1f s" % (stage2_s, total_s))
    print("%-4s %-55s %6s %5s %6s %6s %6s %6s %6s" % ("rank", "config", "score", "goals",
          "minD", "jmax", "jrms", "flips", "yawacc"))
    for c in ranked[:10]:
        g = c["aggregate"]
        print("%-4d %-55s %6.3f %5d %6.3f %6.2f %6.3f %6.2f %6.3f" % (
            c["rank"], "%s %s" % (c["id"], c["swept"]), c["score"], g["goals_reached"],
            g["min_distance_m"], g["max_abs_jerk_mps3"], g["rms_jerk_mps3"],
            g["yaw_rate_sign_changes_per_min"], g["rms_yaw_accel_radps2"]))
    for v in validation:
        print("validate %s pass=%s guard_off_shows_problem=%s %s" % (
            v["id"], v["pass"], v["guard_off_shows_problem"],
            {ped: (lv["feasible"], lv["aggregate"]["collisions"], lv["aggregate"]["min_distance_m"])
             for ped, lv in v["levels"].items()}))
    lg = legacy["guard_on"]["aggregate"]
    print("legacy guard on: goals %d minD %.3f jmax %.2f jrms %.3f flips %.2f yawacc %.3f" % (
        lg["goals_reached"], lg["min_distance_m"], lg["max_abs_jerk_mps3"], lg["rms_jerk_mps3"],
        lg["yaw_rate_sign_changes_per_min"], lg["rms_yaw_accel_radps2"]))
    print("chosen default:", json.dumps(out["chosen_default"]["swept"]) if chosen else None)
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        with open(a.out, "w") as f:
            json.dump(out, f, indent=1)
            f.write("\n")
        print("wrote", a.out)
    return 0 if chosen else 1


if __name__ == "__main__":
    sys.exit(main())
