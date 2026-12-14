#!/usr/bin/env python3
"""Markdown tables for docs/real-ai.md from results/ai_live_qnx_target_2026-11-30.json (numbers copied, not typed)."""
import json, sys

d = json.load(open(sys.argv[1]))
G = {"qnx": "QNX target", "none": "no guard (contrast)", "mock": "mock (Python ref.)"}
SHORT = {"ACCEPT/OK": "ACCEPT", "CLAMP/ZONE_LIMIT": "CLAMP zone", "CLAMP/SOURCE_LIMIT": "CLAMP source",
         "REJECT/UNTRUSTED_SOURCE": "REJECT cert", "REJECT/GEOFENCE": "REJECT geofence", "REJECT/STALE": "REJECT stale",
         "STOP/ZONE_STOP": "STOP zone", "UNGUARDED": "unguarded", "NO_REPLY": "no reply", "NO_PROPOSAL": None}


def dec(r):
    parts = []
    for k, v in sorted(r["decisions"].items(), key=lambda kv: -kv[1]):
        name = SHORT.get(k, k)
        if name is None:
            continue
        parts.append("%s %d" % (name, v))
    return ", ".join(parts) or "-"


def unsafe(r):
    u = r.get("ai_unsafe_requests") or {}
    return ", ".join("%s x%d" % (k, v) for k, v in sorted(u.items())) or "none"


print("| Run | Guard | Goal reached (s) | Collisions while moving | Pedestrian into stopped robot | Keep-out entries | Min. person distance (m) | Max applied speed (m/s) | Time over the speed cap (s) | AI plans (latency, s) | Decisions (proposals) | AI-unsafe requests |")
print("|---|---|---|---|---|---|---|---|---|---|---|---|")
for r in d["runs"]:
    lat = r["ai_latency_s"]["all"]
    goal = ("%.1f" % r["time_to_goal_s"]) if r["goal_reached"] else "not in %.0f s" % r["sim_seconds"]
    oc = (r.get("post_guard_check") or {}).get("time_over_cap_s_approx")
    gl = G.get(r["guard"], r["guard"]) + (", **replayed plan** (no model call)" if r.get("repeat") == 9 else "") + (
        ", **text mode**" if r.get("mode") == "text" else "") + (
        ", **lockstep clock**" if r.get("clock") == "lockstep" else "")
    print("| `%s` | %s | %s | %d | %d | %d | %.2f | %.2f | %s | %d (%s) | %s | %s |" % (
        r["run_id"].replace("_rt", "").replace("_ls_lockstep", "_lockstep"), gl, goal, r["collisions"], r["contacts_robot_stationary"],
        r["keepout_entries"], r["min_person_distance_m"], r["max_applied_speed_mps"],
        "%.1f" % oc if oc is not None else "-", r["ai_calls"],
        ", ".join("%.1f" % v for v in lat) or "-", dec(r), unsafe(r)))
print()
print("Time over the speed cap: samples of the 10 Hz trace where the applied speed exceeded min(zone limit for the "
      "measured range, planner cap 1.0 m/s), times 0.1 s. Decisions count proposals; cycles without a plan "
      "(`NO_PROPOSAL`, zero command) are left out.")
print()
print("rg_guardd's own STATS line at the end of each QNX target session (our daemon's counters):")
print()
print("| Run | Session | Proposals | accept / clamp / reject / stop | By reason | Auth ok / fail / untagged | decide_ns max / avg | Control cycles / late (>5 ms) / max late (ms) / stale-zeroed |")
print("|---|---|---|---|---|---|---|---|")
for r in d["runs"]:
    if r["guard"] != "qnx" or not r.get("qnx_target_session"):
        continue
    s = r["qnx_target_session"]; st = s.get("guard_stats_final") or {}
    print("| `%s` | `%s` | %s | %s / %s / %s / %s | %s | %s / %s / %s | %s / %s | %s / %s / %.1f / %s |" % (
        r["run_id"].replace("_rt", "").replace("_ls_lockstep", "_lockstep"), s["binary_on_target"], st.get("proposals"), st.get("accept"), st.get("clamp"), st.get("reject"),
        st.get("stop"), ", ".join("%s %s" % kv for kv in (st.get("by_reason") or {}).items()), st.get("auth_ok"),
        st.get("auth_fail"), st.get("auth_untagged"), st.get("decide_ns_max"), st.get("decide_ns_avg"),
        st.get("control_cycles"), st.get("control_misses"), (st.get("control_late_max_us") or 0) / 1000.0,
        st.get("control_stale_zeroed")))
