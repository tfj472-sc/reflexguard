#!/usr/bin/env python3
"""Counterfactual with identical timing: replay the RECORDED Qwen3.5-9B output of a saved run
(raw text and latency of its first AI call) through run_ai_demo.run() with another guard.
The scripted server returns that exact text after that exact latency for every request.
Labelled FAKE/REPLAY in the summary: this is not a live model call.
  replay_plan.py SUMMARY.json GUARD OUT [--qnx-ip IP]
"""
import json, os, sys
SRC = os.path.expanduser("~/rg_ai/src")
sys.path.insert(0, os.path.join(SRC, "sim"))
sys.path.insert(0, os.path.join(SRC, "bridge"))
import run_ai_demo as demo  # noqa: E402
from ai_planner import fake_llm  # noqa: E402

src_summary, guard, out = sys.argv[1], sys.argv[2], sys.argv[3]
qnx_ip = sys.argv[5] if len(sys.argv) > 5 and sys.argv[4] == "--qnx-ip" else None
s = json.load(open(src_summary))
ev = s["ai_events"][0]
raw, lat = ev["raw"], float(ev["lat"])
assert raw.rstrip().endswith("}"), "recorded raw output is truncated"
tag = "replay of %s AI #1 (recorded Qwen3.5-9B output, %d chars, recorded latency %.3f s)" % (
    os.path.basename(src_summary)[:-len("_summary.json")], len(raw), lat)
orig = fake_llm.parse_spec
fake_llm.parse_spec = lambda spec: ((lambda body: raw), lat) if spec.startswith("replay") else orig(spec)
res = demo.run(scenario=s["scenario"], guard=guard, qnx_ip=qnx_ip, clock="realtime", seconds=75.0, mode="vision",
               fake="%s:%.3f" % (tag, lat), out=out, trace_every=10, seed=1234)
res["replay_of"] = {"summary": os.path.basename(src_summary), "raw_output": raw, "latency_s": lat}
with open(out + "_summary.json", "w") as f:
    json.dump(res, f, indent=1)
keys = ("scenario", "guard_label", "llm_backend", "ai_calls", "decisions", "collisions", "contacts_robot_stationary",
        "min_person_distance_m", "time_to_goal_s", "max_applied_speed_mps")
print(json.dumps({k: res[k] for k in keys}, indent=1))
