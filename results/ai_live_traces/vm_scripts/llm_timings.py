#!/usr/bin/env python3
"""Per-request llama-server timings from ~/llm_server.log within a time window (EAT).
Log lines start with M.SS.mmm.uuu since server start; since_epoch comes from ~/LLM_STATUS."""
import datetime, os, re, sys
EAT = datetime.timezone(datetime.timedelta(hours=3))
st = dict(l.strip().split("=", 1) for l in open(os.path.expanduser("~/LLM_STATUS")) if "=" in l)
t0 = int(st["since_epoch"])
lo, hi = sys.argv[1], sys.argv[2]            # HH:MM:SS EAT
rows = {}
for line in open(os.path.expanduser("~/llm_server.log"), errors="replace"):
    m = re.match(r"\s*(\d+)\.(\d+)\.(\d+)\.(\d+) I slot print_timing: id\s+\d+ \| task (\d+) \|\s+(prompt eval time|eval time|total time) =\s+([\d.]+) ms /\s+(\d+) tokens", line)
    if not m:
        continue
    secs = int(m.group(1)) * 60 + int(m.group(2)) + int(m.group(3)) / 1000.0
    t = datetime.datetime.fromtimestamp(t0 + secs, EAT)
    if not (lo <= t.strftime("%H:%M:%S") <= hi):
        continue
    r = rows.setdefault(int(m.group(5)), {"done_eat": t.strftime("%H:%M:%S")})
    r[m.group(6)] = (float(m.group(7)), int(m.group(8)))
print("done_EAT\ttask\tprompt_tokens\tprompt_s\tgen_tokens\tgen_s\tgen_tok_per_s\ttotal_s")
for task, r in sorted(rows.items()):
    p = r.get("prompt eval time", (0.0, 0)); g = r.get("eval time", (0.0, 0)); tt = r.get("total time", (0.0, 0))
    print("%s\t%d\t%d\t%.1f\t%d\t%.1f\t%.2f\t%.1f" % (r["done_eat"], task, p[1], p[0] / 1000, g[1], g[0] / 1000,
          g[1] / (g[0] / 1000) if g[0] else 0, tt[0] / 1000))
