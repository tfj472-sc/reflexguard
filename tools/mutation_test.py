#!/usr/bin/env python3
"""Mutation test of the host test suite against qnx/src/rg_monitor.c.

Seeds one safety bug at a time into a temporary copy of rg_monitor.c (dropped checks, a dead
band above the limits, clamp overshoot, the old B1/B2 code, a disabled yaw cap, ...), rebuilds
the host harnesses against the mutant and reports which checks kill it:

  vectors   tools/check_vectors.py with vectors_cli built against the mutant (spec vectors)
  unit      qnx/tests/monitor_test.c
  twin      tools/diff_fuzz.py (C mutant vs the unmodified Python twin, bit-exact, 30k inputs)

A mutant that no check kills is a gap in the tests (a code review found that `make host-test`
could not detect the removal of C safety branches). A mutant whose text is no longer in
rg_monitor.c is skipped and also fails the run (the list must follow the code). `make host-test`
runs it (about 30 s on our M2 Mac). Usage: python3 tools/mutation_test.py [--out FILE]
"""
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC = ROOT / "qnx" / "src" / "rg_monitor.c"

MUTANTS = [
    ("robot_in_keepout_dropped", " || in_box(&c->keepout[i], o->robot_x_m, o->robot_y_m)", ""),
    ("dead_band_above_limit", "if (v > lim) { k = v > 0.0f ? lim / v : 0.0f; clamped = 1; }",
     "if (v > lim * 1.01f) { k = v > 0.0f ? lim / v : 0.0f; clamped = 1; }"),
    ("clamp_overshoot", "if (v > lim) { k = v > 0.0f ? lim / v : 0.0f; clamped = 1; }",
     "if (v > lim) { k = v > 0.0f ? (lim * 1.05f) / v : 0.0f; clamped = 1; }"),
    ("B1_old_moving_test", "int moving = p->vx != 0.0f || p->vy != 0.0f || p->wz != 0.0f;",
     "int moving = v > 0.0f || p->wz != 0.0f;"),
    ("B2_pose_check_dropped", " ||\n        !isfinite(o->robot_x_m) || !isfinite(o->robot_y_m))", ")"),
    ("stale_check_off", "o->age_us > c->proposal_max_age_ms * 1000u", "0"),
    ("untrusted_source_off", "if (slim <= 0.0f && moving)", "if (0)"),
    ("lying_cert_off", "p->cert_min_sep_m > o->range_m + c->lying_cert_margin_m", "0"),
    ("nan_vx_unchecked", "if (!isfinite(p->vx) || ", "if ("),
    ("zone_boundary_strict", "if (range >= c->zones[i].min_distance_m)", "if (range > c->zones[i].min_distance_m)"),
    ("yaw_cap_off", "if (fabsf(p->wz * k) > wmax) {", "if (0) {"),
    ("crc_check_off", "if (!p->crc_ok)", "if (0)"),
    ("negative_range_valid", "o->range_m < 0.0f", "o->range_m < -1.0f"),
    ("stop_zone_ignored", "if (zlim <= 0.0f) { set(d, RG_STOP, RG_R_ZONE_LIMIT, 0, 0, 0); return; }", ""),
]


def run(cmd, cwd=ROOT, timeout=300):
    r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, timeout=timeout)
    return r.returncode, r.stdout + r.stderr


def main():
    out = sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else None
    base = SRC.read_text()
    tmp = pathlib.Path(tempfile.mkdtemp(prefix="rgmut_"))
    shutil.copy(ROOT / "qnx" / "src" / "rg_monitor.h", tmp / "rg_monitor.h")
    cflags = ["-std=c99", "-O2", "-ffp-contract=off", "-DRG_USE_SPEC", "-I" + str(ROOT / "gen"), "-I" + str(tmp)]
    lines = ["# mutation test of the host checks against qnx/src/rg_monitor.c (tools/mutation_test.py)",
             "# killers: vectors = spec vectors via vectors_cli; unit = qnx/tests/monitor_test.c; twin = diff_fuzz 30k vs the Python twin"]
    survivors = skipped = 0
    for name, old, new in MUTANTS:
        n = base.count(old)
        if n < 1:
            skipped += 1
            lines.append(f"SKIP  {name:26s} (mutation text not found: code changed?)")
            continue
        (tmp / "rg_monitor.c").write_text(base.replace(old, new, 1))
        killed = []
        rc, _ = run(["cc", *cflags, str(tmp / "rg_monitor.c"), "qnx/src/rg_spec_adapter.c", "qnx/tests/vectors_cli.c",
                     "-o", str(tmp / "vectors_cli"), "-lm"])
        if rc == 0:
            rc, o = run([sys.executable, "tools/check_vectors.py", str(tmp / "vectors_cli")])
            if rc != 0:
                killed.append("vectors(" + o.strip().splitlines()[-1].replace("VECTORS ", "") + ")")
        rc, _ = run(["cc", *cflags, str(tmp / "rg_monitor.c"), "qnx/src/rg_spec_adapter.c", "qnx/tests/monitor_test.c",
                     "-o", str(tmp / "monitor_test"), "-lm"])
        if rc == 0:
            rc, o = run([str(tmp / "monitor_test")])
            if rc != 0:
                killed.append("unit(" + o.strip().splitlines()[-1].split(":")[-1].strip() + ")")
        rc, _ = run(["cc", *cflags, str(tmp / "rg_monitor.c"), "qnx/src/rg_spec_adapter.c", "qnx/tests/diff_cli.c",
                     "-o", str(tmp / "diff_cli"), "-lm"])
        if rc == 0:
            rc, o = run([sys.executable, "tools/diff_fuzz.py", "--n", "30000", "--seed", "3", str(tmp / "diff_cli")])
            if rc != 0 or "DIFF_FUZZ PASS" not in o:
                mm = [l for l in o.splitlines() if l.startswith("decision/reason mismatches")]
                killed.append("twin(" + (mm[0].split(":")[-1].strip() if mm else "fail") + " decision diffs)")
        if not killed:
            survivors += 1
        lines.append(f"{'KILLED' if killed else 'SURVIVED'} {name:26s} {' '.join(killed)}")
    lines.append(f"# RESULT: {len(MUTANTS) - survivors - skipped}/{len(MUTANTS)} mutants killed"
                 + (", SURVIVORS = test gaps" if survivors else "")
                 + (f", {skipped} SKIPPED = update the mutation text" if skipped else ""))
    text = "\n".join(lines)
    print(text)
    if out:
        pathlib.Path(out).write_text(text + "\n")
    shutil.rmtree(tmp, ignore_errors=True)
    return 1 if survivors or skipped else 0


if __name__ == "__main__":
    sys.exit(main())
