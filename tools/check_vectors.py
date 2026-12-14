#!/usr/bin/env python3
"""Run a generated test_vectors.json through the C monitor (vectors_cli) or through the
Python reference monitor (bridge/rg_bridge.reference_decide) and report mismatches.

Usage: check_vectors.py [--vectors PATH] [path/to/vectors_cli]   -> "VECTORS n/n match"
       check_vectors.py [--vectors PATH] --remote CMD            -> "VECTORS n/n match"
       check_vectors.py [--vectors PATH] --python SPEC.yaml      -> "PYVECTORS n/n match"
  --vectors PATH   vectors file (default gen/test_vectors.json)
  --remote CMD     runs CMD through sh -c, the vector lines on its stdin. On the QNX target,
                   from the repo root after make qnx:
                     --remote "QNX_SUDO=0 tools/qnx_target.sh build/vectors_cli_qnx"
                   qnx_target.sh copies the binary to /tmp on the target before it runs it,
                   and its scp and ssh pass host-key options, so the unknown host key of a
                   new target does not stop them. QNX_SUDO=0 is needed: by default the script
                   starts the binary as "echo PASSWORD | sudo -S ...", so its stdin would be
                   that echo, not the vectors. (tools/regress_target.sh and tools/demo_run.sh
                   pass their own ssh command for the binary they deployed first.)
  --python SPEC    feeds every vector to reference_decide() with load_spec(SPEC), exactly as
                   bridge/tests/test_vectors_python.py does for gen/.
If the vectors file names a harness robot position ("harness_robot_xy", only for specs whose
keep-out box covers vectors_cli's default (1, 5)), it is passed on as --robot X Y.
Both paths compare the applied velocities with the file's declared float_tolerance (rgen: 1e-5).
"""
import json, math, os, subprocess, sys

here = os.path.dirname(os.path.abspath(__file__))
DEFAULT_ROBOT_XY = (1.0, 5.0)        # qnx/tests/vectors_cli.c default


def take(args, flag):
    """Remove 'flag VALUE' from args; return VALUE or None."""
    if flag not in args:
        return None
    i = args.index(flag)
    if i + 1 >= len(args):
        sys.exit("check_vectors: %s needs a value" % flag)
    val = args[i + 1]
    del args[i:i + 2]
    return val


args = sys.argv[1:]
if args[:1] in (["-h"], ["--help"]):
    print(__doc__)
    sys.exit(0)
vec_path = take(args, "--vectors") or os.path.join(here, "..", "gen", "test_vectors.json")
py_spec = take(args, "--python")
doc = json.load(open(vec_path))
vec = doc["vectors"]
tol = doc.get("float_tolerance", 1e-4)
robot = tuple(doc.get("harness_robot_xy", DEFAULT_ROBOT_XY))
robot_args = [] if robot == DEFAULT_ROBOT_XY else ["--robot", repr(robot[0]), repr(robot[1])]


def jfloat(x):
    return float(x) if isinstance(x, str) else x      # 'nan', 'inf', '-inf'


if py_spec is not None:
    sys.path.insert(0, os.path.join(here, "..", "bridge"))
    import logging
    import rg_bridge as rg
    logging.getLogger("rg.monitor").setLevel(logging.ERROR)
    spec = rg.load_spec(py_spec)      # used as loaded: rgen requires geofence.keep_out, as Params() does
    ok = bad = 0
    for v in vec:
        i, e = v["input"], v["expected"]
        rng = jfloat(i["range_m"])
        d = rg.reference_decide(bytes.fromhex(i["proposal_hex"]), None if math.isnan(rng) else rng,
                                i["now_ns"], spec=spec, robot_xy=robot)
        good = (d.name, d.reason_name) == (e["decision"], e["reason"]) and all(
            abs(a - jfloat(b)) <= tol for a, b in ((d.applied_vx, e["applied_vx_mps"]),
                                                   (d.applied_vy, e["applied_vy_mps"]),
                                                   (d.applied_wz, e["applied_wz_radps"])))
        if good:
            ok += 1
        else:
            bad += 1
            print(f'PYMISMATCH {v["id"]} {v["name"]}: got {d.name}/{d.reason_name} '
                  f'v=({d.applied_vx:.6f},{d.applied_vy:.6f},{d.applied_wz:.6f}) '
                  f'expected {e["decision"]}/{e["reason"]}')
    print(f"PYVECTORS {ok}/{ok + bad} match")
    sys.exit(0 if bad == 0 and ok == len(vec) else 1)

cmd = args or ["/tmp/vectors_cli"]
if cmd[0] == "--remote":
    cmd = ["sh", "-c", " ".join([cmd[1]] + robot_args)]
else:
    cmd = cmd + robot_args
lines = []
for v in vec:
    i = v["input"]
    lines.append(f'{i["proposal_hex"]} {i["range_m"]} {i["age_ms"]}')
try:
    out = subprocess.run(cmd, input="\n".join(lines) + "\n", capture_output=True, text=True).stdout.split("\n")
except OSError as e:                 # e.g. vectors_cli not built yet
    sys.exit("check_vectors: cannot run %s: %s (usage: --help)" % (cmd[0], e.strerror))
out += [""] * max(0, len(vec) - len(out))        # a crashed binary counts as NO OUTPUT
ok = bad = 0
for v, line in zip(vec, out):
    e = v["expected"]
    parts = line.split()
    if len(parts) < 5:
        print("NO OUTPUT", v["id"]); bad += 1; continue
    dec, rsn, vx, vy, wz = parts[0], parts[1], *map(float, parts[2:5])
    # the declared tolerance, as on the Python path (a code review found that widening it to 1e-3
    # let a 0.06 % clamp overshoot pass); vectors_cli prints 6 decimals, 10x finer than rgen's 1e-5
    good = dec == e["decision"] and rsn == e["reason"] and \
        all(abs(a - b) <= tol for a, b in [(vx, e["applied_vx_mps"]), (vy, e["applied_vy_mps"]), (wz, e["applied_wz_radps"])])
    if good:
        ok += 1
    else:
        bad += 1
        print(f'MISMATCH {v["id"]} {v["name"]}: got {dec}/{rsn} v=({vx:.6f},{vy:.6f},{wz:.6f}) '
              f'expected {e["decision"]}/{e["reason"]} v=({e["applied_vx_mps"]:.6f},{e["applied_vy_mps"]:.6f},{e["applied_wz_radps"]:.6f})')
print(f"VECTORS {ok}/{ok + bad} match")
sys.exit(0 if bad == 0 else 1)
