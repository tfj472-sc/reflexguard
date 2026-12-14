#!/usr/bin/env python3
"""Differential fuzzing: the C monitor (rg_decide, via qnx/tests/diff_cli.c) against the
Python reference monitor (bridge/rg_bridge.reference_decide), bit-exact.

Every input is a real 64-byte wire packet plus an observation (range, age, robot position).
Inputs are edge-biased: zero / negative zero / subnormals / the B1 underflow threshold /
NaN payloads / infinities / FLT_MAX, the spec's zone, speed and keep-out boundaries and
their 1-ulp neighbours, bad magic, bad CRC, out-of-range source bytes, lying certificates,
stale ages around 150 ms, random bit patterns. For each input the two monitors must agree
on decision, reason and the applied (vx, vy, wz) as float32 bit patterns.

Usage:
  diff_fuzz.py --n 200000 --seed 1 build/diff_cli                     # local binary
  diff_fuzz.py --n 50000 --remote "QNX_SUDO=0 tools/qnx_target.sh build/diff_cli_qnx"   # QNX target
  diff_fuzz.py ... --out results/diff_fuzz_<name>.txt
build/diff_cli: "make host-test" builds it (and does not run it) with the Makefile's CFLAGS,
-ffp-contract=off included: without it clang may fuse a multiply-add and flip a decision
(docs/assurance.md, FMA contraction).
build/diff_cli_qnx: the qcc line in tools/regress_target.sh (make qnx does not build it). On the
build VM, from the repo root, qnx_target.sh copies the binary to /tmp on the target before it
runs it; QNX_SUDO=0 keeps the inputs on its stdin (by default the script runs the binary under
"echo PASSWORD | sudo -S").
Exit status 0 iff there is no difference in decision/reason (applied-value ulp differences
are reported separately, because they can come from compiler FP contraction, see
docs/assurance.md F3).
"""
import argparse
import math
import os
import random
import struct
import subprocess
import sys
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "bridge"))
import logging  # noqa: E402
import rg_bridge as rg  # noqa: E402

logging.getLogger("rg.monitor").setLevel(logging.ERROR)
MAGIC = 0x31504752


def fbits(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


def bfloat(b):
    return struct.unpack("<f", struct.pack("<I", b & 0xFFFFFFFF))[0]


def neigh(x):
    """x and its float32 neighbours (1 ulp down/up)."""
    b = fbits(x)
    out = [b]
    if x != 0.0:
        out += [b - 1, b + 1]
    return out


SPECIAL = [fbits(0.0), 0x80000000, 0x7FC00000, 0xFFC00000, 0x7F800001, 0x7F800000, 0xFF800000,
           0x7F7FFFFF, 0xFF7FFFFF, 0x00000001, 0x80000001, 0x007FFFFF, 0x00800000,
           fbits(2.0 ** -75), fbits(2.0 ** -76), fbits(-(2.0 ** -75)), fbits(1e-30), fbits(-1e-30),
           fbits(1e-7), fbits(1e19), fbits(-1e19), fbits(1.9e19), fbits(1e20)]
SPEEDS = [b for s in (0.25, 0.5, 1.0, 1.5) for b in neigh(s) + neigh(-s)]
RANGES = [b for r in (0.6, 1.2, 2.5) for b in neigh(r)] + [fbits(0.0), 0x80000000, fbits(-0.001),
                                                            0x7FC00000, 0x7F800000, 0xFF800000]
BOX = [b for v in (8.0, 10.0, 0.0, 2.0) for b in neigh(v)] + [0x80000000]


def pick_vel(r):
    u = r.random()
    if u < 0.30:
        return fbits(r.uniform(-3.0, 3.0))
    if u < 0.50:
        return fbits(0.0)
    if u < 0.70:
        return r.choice(SPECIAL)
    if u < 0.90:
        return r.choice(SPEEDS)
    return r.getrandbits(32)


def pick_pos(r, lo=-2.0, hi=12.0):
    u = r.random()
    if u < 0.55:
        return fbits(r.uniform(lo, hi))
    if u < 0.85:
        return r.choice(BOX)
    if u < 0.95:
        return r.choice(SPECIAL)
    return r.getrandbits(32)


def pick_range(r):
    u = r.random()
    if u < 0.55:
        return fbits(r.uniform(0.0, 6.0))
    if u < 0.90:
        return r.choice(RANGES)
    return r.choice(SPECIAL)


def make_case(r, i):
    rng_b = pick_range(r)
    rngf = bfloat(rng_b)
    vx, vy, wz = pick_vel(r), pick_vel(r), pick_vel(r)
    if r.random() < 0.25:                 # pure rotations / pure lateral moves
        vx = fbits(0.0)
    u = r.random()
    source = r.choice((0, 1, 2, 3)) if u < 0.9 else r.randrange(256)
    flags = r.choice((0, 1)) if r.random() < 0.9 else r.randrange(256)
    u = r.random()
    if u < 0.4 and math.isfinite(rngf):
        cs = fbits(rngf)                                    # honest certificate
    elif u < 0.7 and math.isfinite(rngf):
        cs = r.choice(neigh(rngf + 0.5) if rngf + 0.5 != 0 else [fbits(0.5)])   # cross-check boundary
    elif u < 0.9:
        cs = fbits(r.uniform(0.0, 12.0))
    else:
        cs = r.choice(SPECIAL)
    cv = fbits(r.uniform(0.0, 2.0)) if r.random() < 0.9 else r.choice(SPECIAL)
    tx, ty = pick_pos(r), pick_pos(r, -2.0, 6.0)
    seq = i + 1
    t_sent = 1_000_000_000_000 + i * 1000
    magic = MAGIC if r.random() < 0.97 else r.choice((0, MAGIC ^ 1, r.getrandbits(32)))
    body = struct.pack("<IIQIIIBBHIIII", magic, seq, t_sent, vx, vy, wz, source, flags,
                       r.randrange(65536), cs, cv, tx, ty)
    body += bytes(r.getrandbits(8) for _ in range(12)) if r.random() < 0.1 else bytes(12)
    crc = zlib.crc32(body) & 0xFFFFFFFF
    if r.random() < 0.03:
        crc ^= 1 << r.randrange(32)
    pkt = body + struct.pack("<I", crc)
    u = r.random()
    if u < 0.5:
        age_us = r.randrange(0, 150_001)
    elif u < 0.8:
        age_us = r.choice((0, 149_999, 150_000, 150_001, 150_002, 0xFFFFFFFF))
    else:
        age_us = r.randrange(0, 1 << 32)
    rx, ry = pick_pos(r), pick_pos(r, -2.0, 6.0)
    return pkt, rng_b, age_us, rx, ry, t_sent


def fmt(b):
    x = bfloat(b)
    if math.isnan(x):
        return "nan"
    if math.isinf(x):
        return "inf" if x > 0 else "-inf"
    return x.hex()


def py_decide(pkt, rng_b, age_us, rx, ry, t_sent):
    rngf = bfloat(rng_b)
    now_ns = t_sent + age_us * 1000
    d = rg.reference_decide(pkt, None if math.isnan(rngf) else rngf, now_ns,
                            robot_xy=(bfloat(rx), bfloat(ry)))
    return d.name, d.reason_name, (d.applied_vx, d.applied_vy, d.applied_wz)


def f32bits(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("binary", nargs="?", default=None)
    ap.add_argument("--remote", default=None, help="shell command that runs diff_cli on the target")
    ap.add_argument("--n", type=int, default=100_000)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--chunk", type=int, default=50_000)
    ap.add_argument("--out", default=None)
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    cmd = ["sh", "-c", a.remote] if a.remote else [a.binary or "build/diff_cli"]
    r = random.Random(a.seed)
    t0 = time.time()
    n = dec_mismatch = ulp_mismatch = 0
    reasons = {}
    examples = []          # decision mismatches first (up to 10), then value mismatches (up to 10)
    vexamples = []
    i = 0
    while i < a.n:
        cases = [make_case(r, i + k) for k in range(min(a.chunk, a.n - i))]
        i += len(cases)
        lines = "".join(f"{c[0].hex()} {fmt(c[1])} {c[2]} {fmt(c[3])} {fmt(c[4])}\n" for c in cases)
        res = subprocess.run(cmd, input=lines, capture_output=True, text=True)
        out = res.stdout.split("\n")
        if len(out) < len(cases):
            print("C harness returned too few lines:", len(out), res.stderr[:400]); sys.exit(2)
        for c, line in zip(cases, out):
            n += 1
            parts = line.split()
            pd, pr, pv = py_decide(*c)
            reasons[pr] = reasons.get(pr, 0) + 1
            if len(parts) != 5:
                dec_mismatch += 1
                examples.append(("NO-OUTPUT", line, c)); continue
            cd, cr = parts[0], parts[1]
            cv = tuple(float.fromhex(x) if x not in ("nan", "-nan", "inf", "-inf") else float(x) for x in parts[2:5])
            if (cd, cr) != (pd, pr):
                dec_mismatch += 1
                if len(examples) < 10:
                    examples.append((f"DECISION C={cd}/{cr} PY={pd}/{pr} PYv={pv}", line, c))
            elif any(f32bits(x) != f32bits(y) for x, y in zip(cv, pv)):
                ulp_mismatch += 1
                if len(vexamples) < 10:
                    vexamples.append((f"VALUE C={cv} PY={pv}", line, c))
    dt = time.time() - t0
    rep = [f"# diff_fuzz {a.label} n={n} seed={a.seed} cmd={' '.join(cmd) if not a.remote else a.remote.split()[-1]} "
           f"({dt:.0f} s)",
           "reasons (Python side): " + ", ".join(f"{k} {v}" for k, v in sorted(reasons.items(), key=lambda t: -t[1])),
           f"decision/reason mismatches: {dec_mismatch}",
           f"applied-value bit mismatches (decision equal): {ulp_mismatch}"]
    for kind, line, c in examples + vexamples:
        rep.append(f"  {kind}\n    pkt={c[0].hex()} range={fmt(c[1])} age_us={c[2]} robot=({fmt(c[3])},{fmt(c[4])})\n    C: {line}")
    rep.append("DIFF_FUZZ " + ("PASS" if dec_mismatch == 0 and ulp_mismatch == 0 else
                               "DECISION-MISMATCH" if dec_mismatch else "VALUE-ULP-MISMATCH-ONLY"))
    text = "\n".join(rep)
    print(text)
    if a.out:
        with open(a.out, "w") as f:
            f.write(text + "\n")
    sys.exit(0 if dec_mismatch == 0 else 1)


if __name__ == "__main__":
    main()
