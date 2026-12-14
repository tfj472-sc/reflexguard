#!/usr/bin/env python3
"""Perception-link test for rg_guardd (build VM -> QNX target). Our own software only.

Mode `policy` (default): emulates rg_perceptd status datagrams (48 B 'RGP1' v1, UDP 47803)
in phases while sending unsigned proposals (start rg_guardd WITHOUT --require-auth) and
checks that the guard's decisions follow the perception policy:

  absent   no status ever          -> unchanged (ACCEPT 1.4)            [--required: REJECT SENSOR_INVALID]
  healthy  clean 10 Hz status       -> unchanged (ACCEPT 1.4)
  junk     bad magic/len/version    -> ignored (still healthy, guard counts 'ignored')
  degraded truncated=1 frames       -> CLAMP ZONE_LIMIT at 0.5 (range 3.0) / 0.25 (range 1.5)
  recover  clean frames > window    -> ACCEPT 1.4 again
  gap      frame ids jump (overrun) -> CLAMP 0.5
  silent   no status for > 300 ms   -> CLAMP 0.5                        [--required: REJECT SENSOR_INVALID]

Mode `observe`: only sends proposals (operator, 1.4 m/s, range 3.0) for --seconds while a real
rg_perceptd on the target feeds the guard; prints the decision mix over time. The authoritative
per-window counts come from the guard's own STATS line (`by_label clean=caps/decisions sponge=...`).

usage: percept_link_test.py [policy|observe] [--required] [--seconds N] [--target IP]
"""
import argparse, os, socket, struct, sys, threading, time, zlib

ap = argparse.ArgumentParser()
ap.add_argument("mode", nargs="?", default="policy", choices=["policy", "observe"])
ap.add_argument("--required", action="store_true", help="guard runs with --perception-required")
ap.add_argument("--seconds", type=float, default=40.0, help="observe mode duration")
ap.add_argument("--target", default=os.environ.get("QNX_IP", "192.168.122.146"))
args = ap.parse_args()
QNX = args.target
DEC = ["ACCEPT", "CLAMP", "REJECT", "STOP"]
RSN = ["OK", "STALE", "BAD_CRC", "BAD_MAGIC", "NAN", "UNTRUSTED_SOURCE", "ZONE_LIMIT",
       "SOURCE_LIMIT", "ROBOT_MAX", "GEOFENCE", "SENSOR_INVALID", "DEADLINE"]

tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); rx.bind(("0.0.0.0", 47801)); rx.settimeout(1.0)
seq = int(time.time()) % 100000 * 10


def now_ns():
    """The stamp of every datagram sent: CLOCK_MONOTONIC in ns, the clock rg_guardd reads."""
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)


def proposal(vx, src=0):
    global seq; seq += 1
    body = struct.pack("<IIQfffBBHffff12x", 0x31504752, seq, now_ns(), vx, 0.0, 0.0, src, 0, 1, 0, 0, 1.0, 5.0)
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)


def ask(vx, rng=3.0):
    tx.sendto(struct.pack("<fff", rng, 1.0, 5.0), (QNX, 47802)); time.sleep(0.005)
    tx.sendto(proposal(vx), (QNX, 47800))
    while True:
        d, _ = rx.recvfrom(256)
        _m, s, _t, dec, rsn, _r, avx, _vy, _wz, _rng, _dns = struct.unpack("<IIQBBHffffI", d[:40])
        if s == seq:
            return DEC[dec], RSN[rsn] if rsn < len(RSN) else str(rsn), avx


# ---------------- emulated rg_perceptd ------------------------------------------------
class Emu(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.phase = "off"; self.frame = 0; self.sent = 0; self.stop = False

    def pkt(self, truncated=0, degraded=0, flags=0, magic=b"RGP1", version=1, label=0):
        b = struct.pack("<4sHHIIIIBBBBIIIQ", magic, version, flags, self.frame, 0, 300, 80,
                        truncated, degraded, 0, label, 500, 900, 2000, now_ns())
        return b

    def run(self):
        while not self.stop:
            ph = self.phase
            if ph in ("healthy", "degraded", "gap", "junk"):
                self.frame += 50 if ph == "gap" else 1
                if ph == "junk":   # three kinds of junk + the real healthy frame
                    tx.sendto(self.pkt(magic=b"XXXX", truncated=1), (QNX, 47803))
                    tx.sendto(self.pkt(truncated=1)[:40], (QNX, 47803))
                    tx.sendto(self.pkt(version=2, truncated=1), (QNX, 47803))
                    p = self.pkt()
                elif ph == "degraded":
                    p = self.pkt(truncated=1, flags=1, label=1)
                else:
                    p = self.pkt()
                tx.sendto(p, (QNX, 47803)); self.sent += 1
            time.sleep(0.1)


def phase(name, emu_phase, settle, n, vx, rng, expect):
    emu.phase = emu_phase
    time.sleep(settle)
    res = [ask(vx, rng) for _ in range(n)]
    ok = sum(1 for r in res if expect(r))
    last = res[-1]
    print(f"{name:9s} vx={vx:.2f} range={rng:.1f}: {ok}/{n} as expected   last={last[0]}/{last[1]} applied={last[2]:.2f}")
    return ok == n


def policy():
    global emu
    emu = Emu(); emu.start()
    req = args.required
    acc14 = lambda r: r[0] == "ACCEPT" and abs(r[2] - 1.4) < 1e-3
    cap = lambda v: (lambda r: r[0] == "CLAMP" and r[1] == "ZONE_LIMIT" and abs(r[2] - v) < 1e-3)
    rej = lambda r: r[0] == "REJECT" and r[1] == "SENSOR_INVALID" and r[2] == 0.0
    # warm up the guard's clock-offset estimate and the decision path
    for _ in range(5): ask(0.1)
    ok = True
    ok &= phase("absent", "off", 0.0, 10, 1.4, 3.0, rej if req else acc14)
    ok &= phase("healthy", "healthy", 0.5, 20, 1.4, 3.0, acc14)
    ok &= phase("junk", "junk", 0.5, 20, 1.4, 3.0, acc14)
    ok &= phase("degraded", "degraded", 0.3, 20, 1.4, 3.0, cap(0.5))
    ok &= phase("degraded", "degraded", 0.0, 20, 0.4, 1.5, cap(0.25))
    ok &= phase("degraded", "degraded", 0.0, 10, 0.2, 1.5, acc_v(0.2))  # already below the cap: unchanged
    ok &= phase("recover", "healthy", 1.5, 20, 1.4, 3.0, acc14)        # 15 clean frames > window 10
    ok &= phase("gap", "gap", 0.3, 10, 1.4, 3.0, cap(0.5))
    emu.phase = "healthy"; time.sleep(1.5)
    ok &= phase("silent", "off", 0.5, 20, 1.4, 3.0, rej if req else cap(0.5))
    ok &= phase("silent", "off", 0.0, 10, 0.0, 3.0, lambda r: r[0] == "ACCEPT")  # standing still is never refused
    # a STOP from rg_decide (person at 0.4 m) is never relaxed, whatever perception says
    ok &= phase("stop", "off", 0.0, 5, 1.4, 0.4, lambda r: r[0] == "STOP")
    emu.stop = True
    print(f"emulated status datagrams sent: {emu.sent}")
    print("PERCEPT LINK", "PASS" if ok else "FAIL", "(required)" if req else "(not required)")
    return ok


def acc_v(v):
    return lambda r: r[0] == "ACCEPT" and abs(r[2] - v) < 1e-3


def observe():
    t0 = time.monotonic(); hist = []
    while time.monotonic() - t0 < args.seconds:
        try:
            dec, rsn, v = ask(1.4)
        except socket.timeout:
            dec, rsn, v = "TIMEOUT", "", 0.0
        hist.append((time.monotonic() - t0, dec, rsn, v))
        time.sleep(0.045)
    n = len(hist)
    capped = sum(1 for h in hist if h[1] == "CLAMP" and h[2] == "ZONE_LIMIT")
    acc = sum(1 for h in hist if h[1] == "ACCEPT")
    other = n - capped - acc
    moved_fast = sum(1 for h in hist if h[3] > 0.5 + 1e-3)
    print(f"observe: {n} decisions, ACCEPT 1.4={acc}, CLAMP ZONE_LIMIT 0.5={capped}, other={other}")
    # 1-s timeline: c = all capped, a = all accepted, m = mixed
    line = ""
    for s in range(int(args.seconds)):
        w = [h for h in hist if s <= h[0] < s + 1]
        if not w: line += "."; continue
        c = sum(1 for h in w if h[1] == "CLAMP")
        line += "c" if c == len(w) else ("a" if c == 0 else "m")
    print("timeline (1 s/char, c=capped a=accepted m=mixed):", line)
    print(f"decisions applied above 0.5 m/s: {moved_fast}")
    return True


sys.exit(0 if (policy() if args.mode == "policy" else observe()) else 1)
