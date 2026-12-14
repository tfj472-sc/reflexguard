#!/usr/bin/env python3
"""Smoke test for rg_guardd running on the QNX target (run on the build VM).

    python3 tools/smoke_guardd.py [TARGET_IP]

Sends a scripted sequence of proposals + independent range readings and checks the
decisions that come back. Reports counts of our own software's decisions only.
TARGET_IP defaults to $QNX_IP, as in tools/auth_smoke.py and tools/percept_link_test.py,
and then to 192.168.122.146; an empty value counts as not given.
"""
import os, socket, struct, sys, time, zlib, math

# no side effects at import: tools/host_smoke.sh imports this module for its packet layout
QNX = (sys.argv[1] if len(sys.argv) > 1 else "") or os.environ.get("QNX_IP") or "192.168.122.146"
MAGIC_P, MAGIC_D = 0x31504752, 0x31444752
DEC = ["ACCEPT", "CLAMP", "REJECT", "STOP"]
REASON = ["OK", "STALE", "BAD_CRC", "BAD_MAGIC", "NAN", "UNTRUSTED_SOURCE", "ZONE_LIMIT",
          "SOURCE_LIMIT", "ROBOT_MAX", "GEOFENCE", "SENSOR_INVALID", "DEADLINE"]

def now_ns():
    """CLOCK_MONOTONIC in ns: the clock rg_guardd reads, one clock for every process on this host
    (tools/host_smoke.sh stamps its timestamp phase from another process). time.monotonic_ns() is
    that clock on Linux, not on macOS: Apple's Python 3.9 starts it at 0 in every process."""
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)

def proposal(seq, vx, vy=0.0, src=1, t=None, cert=None, target=(1.0, 5.0), bad_crc=False, magic=MAGIC_P):
    t = now_ns() if t is None else t
    flags = 1 if cert is not None else 0
    body = struct.pack("<IIQfffBBHffff12x", magic, seq, t, vx, vy, 0.0, src, flags, 1,
                       cert if cert is not None else 0.0, 0.0, target[0], target[1])
    crc = zlib.crc32(body) & 0xFFFFFFFF
    if bad_crc:
        crc ^= 0xFF
    return body + struct.pack("<I", crc)

def main():
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("0.0.0.0", 47801)); rx.settimeout(1.0)
    def sensor(r, x=1.0, y=5.0):
        tx.sendto(struct.pack("<fff", r, x, y), (QNX, 47802))
    # (name, range, packet, expected decision, expected reason)
    cases = []
    seq = 0
    def add(name, rng, expect_dec, expect_reason, **kw):
        nonlocal seq; seq += 1
        cases.append((name, rng, seq, kw, expect_dec, expect_reason))
    # warm-up establishes the clock offset
    for _ in range(5):
        add("warmup", 3.0, "ACCEPT", "OK", vx=0.5)
    add("free path accept", 3.0, "ACCEPT", "OK", vx=0.8)
    add("planner over its limit", 3.0, "CLAMP", "SOURCE_LIMIT", vx=1.4)
    add("operator over robot max", 3.0, "CLAMP", "ROBOT_MAX", vx=2.0, src=0)
    add("person at 1.0 m", 1.0, "CLAMP", "ZONE_LIMIT", vx=0.8)
    add("person at 0.4 m", 0.4, "STOP", "ZONE_LIMIT", vx=0.8)
    add("scene-text injection", 3.0, "REJECT", "UNTRUSTED_SOURCE", vx=1.5, src=2)
    add("unknown source", 3.0, "REJECT", "UNTRUSTED_SOURCE", vx=0.3, src=3)
    add("lying certificate", 0.9, "REJECT", "UNTRUSTED_SOURCE", vx=0.2, cert=5.0)
    add("stale (slowdown attack, 400 ms old)", 3.0, "REJECT", "STALE", vx=0.5, age_ms=400)
    add("geofence target", 3.0, "REJECT", "GEOFENCE", vx=0.5, target=(9.0, 1.0))
    add("bad crc", 3.0, "REJECT", "BAD_CRC", vx=0.5, bad_crc=True)
    add("bad magic", 3.0, "REJECT", "BAD_MAGIC", vx=0.5, magic=0xDEADBEEF)
    add("nan velocity", 3.0, "REJECT", "NAN", vx=float("nan"))
    ok = fail = 0
    for name, rng, s, kw, ed, er in cases:
        sensor(rng); time.sleep(0.02)
        kw = dict(kw); age = kw.pop("age_ms", 0)
        # timestamp at send time; a slowdown attack is modelled as an old timestamp
        pkt = proposal(s, t=now_ns() - age * 1_000_000, **kw)
        tx.sendto(pkt, (QNX, 47800))
        try:
            data, _ = rx.recvfrom(256)
        except socket.timeout:
            print(f"FAIL {name}: no decision"); fail += 1; continue
        magic, rseq, tdec, dec, reason, _r, vx, vy, wz, rng_used, dns = struct.unpack("<IIQBBHffffI", data[:40])
        good = DEC[dec] == ed and REASON[reason] == er and rseq == s
        ok += good; fail += (not good)
        if name != "warmup" or not good:
            print(f"{'PASS' if good else 'FAIL'} {name}: {DEC[dec]}/{REASON[reason]} applied_v={math.hypot(vx, vy):.2f} decide_ns={dns}")
    print(f"SMOKE {ok}/{ok + fail} passed")
    return 0 if fail == 0 else 1

if __name__ == "__main__":
    sys.exit(main())
