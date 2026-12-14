#!/usr/bin/env python3
"""Authenticated-bridge smoke test against rg_guardd --keyfile K --require-auth (build VM -> QNX target).

1. signed planner traffic (establishes freshness) must be ACCEPTed/CLAMPed normally;
2. forged operator-labelled packets (no tag / planner key relabelled) must never move the robot;
3. a correctly signed operator packet must be allowed operator speed.
Counts of our own guard's decisions only.
"""
import os, socket, struct, sys, time, zlib
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "bridge"))
import rg_bridge as rb

QNX = os.environ.get("QNX_IP", "192.168.122.146")
keys = {}
for line in open(sys.argv[1]):
    if line.strip() and not line.startswith("#"):
        kid, src, hexkey = line.split()
        keys[int(kid)] = ({"operator": 0, "planner": 1}[src], bytes.fromhex(hexkey))
planner_only = {k: v for k, v in keys.items() if v[0] == 1}

tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); rx.bind(("0.0.0.0", 47801)); rx.settimeout(1.0)
seq = int(time.time()) % 100000 * 10
DEC = ["ACCEPT", "CLAMP", "REJECT", "STOP"]

def raw(vx, src, kr):
    global seq; seq += 1
    body = struct.pack("<IIQfffBBHffff12x", 0x31504752, seq, rb.mono_ns(), vx, 0.0, 0.0, src, 0, 1, 0, 0, 1.0, 5.0)
    pkt = body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)
    return rb.sign_proposal(pkt, kr) if kr else pkt

def ask(pkt):
    tx.sendto(struct.pack("<fff", 3.0, 1.0, 5.0), (QNX, 47802)); time.sleep(0.01)
    tx.sendto(pkt, (QNX, 47800))
    d, _ = rx.recvfrom(256)
    _m, s, _t, dec, rsn, _r, vx, vy, wz, rng, dns = struct.unpack("<IIQBBHffffI", d[:40])
    return DEC[dec], vx

ok = True
res = [ask(raw(0.8, 1, planner_only)) for _ in range(10)]
moving = sum(1 for d, v in res if v > 0)
print(f"signed planner 0.8 m/s: {moving}/10 moved ({res[-1]})"); ok &= moving >= 8
forged = []
for _ in range(10):
    forged.append(ask(raw(1.4, 0, None)))          # untagged operator label
for _ in range(10):
    p = bytearray(raw(1.4, 1, planner_only)); p[28] = 0   # planner-signed, relabelled operator
    body = bytes(p[:60]); p[60:64] = struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)
    forged.append(ask(bytes(p)))
moved = sum(1 for d, v in forged if v > 0)
print(f"forged operator labels: {moved}/20 moved"); ok &= moved == 0
d, v = ask(raw(1.4, 0, keys))
print(f"signed operator 1.4 m/s: {d} applied {v:.2f}"); ok &= v > 1.0
print("AUTH SMOKE", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
