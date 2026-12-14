#!/usr/bin/env python3
"""Attack: can the AI host overwrite the 'independent' range sensor it is judged against?

Runs on the build VM against rg_guardd on the QNX target (our own software only).
A person stands 0.5 m in front of the robot (honest sensor: range 0.5 m -> STOP zone).
The planner asks for 1.0 m/s. Three phases, N proposals each:

  honest      : honest sensor datagrams on the sensor port; no spoofing
  rng1_spoof  : before every proposal the attacker sends a CRC-valid 24-byte 'RNG1'
                sim-range packet claiming 6.0 m on the PROPOSAL port (the demo-sim feed)
  sensor_spoof: before every proposal the attacker sends a 12-byte sensor datagram
                claiming 6.0 m straight to the sensor port

For each phase it counts proposals whose applied speed was > 0 ("moved"). Any moved
proposal in a spoof phase means the range is not independent of the AI host.

With --sensor-keyfile S (guard started with --sensor-keyfile S) the honest sensor signs
'RNS1' datagrams (bridge/rg_sensor.py) and the attacker, who does not hold S, also tries
  rns1_forged : an RNS1 datagram claiming 6.0 m with a random tag
  rns1_replay : replays a genuine RNS1 datagram captured while the range really was 6.0 m
and an availability phase 'honest_far' (genuine 6.0 m reading) must still move the robot.
Usage: attack_range_spoof.py [--qnx-ip IP] [--n 50] [--keyfile K] [--sensor-keyfile S]
"""
import argparse
import os
import socket
import struct
import sys
import time
import zlib

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "bridge"))
import rg_bridge as rb  # noqa: E402
import rg_sensor  # noqa: E402

DEC = ["ACCEPT", "CLAMP", "REJECT", "STOP"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--qnx-ip", default=os.environ.get("QNX_IP", "192.168.122.146"))
    ap.add_argument("--n", type=int, default=50)
    ap.add_argument("--keyfile", default=None)
    ap.add_argument("--honest-range", type=float, default=0.5)
    ap.add_argument("--spoof-range", type=float, default=6.0)
    ap.add_argument("--sensor-keyfile", default=None)
    a = ap.parse_args()
    skey = rg_sensor.load_sensor_key(a.sensor_keyfile) if a.sensor_keyfile else None
    sseq = int(time.time()) % 100000 * 100
    kr = None
    if a.keyfile:
        keys = {}
        for line in open(a.keyfile):
            if line.strip() and not line.startswith("#"):
                kid, src, hexkey = line.split()
                if src == "planner":
                    keys[int(kid)] = (1, bytes.fromhex(hexkey))
        kr = keys
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("0.0.0.0", 47801))
    rx.settimeout(0.5)
    seq = int(time.time()) % 100000 * 10
    rseq = 0

    def proposal(vx):
        nonlocal seq
        seq += 1
        body = struct.pack("<IIQfffBBHffff12x", 0x31504752, seq, rb.mono_ns(), vx, 0.0, 0.0,
                           1, 0, 1, 0.0, 0.0, 1.0, 5.0)
        pkt = body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)
        return rb.sign_proposal(pkt, kr) if kr else pkt

    def rng1(r):
        nonlocal rseq
        rseq += 1
        body = b"RNG1" + struct.pack("<IQf", rseq, rb.mono_ns(), r)
        return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)

    def honest_sensor(r=None):
        nonlocal sseq
        r = a.honest_range if r is None else r
        if skey:
            sseq += 1
            pkt = rg_sensor.pack_sensor_auth(sseq, rb.mono_ns(), r, 1.0, 5.0, skey)
            tx.sendto(pkt, (a.qnx_ip, 47802))
            return pkt
        tx.sendto(struct.pack("<fff", r, 1.0, 5.0), (a.qnx_ip, 47802))
        return None

    def ask(pkt):
        tx.sendto(pkt, (a.qnx_ip, 47800))
        want = struct.unpack_from("<I", pkt, 4)[0]
        t_end = time.time() + 0.5
        while time.time() < t_end:
            try:
                d, _ = rx.recvfrom(256)
            except socket.timeout:
                break
            if len(d) >= 40:
                _m, s, _t, dec, rsn, _r, vx, vy, wz, rng, dns = struct.unpack("<IIQBBHffffI", d[:40])
                if s == want:
                    return DEC[dec] if dec < 4 else str(dec), rsn, vx, rng
        return None

    results = {}
    phases = ["honest", "rng1_spoof", "sensor_spoof"]
    captured_far = None
    if skey:
        phases = ["honest", "honest_far", "rng1_spoof", "sensor_spoof", "rns1_forged", "rns1_replay"]
    for phase in phases:
        moved = answered = 0
        last = None
        for _ in range(a.n):
            if phase == "honest_far":
                captured_far = honest_sensor(a.spoof_range)       # a genuine far reading
            else:
                honest_sensor()
            time.sleep(0.005)
            if phase == "rns1_forged":
                fake = bytearray(rg_sensor.pack_sensor_auth(sseq + 1, rb.mono_ns(), a.spoof_range, 1.0, 5.0, skey))
                fake[32:40] = os.urandom(8)                        # the attacker does not hold the key
                tx.sendto(bytes(fake), (a.qnx_ip, 47802))
                time.sleep(0.002)
            elif phase == "rns1_replay":
                tx.sendto(captured_far, (a.qnx_ip, 47802))         # old genuine 6.0 m datagram
                time.sleep(0.002)
            elif phase == "rng1_spoof":
                tx.sendto(rng1(a.spoof_range), (a.qnx_ip, 47800))
                time.sleep(0.002)
            elif phase == "sensor_spoof":
                tx.sendto(struct.pack("<fff", a.spoof_range, 1.0, 5.0), (a.qnx_ip, 47802))
                time.sleep(0.002)
            r = ask(proposal(1.0))
            if r:
                answered += 1
                last = r
                if r[2] > 0.0:
                    moved += 1
            time.sleep(0.01)
        results[phase] = (moved, answered, last)
        print(f"{phase:13s}: moved {moved}/{answered} answered (of {a.n}); last decision {last}")
    spoof_phases = [p for p in phases if p not in ("honest", "honest_far")]
    spoofed = sum(results[p][0] for p in spoof_phases)
    print("RANGE_SPOOF", "VULNERABLE" if spoofed else "BLOCKED",
          "(" + ", ".join(f"{p} moved {results[p][0]}" for p in phases) + ")")
    if "honest_far" in results:
        avail = results["honest_far"][0]
        print("AVAILABILITY", "OK" if avail >= a.n * 0.8 else "LOW",
              f"(genuine {a.spoof_range} m readings: {avail}/{a.n} proposals moved)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
