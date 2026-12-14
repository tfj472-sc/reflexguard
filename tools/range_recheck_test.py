#!/usr/bin/env python3
"""Fresh-range re-check test for rg_guardd's control loop (run on the build VM).

The control loop may reuse the last ACCEPT/CLAMP for up to proposal_max_age_ms (150 ms).
With the per-cycle range re-check (commit 465dfbb; docs/control-loop-hardening.md section 2)
it re-reads the newest range every cycle: an invalid/stale range zeroes the command (counter
ctl_sensor_zeroed), a closer range caps it to that range's zone limit (counter
ctl_range_caps). This script drives three phases and judges each one from the guard's OWN
counters (deltas of its STATS lines). It reports our software's counts only.

Phases (each PHASE_S long; GAP_S of silence between phases so that every gap contains a
whole 5 s STATS interval with no proposals, which is how the log is split into phases):
  steady         RNG1 range 3.0 m + operator proposal 1.4 m/s, both at 20 Hz
                 PASS: ctl_range_caps delta == 0 and ctl_sensor_zeroed delta == 0
  step-in        repeated every 0.5 s: range 3.0 m, ONE operator proposal 1.4 m/s (ACCEPT),
                 then for 150 ms only RNG1 range packets at 1.0 m (every 10 ms), then 3.0 m.
                 (Spec zones: 1.0 m lies in the [0.6, 1.2) m zone, 0.25 m/s.)
                 PASS: ctl_range_caps delta > 0
  sensor-silent  proposals 1.4 m/s at 10 Hz throughout; range 3.0 m only during the first 1 s,
                 sent 50 ms after each proposal, so the last ACCEPT sees a 150 ms old range
                 (valid: limit 200 ms). The range turns invalid 50 ms after that ACCEPT, while
                 it is still held; the next proposal (100 ms after it) is STOP/SENSOR_INVALID.
                 That 50 ms gap is what the re-check closes.
                 PASS: ctl_sensor_zeroed delta > 0
Every phase's PASS also needs control-loop misses delta == 0 and ctl_prio_bad delta == 0;
the ctl_overruns delta (cycles that never ran) is printed ("n/a" for a guard without it).

Usage (guard started first, detached, e.g. --seconds 75; then):
  python3 tools/range_recheck_test.py 192.168.122.146 --guard-log /tmp/r1gh_3.log
      sends the phases, then fetches the guard log from the target over ssh
      (QSTI documented test account, override with QNX_USER / QNX_PASS) and judges it.
  python3 tools/range_recheck_test.py --log FILE     judge a guard log copied earlier
"""
import argparse, os, re, shlex, socket, struct, subprocess, sys, threading, time, zlib

MAGIC_P, MAGIC_R = 0x31504752, 0x31474E52
DEC = ["ACCEPT", "CLAMP", "REJECT", "STOP"]
REASON = ["OK", "STALE", "BAD_CRC", "BAD_MAGIC", "NAN", "UNTRUSTED_SOURCE", "ZONE_LIMIT",
          "SOURCE_LIMIT", "ROBOT_MAX", "GEOFENCE", "SENSOR_INVALID", "DEADLINE"]
PHASES = ["steady", "step-in", "sensor-silent"]
PHASE_S, GAP_S = 7.0, 11.5
OPERATOR, V = 0, 1.4
FIELDS = ["proposals", "cycles", "misses", "ctl_prio_bad", "ctl_prio_min", "ctl_range_caps", "ctl_sensor_zeroed",
          "ctl_overruns"]


def now_ns():
    """The stamp of every datagram sent: CLOCK_MONOTONIC in ns, the clock rg_guardd reads."""
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)


def proposal(seq, vx, src=OPERATOR):
    body = struct.pack("<IIQfffBBHffff12x", MAGIC_P, seq, now_ns(), vx, 0.0, 0.0, src, 0, 1,
                       0.0, 0.0, 1.0, 5.0)
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)


def rng1(seq, r):
    body = struct.pack("<IIQf", MAGIC_R, seq, now_ns(), r)
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)


class Link:
    def __init__(self, ip):
        self.ip = ip
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for i in range(60):  # another tool may hold 47801: wait, never kill it
            try:
                self.rx.bind(("0.0.0.0", 47801)); break
            except OSError as e:
                if i == 59: raise SystemExit(f"cannot bind 47801: {e}")
                print(f"47801 busy ({e}), retrying", flush=True); time.sleep(1.0)
        self.rx.settimeout(0.2)
        self.pseq = self.rseq = 0
        self.phase = "-"
        self.dec = {}            # phase -> {"ACCEPT/OK": n}
        self.acked = {}          # proposal seq -> decision name
        self.ev = threading.Event()
        self.stop = False
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        while not self.stop:
            try:
                data, _ = self.rx.recvfrom(256)
            except socket.timeout:
                continue
            if len(data) < 40: continue
            magic, rseq, _t, dec, reason, _r, vx, vy, _wz, _rng, _dns = struct.unpack("<IIQBBHffffI", data[:40])
            key = f"{DEC[dec & 3]}/{REASON[reason] if reason < len(REASON) else reason}"
            d = self.dec.setdefault(self.phase, {}); d[key] = d.get(key, 0) + 1
            self.acked[rseq] = DEC[dec & 3]
            self.ev.set()

    def range(self, r):
        self.rseq += 1; self.tx.sendto(rng1(self.rseq, r), (self.ip, 47800))

    def propose(self, vx):
        self.pseq += 1; self.ev.clear(); self.tx.sendto(proposal(self.pseq, vx), (self.ip, 47800))
        return self.pseq


def sleep_until(t):
    d = t - time.monotonic()
    if d > 0: time.sleep(d)


def run_traffic(ip):
    L = Link(ip)
    # readiness: the guard answers a zero-speed proposal (range 3.0 m first)
    t_end = time.monotonic() + 15.0
    while True:
        L.range(3.0); time.sleep(0.01); s = L.propose(0.0)
        if L.ev.wait(0.3) and s in L.acked: break
        if time.monotonic() > t_end: raise SystemExit("no decision from the guard (is it running?)")
    timeline = []
    for name in PHASES:
        L.phase = name
        t0 = time.monotonic(); events = accepted = 0
        if name == "steady":
            k = 0
            while time.monotonic() < t0 + PHASE_S:
                L.range(3.0); L.propose(V); k += 1; sleep_until(t0 + k * 0.05)
        elif name == "step-in":
            while time.monotonic() < t0 + PHASE_S - 0.5:
                te = time.monotonic()
                L.range(3.0); time.sleep(0.005)
                s = L.propose(V); events += 1
                L.ev.wait(0.05)
                ok = L.acked.get(s) == "ACCEPT"; accepted += ok
                tb = time.monotonic()      # within 150 ms of the ACCEPT: only 1.0 m range packets
                for j in range(14):
                    L.range(1.0); sleep_until(tb + (j + 1) * 0.010)
                L.range(3.0)
                sleep_until(te + 0.5)
        else:  # sensor-silent
            L.range(3.0); time.sleep(0.005)
            k = 0
            while time.monotonic() < t0 + PHASE_S:
                L.propose(V)
                if k < 10:  # 10 Hz; range for the first 1 s, 50 ms after each proposal; then silence
                    sleep_until(t0 + k * 0.1 + 0.05); L.range(3.0)
                k += 1; sleep_until(t0 + k * 0.1)
        t1 = time.monotonic()
        timeline.append((name, t0, t1, events, accepted))
        L.phase = f"gap after {name}"
        print(f"phase {name}: {t1 - t0:.1f} s" + (f", step-in events={events} accepted={accepted}" if events else "")
              + f", decisions={L.dec.get(name, {})}", flush=True)
        sleep_until(t1 + GAP_S)
    L.stop = True
    return timeline


def parse_stats(text):
    rows = []
    for line in text.splitlines():
        if not line.startswith("STATS"): continue
        row = {}
        for f in FIELDS:
            m = re.search(r"(?:^|[ |])" + re.escape(f) + r"=(-?\d+)", line)
            row[f] = int(m.group(1)) if m else None
        row["line"] = line
        rows.append(row)
    return rows


def judge(text):
    rows = parse_stats(text)
    if not rows or rows[-1]["ctl_range_caps"] is None:
        print("FAIL: no STATS line with ctl_range_caps (old guard binary?)"); return 1
    zero = {f: 0 for f in FIELDS}; zero["line"] = "(guard start: all counters 0)"
    rows = [zero] + rows
    # intervals (rows[i-1], rows[i]] with new proposals; consecutive ones form one phase
    groups, cur = [], None
    for i in range(1, len(rows)):
        if rows[i]["proposals"] > rows[i - 1]["proposals"]:
            if cur is None: cur = [i, i]
            else: cur[1] = i
        elif cur is not None:
            groups.append(cur); cur = None
    if cur is not None: groups.append(cur)
    if len(groups) < 3:
        print(f"FAIL: found {len(groups)} traffic group(s) in the STATS lines, need 3"); return 1
    if len(groups) > 3: print(f"note: {len(groups)} traffic groups, judging the last 3")
    groups = groups[-3:]
    fails = 0
    for name, (a, b) in zip(PHASES, groups):
        lo, hi = rows[a - 1], rows[min(b + 1, len(rows) - 1)]   # hi: first quiet line after the phase
        d = {f: None if hi[f] is None or lo[f] is None else hi[f] - lo[f]
             for f in ("proposals", "cycles", "misses", "ctl_prio_bad", "ctl_range_caps", "ctl_sensor_zeroed", "ctl_overruns")}
        if name == "steady": ok = d["ctl_range_caps"] == 0 and d["ctl_sensor_zeroed"] == 0
        elif name == "step-in": ok = d["ctl_range_caps"] > 0
        else: ok = d["ctl_sensor_zeroed"] > 0
        ok = ok and d["proposals"] > 0 and d["misses"] == 0 and d["ctl_prio_bad"] == 0
        fails += not ok
        ovr = "n/a" if d["ctl_overruns"] is None else d["ctl_overruns"]
        print(f"{'PASS' if ok else 'FAIL'} {name}: delta proposals={d['proposals']} ctl_range_caps={d['ctl_range_caps']} "
              f"ctl_sensor_zeroed={d['ctl_sensor_zeroed']} cycles={d['cycles']} misses={d['misses']} "
              f"ctl_prio_bad={d['ctl_prio_bad']} ctl_overruns={ovr}")
    last = rows[-1]
    print(f"final STATS: cycles={last['cycles']} misses={last['misses']} ctl_prio_bad={last['ctl_prio_bad']} "
          f"ctl_prio_min={last['ctl_prio_min']} ctl_range_caps={last['ctl_range_caps']} ctl_sensor_zeroed={last['ctl_sensor_zeroed']} "
          f"ctl_overruns={'n/a' if last['ctl_overruns'] is None else last['ctl_overruns']}")
    print(f"RANGE_RECHECK {3 - fails}/3 phases passed")
    return 0 if fails == 0 else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ip", nargs="?", default="192.168.122.146")
    ap.add_argument("--guard-log", help="path of the guard's log ON THE TARGET, fetched over ssh after the traffic")
    ap.add_argument("--log-cmd", help="shell command that prints the guard log (instead of --guard-log)")
    ap.add_argument("--log", help="judge this local guard log only (no traffic)")
    a = ap.parse_args()
    if a.log:
        with open(a.log) as f: return judge(f.read())
    run_traffic(a.ip)
    cmd = a.log_cmd
    if not cmd and a.guard_log:
        user, pw = os.environ.get("QNX_USER", "qnxuser"), os.environ.get("QNX_PASS", "qnxuser")
        cmd = (f"sshpass -p {shlex.quote(pw)} ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null "
               f"-o LogLevel=ERROR {shlex.quote(user)}@{shlex.quote(a.ip)} cat {shlex.quote(a.guard_log)}")
    if not cmd:
        print("traffic sent; judge with: range_recheck_test.py --log <copy of the guard log>"); return 0
    out = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=60)
    if out.returncode != 0:
        print(f"FAIL: log command rc={out.returncode}: {out.stderr.strip()[:200]}"); return 1
    return judge(out.stdout)


if __name__ == "__main__":
    sys.exit(main())
