#!/usr/bin/env python3
"""Host smoke of rg_guardd's opt-in security flags (docs/auth-integration.md sections 4, 7 and 8).

Runs the host build of rg_guardd on 127.0.0.1 once per phase (it binds UDP 47800, 47802 and 47803;
this script binds 47801) and prints one line per check, then 'SEC_SMOKE n/n PASS' (exit 0) or
'SEC_SMOKE FAIL' (exit 1).  Part of `make host-smoke`.

The perception-tag phase needs the guard's perception thread, which the guard creates with SCHED_FIFO
52 and never without it.  Where the host refuses that thread (an unprivileged Linux host: no
CAP_SYS_NICE and RLIMIT_RTPRIO below 52), the guard keeps its perception link off by design; the
phase then prints SKIP with the guard's reason and is not counted.

  python3 tools/sec_host_smoke.py build/rg_guardd_host
"""
import os
import socket
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "bridge"))
import rg_bridge as rg  # noqa: E402
import rg_linkauth as la  # noqa: E402
import rg_sensor  # noqa: E402

KEY = bytes(range(32))           # decision link key (test only)
SKEY = bytes(range(32, 64))      # sensor key (test only)
RESULTS = []
SKIPPED = []


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    print("  %s %s%s" % ("PASS" if ok else "FAIL", name, (": " + detail) if detail else ""), flush=True)


def skip(name, why):
    SKIPPED.append(name)
    print("  SKIP %s: %s" % (name, why), flush=True)


def keyfile(tmp, name, key):
    path = os.path.join(tmp, name)
    with open(path, "w") as f:
        f.write(key.hex() + "\n")
    return path


def tail(stats, prefix):
    """The ' | '-separated STATS segment that starts with prefix, as {key: int}."""
    for seg in stats.split(" | "):
        if seg.startswith(prefix):
            return {k: int(v) for k, v in (w.split("=", 1) for w in seg.split()[1:] if "=" in w)
                    if v.lstrip("-").isdigit()}
    return {}


class Guard:
    def __init__(self, binary, args, seconds=4):
        self.p = subprocess.Popen([binary, "--seconds", str(seconds)] + args, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, text=True)
        time.sleep(0.6)

    def finish(self):
        out = self.p.communicate(timeout=30)[0]
        stats = [ln for ln in out.splitlines() if ln.startswith("STATS")]
        return (stats[-1] if stats else ""), out


def decide(tx, rx, vx=0.3, t_sent_ns=None, timeout=1.0):
    p = tx.send(vx, t_sent_ns=t_sent_ns)
    return rx.recv(timeout=timeout, seq=p.seq)


def phase_decision_tag(binary, tmp):
    print("decision link tag (--decision-keyfile)")
    g = Guard(binary, ["--decision-keyfile", keyfile(tmp, "dkey", KEY)])
    rx = rg.DecisionReceiver(rg.PORT_DECISION, bind="127.0.0.1", link_key=KEY)
    tx = rg.ProposalSender("127.0.0.1")
    try:
        tx.send_range(5.0)
        time.sleep(0.05)
        got = [decide(tx, rx) for _ in range(3)]
        check("tagged decisions verify", all(d is not None for d in got), "%d/3" % sum(d is not None for d in got))
        check("no decision refused", sum(rx.link.drops.values()) == 0, str(rx.link.drops))
    finally:
        tx.close()
        rx.close()
        g.finish()


def phase_clock_sync(binary, tmp):
    print("clock sync (--clock-sync-ms 20 --sensor-keyfile)")
    g = Guard(binary, ["--clock-sync-ms", "20", "--sensor-keyfile", keyfile(tmp, "skey", SKEY)], seconds=5)
    rx = rg.DecisionReceiver(rg.PORT_DECISION, bind="127.0.0.1")
    tx = rg.ProposalSender("127.0.0.1", realtime=True)
    so = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    seq = [0]

    def reading(t_ns=None, rng=5.0):
        seq[0] += 1
        pkt = rg_sensor.pack_sensor_auth(seq[0], time.time_ns() if t_ns is None else t_ns, rng, 0.0, 0.0, SKEY)
        so.sendto(pkt, ("127.0.0.1", 47802))
        return pkt

    try:
        reading()
        time.sleep(0.05)
        d = decide(tx, rx)
        check("realtime-stamped proposal accepted", d is not None and d.decision in (rg.ACCEPT, rg.CLAMP),
              d and "%s/%s" % (d.name, d.reason_name))
        d = decide(tx, rx, t_sent_ns=time.time_ns() + 10 * 10**9)
        check("far-future stamp is STALE", d is not None and d.reason == rg.R_STALE, d and d.reason_name)
        reading()
        time.sleep(0.05)
        d = decide(tx, rx)
        check("next genuine proposal accepted (no stall)", d is not None and d.decision in (rg.ACCEPT, rg.CLAMP),
              d and "%s/%s" % (d.name, d.reason_name))
        d = decide(tx, rx, t_sent_ns=time.time_ns() - 10**9)
        check("recorded proposal (1 s old) is STALE", d is not None and d.reason == rg.R_STALE, d and d.reason_name)
        rec = reading()
        time.sleep(1.2)                                   # a gap: today's rule would resync here
        so.sendto(rec, ("127.0.0.1", 47802))              # replayed genuine reading
        reading(t_ns=time.time_ns() - 10**9)             # recorded reading, new seq, 1 s old
        time.sleep(0.05)
        d = decide(tx, rx)
        check("replayed and old readings do not refresh the range", d is not None and d.reason == rg.R_SENSOR_INVALID,
              d and "%s/%s" % (d.name, d.reason_name))
    finally:
        so.close()
        tx.close()
        rx.close()
        stats, out = g.finish()
    s, c = tail(stats, "sensor "), tail(stats, "clock_sync ")
    check("STATS sensor replay=1, clock_sync sensor_stale=1", s.get("replay") == 1 and c.get("sensor_stale") == 1,
          "sensor %s clock_sync %s" % (s, c))


def phase_drop_unauth(binary, tmp):
    print("drop unauthenticated proposals (--keyfile --require-auth --drop-unauth)")
    r = subprocess.run([binary, "--seconds", "1", "--drop-unauth"], capture_output=True, text=True, timeout=30)
    check("--drop-unauth alone is refused (exit 2)", r.returncode == 2, "exit %d" % r.returncode)
    keys = os.path.join(ROOT, "qnx", "config", "demo-keys.txt")
    ring = {}
    with open(keys) as f:
        for ln in f:
            w = ln.split()
            if len(w) == 3 and w[1] == "planner":
                ring[int(w[0])] = (rg.SRC_PLANNER, bytes.fromhex(w[2]))
    g = Guard(binary, ["--keyfile", keys, "--require-auth", "--drop-unauth"])
    rx = rg.DecisionReceiver(rg.PORT_DECISION, bind="127.0.0.1")
    signed, plain = rg.ProposalSender("127.0.0.1", keyring=ring), rg.ProposalSender("127.0.0.1")
    try:
        signed.send_range(5.0)
        time.sleep(0.05)
        d = decide(signed, rx)
        check("signed planner proposal accepted", d is not None and d.decision == rg.ACCEPT,
              d and "%s/%s" % (d.name, d.reason_name))
        d = decide(plain, rx, vx=0.0, timeout=0.3)
        check("unsigned stop proposal gets no decision", d is None)
        p = plain.send(0.0, raw_mutator=lambda raw: rg._seal(raw[:48] + bytes([1, 1, 0, 0]) + os.urandom(8)))
        check("forged-tag proposal gets no decision", rx.recv(timeout=0.3, seq=p.seq) is None)
    finally:
        signed.close()
        plain.close()
        rx.close()
        stats, out = g.finish()
    h, a = tail(stats, "STATS "), tail(stats, "auth ")
    check("STATS unauth_dropped=2, one decision (accept=1)",
          a.get("unauth_dropped") == 2 and a.get("ok") == 1 and
          (h.get("accept"), h.get("clamp"), h.get("reject"), h.get("stop")) == (1, 0, 0, 0),
          "auth %s" % a)


def status(frame):
    """A 48-byte rg_perceptd status datagram (RGP1, version 1), a good frame."""
    return b"RGP1" + bytes([1, 0, 0, 0]) + frame.to_bytes(4, "little") + bytes(36)


def phase_percept_tag(binary, tmp):
    print("perception status link tag (--percept-keyfile)")
    g = Guard(binary, ["--percept-keyfile", keyfile(tmp, "pkey", KEY)])
    so = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dst = ("127.0.0.1", 47803)
    try:
        tx = la.LinkSigner(KEY)
        genuine = tx.sign(status(1))
        for pkt in (status(1),                                  # untagged
                    la.LinkSigner(bytes(32)).sign(status(1)),   # wrong key
                    genuine, genuine,                           # genuine, then its replay
                    tx.sign(status(2))):                        # next genuine
            so.sendto(pkt, dst)
            time.sleep(0.02)
    finally:
        so.close()
        stats, out = g.finish()
    refused = [ln for ln in out.splitlines() if "perception thread FIFO" in ln and "perception link off" in ln]
    if refused:
        skip("STATS percept rx=2 ignored=3, percept_link refused=3",
             "this host refused the guard's SCHED_FIFO perception thread (%r); the phase needs real-time "
             "scheduling (the QNX target, macOS, or Linux with CAP_SYS_NICE or RLIMIT_RTPRIO >= 52)"
             % refused[0].strip())
        return
    p, k = tail(stats, "percept "), tail(stats, "percept_link ")
    check("STATS percept rx=2 ignored=3, percept_link refused=3",
          p.get("rx") == 2 and p.get("ignored") == 3 and k.get("refused") == 3, "percept rx=%s ignored=%s link %s"
          % (p.get("rx"), p.get("ignored"), k))


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    binary = os.path.abspath(argv[1])
    with tempfile.TemporaryDirectory() as tmp:
        phase_decision_tag(binary, tmp)
        phase_clock_sync(binary, tmp)
        phase_drop_unauth(binary, tmp)
        phase_percept_tag(binary, tmp)
    n, ok = len(RESULTS), sum(RESULTS)
    print("SEC_SMOKE %d/%d %s%s" % (ok, n, "PASS" if ok == n else "FAIL",
                                    " (%d skipped, see SKIP above)" % len(SKIPPED) if SKIPPED else ""))
    return 0 if ok == n else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
