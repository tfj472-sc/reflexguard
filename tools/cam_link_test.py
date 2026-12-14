#!/usr/bin/env python3
"""RNG1 link test of the camera range against the unchanged guard's host build.

With --range-source camera the runner sends the camera ranger's value as RNG1, once per 100 ms
step and right before the step's proposal (RGP1): a distance, 10.0 when nobody is seen, or -1.0
when there is no usable image. Nothing changes on QNX. This script checks that the unchanged
guard (its host build, build/rg_guardd_host) treats those values as the camera range relies on,
judged from its decisions (RGD1 on UDP 47801; each carries the range the guard used: the echo)
and from its own counters (the STATS line it prints when it exits):

  case 1  RNG1 3.0, then RGP1 (three pairs, 100 ms apart): ACCEPT or CLAMP, echo == f32(3.0).
  case 2  RNG1 -1.0, then RGP1 (three pairs): STOP SENSOR_INVALID, echo -1.0. The guard starts
          with -1.0, so an echo of -1.0 alone cannot tell a received -1.0 from no range at all:
          300 ms before those pairs, the case first shows an echo of 3.0 (RNG1 3.0 + RGP1,
          ACCEPT or CLAMP).
  case 3  RNG1 NaN, then RGP1 (three pairs): STOP SENSOR_INVALID, echo NaN.
  case 4  After an ACCEPT, RNG1 -1.0 and no RGP1; a second guard process does the same with
          NaN. Five times, 300 ms apart: RNG1 3.0, RGP1 (ACCEPT or CLAMP, echo 3.0), then the
          invalid RNG1 at once. The control loop re-checks the newest range every 10 ms cycle and
          zeroes the command it still holds: ctl_sensor_zeroed > 0, and at most 17 cycles per
          hold (a hold lasts at most proposal_max_age_ms, 150 ms, from the proposal: 15 cycles,
          plus the cycle in progress and one at the boundary).
  case 5  After an ACCEPT, silence (no RNG1, no RGP1). Five times, 300 ms apart: RNG1 3.0, then
          RGP1 (ACCEPT or CLAMP, echo 3.0), in the runner's order of a step, then nothing. The
          hold (150 ms from the proposal) ends before that range runs out (200 ms from its
          arrival), so the held command is dropped as stale and never zeroed for the range:
          stale_zeroed > 0 and ctl_sensor_zeroed == 0. A hold whose RGP1 the tool itself sent
          more than 50 ms after its RNG1 (a stalled host) may outlast its range; a failing run
          names those holds as not judgeable.
  Every case: sim_range_dropped == 0 (no RNG1 dropped: the guard's sim range feed is on).

Each case (and each variant of case 4) runs in its own guard process,
`<guard> --seconds <case seconds + 2> --period-us 10000`, so its counters start at 0: every
expectation is a count of that process, never "+1". Both zeroing counters rise once per 10 ms
cycle while their condition lasts, and ctl_stale_zeroed (printed as stale_zeroed=) also rises on
every cycle after a STOP or a REJECT. The script waits until the guard has bound UDP 47800 and
47802 (ss or netstat, as tools/host_smoke.sh does), drives the case on 127.0.0.1, reads the
decisions on UDP 47801 (0.2 s socket timeout) until the guard exits, and parses the last STATS
line of its log (the one printed at exit): the first match of stale_zeroed=, ctl_sensor_zeroed=
and sim_range_dropped=. Host runs check what our own software does, not how fast: no timing
claim is made from them.

Usage, from the tree root after `make host-smoke` in this tree:
  python3 tools/cam_link_test.py [--guard build/rg_guardd_host] [--case N ...] [--self-test]

  --guard PATH   the guard's host build (default: build/rg_guardd_host of this tree)
  --case N ...   run only these cases (1-5; repeatable; default: all five)
  --self-test    check the STATS parsing, each case's datagrams and every expectation on
                 embedded samples, and the report of a guard file that cannot be executed
                 (no guard, no socket)

Before it starts a guard the script requires `git status --porcelain gen/` to print nothing
(`make host-smoke` also runs `make gen`: a changed gen/ means the binary was not built from the
committed spec) and UDP 47800-47803 to be free on this host. It stops only the guards it started,
by PID.

Output: one line per case, "case N PASS|FAIL <facts>", then "CAM_LINK n/n PASS" (or
"CAM_LINK p/n FAIL"). Exit status: 0 every case passed; 1 a case failed; 2 a usage error, gen/
changed or not checkable, a UDP port in use, or no guard binary with --case given; 77 no guard
binary and no --case (the automake skip convention; the integration run counts it as a failure).
Python 3.9 or later; the standard library and bridge/rg_bridge.py only.
"""
import argparse
import contextlib
import io
import math
import os
import re
import select
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True                 # leave no __pycache__ under bridge/
sys.path.insert(0, os.path.join(HERE, "bridge"))
import rg_bridge as rg  # noqa: E402  (frozen; pack_proposal, pack_range, unpack_decision, f32)

HOST = "127.0.0.1"
PORT_SENSOR, PORT_PERCEPT = 47802, 47803       # the guard's other UDP ports (rg_guardd.c:66, :91)
GUARD_PORTS = (rg.PORT_PROPOSAL, PORT_SENSOR, PORT_PERCEPT)
ALL_PORTS = (rg.PORT_PROPOSAL, rg.PORT_DECISION, PORT_SENSOR, PORT_PERCEPT)
PERIOD_US = 10000                # --period-us: one control cycle per 10 ms
HOLD_MS = 150                    # proposal_max_age_ms (spec timing): the control loop's hold
HOLD_CYCLES = HOLD_MS * 1000 // PERIOD_US + 2  # the most cycles one hold can zero: 15 + 2
RANGE_MS = 200                   # RANGE_MAX_AGE_MS (rg_guardd.c:84): how long one RNG1 stays valid
SILENCE_MARGIN_S = (RANGE_MS - HOLD_MS) / 1000.0  # case 5: the most RNG1-to-RGP1 gap it can judge
RECV_TIMEOUT_S = 0.2             # the decision socket's timeout
VALID_M, INVALID_M, NAN = 3.0, -1.0, float("nan")
VX = 0.5                         # a planner proposal: ACCEPT at 3.0 m (zone 1.5 m/s, planner 1.0 m/s)
N_PAIRS, PAIR_S = 3, 0.1         # cases 1-3: RNG1 + RGP1 pairs, one per 100 ms step (as the runner)
PRIME_S = 0.3                    # case 2: the 3.0 pair's hold and range have run out by then
N_HOLDS, HOLD_GAP_S = 5, 0.3     # cases 4-5: one ACCEPT every 300 ms
CASES = (1, 2, 3, 4, 5)
CASE_S = {1: 1, 2: 1, 3: 1, 4: 2, 5: 2}      # each case's traffic fits in this many seconds
TAIL_S = 0.5                     # the guard must still run this long after the traffic
UP_TIMEOUT_S = 10.0              # until UDP 47800 and 47802 are bound (as host_smoke.sh)
EXIT_GRACE_S = 8.0               # after --seconds, before the guard counts as not exiting
STATS_KEYS = ("stale_zeroed", "ctl_sensor_zeroed", "sim_range_dropped")
EXIT_SKIP = 77
RNG1_OF_ROLE = {"valid": VALID_M, "prime": VALID_M, "held": VALID_M, "invalid": INVALID_M, "nan": NAN}
EXPECTED_TEXT = {"valid": "ACCEPT or CLAMP with echo 3.0", "prime": "ACCEPT or CLAMP with echo 3.0",
                 "held": "ACCEPT or CLAMP with echo 3.0", "invalid": "STOP/SENSOR_INVALID with echo -1.0",
                 "nan": "STOP/SENSOR_INVALID with echo nan"}


# ------------------------------------------------------------------ the judged facts (pure)
def parse_stats(text):
    """The first match of each STATS_KEYS key in the last STATS line of a guard log (the line
    rg_guardd prints at exit), as an int, None for a key the line lacks; None when the log has
    no STATS line. A key matches only at the start of a field (after a space or '|')."""
    lines = [ln for ln in text.splitlines() if ln.startswith("STATS ")]
    if not lines:
        return None
    out = {}
    for key in STATS_KEYS:
        m = re.search(r"(?:^|[ |])" + re.escape(key) + r"=(-?\d+)", lines[-1])
        out[key] = int(m.group(1)) if m else None
    return out


def decision_ok(role, d):
    """Whether rg_bridge Decision d is what the RGP1 of `role` must get (EXPECTED_TEXT)."""
    if role in ("valid", "prime", "held"):
        return d.decision in (rg.ACCEPT, rg.CLAMP) and d.range_m == rg.f32(VALID_M)
    if (d.decision, d.reason) != (rg.STOP, rg.R_SENSOR_INVALID):
        return False
    if role == "invalid":
        return d.range_m == rg.f32(INVALID_M)
    return math.isnan(d.range_m)


def describe(d):
    return "%s/%s echo %r" % (d.name, d.reason_name, d.range_m)


def judge_run(case, run):
    """(ok, text) of one guard process. run: {"label": str, "plan": [(seq, role)], "late": [seq]
    (case 5: the RGP1s traffic() sent more than SILENCE_MARGIN_S after their RNG1), "decisions":
    {seq: Decision}, "stats": parse_stats(...), "error": str or None, "foreign": int}."""
    fails, facts = [], []
    if run.get("error"):
        fails.append(run["error"])
    plan, decisions = run.get("plan") or [], run.get("decisions") or {}
    if not plan and not run.get("error"):
        fails.append("no RGP1 was sent")
    roles = []
    for _s, r in plan:
        if r not in roles:
            roles.append(r)
    held_ok = 0
    for role in roles:
        seqs = [s for s, r in plan if r == role]
        got = [(s, decisions.get(s)) for s in seqs]
        good = [d for _s, d in got if d is not None and decision_ok(role, d)]
        if role == "held":
            held_ok = len(good)
        seen = sorted({describe(d) for d in good})
        facts.append("%d/%d RGP1 after RNG1 %r: %s" % (len(good), len(seqs), RNG1_OF_ROLE[role],
                                                         " or ".join(seen) if seen else "none as expected"))
        for s, d in got:
            if d is None or not decision_ok(role, d):
                fails.append("seq %d after RNG1 %r: %s, expected %s" % (
                    s, RNG1_OF_ROLE[role], "no decision" if d is None else describe(d), EXPECTED_TEXT[role]))
                break                     # the first wrong decision of a role is enough
    stats = run.get("stats")
    if stats is None:
        fails.append("no STATS line in the guard log")
    elif any(stats.get(k) is None for k in STATS_KEYS):
        fails.append("the STATS line lacks " + ", ".join(k + "=" for k in STATS_KEYS if stats.get(k) is None))
    else:
        stale, zeroed, dropped = (stats[k] for k in STATS_KEYS)
        facts.append("stale_zeroed=%d ctl_sensor_zeroed=%d sim_range_dropped=%d" % (stale, zeroed, dropped))
        if dropped != 0:
            fails.append("sim_range_dropped=%d, expected 0" % dropped)
        if case == 4:
            bound = held_ok * HOLD_CYCLES
            if not 0 < zeroed <= bound:
                fails.append("ctl_sensor_zeroed=%d, expected > 0 and <= %d (%d holds x %d cycles)"
                             % (zeroed, bound, held_ok, HOLD_CYCLES))
            else:
                facts.append("0 < ctl_sensor_zeroed <= %d (%d holds x %d cycles)" % (bound, held_ok, HOLD_CYCLES))
        if case == 5:
            if stale <= 0:
                fails.append("stale_zeroed=%d, expected > 0" % stale)
            if zeroed != 0:
                # a stall of the tool between an RNG1 and its RGP1 can only add zeroed cycles: it
                # never turns a failure into a pass, it only explains one
                late = run.get("late") or []
                fails.append("ctl_sensor_zeroed=%d, expected 0%s" % (zeroed, (
                    " (not judgeable: the tool was held up between the RNG1 and the RGP1 of seq %s, so "
                    "that hold may outlast its range; run the case again)" % ", ".join(map(str, late)))
                    if late else ""))
            if stale > 0 and zeroed == 0:
                facts.append("stale_zeroed > 0 and ctl_sensor_zeroed == 0 (each hold ran out before its range)")
    if run.get("foreign"):
        facts.append("%d datagram(s) on UDP 47801 were not decisions" % run["foreign"])
    prefix = "[%s] " % run["label"] if run.get("label") else ""
    return not fails, prefix + "; ".join(fails + facts)


def missing_guard_exit(case_given):
    """Exit status when there is no guard binary: 2 if cases were asked for, else the skip."""
    return 2 if case_given else EXIT_SKIP


def gen_verdict(rc, out, err):
    """(ok, text) of `git status --porcelain -- gen/`: ok only when git ran and printed nothing."""
    if rc != 0:
        return False, "cannot check gen/: git status failed (exit %s): %s" % (rc, (err or "").strip()[:200])
    lines = [ln for ln in out.splitlines() if ln.strip()]
    if lines:
        return False, ("gen/ differs from the commit (%s): the guard was not built from the committed spec; "
                       "restore gen/ and run `make host-smoke` again" % "; ".join(lines[:5]))
    return True, "gen/ unchanged"


def gen_status(here):
    try:
        p = subprocess.run(["git", "--no-optional-locks", "-C", here, "status", "--porcelain", "--", "gen/"],
                           capture_output=True, text=True, timeout=120)
    except (OSError, subprocess.SubprocessError) as e:
        return False, "cannot check gen/: cannot run git: %s" % e
    return gen_verdict(p.returncode, p.stdout, p.stderr)


def parse_args(argv):
    ap = argparse.ArgumentParser(prog="cam_link_test.py", description=__doc__.split("\n\n")[0],
                                 epilog="See the module docstring for the cases and exit codes.")
    ap.add_argument("--guard", metavar="PATH",
                    help="the guard's host build (default: build/rg_guardd_host of this tree)")
    ap.add_argument("--case", metavar="N", type=int, nargs="+", action="extend", choices=CASES,
                    help="run only these cases (1-5; default: all)")
    ap.add_argument("--self-test", action="store_true",
                    help="check the STATS parsing, each case's datagrams and the expectations on "
                         "embedded samples, and the report of a guard that cannot start; no guard")
    a = ap.parse_args(argv)
    a.cases = sorted(set(a.case)) if a.case else list(CASES)
    return a


# ------------------------------------------------------------------ the guard and the link
def bound_udp_ports(ports):
    """The subset of `ports` that a socket on this host has bound (ss, else netstat: the rule of
    tools/host_smoke.sh), or None when neither tool can tell."""
    for cmd in (["ss", "-uln"], ["netstat", "-an"]):
        if not shutil.which(cmd[0]):
            continue
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=20).stdout
        except (OSError, subprocess.SubprocessError):
            continue
        lines = out.splitlines()
        if cmd[0] == "netstat":
            lines = [ln for ln in lines if ln.lower().startswith("udp")]
        return {p for p in ports if any(re.search(r"[:.]%d(\s|$)" % p, ln) for ln in lines)}
    return None


def can_bind(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("0.0.0.0", port))
        return True
    except OSError:
        return False
    finally:
        s.close()


def busy_ports(ports):
    bound = bound_udp_ports(ports) or set()
    return sorted(p for p in ports if p in bound or not can_bind(p))


class Link:
    """RNG1 and RGP1 out to 127.0.0.1:47800 (one ephemeral socket, so they arrive in the order
    sent and the guard's intake handles them in that order); decisions in on UDP 47801."""

    def __init__(self, rx):
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = rx
        self.seq = 0
        self.decisions = {}          # proposal seq -> rg_bridge Decision
        self.foreign = 0             # datagrams on 47801 that are not a decision

    def range(self, r):
        self.tx.sendto(rg.pack_range(self.seq, time.monotonic_ns(), r), (HOST, rg.PORT_PROPOSAL))

    def propose(self):
        self.seq += 1
        p = rg.Proposal(seq=self.seq, t_sent_ns=time.monotonic_ns(), vx=VX, source=rg.SRC_PLANNER)
        self.tx.sendto(rg.pack_proposal(p), (HOST, rg.PORT_PROPOSAL))
        return self.seq

    def read(self):
        """One decision, waiting at most the socket's 0.2 s timeout."""
        try:
            data = self.rx.recv(256)
        except socket.timeout:
            return
        except OSError:
            time.sleep(RECV_TIMEOUT_S)          # an error instead of a datagram: do not spin
            return
        self._take(data)

    def drain(self):
        """Every datagram already queued, without waiting."""
        while select.select([self.rx], [], [], 0)[0]:
            try:
                data = self.rx.recv(256)
            except OSError:
                return
            self._take(data)

    def _take(self, data):
        try:
            d = rg.unpack_decision(data)
        except rg.BridgeError:
            self.foreign += 1
            return
        self.decisions[d.seq] = d

    def close(self):
        self.tx.close()


def sleep_until(t):
    d = t - time.monotonic()
    if d > 0:
        time.sleep(d)


def pairs(link, value, role, wait, clock, n=N_PAIRS):
    """n pairs of RNG1 `value` and RGP1, one per 100 ms step (RNG1 first, as the runner sends)."""
    plan, t0 = [], clock()
    for k in range(n):
        wait(t0 + k * PAIR_S)
        link.range(value)
        plan.append((link.propose(), role))
    return plan


def traffic(case, link, bad, wait=sleep_until, clock=time.monotonic):
    """Drive one case on the link; returns (plan, late): plan [(RGP1 seq, role)]; late, in case 5
    only, the seqs of the RGP1s sent more than SILENCE_MARGIN_S after their RNG1 (by clock(), so
    the tool's own stalls only), whose holds may outlast that range. wait(t) returns at clock()
    time t (the self-test passes a fake pair)."""
    if case == 1:
        return pairs(link, VALID_M, "valid", wait, clock), []
    if case == 2:
        t0 = clock()
        plan = pairs(link, VALID_M, "prime", wait, clock, n=1)
        wait(t0 + PRIME_S)
        return plan + pairs(link, INVALID_M, "invalid", wait, clock), []
    if case == 3:
        return pairs(link, NAN, "nan", wait, clock), []
    # cases 4 and 5: an ACCEPT every 300 ms (RNG1 3.0, then RGP1, as the runner sends a step),
    # followed at once by the invalid RNG1 (case 4) or by nothing (case 5: silence), then no RGP1
    # until the next one
    plan, late, t0 = [], [], clock()
    for k in range(N_HOLDS):
        wait(t0 + k * HOLD_GAP_S)
        t_rng1 = clock()
        link.range(VALID_M)
        seq = link.propose()
        plan.append((seq, "held"))
        if case == 4:
            link.range(bad)
        elif clock() - t_rng1 > SILENCE_MARGIN_S:
            late.append(seq)
    wait(t0 + N_HOLDS * HOLD_GAP_S)             # the last hold runs out inside the case
    return plan, late


def wait_up(proc):
    """None once the guard runs and has bound UDP 47800 and 47802 (without ss or netstat: 0.5 s
    after its start), else why it is not up."""
    end = time.monotonic() + UP_TIMEOUT_S
    while time.monotonic() < end:
        if proc.poll() is not None:
            return "the guard exited during start-up (status %d)" % proc.returncode
        bound = bound_udp_ports((rg.PORT_PROPOSAL, PORT_SENSOR))
        if bound is None:
            time.sleep(0.5)
            if proc.poll() is not None:
                return "the guard exited during start-up (status %d)" % proc.returncode
            return None
        if len(bound) == 2:
            return None
        time.sleep(0.05)
    return "the guard did not bind UDP 47800 and 47802 within %.0f s" % UP_TIMEOUT_S


def start_guard(binary, seconds, log_path):
    """(the guard's Popen, None), or (None, why it could not be started: a file this host cannot
    execute, such as another platform's build or a script without #!, or no fork or no log)."""
    try:
        with open(log_path, "wb") as log:
            return subprocess.Popen([binary, "--seconds", str(seconds), "--period-us", str(PERIOD_US)],
                                    stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL), None
    except OSError as e:
        return None, "cannot start the guard: %s" % e


def stop_guard(proc):
    """Our own guard only, by its PID: SIGTERM (it prints its STATS line and exits), then SIGKILL."""
    for sig in (signal.SIGTERM, signal.SIGKILL):
        if proc.poll() is not None:
            return
        try:
            proc.send_signal(sig)
        except OSError:
            pass
        try:
            proc.wait(5)
        except subprocess.TimeoutExpired:
            pass


def run_guard(binary, tmp, link, case, bad=None, label=""):
    """One guard process for one case (or one variant of case 4): start it, wait until it is up,
    drive the case, read the decisions until it exits, parse its exit STATS line."""
    run = {"label": label, "plan": [], "late": [], "decisions": {}, "stats": None, "error": None, "foreign": 0,
           "log": ""}
    busy = busy_ports(GUARD_PORTS)
    if busy:
        run["error"] = "UDP port(s) %s in use before the guard started" % " ".join(map(str, busy))
        return run
    seconds = CASE_S[case] + 2
    log_path = os.path.join(tmp, "guard_case%d%s.log" % (case, "_nan" if bad is not None and math.isnan(bad) else ""))
    t_start = time.monotonic()
    proc, err = start_guard(binary, seconds, log_path)
    if proc is None:
        run["error"] = err
        return run
    link.foreign = 0
    try:
        err = wait_up(proc)
        if err is None and t_start + seconds - time.monotonic() < CASE_S[case] + TAIL_S:
            err = "the guard took %.1f s to come up: its --seconds no longer covers the case" % (
                time.monotonic() - t_start)
        if err is None:
            try:
                run["plan"], run["late"] = traffic(case, link, bad)
            except OSError as e:
                err = "a send failed: %r" % e
        if err is None and proc.poll() is not None:
            err = "the guard exited before the case ended (status %d)" % proc.returncode
        deadline = t_start + seconds + EXIT_GRACE_S
        while err is None and proc.poll() is None and time.monotonic() < deadline:
            link.read()
        if err is None and proc.poll() is None:
            err = "the guard did not exit within %.0f s of its --seconds %d (stopped)" % (EXIT_GRACE_S, seconds)
        elif err is None and proc.returncode != 0:
            err = "the guard exited with status %d" % proc.returncode
    finally:
        stop_guard(proc)
        link.drain()
    run["error"] = err
    run["decisions"] = {s: link.decisions.get(s) for s, _r in run["plan"]}
    run["foreign"] = link.foreign
    try:
        with open(log_path, errors="replace") as fh:
            run["log"] = fh.read()
    except OSError:
        run["log"] = ""
    run["stats"] = parse_stats(run["log"])
    return run


def run_case(case, binary, tmp, link):
    """(ok, the case's line, the runs that failed) of one case; case 4 runs one guard process per
    invalid value (-1.0, then NaN), each judged on its own counters."""
    if case == 4:
        variants = [(INVALID_M, "invalid RNG1 -1.0"), (NAN, "invalid RNG1 nan")]
    else:
        variants = [(None, "")]
    judged = []
    for bad, label in variants:
        run = run_guard(binary, tmp, link, case, bad, label)
        judged.append(judge_run(case, run) + (run,))
    ok = all(j[0] for j in judged)
    line = "case %d %s %s" % (case, "PASS" if ok else "FAIL", " | ".join(j[1] for j in judged))
    return ok, line, [j[2] for j in judged if not j[0]]


def main(argv=None):
    a = parse_args(sys.argv[1:] if argv is None else argv)
    if a.self_test:
        return self_test()
    binary = os.path.abspath(a.guard) if a.guard else os.path.join(HERE, "build", "rg_guardd_host")
    if not (os.path.isfile(binary) and os.access(binary, os.X_OK)):
        code = missing_guard_exit(a.case is not None)
        print("cam_link_test: no guard binary at %s (build it with: make host-smoke)%s"
              % (binary, "; skipped" if code == EXIT_SKIP else ""), file=sys.stderr)
        return code
    ok, gen_text = gen_status(HERE)
    if not ok:
        print("cam_link_test: not running: %s" % gen_text, file=sys.stderr)
        return 2
    busy = busy_ports(ALL_PORTS)
    if busy:
        print("cam_link_test: UDP port(s) %s already in use on this host; not starting (stop the other "
              "program first)" % " ".join(map(str, busy)), file=sys.stderr)
        return 2
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        rx.bind((HOST, rg.PORT_DECISION))
    except OSError as e:
        rx.close()
        print("cam_link_test: cannot bind UDP %d: %s" % (rg.PORT_DECISION, e), file=sys.stderr)
        return 2
    rx.settimeout(RECV_TIMEOUT_S)
    link = Link(rx)
    tmp = tempfile.mkdtemp(prefix="rg_cam_link.")
    print("cam_link_test: %s, one guard process per case (--seconds <case seconds + 2> --period-us %d); %s"
          % (binary, PERIOD_US, gen_text), flush=True)
    passed = 0
    try:
        for case in a.cases:
            ok, line, failed_runs = run_case(case, binary, tmp, link)
            passed += ok
            print(line, flush=True)
            for run in failed_runs:
                tail = run["log"].splitlines()[-6:]
                if tail:
                    print("  guard log%s, last %d lines:" % (" [%s]" % run["label"] if run["label"] else "", len(tail)))
                    for ln in tail:
                        print("    " + ln)
    except KeyboardInterrupt:
        print("cam_link_test: interrupted", file=sys.stderr)
        return 1
    finally:
        link.close()
        rx.close()
        shutil.rmtree(tmp, ignore_errors=True)
    n = len(a.cases)
    print("CAM_LINK %d/%d %s" % (passed, n, "PASS" if passed == n else "FAIL"), flush=True)
    return 0 if passed == n else 1


# ------------------------------------------------------------------ --self-test
# STATS lines in the format of rg_guardd's print_stats (host build, no --gate): a periodic line,
# then the line printed at exit. The numbers are samples.
SAMPLE_PERIODIC = (
    "STATS deadline_overrides=0 replays=0 proposals=2 bad_len=0 accept=2 clamp=0 reject=0 stop=0 | OK=2 "
    "| decide_ns max=52000 avg=30000 | control cycles=180 misses=3 late_max_us=1890.2 stale_zeroed=40 "
    "| auth require=0 ok=0 fail=0 untagged=2 sim_range_dropped=0 | sensor auth=0 ok=0 legacy=0 bad_auth=0 "
    "replay=0 wrong_src=0 | percept state=ABSENT required=0 rx=0 ignored=0 bad_frames=0 gaps=0 "
    "percept_caps=0 percept_stale_rejects=0 decisions_absent=2 healthy=0 degraded=0 stale=0 pin_rc=0 "
    "prio_rc=0 | by_label clean=0/0 sponge=0/0 other=0/0 (caps/decisions) | ctl_prio_bad=0 "
    "ctl_prio_min=60 ctl_range_caps=0 ctl_sensor_zeroed=14 ctl_overruns=0")
SAMPLE_EXIT = (SAMPLE_PERIODIC.replace("proposals=2", "proposals=5").replace("accept=2", "accept=5")
               .replace("OK=2", "OK=5").replace("untagged=2", "untagged=5").replace("absent=2", "absent=5")
               .replace("cycles=180", "cycles=388").replace("stale_zeroed=40", "stale_zeroed=301")
               .replace("ctl_sensor_zeroed=14", "ctl_sensor_zeroed=71"))
SAMPLE_LOG = ("rg_guardd: host build (no QNX pulses, priorities or pinning; functional tests only)\n"
              "rg_guardd: WARNING RNG1 sim range feed on the proposal port is ON (demo only; --no-sim-range)\n"
              + SAMPLE_PERIODIC + "\n" + SAMPLE_EXIT + "\n")


class _FakeLink:
    """Records what traffic() sends, in order. on_propose(seq), if given, runs before each RGP1
    (the self-test moves the fake clock there: a tool stalled between an RNG1 and its RGP1)."""

    def __init__(self, on_propose=None):
        self.seq, self.sent, self.on_propose = 0, [], on_propose

    def range(self, r):
        self.sent.append("RNG1 %r" % r)

    def propose(self):
        self.seq += 1
        if self.on_propose:
            self.on_propose(self.seq)
        self.sent.append("RGP1")
        return self.seq


class _FakeTime:
    """clock() and wait(t) for traffic(): wait moves the clock to t at once and records t."""

    def __init__(self):
        self.now, self.waits = 0.0, []

    def clock(self):
        return self.now

    def wait(self, t):
        self.waits.append(round(t, 3))
        self.now = max(self.now, t)


def _sent(case, bad=None, stall=None):
    """(the datagrams traffic() sends for a case, in order; its plan; the times it waits for; its
    late seqs). stall: {seq: seconds} the fake clock moves on between that RGP1's RNG1 and it."""
    ft = _FakeTime()

    def stalled(seq):
        ft.now += (stall or {}).get(seq, 0.0)

    link = _FakeLink(on_propose=stalled)
    plan, late = traffic(case, link, bad, wait=ft.wait, clock=ft.clock)
    return " ".join(link.sent), plan, ft.waits, late


def _unstartable(tmp):
    """start_guard() on a file with the execute bit that no host can execute (a text file without
    #!): (whether a process started, the error). A process that did start is stopped at once."""
    path = os.path.join(tmp, "not_a_guard")
    with open(path, "w") as fh:
        fh.write("this is not a program\n")
    os.chmod(path, 0o755)
    proc, err = start_guard(path, 1, os.path.join(tmp, "guard.log"))
    if proc is not None:
        proc.kill()
        proc.wait()
    return proc is not None, err


def _dec(seq, decision, reason, echo):
    return rg.Decision(seq=seq, decision=decision, reason=reason, range_m=echo)


def _acc(seq):
    return _dec(seq, rg.ACCEPT, rg.R_OK, rg.f32(VALID_M))


def _stop(seq, echo):
    return _dec(seq, rg.STOP, rg.R_SENSOR_INVALID, echo)


def _with(base, changes):
    out = dict(base)
    out.update(changes)
    return out


def _run(plan, decisions, stats, error=None):
    return {"label": "", "plan": plan, "decisions": decisions, "stats": stats, "error": error, "foreign": 0}


def _stats(stale=301, zeroed=0, dropped=0):
    return {"stale_zeroed": stale, "ctl_sensor_zeroed": zeroed, "sim_range_dropped": dropped}


def _f32_up(x):
    """The next float32 above the float32 value x > 0."""
    return struct.unpack("<f", struct.pack("<I", struct.unpack("<I", struct.pack("<f", x))[0] + 1))[0]


def self_test():
    """Checks the STATS parsing, each case's datagrams and every expectation on embedded samples,
    and that a guard file this host cannot execute is reported, not raised (a text file in a temp
    directory); no guard, no socket. Prints one line per check, then 'CAM_LINK self-test n/n
    PASS|FAIL'."""
    plan1 = [(1, "valid"), (2, "valid"), (3, "valid")]
    good1 = {s: _acc(s) for s, _r in plan1}
    plan2 = [(1, "prime"), (2, "invalid"), (3, "invalid"), (4, "invalid")]
    good2 = {1: _acc(1), 2: _stop(2, -1.0), 3: _stop(3, -1.0), 4: _stop(4, -1.0)}
    plan3 = [(1, "nan"), (2, "nan"), (3, "nan")]
    good3 = {s: _stop(s, NAN) for s, _r in plan3}
    plan45 = [(s, "held") for s in range(1, N_HOLDS + 1)]
    good45 = {s: _acc(s) for s, _r in plan45}
    bound = N_HOLDS * HOLD_CYCLES
    twice = SAMPLE_EXIT + " ctl_sensor_zeroed=5"
    gated = SAMPLE_EXIT + " | gate_on=1 gate_posts=388 gate_writes=380 gate_final=1"
    decoy = "STATS proposals=1 | control cycles=10 misses=0 ctl_stale_zeroed=9 | sim_range_dropped=0 ctl_sensor_zeroed=0"
    sent = {1: _sent(1), 2: _sent(2), 3: _sent(3), "4a": _sent(4, INVALID_M), "4b": _sent(4, NAN), 5: _sent(5)}
    stalled5 = _sent(5, stall={3: 0.06, 4: 0.01})
    with tempfile.TemporaryDirectory(prefix="rg_cam_link_self.") as tmp:
        started, no_start = _unstartable(tmp)
    late5 = _with(_run(plan45, good45, _stats(zeroed=3)), {"late": [3]})

    def ok_of(case, run):
        return judge_run(case, run)[0]

    def exits_2(argv):
        try:
            with contextlib.redirect_stderr(io.StringIO()):
                parse_args(argv)
        except SystemExit as e:
            return e.code == 2
        return False

    checks = [
        # the STATS line
        ("the last STATS line is the one parsed (the exit line, not a periodic one)",
         parse_stats(SAMPLE_LOG) == _stats(301, 71, 0)),
        ("a log without a STATS line gives None", parse_stats("rg_guardd: host build\n") is None),
        ("the first match of a key counts (the same key later in the line is ignored)",
         parse_stats(twice)["ctl_sensor_zeroed"] == 71),
        ("the --gate block appended to the line changes nothing", parse_stats(gated) == _stats(301, 71, 0)),
        ("ctl_stale_zeroed= is not stale_zeroed= (a key starts a field)",
         parse_stats(decoy) == {"stale_zeroed": None, "ctl_sensor_zeroed": 0, "sim_range_dropped": 0}),
        ("HOLD_CYCLES is 17 at a 150 ms hold and 10 ms cycles", HOLD_CYCLES == 17),
        # what each case sends: RNG1 right before each RGP1, as the runner does
        ("case 1 sends RNG1 3.0 + RGP1, three times", sent[1][0] == " ".join(["RNG1 3.0 RGP1"] * 3)),
        ("case 2 sends RNG1 3.0 + RGP1, then RNG1 -1.0 + RGP1 three times",
         sent[2][0] == " ".join(["RNG1 3.0 RGP1"] + ["RNG1 -1.0 RGP1"] * 3)
         and [r for _s, r in sent[2][1]] == ["prime", "invalid", "invalid", "invalid"]),
        ("cases 1-3 send a pair every 0.1 s; case 2 starts its -1.0 pairs 0.3 s after the 3.0 pair",
         sent[1][2] == sent[3][2] == [0.0, 0.1, 0.2] and sent[2][2] == [0.0, 0.3, 0.3, 0.4, 0.5]),
        ("case 3 sends RNG1 nan + RGP1, three times", sent[3][0] == " ".join(["RNG1 nan RGP1"] * 3)),
        ("case 4 sends RNG1 3.0, RGP1 and at once RNG1 -1.0, five times",
         sent["4a"][0] == " ".join(["RNG1 3.0 RGP1 RNG1 -1.0"] * N_HOLDS)),
        ("case 4's second process does the same with RNG1 nan",
         sent["4b"][0] == " ".join(["RNG1 3.0 RGP1 RNG1 nan"] * N_HOLDS)),
        ("case 5 sends RNG1 3.0 + RGP1 and then nothing (silence), five times",
         sent[5][0] == " ".join(["RNG1 3.0 RGP1"] * N_HOLDS)
         and [r for _s, r in sent[5][1]] == ["held"] * N_HOLDS),
        ("cases 4 and 5 propose every 0.3 s and wait for the last hold to run out",
         sent["4a"][2] == sent["4b"][2] == sent[5][2] == [0.0, 0.3, 0.6, 0.9, 1.2, 1.5]),
        ("no case lists a late RGP1 when each RGP1 follows its RNG1 at once",
         all(sent[k][3] == [] for k in sent)),
        ("case 5 lists the RGP1 sent 0.06 s after its RNG1 as late, not the one 0.01 s after",
         stalled5[3] == [3] and stalled5[0] == sent[5][0]),
        ("each case's traffic fits in its seconds, with the tail left over",
         all(max(sent[k][2]) + TAIL_S <= CASE_S[int(str(k)[0])] for k in sent)),
        # the expectations
        ("case 1: ACCEPT with echo f32(3.0) passes", ok_of(1, _run(plan1, good1, _stats()))),
        ("case 1: CLAMP with echo f32(3.0) passes",
         ok_of(1, _run(plan1, {s: _dec(s, rg.CLAMP, rg.R_ZONE_LIMIT, 3.0) for s, _r in plan1}, _stats()))),
        ("case 1: an echo one float32 step above 3.0 fails",
         not ok_of(1, _run(plan1, _with(good1, {2: _dec(2, rg.ACCEPT, rg.R_OK, _f32_up(3.0))}), _stats()))),
        ("case 1: STOP/SENSOR_INVALID fails", not ok_of(1, _run(plan1, _with(good1, {2: _stop(2, -1.0)}), _stats()))),
        ("case 1: a missing decision fails", not ok_of(1, _run(plan1, _with(good1, {2: None}), _stats()))),
        ("case 1: sim_range_dropped=2 fails", not ok_of(1, _run(plan1, good1, _stats(dropped=2)))),
        ("case 1: a STATS line without sim_range_dropped= fails",
         not ok_of(1, _run(plan1, good1, _with(_stats(), {"sim_range_dropped": None})))),
        ("case 1: no STATS line fails", not ok_of(1, _run(plan1, good1, None))),
        ("case 1: a run error fails whatever the data", not ok_of(1, _run(plan1, good1, _stats(), error="x"))),
        ("case 1: a run that sent no RGP1 fails", not ok_of(1, _run([], {}, _stats()))),
        ("case 2: the 3.0 echo, then STOP/SENSOR_INVALID with echo -1.0, passes",
         ok_of(2, _run(plan2, good2, _stats()))),
        ("case 2: a first echo of -1.0 (no range received at all) fails",
         not ok_of(2, _run(plan2, _with(good2, {1: _stop(1, -1.0)}), _stats()))),
        ("case 2: an echo of the old 3.0 (the -1.0 not taken) fails",
         not ok_of(2, _run(plan2, _with(good2, {3: _stop(3, 3.0)}), _stats()))),
        ("case 2: STOP/ZONE_LIMIT with echo -1.0 fails",
         not ok_of(2, _run(plan2, _with(good2, {2: _dec(2, rg.STOP, rg.R_ZONE_LIMIT, -1.0)}), _stats()))),
        ("case 2: an echo of nan fails", not ok_of(2, _run(plan2, _with(good2, {4: _stop(4, NAN)}), _stats()))),
        ("case 3: STOP/SENSOR_INVALID with echo nan passes", ok_of(3, _run(plan3, good3, _stats()))),
        ("case 3: an echo of -1.0 fails", not ok_of(3, _run(plan3, _with(good3, {2: _stop(2, -1.0)}), _stats()))),
        ("case 4: ctl_sensor_zeroed=0 fails", not ok_of(4, _run(plan45, good45, _stats(zeroed=0)))),
        ("case 4: ctl_sensor_zeroed=1 passes", ok_of(4, _run(plan45, good45, _stats(zeroed=1)))),
        ("case 4: ctl_sensor_zeroed at the bound (%d) passes" % bound,
         ok_of(4, _run(plan45, good45, _stats(zeroed=bound)))),
        ("case 4: ctl_sensor_zeroed above the bound (%d) fails" % (bound + 1),
         not ok_of(4, _run(plan45, good45, _stats(zeroed=bound + 1)))),
        ("case 4: a hold that was not an ACCEPT or CLAMP fails",
         not ok_of(4, _run(plan45, _with(good45, {3: _dec(3, rg.REJECT, rg.R_STALE, 3.0)}), _stats(zeroed=10)))),
        ("case 4: sim_range_dropped=1 fails", not ok_of(4, _run(plan45, good45, _stats(zeroed=40, dropped=1)))),
        ("case 5: stale_zeroed > 0 and ctl_sensor_zeroed == 0 passes", ok_of(5, _run(plan45, good45, _stats()))),
        ("case 5: stale_zeroed=0 fails", not ok_of(5, _run(plan45, good45, _stats(stale=0)))),
        ("case 5: ctl_sensor_zeroed=1 fails", not ok_of(5, _run(plan45, good45, _stats(zeroed=1)))),
        ("case 5: a missing decision fails", not ok_of(5, _run(plan45, _with(good45, {5: None}), _stats()))),
        ("case 5: ctl_sensor_zeroed=3 after a late RGP1 still fails, and names that hold not judgeable",
         not ok_of(5, late5) and "not judgeable" in judge_run(5, late5)[1] and "seq 3," in judge_run(5, late5)[1]),
        ("case 5: ctl_sensor_zeroed=3 with no late RGP1 fails without that note",
         not ok_of(5, _run(plan45, good45, _stats(zeroed=3)))
         and "not judgeable" not in judge_run(5, _run(plan45, good45, _stats(zeroed=3)))[1]),
        ("case 5: a late RGP1 with ctl_sensor_zeroed == 0 passes (a stall only adds zeroed cycles)",
         ok_of(5, _with(late5, {"stats": _stats()}))),
        # starting the guard
        ("a guard file this host cannot execute gives 'cannot start the guard', no exception",
         not started and (no_start or "").startswith("cannot start the guard: ")),
        ("a run that could not start its guard fails with that reason first",
         judge_run(1, _run([], {}, None, error=no_start or "x"))[1].startswith("cannot start the guard")),
        # exit codes and arguments
        ("no guard binary and no --case: exit 77 (skip)", missing_guard_exit(False) == EXIT_SKIP),
        ("no guard binary with --case: exit 2", missing_guard_exit(True) == 2),
        ("gen/: git printed nothing, so the cases run", gen_verdict(0, "", "")[0]),
        ("gen/: a changed file refuses the run", not gen_verdict(0, " M gen/rg_config.h\n", "")[0]),
        ("gen/: an untracked file refuses the run", not gen_verdict(0, "?? gen/extra.h\n", "")[0]),
        ("gen/: a failed git refuses the run", not gen_verdict(128, "", "fatal: not a git repository")[0]),
        ("--case 4 1 --case 4 runs cases 1 and 4", parse_args(["--case", "4", "1", "--case", "4"]).cases == [1, 4]),
        ("no --case runs every case", parse_args([]).cases == list(CASES)),
        ("--case 6 is a usage error (exit 2)", exits_2(["--case", "6"])),
        ("--case x is a usage error (exit 2)", exits_2(["--case", "x"])),
    ]
    passed = 0
    for name, ok in checks:
        passed += bool(ok)
        print("%s self-test: %s" % ("PASS" if ok else "FAIL", name))
    verdict = "PASS" if passed == len(checks) else "FAIL"
    print("CAM_LINK self-test %d/%d %s" % (passed, len(checks), verdict), flush=True)
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
