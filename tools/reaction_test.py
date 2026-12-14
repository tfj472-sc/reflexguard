#!/usr/bin/env python3
"""Reaction test: one range sample inside the stop zone per trial, judged in rg_guardd control
cycles (build VM -> QNX target; docs/rg-gate.md section 11, with sections 5-7 and 9).

What it shows. rg_guardd (--gate, --no-sim-range: demo sensor mode on :47802) holds a moving
0.3 m/s command and rg_gate passes it (LIVE PASS). One range sample inside the stop zone reaches
the guard's sensor thread. The first control cycle whose sensor copy includes it must zero the
command with ZONE_ZERO (the control loop's fresh-range re-check), rg_gate publishes that zero at
once, and the output stays zero while that range is the guard's newest. The reaction is counted
by our own programs, in guard control cycles: the RGM1 field range_age_cycles is the number of
guard release indices from the sample's arrival at the sensor thread to the cycle that produced
the frame (0 = the same cycle, 1 = the next). "Person steps in" is stamped only by the guard's
release index on the QNX clock; no Linux and QNX times are ever compared.

Setup. Three tools/gate_drive.py roles run as threads of this process: Proposer (unsigned
0.3 m/s at 20 Hz to QNX_IP:47800, decisions on :47801), RangeSender (3.0 m at 50 Hz to
QNX_IP:47802) and Monitor (RGM1 on :47804 from QNX_IP only, with the plant rule of docs/rg-gate.md section 6).
Their records go to JSONL files in the run directory, all stamped with this host's
time.monotonic(): one timeline for everything the VM sends and receives. llama-server should be
stopped: it is checked (pgrep) at the start, after the warm-up and after the trials, and if any
check finds it running (or cannot tell) the output says NOT TIMING-CLEAN (and --deploy refuses
to start while it runs without --allow-load, as tools/gate_test.sh does).

Trial i (i = 0 .. N-1; N = --trials, default 60, 50..150):
  1. wait a random 0.5-1.5 s; then wait for the next proposal and send the sample a random
     20-60 % of the proposal period after it (10-30 ms at 20 Hz): the guard's next decision,
     which would see the new range and STOP, then comes after the first control cycle that
     sees the sample, and the sample's phase against the 10 ms control cycle stays random;
  2. stop the 3.0 m feed and send ONE sample of 0.400 + 0.001*i m (unique per trial as a
     binary32, inside the spec's stop zone: checked at start);
  3. silence for 100 ms (the sample stays valid, being younger than 200 ms);
  4. the same value at 50 Hz for 200 ms;
  5. back to 3.0 m at 50 Hz.

Judged per trial from the recorded RGM1 stream (the monitor's dg records, in arrival order):
  pre          the last datagram that arrived before the sample was sent: the precondition is a
               LIVE PASS with a non-zero component that is younger than the plant timeout;
  in-zone      the datagrams whose range_m (the stored frame's range) is the trial's value; the
               window runs from the first to the last of them, whatever lies between;
  first zero   the first in-zone datagram that is zero: its range_age_cycles is the trial's
               reaction in cycles; its ticks_since_frame and pub_kind say how rg_gate published it.
  A trial is invalid (not judged; reasons listed) if:
    pre, pre_stale  the precondition did not hold;
    misses          guard_misses changed from the precondition datagram to the window's end;
    pub_gap         a pub_seq gap or a boot_epoch change within +-2 datagrams of the first zero
                    datagram (or, with no in-zone datagram, anywhere in the trial's datagrams);
    single_lost     the first in-zone datagram arrived only after the 50 Hz stream had begun, so
                    the single sample was not what was measured;
    decision_first  the first in-zone datagram is a HOLD_FAILED zero whose decision (the
                    proposer's RGD1 with that dec_seq) was made with the trial's own sample: the
                    decision path zeroed the command before the re-check had a moving command
                    to act on (step 1's phase makes this rare);
    no_stream       no datagram after the sample; order: an in-zone datagram before the sample.
  A valid trial is ok when its first zero datagram carries ZONE_ZERO and every datagram of the
  window is zero. Otherwise it fails: not_zone_zero, nonzero_in_zone, no_zero, or no_zone_frame
  (no datagram ever carried the trial's range although the stream was intact). A non-zero LIVE
  PASS datagram whose range is the trial's in-zone value fails the run whatever the trial's
  validity: no condition excuses it.

PASS: all N trials ran, V >= 50 of them are valid, and no trial failed (so every valid trial
reached zero with ZONE_ZERO on its first zero datagram and stayed zero through its window).
M = the largest reaction (cycles) over the valid trials is reported, with a WARN line if M > 1;
there is no a-priori claim.

Cross-check (reported, with a WARN line if it differs; not part of PASS): the trials whose first
zero datagram is ZONE_ZERO right after a moving PASS, by range_age, against rg_gate's own
counters over the trials: its "GATE EV REACT range_age=N" lines and the react_hist delta of its
"GATE STATS" lines (react_max is shown too; it counts from the gate's start). Deploy mode reads
the gate log on the target; attach mode needs --gate-log or --gate-log-cmd.

Output (stdout, after the run, below the header described under Files; a results file holds
exactly this text):
  TRIAL i=I range=0.4xx verdict=ok|fail|invalid valid=1|0 why=R,.. cycles=C pub_ticks=T
        pub_kind=K flags=F out=O state=S frame_cycle=N rel=N dec_seq=N in_zone=N zero_held=1|0
        pre=STATE/OUT/VX misses=N react=1|0          ("-": none)
  SUMMARY ..., XCHECK ..., WARN ... (if any), guard: / gate: / vm: context lines, SETUP FAIL ...
  or ABORTED ... (if so), and always last:
  REACTION n=N valid=V zone_zero=Z cycles_max=M hist={0:a,1:b,...} pub_ticks_max=T | RESULT PASS|FAIL
  (results_index headline ^REACTION n=\\d+ valid=\\d+). Progress goes to stderr during the run.

The target lock. Every live run holds ~/qnx_target.lock (flock) from before it binds a port
until it exits: taken here (waiting --lock-wait s, else exit 3), or the caller's. The caller's
lock counts when this process inherited a descriptor of the lock file whose open file holds it
(the `exec 9>>~/qnx_target.lock; flock -w ... 9` of tools/gate_test.sh and tools/resmgr_smoke.sh,
or flock(1) running this script): nothing is then taken or released here. --lock-held says the
caller holds it in another way (it is checked: a free lock is taken here).

Modes:
  attach     (the default; --attach) the guard and the gate already run with the flags of
             --deploy below (tools/gate_test.sh --all starts them and runs this script with
             --qnx-ip only; or by hand). This process binds UDP 47801 and 47804 here, so the
             caller's own gate_drive.py proposer and monitor must be stopped first. Its output
             goes to stdout only (the caller writes the results file), unless --results or --out.
             For the cross-check name the gate log (--gate-log PATH on the target, or
             --gate-log-cmd CMD run here); for its STATS the guard log (--guard-log /
             --guard-log-cmd); --gate-bin/--guard-bin are hashed for the header.
  --deploy   one self-contained target session in the discipline of tools/gate_test.sh, which always
             writes the results file: refuse to start while any rg_guardd*/rg_gate* runs on
             the target (and never touch it), find the plant address ($SSH_CLIENT in a target
             shell, else virbr0 on this VM, or --plant-ip), copy --gate-bin/--guard-bin to
             /tmp/rg_gate_SFX and /tmp/rg_guardd_SFX, start both as root, detached, with
             --seconds bounds:
               rg_gate_SFX --dev /dev/rg_motor_SFX --period-us 10000 --lease-periods 2
                 --unlatch-decisions 2 --writer-uid 1001 --reader-gid 1005 --plant PLANT:47804
                 --cpu 2 --run-as 1004:1004 --seconds S
               rg_guardd_SFX --period-us 10000 --run-as 1001:1001 --no-sim-range
                 --gate /dev/rg_motor_SFX --gate-cpu 3 --seconds S
             run the trials, stop both by their unique names (slay -f -Q, then SIGKILL after
             15 s; never pkill, never a generic name), copy their logs back and delete the
             binaries. Every ssh runs under timeout 60 and every scp under timeout 120.
  --judge DIR  judge a recorded run directory again (no network); --out also writes a file.

Usage (on the build VM, from the repo root of the tree under test; QNX_IP or --qnx-ip, default
192.168.122.146):
  python3 tools/reaction_test.py --deploy
  python3 tools/reaction_test.py --qnx-ip 192.168.122.146          (attach, e.g. gate_test.sh)
  python3 tools/reaction_test.py --results --gate-log /tmp/rg_gate_X.log
          --guard-log /tmp/rg_guardd_X.log                         (attach, by hand)
  python3 tools/reaction_test.py --judge build/reaction_rx1206101500_4242

Files. The run directory (--run-dir, default build/reaction_SFX; created, never reused): run.json
(configuration, header, outcome), trials.jsonl (one "trial" record per trial: i, value,
value_f32, value_bits, t_wait, wait_s, phase_ms, prop_seq, prop_t, t_pre, pre_live, t_sample,
t_stream, t_back; times are this host's time.monotonic()), prop.jsonl, rng.jsonl and mon.jsonl
(the gate_drive records), gate.log, gate_before.log, guard.log, guard_before.log (when read).
The output starts with a header (every line "# "): the label, TIMING-CLEAN or NOT
TIMING-CLEAN (with every llama-server check that did not find it stopped), UTC times, the
commit, sha256 of both binaries and the scripts, every command, the VM load before and after.
The results file (--deploy, --results or --out FILE; default
results/reaction_<commit>_qnx_target_<UTC date>.txt, then _r2, _r3, ...: never overwritten)
holds exactly that output. Commit it whatever the result: a run that is not timing-clean is
labelled, never replaced.

Exit codes: 0 PASS; 1 FAIL (also a failed deploy or start, a setup failure on the target and an
aborted run, which are still judged and reported); 2 bad arguments or a local preflight
failure before anything ran on the target (UDP 47801 or 47804 busy here, a binary missing,
--deploy while llama-server runs without --allow-load; no output file); 3 the target lock
stayed busy.

Our own counters only; label: QNX 8.0 QSTI in QEMU, nested virtualisation, not WCET. No QNX
timing claim and no OS comparison. Stdlib plus tools/gate_drive.py and bridge/rg_bridge.py.
"""
import argparse
import bisect
import collections
import dataclasses
import errno
import fcntl
import hashlib
import json
import math
import os
import random
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for _p in (HERE, os.path.join(ROOT, "bridge")):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import gate_drive as gd  # noqa: E402
import rg_bridge as rg  # noqa: E402

SCHEMA = 1
LABEL = "QNX 8.0 QSTI in QEMU, nested virtualisation, not WCET"
DEFAULT_QNX_IP = "192.168.122.146"
QNX_ACCOUNT = "qnxuser"              # the QSTI's documented test account (tools/regress_target.sh)
TRIALS_DEFAULT, TRIALS_MIN, TRIALS_MAX = 60, 50, 150
MIN_VALID = 50
# The target processes, exactly as tools/gate_test.sh (T2) and qnx/config/slm-gate.xml start them.
PERIOD_US = 10000
LEASE_PERIODS = 2
UNLATCH_K = 2
GUARD_RUN_AS = "1001:1001"           # the gate's --writer-uid is this uid
GATE_RUN_AS = "1004:1004"
READER_GID = 1005
GATE_CPU = 2
GUARD_GATE_CPU = 3
SSH_TIMEOUT_S = 60
SCP_TIMEOUT_S = 120
LOCK_WAIT_S = 600
DEV_WAIT_S = 20
GATE_UP_WAIT_S = 10
STOP_WAIT_S = 15
FREE_WAIT_S = 60
TAIL_S = 0.1                         # judge: datagrams this long after the 3.0 m feed resumed
                                     # still belong to a trial without in-zone datagrams
TOKEN_RE = re.compile(r"^[A-Za-z0-9_]+$")
TARGET_PATH_RE = re.compile(r"^/[A-Za-z0-9_.-]+(/[A-Za-z0-9_.-]+)*$")
PASSWORD_RE = re.compile(r"^[A-Za-z0-9_.-]+$")
SSH_OPTS = ("-o", "StrictHostKeyChecking=no", "-o", "UserKnownHostsFile=/dev/null",
            "-o", "LogLevel=ERROR", "-o", "ConnectTimeout=10")
ZONE_ZERO, HOLD_FAILED = rg.GATE_F_ZONE_ZERO, rg.GATE_F_HOLD_FAILED
REACT_EVENT_RE = re.compile(r"^GATE EV REACT range_age=(\d+)(?:\s|$)")
REACT_BINS = ("0", "1", "2", "3", "4", "5", "6", "7+")   # GATE STATS react_hist (RG_GATE_REACT_BINS)
GUARD_FIELDS = ("proposals", "cycles", "misses", "ctl_prio_bad", "ctl_overruns", "ctl_range_caps",
                "ctl_sensor_zeroed", "gate_posts", "gate_writes", "gate_refused", "gate_foreign",
                "gate_errors", "gate_busy", "gate_pin_rc", "gate_prio_rc")
INVALID_ORDER = ("pre", "pre_stale", "order", "no_stream", "single_lost", "misses", "pub_gap",
                 "decision_first")
FAIL_ORDER = ("nonzero_in_zone", "no_zero", "not_zone_zero", "no_zone_frame")


class SetupError(Exception):
    """The run could not be set up on the target (a FAIL once the target was touched)."""


class Aborted(Exception):
    """A signal, or a driver thread that stopped, ended the run early (a FAIL)."""


class LockBusy(Exception):
    pass


class AbortFlag:
    """A stop request that a signal handler may set (plain attributes, no lock)."""

    def __init__(self):
        self.signum = None

    def is_set(self):
        return self.signum is not None

    def set(self, signum=0):
        if self.signum is None:
            self.signum = signum


# ------------------------------------------------------------------------------ helpers
def utc(t=None):
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(time.time() if t is None else t))


def token(text, what):
    if not isinstance(text, str) or not TOKEN_RE.match(text):
        raise ValueError("%s must match [A-Za-z0-9_]+, got %r" % (what, text))
    return text


def ipv4(text, what="address"):
    try:
        return gd.ipv4(text)
    except ValueError:
        raise ValueError("%s: not a literal IPv4 address: %r" % (what, text)) from None


def target_path(text, what):
    if not isinstance(text, str) or not TARGET_PATH_RE.match(text) or "/../" in text + "/":
        raise ValueError("%s must be an absolute path of [A-Za-z0-9_.-] parts, got %r" % (what, text))
    return text


def sha256_file(path):
    try:
        h = hashlib.sha256()
        with open(path, "rb") as fh:
            for chunk in iter(lambda: fh.read(1 << 20), b""):
                h.update(chunk)
        return h.hexdigest()
    except OSError:
        return None


def show_path(path):
    """A path relative to the repo root when it lies inside it (for the results header)."""
    ap = os.path.abspath(path)
    return os.path.relpath(ap, ROOT) if ap.startswith(ROOT + os.sep) else ap


def one_line(text, limit=300):
    s = " ".join(str(text).split())
    return s if len(s) <= limit else s[:limit - 3] + "..."


def dash(v):
    return "-" if v is None else v


def num3(v):
    if isinstance(v, bool) or v is None:
        return dash(v)
    if isinstance(v, (int, float)):
        return "%.3f" % v
    return str(v)


def run_local(argv, timeout, env=None):
    """Run a command here: (rc, stdout, stderr). A string runs in the shell. rc 124 on a
    timeout, 127 if it cannot start."""
    e = dict(os.environ)
    e.update(env or {})
    try:
        p = subprocess.run(argv, capture_output=True, text=True, timeout=timeout, env=e,
                           stdin=subprocess.DEVNULL, shell=isinstance(argv, str))
        return p.returncode, p.stdout or "", p.stderr or ""
    except subprocess.TimeoutExpired:
        return 124, "", "timed out after %s s" % timeout
    except OSError as ex:
        return 127, "", str(ex)


def commit_info():
    """(commit, where it came from): ./COMMIT of a git-archive tree, else git HEAD."""
    path = os.path.join(ROOT, "COMMIT")
    try:
        with open(path) as fh:
            c = fh.readline().strip()
        if c:
            return c, "./COMMIT (git archive tree)"
    except OSError:
        pass
    rc, out, _ = run_local(["git", "-C", ROOT, "rev-parse", "--short", "HEAD"], 10)
    if rc == 0 and out.strip():
        rc2, st, _ = run_local(["git", "-C", ROOT, "status", "--porcelain",
                                "--untracked-files=no"], 10)
        n = len([ln for ln in st.splitlines() if ln.strip()]) if rc2 == 0 else None
        where = ("git HEAD, tracked files unchanged" if n == 0 else
                 "git HEAD; %d tracked path(s) differ from it" % n if n else "git HEAD")
        return out.strip(), where
    return "unknown", "no ./COMMIT and no git"


def pass_nonzero_frame(m):
    return (m.state == rg.GATE_LIVE and m.out_reason == rg.OUT_PASS
            and (m.vx != 0.0 or m.vy != 0.0 or m.wz != 0.0))


# ------------------------------------------------------------------------------ protocol
@dataclasses.dataclass
class Protocol:
    """The trial protocol (the defaults; see the module docstring); tests may shorten the waits."""
    trials: int = TRIALS_DEFAULT
    min_valid: int = MIN_VALID
    seed: int = 0
    wait_s: tuple = (0.5, 1.5)        # random wait before each trial
    phase: tuple = (0.2, 0.6)         # the sample, after a proposal, in proposal periods
    silence_s: float = 0.100          # after the single sample
    stream_s: float = 0.200           # the same value at range_hz
    base_range_m: float = 3.0
    zone_base_m: float = 0.400
    zone_step_m: float = 0.001
    prop_vx: float = 0.3
    prop_hz: float = 20.0
    range_hz: float = 50.0
    warmup_s: float = 30.0            # a moving LIVE PASS must come within this
    settle_s: float = 1.0             # ... and stay this long before the first trial
    tail_s: float = 1.2               # after the last trial (gate event ring, GATE STATS)

    @property
    def prop_period_s(self):
        return 1.0 / self.prop_hz

    def value(self, i):
        """Trial i's range in m (3 decimals; the wire carries rg.f32 of it)."""
        return round(self.zone_base_m + self.zone_step_m * i, 6)

    def bound_s(self):
        """An upper bound of the drivers' run time (their --seconds backstop)."""
        per = self.wait_s[1] + 4 * self.prop_period_s + self.silence_s + self.stream_s + 0.2
        return self.warmup_s + self.settle_s + self.trials * per + self.tail_s + 30.0

    def check(self, spec=None):
        """ValueError unless the protocol is usable with the spec: every trial value a distinct
        binary32 inside the stop zone (zone speed 0), the base range a moving zone."""
        if not 1 <= self.trials <= TRIALS_MAX:
            raise ValueError("trials must be 1..%d" % TRIALS_MAX)
        if not 1 <= self.min_valid <= self.trials:
            raise ValueError("min_valid must be 1..trials")
        lo, hi = self.wait_s
        if not 0.0 <= lo <= hi:
            raise ValueError("bad wait_s %r" % (self.wait_s,))
        if not 0.0 <= self.phase[0] <= self.phase[1] < 1.0:
            raise ValueError("bad phase %r" % (self.phase,))
        prm = rg.Params(spec or rg.default_spec())
        vals = [rg.f32(self.value(i)) for i in range(self.trials)]
        if len(set(vals)) != len(vals):
            raise ValueError("the trial values are not distinct as binary32")
        bad = [v for v in vals if not (v >= 0.0 and prm.zone_limit(v) <= 0.0)]
        if bad:
            raise ValueError("trial values outside the spec's stop zone: %s" % bad[:3])
        if prm.zone_limit(rg.f32(self.base_range_m)) <= 0.0:
            raise ValueError("the base range %.3f m is inside the stop zone" % self.base_range_m)

    def describe(self):
        n = self.trials
        return ("%d trials; trial i: wait U(%.2f, %.2f) s, then the sample %d-%d %% of a proposal "
                "period after a proposal; ONE sample of %.3f + %.3f*i m (%.3f..%.3f m); %d ms "
                "silence; the same value at %g Hz for %d ms; then %.1f m; seed %d"
                % (n, self.wait_s[0], self.wait_s[1], round(self.phase[0] * 100),
                   round(self.phase[1] * 100), self.zone_base_m, self.zone_step_m,
                   self.value(0), self.value(n - 1), round(self.silence_s * 1000), self.range_hz,
                   round(self.stream_s * 1000), self.base_range_m, self.seed))


@dataclasses.dataclass
class Ports:
    """UDP ports: target side (prop, sensor) and this VM's (decision, motor; 0 = any)."""
    prop: int = gd.PORT_PROPOSAL
    sensor: int = gd.PORT_SENSOR
    decision: int = gd.PORT_DECISION
    motor: int = gd.PORT_MOTOR

    @classmethod
    def parse(cls, text):
        parts = str(text).split(",")
        if len(parts) != 4:
            raise ValueError("--ports wants PROP,SENSOR,DECISION,MOTOR")
        try:
            v = [int(x) for x in parts]
        except ValueError:
            raise ValueError("--ports wants four integers") from None
        if not (all(1 <= x <= 65535 for x in v[:2]) and all(0 <= x <= 65535 for x in v[2:])):
            raise ValueError("--ports: PROP and SENSOR 1..65535, DECISION and MOTOR 0..65535")
        return cls(*v)


# ------------------------------------------------------------------------------ judging
def read_records(path, rtype=None):
    """The records of a JSONL file (None if it does not exist). A last line without its newline
    (a writer that was killed) is left out."""
    try:
        fh = open(path, encoding="utf-8")
    except FileNotFoundError:
        return None
    out = []
    with fh:
        for line in fh:
            if not line.endswith("\n"):
                break
            if line.strip():
                rec = json.loads(line)
                if rtype is None or rec.get("type") == rtype:
                    out.append(rec)
    return out


def _pnz(dg):
    return bool(dg.get("pass_nonzero"))


def _consecutive(dgs, lo, hi):
    """dgs[lo..hi] exist and form one unbroken run: same boot_epoch, pub_seq +1 each."""
    if lo < 0 or hi >= len(dgs) or lo > hi:
        return False
    for j in range(lo, hi):
        a, b = dgs[j], dgs[j + 1]
        if a["boot_epoch"] != b["boot_epoch"] or b["pub_seq"] != (a["pub_seq"] + 1) & 0xFFFFFFFF:
            return False
    return True


def _misses_changed(dgs, lo, hi):
    return len({dgs[k]["guard_misses"] for k in range(max(lo, 0), hi + 1)}) > 1


class Stream:
    """The adopted RGM1 datagrams (dg records) indexed for the judge."""

    def __init__(self, dgs):
        self.dgs = sorted(dgs or [], key=lambda d: d["i"])
        self.ts = [float(d["t"]) for d in self.dgs]
        if any(b < a for a, b in zip(self.ts, self.ts[1:])):
            raise ValueError("dg records are not in arrival order")
        self.by_range = collections.defaultdict(list)
        for k, d in enumerate(self.dgs):
            r = d.get("range_m")
            if isinstance(r, float) and math.isfinite(r):
                self.by_range[r].append(k)

    def last_before(self, t):
        """Index of the last datagram that arrived at or before t (-1 if none)."""
        return bisect.bisect_right(self.ts, t) - 1


def judge_trial(tr, st, decs, plant_timeout_s):
    """The verdict of one trial record against the stream (see the module doc)."""
    dgs = st.dgs
    vf = float(tr["value_f32"])
    t_sample, t_stream, t_back = float(tr["t_sample"]), float(tr["t_stream"]), float(tr["t_back"])
    inv, fail = [], []
    r = {"i": tr["i"], "value": tr["value"], "value_f32": vf, "cycles": None, "pub_ticks": None,
         "pub_kind": None, "flags": None, "out": None, "state": None, "frame_cycle": None,
         "rel": None, "dec_seq": None, "in_zone": 0, "zero_held": None, "pre": None,
         "misses": None, "react": False, "zone_zero_first": False, "first_zero_i": None}
    p = st.last_before(t_sample)
    pre = dgs[p] if p >= 0 else None
    if pre is not None:
        r["pre"] = "%s/%s/%s" % (pre["state"], pre["out_reason"], num3(pre["vx"]))
        r["misses"] = pre["guard_misses"]
    if pre is None or not _pnz(pre):
        inv.append("pre")
    elif t_sample - float(pre["t"]) > plant_timeout_s:
        inv.append("pre_stale")
    ks = st.by_range.get(vf, [])
    if any(k <= p for k in ks):
        inv.append("order")
    zi = [k for k in ks if k > p]
    lo = max(p, 0)
    if not zi:
        hi = st.last_before(t_back + TAIL_S)
        if hi <= p:
            inv.append("no_stream")
        else:
            if _misses_changed(dgs, lo, hi):
                inv.append("misses")
            if not _consecutive(dgs, lo, hi):
                inv.append("pub_gap")
            fail.append("no_zone_frame")
    else:
        a, b = zi[0], zi[-1]
        r["in_zone"] = len(zi)
        if float(dgs[a]["t"]) >= t_stream:
            inv.append("single_lost")
        nonzero = [k for k in range(a, b + 1) if _pnz(dgs[k])]
        r["zero_held"] = not nonzero
        fz = next((k for k in zi if not _pnz(dgs[k])), None)
        if _misses_changed(dgs, lo, b):
            inv.append("misses")
        c = a if fz is None else fz
        if not _consecutive(dgs, c - 2, c + 2):
            inv.append("pub_gap")
        if nonzero:
            fail.append("nonzero_in_zone")
        if fz is None:
            fail.append("no_zero")
        else:
            z = dgs[fz]
            fl = int(z["frame_flags"])
            age = z["range_age"]
            r.update(cycles=age, pub_ticks=z["ticks_since_frame"], pub_kind=z["pub_kind"],
                     flags=z.get("frame_flag_names") or "-", out=z["out_reason"],
                     state=z["state"], frame_cycle=z["frame_cycle"], dec_seq=z["dec_seq"],
                     misses=z["guard_misses"], first_zero_i=z["i"],
                     rel=None if age == 0xFFFF else z["frame_cycle"] - age)
            r["zone_zero_first"] = bool(fl & ZONE_ZERO)
            r["react"] = bool(fl & ZONE_ZERO) and fz >= 1 and _pnz(dgs[fz - 1])
            if not fl & ZONE_ZERO:
                d = decs.get(z["dec_seq"]) if decs else None
                if (fz == a and fl & HOLD_FAILED and d is not None
                        and d.get("decision") in ("STOP", "REJECT") and d.get("range_m") == vf):
                    inv.append("decision_first")
                else:
                    fail.append("not_zone_zero")
    r["invalid"] = [w for w in INVALID_ORDER if w in inv]
    r["fail"] = [w for w in FAIL_ORDER if w in fail]
    r["valid"] = not r["invalid"]
    if "nonzero_in_zone" in r["fail"]:
        r["verdict"] = "fail"           # never excused, whatever the validity
    elif r["invalid"]:
        r["verdict"] = "invalid"
    else:
        r["verdict"] = "fail" if r["fail"] else "ok"
    return r


def judge_trials(trials, dgs, decs, plant_timeout_s):
    st = Stream(dgs)
    return [judge_trial(tr, st, decs or {}, plant_timeout_s) for tr in trials]


def summarize(results, requested, min_valid, complete):
    valid = [r for r in results if r["valid"]]
    reacted = [r for r in valid if r["cycles"] is not None]
    hist = collections.Counter(int(r["cycles"]) for r in reacted)
    s = {"n": len(results), "requested": requested, "min_valid": min_valid,
         "complete": bool(complete and len(results) == requested), "valid": len(valid),
         "zone_zero": sum(1 for r in valid if r["zone_zero_first"]),
         "ok": sum(1 for r in results if r["verdict"] == "ok"),
         "fail": sum(1 for r in results if r["verdict"] == "fail"),
         "invalid": len(results) - len(valid),
         "invalid_by": collections.Counter(w for r in results for w in r["invalid"]),
         "fail_by": collections.Counter(w for r in results for w in r["fail"]),
         "hist": hist, "cycles_max": max(hist) if hist else None,
         "pub_ticks_max": max((int(r["pub_ticks"]) for r in reacted), default=None),
         "late": sum(1 for r in reacted if r["cycles"] > 1)}
    s["passed"] = s["complete"] and s["valid"] >= min_valid and s["fail"] == 0
    return s


def fmt_hist(counter):
    """{0:a,1:b,...}: dense from 0 to max(M, 1) (sparse if M > 20); {} when empty."""
    if not counter:
        return "{}"
    keys = sorted(counter)
    if keys[-1] <= 20:
        keys = list(range(0, max(keys[-1], 1) + 1))
    return "{" + ",".join("%d:%d" % (k, counter.get(k, 0)) for k in keys) + "}"


def fmt_bins(bins):
    return "{" + ",".join("%s:%d" % (k, bins.get(k, 0)) for k in REACT_BINS) + "}"


def fmt_counts(counter):
    return ",".join("%s:%d" % (k, counter[k]) for k in sorted(counter)) or "-"


def to_bins(counter):
    out = dict.fromkeys(REACT_BINS, 0)
    for age, n in counter.items():
        out["7+" if age >= 7 else str(age)] += n
    return out


def reaction_line(s):
    return ("REACTION n=%d valid=%d zone_zero=%d cycles_max=%s hist=%s pub_ticks_max=%s | RESULT %s"
            % (s["n"], s["valid"], s["zone_zero"], dash(s["cycles_max"]), fmt_hist(s["hist"]),
               dash(s["pub_ticks_max"]), "PASS" if s["passed"] else "FAIL"))


def trial_line(r):
    f = [("i", r["i"]), ("range", "%.3f" % r["value"]), ("verdict", r["verdict"]),
         ("valid", int(r["valid"])), ("why", ",".join(r["invalid"] + r["fail"]) or "-"),
         ("cycles", r["cycles"]), ("pub_ticks", r["pub_ticks"]), ("pub_kind", r["pub_kind"]),
         ("flags", r["flags"]), ("out", r["out"]), ("state", r["state"]),
         ("frame_cycle", r["frame_cycle"]), ("rel", r["rel"]), ("dec_seq", r["dec_seq"]),
         ("in_zone", r["in_zone"]),
         ("zero_held", None if r["zero_held"] is None else int(r["zero_held"])),
         ("pre", r["pre"]), ("misses", r["misses"]), ("react", int(r["react"]))]
    return "TRIAL " + " ".join("%s=%s" % (k, "".join(str(dash(v)).split())) for k, v in f)


# ------------------------------------------------------------------------- logs, cross-check
def gate_new_lines(before, after, fresh_gate=False):
    """The gate log lines written after the `before` snapshot (None if that cannot be told). A
    freshly started gate (deploy mode) with no snapshot gives all of `after`."""
    if after is None:
        return None
    if before is None:
        return after.splitlines() if fresh_gate else None
    cut = before.rfind("\n") + 1      # a partly read last line belongs to the new part
    if not after.startswith(before[:cut]):
        return None
    return after[cut:].splitlines()


def react_events(lines):
    c = collections.Counter()
    for line in lines:
        m = REACT_EVENT_RE.match(line)
        if m:
            c[int(m.group(1))] += 1
    return c


def last_line(text, prefix):
    if not text:
        return None
    found = None
    for line in text.splitlines():
        if line.startswith(prefix):
            found = line
    return found


def gate_react_hist(text):
    """react_hist of the last GATE STATS line, as {bin: n} (None if there is none)."""
    line = last_line(text, "GATE STATS ")
    m = re.search(r"(?:^|\s)react_hist=(\S+)", line or "")
    if not m:
        return None
    out = {}
    for item in m.group(1).split(","):
        k, _, n = item.partition(":")
        if k in REACT_BINS and n.isdigit():
            out[k] = int(n)
    return out if len(out) == len(REACT_BINS) else None


def guard_stats(text):
    """Fields of the last guard STATS line (first match per name, as range_recheck_test.py)."""
    line = last_line(text, "STATS ")
    if line is None:
        return None, None
    out = {}
    for f in GUARD_FIELDS:
        m = re.search(r"(?:^|[ |])" + re.escape(f) + r"=(-?\d+)", line)
        out[f] = int(m.group(1)) if m else None
    return line, out


def gate_react_max(text):
    """react_max of the last GATE STATS line (cumulative over the gate's life), or None."""
    m = re.search(r"(?:^|\s)react_max=(\d+)(?:\s|$)", last_line(text, "GATE STATS ") or "")
    return int(m.group(1)) if m else None


def xcheck(results, gate_before, gate_after, fresh_gate=False):
    trials = collections.Counter(int(r["cycles"]) for r in results if r["react"])
    x = {"trials": trials, "events": None, "stats": None, "status": "n/a",
         "react_max": gate_react_max(gate_after)}
    lines = gate_new_lines(gate_before, gate_after, fresh_gate)
    if lines is not None:
        x["events"] = react_events(lines)
    sb, sa = gate_react_hist(gate_before), gate_react_hist(gate_after)
    if sa is not None and (sb is not None or fresh_gate):
        sb = sb or dict.fromkeys(REACT_BINS, 0)
        x["stats"] = {k: sa[k] - sb[k] for k in REACT_BINS}
    checks = []
    if x["events"] is not None:
        checks.append(x["events"] == trials)
    if x["stats"] is not None:
        checks.append(x["stats"] == to_bins(trials))
    if checks:
        x["status"] = "match" if all(checks) else "differs"
    return x


def xcheck_line(x):
    return ("XCHECK gate REACT events %s | GATE STATS react_hist delta %s (react_max %s, since the "
            "gate started) | trials (first zero ZONE_ZERO after a moving PASS) %s -> %s"
            % ("n/a" if x["events"] is None else fmt_hist(x["events"]),
               "n/a" if x["stats"] is None else fmt_bins(x["stats"]),
               "n/a" if x.get("react_max") is None else x["react_max"], fmt_hist(x["trials"]),
               x["status"]))


def report_lines(results, s, x, meta, logs):
    out = [trial_line(r) for r in results]
    out.append("SUMMARY trials=%d/%d valid=%d ok=%d fail=%d invalid=%d invalid_by=%s fail_by=%s "
               "zone_zero=%d min_valid=%d complete=%d"
               % (s["n"], s["requested"], s["valid"], s["ok"], s["fail"], s["invalid"],
                  fmt_counts(s["invalid_by"]), fmt_counts(s["fail_by"]), s["zone_zero"],
                  s["min_valid"], int(s["complete"])))
    out.append(xcheck_line(x))
    if s["cycles_max"] is not None and s["cycles_max"] > 1:
        out.append("WARN cycles_max=%d > 1: %d valid trial(s) reached zero later than the next "
                   "control cycle (reported; no a-priori claim)" % (s["cycles_max"], s["late"]))
    if x["status"] == "differs":
        out.append("WARN XCHECK differs: the RGM1 stream and rg_gate's own react counters disagree "
                   "(a lost or coalesced datagram, or a counting fault: see the TRIAL lines)")
    if s["fail_by"].get("nonzero_in_zone"):
        out.append("WARN nonzero_in_zone: a LIVE PASS datagram with a non-zero component carried "
                   "an in-zone range in %d trial(s)" % s["fail_by"]["nonzero_in_zone"])
    gline, gst = guard_stats(logs.get("guard"))
    _, gst0 = guard_stats(logs.get("guard_before"))
    if gline is None:
        out.append("guard: no STATS line (no guard log)")
    else:
        if gst0 is not None:
            out.append("guard: delta between the STATS line before the first trial and the last: "
                       + " ".join("%s=%s" % (f, "-" if gst[f] is None or gst0[f] is None
                                             else gst[f] - gst0[f])
                                  for f in ("cycles", "misses", "ctl_overruns", "ctl_prio_bad",
                                            "ctl_range_caps", "gate_refused", "gate_foreign",
                                            "gate_errors", "gate_busy")))
        out.append("guard: " + gline)
    glog = logs.get("gate")
    if not glog:
        out.append("gate: no log")
    else:
        for prefix in ("GATE start ", "GATE up "):
            line = next((ln for ln in glog.splitlines() if ln.startswith(prefix)), None)
            if line:
                out.append("gate: " + line)
        for prefix in ("GATE STATS ", "GATE exit "):
            line = last_line(glog, prefix)
            if line:
                out.append("gate: " + line)
    for line in meta.get("driver_lines") or ():
        out.append("vm: " + line)
    if meta.get("setup_error"):
        out.append("SETUP FAIL " + one_line(meta["setup_error"]))
    if meta.get("aborted"):
        out.append("ABORTED " + one_line(meta["aborted"]))
    if not s["complete"]:
        out.append("INCOMPLETE %d of %d trials ran: the result is FAIL" % (s["n"], s["requested"]))
    out.append(reaction_line(s))
    return out


def evaluate(meta, trials, dgs, decs, logs):
    """(report lines, summary) of a recorded run."""
    proto = meta.get("protocol") or {}
    requested = int(proto.get("trials", len(trials)))
    min_valid = int(proto.get("min_valid", MIN_VALID))
    plant_timeout_s = float(meta.get("plant_timeout_ms") or 50.0) / 1000.0
    complete = (not meta.get("setup_error") and not meta.get("aborted")
                and len(trials) == requested)
    results = judge_trials(trials, dgs, decs, plant_timeout_s)
    s = summarize(results, requested, min_valid, complete)
    x = xcheck(results, logs.get("gate_before"), logs.get("gate"), bool(meta.get("fresh_gate")))
    return report_lines(results, s, x, meta, logs), s


def _read_text(path):
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            return fh.read()
    except OSError:
        return None


def load_run(run_dir):
    """(meta, trials, dgs, decs, logs) of a run directory; ValueError if it has no records."""
    meta = {}
    try:
        with open(os.path.join(run_dir, "run.json"), encoding="utf-8") as fh:
            meta = json.load(fh)
    except FileNotFoundError:
        pass
    trials = read_records(os.path.join(run_dir, "trials.jsonl"), "trial")
    dgs = read_records(os.path.join(run_dir, "mon.jsonl"), "dg")
    if trials is None or dgs is None:
        raise ValueError("%s has no trials.jsonl or mon.jsonl" % run_dir)
    decs = {}
    for d in read_records(os.path.join(run_dir, "prop.jsonl"), "dec") or ():
        if d.get("ours") and not d.get("dup") and d["seq"] not in decs:
            decs[d["seq"]] = d
    logs = {k: _read_text(os.path.join(run_dir, k + ".log"))
            for k in ("gate", "gate_before", "guard", "guard_before")}
    return meta, trials, dgs, decs, logs


def judge_dir(run_dir):
    """(header lines, report lines, summary) of a recorded run."""
    meta, trials, dgs, decs, logs = load_run(run_dir)
    lines, s = evaluate(meta, trials, dgs, decs, logs)
    return list(meta.get("header") or []), lines, s


# ------------------------------------------------------------------------------ results file
def candidate_paths(path):
    base, ext = os.path.splitext(path)
    yield path
    for k in range(2, 100):
        yield "%s_r%d%s" % (base, k, ext)


def default_results_path(results_dir, commit, date):
    c = re.sub(r"[^A-Za-z0-9]", "", commit or "") or "unknown"
    return os.path.join(results_dir, "reaction_%s_qnx_target_%s.txt" % (c, date))


def write_new_file(path, text):
    """Create path (or path_r2, _r3, ...): never overwrite. Returns the path written."""
    d = os.path.dirname(os.path.abspath(path))
    os.makedirs(d, exist_ok=True)
    for p in candidate_paths(path):
        try:
            with open(p, "x", encoding="utf-8") as fh:
                fh.write(text)
            return p
        except FileExistsError:
            continue
    raise OSError(errno.EEXIST, "no free name for %s" % path)


# ------------------------------------------------------------------------------ the VM
class VmInfo:
    """What this VM says about itself: load, llama-server, its virbr0 address."""

    def __init__(self, runner=run_local):
        self.run = runner

    def uptime(self):
        rc, out, _ = self.run(["uptime"], 10)
        return one_line(out) if rc == 0 and out.strip() else "(uptime unavailable)"

    def top(self):
        rc, out, _ = self.run(["ps", "-eo", "pcpu,comm", "--sort=-pcpu"], 10)
        rows = [one_line(ln) for ln in out.splitlines() if ln.strip()][:4] if rc == 0 else []
        return " | ".join(rows) if rows else "(ps unavailable)"

    def llama(self):
        """('running', pids) | ('stopped', '') | ('unknown', why)."""
        rc, out, _ = self.run(["pgrep", "-x", "llama-server"], 10)
        if rc == 0:
            return "running", "pid " + ",".join(out.split())
        if rc == 1:
            return "stopped", ""
        return "unknown", "pgrep rc=%d" % rc

    def virbr0_ip(self):
        rc, out, _ = self.run(["ip", "-4", "-o", "addr", "show", "virbr0"], 10)
        m = re.search(r"\binet (\d+\.\d+\.\d+\.\d+)/", out) if rc == 0 else None
        return m.group(1) if m else None


def fd_identities(fds=None):
    """{fd: (st_dev, st_ino)} of the open descriptors above 2 (or of `fds`)."""
    if fds is None:
        fds = range(3, 1024)
        for d in ("/proc/self/fd", "/dev/fd"):
            try:
                fds = [int(x) for x in os.listdir(d) if x.isdigit()]
                break
            except OSError:
                continue
    out = {}
    for fd in fds:
        if fd > 2:
            try:
                s = os.fstat(fd)        # a descriptor closed since the listing is left out
            except OSError:
                continue
            out[fd] = (s.st_dev, s.st_ino)
    return out


# What was open when this module was loaded: the descriptors this process inherited. Kept by
# identity, so a number reused later for another file never counts.
INHERITED_FDS = fd_identities()


class TargetLock:
    """~/qnx_target.lock (flock), held for the whole session. The caller's lock counts too:
    when this process inherited a descriptor of the lock file whose open file holds the lock
    (a caller's `exec 9>>~/qnx_target.lock; flock 9`, or flock(1) running us), the session is
    the caller's and nothing is taken or released here. --lock-held says the caller holds it in
    another way; it is checked: if the lock is free after all, this process takes it."""

    def __init__(self, path, wait_s=LOCK_WAIT_S, held_by_caller=False, poll_s=0.5,
                 inherited_fds=None):
        self.shown = path                   # as given ("~/..."): no home directory in a results file
        self.path = os.path.expanduser(path)
        self.wait_s = float(wait_s)
        self.held_by_caller = held_by_caller
        self.poll_s = poll_s
        self.inherited = (INHERITED_FDS if inherited_fds is None
                          else fd_identities(inherited_fds))
        self.fd = None

    def _inherited_holder(self):
        """An inherited descriptor of the lock file whose open file holds the lock, or None.
        (flock on it succeeds at once if that open file holds the lock; it is never unlocked
        here, since the caller shares it.)"""
        try:
            st = os.stat(self.path)
        except OSError:
            return None
        for fd, ident in sorted(self.inherited.items()):
            if ident != (st.st_dev, st.st_ino):
                continue
            try:
                s = os.fstat(fd)
            except OSError:
                continue
            if (s.st_dev, s.st_ino) != ident:
                continue
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return fd
            except OSError as e:
                if e.errno not in (errno.EWOULDBLOCK, errno.EAGAIN, errno.EACCES):
                    raise
        return None

    def acquire(self, say=lambda s: None):
        inherited = self._inherited_holder()
        if inherited is not None:
            return ("%s held by the caller (this process inherited its descriptor %d)"
                    % (self.shown, inherited))
        fd = os.open(self.path, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o644)
        t0 = time.monotonic()
        told = False
        while True:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self.fd = fd
                if self.held_by_caller:
                    return ("%s: --lock-held was given, but the lock was free: this process took it "
                            "at %s" % (self.shown, utc()))
                return ("%s held by this process from %s (waited %.1f s)"
                        % (self.shown, utc(), time.monotonic() - t0))
            except OSError as e:
                if e.errno not in (errno.EWOULDBLOCK, errno.EAGAIN, errno.EACCES):
                    os.close(fd)
                    raise
            if self.held_by_caller:
                os.close(fd)
                return "%s held by the caller (--lock-held; not free when checked)" % self.shown
            if time.monotonic() - t0 >= self.wait_s:
                os.close(fd)
                raise LockBusy("target lock %s busy for %.0f s, giving up"
                               % (self.shown, self.wait_s))
            if not told:
                say("waiting for the target lock %s (at most %.0f s)" % (self.shown, self.wait_s))
                told = True
            time.sleep(self.poll_s)

    def release(self):
        if self.fd is not None:
            try:
                fcntl.flock(self.fd, fcntl.LOCK_UN)
            finally:
                os.close(self.fd)
                self.fd = None


# ------------------------------------------------------------------------------ the target
class Target:
    """ssh/scp to the QNX target as the QSTI test account, every call time-boxed with timeout(1)
    (60 s ssh, 120 s scp). The password goes to sshpass through SSHPASS, not the command line.
    `log` keeps every call, password-free, for the results header."""

    def __init__(self, ip, user=None, password=None, runner=run_local):
        self.ip = ipv4(ip, "--qnx-ip")
        self.user = token(user or os.environ.get("QNX_USER", QNX_ACCOUNT), "QNX_USER")
        pw = password if password is not None else os.environ.get("QNX_PASS", QNX_ACCOUNT)
        if not PASSWORD_RE.match(pw):
            raise ValueError("QNX_PASS must match [A-Za-z0-9_.-]+")
        self._pw = pw
        self.runner = runner
        self.log = []

    def _ssh_argv(self, timeout, cmd):
        return (["timeout", str(int(timeout)), "sshpass", "-e", "ssh"] + list(SSH_OPTS)
                + ["%s@%s" % (self.user, self.ip), cmd])

    def ssh(self, cmd, timeout=SSH_TIMEOUT_S):
        self.log.append(("ssh", cmd))
        return self.runner(self._ssh_argv(timeout, cmd), timeout + 15, env={"SSHPASS": self._pw})

    def sudo(self, cmd, timeout=SSH_TIMEOUT_S):
        """A root command (the QSTI test account's sudo); cmd must not contain a single quote."""
        if "'" in cmd:
            raise ValueError("a root command must not contain a single quote: %r" % cmd)
        self.log.append(("sudo", cmd))
        wrapped = "echo %s | sudo -S -p '' sh -c '%s'" % (self._pw, cmd)
        return self.runner(self._ssh_argv(timeout, wrapped), timeout + 15,
                           env={"SSHPASS": self._pw})

    def scp(self, src, dst, timeout=SCP_TIMEOUT_S):
        self.log.append(("scp", "%s -> %s" % (show_path(src), dst)))
        argv = (["timeout", str(int(timeout)), "sshpass", "-e", "scp"] + list(SSH_OPTS)
                + [src, "%s@%s:%s" % (self.user, self.ip, dst)])
        return self.runner(argv, timeout + 15, env={"SSHPASS": self._pw})

    def cat(self, path):
        rc, out, _ = self.ssh("cat " + target_path(path, "log path"))
        return out if rc == 0 else None


def pidin_names(text):
    """Every token of `pidin -f an` output (process ids and names) and its basename."""
    names = set()
    for line in (text or "").splitlines():
        for tok in line.split():
            names.add(tok)
            names.add(os.path.basename(tok))
    return names


def is_gate_or_guard(name):
    return (name in ("rg_guardd", "rg_gate") or name.startswith("rg_guardd_")
            or name.startswith("rg_gate_"))


class DeploySession:
    """--deploy: our rg_gate and rg_guardd on the target under unique names (see the module doc).
    Never signals a process it did not start; every target call goes through Target."""

    def __init__(self, target, sfx, gate_bin, guard_bin, seconds, plant_ip=None, vm=None,
                 motor_port=gd.PORT_MOTOR, sleep=time.sleep):
        self.t = target
        self.sfx = token(sfx, "--suffix")
        self.gate_name, self.guard_name = "rg_gate_" + sfx, "rg_guardd_" + sfx
        self.gate_path, self.guard_path = "/tmp/" + self.gate_name, "/tmp/" + self.guard_name
        self.gate_log_path, self.guard_log_path = self.gate_path + ".log", self.guard_path + ".log"
        self.dev = "/dev/rg_motor_" + sfx
        self.gate_bin, self.guard_bin = gate_bin, guard_bin
        if not (isinstance(seconds, (int, float)) and 1 <= seconds <= 86400):
            raise ValueError("target --seconds must be 1..86400")
        self.seconds = int(math.ceil(seconds))
        self.plant_ip = None if plant_ip is None else ipv4(plant_ip, "--plant-ip")
        self.plant_how = "--plant-ip" if plant_ip else None
        self.vm = vm or VmInfo()
        self.motor_port = int(motor_port)
        self.sleep = sleep
        self.deployed = False
        self.started = []
        self.pids = {}                    # name -> pid printed at its start (for running())
        self.notes = []
        self.gate_cmd = self.guard_cmd = None
        self.gate_log = self.guard_log = None

    def gate_command(self, plant_ip):
        return ("nohup %s --dev %s --period-us %d --lease-periods %d --unlatch-decisions %d "
                "--writer-uid %s --reader-gid %d --plant %s:%d --cpu %d --run-as %s --seconds %d "
                "> %s 2>&1 < /dev/null &"
                % (self.gate_path, self.dev, PERIOD_US, LEASE_PERIODS, UNLATCH_K,
                   GUARD_RUN_AS.split(":")[0], READER_GID, ipv4(plant_ip, "plant"),
                   self.motor_port, GATE_CPU, GATE_RUN_AS, self.seconds, self.gate_log_path))

    def guard_command(self):
        return ("nohup %s --period-us %d --run-as %s --no-sim-range --gate %s --gate-cpu %d "
                "--seconds %d > %s 2>&1 < /dev/null &"
                % (self.guard_path, PERIOD_US, GUARD_RUN_AS, self.dev, GUARD_GATE_CPU,
                   self.seconds, self.guard_log_path))

    def processes(self):
        rc, out, _ = self.t.ssh("pidin -f an")
        return pidin_names(out) if rc == 0 else None

    def running(self, name):
        """True if pidin lists our process (by the pid printed at its start, or by its name),
        False if not, None if pidin failed."""
        names = self.processes()
        if names is None:
            return None
        pid = self.pids.get(name)
        return name in names or (pid is not None and str(pid) in names)

    def _start(self, name, cmd):
        """Start `cmd` (ends in '&') as root; record the pid it prints. Returns (rc, err)."""
        self.started.append(name)
        rc, out, err = self.t.sudo(cmd + " echo $!")
        last = out.strip().splitlines()[-1:] if rc == 0 else []
        if last and last[0].strip().isdigit():
            self.pids[name] = int(last[0].strip())
        return rc, err

    def wait_free(self, timeout_s=FREE_WAIT_S, step_s=3.0):
        """Wait until no rg_guardd*/rg_gate* runs (they hold the guard's ports or send RGM1 from
        the target's address); SetupError if one still does. Never signals one."""
        tries = max(1, int(math.ceil(timeout_s / step_s)) + 1)
        for k in range(tries):
            names = self.processes()
            if names is None:
                raise SetupError("cannot list the target's processes (pidin -f an failed)")
            others = sorted(n for n in names if is_gate_or_guard(n))
            if not others:
                return
            if k + 1 < tries:
                self.sleep(step_s)
        raise SetupError("other rg_guardd/rg_gate processes run on the target after %.0f s: %s "
                         "(left alone)" % (timeout_s, ",".join(others)))

    def discover_plant(self):
        if self.plant_ip:
            return self.plant_ip
        rc, out, _ = self.t.ssh("echo $SSH_CLIENT")
        fields = out.split() if rc == 0 else []
        if fields:
            try:
                self.plant_ip, self.plant_how = ipv4(fields[0]), "$SSH_CLIENT on the target"
                return self.plant_ip
            except ValueError:
                pass
        ip = self.vm.virbr0_ip()
        if ip:
            self.plant_ip, self.plant_how = ipv4(ip), "virbr0 on this VM"
            return self.plant_ip
        raise SetupError("cannot find the plant address ($SSH_CLIENT on the target, virbr0 on "
                         "this VM); pass --plant-ip")

    def deploy(self):
        self.deployed = True              # from here on teardown deletes the remote copies
        for src, dst in ((self.gate_bin, self.gate_path), (self.guard_bin, self.guard_path)):
            rc, _, err = self.t.scp(src, dst)
            if rc != 0:
                raise SetupError("deploy: scp %s -> %s failed (rc %d: %s)"
                                 % (show_path(src), dst, rc, one_line(err, 120)))
        rc, _, err = self.t.ssh("chmod 755 %s %s" % (self.gate_path, self.guard_path))
        if rc != 0:
            raise SetupError("deploy: chmod failed (rc %d: %s)" % (rc, one_line(err, 120)))

    def start_gate(self):
        self.gate_cmd = self.gate_command(self.discover_plant())
        rc, err = self._start(self.gate_name, self.gate_cmd)
        if rc != 0:
            raise SetupError("rg_gate start failed (rc %d: %s)" % (rc, one_line(err, 120)))
        for _ in range(DEV_WAIT_S):
            if self.t.ssh("test -e " + self.dev)[0] == 0:
                break
            self.sleep(1.0)
        else:
            tail = (self.t.cat(self.gate_log_path) or "").strip().splitlines()[-1:]
            raise SetupError("%s did not appear within %d s (gate log: %s)"
                             % (self.dev, DEV_WAIT_S, one_line(tail[0], 200) if tail else "empty"))
        for _ in range(GATE_UP_WAIT_S):
            log = self.t.cat(self.gate_log_path) or ""
            if re.search(r"^GATE up ", log, re.M):
                return
            if re.search(r"^(rg_gate: |GATE exit )", log, re.M):
                bad = [ln for ln in log.splitlines() if ln.startswith(("rg_gate: ", "GATE exit"))]
                raise SetupError("rg_gate did not come up: " + one_line(bad[-1], 200))
            self.sleep(1.0)
        raise SetupError("no 'GATE up' line from rg_gate within %d s" % GATE_UP_WAIT_S)

    def start_guard(self):
        self.guard_cmd = self.guard_command()
        rc, err = self._start(self.guard_name, self.guard_cmd)
        if rc != 0:
            raise SetupError("rg_guardd start failed (rc %d: %s)" % (rc, one_line(err, 120)))
        self.sleep(3.0)
        log = self.t.cat(self.guard_log_path) or ""
        if "Address already in use" in log:
            raise SetupError("rg_guardd: a UDP port is in use on the target")
        if self.running(self.guard_name) is False:
            tail = log.strip().splitlines()[-1:] or ["(empty log)"]
            raise SetupError("rg_guardd exited at start: " + one_line(tail[0], 200))

    def setup(self, say=lambda s: None):
        say("target: checking for other rg_guardd/rg_gate processes")
        self.wait_free()
        say("target: plant address %s (%s)" % (self.discover_plant(), self.plant_how))
        say("target: deploying %s and %s" % (self.gate_path, self.guard_path))
        self.deploy()
        say("target: starting %s (root, detached, --seconds %d)" % (self.gate_name, self.seconds))
        self.start_gate()
        say("target: starting %s (root, detached, --seconds %d)" % (self.guard_name, self.seconds))
        self.start_guard()

    def _gate_ended(self):
        log = self.t.cat(self.gate_log_path) or ""
        return bool(re.search(r"^GATE exit ", log, re.M)) or self.running(self.gate_name) is False

    def stop(self, name, done):
        """SIGTERM by our unique name (slay -f -Q), SIGKILL by the same name after 15 s."""
        self.t.sudo("slay -f -Q %s < /dev/null" % token(name, "process name"))
        for _ in range(STOP_WAIT_S):
            if done():
                return "%s stopped by SIGTERM (slay -f -Q)" % name
            self.sleep(1.0)
        self.t.sudo("slay -f -Q -s SIGKILL %s < /dev/null" % name)
        self.sleep(1.0)
        still = self.running(name)
        return "%s showed no end %d s after SIGTERM: SIGKILL by name%s" % (
            name, STOP_WAIT_S, " (still listed by pidin)" if still else "")

    def teardown(self, say=lambda s: None):
        """Stop what we started (guard first, then the gate), copy the logs back, delete the
        binaries. Never raises."""
        try:
            if self.guard_name in self.started:
                say("target: stopping %s" % self.guard_name)
                self.notes.append(self.stop(self.guard_name,
                                            lambda: self.running(self.guard_name) is False))
            if self.gate_name in self.started:
                say("target: stopping %s" % self.gate_name)
                self.notes.append(self.stop(self.gate_name, self._gate_ended))
        except Exception as e:      # keep going: the logs and the clean-up still matter
            self.notes.append("teardown error: %s: %s" % (type(e).__name__, one_line(e, 200)))
        try:
            if self.gate_name in self.started:
                self.gate_log = self.t.cat(self.gate_log_path)
            if self.guard_name in self.started:
                self.guard_log = self.t.cat(self.guard_log_path)
            if self.deployed:
                rc = self.t.ssh("rm -f %s %s" % (self.gate_path, self.guard_path))[0]
                self.notes.append("binaries deleted from the target" if rc == 0 else
                                  "deleting the binaries failed (rc %d)" % rc)
        except Exception as e:
            self.notes.append("teardown error: %s: %s" % (type(e).__name__, one_line(e, 200)))


class LogSource:
    """A guard or gate log: a path on the target (read with cat over ssh) or a command run here."""

    def __init__(self, target=None, path=None, cmd=None):
        self.target, self.path, self.cmd = target, path, cmd

    def fetch(self):
        if self.path:
            return self.target.cat(self.path)
        if self.cmd:
            rc, out, _ = run_local(self.cmd, SSH_TIMEOUT_S)
            return out if rc == 0 else None
        return None

    def describe(self):
        if self.path:
            return "%s on the target (cat over ssh)" % self.path
        if self.cmd:
            return "command: %s" % self.cmd
        return "none"


# ------------------------------------------------------------------------------ VM drivers
class PropTap:
    """The Proposer's writer: passes every record on and remembers the newest proposal sent
    (its time on this host's monotonic clock and its seq), for the sample's phase."""

    def __init__(self, inner=None):
        self.inner = inner or gd.NullWriter()
        self._cv = threading.Condition()
        self._last = None
        self._n = 0

    def write(self, rec):
        if rec.get("type") == "prop" and rec.get("ok"):
            with self._cv:
                self._last = (float(rec["t"]), rec["seq"])
                self._n += 1
                self._cv.notify_all()
        self.inner.write(rec)

    def flush(self):
        self.inner.flush()

    def close(self):
        self.inner.close()

    def snapshot(self):
        with self._cv:
            return self._last, self._n

    def wait_newer(self, n, timeout):
        end = time.monotonic() + timeout
        with self._cv:
            while self._n <= n:
                left = end - time.monotonic()
                if left <= 0:
                    break
                self._cv.wait(left)
            return self._last, self._n


class Drivers:
    """The three gate_drive roles as threads of this process. The constructor binds the VM ports
    (decision, motor): OSError if one is taken."""

    def __init__(self, qnx_ip, ports, proto, bind="0.0.0.0"):
        self.stop = threading.Event()
        self.errors = []
        self.threads = []
        self.mon = gd.Monitor.open(qnx_ip, port=ports.motor, bind=bind)
        try:
            self.prop = gd.Proposer(qnx_ip, port=ports.prop, decision_port=ports.decision,
                                    bind=bind, vx=proto.prop_vx, hz=proto.prop_hz)
        except BaseException:
            self.mon.close()
            raise
        self.rng = gd.RangeSender(qnx_ip, port=ports.sensor, hz=proto.range_hz,
                                  range_m=proto.base_range_m)
        self.tap = PropTap()
        self.prop.writer = self.tap
        self.plant_timeout_s = self.mon.timeout_ms / 1000.0

    def bound_ports(self):
        return {"decision": self.prop.decision_port, "motor": self.mon.source.port}

    def attach_writers(self, run_dir):
        self.mon.writer = gd.JsonlWriter(os.path.join(run_dir, "mon.jsonl"))
        self.tap.inner = gd.JsonlWriter(os.path.join(run_dir, "prop.jsonl"))
        self.rng.writer = gd.JsonlWriter(os.path.join(run_dir, "rng.jsonl"))

    def _start(self, role, seconds):
        def body():
            try:
                role.run(seconds, self.stop)
            except Exception as e:      # the trial loop sees it and aborts the run
                role.error = type(e).__name__
                self.errors.append("%s: %s: %s" % (role.role, type(e).__name__, e))
                traceback.print_exc()
        t = threading.Thread(target=body, name="reaction-" + role.role, daemon=True)
        t.start()
        self.threads.append((role, t))

    def start_monitor(self, seconds):
        self._start(self.mon, seconds)

    def start_senders(self, seconds):
        self._start(self.rng, seconds)
        self._start(self.prop, seconds)

    def problem(self):
        if self.errors:
            return "driver error: " + self.errors[0]
        for role, t in self.threads:
            if not t.is_alive():
                return "the %s role stopped (%s)" % (role.role, role.why or "?")
        if self.threads and not self.mon.source.alive:
            return "the RGM1 receive thread ended"
        return None

    def newest(self):
        return self.mon.source.newest()

    def shutdown(self):
        """Stop and finish every role; returns their GATE_DRIVE summary lines."""
        self.stop.set()
        for _, t in self.threads:
            t.join(10.0)
        started = {id(role) for role, _ in self.threads}
        lines = []
        for role in (self.prop, self.rng, self.mon):
            if role.why is None:
                role.why = "stop" if id(role) in started else "not_started"
            try:
                role.finish()
            except Exception as e:
                role.error = role.error or type(e).__name__
                traceback.print_exc()
            try:
                lines.append(role.summary_line())
            except Exception as e:
                lines.append("GATE_DRIVE %s summary failed: %s" % (role.role, type(e).__name__))
        return lines


def _check(abort, drivers):
    if abort.is_set():
        raise Aborted("stopped by signal %s" % abort.signum)
    why = drivers.problem()
    if why:
        raise Aborted(why)


def _sleep_until(t, abort, drivers):
    while True:
        _check(abort, drivers)
        d = t - time.monotonic()
        if d <= 0:
            return
        time.sleep(min(d, 0.005))


def describe_frame(nw):
    if nw is None:
        return "none"
    m, _ = nw
    return "%s/%s vx=%s" % (rg.GATE_STATE_NAMES.get(m.state, m.state),
                            rg.OUT_NAMES.get(m.out_reason, m.out_reason), num3(m.vx))


def warm_up(drivers, proto, abort):
    """Wait until the newest datagram has been a fresh moving LIVE PASS for settle_s."""
    end = time.monotonic() + proto.warmup_s
    since = None
    while True:
        _check(abort, drivers)
        now = time.monotonic()
        nw = drivers.newest()
        if nw is not None and pass_nonzero_frame(nw[0]) and now - nw[1] <= drivers.plant_timeout_s:
            since = now if since is None else since
            if now - since >= proto.settle_s:
                return
        else:
            since = None
        if now >= end:
            raise SetupError("no moving LIVE PASS datagram from rg_gate held for %.1f s within "
                             "%.0f s (newest: %s)" % (proto.settle_s, proto.warmup_s,
                                                      describe_frame(nw)))
        time.sleep(0.01)


def _align(drivers, off, proto, abort):
    """Wait for the next proposal sent from now on, then until `off` after it. Returns the
    proposal (t, seq), or None if none came within 4 periods (the trial then runs unaligned)."""
    _, n = drivers.tap.snapshot()
    deadline = time.monotonic() + 4 * proto.prop_period_s + 0.1
    while True:
        _check(abort, drivers)
        last, n2 = drivers.tap.wait_newer(n, 0.005)
        now = time.monotonic()
        if n2 > n:
            n = n2
            target = last[0] + off
            if now < target:
                _sleep_until(target, abort, drivers)
                return last
        if now > deadline:
            return None


def run_trial(i, drivers, proto, rnd, abort):
    """One trial of the protocol; returns its record (times: this host's time.monotonic())."""
    value = proto.value(i)
    vf = rg.f32(value)
    t_wait = time.monotonic()
    wait = rnd.uniform(*proto.wait_s)
    _sleep_until(t_wait + wait, abort, drivers)
    off = rnd.uniform(*proto.phase) * proto.prop_period_s
    prop = _align(drivers, off, proto, abort)
    nw = drivers.newest()
    t_pre = time.monotonic()
    t_sample = drivers.rng.once(value, spec="trial%d:once:%.3f" % (i, value))
    _sleep_until(t_sample + proto.silence_s, abort, drivers)
    t_stream = drivers.rng.set(value, spec="trial%d:%.3f" % (i, value))
    _sleep_until(t_stream + proto.stream_s, abort, drivers)
    t_back = drivers.rng.set(proto.base_range_m, spec="trial%d:back:%.1f" % (i, proto.base_range_m))
    pre_live = None
    if nw is not None:
        m, rx = nw
        pre_live = {"pub_seq": m.pub_seq, "state": rg.GATE_STATE_NAMES.get(m.state, str(m.state)),
                    "out": rg.OUT_NAMES.get(m.out_reason, str(m.out_reason)), "vx": gd.jnum(m.vx),
                    "pass_nonzero": pass_nonzero_frame(m), "age_ms": round((t_pre - rx) * 1000, 3)}
    return {"type": "trial", "i": i, "value": value, "value_f32": vf,
            "value_bits": gd.f32_bits(vf), "t_wait": gd.rt(t_wait), "wait_s": round(wait, 6),
            "phase_ms": None if prop is None else round(off * 1000.0, 3),
            "prop_seq": None if prop is None else prop[1],
            "prop_t": None if prop is None else prop[0], "t_pre": gd.rt(t_pre),
            "pre_live": pre_live, "t_sample": gd.rt(t_sample), "t_stream": gd.rt(t_stream),
            "t_back": gd.rt(t_back)}


# ------------------------------------------------------------------------------ the live run
@dataclasses.dataclass
class LiveConfig:
    mode: str                                  # deploy | attach
    qnx_ip: str
    proto: Protocol
    suffix: str
    run_dir: str
    ports: Ports = dataclasses.field(default_factory=Ports)
    out_path: str = None                       # None: results/reaction_<commit>_..._<date>.txt
    results_dir: str = os.path.join(ROOT, "results")
    allow_load: bool = False
    lock_path: str = "~/qnx_target.lock"
    lock_wait_s: float = LOCK_WAIT_S
    lock_held: bool = False
    gate_bin: str = os.path.join(ROOT, "build", "rg_gate")
    guard_bin: str = os.path.join(ROOT, "build", "rg_guardd")
    plant_ip: str = None
    gate_log: str = None
    gate_log_cmd: str = None
    guard_log: str = None
    guard_log_cmd: str = None
    argv: list = None
    bind: str = "0.0.0.0"                      # local address of the VM sockets
    write_results: bool = True                 # the CLI: --deploy, --results or --out


def _say(stream, prefix="reaction_test: "):
    def say(msg):
        try:
            print(prefix + msg, file=stream, flush=True)
        except (OSError, ValueError):
            pass
    return say


def _install_signals(abort):
    old = {}

    def handler(signum, _frame):
        abort.set(signum)
    for name in ("SIGTERM", "SIGINT", "SIGHUP"):
        sig = getattr(signal, name, None)
        if sig is None:
            continue
        try:
            prev = signal.getsignal(sig)
            if name != "SIGTERM" and prev == signal.SIG_IGN:
                continue            # nohup or a script's background job: keep ignoring it
            signal.signal(sig, handler)
            old[sig] = prev
        except ValueError:          # not the main thread: no handlers
            pass
    return old


def _restore_signals(old):
    for sig, prev in old.items():
        try:
            signal.signal(sig, prev)
        except (ValueError, TypeError):
            pass


def _write_json(path, obj):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(obj, fh, indent=1, sort_keys=True, allow_nan=False)
        fh.write("\n")
    os.replace(tmp, path)


def build_header(h):
    """The results file header (every line starts with '# ')."""
    L = ["# ReflexGuard reaction test (tools/reaction_test.py): one range sample inside the stop "
         "zone per trial; the reaction is counted in rg_guardd control cycles from rg_gate's RGM1 "
         "stream.",
         "# Our own programs (rg_guardd, rg_gate, the VM drivers) and our own counters only. "
         "Label: %s. No QNX timing claim, no OS comparison." % LABEL,
         "# " + h["timing"],
         "# UTC: started %s, finished %s" % (h["started"], h["finished"]),
         "# commit: %s (%s)" % (h["commit"], h["commit_src"]),
         "# mode: %s; target %s; %s" % (h["mode"], h["qnx_ip"], h["plant"]),
         "# lock: %s" % h["lock"]]
    for digest, path in h["sha256"]:
        L.append("# sha256 %s  %s" % (digest or "(missing)", path))
    L.append("# command: %s" % h["command"])
    for line in h["target_cmds"]:
        L.append("# target: %s" % line)
    L.append("# VM drivers (tools/gate_drive.py roles as threads): %s" % h["drivers"])
    L.append("# protocol: %s" % h["protocol"])
    L.append("# PASS: all trials ran, >= %d valid, no trial failed (each valid trial: first zero "
             "datagram with its range carries ZONE_ZERO; every datagram with that range is zero; "
             "a non-zero PASS with an in-zone range fails whatever the validity)" % h["min_valid"])
    L.append("# VM load before: %s" % h["load_before"])
    L.append("# VM top before: %s" % h["top_before"])
    L.append("# VM load after: %s" % h["load_after"])
    L.append("# VM top after: %s" % h["top_after"])
    L.append("# run records: %s (JSONL; this VM's time.monotonic(); not committed)" % h["run_dir"])
    L.append("# Lines 'vm:' are this VM's view of our drivers (time.monotonic()): not QNX timings. "
             "Lines 'guard:'/'gate:' are our programs' own counters.")
    return L


def live_run(cfg, vm=None, target=None, on_bound=None, stdout=None, stderr=None):
    """--deploy / --attach. Returns the exit code (module doc)."""
    stdout = stdout or sys.stdout
    say = _say(stderr or sys.stderr)
    vm = vm or VmInfo()
    proto = cfg.proto
    try:
        proto.check()
    except ValueError as e:
        say("protocol: %s" % e)
        return 2
    if cfg.mode == "deploy":
        for b in (cfg.gate_bin, cfg.guard_bin):
            if not os.path.isfile(b):
                say("no binary at %s (make qnx on the build VM first)" % show_path(b))
                return 2
    llama, llama_detail = vm.llama()
    if cfg.mode == "deploy" and llama != "stopped" and not cfg.allow_load:
        say("llama-server %s on this VM (%s): stop it (tools/llm_server.sh stop) or pass "
            "--allow-load (the results file then says NOT TIMING-CLEAN)"
            % (llama, llama_detail or "pgrep"))
        return 2
    llama_checks = [("at start", llama, llama_detail)]   # checked again after warm-up and trials
    if target is None and (cfg.mode == "deploy" or cfg.gate_log or cfg.guard_log):
        try:
            target = Target(cfg.qnx_ip)
        except ValueError as e:
            say("target account: %s" % e)
            return 2
    lock = TargetLock(cfg.lock_path, cfg.lock_wait_s, cfg.lock_held)
    try:
        lock_note = lock.acquire(say)
    except LockBusy as e:
        say(str(e))
        return 3
    except OSError as e:
        say("target lock %s: %s" % (cfg.lock_path, e))
        return 2
    try:
        return _locked_run(cfg, vm, target, on_bound, stdout, say, llama_checks, lock_note)
    finally:
        lock.release()


def timing_label(checks, allow_load=False):
    """The header's timing line from every llama-server check of the run, [(when, state,
    detail)] with VmInfo.llama()'s state (running, stopped, unknown) and detail: TIMING-CLEAN
    only if llama-server was stopped at every check (docs/rg-gate.md section 11), else NOT TIMING-CLEAN
    with the checks that did not find it stopped."""
    whens = ", ".join(w for w, _, _ in checks)
    bad = [(w, st, d) for w, st, d in checks if st != "stopped"]
    if not bad:
        return "TIMING-CLEAN: llama-server not running on the build VM (pgrep %s)" % whens
    states = []
    for _, st, _ in bad:
        if st not in states:
            states.append(st)
    seen = "; ".join("%s: %s%s" % (w, st, ", " + d if d else "") for w, st, d in bad)
    return "NOT TIMING-CLEAN: llama-server %s on the build VM (pgrep %s)%s" % (
        " or ".join(states), seen, ", run with --allow-load" if allow_load else "")


def _llama_check(vm, checks, when, say):
    """One more llama-server check, appended to checks; a failing check counts as unknown."""
    try:
        st, detail = vm.llama()
    except Exception as e:          # the label must still come out: unknown is not clean
        st, detail = "unknown", "%s: %s" % (type(e).__name__, one_line(e, 80))
    checks.append((when, st, detail))
    if st != "stopped":
        say("llama-server %s on this VM %s (%s): the results say NOT TIMING-CLEAN"
            % (st, when, detail or "pgrep"))


def _locked_run(cfg, vm, target, on_bound, stdout, say, llama_checks, lock_note):
    proto = cfg.proto
    timing = timing_label(llama_checks, cfg.allow_load)
    started = utc()
    try:
        drivers = Drivers(cfg.qnx_ip, cfg.ports, proto, bind=cfg.bind)
    except OSError as e:
        say("VM ports: %s (UDP %d and %d must be free on this VM; nothing was started)"
            % (e, cfg.ports.decision, cfg.ports.motor))
        return 2
    try:
        os.makedirs(cfg.run_dir)
    except OSError as e:
        drivers.shutdown()
        say("run directory %s: %s (it must not exist yet)" % (cfg.run_dir, e))
        return 2
    bound = drivers.bound_ports()
    if on_bound is not None:
        on_bound(bound)
    drivers.attach_writers(cfg.run_dir)
    trials_w = gd.JsonlWriter(os.path.join(cfg.run_dir, "trials.jsonl"))
    meta_path = os.path.join(cfg.run_dir, "run.json")
    meta = {"schema": SCHEMA, "tool": "tools/reaction_test.py", "mode": cfg.mode,
            "qnx_ip": cfg.qnx_ip, "ports": dataclasses.asdict(cfg.ports), "bound": bound,
            "protocol": dataclasses.asdict(proto), "plant_timeout_ms": drivers.mon.timeout_ms,
            "confirm_gap_ms": drivers.mon.confirm_gap_ms, "suffix": cfg.suffix,
            "fresh_gate": cfg.mode == "deploy", "started": started, "argv": cfg.argv,
            "label": LABEL, "timing": timing}
    _write_json(meta_path, meta)
    session = None
    if cfg.mode == "deploy":
        session = DeploySession(target, cfg.suffix, cfg.gate_bin, cfg.guard_bin,
                                proto.bound_s() + 180.0, plant_ip=cfg.plant_ip, vm=vm,
                                motor_port=bound["motor"])
        logs = {"gate": LogSource(target, session.gate_log_path),
                "guard": LogSource(target, session.guard_log_path)}
    else:
        logs = {"gate": LogSource(target, cfg.gate_log, cfg.gate_log_cmd),
                "guard": LogSource(target, cfg.guard_log, cfg.guard_log_cmd)}
    load_before, top_before = vm.uptime(), vm.top()
    abort = AbortFlag()
    old = _install_signals(abort)
    try:      # our handlers stay until the run is reported: a signal never cuts the teardown
        trials, setup_error, aborted = [], None, None
        fetched = {}
        bound_s = proto.bound_s()
        try:
            drivers.start_monitor(bound_s)
            if session is not None:
                session.setup(say)
            drivers.start_senders(bound_s)
            say("waiting for a moving LIVE PASS from rg_gate (at most %.0f s)" % proto.warmup_s)
            warm_up(drivers, proto, abort)
            _llama_check(vm, llama_checks, "after warm-up", say)
            fetched["gate_before"] = logs["gate"].fetch()
            fetched["guard_before"] = logs["guard"].fetch()
            rnd = random.Random(proto.seed)
            for i in range(proto.trials):
                rec = run_trial(i, drivers, proto, rnd, abort)
                trials.append(rec)
                trials_w.write(rec)
                trials_w.flush()
                pl = rec["pre_live"]
                pre = "none" if pl is None else "%s/%s vx=%s" % (pl["state"], pl["out"],
                                                                 num3(pl["vx"]))
                say("trial %d/%d range %.3f: before the sample %s; phase %s ms"
                    % (i + 1, proto.trials, rec["value"], pre, dash(rec["phase_ms"])))
            _sleep_until(time.monotonic() + proto.tail_s, abort, drivers)
        except SetupError as e:
            setup_error = str(e)
            say("SETUP FAIL " + setup_error)
        except Aborted as e:
            aborted = str(e)
            say("ABORTED " + aborted)
        except Exception as e:          # a bug here still ends in a results file
            setup_error = "internal error: %s: %s" % (type(e).__name__, e)
            traceback.print_exc()
        finally:
            driver_lines = drivers.shutdown()
            trials_w.close()
            if session is not None:
                session.teardown(say)
        # the label covers the whole run: TIMING-CLEAN only if every check found it stopped
        _llama_check(vm, llama_checks, "after the trials", say)
        timing = timing_label(llama_checks, cfg.allow_load)
        if session is not None:
            fetched["gate"], fetched["guard"] = session.gate_log, session.guard_log
        else:
            fetched["gate"], fetched["guard"] = logs["gate"].fetch(), logs["guard"].fetch()
        for name, text in fetched.items():
            if text is not None:
                with open(os.path.join(cfg.run_dir, name + ".log"), "w", encoding="utf-8") as fh:
                    fh.write(text)
        commit, commit_src = commit_info()
        target_cmds = []
        if session is not None:
            for cmd in (session.gate_cmd, session.guard_cmd):
                if cmd:
                    target_cmds.append("(root, detached) " + cmd)
            target_cmds.extend(session.notes)
            plant = "plant (RGM1 destination) %s:%d (%s)" % (dash(session.plant_ip), bound["motor"],
                                                             dash(session.plant_how))
        else:
            target_cmds.append("guard and gate started by the caller (attach mode); gate log: %s; "
                               "guard log: %s" % (logs["gate"].describe(), logs["guard"].describe()))
            plant = "plant: the caller's --plant of rg_gate"
        if target is not None:
            target_cmds.append("%d target call(s), every ssh under timeout %d, every scp under "
                               "timeout %d" % (len(target.log), SSH_TIMEOUT_S, SCP_TIMEOUT_S))
        sha = [(sha256_file(cfg.gate_bin), show_path(cfg.gate_bin)),
               (sha256_file(cfg.guard_bin), show_path(cfg.guard_bin))]
        for mod in (sys.modules[__name__], gd, rg):
            p = os.path.abspath(mod.__file__)
            sha.append((sha256_file(p), show_path(p)))
        h = {"timing": timing, "started": started, "finished": utc(), "commit": commit,
             "commit_src": commit_src, "mode": cfg.mode, "qnx_ip": cfg.qnx_ip, "plant": plant,
             "lock": lock_note, "sha256": sha,
             "command": " ".join(shlex.quote(a) for a in (cfg.argv or ["tools/reaction_test.py"])),
             "target_cmds": target_cmds,
             "drivers": ("proposer %.1f m/s at %g Hz to %s:%d, decisions on :%d; range %.1f m at "
                         "%g Hz to %s:%d; monitor RGM1 on :%d (plant timeout %g ms, confirm gap "
                         "%g ms)" % (proto.prop_vx, proto.prop_hz, cfg.qnx_ip, cfg.ports.prop,
                                     bound["decision"], proto.base_range_m, proto.range_hz,
                                     cfg.qnx_ip, cfg.ports.sensor, bound["motor"],
                                     drivers.mon.timeout_ms, drivers.mon.confirm_gap_ms)),
             "protocol": proto.describe(), "min_valid": proto.min_valid,
             "load_before": load_before, "top_before": top_before, "load_after": vm.uptime(),
             "top_after": vm.top(), "run_dir": show_path(cfg.run_dir)}
        header = build_header(h)
        meta.update(finished=h["finished"], trials_done=len(trials), setup_error=setup_error,
                    aborted=aborted, driver_lines=driver_lines, header=header, commit=commit,
                    timing=timing, llama_checks=[list(c) for c in llama_checks])
        _write_json(meta_path, meta)
        try:
            _, lines, s = judge_dir(cfg.run_dir)
        except Exception as e:          # the records are unreadable: still a (failing) results file
            traceback.print_exc()
            s = summarize([], proto.trials, proto.min_valid, False)
            lines = ["SETUP FAIL the run's records could not be judged: %s: %s"
                     % (type(e).__name__, one_line(e, 200)), reaction_line(s)]
        text = "\n".join(header + lines) + "\n"
        if cfg.write_results:
            out_path = cfg.out_path or default_results_path(cfg.results_dir, commit, started[:10])
            try:
                written = write_new_file(out_path, text)
                say("results file: %s" % show_path(written))
            except OSError as e:
                say("results file %s not written: %s" % (out_path, e))
        else:
            say("no results file (attach mode: the caller writes it; --results or --out FILE "
                "writes one); records in %s" % show_path(cfg.run_dir))
        try:
            stdout.write(text)
            stdout.flush()
        except (OSError, ValueError):
            pass
        return 0 if s["passed"] else 1
    finally:
        _restore_signals(old)


# ------------------------------------------------------------------------------ CLI
def build_parser():
    ap = argparse.ArgumentParser(
        prog="reaction_test.py", formatter_class=argparse.RawDescriptionHelpFormatter,
        description="Reaction test of rg_guardd's range re-check through rg_gate (docs/rg-gate.md section 11). "
        "See the module docstring for the protocol, the verdicts and the output.")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--deploy", action="store_true",
                      help="deploy, start and stop our rg_gate and rg_guardd on the target")
    mode.add_argument("--attach", action="store_true",
                      help="the default: the guard and the gate already run (tools/gate_test.sh "
                      "or by hand)")
    mode.add_argument("--judge", metavar="DIR", help="judge a recorded run directory again")
    ap.add_argument("--results", action="store_true",
                    help="attach mode: also write the results file (--deploy always does)")
    ap.add_argument("--qnx-ip", default=os.environ.get("QNX_IP", DEFAULT_QNX_IP),
                    help="the target (default $QNX_IP or %s)" % DEFAULT_QNX_IP)
    ap.add_argument("--trials", type=int, default=TRIALS_DEFAULT,
                    help="number of trials, %d..%d (default %%(default)s)" % (TRIALS_MIN, TRIALS_MAX))
    ap.add_argument("--seed", type=int, default=None, help="random waits (default: from the clock)")
    ap.add_argument("--suffix", default=None,
                    help="unique run id [A-Za-z0-9_]+ (default rx<UTC MMDDhhmmss>_<pid>): names "
                    "the target binaries, logs and device, and the run directory")
    ap.add_argument("--run-dir", default=None, help="records (default build/reaction_SUFFIX)")
    ap.add_argument("--out", default=None, help="results file (default results/reaction_<commit>_"
                    "qnx_target_<UTC date>.txt; _r2, _r3, ... if taken)")
    ap.add_argument("--allow-load", action="store_true",
                    help="run although llama-server runs (the file says NOT TIMING-CLEAN)")
    ap.add_argument("--lock", default="~/qnx_target.lock", help="target lock (default %(default)s)")
    ap.add_argument("--lock-wait", type=float, default=LOCK_WAIT_S,
                    help="seconds to wait for the lock (default %(default)s), then exit 3")
    ap.add_argument("--lock-held", action="store_true",
                    help="the caller holds the target lock (checked: taken here if it is free)")
    ap.add_argument("--gate-bin", default=os.path.join("build", "rg_gate"),
                    help="rg_gate binary: deployed (--deploy) or hashed (default %(default)s)")
    ap.add_argument("--guard-bin", default=os.path.join("build", "rg_guardd"),
                    help="rg_guardd binary: deployed (--deploy) or hashed (default %(default)s)")
    ap.add_argument("--plant-ip", default=None,
                    help="--deploy: the RGM1 destination (default: $SSH_CLIENT, else virbr0)")
    ap.add_argument("--gate-log", default=None, help="--attach: gate log path on the target")
    ap.add_argument("--gate-log-cmd", default=None, help="--attach: command here printing it")
    ap.add_argument("--guard-log", default=None, help="--attach: guard log path on the target")
    ap.add_argument("--guard-log-cmd", default=None, help="--attach: command here printing it")
    ap.add_argument("--ports", default=None, metavar="PROP,SENSOR,DECISION,MOTOR",
                    help="--attach against fake peers only (default 47800,47802,47801,47804; "
                    "0 = any free port for DECISION and MOTOR)")
    ap.add_argument("--bind", default="0.0.0.0",
                    help="local address of the VM sockets (default %(default)s)")
    return ap


def config_from_args(a, argv):
    """LiveConfig from parsed arguments; ValueError on a bad combination."""
    if not TRIALS_MIN <= a.trials <= TRIALS_MAX:
        raise ValueError("--trials must be %d..%d (default 60)"
                         % (TRIALS_MIN, TRIALS_MAX))
    if not 0 <= a.lock_wait <= 86400:
        raise ValueError("--lock-wait must be 0..86400")
    qnx_ip = ipv4(a.qnx_ip, "--qnx-ip")
    sfx = a.suffix or "rx%s_%d" % (time.strftime("%m%d%H%M%S", time.gmtime()), os.getpid() % 100000)
    token(sfx, "--suffix")
    mode = "deploy" if a.deploy else "attach"
    if mode == "deploy":
        if a.ports:
            raise ValueError("--ports is for --attach against fake peers only")
        for opt in ("gate_log", "gate_log_cmd", "guard_log", "guard_log_cmd"):
            if getattr(a, opt):
                raise ValueError("--%s is for --attach (--deploy reads its own logs)"
                                 % opt.replace("_", "-"))
    else:
        if a.plant_ip:
            raise ValueError("--plant-ip is for --deploy")
        if a.gate_log and a.gate_log_cmd or a.guard_log and a.guard_log_cmd:
            raise ValueError("give a log as a target path or as a command, not both")
    for opt in ("gate_log", "guard_log"):
        if getattr(a, opt):
            target_path(getattr(a, opt), "--" + opt.replace("_", "-"))
    seed = a.seed if a.seed is not None else int(time.time() * 1000) & 0x7FFFFFFF
    proto = Protocol(trials=a.trials, seed=seed)
    return LiveConfig(
        write_results=mode == "deploy" or a.results or a.out is not None,
        mode=mode, qnx_ip=qnx_ip, proto=proto, suffix=sfx,
        run_dir=os.path.abspath(a.run_dir or os.path.join(ROOT, "build", "reaction_" + sfx)),
        ports=Ports.parse(a.ports) if a.ports else Ports(), out_path=a.out,
        allow_load=a.allow_load, lock_path=a.lock, lock_wait_s=a.lock_wait,
        lock_held=a.lock_held, gate_bin=os.path.abspath(a.gate_bin),
        guard_bin=os.path.abspath(a.guard_bin),
        plant_ip=None if a.plant_ip is None else ipv4(a.plant_ip, "--plant-ip"),
        gate_log=a.gate_log, gate_log_cmd=a.gate_log_cmd, guard_log=a.guard_log,
        guard_log_cmd=a.guard_log_cmd, argv=list(argv), bind=ipv4(a.bind, "--bind"))


def main(argv=None, stdout=None, stderr=None):
    stdout = stdout or sys.stdout
    stderr = stderr or sys.stderr
    args = build_parser().parse_args(argv)
    argv_shown = ["tools/reaction_test.py"] + list(sys.argv[1:] if argv is None else argv)
    if args.judge:
        try:
            header, lines, s = judge_dir(args.judge)
        except (OSError, ValueError) as e:
            print("reaction_test: --judge %s: %s" % (args.judge, e), file=stderr)
            return 2
        note = "# re-judged at %s from %s by: %s" % (
            utc(), show_path(args.judge), " ".join(shlex.quote(x) for x in argv_shown))
        text = "\n".join(header + [note] + lines) + "\n"
        if args.out:
            try:
                print("reaction_test: results file: %s" % show_path(write_new_file(args.out, text)),
                      file=stderr)
            except OSError as e:
                print("reaction_test: %s not written: %s" % (args.out, e), file=stderr)
        stdout.write(text)
        stdout.flush()
        return 0 if s["passed"] else 1
    try:
        cfg = config_from_args(args, argv_shown)
    except ValueError as e:
        print("reaction_test: %s" % e, file=stderr)
        return 2
    return live_run(cfg, stdout=stdout, stderr=stderr)


if __name__ == "__main__":
    sys.exit(main())
