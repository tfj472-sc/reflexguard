#!/usr/bin/env python3
"""VM-side drivers for the rg_gate target runs (docs/rg-gate.md sections 1, 6, 11 and 14).

Three roles. Each one runs as its own process, so the AI stand-in (the proposer) can be
SIGSTOPped on its own while the range feed and the plant monitor keep running.

  proposer  Unsigned proposals (default 0.3 m/s, source fleet_planner, robot target (1, 5)) at
            20 Hz to the guard's proposal port QNX_IP:47800. The guard answers every proposal
            on UDP 47801 of the proposal's source address, so the proposer binds 47801 (never
            SO_REUSEADDR: a second receiver on the port fails at start) and sends from that same
            socket. It drains and logs every decision. Its first seq comes from the wall clock
            (100 per second), above any earlier run's: the guard refuses a seq that is not above
            the last one until the stream has been silent for 1 s (replay rule), so a proposer
            restarted soon after another must not start at 1. --seq-start N picks it.
  range     The legacy 12-byte '<fff' range+pose datagram (range_m, x, y) to QNX_IP:47802 at
            50 Hz: rg_guardd's sensor port in demo sensor mode (--no-sim-range). Scriptable:
              --step T:R        from T s after start, stream R m at --hz (the first sample at T)
              --step T:off      from T on, silence
              --step T:once:R   exactly one sample of R at T, then silence until the next step
            "A person steps in at t=20 s for 0.3 s":  --step 20:0.4 --step 20.3:3.0
  monitor   The plant: rg_bridge.MotorReceiver on UDP 47804 (only datagrams from QNX_IP), every
            adopted RGM1 datagram to JSONL, and the plant rule of docs/rg-gate.md section 6 evaluated every
            20 ms substep (MotorReceiver.substep), with MotorStream's counters.

Usage (on the build VM; UDP 47801 and 47804 must be free there; see tools/gate_test.sh, T2):
  python3 tools/gate_drive.py monitor  --qnx-ip 192.168.122.146 --seconds 40 --jsonl RUN/mon.jsonl
  python3 tools/gate_drive.py range    --qnx-ip 192.168.122.146 --seconds 40 --jsonl RUN/rng.jsonl
  python3 tools/gate_drive.py proposer --qnx-ip 192.168.122.146 --seconds 40 --jsonl RUN/prop.jsonl
Options common to every role: --qnx-ip (required), --seconds S (required, 0 < S <= 7200: the run
always ends by itself), --jsonl PATH (required for the monitor). A JSONL file is created, never
overwritten: an existing path is a setup error. Role options: `gate_drive.py ROLE --help`.
Target discipline: the roles send UDP to the target but start nothing there and take no lock, so
run them only from a harness that holds ~/qnx_target.lock for the whole run (tools/gate_test.sh,
tools/reaction_test.py; a role taking the lock itself would wait on its own harness), never
against another session's target run. Stop a role by its PID (SIGTERM), never by name.

Signals: SIGTERM, SIGINT and SIGHUP stop a role cleanly (it notices within about 50 ms, writes
its JSONL end record, prints its summary line and exits 0). SIGUSR1 writes a "mark" record into
the JSONL (n = 1, 2, ...), so one run can be split into trials. SIGSTOP/SIGCONT need nothing:
after a stop the senders re-anchor their schedule (send_late) instead of sending a burst of
catch-up datagrams; the proposals sent after SIGCONT carry fresh t_sent stamps.

Exit codes: 0 ran to --seconds or stopped by a signal; 1 runtime error (why=error); 2 bad
command line (argparse prints the usage, no summary line) or setup failure (why=setup: a port in
use, an existing JSONL path, a bad plant timeout).

Standard output, one line each, parse with parse_line():
  GATE_DRIVE_START <role> pid=N key=value ...   after setup (sockets bound, JSONL open): the role
                                                runs from now on; its config, with the bound ports
  MON t=... ...                                 monitor --status S only, every S s (for people)
  GATE_DRIVE <role> why=W key=value ...         the summary, always the last line of a run
Values never contain spaces. Integers are decimal, floats have 3 decimals, a histogram is
NAME:count,NAME:count (in first-seen order), "-" means none/empty. Split on spaces and on the
first "=" (keys are unique whole tokens; never match a key as a substring: "substeps" is also the
end of "pass_substeps"). why is seconds | signal | error | setup (stop when a library caller set
its stop event); signal is SIGTERM/SIGINT/SIGHUP or "-"; error is the exception class (or errno
name) or "-". elapsed_s is the run time.

  proposer: why signal elapsed_s sent send_err seq_first seq_last decisions answered unanswered
            dec_dup dec_unknown dec_bad dec_src rx_err accept clamp reject stop reason_hist
            send_gap_max_ms send_lag_max_ms send_late marks error
    decisions = valid RGD1 decisions from QNX_IP; answered = distinct own seqs with a decision;
    dec_unknown = decisions for a seq this process never sent; dec_bad = not a valid RGD1;
    dec_src = datagrams from another address; reason_hist over all decisions.
  range:    why signal elapsed_s sent send_err steps once last send_gap_max_ms send_lag_max_ms
            send_late marks error         (last = the streamed value at the end, "off" if none)
    send_gap_max_ms = the longest interval between two consecutive sends (a SIGSTOP shows here;
    for range, scripted silence too); send_lag_max_ms = the most a send was behind its schedule;
    send_late = sends a whole period or more behind it (the schedule re-anchored, no burst).
  monitor:  why signal elapsed_s, then every MotorStream counter in rg_bridge.MOTOR_COUNTERS
            order (motor_rx, motor_accepted, motor_gaps, motor_lost, motor_unconfirmed,
            epoch_switches, plant_timeouts, plant_valid_expired, gate_latched_substeps,
            substeps, pass_substeps, zero_substeps, plant_clock_back, plant_unconfirmed, ...),
            then dg_live dg_live_pass dg_pass_nonzero dg_latched dg_urgent dg_final dg_unconfirmed
            epochs first_epoch last_epoch edges latch_edges unlatch_edges moving_substeps
            rx_gap_max_ms substep_late substep_lag_max_ms last_state last_out last_latch
            latch_hist out_hist why_hist marks error
    dg_* count adopted datagrams (dg_latched: state other than LIVE; dg_pass_nonzero: LIVE, PASS
    and a component != 0; dg_urgent/dg_final: pub_kind; dg_unconfirmed equals motor_unconfirmed
    unless the keep log overflowed). epochs = distinct boot_epoch values. latch_edges = adopted
    datagrams that are not LIVE after a LIVE one (an epoch switch from LIVE included);
    unlatch_edges = LIVE after not LIVE. latch_hist = adopted not-LIVE datagrams by latch_reason
    (gate alone: START:N); out_hist = adopted datagrams by out_reason; why_hist = substeps by the
    plant rule's outcome (PlantCmd.why). moving_substeps = applied substeps with a non-zero
    command.

JSONL (one strict-JSON object per line, compact separators, so a record type greps as
'"type":"dg"'; records in time order). "t" is seconds of this host's time.monotonic() (Linux
CLOCK_MONOTONIC), rounded to the microsecond; "wall" is time.time(). Integers are exact; a float
that is not finite is written as the string "nan", "inf" or "-inf"; *_bits are the binary32 bits
of a float field as 8 hex digits (bit identity, -0.0 included).
  every role:
    start {"type","schema":1,"role","t" (setup, before any socket),"t_run" (run start),"wall",
           "pid","argv","seconds","python","loadavg","commit" (./COMMIT of a git-archive tree,
           or null),"sha256" (of gate_drive.py and rg_bridge.py),"label","config" (the role's
           options, bound ports included)}
    mark  {"type","t","n"}                  one per SIGUSR1 (or mark() call)
    end   {"type","t","wall", every summary field (histograms as objects)}
  proposer:
    prop  {"type","t","seq","t_sent_ns","vx","vy","wz","ok"}   one per proposal; ok = sendto worked;
          t_sent_ns = the proposal's stamp, CLOCK_MONOTONIC in ns: the clock rg_guardd reads, which
          every process on the host shares (on Linux also the clock of "t")
    dec   {"type","t","seq","decision","reason","applied_vx","applied_vy","applied_wz",
           "applied_vx_bits","applied_vy_bits","applied_wz_bits","range_m","decide_ns",
           "t_decided_ns","ours","dup"}   one per valid RGD1 decision from QNX_IP; decision and
           reason as names (ACCEPT, OK, ...); t = when this process read it
  range:
    step  {"type","t","n","spec","kind" (set|off|once),"range_m" (null for off),"sent"}
           one per applied step (or set()/once() call); sent = samples sent before it
  monitor:
    dg    one per adopted datagram (MotorStream's newest-datagram rule), in arrival order:
          "t" (arrival, stamped by the receive thread), "i" (0, 1, ...), every rg_bridge.MotorFrame
          field under its attribute name (boot_epoch pub_seq gate_tick state out_reason
          latch_reason fresh frame_flags vx vy wz valid_for_us frame_cycle dec_seq range_m
          range_age writer_epoch guard_misses ticks_since_frame pub_kind latches; state,
          out_reason, latch_reason and pub_kind as names such as LIVE, PASS, NONE, TICK, an
          unknown value as its decimal string), "frame_flag_names" (e.g. "HELD|ZONE_ZERO"),
          "vx_bits" "vy_bits" "wz_bits", "pass_nonzero" (LIVE, PASS, a component != 0),
          "gap_ms" (arrival minus the previous adopted datagram's; null for the first) and
          "confirmed" (MotorStream's gap confirmation, recomputed from the adopted sequence:
          same boot_epoch as the previous adopted datagram and 0 <= gap <= confirm_gap; null
          for the first datagram after a keep-log overflow)
    edge  when (boot_epoch, state, out_reason, latch_reason) changes between consecutive adopted
          datagrams, and for the first one: "t" "i" boot_epoch pub_seq gate_tick state
          out_reason latch_reason, "prev" (the same fields plus "t" of the previous adopted
          datagram, or null), "latch_edge" (LIVE -> not LIVE), "unlatch_edge" (not LIVE -> LIVE)
    sub   one per substep: "t" (read just before MotorReceiver.substep(), which reads its own
          clock under its lock, a few microseconds later), "k" (0, 1, ...), "lag_ms" (behind the
          20 ms schedule), "applied", "why" (PASS, or why the drive got zero: NO_STREAM, CLOCK,
          TIMEOUT, LATCHED, ZERO_CMD, LEASE, HOLD, INVALID, VALID_EXPIRED, NONFINITE,
          UNCONFIRMED), "vx" "vy" "wz" (what the drive gets: the datagram's values when applied,
          else 0.0), "boot_epoch" "pub_seq" (the newest datagram the rule evaluated; null before
          the first) and "age_ms" (the rule's own age of it, to the microsecond). Judge the
          rule with age_ms and (boot_epoch, pub_seq), never by line position: "t" is read just
          before the rule reads its own clock, so the datagram a sub evaluated can carry a
          later "t" (its dg line then follows the sub line), and the dg line just before a sub
          line need not be the datagram that sub evaluated.
Joins: a LIVE PASS dg carries the guard's decision as dec_seq, the RGD1 seq of the proposer's
dec record (T2: dg.vx_bits == dec.applied_vx_bits for dg.dec_seq == dec.seq). The proposer's
prop/dec records and the monitor's records share this host's monotonic clock; no record holds a
QNX time other than the guard's own t_decided_ns, and no record compares the two clocks.

Times measured here (rx_gap_max_ms, substep_lag_max_ms, send_gap_max_ms, send_lag_max_ms, gap_ms,
lag_ms) are this VM's view of our own drivers, network and VM scheduling included: they are not
QNX timings. Results that cite these runs carry the label in LABEL (and in every start record):
QNX 8.0 QSTI in QEMU, nested virtualisation, not WCET.

Library use (tools/reaction_test.py): Proposer, RangeSender and Monitor each have run(seconds,
stop) for a thread (stop: a threading.Event), finish() and summary(); RangeSender.set(r) and
RangeSender.once(r) change the feed from another thread (once: one sample now, then silence until
the next set()); Monitor.newest(), dg_count(), dg_since(i) and wait_dg(n, timeout) give the dg
records as dicts; Monitor.open() builds the MotorReceiver. Wire floats are binary32: compare a dg
range_m with rg_bridge.f32(trial value), never with the Python float itself. Stdlib only, plus
bridge/rg_bridge.py.
"""
import argparse
import collections
import errno
import hashlib
import ipaddress
import json
import math
import os
import platform
import select
import signal
import socket
import struct
import sys
import threading
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "bridge"))
import rg_bridge as rg  # noqa: E402

SCHEMA = 1
PORT_PROPOSAL = rg.PORT_PROPOSAL     # 47800, the guard's proposal port
PORT_DECISION = rg.PORT_DECISION     # 47801, where the guard sends its decisions
PORT_SENSOR = 47802                  # the guard's independent range sensor port
PORT_MOTOR = rg.PORT_MOTOR           # 47804, rg_gate -> plant (RGM1)
SUMMARY_PREFIX = "GATE_DRIVE"
START_PREFIX = "GATE_DRIVE_START"
MAX_SECONDS = 7200.0
MAX_WAIT_S = 0.02                    # no loop sleeps longer: a stop request is seen within ~50 ms
LABEL = ("VM-side records of our own drivers (times: time.monotonic() of this host); "
         "target: QNX 8.0 QSTI in QEMU, nested virtualisation, not WCET")
SOURCES = {"operator": rg.SRC_OPERATOR, "planner": rg.SRC_PLANNER,
           "scene_text": rg.SRC_SCENE_TEXT, "unknown": rg.SRC_UNKNOWN}
FLAG_NAMES = ((rg.GATE_F_HELD, "HELD"), (rg.GATE_F_NO_DECISION, "NO_DECISION"),
              (rg.GATE_F_HOLD_FAILED, "HOLD_FAILED"), (rg.GATE_F_SENSOR_ZERO, "SENSOR_ZERO"),
              (rg.GATE_F_RANGE_CAPPED, "RANGE_CAPPED"), (rg.GATE_F_ZONE_ZERO, "ZONE_ZERO"),
              (rg.GATE_F_FINAL, "FINAL"))
RANGE_FMT = "<fff"                   # range_m, robot x, robot y (rg_guardd sensor_thread, demo mode)


# ------------------------------------------------------------------------------ helpers
def rt(t):
    """A time for a record: seconds, rounded to the microsecond."""
    return round(t, 6)


def jnum(x):
    """A float for strict JSON: finite values unchanged, NaN/inf as "nan", "inf", "-inf"."""
    if isinstance(x, float) and not math.isfinite(x):
        return "nan" if x != x else ("inf" if x > 0 else "-inf")
    return x


def ms(seconds):
    return jnum(round(seconds * 1000.0, 3))


def f32_bits(x):
    """The binary32 bits of a float field as 8 lower-case hex digits."""
    try:
        return "%08x" % struct.unpack("<I", struct.pack("<f", x))[0]
    except (OverflowError, struct.error):
        return None


def name_of(table, v):
    return table.get(v, str(v))


def flag_names(flags):
    names = [n for b, n in FLAG_NAMES if flags & b]
    rest = flags & ~sum(b for b, _ in FLAG_NAMES) & 0xFFFF
    if rest:
        names.append("0x%04x" % rest)
    return "|".join(names)


def ipv4(text):
    """A literal dotted-quad IPv4 address (ValueError otherwise)."""
    try:
        return str(ipaddress.IPv4Address(text))
    except ValueError:
        raise ValueError("not a literal IPv4 address: %r" % (text,)) from None


def packable_f32(x, what):
    """x rounded to the binary32 a wire field carries (NaN and +-inf allowed: the guard judges
    them); ValueError if it is out of the binary32 range."""
    x = float(x)
    try:
        return struct.unpack("<f", struct.pack("<f", x))[0]
    except (OverflowError, struct.error):
        raise ValueError("%s %r does not fit a binary32" % (what, x)) from None


def _jsonable(v):
    if isinstance(v, (list, tuple)):
        return [_jsonable(x) for x in v]
    if isinstance(v, dict):
        return {k: _jsonable(x) for k, x in v.items()}
    return jnum(v)


def auto_seq_start():
    """A first proposal seq above any earlier run's (100 per wall-clock second, < 2^30 + 2): the
    guard refuses a seq that is not above the last one while the stream is live (replay rule,
    up to 1 s of silence), so a proposer restarted soon after another must not start at 1."""
    return (int(time.time() * 100) & 0x3FFFFFFF) + 1


def _loadavg():
    try:
        return [round(x, 2) for x in os.getloadavg()]
    except (AttributeError, OSError):
        return None


def _commit():
    try:
        with open(os.path.join(ROOT, "COMMIT")) as fh:
            return fh.readline().strip() or None
    except OSError:
        return None


def _hashes():
    out = {}
    for path in (os.path.abspath(__file__), os.path.abspath(rg.__file__)):
        try:
            with open(path, "rb") as fh:
                out[os.path.basename(path)] = hashlib.sha256(fh.read()).hexdigest()
        except OSError:
            out[os.path.basename(path)] = None
    return out


def _errname(e):
    if isinstance(e, OSError) and e.errno in errno.errorcode:
        return errno.errorcode[e.errno]
    return type(e).__name__


# -------------------------------------------------------------------- output formats
def _fmt_value(v):
    if v is None:
        return "-"
    if isinstance(v, bool):
        return "1" if v else "0"
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        return "%.3f" % v if math.isfinite(v) else jnum(v)
    if isinstance(v, dict):
        return ",".join("%s:%s" % (k, _fmt_value(n)) for k, n in v.items()) or "-"
    s = "".join("_" if c.isspace() else c for c in str(v))
    return s or "-"


def format_line(prefix, role, fields):
    """One stdout line: PREFIX ROLE key=value ... (values without spaces)."""
    return "%s %s %s" % (prefix, role, " ".join("%s=%s" % (k, _fmt_value(v))
                                               for k, v in fields.items()))


def parse_line(line):
    """(prefix, role, {key: value string}) of a GATE_DRIVE or GATE_DRIVE_START line, else None."""
    parts = line.split()
    if len(parts) < 2 or parts[0] not in (SUMMARY_PREFIX, START_PREFIX):
        return None
    fields = {}
    for tok in parts[2:]:
        k, sep, v = tok.partition("=")
        if sep:
            fields[k] = v
    return parts[0], parts[1], fields


def parse_hist(value):
    """A summary histogram value ("A:1,B:2" or "-") as {name: int}."""
    if value in ("", "-"):
        return {}
    out = {}
    for item in value.split(","):
        k, _, n = item.rpartition(":")
        out[k] = int(n)
    return out


def read_jsonl(path, rtype=None):
    """Every record of a JSONL file this tool wrote (only those of type rtype if given)."""
    out = []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            if line.strip():
                rec = json.loads(line)
                if rtype is None or rec.get("type") == rtype:
                    out.append(rec)
    return out


class JsonlWriter:
    """Strict JSON, one object per line. The file is created, never overwritten."""

    def __init__(self, path):
        self.path = path
        # a large buffer: the roles flush whole lines every loop, so a reader that tails the
        # file never meets an automatic flush that ends in the middle of a line
        self._fh = open(path, "x", encoding="utf-8", buffering=1 << 20)
        self._lock = threading.Lock()

    def write(self, rec):
        line = json.dumps(rec, separators=(",", ":"), allow_nan=False)
        with self._lock:
            if self._fh is not None:
                self._fh.write(line + "\n")

    def flush(self):
        with self._lock:
            if self._fh is not None:
                self._fh.flush()

    def close(self):
        with self._lock:
            if self._fh is not None:
                self._fh.close()
                self._fh = None


class NullWriter:
    def write(self, rec):
        pass

    def flush(self):
        pass

    def close(self):
        pass


class StopFlag:
    """A stop request that a signal handler can set: plain attributes, no lock (a handler must
    not call threading.Event.set(), whose lock the interrupted main thread may hold). Has the
    is_set() of a threading.Event, so the run() loops take either."""

    def __init__(self):
        self.signum = None
        self.marks = 0

    def is_set(self):
        return self.signum is not None

    def set(self, signum=0):
        if self.signum is None:
            self.signum = signum


class Pacer:
    """The schedule t0, t0 + P, t0 + 2P, ... of a fixed-rate sender, without catch-up bursts: a
    send that is a whole period late or more (a SIGSTOP, a VM stall) re-anchors the schedule at
    now + P and counts `late`, so after a stall the next send is one period later."""

    def __init__(self, period, t0):
        self.period = float(period)
        self.next = float(t0)
        self.late = 0
        self.lag_max = 0.0

    def due(self, now):
        return now >= self.next

    def wait(self, now):
        return max(0.0, self.next - now)

    def done(self, now):
        """A send for the current slot happened at `now`; returns its lag in seconds."""
        lag = max(0.0, now - self.next)
        if lag > self.lag_max:
            self.lag_max = lag
        self.next += self.period
        if self.next <= now:
            self.next = now + self.period
            self.late += 1
        return lag

    def restart(self, now):
        """A new stream starts at `now` (its first send is due at once)."""
        self.next = now


Step = collections.namedtuple("Step", "t kind range_m text")
Step.__doc__ = "One scripted range step: at t s after start, kind set|off|once (range_m None for off)."


def parse_step(text):
    """'T:R' (stream R from T), 'T:off' (silence from T) or 'T:once:R' (one sample at T)."""
    head, sep, spec = str(text).partition(":")
    try:
        t = float(head)
    except ValueError:
        t = float("nan")
    if not sep or not math.isfinite(t) or t < 0:
        raise ValueError("step %r: expected T:R, T:off or T:once:R with a time T >= 0 s" % (text,))
    spec = spec.strip()
    if spec == "off":
        return Step(t, "off", None, text)
    kind = "set"
    if spec.startswith("once:"):
        kind, spec = "once", spec[5:]
    try:
        r = packable_f32(spec, "range")
    except ValueError:
        raise ValueError("step %r: %r is not a range in metres" % (text, spec)) from None
    return Step(t, kind, r, text)


def start_record(role, t_setup, t_run, seconds, config, argv):
    return {"type": "start", "schema": SCHEMA, "role": role, "t": rt(t_setup), "t_run": rt(t_run),
            "wall": round(time.time(), 6), "pid": os.getpid(), "argv": argv, "seconds": seconds,
            "python": platform.python_version(), "loadavg": _loadavg(), "commit": _commit(),
            "sha256": _hashes(), "label": LABEL, "config": _jsonable(config)}


class _Role:
    role = "?"

    def __init__(self, writer=None, t_setup=None):
        self.t_setup = time.monotonic() if t_setup is None else t_setup
        self.writer = writer if writer is not None else NullWriter()
        self.argv = None
        self.why = None
        self.signal = None
        self.error = None
        self.elapsed = 0.0
        self.t0 = None
        self.marks = 0
        self._mark_req = 0

    def mark(self):
        """Ask for a mark record (library use; the CLI does this on SIGUSR1)."""
        self._mark_req += 1

    def _poll_marks(self, now, stop):
        want = self._mark_req + getattr(stop, "marks", 0)
        while self.marks < want:
            self.marks += 1
            self.writer.write({"type": "mark", "t": rt(now), "n": self.marks})

    def _begin(self, seconds):
        if not (isinstance(seconds, (int, float)) and math.isfinite(seconds) and seconds > 0):
            raise ValueError("seconds must be a finite number > 0, got %r" % (seconds,))
        self.t0 = time.monotonic()
        self.writer.write(start_record(self.role, self.t_setup, self.t0, seconds, self.config(),
                                       self.argv))
        return self.t0 + seconds

    def _head(self):
        return {"why": self.why, "signal": self.signal, "elapsed_s": round(self.elapsed, 3)}

    def config(self):
        return {}

    def summary(self):
        raise NotImplementedError

    def close(self):
        """Release the sockets (finish() does this too)."""
        raise NotImplementedError

    def summary_line(self):
        return format_line(SUMMARY_PREFIX, self.role, self.summary())

    def start_line(self, seconds):
        fields = {"pid": os.getpid()}
        for k, v in self.config().items():
            fields[k] = ",".join(repr(x) for x in v) if isinstance(v, (list, tuple)) else (
                repr(v) if isinstance(v, float) else v)
        fields["seconds"] = repr(float(seconds))
        return format_line(START_PREFIX, self.role, fields)

    def _end(self):
        rec = {"type": "end", "t": rt(time.monotonic()), "wall": round(time.time(), 6)}
        for k, v in self.summary().items():
            rec[k] = {a: jnum(b) for a, b in v.items()} if isinstance(v, dict) else jnum(v)
        self.writer.write(rec)
        self.writer.close()


# ------------------------------------------------------------------------------ proposer
class Proposer(_Role):
    """The AI stand-in: unsigned proposals at `hz`, decisions drained and logged (see module doc)."""

    role = "proposer"

    def __init__(self, qnx_ip, port=PORT_PROPOSAL, decision_port=PORT_DECISION, bind="0.0.0.0",
                 vx=0.3, vy=0.0, wz=0.0, hz=20.0, source=rg.SRC_PLANNER, target=(1.0, 5.0),
                 seq_start=None, writer=None):
        super().__init__(writer)
        self.qnx_ip = ipv4(qnx_ip)
        self.addr = (self.qnx_ip, int(port))
        self.vx, self.vy, self.wz = (packable_f32(v, "velocity") for v in (vx, vy, wz))
        if not all(math.isfinite(v) for v in (self.vx, self.vy, self.wz)):
            raise ValueError("proposal velocities must be finite")
        if not (isinstance(hz, (int, float)) and 0 < hz <= 200):
            raise ValueError("hz must be in (0, 200], got %r" % (hz,))
        self.hz = float(hz)
        if not 0 <= int(source) <= 255:
            raise ValueError("source must be 0..255")
        self.source = int(source)
        self.target = tuple(packable_f32(v, "target") for v in target)
        self.seq_start = auto_seq_start() if seq_start is None else int(seq_start)
        if not 1 <= self.seq_start <= 0xF0000000:
            raise ValueError("seq_start must be in 1..0xF0000000")
        self.seq = self.seq_start - 1
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:   # never SO_REUSEADDR: a second receiver on 47801 must fail here, not share it
            self.sock.bind((bind, int(decision_port)))
            self.sock.setblocking(False)
        except BaseException:
            self.sock.close()
            raise
        self.bind = bind
        self.decision_port = self.sock.getsockname()[1]
        self.sent = self.send_err = self.rx_err = 0
        self.decisions = self.dec_dup = self.dec_unknown = self.dec_bad = self.dec_src = 0
        self.by_decision = dict.fromkeys(("ACCEPT", "CLAMP", "REJECT", "STOP"), 0)
        self.reason_hist = {}
        self.answered = set()
        self.last_decision = None
        self.send_gap_max = 0.0
        self._last_send = None
        self._pacer = None

    def config(self):
        return {"qnx_ip": self.qnx_ip, "port": self.addr[1], "decision_port": self.decision_port,
                "bind": self.bind, "hz": self.hz, "vx": self.vx, "vy": self.vy, "wz": self.wz,
                "source": self.source, "target": list(self.target), "seq_start": self.seq_start}

    def send_one(self, now=None):
        """Send the next proposal (a fresh t_sent); returns its seq."""
        now = time.monotonic() if now is None else now
        self.seq += 1
        t_sent = rg.mono_ns()   # CLOCK_MONOTONIC, the guard's clock (see the prop record)
        p = rg.Proposal(seq=self.seq, t_sent_ns=t_sent, vx=self.vx, vy=self.vy, wz=self.wz,
                        source=self.source, flags=0, contract_id=1, target_x_m=self.target[0],
                        target_y_m=self.target[1])
        ok = True
        try:
            self.sock.sendto(rg.pack_proposal(p), self.addr)
            self.sent += 1
        except OSError:
            ok = False
            self.send_err += 1
        if self._last_send is not None and now - self._last_send > self.send_gap_max:
            self.send_gap_max = now - self._last_send
        self._last_send = now
        self.writer.write({"type": "prop", "t": rt(now), "seq": self.seq, "t_sent_ns": t_sent,
                           "vx": self.vx, "vy": self.vy, "wz": self.wz, "ok": ok})
        return self.seq

    def on_datagram(self, data, addr, rx):
        """One datagram read from the decision port at rx; returns dec, src or bad."""
        if addr[0] != self.qnx_ip:
            self.dec_src += 1
            return "src"
        try:
            d = rg.unpack_decision(data)
        except rg.BridgeError:
            self.dec_bad += 1
            return "bad"
        self.decisions += 1
        ours = self.seq_start <= d.seq <= self.seq
        dup = ours and d.seq in self.answered
        if not ours:
            self.dec_unknown += 1
        elif dup:
            self.dec_dup += 1
        else:
            self.answered.add(d.seq)
        dname, rname = name_of(rg.DECISION_NAMES, d.decision), name_of(rg.REASON_NAMES, d.reason)
        self.by_decision[dname] = self.by_decision.get(dname, 0) + 1
        self.reason_hist[rname] = self.reason_hist.get(rname, 0) + 1
        self.last_decision = d
        self.writer.write({
            "type": "dec", "t": rt(rx), "seq": d.seq, "decision": dname, "reason": rname,
            "applied_vx": jnum(d.applied_vx), "applied_vy": jnum(d.applied_vy),
            "applied_wz": jnum(d.applied_wz), "applied_vx_bits": f32_bits(d.applied_vx),
            "applied_vy_bits": f32_bits(d.applied_vy), "applied_wz_bits": f32_bits(d.applied_wz),
            "range_m": jnum(d.range_m), "decide_ns": d.decide_ns, "t_decided_ns": d.t_decided_ns,
            "ours": ours, "dup": dup})
        return "dec"

    def drain(self, limit=256):
        """Every decision already queued, without waiting."""
        for _ in range(limit):
            try:
                data, addr = self.sock.recvfrom(512)
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                self.rx_err += 1
                return
            self.on_datagram(data, addr, time.monotonic())

    def run(self, seconds, stop):
        """Propose at hz until `seconds` pass or stop.is_set(); returns 'seconds' or 'stop'."""
        end = self._begin(seconds)
        self._pacer = pacer = Pacer(1.0 / self.hz, self.t0)
        why = "seconds"
        while True:
            if stop.is_set():
                why = "stop"
                break
            now = time.monotonic()
            self._poll_marks(now, stop)
            if now >= end:
                break
            if pacer.due(now):
                self.send_one(now)
                pacer.done(now)
            self.drain()
            self.writer.flush()
            now = time.monotonic()
            timeout = min(pacer.wait(now), end - now, 0.05)
            if timeout > 0:
                select.select([self.sock], [], [], timeout)
        self.drain()
        self.elapsed = time.monotonic() - self.t0
        self.why = why
        return why

    def summary(self):
        s = self._head()
        n = self.sent + self.send_err
        s.update(sent=self.sent, send_err=self.send_err,
                 seq_first=self.seq_start if n else None, seq_last=self.seq if n else None,
                 decisions=self.decisions, answered=len(self.answered),
                 unanswered=self.sent - len(self.answered), dec_dup=self.dec_dup,
                 dec_unknown=self.dec_unknown, dec_bad=self.dec_bad, dec_src=self.dec_src,
                 rx_err=self.rx_err, accept=self.by_decision["ACCEPT"],
                 clamp=self.by_decision["CLAMP"], reject=self.by_decision["REJECT"],
                 stop=self.by_decision["STOP"], reason_hist=dict(self.reason_hist),
                 send_gap_max_ms=round(self.send_gap_max * 1000.0, 3),
                 send_lag_max_ms=round(self._pacer.lag_max * 1000.0, 3) if self._pacer else 0.0,
                 send_late=self._pacer.late if self._pacer else 0, marks=self.marks,
                 error=self.error)
        return s

    def close(self):
        self.sock.close()

    def finish(self):
        self._end()
        self.close()


# ------------------------------------------------------------------------------ range
class RangeSender(_Role):
    """The range+pose feed to the guard's sensor port; set()/once() may be called from another
    thread while run() loops (one lock guards the value, the schedule and the socket)."""

    role = "range"

    def __init__(self, qnx_ip, port=PORT_SENSOR, hz=50.0, range_m=3.0, pose=(1.0, 5.0),
                 writer=None):
        super().__init__(writer)
        self.qnx_ip = ipv4(qnx_ip)
        self.addr = (self.qnx_ip, int(port))
        if not (isinstance(hz, (int, float)) and 0 < hz <= 1000):
            raise ValueError("hz must be in (0, 1000], got %r" % (hz,))
        self.hz = float(hz)
        self.pose = tuple(packable_f32(v, "pose") for v in pose)
        self.initial = None if range_m is None else packable_f32(range_m, "range")
        self._value = self.initial
        self._lock = threading.Lock()
        self._pacer = Pacer(1.0 / self.hz, time.monotonic())
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sent = self.send_err = self.steps = self.once_count = 0
        self.send_gap_max = 0.0
        self._last_send = None

    def config(self):
        return {"qnx_ip": self.qnx_ip, "port": self.addr[1], "hz": self.hz,
                "range_m": "off" if self.initial is None else self.initial, "pose": list(self.pose)}

    @property
    def value(self):
        """The range being streamed (None = silence)."""
        with self._lock:
            return self._value

    def _send_locked(self, r, now):
        try:
            self.sock.sendto(struct.pack(RANGE_FMT, r, self.pose[0], self.pose[1]), self.addr)
            self.sent += 1
        except OSError:
            self.send_err += 1
        if self._last_send is not None and now - self._last_send > self.send_gap_max:
            self.send_gap_max = now - self._last_send
        self._last_send = now

    def _step_record(self, now, kind, r, spec):
        self.steps += 1
        self.writer.write({"type": "step", "t": rt(now), "n": self.steps, "spec": spec,
                           "kind": kind, "range_m": None if r is None else jnum(r),
                           "sent": self.sent})

    def set(self, range_m, spec=None):
        """Stream range_m from now on (None = silence); its first sample goes out at once.
        Returns the time of that first sample (or of the change)."""
        r = None if range_m is None else packable_f32(range_m, "range")
        with self._lock:
            now = time.monotonic()
            # the record is written before the sample, so "sent" counts the samples before it
            self._step_record(now, "off" if r is None else "set", r,
                              spec or ("off" if r is None else repr(r)))
            self._value = r
            self._pacer.restart(now)
            if r is not None:
                self._send_locked(r, now)
                self._pacer.done(now)
            return now

    def once(self, range_m, spec=None):
        """Send exactly one sample of range_m now, then silence until the next set().
        Returns the time it was sent."""
        r = packable_f32(range_m, "range")
        with self._lock:
            now = time.monotonic()
            self._step_record(now, "once", r, spec or "once:%r" % r)
            self._value = None
            self.once_count += 1
            self._send_locked(r, now)
            return now

    def apply(self, step):
        if step.kind == "once":
            return self.once(step.range_m, step.text)
        return self.set(step.range_m, step.text)

    def run(self, seconds, stop, steps=()):
        """Stream at hz, applying `steps` (Step tuples, times from the start) until `seconds`
        pass or stop.is_set(); returns 'seconds' or 'stop'."""
        end = self._begin(seconds)
        pending = sorted(steps, key=lambda s: s.t)
        with self._lock:
            self._pacer = Pacer(1.0 / self.hz, self.t0)
        why = "seconds"
        while True:
            if stop.is_set():
                why = "stop"
                break
            now = time.monotonic()
            self._poll_marks(now, stop)
            if now >= end:
                break
            while pending and now >= self.t0 + pending[0].t:
                self.apply(pending.pop(0))
            with self._lock:
                now = time.monotonic()
                if self._value is not None and self._pacer.due(now):
                    self._send_locked(self._value, now)
                    self._pacer.done(now)
                streaming = self._value is not None
                wake = self._pacer.next if streaming else end
            self.writer.flush()
            if pending:
                wake = min(wake, self.t0 + pending[0].t)
            now = time.monotonic()
            time.sleep(min(max(0.0, min(wake, end) - now), MAX_WAIT_S))
        self.elapsed = time.monotonic() - self.t0
        self.why = why
        return why

    def summary(self):
        s = self._head()
        v = self.value
        s.update(sent=self.sent, send_err=self.send_err, steps=self.steps, once=self.once_count,
                 last="off" if v is None else v, send_gap_max_ms=round(self.send_gap_max * 1000.0, 3),
                 send_lag_max_ms=round(self._pacer.lag_max * 1000.0, 3),
                 send_late=self._pacer.late, marks=self.marks, error=self.error)
        return s

    def close(self):
        self.sock.close()

    def finish(self):
        self._end()
        self.close()


# ------------------------------------------------------------------------------ monitor
class Monitor(_Role):
    """The RGM1 plant monitor. `source` is a MotorReceiver (live: Monitor.open()) or, in tests,
    a bare MotorStream fed with ingest(); either gives substep(), drain() and counters(). It must
    keep a log (keep > 0), or drain() returns nothing and no dg record is written."""

    role = "monitor"

    def __init__(self, source, writer=None, substep_s=0.020, status_s=0.0, history=6000,
                 status_out=None, config=None, t_setup=None):
        super().__init__(writer, t_setup)
        self.source = source
        stream = getattr(source, "stream", source)
        self.timeout_ms = stream.timeout_ms
        self.confirm_gap_s = stream.confirm_gap_s
        self.confirm_gap_ms = stream.confirm_gap_ms
        if not (isinstance(substep_s, (int, float)) and 0.001 <= substep_s <= 1.0):
            raise ValueError("substep_s must be in [0.001, 1.0], got %r" % (substep_s,))
        self.substep_s = float(substep_s)
        if not (isinstance(status_s, (int, float)) and 0 <= status_s <= MAX_SECONDS):
            raise ValueError("status_s must be in [0, %g], got %r" % (MAX_SECONDS, status_s))
        self.status_s = float(status_s)
        if isinstance(history, bool) or not isinstance(history, int) or history < 1:
            raise ValueError("history must be an int >= 1, got %r" % (history,))
        self.status_out = status_out if status_out is not None else sys.stdout
        self._config = dict(config or {})
        self._cv = threading.Condition()
        self._hist = collections.deque(maxlen=history)
        self._n = 0                      # dg records so far
        self._prev = None                # (rx, MotorFrame) of the previous adopted datagram
        self._pending = []               # (rx, [records]) not written yet (arrived after `now`)
        self._overflow_seen = 0
        self._last_cmd = None
        self.k = 0
        self.c = collections.OrderedDict((k, 0) for k in (
            "dg_live", "dg_live_pass", "dg_pass_nonzero", "dg_latched", "dg_urgent", "dg_final",
            "dg_unconfirmed", "edges", "latch_edges", "unlatch_edges", "moving_substeps",
            "substep_late"))
        self.epochs = set()
        self.first_epoch = self.last_epoch = None
        self.rx_gap_max = 0.0
        self.lag_max = 0.0
        self.latch_hist, self.out_hist, self.why_hist = {}, {}, {}
        self._finished = False
        self._stop = None

    @classmethod
    def open(cls, qnx_ip, port=PORT_MOTOR, bind="0.0.0.0", timeout_ms=None, confirm_gap_ms=None,
             keep=65536, **kw):
        """A Monitor on a new MotorReceiver bound to bind:port (no SO_REUSEADDR: EADDRINUSE if
        the port is taken), accepting datagrams from qnx_ip only."""
        t_setup = time.monotonic()    # before the receive thread can stamp any arrival
        rx = rg.MotorReceiver(int(port), ipv4(qnx_ip), timeout_ms=timeout_ms, bind=bind,
                              keep=keep, confirm_gap_ms=confirm_gap_ms)
        cfg = {"qnx_ip": rx.src_ip, "port": rx.port, "bind": bind}
        cfg.update(kw.pop("config", None) or {})
        kw.setdefault("t_setup", t_setup)
        try:
            return cls(rx, config=cfg, **kw)
        except BaseException:
            rx.close()
            raise

    def config(self):
        cfg = dict(self._config)
        cfg.update(plant_timeout_ms=self.timeout_ms, confirm_gap_ms=self.confirm_gap_ms,
                   substep_ms=round(self.substep_s * 1000.0, 3))
        return cfg

    # -- records ------------------------------------------------------------------
    def _adopt(self, rx, m, gap_unknown):
        """The dg record (and an edge record) for an adopted datagram; updates the counters."""
        prev = self._prev
        gap = None if prev is None else rx - prev[0]
        if gap_unknown:
            confirmed = None
        else:   # MotorStream.ingest's test, on the same floats
            confirmed = (prev is not None and m.boot_epoch == prev[1].boot_epoch
                         and 0.0 <= rx - prev[0] <= self.confirm_gap_s)
        live = m.state == rg.GATE_LIVE
        live_pass = live and m.out_reason == rg.OUT_PASS
        nonzero = live_pass and (m.vx != 0.0 or m.vy != 0.0 or m.wz != 0.0)
        names = (name_of(rg.GATE_STATE_NAMES, m.state), name_of(rg.OUT_NAMES, m.out_reason),
                 name_of(rg.LATCH_NAMES, m.latch_reason))
        rec = {"type": "dg", "t": rt(rx), "i": self._n, "boot_epoch": m.boot_epoch,
               "pub_seq": m.pub_seq, "gate_tick": m.gate_tick, "state": names[0],
               "out_reason": names[1], "latch_reason": names[2], "fresh": m.fresh,
               "frame_flags": m.frame_flags, "frame_flag_names": flag_names(m.frame_flags),
               "vx": jnum(m.vx), "vy": jnum(m.vy), "wz": jnum(m.wz), "vx_bits": f32_bits(m.vx),
               "vy_bits": f32_bits(m.vy), "wz_bits": f32_bits(m.wz),
               "valid_for_us": m.valid_for_us, "frame_cycle": m.frame_cycle,
               "dec_seq": m.dec_seq, "range_m": jnum(m.range_m), "range_age": m.range_age,
               "writer_epoch": m.writer_epoch, "guard_misses": m.guard_misses,
               "ticks_since_frame": m.ticks_since_frame,
               "pub_kind": name_of(rg.PUB_KIND_NAMES, m.pub_kind), "latches": m.latches,
               "pass_nonzero": nonzero, "gap_ms": None if gap is None else ms(gap),
               "confirmed": confirmed}
        out = [rec]
        c = self.c
        c["dg_live"] += live
        c["dg_live_pass"] += live_pass
        c["dg_pass_nonzero"] += nonzero
        c["dg_latched"] += not live
        c["dg_urgent"] += m.pub_kind == rg.PUB_URGENT
        c["dg_final"] += m.pub_kind == rg.PUB_FINAL
        c["dg_unconfirmed"] += confirmed is False
        if not live:
            self.latch_hist[names[2]] = self.latch_hist.get(names[2], 0) + 1
        self.out_hist[names[1]] = self.out_hist.get(names[1], 0) + 1
        self.epochs.add(m.boot_epoch)
        if self.first_epoch is None:
            self.first_epoch = m.boot_epoch
        self.last_epoch = m.boot_epoch
        if gap is not None and gap > self.rx_gap_max:
            self.rx_gap_max = gap
        key = (m.boot_epoch, m.state, m.out_reason, m.latch_reason)
        pkey = None if prev is None else (prev[1].boot_epoch, prev[1].state, prev[1].out_reason,
                                          prev[1].latch_reason)
        if key != pkey:
            p = None if prev is None else prev[1]
            latch_edge = p is not None and p.state == rg.GATE_LIVE and not live
            unlatch_edge = p is not None and p.state != rg.GATE_LIVE and live
            c["edges"] += 1
            c["latch_edges"] += latch_edge
            c["unlatch_edges"] += unlatch_edge
            out.append({
                "type": "edge", "t": rt(rx), "i": self._n, "boot_epoch": m.boot_epoch,
                "pub_seq": m.pub_seq, "gate_tick": m.gate_tick, "state": names[0],
                "out_reason": names[1], "latch_reason": names[2],
                "prev": None if p is None else {
                    "t": rt(prev[0]), "i": self._n - 1, "boot_epoch": p.boot_epoch,
                    "pub_seq": p.pub_seq, "gate_tick": p.gate_tick,
                    "state": name_of(rg.GATE_STATE_NAMES, p.state),
                    "out_reason": name_of(rg.OUT_NAMES, p.out_reason),
                    "latch_reason": name_of(rg.LATCH_NAMES, p.latch_reason)},
                "latch_edge": latch_edge, "unlatch_edge": unlatch_edge})
        self._prev = (rx, m)
        with self._cv:
            self._hist.append(rec)
            self._n += 1
            self._cv.notify_all()
        return out

    def _take(self):
        """Drain the receiver's keep log into pending records."""
        items = self.source.drain()
        overflow = self.source.counters().get("motor_log_overflow", 0)
        gap_unknown = overflow != self._overflow_seen
        self._overflow_seen = overflow
        for j, (rx, m) in enumerate(items):
            self._pending.append((rx, self._adopt(rx, m, gap_unknown and j == 0)))

    def _flush_pending(self, upto=None):
        """Write the pending records that arrived at or before `upto` (all if None)."""
        n = 0
        for rx, recs in self._pending:
            if upto is not None and rx > upto:
                break
            for rec in recs:
                self.writer.write(rec)
            n += 1
        del self._pending[:n]

    def step(self, now, plant_now=None, lag=0.0, stop=None):
        """One substep at `now`: the plant rule (MotorReceiver.substep(plant_now); None lets it
        read its own clock under its lock, which is what a live run does), then the datagrams
        adopted since the last step, then the sub record. Returns the PlantCmd."""
        cmd = self.source.substep(plant_now)
        self._take()
        self._flush_pending(now)
        if stop is not None:
            self._poll_marks(now, stop)
        fr = cmd.frame
        self.writer.write({
            "type": "sub", "t": rt(now), "k": self.k, "lag_ms": ms(lag), "applied": cmd.applied,
            "why": cmd.why, "vx": jnum(cmd.vx), "vy": jnum(cmd.vy), "wz": jnum(cmd.wz),
            "boot_epoch": None if fr is None else fr.boot_epoch,
            "pub_seq": None if fr is None else fr.pub_seq,
            "age_ms": None if cmd.age_s is None else ms(cmd.age_s)})
        self.k += 1
        self.why_hist[cmd.why] = self.why_hist.get(cmd.why, 0) + 1
        if cmd.applied and (cmd.vx != 0.0 or cmd.vy != 0.0 or cmd.wz != 0.0):
            self.c["moving_substeps"] += 1
        self._last_cmd = cmd
        return cmd

    def status_line(self, now):
        cmd, c = self._last_cmd, self.source.counters()
        fr = None if cmd is None else cmd.frame
        gate = "none" if fr is None else "%s %s latch=%s epoch=%d seq=%d tick=%d" % (
            name_of(rg.GATE_STATE_NAMES, fr.state), name_of(rg.OUT_NAMES, fr.out_reason),
            name_of(rg.LATCH_NAMES, fr.latch_reason), fr.boot_epoch, fr.pub_seq, fr.gate_tick)
        drive = "-" if cmd is None else "vx=%.3f wz=%.3f why=%s" % (cmd.vx, cmd.wz, cmd.why)
        return ("MON t=%.2f drive %s | gate %s | rx=%d timeouts=%d latched_substeps=%d "
                "unconfirmed=%d" % (now - self.t0, drive, gate, c["motor_rx"], c["plant_timeouts"],
                                    c["gate_latched_substeps"], c["plant_unconfirmed"]))

    # -- run ----------------------------------------------------------------------
    def run(self, seconds, stop):
        """Substeps every substep_s until `seconds` pass or stop.is_set(); returns 'seconds',
        'stop' or 'error' (the receive thread ended)."""
        end = self._begin(seconds)
        self._stop = stop
        nxt = self.t0
        next_status = self.t0 + self.status_s
        why = "seconds"
        while True:
            if stop.is_set():
                why = "stop"
                break
            now = time.monotonic()
            if now >= end:
                break
            if not getattr(self.source, "alive", True):
                why, self.error = "error", "ReceiverDied"
                break
            if now < nxt:
                time.sleep(min(nxt - now, MAX_WAIT_S))
                continue
            lag = now - nxt
            if lag > self.lag_max:
                self.lag_max = lag
            self.step(now, lag=lag, stop=stop)
            nxt += self.substep_s
            if nxt <= now:
                nxt = now + self.substep_s
                self.c["substep_late"] += 1
            if self.status_s > 0 and now >= next_status:
                next_status = now + self.status_s
                try:
                    print(self.status_line(now), file=self.status_out, flush=True)
                except (OSError, ValueError):
                    pass
            self.writer.flush()
        self.elapsed = time.monotonic() - self.t0
        self.why = why
        return why

    def close(self):
        """Stop the receive thread and close its socket (a bare MotorStream has nothing to close)."""
        close = getattr(self.source, "close", None)
        if close is not None:
            close()

    def finish(self):
        """Close the receiver, write the last datagrams, any mark asked for since the last
        substep and the end record."""
        if self._finished:
            return
        self._finished = True
        self.close()
        self._take()
        self._flush_pending()
        if self._stop is not None:
            self._poll_marks(time.monotonic(), self._stop)
        self._end()

    # -- queries (any thread) -------------------------------------------------------
    def newest(self):
        """The last dg record (a dict), or None."""
        with self._cv:
            return self._hist[-1] if self._hist else None

    def dg_count(self):
        with self._cv:
            return self._n

    def dg_since(self, i):
        """The dg records with index >= i that are still in the history (oldest first)."""
        with self._cv:
            return [r for r in self._hist if r["i"] >= i]

    def wait_dg(self, n, timeout):
        """Wait until at least n dg records exist; returns the count."""
        end = time.monotonic() + timeout
        with self._cv:
            while self._n < n:
                left = end - time.monotonic()
                if left <= 0:
                    break
                self._cv.wait(left)
            return self._n

    def summary(self):
        s = self._head()
        counters = self.source.counters()
        for k in rg.MOTOR_COUNTERS:
            s[k] = counters.get(k, 0)
        c = self.c
        for k in ("dg_live", "dg_live_pass", "dg_pass_nonzero", "dg_latched", "dg_urgent",
                  "dg_final", "dg_unconfirmed"):
            s[k] = c[k]
        last = self._prev[1] if self._prev else None
        s.update(epochs=len(self.epochs), first_epoch=self.first_epoch, last_epoch=self.last_epoch,
                 edges=c["edges"], latch_edges=c["latch_edges"], unlatch_edges=c["unlatch_edges"],
                 moving_substeps=c["moving_substeps"],
                 rx_gap_max_ms=round(self.rx_gap_max * 1000.0, 3), substep_late=c["substep_late"],
                 substep_lag_max_ms=round(self.lag_max * 1000.0, 3),
                 last_state=None if last is None else name_of(rg.GATE_STATE_NAMES, last.state),
                 last_out=None if last is None else name_of(rg.OUT_NAMES, last.out_reason),
                 last_latch=None if last is None else name_of(rg.LATCH_NAMES, last.latch_reason),
                 latch_hist=dict(self.latch_hist), out_hist=dict(self.out_hist),
                 why_hist=dict(self.why_hist), marks=self.marks, error=self.error)
        return s


# ------------------------------------------------------------------------------ CLI
def _arg_ipv4(text):
    try:
        return ipv4(text)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e))


def _arg_seconds(text):
    try:
        v = float(text)
    except ValueError:
        v = float("nan")
    if not (math.isfinite(v) and 0 < v <= MAX_SECONDS):
        raise argparse.ArgumentTypeError("--seconds must be in (0, %g]" % MAX_SECONDS)
    return v


def _arg_port(text):
    try:
        v = int(text)
    except ValueError:
        v = -1
    if not 0 <= v <= 65535:
        raise argparse.ArgumentTypeError("a port must be 0..65535 (0 = any free port)")
    return v


def _arg_xy(text):
    try:
        x, y = (packable_f32(v, "coordinate") for v in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError("expected X,Y in metres, got %r" % (text,))
    return (x, y)


def _arg_float(text):
    try:
        return float(text)
    except ValueError:
        raise argparse.ArgumentTypeError("not a number: %r" % (text,))


def _arg_step(text):
    try:
        return parse_step(text)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e))


def _arg_range(text):
    if text == "off":
        return None
    try:
        return packable_f32(text, "range")
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e))


def _arg_source(text):
    if text in SOURCES:
        return SOURCES[text]
    try:
        v = int(text)
    except ValueError:
        v = -1
    if not 0 <= v <= 255:
        raise argparse.ArgumentTypeError("source: one of %s or 0..255" % ", ".join(SOURCES))
    return v


def build_parser():
    ap = argparse.ArgumentParser(
        prog="gate_drive.py", description="VM drivers for the rg_gate target runs "
        "(proposer, range, monitor; one process each). See the module docstring for the "
        "output formats.")
    sub = ap.add_subparsers(dest="role", metavar="ROLE")
    sub.required = True

    def common(p, jsonl_required=False):
        p.add_argument("--qnx-ip", required=True, type=_arg_ipv4, help="the target (QNX_IP)")
        p.add_argument("--seconds", required=True, type=_arg_seconds,
                       help="run time bound in s (the role always ends by itself)")
        p.add_argument("--jsonl", required=jsonl_required, metavar="PATH",
                       help="JSONL record file (created; an existing file is an error)")

    p = sub.add_parser("proposer", help="unsigned proposals at 20 Hz; logs the decisions")
    common(p)
    p.add_argument("--port", type=_arg_port, default=PORT_PROPOSAL,
                   help="the guard's proposal port (default %(default)s)")
    p.add_argument("--decision-port", type=_arg_port, default=PORT_DECISION,
                   help="local port for decisions; proposals are sent from it (default "
                   "%(default)s; 0 = any free port, for fake peers only: rg_guardd always "
                   "answers on 47801)")
    p.add_argument("--bind", default="0.0.0.0", help="local address (default %(default)s)")
    p.add_argument("--vx", type=_arg_float, default=0.3, help="m/s (default %(default)s)")
    p.add_argument("--vy", type=_arg_float, default=0.0)
    p.add_argument("--wz", type=_arg_float, default=0.0)
    p.add_argument("--hz", type=_arg_float, default=20.0, help="proposal rate (default %(default)s)")
    p.add_argument("--source", type=_arg_source, default=rg.SRC_PLANNER,
                   help="operator | planner | scene_text | unknown | 0..255 (default planner)")
    p.add_argument("--target", type=_arg_xy, default=(1.0, 5.0), help="X,Y (default 1,5)")
    p.add_argument("--seq-start", type=int, default=None,
                   help="first seq (default: from the wall clock, above earlier runs)")

    p = sub.add_parser("range", help="'<fff' range+pose datagrams at 50 Hz, with scripted steps")
    common(p)
    p.add_argument("--port", type=_arg_port, default=PORT_SENSOR,
                   help="the guard's sensor port (default %(default)s)")
    p.add_argument("--range", type=_arg_range, default=3.0,
                   help="initial range in m, or off (default %(default)s)")
    p.add_argument("--hz", type=_arg_float, default=50.0, help="sample rate (default %(default)s)")
    p.add_argument("--pose", type=_arg_xy, default=(1.0, 5.0), help="robot X,Y (default 1,5)")
    p.add_argument("--step", type=_arg_step, action="append", default=[],
                   metavar="T:SPEC", help="T:R, T:off or T:once:R (repeatable)")

    p = sub.add_parser("monitor", help="RGM1 plant receiver + the plant rule, to JSONL")
    common(p, jsonl_required=True)
    p.add_argument("--port", type=_arg_port, default=PORT_MOTOR,
                   help="RGM1 port (default %(default)s)")
    p.add_argument("--bind", default="0.0.0.0", help="local address (default %(default)s)")
    p.add_argument("--plant-timeout-ms", type=_arg_float, default=None,
                   help="shorten the plant timeout (default: the spec's watchdog_timeout_ms)")
    p.add_argument("--confirm-gap-ms", type=_arg_float, default=None,
                   help="gap confirmation threshold (default: plant timeout / 2)")
    p.add_argument("--substep-ms", type=_arg_float, default=20.0,
                   help="plant substep (default %(default)s)")
    p.add_argument("--status", type=_arg_float, default=0.0, metavar="S",
                   help="print a MON status line every S s (default 0: off)")
    return ap


def _make(args):
    if args.role == "proposer":
        return Proposer(args.qnx_ip, port=args.port, decision_port=args.decision_port,
                        bind=args.bind, vx=args.vx, vy=args.vy, wz=args.wz, hz=args.hz,
                        source=args.source, target=args.target, seq_start=args.seq_start)
    if args.role == "range":
        return RangeSender(args.qnx_ip, port=args.port, hz=args.hz, range_m=args.range,
                           pose=args.pose)
    timeout = rg.plant_timeout_ms(None, args.plant_timeout_ms)
    if args.status < 0 or not math.isfinite(args.status):
        raise ValueError("--status must be >= 0")
    return Monitor.open(args.qnx_ip, port=args.port, bind=args.bind, timeout_ms=timeout,
                        confirm_gap_ms=args.confirm_gap_ms, substep_s=args.substep_ms / 1000.0,
                        status_s=args.status)


def _install_signals(flag):
    def stop(signum, _frame):
        flag.set(signum)

    def mark(_signum, _frame):
        flag.marks += 1

    for name in ("SIGTERM", "SIGINT", "SIGHUP"):
        sig = getattr(signal, name, None)
        if sig is None:
            continue
        if name != "SIGTERM" and signal.getsignal(sig) == signal.SIG_IGN:
            continue    # nohup, or a background job of a script: keep ignoring it
        signal.signal(sig, stop)
    if hasattr(signal, "SIGUSR1"):
        signal.signal(signal.SIGUSR1, mark)


def _say(line):
    try:
        print(line, flush=True)
    except (OSError, ValueError):
        pass


def main(argv=None):
    args = build_parser().parse_args(argv)
    flag = StopFlag()
    _install_signals(flag)
    try:
        obj = _make(args)
    except (OSError, ValueError) as e:
        print("gate_drive.py %s: %s" % (args.role, e), file=sys.stderr)
        _say(format_line(SUMMARY_PREFIX, args.role, {"why": "setup", "error": _errname(e)}))
        return 2
    if args.jsonl:
        try:
            obj.writer = JsonlWriter(args.jsonl)
        except OSError as e:
            print("gate_drive.py %s: %s" % (args.role, e), file=sys.stderr)
            obj.close()
            _say(format_line(SUMMARY_PREFIX, args.role, {"why": "setup", "error": _errname(e)}))
            return 2
    obj.argv = list(sys.argv) if argv is None else ["gate_drive.py"] + list(argv)
    _say(obj.start_line(args.seconds))
    why = "error"
    try:
        if args.role == "range":
            why = obj.run(args.seconds, flag, steps=args.step)
        else:
            why = obj.run(args.seconds, flag)
    except Exception as e:    # the summary line still comes, with why=error
        traceback.print_exc()
        obj.error = _errname(e)
        if obj.t0 is not None:
            obj.elapsed = time.monotonic() - obj.t0
    if why == "stop":
        why = "signal"
    obj.why = why
    if flag.signum:
        try:
            obj.signal = signal.Signals(flag.signum).name
        except ValueError:
            obj.signal = str(flag.signum)
    try:
        obj.finish()
    except Exception as e:
        traceback.print_exc()
        obj.why, obj.error = "error", obj.error or _errname(e)
    _say(obj.summary_line())
    return 0 if obj.why in ("seconds", "signal") else 1


if __name__ == "__main__":
    sys.exit(main())
