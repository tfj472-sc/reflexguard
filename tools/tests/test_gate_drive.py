"""Tests of tools/gate_drive.py, the VM drivers of the rg_gate target runs (docs/rg-gate.md sections 1, 6 and 11).

Run:  python3 -m unittest discover -s tools/tests -p 'test_gate_drive.py' -v     (repo root)

- The monitor's records are tested on a bare rg_bridge.MotorStream fed with ingest() and stepped
  with synthetic times, so no assertion there depends on how fast or loaded this machine is.
- Process tests run gate_drive.py roles (sys.executable) against fake peers on 127.0.0.1 with
  OS-assigned ports only (never 47800-47804), and stop only the processes they started, by PID.
  Their deadlines are hang guards. The only timing they judge is what a role does by
  construction: a 1 s SIGSTOP leaves a gap of at least 0.5 s, and no catch-up burst follows it
  (judged on the proposer's own t_sent stamps, not on arrival times).
- The summary keys and the JSONL record keys are the contract with tools/gate_test.sh and
  tools/reaction_test.py: they are listed here, in order, and must appear in the module docstring.
"""
import dataclasses
import json
import math
import os
import re
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
ROOT = os.path.dirname(TOOLS)
sys.path.insert(0, TOOLS)
sys.path.insert(0, os.path.join(ROOT, "bridge"))
import gate_drive as gd  # noqa: E402
import rg_bridge as rg  # noqa: E402

GD = os.path.join(TOOLS, "gate_drive.py")
LO = "127.0.0.1"
SRC = "10.11.12.13"          # QNX_IP of the MotorStream record tests
WAIT_S = 20.0                # hang guard for every process interaction
F32_03 = rg.f32(0.3)

PROPOSER_KEYS = ["why", "signal", "elapsed_s", "sent", "send_err", "seq_first", "seq_last",
                 "decisions", "answered", "unanswered", "dec_dup", "dec_unknown", "dec_bad",
                 "dec_src", "rx_err", "accept", "clamp", "reject", "stop", "reason_hist",
                 "send_gap_max_ms", "send_lag_max_ms", "send_late", "marks", "error"]
RANGE_KEYS = ["why", "signal", "elapsed_s", "sent", "send_err", "steps", "once", "last",
              "send_gap_max_ms", "send_lag_max_ms", "send_late", "marks", "error"]
MONITOR_OWN_KEYS = ["dg_live", "dg_live_pass", "dg_pass_nonzero", "dg_latched", "dg_urgent",
                    "dg_final", "dg_unconfirmed", "epochs", "first_epoch", "last_epoch", "edges",
                    "latch_edges", "unlatch_edges", "moving_substeps", "rx_gap_max_ms",
                    "substep_late", "substep_lag_max_ms", "last_state", "last_out", "last_latch",
                    "latch_hist", "out_hist", "why_hist", "marks", "error"]
MONITOR_KEYS = ["why", "signal", "elapsed_s"] + list(rg.MOTOR_COUNTERS) + MONITOR_OWN_KEYS

RECORD_KEYS = {
    "start": ["type", "schema", "role", "t", "t_run", "wall", "pid", "argv", "seconds", "python",
              "loadavg", "commit", "sha256", "label", "config"],
    "mark": ["type", "t", "n"],
    "prop": ["type", "t", "seq", "t_sent_ns", "vx", "vy", "wz", "ok"],
    "dec": ["type", "t", "seq", "decision", "reason", "applied_vx", "applied_vy", "applied_wz",
            "applied_vx_bits", "applied_vy_bits", "applied_wz_bits", "range_m", "decide_ns",
            "t_decided_ns", "ours", "dup"],
    "step": ["type", "t", "n", "spec", "kind", "range_m", "sent"],
    "dg": ["type", "t", "i", "boot_epoch", "pub_seq", "gate_tick", "state", "out_reason",
           "latch_reason", "fresh", "frame_flags", "frame_flag_names", "vx", "vy", "wz",
           "vx_bits", "vy_bits", "wz_bits", "valid_for_us", "frame_cycle", "dec_seq", "range_m",
           "range_age", "writer_epoch", "guard_misses", "ticks_since_frame", "pub_kind",
           "latches", "pass_nonzero", "gap_ms", "confirmed"],
    "edge": ["type", "t", "i", "boot_epoch", "pub_seq", "gate_tick", "state", "out_reason",
             "latch_reason", "prev", "latch_edge", "unlatch_edge"],
    "sub": ["type", "t", "k", "lag_ms", "applied", "why", "vx", "vy", "wz", "boot_epoch",
            "pub_seq", "age_ms"],
}


def _reject_constant(name):
    raise ValueError("non-strict JSON constant %s" % name)


def strict_loads(line):
    """json.loads that refuses NaN/Infinity (the files must be strict JSON)."""
    return json.loads(line, parse_constant=_reject_constant)


def read_records(path, polling=False):
    """Every record of a JSONL file. polling=True (the writer may still be running): a last
    line without its newline is not complete yet and is left out."""
    with open(path, encoding="utf-8") as fh:
        text = fh.read()
    lines = text.split("\n")
    if polling or not text.endswith("\n"):
        if not polling:
            raise AssertionError("JSONL does not end with a newline: %r" % lines[-1][-80:])
        lines = lines[:-1]
    return [strict_loads(line) for line in lines if line.strip()]


def bits(x):
    return "%08x" % struct.unpack("<I", struct.pack("<f", x))[0]


def wait_for(cond, timeout=WAIT_S, step=0.01):
    end = time.monotonic() + timeout
    while not cond():
        if time.monotonic() > end:
            return cond()
        time.sleep(step)
    return True


def by_type(recs, rtype):
    return [r for r in recs if r["type"] == rtype]


def live(seq, epoch=7, vx=0.5, valid_for_us=40000, **kw):
    return rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS, latch_reason=rg.LATCH_NONE,
                         boot_epoch=epoch, pub_seq=seq, vx=vx, valid_for_us=valid_for_us,
                         frame_flags=rg.GATE_F_HELD, **kw)


def latched(seq, epoch=7, reason=rg.LATCH_START, **kw):
    return rg.MotorFrame(state=rg.GATE_LATCHED, out_reason=rg.OUT_LATCHED, latch_reason=reason,
                         boot_epoch=epoch, pub_seq=seq, **kw)


def expected_dg(m):
    """The MotorFrame part of a dg record, from the frame that was sent."""
    out = {}
    for f in dataclasses.fields(rg.MotorFrame):
        v = getattr(m, f.name)
        if f.name == "state":
            v = rg.GATE_STATE_NAMES.get(v, str(v))
        elif f.name == "out_reason":
            v = rg.OUT_NAMES.get(v, str(v))
        elif f.name == "latch_reason":
            v = rg.LATCH_NAMES.get(v, str(v))
        elif f.name == "pub_kind":
            v = rg.PUB_KIND_NAMES.get(v, str(v))
        elif f.name in ("vx", "vy", "wz", "range_m"):
            v = gd.jnum(rg.f32(v))
        out[f.name] = v
    for c in ("vx", "vy", "wz"):
        out[c + "_bits"] = bits(getattr(m, c))
    return out


class ListWriter:
    """A JsonlWriter stand-in that keeps the records (after a strict JSON round trip)."""

    def __init__(self):
        self.recs = []
        self.closed = False

    def write(self, rec):
        self.recs.append(strict_loads(json.dumps(rec, allow_nan=False)))

    def flush(self):
        pass

    def close(self):
        self.closed = True


# ------------------------------------------------------------------------- fake peers
class FakeGuard:
    """rg_guardd's proposal port on 127.0.0.1: decodes every proposal and answers it to the
    sender's address (the real guard answers on 47801 of that address) with
    reference_decide() at range 3.0 m and pose (1, 5), judged at the proposal's own t_sent
    (age 0), so the answer does not depend on this machine's load. With extras=True it also
    sends, after the first answer, one garbage datagram, a decision for a seq the proposer
    never sent and a duplicate of the first answer."""

    FOREIGN_SEQ = 7

    def __init__(self, extras=False):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((LO, 0))
        self.sock.settimeout(0.1)
        self.port = self.sock.getsockname()[1]
        self.extras = extras
        self.got = []            # (rx monotonic, raw bytes, Proposal or None, addr)
        self.cv = threading.Condition()
        self._stop = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        first = True
        while not self._stop:
            try:
                data, addr = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                return
            rx = time.monotonic()
            try:
                p = rg.unpack_proposal(data)
            except rg.BridgeError:
                p = None
            if p is not None:
                d = rg.reference_decide(data, 3.0, p.t_sent_ns, robot_xy=(1.0, 5.0))
                raw = rg.pack_decision(d)
                self.sock.sendto(raw, addr)
                if self.extras and first:
                    first = False
                    self.sock.sendto(b"not a decision", addr)
                    foreign = rg.Decision(seq=self.FOREIGN_SEQ, decision=rg.ACCEPT, reason=rg.R_OK,
                                          applied_vx=0.25, range_m=3.0, t_decided_ns=1)
                    self.sock.sendto(rg.pack_decision(foreign), addr)
                    self.sock.sendto(raw, addr)
            with self.cv:
                self.got.append((rx, data, p, addr))
                self.cv.notify_all()

    def count(self):
        with self.cv:
            return len(self.got)

    def wait(self, n, timeout=WAIT_S):
        end = time.monotonic() + timeout
        with self.cv:
            while len(self.got) < n:
                left = end - time.monotonic()
                if left <= 0:
                    break
                self.cv.wait(left)
            return len(self.got)

    def close(self):
        self._stop = True
        self.thread.join(WAIT_S)
        self.sock.close()


class FakeSensor:
    """rg_guardd's sensor port on 127.0.0.1: keeps every datagram with its arrival time."""

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((LO, 0))
        self.sock.settimeout(0.1)
        self.port = self.sock.getsockname()[1]
        self.got = []            # (rx, raw)
        self.lock = threading.Lock()
        self._stop = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while not self._stop:
            try:
                data, _ = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                return
            with self.lock:
                self.got.append((time.monotonic(), data))

    def samples(self):
        with self.lock:
            return list(self.got)

    def close(self):
        self._stop = True
        self.thread.join(WAIT_S)
        self.sock.close()


class RoleProcess:
    """One gate_drive.py role started by this test (stopped only by PID, at the latest in the
    test's cleanup). Its stdout lines are collected by a reader thread."""

    def __init__(self, testcase, role, *args):
        self.err = tempfile.TemporaryFile(mode="w+")
        self.proc = subprocess.Popen([sys.executable, GD, role] + [str(a) for a in args],
                                     stdout=subprocess.PIPE, stderr=self.err,
                                     stdin=subprocess.DEVNULL, text=True)
        self.lines = []
        self.cv = threading.Condition()
        self.eof = False
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()
        testcase.addCleanup(self.reap)

    def _read(self):
        for line in self.proc.stdout:
            with self.cv:
                self.lines.append(line.rstrip("\n"))
                self.cv.notify_all()
        with self.cv:
            self.eof = True
            self.cv.notify_all()

    def start(self, timeout=WAIT_S):
        """The GATE_DRIVE_START fields, or None if the role ended (or hung) before it."""
        end = time.monotonic() + timeout
        with self.cv:
            while True:
                for ln in self.lines:
                    if ln.startswith(gd.START_PREFIX + " "):
                        return gd.parse_line(ln)[2]
                left = end - time.monotonic()
                if self.eof or left <= 0:
                    return None
                self.cv.wait(left)

    def send(self, sig):
        self.proc.send_signal(sig)

    def finish(self, sig=None, timeout=WAIT_S):
        if sig is not None and self.proc.poll() is None:
            self.proc.send_signal(sig)
        rc = self.proc.wait(timeout)
        self.reader.join(timeout)
        return rc

    def summary(self, testcase=None):
        """The fields of the last GATE_DRIVE line (and it must be the last line of stdout)."""
        with self.cv:
            lines = list(self.lines)
        found = [ln for ln in lines if ln.startswith(gd.SUMMARY_PREFIX + " ")]
        if testcase is not None:
            testcase.assertTrue(found, "no summary line; stdout=%r stderr=%r" % (lines, self.stderr()))
            testcase.assertEqual(lines[-1], found[-1], "the summary must be the last line")
        return gd.parse_line(found[-1])[2] if found else None

    def stderr(self):
        self.err.seek(0)
        return self.err.read()

    def reap(self):
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait(WAIT_S)
        self.reader.join(WAIT_S)
        self.proc.stdout.close()
        self.err.close()


class TempDirCase(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory(prefix="gate_drive_")
        self.addCleanup(self._tmp.cleanup)
        self.dir = self._tmp.name

    def path(self, name):
        return os.path.join(self.dir, name)

    def assertTimeOrdered(self, recs):
        ts = [r["t"] for r in recs]
        bad = [(a, b) for a, b in zip(ts, ts[1:]) if b < a]
        self.assertEqual(bad, [], "records out of time order")

    def assertRecordKeys(self, recs, end_keys=None):
        """Every record's keys, in order; an end record has "type", "t", "wall" and the role's
        summary keys."""
        for r in recs:
            if r["type"] == "end":
                if end_keys is not None:
                    self.assertEqual(list(r), ["type", "t", "wall"] + end_keys)
            else:
                self.assertEqual(list(r), RECORD_KEYS[r["type"]], r["type"])


# ------------------------------------------------------------------------- pure parts
class PacerTests(unittest.TestCase):
    def test_steady_schedule(self):
        p = gd.Pacer(0.05, 10.0)
        self.assertTrue(p.due(10.0))
        for k in range(20):
            now = 10.0 + 0.05 * k + 0.001
            self.assertTrue(p.due(now))
            p.done(now)
            self.assertFalse(p.due(now))
        self.assertEqual(p.late, 0)
        self.assertAlmostEqual(p.lag_max, 0.001, places=9)

    def test_a_stall_reanchors_instead_of_bursting(self):
        p = gd.Pacer(0.05, 0.0)
        p.done(0.0)
        now = 1.0                       # a 1 s stop: 19 slots missed
        self.assertTrue(p.due(now))
        p.done(now)
        self.assertEqual(p.late, 1)
        self.assertFalse(p.due(now))
        self.assertFalse(p.due(now + 0.049))
        self.assertTrue(p.due(now + 0.05))
        self.assertAlmostEqual(p.lag_max, 0.95, places=9)

    def test_restart_makes_the_next_send_due_now(self):
        p = gd.Pacer(0.02, 0.0)
        p.done(0.0)
        self.assertFalse(p.due(0.005))
        p.restart(0.005)
        self.assertTrue(p.due(0.005))
        self.assertEqual(p.wait(0.004), 0.001)


class StepTests(unittest.TestCase):
    def test_valid_steps(self):
        s = gd.parse_step("1.5:0.4")
        self.assertEqual((s.t, s.kind, s.range_m, s.text), (1.5, "set", rg.f32(0.4), "1.5:0.4"))
        self.assertEqual(gd.parse_step("2:off")[:3], (2.0, "off", None))
        s = gd.parse_step("0:once:0.401")
        self.assertEqual((s.t, s.kind, s.range_m), (0.0, "once", rg.f32(0.401)))
        self.assertTrue(math.isnan(gd.parse_step("3:nan").range_m))       # an invalid range is
        self.assertEqual(gd.parse_step("3:-1").range_m, -1.0)             # the guard's to judge
        self.assertEqual(gd.parse_step("3:inf").range_m, float("inf"))

    def test_invalid_steps(self):
        for bad in ("", "1", "x:1", "-1:0.4", "nan:1", "inf:1", "1:", "1:once:", "1:foo",
                    "1:once:off", "1:1e39"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                gd.parse_step(bad)


class LineFormatTests(unittest.TestCase):
    def test_round_trip(self):
        line = gd.format_line(gd.SUMMARY_PREFIX, "monitor", {
            "why": "seconds", "n": 3, "x": 2.5, "none": None, "h": {"START": 4, "LEASE": 1},
            "empty": {}, "flag": True, "text": "a b\tc", "nan": float("nan")})
        self.assertEqual(line, "GATE_DRIVE monitor why=seconds n=3 x=2.500 none=- "
                               "h=START:4,LEASE:1 empty=- flag=1 text=a_b_c nan=nan")
        prefix, role, f = gd.parse_line(line)
        self.assertEqual((prefix, role), ("GATE_DRIVE", "monitor"))
        self.assertEqual(f["x"], "2.500")
        self.assertEqual(gd.parse_hist(f["h"]), {"START": 4, "LEASE": 1})
        self.assertEqual(gd.parse_hist(f["empty"]), {})

    def test_other_lines_are_not_parsed(self):
        self.assertIsNone(gd.parse_line("MON t=1.00 drive -"))
        self.assertIsNone(gd.parse_line("GATE_DRIVEX monitor a=1"))
        self.assertIsNone(gd.parse_line(""))
        self.assertEqual(gd.parse_line("GATE_DRIVE_START range pid=1")[:2],
                         ("GATE_DRIVE_START", "range"))

    def test_helpers(self):
        self.assertEqual(gd.jnum(float("nan")), "nan")
        self.assertEqual(gd.jnum(float("-inf")), "-inf")
        self.assertEqual(gd.jnum(1.5), 1.5)
        self.assertEqual(gd.f32_bits(-0.0), "80000000")
        self.assertEqual(gd.f32_bits(F32_03), "3e99999a")
        self.assertEqual(gd.flag_names(rg.GATE_F_HELD | rg.GATE_F_ZONE_ZERO), "HELD|ZONE_ZERO")
        self.assertEqual(gd.flag_names(0), "")
        self.assertEqual(gd.flag_names(rg.GATE_F_FINAL | 0x0100), "FINAL|0x0100")
        for _ in range(3):
            s = gd.auto_seq_start()
            self.assertTrue(1 <= s <= 0x40000000)


class ContractTests(unittest.TestCase):
    """The keys other tools parse: in this order, and each one named in the module docstring."""

    def word_in_doc(self, word):
        return re.search(r"(?<![\w])%s(?![\w])" % re.escape(word), gd.__doc__) is not None

    def test_documented_keys(self):
        for k in PROPOSER_KEYS + RANGE_KEYS + MONITOR_OWN_KEYS:
            self.assertTrue(self.word_in_doc(k), "summary key %r not in the docstring" % k)
        for rtype, keys in RECORD_KEYS.items():
            self.assertTrue(self.word_in_doc(rtype), rtype)
            for k in keys:
                self.assertTrue(self.word_in_doc(k), "%s key %r not in the docstring" % (rtype, k))

    def test_dg_records_carry_every_motor_frame_field(self):
        names = [f.name for f in dataclasses.fields(rg.MotorFrame)]
        self.assertEqual(sorted(k for k in RECORD_KEYS["dg"] if k in names), sorted(names))
        self.assertEqual(RECORD_KEYS["dg"][3:6], ["boot_epoch", "pub_seq", "gate_tick"])

    def test_summary_key_order(self):
        stream = rg.MotorStream(SRC, timeout_ms=50, keep=16)
        self.assertEqual(list(gd.Monitor(stream, writer=ListWriter()).summary()), MONITOR_KEYS)
        p = gd.Proposer(LO, port=9, decision_port=0, bind=LO, seq_start=1)
        self.addCleanup(p.close)
        self.assertEqual(list(p.summary()), PROPOSER_KEYS)
        r = gd.RangeSender(LO, port=9)
        self.addCleanup(r.close)
        self.assertEqual(list(r.summary()), RANGE_KEYS)


# ------------------------------------------------------------------------- monitor records
class MonitorRecordTests(unittest.TestCase):
    """The monitor on a bare MotorStream: synthetic arrival times, explicit plant `now`."""

    def setUp(self):
        self.stream = rg.MotorStream(SRC, timeout_ms=50, keep=1000)   # confirm_gap = 25 ms
        self.w = ListWriter()
        self.mon = gd.Monitor(self.stream, writer=self.w)
        self.sent = []

    def ing(self, rx, m):
        self.sent.append(m)
        verdict = self.stream.ingest(rg.pack_motor(m), SRC, rx)
        self.assertIn(verdict, ("new", "switch"))

    def step(self, now, plant_now=None, **kw):
        return self.mon.step(now, plant_now=now if plant_now is None else plant_now, **kw)

    def scenario(self):
        nan = float("nan")
        self.ing(1.000, latched(1))
        self.step(1.005)                                  # LATCHED
        self.ing(1.010, live(2))
        self.ing(1.020, live(3))
        self.step(1.025)                                  # PASS, age 5 ms
        self.ing(1.030, live(4))
        self.step(1.028, plant_now=1.031)                 # evaluates seq 4; its dg line comes later
        self.ing(1.040, live(5))
        self.ing(1.070, live(6))                          # 30 ms gap > confirm_gap: unconfirmed
        self.step(1.075)                                  # UNCONFIRMED
        self.ing(1.080, live(7))
        self.step(1.085)                                  # PASS
        self.step(1.125)                                  # 45 ms > valid_for 40 ms
        self.step(1.131)                                  # 51 ms > plant timeout 50 ms
        self.ing(1.140, latched(8, reason=rg.LATCH_CLOSE_ABRUPT))
        self.step(1.145)                                  # LATCHED
        self.ing(1.300, latched(1, epoch=9))              # gate restart: new boot_epoch
        self.ing(1.310, live(2, epoch=9, vx=nan, range_m=nan))
        self.step(1.315)                                  # NONFINITE
        self.mon.mark()
        self.step(1.320, stop=threading.Event())          # NONFINITE, after a mark record
        self.mon.finish()

    def test_records(self):
        self.scenario()
        recs = self.w.recs
        body = [r for r in recs if r["type"] != "end"]
        TempDirCase.assertRecordKeys(self, body)
        TempDirCase.assertTimeOrdered(self, body)
        self.assertEqual([r["type"] for r in recs][-1], "end")
        self.assertTrue(self.w.closed)

        dgs = by_type(recs, "dg")
        self.assertEqual([d["i"] for d in dgs], list(range(10)))
        for d, m in zip(dgs, self.sent):
            for k, v in expected_dg(m).items():
                self.assertEqual(d[k], v, (d["i"], k))
        self.assertEqual([d["t"] for d in dgs], [1.0, 1.01, 1.02, 1.03, 1.04, 1.07, 1.08, 1.14, 1.3, 1.31])
        self.assertEqual([d["confirmed"] for d in dgs],
                         [False, True, True, True, True, False, True, False, False, True])
        self.assertEqual([d["gap_ms"] for d in dgs],
                         [None, 10.0, 10.0, 10.0, 10.0, 30.0, 10.0, 60.0, 160.0, 10.0])
        self.assertEqual([d["pass_nonzero"] for d in dgs],
                         [False, True, True, True, True, True, True, False, False, True])
        self.assertEqual(dgs[9]["vx"], "nan")
        self.assertEqual(dgs[9]["range_m"], "nan")
        self.assertEqual(dgs[9]["vx_bits"], bits(float("nan")))
        self.assertEqual(dgs[0]["frame_flag_names"], "")
        self.assertEqual(dgs[1]["frame_flag_names"], "HELD")

        edges = by_type(recs, "edge")
        self.assertEqual([e["i"] for e in edges], [0, 1, 7, 8, 9])
        self.assertIsNone(edges[0]["prev"])
        self.assertEqual([(e["state"], e["latch_reason"], e["latch_edge"], e["unlatch_edge"])
                          for e in edges],
                         [("LATCHED", "START", False, False), ("LIVE", "NONE", False, True),
                          ("LATCHED", "CLOSE_ABRUPT", True, False),
                          ("LATCHED", "START", False, False), ("LIVE", "NONE", False, True)])
        self.assertEqual(edges[2]["prev"], {"t": 1.08, "i": 6, "boot_epoch": 7, "pub_seq": 7,
                                            "gate_tick": 0, "state": "LIVE", "out_reason": "PASS",
                                            "latch_reason": "NONE"})
        self.assertEqual(edges[3]["prev"]["boot_epoch"], 7)
        self.assertEqual(edges[3]["boot_epoch"], 9)

        subs = by_type(recs, "sub")
        self.assertEqual([s["k"] for s in subs], list(range(10)))
        self.assertEqual([s["why"] for s in subs],
                         ["LATCHED", "PASS", "PASS", "UNCONFIRMED", "PASS", "VALID_EXPIRED",
                          "TIMEOUT", "LATCHED", "NONFINITE", "NONFINITE"])
        self.assertEqual([s["pub_seq"] for s in subs], [1, 3, 4, 6, 7, 7, 7, 8, 2, 2])
        self.assertEqual([s["age_ms"] for s in subs],
                         [5.0, 5.0, 1.0, 5.0, 5.0, 45.0, 51.0, 5.0, 5.0, 10.0])
        for s in subs:
            self.assertEqual(s["applied"], s["why"] == "PASS")
            if s["applied"]:
                self.assertEqual((s["vx"], s["vy"], s["wz"]), (rg.f32(0.5), 0.0, 0.0))
            else:
                self.assertEqual((s["vx"], s["vy"], s["wz"]), (0.0, 0.0, 0.0))

        # the sub that evaluated seq 4 is written before seq 4's dg line (t order)
        order = [(r["type"], r.get("pub_seq")) for r in recs if r["type"] in ("dg", "sub")]
        self.assertLess(order.index(("sub", 4)), order.index(("dg", 4)))
        marks = by_type(recs, "mark")
        self.assertEqual(marks, [{"type": "mark", "t": 1.32, "n": 1}])
        self.assertEqual(recs.index(marks[0]) + 1, recs.index(subs[-1]))

    def test_summary_counts(self):
        self.scenario()
        s = self.mon.summary()
        self.assertEqual(list(s), MONITOR_KEYS)
        c = self.stream.counters()
        for k in rg.MOTOR_COUNTERS:
            self.assertEqual(s[k], c[k], k)
        self.assertEqual(s["dg_unconfirmed"], s["motor_unconfirmed"])
        self.assertEqual(s["motor_unconfirmed"], 4)
        self.assertEqual((s["dg_live"], s["dg_live_pass"], s["dg_pass_nonzero"], s["dg_latched"]),
                         (7, 7, 7, 3))
        self.assertEqual((s["epochs"], s["first_epoch"], s["last_epoch"]), (2, 7, 9))
        self.assertEqual((s["edges"], s["latch_edges"], s["unlatch_edges"]), (5, 1, 2))
        self.assertEqual(s["moving_substeps"], 3)
        self.assertEqual(s["rx_gap_max_ms"], 160.0)
        self.assertEqual((s["last_state"], s["last_out"], s["last_latch"]), ("LIVE", "PASS", "NONE"))
        self.assertEqual(s["latch_hist"], {"START": 2, "CLOSE_ABRUPT": 1})
        self.assertEqual(s["out_hist"], {"LATCHED": 3, "PASS": 7})
        self.assertEqual(s["why_hist"], {"LATCHED": 2, "PASS": 3, "UNCONFIRMED": 1,
                                         "VALID_EXPIRED": 1, "TIMEOUT": 1, "NONFINITE": 2})
        self.assertEqual(sum(s["why_hist"].values()), s["substeps"])
        self.assertEqual(s["pass_substeps"], 3)
        self.assertEqual((s["plant_valid_expired"], s["plant_timeouts"]), (1, 1))
        self.assertEqual(s["marks"], 1)
        end = by_type(self.w.recs, "end")[0]
        self.assertEqual(list(end)[3:], MONITOR_KEYS)
        self.assertEqual(end["why_hist"], s["why_hist"])

    def test_no_stream_yet(self):
        cmd = self.step(5.0)
        self.assertEqual(cmd.why, "NO_STREAM")
        sub = by_type(self.w.recs, "sub")[0]
        self.assertEqual((sub["boot_epoch"], sub["pub_seq"], sub["age_ms"]), (None, None, None))
        s = self.mon.summary()
        self.assertEqual((s["last_state"], s["first_epoch"], s["epochs"]), (None, None, 0))
        self.assertIn("last_state=- ", self.mon.summary_line())

    def test_history_queries(self):
        self.assertIsNone(self.mon.newest())
        for k in range(5):
            self.ing(2.0 + 0.01 * k, live(k + 1))
        self.step(2.05)
        self.assertEqual(self.mon.dg_count(), 5)
        self.assertEqual(self.mon.newest()["pub_seq"], 5)
        self.assertEqual([r["pub_seq"] for r in self.mon.dg_since(3)], [4, 5])
        self.assertEqual(self.mon.wait_dg(5, 0.0), 5)
        self.assertEqual(self.mon.wait_dg(6, 0.05), 5)


# ------------------------------------------------------------------------- proposer
class ProposerDatagramTests(unittest.TestCase):
    def setUp(self):
        self.w = ListWriter()
        self.p = gd.Proposer("10.0.0.5", port=9, decision_port=0, bind=LO, seq_start=100,
                             writer=self.w)
        self.addCleanup(self.p.close)

    def dec(self, seq, **kw):
        return rg.pack_decision(rg.Decision(seq=seq, decision=rg.ACCEPT, reason=rg.R_OK,
                                            applied_vx=F32_03, range_m=3.0, **kw))

    def test_counters_and_records(self):
        p = self.p
        p.seq = 104                                   # as if 100..104 were sent
        src = ("10.0.0.5", 47800)
        self.assertEqual(p.on_datagram(self.dec(100), ("10.0.0.6", 47800), 1.0), "src")
        self.assertEqual(p.on_datagram(b"short", src, 1.0), "bad")
        raw = self.dec(100)
        self.assertEqual(p.on_datagram(raw[:-1] + bytes([raw[-1] ^ 0x01]), src, 1.0), "bad")
        self.assertEqual(p.on_datagram(self.dec(101, t_decided_ns=5), src, 1.25), "dec")
        self.assertEqual(p.on_datagram(self.dec(101), src, 1.5), "dec")       # duplicate
        self.assertEqual(p.on_datagram(self.dec(99), src, 1.5), "dec")        # not ours
        self.assertEqual(p.on_datagram(self.dec(105), src, 1.5), "dec")       # not sent yet
        s = p.summary()
        self.assertEqual((s["dec_src"], s["dec_bad"], s["decisions"], s["dec_dup"],
                          s["dec_unknown"], s["answered"], s["accept"]), (1, 2, 4, 1, 2, 1, 4))
        decs = by_type(self.w.recs, "dec")
        self.assertEqual([(d["seq"], d["ours"], d["dup"]) for d in decs],
                         [(101, True, False), (101, True, True), (99, False, False),
                          (105, False, False)])
        self.assertEqual(list(decs[0]), RECORD_KEYS["dec"])
        self.assertEqual((decs[0]["t"], decs[0]["decision"], decs[0]["reason"],
                          decs[0]["applied_vx_bits"], decs[0]["t_decided_ns"]),
                         (1.25, "ACCEPT", "OK", "3e99999a", 5))

    def test_validation(self):
        for kw in ({"hz": 0}, {"hz": 1000}, {"vx": float("nan")}, {"source": 256},
                   {"seq_start": 0}, {"target": (1e39, 0.0)}):
            with self.subTest(**{k: repr(v) for k, v in kw.items()}), self.assertRaises(ValueError):
                gd.Proposer(LO, port=9, decision_port=0, bind=LO, **kw).close()
        with self.assertRaises(ValueError):
            gd.Proposer("localhost", decision_port=0, bind=LO)


class ProposerProcessTests(TempDirCase):
    def test_end_to_end(self):
        guard = FakeGuard(extras=True)
        self.addCleanup(guard.close)
        jl = self.path("prop.jsonl")
        rp = RoleProcess(self, "proposer", "--qnx-ip", LO, "--bind", LO, "--port", guard.port,
                         "--decision-port", 0, "--seq-start", 1000, "--seconds", 1.5,
                         "--jsonl", jl)
        st = rp.start()
        self.assertIsNotNone(st, rp.stderr())
        self.assertEqual((st["qnx_ip"], st["port"], st["bind"], st["seq_start"], st["hz"]),
                         (LO, str(guard.port), LO, "1000", "20.0"))
        dport = int(st["decision_port"])
        self.assertNotEqual(dport, 0)
        self.assertEqual(rp.finish(), 0, rp.stderr())
        s = rp.summary(self)
        self.assertEqual(list(s), PROPOSER_KEYS)
        self.assertEqual((s["why"], s["signal"], s["error"]), ("seconds", "-", "-"))
        sent = int(s["sent"])
        self.assertGreaterEqual(sent, 2)
        self.assertEqual((s["send_err"], s["seq_first"], s["seq_last"]),
                         ("0", "1000", str(999 + sent)))
        self.assertEqual((s["dec_bad"], s["dec_unknown"], s["dec_dup"], s["dec_src"]),
                         ("1", "1", "1", "0"))
        answered = int(s["answered"])
        self.assertGreaterEqual(answered, 1)
        self.assertEqual(int(s["decisions"]), answered + 2)
        self.assertEqual(int(s["unanswered"]), sent - answered)
        self.assertEqual(s["accept"], s["decisions"])
        self.assertEqual(gd.parse_hist(s["reason_hist"]), {"OK": int(s["decisions"])})

        # what the guard got: every proposal, unsigned, as configured, sent from the decision port
        self.assertEqual(guard.wait(sent, 5.0), sent)
        props = [g[2] for g in guard.got]
        self.assertTrue(all(p is not None for p in props))
        self.assertEqual([p.seq for p in props], list(range(1000, 1000 + sent)))
        for (rx, raw, p, addr) in guard.got:
            self.assertEqual(raw[48:60], b"\0" * 12)          # no key id, no auth flag, no tag
            self.assertEqual((p.vx, p.vy, p.wz, p.source, p.flags, p.contract_id),
                             (F32_03, 0.0, 0.0, rg.SRC_PLANNER, 0, 1))
            self.assertEqual((p.target_x_m, p.target_y_m), (1.0, 5.0))
            self.assertEqual(addr, (LO, dport))
            self.assertEqual(rg.effective_source(raw, {}, require_auth=False), rg.SRC_PLANNER)

        recs = read_records(jl)
        self.assertRecordKeys(recs, PROPOSER_KEYS)
        self.assertTimeOrdered(recs)
        self.assertEqual((recs[0]["type"], recs[-1]["type"]), ("start", "end"))
        start = recs[0]
        self.assertEqual((start["schema"], start["role"], start["seconds"]), (1, "proposer", 1.5))
        self.assertEqual(start["config"]["decision_port"], dport)
        self.assertEqual(start["config"]["vx"], F32_03)
        self.assertIn("not WCET", start["label"])
        self.assertEqual(sorted(start["sha256"]), ["gate_drive.py", "rg_bridge.py"])
        self.assertLessEqual(start["t"], start["t_run"])
        prop = by_type(recs, "prop")
        self.assertEqual([r["seq"] for r in prop], [p.seq for p in props])
        self.assertEqual([r["t_sent_ns"] for r in prop], [p.t_sent_ns for p in props])
        self.assertTrue(all(r["ok"] for r in prop))
        decs = by_type(recs, "dec")
        self.assertEqual(len(decs), int(s["decisions"]))
        ours = [d for d in decs if d["ours"] and not d["dup"]]
        self.assertEqual(len(ours), answered)
        for d in ours:
            self.assertEqual((d["decision"], d["reason"], d["applied_vx_bits"]),
                             ("ACCEPT", "OK", "3e99999a"))
        end = recs[-1]
        self.assertEqual(end["sent"], sent)
        self.assertEqual(end["reason_hist"], {"OK": int(s["decisions"])})

    def test_sigstop_sigcont_sigusr1_sigterm(self):
        guard = FakeGuard()
        self.addCleanup(guard.close)
        jl = self.path("prop.jsonl")
        rp = RoleProcess(self, "proposer", "--qnx-ip", LO, "--bind", LO, "--port", guard.port,
                         "--decision-port", 0, "--seconds", 30, "--jsonl", jl)
        self.assertIsNotNone(rp.start(), rp.stderr())
        self.assertGreaterEqual(guard.wait(4), 4)

        # the proposer's own send stamps are CLOCK_MONOTONIC, which this process shares with it
        # (Apple's Python 3.9 starts time.monotonic_ns() at 0 in every process)
        def t_sent():
            with guard.cv:
                return [g[2].t_sent_ns for g in guard.got]

        t_stop = rg.mono_ns()
        rp.send(signal.SIGSTOP)
        time.sleep(1.0)
        t_cont = rg.mono_ns()
        rp.send(signal.SIGCONT)
        self.assertTrue(wait_for(lambda: sum(t >= t_cont for t in t_sent()) >= 6))
        rp.send(signal.SIGUSR1)
        self.assertTrue(wait_for(lambda: any(r["type"] == "mark"
                                             for r in read_records(jl, polling=True))))
        self.assertEqual(rp.finish(signal.SIGTERM), 0, rp.stderr())
        s = rp.summary(self)
        self.assertEqual((s["why"], s["signal"], s["marks"]), ("signal", "SIGTERM", "1"))
        self.assertGreaterEqual(float(s["send_gap_max_ms"]), 500.0)
        self.assertGreaterEqual(int(s["send_late"]), 1)

        ts = t_sent()
        margin = 50_000_000     # SIGSTOP takes effect a little after kill() returns
        self.assertEqual([t for t in ts if t_stop + margin < t < t_cont], [],
                         "a stopped proposer sent")
        before = max(t for t in ts if t <= t_stop + margin)
        after = min(t for t in ts if t >= t_cont)
        self.assertGreaterEqual(after - before, 500_000_000, "the stop must show as a gap")
        burst = [t for t in ts if after <= t < after + 100_000_000]
        self.assertLessEqual(len(burst), 3, "a catch-up burst after SIGCONT")
        recs = read_records(jl)
        self.assertEqual(by_type(recs, "mark")[0]["n"], 1)
        self.assertEqual(recs[-1]["type"], "end")
        self.assertEqual(recs[-1]["signal"], "SIGTERM")


# ------------------------------------------------------------------------- range
class RangeProcessTests(TempDirCase):
    def test_script(self):
        sensor = FakeSensor()
        self.addCleanup(sensor.close)
        jl = self.path("range.jsonl")
        rp = RoleProcess(self, "range", "--qnx-ip", LO, "--port", sensor.port, "--pose", "1.5,4.5",
                         "--step", "0.4:0.45", "--step", "0.8:once:0.401", "--step", "1.2:3.0",
                         "--step", "1.6:off", "--seconds", 2.0, "--jsonl", jl)
        st = rp.start()
        self.assertIsNotNone(st, rp.stderr())
        self.assertEqual((st["range_m"], st["pose"], st["hz"]), ("3.0", "1.5,4.5", "50.0"))
        self.assertEqual(rp.finish(), 0, rp.stderr())
        s = rp.summary(self)
        self.assertEqual(list(s), RANGE_KEYS)
        self.assertEqual((s["why"], s["steps"], s["once"], s["last"], s["send_err"]),
                         ("seconds", "4", "1", "off", "0"))
        sent = int(s["sent"])
        self.assertTrue(wait_for(lambda: len(sensor.samples()) >= sent, 5.0))
        got = sensor.samples()
        self.assertEqual(len(got), sent)
        vals = []
        for _, raw in got:
            self.assertEqual(len(raw), 12)
            r, x, y = struct.unpack("<fff", raw)
            self.assertEqual((x, y), (1.5, 4.5))
            vals.append(r)
        runs = []
        for v in vals:
            if runs and runs[-1][0] == v:
                runs[-1][1] += 1
            else:
                runs.append([v, 1])
        self.assertEqual([v for v, _ in runs], [3.0, rg.f32(0.45), rg.f32(0.401), 3.0])
        self.assertEqual(runs[2][1], 1, "once sends exactly one sample")

        recs = read_records(jl)
        self.assertRecordKeys(recs, RANGE_KEYS)
        self.assertTimeOrdered(recs)
        steps = by_type(recs, "step")
        self.assertEqual([(r["n"], r["kind"], r["spec"]) for r in steps],
                         [(1, "set", "0.4:0.45"), (2, "once", "0.8:once:0.401"),
                          (3, "set", "1.2:3.0"), (4, "off", "1.6:off")])
        self.assertEqual(steps[1]["range_m"], rg.f32(0.401))
        self.assertIsNone(steps[3]["range_m"])
        # exactly one sample between the once step and the next step; none after "off"
        self.assertEqual(steps[2]["sent"], steps[1]["sent"] + 1)
        self.assertEqual(steps[3]["sent"], sent)
        self.assertEqual(steps[0]["sent"], runs[0][1])


class RangeSenderLibraryTests(unittest.TestCase):
    def test_set_and_once_from_another_thread(self):
        sensor = FakeSensor()
        self.addCleanup(sensor.close)
        w = ListWriter()
        rs = gd.RangeSender(LO, port=sensor.port, hz=50, range_m=3.0, writer=w)
        stop = threading.Event()
        th = threading.Thread(target=rs.run, args=(30, stop))
        th.start()
        try:
            self.assertTrue(wait_for(lambda: len(sensor.samples()) >= 3))
            t_once = rs.once(0.401)
            self.assertIsNone(rs.value)
            time.sleep(0.15)
            n_quiet = rs.sent
            time.sleep(0.1)
            self.assertEqual(rs.sent, n_quiet, "silence after once() until set()")
            rs.set(0.401)
            self.assertTrue(wait_for(lambda: rs.sent >= n_quiet + 3))
            rs.set(None)
            n_off = rs.sent
            time.sleep(0.1)
            self.assertEqual(rs.sent, n_off)
        finally:
            stop.set()
            th.join(WAIT_S)
        self.assertEqual(rs.why, "stop")
        rs.finish()
        self.assertTrue(wait_for(lambda: len(sensor.samples()) >= rs.sent, 5.0))
        vals = [struct.unpack("<fff", raw)[0] for _, raw in sensor.samples()]
        i = vals.index(rg.f32(0.401))
        self.assertTrue(all(v == 3.0 for v in vals[:i]))
        self.assertTrue(all(v == rg.f32(0.401) for v in vals[i:]))
        self.assertEqual(len(vals), rs.sent)
        steps = by_type(w.recs, "step")
        self.assertEqual([r["kind"] for r in steps], ["once", "set", "off"])
        self.assertEqual(steps[0]["t"], round(t_once, 6))
        self.assertEqual(steps[1]["sent"], steps[0]["sent"] + 1)
        self.assertEqual(w.recs[-1]["type"], "end")
        self.assertEqual(w.recs[-1]["why"], "stop")


# ------------------------------------------------------------------------- monitor processes
class MonitorProcessTests(TempDirCase):
    def start_monitor(self, *extra, seconds=30):
        jl = self.path("mon.jsonl")
        rp = RoleProcess(self, "monitor", "--qnx-ip", LO, "--bind", LO, "--port", 0,
                         "--seconds", seconds, "--jsonl", jl, *extra)
        st = rp.start()
        self.assertIsNotNone(st, rp.stderr())
        return rp, st, jl

    def test_end_to_end(self):
        rp, st, jl = self.start_monitor()
        self.assertEqual((st["plant_timeout_ms"], st["confirm_gap_ms"], st["substep_ms"]),
                         ("50", "25.0", "20.0"))
        port = int(st["port"])
        self.assertNotEqual(port, 0)
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(tx.close)
        frames, seq = [], [0]

        def send(m):
            seq[0] += 1
            m.pub_seq = seq[0]
            m.gate_tick = seq[0]
            frames.append(m)
            tx.sendto(rg.pack_motor(m), (LO, port))
            time.sleep(0.005)

        for _ in range(10):
            send(latched(0, epoch=11))
        for k in range(60):
            send(live(0, epoch=11, vx=0.3, dec_seq=500 + k // 2, range_m=3.0, range_age=1,
                      ticks_since_frame=1))
        for _ in range(10):
            send(latched(0, epoch=11, reason=rg.LATCH_CLOSE_ABRUPT, pub_kind=rg.PUB_URGENT))
        time.sleep(0.3)                     # silence: the plant times out
        seq[0] = 0
        for _ in range(10):
            send(latched(0, epoch=12))
        self.assertTrue(wait_for(lambda: len(by_type(read_records(jl, polling=True), "dg")) >= 90),
                        "the monitor did not log every datagram")
        self.assertEqual(rp.finish(signal.SIGTERM), 0, rp.stderr())
        s = rp.summary(self)
        self.assertEqual(list(s), MONITOR_KEYS)
        self.assertEqual((s["why"], s["signal"], s["error"]), ("signal", "SIGTERM", "-"))
        n = {k: int(s[k]) for k in s if s[k].lstrip("-").isdigit()}
        self.assertEqual((n["motor_rx"], n["motor_accepted"], n["motor_gaps"], n["motor_lost"]),
                         (90, 90, 0, 0))
        self.assertEqual((n["epochs"], n["epoch_switches"], n["first_epoch"], n["last_epoch"]),
                         (2, 1, 11, 12))
        self.assertEqual((n["edges"], n["latch_edges"], n["unlatch_edges"]), (4, 1, 1))
        self.assertEqual((n["dg_live_pass"], n["dg_pass_nonzero"], n["dg_latched"], n["dg_urgent"]),
                         (60, 60, 30, 10))
        self.assertEqual(n["dg_unconfirmed"], n["motor_unconfirmed"])
        self.assertEqual(gd.parse_hist(s["latch_hist"]), {"START": 20, "CLOSE_ABRUPT": 10})
        self.assertEqual(gd.parse_hist(s["out_hist"]), {"LATCHED": 30, "PASS": 60})
        why = gd.parse_hist(s["why_hist"])
        self.assertEqual(sum(why.values()), n["substeps"])
        self.assertEqual(why.get("PASS", 0), n["pass_substeps"])
        self.assertGreaterEqual(why.get("TIMEOUT", 0), 1)
        self.assertGreaterEqual(n["pass_substeps"], 1)
        self.assertEqual((s["last_state"], s["last_latch"]), ("LATCHED", "START"))

        recs = read_records(jl)
        self.assertRecordKeys(recs, MONITOR_KEYS)
        self.assertTimeOrdered(recs)
        self.assertEqual((recs[0]["type"], recs[-1]["type"]), ("start", "end"))
        self.assertEqual(recs[0]["config"]["port"], port)
        dgs = by_type(recs, "dg")
        self.assertEqual([d["i"] for d in dgs], list(range(90)))
        for d, m in zip(dgs, frames):
            for k, v in expected_dg(m).items():
                self.assertEqual(d[k], v, (d["i"], k))
        self.assertEqual(sum(d["confirmed"] is False for d in dgs), n["motor_unconfirmed"])
        self.assertIs(dgs[0]["confirmed"], False)
        self.assertIs(dgs[80]["confirmed"], False)            # the new epoch's first datagram
        edges = by_type(recs, "edge")
        self.assertEqual([(e["i"], e["latch_reason"]) for e in edges],
                         [(0, "START"), (10, "NONE"), (70, "CLOSE_ABRUPT"), (80, "START")])
        self.assertEqual([e["latch_edge"] for e in edges], [False, False, True, False])
        self.assertEqual(edges[3]["prev"]["boot_epoch"], 11)

        # the plant rule, checked on every substep against the datagram it evaluated
        by_id = {(d["boot_epoch"], d["pub_seq"]): d for d in dgs}
        subs = by_type(recs, "sub")
        self.assertEqual([x["k"] for x in subs], list(range(len(subs))))
        self.assertEqual(len(subs), n["substeps"])
        for x in subs:
            if x["pub_seq"] is None:
                self.assertEqual(x["why"], "NO_STREAM")
                continue
            d = by_id[(x["boot_epoch"], x["pub_seq"])]
            if x["applied"]:
                self.assertEqual(x["why"], "PASS")
                self.assertEqual((d["state"], d["out_reason"], d["confirmed"]), ("LIVE", "PASS", True))
                self.assertLessEqual(x["age_ms"], min(d["valid_for_us"] / 1000.0, 50.0))
                self.assertEqual(x["vx"], d["vx"])
            else:
                self.assertNotEqual(x["why"], "PASS")
                self.assertEqual((x["vx"], x["vy"], x["wz"]), (0.0, 0.0, 0.0))
            if x["why"] == "TIMEOUT":
                self.assertGreaterEqual(x["age_ms"], 50.0)    # > 50 ms, rounded to the us
            if x["why"] == "LATCHED":
                self.assertEqual(d["state"], "LATCHED")
        end = recs[-1]
        self.assertEqual(end["motor_rx"], 90)
        self.assertEqual(end["latch_hist"], {"START": 20, "CLOSE_ABRUPT": 10})

    def test_seconds_without_traffic(self):
        rp, st, jl = self.start_monitor(seconds=0.5)
        self.assertEqual(rp.finish(), 0, rp.stderr())
        s = rp.summary(self)
        self.assertEqual((s["why"], s["motor_rx"], s["epochs"], s["last_state"], s["latch_hist"]),
                         ("seconds", "0", "0", "-", "-"))
        substeps = int(s["substeps"])
        self.assertGreaterEqual(substeps, 1)
        self.assertEqual(gd.parse_hist(s["why_hist"]), {"NO_STREAM": substeps})
        recs = read_records(jl)
        self.assertEqual([r["type"] for r in recs], ["start"] + ["sub"] * substeps + ["end"])

    def test_status_lines(self):
        rp, st, jl = self.start_monitor("--status", 0.1, seconds=0.6)
        self.assertEqual(rp.finish(), 0, rp.stderr())
        rp.summary(self)
        mon = [ln for ln in rp.lines if ln.startswith("MON ")]
        self.assertGreaterEqual(len(mon), 1)
        self.assertIn("drive vx=0.000 wz=0.000 why=NO_STREAM | gate none", mon[0])


class MonitorLibraryTests(unittest.TestCase):
    def test_live_receiver_in_a_thread(self):
        w = ListWriter()
        mon = gd.Monitor.open(LO, port=0, bind=LO, writer=w)
        port = mon.source.port
        stop = threading.Event()
        th = threading.Thread(target=mon.run, args=(30, stop))
        th.start()
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            for k in range(1, 6):
                tx.sendto(rg.pack_motor(live(k, epoch=3, dec_seq=40 + k)), (LO, port))
            self.assertEqual(mon.wait_dg(5, WAIT_S), 5)
            self.assertEqual(mon.newest()["dec_seq"], 45)
            self.assertEqual([r["pub_seq"] for r in mon.dg_since(3)], [4, 5])
        finally:
            stop.set()
            th.join(WAIT_S)
            tx.close()
        self.assertEqual(mon.why, "stop")
        mon.finish()
        self.assertFalse(mon.source.alive)
        s = mon.summary()
        self.assertEqual((s["why"], s["motor_rx"], s["dg_live_pass"]), ("stop", 5, 5))
        self.assertEqual([r["type"] for r in w.recs][0], "start")
        self.assertEqual(w.recs[-1]["type"], "end")

    def test_a_bad_config_closes_the_receiver(self):
        def rx_threads():
            return [t for t in threading.enumerate() if t.name == "rg-motor-rx" and t.is_alive()]
        before = len(rx_threads())
        with self.assertRaises(ValueError):
            gd.Monitor.open(LO, port=0, bind=LO, substep_s=5.0)
        self.assertTrue(wait_for(lambda: len(rx_threads()) == before))


class ProposerLibraryTests(unittest.TestCase):
    def test_in_a_thread(self):
        guard = FakeGuard()
        self.addCleanup(guard.close)
        p = gd.Proposer(LO, port=guard.port, decision_port=0, bind=LO, seq_start=5)
        stop = threading.Event()
        th = threading.Thread(target=p.run, args=(30, stop))
        th.start()
        try:
            self.assertGreaterEqual(guard.wait(3), 3)
            self.assertTrue(wait_for(lambda: p.last_decision is not None))
        finally:
            stop.set()
            th.join(WAIT_S)
        p.finish()
        s = p.summary()
        self.assertEqual((s["why"], s["seq_first"]), ("stop", 5))
        self.assertEqual(p.last_decision.decision, rg.ACCEPT)


# ------------------------------------------------------------------------- command line
class SetupErrorTests(TempDirCase):
    def run_role(self, *args):
        rp = RoleProcess(self, *[str(a) for a in args])
        rc = rp.finish()
        return rc, rp.summary(self), rp

    def test_monitor_port_in_use(self):
        held = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(held.close)
        held.bind((LO, 0))
        jl = self.path("mon.jsonl")
        rc, s, rp = self.run_role("monitor", "--qnx-ip", LO, "--bind", LO, "--port",
                                  held.getsockname()[1], "--seconds", 5, "--jsonl", jl)
        self.assertEqual(rc, 2)
        self.assertEqual(s, {"why": "setup", "error": "EADDRINUSE"})
        self.assertIsNone(rp.start(0))
        self.assertFalse(os.path.exists(jl))

    def test_proposer_port_in_use(self):
        held = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(held.close)
        held.bind((LO, 0))
        rc, s, _ = self.run_role("proposer", "--qnx-ip", LO, "--bind", LO, "--port", 9,
                                 "--decision-port", held.getsockname()[1], "--seconds", 5)
        self.assertEqual(rc, 2)
        self.assertEqual(s, {"why": "setup", "error": "EADDRINUSE"})

    def test_an_existing_jsonl_is_never_overwritten(self):
        jl = self.path("old.jsonl")
        with open(jl, "w") as fh:
            fh.write("keep\n")
        rc, s, _ = self.run_role("range", "--qnx-ip", LO, "--port", 9, "--seconds", 5,
                                 "--jsonl", jl)
        self.assertEqual(rc, 2)
        self.assertEqual(s, {"why": "setup", "error": "EEXIST"})
        with open(jl) as fh:
            self.assertEqual(fh.read(), "keep\n")

    def test_plant_timeout_above_the_spec_is_refused(self):
        rc, s, _ = self.run_role("monitor", "--qnx-ip", LO, "--bind", LO, "--port", 0,
                                 "--seconds", 5, "--jsonl", self.path("m.jsonl"),
                                 "--plant-timeout-ms", 80)
        self.assertEqual(rc, 2)
        self.assertEqual(s, {"why": "setup", "error": "ValueError"})

    def test_bad_command_lines(self):
        ap = gd.build_parser()
        base = ["--qnx-ip", LO, "--seconds", "5"]
        bad = [[], ["proposer"], ["proposer", "--seconds", "5"], ["proposer", "--qnx-ip", LO],
               ["proposer", "--qnx-ip", "target.local", "--seconds", "5"],
               ["proposer"] + base[:2] + ["--seconds", "0"],
               ["proposer"] + base[:2] + ["--seconds", "7201"],
               ["proposer"] + base[:2] + ["--seconds", "nan"],
               ["proposer"] + base + ["--port", "70000"],
               ["proposer"] + base + ["--source", "ai"],
               ["proposer"] + base + ["--target", "1"],
               ["range"] + base + ["--step", "x:1"],
               ["range"] + base + ["--range", "near"],
               ["monitor"] + base,                                   # --jsonl is required
               ["nosuchrole"] + base]
        devnull = open(os.devnull, "w")
        self.addCleanup(devnull.close)
        old = sys.stderr
        sys.stderr = devnull
        try:
            for argv in bad:
                with self.subTest(argv=argv), self.assertRaises(SystemExit) as cm:
                    ap.parse_args(argv)
                self.assertEqual(cm.exception.code, 2)
        finally:
            sys.stderr = old
        a = ap.parse_args(["range"] + base + ["--range", "off", "--step", "1:once:0.4"])
        self.assertIsNone(a.range)
        self.assertEqual(a.step[0].kind, "once")
        a = ap.parse_args(["proposer"] + base + ["--source", "operator", "--target", "2,3"])
        self.assertEqual((a.source, a.target, a.port, a.decision_port), (rg.SRC_OPERATOR, (2.0, 3.0),
                                                                         47800, 47801))
        a = ap.parse_args(["monitor"] + base + ["--jsonl", "x"])
        self.assertEqual((a.port, a.bind, a.substep_ms), (47804, "0.0.0.0", 20.0))


if __name__ == "__main__":
    unittest.main()
