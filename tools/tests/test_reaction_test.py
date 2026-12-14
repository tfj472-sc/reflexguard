"""Tests of tools/reaction_test.py, the single-sample reaction test (docs/rg-gate.md section 11).

Run:  python3 -m unittest discover -s tools/tests -p 'test_reaction_test.py' -v     (repo root)

No test reaches the QNX target or uses the fixed ports 47800-47804, and none touches
~/qnx_target.lock:
- The judge is tested on synthetic RGM1 streams: MotorFrames fed through the real
  rg_bridge.MotorStream and gate_drive.Monitor with synthetic arrival times, so the dg records it
  reads are exactly the ones a live run writes, and no assertion depends on this machine's load.
- The target session (--deploy) is tested against a simulated target that answers the ssh/scp
  command lines: what is started, under which names and bounds, how it is stopped, and that
  nothing else is ever signalled.
- The live loop runs end to end (--attach) against FakeTarget, a small stand-in for rg_guardd +
  rg_gate on 127.0.0.1 with OS-assigned ports, with a temporary lock file and shortened waits.
"""
import contextlib
import io
import json
import os
import re
import shlex
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
ROOT = os.path.dirname(TOOLS)
sys.path.insert(0, TOOLS)
sys.path.insert(0, os.path.join(ROOT, "bridge"))
import gate_drive as gd  # noqa: E402
import rg_bridge as rg  # noqa: E402
import reaction_test as rx  # noqa: E402

LO = "127.0.0.1"
SRC = "10.11.12.13"              # QNX_IP of the synthetic streams
HELD, HOLD_FAILED, ZONE_ZERO = rg.GATE_F_HELD, rg.GATE_F_HOLD_FAILED, rg.GATE_F_ZONE_ZERO
REACTION_RE = re.compile(r"^REACTION n=(\d+) valid=(\d+) zone_zero=(\d+) cycles_max=(\d+|-) "
                         r"hist=\{(\d+:\d+(,\d+:\d+)*)?\} pub_ticks_max=(\d+|-) "
                         r"\| RESULT (PASS|FAIL)$")


class ListWriter:
    def __init__(self):
        self.recs = []

    def write(self, rec):
        self.recs.append(json.loads(json.dumps(rec, allow_nan=False)))

    def flush(self):
        pass

    def close(self):
        pass


# ------------------------------------------------------------------ synthetic RGM1 streams
class Synth:
    """A synthetic RGM1 stream through MotorStream + Monitor (dg records as a live run writes
    them). send() adds one datagram dt after the previous one; mark() gives a time between
    datagrams (for the trial's own times)."""

    def __init__(self, dt=0.010):
        self.stream = rg.MotorStream(SRC, timeout_ms=50, keep=100000)
        self.w = ListWriter()
        self.mon = gd.Monitor(self.stream, writer=self.w)
        self.t = 100.0
        self.dt = dt
        self.seq = 0
        self.cycle = 5000
        self.epoch = 0x2001
        self.misses = 0
        self.dec_seq = 70

    def send(self, vx=0.3, flags=HELD, range_m=3.0, age=1, out=rg.OUT_PASS, state=rg.GATE_LIVE,
             kind=rg.PUB_TICK, ticks=1, gap=0, epoch=None, misses=None, dt=None, dec_seq=None):
        self.t += self.dt if dt is None else dt
        self.seq += 1 + gap
        self.cycle += 1
        if epoch is not None:
            self.epoch = epoch
        if misses is not None:
            self.misses = misses
        if dec_seq is not None:
            self.dec_seq = dec_seq
        m = rg.MotorFrame(state=state, out_reason=out, latch_reason=rg.LATCH_NONE, fresh=0,
                          frame_flags=flags, boot_epoch=self.epoch, pub_seq=self.seq,
                          gate_tick=self.seq, vx=vx, valid_for_us=25000 if out == rg.OUT_PASS else 0,
                          frame_cycle=self.cycle, dec_seq=self.dec_seq, range_m=range_m,
                          range_age=age, writer_epoch=1, guard_misses=self.misses,
                          ticks_since_frame=ticks, pub_kind=kind, latches=1)
        verdict = self.stream.ingest(rg.pack_motor(m), SRC, self.t)
        assert verdict in ("new", "switch"), verdict
        return self.t

    def moving(self, n=1, **kw):
        for _ in range(n):
            self.send(**kw)

    def mark(self, frac=0.5):
        return round(self.t + self.dt * frac, 6)

    def dgs(self):
        self.mon.step(self.t + 1.0, plant_now=self.t + 1.0)
        return [r for r in self.w.recs if r["type"] == "dg"]


def trial_rec(i, value, t_sample, t_stream=None, t_back=None):
    t_stream = t_sample + 0.1 if t_stream is None else t_stream
    t_back = t_stream + 0.2 if t_back is None else t_back
    vf = rg.f32(value)
    return {"type": "trial", "i": i, "value": value, "value_f32": vf,
            "value_bits": gd.f32_bits(vf), "t_sample": round(t_sample, 6),
            "t_stream": round(t_stream, 6), "t_back": round(t_back, 6)}


def zone_trial(s, i=0, age=1, first=None, in_zone=8, pre=4, before=1, after=5, misses_at=None):
    """A standard trial: `pre` moving datagrams, the sample, `before` moving datagrams that do not
    see it yet, then the in-zone datagrams (`first`: the first one's send() kwargs; default a
    ZONE_ZERO zero, URGENT, 0 ticks), then `after` moving datagrams at 3.0 m. Returns the trial."""
    value = 0.4 + 0.001 * i
    s.moving(pre)
    t_sample = s.mark(0.3)
    s.moving(before)
    kw = dict(vx=0.0, flags=HELD | ZONE_ZERO, range_m=value, age=age, kind=rg.PUB_URGENT, ticks=0)
    kw.update(first or {})
    s.send(**kw)
    for k in range(in_zone - 1):
        extra = {"misses": s.misses + 1} if misses_at == k else {}
        s.send(vx=0.0, flags=HOLD_FAILED, out=rg.OUT_ZERO_CMD, range_m=value, age=age + 1 + k,
               **extra)
    s.moving(after)
    return trial_rec(i, value, t_sample, t_stream=t_sample + 0.1, t_back=s.t + 0.001)


def judge(trials, s, decs=None, timeout_s=0.05):
    return rx.judge_trials(trials, s.dgs(), decs or {}, timeout_s)


class JudgeTrialTests(unittest.TestCase):
    def one(self, s, tr, decs=None):
        (r,) = judge([tr], s, decs)
        return r

    def test_ok_trial(self):
        s = Synth()
        r = self.one(s, zone_trial(s, i=3))
        self.assertEqual((r["verdict"], r["valid"], r["invalid"], r["fail"]), ("ok", True, [], []))
        self.assertEqual((r["cycles"], r["pub_ticks"], r["pub_kind"], r["flags"], r["out"]),
                         (1, 0, "URGENT", "HELD|ZONE_ZERO", "PASS"))
        self.assertEqual((r["in_zone"], r["zero_held"], r["react"], r["zone_zero_first"]),
                         (8, True, True, True))
        self.assertEqual(r["pre"], "LIVE/PASS/0.300")
        self.assertEqual(r["rel"], r["frame_cycle"] - 1)
        toks = rx.trial_line(r).split()
        self.assertEqual(toks[0], "TRIAL")
        self.assertEqual([t.split("=", 1)[0] for t in toks[1:]],
                         ["i", "range", "verdict", "valid", "why", "cycles", "pub_ticks",
                          "pub_kind", "flags", "out", "state", "frame_cycle", "rel", "dec_seq",
                          "in_zone", "zero_held", "pre", "misses", "react"])
        self.assertEqual(toks[1:6], ["i=3", "range=0.403", "verdict=ok", "valid=1", "why=-"])

    def test_age_zero_and_later_reactions_are_reported(self):
        for age in (0, 2, 5):
            s = Synth()
            r = self.one(s, zone_trial(s, age=age))
            self.assertEqual((r["verdict"], r["cycles"]), ("ok", age))

    def test_precondition_not_moving(self):
        s = Synth()
        s.moving(3)
        s.send(vx=0.0, flags=HOLD_FAILED, out=rg.OUT_ZERO_CMD)     # the last one before the sample
        t_sample = s.mark(0.3)
        s.send(vx=0.0, flags=HELD | ZONE_ZERO, range_m=0.4, kind=rg.PUB_TICK)
        s.moving(5)
        r = self.one(s, trial_rec(0, 0.4, t_sample))
        self.assertEqual((r["verdict"], r["invalid"]), ("invalid", ["pre"]))
        self.assertIs(r["react"], False)                  # no moving PASS before its first zero

    def test_precondition_latched_or_none(self):
        s = Synth()
        s.moving(3)
        s.send(vx=0.0, flags=0, out=rg.OUT_LATCHED, state=rg.GATE_LATCHED)
        t_sample = s.mark(0.3)
        s.send(vx=0.0, flags=HELD | ZONE_ZERO, range_m=0.4)
        s.moving(4)
        self.assertEqual(self.one(s, trial_rec(0, 0.4, t_sample))["invalid"], ["pre"])
        s = Synth()
        s.moving(4)
        r = self.one(s, trial_rec(0, 0.4, 50.0))          # sample before every datagram
        self.assertIn("pre", r["invalid"])
        self.assertEqual(r["verdict"], "invalid")

    def test_precondition_stale(self):
        s = Synth()
        s.moving(3)
        t_sample = round(s.t + 0.080, 6)                   # last datagram 80 ms before: > 50 ms
        s.send(vx=0.0, flags=HELD | ZONE_ZERO, range_m=0.4, dt=0.085)
        s.moving(5)
        r = self.one(s, trial_rec(0, 0.4, t_sample))
        self.assertEqual((r["verdict"], r["invalid"]), ("invalid", ["pre_stale"]))

    def test_guard_misses_change_is_invalid(self):
        s = Synth()
        r = self.one(s, zone_trial(s, misses_at=3))
        self.assertEqual((r["verdict"], r["invalid"]), ("invalid", ["misses"]))
        s = Synth()                                        # a change before the precondition: fine
        s.moving(2)
        s.moving(2, misses=4)
        r = self.one(s, zone_trial(s, pre=2))
        self.assertEqual(r["verdict"], "ok")

    def test_pub_seq_gap_near_the_transition(self):
        # gap=k: datagrams are missing just before the one at k (relative to the first zero, 0).
        # The 5 datagrams -2..+2 must be consecutive, so a loss right before -1..+2 is in reach.
        for where, expect in ((-3, "ok"), (-2, "ok"), (-1, "invalid"), (0, "invalid"),
                              (1, "invalid"), (2, "invalid"), (3, "ok")):
            s = Synth()
            s.moving(6)
            t_sample = s.mark(0.3)
            # the "mv" datagrams at -3..-1 come after the sample: they do not see it yet
            plan = [("mv", -3), ("mv", -2), ("mv", -1), ("zz", 0), ("hf", 1), ("hf", 2), ("hf", 3),
                    ("hf", 4)]
            for kind, k in plan:
                gap = 1 if k == where else 0
                if kind == "mv":
                    s.send(gap=gap)
                elif kind == "zz":
                    s.send(vx=0.0, flags=HELD | ZONE_ZERO, range_m=0.4, gap=gap, kind=rg.PUB_URGENT)
                else:
                    s.send(vx=0.0, flags=HOLD_FAILED, out=rg.OUT_ZERO_CMD, range_m=0.4, gap=gap)
            s.moving(4)
            r = self.one(s, trial_rec(0, 0.4, t_sample))
            self.assertEqual(r["verdict"], expect, "gap at %d: %s" % (where, r))
            if expect == "invalid":
                self.assertEqual(r["invalid"], ["pub_gap"])

    def test_epoch_change_near_the_transition(self):
        s = Synth()
        s.moving(4)
        t_sample = s.mark(0.3)
        s.moving(1)
        s.send(vx=0.0, flags=HELD | ZONE_ZERO, range_m=0.4, epoch=0x3001)
        s.moving(4)
        self.assertEqual(self.one(s, trial_rec(0, 0.4, t_sample))["invalid"], ["pub_gap"])

    def test_first_zero_without_zone_zero_fails(self):
        s = Synth()
        tr = zone_trial(s, first={"flags": HOLD_FAILED, "out": rg.OUT_ZERO_CMD, "dec_seq": 71})
        decs = {71: {"seq": 71, "decision": "ACCEPT", "range_m": 3.0}}
        r = self.one(s, tr, decs)
        self.assertEqual((r["verdict"], r["fail"], r["valid"]), ("fail", ["not_zone_zero"], True))
        self.assertFalse(r["react"])

    def test_decision_first_is_invalid_only_with_its_decision(self):
        s = Synth()
        tr = zone_trial(s, i=5, first={"flags": HOLD_FAILED, "out": rg.OUT_ZERO_CMD, "dec_seq": 99})
        decs = {99: {"seq": 99, "decision": "STOP", "range_m": rg.f32(0.405)}}
        r = self.one(s, tr, decs)
        self.assertEqual((r["verdict"], r["invalid"]), ("invalid", ["decision_first"]))
        self.assertEqual(self.one(s, tr, {})["fail"], ["not_zone_zero"])     # no decision records
        other = {99: {"seq": 99, "decision": "STOP", "range_m": rg.f32(0.6)}}
        self.assertEqual(self.one(s, tr, other)["fail"], ["not_zone_zero"])  # another range

    def test_nonzero_in_zone_fails_whatever_the_validity(self):
        s = Synth()
        tr = zone_trial(s, first={"vx": 0.3, "flags": HELD, "kind": rg.PUB_TICK})
        r = self.one(s, tr)
        # the first zero is then the HOLD_FAILED one after it, without ZONE_ZERO
        self.assertEqual((r["verdict"], r["fail"]), ("fail", ["nonzero_in_zone", "not_zone_zero"]))
        self.assertEqual((r["zero_held"], r["cycles"]), (False, 2))
        # a non-zero datagram inside the window (not first) and a misses change: still a failure
        s = Synth()
        s.moving(4)
        t_sample = s.mark(0.3)
        s.send(vx=0.0, flags=HELD | ZONE_ZERO, range_m=0.4, kind=rg.PUB_URGENT, ticks=0)
        s.send(vx=0.0, flags=HOLD_FAILED, out=rg.OUT_ZERO_CMD, range_m=0.4)
        s.send(vx=0.25, flags=HELD, range_m=0.4, misses=3)
        s.send(vx=0.0, flags=HOLD_FAILED, out=rg.OUT_ZERO_CMD, range_m=0.4)
        s.moving(5)
        r = self.one(s, trial_rec(0, 0.4, t_sample))
        self.assertEqual((r["verdict"], r["valid"], r["invalid"], r["fail"]),
                         ("fail", False, ["misses"], ["nonzero_in_zone"]))
        self.assertEqual(r["cycles"], 1)

    def test_no_zero_at_all(self):
        s = Synth()
        s.moving(4)
        t_sample = s.mark(0.3)
        for _ in range(5):
            s.send(vx=0.3, flags=HELD, range_m=0.4)
        s.moving(3)
        r = self.one(s, trial_rec(0, 0.4, t_sample))
        self.assertEqual((r["verdict"], r["fail"]), ("fail", ["nonzero_in_zone", "no_zero"]))
        self.assertIsNone(r["cycles"])

    def test_no_zone_frame(self):
        s = Synth()
        s.moving(4)
        t_sample = s.mark(0.3)
        s.moving(30)
        tr = trial_rec(0, 0.4, t_sample, t_back=t_sample + 0.25)
        r = self.one(s, tr)
        self.assertEqual((r["verdict"], r["fail"], r["invalid"]), ("fail", ["no_zone_frame"], []))
        s = Synth()                                          # with a lost datagram: invalid
        s.moving(4)
        t_sample = s.mark(0.3)
        s.moving(10)
        s.send(gap=2)
        s.moving(10)
        r = self.one(s, trial_rec(0, 0.4, t_sample, t_back=t_sample + 0.25))
        self.assertEqual((r["verdict"], r["invalid"], r["fail"]),
                         ("invalid", ["pub_gap"], ["no_zone_frame"]))

    def test_single_sample_lost(self):
        s = Synth()
        s.moving(4)
        t_sample = s.mark(0.3)
        s.moving(12)                                         # 120 ms: the stream started at 100
        s.send(vx=0.0, flags=HELD | ZONE_ZERO, range_m=0.4, kind=rg.PUB_URGENT)
        s.moving(5)
        r = self.one(s, trial_rec(0, 0.4, t_sample, t_stream=t_sample + 0.1))
        self.assertEqual((r["verdict"], r["invalid"]), ("invalid", ["single_lost"]))

    def test_no_stream_after_the_sample(self):
        s = Synth()
        s.moving(4)
        r = self.one(s, trial_rec(0, 0.4, s.mark(0.3)))
        self.assertEqual((r["verdict"], r["invalid"]), ("invalid", ["no_stream"]))

    def test_in_zone_value_before_the_sample(self):
        s = Synth()
        s.moving(2)
        s.send(vx=0.0, flags=HELD | ZONE_ZERO, range_m=0.4)
        s.moving(2)
        tr = zone_trial(s, i=0, pre=2)
        self.assertIn("order", self.one(s, tr)["invalid"])

    def test_window_may_hold_other_zero_datagrams(self):
        s = Synth()
        s.moving(4)
        t_sample = s.mark(0.3)
        s.send(vx=0.0, flags=HELD | ZONE_ZERO, range_m=0.4, kind=rg.PUB_URGENT, ticks=0)
        s.send(vx=0.0, flags=HOLD_FAILED, out=rg.OUT_ZERO_CMD, range_m=-1.0, age=0xFFFF)
        s.send(vx=0.0, flags=HOLD_FAILED, out=rg.OUT_ZERO_CMD, range_m=0.4)
        s.moving(4)
        r = self.one(s, trial_rec(0, 0.4, t_sample))
        self.assertEqual((r["verdict"], r["in_zone"]), ("ok", 2))

    def test_trials_are_told_apart_by_their_value(self):
        s = Synth()
        trials = [zone_trial(s, i=i, age=1 + (i % 2)) for i in range(5)]
        rs = judge(trials, s)
        self.assertEqual([r["verdict"] for r in rs], ["ok"] * 5)
        self.assertEqual([r["cycles"] for r in rs], [1, 2, 1, 2, 1])

    def test_values_compare_as_binary32(self):
        s = Synth()
        tr = zone_trial(s, i=7)
        self.assertNotEqual(tr["value"], tr["value_f32"])     # 0.407 is not a binary32
        self.assertEqual(self.one(s, tr)["verdict"], "ok")

    def test_stream_must_be_in_arrival_order(self):
        with self.assertRaises(ValueError):
            rx.Stream([{"i": 0, "t": 2.0, "range_m": 3.0}, {"i": 1, "t": 1.0, "range_m": 3.0}])


# ------------------------------------------------------------------ summary and output
def fake_result(verdict="ok", cycles=1, ticks=0, invalid=(), fail=(), zz=True, react=True):
    return {"i": 0, "value": 0.4, "verdict": verdict, "valid": not invalid,
            "invalid": list(invalid), "fail": list(fail), "cycles": cycles, "pub_ticks": ticks,
            "zone_zero_first": zz, "react": react}


class SummaryTests(unittest.TestCase):
    def test_pass_needs_min_valid_complete_and_no_failure(self):
        rs = [fake_result() for _ in range(50)] + [fake_result("invalid", invalid=["pre"],
                                                               cycles=None)] * 10
        s = rx.summarize(rs, 60, 50, True)
        self.assertEqual((s["n"], s["valid"], s["zone_zero"], s["ok"], s["invalid"], s["passed"]),
                         (60, 50, 50, 50, 10, True))
        line = rx.reaction_line(s)
        self.assertRegex(line, REACTION_RE)
        self.assertEqual(line, "REACTION n=60 valid=50 zone_zero=50 cycles_max=1 hist={0:0,1:50} "
                               "pub_ticks_max=0 | RESULT PASS")
        self.assertFalse(rx.summarize(rs[1:], 60, 50, True)["passed"])          # 49 valid
        self.assertFalse(rx.summarize(rs[:-1], 60, 50, True)["passed"])         # 59 of 60 ran
        self.assertFalse(rx.summarize(rs, 60, 50, False)["passed"])             # aborted
        bad = rs[:-1] + [fake_result("fail", fail=["not_zone_zero"], zz=False)]
        s = rx.summarize(bad, 60, 50, True)
        self.assertEqual((s["valid"], s["zone_zero"], s["passed"]), (51, 50, False))
        hard = rs[:-1] + [fake_result("fail", invalid=["misses"], fail=["nonzero_in_zone"])]
        s = rx.summarize(hard, 60, 50, True)
        self.assertEqual((s["valid"], s["fail"], s["passed"]), (50, 1, False))

    def test_histogram_maximum_and_ticks(self):
        rs = [fake_result(cycles=c, ticks=t) for c, t in ((0, 0), (1, 0), (1, 1), (3, 0))]
        s = rx.summarize(rs, 4, 1, True)
        self.assertEqual((s["cycles_max"], s["pub_ticks_max"], s["late"]), (3, 1, 1))
        self.assertEqual(rx.fmt_hist(s["hist"]), "{0:1,1:2,2:0,3:1}")
        self.assertEqual(rx.fmt_hist({}), "{}")
        self.assertEqual(rx.fmt_hist({0: 4}), "{0:4,1:0}")
        self.assertEqual(rx.fmt_hist({1: 2, 40: 1}), "{1:2,40:1}")
        empty = rx.summarize([], 60, 50, False)
        self.assertEqual(rx.reaction_line(empty), "REACTION n=0 valid=0 zone_zero=0 cycles_max=- "
                                                  "hist={} pub_ticks_max=- | RESULT FAIL")
        self.assertRegex(rx.reaction_line(empty), REACTION_RE)

    def test_report_lines_end_with_the_reaction_line_and_warn(self):
        s = Synth()
        trials = [zone_trial(s, i=0, age=1), zone_trial(s, i=1, age=3)]
        rs = rx.judge_trials(trials, s.dgs(), {}, 0.05)
        summ = rx.summarize(rs, 2, 1, True)
        x = rx.xcheck(rs, None, None)
        meta = {"driver_lines": ["GATE_DRIVE monitor why=stop"], "setup_error": None}
        lines = rx.report_lines(rs, summ, x, meta, {})
        self.assertEqual(len([ln for ln in lines if ln.startswith("TRIAL ")]), 2)
        self.assertTrue(lines[-1].startswith("REACTION n=2 valid=2 zone_zero=2 cycles_max=3 "))
        self.assertTrue(lines[-1].endswith("| RESULT PASS"))
        self.assertTrue(any(ln.startswith("WARN cycles_max=3 > 1") for ln in lines))
        self.assertIn("vm: GATE_DRIVE monitor why=stop", lines)
        self.assertTrue(any(ln.startswith("XCHECK ") and ln.endswith("-> n/a") for ln in lines))
        meta["aborted"] = "stopped by signal 15"
        lines = rx.report_lines(rs, rx.summarize(rs, 3, 1, False), x, meta, {})
        self.assertIn("ABORTED stopped by signal 15", lines)
        self.assertTrue(lines[-1].endswith("RESULT FAIL"))


class LogAndXcheckTests(unittest.TestCase):
    BEFORE = ("GATE start pid=1\nGATE up pid=1\nGATE STATS t_ns=1 react_max=0 "
              "react_hist=0:0,1:0,2:0,3:0,4:0,5:0,6:0,7+:0 holds=0\nGATE EV ZERO src=w")
    AFTER = (BEFORE + "rite open_id=1\nGATE EV REACT range_age=1 open_id=1 pid=9 t_ns=5 tick=4\n"
             "GATE EV REACT range_age=0 open_id=1 pid=9 t_ns=6 tick=5\n"
             "GATE EV REACT range_age=9 open_id=1 pid=9 t_ns=7 tick=6\n"
             "GATE STATS t_ns=9 react_max=9 react_hist=0:1,1:1,2:0,3:0,4:0,5:0,6:0,7+:1 holds=0\n"
             "GATE exit why=signal code=0 final_sent=1 final_done=1\n")

    def test_new_lines_after_a_partly_read_snapshot(self):
        new = rx.gate_new_lines(self.BEFORE, self.AFTER)
        self.assertEqual(new[0], "GATE EV ZERO src=write open_id=1")
        self.assertEqual(rx.react_events(new), {1: 1, 0: 1, 9: 1})
        self.assertIsNone(rx.gate_new_lines("something else\n", self.AFTER))
        self.assertIsNone(rx.gate_new_lines(None, self.AFTER))
        self.assertEqual(len(rx.gate_new_lines(None, self.AFTER, fresh_gate=True)),
                         len(self.AFTER.splitlines()))
        self.assertIsNone(rx.gate_new_lines(self.BEFORE, None))

    def test_stats_histogram(self):
        self.assertEqual(rx.gate_react_hist(self.AFTER),
                         {"0": 1, "1": 1, "2": 0, "3": 0, "4": 0, "5": 0, "6": 0, "7+": 1})
        self.assertIsNone(rx.gate_react_hist("GATE STATS t_ns=1 react_max=0\n"))
        self.assertIsNone(rx.gate_react_hist(None))
        self.assertEqual(rx.to_bins({0: 2, 7: 1, 12: 1})["7+"], 2)

    def test_xcheck_match_differs_and_na(self):
        rs = [{"react": True, "cycles": c} for c in (1, 0, 9)] + [{"react": False, "cycles": 4}]
        x = rx.xcheck(rs, self.BEFORE, self.AFTER)
        self.assertEqual(x["status"], "match")
        self.assertEqual((x["stats"]["7+"], x["react_max"]), (1, 9))
        self.assertIn("-> match", rx.xcheck_line(x))
        self.assertIn("(react_max 9, since the gate started)", rx.xcheck_line(x))
        self.assertIsNone(rx.gate_react_max(self.BEFORE.replace("react_max=0 ", "")))
        x = rx.xcheck(rs[1:], self.BEFORE, self.AFTER)
        self.assertEqual(x["status"], "differs")
        self.assertEqual(rx.xcheck(rs, None, None)["status"], "n/a")
        self.assertEqual(rx.xcheck(rs, None, self.AFTER, fresh_gate=True)["status"], "match")

    def test_guard_stats_take_the_first_match_of_the_last_line(self):
        text = ("STATS deadline_overrides=0 replays=0 proposals=10 | control cycles=100 misses=0\n"
                "rg_guardd: something\n"
                "STATS deadline_overrides=0 replays=0 proposals=30 bad_len=0 | OK=30 | decide_ns "
                "max=1 avg=1 | control cycles=500 misses=2 late_max_us=1.0 stale_zeroed=3 | auth "
                "require=0 ok=0 | sensor auth=0 ok=7 | percept state=ABSENT stale=0 | ctl_prio_bad=0 "
                "ctl_prio_min=60 ctl_range_caps=4 ctl_sensor_zeroed=0 ctl_overruns=1 | gate_on=1 "
                "gate_posts=500 gate_writes=499 gate_refused=0 gate_foreign=0 gate_errors=0 "
                "gate_busy=1 gate_nofd=0\n")
        line, f = rx.guard_stats(text)
        self.assertTrue(line.startswith("STATS ") and "proposals=30" in line)
        self.assertEqual((f["proposals"], f["cycles"], f["misses"], f["ctl_overruns"],
                          f["ctl_range_caps"], f["gate_busy"], f["gate_pin_rc"]),
                         (30, 500, 2, 1, 4, 1, None))
        self.assertEqual(rx.guard_stats(None), (None, None))


# ------------------------------------------------------------------ results file, header, lock
class ResultsFileTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="rx_res_")

    def test_never_overwritten(self):
        p = rx.default_results_path(self.dir, "abc12-34+dirty", "2026-12-06")
        self.assertEqual(os.path.basename(p), "reaction_abc1234dirty_qnx_target_2026-12-06.txt")
        self.assertEqual(rx.write_new_file(p, "one\n"), p)
        p2 = rx.write_new_file(p, "two\n")
        p3 = rx.write_new_file(p, "three\n")
        self.assertEqual([os.path.basename(x) for x in (p2, p3)],
                         ["reaction_abc1234dirty_qnx_target_2026-12-06_r2.txt",
                          "reaction_abc1234dirty_qnx_target_2026-12-06_r3.txt"])
        with open(p) as fh:
            self.assertEqual(fh.read(), "one\n")
        self.assertEqual(os.path.basename(rx.default_results_path(self.dir, "", "d")),
                         "reaction_unknown_qnx_target_d.txt")

    def test_header(self):
        h = {"timing": "NOT TIMING-CLEAN: llama-server running", "started": "S", "finished": "F",
             "commit": "abc1234", "commit_src": "./COMMIT", "mode": "deploy", "qnx_ip": "1.2.3.4",
             "plant": "plant 5.6.7.8:47804", "lock": "held", "sha256": [("ab" * 32, "build/rg_gate"),
                                                                        (None, "build/rg_guardd")],
             "command": "tools/reaction_test.py --deploy", "target_cmds": ["(root) nohup x &"],
             "drivers": "proposer ...", "protocol": rx.Protocol().describe(), "min_valid": 50,
             "load_before": "up 1 day, load average: 0.1", "top_before": "%CPU COMMAND",
             "load_after": "load average: 0.2", "top_after": "-", "run_dir": "build/r"}
        lines = rx.build_header(h)
        self.assertTrue(all(ln.startswith("# ") for ln in lines))
        text = "\n".join(lines)
        for needle in ("QNX 8.0 QSTI in QEMU, nested virtualisation, not WCET",
                       "# NOT TIMING-CLEAN: llama-server running", "# commit: abc1234 (./COMMIT)",
                       "# sha256 " + "ab" * 32 + "  build/rg_gate",
                       "# sha256 (missing)  build/rg_guardd",
                       "# command: tools/reaction_test.py --deploy", "# target: (root) nohup x &",
                       "# VM load before: up 1 day", "# VM load after: load average: 0.2",
                       "# protocol: 60 trials", "No QNX timing claim, no OS comparison"):
            self.assertIn(needle, text)
        self.assertNotRegex(text, r"\bdocs/internal\b")    # results files are public

    def test_timing_label_covers_every_check(self):
        ok = [("at start", "stopped", ""), ("after warm-up", "stopped", ""),
              ("after the trials", "stopped", "")]
        self.assertEqual(rx.timing_label(ok), "TIMING-CLEAN: llama-server not running on the "
                         "build VM (pgrep at start, after warm-up, after the trials)")
        self.assertEqual(rx.timing_label(ok[:2] + [("after the trials", "running", "pid 9")],
                                         allow_load=True),
                         "NOT TIMING-CLEAN: llama-server running on the build VM (pgrep after "
                         "the trials: running, pid 9), run with --allow-load")
        self.assertEqual(rx.timing_label([("at start", "unknown", "pgrep rc=2"),
                                          ("after warm-up", "running", "pid 9")]),
                         "NOT TIMING-CLEAN: llama-server unknown or running on the build VM "
                         "(pgrep at start: unknown, pgrep rc=2; after warm-up: running, pid 9)")


class LockTests(unittest.TestCase):
    def setUp(self):
        self.path = os.path.join(tempfile.mkdtemp(prefix="rx_lock_"), "lock")

    def test_take_release_and_busy(self):
        a = rx.TargetLock(self.path, wait_s=0)
        self.assertIn("held by this process", a.acquire())
        b = rx.TargetLock(self.path, wait_s=0.3, poll_s=0.05)
        t0 = time.monotonic()
        with self.assertRaises(rx.LockBusy):
            b.acquire()
        self.assertGreaterEqual(time.monotonic() - t0, 0.25)
        held = rx.TargetLock(self.path, held_by_caller=True)
        self.assertIn("held by the caller", held.acquire())
        self.assertIsNone(held.fd)
        a.release()
        free = rx.TargetLock(self.path, held_by_caller=True)
        self.assertIn("was free: this process took it", free.acquire())
        self.assertIsNotNone(free.fd)
        free.release()
        b.acquire()
        b.release()

    def test_a_descriptor_that_holds_the_lock_counts_and_is_never_released(self):
        """The caller's `exec 9>>lock; flock 9`: the descriptor this process inherited holds the
        lock, so acquire() returns at once and release() leaves the caller's lock alone."""
        fd = os.open(self.path, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o644)
        self.addCleanup(os.close, fd)
        rx.fcntl.flock(fd, rx.fcntl.LOCK_EX | rx.fcntl.LOCK_NB)
        mine = rx.TargetLock(self.path, wait_s=0, inherited_fds=[fd])
        self.assertIn("held by the caller (this process inherited its descriptor %d)" % fd,
                      mine.acquire())
        self.assertIsNone(mine.fd)
        mine.release()
        with self.assertRaises(rx.LockBusy):              # still the caller's
            rx.TargetLock(self.path, wait_s=0).acquire()
        # a descriptor of the file that does NOT hold the lock (another one does): wait, busy
        other = os.open(self.path, os.O_WRONLY | os.O_APPEND)
        self.addCleanup(os.close, other)
        with self.assertRaises(rx.LockBusy):
            rx.TargetLock(self.path, wait_s=0, inherited_fds=[other]).acquire()
        # a number that was another file when this process started does not count, even if it
        # is the lock file's (holding) open file now
        x = os.open(os.path.join(os.path.dirname(self.path), "other"), os.O_WRONLY | os.O_CREAT,
                    0o644)
        lk = rx.TargetLock(self.path, wait_s=0, inherited_fds=[x])
        os.dup2(fd, x)
        try:
            self.assertIsNone(lk._inherited_holder())
        finally:
            os.close(x)

    def test_child_process_inherits_the_callers_lock(self):
        fd = os.open(self.path, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o644)
        self.addCleanup(os.close, fd)
        rx.fcntl.flock(fd, rx.fcntl.LOCK_EX | rx.fcntl.LOCK_NB)
        code = ("import sys; sys.path.insert(0, %r); import reaction_test as rx; "
                "print(rx.TargetLock(%r, wait_s=0).acquire())" % (TOOLS, self.path))
        p = subprocess.run([sys.executable, "-c", code], pass_fds=(fd,), capture_output=True,
                           text=True, timeout=60)
        self.assertEqual(p.returncode, 0, p.stderr)
        self.assertIn("held by the caller (this process inherited its descriptor %d)" % fd, p.stdout)
        p = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                           timeout=60)                        # not inherited: busy, exit 1
        self.assertNotEqual(p.returncode, 0)
        self.assertIn("LockBusy", p.stderr)


# ------------------------------------------------------------------ the target session
class SimTarget:
    """Answers the command lines of Target like the QNX target would, for DeploySession: a
    process table, log files and device nodes. sticky: names that ignore SIGTERM."""

    def __init__(self, others=(), ssh_client="192.168.122.1 51234 22", sticky=(), gate_up=True,
                 name_width=None):
        self.procs = set(others)
        self.sticky = set(sticky)
        self.logs = {}
        self.devs = set()
        self.calls = []
        self.ssh_client = ssh_client
        self.gate_up = gate_up
        self.name_width = name_width       # pidin shows names cut to this width (None: whole)
        self.pid_of = {}
        self.next_pid = 4000

    def __call__(self, argv, timeout, env=None):
        self.calls.append((list(argv), timeout, dict(env or {})))
        assert argv[:4] == ["timeout", argv[1], "sshpass", "-e"], argv
        if argv[4] == "scp":
            return 0, "", ""
        cmd = argv[-1]
        m = re.match(r"^echo (\S+) \| sudo -S -p '' sh -c '(.*)'$", cmd)
        if m:
            return self.root(m.group(2))
        if cmd == "pidin -f an":
            rows = []
            for n in sorted(self.procs):
                if n not in self.pid_of:
                    self.pid_of[n] = self.next_pid
                    self.next_pid += 1
                path = "/tmp/" + n
                rows.append("  %d %s\n" % (self.pid_of[n], path[:self.name_width]))
            return 0, "     pid name\n" + "".join(rows), ""
        if cmd == "echo $SSH_CLIENT":
            return 0, self.ssh_client + "\n", ""
        if cmd.startswith("test -e "):
            return (0 if cmd[8:] in self.devs else 1), "", ""
        if cmd.startswith("cat "):
            p = cmd[4:]
            return (0, self.logs[p], "") if p in self.logs else (1, "", "no such file")
        if cmd.startswith(("chmod 755 ", "rm -f ")):
            return 0, "", ""
        return 127, "", "unexpected command: " + cmd

    def root(self, cmd):
        m = re.match(r"^nohup /tmp/(rg_gate_\w+|rg_guardd_\w+) (.*) > (\S+) 2>&1 < /dev/null &"
                     r"( echo \$!)?$", cmd)
        if m:
            name, args, log, echo = m.groups()
            self.procs.add(name)
            self.pid_of[name] = self.next_pid
            self.next_pid += 1
            if name.startswith("rg_gate_"):
                self.devs.add(re.search(r"--dev (\S+)", args).group(1))
                self.logs[log] = "GATE start pid=7\n" + ("GATE up pid=7\n" if self.gate_up else "")
            else:
                self.logs[log] = "rg_guardd: up\n"
            return 0, ("%d\n" % self.pid_of[name]) if echo else "", ""
        m = re.match(r"^slay -f -Q (-s SIGKILL )?(\w+) < /dev/null$", cmd)
        if m:
            kill, name = m.groups()
            if name in self.procs and (kill or name not in self.sticky):
                self.procs.discard(name)
                if name.startswith("rg_gate_") and not kill:
                    log = "/tmp/%s.log" % name
                    self.logs[log] = self.logs.get(log, "") + "GATE exit why=signal code=0\n"
            return 0, "", ""
        return 127, "", "unexpected root command: " + cmd

    def commands(self):
        out = []
        for argv, _, _ in self.calls:
            if argv[4] == "scp":
                out.append("scp " + argv[-1])
            else:
                m = re.match(r"^echo \S+ \| sudo -S -p '' sh -c '(.*)'$", argv[-1])
                out.append(("root: " + m.group(1)) if m else argv[-1])
        return out


class StubVm:
    """llama: one (state, detail) for every check, or a list of them, one per check in order
    (the last one repeats)."""

    def __init__(self, llama=("stopped", ""), virbr0="192.168.122.1"):
        self._llama = list(llama) if isinstance(llama, list) else [llama]
        self._virbr0 = virbr0
        self.llama_calls = 0

    def uptime(self):
        return "10:00:00 up 1 day, load average: 0.10, 0.20, 0.30"

    def top(self):
        return "%CPU COMMAND | 1.0 python3"

    def llama(self):
        ans = self._llama[min(self.llama_calls, len(self._llama) - 1)]
        self.llama_calls += 1
        if isinstance(ans, Exception):
            raise ans
        return ans

    def virbr0_ip(self):
        return self._virbr0


class TargetTests(unittest.TestCase):
    def test_every_call_is_time_boxed_and_password_free(self):
        sim = SimTarget()
        t = rx.Target("192.168.122.146", runner=sim)
        t.ssh("pidin -f an")
        t.sudo("slay -f -Q rg_gate_x < /dev/null")
        t.scp(os.path.join(ROOT, "build", "rg_gate"), "/tmp/rg_gate_x")
        (a1, to1, e1), (a2, _, _), (a3, to3, _) = sim.calls
        self.assertEqual(a1[:5], ["timeout", "60", "sshpass", "-e", "ssh"])
        self.assertEqual(a3[:5], ["timeout", "120", "sshpass", "-e", "scp"])
        self.assertGreater(to1, 60)
        self.assertGreater(to3, 120)
        self.assertIn("ConnectTimeout=10", a1)
        self.assertEqual(e1, {"SSHPASS": "qnxuser"})
        self.assertNotIn("qnxuser", " ".join(a1[:-2]))       # not on the local command line
        self.assertEqual(a1[-2], "qnxuser@192.168.122.146")
        self.assertEqual([k for k, _ in t.log], ["ssh", "sudo", "scp"])
        self.assertNotIn("echo qnxuser", repr(t.log))
        with self.assertRaises(ValueError):
            t.sudo("sh -c 'x'")
        with self.assertRaises(ValueError):
            rx.Target("not-an-ip", runner=sim)
        with self.assertRaises(ValueError):
            rx.Target("1.2.3.4", password="a b", runner=sim)
        with self.assertRaises(ValueError):
            t.cat("relative/path")

    def session(self, sim, **kw):
        t = rx.Target("192.168.122.146", runner=sim)
        return rx.DeploySession(t, "rxT1", "/x/build/rg_gate", "/x/build/rg_guardd", 400.5,
                                vm=StubVm(), sleep=lambda s: None, **kw)

    def test_commands(self):
        s = self.session(SimTarget())
        self.assertEqual(
            s.gate_command("192.168.122.1"),
            "nohup /tmp/rg_gate_rxT1 --dev /dev/rg_motor_rxT1 --period-us 10000 --lease-periods 2 "
            "--unlatch-decisions 2 --writer-uid 1001 --reader-gid 1005 --plant 192.168.122.1:47804 "
            "--cpu 2 --run-as 1004:1004 --seconds 401 > /tmp/rg_gate_rxT1.log 2>&1 < /dev/null &")
        self.assertEqual(
            s.guard_command(),
            "nohup /tmp/rg_guardd_rxT1 --period-us 10000 --run-as 1001:1001 --no-sim-range "
            "--gate /dev/rg_motor_rxT1 --gate-cpu 3 --seconds 401 > /tmp/rg_guardd_rxT1.log "
            "2>&1 < /dev/null &")
        with self.assertRaises(ValueError):
            rx.DeploySession(s.t, "x; rm -rf /", "a", "b", 10)
        with self.assertRaises(ValueError):
            rx.DeploySession(s.t, "ok", "a", "b", 0)

    def test_setup_and_teardown(self):
        sim = SimTarget()
        s = self.session(sim)
        s.setup()
        self.assertEqual((s.plant_ip, s.plant_how), ("192.168.122.1", "$SSH_CLIENT on the target"))
        self.assertEqual(sim.procs, {"rg_gate_rxT1", "rg_guardd_rxT1"})
        s.teardown()
        self.assertEqual(sim.procs, set())
        cmds = sim.commands()
        order = [c for c in cmds if c.startswith(("scp", "root:", "chmod", "rm"))]
        self.assertEqual(order, [
            "scp qnxuser@192.168.122.146:/tmp/rg_gate_rxT1",
            "scp qnxuser@192.168.122.146:/tmp/rg_guardd_rxT1",
            "chmod 755 /tmp/rg_gate_rxT1 /tmp/rg_guardd_rxT1",
            "root: " + s.gate_cmd + " echo $!", "root: " + s.guard_cmd + " echo $!",
            "root: slay -f -Q rg_guardd_rxT1 < /dev/null",
            "root: slay -f -Q rg_gate_rxT1 < /dev/null",
            "rm -f /tmp/rg_gate_rxT1 /tmp/rg_guardd_rxT1"])
        self.assertIn("GATE exit", s.gate_log)
        self.assertEqual(s.guard_log, "rg_guardd: up\n")
        self.assertEqual(s.notes, ["rg_guardd_rxT1 stopped by SIGTERM (slay -f -Q)",
                                   "rg_gate_rxT1 stopped by SIGTERM (slay -f -Q)",
                                   "binaries deleted from the target"])
        self.assertEqual(sorted(s.pids), ["rg_gate_rxT1", "rg_guardd_rxT1"])
        for argv, _, _ in sim.calls:
            self.assertEqual(argv[0], "timeout")
            self.assertIn(argv[1], ("60", "120"))

    def test_running_check_survives_shortened_names(self):
        """If pidin showed names cut short, the pid printed at the start still finds ours."""
        sim = SimTarget(name_width=14)                      # "/tmp/rg_guardd" ...
        s = self.session(sim)
        s.setup()                                           # the guard's start check passes
        self.assertTrue(s.running("rg_guardd_rxT1"))
        s.teardown()
        self.assertEqual(sim.procs, set())
        self.assertEqual(s.notes[0], "rg_guardd_rxT1 stopped by SIGTERM (slay -f -Q)")
        # a shortened leftover of someone else's is still seen (and left alone)
        sim = SimTarget(others={"rg_guardd_reg4242"}, name_width=14)
        with self.assertRaisesRegex(rx.SetupError, "rg_guardd"):
            self.session(sim).setup()

    def test_sigkill_only_by_our_name_after_sigterm(self):
        sim = SimTarget(sticky={"rg_gate_rxT1"})
        s = self.session(sim)
        s.setup()
        s.teardown()
        slays = [c for c in sim.commands() if "slay" in c]
        self.assertEqual(slays, ["root: slay -f -Q rg_guardd_rxT1 < /dev/null",
                                 "root: slay -f -Q rg_gate_rxT1 < /dev/null",
                                 "root: slay -f -Q -s SIGKILL rg_gate_rxT1 < /dev/null"])
        self.assertIn("SIGKILL by name", s.notes[1])

    def test_other_processes_are_left_alone(self):
        sim = SimTarget(others={"rg_guardd_reg4242", "rg_gate_other"})
        s = self.session(sim)
        with self.assertRaisesRegex(rx.SetupError, "rg_gate_other,rg_guardd_reg4242"):
            s.setup()
        self.assertFalse([c for c in sim.commands() if c.startswith(("root:", "scp", "chmod"))])
        s.teardown()                                          # nothing of ours to stop
        self.assertFalse([c for c in sim.commands() if "slay" in c or c.startswith("rm")])
        self.assertEqual(sim.procs, {"rg_guardd_reg4242", "rg_gate_other"})
        self.assertTrue(rx.is_gate_or_guard("rg_guardd"))
        self.assertFalse(rx.is_gate_or_guard("gate_probe_x"))

    def test_plant_address_fallback(self):
        sim = SimTarget(ssh_client="")
        s = self.session(sim)
        self.assertEqual(s.discover_plant(), "192.168.122.1")
        self.assertEqual(s.plant_how, "virbr0 on this VM")
        s = rx.DeploySession(rx.Target("1.2.3.4", runner=SimTarget(ssh_client="garbage")), "a",
                             "g", "h", 10, vm=StubVm(virbr0=None), sleep=lambda x: None)
        with self.assertRaises(rx.SetupError):
            s.discover_plant()
        s = rx.DeploySession(rx.Target("1.2.3.4", runner=SimTarget()), "a", "g", "h", 10,
                             plant_ip="10.0.0.9", vm=StubVm(), sleep=lambda x: None)
        self.assertEqual((s.discover_plant(), s.plant_how), ("10.0.0.9", "--plant-ip"))

    def test_gate_that_never_comes_up(self):
        sim = SimTarget(gate_up=False)
        s = self.session(sim)
        with self.assertRaisesRegex(rx.SetupError, "GATE up"):
            s.setup()
        self.assertNotIn("rg_guardd_rxT1", sim.procs)       # the guard was never started
        s.teardown()
        self.assertEqual(sim.procs, set())


# ------------------------------------------------------------------ end to end (fake target)
class FakeTarget:
    """rg_guardd + rg_gate in miniature on 127.0.0.1 (OS-assigned ports), with threads like the
    guard's: sensor (each '<fff' sample: range, and the release index at its arrival), intake
    (proposals decided by rg_bridge.reference_decide with the newest valid range, answered as
    RGD1) and control every 10 ms (release index + 1; the held command while ACCEPT/CLAMP and
    younger than 150 ms; the range re-check: SENSOR_ZERO, ZONE_ZERO; one RGM1 per cycle, URGENT
    on a drop to zero; a "GATE EV REACT" line for a ZONE_ZERO drop). The gate is LIVE throughout
    (no latch logic). zone_zero=False leaves the re-check out: a broken guard. Its times are
    CLOCK_MONOTONIC, the guard's clock, on which the proposer stamps t_sent_ns (the hold rule
    compares the two); the control period is paced on time.monotonic()."""

    PERIOD = 0.010

    @staticmethod
    def _now():
        return rg.mono_ns() / 1e9

    def __init__(self, log_path, zone_zero=True):
        self.params = rg.Params(rg.default_spec())
        self.zone_zero = zone_zero
        self.lock = threading.Lock()
        self.rel = 0
        self.sensor = None
        self.last = None
        self.moving = False
        self.pub_seq = 1
        self.epoch = 0x13579BDF
        self.motor_addr = None
        self.log = open(log_path, "a", encoding="utf-8")
        self.prop_sock, self.prop_port = self._bind()
        self.sensor_sock, self.sensor_port = self._bind()
        self.out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.out.bind((LO, 0))
        self._stop = threading.Event()
        self.threads = [threading.Thread(target=f, daemon=True)
                        for f in (self._sensor, self._intake, self._control)]
        for t in self.threads:
            t.start()

    @staticmethod
    def _bind():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind((LO, 0))
        s.settimeout(0.05)
        return s, s.getsockname()[1]

    def set_motor(self, port):
        self.motor_addr = (LO, port)

    def _range_locked(self, now):
        if self.sensor is None:
            return None
        r, _, t = self.sensor
        return r if (now - t <= 0.2 and r == r and r >= 0.0) else None

    def _sensor(self):
        while not self._stop.is_set():
            try:
                data, _ = self.sensor_sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                return
            if len(data) >= 12:
                r = struct.unpack_from("<fff", data)[0]
                with self.lock:
                    self.sensor = (r, self.rel, self._now())

    def _intake(self):
        while not self._stop.is_set():
            try:
                data, addr = self.prop_sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                return
            try:
                p = rg.unpack_proposal(data)
            except rg.BridgeError:
                continue
            with self.lock:
                rng = self._range_locked(self._now())
            d = rg.reference_decide(data, rng, p.t_sent_ns, robot_xy=(1.0, 5.0))
            d.t_decided_ns = rg.mono_ns()
            with self.lock:
                self.last = (d, p.t_sent_ns / 1e9)
            try:
                self.prop_sock.sendto(rg.pack_decision(d), addr)
            except OSError:
                pass

    def _control(self):
        nxt = time.monotonic()
        while not self._stop.is_set():
            nxt += self.PERIOD
            d = nxt - time.monotonic()
            if d > 0:
                time.sleep(d)
            else:
                nxt = time.monotonic()
            now = self._now()
            with self.lock:
                self.rel += 1
                rel, last, sensor = self.rel, self.last, self.sensor
                rng = self._range_locked(now)
            self._cycle(now, rel, last, sensor, rng)

    def _cycle(self, now, rel, last, sensor, rng):
        dec = None
        if last is None:
            flags, vx = rg.GATE_F_NO_DECISION, 0.0
        else:
            dec, t_prop = last
            held = dec.decision in (rg.ACCEPT, rg.CLAMP) and now - t_prop <= 0.150
            flags = HELD if held else HOLD_FAILED
            vx = rg.f32(dec.applied_vx) if held else 0.0
        if vx != 0.0:
            if rng is None:
                vx, flags = 0.0, flags | rg.GATE_F_SENSOR_ZERO
            elif self.zone_zero and self.params.zone_limit(rng) <= 0.0:
                vx, flags = 0.0, flags | ZONE_ZERO
        out = rg.OUT_PASS if flags & HELD else rg.OUT_ZERO_CMD
        moving = out == rg.OUT_PASS and vx != 0.0
        edge = self.moving and not moving
        self.moving = moving
        age = rel - sensor[1] if rng is not None else 0xFFFF
        if edge and flags & ZONE_ZERO:
            self.log.write("GATE EV REACT range_age=%d open_id=1 pid=1 t_ns=%d tick=%d\n"
                           % (age, rg.mono_ns(), rel))
            self.log.flush()
        m = rg.MotorFrame(state=rg.GATE_LIVE, out_reason=out, latch_reason=rg.LATCH_NONE,
                          frame_flags=flags, boot_epoch=self.epoch, pub_seq=self.pub_seq,
                          gate_tick=rel, vx=vx, valid_for_us=25000 if out == rg.OUT_PASS else 0,
                          frame_cycle=rel, dec_seq=0 if dec is None else dec.seq,
                          range_m=rng if rng is not None else -1.0, range_age=age, writer_epoch=1,
                          guard_misses=0, ticks_since_frame=0,
                          pub_kind=rg.PUB_URGENT if edge else rg.PUB_TICK, latches=1)
        self.pub_seq += 1
        if self.motor_addr is not None:
            try:
                self.out.sendto(rg.pack_motor(m), self.motor_addr)
            except OSError:
                pass

    def close(self):
        self._stop.set()
        for t in self.threads:
            t.join(5.0)
        for s in (self.prop_sock, self.sensor_sock, self.out):
            s.close()
        self.log.close()


def short_protocol(trials=4):
    return rx.Protocol(trials=trials, min_valid=1, seed=7, wait_s=(0.15, 0.3), warmup_s=15.0,
                       settle_s=0.3, tail_s=0.4)


class LiveFakeTests(unittest.TestCase):
    """The live loop (--attach) end to end against FakeTarget: drivers, phase alignment, trial
    records, judging, cross-check and the results file. Generous hang guards only."""

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="rx_live_")
        for name in ("rg_gate", "rg_guardd"):
            with open(os.path.join(self.dir, name), "wb") as fh:
                fh.write(name.encode())

    def run_live(self, fake, vm=None, allow_load=False, proto=None, write_results=True):
        log = os.path.join(self.dir, "gate.log")
        cfg = rx.LiveConfig(
            mode="attach", qnx_ip=LO, proto=proto or short_protocol(), suffix="t1",
            run_dir=os.path.join(self.dir, "run"),
            ports=rx.Ports(prop=fake.prop_port, sensor=fake.sensor_port, decision=0, motor=0),
            out_path=os.path.join(self.dir, "res", "reaction.txt"),
            lock_path=os.path.join(self.dir, "lock"), lock_wait_s=5, allow_load=allow_load,
            gate_bin=os.path.join(self.dir, "rg_gate"), guard_bin=os.path.join(self.dir, "rg_guardd"),
            gate_log_cmd="cat " + shlex.quote(log), argv=["tools/reaction_test.py", "--attach"],
            bind=LO, write_results=write_results)
        out, err = io.StringIO(), io.StringIO()
        rc = rx.live_run(cfg, vm=vm or StubVm(), on_bound=lambda b: fake.set_motor(b["motor"]),
                         stdout=out, stderr=err)
        return rc, out.getvalue(), err.getvalue(), cfg

    def fake(self, **kw):
        f = FakeTarget(os.path.join(self.dir, "gate.log"), **kw)
        self.addCleanup(f.close)
        return f

    def test_healthy_guard_passes(self):
        rc, out, err, cfg = self.run_live(self.fake())
        lines = out.splitlines()
        self.assertRegex(lines[-1], REACTION_RE, err)
        self.assertEqual(rc, 0, out + err)
        trials = [ln for ln in lines if ln.startswith("TRIAL ")]
        self.assertEqual(len(trials), 4)
        for ln in trials:
            f = dict(tok.split("=", 1) for tok in ln.split()[1:])
            self.assertIn(f["verdict"], ("ok", "invalid"), ln)
            if f["verdict"] == "ok":
                self.assertIn(f["cycles"], ("0", "1"), ln)
                self.assertEqual((f["flags"], f["pub_kind"], f["react"]),
                                 ("HELD|ZONE_ZERO", "URGENT", "1"), ln)
        self.assertTrue(any(ln.startswith("XCHECK ") and ln.endswith("-> match") for ln in lines),
                        out)
        self.assertIn("\n# TIMING-CLEAN: llama-server not running on the build VM (pgrep at start, "
                      "after warm-up, after the trials)\n", out)
        self.assertIn("# mode: attach; target 127.0.0.1", out)
        self.assertEqual(sum(1 for ln in lines if ln.startswith("vm: GATE_DRIVE ")), 3)
        with open(cfg.out_path) as fh:
            self.assertEqual(fh.read(), out)
        recs = rx.read_records(os.path.join(cfg.run_dir, "trials.jsonl"), "trial")
        self.assertEqual([r["i"] for r in recs], [0, 1, 2, 3])
        for r in recs:
            self.assertTrue(r["t_sample"] < r["t_stream"] < r["t_back"])
            self.assertIsNotNone(r["phase_ms"])
            self.assertTrue(10.0 <= r["phase_ms"] <= 30.0, r)
            self.assertGreaterEqual(r["t_sample"] - r["prop_t"], 0.0099)
        # the recorded run judges the same again
        out2 = io.StringIO()
        rc2 = rx.main(["--judge", cfg.run_dir], stdout=out2, stderr=io.StringIO())
        self.assertEqual(rc2, rc)
        self.assertEqual(out2.getvalue().splitlines()[-1], lines[-1])
        self.assertTrue(any(ln.startswith("# re-judged at ") for ln in out2.getvalue().splitlines()))

    def test_deploy_mode_end_to_end(self):
        """--deploy through live_run: the session (SimTarget answers the ssh/scp lines) plus the
        UDP side (FakeTarget); the gate log read over "ssh" carries the fake's REACT lines."""
        fake = self.fake()
        fake_log = os.path.join(self.dir, "gate.log")

        class DeploySim(SimTarget):
            def __call__(self, argv, timeout, env=None):
                rc, out, err = super().__call__(argv, timeout, env)
                if argv[4] == "ssh" and argv[-1] == "cat /tmp/rg_gate_dep1.log" and rc == 0:
                    with open(fake_log) as fh:
                        out = out.replace("GATE up pid=7\n", "GATE up pid=7\n" + fh.read())
                return rc, out, err

        sim = DeploySim()
        cfg = rx.LiveConfig(
            mode="deploy", qnx_ip=LO, proto=short_protocol(3), suffix="dep1",
            run_dir=os.path.join(self.dir, "run"),
            ports=rx.Ports(prop=fake.prop_port, sensor=fake.sensor_port, decision=0, motor=0),
            out_path=os.path.join(self.dir, "res.txt"), lock_path=os.path.join(self.dir, "lock"),
            gate_bin=os.path.join(self.dir, "rg_gate"), guard_bin=os.path.join(self.dir, "rg_guardd"),
            argv=["tools/reaction_test.py", "--deploy"], bind=LO)
        motor = {}

        def bound(b):
            motor.update(b)
            fake.set_motor(b["motor"])
        out = io.StringIO()
        rc = rx.live_run(cfg, vm=StubVm(), target=rx.Target(LO, runner=sim), on_bound=bound,
                         stdout=out, stderr=io.StringIO())
        text = out.getvalue()
        lines = text.splitlines()
        self.assertEqual(rc, 0, text)
        self.assertEqual(sim.procs, set())                    # both stopped
        self.assertIn("# target: (root, detached) nohup /tmp/rg_gate_dep1 --dev /dev/rg_motor_dep1 "
                      "--period-us 10000", text)
        self.assertIn("--plant 192.168.122.1:%d " % motor["motor"], text)
        self.assertIn("# target: (root, detached) nohup /tmp/rg_guardd_dep1 --period-us 10000 "
                      "--run-as 1001:1001 --no-sim-range --gate /dev/rg_motor_dep1", text)
        for note in ("# target: rg_guardd_dep1 stopped by SIGTERM (slay -f -Q)",
                     "# target: rg_gate_dep1 stopped by SIGTERM (slay -f -Q)",
                     "# target: binaries deleted from the target", "# mode: deploy; target "
                     "127.0.0.1; plant (RGM1 destination) 192.168.122.1:%d ($SSH_CLIENT on the "
                     "target)" % motor["motor"], "gate: GATE up pid=7", "gate: GATE exit why=signal"):
            self.assertIn(note, text)
        self.assertTrue(any(ln.startswith("XCHECK gate REACT events {") and ln.endswith("-> match")
                            for ln in lines), text)
        self.assertRegex(lines[-1], REACTION_RE)
        self.assertTrue(os.path.exists(os.path.join(cfg.run_dir, "gate.log")))
        for argv, _, _ in sim.calls:
            self.assertEqual(argv[0], "timeout")

    def test_broken_guard_fails(self):
        """No range re-check: FAIL. Also attach mode while llama-server runs (labelled, not
        refused) and without a results file (the caller writes it)."""
        rc, out, err, cfg = self.run_live(self.fake(zone_zero=False),
                                          vm=StubVm(llama=("running", "pid 4242")),
                                          write_results=False)
        lines = out.splitlines()
        self.assertEqual(rc, 1, out + err)
        self.assertTrue(lines[-1].endswith("| RESULT FAIL"), lines[-1])
        self.assertIn("nonzero_in_zone", out)
        self.assertIn("\n# NOT TIMING-CLEAN: llama-server running on the build VM (pgrep at start: "
                      "running, pid 4242; after warm-up: running, pid 4242; after the trials: "
                      "running, pid 4242)\n", out)
        self.assertFalse(os.path.exists(cfg.out_path))
        self.assertIn("no results file (attach mode", err)
        self.assertTrue(os.path.exists(os.path.join(cfg.run_dir, "run.json")))

    def test_llama_started_during_the_run_is_not_timing_clean(self):
        """The label covers the whole run (REACTION-TIMING-LABEL-START-ONLY): llama-server
        stopped at the start but running after the warm-up, or a check that fails, gives NOT
        TIMING-CLEAN, in the output and in run.json (its --judge header)."""
        for answers, want in (
                ([("stopped", ""), ("running", "pid 77"), ("stopped", "")],
                 "\n# NOT TIMING-CLEAN: llama-server running on the build VM (pgrep after "
                 "warm-up: running, pid 77)\n"),
                ([("stopped", ""), ("stopped", ""), OSError("pgrep vanished")],
                 "\n# NOT TIMING-CLEAN: llama-server unknown on the build VM (pgrep after the "
                 "trials: unknown, OSError: pgrep vanished)\n")):
            with self.subTest(answers=answers):
                vm = StubVm(llama=answers)
                fake = self.fake()
                rc, out, err, cfg = self.run_live(fake, vm=vm, proto=short_protocol(2))
                self.assertEqual(vm.llama_calls, 3)
                self.assertIn(want, out)
                self.assertNotIn("\n# TIMING-CLEAN", out)
                with open(os.path.join(cfg.run_dir, "run.json")) as fh:
                    meta = json.load(fh)
                self.assertEqual("\n# %s\n" % meta["timing"], want)
                self.assertEqual([c[0] for c in meta["llama_checks"]],
                                 ["at start", "after warm-up", "after the trials"])
                self.assertIn("NOT TIMING-CLEAN", err)
                fake.close()
                shutil.rmtree(cfg.run_dir)                 # the next run makes them anew
                shutil.rmtree(os.path.dirname(cfg.out_path))

    def test_refusals_before_anything_runs(self):
        fake = self.fake()
        log = os.path.join(self.dir, "gate.log")
        cfg = rx.LiveConfig(
            mode="deploy", qnx_ip=LO, proto=short_protocol(), suffix="t3",
            run_dir=os.path.join(self.dir, "run3"),
            ports=rx.Ports(prop=fake.prop_port, sensor=fake.sensor_port, decision=0, motor=0),
            out_path=os.path.join(self.dir, "res3.txt"), lock_path=os.path.join(self.dir, "lock"),
            gate_bin=os.path.join(self.dir, "rg_gate"), guard_bin=os.path.join(self.dir, "rg_guardd"),
            gate_log_cmd="cat " + shlex.quote(log), bind=LO)
        sim = SimTarget()
        # --deploy while llama-server runs, without --allow-load: exit 2, nothing touched
        err = io.StringIO()
        rc = rx.live_run(cfg, vm=StubVm(llama=("running", "pid 1")),
                         target=rx.Target("192.168.122.146", runner=sim), stdout=io.StringIO(),
                         stderr=err)
        self.assertEqual((rc, sim.calls), (2, []))
        self.assertIn("--allow-load", err.getvalue())
        self.assertFalse(os.path.exists(cfg.run_dir) or os.path.exists(cfg.out_path))
        cfg.mode, cfg.gate_log_cmd = "attach", None
        # the motor port is taken: exit 2
        held = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        held.bind((LO, 0))
        self.addCleanup(held.close)
        cfg.ports = rx.Ports(prop=fake.prop_port, sensor=fake.sensor_port, decision=0,
                             motor=held.getsockname()[1])
        err = io.StringIO()
        self.assertEqual(rx.live_run(cfg, vm=StubVm(), stdout=io.StringIO(), stderr=err), 2)
        self.assertIn("must be free", err.getvalue())
        self.assertFalse(os.path.exists(cfg.run_dir))
        # --deploy without binaries: exit 2
        cfg.mode, cfg.gate_bin = "deploy", os.path.join(self.dir, "missing")
        self.assertEqual(rx.live_run(cfg, vm=StubVm(), stdout=io.StringIO(),
                                     stderr=io.StringIO()), 2)
        # the lock stays busy: exit 3
        lock = rx.TargetLock(cfg.lock_path, wait_s=0)
        lock.acquire()
        self.addCleanup(lock.release)
        cfg.mode, cfg.lock_wait_s = "attach", 0.2
        cfg.ports = rx.Ports(prop=fake.prop_port, sensor=fake.sensor_port, decision=0, motor=0)
        self.assertEqual(rx.live_run(cfg, vm=StubVm(), stdout=io.StringIO(),
                                     stderr=io.StringIO()), 3)
        self.assertFalse(os.path.exists(cfg.run_dir))

    def test_no_gate_stream_is_a_setup_failure_with_a_results_file(self):
        fake = self.fake()
        proto = short_protocol()
        proto.warmup_s = 0.5
        log = os.path.join(self.dir, "gate.log")
        cfg = rx.LiveConfig(
            mode="attach", qnx_ip=LO, proto=proto, suffix="t2",
            run_dir=os.path.join(self.dir, "run2"),
            ports=rx.Ports(prop=fake.prop_port, sensor=fake.sensor_port, decision=0, motor=0),
            out_path=os.path.join(self.dir, "res2.txt"), lock_path=os.path.join(self.dir, "lock"),
            gate_log_cmd="cat " + shlex.quote(log), bind=LO)
        out = io.StringIO()
        rc = rx.live_run(cfg, vm=StubVm(), stdout=out, stderr=io.StringIO())   # motor never set
        lines = out.getvalue().splitlines()
        self.assertEqual(rc, 1)
        self.assertTrue(any(ln.startswith("SETUP FAIL no moving LIVE PASS") for ln in lines))
        self.assertEqual(lines[-1], "REACTION n=0 valid=0 zone_zero=0 cycles_max=- hist={} "
                                    "pub_ticks_max=- | RESULT FAIL")
        self.assertTrue(os.path.exists(cfg.out_path))


# ------------------------------------------------------------------ command line
class CliTests(unittest.TestCase):
    def run_main(self, argv):
        """main() with live_run replaced by a recorder: no CLI test reaches a lock or a port."""
        out, err = io.StringIO(), io.StringIO()
        self.cfgs = []

        def fake_live_run(cfg, **kw):
            self.cfgs.append(cfg)
            return 0
        with mock.patch.object(rx, "live_run", fake_live_run), contextlib.redirect_stderr(err):
            try:
                rc = rx.main(argv, stdout=out, stderr=err)
            except SystemExit as e:
                rc = e.code
        return rc, out.getvalue(), err.getvalue()

    def test_bad_arguments(self):
        for argv in (["--trials", "49"], ["--attach", "--trials", "151"],
                     ["--deploy", "--ports", "1,2,3,4"], ["--plant-ip", "1.2.3.4"],
                     ["--deploy", "--gate-log", "/tmp/x.log"], ["--gate-log", "rel/x"],
                     ["--gate-log", "/tmp/x", "--gate-log-cmd", "cat x"],
                     ["--qnx-ip", "host.example"], ["--suffix", "a-b"], ["--ports", "1,2,3"],
                     ["--deploy", "--attach"], ["--attach", "--judge", "d"],
                     ["--lock-wait", "-1"], ["--trials", "x"]):
            rc, _, _ = self.run_main(argv)
            self.assertEqual((rc, self.cfgs), (2, []), argv)

    def test_attach_is_the_default_and_writes_no_file_unless_asked(self):
        """tools/gate_test.sh --all runs `reaction_test.py --qnx-ip IP` while it holds the lock and
        writes the results file itself."""
        for argv, mode, write in ((["--qnx-ip", "192.168.122.146"], "attach", False),
                                  (["--attach"], "attach", False),
                                  (["--results"], "attach", True),
                                  (["--out", "/tmp/r.txt"], "attach", True),
                                  (["--deploy"], "deploy", True)):
            rc, _, _ = self.run_main(argv)
            self.assertEqual(rc, 0, argv)
            (cfg,) = self.cfgs
            self.assertEqual((cfg.mode, cfg.write_results, cfg.lock_held), (mode, write, False),
                             argv)

    def test_config(self):
        a = rx.build_parser().parse_args(["--attach", "--seed", "5", "--suffix", "abc",
                                          "--ports", "9,8,0,0", "--gate-log", "/tmp/g.log"])
        cfg = rx.config_from_args(a, ["x"])
        self.assertEqual((cfg.mode, cfg.suffix, cfg.proto.seed, cfg.proto.trials, cfg.ports),
                         ("attach", "abc", 5, 60, rx.Ports(9, 8, 0, 0)))
        self.assertEqual(cfg.run_dir, os.path.join(ROOT, "build", "reaction_abc"))
        a = rx.build_parser().parse_args(["--deploy"])
        cfg = rx.config_from_args(a, ["x"])
        self.assertRegex(cfg.suffix, r"^rx\d{10}_\d{1,5}$")
        self.assertLessEqual(len(cfg.suffix), 24)            # gate_test.sh's SFX rule: 6..24
        self.assertEqual((cfg.ports, cfg.lock_path, cfg.lock_wait_s), (rx.Ports(),
                                                                       "~/qnx_target.lock", 600))

    def test_judge_missing_directory(self):
        rc, _, err = self.run_main(["--judge", os.path.join(tempfile.mkdtemp(), "nothing")])
        self.assertEqual(rc, 2)
        self.assertIn("no trials.jsonl", err)

    def test_judge_writes_a_new_file(self):
        d = tempfile.mkdtemp(prefix="rx_judge_")
        s = Synth()
        trials = [zone_trial(s, i=i) for i in range(3)]
        with open(os.path.join(d, "trials.jsonl"), "w") as fh:
            for t in trials:
                fh.write(json.dumps(t) + "\n")
        with open(os.path.join(d, "mon.jsonl"), "w") as fh:
            for r in s.dgs():
                fh.write(json.dumps(r) + "\n")
            fh.write('{"type":"dg","partial')                      # a killed writer's last line
        with open(os.path.join(d, "run.json"), "w") as fh:
            json.dump({"protocol": {"trials": 3, "min_valid": 3}, "plant_timeout_ms": 50,
                       "header": ["# h1"]}, fh)
        out_path = os.path.join(d, "r.txt")
        rc, out, _ = self.run_main(["--judge", d, "--out", out_path])
        self.assertEqual(rc, 0, out)
        self.assertEqual(out.splitlines()[0], "# h1")
        self.assertEqual(out.splitlines()[-1], "REACTION n=3 valid=3 zone_zero=3 cycles_max=1 "
                                               "hist={0:0,1:3} pub_ticks_max=0 | RESULT PASS")
        rc, out2, _ = self.run_main(["--judge", d, "--out", out_path])
        self.assertTrue(os.path.exists(os.path.join(d, "r_r2.txt")))

    def test_module_doc_names_the_contract(self):
        doc = rx.__doc__
        for needle in ("REACTION n=N valid=V zone_zero=Z cycles_max=M", "--lock-held",
                       "slay -f -Q", "timeout 60", "timeout 120", "--no-sim-range",
                       "QNX 8.0 QSTI in QEMU, nested virtualisation, not WCET",
                       "NOT TIMING-CLEAN", "decision_first", "single_lost", "pub_gap"):
            self.assertIn(needle, doc)


if __name__ == "__main__":
    unittest.main()
