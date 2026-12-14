"""tests of rg_isaac_mirror.py, the mirror (build group F3; the file belongs to F3 through the
tests/test_statelink_ prefix).

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_statelink_mirror.py -v

What is shown (CONTRACT.md section 2: the part before Kit and the exit path, with a fake
`isaacsim`; the mirror's steps: play, a 60 ms display delay with interpolation, idle gaps
not recorded, Kit pumped about every 0.5 s meanwhile, late slots repeated and counted, a new run
id starts a new segment, the frame -> sim-t map):
  - run_loop on support.FakeClock: 25 frame slots per s of wall time; the display time is now -
    delay; nothing is recorded without a state and Kit is pumped every PUMP_SLOTS slots; a late
    slot repeats, but the first slot of a new run is always rendered; idle exit, the backstop and
    a signal end it with its counters; the timeline check every PUMP_SLOTS slots (replays
    counted); with the real StateSink, a stream's states are shown interpolated on arrival time,
    0.04 s of sim time per slot, an idle gap between two runs and a hole of lost records are not
    recorded (no state made up), and a stall of the mirror itself is repeated, not skipped;
  - timeline_keeper: plays again only when the timeline stopped; a failing check is noted once
    and switched off;
  - meta.json's segments carry wire.MIRROR_SEGMENT_KEYS (the recorder's segment counters plus the
    sink's run counters) and wire.judge_mirror judges them;
  - main(): usage errors (2) and a refused output path before anything is written; a taken
    output directory (9); a busy RGS1 port (9, recorded in meta.json, no Kit launch); the exit
    path through a fake SimulationApp (close(exit_code)) without the Isaac modules (1); with fake
    Isaac modules, a fake scene and the real recorder: a whole mirror session of two runs (exit 0,
    meta.json, state50.jsonl, frames.csv, the per-run notes with dropped frames), --delay-ms and
    --max-seconds reaching the loop, a stopped timeline played again, no first frame (6), a video
    FIFO that cannot be opened (9), a video that fails (1), a signal in the loop (0) and during
    the warm-up (130).
The signal dispositions run_main installs are restored after every test. Nothing here depends
on timing, except the @support.wallclock_test L0 loopback in miniature: fake_gate + amr_sim gate
mode with RG_STATE_UDP + StateSink + run_loop, judged by wire.judge_mirror.
"""
import contextlib
import csv
import io
import json
import os
import signal
import subprocess
import sys
import time
import types
import unittest
from unittest import mock

import support

from rgisaac import recorder, scene_isaac, statelink, wire  # noqa: E402
from test_statelink import START, ScheduledSocket, datagram  # noqa: E402

mirror = support.load_entry("rg_isaac_mirror")

RUN_A, RUN_B = 1796300000000, 1796300009000
RES = (16, 16)                  # --res W H: small frames for the fake camera
SIGNALS = tuple(getattr(signal, n) for n in ("SIGINT", "SIGTERM", "SIGHUP", "SIGPIPE")
                if hasattr(signal, n))


def state(run, t):
    """A minimal scene state for run_loop (it reads run and t; update() gets the whole dict)."""
    return {"run": run, "t": t}


class FakeSink:
    """The three StateSink calls run_loop makes, scripted: at(t) = script(t); idle_for is True
    from clock time idle_at on (seconds > 0 only)."""

    def __init__(self, clock, script, idle_at=None):
        self.clock, self.script, self.idle_at = clock, script, idle_at
        self.drains = 0
        self.asked = []

    def drain(self):
        self.drains += 1
        return 0

    def at(self, t):
        self.asked.append(t)
        return self.script(t)

    def idle_for(self, seconds):
        return seconds > 0 and self.idle_at is not None and self.clock() >= self.idle_at


class Rig:
    """Fake recorder, render and update of run_loop, logging into one event list (and the
    frames with their clock time into `frames_at`); render can cost fake time (every call:
    render_s; single calls: stall = {call number: s}) and raise KeyboardInterrupt on a given
    call."""

    def __init__(self, clock, render_s=0.0, interrupt_at_render=None, stall=None):
        self.clock = clock
        self.render_s = render_s
        self.interrupt_at_render = interrupt_at_render
        self.stall = dict(stall or {})
        self.events = []
        self.frames_at = []             # (clock time, "grab" | "repeat", sim_t or None)
        self.renders = 0

    def segment(self, label):
        self.events.append(("segment", label))

    def grab(self, sim_t=None):
        self.events.append(("grab", sim_t))
        self.frames_at.append((self.clock(), "grab", sim_t))

    def repeat(self):
        self.events.append(("repeat",))
        self.frames_at.append((self.clock(), "repeat", None))

    def render(self):
        self.renders += 1
        if self.renders == self.interrupt_at_render:
            raise KeyboardInterrupt
        self.events.append(("render",))
        if self.render_s:
            self.clock.advance(self.render_s)
        if self.renders in self.stall:
            self.clock.advance(self.stall[self.renders])

    def update(self, st):
        self.events.append(("update", st["run"], st["t"]))

    def frames(self):
        return [e for e in self.events if e[0] in ("grab", "repeat")]


def loop(sink, rig, clock, **kw):
    kw.setdefault("delay_s", wire.MIRROR_DELAY_S)
    return mirror.run_loop(sink, rig, rig.render, rig.update, clock=clock, sleep=clock.sleep,
                           **kw)


# ============================================================================== run_loop
class LoopTests(unittest.TestCase):
    def test_25_slots_per_second_and_the_display_time_is_now_minus_the_delay(self):
        clock = support.FakeClock(start=START)
        sink = FakeSink(clock, lambda t: state(RUN_A, round(t - START, 3)))
        rig = Rig(clock)
        n = loop(sink, rig, clock, max_seconds=0.98)
        self.assertEqual(n["end"], "max-seconds")
        self.assertEqual(n["slots"], 26)                    # slots begin until 0.98 s are past
        self.assertEqual((n["grabs"], n["repeats"], n["idle_slots"], n["segments"]), (26, 0, 0, 1))
        self.assertEqual(len(sink.asked), 26)
        for k, t in enumerate(sink.asked):
            self.assertAlmostEqual(t, START + k / wire.VIDEO_RATE - wire.MIRROR_DELAY_S, places=9)
        self.assertGreater(sink.drains, 26 * 10)            # also drained while waiting
        self.assertEqual(rig.events[:4], [("segment", str(RUN_A)), ("update", RUN_A, -0.06),
                                          ("render",), ("grab", -0.06)])
        for k in range(26):                                 # update, render, grab per slot
            self.assertEqual([e[0] for e in rig.events[1 + 3 * k:4 + 3 * k]],
                             ["update", "render", "grab"])

    def test_idle_slots_are_not_recorded_and_kit_is_pumped(self):
        self.assertLessEqual(abs(mirror.PUMP_SLOTS / wire.VIDEO_RATE - wire.KIT_PUMP_S),
                             1.0 / wire.VIDEO_RATE)
        clock = support.FakeClock(start=START)
        rig = Rig(clock)
        n = loop(FakeSink(clock, lambda t: None), rig, clock, max_seconds=1.99)
        self.assertEqual((n["end"], n["slots"], n["idle_slots"]), ("max-seconds", 51, 51))
        self.assertEqual((n["grabs"], n["repeats"], n["segments"]), (0, 0, 0))
        self.assertEqual(n["pumps"], 51 // mirror.PUMP_SLOTS)
        self.assertEqual(rig.events, [("render",)] * n["pumps"])

    def test_a_late_slot_repeats_but_a_new_run_is_always_rendered(self):
        """Each render costs 0.3 s, so the 6 slots after a grab are late (by 0.26 .. 0.06 s):
        they repeat. The display switches to run B in the slot right after a grab (a late
        slot): it is rendered all the same, so segment B never opens on run A's image."""
        clock = support.FakeClock(start=START)
        switch = START + 0.5
        sink = FakeSink(clock, lambda t: state(RUN_A if t < switch else RUN_B,
                                               round(t - START, 3)))
        rig = Rig(clock, render_s=0.3)
        n = loop(sink, rig, clock, max_seconds=3.0)
        self.assertEqual(n["slots"], n["grabs"] + n["repeats"] + n["idle_slots"])
        self.assertGreater(n["repeats"], 3 * n["grabs"])
        self.assertEqual(n["segments"], 2)
        segs = [i for i, e in enumerate(rig.events) if e[0] == "segment"]
        self.assertEqual([rig.events[i][1] for i in segs], [str(RUN_A), str(RUN_B)])
        i = segs[1]
        self.assertEqual(rig.events[i - 1][0], "grab")      # the slot before it was a grab ...
        self.assertEqual([e[0] for e in rig.events[i + 1:i + 4]], ["update", "render", "grab"])
        self.assertEqual(rig.events[i + 1][1], RUN_B)       # ... and this late slot shows B
        frames = rig.frames()
        self.assertEqual(frames[0][0], "grab")
        self.assertEqual(sum(1 for f in frames if f[0] == "repeat"), n["repeats"])

    def test_idle_exit_and_its_precedence(self):
        clock = support.FakeClock(start=START)
        sink = FakeSink(clock, lambda t: state(RUN_A, 0.0), idle_at=START + 0.3)
        n = loop(sink, Rig(clock), clock, idle_exit_s=1.0, max_seconds=5.0)
        self.assertEqual(n["end"], "idle")
        self.assertGreaterEqual(clock(), START + 0.3)
        self.assertLess(clock(), START + 0.3 + 2.0 / wire.VIDEO_RATE)
        # idle_exit_s 0 never asks for an idle exit (FakeSink honours seconds > 0 only)
        clock = support.FakeClock(start=START)
        sink = FakeSink(clock, lambda t: None, idle_at=START)
        n = loop(sink, Rig(clock), clock, idle_exit_s=0.0, max_seconds=0.5)
        self.assertEqual(n["end"], "max-seconds")

    def test_a_signal_ends_the_loop_with_its_counters(self):
        clock = support.FakeClock(start=START)
        rig = Rig(clock, interrupt_at_render=3)
        n = loop(FakeSink(clock, lambda t: state(RUN_A, 1.0)), rig, clock)
        self.assertEqual((n["end"], n["grabs"], n["slots"]), ("signal", 2, 3))
        self.assertEqual(rig.events[-1], ("update", RUN_A, 1.0))   # interrupted in the render

    def test_a_stream_is_shown_with_the_delay_interpolated(self):
        """The real StateSink on a scheduled socket: run A sends a record every 20 ms from 0.3 s
        to 1.28 s (sim t 0.02 .. 1.0). Slots show it 60 ms behind arrival, interpolated: 0.04 s
        of sim time per slot, nothing before the first record, the newest held for
        wire.MIRROR_HOLD_S after the last, then idle until the idle exit."""
        offs = [0.3 + 0.02 * i for i in range(50)]
        sock_clock = support.FakeClock(start=START)
        sock = ScheduledSocket(sock_clock, [(START + off, datagram(i + 1, RUN_A))
                                            for i, off in enumerate(offs)])
        sink = statelink.StateSink(sock=sock, clock=sock_clock, keep_s=5.0)
        self.addCleanup(sink.close)
        rig = Rig(sock_clock)
        n = loop(sink, rig, sock_clock, idle_exit_s=0.5)
        self.assertEqual(n["end"], "idle")
        self.assertEqual(sink.counters()["records"], 50)
        self.assertEqual(n["segments"], 1)
        grabs = [e[1] for e in rig.events if e[0] == "grab"]
        self.assertEqual(n["grabs"], len(grabs))
        self.assertEqual(n["repeats"], 0)
        self.assertEqual(n["slots"], n["grabs"] + n["idle_slots"])
        # shown while the display time is within [first arrival, last arrival + hold]
        shown_s = (offs[-1] - offs[0]) + wire.MIRROR_HOLD_S
        self.assertTrue(abs(len(grabs) - shown_s * wire.VIDEO_RATE) <= 2, len(grabs))
        self.assertTrue(all(b >= a for a, b in zip(grabs, grabs[1:])))
        moving = [b - a for a, b in zip(grabs, grabs[1:]) if b < 1.0]
        self.assertGreater(len(moving), 20)
        for step in moving[1:]:                             # 0.04 s of sim time per slot
            self.assertAlmostEqual(step, 0.04, delta=0.0045)
        self.assertEqual(grabs[-1], 1.0)                    # the newest, held
        self.assertLessEqual(grabs[0], 0.06)

    def stream_loop(self, items, idle_exit_s=1.0, **rig_kw):
        """run_loop over the real StateSink on a ScheduledSocket of (offset, datagram) items, on
        a FakeClock; returns (rig, counters)."""
        clock = support.FakeClock(start=START)
        sock = ScheduledSocket(clock, [(START + off, data) for off, data in items])
        sink = statelink.StateSink(sock=sock, clock=clock,
                                   keep_s=wire.MIRROR_DELAY_S + mirror.KEEP_S)
        self.addCleanup(sink.close)
        rig = Rig(clock, **rig_kw)
        return rig, loop(sink, rig, clock, idle_exit_s=idle_exit_s)

    def test_an_idle_gap_between_two_runs_is_not_recorded(self):
        """Run A streams until 1.28 s, run B from 4.28 s (3 s later, as sim5's runs): A's last
        state is recorded only while it is within MIRROR_HOLD_S of its arrival, nothing during
        the gap, then B in a segment of its own."""
        rig, n = self.stream_loop(stream(RUN_A, 0.3, 50) + stream(RUN_B, 4.28, 50), 4.0)
        self.assertEqual([e[1] for e in rig.events if e[0] == "segment"],
                         [str(RUN_A), str(RUN_B)])
        a_last = START + 1.28 + wire.MIRROR_DELAY_S + wire.MIRROR_HOLD_S    # its hold is over
        b_first = START + 4.28 + wire.MIRROR_DELAY_S                        # B is due
        in_gap = [f for f in rig.frames_at if a_last + 1e-9 < f[0] < b_first - 1e-9]
        self.assertEqual(in_gap, [])
        self.assertEqual(n["repeats"], 0)
        i = rig.events.index(("segment", str(RUN_B)))
        frames_of_a = [e for e in rig.events[:i] if e[0] in ("grab", "repeat")]
        self.assertEqual(frames_of_a[-1], ("grab", 1.0))   # A's newest, within its hold
        self.assertIn(("render",), rig.events[i - 3:i])     # Kit pumped during the gap

    def test_no_frame_is_made_up_across_a_hole_in_a_run(self):
        """Run A loses seqs 51..65 (0.3 s of sim time): no frame shows a sim time inside the
        hole. Seq 50's state is held for MIRROR_HOLD_S, then nothing until seq 66 is due."""
        rig, n = self.stream_loop(stream(RUN_A, 0.3, 50) + stream(RUN_A, 1.6, 50, seq0=66))
        self.assertEqual(n["segments"], 1)
        grabs = [f[2] for f in rig.frames_at]
        self.assertIn(1.0, grabs)                           # seq 50 (t 1.0), held
        self.assertEqual([t for t in grabs if 1.0 < t < 1.32], [])
        self.assertTrue(all(b >= a for a, b in zip(grabs, grabs[1:])))

    def test_a_stall_of_the_mirror_itself_is_repeated_not_skipped(self):
        """One render takes 0.3 s in the middle of a stream (the mirror stalls, the producer does
        not). The records that queued meanwhile are stamped late but have no hole in sim time,
        so the overdue slots still get a state: they repeat (counted, and judged by
        wire.judge_mirror) and the clip keeps every slot of the unstalled run."""
        items = stream(RUN_A, 0.3, 100)
        calm, n_calm = self.stream_loop(items)
        rig, n = self.stream_loop(items, stall={20: 0.3})
        self.assertEqual(n_calm["repeats"], 0)
        self.assertGreaterEqual(n["repeats"], 5)
        self.assertEqual(len(rig.frames_at), len(calm.frames_at))
        self.assertEqual(n["idle_slots"], n_calm["idle_slots"])

    def test_the_timeline_is_checked_every_pump_slots_slots(self):
        """keep_playing is called on every PUMP_SLOTS-th slot, idle or not; a True (the timeline
        had stopped and was played again) is counted as a replay."""
        for script in (lambda t: state(RUN_A, 1.0), lambda t: None):
            clock = support.FakeClock(start=START)
            checks = []

            def keep_playing():
                checks.append(clock())
                return len(checks) == 2

            n = loop(FakeSink(clock, script), Rig(clock), clock, max_seconds=1.99,
                     keep_playing=keep_playing)
            self.assertEqual(n["slots"], 51)
            self.assertEqual(len(checks), 51 // mirror.PUMP_SLOTS)
            self.assertEqual(n["replays"], 1)
            for k, t in enumerate(checks):                  # slot (k + 1) * PUMP_SLOTS - 1
                self.assertAlmostEqual(t, START + ((k + 1) * mirror.PUMP_SLOTS - 1)
                                       / wire.VIDEO_RATE, places=9)
        n = loop(FakeSink(clock, lambda t: None), Rig(clock), clock, max_seconds=0.5)
        self.assertEqual(n["replays"], 0)                   # no keep_playing: no check


class TimelineKeeperTests(unittest.TestCase):
    """timeline_keeper(app_utils): the timeline is played again only when it does not play; a
    failing check is noted once and switched off (never fatal)."""

    def test_it_plays_again_only_when_the_timeline_stopped(self):
        calls, notes = [], []
        playing = [True, False, False, True]

        def is_playing():
            calls.append("is_playing")
            return playing.pop(0)
        app = types.SimpleNamespace(is_playing=is_playing,
                                    play=lambda *, commit=None: calls.append(("play", commit)))
        keep = mirror.timeline_keeper(app, note=notes.append)
        self.assertEqual([keep() for _ in range(4)], [False, True, True, False])
        self.assertEqual(calls, ["is_playing", "is_playing", ("play", True), "is_playing",
                                 ("play", True), "is_playing"])
        self.assertEqual(len(notes), 1)                     # the first restart only
        self.assertIn("the timeline had stopped", notes[0])

    def test_a_failing_check_is_noted_once_and_switched_off(self):
        def broken_play(*, commit=None):
            raise RuntimeError("no timeline")
        for app, name in ((types.SimpleNamespace(), "AttributeError"),
                          (types.SimpleNamespace(is_playing=lambda: False, play=broken_play),
                           "RuntimeError")):
            notes = []
            keep = mirror.timeline_keeper(app, note=notes.append)
            self.assertEqual([keep(), keep(), keep()], [False, False, False])
            self.assertEqual(len(notes), 1, notes)
            self.assertIn("the timeline check failed (%s" % name, notes[0])


# ============================================================================ meta.json
class MetaTests(unittest.TestCase):
    SEG = {"segment": str(RUN_A), "first_frame": 0, "last_frame": 99, "sim_t_first": 0.06,
           "sim_t_last": 4.02, "frames_written": 100, "frames_repeated": 2, "frames_held": 0,
           "frames_dropped": 0}

    def test_mirror_segments_carry_the_run_counters(self):
        runs = {RUN_A: {"records": 200, "seq_gaps": 1, "seq_lost": 1, "seq_back": 0,
                        "sender": "10.146.0.2:51000"}}
        dash = dict(self.SEG, segment="-")
        segs = mirror.mirror_segments([self.SEG, dash, dict(self.SEG, segment=str(RUN_B))], runs)
        for seg in segs:
            self.assertEqual(tuple(seg), wire.MIRROR_SEGMENT_KEYS)
        self.assertEqual(segs[0], dict(self.SEG, run=RUN_A, **runs[RUN_A]))
        self.assertEqual((segs[1]["run"], segs[1]["records"], segs[1]["sender"]),
                         (None, None, None))
        self.assertEqual((segs[2]["run"], segs[2]["records"]), (RUN_B, None))   # no counters
        self.assertEqual(wire.judge_mirror(segs[0])["verdict"], "PASS")
        self.assertEqual(wire.judge_mirror(segs[2])["verdict"], "FAIL")    # missing: fails
        self.assertEqual((mirror.run_id_of("12"), mirror.run_id_of("-"), mirror.run_id_of(None),
                          mirror.run_id_of("1.5")), (12, None, None, None))

    def test_the_run_note_shows_dropped_frames_next_to_the_verdict(self):
        """wire.judge_mirror does not judge frames_dropped (the writer's queue was full), so the
        per-run note prints them next to the verdict."""
        seg = dict(self.SEG, run=RUN_A, records=2250, seq_gaps=0, seq_lost=0, seq_back=0,
                   frames_dropped=525, sender="10.146.0.2:51000")
        note = mirror._segment_note(seg, wire.judge_mirror(seg))
        self.assertEqual(note, "run %d from 10.146.0.2:51000: 2250 records, 0 lost, 0 back; 100 "
                               "frames, 2 repeated, 525 dropped: PASS" % RUN_A)

    def test_loopback_runs_and_the_tier(self):
        """With --source l0, a run whose records came from 127.x is a loopback bring-up, not
        amr_sim on the QNX VM's host (review finding: such takes passed as QNX runs); the tier
        follows the take directory, so a fake source keeps l0 or l1s."""
        segs = [dict(self.SEG, run=1, sender="127.0.0.1:40000"),
                dict(self.SEG, run=2, sender="10.146.0.2:51000"),
                dict(self.SEG, run=3, sender=None), dict(self.SEG, run=4, sender="bad")]
        self.assertEqual(mirror.loopback_runs(segs, "l0"), [1])
        for source in ("fake", "l1-physx", "l1-legacy"):
            self.assertEqual(mirror.loopback_runs(segs, source), [], source)
        take = "/x/20261205T101500Z_%s_g1_l0_loop"
        self.assertEqual(mirror.mirror_tier("fake", take % "l0"), "l0")
        self.assertEqual(mirror.mirror_tier("fake", take % "l1s" + "/"), "l1s")
        self.assertEqual(mirror.mirror_tier("l1-physx", "/tmp/out"), "l1s")
        self.assertEqual(mirror.mirror_tier("fake", "/tmp/out"), "l0")
        self.assertEqual(mirror.mirror_tier("l0", take % "f1"), "l0")

    def test_record_meta_with_what_exists(self):
        rec = types.SimpleNamespace(
            counters=lambda: dict.fromkeys(recorder.RECORDER_COUNTER_KEYS, 0),
            segments=lambda: [self.SEG])
        meta = wire.meta_skeleton("l0", mirror.PROG, [])
        mirror._record_meta(meta, {"rec": rec, "sink": None, "loop": None, "source": "l0"})
        self.assertEqual(tuple(meta["recording"]), mirror.RECORDING_KEYS)
        self.assertEqual(meta["segments"][0]["run"], RUN_A)
        self.assertIsNone(meta["segments"][0]["records"])
        self.assertEqual((meta["counters"]["sink"], meta["counters"]["runs"],
                          meta["counters"]["loopback_runs"]), (None, [], []))
        self.assertEqual(meta["counters"]["verdicts"][0]["verdict"], "FAIL")
        json.dumps(meta, allow_nan=False)                   # meta.json can hold it
        self.assertTrue(set(mirror.RECORDING_KEYS) <= set(recorder.RECORDER_COUNTER_KEYS))


# ============================================================================ main()
class FakeFrame:
    def __init__(self, fill):
        h, w = RES[1], RES[0]
        self.shape = (h, w, 3)
        self.dtype = "uint8"
        self._data = bytes([fill % 256]) * (h * w * 3)

    def tobytes(self):
        return self._data


class FakeWorld:
    """The fake stage, Kit and camera: update() poses a state, render() makes it the camera's
    image (the fill byte follows the state's sim time), get_data() returns that image."""

    def __init__(self, no_frames=False, interrupt_at_update=None, interrupt_at_render=None,
                 on_update=None, stopped_at_checks=()):
        self.no_frames = no_frames
        self.interrupt_at_update = interrupt_at_update
        self.interrupt_at_render = interrupt_at_render
        self.on_update = on_update
        self.stopped_at_checks = set(stopped_at_checks)    # is_playing() calls that say False
        self.checks = 0
        self.events = []
        self.updates = []
        self.renders = 0
        self.latest = None
        self.rendered = None

    def build(self, a, robot_mode=None):
        self.events.append(("build", robot_mode, a.env, a.robot, a.camera, tuple(a.res)))
        return types.SimpleNamespace(camera_path=wire.CAMERA_PRIM, camera=a.camera)

    def describe(self, h):
        return {"env": "warehouse", "robot": "differential_base", "robot_mode": "kinematic",
                "assets": [{"role": "env", "path": wire.ENV_ASSETS["warehouse"],
                            "license_sha256": None}], "asset_root": "/fake/assets"}

    def update(self, h, st, robot=True):
        if self.interrupt_at_update is not None and len(self.updates) + 1 == \
                self.interrupt_at_update:
            raise KeyboardInterrupt
        self.updates.append(st)
        self.latest = st
        if self.on_update is not None:
            self.on_update(len(self.updates))

    def play(self, *, commit=True):
        self.events.append(("play", commit))

    def is_playing(self):
        self.checks += 1
        return self.checks not in self.stopped_at_checks

    def render(self):
        self.renders += 1
        if self.renders == self.interrupt_at_render:
            raise KeyboardInterrupt
        self.rendered = self.latest

    @staticmethod
    def get_version():
        return ("6.2.0", "", "", "6", "2", "0", "", "")

    def make_sensor(self, camera_path, res_hw, **kw):
        self.events.append(("sensor", camera_path, tuple(res_hw)))
        world = self

        class Sensor:
            def get_data(self, annotator):
                if world.no_frames or world.renders == 0:
                    return None, {}
                t = world.rendered["t"] if world.rendered else 0.0
                return FakeFrame(1 + int(round(t * wire.VIDEO_RATE))), {}

            def detach_annotators(self, names):
                pass
        return Sensor()


def install_kit(test, world, *, items=None, with_isaac=True):
    """Fake isaacsim modules (SimulationApp records close(exit_code)), scene_isaac's functions
    and the sensor builder; with items, run_loop runs on a FakeClock (its keyword arguments are
    recorded in test.loop_kwargs) and every StateSink the mirror makes reads a ScheduledSocket
    of these (offset, datagram) items. Returns the clock."""
    names = ("isaacsim", "isaacsim.core", "isaacsim.core.experimental",
             "isaacsim.core.experimental.utils", "isaacsim.core.experimental.utils.app",
             "isaacsim.core.rendering_manager", "isaacsim.core.version")
    mods = {n: types.ModuleType(n) for n in (names if with_isaac else names[:1])}
    for n in list(mods)[1:]:
        parent, _dot, child = n.rpartition(".")
        setattr(mods[parent], child, mods[n])
    mods["isaacsim"].SimulationApp = support.FakeKitApp
    if with_isaac:
        mods["isaacsim.core.experimental.utils.app"].play = world.play
        mods["isaacsim.core.experimental.utils.app"].is_playing = world.is_playing
        mods["isaacsim.core.rendering_manager"].RenderingManager = type(
            "RenderingManager", (), {"render": staticmethod(world.render)})
        mods["isaacsim.core.version"].get_version = world.get_version
    support.FakeKitApp.instances = []
    patches = [mock.patch.dict(sys.modules, mods),
               mock.patch.object(scene_isaac, "build", world.build),
               mock.patch.object(scene_isaac, "describe", world.describe),
               mock.patch.object(scene_isaac, "update", world.update),
               mock.patch.object(recorder, "make_sensor", world.make_sensor)]
    clock = support.FakeClock(start=START)
    if items is not None:
        real_sink, real_loop = statelink.StateSink, mirror.run_loop

        def sink_factory(port=wire.PORT_STATE, log_dir=None, *, bind="0.0.0.0", keep_s=5.0):
            test.sinks.append((port, bind, log_dir, keep_s))
            sock = ScheduledSocket(clock, [(START + off, data) for off, data in items])
            return real_sink(sock=sock, log_dir=log_dir, clock=clock, keep_s=keep_s)

        def loop_on_the_fake_clock(*args, **kw):
            test.loop_kwargs.append(dict(kw))
            return real_loop(*args, clock=clock, sleep=clock.sleep, **kw)
        patches += [mock.patch.object(statelink, "StateSink", sink_factory),
                    mock.patch.object(mirror, "run_loop", loop_on_the_fake_clock)]
    for p in patches:
        p.start()
        test.addCleanup(p.stop)
    return clock


def stream(run, first_off, count, seq0=1):
    """(offset, datagram) of `count` records of `run`, 20 ms apart from first_off."""
    return [(first_off + 0.02 * i, datagram(seq0 + i, run)) for i in range(count)]


@support.needs("rgisaac.cli", "rgisaac.paths", "rgisaac.recorder", "rgisaac.scene_isaac")
class MirrorMainTests(unittest.TestCase):
    def setUp(self):
        self.saved = {s: signal.getsignal(s) for s in SIGNALS}
        self.addCleanup(self.restore_signals)
        self.tmp_ctx = support.temp_dir()
        self.tmp = self.tmp_ctx.__enter__()
        self.addCleanup(self.tmp_ctx.__exit__, None, None, None)
        self.out = os.path.join(self.tmp, "take")
        self.sinks = []
        self.loop_kwargs = []
        self.stderr = self.stdout = ""

    def restore_signals(self):
        for s, h in self.saved.items():
            signal.signal(s, h)

    def main(self, *argv):
        err, out = io.StringIO(), io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(out):
            rc = mirror.main([str(a) for a in argv])
        self.stderr, self.stdout = err.getvalue(), out.getvalue()
        return rc

    def args(self, *extra, port=None):
        port = support.free_udp_port() if port is None else port
        return (["--outdir", self.out, "--res", RES[0], RES[1], "--bind", "127.0.0.1",
                 "--state-port", port] + list(extra))

    def meta(self):
        with open(os.path.join(self.out, wire.FILE_META)) as f:
            return json.load(f)

    # ---------------------------------------------------------------- before Kit
    def test_usage_errors_exit_2_before_anything_is_written(self):
        for argv in ([], ["--outdir", self.out, "--source", "l9"],
                     ["--outdir", self.out, "--state-port", "0"],
                     ["--outdir", self.out, "--delay-ms", "-1"],
                     ["--outd", self.out]):                    # no abbreviations
            with self.subTest(argv=argv):
                self.assertEqual(self.main(*argv), wire.EXIT_USAGE, self.stderr)
                self.assertFalse(os.path.exists(self.out))
        self.assertEqual(self.main("--help"), 0)
        self.assertIn("--state-port", self.stdout)
        refused = os.path.join(support.ROOT, "results", "mirror_test_take")
        self.assertEqual(self.main("--outdir", refused), wire.EXIT_USAGE)
        self.assertFalse(os.path.exists(refused))

    def test_a_taken_outdir_exits_9(self):
        os.mkdir(self.out)
        with open(os.path.join(self.out, wire.FILE_META), "w") as f:
            f.write("{}\n")
        self.assertEqual(self.main(*self.args()), wire.EXIT_SETUP)
        self.assertEqual(sorted(os.listdir(self.out)), [wire.FILE_META])
        with open(os.path.join(self.out, wire.FILE_META)) as f:
            self.assertEqual(f.read(), "{}\n")              # never overwritten

    def test_a_busy_port_exits_9_before_kit(self):
        busy = support.bound_udp_socket()
        self.addCleanup(busy.close)
        with support.fake_isaacsim() as app_cls:
            rc = self.main(*self.args(port=busy.getsockname()[1]))
            self.assertEqual(app_cls.instances, [])         # no Kit launch
        self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
        self.assertIn("another mirror or tool holds it", self.stderr)
        meta = self.meta()
        self.assertEqual((meta["exit_code"], meta["tier"], meta["tool"]), (9, "l0", mirror.PROG))
        self.assertIsNotNone(meta["utc_end"])
        with open(os.path.join(self.out, wire.FILE_TOOL_PID)) as f:
            self.assertEqual(f.read(), "%d\n" % os.getpid())
        self.assertFalse(os.path.exists(os.path.join(self.out, wire.FILE_STATE50)))

    def test_a_body_module_that_cannot_be_imported_exits_9_before_kit(self):
        """The body's modules (amr_sim first) are imported before Kit, so run_main's assert_own
        covers them (test_contract checks which, in a fresh interpreter); one that cannot be
        imported exits 9, recorded in meta.json, without a Kit launch."""
        with support.fake_isaacsim() as app_cls:
            with mock.patch.dict(sys.modules, {"amr_sim": None}):    # import amr_sim fails
                rc = self.main(*self.args())
            self.assertEqual(app_cls.instances, [])                  # no Kit launch
        self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
        self.assertIn("cannot import the mirror's modules", self.stderr)
        self.assertEqual(self.meta()["exit_code"], wire.EXIT_SETUP)

    # ------------------------------------------------------------- the exit path
    def test_the_exit_path_without_the_isaac_modules(self):
        install_kit(self, FakeWorld(), with_isaac=False)
        rc = self.main(*self.args("--source", "l1-physx", "--cpu-threads", 4))
        self.assertEqual(rc, wire.EXIT_ERROR, self.stderr)
        (app,) = support.FakeKitApp.instances
        self.assertEqual(app.closes, [wire.EXIT_ERROR])
        self.assertEqual(app.config, wire.kit_config(wire.LIVE_RENDERER, RES, 4))
        meta = self.meta()
        self.assertEqual((meta["exit_code"], meta["tier"]), (1, "l1s"))
        self.assertEqual(meta["labels"], list(wire.labels_for("l1-physx")))
        self.assertIn("mirror: exit 1 (error)", self.stderr)

    def test_a_foreign_module_exits_9_after_kit_started(self):
        world = FakeWorld()
        install_kit(self, world, items=[])
        foreign = types.ModuleType("mock_qnx")              # loaded, but from no file of this tree
        with mock.patch.dict(sys.modules, {"mock_qnx": foreign}):
            rc = self.main(*self.args())
        self.assertEqual(rc, wire.EXIT_SETUP, self.stderr)
        self.assertIn("mock_qnx loaded from <no file>", self.stderr)
        self.assertEqual(support.FakeKitApp.instances[0].closes, [wire.EXIT_SETUP])
        self.assertEqual(world.events, [])                  # the body never ran
        self.assertEqual(self.meta()["exit_code"], wire.EXIT_SETUP)

    def test_a_loopback_bring_up_with_the_fake_source(self):
        """--source fake (G1's L0 loopback): the fake label in meta.json, tier l0, the run's
        sender recorded, and no loopback note: the label already says what the run is."""
        world = FakeWorld()
        install_kit(self, world, items=stream(RUN_A, 0.3, 25))
        rc = self.main(*self.args("--idle-exit-s", 1.0, "--source", "fake"))
        self.assertEqual(rc, 0, self.stderr)
        meta = self.meta()
        self.assertEqual((meta["tier"], meta["labels"]), ("l0", list(wire.labels_for("fake"))))
        self.assertEqual(meta["counters"]["loopback_runs"], [])
        self.assertEqual(meta["segments"][0]["sender"], "127.0.0.1:45001")
        self.assertNotIn("came from a loopback address", self.stderr)

    def test_a_whole_session_of_two_runs(self):
        world = FakeWorld()
        items = stream(RUN_A, 0.3, 25) + stream(RUN_B, 1.0, 25)
        install_kit(self, world, items=items)
        rc = self.main(*self.args("--idle-exit-s", 1.0, "--camera", "C3"))
        self.assertEqual(rc, 0, self.stderr)
        (app,) = support.FakeKitApp.instances
        self.assertEqual(app.closes, [0])
        self.assertEqual(app.config, wire.kit_config(wire.LIVE_RENDERER, RES, 16))
        self.assertEqual(world.events[:3], [("build", "kinematic", "warehouse",
                                             "differential_base", "C3", RES), ("play", True),
                                            ("sensor", wire.CAMERA_PRIM, (RES[1], RES[0]))])
        loop = self.meta()["counters"]["loop"]
        self.assertEqual(world.renders, wire.WARMUP_FRAMES + len(world.updates) + loop["pumps"])
        self.assertEqual(len(world.updates), loop["grabs"])
        # the probe before Kit, then the take's sink (with the take directory)
        self.assertEqual([(p, b, d) for p, b, d, _k in self.sinks],
                         [(self.sinks[0][0], "127.0.0.1", None),
                          (self.sinks[0][0], "127.0.0.1", self.out)])
        self.assertAlmostEqual(self.sinks[1][3], wire.MIRROR_DELAY_S + mirror.KEEP_S)
        with open(os.path.join(self.out, wire.FILE_STATE50), "rb") as f:
            self.assertEqual(f.read(), b"".join(d + b"\n" for _o, d in items))
        runs = [st["run"] for st in world.updates]
        self.assertEqual(runs, sorted(runs))                # A, then B: one switch
        self.assertEqual(set(runs), {RUN_A, RUN_B})
        meta = self.meta()
        self.assertEqual(tuple(meta), wire.META_KEYS)
        self.assertEqual((meta["exit_code"], meta["tier"], meta["tool"], meta["camera"]),
                         (0, "l0", mirror.PROG, "C3"))
        self.assertEqual(meta["labels"], list(wire.labels_for("l0")))
        self.assertEqual((meta["isaacsim_version"], meta["asset_root"], meta["res_hw"],
                          meta["renderer"], meta["physics"]),
                         ("6.2.0", "/fake/assets", [RES[1], RES[0]], wire.LIVE_RENDERER, None))
        segs = meta["segments"]
        self.assertEqual([s["segment"] for s in segs], [str(RUN_A), str(RUN_B)])
        for seg, run in zip(segs, (RUN_A, RUN_B)):
            self.assertEqual(tuple(seg), wire.MIRROR_SEGMENT_KEYS)
            self.assertEqual((seg["run"], seg["records"], seg["seq_gaps"], seg["seq_lost"],
                              seg["seq_back"], seg["sender"]),
                             (run, 25, 0, 0, 0, "127.0.0.1:45001"))
            self.assertGreater(seg["frames_written"], 10)
            self.assertEqual(seg["frames_repeated"], 0)
        verdicts = meta["counters"]["verdicts"]
        self.assertEqual([(v["segment"], v["verdict"]) for v in verdicts],
                         [(str(RUN_A), "PASS"), (str(RUN_B), "PASS")])
        c = meta["counters"]
        self.assertEqual((c["sink"]["records"], c["sink"]["runs"]), (50, 2))
        self.assertEqual(c["loop"]["end"], "idle")
        self.assertEqual([r["run"] for r in c["runs"]], [RUN_A, RUN_B])
        rec = meta["recording"]
        self.assertEqual(tuple(rec), mirror.RECORDING_KEYS)
        self.assertEqual((rec["video"], rec["video_failed"], rec["first_frame"],
                          rec["frames_written"]),
                         (None, False, [RES[1], RES[0], 3], c["loop"]["grabs"]))
        with open(os.path.join(self.out, wire.FILE_FRAMES)) as f:
            rows = list(csv.reader(f))
        self.assertEqual(rows[0], list(wire.FRAMES_COLUMNS))
        self.assertEqual([r[0] for r in rows[1:]], [str(i) for i in range(len(rows) - 1)])
        self.assertEqual({r[1] for r in rows[1:]}, {"grab"})
        self.assertEqual([r[3] for r in rows[1:]],
                         [str(RUN_A)] * segs[0]["frames_written"]
                         + [str(RUN_B)] * segs[1]["frames_written"])
        self.assertEqual([float(r[2]) for r in rows[1:]],
                         [round(st["t"], 3) for st in world.updates])
        self.assertIn("run %d from 127.0.0.1:45001: 25 records, 0 lost, 0 back" % RUN_A,
                      self.stderr)
        # the test's records come from 127.0.0.1: with --source l0 that is flagged, in meta.json
        # and in a note, as a loopback bring-up that must carry the fake label
        self.assertEqual(meta["counters"]["loopback_runs"], [RUN_A, RUN_B])
        self.assertIn("run %d came from a loopback address" % RUN_B, self.stderr)
        self.assertIn("(--source fake)", self.stderr)
        self.assertIn("0 repeated, 0 dropped: PASS", self.stderr)
        (kw,) = self.loop_kwargs
        self.assertEqual((kw["delay_s"], kw["idle_exit_s"], kw["max_seconds"]),
                         (wire.MIRROR_DELAY_S, 1.0, 0.0))
        self.assertTrue(callable(kw["keep_playing"]))
        self.assertGreater(world.checks, 0)                 # the timeline was checked ...
        self.assertEqual(c["loop"]["replays"], 0)           # ... and always played

    def test_the_delay_and_the_backstop_reach_the_loop(self):
        """--delay-ms 200 and --max-seconds 0.5 reach run_loop: the first state is shown 0.2 s
        after the first record's arrival, and the loop ends at the backstop, long before the
        --idle-exit-s would end it."""
        world = FakeWorld()
        clock = install_kit(self, world, items=stream(RUN_A, 0.1, 25))
        shown_at = []
        world.on_update = lambda _n_updates: shown_at.append(clock())
        rc = self.main(*self.args("--delay-ms", 200, "--max-seconds", 0.5, "--idle-exit-s", 100))
        self.assertEqual(rc, 0, self.stderr)
        (kw,) = self.loop_kwargs
        self.assertEqual((kw["delay_s"], kw["max_seconds"], kw["idle_exit_s"]), (0.2, 0.5, 100.0))
        self.assertGreaterEqual(shown_at[0], START + 0.1 + 0.2 - 1e-9)
        self.assertLess(shown_at[0], START + 0.1 + 0.2 + 1.0 / wire.VIDEO_RATE)
        self.assertEqual(self.meta()["counters"]["loop"]["end"], "max-seconds")
        self.assertLess(clock() - START, 0.5 + 2.0 / wire.VIDEO_RATE)

    def test_a_stopped_timeline_is_played_again(self):
        """The timeline found stopped at the loop's second check is played again
        (play(commit=True)), counted in meta.json's loop counters and noted once."""
        world = FakeWorld(stopped_at_checks=(2,))
        install_kit(self, world, items=stream(RUN_A, 0.3, 25))
        rc = self.main(*self.args("--idle-exit-s", 1.0))
        self.assertEqual(rc, 0, self.stderr)
        self.assertEqual([e for e in world.events if e[0] == "play"], [("play", True)] * 2)
        self.assertGreaterEqual(world.checks, 3)
        self.assertEqual(self.meta()["counters"]["loop"]["replays"], 1)
        self.assertEqual(self.stderr.count("the timeline had stopped"), 1)
        self.assertIn("timeline restarts 1;", self.stderr)

    def test_no_first_frame_exits_6(self):
        install_kit(self, FakeWorld(no_frames=True), items=[])
        self.assertEqual(self.main(*self.args()), wire.EXIT_FIRST_FRAME, self.stderr)
        (app,) = support.FakeKitApp.instances
        self.assertEqual(app.closes, [wire.EXIT_FIRST_FRAME])
        meta = self.meta()
        self.assertEqual((meta["exit_code"], meta["segments"]), (6, []))
        self.assertIsNone(meta["recording"]["first_frame"])
        self.assertIsNone(meta["counters"]["sink"])
        self.assertEqual(len(self.sinks), 1)                # only the probe: no take sink
        self.assertFalse(os.path.exists(os.path.join(self.out, wire.FILE_STATE50)))

    def test_a_video_that_cannot_be_opened_exits_9(self):
        install_kit(self, FakeWorld(), items=[])
        missing = os.path.join(self.tmp, "no.fifo")             # not a FIFO: never created
        self.assertEqual(self.main(*self.args("--video", missing)), wire.EXIT_SETUP,
                         self.stderr)
        self.assertEqual(support.FakeKitApp.instances[0].closes, [wire.EXIT_SETUP])
        self.assertFalse(os.path.exists(missing))
        self.assertTrue(self.meta()["recording"]["video_failed"])

    @unittest.skipUnless(hasattr(os, "mkfifo"), "needs os.mkfifo")
    def test_a_video_that_fails_ends_with_exit_1(self):
        fifo = os.path.join(self.tmp, wire.LIVE_VIDEO["fifo"])
        os.mkfifo(fifo)
        reader = os.open(fifo, os.O_RDONLY | os.O_NONBLOCK)    # "ffmpeg" is there at the open
        closed = []

        def reader_goes_away(n_updates):                    # ... and gone after 2 frames
            if n_updates == 2 and not closed:
                os.close(reader)
                closed.append(True)
        self.addCleanup(lambda: closed or os.close(reader))
        install_kit(self, FakeWorld(on_update=reader_goes_away),
                    items=stream(RUN_A, 0.3, 25))
        rc = self.main(*self.args("--video", fifo, "--idle-exit-s", 1.0))
        self.assertEqual(rc, wire.EXIT_ERROR, self.stderr)
        meta = self.meta()
        self.assertEqual((meta["exit_code"], meta["recording"]["video_failed"]), (1, True))
        self.assertEqual(meta["counters"]["sink"]["records"], 25)    # the log went on
        self.assertIn("still holds every record received", self.stderr)

    def test_a_signal_in_the_loop_exits_0(self):
        world = FakeWorld(interrupt_at_update=3)
        install_kit(self, world, items=stream(RUN_A, 0.3, 25))
        rc = self.main(*self.args())
        self.assertEqual(rc, 0, self.stderr)
        meta = self.meta()
        self.assertEqual((meta["exit_code"], meta["counters"]["loop"]["end"]), (0, "signal"))
        self.assertEqual(meta["segments"][0]["frames_written"], 2)
        self.assertEqual(support.FakeKitApp.instances[0].closes, [0])

    def test_a_signal_during_the_warm_up_exits_130(self):
        install_kit(self, FakeWorld(interrupt_at_render=5), items=[])
        rc = self.main(*self.args())
        self.assertEqual(rc, wire.EXIT_INTERRUPTED, self.stderr)
        self.assertEqual(self.meta()["exit_code"], wire.EXIT_INTERRUPTED)
        self.assertEqual(support.FakeKitApp.instances[0].closes, [wire.EXIT_INTERRUPTED])


# ========================================================================= wall clock
class FrameWriterRecorder:
    """recorder.Recorder's grab/repeat/segment/segments/counters over the real FrameWriter with
    its discard sink (no camera, no FIFO): grabs put a tiny frame."""

    class Frame:
        shape = (2, 2, 3)
        dtype = "uint8"

        def tobytes(self):
            return bytes(12)

    def __init__(self):
        self.writer = recorder.FrameWriter(None, (2, 2))

    def segment(self, label):
        self.writer.segment(label)

    def grab(self, sim_t=None):
        return self.writer.put(self.Frame(), sim_t)

    def repeat(self):
        return self.writer.put_repeat()

    def segments(self):
        return self.writer.segments()

    def counters(self):
        return self.writer.counters()


class L0LoopbackTests(unittest.TestCase):
    """The bring-up's L0 loopback without Kit: amr_sim --actuation gate (a process) with
    RG_STATE_UDP against fake_gate, its records into a StateSink, run_loop with no-op render and
    update and the real FrameWriter's accounting; the mirrored run must pass wire.judge_mirror."""

    @support.wallclock_test
    @support.needs("fake_gate", "rgisaac.recorder")
    def test_the_l0_loopback_in_miniature(self):
        fake_gate = support.load_entry("fake_gate")
        with support.temp_dir() as take:
            sock = support.bound_udp_socket()
            sink = statelink.StateSink(sock=sock, log_dir=take,
                                       keep_s=wire.MIRROR_DELAY_S + mirror.KEEP_S)
            self.addCleanup(sink.close)
            plant, decisions = support.free_udp_port(), support.free_udp_port()
            fg = fake_gate.FakeGate(listen=("127.0.0.1", 0), plant=("127.0.0.1", plant),
                                    decisions_to=("127.0.0.1", decisions), log=lambda m: None)
            env = dict(os.environ)
            env[wire.ENV_STATE_UDP] = "127.0.0.1:%d" % sock.getsockname()[1]
            rec = FrameWriterRecorder()
            updates = []
            with fg:
                proc = subprocess.Popen(
                    [support.PYTHON, os.path.join(support.ROOT, "sim", "amr_sim.py"),
                     "--actuation", "gate", "--qnx-ip", "127.0.0.1", "--realtime", "--motion",
                     "legacy", "--seed", "1", "--duration", "3", "--scenario", "none",
                     "--proposal-port", str(fg.proposal_port), "--decision-port",
                     str(decisions), "--motor-port", str(plant), "--json"],
                    cwd=support.ROOT, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
                try:
                    deadline = time.monotonic() + 60.0
                    while not sink.drain() and time.monotonic() < deadline:
                        time.sleep(0.002)               # the first record: the stream is on
                    n = mirror.run_loop(sink, rec, lambda: None, updates.append,
                                        delay_s=wire.MIRROR_DELAY_S, idle_exit_s=1.0,
                                        max_seconds=60.0)
                    out, err = proc.communicate(timeout=60)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()
            self.assertEqual(proc.returncode, 0, err[-2000:])
            s = json.loads(out)[0]
            self.assertEqual(s["state_tap"]["errors"], 0)
            self.assertEqual(n["end"], "idle")
            (seg,) = mirror.mirror_segments(rec.segments(), sink.run_counters())
            self.assertEqual((seg["records"], seg["seq_lost"]), (s["state_tap"]["sent"], 0))
            judged = wire.judge_mirror(seg)
            self.assertEqual(judged["verdict"], "PASS", (judged, n))
            self.assertGreater(seg["sim_t_last"] - seg["sim_t_first"], 2.5)
            ts = [st["t"] for st in updates]
            self.assertTrue(all(b >= a for a, b in zip(ts, ts[1:])))


if __name__ == "__main__":
    unittest.main()
