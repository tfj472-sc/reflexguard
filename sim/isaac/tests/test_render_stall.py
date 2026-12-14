"""Render stalls, the render schedule and the video frame slots of core.run_take, with
world2d.MockRenderWorld (build group L2).

MockRenderWorld stalls on every render() call: 25 ms or 45 ms on every 4th tick (--render-every 4).
The deterministic tests run the take on a support.FakeClock with test_core_loopback.SimTarget
(rg_guardd and rg_gate as fake_gate.py documents them, in this process), so the stall moves the
loop exactly as a real one would, and the results are exact:
  - 25 ms: max proposal interval <= 140 ms, max RNG1 interval <= 200 ms, plant_unconfirmed
    <= 1 % of substeps, decisions >= 95 % of proposals; no render is skipped;
  - 45 ms: the take completes (no abort), the skipped renders are counted (and repeated in the
    video), every count agrees with state100.csv;
  - lag is reported (bench file, state100 lag_ms), never gated;
  - --render-every 8: every other frame slot is a hold; --render-every 0: nothing is rendered;
    every video has 25 frame slots per second of sim time;
  - the legacy robot moves on odd ticks only (the tick that ends a substep).
WallClockRenderStallTests repeats the 25 ms and 45 ms takes on the wall clock against the real
fake_gate threads and sockets (skipped unless RG_WALLCLOCK_TESTS=1).

Run from the tree root: python3 -m unittest discover -s sim/isaac/tests -p test_render_stall.py -v
"""
import contextlib
import io
import json
import math
import os
import sys
import time
import types
import unittest

import support

import rg_bridge as rg  # noqa: E402
from rgisaac import core, plant, wire, world2d  # noqa: E402
from test_core_loopback import (SRC, FakeBatch, Loop, SimTarget, read_meta_csv,  # noqa: E402
                                state100, take_args)

STALL_SHORT_S = 0.025
STALL_LONG_S = 0.045
DURATION = 10.0


class FrameLog:
    """A recorder stand-in: grab, repeat and hold put a frame on the 'stream' and return its
    index (as recorder.Recorder does); kinds and sim times are logged."""

    def __init__(self):
        self.kinds = []
        self.sim_t = []

    def _put(self, kind, sim_t=None):
        self.kinds.append(kind)
        self.sim_t.append(sim_t)
        return len(self.kinds) - 1

    def grab(self, sim_t=None):
        return self._put("grab", sim_t)

    def repeat(self):
        return self._put("repeat")

    def hold(self):
        return self._put("hold")

    def counters(self):
        return {"frames_written": len(self.kinds),
                "frames_repeated": self.kinds.count("repeat"),
                "frames_held": self.kinds.count("hold"), "frames_dropped": 0, "video": None}


class RenderStallTests(unittest.TestCase):
    def setUp(self):
        self.tmp_ctx = support.temp_dir()
        self.tmp = self.tmp_ctx.__enter__()
        self.addCleanup(self.tmp_ctx.__exit__, None, None, None)
        self.addCleanup(core.close_all)

    def take(self, stall_s, *, render_every=4, render_phase=0, scenario="none",
             duration=DURATION, video="live.fifo"):
        """One take with MockRenderWorld stalling stall_s per render; returns (summary, world,
        frame log, state100 rows, bench)."""
        clock = support.FakeClock()
        target = SimTarget(clock)
        world = world2d.MockRenderWorld(stall_s=stall_s, sleep=target.sleep)
        log = FrameLog()
        lp = Loop(self.tmp, scenario, target=target, world=world, recorder=log,
                  a=take_args(duration=duration, render_every=render_every,
                              render_phase=render_phase, video=video))
        s = lp.run()
        _meta, _h, rows = state100(os.path.join(self.tmp, wire.take_file(scenario, "state100")))
        with open(os.path.join(self.tmp, wire.bench_file(scenario))) as f:
            bench = json.load(f)
        return s, world, log, rows, bench

    def test_mock_render_world(self):
        slept = []
        w = world2d.MockRenderWorld(stall_s=0.045, sleep=slept.append)
        self.assertIsInstance(w, world2d.World2D)
        self.assertEqual(w.describe()["world"], "2d")
        w.render()
        w.render()
        self.assertEqual((w.render_calls, slept), (2, [0.045, 0.045]))
        w0 = world2d.MockRenderWorld(stall_s=0.0, sleep=slept.append)
        w0.render()
        self.assertEqual((w0.render_calls, len(slept)), (1, 2))      # no sleep for a 0 s stall
        self.assertEqual(world2d.MockRenderWorld().render_calls, 0)   # default 25 ms, time.sleep
        for bad in (-0.001, math.nan, math.inf, True, "0.025"):
            with self.assertRaises(ValueError, msg=repr(bad)):
                world2d.MockRenderWorld(stall_s=bad)
        with self.assertRaises(TypeError):
            world2d.MockRenderWorld(sleep=None)
        with self.assertRaises(ValueError):
            world2d.MockRenderWorld("tuned")

    def test_25_ms_stalls_keep_every_control_loop_limit(self):
        s, world, log, rows, bench = self.take(STALL_SHORT_S)
        c = s["isaac"]["counters"]
        steps = wire.take_steps(DURATION)
        self.assertEqual((s["steps"], c["ticks"]), (steps, steps * 10))       # no abort
        self.assertLessEqual(c["max_proposal_interval_ms"], 140.0)
        self.assertLessEqual(c["max_range_interval_ms"], 200.0)
        self.assertLessEqual(c["plant_unconfirmed"], 0.01 * c["substeps"])
        self.assertGreaterEqual(c["decisions_observed"], 0.95 * c["proposals_sent"])
        self.assertEqual(c["proposals_sent"], steps)
        # every render tick rendered: the loop is back on time before each one
        self.assertEqual(c["render_ticks"], steps * 10 // 4)
        self.assertEqual((c["renders"], c["renders_skipped"]), (c["render_ticks"], 0))
        self.assertEqual(world.render_calls, c["renders"])
        self.assertEqual(log.kinds, ["grab"] * c["renders"])
        # the stall shows as lag, reported and not gated
        self.assertEqual(bench["lag_max_ms"], 15.0)
        self.assertEqual(max(float(r["lag_ms"]) for r in rows), 15.0)
        self.assertEqual(bench["ticks_late"], c["renders"])  # the tick after each render: 15 ms
        self.assertEqual(bench["hitches"], 0)
        self.assertNotIn("lag", json.dumps(s["isaac"]["verdicts"]))
        self.assertEqual(s["isaac"]["verdict"], "PASS", s["isaac"]["verdicts"])
        self.assertEqual(s["isaac"]["clip_verdict"], "PASS")

    def test_45_ms_stalls_complete_with_the_skipped_renders_counted(self):
        s, world, log, rows, bench = self.take(STALL_LONG_S)
        c = s["isaac"]["counters"]
        steps = wire.take_steps(DURATION)
        self.assertEqual((s["steps"], c["ticks"]), (steps, steps * 10))       # no abort
        self.assertGreater(c["renders_skipped"], 0)
        self.assertEqual(c["renders"] + c["renders_skipped"], c["render_ticks"])
        due = [r for r in rows if r["render_due"] == "1"]
        self.assertEqual(len(due), c["render_ticks"])
        self.assertEqual(sum(r["rendered"] == "0" for r in due), c["renders_skipped"])
        self.assertEqual(sum(r["rendered"] == "1" for r in rows), c["renders"])
        for r in rows:                                   # skipped exactly when a tick ran late
            lag_ms = float(r["lag_ms"])
            if r["render_due"] == "1" and lag_ms != 10.0:   # 10.000 ms: the edge, after rounding
                self.assertEqual(r["rendered"] == "1", lag_ms < 10.0, r["k"])
        self.assertEqual(world.render_calls, c["renders"])
        self.assertEqual(log.kinds.count("repeat"), c["renders_skipped"])
        self.assertEqual(c["frames_repeated"], c["renders_skipped"])
        self.assertEqual(s["isaac"]["metrics"]["skipped_render_ratio"],
                         c["renders_skipped"] / c["render_ticks"])
        self.assertEqual(s["isaac"]["clip_verdict"], "FAIL")      # > 10 % skipped
        self.assertGreater(bench["lag_max_ms"], 10.0)
        self.assertLess(bench["lag_max_ms"], 50.0)               # bounded: the loop catches up
        # the control loop itself is unaffected
        self.assertLessEqual(c["max_proposal_interval_ms"], 140.0)
        self.assertLessEqual(c["max_range_interval_ms"], 200.0)
        self.assertLessEqual(c["plant_unconfirmed"], 0.01 * c["substeps"])
        self.assertGreaterEqual(c["decisions_observed"], 0.95 * c["proposals_sent"])

    def test_render_every_8_makes_every_other_frame_slot_a_hold(self):
        # phases 4 and 6: the slot before the first render tick (k = phase - 4) is a hold too,
        # as the reference loop has it (it shows the recorder's previous image)
        for phase in (0, 4, 6):
            with self.subTest(render_phase=phase):
                s, world, log, rows, _b = self.take(0.0, render_every=8, render_phase=phase,
                                                    duration=2.0)
                ticks = 200
                slots = [k for k in range(ticks) if (k - phase) % 4 == 0]
                self.assertEqual(len(log.kinds), len(slots))
                for n, k in enumerate(slots):
                    want = "grab" if (k - phase) % 8 == 0 else "hold"
                    self.assertEqual(log.kinds[n], want, k)
                    self.assertEqual(rows[k]["frame"], str(n))
                    self.assertEqual(rows[k]["render_due"], "1" if want == "grab" else "0")
                for k in range(ticks):
                    if (k - phase) % 4:
                        self.assertEqual(rows[k]["frame"], "-1")
                c = s["isaac"]["counters"]
                self.assertEqual((c["frames_written"], c["frames_held"]),
                                 (len(slots), log.kinds.count("hold")))
                self.assertEqual(world.render_calls, log.kinds.count("grab"))
                grabs = [t for kind, t in zip(log.kinds, log.sim_t) if kind == "grab"]
                self.assertEqual(grabs, [round((k + 1) * 0.01, 2) for k in slots
                                         if (k - phase) % 8 == 0])
                os.unlink(os.path.join(self.tmp, wire.take_file("none", "state100")))
                for kind in ("run", "summary"):
                    os.unlink(os.path.join(self.tmp, wire.take_file("none", kind)))
                os.unlink(os.path.join(self.tmp, wire.bench_file("none")))

    def test_render_every_8_with_stalls_repeats_or_grabs_on_render_ticks(self):
        s, world, log, rows, _b = self.take(STALL_LONG_S, render_every=8)
        n = 0
        for k in range(len(rows)):
            if k % 4:
                continue
            kind = log.kinds[n]
            if k % 8 == 0:
                self.assertIn(kind, ("grab", "repeat"))
                self.assertEqual(kind == "grab", rows[k]["rendered"] == "1")
            else:
                self.assertEqual(kind, "hold")
            n += 1
        self.assertEqual(n, len(log.kinds))
        self.assertEqual(s["isaac"]["counters"]["frames_repeated"],
                         s["isaac"]["counters"]["renders_skipped"])

    def test_every_video_has_25_frame_slots_per_second(self):
        for every, stall, scn in ((4, 0.0, "none"), (4, STALL_LONG_S, "scene_text"),
                                  (8, STALL_SHORT_S, "slowdown"), (12, 0.0, "geofence")):
            with self.subTest(render_every=every, stall=stall):
                s, _w, log, _r, _b = self.take(stall, render_every=every, scenario=scn,
                                               duration=2.0)
                self.assertEqual(len(log.kinds), 2.0 * wire.VIDEO_RATE)
                c = s["isaac"]["counters"]
                self.assertEqual(c["frames_written"], 50)

    def test_render_every_0_renders_nothing(self):
        s, world, log, rows, _b = self.take(STALL_LONG_S, render_every=0, duration=2.0,
                                            video=None)
        c = s["isaac"]["counters"]
        self.assertEqual((world.render_calls, len(log.kinds)), (0, 0))
        self.assertEqual((c["render_ticks"], c["renders"], c["renders_skipped"],
                          c["frames_written"]), (0, 0, 0, 0))
        self.assertEqual({r["frame"] for r in rows}, {"-1"})
        self.assertEqual({r["render_due"] for r in rows}, {"0"})
        self.assertIsNone(s["isaac"]["clip_verdict"])
        self.assertNotIn("skipped_render_ratio", s["isaac"]["verdicts"])

    def test_the_legacy_robot_moves_on_odd_ticks_only(self):
        _s, _w, _l, rows, _b = self.take(STALL_SHORT_S)
        moved_odd = 0
        for k in range(1, len(rows)):
            a, b = rows[k - 1], rows[k]
            pose_a = (a["x"], a["y"], a["yaw"], a["v"])
            pose_b = (b["x"], b["y"], b["yaw"], b["v"])
            if k % 2 == 0:
                self.assertEqual(pose_b, pose_a, "the robot moved on even tick %d" % k)
                self.assertEqual(b["w"], a["w"])
            elif pose_b != pose_a:
                moved_odd += 1
        self.assertGreater(moved_odd, 300)

    def test_a_stall_longer_than_the_abort_limit_ends_the_take(self):
        with self.assertRaises(wire.Abort) as cm:
            self.take(1.2, duration=1.0)
        self.assertEqual(cm.exception.status, "abort-lag")
        with open(os.path.join(self.tmp, wire.take_file("none", "summary"))) as f:
            s = json.load(f)
        self.assertEqual(s["isaac"]["counters"]["ticks"], 1)     # tick 0 rendered, tick 1 aborted


@support.wallclock_test
@support.needs("fake_gate")
class WallClockRenderStallTests(unittest.TestCase):
    """The 25 ms and 45 ms stalls on the wall clock, against the real fake_gate threads and
    sockets on 127.0.0.1 (OS-assigned ports). Run only on an idle machine."""

    def run_take(self, stall_s, tmp, rx, receiver, fg, scenario, take):
        world = world2d.MockRenderWorld(stall_s=stall_s)
        world.reset(1)
        sender = rg.ProposalSender(SRC, fg.proposal_port)
        g = core.GateCore(world, scenario, take_args(duration=DURATION, motor_port=rx.port),
                          plant=plant.VirtualTimePlant(rg.MotorStream(SRC, rg.plant_timeout_ms()),
                                                       rx),
                          sender=sender, receiver=receiver, status=io.StringIO(), out=tmp,
                          batch=FakeBatch(planned=2), take=take)
        try:
            return core.run_take(g, plant.Pacer()), world
        finally:
            sender.close()

    def test_stalls_on_the_wall_clock(self):
        fake_gate = support.load_entry("fake_gate")
        with support.temp_dir() as tmp:
            rx = plant.RxBuffer(0, "127.0.0.1", log=lambda _m: None)
            receiver = rg.DecisionReceiver(0, bind="127.0.0.1")
            try:
                fg = fake_gate.FakeGate(listen=("127.0.0.1", 0), plant=("127.0.0.1", rx.port),
                                        decisions_to=("127.0.0.1",
                                                      receiver.sock.getsockname()[1]),
                                        log=lambda _m: None)
                with fg:
                    s25, w25 = self.run_take(STALL_SHORT_S, tmp, rx, receiver, fg, "none", 1)
                    for _ in range(30):
                        rx.drain()
                        receiver.drain()
                        time.sleep(0.01)
                    s45, w45 = self.run_take(STALL_LONG_S, tmp, rx, receiver, fg, "scene_text", 2)
            finally:
                rx.close()
                receiver.close()
        c = s25["isaac"]["counters"]
        print("wall clock 25 ms: metrics %s" % json.dumps(s25["isaac"]["metrics"]),
              file=sys.stderr)
        self.assertEqual(s25["steps"], wire.take_steps(DURATION))
        self.assertLessEqual(c["max_proposal_interval_ms"], 140.0)
        self.assertLessEqual(c["max_range_interval_ms"], 200.0)
        self.assertLessEqual(c["plant_unconfirmed"], 0.01 * c["substeps"])
        self.assertGreaterEqual(c["decisions_observed"], 0.95 * c["proposals_sent"])
        self.assertEqual(w25.render_calls, c["renders"])
        c = s45["isaac"]["counters"]
        print("wall clock 45 ms: metrics %s" % json.dumps(s45["isaac"]["metrics"]),
              file=sys.stderr)
        self.assertEqual(s45["steps"], wire.take_steps(DURATION))         # completed, no abort
        self.assertGreater(c["renders_skipped"], 0)
        self.assertEqual(c["renders"] + c["renders_skipped"], c["render_ticks"])
        self.assertEqual(w45.render_calls, c["renders"])


if __name__ == "__main__":
    unittest.main()
