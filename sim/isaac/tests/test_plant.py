"""Tests of rgisaac.plant (build group L1): the Pacer's absolute 10 ms grid, RxBuffer's arrival
stamps, and VirtualTimePlant, the unchanged rg_bridge.MotorStream evaluated at virtual deadlines.

The central check: for six streams (steady PASS, LATCHED, a gap over 25 ms, valid_for expiry, an
epoch switch, and a 40 ms drain delay) the virtual-time plant returns exactly the PlantCmd
sequence, and leaves exactly the MotorStream counters, of a reference evaluation: an ideal plant
that ingests every datagram at its arrival stamp and samples MotorStream exactly at each 20 ms
deadline. That holds however late the loop drains, because the plant never reads the clock. The
same check runs on streams stamped at or near the deadlines (0.05 ms either side, a drifting gate
clock that sweeps across them, exact ties and 1 us offsets), so the rule "ingested at or before
due" is pinned at the deadline itself.

Everything runs on support.FakeClock and fake receive queues, except RxBufferSocketTests
(loopback sockets on OS-assigned ports) and WallClockTests (RG_WALLCLOCK_TESTS=1). Kernel stamps
on a real Linux socket: tests/test_kernel_ts_linux.py; here a fake socket stands in for them.

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_plant.py -v
"""
import collections
import contextlib
import errno
import inspect
import io
import math
import random
import socket
import struct
import sys
import threading
import time
import unittest
from unittest import mock

import support  # noqa: F401  (sys.path)

import rg_bridge as rg  # noqa: E402
from rgisaac import plant, wire  # noqa: E402

SRC = wire.DEFAULT_QNX_IP       # the only accepted RGM1 source of these streams
T0 = 512.0                      # FakeClock start = the take's t0 (the first wait(0))
PHASE = 0.0031                  # the gate's sends lie 3.1 ms after each 10 ms grid point
PERIOD = 0.010                  # rg_gate sends one RGM1 per 10 ms


# ------------------------------------------------------------------------------- streams
def frame(kind, seq, epoch=7, valid_for_us=25000, vx=0.5, wz=0.25):
    """An RGM1 frame as rg_gate sends it: "pass" (LIVE PASS), "zero" (LIVE ZERO_CMD: re-armed,
    nothing moving held) or "latched" (LATCHED LEASE)."""
    if kind == "pass":
        return rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_PASS,
                             latch_reason=rg.LATCH_NONE, fresh=2, boot_epoch=epoch, pub_seq=seq,
                             gate_tick=seq, vx=vx, wz=wz, valid_for_us=valid_for_us)
    if kind == "zero":
        return rg.MotorFrame(state=rg.GATE_LIVE, out_reason=rg.OUT_ZERO_CMD,
                             latch_reason=rg.LATCH_NONE, fresh=2, boot_epoch=epoch, pub_seq=seq,
                             gate_tick=seq)
    if kind == "latched":
        return rg.MotorFrame(state=rg.GATE_LATCHED, out_reason=rg.OUT_LATCHED,
                             latch_reason=rg.LATCH_LEASE, boot_epoch=epoch, pub_seq=seq,
                             gate_tick=seq)
    raise ValueError(kind)


def items_of(spec, src=SRC):
    """[(t_rel, MotorFrame)] -> RxItems with kernel stamps T0 + t_rel, in arrival order."""
    return [plant.RxItem(rg.pack_motor(m), src, T0 + t, plant.STAMP_KERNEL) for t, m in spec]


def steady_spec(n=100):
    return [(PHASE + i * PERIOD, frame("pass", i + 1)) for i in range(n)]


def latched_spec():
    """PASS, then the gate latches (LEASE) for 250 ms, re-arms (LIVE ZERO_CMD), PASS again."""
    spec = []
    for i in range(100):
        kind = "pass" if i < 30 or i >= 62 else ("latched" if i < 55 else "zero")
        spec.append((PHASE + i * PERIOD, frame(kind, i + 1)))
    return spec


def gap_spec():
    """Steady PASS with two losses: 30..32 (a 40 ms gap) and 60..66 (an 80 ms gap: the plant
    times out). pub_seq keeps counting, as rg_gate's does when the network drops datagrams."""
    lost = set(range(30, 33)) | set(range(60, 67))
    return [(PHASE + i * PERIOD, frame("pass", i + 1)) for i in range(100) if i not in lost]


def valid_for_spec():
    """Steady PASS where every 4th datagram (i % 4 == 1) is valid for only 5 ms: at the substeps
    where it is the newest (6.9 ms old) the plant zeroes with VALID_EXPIRED."""
    return [(PHASE + i * PERIOD, frame("pass", i + 1, valid_for_us=5000 if i % 4 == 1 else 25000))
            for i in range(100)]


def epoch_spec():
    """boot_epoch 7, a gate restart into epoch 8 (pub_seq from 1), 1.2 s of silence, then a
    target reboot into the smaller epoch 3 (adopted only after more than 1 s of silence). Each
    new epoch starts with an odd i, so its first datagram is the newest at a substep."""
    spec = [(PHASE + i * PERIOD, frame("pass", i + 1, epoch=7)) for i in range(41)]
    spec += [(PHASE + i * PERIOD, frame("pass", i - 40, epoch=8)) for i in range(41, 60)]
    spec += [(PHASE + i * PERIOD, frame("pass", i - 180, epoch=3)) for i in range(181, 240)]
    return spec


# Streams whose stamps lie at or near the 20 ms deadlines (rg_gate's phase against the plant's
# grid is arbitrary and drifts): the wait rule "ingest at or before due" is checked to the us.
def phase_spec(phase, n=100):
    """Steady PASS sent `phase` s after each 10 ms grid point: just after the deadlines for a
    small phase, just before them for one just under 10 ms."""
    return [(phase + i * PERIOD, frame("pass", i + 1)) for i in range(n)]


def drift_spec(n=395, period=0.01013):
    """Steady PASS from a gate whose clock runs 1.3 % slow against the plant's: its sends drift
    0.26 ms per 20 ms deadline, so over 4 s their stamps sweep across the deadlines (just
    before, just after and far from them). The first one is stamped exactly at the first due."""
    return [(i * period, frame("pass", i + 1)) for i in range(n)]


# offsets of the even datagrams of edge_spec from their deadline: an exact tie, 1 us and 50 us
# either side, and None for seeded jitter of up to 0.3 ms either side
EDGE_OFFSETS = (0.0, 1e-6, -1e-6, 5e-5, -5e-5, None)


def edge_spec(n=100, seed=11):
    """Steady PASS with every even datagram 2j stamped at deadline j plus an offset from
    EDGE_OFFSETS in turn (an exact tie: the same float as Pacer.due(2j), which the plant ingests
    at that deadline, "at or before due"), and every odd one with seeded jitter of up to 0.3 ms
    either side of the tick between two deadlines."""
    rnd = random.Random(seed)
    spec = []
    for i in range(n):
        off = EDGE_OFFSETS[(i // 2) % len(EDGE_OFFSETS)] if i % 2 == 0 else None
        if off is None:
            off = rnd.uniform(-3e-4, 3e-4)
        # i * wire.TICK_S + 0.0 is i * wire.TICK_S: T0 + it is exactly Pacer.due(i) for a tie
        spec.append((i * wire.TICK_S + off, frame("pass", i + 1)))
    return spec


# ------------------------------------------------------------------------------- harness
class ScheduledRx:
    """The receive queue of a scheduled stream, as RxBuffer delivers it with kernel stamps:
    drain() returns, in arrival order, every item whose arrival (rx) is at or before the clock."""

    def __init__(self, items, clock):
        self.items = list(items)
        self.clock = clock
        self.i = 0

    def drain(self):
        now = self.clock()
        out = []
        while self.i < len(self.items) and self.items[self.i].rx <= now:
            out.append(self.items[self.i])
            self.i += 1
        return out


class ListRx:
    """drain() returns the next prepared batch of RxItems, then [] (any rx source fits)."""

    def __init__(self, *batches):
        self.batches = collections.deque(batches)
        self.drains = 0

    def drain(self):
        self.drains += 1
        return list(self.batches.popleft()) if self.batches else []


class RecordingStream:
    """A MotorStream stand-in that records the calls VirtualTimePlant makes."""

    def __init__(self):
        self.calls = []

    def ingest(self, data, src, rx):
        self.calls.append(("ingest", data, src, rx))
        return "new"

    def substep(self, now=None):
        self.calls.append(("substep", now))
        return ("cmd", now)


def on_time(k):
    return 0.001


def delay40(k):
    """Ticks 7, 32, 57, 82 overrun by 40 ms: the next tick, a substep tick, starts and drains
    40 ms after its deadline, and the loop catches up over the next four ticks."""
    return 0.050 if k % 25 == 7 else 0.001


def burst(k):
    """One 140 ms stall: the loop runs late for about 15 ticks and catches up."""
    return 0.140 if k == 41 else 0.001


def jitter_of(seed):
    """0 to 18 ms of work per tick (9 ms on average): the loop is often a little late."""
    rnd = random.Random(seed)
    return lambda k: rnd.uniform(0.0, 0.018)


# (name, a factory of the work pattern): every run gets a fresh pattern, also the seeded one
LOOPS = (("on time", lambda: on_time), ("40 ms drain delay", lambda: delay40),
         ("140 ms burst", lambda: burst), ("jitter", lambda: jitter_of(5)))

Run = collections.namedtuple("Run", "cmds dues clocks pending plant pacer")


def run_virtual(items, ticks, work):
    """The plant's part of core.run_take on a FakeClock: Pacer.wait, pull every tick (GateCore.pre),
    substep at the even ticks with the tick's deadline; then `work(k)` s pass (physics, render).
    clocks: the FakeClock at each substep (every item stamped at or before it had been pulled)."""
    clock = support.FakeClock(start=T0)
    vp = plant.VirtualTimePlant(rg.MotorStream(SRC), ScheduledRx(items, clock))
    pacer = plant.Pacer(clock=clock, sleep=clock.sleep)
    cmds, dues, clocks, pending = [], [], [], []
    for k in range(ticks):
        pacer.wait(k)
        vp.pull()
        if k % wire.SUBSTEP_TICKS == 0:
            due = pacer.due(k)
            dues.append(due)
            clocks.append(clock())
            cmds.append(vp.substep(due))
            pending.append(vp.counters()["pending"])
        clock.advance(work(k))
    return Run(cmds, dues, clocks, pending, vp, pacer)


def near_holds(run, items, within=0.001):
    """How many times an item stamped less than `within` s after a deadline had already been
    pulled when that deadline's substep ran (so the wait rule had to hold it back)."""
    return sum(1 for due, now in zip(run.dues, run.clocks) for it in items
               if due < it.rx <= min(now, due + within))


def reference(items, dues, src=SRC):
    """The ideal plant: one event list in time order, every datagram ingested at its arrival
    stamp (at a tie, before the deadline: "stamped at or before due"), MotorStream sampled at
    each deadline; nothing after the last deadline. Returns (PlantCmds, MotorStream counters)."""
    s = rg.MotorStream(src)
    events = sorted([(it.rx, 0, n) for n, it in enumerate(items)]
                    + [(d, 1, n) for n, d in enumerate(dues)])
    cmds = []
    for t, kind, n in events:
        if kind == 0:
            it = items[n]
            s.ingest(it.data, it.src, it.rx)
        else:
            cmds.append(s.substep(now=t))
            if len(cmds) == len(dues):
                break
    return cmds, s.counters()


def naive(items, ticks, work):
    """A plant that reads "now": everything drained so far is ingested and MotorStream is sampled
    at the moment the late loop gets there (what the virtual deadlines avoid)."""
    clock = support.FakeClock(start=T0)
    rx = ScheduledRx(items, clock)
    s = rg.MotorStream(SRC)
    pacer = plant.Pacer(clock=clock, sleep=clock.sleep)
    cmds = []
    for k in range(ticks):
        pacer.wait(k)
        for it in rx.drain():
            s.ingest(it.data, it.src, it.rx)
        if k % wire.SUBSTEP_TICKS == 0:
            cmds.append(s.substep(now=clock()))
        clock.advance(work(k))
    return cmds


# =============================================================================== kernel stamps
class KernelStampSupportTests(unittest.TestCase):
    def test_linux_only(self):
        for platform, want in (("linux", True), ("linux2", True), ("darwin", False),
                               ("win32", False), ("freebsd14", False)):
            with mock.patch.object(sys, "platform", platform):
                self.assertIs(plant.kernel_stamps_supported(), want, platform)
        self.assertEqual(plant.kernel_stamps_supported(), sys.platform.startswith("linux"))

    def test_the_option_number(self):
        self.assertEqual(plant._so_timestampns(),
                         getattr(socket, "SO_TIMESTAMPNS", wire.SO_TIMESTAMPNS_LINUX))


# =============================================================================== Pacer
class PacerTests(unittest.TestCase):
    def setUp(self):
        self.clock = support.FakeClock(start=100.0)
        self.pacer = plant.Pacer(clock=self.clock, sleep=self.clock.sleep)

    def test_on_time_ticks_follow_the_absolute_grid(self):
        p, c = self.pacer, self.clock
        self.assertEqual(p.wait(0), 0.0)
        self.assertEqual(p.due(0), 100.0)
        for k in range(1, 6):
            c.advance(0.003)                                # the tick's work
            n = len(c.sleeps)
            lag = p.wait(k)
            self.assertGreaterEqual(lag, 0.0)
            self.assertAlmostEqual(lag, 0.0, places=12)     # slept to the deadline
            self.assertAlmostEqual(c.sleeps[n], 0.007, places=12)
            self.assertGreaterEqual(c(), p.due(k))
            self.assertEqual(p.due(k), 100.0 + k * wire.TICK_S)
        self.assertAlmostEqual(sum(c.sleeps), 5 * 0.007, places=12)
        self.assertEqual(p.stats(), {"ticks": 6, "lag_p50_ms": 0.0, "lag_p99_ms": 0.0,
                                     "lag_max_ms": 0.0, "ticks_late": 0, "hitches": 0})

    def test_the_grid_starts_at_the_first_wait_not_at_construction(self):
        # the runner builds the Pacer, then sets the take up: that time must not count as lag
        p, c = self.pacer, self.clock
        c.advance(0.5)
        self.assertEqual(p.wait(0), 0.0)
        self.assertEqual(p.due(0), 100.5)
        c.advance(0.003)
        self.assertAlmostEqual(p.wait(1), 0.0, places=12)  # slept to 100.51, not late by 0.5 s
        self.assertEqual(p.due(1), 100.5 + wire.TICK_S)
        self.assertAlmostEqual(c(), 100.51, places=12)
        self.assertEqual(p.stats()["lag_max_ms"], 0.0)

    def test_an_early_wake_never_starts_a_tick_early(self):
        c = self.clock
        woke = []

        def short_sleep(dt):                # wakes after a third of the time asked for
            woke.append(dt)
            c.advance(dt / 3 if dt > 1e-6 else dt)
        p = plant.Pacer(clock=c, sleep=short_sleep)
        p.wait(0)
        lag = p.wait(1)
        self.assertGreater(len(woke), 3)
        self.assertGreaterEqual(c(), p.due(1))
        self.assertGreaterEqual(lag, 0.0)
        self.assertLess(lag, 1e-6)

    def test_a_late_tick_runs_at_once_and_the_loop_catches_up(self):
        p, c = self.pacer, self.clock
        work = {3: 0.035, 10: 0.300}        # tick 3 overruns by 25 ms; tick 10 by 290 ms
        n_ticks = 50
        # the model: tick k starts at max(due(k), the end of tick k - 1); a tick's work is 1 ms
        model, end = [], 100.0
        for k in range(n_ticks):
            due = 100.0 + k * wire.TICK_S
            start = max(due, end)
            model.append(start - due)
            end = start + work.get(k, 0.001)
        lags, sleeps = [], []
        for k in range(n_ticks):
            n = len(c.sleeps)
            lags.append(p.wait(k))
            sleeps.append(len(c.sleeps) - n)
            self.assertAlmostEqual(p.due(k), 100.0 + k * wire.TICK_S, places=12)   # never moved
            c.advance(work.get(k, 0.001))
        for k, (lag, want) in enumerate(zip(lags, model)):
            self.assertAlmostEqual(lag, want, places=9, msg="tick %d" % k)
            if want > 0 or k == 0:
                self.assertEqual(sleeps[k], 0, "tick %d: a late tick runs at once" % k)
            else:
                self.assertGreaterEqual(sleeps[k], 1, "tick %d: an early tick sleeps" % k)
        for k, want in ((4, 0.025), (5, 0.016), (6, 0.007), (7, 0.0), (11, 0.290), (12, 0.281)):
            self.assertAlmostEqual(lags[k], want, places=9, msg="tick %d" % k)
        self.assertAlmostEqual(lags[-1], 0.0, places=9)                # caught up, no tick skipped
        st = p.stats()
        self.assertEqual(st["ticks"], n_ticks)
        self.assertEqual(st["ticks_late"], sum(1 for x in model if x > wire.TICK_S))
        self.assertEqual(st["hitches"], sum(1 for x in model if x > wire.HITCH_S))
        self.assertEqual(st["hitches"], 5)              # 290, 281, 272, 263, 254 ms
        self.assertEqual(st["lag_max_ms"], 290.0)

    def test_abort_lag_strictly_above_the_limit(self):
        c = support.FakeClock(start=T0)                 # binary-exact times: the edge is exact
        p = plant.Pacer(dt=2 ** -7, abort_lag_s=0.5, clock=c, sleep=c.sleep)
        p.wait(0)
        c.advance(2 ** -7 + 0.5)
        self.assertEqual(p.wait(1), 0.5)                # at the limit: no abort
        c.advance(2 ** -7 + 2 ** -10)                   # tick 2 starts 0.5 + 2**-10 s late
        with self.assertRaises(wire.Abort) as cm:
            p.wait(2)
        e = cm.exception
        self.assertIsInstance(e, wire.ExitError)
        self.assertEqual((e.status, e.code), ("abort-lag", wire.EXIT_LAG_ABORT))
        self.assertEqual(wire.exit_name(e.code), "abort-lag")
        self.assertIn("tick 2 started 0.501 s after its deadline (limit 0.500 s)", str(e))
        self.assertEqual(p.stats()["ticks"], 3)         # the aborted tick's lag is recorded
        self.assertEqual(p.stats()["lag_max_ms"], 500.977)

    def test_late_and_hitch_are_strictly_above_their_limits(self):
        c = support.FakeClock(start=T0)                 # binary-exact: dt = 2**-7 s
        p = plant.Pacer(dt=2 ** -7, clock=c, sleep=c.sleep)
        p.wait(0)
        for k, lag in ((1, 2 ** -7), (2, 2 ** -7 + 2 ** -20), (3, wire.HITCH_S),
                       (4, wire.HITCH_S + 2 ** -20)):
            c.advance(p.due(k) + lag - c())
            self.assertEqual(p.wait(k), lag)
        # late: ticks 2, 3 and 4 (tick 1 is exactly dt late); a hitch: tick 4 only
        self.assertEqual((p.stats()["ticks_late"], p.stats()["hitches"]), (3, 1))

    def test_the_default_abort_limit(self):
        p, c = self.pacer, self.clock
        p.wait(0)
        c.advance(p.due(1) + wire.ABORT_LAG_S_DEFAULT * 0.999 - c())
        p.wait(1)
        c.advance(p.due(2) + wire.ABORT_LAG_S_DEFAULT * 1.001 - c())
        with self.assertRaises(wire.Abort):
            p.wait(2)

    def test_ticks_run_in_order_once_each(self):
        p = self.pacer
        with self.assertRaises(ValueError):
            p.wait(1)                                   # the grid starts at tick 0
        p.wait(0)
        for bad in (0, 2, -1, True, 1.0, "1", None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                p.wait(bad)
        p.wait(1)
        self.assertEqual(p.stats()["ticks"], 2)

    def test_due_before_the_first_tick_is_refused(self):
        with self.assertRaises(RuntimeError):
            self.pacer.due(0)
        self.pacer.wait(0)
        self.assertEqual(self.pacer.due(60000), 100.0 + 60000 * wire.TICK_S)
        for bad in (-1, True, 0.5, None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                self.pacer.due(bad)

    def test_constructor_checks(self):
        for bad in (0, -0.01, math.nan, math.inf, True, "0.01", None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                plant.Pacer(dt=bad)
            with self.assertRaises(ValueError, msg=repr(bad)):
                plant.Pacer(abort_lag_s=bad)
        with self.assertRaises(TypeError):
            plant.Pacer(clock=1.0)
        with self.assertRaises(TypeError):
            plant.Pacer(sleep=None)
        p = plant.Pacer()                               # the defaults: wire.TICK_S, 1 s
        self.assertEqual(p.stats()["ticks"], 0)
        params = inspect.signature(plant.Pacer).parameters
        self.assertEqual((params["dt"].default, params["abort_lag_s"].default),
                         (wire.TICK_S, wire.ABORT_LAG_S_DEFAULT))
        self.assertIs(params["clock"].default, time.monotonic)
        self.assertIs(params["sleep"].default, time.sleep)

    def test_stats_before_any_tick_and_the_percentiles(self):
        self.assertEqual(self.pacer.stats(), {"ticks": 0, "lag_p50_ms": None, "lag_p99_ms": None,
                                              "lag_max_ms": None, "ticks_late": 0, "hitches": 0})
        p, c = self.pacer, self.clock
        p.wait(0)                                       # lag 0
        for k in range(1, 100):                         # tick k starts (k - 0.5) ms late
            c.advance(p.due(k) + (k - 0.5) * 1e-3 - c())
            p.wait(k)
        st = p.stats()
        self.assertEqual(st["ticks"], 100)
        self.assertEqual(st["lag_p50_ms"], 48.5)        # nearest rank 50 of 100
        self.assertEqual(st["lag_p99_ms"], 97.5)        # nearest rank 99
        self.assertEqual(st["lag_max_ms"], 98.5)
        self.assertEqual(st["ticks_late"], 89)          # 10.5 ms .. 98.5 ms
        self.assertEqual(st["hitches"], 0)
        self.assertEqual(tuple(st), wire.BENCH_KEYS[4:10])

    def test_a_nan_clock_is_refused(self):
        p = plant.Pacer(clock=lambda: math.nan, sleep=lambda dt: None)
        with self.assertRaises(RuntimeError):
            p.wait(0)


# =============================================================================== the reference
class ReferenceEquivalenceTests(unittest.TestCase):
    """Identical PlantCmd sequences and MotorStream counters: virtual-time plant vs the reference
    evaluation, for each stream under every loop pattern of LOOPS."""

    def check(self, spec, ticks=100, near=False):
        """near: the stream has stamps less than 1 ms after deadlines. Then a late loop must have
        pulled some of them before their deadline's substep (so the check covered the wait rule
        right at the deadline), and the on-time loop none."""
        items = items_of(spec)
        runs = [(name, run_virtual(items, ticks, make())) for name, make in LOOPS]
        dues = runs[0][1].dues
        ref_cmds, ref_counters = reference(items, dues)
        self.assertEqual(len(ref_cmds), ticks // wire.SUBSTEP_TICKS)
        for name, run in runs:
            with self.subTest(loop=name):
                self.assertEqual(run.dues, dues)        # the absolute grid never moves
                self.assertEqual(run.cmds, ref_cmds)
                self.assertEqual(run.plant.stream.counters(), ref_counters)
                c = run.plant.counters()
                self.assertEqual(c["ingested"], ref_counters["motor_rx"])
                self.assertEqual(c["pulled"], c["ingested"] + c["pending"])
                self.assertEqual(c["stamp_back"], 0)
                self.assertLess(c["max_wait_ms"], 20.0)   # each waited for one substep at most
                if name in ("40 ms drain delay", "140 ms burst"):
                    self.assertGreater(max(run.pending), 0)  # datagrams stamped after due waited
                    self.assertGreater(run.pacer.stats()["ticks_late"], 0)
        if near:
            held = {name: near_holds(run, items) for name, run in runs}
            self.assertEqual(held["on time"], 0, held)
            self.assertGreater(sum(held.values()), 0, held)
        return [c.why for c in ref_cmds], ref_counters

    def test_steady_pass(self):
        whys, n = self.check(steady_spec())
        # substep 0 comes before the first datagram; substep 1 has two, the second confirmed
        self.assertEqual(whys, ["NO_STREAM"] + ["PASS"] * 49)
        self.assertEqual((n["pass_substeps"], n["motor_unconfirmed"]), (49, 1))

    def test_latched(self):
        whys, n = self.check(latched_spec())
        for why in ("PASS", "LATCHED", "ZERO_CMD"):
            self.assertIn(why, whys)
        self.assertEqual(n["gate_latched_substeps"], whys.count("LATCHED"))
        self.assertEqual(whys.index("LATCHED"), 16)     # the first substep after datagram 30
        self.assertEqual(whys[-1], "PASS")

    def test_a_gap_over_25_ms(self):
        whys, n = self.check(gap_spec())
        for why in ("VALID_EXPIRED", "TIMEOUT", "UNCONFIRMED"):
            self.assertIn(why, whys)
        self.assertEqual(n["plant_timeouts"], 1)
        self.assertEqual((n["motor_gaps"], n["motor_lost"]), (2, 10))
        self.assertEqual(n["plant_unconfirmed"], 2)    # the datagram ending each gap
        self.assertEqual(whys[16:19], ["VALID_EXPIRED", "UNCONFIRMED", "PASS"])
        self.assertEqual(whys[31:35], ["VALID_EXPIRED", "VALID_EXPIRED", "TIMEOUT", "UNCONFIRMED"])

    def test_valid_for_expiry(self):
        whys, n = self.check(valid_for_spec())
        self.assertEqual(whys[1:9], ["VALID_EXPIRED", "PASS"] * 4)
        self.assertEqual(n["plant_valid_expired"], whys.count("VALID_EXPIRED"))

    def test_an_epoch_switch(self):
        whys, n = self.check(epoch_spec(), ticks=240)
        self.assertEqual((n["epoch_switches"], n["epoch_back"]), (2, 1))
        self.assertEqual(whys[21], "UNCONFIRMED")       # the first datagram of epoch 8
        self.assertEqual(whys[22], "PASS")
        self.assertIn("TIMEOUT", whys)                  # the silence
        self.assertEqual(whys[91], "UNCONFIRMED")       # the first datagram of epoch 3
        self.assertEqual(whys[-1], "PASS")

    def test_a_40_ms_drain_delay_costs_nothing(self):
        items = items_of(steady_spec())
        run = run_virtual(items, 100, delay40)
        ref_cmds, _ = reference(items, run.dues)
        self.assertEqual(run.cmds, ref_cmds)
        self.assertEqual([c.why for c in run.cmds], ["NO_STREAM"] + ["PASS"] * 49)
        stats = run.pacer.stats()
        self.assertEqual(stats["ticks_late"], 16)       # 40, 31, 22, 13 ms after each stall
        self.assertAlmostEqual(stats["lag_max_ms"], 40.0, places=2)
        self.assertGreater(max(run.pending), 0)
        # the check has teeth: a plant that reads "now" in the same late loop differs
        self.assertNotEqual(naive(items, 100, delay40), ref_cmds)

    def test_sends_just_after_or_just_before_the_deadlines(self):
        for phase in (0.00005, 0.00995):                # 0.05 ms after, 0.05 ms before
            with self.subTest(phase_ms=phase * 1e3):
                whys, _ = self.check(phase_spec(phase), near=phase < 0.001)
                self.assertEqual(whys, ["NO_STREAM"] + ["PASS"] * 49)

    def test_a_drifting_gate_clock_sweeps_across_the_deadlines(self):
        whys, _ = self.check(drift_spec(), ticks=400, near=True)
        # the first datagram is stamped exactly at the first due: ingested there, unconfirmed
        self.assertEqual(whys, ["UNCONFIRMED"] + ["PASS"] * 199)

    def test_stamps_at_the_deadlines_ties_included(self):
        spec = edge_spec()
        dues = {T0 + k * wire.TICK_S for k in range(0, 100, wire.SUBSTEP_TICKS)}
        ties = [it.rx for it in items_of(spec) if it.rx in dues]
        self.assertEqual(len(ties), 9)                  # i = 0, 12, 24, ..., 96: exact ties
        whys, _ = self.check(spec, near=True)
        self.assertEqual(whys, ["UNCONFIRMED"] + ["PASS"] * 49)


# =============================================================================== VirtualTimePlant
def item(rx, seq=None, kind="pass", src=SRC, valid_for_us=25000):
    data = b"" if seq is None else rg.pack_motor(frame(kind, seq, valid_for_us=valid_for_us))
    return plant.RxItem(data, src, rx, plant.STAMP_KERNEL)


class VirtualTimePlantTests(unittest.TestCase):
    def test_items_stamped_after_due_wait_and_so_does_everything_behind_them(self):
        a, b, c = item(10.000, 1), item(10.030, 2), item(10.020, 3)
        fake = RecordingStream()
        vp = plant.VirtualTimePlant(fake, ListRx([a, b, c]))
        self.assertEqual(vp.substep(10.025), ("cmd", 10.025))
        self.assertEqual(fake.calls, [("ingest", a.data, SRC, 10.000), ("substep", 10.025)])
        self.assertEqual(vp.counters()["pending"], 2)   # b (after due) and c, behind b
        vp.substep(10.045)
        self.assertEqual(fake.calls[2:], [("ingest", b.data, SRC, 10.030),
                                          ("ingest", c.data, SRC, 10.020), ("substep", 10.045)])
        self.assertEqual(vp.counters(), {"pulled": 3, "ingested": 3, "pending": 0,
                                         "stamp_back": 1, "max_wait_ms": 25.0})

    def test_stamp_back_compares_with_the_item_just_before(self):
        # 1.008 lies below 1.010: one backward stamp. 1.009 lies above 1.008, the item just
        # before it, so it is not one (MotorStream confirms it against 1.008 too)
        stream = rg.MotorStream(SRC)
        vp = plant.VirtualTimePlant(stream, ListRx([item(1.000, 1), item(1.010, 2),
                                                    item(1.008, 3), item(1.009, 4)]))
        cmd = vp.substep(1.015)
        self.assertEqual(vp.counters()["stamp_back"], 1)
        self.assertEqual((cmd.why, cmd.frame.pub_seq), ("PASS", 4))
        self.assertEqual(stream.counters()["motor_unconfirmed"], 2)     # datagrams 1 and 3

    def test_a_backward_stamp_leaves_the_datagram_unconfirmed(self):
        stream = rg.MotorStream(SRC)
        vp = plant.VirtualTimePlant(stream, ListRx([item(100.000, 1), item(100.010, 2)],
                                                   [item(100.008, 3)], [item(100.030, 4)]))
        self.assertEqual(vp.substep(100.015).why, "PASS")      # 2 confirmed by 1
        cmd = vp.substep(100.025)                               # 3 is dated before 2
        self.assertEqual((cmd.why, cmd.applied, cmd.vx, cmd.frame.pub_seq),
                         ("UNCONFIRMED", False, 0.0, 3))
        self.assertEqual(vp.counters()["stamp_back"], 1)
        n = stream.counters()
        self.assertEqual((n["motor_unconfirmed"], n["plant_unconfirmed"]), (2, 1))
        cmd = vp.substep(100.040)                               # 4 arrives 22 ms after 3
        self.assertEqual((cmd.why, cmd.applied, cmd.vx), ("PASS", True, 0.5))
        self.assertEqual(vp.counters()["stamp_back"], 1)

    def test_pull_every_tick_and_the_counters(self):
        a, b, c = item(1.001, 1), item(1.011, 2), item(1.021, 3)
        rx = ListRx([a], [b], [], [c])
        fake = RecordingStream()
        vp = plant.VirtualTimePlant(fake, rx)
        self.assertEqual(vp.counters(), {"pulled": 0, "ingested": 0, "pending": 0,
                                         "stamp_back": 0, "max_wait_ms": 0.0})
        self.assertEqual((vp.pull(), vp.pull(), vp.pull()), (1, 1, 0))
        self.assertEqual(vp.counters()["pending"], 2)
        self.assertEqual(fake.calls, [])                # pull never ingests
        vp.substep(1.020)                               # pulls c (1.021 > due): it waits
        self.assertEqual([x[3] for x in fake.calls if x[0] == "ingest"], [1.001, 1.011])
        self.assertEqual(vp.counters(), {"pulled": 3, "ingested": 2, "pending": 1,
                                         "stamp_back": 0, "max_wait_ms": 19.0})
        self.assertEqual(rx.drains, 4)

    def test_non_finite_stamps_are_ingested_at_once(self):
        # only a fake source can give one; it must not block the queue: MotorStream gets it and
        # leaves it unconfirmed, so it is never applied
        fake = RecordingStream()
        bad = [item(math.nan, 1), item(math.inf, 2), item(-math.inf, 3)]
        vp = plant.VirtualTimePlant(fake, ListRx(bad + [item(5.0, 4)]))
        vp.substep(5.0)
        stamps = [x[3] for x in fake.calls if x[0] == "ingest"]
        self.assertEqual(stamps[1:], [math.inf, -math.inf, 5.0])
        self.assertTrue(math.isnan(fake.calls[0][3]))
        self.assertEqual(vp.counters(), {"pulled": 4, "ingested": 4, "pending": 0,
                                         "stamp_back": 0, "max_wait_ms": 0.0})
        stream = rg.MotorStream(SRC)
        vp = plant.VirtualTimePlant(stream, ListRx([item(4.99, 1), item(math.nan, 2)]))
        self.assertFalse(vp.substep(5.0).applied)
        self.assertEqual(stream.counters()["motor_unconfirmed"], 2)

    def test_the_deadline_checks(self):
        vp = plant.VirtualTimePlant(RecordingStream(), ListRx())
        for bad in (math.nan, math.inf, -math.inf, True, "1.0", None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                vp.substep(bad)
        vp.substep(2.0)
        vp.substep(2)                                   # the same deadline again: allowed
        with self.assertRaises(ValueError):
            vp.substep(1.98)                            # a deadline never goes back

    def test_constructor_checks_and_properties(self):
        stream, rx = rg.MotorStream(SRC), ListRx()
        vp = plant.VirtualTimePlant(stream, rx)
        self.assertIs(vp.stream, stream)
        self.assertIs(vp.rx, rx)
        for bad_stream, bad_rx in ((object(), rx), (stream, object()), (None, rx),
                                   (stream, [])):
            with self.assertRaises(TypeError):
                plant.VirtualTimePlant(bad_stream, bad_rx)

    def test_every_datagram_goes_to_motor_stream_which_judges_it(self):
        # VirtualTimePlant passes every item on; MotorStream drops a foreign source and a bad size
        stream = rg.MotorStream(SRC)
        vp = plant.VirtualTimePlant(stream, ListRx([item(1.0, 1, src="10.0.0.9"), item(1.001),
                                                    item(1.002, 2)]))
        self.assertEqual(vp.substep(1.01).why, "UNCONFIRMED")
        n = stream.counters()
        self.assertEqual((n["motor_drop_src"], n["motor_drop_size"], n["motor_rx"]), (1, 1, 1))
        self.assertEqual(vp.counters()["ingested"], 3)


# =============================================================================== RxBuffer, sockets
def drain_until(rxb, n, timeout=5.0):
    """Drain rxb until n items came (loopback delivery may lag a little), in arrival order."""
    out, deadline = [], time.monotonic() + timeout
    while len(out) < n and time.monotonic() < deadline:
        out += rxb.drain()
        if len(out) < n:
            time.sleep(0.002)
    return out


class RxBufferSocketTests(unittest.TestCase):
    def setUp(self):
        self.logs = []
        self.tx = support.bound_udp_socket()
        self.addCleanup(self.tx.close)

    def rxbuf(self, **kw):
        kw.setdefault("log", self.logs.append)
        rxb = plant.RxBuffer(sock=support.bound_udp_socket(), **kw)
        self.addCleanup(rxb.close)
        support.assert_not_reserved(rxb.port)
        self.assertFalse(rxb._sock.getblocking())      # checked before any drain could block
        return rxb

    def own_rxbuf(self, port=None):
        """An RxBuffer with its own socket on 127.0.0.1 (an OS-assigned free port by default)."""
        port = support.free_udp_port() if port is None else port
        rxb = plant.RxBuffer(port=port, bind="127.0.0.1", log=self.logs.append)
        self.addCleanup(rxb.close)
        self.assertFalse(rxb._sock.getblocking())
        return rxb

    @staticmethod
    def reuse_socket():
        """A UDP socket with SO_REUSEADDR set (not yet bound)."""
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        return s

    def test_drain_returns_every_queued_datagram_in_arrival_order(self):
        rxb = self.rxbuf()
        payloads = [rg.pack_motor(frame("pass", i)) for i in range(1, 21)] + [b"\xa5" * 300]
        t_first = time.monotonic()
        for p in payloads:
            self.tx.sendto(p, ("127.0.0.1", rxb.port))
        got = drain_until(rxb, len(payloads))
        t_last = time.monotonic()
        self.assertEqual([g.data for g in got], payloads[:-1] + [payloads[-1][:plant.RECV_BYTES]])
        self.assertEqual({g.src for g in got}, {"127.0.0.1"})
        self.assertEqual({g.stamp for g in got}, {rxb.stamp_source})
        rxs = [g.rx for g in got]
        self.assertEqual(rxs, sorted(rxs))
        self.assertGreaterEqual(rxs[0], t_first - 0.001)
        self.assertLessEqual(rxs[-1], t_last)
        self.assertEqual(rxb.drain(), [])               # nothing waits; no blocking
        n = rxb.counters()
        self.assertEqual(n["rx"], 21)
        self.assertEqual(n["rx_errors"], 0)
        self.assertEqual(n["kernel_stamps"] + n["drain_stamps"], 21)
        self.assertEqual(n["rcvbuf_effective"], rxb.rcvbuf_effective)
        self.assertEqual(rxb.stamp_source,
                         "kernel" if sys.platform.startswith("linux") else "drain")

    def test_an_rxbuffer_feeds_the_unchanged_motor_stream(self):
        rxb = self.rxbuf()
        stream = rg.MotorStream("127.0.0.1")
        vp = plant.VirtualTimePlant(stream, rxb)
        for seq in (1, 2, 3):
            self.tx.sendto(rg.pack_motor(frame("pass", seq)), ("127.0.0.1", rxb.port))
        deadline = time.monotonic() + 5.0
        while vp.counters()["pulled"] < 3 and time.monotonic() < deadline:
            vp.pull()
            time.sleep(0.002)
        cmd = vp.substep(time.monotonic())
        self.assertEqual((cmd.why, cmd.vx, cmd.wz, cmd.frame.pub_seq), ("PASS", 0.5, 0.25, 3))
        self.assertEqual(stream.counters()["motor_rx"], 3)

    def test_no_reuse_a_second_receiver_on_the_port_fails_with_exit_setup(self):
        rxb = self.rxbuf()
        with self.assertRaises(wire.ExitError) as cm:
            plant.RxBuffer(port=rxb.port, bind="127.0.0.1", log=self.logs.append)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIn("cannot bind", str(cm.exception))
        self.assertIn(str(rxb.port), str(cm.exception))

    def test_no_so_reuseaddr_on_its_own_socket(self):
        # the direct check (on macOS a duplicate UDP bind fails even when both sockets set the
        # option, so the collision tests below cannot see it there)
        rxb = self.own_rxbuf()
        self.assertEqual(rxb._sock.getsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR), 0)
        if hasattr(socket, "SO_REUSEPORT"):
            self.assertEqual(rxb._sock.getsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT), 0)

    def test_a_collision_fails_loudly_even_when_the_other_side_sets_so_reuseaddr(self):
        # Linux lets two UDP sockets share an address and port when both set SO_REUSEADDR, so
        # each case fails there only because RxBuffer does not set it
        holder = self.own_rxbuf()
        late = self.reuse_socket()
        self.addCleanup(late.close)
        with self.assertRaises(OSError) as cm:          # a newcomer with the option: refused
            late.bind(("127.0.0.1", holder.port))
        self.assertEqual(cm.exception.errno, errno.EADDRINUSE)
        first = self.reuse_socket()                     # a holder with the option ...
        self.addCleanup(first.close)
        first.bind(("127.0.0.1", support.free_udp_port()))
        port = first.getsockname()[1]
        support.assert_not_reserved(port)
        with self.assertRaises(wire.ExitError) as cm:   # ... and RxBuffer still refuses to share
            plant.RxBuffer(port=port, bind="127.0.0.1", log=self.logs.append)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)

    def test_the_defaults_are_the_rgm1_port_on_every_address(self):
        # the runner calls plant.RxBuffer(a.motor_port) and relies on bind 0.0.0.0 to receive the
        # gate's datagrams from the VPC address (no test binds 47804)
        params = inspect.signature(plant.RxBuffer).parameters
        self.assertEqual(params["port"].default, wire.PORT_MOTOR)
        self.assertEqual(params["bind"].default, "0.0.0.0")
        self.assertEqual(params["rcvbuf"].default, wire.RCVBUF_REQUEST)
        self.assertIsNone(params["sock"].default)
        self.assertIs(params["clock"].default, time.monotonic)
        self.assertIs(params["clock_realtime"].default, time.time)
        self.assertIsNone(params["log"].default)
        self.assertEqual(inspect.signature(plant.RxBuffer.drain).parameters["limit"].default,
                         plant.DRAIN_LIMIT)

    def test_an_address_of_another_host_fails_with_exit_setup(self):
        with self.assertRaises(wire.ExitError) as cm:
            plant.RxBuffer(port=support.free_udp_port(), bind="192.0.2.1", log=self.logs.append)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)

    def test_its_own_socket_on_the_given_port(self):
        port = support.free_udp_port()
        rxb = self.own_rxbuf(port)
        self.assertEqual(rxb.port, port)
        self.tx.sendto(b"x", ("127.0.0.1", port))
        self.assertEqual([g.data for g in drain_until(rxb, 1)], [b"x"])

    def test_the_start_line_reports_the_effective_buffer_once(self):
        rxb = self.rxbuf()
        self.assertEqual(len(self.logs), 1)
        line = self.logs[0]
        self.assertTrue(line.startswith("plant: RGM1 receiver on 127.0.0.1:%d," % rxb.port), line)
        self.assertIn("SO_RCVBUF requested %d B, effective %d B"
                      % (wire.RCVBUF_REQUEST, rxb.rcvbuf_effective), line)
        self.assertIn("arrival stamps %s" % rxb.stamp_source, line)
        self.assertGreater(rxb.rcvbuf_effective, 0)
        # Linux reports twice the size it granted (socket(7)); macOS the size itself
        granted = rxb.rcvbuf_effective // (2 if sys.platform.startswith("linux") else 1)
        self.assertEqual("rmem_max" in line, granted < wire.RCVBUF_REQUEST)
        rxb.drain()
        self.assertEqual(len(self.logs), 1)

    def test_the_default_log_is_stderr_with_the_prefix(self):
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            rxb = plant.RxBuffer(sock=support.bound_udp_socket())
        rxb.close()
        self.assertTrue(err.getvalue().startswith("plant: RGM1 receiver on 127.0.0.1:"),
                        err.getvalue())

    def test_close_is_idempotent_and_a_closed_buffer_drains_nothing(self):
        rxb = self.rxbuf()
        self.tx.sendto(b"late", ("127.0.0.1", rxb.port))
        rxb.close()
        rxb.close()
        self.assertEqual(rxb.drain(), [])
        self.assertEqual(rxb.counters()["rx_errors"], 0)

    def test_an_injected_socket_must_be_a_bound_udp_socket(self):
        tcp = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.addCleanup(tcp.close)
        with self.assertRaises(ValueError):
            plant.RxBuffer(sock=tcp, log=self.logs.append)
        unbound = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(unbound.close)
        with self.assertRaises(ValueError):
            plant.RxBuffer(sock=unbound, log=self.logs.append)
        self.assertEqual(unbound.fileno(), -1)          # taken over, so closed on the error

    def test_argument_checks(self):
        for bad in (-1, 65536, True, "47804", None, 1.5):
            with self.assertRaises(ValueError, msg=repr(bad)):
                plant.RxBuffer(port=bad, log=self.logs.append)
        for bad in ("localhost", "1.2.3", "", None, "::1"):
            with self.assertRaises(ValueError, msg=repr(bad)):
                plant.RxBuffer(port=0, bind=bad, log=self.logs.append)
        for bad in (0, -1, True, 1.5, None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                plant.RxBuffer(port=0, bind="127.0.0.1", rcvbuf=bad, log=self.logs.append)
        with self.assertRaises(TypeError):
            plant.RxBuffer(port=0, clock=None, log=self.logs.append)
        with self.assertRaises(TypeError):
            plant.RxBuffer(port=0, clock_realtime=0.0, log=self.logs.append)
        with self.assertRaises(TypeError):
            plant.RxBuffer(port=0, log="stderr")
        rxb = self.rxbuf()
        for bad in (0, -1, True, 1.5, None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                rxb.drain(bad)


# =============================================================================== RxBuffer, stamps
class FakeDgramSocket:
    """A bound AF_INET UDP socket stand-in for RxBuffer: queued datagrams, each with optional
    ancillary data (an SCM_TIMESTAMPNS struct timespec), scripted errors, and options."""

    family = socket.AF_INET
    type = socket.SOCK_DGRAM

    def __init__(self, port=50123, rcvbuf_effective=None, refuse=()):
        self.port = port
        self.rcvbuf_effective = rcvbuf_effective
        self.refuse = set(refuse)       # option numbers whose setsockopt fails
        self.queue = collections.deque()
        self.options = {}
        self.blocking = True
        self.closed = 0
        self.after_read = None          # called after each datagram is taken (tests step clocks)
        self.recvmsg_sizes = []
        self.recvfrom_calls = 0

    @staticmethod
    def timespec(realtime_s):
        sec = math.floor(realtime_s)
        nsec = int(round((realtime_s - sec) * 1e9))
        if nsec >= 10 ** 9:
            sec, nsec = sec + 1, nsec - 10 ** 9
        return [(socket.SOL_SOCKET, plant._so_timestampns(), struct.pack("@ll", sec, nsec))]

    def push(self, data, stamp_realtime=None, anc=None, src=SRC):
        if anc is None:
            anc = [] if stamp_realtime is None else self.timespec(stamp_realtime)
        self.queue.append((bytes(data), (src, 50000), anc))

    def push_error(self, exc):
        self.queue.append(exc)

    def setsockopt(self, level, opt, value):
        if opt in self.refuse:
            raise OSError(errno.ENOPROTOOPT, "Protocol not available")
        self.options[(level, opt)] = value

    def getsockopt(self, level, opt):
        if opt == socket.SO_RCVBUF and self.rcvbuf_effective is not None:
            return self.rcvbuf_effective
        return self.options.get((level, opt), 0)

    def getsockname(self):
        return ("127.0.0.1", self.port)

    def setblocking(self, flag):
        self.blocking = flag

    def _take(self):
        if self.closed:
            raise OSError(errno.EBADF, "Bad file descriptor")
        if not self.queue:
            raise BlockingIOError(errno.EAGAIN, "Resource temporarily unavailable")
        entry = self.queue.popleft()
        if isinstance(entry, BaseException):
            raise entry
        if self.after_read is not None:
            self.after_read()
        return entry

    def recvmsg(self, bufsize, ancbufsize=0, flags=0):
        data, addr, anc = self._take()
        self.recvmsg_sizes.append((bufsize, ancbufsize))
        return data[:bufsize], anc, 0, addr

    def recvfrom(self, bufsize):
        self.recvfrom_calls += 1
        data, addr, _anc = self._take()
        return data[:bufsize], addr

    def close(self):
        self.closed += 1


class SteppingClock:
    """A monotonic clock and a CLOCK_REALTIME stand-in on one time line, which advances by `step`
    s on every read of either (a slow or preempted thread: no two reads see the same instant)."""

    def __init__(self, start, step, realtime_offset=1.7e9):
        self.t, self.step, self.realtime_offset = float(start), step, realtime_offset

    def monotonic(self):
        self.t += self.step
        return self.t

    def time(self):
        self.t += self.step
        return self.t + self.realtime_offset


class RxBufferStampTests(unittest.TestCase):
    """RxBuffer's kernel-stamp path on any host: a fake socket delivers SCM_TIMESTAMPNS control
    messages, and kernel_stamps_supported() is patched to True while the buffer is set up."""

    def setUp(self):
        self.logs = []
        self.clock = support.FakeClock(start=500.0)     # CLOCK_REALTIME = monotonic + 1.7e9

    def kernel_rxbuf(self, sock=None, **kw):
        sock = FakeDgramSocket() if sock is None else sock
        with mock.patch.object(plant, "kernel_stamps_supported", return_value=True):
            rxb = plant.RxBuffer(sock=sock, clock=self.clock, clock_realtime=self.clock.time,
                                 log=self.logs.append, **kw)
        self.addCleanup(rxb.close)
        return rxb, sock

    def stamp(self, monotonic_s):
        """The CLOCK_REALTIME stamp the kernel gives a datagram arriving at monotonic_s."""
        return monotonic_s + self.clock.realtime_offset

    def test_the_socket_is_set_up_for_kernel_stamps(self):
        rxb, sock = self.kernel_rxbuf()
        self.assertEqual(rxb.stamp_source, "kernel")
        self.assertEqual(sock.options[(socket.SOL_SOCKET, plant._so_timestampns())], 1)
        self.assertEqual(sock.options[(socket.SOL_SOCKET, socket.SO_RCVBUF)], wire.RCVBUF_REQUEST)
        self.assertFalse(sock.blocking)
        self.assertEqual(rxb.port, 50123)
        self.assertIn("arrival stamps kernel", self.logs[0])
        sock.push(b"a", self.stamp(500.0))
        rxb.drain()
        self.assertEqual(sock.recvmsg_sizes, [(plant.RECV_BYTES, socket.CMSG_SPACE(16))])
        rxb.close()
        rxb.close()
        self.assertEqual(sock.closed, 1)

    def test_kernel_stamps_are_converted_with_one_offset_per_drain(self):
        rxb, sock = self.kernel_rxbuf()
        reads = []

        def counting_time():
            reads.append(1)
            return self.clock.time()
        rxb._clock_realtime = counting_time
        for t in (500.0013, 500.0113, 500.0213):
            sock.push(rg.pack_motor(frame("pass", 1)), self.stamp(t))

        def ntp_step():                 # CLOCK_REALTIME steps by 5 s in the middle of the drain
            self.clock.realtime_offset += 5.0
        sock.after_read = ntp_step
        self.clock.advance(0.040)       # drained 40 ms after the first arrival
        got = rxb.drain()
        self.assertEqual(len(reads), 1)                 # one offset for the whole drain
        self.assertEqual([g.stamp for g in got], ["kernel"] * 3)
        for g, t in zip(got, (500.0013, 500.0113, 500.0213)):
            self.assertAlmostEqual(g.rx, t, delta=1e-6)   # the arrival, not the drain time
        self.assertEqual(rxb.counters(), {"rx": 3, "rx_errors": 0, "kernel_stamps": 3,
                                          "drain_stamps": 0,
                                          "rcvbuf_effective": wire.RCVBUF_REQUEST})
        self.assertEqual(rxb.stamp_source, "kernel")

    def test_the_offset_reads_the_monotonic_clock_first(self):
        # every read of either clock takes 0.2 ms: off = m1 - r with the monotonic m1 read 0.2 ms
        # before r, so a converted stamp lies 0.2 ms before the true arrival, never after it.
        # Reading CLOCK_REALTIME first, or taking the second monotonic read, would date it 0.2 ms
        # after the arrival (younger than it is: the unsafe side for MotorStream's age tests).
        c = SteppingClock(start=500.0, step=0.0002)
        sock = FakeDgramSocket()
        with mock.patch.object(plant, "kernel_stamps_supported", return_value=True):
            rxb = plant.RxBuffer(sock=sock, clock=c.monotonic, clock_realtime=c.time,
                                 log=self.logs.append)
        self.addCleanup(rxb.close)
        arrival = c.t - 0.003                           # 3 ms before the drain
        sock.push(b"x", arrival + c.realtime_offset)
        (got,) = rxb.drain()
        self.assertEqual(got.stamp, "kernel")
        self.assertLessEqual(got.rx, arrival)
        self.assertAlmostEqual(got.rx, arrival - 0.0002, delta=2e-6)

    def test_the_impossible_stamp_limit_is_1_ms_after_the_read(self):
        rxb, sock = self.kernel_rxbuf()
        self.clock.advance(200.0)                       # the drain reads at 700.000
        # two arrivals, then CLOCK_REALTIME steps 5 ms back before the drain: they convert to
        # 0.5 ms (within FUTURE_STAMP_S: kept) and 1.5 ms (beyond it: the read time) after it
        sock.push(b"kept", self.stamp(699.9955))
        sock.push(b"replaced", self.stamp(699.9965))
        self.clock.realtime_offset -= 0.005
        got = rxb.drain()
        self.assertEqual(plant.FUTURE_STAMP_S, 0.001)
        self.assertEqual([(g.data, g.stamp) for g in got], [(b"kept", "kernel"),
                                                            (b"replaced", "drain")])
        self.assertAlmostEqual(got[0].rx, 700.0005, delta=1e-6)
        self.assertEqual(got[1].rx, 700.0)
        self.assertEqual(rxb.stamp_source, "drain")     # no longer every stamp a kernel stamp

    def test_an_ntp_step_forward_gives_a_backward_stamp_and_an_unconfirmed_datagram(self):
        rxb, sock = self.kernel_rxbuf()
        stream = rg.MotorStream(SRC)
        vp = plant.VirtualTimePlant(stream, rxb)
        sock.push(rg.pack_motor(frame("pass", 1)), self.stamp(499.993))
        sock.push(rg.pack_motor(frame("pass", 2)), self.stamp(500.003))
        self.clock.advance(0.0055)                      # drained at 500.0055
        self.assertEqual(vp.substep(500.005).why, "PASS")      # 2 confirmed by 1
        # datagram 3 arrives at 500.011, just before CLOCK_REALTIME steps 12 ms forward; it is
        # drained after the step, so its stamp converts to 499.999: before datagram 2
        sock.push(rg.pack_motor(frame("pass", 3)), self.stamp(500.011))
        self.clock.realtime_offset += 0.012
        self.clock.advance(0.015)                       # drained at 500.0205
        cmd = vp.substep(500.020)
        self.assertEqual((cmd.why, cmd.applied, cmd.frame.pub_seq), ("UNCONFIRMED", False, 3))
        self.assertEqual(vp.counters()["stamp_back"], 1)
        self.assertEqual(stream.counters()["plant_unconfirmed"], 1)
        # datagrams after the step convert correctly again; 4 is 22 ms after 3: confirmed
        sock.push(rg.pack_motor(frame("pass", 4)), self.stamp(500.021))
        sock.push(rg.pack_motor(frame("pass", 5)), self.stamp(500.031))
        self.clock.advance(0.020)                       # drained at 500.0405
        cmd = vp.substep(500.040)
        self.assertEqual((cmd.why, cmd.applied, cmd.frame.pub_seq), ("PASS", True, 5))
        self.assertEqual(vp.counters()["stamp_back"], 1)
        self.assertEqual(rxb.counters()["kernel_stamps"], 5)
        self.assertEqual(rxb.stamp_source, "kernel")    # a backward stamp is still a kernel stamp

    def test_a_stamp_after_its_read_time_uses_the_read_time(self):
        rxb, sock = self.kernel_rxbuf()
        # arrived at 600.005, then CLOCK_REALTIME stepped 2 s back before the drain: the stamp
        # would convert to 602.005, after the datagram was read at 600.010
        self.clock.advance(100.0)
        sock.push(b"a", self.stamp(600.005))
        sock.push(b"b", self.stamp(600.006))
        sock.push(b"c", self.stamp(600.0099) - 2.0 + 0.0005)   # within 1 ms of the read: kept
        self.clock.realtime_offset -= 2.0
        self.clock.advance(0.010)                       # 600.010
        got = rxb.drain()
        self.assertEqual([(g.data, g.stamp) for g in got],
                         [(b"a", "drain"), (b"b", "drain"), (b"c", "kernel")])
        for g in got[:2]:
            self.assertAlmostEqual(g.rx, 600.010, delta=1e-9)   # the read time
        self.assertAlmostEqual(got[2].rx, 600.0104, delta=1e-6)
        n = rxb.counters()
        self.assertEqual((n["kernel_stamps"], n["drain_stamps"]), (1, 2))
        notes = [s for s in self.logs if "stepped back" in s]
        self.assertEqual(len(notes), 1)                 # logged once, counted always
        self.assertTrue(notes[0].startswith("plant: "))
        self.assertIn("stamp_source is drain from now on", notes[0])
        self.assertEqual(rxb.stamp_source, "drain")

    def test_a_datagram_without_its_stamp_gets_the_drain_time(self):
        rxb, sock = self.kernel_rxbuf()
        sock.push(b"first", self.stamp(499.998))
        (got,) = rxb.drain()
        self.assertEqual((got.stamp, rxb.stamp_source), ("kernel", "kernel"))
        sock.push(b"no-cmsg")
        sock.push(b"short", anc=[(socket.SOL_SOCKET, plant._so_timestampns(), b"\0" * 8)])
        sock.push(b"other", anc=[(socket.SOL_SOCKET, plant._so_timestampns() + 1,
                                  struct.pack("@ll", 1, 2))])
        sock.push(b"ok", self.stamp(499.999))
        self.clock.advance(0.002)
        got = rxb.drain()
        self.assertEqual([g.stamp for g in got], ["drain", "drain", "drain", "kernel"])
        for g in got[:3]:
            self.assertAlmostEqual(g.rx, 500.002, delta=1e-9)
        self.assertAlmostEqual(got[3].rx, 499.999, delta=1e-6)
        notes = [s for s in self.logs if "without its SO_TIMESTAMPNS" in s]
        self.assertEqual(len(notes), 1)
        self.assertIn("stamp_source is drain from now on", notes[0])
        self.assertEqual(rxb.counters()["drain_stamps"], 3)
        # the take's isaac block must not claim kernel stamps for this stream, not even after
        # later datagrams carry theirs again (the counters keep the totals)
        self.assertEqual(rxb.stamp_source, "drain")
        sock.push(b"later", self.stamp(500.001))
        self.clock.advance(0.001)
        self.assertEqual([g.stamp for g in rxb.drain()], ["kernel"])
        self.assertEqual(rxb.stamp_source, "drain")

    def test_an_accepted_option_without_any_control_message_reports_drain(self):
        # the open question for the container's Python: SO_TIMESTAMPNS accepted, but recvmsg
        # never delivers SCM_TIMESTAMPNS. Every stamp is then a drain time, and stamp_source says so
        rxb, sock = self.kernel_rxbuf()
        self.assertEqual(rxb.stamp_source, "kernel")    # the start line: the option is active
        for i in range(100):
            sock.push(b"m%d" % i)
            self.clock.advance(0.010)
            rxb.drain()
        n = rxb.counters()
        self.assertEqual((n["rx"], n["kernel_stamps"], n["drain_stamps"]), (100, 0, 100))
        self.assertEqual(rxb.stamp_source, "drain")
        self.assertEqual(len(self.logs), 2)             # the start line and one note

    def test_a_refused_so_timestampns_falls_back_to_drain_stamps_and_says_so(self):
        sock = FakeDgramSocket(refuse={plant._so_timestampns()})
        rxb, _ = self.kernel_rxbuf(sock)
        self.assertEqual(rxb.stamp_source, "drain")
        self.assertTrue(any(s.startswith("plant: SO_TIMESTAMPNS refused") for s in self.logs))
        self.assertIn("arrival stamps drain", self.logs[-1])
        sock.push(b"x", self.stamp(499.0))              # the control message is not read
        self.clock.advance(0.004)
        (got,) = rxb.drain()
        self.assertEqual((got.data, got.src, got.stamp), (b"x", SRC, "drain"))
        self.assertAlmostEqual(got.rx, 500.004, delta=1e-9)
        self.assertEqual((sock.recvfrom_calls, sock.recvmsg_sizes), (2, []))

    def test_the_offset_is_read_again_when_its_reads_lie_far_apart(self):
        rxb, sock = self.kernel_rxbuf()
        rt = 1.7e9
        # first try: preempted 3 ms between the monotonic and the CLOCK_REALTIME read; second
        # try: tight. A datagram that arrived at 100.002 must convert to 100.002.
        mono = iter([100.000, 100.003, 100.004, 100.004, 100.005])
        real = iter([100.003 + rt, 100.004 + rt])
        rxb._clock, rxb._clock_realtime = (lambda: next(mono)), (lambda: next(real))
        sock.push(b"x", 100.002 + rt)
        got = rxb.drain()
        self.assertEqual(got[0].stamp, "kernel")
        self.assertAlmostEqual(got[0].rx, 100.002, delta=1e-6)
        # three wide tries: the tightest one is used
        mono = iter([0.0, 0.004, 1.0, 1.002, 2.0, 2.003, 2.004])
        real = iter([0.004 + rt, 1.002 + rt, 2.003 + rt])
        rxb._clock, rxb._clock_realtime = (lambda: next(mono)), (lambda: next(real))
        sock.push(b"y", 1.5 + rt)
        self.assertAlmostEqual(rxb.drain()[0].rx, 1.498, delta=1e-6)   # off from (1.0, 1.002)

    def test_a_capped_buffer_is_reported(self):
        self.kernel_rxbuf(FakeDgramSocket(rcvbuf_effective=425984))
        self.assertIn("effective 425984 B", self.logs[0])
        self.assertIn("rmem_max", self.logs[0])

    def test_the_cap_warning_follows_what_the_platform_reports(self):
        # Linux grants min(request, rmem_max) and getsockopt reports twice that (socket(7));
        # macOS reports what it granted. The warning must appear exactly when the request was cut.
        req = wire.RCVBUF_REQUEST
        for platform, granted in (("linux", 212992), ("linux", 600000), ("linux", req - 1),
                                  ("linux", req), ("darwin", 600000), ("darwin", req - 1),
                                  ("darwin", req)):
            reported = 2 * granted if platform == "linux" else granted
            logs = []
            with mock.patch.object(sys, "platform", platform):
                rxb = plant.RxBuffer(sock=FakeDgramSocket(rcvbuf_effective=reported),
                                     clock=self.clock, clock_realtime=self.clock.time,
                                     log=logs.append)
            rxb.close()
            with self.subTest(platform=platform, granted=granted):
                self.assertEqual(rxb.rcvbuf_effective, reported)
                self.assertEqual(len(logs), 1)
                self.assertIn("effective %d B" % reported, logs[0])
                self.assertEqual("rmem_max" in logs[0], granted < req)

    def test_socket_errors_are_counted_never_raised(self):
        rxb, sock = self.kernel_rxbuf()
        sock.push_error(OSError(errno.ECONNREFUSED, "Connection refused"))
        sock.push(b"after", self.stamp(500.0))
        self.assertEqual(rxb.drain(), [])               # an error ends this drain
        self.assertEqual([g.data for g in rxb.drain()], [b"after"])
        for _ in range(3):
            sock.push_error(OSError(errno.ECONNREFUSED, "Connection refused"))
            rxb.drain()
        sock.push_error(OSError(errno.ENOBUFS, "No buffer space available"))
        rxb.drain()
        self.assertEqual(rxb.counters()["rx_errors"], 5)
        notes = [s for s in self.logs if "receive error" in s]
        self.assertEqual(len(notes), 2)                 # once per errno
        self.assertTrue(all(s.startswith("plant: ") for s in notes))

    def test_the_drain_limit_leaves_the_rest_queued(self):
        sock = FakeDgramSocket()
        rxb = plant.RxBuffer(sock=sock, clock=self.clock, log=self.logs.append)
        self.addCleanup(rxb.close)
        for i in range(10):
            sock.push(bytes([i]))
        self.assertEqual([g.data for g in rxb.drain(limit=3)], [b"\x00", b"\x01", b"\x02"])
        self.assertEqual(len(sock.queue), 7)
        self.assertEqual(len(rxb.drain()), 7)
        self.assertEqual(rxb.drain(), [])
        self.assertEqual(rxb.counters()["rx"], 10)

    def test_drain_stamps_on_a_host_without_kernel_stamps(self):
        sock = FakeDgramSocket()
        with mock.patch.object(plant, "kernel_stamps_supported", return_value=False):
            rxb = plant.RxBuffer(sock=sock, clock=self.clock, log=self.logs.append)
        self.addCleanup(rxb.close)
        self.assertNotIn((socket.SOL_SOCKET, plant._so_timestampns()), sock.options)
        ticks = iter([500.001, 500.002])
        sock.push(b"a", self.stamp(400.0))              # a stamp is ignored without the option
        sock.push(b"b")
        rxb._clock = lambda: next(ticks)
        self.assertEqual([(g.rx, g.stamp) for g in rxb.drain()],
                         [(500.001, "drain"), (500.002, "drain")])


# =============================================================================== wall clock
class GateThread:
    """A LIVE PASS RGM1 datagram every 10 ms on its own absolute grid, as rg_gate sends."""

    def __init__(self, port, period=PERIOD):
        self.port, self.period = port, period
        self.sock = support.bound_udp_socket()
        self.stop = threading.Event()
        self.sent = 0
        self.thread = threading.Thread(target=self.run, name="test-gate", daemon=True)

    def run(self):
        t0 = time.monotonic()
        while not self.stop.is_set():
            self.sent += 1
            self.sock.sendto(rg.pack_motor(frame("pass", self.sent)), ("127.0.0.1", self.port))
            self.stop.wait(max(0.0, t0 + self.sent * self.period - time.monotonic()))

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.thread.join(5.0)
        self.sock.close()


class RecordingRx:
    """Wraps an rx source and keeps every item it delivered, for the reference evaluation."""

    def __init__(self, rx):
        self.rx, self.items = rx, []

    def drain(self):
        got = self.rx.drain()
        self.items += got
        return got


@support.wallclock_test
class WallClockTests(unittest.TestCase):
    def test_the_pacer_on_the_wall_clock(self):
        p = plant.Pacer()
        lags = []
        for k in range(150):
            lags.append(p.wait(k))
            if k == 50:
                time.sleep(0.045)       # a stall: ticks 51.. run late and the loop catches up
        end = time.monotonic()
        self.assertGreaterEqual(min(lags), 0.0)
        self.assertAlmostEqual(end - p.due(0), 1.49, delta=0.03)
        self.assertGreater(lags[51], 0.030)
        self.assertLess(max(lags[60:]), wire.TICK_S)
        st = p.stats()
        self.assertEqual(st["ticks"], 150)
        self.assertGreaterEqual(st["ticks_late"], 2)

    def test_a_loopback_gate_stream_through_the_plant_with_stalls(self):
        rxb = plant.RxBuffer(sock=support.bound_udp_socket(), log=lambda s: None)
        self.addCleanup(rxb.close)
        rec = RecordingRx(rxb)
        stream = rg.MotorStream("127.0.0.1")
        cmds, dues = [], []
        with GateThread(rxb.port):
            time.sleep(0.05)
            rxb.drain()                 # as batch.quiet before a take
            vp = plant.VirtualTimePlant(stream, rec)
            pacer = plant.Pacer()
            for k in range(200):
                pacer.wait(k)
                vp.pull()
                if k % 2 == 0:
                    dues.append(pacer.due(k))
                    cmds.append(vp.substep(dues[-1]))
                if k % 40 == 21:
                    time.sleep(0.040)   # the next tick, a substep, drains 40 ms late
        ref_cmds, ref_counters = reference(rec.items, dues, src="127.0.0.1")
        self.assertEqual(cmds, ref_cmds)
        self.assertEqual(stream.counters(), ref_counters)
        whys = collections.Counter(c.why for c in cmds[2:])
        self.assertGreaterEqual(whys["PASS"] / float(sum(whys.values())), 0.8, whys)


if __name__ == "__main__":
    unittest.main()
