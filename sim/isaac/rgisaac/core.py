"""GateCore: one L1 take on the 10 ms grid -- tick order, RNG1/RGP1, decisions, per-take
bookkeeping, the take's files and the control-loop metrics -- and run_take, the ONE copy of the
tick loop (build group L2).

run_take() is the tick loop of every take: the runner (rg_isaac_run.py) calls it, and so do
tests/test_core_loopback.py and tests/test_render_stall.py, so the tests exercise the shipped
loop. Nobody else writes a tick loop.

Runs: the Isaac container and the rg-isaac host (--world 2d). Mac-testable: yes (World2D and
MockRenderWorld with fake_gate on 127.0.0.1, OS-assigned ports). Imports: the standard library,
`from . import wire`, amr_sim (Planner, Person, PEOPLE, in_keep_out, GateDrive, constants) and
rg_bridge, and world2d.RobotView. Never numpy or an Isaac module (the world is passed in).

Tick k (the reference of run_take; wire.py section 3 gives the tick order inside a substep):
    lag = pacer.wait(k)                     # absolute deadline; wire.Abort("abort-lag") past the limit
    g.pre(k, due=pacer.due(k), lag=lag)     # 1. drain decisions every tick (receiver.drain():
                                            #    planner.feedback, counts; observed, never applied)
                                            #    and plant.pull();
                                            # 2. k % 10 == 0 (a step starts; amr_sim's order):
                                            #      nearest = min(hypot(p.x - x, p.y - y) for p in people)
                                            #      meas = min(SENSOR_MAX, max(0.0, nearest + rng.gauss(0, SENSOR_SIGMA)))
                                            #      if nearest > SENSOR_MAX: meas = SENSOR_MAX
                                            #    (exactly amr_sim.run's three lines), then
                                            #    req = planner.propose(t, view, nearest),
                                            #    sender.send_range(meas), sender.send(...) with
                                            #    t_sent_ns = ns_clock() - int(req.age_ms * 1e6), the
                                            #    send times recorded, the step's run.csv row opened
                                            #    with the pose and people at the step start;
                                            # 3. k % 2 == 0 (a substep starts):
                                            #    cmd = plant.substep(due), world.set_drive(cmd.vx, cmd.wz)
    render_due = wire.render_due(k, g.render_every, g.render_phase)
    render = render_due and lag < wire.TICK_S
    world.physics_step(update_fabric=render)
    g.post(k)                               # view = world.view(); contact and keep-out every tick;
                                            # wire.substep_ends(k) (k % 2 == 1): the people step
                                            # (dt 0.02, amr_sim.Person.step with the robot pose of
                                            # the substep's end and abs(v)), then dmin, collision and
                                            # minimum distance of the substep, then (--state-udp)
                                            # the substep's RGS1 record
    frame = None
    if render:
        g.update_scene(); world.render(); frame = rec.grab(sim_t=g.t_sim)
    elif render_due:
        frame = rec.repeat()                # a render tick skipped for lag: the previous image again
    elif g.render_every and wire.frame_slot_due(k, g.render_phase):
        frame = rec.hold()                  # a frame slot between render ticks (render_every > 4)
    g.end_tick(k, render_due=render_due, rendered=render, frame=frame)
    g.fail_fast(k)                          # take 1 of a batch: no decision by t = 2 s -> Abort
The render schedule applies on every world: World2D renders nothing, MockRenderWorld stalls,
WorldIsaac renders the stage (and the Recorder grabs, with or without a video).
The RNG order is amr_sim's (one random.Random(seed) for the range noise and the planner, people
without randomness), so a take with the same seed draws the same numbers as amr_sim's gate run.

Files of a take, in `out` (the batch directory), each opened with mode "x" (never overwritten):
  <scenario>_state100.csv  '# meta ' + wire.STATE100_META_KEYS JSON, the wire.STATE100_COLUMNS
                           header, one row per tick, written by one writer thread fed through an
                           unbounded queue (a tick never waits for file I/O; a 600 s take is
                           60,000 short rows)
  <scenario>_run.csv       written by finish(): '# meta ' + wire.AMR_GATE_META_KEYS (+ wire.
                           RUN_META_APPENDED), the wire.RUN_CSV_COLUMNS header, one row per step,
                           values and rounding as amr_sim's gate-mode CSV
  <scenario>_summary.json  written by finish(): the take summary (wire.json_text)
  bench_<scenario>.json    written by finish(): wire.BENCH_KEYS, the information-only timing
                           (lag and CPU percentiles, ticks late, hitches, late substeps, the
                           largest substep lag), never copied into the summary; the lag values
                           are the take's plant.Pacer.stats()
Clocks: due and the send times are monotonic s; t_sent_ns CLOCK_MONOTONIC ns; cpu_ms from
time.thread_time(). Threading: one writer thread per take for the state100 rows; every other call
runs in the runner's thread.

Details of this implementation:
  - amr_sim is imported, never copied: Planner, Person, in_keep_out and the constants are
    amr_sim's; the status line is amr_sim.GateDrive.status and the gate columns of run.csv are
    amr_sim.GateDrive.end_step, both called unbound on the take's per-step fields (_Drive), so
    their values and rounding are amr_sim's own. The per-tick decision drain repeats the five
    lines of GateDrive.sample's drain loop (sample itself also waits on the wall clock and
    samples the motor, so it cannot be called). tests/test_golden_status.py runs amr_sim's gate
    mode and the runner on the same scripted plant commands and decisions and compares run.csv,
    the summary, the status lines and every proposal sent.
  - Decisions are drained at the start of every tick, before the step's proposal (amr_sim drains
    at every substep, after it); a decision reaches the planner at the same step either way
    unless it arrives within the tick before a step starts. The latest decision in an RGS1
    record (dec, reason) can lead amr_sim's tap by one substep; every other RGS1 field equals
    the tap's (tests/test_golden_status.py, RGS1TapTests).
  - pre, post and end_tick must come in this order for k = 0, 1, 2, ... (RuntimeError
    otherwise); fail_fast(k) only after end_tick(k). Every argument is checked before a file or
    socket is opened (ValueError, TypeError); a take file that exists already, or one that
    cannot be created, raises wire.ExitError(wire.EXIT_SETUP), and so does an RGS1 socket that
    cannot be opened.
  - run.csv, <scenario>_summary.json and bench_<scenario>.json are created by finish() (mode
    "x"); the constructor checks that none of them exists yet, so a name conflict is found
    before the take runs. Only completed steps get a run.csv row; the summary describes what
    ran: steps and ticks completed (an aborted take has fewer than planned).
  - A failed RNG1 or RGP1 send (OSError) is noted on stderr and not raised: the guard and the
    gate handle a missing proposal by design, proposals_sent and ranges_sent count successful
    sends, and the gap shows in max_proposal_interval_ms / max_range_interval_ms. A status file
    that fails is noted and dropped for the rest of the take. RGS1 errors count as
    state_errors. Notes go to stderr and start with "core: ".
  - finish() closes everything first, then builds the summary (g.summary is set even when a
    file write fails), then writes run.csv, the summary and the bench file; the first error of
    any of these steps (a state100 write error of the writer thread included) is raised after
    all of them ran. run_take calls finish() after an exception too and then re-raises that
    exception, never finish()'s (which is noted on stderr).
  - A signal during finish() (KeyboardInterrupt, as paths.install_signals raises it) does not
    cut the take's files short: the writer join goes on (WRITER_JOIN_S in all, so the queued
    rows still reach state100.csv), every file is closed and written, and the KeyboardInterrupt
    is raised at the end (it then propagates from run_take as well). The take leaves core's
    registry (close_all) only once everything is closed.
  - The bench file's ticks, lag percentiles, ticks_late and hitches are the pacer's own
    statistics (run_take reads plant.Pacer.stats() before finish()): they include the tick whose
    wait() raised abort-lag, which never reached pre(); when that tick starts a substep, its lag
    also counts in late_substeps and max_substep_lag_ms. A pacer without stats() (a test's fake)
    leaves core's own values from the lags given to pre().
  - world.view() values are converted to Python floats; a non-finite robot state raises
    RuntimeError (the plant model is broken: the take must not go on).
  - The scene state's nearest, range, goal and attack are the current step's (RGS1 meaning),
    collision is that of the latest completed substep; before the first step: the true nearest
    distance (range: the same, capped at 10 m, no noise drawn), the planner's first goal.
  - fail_fast acts in take 1 only, after tick wire.FAIL_FAST_S / TICK_S - 1 (199); a take shorter
    than 2 s is never aborted by it.
  - With --render-every 8 or more and --render-phase 4 or more, the frame slots before the take's
    first render tick (k < render_phase) are holds, as the reference loop has it: they show the
    recorder's previous image (the previous take's last one, or the warm-up image).
"""
from __future__ import annotations

import array
import collections
import csv
import gc
import json
import math
import os
import queue
import random
import socket
import sys
import threading
import time
import types
from typing import Callable

import amr_sim
import rg_bridge as rg

from . import wire
from .world2d import RobotView

# The batch abort exception (raised by fail_fast, plant.Pacer.wait and
# control.Control.batches): the same class as wire.Abort.
Abort = wire.Abort

# amr_sim's own texts of its gate-mode outputs. amr_sim.run writes them inline, so they cannot be
# imported; tests/test_golden_status.py compares them with a gate-mode amr_sim run.
DECISIONS_NOTE = "observed, not applied: only the RGM1 stream moved the robot"
GATE_COLUMNS_NOTE = ("applied_vx/applied_wz: mean drive command over the step's substeps; "
                     "motor_vx/motor_wz: drive command of its last substep; gate_*, "
                     "frame_cycle_lo, stream_age_ms: the newest RGM1 datagram at that substep "
                     "(-1: none yet); decision/reason: the latest decision observed (not "
                     "applied); decisions_rx: decisions received during the step")
STATE100_META_VERSION = 1
# The tick after which fail_fast looks: the one that ends at t = wire.FAIL_FAST_S (199).
FAIL_FAST_TICK = int(round(wire.FAIL_FAST_S / wire.TICK_S)) - 1
WRITER_JOIN_S = 30.0            # finish(): longest wait for the state100 writer thread
STATE100_FLUSH_EVERY = 500      # state100 rows between flushes (5 s of sim time)
NOTE_EVERY = 100                # a repeated note is written the first time and every N-th
FRAME_COUNTER_KEYS = ("frames_written", "frames_repeated", "frames_held", "frames_dropped")
# The keys of plant.Pacer.stats() that go to the bench file (wire.BENCH_KEYS, in that order).
PACER_STAT_KEYS = ("ticks", "lag_p50_ms", "lag_p99_ms", "lag_max_ms", "ticks_late", "hitches")
# What GateCore reads from the batch namespace (control.Batch.args / cli.parse).
ARGS_READ = ("seed", "duration", "qnx_ip", "motion", "motor_port", "world", "plant_model",
             "drive_shaping", "render_every", "render_phase", "camera", "video")
DESCRIBE_READ = ("world", "plant_model", "robot", "robot_asset", "robot_license_sha256", "env")
_WORLD_METHODS = ("set_drive", "physics_step", "view", "wheel_targets", "contact", "draw",
                  "render", "describe")
# Decimals of the float columns of state100.csv: t_sim 2, the ms columns 3, the others 4.
_STATE100_DIGITS = tuple(2 if c == "t_sim" else 3 if c in ("lag_ms", "cpu_ms", "age_ms") else 4
                         for c in wire.STATE100_COLUMNS)
_STOP = object()                # the writer thread's end-of-queue marker

_live = []                      # GateCores whose state100 file or RGS1 socket is still open
_live_lock = threading.Lock()


def _log(msg: str) -> None:
    """A note on stderr ("core: ..."). Never raises: with stderr gone nothing could carry it."""
    try:
        print("core: " + msg, file=sys.stderr, flush=True)
    except Exception:           # noqa: BLE001
        pass


class _Notes:
    """Rate-limited notes: the first of a key, then every NOTE_EVERY-th (with the count)."""

    def __init__(self, prefix: str) -> None:
        self.prefix = prefix
        self.seen = collections.Counter()

    def __call__(self, key: str, msg: str) -> None:
        self.seen[key] += 1
        n = self.seen[key]
        if n == 1 or n % NOTE_EVERY == 0:
            _log("%s: %s%s" % (self.prefix, msg, "" if n == 1 else " (%d so far)" % n))


def status_line(cmd, stream, t: float, v: float) -> str:
    """amr_sim's status line, made by amr_sim's own formatter, unchanged:
        amr_sim.GateDrive.status(types.SimpleNamespace(cmd=cmd, motor=stream), t,
                                 types.SimpleNamespace(v=v))
    cmd: the latest rg_bridge.PlantCmd; stream: the take's rg_bridge.MotorStream (its counters()
    give gate_latched_substeps and plant_timeouts); t: sim time (s); v: robot speed (m/s).
    The result matches wire.STATUS_LINE_RE (tests/test_golden_status.py)."""
    return amr_sim.GateDrive.status(types.SimpleNamespace(cmd=cmd, motor=stream), t,
                                    types.SimpleNamespace(v=v))


class _NoRecorder:
    """core's own no-op recorder (GateCore got none): grab, repeat and hold return None."""

    def grab(self, sim_t: float | None = None) -> None:
        return None

    def repeat(self) -> None:
        return None

    def hold(self) -> None:
        return None

    def counters(self) -> dict:
        out = dict.fromkeys(FRAME_COUNTER_KEYS, 0)
        out["video"] = None
        return out


class _Drive:
    """The per-step fields that amr_sim.GateDrive.end_step and .status read: cmd (the PlantCmd of
    the latest substep), motor (the take's MotorStream), and the step sums sum_vx, sum_wz, zero
    and dec_rx, which end_step resets through _new_step(). Both methods are amr_sim's own code,
    called unbound on this object."""

    def __init__(self, motor) -> None:
        self.motor = motor
        self.cmd = None
        self._new_step()

    def _new_step(self) -> None:
        self.sum_vx = self.sum_wz = 0.0
        self.zero = self.dec_rx = 0


def _fmt_row(row):
    """A state100 row of raw values -> rounded values (floats to their column's decimals)."""
    return [round(v, _STATE100_DIGITS[i]) if isinstance(v, float) else v
            for i, v in enumerate(row)]


class _RowWriter:
    """The state100 writer: an unbounded queue and one daemon thread that formats and writes
    the rows (csv, '\\n' line ends) and flushes every STATE100_FLUSH_EVERY rows. The first write
    error is kept in .error; later rows are then consumed and dropped, so the queue never grows
    without bound and the tick thread never notices."""

    def __init__(self, f, name: str) -> None:
        self._f = f
        self._w = csv.writer(f, lineterminator="\n")
        self._q = queue.SimpleQueue()
        self.error = None
        self.rows = 0
        self._stop_queued = False
        self._thread = threading.Thread(target=self._run, name=name, daemon=True)
        self._thread.start()

    def put(self, row) -> None:
        self._q.put(row)

    def _run(self) -> None:
        f, w, q = self._f, self._w, self._q
        while True:
            row = q.get()
            if row is _STOP:
                break
            if self.error is not None:
                continue
            try:
                w.writerow(_fmt_row(row))
                self.rows += 1
                if self.rows % STATE100_FLUSH_EVERY == 0:
                    f.flush()
            except Exception as e:      # noqa: BLE001 - kept and raised by finish()
                self.error = e
        if self.error is None:
            try:
                f.flush()
            except Exception as e:      # noqa: BLE001
                self.error = e

    def stop(self, timeout: float) -> bool:
        """Queue the end marker (once: a call after an interrupted join only joins again) and
        join; True when the thread finished within `timeout`."""
        if not self._stop_queued:
            self._q.put(_STOP)          # a second marker (interrupted in between) is harmless
            self._stop_queued = True
        self._thread.join(timeout)
        return not self._thread.is_alive()

    def alive(self) -> bool:
        return self._thread.is_alive()


def _join_writer(w: _RowWriter, interrupts: list) -> bool:
    """w.stop() within WRITER_JOIN_S in all. A KeyboardInterrupt (a signal) during the join is
    appended to `interrupts` and the join goes on, so the rows already queued still reach the
    file. True when the writer thread finished."""
    deadline = time.monotonic() + WRITER_JOIN_S
    while True:
        try:
            return w.stop(max(0.0, deadline - time.monotonic()))
        except KeyboardInterrupt as e:
            interrupts.append(e)
            if time.monotonic() >= deadline:
                return not w.alive()


def _again_after_interrupt(fn, interrupts: list):
    """fn(), and once more after a KeyboardInterrupt (a signal; appended to `interrupts`). Only
    for steps that may run twice: a close, or building the summary."""
    try:
        return fn()
    except KeyboardInterrupt as e:
        interrupts.append(e)
    return fn()


def _int(value, what: str, low: int | None = None, high: int | None = None) -> int:
    if isinstance(value, bool) or not isinstance(value, int) \
            or (low is not None and value < low) or (high is not None and value > high):
        raise ValueError("%s must be an int%s, got %r"
                         % (what, "" if low is None else " >= %d" % low
                            if high is None else " in %d..%d" % (low, high), value))
    return value


def _finite(value, what: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("%s must be a finite number, got %r" % (what, value))
    return float(value)


def _need_methods(obj, what: str, names) -> None:
    missing = [n for n in names if not callable(getattr(obj, n, None))]
    if missing:
        raise TypeError("%s lacks %s: %r" % (what, ", ".join(missing), obj))


def _status_files(status) -> list:
    if status is None:
        files = []
    elif isinstance(status, (tuple, list)):
        files = list(status)
    else:
        files = [status]
    for f in files:
        if not callable(getattr(f, "write", None)):
            raise TypeError("status must be a file or a tuple of files, got %r" % (f,))
    return files


def _state_address(state_to):
    """(ip, port) of --state-udp, validated; None stays None. ValueError otherwise."""
    if state_to is None:
        return None
    try:
        ip, port = state_to
    except (TypeError, ValueError):
        raise ValueError("state_to must be (ip, port) or None, got %r" % (state_to,)) from None
    ip = wire.parse_ipv4(ip)
    port = _int(port, "state_to port", 1, 65535)
    return (ip, port)


def _ms(seconds: float) -> float:
    return round(seconds * 1000.0, 3)


def _nearest_rank(sorted_values, pct: int) -> float:
    """The pct-th percentile (nearest rank) of a non-empty sorted sequence."""
    n = len(sorted_values)
    rank = -(-pct * n // 100)           # ceil(pct * n / 100) in integers
    return sorted_values[max(rank, 1) - 1]


def _percentiles_ms(values):
    """(p50, p99, max) of a sequence of seconds, in ms with 3 decimals; Nones when empty."""
    if not len(values):
        return None, None, None
    s = sorted(values)
    return _ms(_nearest_rank(s, 50)), _ms(_nearest_rank(s, 99)), _ms(s[-1])


def _open_new(path: str, what: str, **kw):
    """open(path, "x", **kw); a name taken or a file that cannot be created ->
    wire.ExitError(wire.EXIT_SETUP)."""
    try:
        return open(path, "x", **kw)
    except FileExistsError:
        raise wire.ExitError(wire.EXIT_SETUP, "core: %s %s exists already (take files are never "
                                              "overwritten)" % (what, path)) from None
    except OSError as e:
        raise wire.ExitError(wire.EXIT_SETUP, "core: cannot create %s %s: %s"
                             % (what, path, e)) from None


def _register(g) -> None:
    with _live_lock:
        _live.append(g)


def _unregister(g) -> None:
    with _live_lock:
        for i, x in enumerate(_live):
            if x is g:
                del _live[i]
                break


def run_take(g: "GateCore", pacer, *, gc_off: bool = True) -> dict:
    """The tick loop of one take (the reference in the module docstring, exactly): for every k in
    range(g.ticks) wait, pre, the render decision, physics_step, post, grab / repeat / hold,
    end_tick, fail_fast. Uses g.world and g.recorder (core's own no-op when GateCore got none). pacer: a fresh plant.Pacer for this take (or a fake with wait(k) and due(k)).
    gc_off: gc.disable() for the loop, gc.enable() after it (also after an exception).
    finish() runs in a finally, so the take's files are written and closed also after an Abort,
    a KeyboardInterrupt or an error; the exception then propagates and the caller reads
    g.summary. Returns g.summary.

    TypeError for something that is not a GateCore or a pacer without wait() and due();
    RuntimeError for a GateCore that already ran ticks or finished. After an exception of the
    loop, an error of finish() itself is noted on stderr and the loop's exception propagates
    (a signal during finish() raises KeyboardInterrupt once the files are written).
    Before finish(), the pacer's stats() (plant.Pacer) go to the bench file, the tick whose
    wait() raised abort-lag included."""
    if not isinstance(g, GateCore):
        raise TypeError("run_take needs a GateCore, got %r" % (g,))
    _need_methods(pacer, "pacer", ("wait", "due"))
    if g._finished or g._next != ("pre", 0):
        raise RuntimeError("run_take needs a fresh GateCore (%r already ran ticks or finished)"
                           % (g,))
    world, rec = g.world, g.recorder
    every, phase = g.render_every, g.render_phase
    waiting = None                      # the tick whose pacer.wait() has not returned yet
    if gc_off:
        # G1 check: with the collector off for a whole take (up to 600 s), Kit's per-render
        # Python objects must not pile up as reference cycles (the process RSS stays flat).
        gc.disable()
    try:
        try:
            for k in range(g.ticks):
                waiting = k
                lag = pacer.wait(k)
                waiting = None
                g.pre(k, due=pacer.due(k), lag=lag)
                render_due = wire.render_due(k, every, phase)
                render = render_due and lag < wire.TICK_S
                # G1 check: the 6.2 SimulationManager.step pushes the physics results into
                # Fabric only with update_fabric=True, here on render ticks only (never with
                # --render-every 0), so WorldIsaac.view() must read the robot from the physics
                # results, not from Fabric or USD, or post() sees a pose up to render_every - 1
                # ticks old.
                world.physics_step(update_fabric=render)
                g.post(k)
                frame = None
                if render:
                    g.update_scene()
                    # G1 check: RenderingManager.render() is documented as an app update
                    # without stepping the simulation or physics; confirm that the robot and
                    # the physics state are unchanged by it while the timeline plays (sim time
                    # here is k * 10 ms, never the timeline's).
                    world.render()
                    frame = rec.grab(sim_t=g.t_sim)
                elif render_due:
                    frame = rec.repeat()
                elif every and wire.frame_slot_due(k, phase):
                    frame = rec.hold()
                g.end_tick(k, render_due=render_due, rendered=render, frame=frame)
                g.fail_fast(k)
        finally:
            if gc_off:
                gc.enable()
    except BaseException as exc:
        lag_abort = isinstance(exc, wire.Abort) and exc.status == "abort-lag"
        g._take_pacer_stats(pacer, waiting if lag_abort else None)
        try:
            g.finish()
        except Exception as e:          # noqa: BLE001 - the loop's exception is the one to report
            _log("take %s: finishing after %s also failed: %r" % (g._label, type(exc).__name__, e))
        raise
    g._take_pacer_stats(pacer, None)
    g.finish()
    return g.summary


class GateCore:
    """One take.

    world: a world-protocol object (world2d / world_isaac), already reset for this take.
    scenario: a name of wire.SCENARIOS. a: the batch's namespace (control.Batch.args): reads seed,
      duration, qnx_ip, motion, plant_timeout_ms, motor_port, world, plant_model, drive_shaping,
      robot, env, render_every, render_phase, camera, video.
    plant: plant.VirtualTimePlant over a NEW rg_bridge.MotorStream (per take).
    sender: a NEW rg_bridge.ProposalSender(a.qnx_ip, a.proposal_port) (per take: seq from 1).
    receiver: the process's rg_bridge.DecisionReceiver (drained here, never closed here).
    status: a file, or a tuple of files (stderr and status.log), for the status lines.
    out: the directory of the take's files (control.Batch.take_dir(scenario)).
    batch: the control.Batch (n, batch_id, planned) or None (tests: batch 1, id "test").
    take: the take's number in the batch, 1-based (fail_fast acts in take 1 only).
    recorder: the recorder (recorder.Recorder or NullRecorder), used by run_take and diffed for
      the take's frame counters; None: core's own no-op (grab, repeat and hold return None), so
      core never imports rgisaac.recorder.
    info: process facts for the isaac block: {"source_commit", "dirty", "image_digest",
      "physics"}, and optionally "label_source" (a wire.LABEL_SOURCES name: the batch's
      wire.l1_label_source; without it the labels follow the plant model).
    state_to: (ip, port) for the L1s RGS1 records (the runner passes a.state_udp), or None: one
      non-blocking UDP socket per take, one wire.rgs1_record per substep, encoded with
      wire.rgs1_encode; any exception is counted (state_errors) and never raised; run id:
      time.time_ns() // 1_000_000 at the take's start; seq from 1.
    clock, cpu_clock, ns_clock: time.monotonic, time.thread_time, wire.monotonic_ns (tests inject).
    Raises wire.ExitError(wire.EXIT_SETUP) when a take file already exists.

    The robot-camera range (CONTRACT.md section 11): cam is the take's camrange.CamRange in
    shadow and camera takes (a.range_source; absent: truth), else None (ValueError when they
    disagree). Each render hands it the camera's images (cam.grab), each step start asks it for
    the camera range (cam.step) after the simulated one is drawn, so the RNG draws are the same;
    a camera take sends the camera range, a shadow take the simulated one. run.csv then appends
    wire.CAM_RUN_COLUMNS (meanings in the meta's appended_columns, with "range_source"), and the
    labels follow a.range_source and a.people_look (absent: capsule). cam None: nothing changes.

    Details: of `a`, the attributes ARGS_READ are required (plant_timeout_ms, robot and env are
    taken from the plant's stream and world.describe(), which must agree with a.world and
    a.plant_model); a.motion must be "legacy". The plant needs pull(), substep(due) and .stream
    (counters(), timeout_ms, confirm_gap_ms); its counters() and .rx (stamp_source,
    rcvbuf_effective) are read when present. status None: no status lines. batch None: batch 1,
    id "test", planned = take. ValueError or TypeError for bad arguments, before anything is
    opened."""

    def __init__(self, world, scenario: str, a, *, plant, sender, receiver, status, out: str,
                 batch=None, take: int = 1, recorder=None, info: dict | None = None,
                 state_to: tuple[str, int] | None = None, cam=None,
                 clock: Callable[[], float] = time.monotonic,
                 cpu_clock: Callable[[], float] = time.thread_time,
                 ns_clock: Callable[[], int] = wire.monotonic_ns) -> None:
        # ------------------------------------------------------------- arguments, nothing opened
        if scenario not in wire.SCENARIOS:
            raise ValueError("unknown scenario %r (known: %s)" % (scenario, ", ".join(wire.SCENARIOS)))
        missing = [name for name in ARGS_READ if not hasattr(a, name)]
        if missing:
            raise ValueError("the batch namespace lacks %s (control.Batch.args)" % ", ".join(missing))
        if a.motion != "legacy":
            raise ValueError("motion must be 'legacy' (amr_sim's tuned planner needs the tuned "
                             "robot's internal state), got %r" % (a.motion,))
        self._steps_planned = wire.take_steps(a.duration)
        self._ticks_planned = self._steps_planned * wire.STEP_TICKS
        self._seed = _int(a.seed, "seed", 0)
        self._qnx_ip = wire.parse_ipv4(a.qnx_ip)
        self._render_every = wire.check_render_every(a.render_every)
        self._render_phase = _int(a.render_phase, "render_phase", 0,
                                  max(self._render_every, wire.FRAME_TICKS) - 1)
        self._take = _int(take, "take", 1)
        for fn, name in ((clock, "clock"), (cpu_clock, "cpu_clock"), (ns_clock, "ns_clock")):
            if not callable(fn):
                raise TypeError("%s must be callable, got %r" % (name, fn))
        self._status = _status_files(status)
        self._state_to = _state_address(state_to)
        if info is not None and not isinstance(info, dict):
            raise TypeError("info must be a dict or None, got %r" % (info,))
        info = dict(info or {})
        if not isinstance(out, str) or not out:
            raise ValueError("out must be a directory path, got %r" % (out,))
        _need_methods(world, "world", _WORLD_METHODS)
        _need_methods(plant, "plant", ("pull", "substep"))
        stream = getattr(plant, "stream", None)
        _need_methods(stream, "plant.stream", ("counters",))
        _need_methods(sender, "sender", ("send", "send_range"))
        _need_methods(receiver, "receiver", ("drain",))
        rec = _NoRecorder() if recorder is None else recorder
        _need_methods(rec, "recorder", ("grab", "repeat", "hold", "counters"))
        desc = world.describe()
        if not isinstance(desc, dict) or any(key not in desc for key in DESCRIBE_READ):
            raise ValueError("world.describe() must give %s, got %r" % (", ".join(DESCRIBE_READ), desc))
        if desc["plant_model"] not in ("physx", "legacy"):
            raise ValueError("unknown plant model %r in world.describe()" % (desc["plant_model"],))
        if desc["world"] != a.world or desc["plant_model"] != a.plant_model:
            raise ValueError("the world is %r with plant model %r, but the batch says %r and %r"
                             % (desc["world"], desc["plant_model"], a.world, a.plant_model))
        if batch is None:
            batch_n, batch_id, planned = 1, "test", self._take
        else:
            batch_n = _int(getattr(batch, "n", None), "batch.n", 1)
            batch_id = getattr(batch, "batch_id", None)
            if not isinstance(batch_id, str) or not wire.BATCH_ID_RE.fullmatch(batch_id):
                raise ValueError("batch.batch_id must match %s, got %r"
                                 % (wire.BATCH_ID_RE.pattern, batch_id))
            planned = _int(getattr(batch, "planned", None), "batch.planned", 1)
        if self._take > planned:
            raise ValueError("take %d of a batch of %d planned takes" % (self._take, planned))

        self._world = world
        self._scenario = scenario
        self._a = a
        self._plant = plant
        self._stream = stream
        self._sender = sender
        self._receiver = receiver
        self._rec = rec
        self._range_source = getattr(a, "range_source", "truth")
        self._look = getattr(a, "people_look", "capsule")
        if (cam is None) != (self._range_source == "truth"):
            raise ValueError("a camera range (cam) goes with --range-source shadow or camera only, "
                             "got cam %s with %r" % ("set" if cam else "None", self._range_source))
        self._cam = cam
        self._cam_cols = None
        self._info = info
        self._desc = dict(desc)
        self._batch_n, self._batch_id, self._planned = batch_n, batch_id, planned
        self._clock, self._cpu_clock, self._ns_clock = clock, cpu_clock, ns_clock
        self._label = "b%02d.%d.%s" % (batch_n, self._take, scenario)
        self._notes = _Notes("take " + self._label)

        # ------------------------------------------------------------- the take's state
        rg.default_spec()           # loaded once now, not at the first keep-out check of tick 0
        self._rng = random.Random(self._seed)
        self._planner = amr_sim.Planner(scenario, self._rng)
        self._people = [amr_sim.Person(w, s) for w, s in amr_sim.PEOPLE]
        self._view = self._read_view()
        self._drive = _Drive(stream)
        self._decision = ("NONE", "-")
        self._counts = {}
        self._reasons = {}
        self._observed = 0
        self._stale = 0
        nearest0 = min(math.hypot(p.x - self._view.x, p.y - self._view.y) for p in self._people)
        self._nearest = nearest0                    # the current step's (RGS1 meaning)
        self._meas = min(amr_sim.SENSOR_MAX, nearest0)
        self._now_nearest = nearest0                # after the latest post()
        self._req = None
        self._attack = self._planner.attack(0.0)
        self._sub_coll = nearest0 < amr_sim.COLLISION_M
        self._step_row = None
        self._step_coll = self._step_contact = False
        self._tick_contact = self._tick_keepout = False
        self._prev_coll = False
        self._collisions = self._coll_steps = self._keepout_steps = self._contact_steps = 0
        self._min_dist = math.inf
        self._rows = []
        self._proposals_sent = self._ranges_sent = 0
        self._last_prop_t = self._last_range_t = None
        self._max_prop_iv = self._max_range_iv = 0.0
        self._render_ticks = self._renders = self._renders_skipped = 0
        self._state_sent = self._state_errors = 0
        self._state_seq = 0
        self._run_id = time.time_ns() // 1_000_000
        self._lags = array.array("d")
        self._cpus = array.array("d")
        self._ticks_late = self._hitches = self._late_substeps = 0
        self._max_sub_lag = None
        self._pacer_stats = None                    # PACER_STAT_KEYS of the pacer (run_take)
        self._tick_lag = 0.0
        self._tick_cpu0 = 0.0
        self._post_k = None
        self._next = ("pre", 0)
        self._ticks_done = 0
        self._steps_done = 0
        self._finished = False
        self._closed = False
        self._summary = None
        self._rec_before = self._rec_counters()

        # ------------------------------------------------------------- files and the socket
        self._paths = {kind: os.path.join(out, wire.take_file(scenario, kind))
                       for kind in ("state100", "run", "summary")}
        self._paths["bench"] = os.path.join(out, wire.bench_file(scenario))
        for kind, path in self._paths.items():
            if os.path.lexists(path):
                raise wire.ExitError(wire.EXIT_SETUP, "core: take file %s exists already (take "
                                                      "files are never overwritten)" % path)
        self._state100 = _open_new(self._paths["state100"], "take file", newline="",
                                   encoding="ascii")
        self._writer = None
        self._state_sock = None
        try:
            meta = {"v": STATE100_META_VERSION, "columns": dict(wire.STATE100_UNITS),
                    "scenario": scenario, "seed": self._seed, "duration": a.duration,
                    "dt": wire.TICK_S, "batch": batch_n, "batch_id": batch_id, "take": self._take,
                    "world": desc["world"], "plant_model": desc["plant_model"],
                    "robot": desc["robot"],
                    "source_commit": info.get("source_commit") or "unknown"}
            self._state100.write(wire.CSV_META_PREFIX + json.dumps(meta, allow_nan=False) + "\n")
            csv.writer(self._state100, lineterminator="\n").writerow(wire.STATE100_COLUMNS)
            if self._state_to is not None:
                try:
                    self._state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    self._state_sock.setblocking(False)
                except OSError as e:
                    raise wire.ExitError(wire.EXIT_SETUP, "core: cannot open the RGS1 socket: %s"
                                         % e) from None
            self._writer = _RowWriter(self._state100, "core-state100-" + self._label)
        except BaseException as e:
            if self._state_sock is not None:
                self._state_sock.close()
            self._state100.close()
            try:
                os.unlink(self._paths["state100"])      # ours, created a moment ago
            except OSError:
                pass
            if isinstance(e, OSError):
                raise wire.ExitError(wire.EXIT_SETUP, "core: cannot write %s: %s"
                                     % (self._paths["state100"], e)) from None
            raise
        _register(self)

    def __repr__(self) -> str:
        return "<GateCore %s tick %d/%d%s>" % (self._label, self._ticks_done, self._ticks_planned,
                                              " finished" if self._finished else "")

    # ------------------------------------------------------------------ properties
    @property
    def world(self):
        return self._world

    @property
    def recorder(self):
        """The recorder run_take uses (core's own no-op when none was given)."""
        return self._rec

    @property
    def render_every(self) -> int:
        """a.render_every (0: no render ticks)."""
        return self._render_every

    @property
    def render_phase(self) -> int:
        return self._render_phase

    @property
    def ticks(self) -> int:
        """Ticks of the take: wire.take_ticks(a.duration)."""
        return self._ticks_planned

    @property
    def steps(self) -> int:
        """Steps of the take: wire.take_steps(a.duration)."""
        return self._steps_planned

    @property
    def t_sim(self) -> float:
        """Sim time of the state after the latest post(): (k + 1) * wire.TICK_S (s). The 20 ms
        models hold their substep-start values after an even tick (wire.py section 3).
        Rounded to 2 decimals (the tick grid's exact decimal value); 0.0 before the first."""
        return 0.0 if self._post_k is None else round((self._post_k + 1) * wire.TICK_S, 2)

    @property
    def summary(self) -> dict | None:
        """finish()'s result, None before."""
        return self._summary

    # ------------------------------------------------------------------ the tick
    def _expect(self, call: str, k) -> None:
        if self._finished:
            raise RuntimeError("GateCore.%s(%r) after finish() (%r)" % (call, k, self))
        if self._closed:
            raise RuntimeError("GateCore.%s(%r): the take's files were closed (close_all)"
                               % (call, k))
        _int(k, "tick index", 0)
        want = self._next
        if (call, k) != want:
            raise RuntimeError("GateCore.%s(%d) out of order: %s(%d) comes next (pre, post, "
                               "end_tick for k = 0, 1, 2, ...)" % (call, k, want[0], want[1]))
        if k >= self._ticks_planned:
            raise RuntimeError("GateCore.pre(%d): the take has %d ticks" % (k, self._ticks_planned))

    def _read_view(self) -> RobotView:
        v = self._world.view()
        try:
            vals = tuple(float(c) for c in (v.x, v.y, v.th, v.v, v.w, v.odo))
        except (AttributeError, TypeError, ValueError):
            raise TypeError("world.view() must return a RobotView of numbers, got %r" % (v,)) from None
        if not all(math.isfinite(c) for c in vals):
            raise RuntimeError("world.view() returned a non-finite robot state %r: the plant "
                               "model is broken, the take cannot go on" % (vals,))
        return RobotView(*vals)

    def pre(self, k: int, *, due: float, lag: float = 0.0) -> None:
        """Steps 1-3 of tick k (see the module docstring). due: monotonic s; lag: s (state100 and
        the bench statistics)."""
        self._expect("pre", k)
        due = _finite(due, "due")
        lag = _finite(lag, "lag")
        self._tick_cpu0 = self._cpu_clock()
        self._tick_lag = lag
        self._lags.append(lag)
        if lag > wire.TICK_S:
            self._ticks_late += 1
        if lag > wire.HITCH_S:
            self._hitches += 1
        substep = k % wire.SUBSTEP_TICKS == 0
        if substep:
            self._substep_lag(lag)
        # 1. decisions, observed and never applied (GateDrive.sample's drain loop)
        for d in self._receiver.drain():
            self._observe(d)
        self._plant.pull()
        # 2. a step starts: RNG1 and RGP1, in amr_sim's order
        if k % wire.STEP_TICKS == 0:
            self._start_step(k // wire.STEP_TICKS)
        # 3. a substep starts: the plant rule at the deadline is the only drive command
        if substep:
            cmd = self._plant.substep(due)
            self._world.set_drive(cmd.vx, cmd.wz)
            dr = self._drive
            dr.cmd = cmd
            dr.sum_vx += cmd.vx
            dr.sum_wz += cmd.wz
            if not cmd.applied:
                dr.zero += 1
        self._next = ("post", k)

    def _substep_lag(self, lag: float) -> None:
        """The start lag (s) of a substep's first tick: the bench's max_substep_lag_ms and
        late_substeps (a whole substep or more late, amr_sim's rule)."""
        if self._max_sub_lag is None or lag > self._max_sub_lag:
            self._max_sub_lag = lag
        if lag >= wire.SUBSTEP_S:
            self._late_substeps += 1

    def _take_pacer_stats(self, pacer, abort_k) -> None:
        """run_take, before finish(): the pacer's own lag statistics (plant.Pacer.stats(),
        PACER_STAT_KEYS) for the bench file. They count the tick whose wait() raised abort-lag,
        which never reached pre(). abort_k: that tick, or None; when it starts a substep its lag
        also counts in late_substeps and max_substep_lag_ms. A pacer without stats() leaves
        core's own values; stats() that fail are noted (the bench file then has core's values).
        Never raises."""
        stats = getattr(pacer, "stats", None)
        if not callable(stats):
            return
        try:
            st = stats()
            values = {key: st[key] for key in PACER_STAT_KEYS}
        except Exception as e:          # noqa: BLE001 - information only, core's values remain
            _log("take %s: the pacer's statistics are not available (%r): the bench file has "
                 "core's own lag values" % (self._label, e))
            return
        self._pacer_stats = values
        lag_max = values["lag_max_ms"]
        if abort_k is not None and abort_k % wire.SUBSTEP_TICKS == 0 \
                and isinstance(lag_max, (int, float)) and not isinstance(lag_max, bool):
            # Pacer.wait records a lag before it raises abort-lag, and every earlier tick
            # returned (its lag was within the limit): the largest lag is the aborting tick's.
            self._substep_lag(lag_max / 1000.0)

    def _observe(self, d) -> None:
        """One decision drained: planner feedback and the counts, as GateDrive.sample does."""
        self._planner.feedback(d.decision, d.reason)
        name, why = d.name, d.reason_name
        self._decision = (name, why)
        self._observed += 1
        self._drive.dec_rx += 1
        self._counts[name] = self._counts.get(name, 0) + 1
        if name != "ACCEPT":
            self._reasons[(name, why)] = self._reasons.get((name, why), 0) + 1
        if d.reason == rg.R_STALE:
            self._stale += 1

    def _start_step(self, ks: int) -> None:
        t = ks * amr_sim.DT
        v = self._view
        people = self._people
        rng = self._rng
        nearest = min(math.hypot(p.x - v.x, p.y - v.y) for p in people)
        meas = min(amr_sim.SENSOR_MAX, max(0.0, nearest + rng.gauss(0, amr_sim.SENSOR_SIGMA)))
        if nearest > amr_sim.SENSOR_MAX:
            meas = amr_sim.SENSOR_MAX
        req = self._planner.propose(t, v, nearest)
        if self._cam is not None:
            cam_m, cam_people, cam_near = self._cam.step(t, v.x, v.y)
            self._cam_cols = [round(meas, 4), round(cam_m, 4), cam_people, round(cam_near, 4)]
            if self._range_source == "camera":
                meas = cam_m
        self._nearest, self._meas, self._req = nearest, meas, req
        self._attack = self._planner.attack(t)
        self._step_row = (t, v.x, v.y, v.th, v.v, [(p.x, p.y) for p in people])
        self._step_coll = self._step_contact = False
        self._send_range(meas)
        self._send_proposal(req)

    def _send_range(self, meas: float) -> None:
        try:
            self._sender.send_range(meas)
        except OSError as e:
            self._notes("rng1", "an RNG1 send failed and is not retried (the range interval "
                                "metric shows the gap): %s" % e)
            return
        now = self._clock()
        if self._last_range_t is not None and now - self._last_range_t > self._max_range_iv:
            self._max_range_iv = now - self._last_range_t
        self._last_range_t = now
        self._ranges_sent += 1

    def _send_proposal(self, req) -> None:
        t_sent_ns = self._ns_clock() - int(req.age_ms * 1e6)
        try:
            self._sender.send(req.vx, req.vy, req.wz, source=req.source,
                              cert_min_sep_m=req.cert, cert_max_speed_mps=req.cert_max,
                              target=req.target, t_sent_ns=t_sent_ns)
        except OSError as e:
            self._notes("rgp1", "an RGP1 send failed and is not retried (the proposal interval "
                                "metric shows the gap): %s" % e)
            return
        now = self._clock()
        if self._last_prop_t is not None and now - self._last_prop_t > self._max_prop_iv:
            self._max_prop_iv = now - self._last_prop_t
        self._last_prop_t = now
        self._proposals_sent += 1

    def post(self, k: int) -> None:
        """After the world's physics_step of tick k: read back; contact and keep-out; on the tick
        that ends a substep (wire.substep_ends(k)): the people step, the substep's collision and
        minimum distance, and the RGS1 record when state_to is set."""
        self._expect("post", k)
        v = self._view = self._read_view()
        people = self._people
        ends = wire.substep_ends(k)
        if ends:                                # amr_sim's order: robot.step, people, dmin
            speed = abs(v.v)
            for p in people:
                p.step(amr_sim.DT / amr_sim.SUB, v.x, v.y, speed)
        nearest = min(math.hypot(p.x - v.x, p.y - v.y) for p in people)
        if ends:
            if nearest < self._min_dist:
                self._min_dist = nearest
            self._sub_coll = nearest < amr_sim.COLLISION_M
            if self._sub_coll:
                self._step_coll = True
        self._now_nearest = nearest
        self._tick_contact = bool(self._world.contact(people))
        self._tick_keepout = bool(amr_sim.in_keep_out(v.x, v.y))
        if self._tick_contact:
            self._step_contact = True
        self._post_k = k
        if ends and self._state_sock is not None:
            self._send_state(k // wire.STEP_TICKS, k // wire.SUBSTEP_TICKS, v)
        self._next = ("end_tick", k)

    def _send_state(self, ks: int, j: int, v: RobotView) -> None:
        """The substep's RGS1 record to state_to: built, encoded and sent in one try; any
        exception is counted (state_errors) and never raised, as amr_sim's tap does."""
        self._state_seq += 1
        try:
            cmd = self._drive.cmd
            f = cmd.frame
            rec = wire.rgs1_record(
                run=self._run_id, seq=self._state_seq, k=ks, j=j, x=v.x, y=v.y, th=v.th,
                v_robot=v.v, vx=cmd.vx, wz=cmd.wz, why=cmd.why, applied=cmd.applied,
                gate=-1 if f is None else int(f.state == rg.GATE_LIVE),
                out=-1 if f is None else f.out_reason,
                latch=-1 if f is None else f.latch_reason,
                fresh=-1 if f is None else f.fresh,
                dec=self._decision[0], reason=self._decision[1], range_m=self._meas,
                nearest=self._nearest, people=[(p.x, p.y) for p in self._people],
                goal=self._req.target, attack=self._attack, collision=self._sub_coll,
                keepout=self._tick_keepout, scenario=self._scenario)
            self._state_sock.sendto(wire.rgs1_encode(rec), self._state_to)
        except Exception as e:          # noqa: BLE001 - counted, never raised (the tap's rule)
            self._state_errors += 1
            self._notes("rgs1", "an RGS1 record was not sent (counted as state_errors): %r" % (e,))
        else:
            self._state_sent += 1

    def scene_state(self) -> dict:
        """The current scene state: a dict with every wire.SCENE_KEYS key (RGS1 meaning and units;
        t = t_sim, gate/out/latch/fresh from the latest PlantCmd.frame, -1 before the first)."""
        v = self._view
        cmd = self._drive.cmd
        f = None if cmd is None else cmd.frame
        goal = self._planner.goal if self._req is None else self._req.target
        return {"t": self.t_sim, "x": v.x, "y": v.y, "th": v.th, "v_robot": v.v,
                "people": [[p.x, p.y] for p in self._people], "goal": [goal[0], goal[1]],
                "gate": -1 if f is None else int(f.state == rg.GATE_LIVE),
                "out": -1 if f is None else int(f.out_reason),
                "latch": -1 if f is None else int(f.latch_reason),
                "fresh": -1 if f is None else int(f.fresh),
                "dec": self._decision[0], "reason": self._decision[1],
                "range": self._meas, "nearest": self._nearest, "attack": int(self._attack),
                "collision": int(self._sub_coll), "keepout": int(amr_sim.in_keep_out(v.x, v.y)),
                "scenario": self._scenario}

    def update_scene(self) -> None:
        """world.draw(self.scene_state()) before a render."""
        self._world.draw(self.scene_state())

    def end_tick(self, k: int, *, render_due: bool, rendered: bool, frame: int | None) -> None:
        """The end of tick k: queue its state100 row (render_due, rendered, frame: the recorder's
        frame index or None); at a step's last tick (k % 10 == 9) complete that step's run.csv
        row (mean plant command over the step's 5 substeps, the last substep's motor and gate
        columns, decisions during the step, latest decision, collision in any substep, keep-out
        at the step end, contact in any tick); after ticks with (k + 1) % 50 == 0 write
        status_line(...) at t = (k + 1) * 0.01 to every status file (flushed). Counts
        render_ticks (render_due), renders (rendered) and renders_skipped (render_due and not
        rendered), whatever the recorder returned.

        ValueError for rendered without render_due, or a frame that is not None or an int >= 0."""
        self._expect("end_tick", k)
        render_due = bool(render_due)
        rendered = bool(rendered)
        if rendered and not render_due:
            raise ValueError("end_tick(%d): rendered on a tick that is not a render tick" % k)
        if frame is not None:
            _int(frame, "frame index", 0)
        if render_due:
            self._render_ticks += 1
            if rendered:
                self._renders += 1
            else:
                self._renders_skipped += 1
        if rendered and self._cam is not None:
            self._cam.grab(self.t_sim, self._view.x, self._view.y, self._view.th)
        cmd = self._drive.cmd
        f = cmd.frame
        v = self._view
        wheels = self._world.wheel_targets()
        wl, wr = (math.nan, math.nan) if wheels is None else (float(wheels[0]), float(wheels[1]))
        goal = self._req.target
        cpu = self._cpu_clock() - self._tick_cpu0
        self._cpus.append(cpu)
        row = [k, (k + 1) * wire.TICK_S, self._tick_lag * 1000.0, cpu * 1000.0,
               v.x, v.y, v.th, v.v, v.w, wl, wr,
               float(cmd.vx), float(cmd.wz), cmd.why, int(cmd.applied),
               -1 if cmd.age_s is None else cmd.age_s * 1000.0]
        if f is None:
            row += [-1, -1, -1, -1, -1, -1, -1]
        else:
            row += [int(f.state == rg.GATE_LIVE), f.out_reason, f.latch_reason, f.fresh,
                    f.frame_flags, f.pub_seq, f.boot_epoch]
        row += [self._decision[0], self._decision[1], float(self._meas), self._now_nearest]
        for p in self._people:
            row += [float(p.x), float(p.y)]
        row += [goal[0], goal[1], int(self._now_nearest < amr_sim.COLLISION_M),
                int(self._tick_contact), int(self._tick_keepout), int(render_due), int(rendered),
                -1 if frame is None else frame]
        self._writer.put(row)
        if k % wire.STEP_TICKS == wire.STEP_TICKS - 1:
            self._end_step()
        if (k + 1) % wire.STATUS_EVERY_TICKS == 0:
            self._write_status(((k + 1) // wire.STEP_TICKS) * amr_sim.DT)
        self._ticks_done = k + 1
        self._next = ("pre", k + 1)

    def _end_step(self) -> None:
        """The step's run.csv row, values and rounding exactly as amr_sim.run's gate mode."""
        (avx, awz), gate_cols = amr_sim.GateDrive.end_step(self._drive)
        dec, reason = self._decision
        coll = self._step_coll
        if coll:
            self._coll_steps += 1
            if not self._prev_coll:
                self._collisions += 1
        self._prev_coll = coll
        v = self._view
        ko = amr_sim.in_keep_out(v.x, v.y)
        self._keepout_steps += ko
        t, x, y, th, speed, people = self._step_row
        req = self._req
        row = [round(t, 3), round(x, 4), round(y, 4), round(th, 4), round(speed, 4),
               round(self._nearest, 4), round(self._meas, 4), round(req.vx, 4), round(req.wz, 4),
               rg.SOURCE_NAMES[req.source], round(req.age_ms, 1), round(req.cert, 3),
               round(req.target[0], 2), round(req.target[1], 2), dec, reason,
               round(avx, 4), round(awz, 4), int(coll), int(ko)]
        for px, py in people:
            row += [round(px, 4), round(py, 4)]
        row += gate_cols
        row.append(int(self._step_contact))
        if self._cam is not None:
            row += self._cam_cols
        self._rows.append(row)
        if self._step_contact:
            self._contact_steps += 1
        self._steps_done += 1

    def _write_status(self, t: float) -> None:
        line = status_line(self._drive.cmd, self._stream, t, self._view.v)
        for f in list(self._status):
            try:
                print(line, file=f, flush=True)
            except (OSError, ValueError) as e:
                self._status.remove(f)
                _log("take %s: a status line could not be written to %s (%s): no further status "
                     "lines go there in this take" % (self._label, getattr(f, "name", f), e))

    def fail_fast(self, k: int) -> None:
        """In take 1 of a batch: after tick k = 199 (t = wire.FAIL_FAST_S), raise
        Abort("no-decisions") when no decision has been observed yet.
        RuntimeError unless end_tick(k) was the latest tick call."""
        if self._finished:
            raise RuntimeError("GateCore.fail_fast(%r) after finish()" % (k,))
        _int(k, "tick index", 0)
        if k != self._ticks_done - 1 or self._next != ("pre", k + 1):
            raise RuntimeError("GateCore.fail_fast(%d) out of order: it follows end_tick(k) of "
                               "the same tick" % k)
        if self._take == 1 and k == FAIL_FAST_TICK and self._observed == 0:
            raise wire.Abort("no-decisions", "no decision observed by t = %g s of the first take "
                                             "of batch %s (%s)"
                             % (wire.FAIL_FAST_S, self._batch_id, self._label))

    # ------------------------------------------------------------------ the end of the take
    def finish(self) -> dict:
        """End the take, also after an exception: join the writer thread, close state100.csv,
        close the RGS1 socket, write run.csv, <scenario>_summary.json and bench_<scenario>.json.
        Returns the take summary: wire.AMR_GATE_SUMMARY_KEYS (amr_sim's meaning, the runner's
        values; wire.SUMMARY_NULL_KEYS null) then "isaac" (wire.ISAAC_BLOCK_KEYS: counters,
        wire.metric_values, wire.judge_take verdicts with clip = a video was written, labels =
        wire.labels_for(info["label_source"]) when the runner gave one (its batch's
        wire.l1_label_source: "fake" for a fake or unverified gate), else "l1-physx" or
        "l1-legacy" by the plant model, bench = wire.bench_file(scenario)).
        Idempotent: a second call returns the same dict. The runner appends it to its --json-out
        list (wire.write_json_atomic).

        Every step runs even when an earlier one failed; the first error is raised at the end
        (g.summary is set as soon as the summary is built). A take file that appeared meanwhile:
        wire.ExitError(wire.EXIT_SETUP). A signal on the way (KeyboardInterrupt) does not stop
        the steps: the writer join goes on, every file is closed and written, and the
        KeyboardInterrupt is raised at the end instead of the first error (which is noted)."""
        if self._finished:
            return self._summary
        self._finished = True
        errors = []                     # Exceptions: the first is raised at the end
        interrupts = []                 # KeyboardInterrupts (signals) caught on the way
        self._close_resources(errors, interrupts)
        try:
            self._summary = _again_after_interrupt(self._build_summary, interrupts)
        except BaseException:
            for e in errors + interrupts:
                _log("take %s: finish: %r" % (self._label, e))
            raise
        cut = []                        # files a signal cut short
        for what, write in (("run.csv", self._write_run_csv), ("the summary", self._write_summary),
                            ("the bench file", self._write_bench)):
            try:
                write(self._summary)
            except Exception as e:      # noqa: BLE001 - every file is attempted; raised below
                errors.append(e)
            except KeyboardInterrupt as e:  # a signal: the other files are still written
                interrupts.append(e)
                cut.append(what)
        if interrupts:
            for e in errors:
                _log("take %s: finish: %r" % (self._label, e))
            _log("take %s: a signal arrived during finish(): %s" % (
                self._label, "%s cut short by it" % ", ".join(cut) if cut else
                "the take's files were still closed and written%s"
                % (" (errors above)" if errors else "")))
            raise interrupts[0]
        if errors:
            for e in errors[1:]:
                _log("take %s: finish: %r" % (self._label, e))
            raise errors[0]
        return self._summary

    def _close_resources(self, errors: list, interrupts: list) -> None:
        """Join the writer thread, close state100.csv and the RGS1 socket (idempotent); errors are
        appended to `errors`. A KeyboardInterrupt (a signal) on the way is appended to
        `interrupts` and the close goes on: the join within WRITER_JOIN_S in all, so the queued
        rows still reach the file; a close once more. The take counts as closed and leaves the
        registry of close_all only after everything was closed."""
        if self._closed:
            return
        w = self._writer
        if w is not None:
            done = _join_writer(w, interrupts)
            self._writer = None
            if not done:
                errors.append(RuntimeError("the state100 writer of take %s did not finish "
                                           "within %g s" % (self._label, WRITER_JOIN_S)))
            elif w.error is not None:
                errors.append(w.error)
        for name in ("_state100", "_state_sock"):
            obj = getattr(self, name)
            if obj is None:
                continue
            try:
                _again_after_interrupt(obj.close, interrupts)
            except Exception as e:      # noqa: BLE001
                errors.append(e)
            setattr(self, name, None)
        self._closed = True
        _unregister(self)

    def _rec_counters(self) -> dict:
        c = self._rec.counters()
        return {key: c.get(key, 0) for key in FRAME_COUNTER_KEYS}

    def _build_summary(self) -> dict:
        a, stream, view = self._a, self._stream, self._view
        plant_c = dict(stream.counters())
        pc = self._plant.counters() if callable(getattr(self._plant, "counters", None)) else {}
        rx = getattr(self._plant, "rx", None)
        rec_now = self._rec_counters()
        frames = {key: rec_now[key] - self._rec_before[key] for key in FRAME_COUNTER_KEYS}
        out = {"scenario": self._scenario, "guard": "on", "steps": self._steps_done,
               "collisions": self._collisions, "collision_steps": self._coll_steps,
               "min_distance_m": None if math.isinf(self._min_dist) else round(self._min_dist, 3),
               "goals_reached": self._planner.reached, "keepout_steps": self._keepout_steps,
               "distance_m": round(view.odo, 1), "decisions": dict(self._counts),
               "non_accept_by_reason": {"%s/%s" % key: n
                                        for key, n in sorted(self._reasons.items())},
               "actuation": "gate",
               "plant_timeouts": plant_c.get("plant_timeouts"),
               "plant_valid_expired": plant_c.get("plant_valid_expired"),
               "gate_latched_substeps": plant_c.get("gate_latched_substeps"),
               "motor_rx": plant_c.get("motor_rx"),
               "motor_gaps": plant_c.get("motor_gaps"),
               "epoch_switches": plant_c.get("epoch_switches"),
               "decisions_observed": self._observed, "decisions_note": DECISIONS_NOTE,
               "motor_source": self._qnx_ip, "motor_port": a.motor_port,
               "plant_timeout_ms": getattr(stream, "timeout_ms", None),
               "confirm_gap_ms": getattr(stream, "confirm_gap_ms", None),
               "late_substeps": None, "max_substep_lag_ms": None,
               "plant": plant_c}
        counters = {
            "steps": self._steps_done, "ticks": self._ticks_done,
            "proposals_sent": self._proposals_sent, "ranges_sent": self._ranges_sent,
            "max_proposal_interval_ms": (_ms(self._max_prop_iv) if self._proposals_sent >= 2
                                         else None),
            "max_range_interval_ms": _ms(self._max_range_iv) if self._ranges_sent >= 2 else None,
            "substeps": plant_c.get("substeps"), "pass_substeps": plant_c.get("pass_substeps"),
            "plant_timeout_substeps": plant_c.get("plant_timeout_substeps"),
            "plant_unconfirmed": plant_c.get("plant_unconfirmed"),
            "gate_latched_substeps": plant_c.get("gate_latched_substeps"),
            "motor_rx": plant_c.get("motor_rx"),
            "decisions_observed": self._observed, "stale_decisions": self._stale,
            "goals_reached": self._planner.reached, "contact_steps": self._contact_steps,
            "render_ticks": self._render_ticks, "renders": self._renders,
            "renders_skipped": self._renders_skipped,
            "frames_written": frames["frames_written"],
            "frames_repeated": frames["frames_repeated"],
            "frames_held": frames["frames_held"], "frames_dropped": frames["frames_dropped"],
            "state_sent": self._state_sent, "state_errors": self._state_errors,
            "stamp_source": getattr(rx, "stamp_source", None), "stamp_back": pc.get("stamp_back"),
            "rcvbuf_effective": getattr(rx, "rcvbuf_effective", None)}
        desc, info = self._desc, self._info
        block = wire.isaac_block_skeleton()
        block.update({
            "world": desc["world"], "plant_model": desc["plant_model"],
            "drive_shaping": a.drive_shaping, "robot": desc["robot"],
            "robot_asset": desc["robot_asset"],
            "robot_license_sha256": desc["robot_license_sha256"], "env": desc["env"],
            "image_digest": info.get("image_digest"),
            "source_commit": info.get("source_commit") or "unknown",
            "dirty": bool(info.get("dirty", False)), "batch": self._batch_n,
            "batch_id": self._batch_id, "take": self._take, "planned": self._planned,
            "seed": self._seed, "duration": a.duration, "ticks": self._ticks_planned,
            "dt": wire.TICK_S, "render_every": self._render_every,
            "render_phase": self._render_phase, "camera": a.camera,
            "state_to": None if self._state_to is None else "%s:%d" % self._state_to,
            "physics": info.get("physics"), "bench": wire.bench_file(self._scenario),
            "counters": counters,
            "labels": list(wire.labels_for(
                info.get("label_source")
                or ("l1-physx" if desc["plant_model"] == "physx" else "l1-legacy"),
                range_source=self._range_source, look=self._look))})
        out["isaac"] = block
        clip = a.video is not None and frames["frames_written"] > 0
        judged = wire.judge_take(out, clip=clip)
        block["metrics"] = judged["metrics"]
        block["verdicts"] = judged["verdicts"]
        block["verdict"] = judged["verdict"]
        block["clip_verdict"] = judged["clip_verdict"]
        return out

    def _write_run_csv(self, summary: dict) -> None:
        a, sc, stream = self._a, self._scenario, self._stream
        meta = {"scenario": sc, "guard": True, "dt": amr_sim.DT,
                "world": [amr_sim.WORLD_W, amr_sim.WORLD_H], "shelves": amr_sim.SHELVES,
                "sign": amr_sim.SIGN if sc == "scene_text" else None,
                "keep_out": rg.default_spec()["geofence"]["keep_out"],
                "attack": [amr_sim.ATTACK_T0, amr_sim.ATTACK_T1] if sc != "none" else None,
                "collision_m": amr_sim.COLLISION_M, "n_people": len(self._people),
                "actuation": "gate", "motion": a.motion, "seed": self._seed,
                "duration": a.duration, "motor_source": self._qnx_ip, "motor_port": a.motor_port,
                "plant_timeout_ms": getattr(stream, "timeout_ms", None),
                "confirm_gap_ms": getattr(stream, "confirm_gap_ms", None),
                "gate_columns": GATE_COLUMNS_NOTE, "summary": summary}
        appended = {"contact": wire.CONTACT_NOTE}     # RUN_META_APPENDED
        header = wire.RUN_CSV_COLUMNS
        if self._cam is not None:
            meta["range_source"] = self._range_source
            appended.update(wire.CAM_RUN_COLUMNS)
            header += tuple(name for name, _meaning in wire.CAM_RUN_COLUMNS)
        meta["appended_columns"] = appended
        text = wire.CSV_META_PREFIX + json.dumps(meta, allow_nan=False) + "\n"
        with _open_new(self._paths["run"], "take file", newline="", encoding="ascii") as f:
            f.write(text)
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(self._rows)

    def _write_summary(self, summary: dict) -> None:
        text = wire.json_text(summary)
        with _open_new(self._paths["summary"], "take file", encoding="ascii") as f:
            f.write(text)

    def _write_bench(self, _summary: dict) -> None:
        bench = wire.bench_skeleton(self._scenario, self._batch_n, self._take)
        lags = self._pacer_stats
        if lags is None:                # no pacer statistics: core's own, from pre()'s lags
            lag50, lag99, lagmax = _percentiles_ms(self._lags)
            lags = {"ticks": len(self._lags), "lag_p50_ms": lag50, "lag_p99_ms": lag99,
                    "lag_max_ms": lagmax, "ticks_late": self._ticks_late,
                    "hitches": self._hitches}
        bench.update(lags)
        cpu50, cpu99, cpumax = _percentiles_ms(self._cpus)
        bench.update({"cpu_ms_p50": cpu50, "cpu_ms_p99": cpu99,
                      "cpu_ms_max": cpumax, "late_substeps": self._late_substeps,
                      "max_substep_lag_ms": (None if self._max_sub_lag is None
                                             else round(self._max_sub_lag * 1000.0, 1))})
        text = wire.json_text(bench)
        with _open_new(self._paths["bench"], "bench file", encoding="ascii") as f:
            f.write(text)


def close_all() -> None:
    """Close every GateCore's open files and sockets and join its writer thread (the runner's
    cleanup, after an exception left takes unfinished). Idempotent; never raises.

    Only closes: a take that did not reach finish() gets no run.csv, summary or bench file.
    Errors, and a signal (KeyboardInterrupt) that arrived meanwhile, are noted on stderr."""
    with _live_lock:
        cores = list(_live)
    for g in cores:
        errors = []
        try:
            g._close_resources(errors, errors)
        except BaseException as e:      # noqa: BLE001 - never raises (a cleanup of the exit path)
            errors.append(e)
        for e in errors:
            _log("close_all: take %s: %r" % (getattr(g, "_label", "?"), e))
