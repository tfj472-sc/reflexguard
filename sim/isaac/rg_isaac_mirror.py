#!/usr/bin/env python3
"""rg_isaac_mirror.py -- the mirror: renders a gate-mode run's state, streamed one way as RGS1
records (UDP 47820), in the 3D scene. L0: amr_sim's tap on qnx-dev (--source l0); L1s: the
runner's --state-udp in a second Kit process (--source l1-physx or l1-legacy); a loopback
bring-up with fake_gate.py on this host: --source fake (its clip never reaches the video; with
--source l0, records from a 127.x address are flagged in meta.json and a note). No physics is
stepped; the robot is posed from each record (kinematic). A stall here only drops frames: it
cannot affect the guard, the gate or the plant. (Build group F3.)

Runs: the Isaac Sim 6.2 container (./python.sh), long-lived under tmux (vm/take.sh --tier l0 or
l1s starts it; take.sh --stop ends it with SIGINT). Start it before the producer and wait for its
note "mirror: listening for RGS1 on ...": Kit's start, the scene and the warm-up come first, and
records sent before the mirror listens are not seen (a run joined late counts its head as lost,
and wire.judge_mirror fails it). Give RG_STATE_UDP on the producer's command line only, never
export it: every gate-mode amr_sim run of that shell (tests too) would stream into the mirror.
Every flag: rgisaac/cli.py MIRROR_FLAGS.

Main flow (the exit path of CONTRACT.md section 3):

    _setup_path()
    from rgisaac import cli, paths, statelink, wire
    a = cli.parse_mirror(argv)                    # before Kit: --help, usage errors (2)
    outdir = paths.check_outdir(a.outdir, ROOT)   # results/ refused (2); nothing overwritten (9)
    meta = wire.meta_skeleton(mirror_tier(a.source, outdir), "rg_isaac_mirror.py", argv)
                                                  # + commit, digest, driver, renderer, res_hw,
                                                  # camera, labels (wire.labels_for(a.source))
    paths.write_pid(outdir); write meta.json      # an ExitError up to here: its code at once
    load_body_modules()                           # amr_sim (mock_qnx, rg_bridge), recorder,
                                                  # scene_own, scene_isaac: loaded before Kit, so
                                                  # run_main's assert_own covers them (else 9)
    statelink.StateSink(port=a.state_port, bind=a.bind).close()
                                                  # the RGS1 port is free, else exit 9, recorded
                                                  # in meta.json, without a Kit launch
    return paths.run_main(body, here=HERE, root=ROOT,
                          kit_config=wire.kit_config(a.renderer, a.res, a.cpu_threads),
                          meta=meta, meta_path=<outdir>/meta.json)

    def body(ctx):
        import isaacsim.core.experimental.utils.app as app_utils
        from isaacsim.core.rendering_manager import RenderingManager
        from rgisaac import recorder, scene_isaac, statelink
        h = scene_isaac.build(a, robot_mode="kinematic")    # robot physics disabled
        meta "scene", "assets", "asset_root" = scene_isaac.describe(h)
        app_utils.play(commit=True)               # the camera delivers data only while playing
        rec = recorder.Recorder(h.camera_path, width=a.res[0], height=a.res[1], fifo=a.video,
                                frame_log=<outdir>/frames.csv)   # fifo None: grabbed, discarded
        ctx.cleanup: rec.close, then meta "recording", "segments" and "counters"
        the --video FIFO could not be opened: exit 9
        rec.warm_up(RenderingManager.render, frames=wire.WARMUP_FRAMES)   # else exit 6
        sink = statelink.StateSink(port=a.state_port, log_dir=outdir, bind=a.bind,
                                   keep_s=a.delay_s + KEEP_S)          # state50.jsonl
        ctx.cleanup: sink.close
        loop = run_loop(sink, rec, RenderingManager.render, lambda st: scene_isaac.update(h, st),
                        delay_s=a.delay_s, idle_exit_s=a.idle_exit_s, max_seconds=a.max_seconds,
                        keep_playing=timeline_keeper(app_utils))
        rec.close(); one note per segment with wire.judge_mirror's verdict and dropped frames
        return 0, or 1 when the --video failed (the loop goes on after such a failure, because
        state50.jsonl still records the run; vm/take.sh's output check does not read meta.json's
        video_failed, so the exit code carries it)

    run_loop: frame slot n is due at t0 + n / wire.VIDEO_RATE (wall time, t0 = the loop's start):
        until sink.idle_for(--idle-exit-s), --max-seconds after t0, or a signal:
            wait for the slot, calling sink.drain() about every POLL_S meanwhile (arrival stamps
                of a few ms resolution for the 20 ms record period)
            every PUMP_SLOTS slots: keep_playing(), i.e. the timeline is played again when it
                stopped (the camera delivers data only while it plays; counted as replays)
            sink.drain(); st = sink.at(now - --delay-ms / 1000)   # fixed delay, interpolated
            st None (nothing streaming; also between two runs, or in a hole of lost records,
                once the last record's wire.MIRROR_HOLD_S is over: StateSink.at): record
                nothing; RenderingManager.render() every PUMP_SLOTS slots (about
                wire.KIT_PUMP_S) to keep Kit pumped
            a new run id: rec.segment(str(run)) (a new segment); this slot is always rendered
            else, more than wire.MIRROR_LATE_S after its due time: rec.repeat() (counted)
            scene_isaac.update(h, st); RenderingManager.render(); rec.grab(sim_t=st["t"])

Halo colour and HUD values come from the record (wire.halo(gate, out); latch reason, e.g.
CLOSE_ABRUPT after the kill -9): scene_isaac.update(h, st) poses the scene from it.

meta.json (wire.META_KEYS): tier l0 or l1s (mirror_tier); labels; scene, assets, asset_root;
recording (the recorder's video, frames_written, frames_repeated, frames_held, frames_dropped,
video_failed, first_frame); segments: one wire.MIRROR_SEGMENT_KEYS dict per video segment, i.e.
per mirrored run (the recorder's segment counters plus the sink's run counters of that run id,
its sender address included); counters: {"sink": StateSink.counters(), "recorder":
Recorder.counters(), "loop": run_loop's counters, "runs": every run id seen with its counters
(also runs that got no frame), "verdicts": wire.judge_mirror per segment, "loopback_runs": with
--source l0, the run ids whose records came from a 127.x address (a loopback bring-up test, not
the QNX VM's host: such a take must be labelled --source fake, and a note says so)}.
wire.judge_mirror(segment) tells whether a mirrored run is complete (seq gaps under 1 %,
repeated frames under 5 %). frames.csv maps every video frame to its sim time and segment (the
run id); state50.jsonl holds every valid record.

Exit codes: 0 after idle, backstop or a signal in the frame-slot loop; 1 an unexpected error,
and when the --video failed; 2 usage; 6 first frame; 9 setup (port in use, output taken, the
FIFO cannot be opened, foreign module); a signal before the loop started (the scene build, the
warm-up) is one in the middle of work: 128 + N.
"""
import os
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
PROG = "rg_isaac_mirror.py"
POLL_S = 0.002          # while waiting for a frame slot, the sink is drained this often (s)
PUMP_SLOTS = 12         # idle: one RenderingManager.render() every this many frame slots, about
                        # wire.KIT_PUMP_S at wire.VIDEO_RATE slots per s (tests check the pair)
KEEP_S = 5.0            # the sink keeps the display delay + this much arrival history
RECORDING_KEYS = ("video", "frames_written", "frames_repeated", "frames_held", "frames_dropped",
                  "video_failed", "first_frame")     # meta.json "recording", from the recorder


def _setup_path():
    """Put sim/isaac, sim and bridge (in this order) in front of sys.path."""
    for p in reversed((HERE, os.path.join(ROOT, "sim"), os.path.join(ROOT, "bridge"))):
        if p not in sys.path:
            sys.path.insert(0, p)


def _note(msg):
    """A note on stderr (stdout is left to Kit)."""
    try:
        sys.stderr.write("mirror: %s\n" % msg)
        sys.stderr.flush()
    except Exception:           # noqa: BLE001 - stderr itself is gone: nothing could carry it
        pass


# ----------------------------------------------------------------------------- the loop
def _wait_until(due, sink, clock, sleep, poll_s):
    """Sleep until the clock reaches `due`, draining the sink about every poll_s meanwhile.
    Returns the clock's time."""
    while True:
        now = clock()
        if now >= due:
            return now
        sleep(min(poll_s, due - now))
        sink.drain()


def timeline_keeper(app_utils, note=None):
    """run_loop's keep_playing for Kit: a callable that returns True when the timeline was not
    playing and app_utils.play(commit=True) started it again (the camera delivers data only
    while the timeline plays, and the mirror runs for hours), else False. app_utils is
    isaacsim.core.experimental.utils.app (6.2 API: is_playing() -> bool, play(*, commit=True)).
    The first restart is noted. An exception from either call is noted once and turns the check
    off (never fatal: frames without data then show up as repeats, counted)."""
    note = _note if note is None else note
    state = {"off": False, "restarts": 0}

    def keep_playing():
        if state["off"]:
            return False
        try:
            # G1 check: is_playing() stays True over hours of RenderingManager.render() pumping
            # without a physics step; if it ever turns False, play(commit=True) restarts the
            # timeline without other effects on the kinematic mirror (poses come from records).
            if app_utils.is_playing():
                return False
            app_utils.play(commit=True)
        except Exception as e:      # noqa: BLE001 - noted, and the check is off from now on
            state["off"] = True
            note("the timeline check failed (%s: %s); it is off from now on"
                 % (type(e).__name__, e))
            return False
        state["restarts"] += 1
        if state["restarts"] == 1:
            note("the timeline had stopped: played again (counted as replays in meta.json)")
        return True
    return keep_playing


def run_loop(sink, rec, render, update, *, delay_s, idle_exit_s=0.0, max_seconds=0.0,
             clock=time.monotonic, sleep=time.sleep, poll_s=POLL_S, keep_playing=None):
    """The mirror's frame-slot loop (module docstring), free of Kit so the Mac tests drive it
    with fakes: sink a statelink.StateSink; rec a recorder.Recorder (segment, grab, repeat);
    render() one Kit render (RenderingManager.render); update(st) poses the scene from a state
    (scene_isaac.update(h, st)); delay_s the display delay (s); idle_exit_s and max_seconds 0 for
    none (s); clock and sleep monotonic time and its sleep; keep_playing None or a callable
    (timeline_keeper) called every PUMP_SLOTS slots, True when it had to restart the timeline.

    Ends after the sink was idle for idle_exit_s, after max_seconds from the loop's start, or on
    a KeyboardInterrupt (paths.install_signals turns SIGINT, SIGTERM and SIGHUP into one), which
    it catches: the mirror stops on a signal with exit 0. Returns its counters: {"end": "idle" |
    "max-seconds" | "signal", "slots": frame slots begun, "grabs", "repeats" (late slots),
    "idle_slots" (no state to show: not recorded), "pumps" (renders while idle), "segments"
    (rec.segment calls), "replays" (timeline restarts)}. Other exceptions (Kit, the scene, the
    recorder, a failed state50.jsonl) are not caught."""
    from rgisaac import wire
    n = {"end": None, "slots": 0, "grabs": 0, "repeats": 0, "idle_slots": 0, "pumps": 0,
         "segments": 0, "replays": 0}
    run = None
    t0 = clock()
    try:
        while True:
            if sink.idle_for(idle_exit_s):
                n["end"] = "idle"
                break
            if max_seconds > 0 and clock() - t0 >= max_seconds:
                n["end"] = "max-seconds"
                break
            due = t0 + n["slots"] / wire.VIDEO_RATE
            n["slots"] += 1
            _wait_until(due, sink, clock, sleep, poll_s)
            if keep_playing is not None and n["slots"] % PUMP_SLOTS == 0 and keep_playing():
                n["replays"] += 1               # the timeline had stopped: played again
            sink.drain()
            st = sink.at(clock() - delay_s)
            if st is None:                      # nothing streaming: record nothing
                n["idle_slots"] += 1
                if n["slots"] % PUMP_SLOTS == 0:
                    render()                    # keep Kit pumped
                    n["pumps"] += 1
                continue
            if st["run"] != run:                # a new run id starts a new segment; its first
                run = st["run"]                 # slot is rendered even when late, so the new
                rec.segment(str(run))           # segment never opens on the old run's image
                n["segments"] += 1
            elif clock() - due > wire.MIRROR_LATE_S:
                rec.repeat()                    # late: the previous image again, counted
                n["repeats"] += 1
                continue
            update(st)
            render()
            rec.grab(sim_t=st["t"])
            n["grabs"] += 1
    except KeyboardInterrupt:
        n["end"] = "signal"
    return n


# ----------------------------------------------------------------------------- meta.json
def mirror_tier(source, outdir):
    """meta.json's tier: the take directory's own tier when --outdir is a vm/take.sh take
    directory of tier l0 or l1s (wire.TAKE_DIR_RE), else l1s for the runner's sources
    (l1-physx, l1-legacy) and l0 for l0 and fake."""
    from rgisaac import wire
    m = wire.TAKE_DIR_RE.match(os.path.basename(os.path.normpath(outdir)))
    if m and m.group(1) in ("l0", "l1s"):
        return m.group(1)
    return "l1s" if source.startswith("l1-") else "l0"


def loopback_runs(segments, source):
    """With --source l0, the run ids of the segments whose sender ("ip:port") lies in
    127.0.0.0/8: records of a loopback bring-up test, not of amr_sim on the QNX VM's host, so
    the take's labels must be the fake ones. Other sources: [] (the runner of L1s sends from this
    host by design; its own batches carry their labels). Pure."""
    from rgisaac import wire
    if source != "l0":
        return []
    out = []
    for seg in segments:
        sender = seg.get("sender")
        if not isinstance(sender, str):
            continue
        try:
            if wire.is_loopback_ip(sender.rpartition(":")[0]):
                out.append(seg.get("run"))
        except ValueError:
            continue
    return out


def run_id_of(label):
    """The run id of a recorder segment label (str(run) in run_loop), or None."""
    if isinstance(label, str) and label.isdecimal():
        return int(label)
    return None


def mirror_segments(segments, runs):
    """The meta.json "segments" of the mirror: for each recorder segment (wire.SEGMENT_KEYS,
    labelled with the run id), a dict with wire.MIRROR_SEGMENT_KEYS in order: the segment's frame
    counters, "run" (the id, or None for a label that is not one) and that run's sink counters
    ("records", "seq_gaps", "seq_lost", "seq_back", "sender"; None when the sink has none).
    Pure."""
    from rgisaac import wire
    out = []
    for seg in segments:
        d = {key: seg.get(key) for key in wire.SEGMENT_KEYS}
        run = run_id_of(d["segment"])
        c = runs.get(run) if run is not None else None
        d["run"] = run
        for key in wire.MIRROR_SEGMENT_KEYS[len(wire.SEGMENT_KEYS) + 1:]:
            d[key] = None if c is None else c.get(key)
        out.append(d)
    return out


def _segment_note(seg, judged):
    """One run's stderr note. frames_dropped (no frame for a slot: the writer's queue was full)
    is printed next to the verdict, which wire.judge_mirror gives without it."""
    return ("run %s from %s: %s records, %s lost, %s back; %s frames, %s repeated, %s dropped: %s"
            % (seg["segment"], seg.get("sender"), seg["records"], seg["seq_lost"],
               seg["seq_back"], seg["frames_written"], seg["frames_repeated"],
               seg["frames_dropped"], judged["verdict"]))


def _record_meta(meta, parts):
    """ctx.cleanup (after rec.close and sink.close): meta.json's recording, segments and
    counters from what exists (parts: {"rec", "sink", "loop"}, any of them None, and "source",
    the --source)."""
    from rgisaac import wire
    rec, sink, loop = parts.get("rec"), parts.get("sink"), parts.get("loop")
    rc = rec.counters() if rec is not None else None
    runs = sink.run_counters() if sink is not None else {}
    segments = mirror_segments(rec.segments() if rec is not None else [], runs)
    if rc is not None:
        meta["recording"] = {key: rc.get(key) for key in RECORDING_KEYS}
    meta["segments"] = segments
    meta["counters"] = {
        "sink": sink.counters() if sink is not None else None,
        "recorder": rc,
        "loop": loop,
        "runs": [dict({"run": run}, **c) for run, c in runs.items()],
        "verdicts": [dict({"segment": seg["segment"], "run": seg["run"]},
                          **wire.judge_mirror(seg)) for seg in segments],
        "loopback_runs": loopback_runs(segments, parts.get("source")),
    }


# ----------------------------------------------------------------------------- main
def _exit_code_of(e):
    """The exit code of an argparse SystemExit (--help 0, a usage error 2)."""
    if e.code is None:
        return 0
    if isinstance(e.code, int) and not isinstance(e.code, bool):
        return e.code
    return 2


def _finish_pre_kit(meta, meta_path, code, msg, wire):
    """A failure before Kit once meta.json exists: note it, record the exit code, return it."""
    _note("%s (exit %d)" % (msg, code))
    meta["exit_code"] = code
    meta["utc_end"] = wire.utc_iso()
    try:
        wire.write_json_atomic(meta_path, meta)
    except Exception as e:      # noqa: BLE001 - the exit code is still returned
        _note("meta.json not written: %s: %s" % (type(e).__name__, e))
    return code


def _isaacsim_version():
    """Isaac Sim's version string, or None (noted)."""
    try:
        # G1 check: isaacsim.core.version.get_version() (6.2 API: a tuple whose first field is
        # the core version) is importable in the container's ./python.sh.
        from isaacsim.core.version import get_version
        version = get_version()
        return str(version[0]) if version else None
    except Exception as e:      # noqa: BLE001 - a missing version is noted, never fatal
        _note("Isaac Sim version unknown (%s: %s)" % (type(e).__name__, e))
        return None


def load_body_modules():
    """Import, before Kit, the modules of this tree the body uses: amr_sim (with mock_qnx and
    rg_bridge) and rgisaac's recorder, scene_own and scene_isaac. paths.assert_own, which
    run_main calls right after SimulationApp, checks only modules that are loaded, so without
    this they would first load inside the body, unchecked. None of them imports Isaac or numpy
    at load (CONTRACT.md section 2). wire.ExitError(EXIT_SETUP) when one cannot be imported."""
    from rgisaac import wire
    try:
        import amr_sim  # noqa: F401  (imports mock_qnx and rg_bridge)
        from rgisaac import recorder, scene_isaac, scene_own  # noqa: F401
    except ImportError as e:
        raise wire.ExitError(wire.EXIT_SETUP, "cannot import the mirror's modules: %s"
                             % e) from None


def main(argv=None):
    """The main flow above. Returns the exit code (with Kit, app.close ends the process first)."""
    _setup_path()
    from rgisaac import cli, paths, statelink, wire
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        a = cli.parse_mirror(argv)
    except SystemExit as e:                     # --help or a usage error: argparse printed it
        return _exit_code_of(e)

    try:                                        # before Kit: the outputs of this process
        outdir = paths.check_outdir(a.outdir, ROOT)
        meta_path = os.path.join(outdir, wire.FILE_META)
        commit, dirty = paths.source_commit(ROOT)
        meta = wire.meta_skeleton(mirror_tier(a.source, outdir), PROG, argv)
        meta.update({"source_commit": commit, "dirty": dirty,
                     "image_digest": os.environ.get(wire.ENV_IMAGE_DIGEST) or None,
                     "driver_version": os.environ.get(wire.ENV_DRIVER_VERSION) or None,
                     "renderer": a.renderer, "res_hw": list(a.res_hw), "camera": a.camera,
                     "labels": list(a.labels)})
        paths.write_pid(outdir)
        wire.write_json_atomic(meta_path, meta)
    except wire.ExitError as e:
        _note("%s (exit %d)" % (e, e.code))
        return e.code
    except (OSError, ValueError) as e:
        _note("setup: %s: %s (exit %d)" % (type(e).__name__, e, wire.EXIT_SETUP))
        return wire.EXIT_SETUP

    try:                                        # still before Kit: the body's modules, and
        load_body_modules()                     # is the RGS1 port free?
        statelink.StateSink(port=a.state_port, bind=a.bind).close()
    except wire.ExitError as e:
        return _finish_pre_kit(meta, meta_path, e.code, str(e), wire)
    except KeyboardInterrupt:
        return _finish_pre_kit(meta, meta_path, wire.EXIT_INTERRUPTED, "interrupted", wire)
    except Exception as e:                      # noqa: BLE001 - recorded, never silent
        traceback.print_exc()
        return _finish_pre_kit(meta, meta_path, wire.EXIT_ERROR,
                               "unexpected error %s: %s" % (type(e).__name__, e), wire)

    def body(ctx):
        import isaacsim.core.experimental.utils.app as app_utils
        from isaacsim.core.rendering_manager import RenderingManager
        from rgisaac import recorder, scene_isaac
        meta["isaacsim_version"] = _isaacsim_version()
        h = scene_isaac.build(a, robot_mode="kinematic")
        desc = scene_isaac.describe(h)
        meta.update({"scene": desc, "assets": desc.get("assets", []),
                     "asset_root": desc.get("asset_root")})
        # G1 check: with the timeline playing and physics never stepped, RenderingManager.render()
        # (an app update "without stepping the simulation or physics", 6.2 API) gives the camera a
        # fresh frame per call, and the timeline keeps playing over hours of render() pumping
        # (run_loop's timeline_keeper plays it again if not, counted as replays).
        app_utils.play(commit=True)
        render = RenderingManager.render
        rec = recorder.Recorder(h.camera_path, width=a.res[0], height=a.res[1], fifo=a.video,
                                frame_log=os.path.join(outdir, wire.FILE_FRAMES))
        parts = {"rec": rec, "sink": None, "loop": None, "source": a.source}
        ctx.cleanup.append(lambda: _record_meta(meta, parts))   # runs after the two closes
        ctx.cleanup.append(rec.close)
        if a.video is not None and rec.counters()["video_failed"]:
            raise wire.ExitError(wire.EXIT_SETUP, "the video %s cannot be written (see the "
                                 "recorder's note)" % a.video)
        rec.warm_up(render, frames=wire.WARMUP_FRAMES)
        sink = statelink.StateSink(port=a.state_port, log_dir=outdir, bind=a.bind,
                                   keep_s=a.delay_s + KEEP_S)
        parts["sink"] = sink
        ctx.cleanup.append(sink.close)
        _note("listening for RGS1 on %s:%d (source %s, display delay %g ms, idle exit %s, "
              "backstop %s)" % (a.bind, sink.port, a.source, a.delay_ms,
                                "%g s" % a.idle_exit_s if a.idle_exit_s > 0 else "off",
                                "%g s" % a.max_seconds if a.max_seconds > 0 else "off"))
        loop = parts["loop"] = run_loop(sink, rec, render, lambda st: scene_isaac.update(h, st),
                                        delay_s=a.delay_s, idle_exit_s=a.idle_exit_s,
                                        max_seconds=a.max_seconds,
                                        keep_playing=timeline_keeper(app_utils))
        rec.close()                             # the queued frames reach ffmpeg first
        c = rec.counters()
        _note("stopped (%s): %d frame slots, %d frames grabbed, %d repeated, %d without a state, "
              "timeline restarts %d; %d records in %s"
              % (loop["end"], loop["slots"], loop["grabs"], loop["repeats"], loop["idle_slots"],
                 loop["replays"], sink.counters()["records"], wire.FILE_STATE50))
        segments = mirror_segments(rec.segments(), sink.run_counters())
        for seg in segments:
            _note(_segment_note(seg, wire.judge_mirror(seg)))
        for run in loopback_runs(segments, a.source):
            _note("run %s came from a loopback address (a bring-up test on this host, not amr_sim "
                  "on the QNX VM's host): this take is labelled --source l0, but its clip must "
                  "carry the fake label (--source fake) and never reaches the video" % run)
        if c["frames_dropped"]:
            _note("%d frames dropped (the writer's queue was full)" % c["frames_dropped"])
        if a.video is not None and c["video_failed"]:
            _note("the video %s failed (see the recorder's note); %s still holds every record "
                  "received" % (a.video, wire.FILE_STATE50))
            return wire.EXIT_ERROR
        return wire.EXIT_OK

    return paths.run_main(body, here=HERE, root=ROOT,
                          kit_config=wire.kit_config(a.renderer, a.res, a.cpu_threads),
                          meta=meta, meta_path=meta_path)


if __name__ == "__main__":
    sys.exit(main())
