#!/usr/bin/env python3
"""rg_isaac_replay.py -- the offline pass: renders the log of a run in 3D, poses set per frame
slot by sim time, physics never stepped; 1920x1080 at 25 frame slots per second by default; or,
with --contact-sheet, stills from many candidate camera poses in one launch. (Build group F4.)

The renderer is RealTimePathTracing with DLSS Quality; ffmpeg (vm/take.sh) encodes libx264 into
.mkv and remuxes it. Inputs on rg-isaac live under /in/<name>/ (vm/push_src.sh --inputs puts
them there, read-only in the container); each input's path and sha256 go to meta.json "inputs".
Runs: the Isaac Sim 6.2 container. Every flag: rgisaac/cli.py REPLAY_FLAGS.

Main flow (the exit path of CONTRACT.md section 3):

    _setup_path()
    from rgisaac import cli, paths, replay_data, wire
    a = cli.parse_replay(argv)                     # before Kit; inputs exist; exactly one of
                                                   # --video and --contact-sheet; poses validated
    outdir = paths.check_outdir(a.outdir, ROOT)    # results/ refused (2); nothing overwritten (9)
    meta = wire.meta_skeleton("f1", "rg_isaac_replay.py", argv)   # + commit, digest, driver,
                                                   # renderer, res_hw, camera, labels
    paths.write_pid(outdir); write meta.json       # an ExitError up to here: its code at once
    load_body_modules()                            # amr_sim (mock_qnx, rg_bridge), recorder,
                                                   # scene_own, scene_isaac: loaded before Kit, so
                                                   # run_main's assert_own covers them (else 9)
    read every input: tracks = [t for path in a.inputs for t in replay_data.read_any(path, a.kind)];
        track i (1-based, in render order) gets the segment label "i<i>.<scenario>";
        meta["inputs"] = [{"path", "kind", "sha256", "rows"} per input file]
    the frame plan: per track the slots replay_data.frame_times(max(--t0, track.t0),
        min(--t1, track.t1)); a track with no slot in that window is a usage error (2)
    --contact-sheet: poses = --poses or scene_own.contact_poses() (validated alike), the still's
        sim time = the middle of the first track's window, <outdir>/contact/ created
    a failure here (unreadable input: 9, empty window: 2) is recorded in meta.json, no Kit
    kit = wire.kit_config(a.renderer, a.res, a.cpu_threads,
                          extra_args=["--/rtx/post/dlss/execMode=%d" % a.dlss])
    return paths.run_main(body, here=HERE, root=ROOT, kit_config=kit, meta=meta,
                          meta_path=<outdir>/meta.json)

    def body(ctx):
        import isaacsim.core.experimental.utils.app as app_utils
        from isaacsim.core.rendering_manager import RenderingManager
        from rgisaac import recorder, scene_isaac
        h = scene_isaac.build(a, robot_mode="kinematic"); meta scene, assets, asset_root
        app_utils.play(commit=True)                 # before the first grab
        if a.contact_sheet:
            sensor = recorder.make_sensor(h.camera_path, a.res_hw)   # the one sensor builder
            scene_isaac.update(h, tracks[0].at(<the window's middle>))   # once, before the poses
            for pose in poses:                      # {"name", "eye": [x,y,z], "target": [x,y,z]}
                scene_isaac.set_camera_pose(h, pose["eye"], pose["target"])
                render wire.WARMUP_FRAMES times (first pose) or CONTACT_SETTLE_RENDERS times,
                then until recorder.read_frame(sensor) gives a frame (at most
                wire.WARMUP_FRAMES + wire.WARMUP_EXTRA_MAX renders per pose, else exit 6)
                recorder.check_frame(frame, a.res_hw)                  # else exit 6
                recorder.write_png(<outdir>/contact/<name>.png, frame)   # the host tiles them
        else:
            rec = recorder.Recorder(h.camera_path, width=a.res[0], height=a.res[1], fifo=a.video,
                                    frame_log=<outdir>/frames.csv)
            ctx.cleanup: rec.close, then meta["segments"] = rec.segments() and
                         meta["recording"] = rec.counters()
            the FIFO could not be opened: exit 9
            scene_isaac.update(h, <the first slot's state>)
            rec.warm_up(RenderingManager.render, frames=wire.WARMUP_FRAMES)   # else exit 6
            for track, slots in the frame plan:
                rec.segment(track.segment)
                for t in slots:
                    wait until the writer's queue has room (back-pressure, never a drop)
                    st = track.at(t); scene_isaac.update(h, st); RenderingManager.render()
                    rec.grab(sim_t=t)               # deterministic: no wall-clock pacing
            rec.close(); a failed video, a dropped or discarded frame, a write error: exit 1
        return 0

The video has exactly one frame per frame slot of the plan, in order; frames.csv maps each frame
to its sim time and segment. A slot whose grab found no new camera data repeats the previous
image (counted as none_data, noted at the end). For the first slot that is the checked warm-up
image, which shows the first slot's state (posed before the warm-up); frames.csv gives its sim
time as nan, because the recorder does not know which state an image it did not grab shows.

Exit codes: 0; 1 an unexpected error (also: the video failed, a frame was dropped or discarded,
a write error (a frame of the wrong shape, frames.csv), or the writer made no progress for
VIDEO_STALL_S); 2 usage (also: --t0/--t1 select no sim time of an input); 6 first frame (also a
contact-sheet still); 9 setup (output taken, unreadable input, foreign module, the video FIFO
cannot be opened); 128 + N on signal N.
"""
import hashlib
import math
import os
import re
import signal
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
PROG = "rg_isaac_replay.py"

# Renders of each frame slot's state before its grab. G1 check: one render() makes get_data
# return that render's image while the timeline plays and physics never steps (with autotrigger,
# tick_rate 0, the camera renders every app update); if smoke_g1 'stepping' shows a frame of
# latency, raise this to 2.
RENDERS_PER_SLOT = 1
# Renders after each camera move of the contact sheet before its still is read (the first pose
# gets wire.WARMUP_FRAMES). G1 check: enough for the path-traced still to show the new pose.
CONTACT_SETTLE_RENDERS = 16
VIDEO_STALL_S = 120.0       # the writer wrote no frame for this long: exit 1 (ffmpeg not reading)
ROOM_POLL_S = 0.002         # back-pressure poll period while the writer's queue is full
PROGRESS_EVERY = 500        # a progress note every this many frame slots (20 s of sim time)
POSE_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,40}$")


def _setup_path():
    """Put sim/isaac, sim and bridge (in this order) in front of sys.path."""
    for p in reversed((HERE, os.path.join(ROOT, "sim"), os.path.join(ROOT, "bridge"))):
        if p not in sys.path:
            sys.path.insert(0, p)


def _note(msg):
    """A note on stderr (stdout is left to Kit)."""
    try:
        sys.stderr.write("replay: %s\n" % msg)
        sys.stderr.flush()
    except Exception:
        pass


def sha256_file(path):
    """sha256 hex of a file's bytes."""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def check_poses(poses):
    """The contact sheet's poses as a new list of {"name", "eye": [x, y, z], "target": [x, y, z]}
    (floats): a non-empty list of objects with a name matching [A-Za-z0-9_-]{1,40}, unique also
    when letter case is ignored (the still is <name>.png), and eye and target of three finite
    numbers that differ. Other keys are ignored. ValueError otherwise."""
    if not isinstance(poses, list) or not poses:
        raise ValueError("the contact sheet needs a non-empty list of poses, got %r"
                         % (type(poses).__name__,))
    out = []
    names = set()
    for n, pose in enumerate(poses):
        if not isinstance(pose, dict):
            raise ValueError("pose %d is not an object" % n)
        name = pose.get("name")
        if not isinstance(name, str) or not POSE_NAME_RE.match(name):
            raise ValueError("pose %d: name must match %s, got %r" % (n, POSE_NAME_RE.pattern, name))
        if name.lower() in names:
            raise ValueError("pose %d: name %r is used twice (letter case ignored)" % (n, name))
        names.add(name.lower())
        vec = {}
        for key in ("eye", "target"):
            v = pose.get(key)
            if not (isinstance(v, (list, tuple)) and len(v) == 3
                    and all(type(c) in (int, float) and math.isfinite(c) for c in v)):
                raise ValueError("pose %r: %s must be three finite numbers, got %r" % (name, key, v))
            vec[key] = [float(c) for c in v]
        if vec["eye"] == vec["target"]:
            raise ValueError("pose %r: eye and target are the same point" % name)
        out.append({"name": name, "eye": vec["eye"], "target": vec["target"]})
    return out


def read_inputs(inputs, kind, replay_data):
    """(tracks, input records): every input read with replay_data.read_any(path, kind), in order;
    track i (1-based) gets the segment label "i<i>.<scenario>". Input records are
    {"path" (absolute), "kind", "sha256", "rows"}. OSError or ValueError from a reader."""
    tracks = []
    records = []
    for path in inputs:
        got = replay_data.read_any(path, kind)
        records.append({"path": os.path.abspath(path), "kind": got[0].kind,
                        "sha256": sha256_file(path),
                        "rows": sum(int(t.counters.get("rows", 0)) for t in got)})
        tracks.extend(got)
    for i, track in enumerate(tracks, 1):
        track.segment = "i%d.%s" % (i, track.scenario)
    return tracks, records


def track_window(track, t0, t1):
    """The sim-time window [w0, w1] of a track selected by --t0 and --t1 (t1 None: its end)."""
    return max(t0, track.t0), (track.t1 if t1 is None else min(t1, track.t1))


def plan_frames(tracks, t0, t1, replay_data, wire):
    """[(track, frame-slot sim times)] for every track, in order. wire.ExitError(EXIT_USAGE) when
    a track has no slot in its window."""
    plan = []
    for track in tracks:
        w0, w1 = track_window(track, t0, t1)
        slots = replay_data.frame_times(w0, w1, wire.VIDEO_RATE)
        if not slots:
            raise wire.ExitError(wire.EXIT_USAGE, "--t0 %g / --t1 %s select no sim time of %s "
                                 "(%s spans %g .. %g s)" % (t0, t1, track.path, track.segment,
                                                            track.t0, track.t1))
        plan.append((track, slots))
    return plan


def contact_time(track, t0, t1, wire):
    """The sim time of the contact sheet's stills: the middle of the first track's window.
    wire.ExitError(EXIT_USAGE) for an empty window."""
    w0, w1 = track_window(track, t0, t1)
    if w1 < w0:
        raise wire.ExitError(wire.EXIT_USAGE, "--t0 %g / --t1 %s select no sim time of %s "
                             "(%g .. %g s)" % (t0, t1, track.path, track.t0, track.t1))
    return (w0 + w1) / 2.0


def _track_record(track, slots):
    return {"segment": track.segment, "path": os.path.abspath(track.path), "kind": track.kind,
            "scenario": track.scenario, "run": track.run, "t0": track.t0, "t1": track.t1,
            "samples": len(track.samples), "rows": track.counters.get("rows"),
            "skipped": track.counters.get("skipped"),
            "frame_slots": None if slots is None else len(slots)}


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


def _release_sensor(sensor, annotator):
    """Detach the contact sheet's annotator (as recorder.Recorder.close does); never raises."""
    detach = getattr(sensor, "detach_annotators", None)
    if callable(detach):
        try:
            detach([annotator])
        except Exception as e:  # noqa: BLE001
            _note("releasing the camera sensor failed: %s: %s" % (type(e).__name__, e))


def wait_for_room(rec, wire, *, stall_s=VIDEO_STALL_S, poll_s=ROOM_POLL_S,
                  clock=time.monotonic, sleep=time.sleep):
    """Back-pressure for the offline video: return once the writer's backlog (the recorder's
    counters() "frames_queued") is below wire.QUEUE_DEPTH, so the next grab is never dropped, or
    at once when the video has failed (the grab then reports it). wire.ExitError(EXIT_ERROR) when
    the backlog did not shrink for stall_s (the writer wrote nothing: is ffmpeg reading?)."""
    deadline = None
    seen = None
    while True:
        c = rec.counters()
        queued = c["frames_queued"]
        if c["video_failed"] or queued < wire.QUEUE_DEPTH:
            return
        if seen is None or queued < seen:
            seen = queued
            deadline = clock() + stall_s
        elif clock() >= deadline:
            raise wire.ExitError(wire.EXIT_ERROR, "the video writer wrote no frame for %g s (is "
                                 "ffmpeg reading?)" % stall_s)
        sleep(poll_s)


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
        raise wire.ExitError(wire.EXIT_SETUP, "cannot import the replay's modules: %s"
                             % e) from None


def main(argv=None):
    """The main flow above. Returns the exit code (with Kit, app.close ends the process first)."""
    _setup_path()
    from rgisaac import cli, paths, replay_data, wire
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        a = cli.parse_replay(argv)
    except SystemExit as e:                     # --help or a usage error: argparse printed it
        return _exit_code_of(e)

    try:                                        # before Kit: the outputs of this process
        outdir = paths.check_outdir(a.outdir, ROOT)
        meta_path = os.path.join(outdir, wire.FILE_META)
        commit, dirty = paths.source_commit(ROOT)
        meta = wire.meta_skeleton("f1", PROG, argv)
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

    try:                                        # still before Kit: the body's modules,
        load_body_modules()                     # every input, the plan
        tracks, meta["inputs"] = read_inputs(a.inputs, a.kind, replay_data)
        plan = poses = t_still = contact_dir = None
        if a.contact_sheet:
            if a.pose_list is not None:
                poses = check_poses(a.pose_list)
            else:
                from rgisaac import scene_own
                poses = check_poses(scene_own.contact_poses())
            t_still = contact_time(tracks[0], a.t0, a.t1, wire)
            contact_dir = os.path.join(outdir, wire.CONTACT_DIR)
            os.mkdir(contact_dir)
            meta["counters"] = {"tracks": [_track_record(t, None) for t in tracks],
                                "contact": {"segment": tracks[0].segment, "sim_t": t_still,
                                            "poses": poses, "stills": 0}}
        else:
            plan = plan_frames(tracks, a.t0, a.t1, replay_data, wire)
            meta["counters"] = {"tracks": [_track_record(t, s) for t, s in plan],
                                "frame_slots": sum(len(s) for _t, s in plan)}
        wire.write_json_atomic(meta_path, meta)
    except wire.ExitError as e:
        return _finish_pre_kit(meta, meta_path, e.code, str(e), wire)
    except (OSError, ValueError) as e:          # unreadable input, bad poses: setup
        return _finish_pre_kit(meta, meta_path, wire.EXIT_SETUP,
                               "setup: %s: %s" % (type(e).__name__, e), wire)
    except KeyboardInterrupt:
        return _finish_pre_kit(meta, meta_path, wire.signal_exit_code(signal.SIGINT),
                               "interrupted", wire)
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
        app_utils.play(commit=True)             # the camera delivers data only while playing
        render = RenderingManager.render        # an app update; physics is never stepped
        if a.contact_sheet:
            return _contact_sheet(ctx, a, h, tracks[0], t_still, poses, contact_dir, render,
                                  recorder, scene_isaac, wire, meta)
        return _video(ctx, a, h, plan, os.path.join(outdir, wire.FILE_FRAMES), render,
                      recorder, scene_isaac, wire, meta)

    kit = wire.kit_config(a.renderer, a.res, a.cpu_threads,
                          extra_args=["--/rtx/post/dlss/execMode=%d" % a.dlss])
    return paths.run_main(body, here=HERE, root=ROOT, kit_config=kit, meta=meta,
                          meta_path=meta_path)


def _contact_sheet(ctx, a, h, track, t_still, poses, contact_dir, render, recorder, scene_isaac,
                   wire, meta):
    """The stills of every pose at one sim time; returns 0. wire.ExitError(6) when a pose gives
    no frame within its render budget, or a wrong one."""
    sensor = recorder.make_sensor(h.camera_path, a.res_hw)
    ctx.cleanup.append(lambda: _release_sensor(sensor, wire.CAMERA_ANNOTATOR))
    scene_isaac.update(h, track.at(t_still))    # once: every still shows the same state
    budget = wire.WARMUP_FRAMES + wire.WARMUP_EXTRA_MAX
    record = meta["counters"]["contact"]
    for i, pose in enumerate(poses):
        scene_isaac.set_camera_pose(h, pose["eye"], pose["target"])
        renders = 0
        for _ in range(wire.WARMUP_FRAMES if i == 0 else CONTACT_SETTLE_RENDERS):
            render()
            renders += 1
        frame, _info = recorder.read_frame(sensor)
        while frame is None:
            if renders >= budget:
                raise wire.ExitError(wire.EXIT_FIRST_FRAME, "no camera frame for pose %s after "
                                     "%d renders" % (pose["name"], renders))
            render()
            renders += 1
            frame, _info = recorder.read_frame(sensor)
        recorder.check_frame(frame, a.res_hw)
        recorder.write_png(os.path.join(contact_dir, pose["name"] + ".png"), frame)
        record["stills"] += 1
    _note("contact sheet: %d stills of %s at sim t %.3f s in %s"
          % (len(poses), track.segment, t_still, contact_dir))
    return wire.EXIT_OK


def _video(ctx, a, h, plan, frames_csv, render, recorder, scene_isaac, wire, meta):
    """The video of every planned frame slot; returns 0. wire.ExitError: 9 when the FIFO cannot
    be opened, 6 from the warm-up, 1 when the video fails, loses a frame or saw a write error."""
    rec = recorder.Recorder(h.camera_path, width=a.res[0], height=a.res[1], fifo=a.video,
                            frame_log=frames_csv)

    def record():                               # runs after rec.close (reverse order)
        meta["segments"] = rec.segments()
        meta["recording"] = rec.counters()

    ctx.cleanup.append(record)
    ctx.cleanup.append(rec.close)
    if rec.counters()["video_failed"]:
        raise wire.ExitError(wire.EXIT_SETUP, "the video %s cannot be written (see the "
                             "recorder's note)" % a.video)
    first_track, first_slots = plan[0]
    scene_isaac.update(h, first_track.at(first_slots[0]))   # the warm-up shows the first state
    rec.warm_up(render, frames=wire.WARMUP_FRAMES)          # (a first slot without data repeats it)
    total = sum(len(slots) for _t, slots in plan)
    put = 0
    for track, slots in plan:
        rec.segment(track.segment)
        _note("segment %s: %d frame slots, sim t %.3f .. %.3f s, from %s"
              % (track.segment, len(slots), slots[0], slots[-1], track.path))
        for t in slots:
            wait_for_room(rec, wire)
            scene_isaac.update(h, track.at(t))
            for _ in range(RENDERS_PER_SLOT):
                render()
            index = rec.grab(sim_t=t)
            if index is None:
                c = rec.counters()
                raise wire.ExitError(wire.EXIT_ERROR, "frame slot at sim t %.3f s of %s got no "
                                     "frame (video_failed %s, dropped %d, discarded %d)"
                                     % (t, track.segment, c["video_failed"], c["frames_dropped"],
                                        c["frames_discarded"]))
            put = index + 1
            if put % PROGRESS_EVERY == 0:
                _note("frame %d of %d (%s, sim t %.3f s)" % (put, total, track.segment, t))
    rec.close()                                 # the queued frames reach ffmpeg first
    c = rec.counters()
    if c["video_failed"] or c["frames_dropped"] or c["frames_discarded"] or c["write_errors"]:
        raise wire.ExitError(wire.EXIT_ERROR, "the video is incomplete: video_failed %s, "
                             "frames put %d of %d, dropped %d, discarded %d, write errors %d"
                             % (c["video_failed"], c["frames_written"], total,
                                c["frames_dropped"], c["frames_discarded"], c["write_errors"]))
    if c["none_data"]:
        _note("%d frame slots repeat the previous image: the camera gave no new data for them"
              % c["none_data"])
    _note("video: %d frames in %d segments to %s" % (c["frames_written"], len(plan), a.video))
    return wire.EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
