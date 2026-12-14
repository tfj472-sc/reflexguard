#!/usr/bin/env python3
"""rg_isaac_run.py -- the L1 runner: rg_gate's RGM1 motor datagrams are the only thing that moves
the robot of a 3D Isaac Sim world (or of the 2D world with --world 2d); RNG1 and RGP1 go out every
100 ms of sim time; the guard's decisions are observed, never applied. One 10 ms physics step per
tick. (Build group L5.)

Runs: the Isaac Sim 6.2 container (./python.sh, started by vm/take.sh --tier l1), and plain python3
with --world 2d (rg-isaac host, Mac). Every flag: rgisaac/cli.py RUN_FLAGS. Exit codes:
rgisaac/wire.py, summed up at the end of this text.

Main flow (the exit path of CONTRACT.md section 3):

    _setup_path()
    from rgisaac import cli, paths, wire
    a = cli.parse(argv)                             # before Kit: --help and errors are instant (2)
    outdir = paths.check_outdir(a.outdir, ROOT)     # results/ refused (2); nothing overwritten (9)
    meta = wire.meta_skeleton("l1", "rg_isaac_run.py", argv)   # + commit, digest, driver,
                                                    # renderer, res_hw, camera, labels
    paths.write_pid(outdir); write meta.json        # an ExitError up to here: its code at once
    still before Kit, each failure recorded in meta.json without a Kit launch:
        the body's modules: amr_sim (with mock_qnx and rg_bridge), paths.assert_own(HERE, ROOT)
            (a module from outside this tree: 9), then rgisaac's core, recorder and world2d (Kit:
            scene_isaac, world_isaac); none imports Isaac or numpy at load, and run_main's own
            assert_own after SimulationApp then covers amr_sim and mock_qnx too
        --json-out: none of this process's other files (2), no existing path, in an existing
            directory (9); --video: an existing FIFO (9; vm/take.sh makes it first)
        the sockets, one each per process, bound now and held until the exit path (a bind that
        fails: 9; the RGM1 and control sockets set no SO_REUSEADDR, the decision receiver keeps
        rg_bridge's):
            rx = plant.RxBuffer(--motor-port)            # RGM1; SO_RCVBUF logged; kernel stamps
            receiver = rg.DecisionReceiver(--decision-port)   # RGD1
            ctl = control.Control(--control-port)       # --start-on now: 127.0.0.1:0 instead
        <outdir>/status.log, created with mode "x"
    return paths.run_main(body, here=HERE, root=ROOT, kit_config=kit, meta=meta,
                          meta_path=<outdir>/meta.json)
                                                    # kit: wire.kit_config(--renderer, --res,
                                                    # --cpu-threads) with --world isaac, else None

    def body(ctx):
        if a.world == "isaac":
            h = scene_isaac.build(a)                # warehouse + own layer + robot + mannequins +
                                                    # camera; physx: the physics scene (100 steps/s)
            meta "scene", "assets", "asset_root" = scene_isaac.describe(h)
            if a.plant_model == "physx":            # a failure of either: exit 9
                SimulationManager.setup_simulation(dt=wire.PHYSICS_DT, device=wire.PHYSICS_DEVICE)
                SimulationManager.enable_fabric(True)
            app_utils.play(commit=True)             # the camera delivers data only while playing
            meta["physics"] = scene_isaac.check_physics(h)   # physx: 100 steps/s, cpu, else 9
            world = world_isaac.WorldIsaac(h, model=a.plant_model, shaping=a.drive_shaping)
            if a.render_every:                      # the camera exists with or without --video
                rec = recorder.Recorder(h.camera_path, width=a.res[0], height=a.res[1],
                                        fifo=a.video, frame_log=<outdir>/frames.csv)
                                                    # the --video FIFO cannot be opened: exit 9
                rec.warm_up(world.render, frames=wire.WARMUP_FRAMES)   # (H, W, 3) uint8, else 6
            else:                                   # --render-every 0 (L1s): no camera at all
                rec = recorder.NullRecorder()
        else:
            world, rec = world2d.World2D(a.motion), recorder.NullRecorder()
        pump = world.render                         # Kit: one render; the 2D world: nothing
        ctx.cleanup, in the order they run: core.close_all (joins writer threads, closes takes),
            rec.close, world.close, the sockets and status.log, then meta.json's batches,
            segments, recording and counters
        flush: read ctl, rx and receiver until empty and drop it all (noted, counted in meta.json
            counters.flushed): nothing read them during the set-up, so a GO there may come from
            a controller that gave up and RGM1 from a gate that stopped; a live controller
            resends its GO every second and a gate sends RGM1 every 10 ms
        for batch in ctl.batches(a, pump=pump, drain=(rx, receiver)):   # GO, ACK, RGM1 seen
            with batch:                             # DONE on exit: ok, the Abort's status, error,
                                                    # interrupted
                for i, scn in enumerate(batch.args.scenarios, 1):   # the GO's list (all = five)
                    batch.quiet(wire.QUIET_S, pump=pump, drain=(rx, receiver))   # as sim5
                    Kit: the timeline must play (played again if it stopped, noted and counted)
                    world.reset(seed=batch.args.seed)
                    rec.segment("b%02d.%d.%s" % (batch.n, i, scn))
                    status.log: wire.status_take_header(batch.n, i, scn, seed, duration, batch_id)
                    stream = rg.MotorStream(qnx_ip, rg.plant_timeout_ms(None, plant_timeout_ms))
                    sender = rg.ProposalSender(qnx_ip, proposal_port)   # seq from 1 per take
                    g = core.GateCore(world, scn, batch.args, plant=plant.VirtualTimePlant(stream,
                                      rx), sender=sender, receiver=receiver,
                                      status=(sys.stderr, status_log), out=batch.take_dir(scn),
                                      batch=batch, take=i, recorder=rec, info=<commit, dirty,
                                      digest, physics>, state_to=batch.args.state_udp)
                    core.run_take(g, plant.Pacer(dt=wire.TICK_S, abort_lag_s=a.abort_lag_s))
                    then, also after an Abort (the take's files exist): g.summary appended to the
                    --json-out list, rewritten with wire.write_json_atomic; sender.close()
                    batch.take_done(scn)
            serve mode: flush again (the batch's last take read no control datagram: a GO of
                another batch that came then is dropped, never answered after the DONE)
            meta.json rewritten with the batches so far
        return 0                                    # also when ctl.stopped_idle (a signal while
                                                    # waiting for a GO) and for a signal between
                                                    # batches (none running, none interrupted);
                                                    # 1 when the --video failed; a signal during
                                                    # a batch propagates: DONE interrupted, exit
                                                    # 128 + N

stdout is left to Kit: no JSON goes there. Status lines (amr_sim's format, every 0.5 s of sim time)
go to stderr and <outdir>/status.log, which also holds one '# take ...' header line per take; every
other note starts with "run: ", "control: ", "core: ", "plant: " or the module's own name. The
robot never moves by a decision: only GateCore's plant command does. A GO carries the batch's
scenarios, duration and seed; they replace --scenario, --duration and --seed for that batch.

Outputs, in --outdir (the take directory vm/take.sh makes): meta.json, tool.pid, status.log,
summary.json (--json-out: one list over every take of the process that left a summary, an aborted
take included, with the steps it ran; rewritten after each take), frames.csv (Kit with a camera),
and per batch batchNN/: <scenario>_run.csv, <scenario>_state100.csv, <scenario>_summary.json and
bench_<scenario>.json, the take's information-only timing. meta.json "batches" lists every batch
the process saw, also one that ended before its takes (no-rgm1, a failed directory): n, batch_id,
dir (the batchNN name), go, peer ("ip:port" of the controller, null for --start-on now), status,
takes, planned, label_source. It is rewritten after each batch that reached its takes and once
more at the exit (a serve-mode batch that ended before its takes appears at the next rewrite).

Labels (wire.l1_label_source, per batch): a batch's takes carry the L1 labels of the plant model
only when its GO carries the target binaries' proof (a clean source commit and both sha256, as
qnx_batch.sh --l1 sends them through the relay) from a controller outside 127.0.0.0/8, and
--qnx-ip is outside it too; otherwise (fake_gate.py on loopback, --start-on now, a GO without
that proof) they carry wire.LABEL_FAKE, and a note says why. meta.json's labels are the plant
model's L1 labels until a batch is labelled fake, then the fake label (before the first batch:
fake already for --start-on now or a loopback --qnx-ip). meta.json
"counters": control (Control.counters), rx (RxBuffer.counters and stamp_source), recorder,
takes, summaries, summary_write_errors, timeline_replays, and flushed (the datagrams the flushes
dropped: go, control_other, rgm1, decisions).

Exit codes:
  0         every batch ended DONE ok (one batch; with --serve until a signal while waiting for a
            GO); a signal while waiting for a GO, also between serve-mode batches
  1         an unexpected error (DONE error); the --video failed (the takes went on: their files
            are complete); the summary list could not be written
  2         usage, an output path under results/, a --json-out naming this process's own files
  4         a tick started more than --abort-lag-s late (DONE abort-lag; also in serve mode)
  5         no decision by t = 2 s of the batch's first take (DONE no-decisions; outside serve mode)
  6         the first camera frame is not (H, W, 3) uint8, or none came
  7         no RGM1 from --qnx-ip within 30 s of the ACK or the start (outside serve mode)
  9         setup: a port in use, an output name taken, the --video FIFO, the physics set-up or
            check, the scene, a module loaded from outside this tree
  128 + N   signal N during a batch (DONE interrupted) or during the set-up
In serve mode the statuses ok, bad-go, no-rgm1 and no-decisions wait for the next GO; abort-lag,
error and interrupted end the process (Kit's state is then suspect).
"""
import collections
import os
import signal
import stat
import sys
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
PROG = "rg_isaac_run.py"
NOW_CONTROL_BIND = "127.0.0.1"      # --start-on now: the control socket gets an OS-assigned port
                                    # here (no controller talks to it, so --control-port stays free)
RECORDING_KEYS = ("video", "frames_written", "frames_repeated", "frames_held", "frames_dropped",
                  "video_failed", "first_frame")     # meta.json "recording", from the recorder
FLUSHED_KEYS = ("go", "control_other", "rgm1", "decisions")   # meta.json counters.flushed
FLUSH_READS = 64        # a flush reads each socket at most this often (each read takes up to the
                        # reader's own limit), so a flood cannot hold the runner; then it notes it
FLUSH_NOTE_GOS = 5      # a flush note names at most this many (batch, source) pairs of GOs


def _setup_path():
    """Put sim/isaac, sim and bridge (in this order) in front of sys.path."""
    for p in reversed((HERE, os.path.join(ROOT, "sim"), os.path.join(ROOT, "bridge"))):
        if p not in sys.path:
            sys.path.insert(0, p)


def _note(msg):
    """A note on stderr (stdout is left to Kit)."""
    try:
        sys.stderr.write("run: %s\n" % msg)
        sys.stderr.flush()
    except Exception:           # noqa: BLE001 - stderr itself is gone: nothing could carry it
        pass


def _exit_code_of(e):
    """The exit code of an argparse SystemExit (--help 0, a usage error 2, setup 9)."""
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


def _label_source(a, batch=None):
    """The wire.labels_for source of a batch's takes (core's isaac block and meta.json use it):
    wire.l1_label_source of the batch's GO and controller, so a batch of fake_gate.py, or one
    without the target binaries' proof, is labelled "fake", never QNX. Before any batch: what the
    command line already tells ("fake" for --start-on now, which has no GO, or a loopback
    --qnx-ip; else the plant model's L1 source)."""
    from rgisaac import wire
    if batch is not None:
        return wire.l1_label_source(a.plant_model, qnx_ip=a.qnx_ip, go=batch.go, peer=batch.peer)
    if a.start_on == "now" or wire.is_loopback_ip(a.qnx_ip):
        return "fake"
    return "l1-physx" if a.plant_model == "physx" else "l1-legacy"


def _fake_reason(a, batch):
    """Why a batch is labelled "fake" (for the runner's note)."""
    from rgisaac import wire
    if batch.go is None:
        return "--start-on now: no GO, so nothing proves which gate drives the robot"
    if wire.is_loopback_ip(a.qnx_ip):
        return "--qnx-ip %s is a loopback address: the gate runs on this host" % a.qnx_ip
    peer = batch.peer[0] if batch.peer else None
    if peer is None:
        return "the GO's controller address is unknown"
    if wire.is_loopback_ip(peer):
        return "the GO came from %s, a loopback address" % peer
    return ("the GO carries no proof of the target binaries (a clean source commit and both "
            "sha256, as qnx_batch.sh --l1 sends them): commit %r, bins %r"
            % (batch.go.get("commit"), batch.go.get("bins")))


def _isaacsim_version():
    """Isaac Sim's version string, or None (noted)."""
    try:
        # G1 check: isaacsim.core.version.get_version() (a tuple whose first field is the core
        # version) is importable in the container's ./python.sh after SimulationApp started.
        from isaacsim.core.version import get_version
        version = get_version()
        return str(version[0]) if version else None
    except Exception as e:      # noqa: BLE001 - a missing version is noted, never fatal
        _note("Isaac Sim version unknown (%s: %s)" % (type(e).__name__, e))
        return None


# ----------------------------------------------------------------------------- before Kit
def check_json_out(path, outdir):
    """The --json-out rules (path absolute, as cli.parse gives it): not one of this process's
    other files in outdir (wire.PROCESS_OWN_NAMES but summary.json, or a batchNN name): exit 2;
    not an existing path (the runner never overwrites a file it did not make) and in an existing
    directory: exit 9. Raises wire.ExitError."""
    from rgisaac import wire
    real = os.path.realpath(path)
    out_real = os.path.realpath(outdir)
    name = os.path.basename(real)
    if os.path.dirname(real) == out_real and (
            (name in wire.PROCESS_OWN_NAMES and name != wire.FILE_SUMMARY)
            or wire.BATCH_DIR_RE.match(name)):
        raise wire.ExitError(wire.EXIT_USAGE, "--json-out %s takes the name %s, which belongs to "
                             "the tool processes of the take directory %s" % (path, name, outdir))
    if os.path.lexists(path):
        raise wire.ExitError(wire.EXIT_SETUP, "--json-out %s exists: the runner never overwrites "
                             "a file it did not make (use a new path)" % path)
    parent = os.path.dirname(path)
    if not os.path.isdir(parent):
        raise wire.ExitError(wire.EXIT_SETUP, "--json-out %s: no directory %s" % (path, parent))


def check_video(path):
    """--video must be an existing FIFO (vm/take.sh makes it and starts ffmpeg on it before the
    runner): checked before Kit, so a wrong path never costs a Kit launch. The recorder opens it
    later (no reader then: exit 9 as well). Raises wire.ExitError(EXIT_SETUP)."""
    from rgisaac import wire
    try:
        mode = os.stat(path).st_mode
    except OSError as e:
        raise wire.ExitError(wire.EXIT_SETUP, "--video %s: %s (vm/take.sh makes the FIFO before "
                             "the runner starts)" % (path, e.strerror or e)) from None
    if not stat.S_ISFIFO(mode):
        raise wire.ExitError(wire.EXIT_SETUP, "--video %s is not a FIFO (vm/take.sh makes the "
                             "FIFO; nothing else is written)" % path)


def load_body_modules(world, range_source="truth"):
    """Import, before Kit, every module of this tree the body uses, and check where they came
    from. paths.assert_own checks only modules that are loaded, so without this amr_sim and
    mock_qnx would first load inside the body, after run_main's check and after SimulationApp may
    have changed sys.path. Now a module from elsewhere exits 9 without a Kit launch, and run_main's
    own check after SimulationApp covers every one of them. None of these modules imports Isaac or
    numpy at load (CONTRACT.md section 2).

    amr_sim (which imports mock_qnx and rg_bridge) is checked before rgisaac's modules import it;
    rgisaac's modules load through the rgisaac package, whose location the same check covers.
    Raises wire.ExitError(EXIT_SETUP) for a module that cannot be imported or comes from outside
    this tree."""
    from rgisaac import paths, wire
    try:
        import amr_sim  # noqa: F401  (imports mock_qnx and rg_bridge)
    except ImportError as e:
        raise wire.ExitError(wire.EXIT_SETUP, "cannot import amr_sim: %s" % e) from None
    paths.assert_own(HERE, ROOT)                    # ExitError(9): "<module> loaded from ..."
    try:
        from rgisaac import core, recorder, world2d  # noqa: F401
        if world == "isaac":
            from rgisaac import scene_isaac, world_isaac  # noqa: F401
        if range_source != "truth":
            from rgisaac import camrange, detector  # noqa: F401
    except ImportError as e:
        raise wire.ExitError(wire.EXIT_SETUP, "cannot import the runner's modules: %s"
                             % e) from None


def _drop_all(read):
    """Call read() (a drain that returns a list) until it returns an empty list, at most
    FLUSH_READS times. Returns (the number of items dropped, True when the last read came back
    empty). DecisionReceiver.drain returns only valid decisions, so for it "empty" may also mean a
    read of invalid datagrams only (they are dropped as well)."""
    n = 0
    for _ in range(FLUSH_READS):
        got = read()
        if not got:
            return n, True
        n += len(got)
    return n, False


class Held:
    """What the runner opens before Kit and holds until the exit path: the RGM1 receiver (rx), the
    decision receiver (receiver), the control endpoint (ctl) and status.log (status_log).

    open() binds and opens them in that order and raises wire.ExitError(EXIT_SETUP) for a port in
    use or a file that cannot be created; close() closes whatever exists, is idempotent and never
    raises (a failing close is noted). The objects stay reachable after close(), so meta.json can
    still be given their counters."""

    def __init__(self):
        self.rx = None
        self.receiver = None
        self.ctl = None
        self.status_log = None
        self.closed = False

    def open(self, a, outdir):
        import rg_bridge as rg
        from rgisaac import control, plant, wire
        # G1 check: sockets bound before SimulationApp(...) keep working once Kit runs, also
        # after a long first start (the first GO wait and RGM1 wait show it). What queued on them
        # during Kit's start is read and dropped by Runner.flush_queues before the first GO wait.
        self.rx = plant.RxBuffer(a.motor_port)          # ExitError(9): no SO_REUSEADDR here
        # DecisionReceiver's constructor binds after it made its socket, and leaves that socket
        # open when bind() fails; built in two steps, the half-built object can still be closed.
        receiver = rg.DecisionReceiver.__new__(rg.DecisionReceiver)
        try:
            receiver.__init__(a.decision_port)
        except OSError as e:
            sock = getattr(receiver, "sock", None)
            if sock is not None:
                sock.close()
            raise wire.ExitError(wire.EXIT_SETUP, "cannot bind the decision receiver to port %d: "
                                 "%s" % (a.decision_port, e.strerror or e)) from None
        self.receiver = receiver
        if a.start_on == "go":
            self.ctl = control.Control(a.control_port)  # ExitError(9) when the port is in use
        else:
            self.ctl = control.Control(0, NOW_CONTROL_BIND)
        path = os.path.join(outdir, wire.FILE_STATUS_LOG)
        try:
            self.status_log = open(path, "x", encoding="ascii", errors="replace")
        except OSError as e:
            raise wire.ExitError(wire.EXIT_SETUP, "cannot create %s: %s"
                                 % (path, e.strerror or e)) from None

    def close(self):
        if self.closed:
            return
        self.closed = True
        for name in ("status_log", "ctl", "receiver", "rx"):
            obj = getattr(self, name)
            if obj is None:
                continue
            try:
                obj.close()
            except Exception as e:      # noqa: BLE001 - the exit path goes on
                _note("closing %s failed: %s: %s" % (name, type(e).__name__, e))


def batch_record(b, label_source=None):
    """The meta.json "batches" entry of a control.Batch (label_source: _label_source of it)."""
    return {"n": b.n, "batch_id": b.batch_id,
            "dir": os.path.basename(b.dir) if b.dir else None,
            "go": None if b.go is None else dict(b.go),
            "peer": None if b.peer is None else "%s:%d" % (b.peer[0], b.peer[1]),
            "status": b.status, "takes": b.takes, "planned": b.planned,
            "label_source": label_source}


def _keep_playing(app_utils):
    """Kit, before each take: play the timeline again when it is not playing (the camera
    delivers data only while it plays, and a serve-mode runner may wait for hours between GOs).
    Returns True when it had to. An exception propagates (DONE error): Kit's state is suspect."""
    # G1 check: the timeline keeps playing through a long serve-mode wait of render() pumping; if
    # it stopped, play(commit=True) brings it back, and the take's reset() and first physics_step
    # work on the physx articulation as after the first play (WorldIsaac raises otherwise).
    if app_utils.is_playing():
        return False
    app_utils.play(commit=True)
    _note("the timeline had stopped before a take: played again (counted in meta.json "
          "counters.timeline_replays)")
    return True


# ----------------------------------------------------------------------------- the body
class Runner:
    """One runner process after the pre-Kit checks: body(ctx) is what paths.run_main runs."""

    def __init__(self, a, meta, meta_path, outdir, held, info):
        self.a = a
        self.meta = meta
        self.meta_path = meta_path
        self.outdir = outdir
        self.held = held
        self.info = info                # GateCore's info: source_commit, dirty, image_digest,
                                        # physics
        self.world = None
        self.rec = None
        self.cam_model = None           # shadow and camera takes: the detector, loaded once
        self.cam_read = None            # () -> (rgb, depth) of the front robot camera
        self.cam_read_side = None       # (i) -> (rgb, depth) of wire.CAM_SIDES[i]
        self.app_utils = None           # Kit: isaacsim.core.experimental.utils.app
        self.summaries = []
        self.summary_errors = 0
        self.timeline_replays = 0
        self.flushed = dict.fromkeys(FLUSHED_KEYS, 0)
        self.status_log_failed = False

    # ------------------------------------------------------------------ set-up
    def body(self, ctx):
        from rgisaac import core, recorder, wire, world2d
        a = self.a
        ctx.cleanup.append(self.record_meta)        # runs last: everything is closed by then
        ctx.cleanup.append(self.held.close)
        if a.world == "isaac":
            self.setup_isaac(ctx)
        else:
            self.world = world2d.World2D(a.motion)
            ctx.cleanup.append(self.world.close)
            self.rec = recorder.NullRecorder()
        ctx.cleanup.append(core.close_all)          # runs first: joins writer threads, closes takes
        self.write_meta()
        rc = self.serve()
        if a.video is not None:
            self.rec.close()                        # the queued frames reach ffmpeg first
            if self.rec.counters()["video_failed"]:
                _note("the video %s failed (see the recorder's note); the takes' files are "
                      "complete" % a.video)
                return wire.EXIT_ERROR
        return rc

    def setup_isaac(self, ctx):
        import isaacsim.core.experimental.utils.app as app_utils
        from rgisaac import recorder, scene_isaac, wire, world_isaac
        a, meta = self.a, self.meta
        meta["isaacsim_version"] = _isaacsim_version()
        h = scene_isaac.build(a)                    # ValueError or ExitError(9) on failure
        desc = scene_isaac.describe(h)
        meta.update({"scene": desc, "assets": desc.get("assets", []),
                     "asset_root": desc.get("asset_root")})
        if a.plant_model == "physx":
            self.setup_physics()
        try:
            # G1 check: play(commit=True) after setup_simulation starts the physics views that
            # WorldIsaac's articulation needs (it is built while the timeline plays), and the
            # camera delivers data from then on.
            app_utils.play(commit=True)
        except Exception as e:
            traceback.print_exc()
            raise wire.ExitError(wire.EXIT_SETUP, "the timeline could not be played: %s: %s"
                                 % (type(e).__name__, e)) from e
        self.app_utils = app_utils
        physics = scene_isaac.check_physics(h)      # physx: 100 steps/s, dt, cpu, else exit 9
        meta["physics"] = physics
        self.info["physics"] = physics
        world = world_isaac.WorldIsaac(h, model=a.plant_model, shaping=a.drive_shaping)
        self.world = world
        ctx.cleanup.append(world.close)
        meta["wheel_calibration"] = world.describe().get("wheel_calibration")
        if not a.render_every:                      # --render-every 0 (L1s): no camera at all
            self.rec = recorder.NullRecorder()
            return
        rec = recorder.Recorder(h.camera_path, width=a.res[0], height=a.res[1], fifo=a.video,
                                frame_log=os.path.join(self.outdir, wire.FILE_FRAMES))
        self.rec = rec
        ctx.cleanup.append(rec.close)
        if a.video is not None and rec.counters()["video_failed"]:
            raise wire.ExitError(wire.EXIT_SETUP, "the video %s cannot be written (see the "
                                 "recorder's note)" % a.video)
        rec.warm_up(world.render, frames=wire.WARMUP_FRAMES)   # ExitError(6) on a wrong frame
        if a.range_source != "truth":
            self.setup_camera()

    def setup_camera(self):
        """Shadow and camera takes: the pinned detector, loaded and warmed once, and the four
        robot cameras' sensors (wire.CAM_FRONT and wire.CAM_SIDES) with their RGB and depth
        annotators, rendered until every one gives both images (at most wire.WARMUP_FRAMES +
        wire.WARMUP_EXTRA_MAX renders, as the recorder's warm-up). Any failure, no image
        included, is a setup failure: its traceback when there is one, then exit 9."""
        from rgisaac import detector, recorder, wire
        a = self.a
        warm = wire.WARMUP_FRAMES + wire.WARMUP_EXTRA_MAX
        ready = False
        try:
            model = detector.YoloxOnnx(a.cam_model, ort_dir=a.cam_ort_dir)
            model.warm()
            sensors = [recorder.make_sensor(cam.prim, cam.res_hw, annotator=(
                wire.CAM_RGB_ANNOTATOR, wire.CAM_DEPTH_ANNOTATOR))
                for cam in (wire.CAM_FRONT,) + wire.CAM_SIDES]

            def read_one(sensor):
                return (recorder.read_frame(sensor, wire.CAM_RGB_ANNOTATOR)[0],
                        recorder.read_frame(sensor, wire.CAM_DEPTH_ANNOTATOR)[0])

            def read():
                return read_one(sensors[0])

            def read_side(i):
                return read_one(sensors[1 + i])

            for _ in range(warm):       # get_data gives None until the annotators have data
                self.world.render()
                images = (read(),) + tuple(read_side(i) for i in range(len(wire.CAM_SIDES)))
                ready = all(rgb is not None and depth is not None for rgb, depth in images)
                if ready:
                    break
        except Exception as e:
            traceback.print_exc()
            raise wire.ExitError(wire.EXIT_SETUP, "the robot camera range could not be set up: "
                                 "%s: %s" % (type(e).__name__, e)) from e
        if not ready:
            raise wire.ExitError(wire.EXIT_SETUP, "the robot camera range could not be set up: "
                                 "no RGB and depth image from every robot camera after %d "
                                 "renders (does the timeline play?)" % warm)
        self.cam_model = model
        self.cam_read = read
        self.cam_read_side = read_side

    def setup_physics(self):
        """physx: the simulation on the CPU at the physics scene's 10 ms step, Fabric on. Any
        failure (the import included) is a setup failure: its traceback, then exit 9."""
        from rgisaac import wire
        try:
            from isaacsim.core.simulation_manager import SimulationManager
            # G1 check: setup_simulation(dt=0.01, device="cpu") is accepted before play (6.2 API:
            # setup_simulation(dt=None, device=None), enable_fabric(enable)), and
            # scene_isaac.check_physics reads 100 steps per second and the cpu device back.
            SimulationManager.setup_simulation(dt=wire.PHYSICS_DT, device=wire.PHYSICS_DEVICE)
            SimulationManager.enable_fabric(True)
        except Exception as e:
            traceback.print_exc()
            raise wire.ExitError(wire.EXIT_SETUP, "physics set-up failed (setup_simulation(dt=%g, "
                                 "device=%r), enable_fabric(True)): %s: %s"
                                 % (wire.PHYSICS_DT, wire.PHYSICS_DEVICE, type(e).__name__,
                                    e)) from e

    def note_ready(self):
        a, h = self.a, self.held
        where = ("RGM1 from %s on UDP %d, decisions on UDP %d, proposals to %s:%d, world %s, "
                 "plant model %s" % (a.qnx_ip, h.rx.port, a.decision_port, a.qnx_ip,
                                     a.proposal_port, a.world, a.plant_model))
        if a.start_on == "go":
            _note("ready: waiting for GO on UDP %d%s; %s"
                  % (h.ctl.port, " (serve mode)" if a.serve else "", where))
        else:
            _note("starting one batch now (--start-on now; no control messages): %s, %g s, seed "
                  "%d; %s" % (",".join(a.scenarios), a.duration, a.seed, where))

    # ------------------------------------------------------------------ batches and takes
    def serve(self):
        """The batch loop, from the end of the set-up: the flush, the ready note, the batches.
        Returns 0, also for a signal while no batch runs (waiting for a GO, or between batches:
        every batch so far has ended, none of them interrupted). Aborts, errors and a signal
        during a batch propagate (the exit code of the exception)."""
        from rgisaac import wire
        h, a = self.held, self.a
        pump = self.world.render
        drain = (h.rx, h.receiver)
        self.flush_queues("during the set-up")
        self.note_ready()
        batches = h.ctl.batches(a, pump=pump, drain=drain)
        try:
            for batch in batches:
                if _label_source(a, batch) == "fake":
                    _note("batch %s: its takes are labelled \"%s\" (%s); such takes never reach "
                          "the video" % (batch.batch_id, wire.LABEL_FAKE, _fake_reason(a, batch)))
                with batch:
                    for i, scn in enumerate(batch.args.scenarios, 1):
                        batch.quiet(wire.QUIET_S, pump=pump, drain=drain)
                        self.run_take(batch, i, scn)
                        batch.take_done(scn)
                if a.serve:                         # the next GO wait follows
                    self.flush_queues("during batch %d" % batch.n)
                self.record_meta()
                self.write_meta()
        except KeyboardInterrupt:
            # A signal inside a batch ended it with DONE interrupted (Batch.__exit__, or the
            # batch generator during the RGM1 wait). One that came after a batch was handed over
            # and before its `with` began left it without a status: it gets DONE interrupted
            # here. Any other signal came between batches: no batch runs, exit 0.
            history = h.ctl.history
            cut = [b for b in history if b.status in (None, "interrupted")]
            if not cut:
                _note("a signal after batch %d ended: stopping, no batch is running (exit 0)"
                      % (history[-1].n if history else 0))
                return wire.EXIT_OK
            for b in cut:
                if b.status is None:
                    b.done("interrupted")
            raise
        finally:
            batches.close()
        if h.ctl.stopped_idle:
            _note("stopped by a signal while waiting for a GO (exit 0)")
        return wire.EXIT_OK

    def flush_queues(self, when):
        """Read the control, RGM1 and decision sockets until they are empty and drop it all.
        `when` names what kept them unread: "during the set-up" (Kit's start, the scene, the
        warm-up; called before the first GO wait, and before the RGM1 wait of --start-on now) or
        "during batch N" (its last take reads no control datagram; called before the next GO wait
        of a serve-mode runner).

        What queued meanwhile cannot be told apart from fresh traffic later. A GO may come from a
        controller that has given up: every relay sends from the same socket C address, so the
        ACK would reach the next relay as another batch's, and the batch would run on a gate
        that was started for another one. RGM1 datagrams of a gate that has stopped would pass
        the next batch's RGM1 check. Nothing live is lost: a controller resends its GO every
        wire.GO_RESEND_S until an ACK, a gate sends RGM1 every 10 ms, and decisions count only
        during takes. Each dropped datagram is counted in self.flushed (meta.json
        counters.flushed); a note names the GOs by batch and source. Each socket is read at most
        FLUSH_READS times; a socket that was still not empty then is noted."""
        from rgisaac import wire
        h = self.held
        gos = collections.Counter()                 # (batch id, "ip:port") -> GO datagrams
        other = 0                                   # ACK, DONE and refused control datagrams
        control_empty = False
        for _ in range(FLUSH_READS):
            invalid = h.ctl.counters()["invalid"]
            msgs = h.ctl.poll()                     # valid messages; refusals are only counted
            refused = h.ctl.counters()["invalid"] - invalid
            other += refused
            for msg, src in msgs:
                if msg["type"] == "GO":
                    gos[(msg["batch"], "%s:%d" % (src[0], src[1]))] += 1
                else:
                    other += 1
            if not msgs and not refused:
                control_empty = True
                break
        rgm1, rx_empty = _drop_all(h.rx.drain)
        decisions, receiver_empty = _drop_all(h.receiver.drain)
        n_go = sum(gos.values())
        for key, n in (("go", n_go), ("control_other", other), ("rgm1", rgm1),
                       ("decisions", decisions)):
            self.flushed[key] += n
        full = [name for name, empty in (("control", control_empty), ("RGM1", rx_empty),
                                         ("decision", receiver_empty)) if not empty]
        if not (n_go or other or rgm1 or decisions or full):
            return
        text = "dropped what queued unread %s: %d GO" % (when, n_go)
        if n_go:
            named = ["batch %s from %s (%d)" % (b, src, n)
                     for (b, src), n in list(gos.items())[:FLUSH_NOTE_GOS]]
            if len(gos) > FLUSH_NOTE_GOS:
                named.append("%d more" % (len(gos) - FLUSH_NOTE_GOS))
            text += " (%s)" % ", ".join(named)
        text += ", %d other control, %d RGM1 and %d decision datagrams" % (other, rgm1, decisions)
        if n_go:
            text += "; a controller still waiting resends its GO every %g s" % wire.GO_RESEND_S
        if full:
            text += ("; the %s socket was still not empty after %d reads: the rest is read as new"
                     % (" and ".join(full), FLUSH_READS))
        _note(text)

    def run_take(self, batch, i, scn):
        import rg_bridge as rg
        from rgisaac import core, plant, wire
        args = batch.args
        if self.app_utils is not None and _keep_playing(self.app_utils):
            self.timeline_replays += 1
        self.world.reset(seed=args.seed)
        label = "b%02d.%d.%s" % (batch.n, i, scn)
        self.rec.segment(label)
        self.status_header(wire.status_take_header(batch.n, i, scn, args.seed, args.duration,
                                                   batch.batch_id))
        _note("take %s: scenario %s, seed %d, %g s, batch %s (take %d of %d)"
              % (label, scn, args.seed, args.duration, batch.batch_id, i, batch.planned))
        stream = rg.MotorStream(args.qnx_ip, rg.plant_timeout_ms(None, args.plant_timeout_ms))
        sender = rg.ProposalSender(args.qnx_ip, args.proposal_port)
        cam = None
        if args.range_source != "truth":            # a new worker and ranger per take
            from rgisaac import camrange
            cam = camrange.CamRange(self.cam_model, args.people_look, self.cam_read,
                                    self.cam_read_side)
        try:
            g = core.GateCore(self.world, scn, args,
                              plant=plant.VirtualTimePlant(stream, self.held.rx),
                              sender=sender, receiver=self.held.receiver,
                              status=self.status_files(), out=batch.take_dir(scn), batch=batch,
                              take=i, recorder=self.rec,
                              info=dict(self.info, label_source=_label_source(self.a, batch)),
                              state_to=args.state_udp, cam=cam)
            pacer = plant.Pacer(dt=wire.TICK_S, abort_lag_s=args.abort_lag_s)
            try:
                core.run_take(g, pacer)
            except BaseException:
                self.keep_summary(g, label, fatal=False)   # the take's own exception wins
                raise
            self.keep_summary(g, label, fatal=True)
        finally:
            sender.close()
            if cam is not None:
                cam.close()
                import json
                _note("take %s: camera stats %s" % (label, json.dumps(cam.stats(),
                                                                       sort_keys=True)))
        self.note_take(label, g.summary)

    def keep_summary(self, g, label, *, fatal):
        """Append the take's summary to the --json-out list and rewrite it. A failed write is
        noted, and raised as wire.ExitError(EXIT_ERROR) when `fatal` (after a take that ended
        well; after an exception that exception is the one to report)."""
        from rgisaac import wire
        s = g.summary
        if s is None:
            _note("take %s left no summary (see the notes above); %s does not list it"
                  % (label, self.a.json_out))
            return
        self.summaries.append(s)
        try:
            wire.write_json_atomic(self.a.json_out, self.summaries)
        except Exception as e:      # noqa: BLE001 - noted; raised below when fatal
            self.summary_errors += 1
            _note("%s not written after take %s: %s: %s"
                  % (self.a.json_out, label, type(e).__name__, e))
            if fatal:
                raise wire.ExitError(wire.EXIT_ERROR, "the summary list %s could not be written: "
                                     "%s: %s" % (self.a.json_out, type(e).__name__, e)) from e

    @staticmethod
    def note_take(label, summary):
        block = (summary or {}).get("isaac") or {}
        failed = sorted(k for k, v in (block.get("verdicts") or {}).items() if v != "PASS")
        _note("take %s done: verdict %s%s" % (label, block.get("verdict"),
                                               "; failed: " + ", ".join(failed) if failed else ""))

    def status_files(self):
        """GateCore's status files: stderr and status.log (stderr alone once status.log failed)."""
        f = self.held.status_log
        if f is None or self.status_log_failed:
            return (sys.stderr,)
        return (sys.stderr, f)

    def status_header(self, line):
        f = self.held.status_log
        if f is None or self.status_log_failed:
            return
        try:
            f.write(line + "\n")
            f.flush()
        except (OSError, ValueError) as e:
            self.status_log_failed = True
            _note("status.log cannot be written (%s): status lines go to stderr only from now on"
                  % e)

    # ------------------------------------------------------------------ meta.json
    def record_meta(self):
        """meta.json's batches, segments, recording and counters from what exists (after each
        batch, and as the last cleanup of the exit path). Once a batch is labelled "fake",
        meta.json's labels are the fake label: the process's video then holds such takes."""
        from rgisaac import wire
        meta, h, rec = self.meta, self.held, self.rec
        history = h.ctl.history if h.ctl is not None else ()
        meta["batches"] = [batch_record(b, _label_source(self.a, b)) for b in history]
        if any(b["label_source"] == "fake" for b in meta["batches"]):
            meta["labels"] = list(wire.labels_for("fake", range_source=self.a.range_source,
                                                   look=self.a.people_look))
        rc = None
        if rec is not None:
            rc = rec.counters()
            meta["recording"] = {key: rc.get(key) for key in RECORDING_KEYS}
            meta["segments"] = rec.segments()
        rx = None
        if h.rx is not None:
            rx = dict(h.rx.counters())
            rx["stamp_source"] = h.rx.stamp_source
        meta["counters"] = {
            "control": h.ctl.counters() if h.ctl is not None else None,
            "rx": rx,
            "recorder": rc,
            "takes": sum(b.takes for b in history),
            "summaries": len(self.summaries),
            "summary_write_errors": self.summary_errors,
            "timeline_replays": self.timeline_replays,
            "flushed": dict(self.flushed),
        }

    def write_meta(self):
        """meta.json now (exit_code still null); a failure is noted, the exit path writes again."""
        from rgisaac import wire
        try:
            wire.write_json_atomic(self.meta_path, self.meta)
        except Exception as e:      # noqa: BLE001 - noted; run_main writes it again at the end
            _note("meta.json not updated: %s: %s (the exit path writes it again)"
                  % (type(e).__name__, e))


# ----------------------------------------------------------------------------- main
def main(argv=None):
    """The main flow above. Returns the exit code (with Kit, app.close ends the process first)."""
    _setup_path()
    from rgisaac import cli, paths, wire
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        a = cli.parse(argv)
    except SystemExit as e:                     # --help, a usage error (2), rg_bridge missing (9)
        return _exit_code_of(e)

    try:                                        # before Kit: the outputs of this process
        outdir = paths.check_outdir(a.outdir, ROOT)
        meta_path = os.path.join(outdir, wire.FILE_META)
        commit, dirty = paths.source_commit(ROOT)
        camera = a.world == "isaac" and a.render_every > 0
        meta = wire.meta_skeleton("l1", PROG, argv)
        meta.update({"source_commit": commit, "dirty": dirty,
                     "image_digest": os.environ.get(wire.ENV_IMAGE_DIGEST) or None,
                     "driver_version": os.environ.get(wire.ENV_DRIVER_VERSION) or None,
                     "renderer": a.renderer if a.world == "isaac" else None,
                     "res_hw": list(a.res_hw) if camera else None,
                     "camera": a.camera if camera else None,
                     "labels": list(wire.labels_for(_label_source(a),
                                                    range_source=a.range_source,
                                                    look=a.people_look))})
        paths.write_pid(outdir)
        wire.write_json_atomic(meta_path, meta)
    except wire.ExitError as e:
        _note("%s (exit %d)" % (e, e.code))
        return e.code
    except (OSError, ValueError) as e:
        _note("setup: %s: %s (exit %d)" % (type(e).__name__, e, wire.EXIT_SETUP))
        return wire.EXIT_SETUP
    except KeyboardInterrupt:
        _note("interrupted (exit %d)" % wire.signal_exit_code(signal.SIGINT))
        return wire.signal_exit_code(signal.SIGINT)

    held = Held()
    try:                                        # still before Kit: modules, paths, ports, the log
        load_body_modules(a.world, a.range_source)
        check_json_out(a.json_out, outdir)
        if a.video is not None:
            check_video(a.video)
        held.open(a, outdir)
    except wire.ExitError as e:
        held.close()
        return _finish_pre_kit(meta, meta_path, e.code, str(e), wire)
    except KeyboardInterrupt:
        held.close()
        return _finish_pre_kit(meta, meta_path, wire.signal_exit_code(signal.SIGINT),
                               "interrupted", wire)
    except Exception as e:                      # noqa: BLE001 - recorded, never silent
        held.close()
        traceback.print_exc()
        return _finish_pre_kit(meta, meta_path, wire.EXIT_ERROR,
                               "unexpected error %s: %s" % (type(e).__name__, e), wire)

    runner = Runner(a, meta, meta_path, outdir, held,
                    {"source_commit": commit, "dirty": dirty,
                     "image_digest": meta["image_digest"], "physics": None})
    kit = wire.kit_config(a.renderer, a.res, a.cpu_threads) if a.world == "isaac" else None
    try:
        return paths.run_main(runner.body, here=HERE, root=ROOT, kit_config=kit, meta=meta,
                              meta_path=meta_path)
    finally:
        held.close()                            # also when Kit or assert_own failed: no body ran


if __name__ == "__main__":
    sys.exit(main())
