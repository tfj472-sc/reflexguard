#!/usr/bin/env python3
"""smoke_g1.py -- the bring-up checks in one Kit launch: the facts the other modules leave
UNCONFIRMED until the first GPU session (robot DOF names and wheel geometry, warehouse floor
occupancy and offset, the camera sensor, explicit stepping, the physics scene, a kinematic robot
staying posed, signal dispositions inside Kit, kernel stamps in the container's Python, asset
licences). Internal: its reports are git-ignored and never published. (Build group F5.)

Runs: the Isaac Sim 6.2 container:
    ./python.sh /work/<src>/sim/isaac/smoke_g1.py --renderer RaytracedLighting --out /out/g1
Every flag: rgisaac/cli.py SMOKE_FLAGS (checks: robot, occupancy, camera, stepping, physics,
kinematic, calibration, signals, timing, sockets, deps; --only picks some). Like every Kit tool it
parses, checks its --outdir, writes meta.json (tier "smoke") and tool.pid before Kit, imports the
modules of this tree its checks use (so paths.run_main's assert_own covers them), and ends
through paths.run_main with SimulationApp(wire.kit_config(a.renderer, (1280, 720),
a.cpu_threads)).

Writes <outdir>/report.txt (human, timing included), <outdir>/report.json (one key per check:
{"ok": bool, "facts": {...}, "error": str|null}; no timing values: the "timing" entry only names
bench_smoke.json) and <outdir>/bench_smoke.json (the timing facts, information only):
  robot      for each --robots asset: DOF names, wheel radius and base from the geometry,
             footprint bounding box
  occupancy  for each --envs asset: a floor-occupancy map, the proposed offset so that a clear
             area covers x 0..12, y 0..10, and the prims to deactivate inside it
  camera     recorder.make_sensor at (720, 1280) and (1080, 1920): shape and dtype (and that the
             CameraSensor resolution is (height, width)); the device of the returned array; the
             count of (None, info) during warm-up; whether get_data(out=...) works; tick_rate 0
             against None: which gives one fresh frame per render() while the timeline plays;
             whether app_utils.is_playing() is still True after --pump-s of render() pumping
  stepping   step(update_fabric=True) then render() shows the new pose of a falling body, and
             after how many render() calls get_data returns it (0: the current frame; 1: one
             render late); whether render() alone moves the body; the same without
             update_fabric (the body's height is read only after the renders that show a step)
  physics    every physics scene prim found (paths), and scene_isaac.check_physics facts after
             setup_simulation(dt=0.01, device="cpu"): steps per second, dt, device (reported,
             not raised)
  kinematic  with fabric off, a posed robot with physics disabled stays put across 100 render()
             calls and 20 explicit physics steps, while a control rigid body falls (so the
             readings can see physics motion); then, with fabric off and on, whether each kind
             of pose write shows in the frames: a mannequin (scene_own's USD ops, the robot
             fixed), the robot alone (its XformPrim), the camera (its USD ops)
  calibration  the calibration drives of G1b (world_isaac.calibrate) on the physx stage the
             runner builds, env "none", drive shaping "none": 0.5 m/s for 4 s must cover 2.0 m
             within 5 %, 0.5 rad/s for 2 pi s must turn 180 degrees within 5 degrees; the facts
             are the world's physx_facts() ('physx', read first: kept when a drive raises) and
             calibrate()'s report, whose 'proposed' wheel radius and base go into
             world_isaac.WHEEL_CALIBRATION (then run the check again); fails when out of
             tolerance. Then 'look': on the same world, 0.5 m/s for 2 s from the start in the
             runner's own tick order (fabric updated on render ticks only; on each the scene
             drawn, rendered and the frame read), seen from the side: physics must move the
             robot at least 0.5 m and the frames must show it (look_moved: the run's first and
             last frames differ, the start state drawn before the camera warms up; stills
             look_start and look_end), else it fails (our robot: rerun with --physx-robot
             look=twin). Then 'fidelity' on a new world with drive shaping "legacy":
             world_isaac.rest_check and parity_check against the 2D legacy model, information
             only (out of bounds is a fact; an exception fails the check)
  signals    the SIGINT, SIGTERM, SIGHUP and SIGPIPE dispositions right after SimulationApp
             started (did Kit replace Python's?), and after paths.install_signals()
  timing     per-call times of step, render and get_data (bench_smoke.json and report.txt only)
  sockets    SO_TIMESTAMPNS through recvmsg in this Python; the effective SO_RCVBUF
  deps       the stage's dependency list (UsdUtils.ComputeAllDependencies), each with its
             folder's LICENSE sha256 (wire.EXPECTED_ASSET_LICENSE)
A failing check is recorded and the next one runs. Exit codes: 0 when the report was written
(whatever it found), 1 when it could not be, 2 usage, 9 setup (output taken, foreign module).

How the checks run: each builds its own stage through scene_isaac.build (or references an asset
on a bare stage), so the smoke also exercises our scene code. A check whose sub-step fails keeps
the facts of the others and is marked failed. The three report files are rewritten after every
check (atomically), so a crash of Kit keeps the results so far. Stills (PNG, through
recorder.write_png) go to <outdir>/stills/: each env with our layer (C1, C3), each robot close
up, and the start and end of the look run, for the frame check. The signal dispositions "right
after SimulationApp started" are taken by a wrapper around paths.install_signals (run_main
calls it right after SimulationApp), both as Python sees them and, on Linux, as the C-level
handler addresses from sigaction(2) and the SigIgn/SigCgt masks of /proc/self/status. The
'signals' check also sends this process one SIGINT and reports whether it arrived as
KeyboardInterrupt, but only while SIGINT's handler is still the one install_signals set
(Python's and the C-level one): if Kit replaced it, the signal could end the process, so the
check is marked failed instead.
Frames are compared numerically (frame_delta), never by their bytes: RTX may render an
unchanged scene to different bytes (temporal anti-aliasing), so a change counts only when it
clearly exceeds the noise floor of renders of the unchanged scene (changed()). Every check that
depends on fabric sets it (SimulationManager.enable_fabric); fresh() restores Kit's own setting
(read before the first check), so the checks do not depend on their order.
"""
import gc
import hashlib
import math
import os
import signal
import socket
import struct
import sys
import time
import traceback
import types

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))

TOOL = "smoke_g1.py"
STILLS_DIR = "stills"
KIT_RES = (1280, 720)               # (W, H) of SimulationApp's window, as the docstring says
SMOKE_SIGNALS = ("SIGINT", "SIGTERM", "SIGHUP", "SIGPIPE")
SELF_SIGNAL_TEST = True             # 'signals': deliver one SIGINT to this process
SELF_SIGNAL_WAIT_S = 2.0
FRESH_RENDERS = 20                  # 'camera': renders of the fresh-frame test per tick rate
KINEMATIC_RENDERS = 100             # 'kinematic'
STEPS = 20                          # 'stepping': physics steps per phase (0.2 s of fall)
TIMING_ITERATIONS = 200             # 'timing'
STEP_FALL_MIN_M = 0.05              # 'stepping', 'kinematic': a body must fall at least this far
POSE_TOL_M = 1e-6                   # 'kinematic': allowed drift
LICENSE_WALK_MAX = 12               # 'deps': parent folders tried for the nearest LICENSE
BODY_SIZE_M, BODY_MASS_KG = 0.5, 5.0    # the falling cube of 'stepping' and 'kinematic'
STEP_BODY_XYZ = (6.0, 5.0, 2.0)         # 'stepping': in the camera's view
CONTROL_BODY_XYZ = (9.0, 3.0, 1.5)      # 'kinematic': out of the camera's view
SMOKE_BODY_PRIM = "/World/SmokeBody"
# 'kinematic': the camera frames the robot at (3, 2) and person 0 next to it
KIN_ROBOT = (3.0, 2.0, 0.5)
KIN_PEOPLE = [[4.0, 2.9], [6.15, 9.0], [1.0, 5.0]]
KIN_EYE, KIN_TARGET = [4.8, 0.2, 1.6], [3.4, 2.4, 0.5]
KIN_MOVES = {"mannequin_dx_m": -0.6, "robot_dx_m": 0.4, "camera_dx_m": 0.3}
SHOWS_PROBES = ("mannequin_flush",)   # _shows entries that are diagnostics, not write verdicts
# 'calibration' look run: the physx robot drives straight ahead from the start in the runner's
# tick order, the camera looking at it from the side
LOOK_EYE = (1.5, -2.0, 1.2)
LOOK_TARGET = (1.6, 1.0, 0.2)
LOOK_SPEED_MPS = 0.5
LOOK_TICKS = 200                    # 2 s: 50 render ticks at wire.RENDER_EVERY_DEFAULT
LOOK_MIN_MOVE_M = 0.5               # physics must move the robot at least this far (the drive
                                    # covers about 1 m)

# Frame comparison: RTX may render an unchanged scene to different bytes (temporal
# anti-aliasing), so frames are compared numerically against the noise floor of renders of the
# unchanged scene, never by their hashes.
DIFF_LEVEL = 24             # a pixel differs when one of its RGB values differs by more (0..255)
CHANGE_FACTOR = 4.0         # a change: more differing pixels than this many noise floors ...
CHANGE_MIN_FRACTION = 5e-4  # ... and at least this fraction of the frame (461 px at 1280 x 720)
DOMINANT_FACTOR = 4.0       # latency_verdict: the first delta this many times the second's
NOISE_RENDERS = 3           # renders of the unchanged scene before a change (2 noise deltas)


def _setup_path():
    """Put sim/isaac, sim and bridge (in this order) in front of sys.path."""
    for p in reversed((HERE, os.path.join(ROOT, "sim"), os.path.join(ROOT, "bridge"))):
        if p not in sys.path:
            sys.path.insert(0, p)


# =============================================================================== helpers
def jsonable(x, depth=0):
    """x with tuples as lists, numpy-like scalars and arrays as Python values, non-finite floats
    as strings and anything else as str(x): always JSON-serialisable (allow_nan=False)."""
    if depth > 24:
        return repr(x)
    if x is None or isinstance(x, (bool, int, str)):
        return x
    if isinstance(x, float):
        return x if math.isfinite(x) else repr(x)
    if isinstance(x, dict):
        return {str(k): jsonable(v, depth + 1) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [jsonable(v, depth + 1) for v in x]
    if isinstance(x, (set, frozenset)):
        return [jsonable(v, depth + 1) for v in sorted(x, key=repr)]
    if getattr(x, "shape", None) == () and callable(getattr(x, "item", None)):
        try:
            return jsonable(x.item(), depth + 1)
        except Exception:
            return str(x)
    if callable(getattr(x, "tolist", None)):
        try:
            return jsonable(x.tolist(), depth + 1)
        except Exception:
            return str(x)
    return str(x)


def describe_error(e):
    """One line for an exception: 'exit N (name): msg' for a wire.ExitError, else 'Type: msg'."""
    code = getattr(e, "code", None)
    if code is not None and type(e).__name__ in ("ExitError", "Abort"):
        try:
            from rgisaac import wire
            return "exit %d (%s): %s" % (code, wire.exit_name(code), e)
        except Exception:
            pass
    return "%s: %s" % (type(e).__name__, e)


def _atomic_text(path, text):
    d = os.path.dirname(os.path.abspath(path))
    tmp = os.path.join(d, ".%s.tmp%d" % (os.path.basename(path), os.getpid()))
    try:
        with open(tmp, "w") as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def stats_ms(samples_s):
    """{"n", "p50_ms", "p99_ms", "max_ms"} of durations in s (nearest-rank percentiles)."""
    if not samples_s:
        return {"n": 0, "p50_ms": None, "p99_ms": None, "max_ms": None}
    xs = sorted(samples_s)

    def pct(p):
        return round(1000.0 * xs[min(len(xs) - 1, max(0, int(math.ceil(p * len(xs))) - 1))], 3)

    return {"n": len(xs), "p50_ms": pct(0.50), "p99_ms": pct(0.99), "max_ms": round(1000.0 * xs[-1], 3)}


def _handler_name(h):
    if h is signal.SIG_DFL:
        return "SIG_DFL"
    if h is signal.SIG_IGN:
        return "SIG_IGN"
    if h is None:
        return "None (not installed from Python)"
    mod = getattr(h, "__module__", None) or "?"
    return "%s.%s" % (mod, getattr(h, "__qualname__", getattr(h, "__name__", repr(h))))


def _c_handler(signum):
    """The C-level handler of a signal from sigaction(2): "SIG_DFL", "SIG_IGN" or its address
    (Linux only; None elsewhere)."""
    if not sys.platform.startswith("linux"):
        return None
    import ctypes
    # G1 check: glibc's struct sigaction starts with the handler pointer (x86_64 and aarch64),
    # and sigaction(2) through ctypes reads it without changing the disposition.
    libc = ctypes.CDLL(None, use_errno=True)
    fn = libc.sigaction
    fn.argtypes = [ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p]
    fn.restype = ctypes.c_int
    buf = ctypes.create_string_buffer(512)      # > sizeof(struct sigaction) of glibc
    if fn(int(signum), None, ctypes.addressof(buf)) != 0:
        return "error %d" % ctypes.get_errno()
    ptr = struct.unpack_from("P", buf.raw, 0)[0]
    return {0: "SIG_DFL", 1: "SIG_IGN"}.get(ptr, "0x%x" % ptr)


def _proc_masks():
    """{signal name: {"blocked", "ignored", "caught"}} from /proc/self/status, or None."""
    try:
        with open("/proc/self/status") as f:
            lines = f.read().splitlines()
    except OSError:
        return None
    masks = {}
    for line in lines:
        key, _sep, val = line.partition(":")
        if key in ("SigBlk", "SigIgn", "SigCgt"):
            masks[key] = int(val.strip(), 16)
    out = {}
    for name in SMOKE_SIGNALS:
        num = int(getattr(signal, name))
        bit = 1 << (num - 1)
        out[name] = {"blocked": bool(masks.get("SigBlk", 0) & bit),
                     "ignored": bool(masks.get("SigIgn", 0) & bit),
                     "caught": bool(masks.get("SigCgt", 0) & bit)}
    return out


def signal_snapshot():
    """The dispositions of SMOKE_SIGNALS: {name: {"python", "c_handler"}, "proc_status": ...}."""
    snap = {}
    for name in SMOKE_SIGNALS:
        num = getattr(signal, name, None)
        if num is None:
            snap[name] = None
            continue
        try:
            py = _handler_name(signal.getsignal(num))
        except (OSError, ValueError) as e:
            py = "error: %s" % e
        try:
            c = _c_handler(num)
        except Exception as e:      # ctypes trouble is a fact, not a failure of the tool
            c = "error: %s" % describe_error(e)
        snap[name] = {"python": py, "c_handler": c}
    snap["proc_status"] = _proc_masks()
    return snap


def socket_facts(facts, bench):
    """The 'sockets' check (plain Python): the effective SO_RCVBUF for a wire.RCVBUF_REQUEST
    request, and whether SO_TIMESTAMPNS stamps arrive through recvmsg (stamp age to bench).
    RuntimeError when no kernel stamp arrived (Linux) or on another system."""
    from rgisaac import wire
    facts["platform"] = sys.platform
    so_ts = getattr(socket, "SO_TIMESTAMPNS", wire.SO_TIMESTAMPNS_LINUX)
    facts["so_timestampns"] = so_ts
    facts["so_timestampns_in_module"] = hasattr(socket, "SO_TIMESTAMPNS")
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        rx.bind(("127.0.0.1", 0))
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, wire.RCVBUF_REQUEST)
        facts["rcvbuf_requested"] = wire.RCVBUF_REQUEST
        facts["rcvbuf_effective"] = rx.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)
        if not sys.platform.startswith("linux"):
            facts["kernel_stamp"] = None
            raise RuntimeError("SO_TIMESTAMPNS is Linux only (this is %s)" % sys.platform)
        rx.setsockopt(socket.SOL_SOCKET, so_ts, 1)
        rx.settimeout(2.0)
        tx.sendto(b"rg-smoke", rx.getsockname())
        _data, anc, _flags, _addr = rx.recvmsg(64, socket.CMSG_SPACE(16))
        t_rx = time.time()
        stamp = None
        for level, ctype, cdata in anc:
            if level == socket.SOL_SOCKET and ctype == so_ts and len(cdata) >= 16:
                sec, nsec = struct.unpack("qq", cdata[:16])
                stamp = sec + nsec * 1e-9
        facts["kernel_stamp"] = stamp is not None
        if stamp is not None:
            bench["sockets"] = {"stamp_age_ms": round((t_rx - stamp) * 1000.0, 3)}
        else:
            raise RuntimeError("no SO_TIMESTAMPNS control message arrived")
    finally:
        rx.close()
        tx.close()


def frame_delta(a, b):
    """{"mad": the mean absolute RGB difference (0..255), "changed": the fraction of pixels with
    an RGB value that differs by more than DIFF_LEVEL} of two frames of one shape ((H, W, 3), or
    RGBA with alpha ignored); None when either frame is None. numpy is imported here (container
    and tests only). ValueError for frames that are not (H, W, >= 3) of one shape."""
    if a is None or b is None:
        return None
    import numpy as np
    x, y = np.asarray(a), np.asarray(b)
    if x.shape != y.shape or x.ndim != 3 or x.shape[2] < 3:
        raise ValueError("frames of shapes %s and %s cannot be compared" % (x.shape, y.shape))
    d = np.abs(x[:, :, :3].astype(np.int16) - y[:, :, :3].astype(np.int16))
    return {"mad": round(float(d.mean()), 4),
            "changed": round(float((d.max(axis=2) > DIFF_LEVEL).mean()), 6)}


def noise_floor(deltas):
    """The largest "changed" fraction of frame_delta results of an unchanged scene (None ones
    skipped); None when there is none."""
    vals = [d["changed"] for d in deltas if d is not None]
    return max(vals) if vals else None


def changed(delta, floor):
    """Whether a frame_delta result shows a change: its "changed" fraction exceeds both
    CHANGE_FACTOR times the noise floor and CHANGE_MIN_FRACTION. None when either is None."""
    if delta is None or floor is None:
        return None
    return delta["changed"] > max(CHANGE_FACTOR * floor, CHANGE_MIN_FRACTION)


def latency_verdict(first, second, floor):
    """After how many render() calls the frame read shows a change, from frame_delta of the
    frame after the first render against the frame before the change (first) and of the frame
    after the second render against the first (second): 0 when first changed and second did not
    (or first is DOMINANT_FACTOR times second: the anti-aliasing settling); 1 when only second
    changed; "never" when neither did; "unclear" otherwise (both changed alike, or a frame or the
    noise floor is missing)."""
    c1, c2 = changed(first, floor), changed(second, floor)
    if c1 is None or c2 is None:
        return "unclear"
    if c1 and (not c2 or first["changed"] >= DOMINANT_FACTOR * second["changed"]):
        return 0
    if c2 and not c1:
        return 1
    return "never" if not c1 and not c2 else "unclear"


def kinematic_drift(a, b):
    """The change between two readings of Smoke.kinematic_poses: {"root_m", "yaw_rad",
    "links_m" (the largest coordinate change), "control_usd_dz", "control_rigid_dz" (b - a;
    None when a reading is missing)}."""
    from rgisaac import wire

    def dz(key):
        if a.get(key) is None or b.get(key) is None:
            return None
        return round(b[key] - a[key], 6)

    links = [max(abs(p - q) for p, q in zip(a["links"][k], b["links"][k])) for k in a["links"]]
    return {"root_m": max(abs(p - q) for p, q in zip(a["root"], b["root"])),
            "yaw_rad": abs(wire.wrap_angle(b["yaw"] - a["yaw"])),
            "links_m": max(links) if links else 0.0,
            "control_usd_dz": dz("control_usd_z"), "control_rigid_dz": dz("control_rigid_z")}


def articulation_problems(facts: dict, spec: dict, tol: float = 1e-4) -> list[str]:
    """What the stage's articulation facts (Smoke._robot_articulation) get wrong against `spec`,
    the scene_own.robot_articulation() of the build's switches (pure): the one articulation root
    on spec["articulation_root_path"], three rigid bodies, each link's mass, centre of mass and
    inertia, the wheel joints' axis, bodies, frames and drives (damping per degree), every
    collider a guide, invisible, with the material the spec names and at the spec's height above
    the robot's origin (z_m: the casters' gap), the wheel geometry, and the DOF names when they
    were read. [] when all match."""
    from rgisaac import wire
    out = []
    root = spec["articulation_root_path"]
    if facts.get("articulation_roots") != [root]:
        out.append("articulation roots %r, not [%r]" % (facts.get("articulation_roots"), root))
    if len(facts.get("rigid_bodies") or []) != len(spec["links"]):
        out.append("%d rigid bodies, not %d" % (len(facts.get("rigid_bodies") or []),
                                                 len(spec["links"])))

    def near(a, b):
        a = a if isinstance(a, (list, tuple)) else [a]
        b = b if isinstance(b, (list, tuple)) else [b]
        return (len(a) == len(b) and all(x is not None and abs(float(x) - float(y)) <= tol
                                         * max(1.0, abs(float(y))) for x, y in zip(a, b)))

    for name, link in spec["links"].items():
        got = (facts.get("links") or {}).get(name)
        if got is None:
            out.append("link %s missing" % name)
            continue
        for key in ("mass_kg", "com_m", "inertia_kgm2"):
            if not near(got.get(key), link[key]):
                out.append("link %s %s %r, not %r" % (name, key, got.get(key), link[key]))
        for c in link["colliders"]:
            path = "%s/%s/%s" % (wire.ROBOT_PRIM, name, c["name"])
            gc = (facts.get("colliders") or {}).get(path)
            want_mat = (None if c["material"] is None else "%s/%s" % (
                "%s/Looks" % wire.OWN_PRIM, spec["materials"][c["material"]]["name"]))
            if gc is None:
                out.append("collider %s missing" % path)
                continue
            if (gc.get("purpose"), gc.get("visibility"), gc.get("material")) != \
                    ("guide", "invisible", want_mat):
                out.append("collider %s: purpose %r, visibility %r, material %r (want guide, "
                           "invisible, %r)" % (path, gc.get("purpose"), gc.get("visibility"),
                                               gc.get("material"), want_mat))
            want_z = link["origin"][2] + c["pos"][2]
            if not near(gc.get("z_m"), want_z):
                out.append("collider %s z_m %r, not %r" % (path, gc.get("z_m"), want_z))
    n_colliders = sum(len(l["colliders"]) for l in spec["links"].values())
    if len(facts.get("colliders") or {}) != n_colliders:
        out.append("%d colliders, not %d" % (len(facts.get("colliders") or {}), n_colliders))
    for name, j in spec["joints"].items():
        got = (facts.get("drives") or {}).get(name)
        if got is None:
            out.append("joint %s missing" % name)
            continue
        want = {"axis": j["axis"], "type": j["drive"]["type"],
                "body0": ["%s/%s" % (wire.ROBOT_PRIM, j["body0"])],
                "body1": ["%s/%s" % (wire.ROBOT_PRIM, j["body1"])]}
        for key, value in want.items():
            if got.get(key) != value:
                out.append("joint %s %s %r, not %r" % (name, key, got.get(key), value))
        for key, value in (("local_pos0", j["local_pos0"]), ("local_pos1", j["local_pos1"]),
                           ("stiffness", j["drive"]["stiffness"]),
                           ("damping", j["drive"]["damping_per_deg"]),
                           ("max_force", j["drive"]["max_force_nm"])):
            if not near(got.get(key), value):
                out.append("joint %s %s %r, not %r" % (name, key, got.get(key), value))
    g = facts.get("wheel_geometry") or {}
    if (g.get("left_dof"), g.get("right_dof")) != tuple(spec["wheel_joints"]) or not (
            near(g.get("wheel_radius_m"), spec["wheel_radius_m"])
            and near(g.get("wheel_base_m"), spec["wheel_base_m"])):
        out.append("wheel geometry %r, not r %g, b %g, %s" % (g, spec["wheel_radius_m"],
                                                             spec["wheel_base_m"],
                                                             spec["wheel_joints"]))
    dofs = facts.get("articulation_dof_names")
    if dofs is not None and sorted(dofs) != sorted(spec["wheel_joints"]):
        out.append("articulation DOFs %r, not %r" % (dofs, spec["wheel_joints"]))
    return out


def kinematic_problems(over_renders, over_steps):
    """What the 'kinematic' check found wrong, from kinematic_drift over the renders and over
    the explicit physics steps ([] when nothing): the robot's root, yaw or a link moved more than
    POSE_TOL_M; or the control body did not fall at least STEP_FALL_MIN_M over the steps as USD
    has it (then the USD readings cannot see physics motion, and the robot staying put proves
    nothing)."""
    out = []
    for label, d in (("over the renders", over_renders), ("over the physics steps", over_steps)):
        for key in ("root_m", "yaw_rad", "links_m"):
            if d[key] > POSE_TOL_M:
                out.append("the robot moved %s (%s %g)" % (label, key, d[key]))
    dz = over_steps.get("control_usd_dz")
    if dz is None or dz > -STEP_FALL_MIN_M:
        out.append("the control body did not fall in USD over the physics steps (dz %s): the "
                   "drift readings cannot see physics motion" % (dz,))
    return out


# =============================================================================== the report
class Report:
    """The three report files of one smoke run.

    results: check -> {"ok", "facts", "error"} (report.json, no timing values); bench: the
    information-only timing (bench_smoke.json); blocks: text sections of report.txt (occupancy
    maps, placement proposals); tracebacks: report.txt only. create() claims the three names
    with mode "x" before Kit; write() rewrites all three atomically and returns False (noted on
    stderr, write_failed set) when that fails."""

    def __init__(self, outdir, header=None, clock=time.monotonic):
        from rgisaac import wire
        self.outdir = outdir
        self.paths = {"json": os.path.join(outdir, wire.FILE_REPORT_JSON),
                      "txt": os.path.join(outdir, wire.FILE_REPORT_TXT),
                      "bench": os.path.join(outdir, wire.FILE_BENCH_SMOKE)}
        self.header = dict(header or {})
        self.results = {}
        self.bench = {"v": 1, "checks": {}}
        self.blocks = []
        self.tracebacks = {}
        self.write_failed = False
        self.clock = clock

    def create(self):
        for key, text in (("json", "{}\n"), ("bench", '{\n "v": 1\n}\n'),
                          ("txt", "smoke_g1: no check has finished yet\n")):
            with open(self.paths[key], "x") as f:
                f.write(text)

    def block(self, title, lines):
        self.blocks.append((title, list(lines)))

    def run(self, name, fn):
        """Run check `name`: fn(facts) fills facts and raises on failure. Every Exception is
        recorded and the run goes on; KeyboardInterrupt and SystemExit are recorded and re-raised.
        Returns whether the check passed."""
        facts = {}
        t0 = self.clock()
        try:
            fn(facts)
            ok, err = True, None
        except Exception as e:
            ok, err = False, describe_error(e)
            self.tracebacks[name] = traceback.format_exc()
        except BaseException as e:
            self.results[name] = {"ok": False, "facts": jsonable(facts),
                                  "error": "interrupted (%s)" % type(e).__name__}
            self.bench["checks"][name] = {"duration_s": round(self.clock() - t0, 3)}
            self.write()
            raise
        self.bench["checks"][name] = {"duration_s": round(self.clock() - t0, 3)}
        self.results[name] = {"ok": ok, "facts": jsonable(facts), "error": err}
        self.write()
        return ok

    def text(self):
        import json
        out = ["smoke_g1 report (internal: timing included, never published)"]
        for k, v in self.header.items():
            out.append("%s: %s" % (k, v))
        for name, r in self.results.items():
            dur = self.bench["checks"].get(name, {}).get("duration_s")
            out.append("")
            out.append("== %s: %s (%s s)" % (name, "OK" if r["ok"] else "FAILED", dur))
            if r["error"]:
                out.append("error: %s" % r["error"])
            out.extend(json.dumps(r["facts"], indent=2, sort_keys=False).splitlines())
            # the check's own traceback, then those of its sub-steps ("<check>.<key>", Smoke.sub)
            for key in [name] + sorted(k for k in self.tracebacks if k.startswith(name + ".")):
                if key in self.tracebacks:
                    out.append("traceback:" if key == name else "traceback of %s:" % key)
                    out.extend("  " + ln for ln in self.tracebacks[key].rstrip().splitlines())
        for title, lines in self.blocks:
            out.append("")
            out.append("== %s" % title)
            out.extend(lines)
        out.append("")
        out.append("== bench (information only)")
        out.extend(json.dumps(jsonable(self.bench), indent=2).splitlines())
        return "\n".join(out) + "\n"

    def write(self):
        from rgisaac import wire
        try:
            wire.write_json_atomic(self.paths["json"], jsonable(self.results))
            wire.write_json_atomic(self.paths["bench"], jsonable(self.bench))
            _atomic_text(self.paths["txt"], self.text())
            return True
        except (OSError, TypeError, ValueError) as e:
            self.write_failed = True
            print("smoke: the report could not be written: %s" % e, file=sys.stderr, flush=True)
            return False


# =============================================================================== the checks
class Smoke:
    """The checks of one run (Isaac-only except signals and sockets). a: the parsed command line;
    report: Report; state: {"pre_kit", "after_kit", "installed", "kit_ready_s"}; meta: the
    meta.json dict (the checks add physics, assets and the version)."""

    def __init__(self, a, report, state, meta):
        self.a = a
        self.report = report
        self.state = state
        self.meta = meta
        self.sensors = []
        self.release_methods = set()
        self.current = None             # the check that runs (traceback labels)
        self.played = False             # a check started the timeline (close() stops it)
        self.fabric_default = None      # Kit's own fabric setting before the first check
        self._render = None

    # ------------------------------------------------------------------ plumbing
    def sub(self, facts, key, fn):
        """facts[key] = fn(); an exception becomes facts[key + "_error"] and is counted."""
        try:
            facts[key] = fn()
            return True
        except Exception as e:
            facts[key + "_error"] = describe_error(e)
            facts.setdefault("_failed", []).append(key)
            self.report.tracebacks.setdefault("%s.%s" % (self.current, key), traceback.format_exc())
            return False

    @staticmethod
    def finish(facts):
        """Raise when a sub-step of the check failed (its facts stay recorded)."""
        failed = facts.get("_failed")
        if failed:
            raise RuntimeError("sub-steps failed: %s" % ", ".join(failed))

    def ns(self, env, robot, plant_model, camera="C1"):
        """What scene_isaac.build reads; physx_robot: the --physx-robot switches (build uses
        them only for our primitive robot in robot mode physx)."""
        return types.SimpleNamespace(env=env, robot=robot, plant_model=plant_model,
                                     camera=camera, res=KIT_RES,
                                     physx_robot=getattr(self.a, "physx_robot", None))

    def env0(self):
        return self.a.envs[0] if self.a.envs else "none"

    def physx_robot(self):
        """The robot of the physx checks (physics, calibration, timing): our articulated
        primitive robot when --robots has it, else DifferentialBase, else another asset."""
        from rgisaac import wire
        for r in ("primitive", "differential_base") + tuple(self.a.robots):
            if r in self.a.robots and (r == "primitive" or wire.ROBOT_ASSETS.get(r)):
                return r
        return None

    def asset_robot(self):
        """The asset robot of the kinematic check (its physics disabled): DifferentialBase when
        --robots has it, else another asset; None without one."""
        from rgisaac import wire
        for r in ("differential_base",) + tuple(self.a.robots):
            if r in self.a.robots and wire.ROBOT_ASSETS.get(r):
                return r
        return None

    def render(self):
        if self._render is None:
            from isaacsim.core.rendering_manager import RenderingManager
            self._render = RenderingManager.render
        self._render()

    def release(self, sensor):
        # G1 check: the 6.2 pages name no cleanup method of CameraSensor; the first of these that
        # exists is called and reported ('camera' sensor_release_methods).
        for name in ("destroy", "cleanup", "close", "release"):
            fn = getattr(sensor, name, None)
            if callable(fn):
                try:
                    fn()
                    self.release_methods.add(name)
                except Exception as e:
                    print("smoke: sensor.%s() failed: %s" % (name, e), file=sys.stderr)
                break
        if sensor in self.sensors:
            self.sensors.remove(sensor)

    def fresh(self):
        """Release every sensor, stop the timeline and restore Kit's own fabric setting before
        the next stage is built (so no check depends on what an earlier one changed)."""
        for s in list(self.sensors):
            self.release(s)
        import isaacsim.core.experimental.utils.app as app_utils
        if not app_utils.is_stopped():
            app_utils.stop(commit=True)
            app_utils.update_app()
        if isinstance(self.fabric_default, bool):
            try:
                self.set_fabric(self.fabric_default)
            except Exception as e:      # a finding for report.txt; the checks that depend on
                print("smoke: restoring fabric to %s failed: %s"    # fabric set it themselves
                      % (self.fabric_default, describe_error(e)), file=sys.stderr, flush=True)
                self.report.tracebacks.setdefault("%s.fresh" % self.current, traceback.format_exc())
        gc.collect()

    def record_fabric_default(self):
        """Kit's own fabric setting (SimulationManager.is_fabric_enabled()) before any check
        changed it: a bool, or the error text when it cannot be read."""
        try:
            from isaacsim.core.simulation_manager import SimulationManager
            self.fabric_default = bool(SimulationManager.is_fabric_enabled())
        except Exception as e:
            self.fabric_default = "unknown: %s" % describe_error(e)
        return self.fabric_default

    @staticmethod
    def set_fabric(enable):
        """SimulationManager.enable_fabric(enable); returns is_fabric_enabled() as read back."""
        from isaacsim.core.simulation_manager import SimulationManager
        # G1 check: enable_fabric may be called with the timeline stopped or playing, and the
        # next render() follows it (each check reports is_fabric_enabled() as read back).
        SimulationManager.enable_fabric(bool(enable))
        return bool(SimulationManager.is_fabric_enabled())

    @staticmethod
    def add_body(stage, path, xyz):
        """A falling cube: rigid body, collider and mass, with a translate/orient/scale op set."""
        from pxr import Gf, UsdGeom, UsdPhysics
        body = UsdGeom.Cube.Define(stage, path)
        body.CreateSizeAttr(BODY_SIZE_M)
        xf = UsdGeom.Xformable(body)
        xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*xyz))
        xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1.0, 0.0, 0.0, 0.0))
        xf.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(1.0, 1.0, 1.0))
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        UsdPhysics.CollisionAPI.Apply(body.GetPrim())
        UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(BODY_MASS_KG)
        return path

    @staticmethod
    def usd_z(stage, path):
        """The world z of a prim's origin as USD has it."""
        from pxr import Usd, UsdGeom
        return float(UsdGeom.Xformable(stage.GetPrimAtPath(path))
                     .ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()[2])

    @staticmethod
    def rigid_z(path):
        """The world z of a rigid body as RigidPrim reads it (the physics view while playing)."""
        from isaacsim.core.experimental.prims import RigidPrim
        pos, _q = RigidPrim(path).get_world_poses()
        pos = pos.numpy() if callable(getattr(pos, "numpy", None)) else pos
        return float(pos[0][2])

    def noise(self, sensor):
        """Renders of the unchanged scene: (noise floor, [frame_delta of consecutive frames],
        the last frame)."""
        frames = []
        for _ in range(NOISE_RENDERS):
            self.render()
            frames.append(self.frame(sensor))
        deltas = [frame_delta(a, b) for a, b in zip(frames, frames[1:])]
        return noise_floor(deltas), deltas, frames[-1]

    def play(self):
        import isaacsim.core.experimental.utils.app as app_utils
        app_utils.play(commit=True)
        self.played = True
        app_utils.update_app()

    def sensor(self, path, res_hw, **kw):
        from rgisaac import recorder
        s = recorder.make_sensor(path, tuple(res_hw), **kw)
        self.sensors.append(s)
        return s

    def frame(self, sensor):
        from rgisaac import recorder
        return recorder.read_frame(sensor)[0]

    @staticmethod
    def digest(frame):
        return None if frame is None else hashlib.sha1(frame.tobytes()).hexdigest()

    def warm(self, sensor):
        """Render until the first frame and at least wire.WARMUP_FRAMES renders: (frame,
        nones before the first frame, renders up to the first frame, nones after it).
        wire.ExitError(EXIT_FIRST_FRAME) when none came."""
        from rgisaac import wire
        frame, first_at, before, after = None, None, 0, 0
        limit = wire.WARMUP_FRAMES + wire.WARMUP_EXTRA_MAX
        for i in range(1, limit + 1):
            self.render()
            f = self.frame(sensor)
            if f is None:
                if first_at is None:
                    before += 1
                else:
                    after += 1
            else:
                frame = f
                if first_at is None:
                    first_at = i
            if first_at is not None and i >= wire.WARMUP_FRAMES:
                break
        if frame is None:
            raise wire.ExitError(wire.EXIT_FIRST_FRAME, "no camera frame after %d renders" % limit)
        return frame, before, first_at, after

    def still(self, name, frame):
        from rgisaac import recorder
        d = os.path.join(self.report.outdir, STILLS_DIR)
        os.makedirs(d, exist_ok=True)
        if len(frame.shape) == 3 and frame.shape[2] == 4:
            import numpy as np
            frame = np.ascontiguousarray(frame[:, :, :3])
        path = os.path.join(d, name + ".png")
        recorder.write_png(path, frame)
        return os.path.relpath(path, self.report.outdir)

    def scene_state(self, x, y, th, *, t=0.0, scenario="none", people=None):
        """A complete scene state (wire.SCENE_KEYS): gate LIVE and PASS, people at their start."""
        import amr_sim
        people = people or [[float(p[0][0][0]), float(p[0][0][1])] for p in amr_sim.PEOPLE]
        nearest = min(math.hypot(px - x, py - y) for px, py in people)
        return {"t": float(t), "x": float(x), "y": float(y), "th": float(th), "v_robot": 0.0,
                "people": people, "goal": [float(v) for v in amr_sim.GOALS[0]], "gate": 1,
                "out": 0, "latch": 0, "fresh": 2, "dec": "ACCEPT", "reason": "OK",
                "range": min(nearest, 10.0), "nearest": nearest, "attack": 0, "collision": 0,
                "keepout": 0, "scenario": scenario}

    def bare_stage(self, rel, prim_path):
        """A new stage with one asset referenced at prim_path, loaded: (stage, url)."""
        import isaacsim.core.experimental.utils.app as app_utils
        import isaacsim.core.experimental.utils.stage as stage_utils
        from pxr import UsdGeom
        from rgisaac import scene_isaac
        self.fresh()
        url = scene_isaac.join_url(scene_isaac.asset_root(), rel)
        t0 = time.monotonic()
        stage = stage_utils.create_new_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        scene_isaac.reference(stage_utils, url, prim_path)
        scene_isaac.wait_for_stage(app_utils, stage_utils)
        self.report.bench.setdefault("loads", {})[rel] = round(time.monotonic() - t0, 3)
        scene_isaac.check_loaded(stage, prim_path, url)
        return stage, url

    @staticmethod
    def layer_info(url):
        from pxr import Sdf
        # G1 check: Sdf.Layer.FindOrOpen resolves the asset root's https URLs inside Kit.
        layer = Sdf.Layer.FindOrOpen(url)
        if layer is None:
            return None
        root = layer.pseudoRoot
        return {k: root.GetInfo(k) for k in ("metersPerUnit", "upAxis", "defaultPrim")
                if root.HasInfo(k)}

    @staticmethod
    def count_prims(stage, root_path, want):
        from pxr import Usd
        root = stage.GetPrimAtPath(root_path)
        return [str(p.GetPath()) for p in
                Usd.PrimRange(root, Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate))
                if want(p)]

    def close(self):
        """run_main cleanup: release the sensors and stop the timeline (guarded)."""
        for s in list(self.sensors):
            self.release(s)
        if not self.played:
            return
        try:
            import isaacsim.core.experimental.utils.app as app_utils
            if not app_utils.is_stopped():
                app_utils.stop(commit=True)
        except Exception as e:
            print("smoke: stopping the timeline failed: %s" % e, file=sys.stderr)

    # ------------------------------------------------------------------ robot
    def check_robot(self, facts):
        from rgisaac import scene_own, wire
        for robot in self.a.robots:
            f = facts.setdefault(robot, {})
            if wire.ROBOT_ASSETS[robot] is None:
                lo = [min(scene_own.part_bounds(p)[0][i] for p in scene_own.robot_parts()) for i in range(3)]
                hi = [max(scene_own.part_bounds(p)[1][i] for p in scene_own.robot_parts()) for i in range(3)]
                f["asset"] = {"note": "our primitive robot: one group (kinematic), or its own "
                                      "articulation (physx)",
                              "bounds_min": lo, "bounds_max": hi}
                art = f["articulation"] = {}        # filled as it reads: kept when it fails
                self.sub(f, "articulation", lambda: self._robot_articulation(art))
            else:
                self.sub(f, "asset", lambda r=robot: self._robot_asset(r))
            self.sub(f, "build", lambda r=robot: self._robot_build(r))
            if f.get("_failed"):
                facts.setdefault("_failed", []).append(robot)
        self.finish(facts)

    def _robot_asset(self, robot):
        from pxr import UsdGeom, UsdPhysics
        from rgisaac import scene_isaac, wire
        stage, url = self.bare_stage(wire.ROBOT_ASSETS[robot], wire.ROBOT_PRIM)
        t = scene_isaac.world_translation(stage, wire.ROBOT_PRIM)
        lo, hi = scene_isaac.world_bounds(stage, wire.ROBOT_PRIM)
        lo_rel = [lo[i] - t[i] for i in range(3)]
        hi_rel = [hi[i] - t[i] for i in range(3)]
        joints = scene_isaac.collect_joints(stage, wire.ROBOT_PRIM)
        out = {"url": url, "layer": self.layer_info(url), "root_translation": t,
               "bounds_min": lo_rel, "bounds_max": hi_rel,
               "footprint_half_m": scene_isaac.footprint_from_bounds(lo_rel, hi_rel),
               "robot_z": round(-lo_rel[2], 4),
               "joints": joints,
               "dof_names": [j["name"] for j in joints if j["type"] in ("revolute", "prismatic")],
               "wheel_geometry": scene_isaac.wheel_geometry_from(joints),
               "articulation_roots": self.count_prims(
                   stage, wire.ROBOT_PRIM, lambda p: p.HasAPI(UsdPhysics.ArticulationRootAPI)),
               "rigid_bodies": len(self.count_prims(
                   stage, wire.ROBOT_PRIM, lambda p: p.HasAPI(UsdPhysics.RigidBodyAPI))),
               "colliders": len(self.count_prims(
                   stage, wire.ROBOT_PRIM, lambda p: p.HasAPI(UsdPhysics.CollisionAPI))),
               "physics_scenes": self.count_prims(
                   stage, wire.ROBOT_PRIM, lambda p: p.IsA(UsdPhysics.Scene)),
               "logo_prims": self.count_prims(
                   stage, wire.ROBOT_PRIM, lambda p: scene_isaac.LOGO_WORD in p.GetName().lower()),
               "instances": len(self.count_prims(stage, wire.ROBOT_PRIM, lambda p: p.IsInstance())),
               "imageable_prims": len(self.count_prims(
                   stage, wire.ROBOT_PRIM, lambda p: p.IsA(UsdGeom.Imageable)))}
        roots = out["articulation_roots"]
        if roots:
            try:
                from isaacsim.core.experimental.prims import Articulation
                art = Articulation(roots[0])
                out["articulation_dof_names"] = list(art.dof_names)
            except Exception as e:
                out["articulation_dof_names_error"] = describe_error(e)
        return out

    def _robot_articulation(self, out=None):
        """Our primitive robot as the physx runner builds it (env none, before play): what the
        stage holds (the joints as collect_joints reads them, the articulation roots, each link's
        MassAPI values, each collider's type, purpose, visibility, physics material and height
        above the robot's origin, each wheel joint's axis, frames and angular drive), the switches,
        the wheel geometry and the tuning build() set, Articulation(<root>).dof_names (USD
        backend), and articulation_problems(): [] when the stage holds
        scene_own.robot_articulation(h.physx_robot). Fills `out` (a new dict when None) and
        returns it; RuntimeError when the problems are not [] (the facts stay in `out`)."""
        from pxr import Usd, UsdGeom, UsdPhysics, UsdShade
        from rgisaac import scene_isaac, scene_own, wire
        out = {} if out is None else out
        self.fresh()
        h = scene_isaac.build(self.ns("none", "primitive", "physx"))
        spec = scene_own.robot_articulation(h.physx_robot)
        stage, t = h.stage, Usd.TimeCode.Default()
        robot_z = scene_isaac.world_translation(stage, wire.ROBOT_PRIM)[2]
        out.update({"physx_robot": h.physx_robot, "wheel_geometry": h.wheel_geometry,
                    "tuning": h.robot_tuning,
                    "footprint_half_m": h.footprint_half_m, "robot_z": h.robot_z,
                    "joints": scene_isaac.collect_joints(stage, wire.ROBOT_PRIM),
                    "articulation_roots": self.count_prims(
                        stage, wire.ROBOT_PRIM,
                        lambda p: p.HasAPI(UsdPhysics.ArticulationRootAPI)),
                    "rigid_bodies": self.count_prims(
                        stage, wire.ROBOT_PRIM, lambda p: p.HasAPI(UsdPhysics.RigidBodyAPI)),
                    "links": {}, "colliders": {}, "drives": {}})
        for name, path in h.own.robot_links.items():
            m = UsdPhysics.MassAPI(stage.GetPrimAtPath(path))
            out["links"][name] = {"mass_kg": m.GetMassAttr().Get(),
                                  "com_m": list(m.GetCenterOfMassAttr().Get()),
                                  "inertia_kgm2": list(m.GetDiagonalInertiaAttr().Get())}
        for path in self.count_prims(stage, wire.ROBOT_PRIM,
                                     lambda p: p.HasAPI(UsdPhysics.CollisionAPI)):
            prim = stage.GetPrimAtPath(path)
            img = UsdGeom.Imageable(prim)
            mat = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial("physics")[0]
            out["colliders"][path] = {
                "type": str(prim.GetTypeName()), "purpose": str(img.ComputePurpose()),
                "visibility": str(img.ComputeVisibility(t)),
                "material": str(mat.GetPath()) if mat else None,
                "z_m": round(scene_isaac.world_translation(stage, path)[2] - robot_z, 6)}
        for name, path in h.own.robot_joints.items():
            prim = stage.GetPrimAtPath(path)
            j = UsdPhysics.RevoluteJoint(prim)
            d = UsdPhysics.DriveAPI(prim, "angular")
            out["drives"][name] = {
                "axis": str(j.GetAxisAttr().Get()),
                "body0": [str(x) for x in j.GetBody0Rel().GetTargets()],
                "body1": [str(x) for x in j.GetBody1Rel().GetTargets()],
                "local_pos0": list(j.GetLocalPos0Attr().Get()),
                "local_pos1": list(j.GetLocalPos1Attr().Get()),
                "type": str(d.GetTypeAttr().Get()), "stiffness": d.GetStiffnessAttr().Get(),
                "damping": d.GetDampingAttr().Get(), "max_force": d.GetMaxForceAttr().Get()}
        try:
            from isaacsim.core.experimental.prims import Articulation
            out["articulation_dof_names"] = list(Articulation(h.own.robot_root).dof_names)
        except Exception as e:
            out["articulation_dof_names_error"] = describe_error(e)
        out["problems"] = articulation_problems(out, spec)
        if out["problems"]:
            raise RuntimeError("the articulation on the stage is not the spec: %s"
                               % "; ".join(out["problems"]))
        return out

    def _robot_build(self, robot):
        from rgisaac import scene_isaac
        self.fresh()
        h = scene_isaac.build(self.ns("none", robot, "legacy"), robot_mode="kinematic")
        d = scene_isaac.describe(h)
        out = {k: d[k] for k in ("footprint_half_m", "wheel_geometry", "robot_z", "hidden",
                                 "deactivated_scenes", "assets", "asset_root")}
        out["robot_physics_disabled"] = len(d["robot_physics_disabled"])
        self.play()
        sensor = self.sensor(h.camera_path, (KIT_RES[1], KIT_RES[0]))
        st = self.scene_state(3.0, 2.0, 0.6)
        scene_isaac.update(h, st)
        scene_isaac.set_camera_pose(h, [4.6, 0.6, 1.3], [3.0, 2.0, 0.2])
        frame = self.warm(sensor)[0]
        out["still"] = self.still("robot_%s" % robot, frame)
        self.release(sensor)
        return out

    # ------------------------------------------------------------------ occupancy
    def check_occupancy(self, facts):
        for env in self.a.envs:
            f = facts.setdefault(env, {})
            self.sub(f, "probe", lambda e=env: self._occupancy_probe(e))
            self.sub(f, "build", lambda e=env: self._occupancy_build(e))
            if f.get("_failed"):
                facts.setdefault("_failed", []).append(env)
        self.finish(facts)

    def _occupancy_probe(self, env):
        from pxr import UsdLux, UsdPhysics
        from rgisaac import scene_isaac, scene_own, wire
        rel = wire.ENV_ASSETS[env]
        stage, url = self.bare_stage(rel, wire.WAREHOUSE_PRIM)
        objects = scene_isaac.collect_objects(stage, wire.WAREHOUSE_PRIM)
        out = {"url": url, "layer": self.layer_info(url), "objects": len(objects),
               "instances": sum(1 for o in objects if o.get("instance")),
               "lights": self.count_prims(stage, wire.WAREHOUSE_PRIM,
                                          lambda p: p.HasAPI(UsdLux.LightAPI)),
               "physics_scenes": self.count_prims(stage, wire.WAREHOUSE_PRIM,
                                                  lambda p: p.IsA(UsdPhysics.Scene)),
               "colliders": len(self.count_prims(stage, wire.WAREHOUSE_PRIM,
                                                 lambda p: p.HasAPI(UsdPhysics.CollisionAPI))),
               "rigid_bodies": len(self.count_prims(stage, wire.WAREHOUSE_PRIM,
                                                    lambda p: p.HasAPI(UsdPhysics.RigidBodyAPI)))}
        plan = scene_isaac.plan_placement(objects)
        if plan is None:
            out["plan"] = None
            raise RuntimeError("no clear 12 x 10 m area found (%d objects)" % len(objects))
        out.update({k: plan[k] for k in ("offset", "window", "floor_z", "extent", "deactivate",
                                         "clear_height_m", "walls_m", "notes")})
        out["structural"] = sum(1 for o in plan["obstacles"] if o["kind"] == "structural")
        out["movable"] = sum(1 for o in plan["obstacles"] if o["kind"] == "movable")
        out["overhead"] = len(plan["overhead"])
        # the contact-sheet candidates against this placement: an eye outside the floor, in or
        # behind a wall, or above the clear height cannot frame the area
        eyes = [(p["name"], scene_isaac.eye_notes(plan, p["eye"])) for p in scene_own.contact_poses()]
        out["camera_eye_problems"] = {name: notes for name, notes in eyes if notes}
        self.report.block("occupancy map: %s" % env, scene_isaac.occupancy_map(plan))
        self.report.block("camera candidates in this placement: %s" % env,
                          ["%-10s %s" % (name, "; ".join(notes) or "ok") for name, notes in eyes])
        self.report.block("placement proposal: %s" % env, [
            "ENV_PLACEMENT[%r] = {\"offset\": %r, \"deactivate\": %r}"
            % (env, plan["offset"], plan["deactivate"])])
        return out

    def _occupancy_build(self, env):
        from rgisaac import scene_isaac
        self.fresh()
        h = scene_isaac.build(self.ns(env, "primitive", "legacy"), robot_mode="kinematic")
        d = scene_isaac.describe(h)
        out = {"offset": d["offset"], "placement_source": d["placement_source"],
               "deactivated": d["deactivated"], "colliders_disabled": len(d["colliders_disabled"]),
               "bodies_disabled": len(d["bodies_disabled"]),
               "deactivated_scenes": d["deactivated_scenes"], "assets": d["assets"]}
        self.play()
        sensor = self.sensor(h.camera_path, (KIT_RES[1], KIT_RES[0]))
        x0, y0 = 6.0, 1.5
        scene_isaac.update(h, self.scene_state(x0, y0, math.pi / 2, scenario="scene_text"))
        stills = {}
        for cam in ("C1", "C3"):
            scene_isaac.set_camera(h, cam)
            frame = self.warm(sensor)[0]
            stills[cam] = self.still("occupancy_%s_%s" % (env, cam), frame)
        out["stills"] = stills
        self.release(sensor)
        return out

    # ------------------------------------------------------------------ camera
    def check_camera(self, facts):
        from rgisaac import scene_isaac, wire
        self.fresh()
        h = scene_isaac.build(self.ns(self.env0(), "primitive", "legacy"), robot_mode="kinematic")
        self.play()
        for res_hw in (wire.LIVE_RES_HW, wire.OFFLINE_RES_HW):
            self.sub(facts, "res_%dx%d" % (res_hw[1], res_hw[0]),
                     lambda r=res_hw: self._camera_res(h, r))
        self.sub(facts, "tick_rate", lambda: self._camera_tick_rates(h))
        self.sub(facts, "get_data_out", lambda: self._camera_out(h))
        self.sub(facts, "pump", self._camera_pump)
        facts["sensor_release_methods"] = sorted(self.release_methods)
        self.finish(facts)

    def _camera_res(self, h, res_hw):
        from rgisaac import recorder, wire
        sensor = self.sensor(h.camera_path, res_hw)
        frame, before, first_at, after = self.warm(sensor)
        data, info = sensor.get_data(wire.CAMERA_ANNOTATOR)
        out = {"requested_hw": list(res_hw), "frame_shape": list(frame.shape),
               "dtype": str(frame.dtype), "hw_order_ok": list(frame.shape[:2]) == list(res_hw),
               "none_before_first_frame": before, "renders_to_first_frame": first_at,
               "none_after_first_frame": after, "raw_type": type(data).__name__,
               "raw_device": str(getattr(data, "device", None)),
               "raw_has_numpy": callable(getattr(data, "numpy", None)),
               "info": sorted(info) if isinstance(info, dict) else type(info).__name__}
        try:
            recorder.check_frame(frame, res_hw)
            out["check_frame"] = "ok"
        except Exception as e:
            out["check_frame"] = describe_error(e)
        has_data = getattr(sensor, "has_data", None)
        if callable(has_data):
            try:
                out["has_data"] = bool(has_data())
            except Exception as e:
                out["has_data"] = describe_error(e)
        self.release(sensor)
        return out

    def _camera_tick_rates(self, h):
        from pxr import Gf, UsdGeom
        from rgisaac import scene_isaac, scene_own, wire
        out = {}
        eye, target = scene_own.camera_pose("C1")
        for label, rate in (("0", 0), ("None", None)):
            path = "/World/SmokeCam_t%s" % label
            cam = UsdGeom.Camera.Define(h.stage, path)
            lens = scene_own.CAMERA_LENS
            cam.CreateFocalLengthAttr(float(lens["focal_length"]))
            cam.CreateHorizontalApertureAttr(float(lens["horizontal_aperture"]))
            cam.CreateVerticalApertureAttr(float(lens["horizontal_aperture"]) * KIT_RES[1] / KIT_RES[0])
            cam.CreateClippingRangeAttr(Gf.Vec2f(*lens["clipping_range_m"]))
            scene_isaac.write_camera_pose(h.stage, path, eye, target)
            sensor = self.sensor(path, wire.LIVE_RES_HW, tick_rate=rate)
            last = self.warm(sensor)[0]
            prev = self.digest(last)
            # a frame returned again is the same buffer: byte-identical (a stale read); the camera
            # moves 5 cm per render, so a fresh image always differs
            fresh = repeated = none = 0
            for i in range(FRESH_RENDERS):
                scene_isaac.write_camera_pose(h.stage, path, [eye[0] + 0.05 * (i + 1), eye[1], eye[2]],
                                              target)
                self.render()
                f = self.frame(sensor)
                d = self.digest(f)
                if d is None:
                    none += 1
                elif d == prev:
                    repeated += 1
                else:
                    fresh += 1
                if d is not None:
                    prev, last = d, f
            self.render()                       # one more render without a change
            f = self.frame(sensor)
            d = self.digest(f)
            out[label] = {"renders": FRESH_RENDERS, "fresh": fresh, "repeated": repeated,
                          "none": none, "one_fresh_frame_per_render": fresh == FRESH_RENDERS,
                          "unchanged_render_changes_bytes": d is not None and d != prev,
                          "unchanged_render_delta": frame_delta(last, f)}
            self.release(sensor)
        return out

    def _camera_out(self, h):
        from rgisaac import wire
        sensor = self.sensor(h.camera_path, wire.LIVE_RES_HW)
        self.warm(sensor)
        data, _info = sensor.get_data(wire.CAMERA_ANNOTATOR)
        out = {"raw_type": type(data).__name__}
        variants = []
        try:
            import warp as wp
            variants.append(("same_device", lambda: wp.empty_like(data)))
            variants.append(("pinned_host", lambda: wp.empty(shape=data.shape, dtype=data.dtype,
                                                             device="cpu", pinned=True)))
        except Exception as e:
            out["warp_error"] = describe_error(e)
        for label, make in variants:
            try:
                buf = make()
                self.render()
                ret = sensor.get_data(wire.CAMERA_ANNOTATOR, out=buf)
                ref = self.frame(sensor)
                filled = self.digest(buf.numpy()) == self.digest(ref) if ref is not None else None
                out[label] = {"accepted": True, "returned": type(ret).__name__, "filled": filled}
            except Exception as e:
                out[label] = {"accepted": False, "error": describe_error(e)}
        self.release(sensor)
        return out

    def _camera_pump(self):
        import isaacsim.core.experimental.utils.app as app_utils
        t0 = time.monotonic()
        n = 0
        while time.monotonic() - t0 < self.a.pump_s:
            self.render()
            n += 1
        self.report.bench["camera_pump"] = {"pump_s": self.a.pump_s, "renders": n}
        return {"pump_s": self.a.pump_s, "is_playing_after": bool(app_utils.is_playing())}

    # ------------------------------------------------------------------ stepping
    def check_stepping(self, facts):
        from isaacsim.core.simulation_manager import SimulationManager
        from rgisaac import scene_isaac, wire
        self.fresh()
        h = scene_isaac.build(self.ns("none", "primitive", "legacy"), robot_mode="kinematic")
        scene_isaac.make_physics_scene(h.stage)
        path = self.add_body(h.stage, SMOKE_BODY_PRIM, STEP_BODY_XYZ)
        SimulationManager.setup_simulation(dt=wire.PHYSICS_DT, device=wire.PHYSICS_DEVICE)
        facts["fabric"] = self.set_fabric(True)        # as the physx runner: update_fabric needs it
        self.play()
        scene_isaac.set_camera_pose(h, [10.0, 1.0, 3.0], [6.0, 5.0, 1.0])
        sensor = self.sensor(h.camera_path, wire.LIVE_RES_HW)
        self.warm(sensor)

        def body_z():
            return self.rigid_z(path)

        self.sub(facts, "z_start", body_z)
        floor, facts["noise"], frame_a = self.noise(sensor)   # the unchanged scene
        facts["noise_floor"] = floor
        self.sub(facts, "z_after_noise_renders", body_z)      # does render() alone step physics?
        # Nothing is read between a step and the renders that show it: rigid_z makes a wrapper
        # (RigidPrim), and at G1 the one step that did not show had a wrapper made between it
        # and its render (a possible cause, not a confirmed one).
        SimulationManager.step(steps=STEPS, update_fabric=True)
        self.render()
        frame_b = self.frame(sensor)
        self.render()
        frame_c = self.frame(sensor)
        self.sub(facts, "z_after_steps", body_z)
        self.sub(facts, "usd_z_after_steps", lambda: self.usd_z(h.stage, path))
        SimulationManager.step(steps=STEPS, update_fabric=False)
        self.render()
        frame_d = self.frame(sensor)
        self.render()
        frame_e = self.frame(sensor)
        self.sub(facts, "z_after_steps_no_fabric_update", body_z)
        facts["steps"] = STEPS
        z0, zn, z1 = facts.get("z_start"), facts.get("z_after_noise_renders"), facts.get("z_after_steps")
        facts["render_alone_moved_the_body"] = (None if z0 is None or zn is None
                                                else abs(zn - z0) > POSE_TOL_M)
        facts["fell"] = (z0 is not None and z1 is not None and z1 < z0 - STEP_FALL_MIN_M)
        facts["step_render_delta"] = d_ab = frame_delta(frame_a, frame_b)
        facts["next_render_delta"] = d_bc = frame_delta(frame_b, frame_c)
        # 0: get_data returns the image of the render() just called; 1: one render late (the
        # recorder's frames would then lag one frame slot)
        facts["renders_to_show_step"] = latency_verdict(d_ab, d_bc, floor)
        facts["no_fabric_update_delta"] = d_cd = frame_delta(frame_c, frame_d)
        d_de = frame_delta(frame_d, frame_e)
        facts["renders_to_show_step_without_fabric_update"] = latency_verdict(d_cd, d_de, floor)
        self.release(sensor)
        if not facts["fell"]:
            facts.setdefault("_failed", []).append("the body did not fall over the steps")
        if facts["renders_to_show_step"] not in (0, 1):
            facts.setdefault("_failed", []).append(
                "renders_to_show_step %s (read the deltas)" % facts["renders_to_show_step"])
        self.finish(facts)

    # ------------------------------------------------------------------ physics
    def check_physics(self, facts):
        from pxr import Usd, UsdPhysics
        from isaacsim.core.simulation_manager import PhysxScene, SimulationManager
        from rgisaac import scene_isaac, wire
        robot = self.physx_robot()
        if robot is None:
            raise RuntimeError("no physx robot among --robots: the physx build needs one")
        self.fresh()
        h = scene_isaac.build(self.ns(self.env0(), robot, "physx"))
        facts["robot"], facts["env"] = robot, h.env
        facts["scenes_found"] = [{"path": str(p.GetPath()), "active": bool(p.IsActive())}
                                 for p in Usd.PrimRange(h.stage.GetPseudoRoot(),
                                                        Usd.TraverseInstanceProxies(
                                                            Usd.PrimAllPrimsPredicate))
                                 if p.IsA(UsdPhysics.Scene)]
        facts["deactivated_scenes"] = list(h.deactivated_scenes)
        self.sub(facts, "setup_simulation", lambda: SimulationManager.setup_simulation(
            dt=wire.PHYSICS_DT, device=wire.PHYSICS_DEVICE) or "accepted")
        self.sub(facts, "fabric", lambda: self.set_fabric(True))     # as the physx runner
        self.play()
        got = self.sub(facts, "facts", lambda: scene_isaac.read_physics_facts(h))
        # the physics scenes the simulation manager sees (a static method of PhysicsScene and
        # PhysxScene in 6.2, not of SimulationManager)
        self.sub(facts, "scene_paths",
                 lambda: [str(p) for p in PhysxScene.get_physics_scene_paths(h.stage)])
        if got:
            self.meta["physics"] = facts["facts"]
            try:
                scene_isaac.judge_physics(facts["facts"])
                facts["verdict"] = "as configured"
            except Exception as e:
                facts["verdict"] = "the runner would exit: %s" % describe_error(e)
                facts.setdefault("_failed", []).append("verdict")
        self.finish(facts)

    # ------------------------------------------------------------------ kinematic
    def check_kinematic(self, facts):
        from pxr import UsdPhysics
        from isaacsim.core.simulation_manager import SimulationManager
        from rgisaac import scene_isaac, wire
        robot = self.asset_robot() or "primitive"
        self.fresh()
        h = scene_isaac.build(self.ns("none", robot, "legacy"), robot_mode="kinematic")
        facts["robot"] = robot
        facts["robot_physics_disabled"] = len(h.robot_physics_disabled)
        links = self.count_prims(h.stage, wire.ROBOT_PRIM,
                                 lambda p: p.HasAPI(UsdPhysics.RigidBodyAPI)) or [wire.ROBOT_PRIM]
        # explicit physics with a control body that does fall, fabric off: PhysX then writes its
        # results to USD, where the drift readings look (with fabric on they could not see them)
        # G1 check: with enable_fabric(False), step() writes the bodies' poses back to USD.
        control = self.add_body(h.stage, SMOKE_BODY_PRIM, CONTROL_BODY_XYZ)
        scene_isaac.make_physics_scene(h.stage)
        SimulationManager.setup_simulation(dt=wire.PHYSICS_DT, device=wire.PHYSICS_DEVICE)
        facts["fabric"] = self.set_fabric(False)
        self.play()
        sensor = self.sensor(h.camera_path, wire.LIVE_RES_HW)
        st = self.scene_state(*KIN_ROBOT, people=[list(p) for p in KIN_PEOPLE])
        scene_isaac.update(h, st)
        scene_isaac.set_camera_pose(h, KIN_EYE, KIN_TARGET)
        self.warm(sensor)
        p0 = self.kinematic_poses(h, links, control)
        for _ in range(KINEMATIC_RENDERS):
            self.render()
        p1 = self.kinematic_poses(h, links, control)
        SimulationManager.step(steps=STEPS)
        self.render()
        p2 = self.kinematic_poses(h, links, control)
        facts["renders"], facts["steps"] = KINEMATIC_RENDERS, STEPS
        facts["root_pose"] = {"xyz": p0["root"], "yaw": p0["yaw"]}
        facts["over_renders"] = kinematic_drift(p0, p1)
        facts["over_steps"] = kinematic_drift(p1, p2)
        problems = kinematic_problems(facts["over_renders"], facts["over_steps"])
        self.sub(facts, "shows_fabric_off", lambda: self._shows(h, sensor, st, "fabric_off"))
        self.sub(facts, "fabric_on", lambda: self.set_fabric(True))
        self.render()
        self.render()
        self.sub(facts, "shows_fabric_on", lambda: self._shows(h, sensor, st, "fabric_on"))
        self.release(sensor)
        for key in ("shows_fabric_off", "shows_fabric_on"):
            for name, r in (facts.get(key) or {}).items():
                if name in SHOWS_PROBES:
                    continue                    # diagnostic only, read with the mannequin's verdict
                verdict = r.get("renders_to_show", 0) if isinstance(r, dict) else 0
                if verdict == "never":
                    flush = (facts.get(key) or {}).get("mannequin_flush")
                    late = (name == "mannequin" and isinstance(flush, dict)
                            and flush.get("renders_to_show") in (0, 1))
                    problems.append("%s: the %s write did not show%s" % (
                        key, name, " until an XformPrim write of the unchanged robot pose "
                        "(mannequin_flush): USD op writes wait for a Fabric sync" if late else ""))
                elif verdict not in (0, 1):
                    problems.append("%s: the %s write: %s (read its deltas)" % (key, name, verdict))
        facts["problems"] = problems
        if problems:
            facts.setdefault("_failed", []).append("the robot did not stay put, or a write did not show")
        self.finish(facts)

    def kinematic_poses(self, h, links, control):
        """{"links": {path: [x, y, z]} (USD), "root": [x, y, z] and "yaw" (the robot's
        XformPrim), "control_usd_z", "control_rigid_z"} (None for a reading that failed)."""
        from pxr import Usd, UsdGeom
        from rgisaac import wire
        out = {"links": {}}
        for p in links:
            t = (UsdGeom.Xformable(h.stage.GetPrimAtPath(p))
                 .ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())
            out["links"][p] = [t[0], t[1], t[2]]
        pos, q = h._robot_view.get_world_poses()
        pos = pos.numpy() if callable(getattr(pos, "numpy", None)) else pos
        q = q.numpy() if callable(getattr(q, "numpy", None)) else q
        out["root"] = [float(v) for v in pos[0]]
        out["yaw"] = wire.quat_wxyz_to_yaw([float(v) for v in q[0]])
        for key, read in (("control_usd_z", lambda: self.usd_z(h.stage, control)),
                          ("control_rigid_z", lambda: self.rigid_z(control))):
            try:
                out[key] = read()
            except Exception as e:
                out[key] = None
                out[key + "_error"] = describe_error(e)
        return out

    def _shows(self, h, sensor, st, tag="shows"):
        """Whether each kind of pose write shows in the frames read after render(): a mannequin
        moved by scene_own.update (its USD ops; the robot stays), then "mannequin_flush" (the
        robot's UNCHANGED pose written through its XformPrim: a frame change there is the
        mannequin's move showing late, i.e. USD op writes wait for a Fabric sync that an
        XformPrim write brings; diagnostic only), the robot alone through its XformPrim (the
        decor stays), the camera (write_camera_pose: its USD ops). For each the frame_delta
        after one and after two renders and renders_to_show (latency_verdict); the noise floor
        first. Stills <tag>_before, <tag>_after_mannequin and <tag>_after_flush go to the
        report's stills. Everything is put back afterwards."""
        from rgisaac import scene_isaac, scene_own, wire
        floor, deltas, frame = self.noise(sensor)
        out = {"noise_floor": floor, "noise": deltas}
        people = [list(p) for p in st["people"]]
        # KIN_PEOPLE[0] stands in front of the camera, about 16 degrees right of its axis and
        # clear of the robot and the racks; G1 saw its USD write never show (robot 50 m away)
        people[0][0] += KIN_MOVES["mannequin_dx_m"]
        x, y, th = st["x"], st["y"], st["th"]
        eye = [KIN_EYE[0] + KIN_MOVES["camera_dx_m"], KIN_EYE[1], KIN_EYE[2]]
        stay = {"positions": [[x, y, h.robot_z]], "orientations": [list(wire.yaw_to_quat_wxyz(th))]}
        writes = (("mannequin", lambda: scene_own.update(h.own, dict(st, people=people))),
                  ("mannequin_flush", lambda: h._robot_view.set_world_poses(**stay)),
                  ("robot", lambda: h._robot_view.set_world_poses(
                      positions=[[x + KIN_MOVES["robot_dx_m"], y, h.robot_z]],
                      orientations=[list(wire.yaw_to_quat_wxyz(th))])),
                  ("camera", lambda: scene_isaac.write_camera_pose(h.stage, h.camera_path, eye,
                                                                   KIN_TARGET)))
        stills = {}
        if frame is not None:
            stills["before"] = self.still("%s_before" % tag, frame)
        for name, write in writes:
            write()
            self.render()
            f1 = self.frame(sensor)
            self.render()
            f2 = self.frame(sensor)
            d1, d2 = frame_delta(frame, f1), frame_delta(f1, f2)
            out[name] = {"after_1_render": d1, "after_2_renders": d2,
                         "renders_to_show": latency_verdict(d1, d2, floor)}
            if name in ("mannequin", "mannequin_flush") and f2 is not None:
                stills["after_" + name.replace("mannequin_", "")] = self.still(
                    "%s_after_%s" % (tag, name.replace("mannequin_", "")), f2)
            frame = f2 if f2 is not None else frame
        out["stills"] = stills
        scene_isaac.update(h, st)
        scene_isaac.set_camera_pose(h, KIN_EYE, KIN_TARGET)
        self.render()
        self.render()
        return out

    # ------------------------------------------------------------------ calibration
    def check_calibration(self, facts):
        """The calibration drives (world_isaac.calibrate) on the stage the physx runner builds:
        scene_isaac.build (env "none", the --physx-robot switches), setup_simulation(dt=0.01,
        device="cpu"), fabric on, play, scene_isaac.check_physics, then WorldIsaac(h, "physx",
        "none"). The facts are the world's physx_facts() ("physx", read before calibrate, so a
        drive that raises (tilt, "fell", "lifted") keeps them), calibrate()'s report and the
        switches (physx_robot), then two sub-steps: "look" (_look_run on the same world: does
        the render show what physics moves?) and, after that world is closed, "fidelity"
        (_fidelity, information only). The check fails unless calibrate's "ok" is true (the
        note says why, and what to copy into world_isaac.WHEEL_CALIBRATION), or when a sub-step
        failed (its facts stay)."""
        from isaacsim.core.simulation_manager import SimulationManager
        from rgisaac import scene_isaac, wire, world_isaac
        robot = self.physx_robot()
        if robot is None:
            raise RuntimeError("no physx robot among --robots: the calibration drives need one")
        self.fresh()
        h = scene_isaac.build(self.ns("none", robot, "physx"))
        facts["robot"], facts["env"] = robot, h.env
        facts["physx_robot"] = h.physx_robot
        SimulationManager.setup_simulation(dt=wire.PHYSICS_DT, device=wire.PHYSICS_DEVICE)
        facts["fabric"] = self.set_fabric(True)             # as the physx runner
        self.play()
        facts["physics"] = scene_isaac.check_physics(h)     # ExitError(9): not as configured
        world = world_isaac.WorldIsaac(h, "physx", "none")
        try:
            facts["physx"] = world.physx_facts()    # a failed read is recorded, not raised
            facts.update(world_isaac.calibrate(world))
            look = facts["look"] = {}               # filled as it runs: kept when it fails
            self.sub(facts, "look", lambda: self._look_run(h, world, look))
        finally:
            world.close()
        fidelity = facts["fidelity"] = {}
        self.sub(facts, "fidelity", lambda: self._fidelity(h, fidelity))
        if not facts.get("ok"):
            raise RuntimeError("the calibration drives are out of tolerance: %s"
                               % (facts.get("note") or "see the drive and turn facts"))
        self.finish(facts)

    def _look_run(self, h, world, out=None):
        """Does the render show what physics moves? The world calibrate() drove (shaping "none")
        drives LOOK_SPEED_MPS straight ahead from the start at rest for LOOK_TICKS ticks, in the
        runner's own tick order (core.run_take): set_drive on a substep's first tick (k % 2 ==
        0); render = wire.render_due(k, wire.RENDER_EVERY_DEFAULT, wire.RENDER_PHASE_DEFAULT);
        physics_step(update_fabric=render); view(); on a render tick draw(st), render() and the
        frame read (as the recorder grabs). st is the start state for look "links" (so only
        physics can move a pixel) and the view's pose for "twin" (as the runner draws it). No
        wrapper is made and nothing else is rendered from the first step to the last frame. The
        camera looks at the drive from the side (LOOK_EYE, LOOK_TARGET). The start state is
        drawn once before the camera warms up: the first draw changes our layer (the halo turns
        green, the range line shows), and that change must not count as the robot's move. The
        noise floor comes from renders of the robot at rest after that draw.
        Fills `out` (a new dict when None) as it goes and returns it: look (the switch;
        "links" for an asset robot), physics_moved_m (from the start to the view after the last
        step), end ([x, y, th]), delta (frame_delta of the run's first and last frames, so a
        change of the start's draw that shows only after the first step is in both), noise_floor,
        look_moved (changed(); None when the floor or the run's first and last frames are
        missing), renders, changed_renders (render ticks whose frame changed against the one
        before, the first against the last noise frame: near renders when the robot shows at
        every render, a handful when it shows only now and then), none_frames (render ticks
        without data, as the recorder would repeat) and the stills look_start (the last noise
        frame) and look_end. Then the robot is put back at the start at rest (reset), as
        calibrate() leaves it; also when the run raises. RuntimeError when physics moved the
        robot less than LOOK_MIN_MOVE_M or look_moved is not True; for our robot whose frames
        show no move, the message says to rerun with --physx-robot look=twin (look "links") or
        that the twin's writes do not show; for missing frames it names neither."""
        from rgisaac import scene_isaac, wire
        out = {} if out is None else out
        look = (h.physx_robot or {}).get("look", "links")
        out["look"] = look
        x0, y0, th0 = wire.ROBOT_START
        start = self.scene_state(x0, y0, th0)
        world.reset(wire.DEFAULT_SEED)
        scene_isaac.set_camera_pose(h, LOOK_EYE, LOOK_TARGET)
        world.draw(start)               # after reset the view is the start: links and twin alike
        sensor = self.sensor(h.camera_path, wire.LIVE_RES_HW)
        try:
            self.warm(sensor)
            floor, _deltas, frame0 = self.noise(sensor)
            frame, first, renders, moving, nones = frame0, None, 0, 0, 0
            for k in range(LOOK_TICKS):
                if k % wire.SUBSTEP_TICKS == 0:
                    world.set_drive(LOOK_SPEED_MPS, 0.0)
                render = wire.render_due(k, wire.RENDER_EVERY_DEFAULT, wire.RENDER_PHASE_DEFAULT)
                world.physics_step(update_fabric=render)
                v = world.view()
                if render:
                    world.draw(start if look == "links" else self.scene_state(v.x, v.y, v.th))
                    world.render()
                    f = self.frame(sensor)
                    renders += 1
                    if f is None:
                        nones += 1
                    else:
                        moving += bool(changed(frame_delta(frame, f), floor))
                        frame = f
                        first = f if first is None else first
        except Exception:
            try:
                world.reset(wire.DEFAULT_SEED)  # _fidelity's new world starts where build put it
            except Exception:                   # noqa: BLE001 - the run's error is the one raised
                pass
            raise
        finally:
            self.release(sensor)
        e = world.view()
        world.reset(wire.DEFAULT_SEED)
        moved = math.hypot(e.x - x0, e.y - y0)
        delta = frame_delta(first, frame) if renders - nones >= 2 else None
        out.update({"physics_moved_m": round(moved, 4),
                    "end": [round(e.x, 4), round(e.y, 4), round(e.th, 4)],
                    "delta": delta, "noise_floor": floor, "look_moved": changed(delta, floor),
                    "renders": renders, "changed_renders": moving, "none_frames": nones})
        out["stills"] = {key: self.still("look_" + key, f)
                         for key, f in (("start", frame0), ("end", frame)) if f is not None}
        problems = []
        if moved < LOOK_MIN_MOVE_M:
            problems.append("physics moved the robot %.3f m in %d ticks (less than %g m)"
                            % (moved, LOOK_TICKS, LOOK_MIN_MOVE_M))
        if out["look_moved"] is None:
            problems.append("the sensor gave too few frames to judge (noise floor %s, %d of %d "
                            "renders without a frame)" % (floor, nones, renders))
        elif out["look_moved"] is not True:
            problems.append("the frames show no move (delta %s, noise floor %s)" % (delta, floor))
        if problems:
            why = ""
            if moved >= LOOK_MIN_MOVE_M and out["look_moved"] is False \
                    and h.physx_robot is not None:
                why = ("; the parts on the links do not render at the physics pose: rerun with "
                       "--physx-robot look=twin" if look == "links" else
                       "; the twin's pose writes do not show")
            raise RuntimeError("the look run: %s%s" % ("; ".join(problems), why))
        return out

    def _fidelity(self, h, out=None):
        """How close the physx robot drives to the 2D legacy model (information only): a new
        WorldIsaac(h, "physx", "legacy") (the runner's default shaping), world_isaac.rest_check,
        then world_isaac.parity_check against world2d.World2D("legacy"); the world is closed
        afterwards. Fills `out` (a new dict when None) and returns it: rest, parity and
        within_loose_bounds (both "ok"). Out of bounds is a fact, not a failure; an exception (a
        world that cannot be built, a robot that fell or tipped over) fails the sub-step."""
        from rgisaac import world2d, world_isaac
        out = {} if out is None else out
        world = world_isaac.WorldIsaac(h, "physx", "legacy")
        try:
            out["rest"] = world_isaac.rest_check(world)
            out["parity"] = world_isaac.parity_check(world, world2d.World2D("legacy"))
        finally:
            world.close()
        out["within_loose_bounds"] = bool(out["rest"].get("ok") and out["parity"].get("ok"))
        return out

    # ------------------------------------------------------------------ signals
    def check_signals(self, facts):
        from rgisaac import paths
        pre, after = self.state.get("pre_kit"), self.state.get("after_kit")
        now = signal_snapshot()
        facts["before_kit"] = pre
        facts["after_simulation_app"] = after
        facts["after_install_signals"] = now
        facts["install_signals_observed"] = bool(self.state.get("installed"))
        facts["sigint_at_install"] = self.state.get("sigint_installed")
        if pre and after:
            facts["kit_replaced"] = {
                name: {"python": (pre[name] or {}).get("python") != (after[name] or {}).get("python"),
                       "c_handler": (None if (pre[name] or {}).get("c_handler") is None else
                                     (pre[name] or {}).get("c_handler") != (after[name] or {}).get("c_handler"))}
                for name in SMOKE_SIGNALS}
        if SELF_SIGNAL_TEST and self.state.get("installed"):
            ours = self.state.get("sigint_installed") or {}
            cur = now.get("SIGINT") or {}
            if (ours.get("python"), ours.get("c_handler")) != (cur.get("python"), cur.get("c_handler")):
                # Kit replaced SIGINT's handler after install_signals: a SIGINT could end the
                # process before the later checks, so none is sent (and the tools' signal path
                # is broken: a finding)
                facts["self_sigint"] = {
                    "skipped": "SIGINT's handler changed after install_signals",
                    "then": ours, "now": {"python": cur.get("python"), "c_handler": cur.get("c_handler")}}
                facts.setdefault("_failed", []).append("sigint_handler_replaced")
            else:
                got = False
                try:
                    os.kill(os.getpid(), signal.SIGINT)
                    deadline = time.monotonic() + SELF_SIGNAL_WAIT_S
                    while time.monotonic() < deadline:
                        time.sleep(0.01)
                except KeyboardInterrupt:
                    got = True
                last = getattr(paths, "last_signal", None)
                facts["self_sigint"] = {"keyboard_interrupt": got,
                                        "last_signal": last() if callable(last) else None}
                if not got:
                    facts.setdefault("_failed", []).append("self_sigint")
        self.finish(facts)

    # ------------------------------------------------------------------ timing
    def check_timing(self, facts):
        from isaacsim.core.simulation_manager import SimulationManager
        from rgisaac import scene_isaac, wire
        robot = self.physx_robot()
        self.fresh()
        if robot is not None:
            h = scene_isaac.build(self.ns(self.env0(), robot, "physx"))
        else:
            h = scene_isaac.build(self.ns(self.env0(), "primitive", "legacy"), robot_mode="kinematic")
            scene_isaac.make_physics_scene(h.stage)
        SimulationManager.setup_simulation(dt=wire.PHYSICS_DT, device=wire.PHYSICS_DEVICE)
        self.set_fabric(True)                           # as the physx runner
        self.play()
        sensor = self.sensor(h.camera_path, wire.LIVE_RES_HW)
        self.warm(sensor)
        times = {"step": [], "render": [], "get_data": []}
        clock = time.perf_counter
        for _ in range(TIMING_ITERATIONS):
            t0 = clock()
            SimulationManager.step(update_fabric=True)
            t1 = clock()
            self.render()
            t2 = clock()
            sensor.get_data(wire.CAMERA_ANNOTATOR)
            t3 = clock()
            times["step"].append(t1 - t0)
            times["render"].append(t2 - t1)
            times["get_data"].append(t3 - t2)
        self.report.bench["timing"] = {"env": h.env, "robot": h.robot, "robot_mode": h.robot_mode,
                                       "res_hw": list(wire.LIVE_RES_HW),
                                       "iterations": TIMING_ITERATIONS,
                                       "per_call": {k: stats_ms(v) for k, v in times.items()},
                                       "kit_ready_s": self.state.get("kit_ready_s")}
        self.release(sensor)
        facts["bench"] = wire.FILE_BENCH_SMOKE

    # ------------------------------------------------------------------ sockets
    def check_sockets(self, facts):
        socket_facts(facts, self.report.bench)

    # ------------------------------------------------------------------ deps
    def check_deps(self, facts):
        from rgisaac import scene_isaac, wire
        root = scene_isaac.asset_root()
        facts["asset_root"] = root
        facts["expected_license"] = dict(wire.EXPECTED_ASSET_LICENSE)
        items = [("env", wire.ENV_ASSETS[e]) for e in self.a.envs if wire.ENV_ASSETS.get(e)]
        items += [("robot", wire.ROBOT_ASSETS[r]) for r in self.a.robots if wire.ROBOT_ASSETS.get(r)]
        assets = []
        for role, rel in items:
            f = facts.setdefault(rel, {"role": role})
            if self.sub(f, "deps", lambda r=rel: self._deps(root, r)):
                assets.append({"role": role, "path": rel,
                               "license_sha256": f["deps"].get("license_sha256")})
            else:
                facts.setdefault("_failed", []).append(rel)
        self.meta["assets"] = assets
        self.meta["asset_root"] = root
        self.finish(facts)

    def _deps(self, root, rel):
        from pxr import UsdUtils
        from rgisaac import scene_isaac
        url = scene_isaac.join_url(root, rel)
        layers, deps, unresolved = UsdUtils.ComputeAllDependencies(url)
        names = sorted({(getattr(layer, "realPath", "") or layer.identifier) for layer in layers}
                       | {str(d) for d in deps})
        folders = sorted({n.rsplit("/", 1)[0] for n in names if "/" in n})
        lic = {}
        for folder in folders:
            try:
                r = scene_isaac.read_license(folder)
            except OSError as e:
                r = {"error": str(e)}
            if r is None:
                r = {"none": True, "nearest": self._nearest_license(folder, root)}
            lic[folder] = r
        own = scene_isaac.read_license(url.rsplit("/", 1)[0]) or {}
        entries = []                    # the credits need every entry: its name and path
        for n in names:
            folder = n.rsplit("/", 1)[0] if "/" in n else None
            r = lic.get(folder) or {}
            sha = r.get("sha256") or (r.get("nearest") or {}).get("sha256")
            entries.append({"path": n, "folder": folder, "license_sha256": sha})
        return {"url": url, "layers": len(layers), "assets": len(deps), "entries": entries,
                "unresolved": [str(u) for u in unresolved], "folders": lic,
                "license_sha256": own.get("sha256"), "license_expected": own.get("expected"),
                "all_expected": all(v.get("expected") for v in lic.values() if "sha256" in v)}

    @staticmethod
    def _nearest_license(folder, root):
        from rgisaac import scene_isaac
        f = folder
        for _ in range(LICENSE_WALK_MAX):
            if "/" not in f or len(f) <= len(root):
                return None
            f = f.rsplit("/", 1)[0]
            try:
                r = scene_isaac.read_license(f)
            except OSError:
                return None
            if r is not None:
                return {"folder": f, "sha256": r["sha256"], "expected": r["expected"]}
        return None


def isaacsim_version():
    """(version, source) of the running Isaac Sim, or (None, reason)."""
    try:
        import omni.kit.app
        # G1 check: IApp.get_app_version() names the Isaac Sim release (else the VERSION file).
        v = omni.kit.app.get_app().get_app_version()
        if v:
            return str(v), "omni.kit.app"
    except Exception as e:
        reason = describe_error(e)
    else:
        reason = "no app version"
    for path in (os.path.join(os.getcwd(), "VERSION"), "/isaac-sim/VERSION"):
        try:
            with open(path) as f:
                line = f.readline().strip()
            if line:
                return line, path
        except OSError:
            continue
    return None, reason


def load_body_modules():
    """Import, before Kit, the modules of this tree the checks use: amr_sim (with mock_qnx and
    rg_bridge) and rgisaac's recorder, scene_own, scene_isaac and world_isaac. paths.assert_own,
    which run_main calls right after SimulationApp, checks only modules that are loaded, so
    without this they would first load inside a check, unchecked. None of them imports Isaac or
    numpy at load (CONTRACT.md section 2). wire.ExitError(EXIT_SETUP) when one cannot be
    imported."""
    from rgisaac import wire
    try:
        import amr_sim  # noqa: F401  (imports mock_qnx and rg_bridge)
        from rgisaac import recorder, scene_isaac, scene_own, world_isaac  # noqa: F401
    except ImportError as e:
        raise wire.ExitError(wire.EXIT_SETUP, "cannot import the checks' modules: %s"
                             % e) from None


def body(ctx, a, report, state, meta, checks):
    """The Kit part: every selected check in the --only order, the reports after each.
    Returns 0 when the final report write succeeded, else wire.EXIT_ERROR."""
    from rgisaac import wire
    smoke = Smoke(a, report, state, meta)
    ctx.cleanup.append(smoke.close)
    version, source = isaacsim_version()
    meta["isaacsim_version"] = version
    report.header["isaacsim_version"] = "%s (%s)" % (version, source)
    report.header["fabric_default"] = smoke.record_fabric_default()   # fresh() restores it
    if state.get("kit_ready_s") is not None:
        report.bench["kit_ready_s"] = state["kit_ready_s"]
    for name in checks:
        smoke.current = name
        report.run(name, getattr(smoke, "check_" + name))
    failed = [n for n, r in report.results.items() if not r["ok"]]
    meta["counters"] = {"checks": len(report.results), "passed": len(report.results) - len(failed),
                        "failed": failed}
    ok = report.write()
    print("smoke: %d checks, %d failed%s; reports in %s" % (
        len(report.results), len(failed), (": " + ", ".join(failed)) if failed else "",
        report.outdir), file=sys.stderr, flush=True)
    return wire.EXIT_OK if ok and not report.write_failed else wire.EXIT_ERROR


def main(argv=None):
    """cli.parse_smoke, check_outdir, meta skeleton and tool.pid before Kit; then
    paths.run_main with a body that runs each selected check in order and writes the reports.
    Returns the exit code (with Kit, app.close ends the process first)."""
    t_start = time.monotonic()
    _setup_path()
    from rgisaac import cli, paths, wire
    argv = sys.argv[1:] if argv is None else list(argv)
    try:
        a = cli.parse_smoke(argv)
    except SystemExit as e:             # --help (0) and usage errors (2)
        return e.code if isinstance(e.code, int) else wire.EXIT_USAGE
    checks = list(dict.fromkeys(a.checks))     # the --only order ("all": SMOKE_CHECKS order)
    pre_kit = signal_snapshot()
    try:
        load_body_modules()
        outdir = paths.check_outdir(a.outdir, ROOT)
        stills = os.path.join(outdir, STILLS_DIR)
        if os.path.lexists(stills):
            raise wire.ExitError(wire.EXIT_SETUP, "%s already exists: a smoke run never "
                                 "overwrites another one's stills" % stills)
        meta = wire.meta_skeleton("smoke", TOOL, argv)
        commit, dirty = paths.source_commit(ROOT)
        meta.update({"source_commit": commit, "dirty": dirty,
                     "image_digest": os.environ.get(wire.ENV_IMAGE_DIGEST) or None,
                     "driver_version": os.environ.get(wire.ENV_DRIVER_VERSION) or None,
                     "renderer": a.renderer, "res_hw": [KIT_RES[1], KIT_RES[0]]})
        paths.write_pid(outdir)
        meta_path = os.path.join(outdir, wire.FILE_META)
        wire.write_json_atomic(meta_path, meta)
        report = Report(outdir, header={
            "tool": TOOL, "utc_start": meta["utc_start"], "argv": " ".join(argv),
            "checks": ", ".join(checks), "renderer": a.renderer,
            "source_commit": "%s%s" % (commit, " (dirty)" if dirty else ""),
            "image_digest": meta["image_digest"], "driver_version": meta["driver_version"],
            wire.ENV_HUB: os.environ.get(wire.ENV_HUB) or None,
            wire.ENV_ASSET_ROOT: os.environ.get(wire.ENV_ASSET_ROOT) or None})
        report.create()
    except wire.ExitError as e:
        print("smoke: %s" % e, file=sys.stderr)
        return e.code
    except FileExistsError as e:        # a report name taken after check_outdir looked
        print("smoke: %s" % e, file=sys.stderr)
        return wire.EXIT_SETUP
    except OSError as e:
        print("smoke: the report could not be written: %s" % e, file=sys.stderr)
        return wire.EXIT_ERROR
    state = {"pre_kit": pre_kit, "after_kit": None, "installed": False, "kit_ready_s": None}
    original = paths.install_signals

    def install_signals():              # run_main calls this right after SimulationApp started
        state["after_kit"] = signal_snapshot()
        state["kit_ready_s"] = round(time.monotonic() - t_start, 3)
        result = original()
        state["installed"] = True
        try:                            # what 'signals' compares before it sends its SIGINT
            state["sigint_installed"] = {"python": _handler_name(signal.getsignal(signal.SIGINT)),
                                         "c_handler": _c_handler(signal.SIGINT)}
        except Exception as e:
            state["sigint_installed"] = {"error": describe_error(e)}
        return result

    paths.install_signals = install_signals
    try:
        return paths.run_main(lambda ctx: body(ctx, a, report, state, meta, checks),
                              here=HERE, root=ROOT,
                              kit_config=wire.kit_config(a.renderer, KIT_RES, a.cpu_threads),
                              meta=meta, meta_path=meta_path,
                              log=lambda m: print("smoke: %s" % m, file=sys.stderr, flush=True))
    finally:
        paths.install_signals = original


if __name__ == "__main__":
    sys.exit(main())
