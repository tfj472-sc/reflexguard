"""The Isaac Sim world backends of the runner: physx (a wheeled articulation driven by the plant
command) and legacy (amr_sim's 2D model, the robot prim posed kinematically) (build group L3).

Runs: the Isaac Sim 6.2 container only. Mac-testable: the constructor's argument checks, the
calibration arithmetic, and everything else with fakes of the Isaac modules below. It must still
IMPORT on the Mac: isaacsim, omni, pxr, carb, warp and numpy are imported inside the functions
that need them (the constructor, articulation_root), never at module import time. Imports: the
standard library, amr_sim (Robot), `from . import wire, scene_isaac`, `from .world2d import
RobotView, World2D, footprint_contact`, and, lazily, these 6.2 names:
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.rendering_manager import RenderingManager
    from isaacsim.robot.experimental.wheeled_robots.robots import WheeledRobot
    from isaacsim.robot.experimental.wheeled_robots.controllers import DifferentialController
    import isaacsim.core.experimental.utils.backend as backend_utils
    numpy, and pxr (Usd, UsdPhysics) in articulation_root
The robot prim of the legacy model is posed by scene_isaac.update (its XformPrim), not here.

It implements world2d's WORLD PROTOCOL exactly (reset, set_drive, physics_step, view,
wheel_targets, contact, draw, render, describe, close); see world2d's module docstring.
Physics setup is not done here: scene_isaac.build creates the physics scene, the runner calls
SimulationManager.setup_simulation and enable_fabric, plays the timeline
(app_utils.play(commit=True)) and checks the result with scene_isaac.check_physics before this
class is built. A physx world must be built while the timeline plays: the articulation's physics
views exist only then.

physx (--plant-model physx)
  - WheeledRobot(articulation_root(h), wheel_dof_names=[left, right]) on the robot that
    scene_isaac.build referenced and placed at wire.ROBOT_START (z from the asset); the path is
    that of the one prim under h.robot_path with UsdPhysics.ArticulationRootAPI (the asset's root
    prim, or a link below it), which the physics views are made for. No positions or
    orientations are passed: the robot is there already, and a pose passed here would put the
    articulation's root LINK at the robot prim's pose, which differs from where it is when the
    root link is not at the prim's origin (a link above the origin would be pushed into the
    floor).
    DifferentialController(wheel_radius=r, wheel_base=b, max_linear_speed=wire.WHEEL_MAX_LINEAR,
    max_angular_speed=wire.WHEEL_MAX_ANGULAR) (keyword-only); each substep
    robot.apply_wheel_actions(controller.forward(np.asarray([v, w], dtype=float))) (forward takes
    an array of shape (2,) [forward speed, yaw rate] and returns [left, right] in rad/s, the
    order of wheel_dof_names).
  - At construction the root link's pose and the DOF positions are read back once: that is the
    start state. reset() puts the articulation back there (root pose, zero root velocities, the
    DOF positions, zero DOF velocities, zero wheel targets). The root link's pose in the robot
    prim's frame (its origin, and its full rotation, which need not be a yaw: a link frame with
    x up is fine) is taken from the same read, with the prim where scene_isaac.build placed it
    (wire.ROBOT_START at h.robot_z, yaw only). Every read-back undoes that transform, so view()
    reports the robot prim's frame (the frame the kinematic model poses and the footprint is
    measured in), whatever the asset's link layout; an offset above ROOT_OFFSET_NOTE is noted on
    stderr, one above ROOT_OFFSET_MAX_M refused (wire.ExitError(wire.EXIT_SETUP)). A prim frame
    tilted by more than TILT_MAX_DEG raises RuntimeError: the robot tipped over, or the root
    link is not rigid with the robot's body (a wheel as the root link turns with the wheel), and
    a heading read from it would be garbage. The prim's height (z of its origin, the same
    transform undone) more than ROOT_Z_TOL_M from h.robot_z raises RuntimeError too: below, the
    robot fell (nothing holds it); above, it was lifted (a collider starts inside another).
    motion_stats() gives the largest tilt and the height range since the last reset.
  - physx_facts(): what the articulation's physics views hold (link masses, inertias and
    centres of mass, the DOFs' drive types, gains and limits), read through the tensor backend
    for the record; a read that fails is recorded, never raised.
  - drive shaping "legacy": the shaping target is the plant command of the substep; a new
    command, a zero included, replaces the target at once (the drive never keeps a stale
    command). The shaped speed v then moves towards that target as amr_sim.Robot.step moves its
    v: by at most wire.DRIVE_SHAPING_ACCEL * 0.02 per substep when speeding up and
    wire.DRIVE_SHAPING_DECEL * 0.02 when slowing down (|target| < |v|), so a zero command still
    ramps v down at 1.2 m/s^2 and stopping distances match the evidence model. The update IS
    amr_sim.Robot.step's (an amr_sim.Robot whose pose is not used holds the shaped speed), never
    a copy; tests/test_contract.py pins wire.DRIVE_SHAPING_ACCEL/DECEL to amr_sim.ACCEL/DECEL.
    The shaped speed is open loop (the previous shaped command, not the measured speed). wz is
    not shaped. "none": the command as is.
  - r and b: from the asset geometry (scene_isaac's h.wheel_geometry, smoke_g1 at bring-up),
    then calibrated: calibrate() runs the drives of wire.CALIBRATION_DRIVE and
    wire.CALIBRATION_TURN, judges them by the whole drives (the bring-up tolerances), and
    proposes the values that go into WHEEL_CALIBRATION from their steady part (after
    CAL_SETTLE_S: the wheels' spin-up is drive dynamics, not geometry), only when the robot
    drove straight and the correction is a plausible geometry error. Its report also holds
    physx_facts() and each drive's largest tilt and height span.
    describe()["wheel_calibration"] records the values in use and their source ("asset" or
    "calibrated"). The wheel joint names always come from the asset.
  - Fidelity (information only): rest_check (zero commands leave the robot where it is) and
    parity_check (PARITY_SCRIPT through a physx world with shaping "legacy" against the 2D
    model, substep by substep, within loose bounds). Out of bounds is reported as "ok" false,
    never raised: a physics plant is close to the 2D model, not identical.
  - physics_step(update_fabric): SimulationManager.step(update_fabric=update_fabric), on every
    tick; then the root link's pose and velocities are read from the physics results (the
    tensor backend, forced: never Fabric or USD, which hold a pose up to render_every - 1 ticks
    old) and turned into the cached view: x, y, th of the robot prim's frame (th: the yaw of
    the prim's orientation), v = the root link's linear velocity along the heading, w = its
    angular velocity about z, odo += |v| * dt.
  - The substep sequence is enforced as in World2D (set_drive once per substep, then exactly two
    physics_step calls; RuntimeError otherwise), so each set_drive shapes exactly one substep.
legacy (--plant-model legacy; also what the mirror and the replay use, through scene_isaac)
  - a world2d.World2D does the robot: amr_sim.Robot integrates (vx, wz) for 20 ms in the second
    physics_step after each set_drive (the tick that ends the substep), exactly as the 2D
    evidence model (the same code, so the same numbers); physics is not stepped and
    update_fabric is ignored; the robot prim is posed in draw() by scene_isaac.update(h, st,
    robot=True) (XformPrim.set_world_poses with wire.yaw_to_quat_wxyz); the robot's physics is
    disabled by scene_isaac.build(robot_mode="kinematic").
Shared: view() is the planner's view (x, y, th, v, w, odo) as Python floats; yaw from a
quaternion with wire.quat_wxyz_to_yaw; colliders of the warehouse and racks are disabled (one
invisible ground collider), so the 2D shelves stay drawing-only (2D parity). render() is
RenderingManager.render(): one app update without stepping physics, also before reset() (the
runner's pump while it waits). The world has no randomness: reset(seed) only checks the seed.

Errors: TypeError or ValueError for bad arguments (before anything is imported);
wire.ExitError(wire.EXIT_SETUP) when the physx robot cannot be set up (no wheel geometry, a
missing Isaac module, not exactly one articulation root under the robot prim, an articulation
that does not load, wheel joints that are not DOFs of it, its physics views not available, a
start state that is not finite or not a rotation, a root link far from the prim);
RuntimeError for a protocol violation, a call after close(), a failed physics read or write
while running (with the Isaac error chained), a non-finite physics state or an orientation that
is not a unit quaternion, a robot tilted by more than TILT_MAX_DEG, a robot prim more than
ROOT_Z_TOL_M above or below its start height, or a robot that is not at the start after
reset(). Notes go to stderr with the prefix "world: ".
"""
from __future__ import annotations

import math
import sys

import amr_sim

from . import scene_isaac, wire
from .world2d import RobotView, World2D, footprint_contact

MODELS = ("physx", "legacy")
SHAPINGS = ("legacy", "none")
ROBOT_MODE_OF_MODEL = {"physx": "physx", "legacy": "kinematic"}   # scene_isaac robot_mode

# Calibrated wheel geometry per robot, written here after the calibration drives of bring-up
# (calibrate()): {"wheel_radius_m": r, "wheel_base_m": b}. None: the geometry scene_isaac read
# from the asset (h.wheel_geometry; source "asset").
WHEEL_CALIBRATION = {"differential_base": None, "primitive": None, "nova_carter": None}

START_TOL_M = 0.05          # the first physics_step after reset() must find the robot this close
START_TOL_RAD = 0.05        # to wire.ROBOT_START (one 10 ms step moves it 0.015 m at most)
ROOT_OFFSET_MAX_M = 0.5     # the root link's origin at most this far from the robot prim's (x, y)
ROOT_OFFSET_NOTE = 1e-3     # m or rad: a larger root link offset is noted on stderr
TILT_MAX_DEG = 30.0         # the prim frame's z axis at most this far from world z (else raise)
ROOT_Z_TOL_M = 0.1          # the prim's height at most this far from h.robot_z (else raise:
                            # below, the robot fell; above, it was lifted)
QUAT_NORM_TOL = 0.01        # an orientation whose norm is further from 1 is not a rotation
TENSOR_BACKEND = "tensor"   # the physics results (isaacsim.core.experimental backends)
FACTS_PLACES = 6            # physx_facts() and motion_stats() round their numbers to this

# calibrate(): the proposal and its plausibility (the whole drives decide "ok").
CAL_SETTLE_S = 1.0          # the proposal uses each drive after this long (its steady part)
CAL_STRAIGHT_MAX_DEG = 5.0  # the straight drive may change the heading by at most this ...
CAL_LATERAL_MAX_REL = 0.05  # ... and end at most this fraction of its expected distance aside
CAL_CORRECTION_MAX = 0.2    # a proposed r or b further than this (relative) from the driven one
                            # is not a geometry error: no proposal
CAL_DRIFT_NOTE_M = 0.1      # a turn in place that moves the robot's origin further is noted
TILT_NOTE_DEG = 2.0         # a drive that tilts the robot further (max_tilt_deg) is noted

# rest_check and parity_check: information only, loose bounds (out of bounds is "ok" false).
REST_SUBSTEPS = 100         # rest_check: 2 s of zero commands
REST_MAX_M = 0.001          # ... the robot drifts at most this far (m) and turns at most
REST_MAX_RAD = 0.001        # ... this much (rad)
PARITY_POS_M = 0.10         # parity_check: at every substep's end within this of the 2D model
PARITY_TH_RAD = math.radians(10)    # ... and this in heading
PARITY_STOP_M = 0.05        # ... and the two stopping distances from 1 m/s within this
STOP_V_EPS = 1e-3           # a robot whose |v| is below this (m/s) has stopped
# A drive of every kind the planner gives: cruise, a stop from 1 m/s, turns either way, reverse.
PARITY_SCRIPT = tuple([(1.0, 0.0)] * 60 + [(0.0, 0.0)] * 60 + [(0.8, 0.6)] * 50
                      + [(0.5, -1.2)] * 30 + [(-0.4, 0.3)] * 40 + [(0.0, 0.9)] * 30
                      + [(1.2, 0.0)] * 40)
PARITY_STOP_FROM = 60       # the stop of PARITY_SCRIPT starts at this substep (from 1 m/s)

# Substep phases (as World2D's).
_EXPECT_DRIVE = 0           # set_drive() comes next (after reset, or after a substep ended)
_FIRST_TICK = 1             # set_drive() ran: the substep's first physics_step comes next
_SECOND_TICK = 2            # the first tick ran: the next physics_step ends the substep


def _log(msg: str) -> None:
    print("world: %s" % msg, file=sys.stderr, flush=True)


def _number(value, what: str) -> float:
    """value as a float; ValueError for a bool, a non-number or a non-finite value."""
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("%s must be a finite number, got %r" % (what, value))
    return float(value)


def _positive(value, what: str) -> float:
    v = _number(value, what)
    if v <= 0.0:
        raise ValueError("%s must be > 0, got %r" % (what, value))
    return v


def _seed(seed) -> int:
    if isinstance(seed, bool) or not isinstance(seed, int):
        raise ValueError("seed must be an int, got %r" % (seed,))
    return seed


def _plain(x, depth: int = 0):
    """x as JSON-safe Python values (physx_facts): an array (warp: .numpy(), numpy: .tolist())
    as nested lists, a float rounded to FACTS_PLACES, a non-finite float as its repr ('inf',
    'nan'), None, bool, int and str as they are, anything else as str(x). Pure, no numpy."""
    if depth > 8:
        return repr(x)
    if x is None or isinstance(x, (bool, int, str)):
        return x
    if isinstance(x, float):
        return round(x, FACTS_PLACES) if math.isfinite(x) else repr(x)
    if isinstance(x, (list, tuple)):
        return [_plain(c, depth + 1) for c in x]
    for name in ("numpy", "tolist"):
        to_host = getattr(x, name, None)
        if callable(to_host):
            return _plain(to_host(), depth + 1)
    return str(x)


def _one_robot(value):
    """A getter's value for the one wrapped robot: its leading prim axis (length 1) dropped, so
    the value is per DOF or per link."""
    if isinstance(value, list) and len(value) == 1 and isinstance(value[0], list):
        return value[0]
    return value


# ------------------------------------------------------------- rotations (w, x, y, z), pure
def _quat_unit(q: tuple, what: str) -> tuple:
    """q scaled to norm 1; RuntimeError when its norm is not within QUAT_NORM_TOL of 1 (float32
    getters give a norm within about 1e-7 of 1; anything else is not a rotation)."""
    n = math.sqrt(sum(c * c for c in q))
    if not abs(n - 1.0) <= QUAT_NORM_TOL:
        raise RuntimeError("world: the %s %r is not a unit quaternion (norm %r)" % (what, q, n))
    return tuple(c / n for c in q)


def _quat_mul(a: tuple, b: tuple) -> tuple:
    """The Hamilton product a * b (the rotation b, then a)."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def _quat_conj(q: tuple) -> tuple:
    """The inverse of a unit quaternion."""
    return (q[0], -q[1], -q[2], -q[3])


def _quat_rotate(q: tuple, v: tuple) -> tuple:
    """The vector v rotated by the unit quaternion q."""
    w, x, y, z = q
    tx = 2.0 * (y * v[2] - z * v[1])            # t = 2 (q.xyz x v); v' = v + w t + q.xyz x t
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz,
            v[2] + w * tz + x * ty - y * tx)


def _quat_angle(q: tuple) -> float:
    """The rotation angle (rad, 0..pi) of a unit quaternion."""
    return 2.0 * math.atan2(math.sqrt(q[1] * q[1] + q[2] * q[2] + q[3] * q[3]), abs(q[0]))


def _tilt_deg(q: tuple) -> float:
    """The angle (degrees) between world z and the z axis of the frame a unit quaternion
    rotates to."""
    cos_tilt = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2])
    return math.degrees(math.acos(max(-1.0, min(1.0, cos_tilt))))


def articulation_root(h) -> str:
    """The path of the one prim under h.robot_path (itself included, instance proxies
    traversed) that carries UsdPhysics.ArticulationRootAPI: the path the articulation's physics
    views are made for (the asset's root prim, or a link below it). Isaac-only (pxr).
    wire.ExitError(wire.EXIT_SETUP) without a stage, a robot prim, or exactly one such prim."""
    from pxr import Usd, UsdPhysics
    stage = h.stage
    root = stage.GetPrimAtPath(h.robot_path) if stage is not None else None
    if not root or not root.IsValid():
        raise wire.ExitError(wire.EXIT_SETUP, "world: no robot prim at %s on the scene's stage"
                             % (h.robot_path,))
    hits = [str(p.GetPath()) for p in Usd.PrimRange(
        root, Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate))
        if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if len(hits) != 1:
        raise wire.ExitError(wire.EXIT_SETUP, "world: %d articulation roots under %s (%s): the "
                             "physx plant needs exactly one" % (len(hits), h.robot_path,
                                                                ", ".join(hits) or "none"))
    return hits[0]


class _Shaper:
    """The shaped forward speed of drive shaping "legacy": amr_sim.Robot.step's own speed update
    (the robot's pose is integrated but never used), so the rule and the limits are amr_sim's."""

    def __init__(self) -> None:
        self._robot = amr_sim.Robot()           # v = 0

    def step(self, target: float, dt: float) -> float:
        """Move the shaped speed towards `target` for one substep of dt s; returns it."""
        self._robot.step(target, 0.0, dt)
        return float(self._robot.v)


# =============================================================================== calibration
def calibrated_geometry(radius_m: float, base_m: float, drive_expected_m: float,
                        drive_measured_m: float, turn_expected_deg: float,
                        turn_measured_deg: float) -> dict:
    """The wheel geometry that makes the calibration drives come out as expected, from the one
    they were driven with (pure).

    With wheels that roll without slip and follow their targets, a straight drive covers
    expected * r_true / r and a turn in place turns expected * (r_true / r) * (b / b_true), so
    r_true = r * drive_measured / drive_expected and
    b_true = b * (r_true / r) * turn_expected / turn_measured.
    Returns {"wheel_radius_m", "wheel_base_m"} rounded to 0.1 mm. ValueError unless every value
    is a finite number > 0 (a robot that drove or turned the wrong way has no geometry to fix:
    its wheel order or joint axes are wrong)."""
    r = _positive(radius_m, "radius_m")
    b = _positive(base_m, "base_m")
    de = _positive(drive_expected_m, "drive_expected_m")
    dm = _positive(drive_measured_m, "drive_measured_m")
    te = _positive(turn_expected_deg, "turn_expected_deg")
    tm = _positive(turn_measured_deg, "turn_measured_deg")
    r_true = r * dm / de
    b_true = b * (r_true / r) * (te / tm)
    return {"wheel_radius_m": round(r_true, 4), "wheel_base_m": round(b_true, 4)}


def _substeps(duration: float, sub_dt: float) -> tuple[int, int]:
    """(substeps of a drive, substeps before its steady part): the whole substeps nearest
    `duration` s and CAL_SETTLE_S s. ValueError when no steady part is left."""
    n = int(round(duration / sub_dt))
    settle = int(round(CAL_SETTLE_S / sub_dt))
    if not 1 <= settle < n:
        raise ValueError("a calibration drive of %r s leaves no steady part after %g s"
                         % (duration, CAL_SETTLE_S))
    return n, settle


def _drive_run(world, seed: int, speed: float, duration: float, expected_m: float,
               rel_tol: float) -> tuple[dict, float, float, float]:
    """The straight drive: `speed` m/s for the whole substeps nearest `duration` s from rest at
    the start. Distances are measured along the start heading (signed: backwards is < 0), the
    heading change is summed tick by tick (so a whole turn is not lost). The steady part is
    the displacement from CAL_SETTLE_S to the end. "straight": the heading changed by at most
    CAL_STRAIGHT_MAX_DEG and the robot ended at most CAL_LATERAL_MAX_REL x the expected
    distance aside (else its wheels do not drive alike). max_tilt_deg and z_span_m: the
    world's motion_stats() over the drive. Returns (report, forward_m, steady_forward_m,
    steady_expected_m), the last three unrounded."""
    n, settle = _substeps(duration, world._sub_dt)
    t, t_settle = n * world._sub_dt, settle * world._sub_dt
    expected = expected_m * t / duration
    steady_expected = expected_m * (t - t_settle) / duration
    world.reset(seed)
    s = world.view()
    c, sn = math.cos(s.th), math.sin(s.th)
    prev, turned, mid = s.th, 0.0, None
    for i in range(n):
        world.set_drive(speed, 0.0)
        for _tick in range(wire.SUBSTEP_TICKS):
            world.physics_step()
            th = world.view().th
            turned += wire.wrap_angle(th - prev)
            prev = th
        if i + 1 == settle:
            mid = world.view()
    e = world.view()
    stats = world.motion_stats()
    dx, dy = e.x - s.x, e.y - s.y
    forward, lateral = dx * c + dy * sn, -dx * sn + dy * c
    steady = (e.x - mid.x) * c + (e.y - mid.y) * sn
    err = (forward - expected) / expected
    heading = math.degrees(turned)
    straight = (abs(heading) <= CAL_STRAIGHT_MAX_DEG
                and abs(lateral) <= CAL_LATERAL_MAX_REL * expected)
    report = {"command_mps": speed, "duration_s": round(t, 6), "expected_m": round(expected, 4),
              "forward_m": round(forward, 4), "lateral_m": round(lateral, 4),
              "heading_change_deg": round(heading, 3), "error": round(err, 5),
              "tolerance": rel_tol, "ok": abs(err) <= rel_tol, "straight": straight,
              "max_tilt_deg": stats["max_tilt_deg"], "z_span_m": stats["z_span_m"],
              "steady_from_s": round(t_settle, 6), "steady_expected_m": round(steady_expected, 4),
              "steady_forward_m": round(steady, 4),
              "steady_error": round((steady - steady_expected) / steady_expected, 5)}
    return report, forward, steady, steady_expected


def _turn_run(world, seed: int, rate: float, duration: float, expected_deg: float,
              tol_deg: float) -> tuple[dict, float, float, float]:
    """The turn in place: `rate` rad/s for the whole substeps nearest `duration` s from rest at
    the start; the angle is summed tick by tick (signed: counter-clockwise is > 0). The steady
    part is the angle turned from CAL_SETTLE_S to the end. drift_m: how far the robot's origin
    moved. max_tilt_deg and z_span_m: the world's motion_stats() over the turn. Returns
    (report, measured_deg, steady_deg, steady_expected_deg), the last three unrounded."""
    n, settle = _substeps(duration, world._sub_dt)
    t, t_settle = n * world._sub_dt, settle * world._sub_dt
    expected = expected_deg * t / duration
    steady_expected = expected_deg * (t - t_settle) / duration
    world.reset(seed)
    s = world.view()
    prev, total, at_settle = s.th, 0.0, 0.0
    for i in range(n):
        world.set_drive(0.0, rate)
        for _tick in range(wire.SUBSTEP_TICKS):
            world.physics_step()
            th = world.view().th
            total += wire.wrap_angle(th - prev)
            prev = th
        if i + 1 == settle:
            at_settle = total
    e = world.view()
    stats = world.motion_stats()
    measured = math.degrees(total)
    steady = math.degrees(total - at_settle)
    err = measured - expected
    report = {"command_radps": rate, "duration_s": round(t, 6),
              "expected_deg": round(expected, 3), "measured_deg": round(measured, 3),
              "drift_m": round(math.hypot(e.x - s.x, e.y - s.y), 4), "error_deg": round(err, 3),
              "tolerance_deg": tol_deg, "ok": abs(err) <= tol_deg,
              "max_tilt_deg": stats["max_tilt_deg"], "z_span_m": stats["z_span_m"],
              "steady_from_s": round(t_settle, 6),
              "steady_expected_deg": round(steady_expected, 3),
              "steady_measured_deg": round(steady, 3),
              "steady_error_deg": round(steady - steady_expected, 3)}
    return report, measured, steady, steady_expected


def calibrate(world: WorldIsaac, *, seed: int = wire.DEFAULT_SEED) -> dict:
    """The calibration drives of bring-up on a physx WorldIsaac built with shaping "none" (the
    drives measure the wheel geometry, not the shaping), through the world protocol only:
      drive  wire.CALIBRATION_DRIVE: 0.5 m/s for 4 s from rest must cover 2.0 m within 5 %
             along the start heading;
      turn   wire.CALIBRATION_TURN: 0.5 rad/s for 2 pi s (the nearest whole substeps, 6.28 s;
             the expected value is scaled to that time) must turn 180 degrees within 5 degrees,
             counter-clockwise.
    Each starts with reset(seed); the world is reset again at the end (robot at the start, at
    rest). "ok": both whole drives within those tolerances.

    "proposed": the values for WHEEL_CALIBRATION, from calibrated_geometry() over the steady
    part of each drive (after CAL_SETTLE_S, against the command over the same time), so the
    wheels' spin-up does not shrink r and b and a cruise with them runs at the commanded speed.
    None, with the reason in "note", when the robot drove backwards or turned clockwise (wheel
    order or joint axes), did not drive straight (one wheel slower than the other, slipping or
    reversed), or the correction of r or b exceeds CAL_CORRECTION_MAX (not a geometry error:
    the joints' drives, slip or the asset's wheel geometry). When the wheels drive alike, a
    turn in place that moved the robot's origin more than CAL_DRIFT_NOTE_M is noted (the
    turning centre is off the origin, or a wheel slips); it does not change r or b.

    "physx": world.physx_facts(), read before the drives. Each drive's report also holds its
    max_tilt_deg and z_span_m (motion_stats()); a drive that tilted the robot by more than
    TILT_NOTE_DEG is noted (it rocks or lifts a wheel: check the link masses and centres of
    mass in "physx"). Neither changes "ok" or the proposal.

    Returns a JSON-serialisable dict: {"robot", "geometry" (describe()'s wheel_calibration, the
    values driven with), "physx", "drive": {...}, "turn": {...}, "ok", "proposed", "note"}.
    TypeError for another world; ValueError for a legacy model or shaping "legacy".

    At bring-up, inside the Isaac Sim container, on a physx stage set up as the runner sets it
    up (a: what scene_isaac.build reads, with robot "primitive" (our articulated robot) or
    "differential_base", plant_model "physx"):
        h = scene_isaac.build(a)
        SimulationManager.setup_simulation(dt=wire.PHYSICS_DT, device=wire.PHYSICS_DEVICE)
        SimulationManager.enable_fabric(True)
        app_utils.play(commit=True)
        scene_isaac.check_physics(h)
        world = WorldIsaac(h, "physx", "none")
        report = calibrate(world)       # then world.close(); record the report
    """
    if not isinstance(world, WorldIsaac):
        raise TypeError("calibrate needs a WorldIsaac, got %r" % (world,))
    if world._model != "physx" or world._shaping != "none":
        raise ValueError("calibrate needs a physx WorldIsaac with drive shaping 'none' (got %r, "
                         "%r): the drives measure the wheel geometry, not the shaping"
                         % (world._model, world._shaping))
    seed = _seed(seed)
    desc = world.describe()
    geom = desc["wheel_calibration"]
    physx = world.physx_facts()         # as the stage set the robot up, before any drive
    drive, forward, d_steady, d_steady_exp = _drive_run(world, seed, *wire.CALIBRATION_DRIVE)
    turn, measured, t_steady, t_steady_exp = _turn_run(world, seed, *wire.CALIBRATION_TURN)
    world.reset(seed)
    proposed, notes = None, []
    if forward <= 0.0:
        notes.append("the robot did not drive forwards (%.4f m): check the wheel joints' axes"
                     % forward)
    if measured <= 0.0:
        notes.append("the robot did not turn counter-clockwise (%.3f deg): check the wheel order "
                     "(left, right) and the joints' axes" % measured)
    if not drive["straight"]:
        notes.append("the robot did not drive straight (heading changed by %.1f deg, %.3f m "
                     "aside): one wheel is slower than the other, slips, or turns the wrong way: "
                     "check the wheel joints' drives and axes"
                     % (drive["heading_change_deg"], drive["lateral_m"]))
    if not notes and (d_steady <= 0.0 or t_steady <= 0.0):
        notes.append("the robot did not keep moving after %g s (steady part: %.4f m, %.3f deg): "
                     "check the wheel joints' drives" % (CAL_SETTLE_S, d_steady, t_steady))
    wheels_alike = not notes            # forwards, counter-clockwise, straight, kept moving
    if wheels_alike:
        r, b = geom["wheel_radius_m"], geom["wheel_base_m"]
        fit = calibrated_geometry(r, b, d_steady_exp, d_steady, t_steady_exp, t_steady)
        change = max(abs(fit["wheel_radius_m"] / r - 1.0), abs(fit["wheel_base_m"] / b - 1.0))
        if change > CAL_CORRECTION_MAX:
            notes.append("the drives call for r %.4f m and b %.4f m, %.0f %% from the values "
                         "driven with (more than %.0f %%): that is not a geometry error: check "
                         "the wheel joints' drives (do the wheels reach their targets?), wheel "
                         "slip and the asset's wheel geometry"
                         % (fit["wheel_radius_m"], fit["wheel_base_m"], 100.0 * change,
                            100.0 * CAL_CORRECTION_MAX))
        else:
            proposed = fit
            notes.append("copy 'proposed' into world_isaac.WHEEL_CALIBRATION[%r] and drive "
                         "again" % desc["robot"])
    if wheels_alike and turn["drift_m"] > CAL_DRIFT_NOTE_M:
        notes.append("turning in place moved the robot's origin %.3f m: its turning centre (the "
                     "wheel axle's midpoint) is not at the robot prim's origin, or a wheel slips "
                     "(r and b do not depend on this; the 2D model turns about its origin)"
                     % turn["drift_m"])
    tilted = ["%.2f degrees in the %s" % (rep["max_tilt_deg"], name)
              for name, rep in (("straight drive", drive), ("turn", turn))
              if rep["max_tilt_deg"] > TILT_NOTE_DEG]
    if tilted:
        notes.append("the robot tilted by up to %s (more than %g): it rocks or lifts a wheel; "
                     "check the link masses and centres of mass in 'physx'"
                     % (" and ".join(tilted), TILT_NOTE_DEG))
    return {"robot": desc["robot"], "geometry": dict(geom), "physx": physx, "drive": drive,
            "turn": turn, "ok": bool(drive["ok"] and turn["ok"]), "proposed": proposed,
            "note": "; ".join(notes)}


# ================================================================ fidelity: rest and parity
def rest_check(world, *, seed: int = wire.DEFAULT_SEED, substeps: int = REST_SUBSTEPS) -> dict:
    """Zero commands for `substeps` substeps from rest at the start, through the world protocol
    only: the robot must stay where it is (information only). Returns {"substeps", "drift_m"
    (the largest distance from the start), "turn_rad" (the largest heading change), "ok"
    (within REST_MAX_M and REST_MAX_RAD)}; out of bounds is "ok" false, never an exception (a
    physx world still raises when its robot falls, is lifted or tips over). The world is reset
    before and after. ValueError for a bad seed or substeps (an int >= 1)."""
    seed = _seed(seed)
    if isinstance(substeps, bool) or not isinstance(substeps, int) or substeps < 1:
        raise ValueError("substeps must be an int >= 1, got %r" % (substeps,))
    world.reset(seed)
    s = world.view()
    drift = turn = 0.0
    for _i in range(substeps):
        world.set_drive(0.0, 0.0)
        for _tick in range(wire.SUBSTEP_TICKS):
            world.physics_step()
            v = world.view()
            drift = max(drift, math.hypot(v.x - s.x, v.y - s.y))
            turn = max(turn, abs(wire.wrap_angle(v.th - s.th)))
    world.reset(seed)
    return {"substeps": substeps, "drift_m": round(drift, 6), "turn_rad": round(turn, 6),
            "ok": bool(drift <= REST_MAX_M and turn <= REST_MAX_RAD)}


def parity_check(world, ref, *, seed: int = wire.DEFAULT_SEED, script=PARITY_SCRIPT) -> dict:
    """The same commands (script: (vx, wz) per substep) through `world` and `ref` (a
    world2d.World2D("legacy"), the 2D evidence model), both from rest at the start, through the
    world protocol only, compared at the end of every substep (information only): the largest
    position, heading and speed differences, and the two stopping distances of the stop at
    PARITY_STOP_FROM (both from the same command). Each world's stopping distance is found on
    its own: from where it was when the stop began to the first substep end of the stop (its
    run of zero commands) at which its |v| < STOP_V_EPS; None when it did not stop within it.
    Returns {"substeps", "max_pos_m", "max_th_rad", "max_v", "stop_m": [world's, ref's], "ok"
    (within PARITY_POS_M, PARITY_TH_RAD and PARITY_STOP_M)}; out of bounds is "ok" false, never
    an exception. Both are reset before and after. ValueError for a physx WorldIsaac whose
    drive shaping is not "legacy" (its speed would not be shaped as the 2D model's), or a bad
    seed."""
    if isinstance(world, WorldIsaac) and world._model == "physx" and world._shaping != "legacy":
        raise ValueError("parity_check needs a physx WorldIsaac with drive shaping 'legacy' (got "
                         "%r): the 2D model shapes its speed so" % (world._shaping,))
    seed = _seed(seed)
    world.reset(seed)
    ref.reset(seed)
    worst_p = worst_th = worst_v = 0.0
    start = None                        # (world's view, ref's view) when the stop began
    stop = [None, None]
    stopping = False                    # inside the stop's run of zero commands
    for i, (vx, wz) in enumerate(script):
        for w in (world, ref):
            w.set_drive(vx, wz)
            for _tick in range(wire.SUBSTEP_TICKS):
                w.physics_step()
        views = (world.view(), ref.view())
        a, b = views
        worst_p = max(worst_p, math.hypot(a.x - b.x, a.y - b.y))
        worst_th = max(worst_th, abs(wire.wrap_angle(a.th - b.th)))
        worst_v = max(worst_v, abs(a.v - b.v))
        if i + 1 == PARITY_STOP_FROM:
            start, stopping = views, True
        elif stopping and (vx, wz) == (0.0, 0.0):
            for j, (v, s) in enumerate(zip(views, start)):
                if stop[j] is None and abs(v.v) < STOP_V_EPS:
                    stop[j] = math.hypot(v.x - s.x, v.y - s.y)
        else:
            stopping = False
    world.reset(seed)
    ref.reset(seed)
    stop_ok = None not in stop and abs(stop[0] - stop[1]) <= PARITY_STOP_M
    return {"substeps": len(script), "max_pos_m": round(worst_p, 6),
            "max_th_rad": round(worst_th, 6), "max_v": round(worst_v, 6),
            "stop_m": [None if d is None else round(d, 4) for d in stop],
            "ok": bool(worst_p <= PARITY_POS_M and worst_th <= PARITY_TH_RAD and stop_ok)}


# =============================================================================== the world
class WorldIsaac:
    """h: scene_isaac.SceneHandles from scene_isaac.build(a, robot_mode=...) ("physx" for
    model "physx", "kinematic" for "legacy"); model: "physx" | "legacy"; shaping: "legacy" |
    "none" (physx only; checked, and without effect, for legacy); dt: the physics tick (s);
    physx: exactly wire.PHYSICS_DT, the physics scene's step. ValueError for a model/robot_mode
    mismatch, an unknown model or shaping, a bad dt or footprint, or (physx) a non-finite
    h.robot_z; TypeError when h is not SceneHandles; wire.ExitError(wire.EXIT_SETUP) when the
    physx robot cannot be set up (see the module docstring). A physx world is built while the
    timeline plays; it reads the start state back and leaves the robot there at rest, as after
    reset()."""

    def __init__(self, h, model: str = "physx", shaping: str = "legacy", *,
                 dt: float = wire.PHYSICS_DT) -> None:
        # ------------------------------------------------------- arguments (nothing imported)
        if not isinstance(h, scene_isaac.SceneHandles):
            raise TypeError("h must be the scene_isaac.SceneHandles of scene_isaac.build, got %r"
                            % (h,))
        if model not in MODELS:
            raise ValueError("model must be one of %s, got %r" % (", ".join(MODELS), model))
        if shaping not in SHAPINGS:
            raise ValueError("shaping must be one of %s, got %r" % (", ".join(SHAPINGS), shaping))
        if h.robot_mode != ROBOT_MODE_OF_MODEL[model]:
            raise ValueError("model %r needs a scene built with robot_mode %r, but h.robot_mode "
                             "is %r" % (model, ROBOT_MODE_OF_MODEL[model], h.robot_mode))
        dt = _positive(dt, "dt")
        if model == "physx" and abs(dt - wire.PHYSICS_DT) > 1e-12:
            raise ValueError("physx steps the physics scene's dt: dt must be %g, got %r"
                             % (wire.PHYSICS_DT, dt))
        fp = h.footprint_half_m
        if not isinstance(fp, (list, tuple)) or len(fp) != 2:
            raise ValueError("h.footprint_half_m must be [half_length, half_width], got %r" % (fp,))
        hl, hw = (_number(c, "h.footprint_half_m") for c in fp)
        if hl < 0.0 or hw < 0.0:
            raise ValueError("h.footprint_half_m must not be negative, got %r" % (fp,))
        # physx: the robot prim's z, where scene_isaac.build placed it (the root link's offset)
        self._z0 = _number(h.robot_z, "h.robot_z") if model == "physx" else None
        sd = scene_isaac.describe(h)
        self._h = h
        self._model = model
        self._shaping = shaping
        self._dt = dt
        self._sub_dt = wire.SUBSTEP_TICKS * dt
        self._hl, self._hw = hl, hw
        self._robot_name = h.robot
        self._env = h.env
        self._robot_asset = sd["robot_asset"]
        self._robot_lic = sd["robot_license_sha256"]
        self._closed = False
        self._legacy = None             # World2D (legacy)
        self._wheel_cal = None          # {"wheel_radius_m", "wheel_base_m", "source"} (physx)
        self._articulation_path = None  # the prim with the ArticulationRootAPI (physx)
        self._robot = None              # WheeledRobot (physx)
        self._controller = None         # DifferentialController (physx)
        if model == "legacy":
            self._legacy = World2D("legacy", dt=dt)
        else:
            dofs, self._wheel_cal = self._wheel_setup(h)
        # ------------------------------------------------------- Isaac (container only)
        try:
            from isaacsim.core.rendering_manager import RenderingManager
        except ImportError as e:
            raise wire.ExitError(wire.EXIT_SETUP, "world: Isaac Sim's RenderingManager cannot be "
                                 "imported (WorldIsaac runs inside the Isaac Sim 6.2 container): "
                                 "%s" % e) from e
        self._rm = RenderingManager
        if model == "physx":
            self._setup_physx(h, dofs)

    # ------------------------------------------------------------------ physx set-up
    @staticmethod
    def _wheel_setup(h) -> tuple:
        """((left_dof, right_dof), {"wheel_radius_m", "wheel_base_m", "source"}) of a physx
        robot: the joint names from the asset, r and b from WHEEL_CALIBRATION when it has an
        entry for h.robot, else from the asset."""
        g = h.wheel_geometry
        if not isinstance(g, dict) or not all(k in g for k in ("wheel_radius_m", "wheel_base_m",
                                                               "left_dof", "right_dof")):
            raise wire.ExitError(wire.EXIT_SETUP, "world: the drive wheels of %r were not "
                                 "identified in the asset (h.wheel_geometry %r): the physx plant "
                                 "needs them (smoke_g1 --only robot)" % (h.robot, g))
        left, right = g["left_dof"], g["right_dof"]
        if not (isinstance(left, str) and left and isinstance(right, str) and right) \
                or left == right:
            raise wire.ExitError(wire.EXIT_SETUP, "world: the wheel joint names of %r are not two "
                                 "names: %r, %r" % (h.robot, left, right))
        cal = WHEEL_CALIBRATION.get(h.robot)
        if cal is not None:
            if not isinstance(cal, dict) or set(cal) != {"wheel_radius_m", "wheel_base_m"}:
                raise ValueError("WHEEL_CALIBRATION[%r] must be {'wheel_radius_m', "
                                 "'wheel_base_m'}, got %r" % (h.robot, cal))
            r = _positive(cal["wheel_radius_m"], "WHEEL_CALIBRATION wheel_radius_m")
            b = _positive(cal["wheel_base_m"], "WHEEL_CALIBRATION wheel_base_m")
            source = "calibrated"
        else:
            try:
                r = _positive(g["wheel_radius_m"], "wheel_radius_m")
                b = _positive(g["wheel_base_m"], "wheel_base_m")
            except ValueError as e:
                raise wire.ExitError(wire.EXIT_SETUP, "world: the asset's wheel geometry of %r is "
                                     "not usable: %s" % (h.robot, e)) from e
            source = "asset"
        return (left, right), {"wheel_radius_m": r, "wheel_base_m": b, "source": source}

    def _setup_physx(self, h, dofs) -> None:
        """The articulation, the controller and the start state; every failure is a setup
        failure (wire.ExitError(wire.EXIT_SETUP), the cause chained)."""
        try:
            import numpy as np
            from isaacsim.core.simulation_manager import SimulationManager
            from isaacsim.robot.experimental.wheeled_robots.controllers import \
                DifferentialController
            from isaacsim.robot.experimental.wheeled_robots.robots import WheeledRobot
            import isaacsim.core.experimental.utils.backend as backend_utils
        except ImportError as e:
            raise wire.ExitError(wire.EXIT_SETUP, "world: an Isaac Sim 6.2 module of the physx "
                                 "plant cannot be imported: %s" % e) from e
        self._np = np
        self._sm = SimulationManager
        self._backend = backend_utils
        left, right = dofs
        r, b = self._wheel_cal["wheel_radius_m"], self._wheel_cal["wheel_base_m"]
        try:
            # G1 check: the DifferentialBase carries one ArticulationRootAPI (on its root prim or
            # a link below it), and a WheeledRobot built on that path while the timeline plays
            # gets its physics views at once (dof_names, get_world_poses and the rest work under
            # the tensor backend right away).
            self._articulation_path = articulation_root(h)
            self._robot = WheeledRobot(self._articulation_path, wheel_dof_names=[left, right])
            # G1 check: the articulation's DOF names are the joint prim names that
            # scene_isaac.collect_joints reads (wheel_geometry's left_dof and right_dof).
            names = [str(n) for n in self._tensor("reading the DOF names",
                                                  lambda: self._robot.dof_names)]
            missing = [n for n in (left, right) if n not in names]
            if missing:
                raise wire.ExitError(wire.EXIT_SETUP, "world: the wheel joints %s are not DOFs of "
                                     "the articulation at %s (its DOFs: %s)"
                                     % (", ".join(missing), self._articulation_path,
                                        ", ".join(names)))
            self._controller = DifferentialController(
                wheel_radius=r, wheel_base=b, max_linear_speed=wire.WHEEL_MAX_LINEAR,
                max_angular_speed=wire.WHEEL_MAX_ANGULAR)
            pos, quat, _lin, _ang = self._read_link()
            self._start_dofs = np.array(self._host(self._tensor(
                "reading the DOF positions", self._robot.get_dof_positions)), dtype=float)
            if not np.all(np.isfinite(self._start_dofs)):
                raise RuntimeError("world: the DOF positions at the start are not finite: %r"
                                   % (self._start_dofs.tolist(),))
            self._set_root_offset(pos, quat)
            self._put_at_start()
        except wire.ExitError:
            raise
        except Exception as e:      # noqa: BLE001 - every failure here is a setup failure
            raise wire.ExitError(wire.EXIT_SETUP, "world: the physx robot %r at %s cannot be set "
                                 "up: %s: %s" % (h.robot, h.robot_path, type(e).__name__, e)) from e
        self._start_state()

    def _set_root_offset(self, pos: tuple, quat: tuple) -> None:
        """The start pose of the root link (as read at construction) and its pose in the robot
        prim's frame, the prim being where scene_isaac.build placed it: wire.ROBOT_START at
        h.robot_z, rotated by the start yaw only. _q_off: the link's orientation in the prim
        frame (any rotation); _d: the link's origin in the prim frame (x forward, y left, z
        up)."""
        if not all(math.isfinite(c) for c in pos + quat):
            raise RuntimeError("world: the root link's start pose is not finite: %r, %r"
                               % (pos, quat))
        q_link = _quat_unit(quat, "root link's start orientation")
        x0, y0, th0 = wire.ROBOT_START
        to_prim = _quat_conj(wire.yaw_to_quat_wxyz(th0))
        self._q_off = _quat_mul(to_prim, q_link)
        self._d = _quat_rotate(to_prim, (pos[0] - x0, pos[1] - y0, pos[2] - self._z0))
        self._start_pos = tuple(pos)
        self._start_quat = tuple(quat)
        dist = math.hypot(self._d[0], self._d[1])
        if dist > ROOT_OFFSET_MAX_M:
            raise wire.ExitError(wire.EXIT_SETUP, "world: the articulation's root link is %.3f m "
                                 "from the robot prim's origin (more than %g m): the robot is not "
                                 "where scene_isaac.build placed it" % (dist, ROOT_OFFSET_MAX_M))
        angle = _quat_angle(self._q_off)
        if max(dist, angle) > ROOT_OFFSET_NOTE:
            # G1 check: the DifferentialBase's root link sits at its prim's origin (no offset
            # note); otherwise view() still reports the prim's frame, and v is the root link's
            # velocity along the heading, exact when the link lies on the robot's centre line.
            _log("the articulation's root link is offset from the robot prim by x %.4f m, y "
                 "%.4f m, z %.4f m and rotated by %.4f rad against it (robot frame); view() "
                 "reports the prim's frame" % (self._d[0], self._d[1], self._d[2], angle))

    # ------------------------------------------------------------------ physx internals
    def _tensor(self, what: str, fn):
        """fn() with the tensor backend forced (raise_on_fallback: no silent fall back to USD,
        whose pose may be stale); any failure becomes a RuntimeError naming `what`."""
        try:
            # G1 check: use_backend("tensor", raise_on_fallback=True) is accepted around these
            # articulation calls while the timeline plays, and refuses them when it does not.
            with self._backend.use_backend(TENSOR_BACKEND, raise_on_fallback=True):
                return fn()
        except Exception as e:      # noqa: BLE001 - re-raised with context
            raise RuntimeError("world: %s failed: %s: %s (the physx robot is read and written "
                               "through its physics views, which exist while the timeline "
                               "plays)" % (what, type(e).__name__, e)) from e

    def _host(self, arr):
        """A numpy array of a getter's result (a warp array: .numpy(); else np.asarray)."""
        # G1 check: with device "cpu" the warp arrays of the getters live on the host, so
        # .numpy() is a view without a copy from the GPU.
        to_numpy = getattr(arr, "numpy", None)
        return self._np.asarray(to_numpy() if callable(to_numpy) else arr, dtype=float)

    def _vec(self, arr, n: int, what: str) -> tuple:
        a = self._host(arr).reshape(-1)
        if a.size != n:
            raise RuntimeError("world: the robot's %s has %d values, expected %d (one robot)"
                               % (what, a.size, n))
        return tuple(float(c) for c in a)

    def _read_link(self) -> tuple:
        """(position, orientation (w, x, y, z), linear velocity, angular velocity) of the root
        link, from the physics results."""
        robot = self._robot

        def read():
            # G1 check: get_world_poses() of the articulation is its root link's pose and
            # get_velocities() its root velocities (linear at the centre of mass), both from
            # the physics results after SimulationManager.step without update_fabric.
            pos, quat = robot.get_world_poses()
            lin, ang = robot.get_velocities()
            return pos, quat, lin, ang

        pos, quat, lin, ang = self._tensor("reading the robot's physics state", read)
        return (self._vec(pos, 3, "position"), self._vec(quat, 4, "orientation"),
                self._vec(lin, 3, "linear velocity"), self._vec(ang, 3, "angular velocity"))

    def _put_at_start(self) -> None:
        """Teleport the articulation to its start state, at rest, with zero wheel targets."""
        np = self._np
        robot = self._robot
        zeros = [[0.0, 0.0, 0.0]]

        def put():
            # G1 check: these teleports leave the articulation at rest at the start pose, and
            # the next SimulationManager.step starts from there (the first step's start check).
            robot.set_world_poses(positions=[list(self._start_pos)],
                                  orientations=[list(self._start_quat)])
            robot.set_velocities(linear_velocities=zeros, angular_velocities=zeros)
            robot.set_dof_positions(self._start_dofs)
            robot.set_dof_velocities(np.zeros_like(self._start_dofs))
            robot.apply_wheel_actions(np.zeros(2))

        self._tensor("putting the robot at the start", put)

    def _start_state(self) -> None:
        """Our side of a reset: shaping cleared, wheel targets zero, the view at the start, the
        motion stats cleared."""
        x0, y0, th0 = wire.ROBOT_START
        self._shaper = _Shaper()
        self._targets = (0.0, 0.0)
        self._odo = 0.0
        self._view = RobotView(float(x0), float(y0), float(th0), 0.0, 0.0, 0.0)
        self._phase = _EXPECT_DRIVE
        self._check_start = True
        self._max_tilt_deg = 0.0
        self._z_lo = self._z_hi = None

    def _after_step(self) -> None:
        """Read the robot back after a physics step into the cached view: the robot prim's
        pose from the root link's (the start offset undone), v and w from the root link's
        velocities. The prim's height must stay within ROOT_Z_TOL_M of h.robot_z; its tilt
        and height go into motion_stats()."""
        pos, quat, lin, ang = self._read_link()
        if not all(math.isfinite(c) for c in pos + quat + lin + ang):
            raise RuntimeError("world: the physx robot state is not finite (position %r, "
                               "orientation %r, velocities %r, %r): the simulation diverged"
                               % (pos, quat, lin, ang))
        q = _quat_mul(_quat_unit(quat, "root link's orientation"), _quat_conj(self._q_off))
        tilt = _tilt_deg(q)
        if tilt > TILT_MAX_DEG:
            raise RuntimeError("world: the robot is tilted by %.1f degrees (more than %g): it "
                               "tipped over, or the articulation's root link (at %s) turns "
                               "against the robot's body, as a wheel link would; its heading "
                               "cannot be read" % (tilt, TILT_MAX_DEG, self._articulation_path))
        th = wire.quat_wxyz_to_yaw(q)
        dx, dy, dz = _quat_rotate(q, self._d)
        x, y, z = pos[0] - dx, pos[1] - dy, pos[2] - dz
        rise = z - self._z0
        if abs(rise) > ROOT_Z_TOL_M:
            why = ("above its start height: it was lifted (a collider starts inside another)"
                   if rise > 0.0 else "below its start height: it fell (nothing holds it)")
            raise RuntimeError("world: the robot prim is %.3f m %s; z %.3f m, at most %g m from "
                               "%.3f m" % (abs(rise), why, z, ROOT_Z_TOL_M, self._z0))
        self._max_tilt_deg = max(self._max_tilt_deg, tilt)
        self._z_lo = z if self._z_lo is None else min(self._z_lo, z)
        self._z_hi = z if self._z_hi is None else max(self._z_hi, z)
        v = lin[0] * math.cos(th) + lin[1] * math.sin(th)
        w = ang[2]
        if self._check_start:
            x0, y0, th0 = wire.ROBOT_START
            if math.hypot(x - x0, y - y0) > START_TOL_M \
                    or abs(wire.wrap_angle(th - th0)) > START_TOL_RAD:
                raise RuntimeError("world: the first physics step after reset() found the robot "
                                   "at x %.4f, y %.4f, th %.4f, not at the start %r: the reset did "
                                   "not move the articulation" % (x, y, th, wire.ROBOT_START))
            self._check_start = False
        self._odo += abs(v) * self._dt
        self._view = RobotView(x, y, th, v, w, self._odo)

    def _open(self, call: str) -> None:
        if self._closed:
            raise RuntimeError("WorldIsaac.%s after close()" % call)

    # ------------------------------------------------------------------ the protocol
    def reset(self, seed: int) -> None:
        """Robot to wire.ROBOT_START at rest (physx: root pose and joint velocities reset, the
        wheel targets zeroed and the shaping state cleared; the DifferentialController keeps no
        state between calls), drive zero. seed: an int (the world draws no random numbers);
        ValueError otherwise. physx: the next physics_step checks that the robot is at the start
        (START_TOL_M, START_TOL_RAD), RuntimeError otherwise."""
        self._open("reset")
        _seed(seed)
        if self._legacy is not None:
            self._legacy.reset(seed)
            return
        self._put_at_start()
        self._start_state()

    def set_drive(self, vx: float, wz: float) -> None:
        """The plant command of the coming substep (m/s, rad/s), held for its two ticks.
        RuntimeError when the previous substep has not ended; ValueError for a non-finite command
        (nothing changes). physx: the shaped speed and wz go through the controller to the wheel
        targets."""
        self._open("set_drive")
        if self._legacy is not None:
            self._legacy.set_drive(vx, wz)
            return
        if self._phase != _EXPECT_DRIVE:
            raise RuntimeError("WorldIsaac.set_drive: the previous substep has not ended (%d of "
                               "its 2 physics_step calls ran); set_drive is called once per "
                               "substep, on its first tick" % (self._phase - 1,))
        vx = float(vx)
        wz = float(wz)
        if not (math.isfinite(vx) and math.isfinite(wz)):
            raise ValueError("WorldIsaac.set_drive: non-finite command (%r, %r)" % (vx, wz))
        v = self._shaper.step(vx, self._sub_dt) if self._shaping == "legacy" else vx
        wheels = self._controller.forward(self._np.asarray([v, wz], dtype=float))
        targets = self._vec(wheels, 2, "wheel targets")
        if not all(math.isfinite(c) for c in targets):
            raise RuntimeError("world: the controller gave non-finite wheel targets %r for "
                               "(%r, %r)" % (targets, v, wz))
        # G1 check: apply_wheel_actions takes the targets in the order of wheel_dof_names
        # ([left, right], as forward returns them), and positive targets on both wheels drive
        # the robot along its prim's +x (calibrate() shows both).
        self._tensor("applying the wheel targets", lambda: self._robot.apply_wheel_actions(wheels))
        self._targets = targets
        self._phase = _FIRST_TICK

    def physics_step(self, update_fabric: bool = False) -> None:
        """One 10 ms tick. physx: SimulationManager.step(update_fabric=update_fabric), then the
        robot read back (view()); legacy: World2D's tick (update_fabric ignored). RuntimeError
        without a set_drive for the substep."""
        self._open("physics_step")
        if self._legacy is not None:
            self._legacy.physics_step(update_fabric)
            return
        if self._phase == _EXPECT_DRIVE:
            raise RuntimeError("WorldIsaac.physics_step: no set_drive for this substep (world "
                               "protocol: set_drive on the substep's first tick, then two "
                               "physics_step calls)")
        # G1 check: the articulation advances with SimulationManager.step alone, without an app
        # update in between (--render-every 0, L1s).
        self._sm.step(update_fabric=bool(update_fabric))
        self._phase = _SECOND_TICK if self._phase == _FIRST_TICK else _EXPECT_DRIVE
        self._after_step()

    def view(self):
        """world2d.RobotView read back after the latest physics_step: physx: the robot prim's
        pose derived from the articulation root link's (yaw = wire.quat_wxyz_to_yaw of the
        prim's orientation), v = the root link's linear velocity along the heading, w = its
        angular velocity about z, odo integrated |v| * dt (the start, at rest, after reset);
        legacy: the amr_sim.Robot."""
        if self._legacy is not None:
            return self._legacy.view()
        return self._view

    def wheel_targets(self) -> tuple[float, float] | None:
        """physx: (left, right) velocity targets in rad/s in force (0, 0 after reset); legacy:
        None."""
        if self._legacy is not None:
            return None
        return self._targets

    def motion_stats(self) -> dict | None:
        """physx: over the physics steps since the last reset (or the construction), the robot
        prim's largest tilt (degrees, its z axis against world z) and the range of its height
        (z of its origin, m): {"max_tilt_deg", "z_min_m", "z_max_m", "z_span_m"}, rounded to
        FACTS_PLACES; the heights are None before the first step. Still answers after close().
        legacy: None."""
        if self._legacy is not None:
            return None
        lo, hi = self._z_lo, self._z_hi
        return {"max_tilt_deg": round(self._max_tilt_deg, FACTS_PLACES),
                "z_min_m": None if lo is None else round(lo, FACTS_PLACES),
                "z_max_m": None if hi is None else round(hi, FACTS_PLACES),
                "z_span_m": None if lo is None else round(hi - lo, FACTS_PLACES)}

    def physx_facts(self) -> dict:
        """What the articulation's physics views hold, each value read once through the tensor
        backend, in this order: dof_names, link_names, dof_drive_types, dof_stiffnesses and
        dof_dampings (get_dof_gains), dof_max_efforts, dof_max_velocities, link_masses,
        link_inertias (9 per link) and link_com_positions (get_link_coms' positions). Each read
        runs on its own: one that fails is recorded as "<key>_error" ("Type: message") in place
        of its value(s), and the others are still read; it never raises. JSON-safe: per DOF or
        per link of the one robot, numbers rounded to FACTS_PLACES, a non-finite number as its
        repr ('inf'). ValueError for legacy; RuntimeError after close()."""
        if self._legacy is not None:
            raise ValueError("physx_facts needs the physx model: the legacy model has no "
                             "articulation")
        self._open("physx_facts")
        robot = self._robot
        # G1 check: the tensor-backend getters of the articulation answer while the timeline
        # plays, with PhysX's view of the robot (masses, inertias, centres of mass, drive types,
        # gains and limits); their units are not stated (the gains per degree, as the DriveAPI
        # authors them, or per radian).
        reads = ((("dof_names",), lambda: (robot.dof_names,)),
                 (("link_names",), lambda: (robot.link_names,)),
                 (("dof_drive_types",), lambda: (robot.get_dof_drive_types(),)),
                 (("dof_stiffnesses", "dof_dampings"), lambda: tuple(robot.get_dof_gains())),
                 (("dof_max_efforts",), lambda: (robot.get_dof_max_efforts(),)),
                 (("dof_max_velocities",), lambda: (robot.get_dof_max_velocities(),)),
                 (("link_masses",), lambda: (robot.get_link_masses(),)),
                 (("link_inertias",), lambda: (robot.get_link_inertias(),)),
                 (("link_com_positions",), lambda: (robot.get_link_coms()[0],)))
        facts = {}
        for keys, read in reads:
            try:
                values = self._tensor("reading %s" % " and ".join(keys), read)
                if len(values) != len(keys):
                    raise RuntimeError("%d values for %d keys" % (len(values), len(keys)))
                got = {k: _one_robot(_plain(v)) for k, v in zip(keys, values)}
            except Exception as e:      # noqa: BLE001 - recorded: these facts never raise
                cause = e.__cause__ if e.__cause__ is not None else e
                for k in keys:
                    facts[k + "_error"] = "%s: %s" % (type(cause).__name__, cause)
            else:
                facts.update(got)
        return facts

    def contact(self, people) -> bool:
        """world2d.footprint_contact with the asset's footprint (describe()["footprint_half_m"])
        and wire.PERSON_RADIUS_M, for any person (objects with .x and .y)."""
        v = self.view()
        return any(footprint_contact(v, p.x, p.y, half_length=self._hl, half_width=self._hw)
                   for p in people)

    def draw(self, st: dict) -> None:
        """scene_isaac.update(h, st, robot=(model == "legacy")): mannequins, overlays, follow
        camera; the robot prim only in the kinematic model (physx moves it by physics)."""
        self._open("draw")
        scene_isaac.update(self._h, st, robot=self._model == "legacy")

    def render(self) -> None:
        """RenderingManager.render(): one app update without stepping physics."""
        self._open("render")
        # G1 check: RenderingManager.render() leaves the physics state and the articulation
        # where they are while the timeline plays (no physics step inside it).
        self._rm.render()

    def describe(self) -> dict:
        """The world-protocol description (world "isaac", plant_model, robot, robot_asset,
        robot_license_sha256, env, footprint_half_m, wheel_calibration): a new dict each call;
        wheel_calibration is {"wheel_radius_m", "wheel_base_m", "source"} for physx, None for
        legacy."""
        return {"world": "isaac", "plant_model": self._model, "robot": self._robot_name,
                "robot_asset": self._robot_asset, "robot_license_sha256": self._robot_lic,
                "env": self._env, "footprint_half_m": [self._hl, self._hw],
                "wheel_calibration": None if self._wheel_cal is None else dict(self._wheel_cal)}

    def close(self) -> None:
        """Release the articulation and controller wrappers (idempotent). Nothing is sent to Isaac:
        without a physics step the robot does not move. Afterwards reset, set_drive, physics_step,
        draw and render raise RuntimeError; view, wheel_targets, contact and describe still
        answer with the last values."""
        if self._closed:
            return
        self._closed = True
        if self._legacy is not None:
            self._legacy.close()
        self._robot = None
        self._controller = None
