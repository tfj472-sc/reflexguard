"""The world protocol, the 2D world (amr_sim's legacy robot, no Kit) and a render-stall mock
(build group L2).

Runs: the rg-isaac host (rg_isaac_run.py --world 2d in plain python3), the Isaac container, the
Mac. Mac-testable: yes. Imports: the standard library, `from . import wire`, amr_sim (Robot).
Never numpy or an Isaac module.

THE WORLD PROTOCOL (World2D, MockRenderWorld and world_isaac.WorldIsaac implement it; core.run_take
and core.GateCore use nothing else). The world owns the robot and the 3D scene; GateCore owns the
planner, the people, the RNG and every check (people are amr_sim.Person objects stepped by
GateCore, passed to draw() through the scene state).
  reset(seed)                 robot to wire.ROBOT_START at rest, drive zero, physics state
                              cleared; called before every take
  set_drive(vx, wz)           the plant command (m/s, rad/s) of the coming substep; called on the
                              substep's first tick only (k % 2 == 0), exactly once per substep
  physics_step(update_fabric=False)
                              advance one 10 ms tick. physx: one SimulationManager.step on every
                              tick. legacy model: nothing on the first physics_step after a
                              set_drive, and amr_sim.Robot.step(vx, wz, 0.02) on the second, the
                              tick that ends the substep (wire.substep_ends(k)), so the robot
                              reaches each substep's end exactly at that substep's end
                              (wire.py section 3)
  view() -> RobotView         the robot read back after the latest physics_step
  wheel_targets()             (left, right) wheel velocity targets in rad/s, or None
  contact(people) -> bool     footprint contact with any person (display only)
  draw(st)                    pose the scene from a scene state (a dict with wire.SCENE_KEYS)
                              before a render; the robot prim itself only in kinematic modes
  render()                    one app update without stepping physics (Kit:
                              RenderingManager.render()); 2D: nothing; the mock: a stall. The
                              runner calls it on every render tick of the schedule, with or
                              without a video, and as the pump while waiting
  describe() -> dict          for meta.json and the isaac block: {"world", "plant_model",
                              "robot", "robot_asset", "robot_license_sha256", "env",
                              "footprint_half_m": [l, w], "wheel_calibration": dict | None}
  close()                     release resources (idempotent)
Clocks: the world has none; time advances only through physics_step (TICK_S each).

Details of this implementation (World2D and MockRenderWorld):
  - The substep sequence is enforced: after reset() the next call that moves time must be
    set_drive(); then exactly two physics_step() calls, the second of which integrates the whole
    substep with amr_sim.Robot.step(vx, wz, wire.SUBSTEP_TICKS * dt) (0.02 s at the default dt,
    bit for bit amr_sim's DT / SUB); then set_drive() again. Anything else (a second set_drive
    inside a substep, a physics_step without set_drive) raises RuntimeError: a caller that breaks
    the protocol would otherwise move the robot on a grid other than amr_sim's, without a trace.
  - set_drive() refuses a non-finite command (ValueError): the plant rule never produces one.
  - view() returns Python floats; w is the yaw rate of the latest integration (0 after reset).
  - The 2D world has no randomness: reset(seed) only checks that seed is an int.
"""
from __future__ import annotations

import collections
import math
import time
from typing import Callable, Iterable

import amr_sim

from . import wire

# The robot as the planner and the checks see it: x, y (m), th (rad, [-pi, pi)), v (m/s),
# w (rad/s), odo (m driven). amr_sim's Planner.propose reads .x, .y, .th; the status line .v.
RobotView = collections.namedtuple("RobotView", "x y th v w odo")

# Substep phases of World2D (see "Details" in the module docstring).
_EXPECT_DRIVE = 0       # set_drive() comes next (after reset, or after a substep ended)
_FIRST_TICK = 1         # set_drive() ran: the substep's first physics_step comes next
_SECOND_TICK = 2        # the first tick ran: the next physics_step ends the substep


def _finite_nonneg(value, what: str) -> float:
    """value as a float; ValueError for a bool, a non-number, a non-finite or a negative value."""
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) \
            or value < 0:
        raise ValueError("%s must be a finite number >= 0, got %r" % (what, value))
    return float(value)


def _finite_positive(value, what: str) -> float:
    v = _finite_nonneg(value, what)
    if v <= 0.0:
        raise ValueError("%s must be > 0, got %r" % (what, value))
    return v


def footprint_contact(view: RobotView, px: float, py: float, *,
                      half_length: float = wire.FOOTPRINT_HALF_LENGTH_M,
                      half_width: float = wire.FOOTPRINT_HALF_WIDTH_M,
                      radius: float = wire.PERSON_RADIUS_M) -> bool:
    """True when the person centre (px, py) lies inside the robot's footprint rectangle (robot
    frame: |forward| <= half_length, |left| <= half_width) grown by `radius` on every side.
    Display only: never a check of the verdict.

    The grown footprint is the rectangle |forward| <= half_length + radius,
    |left| <= half_width + radius (square corners), in the frame of view.x, view.y, view.th.
    half_length, half_width, radius: finite numbers >= 0 (ValueError otherwise). A non-finite
    pose or person position gives False (no comparison with NaN holds)."""
    hl = _finite_nonneg(half_length, "half_length")
    hw = _finite_nonneg(half_width, "half_width")
    r = _finite_nonneg(radius, "radius")
    dx = px - view.x
    dy = py - view.y
    c = math.cos(view.th)
    s = math.sin(view.th)
    forward = dx * c + dy * s
    left = dy * c - dx * s
    return abs(forward) <= hl + r and abs(left) <= hw + r


class World2D:
    """The 2D world: amr_sim.Robot (legacy integration, 20 ms per substep, in the tick that ends
    the substep), no scene. motion: "legacy" (the only model; cli refuses others).

    dt: the physics tick (s, finite > 0; default wire.TICK_S); a substep integrates
    wire.SUBSTEP_TICKS * dt. ValueError for another motion or a bad dt."""

    def __init__(self, motion: str = "legacy", *, dt: float = wire.TICK_S) -> None:
        if motion != "legacy":
            raise ValueError("World2D: motion must be 'legacy' (amr_sim's legacy model, the only "
                             "one the runner supports), got %r" % (motion,))
        self._motion = motion
        self._dt = _finite_positive(dt, "dt")
        self._sub_dt = wire.SUBSTEP_TICKS * self._dt
        self._closed = False
        self._reset_state()

    def _reset_state(self) -> None:
        self._robot = amr_sim.Robot()
        self._cmd = (0.0, 0.0)
        self._w = 0.0
        self._phase = _EXPECT_DRIVE

    def reset(self, seed: int) -> None:
        """Robot to wire.ROBOT_START at rest (a new amr_sim.Robot), drive zero, the substep
        sequence restarted. seed: an int (the 2D world draws no random numbers); ValueError
        otherwise."""
        if isinstance(seed, bool) or not isinstance(seed, int):
            raise ValueError("seed must be an int, got %r" % (seed,))
        self._reset_state()

    def set_drive(self, vx: float, wz: float) -> None:
        """The plant command of the coming substep (m/s, rad/s), held for its two ticks.
        RuntimeError when the previous substep has not ended (its second physics_step is
        missing); ValueError for a non-finite command."""
        if self._phase != _EXPECT_DRIVE:
            raise RuntimeError("World2D.set_drive: the previous substep has not ended (%d of its 2 "
                               "physics_step calls ran); set_drive is called once per substep, "
                               "on its first tick" % (self._phase - 1,))
        vx = float(vx)
        wz = float(wz)
        if not (math.isfinite(vx) and math.isfinite(wz)):
            raise ValueError("World2D.set_drive: non-finite command (%r, %r)" % (vx, wz))
        self._cmd = (vx, wz)
        self._phase = _FIRST_TICK

    def physics_step(self, update_fabric: bool = False) -> None:
        """One 10 ms tick: nothing on the substep's first tick; on its second the legacy robot
        integrates the whole substep (amr_sim.Robot.step(vx, wz, 0.02)). update_fabric is
        ignored (no scene). RuntimeError without a set_drive for the substep."""
        if self._phase == _EXPECT_DRIVE:
            raise RuntimeError("World2D.physics_step: no set_drive for this substep (world "
                               "protocol: set_drive on the substep's first tick, then two "
                               "physics_step calls)")
        if self._phase == _FIRST_TICK:
            self._phase = _SECOND_TICK
            return
        vx, wz = self._cmd
        self._robot.step(vx, wz, self._sub_dt)
        self._w = wz
        self._phase = _EXPECT_DRIVE

    def view(self) -> RobotView:
        """w: the yaw rate of the latest integration (wz of the substep), 0 at rest."""
        r = self._robot
        return RobotView(float(r.x), float(r.y), float(r.th), float(r.v), float(self._w),
                         float(r.odo))

    def wheel_targets(self) -> tuple[float, float] | None:
        """None: the 2D robot has no wheels."""
        return None

    def contact(self, people: Iterable) -> bool:
        """footprint_contact with any person (objects with .x and .y)."""
        v = self.view()
        return any(footprint_contact(v, p.x, p.y) for p in people)

    def draw(self, st: dict) -> None:
        """Nothing (no scene)."""
        return None

    def render(self) -> None:
        """Nothing (no scene)."""
        return None

    def describe(self) -> dict:
        """{"world": "2d", "plant_model": "legacy", "robot": "primitive", "robot_asset": None,
        "robot_license_sha256": None, "env": "none", "footprint_half_m": [0.35, 0.25],
        "wheel_calibration": None}."""
        return {"world": "2d", "plant_model": "legacy", "robot": "primitive", "robot_asset": None,
                "robot_license_sha256": None, "env": "none",
                "footprint_half_m": [wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M],
                "wheel_calibration": None}

    def close(self) -> None:
        """Nothing to release (idempotent)."""
        self._closed = True


class MockRenderWorld(World2D):
    """World2D with an injected render stall: render() sleeps `stall_s` on every call (the
    runner calls it on every render tick; tests/test_render_stall.py uses 25 ms and 45 ms).
    sleep: the sleep function (time.sleep, or a FakeClock's). render_calls counts calls.

    stall_s: a finite number of s >= 0 (0: render() only counts); sleep: a callable. ValueError
    or TypeError otherwise."""

    def __init__(self, motion: str = "legacy", *, stall_s: float = 0.025,
                 sleep: Callable[[float], None] = time.sleep, dt: float = wire.TICK_S) -> None:
        if not callable(sleep):
            raise TypeError("sleep must be callable, got %r" % (sleep,))
        self._stall_s = _finite_nonneg(stall_s, "stall_s")
        self._sleep = sleep
        self._render_calls = 0
        super().__init__(motion, dt=dt)

    def render(self) -> None:
        """One render call: sleep(stall_s) (no call for a stall of 0), counted."""
        self._render_calls += 1
        if self._stall_s > 0.0:
            self._sleep(self._stall_s)

    @property
    def render_calls(self) -> int:
        return self._render_calls
