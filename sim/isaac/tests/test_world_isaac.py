"""world_isaac.WorldIsaac on a host without Isaac Sim (build group L3): the world protocol of both
plant models, the drive shaping, the physx read-back and reset, the height guard and motion
stats, the physx facts, the calibration drives, the rest and parity checks, and takes through
core.run_take, all against fakes of the Isaac Sim 6.2 names the module imports
(SimulationManager, RenderingManager, WheeledRobot, DifferentialController, use_backend).

The fake articulation is a unicycle on two wheels that follow their velocity targets at once
(v = r_true (wl + wr) / 2, w = r_true (wr - wl) / b_true, exact arcs per 10 ms step), with its
root link at a chosen offset and rotation from the robot prim (or turning with the left wheel),
a prim that can be tilted, raised or lowered, warp-like float32 getters (the physx facts' too,
which can be missing or fail), and every physics call refused outside the tensor backend.
Subclasses give the wheels a first-order lag, per-wheel gains or a bias, a turning centre off
the prim's origin, a robot that rocks and bobs, or one that creeps or turns at rest.
scene_isaac.update is replaced by a spy (it needs pxr).

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_world_isaac.py -v
"""
import contextlib
import io
import json
import math
import os
import random
import subprocess
import sys
import threading
import types
import unittest
from unittest import mock

import support  # noqa: E402

import amr_sim  # noqa: E402
from rgisaac import core, scene_isaac, scene_own, wire, world2d, world_isaac  # noqa: E402

try:
    import numpy as np
except ImportError:             # tests may use numpy; the module under test may not
    np = None

DOF_NAMES = ("left_wheel_joint", "right_wheel_joint", "caster_swivel_joint")
LINK_NAMES = ("chassis_link", "left_wheel_link", "right_wheel_link")
# What the fake's getters of the physx facts give for its one robot (per DOF of DOF_NAMES, per
# link of LINK_NAMES), in the order physx_facts() records them; FACTS: what it records from
# them (float32 values rounded to 6 places, inf as "inf").
FACT_VALUES = {"dof_drive_types": ["force", "force", None],
               "dof_stiffnesses": [0.0, 0.0, 0.0],
               "dof_dampings": [100.0, 100.0, 1.745329],
               "dof_max_efforts": [5.0, 5.0, 0.0],
               "dof_max_velocities": [1e6, 1e6, math.inf],
               "link_masses": [20.0, 1.0, 1.0],
               "link_inertias": [[0.4973, 0, 0, 0, 0.8973, 0, 0, 0, 1.2333],
                                 [0.00154, 0, 0, 0, 0.00281, 0, 0, 0, 0.00154],
                                 [0.00154, 0, 0, 0, 0.00281, 0, 0, 0, 0.00154]],
               "link_com_positions": [[0.0, 0.0, 0.15], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]}
FACTS = {"dof_names": list(DOF_NAMES), "link_names": list(LINK_NAMES), **FACT_VALUES,
         "dof_max_velocities": [1e6, 1e6, "inf"]}
FACT_GETTERS = ("link_names", "get_dof_drive_types", "get_dof_gains", "get_dof_max_efforts",
                "get_dof_max_velocities", "get_link_masses", "get_link_inertias", "get_link_coms")
R_MODEL, B_MODEL = 0.1, 0.4
PRIM_Z = 0.07                   # the robot prim's z, as scene_isaac.build sets it (h.robot_z)
LIC = "ab" * 32
FAKE_MODULES = ("pxr", "isaacsim", "isaacsim.core", "isaacsim.core.simulation_manager",
                "isaacsim.core.rendering_manager", "isaacsim.core.experimental",
                "isaacsim.core.experimental.utils", "isaacsim.core.experimental.utils.backend",
                "isaacsim.robot", "isaacsim.robot.experimental",
                "isaacsim.robot.experimental.wheeled_robots",
                "isaacsim.robot.experimental.wheeled_robots.robots",
                "isaacsim.robot.experimental.wheeled_robots.controllers")
PHYSX_ONLY = ("isaacsim.core.simulation_manager", "isaacsim.core.experimental",
              "isaacsim.core.experimental.utils", "isaacsim.core.experimental.utils.backend",
              "isaacsim.robot", "isaacsim.robot.experimental",
              "isaacsim.robot.experimental.wheeled_robots",
              "isaacsim.robot.experimental.wheeled_robots.robots",
              "isaacsim.robot.experimental.wheeled_robots.controllers")
_MISSING = object()


# =============================================================================== rotations
# The test's own quaternion arithmetic (w, x, y, z), independent of world_isaac's.
IDENTITY = (1.0, 0.0, 0.0, 0.0)


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def qconj(q):
    return (q[0], -q[1], -q[2], -q[3])


def qrot(q, v):
    """v rotated by q, as q (0, v) q*."""
    return qmul(qmul(q, (0.0,) + tuple(v)), qconj(q))[1:]


def about(axis, angle):
    """The rotation by `angle` rad about the unit vector `axis`."""
    s = math.sin(angle / 2.0)
    return (math.cos(angle / 2.0), axis[0] * s, axis[1] * s, axis[2] * s)


def yaw_of(q):
    """The heading of the frame's x axis projected on the floor."""
    x_axis = qrot(q, (1.0, 0.0, 0.0))
    return math.atan2(x_axis[1], x_axis[0])


# =============================================================================== fakes
ARTICULATION_ROOT_API = object()        # fake pxr.UsdPhysics.ArticulationRootAPI


class FakePrim:
    def __init__(self, path, apis=(), children=(), valid=True):
        self.path, self.apis, self.children, self.valid = path, set(apis), list(children), valid

    def __bool__(self):
        return self.valid

    def IsValid(self):
        return self.valid

    def GetPath(self):
        return self.path

    def HasAPI(self, api):
        return api in self.apis


class FakeStage:
    """The robot prim with a base link and two wheel links; `root` names the prims that carry
    the ArticulationRootAPI ("asset": the robot prim, "link": the base link, or a list)."""

    def __init__(self, root="asset"):
        base = wire.ROBOT_PRIM + "/base_link"
        named = {"asset": [wire.ROBOT_PRIM], "link": [base]}
        roots = root if isinstance(root, list) else named[root]
        kids = [FakePrim(base, [ARTICULATION_ROOT_API] if base in roots else [],
                         [FakePrim(base + "/left_wheel"), FakePrim(base + "/right_wheel")])]
        self.robot = FakePrim(wire.ROBOT_PRIM,
                              [ARTICULATION_ROOT_API] if wire.ROBOT_PRIM in roots else [], kids)

    def GetPrimAtPath(self, path):
        return self.robot if path == wire.ROBOT_PRIM else FakePrim(path, valid=False)


def _prim_range(root, predicate=None):
    yield root
    for c in root.children:
        yield from _prim_range(c)


def fake_pxr():
    m = types.ModuleType("pxr")
    m.Usd = types.SimpleNamespace(PrimRange=_prim_range, TraverseInstanceProxies=lambda p: p,
                                  PrimDefaultPredicate=object())
    m.UsdPhysics = types.SimpleNamespace(ArticulationRootAPI=ARTICULATION_ROOT_API)
    return m


class FakeArray:
    """A warp array stand-in: .numpy() gives the host array (float32, as warp's vec3f)."""

    def __init__(self, values):
        self._a = np.array(values, dtype=np.float32)

    def numpy(self):
        return self._a


class FakeIsaac:
    """The Isaac Sim 6.2 names WorldIsaac imports, over one fake wheeled articulation.

    r_true, b_true: the geometry the fake robot really has; offset (dx, dy, dz, dth): its root
    link's origin in the robot prim's frame and its yaw against it; link_rot: the root link's
    full orientation in the prim frame (default: the yaw dth); physx False: only
    RenderingManager exists. Switches: playing (False: the tensor backend falls back, and
    physics calls fail), swap (the joint named left is the right wheel), ignore_teleport,
    teleport_error ((dx, dy, dth) added to the prim after every teleport), nan (the getters give
    NaN), quat_scale (the orientation getter's norm), fail_create, wheel_root (the root link
    also turns with the left wheel's joint angle, about its y axis), prim_tilt (the prim's
    orientation after its yaw: a tipped-over robot), z (the prim's height: a robot that fell or
    was lifted), getters (False: the articulation has none of the getters physx_facts reads
    beyond dof_names) and failing (the names of those getters that raise)."""

    def __init__(self, *, r_true=R_MODEL, b_true=B_MODEL, offset=(0.0, 0.0, 0.05, 0.0),
                 link_rot=None, physx=True):
        self.r_true, self.b_true, self.offset, self.physx = r_true, b_true, offset, physx
        self.link_rot = tuple(link_rot) if link_rot is not None else \
            wire.yaw_to_quat_wxyz(offset[3])
        self.playing = True
        x0, y0, th0 = wire.ROBOT_START
        self.prim = [x0, y0, th0]           # the robot prim's frame: x, y, th
        self.prim_tilt = IDENTITY
        self.z = PRIM_Z                     # the prim's z (h.robot_z)
        self.v = self.w = 0.0
        self.dofs = [0.0, 0.0, 0.25]
        self.dof_vel = [0.0, 0.0, 0.0]
        self.targets = {}                   # DOF name -> velocity target (rad/s)
        self.swap = False
        self.ignore_teleport = False
        self.teleport_error = None
        self.nan = False
        self.quat_scale = 1.0
        self.fail_create = False
        self.nan_controller = False         # DifferentialController.forward gives NaN
        self.getters = True                 # the getters of the physx facts exist
        self.failing = set()                # ... and these of them raise
        self.wheel_root = False
        self.articulation_path = wire.ROBOT_PRIM    # where the physics views can be made
        self.steps = []                     # update_fabric of every SimulationManager.step
        self.renders = 0
        self.tensor_calls = []
        self.backend_requests = []
        self.robots = []
        self.controllers = []
        self._local = threading.local()

    # ---------------------------------------------------------------- physics
    def prim_quat(self):
        return qmul(wire.yaw_to_quat_wxyz(self.prim[2]), self.prim_tilt)

    def link_quat_in_prim(self):
        if self.wheel_root:
            return qmul(self.link_rot, about((0.0, 1.0, 0.0), self.dofs[0]))
        return self.link_rot

    def link_pose(self):
        if self.nan:
            return [math.nan] * 3, [math.nan] * 4
        x, y, _th = self.prim
        q = self.prim_quat()
        d = qrot(q, self.offset[:3])
        quat = qmul(q, self.link_quat_in_prim())
        return [x + d[0], y + d[1], self.z + d[2]], [c * self.quat_scale for c in quat]

    def link_vel(self):
        d = qrot(self.prim_quat(), self.offset[:3])       # link origin - prim origin (world)
        th = self.prim[2]
        c, s = math.cos(th), math.sin(th)
        return ([self.v * c - self.w * d[1], self.v * s + self.w * d[0], 0.0], [0.0, 0.0, self.w])

    def set_link_pose(self, pos, quat):
        n = math.sqrt(sum(c * c for c in quat))
        q = qmul(tuple(c / n for c in quat), qconj(self.link_quat_in_prim()))   # the prim's
        th = yaw_of(q)
        self.prim_tilt = qmul(qconj(wire.yaw_to_quat_wxyz(th)), q)
        d = qrot(q, self.offset[:3])
        self.prim = [pos[0] - d[0], pos[1] - d[1], wire.wrap_angle(th)]
        self.z = pos[2] - d[2]
        if self.teleport_error is not None:
            ex, ey, eth = self.teleport_error
            self.prim = [self.prim[0] + ex, self.prim[1] + ey, wire.wrap_angle(self.prim[2] + eth)]

    def step(self):
        wl = self.targets.get("left_wheel_joint", 0.0)
        wr = self.targets.get("right_wheel_joint", 0.0)
        if self.swap:
            wl, wr = wr, wl
        self.v = self.r_true * (wl + wr) / 2.0
        self.w = self.r_true * (wr - wl) / self.b_true
        x, y, th = self.prim
        dt = wire.PHYSICS_DT
        if abs(self.w) < 1e-12:
            x += self.v * math.cos(th) * dt
            y += self.v * math.sin(th) * dt
        else:
            th1 = th + self.w * dt
            x += self.v / self.w * (math.sin(th1) - math.sin(th))
            y -= self.v / self.w * (math.cos(th1) - math.cos(th))
            th = th1
        self.prim = [x, y, wire.wrap_angle(th)]
        self.dofs[0] += wl * dt
        self.dofs[1] += wr * dt
        self.dof_vel = [wl, wr, 0.0]

    # ---------------------------------------------------------------- modules
    @contextlib.contextmanager
    def installed(self):
        fake = self

        class SimulationManager:
            @staticmethod
            def step(*, steps=1, callback=None, update_fabric=False):
                fake.steps.append(update_fabric)
                for _ in range(steps):
                    fake.step()

        class RenderingManager:
            @staticmethod
            def render():
                fake.renders += 1

        @contextlib.contextmanager
        def use_backend(backend, *, raise_on_unsupported=False, raise_on_fallback=False):
            fake.backend_requests.append((backend, raise_on_unsupported, raise_on_fallback))
            if backend == "tensor" and not fake.playing and raise_on_fallback:
                raise RuntimeError("fake: the tensor backend falls back: the simulation is not "
                                   "running")
            prev = getattr(fake._local, "backend", None)
            fake._local.backend = backend
            try:
                yield
            finally:
                fake._local.backend = prev

        class WheeledRobot:
            def __init__(self, paths, *, wheel_dof_names=None, wheel_dof_indices=None,
                         usd_path=None, positions=None, orientations=None):
                if fake.fail_create or paths != fake.articulation_path:
                    raise RuntimeError("fake: no articulation root at %s" % paths)
                if wheel_dof_names is None and wheel_dof_indices is None:
                    raise ValueError("fake: wheel DOFs needed")
                self.paths = paths
                self.wheel_dof_names = list(wheel_dof_names)
                self.created = {"usd_path": usd_path, "positions": positions,
                                "orientations": orientations}
                fake.robots.append(self)

            def _tensor(self, what):
                if getattr(fake._local, "backend", None) != "tensor":
                    raise AssertionError("fake: %s outside the tensor backend" % what)
                if not fake.playing:
                    raise AssertionError("fake: the physics tensor entity is not valid")
                fake.tensor_calls.append(what)

            @property
            def dof_names(self):
                self._tensor("dof_names")
                return list(DOF_NAMES)

            def _getter(self, what):
                if not fake.getters:
                    raise AttributeError("fake: the articulation has no %s" % what)
                self._tensor(what)
                if what in fake.failing:
                    raise RuntimeError("fake: %s failed" % what)

            @property
            def link_names(self):
                self._getter("link_names")
                return list(LINK_NAMES)

            def get_dof_drive_types(self, *, indices=None, dof_indices=None):
                self._getter("get_dof_drive_types")
                return [list(FACT_VALUES["dof_drive_types"])]           # list[list[str]]

            def get_dof_gains(self, *, indices=None, dof_indices=None):
                self._getter("get_dof_gains")
                return (FakeArray([FACT_VALUES["dof_stiffnesses"]]),
                        FakeArray([FACT_VALUES["dof_dampings"]]))

            def get_dof_max_efforts(self, *, indices=None, dof_indices=None):
                self._getter("get_dof_max_efforts")
                return FakeArray([FACT_VALUES["dof_max_efforts"]])

            def get_dof_max_velocities(self, *, indices=None, dof_indices=None):
                self._getter("get_dof_max_velocities")
                return FakeArray([FACT_VALUES["dof_max_velocities"]])

            def get_link_masses(self, *, indices=None, link_indices=None, inverse=False):
                self._getter("get_link_masses")
                return np.array([FACT_VALUES["link_masses"]], dtype=np.float32)    # numpy

            def get_link_inertias(self, *, indices=None, link_indices=None, inverse=False):
                self._getter("get_link_inertias")
                return FakeArray([FACT_VALUES["link_inertias"]])

            def get_link_coms(self, *, indices=None, link_indices=None):
                self._getter("get_link_coms")
                return (FakeArray([FACT_VALUES["link_com_positions"]]),
                        FakeArray([[IDENTITY] * len(LINK_NAMES)]))

            def get_world_poses(self, *, indices=None):
                self._tensor("get_world_poses")
                pos, quat = fake.link_pose()
                return FakeArray([pos]), FakeArray([quat])

            def get_velocities(self, *, indices=None):
                self._tensor("get_velocities")
                lin, ang = fake.link_vel()
                return FakeArray([lin]), FakeArray([ang])

            def set_world_poses(self, positions=None, orientations=None, *, indices=None):
                self._tensor("set_world_poses")
                if not fake.ignore_teleport:
                    fake.set_link_pose(np.asarray(positions, dtype=float).reshape(-1),
                                       np.asarray(orientations, dtype=float).reshape(-1))

            def set_velocities(self, linear_velocities=None, angular_velocities=None, *,
                               indices=None):
                self._tensor("set_velocities")
                assert not np.any(np.asarray(linear_velocities))
                assert not np.any(np.asarray(angular_velocities))
                if not fake.ignore_teleport:
                    fake.v = fake.w = 0.0

            def get_dof_positions(self, *, indices=None, dof_indices=None):
                self._tensor("get_dof_positions")
                return FakeArray([fake.dofs])

            def set_dof_positions(self, positions, *, indices=None, dof_indices=None):
                self._tensor("set_dof_positions")
                a = np.asarray(positions, dtype=float)
                assert a.shape == (1, len(DOF_NAMES)), a.shape
                fake.dofs = [float(c) for c in a.reshape(-1)]

            def set_dof_velocities(self, velocities, *, indices=None, dof_indices=None):
                self._tensor("set_dof_velocities")
                a = np.asarray(velocities, dtype=float)
                assert a.shape == (1, len(DOF_NAMES)), a.shape
                fake.dof_vel = [float(c) for c in a.reshape(-1)]

            def apply_wheel_actions(self, velocities):
                self._tensor("apply_wheel_actions")
                a = np.asarray(velocities, dtype=float)
                if a.shape != (2,):
                    raise ValueError("fake: one velocity per wheel")
                fake.targets = {n: float(a[i]) for i, n in enumerate(self.wheel_dof_names)}

        class DifferentialController:
            def __init__(self, *, wheel_radius, wheel_base, max_linear_speed=1e20,
                         max_angular_speed=1e20, max_wheel_speed=1e20):
                self.kw = {"wheel_radius": wheel_radius, "wheel_base": wheel_base,
                           "max_linear_speed": max_linear_speed,
                           "max_angular_speed": max_angular_speed}
                self.commands = []
                fake.controllers.append(self)

            def forward(self, command):
                if not isinstance(command, np.ndarray) or command.shape != (2,):
                    raise ValueError("fake: command must be an ndarray of shape (2,)")
                self.commands.append((float(command[0]), float(command[1])))
                lim_v, lim_w = self.kw["max_linear_speed"], self.kw["max_angular_speed"]
                v = min(max(float(command[0]), -lim_v), lim_v)
                w = min(max(float(command[1]), -lim_w), lim_w)
                r, b = self.kw["wheel_radius"], self.kw["wheel_base"]
                if fake.nan_controller:
                    return np.array([math.nan, 0.0])
                return np.array([((2 * v) - (w * b)) / (2 * r), ((2 * v) + (w * b)) / (2 * r)])

        attrs = {"isaacsim.core.simulation_manager": {"SimulationManager": SimulationManager},
                 "isaacsim.core.rendering_manager": {"RenderingManager": RenderingManager},
                 "isaacsim.core.experimental.utils.backend": {"use_backend": use_backend},
                 "isaacsim.robot.experimental.wheeled_robots.robots":
                     {"WheeledRobot": WheeledRobot},
                 "isaacsim.robot.experimental.wheeled_robots.controllers":
                     {"DifferentialController": DifferentialController}}
        saved = {n: sys.modules.get(n, _MISSING) for n in FAKE_MODULES}
        mods = {}
        for name in FAKE_MODULES:
            if not self.physx and name in PHYSX_ONLY:
                sys.modules[name] = None        # importing it raises ImportError
                continue
            if name == "pxr":
                sys.modules[name] = fake_pxr()
                continue
            m = types.ModuleType(name)
            for k, v in attrs.get(name, {}).items():
                setattr(m, k, v)
            mods[name] = m
            sys.modules[name] = m
        for name, m in mods.items():
            parent, _dot, child = name.rpartition(".")
            if parent in mods:
                setattr(mods[parent], child, m)
        try:
            yield self
        finally:
            for name, mod in saved.items():
                if mod is _MISSING:
                    sys.modules.pop(name, None)
                else:
                    sys.modules[name] = mod


class GainFake(FakeIsaac):
    """Wheels that reach gains x their targets (left, right): a slow, stuck or reversed wheel,
    or drives too weak for both."""

    def __init__(self, gains, **kw):
        super().__init__(**kw)
        self.gains = gains

    def step(self):
        saved = self.targets
        gl, gr = self.gains
        self.targets = {"left_wheel_joint": gl * saved.get("left_wheel_joint", 0.0),
                        "right_wheel_joint": gr * saved.get("right_wheel_joint", 0.0)}
        try:
            super().step()
        finally:
            self.targets = saved


class ScheduledGainFake(GainFake):
    """GainFake whose gains depend on the ticks since the last teleport: schedule(k) ->
    (left, right) (a wheel that sticks at the start, or slows down late)."""

    def __init__(self, schedule, **kw):
        super().__init__((1.0, 1.0), **kw)
        self.schedule = schedule
        self.k = 0

    def step(self):
        self.gains = self.schedule(self.k)
        self.k += 1
        super().step()

    def set_link_pose(self, pos, quat):
        super().set_link_pose(pos, quat)
        self.k = 0


class LagFake(FakeIsaac):
    """Wheels that follow their targets with a first-order lag of time constant tau (the
    spin-up of real joint drives)."""

    def __init__(self, tau, **kw):
        super().__init__(**kw)
        self.tau = tau
        self.wl = self.wr = 0.0

    def step(self):
        a = 1.0 - math.exp(-wire.PHYSICS_DT / self.tau)
        self.wl += (self.targets.get("left_wheel_joint", 0.0) - self.wl) * a
        self.wr += (self.targets.get("right_wheel_joint", 0.0) - self.wr) * a
        saved = self.targets
        self.targets = {"left_wheel_joint": self.wl, "right_wheel_joint": self.wr}
        try:
            super().step()
        finally:
            self.targets = saved

    def set_link_pose(self, pos, quat):
        super().set_link_pose(pos, quat)
        self.wl = self.wr = 0.0             # a teleport leaves the wheels at rest


class OffAxleFake(FakeIsaac):
    """A robot whose wheel axle's midpoint (its turning centre) is `ax` m behind the prim's
    origin; the root link sits at the origin."""

    def __init__(self, ax, **kw):
        super().__init__(**kw)
        self.ax = ax

    def step(self):
        x, y, th = self.prim
        self.prim = [x - self.ax * math.cos(th), y - self.ax * math.sin(th), th]   # the axle
        super().step()                      # the unicycle moves the axle's midpoint
        x, y, th = self.prim
        self.prim = [x + self.ax * math.cos(th), y + self.ax * math.sin(th), th]

    def link_vel(self):
        th = self.prim[2]
        c, s = math.cos(th), math.sin(th)
        return ([self.v * c - self.w * self.ax * s, self.v * s + self.w * self.ax * c, 0.0],
                [0.0, 0.0, self.w])


class RockFake(FakeIsaac):
    """A robot that rocks once it moves: after every physics step its prim is pitched by
    pitch_deg (a chassis tipping onto a caster), and after every other step it is bob_m above
    the height it was teleported to."""

    def __init__(self, pitch_deg=0.0, bob_m=0.0, **kw):
        super().__init__(**kw)
        self.pitch_deg, self.bob_m = pitch_deg, bob_m
        self.rest_z = self.z
        self.k = 0

    def set_link_pose(self, pos, quat):
        super().set_link_pose(pos, quat)
        self.rest_z = self.z

    def step(self):
        super().step()
        self.k += 1
        self.prim_tilt = about((0.0, 1.0, 0.0), math.radians(self.pitch_deg))
        self.z = self.rest_z + (self.bob_m if self.k % 2 else 0.0)


class CreepFake(FakeIsaac):
    """A robot that slides at rest (a slope, or wheels that do not hold): creep_m along x and
    turn_rad in yaw after every physics step, its velocities unchanged; with back_after, it
    slides back along x after that many steps since the last teleport."""

    def __init__(self, creep_m, turn_rad=0.0, back_after=None, **kw):
        super().__init__(**kw)
        self.creep_m, self.turn_rad, self.back_after = creep_m, turn_rad, back_after
        self.k = 0

    def set_link_pose(self, pos, quat):
        super().set_link_pose(pos, quat)
        self.k = 0

    def step(self):
        super().step()
        back = self.back_after is not None and self.k >= self.back_after
        self.k += 1
        self.prim[0] += -self.creep_m if back else self.creep_m
        self.prim[2] = wire.wrap_angle(self.prim[2] + self.turn_rad)


class BiasFake(FakeIsaac):
    """Wheels that turn `bias` rad/s faster than their targets: the robot never comes to rest."""

    def __init__(self, bias, **kw):
        super().__init__(**kw)
        self.bias = bias

    def step(self):
        saved = self.targets
        self.targets = {n: saved.get(n, 0.0) + self.bias
                        for n in ("left_wheel_joint", "right_wheel_joint")}
        try:
            super().step()
        finally:
            self.targets = saved


class UpdateSpy:
    """Stands in for scene_isaac.update (which needs pxr): records (st, robot)."""

    def __init__(self):
        self.calls = []

    def __call__(self, h, st, *, robot=True):
        self.calls.append((st, robot))


def handles(model="physx", robot="differential_base", **over):
    """SceneHandles as scene_isaac.build leaves them, without a stage."""
    h = scene_isaac.SceneHandles()
    h.stage = FakeStage()
    h.robot = robot
    h.env = "warehouse"
    h.robot_mode = world_isaac.ROBOT_MODE_OF_MODEL[model]
    h.footprint_half_m = [0.3, 0.2]
    h.robot_z = PRIM_Z
    h.asset_root = "/assets"
    h.assets = [{"role": "env", "path": wire.ENV_ASSETS["warehouse"], "license_sha256": None}]
    if wire.ROBOT_ASSETS[robot] is not None:
        h.assets.append({"role": "robot", "path": wire.ROBOT_ASSETS[robot], "license_sha256": LIC})
        h.wheel_geometry = {"wheel_radius_m": R_MODEL, "wheel_base_m": B_MODEL,
                            "left_dof": "left_wheel_joint", "right_dof": "right_wheel_joint"}
    for key, value in over.items():
        setattr(h, key, value)
    return h


@contextlib.contextmanager
def quiet_stderr():
    buf = io.StringIO()
    with mock.patch.object(sys, "stderr", buf):
        yield buf


def substeps(world, cmds, fabric=False):
    """set_drive then two physics_step calls per (vx, wz); returns the view after every tick."""
    views = []
    for vx, wz in cmds:
        world.set_drive(vx, wz)
        for _tick in range(wire.SUBSTEP_TICKS):
            world.physics_step(update_fabric=fabric)
            views.append(world.view())
    return views


def physx_world(fake, shaping="none", **h_over):
    with fake.installed():
        return world_isaac.WorldIsaac(handles("physx", **h_over), "physx", shaping)


# =============================================================================== tests
class ImportAndArgumentTests(unittest.TestCase):
    def test_imports_without_isaac_or_numpy_and_is_no_stub(self):
        code = ("import sys\nsys.path[:0] = [%r, %r, %r]\nimport rgisaac.world_isaac as m\n"
                "bad = sorted(x for x in sys.modules if x.split('.')[0] in %r)\n"
                "print(','.join(bad)); print(hasattr(m, '__stub__'))\n"
                % (support.ISAAC_DIR, support.SIM_DIR, support.BRIDGE_DIR,
                   support.ISAAC_MODULE_ROOTS + ("numpy",)))
        out = subprocess.run([support.PYTHON, "-c", code], cwd=support.ROOT,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                             universal_newlines=True, timeout=120)
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertEqual(out.stdout.split("\n")[:2], ["", "False"])
        self.assertIsNone(support.stub_group("rgisaac.world_isaac"))

    def test_bad_arguments_fail_before_any_isaac_import(self):
        before = support.isaac_modules_loaded()
        hp, hl = handles("physx"), handles("legacy")
        cases = [((hp, "kinematic"), ValueError), ((hp, ""), ValueError), ((hp, None), ValueError),
                 ((hp, "physx", "smooth"), ValueError), ((hl, "legacy", None), ValueError),
                 ((hl, "physx"), ValueError),               # kinematic handles for physx
                 ((hp, "legacy"), ValueError),              # physx handles for legacy
                 ((None, "legacy"), TypeError),
                 ((types.SimpleNamespace(**vars(hl)), "legacy"), TypeError)]
        for args, exc in cases:
            with self.assertRaises(exc, msg=repr(args[1:])):
                world_isaac.WorldIsaac(*args)
        for dt in (0, -0.01, math.nan, math.inf, True, "0.01"):
            with self.assertRaises(ValueError, msg=repr(dt)):
                world_isaac.WorldIsaac(hl, "legacy", dt=dt)
        with self.assertRaises(ValueError):
            world_isaac.WorldIsaac(hp, "physx", dt=0.02)    # physx steps the scene's 10 ms
        for fp in (None, [0.3], [math.nan, 0.2], [-0.1, 0.2], [0.3, True], (0.3, 0.2, 0.1)):
            with self.assertRaises(ValueError, msg=repr(fp)):
                world_isaac.WorldIsaac(handles("legacy", footprint_half_m=fp), "legacy")
        self.assertEqual(support.isaac_modules_loaded(), before)

    def test_physx_without_usable_wheels_is_a_setup_failure(self):
        bad = [None, {}, {"wheel_radius_m": 0.1, "wheel_base_m": 0.4, "left_dof": "a"},
               {"wheel_radius_m": 0.1, "wheel_base_m": 0.4, "left_dof": "a", "right_dof": "a"},
               {"wheel_radius_m": 0.0, "wheel_base_m": 0.4, "left_dof": "a", "right_dof": "b"},
               {"wheel_radius_m": 0.1, "wheel_base_m": math.nan, "left_dof": "a",
                "right_dof": "b"},
               {"wheel_radius_m": 0.1, "wheel_base_m": 0.4, "left_dof": "", "right_dof": "b"}]
        for g in bad:
            with self.assertRaises(wire.ExitError, msg=repr(g)) as cm:
                world_isaac.WorldIsaac(handles("physx", wheel_geometry=g), "physx")
            self.assertEqual(cm.exception.code, wire.EXIT_SETUP)

    def test_a_malformed_calibration_entry_is_refused(self):
        for entry in ({"wheel_radius_m": 0.1}, {"wheel_radius_m": 0.1, "wheel_base_m": -1.0},
                      {"wheel_radius_m": 0.1, "wheel_base_m": 0.4, "x": 1}, [0.1, 0.4]):
            with mock.patch.dict(world_isaac.WHEEL_CALIBRATION, {"differential_base": entry}):
                with self.assertRaises(ValueError, msg=repr(entry)):
                    world_isaac.WorldIsaac(handles("physx"), "physx")

    @unittest.skipIf(support.have_isaac(), "Isaac Sim is importable here")
    def test_without_isaac_the_constructor_is_a_setup_failure(self):
        for model in ("legacy", "physx"):
            with self.assertRaises(wire.ExitError) as cm:
                world_isaac.WorldIsaac(handles(model), model)
            self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
            self.assertIsInstance(cm.exception.__cause__, ImportError)


@support.needs_numpy
class PhysxSetupTests(unittest.TestCase):
    def test_the_robot_is_wrapped_where_build_put_it_and_left_at_rest(self):
        fake = FakeIsaac()
        w = physx_world(fake)
        (robot,) = fake.robots
        self.assertEqual(robot.paths, wire.ROBOT_PRIM)
        self.assertEqual(robot.wheel_dof_names, ["left_wheel_joint", "right_wheel_joint"])
        self.assertEqual(robot.created, {"usd_path": None, "positions": None, "orientations": None})
        (ctl,) = fake.controllers
        self.assertEqual(ctl.kw, {"wheel_radius": R_MODEL, "wheel_base": B_MODEL,
                                  "max_linear_speed": wire.WHEEL_MAX_LINEAR,
                                  "max_angular_speed": wire.WHEEL_MAX_ANGULAR})
        self.assertEqual(w.view(), world2d.RobotView(1.0, 1.0, 0.0, 0.0, 0.0, 0.0))
        self.assertEqual(w.wheel_targets(), (0.0, 0.0))
        self.assertEqual(fake.targets, {"left_wheel_joint": 0.0, "right_wheel_joint": 0.0})
        self.assertEqual((fake.prim, fake.v, fake.w), ([1.0, 1.0, 0.0], 0.0, 0.0))
        self.assertAlmostEqual(fake.z, 0.07, places=6)
        self.assertEqual(fake.steps, [])                    # nothing stepped at construction
        self.assertEqual(set(fake.backend_requests), {("tensor", False, True)})
        self.assertIn("dof_names", fake.tensor_calls)

    def test_describe(self):
        fake = FakeIsaac()
        w = physx_world(fake)
        d = w.describe()
        self.assertEqual(list(d), ["world", "plant_model", "robot", "robot_asset",
                                   "robot_license_sha256", "env", "footprint_half_m",
                                   "wheel_calibration"])
        self.assertEqual(d, {"world": "isaac", "plant_model": "physx",
                             "robot": "differential_base",
                             "robot_asset": wire.ROBOT_ASSETS["differential_base"],
                             "robot_license_sha256": LIC, "env": "warehouse",
                             "footprint_half_m": [0.3, 0.2],
                             "wheel_calibration": {"wheel_radius_m": R_MODEL,
                                                   "wheel_base_m": B_MODEL, "source": "asset"}})
        d["wheel_calibration"]["source"] = "x"
        d["footprint_half_m"][0] = 9.0
        self.assertEqual(w.describe()["wheel_calibration"]["source"], "asset")
        self.assertEqual(w.describe()["footprint_half_m"], [0.3, 0.2])
        json.dumps(w.describe(), allow_nan=False)

    def test_a_calibration_entry_replaces_the_asset_geometry(self):
        fake = FakeIsaac()
        cal = {"wheel_radius_m": 0.104, "wheel_base_m": 0.38}
        with mock.patch.dict(world_isaac.WHEEL_CALIBRATION, {"differential_base": cal}):
            w = physx_world(fake)
        self.assertEqual(fake.controllers[0].kw["wheel_radius"], 0.104)
        self.assertEqual(fake.controllers[0].kw["wheel_base"], 0.38)
        self.assertEqual(w.describe()["wheel_calibration"],
                         {"wheel_radius_m": 0.104, "wheel_base_m": 0.38, "source": "calibrated"})
        self.assertEqual(fake.robots[0].wheel_dof_names, ["left_wheel_joint", "right_wheel_joint"])

    def assertSetupFailure(self, fake, **h_over):
        with self.assertRaises(wire.ExitError) as cm:
            physx_world(fake, **h_over)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        return cm.exception

    def test_the_physics_views_are_made_for_the_articulation_root(self):
        base = wire.ROBOT_PRIM + "/base_link"
        fake = FakeIsaac()
        fake.articulation_path = base
        physx_world(fake, stage=FakeStage("link"))
        self.assertEqual(fake.robots[0].paths, base)
        for stage, count in ((FakeStage([]), "0 articulation roots"),
                             (FakeStage([wire.ROBOT_PRIM, base]), "2 articulation roots"),
                             (None, "no robot prim")):
            e = self.assertSetupFailure(FakeIsaac(), stage=stage)
            self.assertIn(count, str(e))

    def test_wheel_joints_that_are_not_dofs(self):
        g = {"wheel_radius_m": R_MODEL, "wheel_base_m": B_MODEL, "left_dof": "wheel_l",
             "right_dof": "right_wheel_joint"}
        e = self.assertSetupFailure(FakeIsaac(), wheel_geometry=g)
        self.assertIn("wheel_l", str(e))
        self.assertIn("caster_swivel_joint", str(e))      # the DOFs it does have

    def test_an_articulation_that_does_not_load(self):
        fake = FakeIsaac()
        fake.fail_create = True
        e = self.assertSetupFailure(fake)
        self.assertIsInstance(e.__cause__, RuntimeError)

    def test_built_while_the_timeline_does_not_play(self):
        fake = FakeIsaac()
        fake.playing = False
        e = self.assertSetupFailure(fake)
        self.assertIn("timeline", str(e))

    def test_a_non_finite_start_state(self):
        fake = FakeIsaac()
        fake.nan = True
        self.assertSetupFailure(fake)

    def test_a_root_link_far_from_the_prim(self):
        self.assertSetupFailure(FakeIsaac(offset=(0.6, 0.0, 0.0, 0.0)))

    def test_a_missing_physx_module(self):
        fake = FakeIsaac(physx=False)
        with fake.installed():
            with self.assertRaises(wire.ExitError) as cm:
                world_isaac.WorldIsaac(handles("physx"), "physx")
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIsInstance(cm.exception.__cause__, ImportError)

    def test_the_prims_z_is_checked_for_physx_only(self):
        before = support.isaac_modules_loaded()
        for z in (None, math.nan, math.inf, True, "0.07"):
            with self.assertRaises(ValueError, msg=repr(z)):
                world_isaac.WorldIsaac(handles("physx", robot_z=z), "physx")
        self.assertEqual(support.isaac_modules_loaded(), before)     # refused before imports
        with FakeIsaac(physx=False).installed():
            w = world_isaac.WorldIsaac(handles("legacy", robot_z=math.nan), "legacy")
        self.assertEqual(w.describe()["plant_model"], "legacy")

    def test_a_start_orientation_that_is_not_a_rotation(self):
        for scale in (1.5, 0.5, 0.0):
            fake = FakeIsaac()
            fake.quat_scale = scale
            e = self.assertSetupFailure(fake)
            self.assertIn("unit quaternion", str(e))


@support.needs_numpy
class PhysxProtocolTests(unittest.TestCase):
    def test_the_substep_sequence_is_enforced(self):
        fake = FakeIsaac()
        w = physx_world(fake)
        with self.assertRaises(RuntimeError):
            w.physics_step()                        # no set_drive yet
        w.set_drive(0.1, 0.0)
        with self.assertRaises(RuntimeError):
            w.set_drive(0.1, 0.0)                   # twice in one substep
        w.physics_step()
        with self.assertRaises(RuntimeError):
            w.set_drive(0.1, 0.0)                   # after one tick of two
        w.physics_step()
        with self.assertRaises(RuntimeError):
            w.physics_step()                        # a third tick
        self.assertEqual(len(fake.steps), 2)
        targets, commands = w.wheel_targets(), list(fake.controllers[0].commands)
        for vx, wz in ((math.nan, 0.0), (0.0, math.inf), (-math.inf, 0.0)):
            with self.assertRaises(ValueError):
                w.set_drive(vx, wz)
        self.assertEqual((w.wheel_targets(), fake.controllers[0].commands), (targets, commands))
        w.set_drive(0.0, 0.0)                       # a refused command changed nothing

    def test_every_tick_is_one_physics_step_with_the_fabric_flag(self):
        fake = FakeIsaac()
        w = physx_world(fake)
        w.set_drive(0.2, 0.0)
        w.physics_step(update_fabric=True)
        w.physics_step()
        w.set_drive(0.2, 0.0)
        w.physics_step(False)
        w.physics_step(update_fabric=1)
        self.assertEqual(fake.steps, [True, False, False, True])

    def test_the_view_is_read_back_after_every_tick(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="none")
        views = substeps(w, [(0.5, 0.0)] * 50)
        self.assertEqual(len(views), 100)
        for k, v in enumerate(views, 1):
            self.assertAlmostEqual(v.x, 1.0 + 0.5 * 0.01 * k, places=5)
            self.assertAlmostEqual(v.y, 1.0, places=6)
            self.assertAlmostEqual(v.v, 0.5, places=6)
            self.assertAlmostEqual(v.odo, 0.5 * 0.01 * k, places=6)
            self.assertEqual(v.w, 0.0)
            self.assertTrue(all(type(c) is float for c in v))
        views = substeps(w, [(0.0, 0.8)] * 10)
        self.assertAlmostEqual(views[-1].w, 0.8, places=5)
        self.assertAlmostEqual(views[-1].th, 0.8 * 0.2, places=5)
        self.assertAlmostEqual(views[-1].odo, 0.5, places=5)     # turning in place adds none

    def test_the_view_is_the_robot_prims_frame_whatever_the_root_link(self):
        for offset in ((0.12, 0.0, 0.05, 0.3), (0.0, 0.08, 0.0, -0.2), (-0.05, 0.02, 0.1, 0.0)):
            fake = FakeIsaac(offset=offset)
            with quiet_stderr() as err:
                w = physx_world(fake, shaping="none")
            self.assertIn("offset", err.getvalue())
            self.assertEqual(w.view(), world2d.RobotView(1.0, 1.0, 0.0, 0.0, 0.0, 0.0))
            for v in substeps(w, [(0.5, 0.4)] * 60):
                pass
            x, y, th = fake.prim
            self.assertAlmostEqual(v.x, x, places=5)
            self.assertAlmostEqual(v.y, y, places=5)
            self.assertAlmostEqual(v.th, th, places=5)
            if offset[1] == 0.0:                    # exact for a link on the centre line
                self.assertAlmostEqual(v.v, 0.5, places=5)
            w.reset(2)
            self.assertAlmostEqual(fake.prim[0], 1.0, places=6)
            self.assertAlmostEqual(fake.prim[1], 1.0, places=6)
            self.assertAlmostEqual(fake.prim[2], 0.0, places=6)
            self.assertAlmostEqual(fake.z, 0.07, places=6)      # never pushed into the floor

    def assertViewIsPrim(self, view, fake, places=5):
        x, y, th = fake.prim
        self.assertAlmostEqual(view.x, x, places=places)
        self.assertAlmostEqual(view.y, y, places=places)
        self.assertAlmostEqual(wire.wrap_angle(view.th - th), 0.0, places=places)

    def drive_checking(self, world, fake, cmds):
        """substeps(), the view compared with the fake prim's pose after every tick."""
        for vx, wz in cmds:
            world.set_drive(vx, wz)
            for _tick in range(wire.SUBSTEP_TICKS):
                world.physics_step()
                self.assertViewIsPrim(world.view(), fake)
        return world.view()

    def test_a_root_link_frame_rotated_out_of_the_floor_plane(self):
        # a link frame with x up (and a yaw), its origin forward, aside and above the prim's
        x_up = qmul(wire.yaw_to_quat_wxyz(0.4), about((0.0, 1.0, 0.0), -math.pi / 2))
        for link_rot in (x_up, about((1.0, 0.0, 0.0), math.pi / 2), about((0.0, 0.0, 1.0), 2.5)):
            fake = FakeIsaac(offset=(0.1, -0.03, 0.08, 0.0), link_rot=link_rot)
            with quiet_stderr() as err:
                w = physx_world(fake, shaping="none")
            self.assertIn("rotated by", err.getvalue())
            self.assertEqual(w.view(), world2d.RobotView(1.0, 1.0, 0.0, 0.0, 0.0, 0.0))
            v = self.drive_checking(w, fake, [(0.5, 0.0)] * 20 + [(0.4, 0.9)] * 80
                                    + [(0.0, -1.2)] * 30)
            self.assertAlmostEqual(v.w, -1.2, places=5)
            self.assertGreater(abs(fake.prim[2]), 0.3)      # it did turn
            w.reset(1)
            v = self.drive_checking(w, fake, [(0.3, 0.0)] * 5)
            self.assertAlmostEqual(v.v, 0.3, places=5)

    def test_a_tilted_prim_still_reads_its_own_frame(self):
        # rolled or pitched less than TILT_MAX_DEG: x, y of the prim's origin, not the link's
        for tilt in (about((1.0, 0.0, 0.0), math.radians(20.0)),
                     about((0.0, 1.0, 0.0), math.radians(-25.0))):
            fake = FakeIsaac(offset=(0.12, 0.05, 0.1, 0.3))
            with quiet_stderr():
                w = physx_world(fake, shaping="none")
            substeps(w, [(0.5, 0.3)] * 30)
            fake.prim_tilt = tilt
            self.drive_checking(w, fake, [(0.5, 0.3)] * 10)

    def test_a_tipped_over_robot_raises(self):
        for tilt_deg in (31.0, 40.0, 90.0, 180.0):
            for axis in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)):
                fake = FakeIsaac()
                w = physx_world(fake, shaping="none")
                substeps(w, [(0.5, 0.0)] * 5)
                fake.prim_tilt = about(axis, math.radians(tilt_deg))
                w.set_drive(0.5, 0.0)
                with self.assertRaises(RuntimeError, msg=(tilt_deg, axis)) as cm:
                    w.physics_step()
                self.assertIn("tilted", str(cm.exception))
        fake = FakeIsaac()
        w = physx_world(fake, shaping="none")
        fake.prim_tilt = about((1.0, 0.0, 0.0), math.radians(29.0))
        substeps(w, [(0.5, 0.0)] * 5)                   # within the bound: no error

    def test_a_wheel_as_the_root_link_raises_at_the_first_motion(self):
        # the root link is the left wheel: it rolls about its own y axis as the robot drives
        fake = FakeIsaac(offset=(0.0, B_MODEL / 2, 0.0, 0.0))
        fake.wheel_root = True
        with quiet_stderr() as err:
            w = physx_world(fake, shaping="none")
        self.assertIn("offset", err.getvalue())
        views = []
        with self.assertRaises(RuntimeError) as cm:
            for _ in range(50):
                views += substeps(w, [(0.5, 0.0)])
        self.assertIn("tilted", str(cm.exception))
        self.assertIn(wire.ROBOT_PRIM, str(cm.exception))
        self.assertLess(len(views), 12)                 # 30 degrees of wheel turn: 0.1 s
        for v in views:                                 # never a flipped heading before that
            self.assertAlmostEqual(v.th, 0.0, places=6)
            self.assertAlmostEqual(v.y, 1.0, places=6)

    def test_an_orientation_that_is_not_a_rotation_while_running(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="none")
        fake.quat_scale = 0.9
        w.set_drive(0.1, 0.0)
        with self.assertRaises(RuntimeError) as cm:
            w.physics_step()
        self.assertIn("unit quaternion", str(cm.exception))

    def test_odometry_counts_reverse_driving(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="none")
        views = substeps(w, [(-0.5, 0.0)] * 50)
        for k, v in enumerate(views, 1):
            self.assertAlmostEqual(v.v, -0.5, places=6)
            self.assertAlmostEqual(v.odo, 0.5 * 0.01 * k, places=6)
            self.assertAlmostEqual(v.x, 1.0 - 0.5 * 0.01 * k, places=5)
        views = substeps(w, [(0.5, 0.0)] * 10)          # forwards again: odo keeps growing
        self.assertAlmostEqual(views[-1].odo, 0.5 + 0.1, places=5)

    def test_w_is_the_yaw_rate_on_slow_turns(self):
        for rate in (0.2, -0.05, 0.01):
            fake = FakeIsaac()
            w = physx_world(fake, shaping="none")
            for v in substeps(w, [(0.0, rate)] * 20):
                self.assertAlmostEqual(v.w, rate, places=6)
            for v in substeps(w, [(0.3, rate)] * 5):
                self.assertAlmostEqual(v.w, rate, places=6)

    def test_the_start_check_after_reset_is_tight(self):
        caught = [(0.1, 0.0, 0.0), (0.0, 0.1, 0.0), (0.0, 0.0, 0.1), (0.0, 0.0, -0.06),
                  (0.04, 0.04, 0.0), (0.06, 0.0, 0.0)]
        passed = [(0.0, 0.0, 0.0), (0.03, 0.03, 0.0), (0.0, 0.0, 0.045), (0.0, -0.049, 0.0),
                  (0.0, 0.0, -0.04)]
        for err in caught + passed:
            fake = FakeIsaac()
            w = physx_world(fake, shaping="none")
            substeps(w, [(1.0, 0.3)] * 50)
            fake.teleport_error = err
            w.reset(1)
            w.set_drive(0.0, 0.0)
            if err in caught:
                with self.assertRaises(RuntimeError, msg=err) as cm:
                    w.physics_step()
                self.assertIn("start", str(cm.exception))
            else:
                w.physics_step()
                w.physics_step()
                w.set_drive(0.0, 0.0)
                w.physics_step()                    # checked once per reset only

    def test_legacy_shaping_is_amr_sims_own_speed_update(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="legacy")
        rnd = random.Random(11)
        cmds = []
        for _ in range(40):                         # holds, jumps, reversals and zeros
            cmd = (rnd.choice([0.0, 0.0, 1.0, 1.5, -0.4, rnd.uniform(-1.5, 1.5)]),
                   rnd.uniform(-1.5, 1.5))
            cmds += [cmd] * rnd.randint(1, 30)
        substeps(w, cmds)
        ref = amr_sim.Robot()
        want = []
        for vx, _wz in cmds:
            ref.step(vx, 0.0, wire.SUBSTEP_S)
            want.append(ref.v)
        got = fake.controllers[0].commands
        self.assertEqual([c[0] for c in got], want)          # bit for bit
        self.assertEqual([c[1] for c in got], [wz for _vx, wz in cmds])   # wz not shaped

    def test_a_zero_command_ramps_down_and_the_stop_matches_the_legacy_model(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="legacy")
        substeps(w, [(1.0, 0.0)] * 60)
        got = fake.controllers[0].commands
        self.assertEqual(got[-1][0], 1.0)
        start = w.view().x
        substeps(w, [(0.0, 0.0)] * 60)
        vs = [c[0] for c in fake.controllers[0].commands[60:]]
        self.assertAlmostEqual(vs[0], 1.0 - wire.DRIVE_SHAPING_DECEL * wire.SUBSTEP_S)
        self.assertEqual(vs[-1], 0.0)
        ref = amr_sim.Robot()
        ref.v = 1.0
        for _ in range(60):
            ref.step(0.0, 0.0, wire.SUBSTEP_S)
        # stopping distance: the legacy model integrates each substep at its end, the physx
        # robot over both ticks with the same speed: the same distance
        self.assertAlmostEqual(w.view().x - start, ref.x - 1.0, places=4)
        self.assertEqual(w.view().v, 0.0)

    def test_no_shaping_passes_the_command_as_it_is(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="none")
        cmds = [(1.5, 0.0), (0.0, 0.3), (-0.7, -1.2), (0.25, 0.0)]
        substeps(w, cmds)
        self.assertEqual(fake.controllers[0].commands, cmds)

    def test_non_finite_wheel_targets_are_refused_and_not_applied(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="none")
        substeps(w, [(0.5, 0.0)])
        targets, applied = w.wheel_targets(), dict(fake.targets)
        fake.nan_controller = True
        with self.assertRaises(RuntimeError) as cm:
            w.set_drive(0.5, 0.0)
        self.assertIn("non-finite wheel targets", str(cm.exception))
        self.assertEqual((w.wheel_targets(), fake.targets), (targets, applied))
        with self.assertRaises(RuntimeError):
            w.physics_step()                        # the substep did not start

    def test_the_wheel_targets_in_force_are_the_controllers_output(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="none")
        w.set_drive(0.5, 0.2)
        left, right = (0.5 - 0.2 * B_MODEL / 2) / R_MODEL, (0.5 + 0.2 * B_MODEL / 2) / R_MODEL
        self.assertAlmostEqual(w.wheel_targets()[0], left)
        self.assertAlmostEqual(w.wheel_targets()[1], right)
        self.assertEqual(fake.targets, {"left_wheel_joint": w.wheel_targets()[0],
                                        "right_wheel_joint": w.wheel_targets()[1]})
        self.assertTrue(all(type(c) is float for c in w.wheel_targets()))

    def test_reset_puts_the_articulation_back_at_rest(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="legacy")
        substeps(w, [(1.0, 0.5)] * 150)
        self.assertGreater(w.view().odo, 1.0)
        w.reset(5)
        self.assertEqual(w.view(), world2d.RobotView(1.0, 1.0, 0.0, 0.0, 0.0, 0.0))
        self.assertEqual(w.wheel_targets(), (0.0, 0.0))
        self.assertEqual((fake.v, fake.w), (0.0, 0.0))
        self.assertAlmostEqual(fake.prim[0], 1.0, places=6)
        self.assertAlmostEqual(fake.prim[1], 1.0, places=6)
        self.assertAlmostEqual(fake.prim[2], 0.0, places=6)
        self.assertEqual(fake.dofs, [0.0, 0.0, 0.25])
        self.assertEqual(fake.dof_vel, [0.0, 0.0, 0.0])
        self.assertEqual(fake.targets, {"left_wheel_joint": 0.0, "right_wheel_joint": 0.0})
        n = len(fake.controllers[0].commands)
        w.set_drive(1.0, 0.0)                       # the shaping starts from rest again
        self.assertAlmostEqual(fake.controllers[0].commands[n][0],
                               wire.DRIVE_SHAPING_ACCEL * wire.SUBSTEP_S)
        w.physics_step()
        w.physics_step()
        self.assertAlmostEqual(w.view().odo, 0.02 * 0.02, places=6)
        for seed in (True, 1.5, "1", None):
            with self.assertRaises(ValueError):
                w.reset(seed)

    def test_a_reset_that_does_not_move_the_robot_is_caught(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="none")
        substeps(w, [(1.0, 0.0)] * 50)
        fake.ignore_teleport = True
        w.reset(1)
        w.set_drive(0.0, 0.0)
        with self.assertRaises(RuntimeError) as cm:
            w.physics_step()
        self.assertIn("start", str(cm.exception))

    def test_a_diverged_simulation_raises(self):
        fake = FakeIsaac()
        w = physx_world(fake)
        w.set_drive(0.1, 0.0)
        fake.nan = True
        with self.assertRaises(RuntimeError) as cm:
            w.physics_step()
        self.assertIn("not finite", str(cm.exception))

    def test_a_timeline_that_stopped_raises_with_the_cause(self):
        fake = FakeIsaac()
        w = physx_world(fake)
        w.set_drive(0.1, 0.0)
        fake.playing = False
        with self.assertRaises(RuntimeError) as cm:
            w.physics_step()
        self.assertIn("timeline", str(cm.exception))
        self.assertIsNotNone(cm.exception.__cause__)
        with self.assertRaises(RuntimeError):
            w.reset(1)

    def test_render_draw_contact_and_close(self):
        fake = FakeIsaac()
        w = physx_world(fake)
        w.render()                                  # the pump, before any reset
        w.render()
        self.assertEqual((fake.renders, fake.steps), (2, []))
        spy = UpdateSpy()
        st = {"t": 0.01, "x": 1.0}
        with mock.patch.object(scene_isaac, "update", spy):
            w.draw(st)
        self.assertEqual(spy.calls, [(st, False)])  # physx: the robot prim is left to physics
        person = types.SimpleNamespace
        # the asset's footprint [0.3, 0.2] grown by 0.2 m: x 0.5 m ahead, y 0.4 m to the side
        self.assertTrue(w.contact([person(x=1.45, y=1.0)]))
        self.assertFalse(w.contact([person(x=1.52, y=1.0)]))   # inside the 2D default footprint
        self.assertTrue(w.contact([person(x=5.0, y=5.0), person(x=1.0, y=1.39)]))
        self.assertFalse(w.contact([person(x=1.0, y=1.41)]))
        self.assertFalse(w.contact([]))
        w.close()
        w.close()
        for call in (lambda: w.reset(1), lambda: w.set_drive(0.0, 0.0), w.physics_step,
                     lambda: w.draw(st), w.render):
            with self.assertRaises(RuntimeError):
                call()
        self.assertEqual(w.view(), world2d.RobotView(1.0, 1.0, 0.0, 0.0, 0.0, 0.0))
        self.assertEqual(w.wheel_targets(), (0.0, 0.0))
        self.assertEqual(w.describe()["plant_model"], "physx")
        self.assertTrue(w.contact([person(x=1.45, y=1.0)]))


@support.needs_numpy
class MotionStatsTests(unittest.TestCase):
    """The height guard and motion_stats(), on the fake with its root link at the prim's origin
    (offset 0) unless a test says otherwise."""

    NO_STEP = {"max_tilt_deg": 0.0, "z_min_m": None, "z_max_m": None, "z_span_m": None}

    def world(self, offset=(0.0, 0.0, 0.0, 0.0), cls=FakeIsaac, **kw):
        fake = cls(offset=offset, **kw)
        with quiet_stderr():
            return physx_world(fake, shaping="none"), fake

    def test_a_drive_gives_no_tilt_and_no_height_span(self):
        w, _fake = self.world()
        self.assertEqual(w.motion_stats(), self.NO_STEP)        # nothing stepped yet
        substeps(w, [(0.5, 0.3)] * 50 + [(-0.4, -1.0)] * 20)
        self.assertEqual(w.motion_stats(), {"max_tilt_deg": 0.0, "z_min_m": PRIM_Z,
                                            "z_max_m": PRIM_Z, "z_span_m": 0.0})
        json.dumps(w.motion_stats(), allow_nan=False)

    def test_the_height_is_the_prims_not_the_root_links(self):
        # the root link 0.1 m above the prim's origin, forward, aside and yawed
        w, fake = self.world(offset=(0.12, 0.05, 0.1, 0.3))
        substeps(w, [(0.5, 0.3)] * 30)
        fake.prim_tilt = about((1.0, 0.0, 0.0), math.radians(20.0))   # the link rises 11 mm
        substeps(w, [(0.5, 0.3)] * 5)
        stats = w.motion_stats()
        self.assertAlmostEqual(stats["z_min_m"], PRIM_Z, places=5)
        self.assertAlmostEqual(stats["z_max_m"], PRIM_Z, places=5)
        self.assertAlmostEqual(stats["max_tilt_deg"], 20.0, places=3)

    def test_the_largest_tilt_since_the_reset(self):
        w, fake = self.world()
        fake.prim_tilt = about((1.0, 0.0, 0.0), math.radians(1.0))
        substeps(w, [(0.5, 0.0)] * 10)
        self.assertAlmostEqual(w.motion_stats()["max_tilt_deg"], 1.0, places=3)
        fake.prim_tilt = about((0.0, 1.0, 0.0), math.radians(-0.5))
        substeps(w, [(0.5, 0.0)] * 10)
        self.assertAlmostEqual(w.motion_stats()["max_tilt_deg"], 1.0, places=3)   # the largest

    def test_a_lifted_robot_raises(self):
        for drive_first in (False, True):           # at the first step after a reset, or later
            w, fake = self.world()
            if drive_first:
                substeps(w, [(0.5, 0.2)] * 20)
            fake.z += 0.375                         # a collider started inside another
            w.set_drive(0.5, 0.0)
            with self.assertRaises(RuntimeError, msg=drive_first) as cm:
                w.physics_step()
            self.assertIn("lifted", str(cm.exception))
            self.assertIn("0.375 m above its start height", str(cm.exception))

    def test_a_fallen_robot_raises(self):
        w, fake = self.world()
        substeps(w, [(0.5, 0.0)] * 5)
        fake.z -= 0.2                               # nothing holds it
        w.set_drive(0.5, 0.0)
        with self.assertRaises(RuntimeError) as cm:
            w.physics_step()
        self.assertIn("fell", str(cm.exception))
        self.assertIn("0.200 m below its start height", str(cm.exception))

    def test_a_small_height_change_passes_and_is_spanned(self):
        w, fake = self.world()
        fake.z = PRIM_Z + 0.05
        substeps(w, [(0.5, 0.0)] * 3)
        fake.z = PRIM_Z - 0.05
        substeps(w, [(0.5, 0.0)] * 3)
        stats = w.motion_stats()
        self.assertAlmostEqual(stats["z_min_m"], PRIM_Z - 0.05, places=6)
        self.assertAlmostEqual(stats["z_max_m"], PRIM_Z + 0.05, places=6)
        self.assertAlmostEqual(stats["z_span_m"], 0.1, places=6)
        self.assertEqual(stats["max_tilt_deg"], 0.0)

    def test_the_height_bound_is_0_1_m(self):
        """ROOT_Z_TOL_M (CONTRACT item 31): 0.09 m either way passes, 0.11 m raises."""
        for dz, word in ((0.09, None), (-0.09, None), (0.11, "lifted"), (-0.11, "fell")):
            w, fake = self.world()
            substeps(w, [(0.5, 0.0)] * 2)
            fake.z = PRIM_Z + dz
            w.set_drive(0.5, 0.0)
            if word is None:
                w.physics_step()
                self.assertAlmostEqual(w.motion_stats()["z_span_m"], abs(dz), places=6)
                continue
            with self.assertRaises(RuntimeError, msg=dz) as cm:
                w.physics_step()
            self.assertIn(word, str(cm.exception))

    def test_reset_clears_the_stats(self):
        w, fake = self.world()
        fake.prim_tilt = about((1.0, 0.0, 0.0), math.radians(5.0))
        fake.z = PRIM_Z + 0.05
        substeps(w, [(0.5, 0.0)] * 5)
        self.assertGreater(w.motion_stats()["max_tilt_deg"], 4.9)
        w.reset(1)                                  # the teleport also puts the prim back
        self.assertEqual(w.motion_stats(), self.NO_STEP)
        substeps(w, [(0.5, 0.0)] * 5)
        self.assertEqual(w.motion_stats(), {"max_tilt_deg": 0.0, "z_min_m": PRIM_Z,
                                            "z_max_m": PRIM_Z, "z_span_m": 0.0})
        w.close()
        self.assertEqual(w.motion_stats()["z_span_m"], 0.0)     # still answers after close()

    def test_the_legacy_model_has_no_stats(self):
        with FakeIsaac(physx=False).installed():
            w = world_isaac.WorldIsaac(handles("legacy"), "legacy", "legacy")
        self.assertIsNone(w.motion_stats())


@support.needs_numpy
class PhysxFactsTests(unittest.TestCase):
    def test_the_facts_are_read_under_the_tensor_backend_and_json_safe(self):
        fake = FakeIsaac()
        w = physx_world(fake)
        fake.tensor_calls.clear()
        fake.backend_requests.clear()
        facts = w.physx_facts()
        self.assertEqual(facts, FACTS)
        self.assertEqual(list(facts), list(FACTS))              # the documented order
        self.assertEqual(json.loads(json.dumps(facts, allow_nan=False)), facts)
        self.assertEqual(fake.tensor_calls, ["dof_names"] + list(FACT_GETTERS))
        self.assertEqual(set(fake.backend_requests), {("tensor", False, True)})
        self.assertEqual(len(fake.backend_requests), 9)         # each read on its own
        self.assertEqual(fake.steps, [])                        # nothing stepped or moved
        self.assertEqual(w.view(), world2d.RobotView(1.0, 1.0, 0.0, 0.0, 0.0, 0.0))

    def test_missing_getters_are_recorded_not_raised(self):
        fake = FakeIsaac()
        w = physx_world(fake)
        fake.getters = False
        facts = w.physx_facts()
        keys = list(FACTS)
        self.assertEqual(list(facts), keys[:1] + [k + "_error" for k in keys[1:]])
        self.assertEqual(facts["dof_names"], list(DOF_NAMES))
        self.assertEqual(facts["link_masses_error"],
                         "AttributeError: fake: the articulation has no get_link_masses")
        self.assertEqual(facts["dof_stiffnesses_error"], facts["dof_dampings_error"])
        json.dumps(facts, allow_nan=False)

    def test_one_failing_read_leaves_the_others(self):
        fake = FakeIsaac()
        w = physx_world(fake)
        fake.failing = {"get_dof_gains"}
        facts = w.physx_facts()
        want = dict(FACTS)
        del want["dof_stiffnesses"], want["dof_dampings"]
        self.assertEqual({k: v for k, v in facts.items() if not k.endswith("_error")}, want)
        self.assertEqual({k for k in facts if k.endswith("_error")},
                         {"dof_stiffnesses_error", "dof_dampings_error"})
        self.assertEqual(facts["dof_dampings_error"], "RuntimeError: fake: get_dof_gains failed")

    def test_a_stopped_timeline_is_recorded_for_every_key(self):
        fake = FakeIsaac()
        w = physx_world(fake)
        fake.playing = False                        # the tensor backend falls back: refused
        facts = w.physx_facts()
        self.assertEqual(list(facts), [k + "_error" for k in FACTS])
        self.assertTrue(all("falls back" in v for v in facts.values()), facts)

    def test_legacy_raises_and_a_closed_world_refuses(self):
        with FakeIsaac(physx=False).installed():
            legacy = world_isaac.WorldIsaac(handles("legacy"), "legacy", "legacy")
        with self.assertRaises(ValueError):
            legacy.physx_facts()
        w = physx_world(FakeIsaac())
        w.close()
        with self.assertRaises(RuntimeError):
            w.physx_facts()


class LegacyTests(unittest.TestCase):
    def world(self, fake=None, shaping="legacy", **h_over):
        with (fake or FakeIsaac(physx=False)).installed():
            return world_isaac.WorldIsaac(handles("legacy", **h_over), "legacy", shaping)

    def test_the_legacy_model_is_world2d_tick_by_tick(self):
        rnd = random.Random(7)
        cmds = [(rnd.uniform(-0.5, 1.5), rnd.uniform(-1.5, 1.5)) for _ in range(300)]
        cmds += [(0.0, 0.0)] * 40
        fake = FakeIsaac(physx=False)
        w = self.world(fake)
        ref = world2d.World2D()
        w.reset(3)
        ref.reset(3)
        self.assertEqual(w.view(), ref.view())
        for i, (vx, wz) in enumerate(cmds):
            w.set_drive(vx, wz)
            ref.set_drive(vx, wz)
            for tick in range(wire.SUBSTEP_TICKS):
                w.physics_step(update_fabric=bool(i % 2))
                ref.physics_step()
                self.assertEqual(w.view(), ref.view())
        self.assertEqual(fake.steps, [])            # physics is never stepped

    def test_the_legacy_model_needs_no_physx_module_and_accepts_both_shapings(self):
        for shaping in ("legacy", "none"):
            w = self.world(shaping=shaping)
            self.assertIsNone(w.wheel_targets())
            d = w.describe()
            self.assertEqual((d["world"], d["plant_model"], d["wheel_calibration"]),
                             ("isaac", "legacy", None))
        w = self.world(robot="primitive")
        self.assertEqual(w.describe()["robot_asset"], None)
        self.assertEqual(w.describe()["robot_license_sha256"], None)

    def test_the_legacy_protocol_errors(self):
        w = self.world()
        with self.assertRaises(RuntimeError):
            w.physics_step()
        w.set_drive(0.1, 0.0)
        with self.assertRaises(RuntimeError):
            w.set_drive(0.1, 0.0)
        for seed in (True, 1.5, "1", None):
            with self.assertRaises(ValueError):
                w.reset(seed)
        for vx, wz in ((math.nan, 0.0), (0.0, math.inf)):
            w2 = self.world()
            with self.assertRaises(ValueError):
                w2.set_drive(vx, wz)

    def test_draw_poses_the_robot_and_render_is_one_app_update(self):
        fake = FakeIsaac(physx=False)
        w = self.world(fake)
        spy = UpdateSpy()
        st = {"t": 0.02}
        with mock.patch.object(scene_isaac, "update", spy):
            w.draw(st)
        self.assertEqual(spy.calls, [(st, True)])   # kinematic: the robot prim is posed
        w.render()
        self.assertEqual(fake.renders, 1)
        w.close()
        w.close()
        with self.assertRaises(RuntimeError):
            w.render()
        with self.assertRaises(RuntimeError):
            w.set_drive(0.0, 0.0)


class CalibrationTests(unittest.TestCase):
    def test_the_geometry_arithmetic(self):
        turned = 180.0 * 1.04 * (0.4 / 0.38)
        self.assertEqual(world_isaac.calibrated_geometry(0.1, 0.4, 2.0, 2.08, 180.0, turned),
                         {"wheel_radius_m": 0.104, "wheel_base_m": 0.38})
        self.assertEqual(world_isaac.calibrated_geometry(0.1, 0.4, 2.0, 2.0, 180.0, 180.0),
                         {"wheel_radius_m": 0.1, "wheel_base_m": 0.4})
        for bad in (0.0, -2.0, math.nan, math.inf, True, None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                world_isaac.calibrated_geometry(0.1, 0.4, 2.0, bad, 180.0, 180.0)
            with self.assertRaises(ValueError, msg=repr(bad)):
                world_isaac.calibrated_geometry(0.1, 0.4, 2.0, 2.0, 180.0, bad)

    @support.needs_numpy
    def test_a_robot_with_the_asset_geometry_passes(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="none")
        rep = world_isaac.calibrate(w)
        json.dumps(rep, allow_nan=False)
        self.assertTrue(rep["ok"], rep)
        self.assertEqual(rep["drive"]["duration_s"], 4.0)
        self.assertEqual(rep["drive"]["expected_m"], 2.0)
        self.assertAlmostEqual(rep["drive"]["forward_m"], 2.0, places=3)
        self.assertEqual(rep["turn"]["duration_s"], 6.28)          # 314 substeps
        self.assertEqual(rep["turn"]["expected_deg"], round(180.0 * 6.28 / (2 * math.pi), 3))
        self.assertAlmostEqual(rep["turn"]["error_deg"], 0.0, places=2)
        self.assertLess(rep["turn"]["drift_m"], 1e-3)
        self.assertEqual(rep["proposed"], {"wheel_radius_m": 0.1, "wheel_base_m": 0.4})
        self.assertEqual(rep["geometry"], {"wheel_radius_m": R_MODEL, "wheel_base_m": B_MODEL,
                                           "source": "asset"})
        self.assertEqual(w.view(), world2d.RobotView(1.0, 1.0, 0.0, 0.0, 0.0, 0.0))
        self.assertEqual(w.wheel_targets(), (0.0, 0.0))

    @support.needs_numpy
    def test_the_proposal_recovers_the_true_geometry(self):
        fake = FakeIsaac(r_true=0.104, b_true=0.38)
        w = physx_world(fake, shaping="none")
        rep = world_isaac.calibrate(w)
        self.assertTrue(rep["drive"]["ok"])                         # 4 % long: within 5 %
        self.assertAlmostEqual(rep["drive"]["error"], 0.04, places=3)
        self.assertFalse(rep["turn"]["ok"])                         # about 17 degrees too far
        self.assertFalse(rep["ok"])
        self.assertAlmostEqual(rep["proposed"]["wheel_radius_m"], 0.104, places=3)
        self.assertAlmostEqual(rep["proposed"]["wheel_base_m"], 0.38, places=3)
        self.assertIn("WHEEL_CALIBRATION", rep["note"])
        with mock.patch.dict(world_isaac.WHEEL_CALIBRATION,
                             {"differential_base": rep["proposed"]}):
            w2 = physx_world(fake, shaping="none")
            rep2 = world_isaac.calibrate(w2)
        self.assertTrue(rep2["ok"], rep2)
        self.assertEqual(rep2["geometry"]["source"], "calibrated")
        self.assertLess(abs(rep2["drive"]["error"]), 0.002)
        self.assertLess(abs(rep2["turn"]["error_deg"]), 0.5)

    @support.needs_numpy
    def test_a_wrong_wheel_order_or_axis_is_reported_not_fixed(self):
        fake = FakeIsaac()
        fake.swap = True                            # the joint called left is the right wheel
        rep = world_isaac.calibrate(physx_world(fake, shaping="none"))
        self.assertTrue(rep["drive"]["ok"])
        self.assertLess(rep["turn"]["measured_deg"], 0.0)
        self.assertFalse(rep["ok"])
        self.assertIsNone(rep["proposed"])
        self.assertIn("wheel order", rep["note"])
        fake = FakeIsaac(r_true=-R_MODEL)           # both joint axes the other way
        rep = world_isaac.calibrate(physx_world(fake, shaping="none"))
        self.assertLess(rep["drive"]["forward_m"], 0.0)
        self.assertIsNone(rep["proposed"])
        self.assertIn("forwards", rep["note"])

    @support.needs_numpy
    def test_the_report_records_the_steady_part(self):
        rep = world_isaac.calibrate(physx_world(FakeIsaac(), shaping="none"))
        d, t = rep["drive"], rep["turn"]
        self.assertEqual((d["steady_from_s"], t["steady_from_s"]), (1.0, 1.0))
        self.assertEqual(d["steady_expected_m"], 1.5)
        self.assertAlmostEqual(d["steady_forward_m"], 1.5, places=3)
        self.assertAlmostEqual(d["steady_error"], 0.0, places=3)
        self.assertEqual(t["steady_expected_deg"], round(180.0 * 5.28 / (2 * math.pi), 3))
        self.assertAlmostEqual(t["steady_measured_deg"], t["steady_expected_deg"], places=1)
        self.assertTrue(d["straight"])
        self.assertEqual(d["heading_change_deg"], 0.0)
        self.assertEqual(rep["note"], "copy 'proposed' into "
                         "world_isaac.WHEEL_CALIBRATION['differential_base'] and drive again")

    @support.needs_numpy
    def test_the_proposal_ignores_the_wheels_spin_up(self):
        # the wheels reach their targets with a lag: the whole drive comes out short, but the
        # geometry is right, and a cruise with the proposal runs at the commanded speed
        for tau in (0.1, 0.2):
            rep = world_isaac.calibrate(physx_world(LagFake(tau), shaping="none"))
            self.assertLess(rep["drive"]["forward_m"], 2.0 - 0.5 * tau + 0.01, tau)
            self.assertTrue(rep["drive"]["ok"], rep)            # within 5 % all the same
            self.assertAlmostEqual(rep["drive"]["steady_forward_m"], 1.5, delta=1e-3)
            prop = rep["proposed"]
            self.assertIsNotNone(prop, rep)
            self.assertAlmostEqual(prop["wheel_radius_m"], R_MODEL, delta=2e-4)
            self.assertAlmostEqual(prop["wheel_base_m"], B_MODEL, delta=4e-4)
            fake = LagFake(tau)
            with mock.patch.dict(world_isaac.WHEEL_CALIBRATION, {"differential_base": prop}):
                w = physx_world(fake, shaping="none")
            views = substeps(w, [(1.0, 0.0)] * 300)
            self.assertAlmostEqual(views[-1].v, 1.0, delta=3e-3)

    @support.needs_numpy
    def test_wheels_that_do_not_drive_alike_get_no_proposal(self):
        for gains in ((0.6, 1.0), (1.0, 0.6), (0.0, 1.0), (-1.0, 1.0), (0.97, 1.0)):
            rep = world_isaac.calibrate(physx_world(GainFake(gains), shaping="none"))
            self.assertFalse(rep["drive"]["straight"], gains)
            self.assertIsNone(rep["proposed"], gains)
            self.assertIn("did not drive straight", rep["note"])
            self.assertNotIn("turning in place", rep["note"])     # not the cause here
            self.assertNotIn("copy 'proposed'", rep["note"])
            json.dumps(rep, allow_nan=False)
        rep = world_isaac.calibrate(physx_world(GainFake((-1.0, 1.0)), shaping="none"))
        self.assertAlmostEqual(rep["drive"]["heading_change_deg"], math.degrees(10.0), places=1)

    @support.needs_numpy
    def test_each_straightness_criterion_on_its_own(self):
        # the left wheel sticks for the first 5 ticks: 3.6 degrees, then straight: 0.12 m aside
        sticky = ScheduledGainFake(lambda k: (0.0, 1.0) if k < 5 else (1.0, 1.0))
        rep = world_isaac.calibrate(physx_world(sticky, shaping="none"))
        self.assertLess(abs(rep["drive"]["heading_change_deg"]), 5.0)
        self.assertGreater(abs(rep["drive"]["lateral_m"]), 0.1)
        self.assertFalse(rep["drive"]["straight"])
        self.assertIsNone(rep["proposed"])
        # the left wheel slows down for the last 0.4 s: 8.6 degrees, hardly aside
        late = ScheduledGainFake(lambda k: (0.7, 1.0) if k >= 360 else (1.0, 1.0))
        rep = world_isaac.calibrate(physx_world(late, shaping="none"))
        self.assertGreater(abs(rep["drive"]["heading_change_deg"]), 5.0)
        self.assertLess(abs(rep["drive"]["heading_change_deg"]), 10.0)
        self.assertLess(abs(rep["drive"]["lateral_m"]), 0.05)
        self.assertFalse(rep["drive"]["straight"])
        self.assertIsNone(rep["proposed"])
        self.assertIn("did not drive straight", rep["note"])

    @support.needs_numpy
    def test_a_slight_asymmetry_still_gets_a_proposal(self):
        rep = world_isaac.calibrate(physx_world(GainFake((0.985, 1.0)), shaping="none"))
        self.assertTrue(rep["drive"]["straight"], rep)          # 4.3 degrees, 0.075 m aside
        self.assertLess(abs(rep["drive"]["heading_change_deg"]), 5.0)
        self.assertAlmostEqual(rep["proposed"]["wheel_radius_m"], R_MODEL * 1.985 / 2, delta=2e-4)
        self.assertAlmostEqual(rep["proposed"]["wheel_base_m"], B_MODEL, delta=1e-3)

    @support.needs_numpy
    def test_a_correction_beyond_the_bound_is_not_proposed(self):
        rep = world_isaac.calibrate(physx_world(GainFake((0.85, 0.85)), shaping="none"))
        self.assertAlmostEqual(rep["proposed"]["wheel_radius_m"], 0.085, delta=2e-4)
        self.assertAlmostEqual(rep["proposed"]["wheel_base_m"], B_MODEL, delta=1e-3)
        for gains in ((0.75, 0.75), (0.6, 0.6), (1.3, 1.3), (1e-4, 1e-4)):
            rep = world_isaac.calibrate(physx_world(GainFake(gains), shaping="none"))
            self.assertTrue(rep["drive"]["straight"], gains)
            self.assertIsNone(rep["proposed"], gains)
            self.assertIn("not a geometry error", rep["note"])
            self.assertNotIn("copy 'proposed'", rep["note"])

    @support.needs_numpy
    def test_a_turning_centre_off_the_origin_is_noted_not_refused(self):
        rep = world_isaac.calibrate(physx_world(OffAxleFake(0.1), shaping="none"))
        self.assertTrue(rep["ok"], rep)
        self.assertAlmostEqual(rep["turn"]["drift_m"], 0.2, places=3)
        self.assertEqual(rep["proposed"], {"wheel_radius_m": R_MODEL, "wheel_base_m": B_MODEL})
        self.assertIn("copy 'proposed'", rep["note"])
        self.assertIn("turning in place moved the robot's origin 0.200 m", rep["note"])
        rep = world_isaac.calibrate(physx_world(OffAxleFake(0.03), shaping="none"))
        self.assertNotIn("turning in place", rep["note"])

    @support.needs_numpy
    def test_the_report_carries_the_physx_facts_and_each_drives_motion(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="none")
        fake.tensor_calls.clear()
        rep = world_isaac.calibrate(w)
        self.assertEqual(list(rep), ["robot", "geometry", "physx", "drive", "turn", "ok",
                                     "proposed", "note"])
        self.assertEqual(rep["physx"], FACTS)
        # read before the drives: every getter before the first teleport of the first drive
        self.assertLess(fake.tensor_calls.index("get_link_coms"),
                        fake.tensor_calls.index("set_world_poses"))
        for name in ("drive", "turn"):
            self.assertEqual((rep[name]["max_tilt_deg"], rep[name]["z_span_m"]), (0.0, 0.0))
        self.assertNotIn("tilted", rep["note"])
        json.dumps(rep, allow_nan=False)

    @support.needs_numpy
    def test_a_tilting_robot_is_noted_and_still_judged_by_its_drives(self):
        fake = RockFake(pitch_deg=3.0, bob_m=0.002, offset=(0.0, 0.0, 0.0, 0.0))
        rep = world_isaac.calibrate(physx_world(fake, shaping="none"))
        for name in ("drive", "turn"):
            self.assertAlmostEqual(rep[name]["max_tilt_deg"], 3.0, places=3)
            self.assertAlmostEqual(rep[name]["z_span_m"], 0.002, places=6)
        self.assertTrue(rep["ok"], rep)                         # "ok" is the drives' alone
        self.assertEqual(rep["proposed"], {"wheel_radius_m": R_MODEL, "wheel_base_m": B_MODEL})
        self.assertIn("copy 'proposed'", rep["note"])
        self.assertIn("the robot tilted by up to 3.00 degrees in the straight drive and 3.00 "
                      "degrees in the turn (more than 2)", rep["note"])
        self.assertIn("'physx'", rep["note"])
        rep = world_isaac.calibrate(physx_world(
            RockFake(pitch_deg=1.5, offset=(0.0, 0.0, 0.0, 0.0)), shaping="none"))
        self.assertAlmostEqual(rep["drive"]["max_tilt_deg"], 1.5, places=3)
        self.assertNotIn("tilted", rep["note"])                 # within TILT_NOTE_DEG

    @support.needs_numpy
    def test_missing_getters_do_not_stop_the_drives(self):
        fake = FakeIsaac()
        fake.getters = False
        rep = world_isaac.calibrate(physx_world(fake, shaping="none"))
        self.assertTrue(rep["ok"], rep)
        self.assertIn("link_masses_error", rep["physx"])

    @support.needs_numpy
    def test_calibrate_needs_a_physx_world_without_shaping(self):
        with self.assertRaises(ValueError):
            world_isaac.calibrate(physx_world(FakeIsaac(), shaping="legacy"))
        with FakeIsaac(physx=False).installed():
            legacy = world_isaac.WorldIsaac(handles("legacy"), "legacy", "none")
        with self.assertRaises(ValueError):
            world_isaac.calibrate(legacy)
        with self.assertRaises(TypeError):
            world_isaac.calibrate(world2d.World2D())
        with self.assertRaises(ValueError):
            world_isaac.calibrate(physx_world(FakeIsaac(), shaping="none"), seed=True)


@support.needs_numpy
class FidelityTests(unittest.TestCase):
    """rest_check and parity_check against world2d.World2D("legacy"): information only, so out
    of bounds is "ok" false and never an exception."""

    def parity(self, fake, shaping="legacy", **kw):
        w = physx_world(fake, shaping=shaping)
        ref = world2d.World2D("legacy")
        par = world_isaac.parity_check(w, ref, **kw)
        json.dumps(par, allow_nan=False)
        return par, w, ref

    def test_the_fake_robot_matches_the_2d_model(self):
        par, w, ref = self.parity(FakeIsaac())
        self.assertTrue(par["ok"], par)
        self.assertEqual(par["substeps"], len(world_isaac.PARITY_SCRIPT))
        self.assertLess(par["max_pos_m"], 0.01)
        self.assertLess(par["max_th_rad"], 1e-4)
        self.assertLess(par["max_v"], 1e-4)
        world_stop, ref_stop = par["stop_m"]
        self.assertLess(abs(world_stop - ref_stop), 0.01)
        model = amr_sim.Robot()                     # the 2D stop from 1 m/s, on its own
        model.v = 1.0
        while model.v > 0.0:
            model.step(0.0, 0.0, wire.SUBSTEP_S)
        self.assertEqual(ref_stop, round(model.x - 1.0, 4))
        for world in (w, ref):                      # both reset after the check
            self.assertEqual(world.view(), world2d.RobotView(1.0, 1.0, 0.0, 0.0, 0.0, 0.0))

    def test_wheels_that_spin_up_still_pass(self):
        par, _w, _ref = self.parity(LagFake(0.02))
        self.assertTrue(par["ok"], par)
        self.assertGreater(par["max_pos_m"], 1e-3)          # not the 2D model to the mm
        self.assertGreater(par["stop_m"][0], par["stop_m"][1])   # it stops a little later

    def test_a_slow_robot_is_out_of_bounds_without_raising(self):
        par, _w, _ref = self.parity(GainFake((0.5, 0.5)))
        self.assertFalse(par["ok"])
        self.assertGreater(par["max_pos_m"], world_isaac.PARITY_POS_M)
        self.assertGreater(par["max_th_rad"], world_isaac.PARITY_TH_RAD)
        self.assertAlmostEqual(par["stop_m"][0], par["stop_m"][1] / 2, places=3)
        # only the stopping distances out of bounds: wheels that reach 0.8 x their targets from
        # the stop on (tick 120) stop 0.08 m short, within the position bound
        stop_tick = world_isaac.PARITY_STOP_FROM * wire.SUBSTEP_TICKS
        fake = ScheduledGainFake(lambda k: (0.8, 0.8) if k >= stop_tick else (1.0, 1.0))
        script = [(1.0, 0.0)] * world_isaac.PARITY_STOP_FROM + [(0.0, 0.0)] * 50
        par, _w, _ref = self.parity(fake, script=script)
        self.assertLess(par["max_pos_m"], world_isaac.PARITY_POS_M)
        self.assertLess(par["max_th_rad"], world_isaac.PARITY_TH_RAD)
        self.assertAlmostEqual(par["stop_m"][0], 0.8 * par["stop_m"][1], places=3)
        self.assertGreater(abs(par["stop_m"][0] - par["stop_m"][1]), world_isaac.PARITY_STOP_M)
        self.assertFalse(par["ok"])

    def test_a_robot_that_does_not_stop_has_no_stopping_distance(self):
        # 0.02 m/s too fast throughout: it never stops, also not where its speed later
        # crosses zero (the reverse drive): that is not the stop
        par, _w, _ref = self.parity(BiasFake(0.2))
        self.assertEqual(par["stop_m"][0], None)
        self.assertIsNotNone(par["stop_m"][1])
        self.assertFalse(par["ok"])
        par, _w, _ref = self.parity(FakeIsaac(), script=world_isaac.PARITY_SCRIPT[:40])
        self.assertEqual(par["stop_m"], [None, None])           # the script has no stop
        self.assertFalse(par["ok"])

    def test_parity_needs_the_legacy_shaping(self):
        fake = FakeIsaac()
        w = physx_world(fake, shaping="none")
        with self.assertRaises(ValueError):
            world_isaac.parity_check(w, world2d.World2D("legacy"))
        self.assertEqual(fake.steps, [])                        # refused before anything ran
        w = physx_world(FakeIsaac(), shaping="legacy")
        with self.assertRaises(ValueError):
            world_isaac.parity_check(w, world2d.World2D("legacy"), seed=True)
        # the 2D world against itself: the protocol only, exact
        par = world_isaac.parity_check(world2d.World2D(), world2d.World2D())
        self.assertEqual((par["max_pos_m"], par["max_th_rad"], par["max_v"]), (0.0, 0.0, 0.0))
        self.assertTrue(par["ok"])

    def test_a_robot_at_rest_stays_there(self):
        for shaping in ("none", "legacy"):
            fake = FakeIsaac()
            w = physx_world(fake, shaping=shaping)
            rest = world_isaac.rest_check(w)
            self.assertEqual(rest, {"substeps": 100, "drift_m": 0.0, "turn_rad": 0.0,
                                    "ok": True})
            self.assertEqual(len(fake.steps), 200)
            self.assertEqual(w.view(), world2d.RobotView(1.0, 1.0, 0.0, 0.0, 0.0, 0.0))
        self.assertTrue(world_isaac.rest_check(world2d.World2D(), substeps=3)["ok"])

    def test_a_creeping_robot_is_not_at_rest(self):
        w = physx_world(CreepFake(1e-4))
        rest = world_isaac.rest_check(w, substeps=50)
        self.assertFalse(rest["ok"])
        self.assertAlmostEqual(rest["drift_m"], 100 * 1e-4, places=5)
        self.assertEqual(rest["turn_rad"], 0.0)
        # reset after the check: back at the start, although it crept 0.01 m
        self.assertEqual(w.view(), world2d.RobotView(1.0, 1.0, 0.0, 0.0, 0.0, 0.0))
        for bad in (0, -1, True, 1.5, None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                world_isaac.rest_check(physx_world(FakeIsaac()), substeps=bad)

    def test_a_robot_that_turns_at_rest_is_not_at_rest(self):
        # 2e-3 rad/s over the check's 2 s: 4e-3 rad, more than REST_MAX_RAD, and no drift
        rest = world_isaac.rest_check(physx_world(CreepFake(0.0, turn_rad=2e-5)))
        self.assertFalse(rest["ok"])
        self.assertAlmostEqual(rest["turn_rad"], 200 * 2e-5, places=6)
        self.assertGreater(rest["turn_rad"], world_isaac.REST_MAX_RAD)
        self.assertLessEqual(rest["drift_m"], world_isaac.REST_MAX_M)

    def test_the_drift_is_the_largest_distance_not_the_last(self):
        # 2 mm out over the first 100 steps, then back to the start over the last 100
        rest = world_isaac.rest_check(physx_world(CreepFake(2e-5, back_after=100)))
        self.assertAlmostEqual(rest["drift_m"], 100 * 2e-5, places=6)
        self.assertFalse(rest["ok"])

    def test_the_check_starts_from_rest_at_the_start(self):
        """rest_check resets first: a robot still driving (the legacy shaping's speed up) is
        put back at the start at rest."""
        w = physx_world(FakeIsaac(), shaping="legacy")
        substeps(w, [(0.5, 0.0)] * 10)
        self.assertGreater(w.view().v, 0.1)                 # 0.2 m/s by the shaping's ramp
        self.assertEqual(world_isaac.rest_check(w), {"substeps": 100, "drift_m": 0.0,
                                                     "turn_rad": 0.0, "ok": True})


@support.needs_numpy
class PrimitivePhysxTests(unittest.TestCase):
    """Our articulated primitive robot (scene_own.robot_articulation) under the physx plant, on
    the fake articulation: the chassis link is the robot prim's frame (no offset note), r and b
    come from the stage's joints checked against the spec, the calibration drives pass and
    propose the spec's geometry, also with the wheels' spin-up, and the chassis rocking onto a
    caster is no tilt."""

    def setUp(self):
        self.spec = scene_own.robot_articulation()
        self.geom = scene_isaac.own_wheel_geometry(scene_own.articulation_joint_facts())

    def world(self, fake, shaping="none"):
        fake.z = 0.0                    # scene_isaac.build: the wheels on z = 0 at robot_z 0
        h = handles("physx", robot="primitive", wheel_geometry=self.geom, robot_z=0.0,
                    footprint_half_m=[wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M])
        with fake.installed():
            return world_isaac.WorldIsaac(h, "physx", shaping)

    def fake(self, cls=None, **kw):
        kw.setdefault("r_true", self.spec["wheel_radius_m"])
        kw.setdefault("b_true", self.spec["wheel_base_m"])
        kw.setdefault("offset", (0.0, 0.0, 0.0, 0.0))
        return (cls or FakeIsaac)(**kw)

    def test_the_chassis_link_is_the_robot_frame(self):
        self.assertIn("primitive", world_isaac.WHEEL_CALIBRATION)
        self.assertIsNone(world_isaac.WHEEL_CALIBRATION["primitive"])
        fake = self.fake()
        with quiet_stderr() as err:
            w = self.world(fake)
        self.assertEqual(err.getvalue(), "")                    # no root-offset note
        d = w.describe()
        self.assertEqual((d["robot"], d["robot_asset"], d["robot_license_sha256"]),
                         ("primitive", None, None))
        self.assertEqual(d["wheel_calibration"], {"wheel_radius_m": 0.075, "wheel_base_m": 0.38,
                                                  "source": "asset"})
        (robot,) = fake.robots
        self.assertEqual(robot.wheel_dof_names, ["left_wheel_joint", "right_wheel_joint"])
        self.assertEqual(w.view(), world2d.RobotView(1.0, 1.0, 0.0, 0.0, 0.0, 0.0))

    def test_the_calibration_drives_pass_with_the_spec_geometry(self):
        rep = world_isaac.calibrate(self.world(self.fake()))
        self.assertTrue(rep["ok"], rep)
        self.assertEqual(rep["robot"], "primitive")
        self.assertEqual(rep["proposed"], {"wheel_radius_m": 0.075, "wheel_base_m": 0.38})
        self.assertLess(rep["turn"]["drift_m"], 1e-3)           # it turns about its origin

    def test_the_wheels_spin_up_and_the_proposal_still_is_the_geometry(self):
        rep = world_isaac.calibrate(self.world(self.fake(LagFake, tau=0.02)))
        self.assertTrue(rep["ok"], rep)
        self.assertLess(abs(rep["drive"]["error"]), 0.02)
        self.assertAlmostEqual(rep["proposed"]["wheel_radius_m"], 0.075, places=3)
        self.assertAlmostEqual(rep["proposed"]["wheel_base_m"], 0.38, places=2)

    def test_rocking_onto_a_caster_is_no_tilt(self):
        pitch = math.atan2(wire.PHYSX_ROBOT_DEFAULTS["gap_mm"] / 1000.0, 0.26)
        fake = self.fake(link_rot=about((0.0, 1.0, 0.0), pitch))
        with quiet_stderr() as err:
            w = self.world(fake)
        self.assertIn("rotated by", err.getvalue())             # noted, not refused
        substeps(w, [(0.5, 0.0)] * 10)
        self.assertGreater(w.view().x, 1.0)
        stats = w.motion_stats()                                # the start offset undone
        self.assertLess(stats["max_tilt_deg"], 1e-3)
        self.assertLess(stats["z_span_m"], 1e-6)

    def test_the_fidelity_checks_pass_with_the_spec_geometry(self):
        self.assertTrue(world_isaac.rest_check(self.world(self.fake()))["ok"])
        par = world_isaac.parity_check(self.world(self.fake(LagFake, tau=0.02), shaping="legacy"),
                                       world2d.World2D("legacy"))
        self.assertTrue(par["ok"], par)


@support.needs_numpy
@support.needs("rgisaac.core", "rgisaac.plant")
class RunTakeTests(unittest.TestCase):
    """Takes through core.run_take with test_core_loopback's stand-in target (FakeClock)."""

    def setUp(self):
        import test_core_loopback
        self.tcl = test_core_loopback
        self.tmp_ctx = support.temp_dir()
        self.tmp = self.tmp_ctx.__enter__()
        self.addCleanup(self.tmp_ctx.__exit__, None, None, None)
        self.addCleanup(core.close_all)

    def run_take(self, world, a, name):
        out = os.path.join(self.tmp, name)
        os.mkdir(out)
        summary = self.tcl.Loop(out, "none", a=a, world=world).run()
        _meta, _header, rows = self.tcl.state100(os.path.join(out, wire.take_file("none",
                                                                                 "state100")))
        return summary, rows

    def isaac_args(self, model):
        return self.tcl.take_args(duration=6.0, world="isaac", plant_model=model,
                                  robot="differential_base", env="warehouse")

    def test_a_legacy_take_is_the_2d_take(self):
        s2, rows2 = self.run_take(world2d.World2D(), self.tcl.take_args(duration=6.0), "2d")
        fake = FakeIsaac(physx=False)
        spy = UpdateSpy()
        with fake.installed():
            w = world_isaac.WorldIsaac(handles("legacy"), "legacy", "legacy")
        with mock.patch.object(scene_isaac, "update", spy):
            si, rowsi = self.run_take(w, self.isaac_args("legacy"), "isaac")
        for key in wire.AMR_GATE_SUMMARY_KEYS:
            self.assertEqual(si[key], s2[key], key)
        self.assertEqual(si["isaac"]["counters"], s2["isaac"]["counters"])
        self.assertGreater(si["distance_m"], 1.0)
        self.assertEqual((si["isaac"]["world"], si["isaac"]["plant_model"], si["isaac"]["robot"]),
                         ("isaac", "legacy", "differential_base"))
        self.assertEqual(si["isaac"]["labels"], list(wire.labels_for("l1-legacy")))
        cols = ("k", "t_sim", "x", "y", "yaw", "v", "w", "wheel_l", "wheel_r", "vx", "wz",
                "why", "nearest_m", "p0_x", "contact")
        self.assertEqual([[r[c] for c in cols] for r in rowsi],
                         [[r[c] for c in cols] for r in rows2])
        self.assertEqual(fake.renders, 150)         # render every 4 ticks of 600
        self.assertEqual(len(spy.calls), 150)
        self.assertTrue(all(robot for _st, robot in spy.calls))

    def test_a_physx_take_on_the_fake_articulation(self):
        fake = FakeIsaac()
        with fake.installed():
            w = world_isaac.WorldIsaac(handles("physx"), "physx", "legacy")
        spy = UpdateSpy()
        with mock.patch.object(scene_isaac, "update", spy):
            s, rows = self.run_take(w, self.isaac_args("physx"), "physx")
        self.assertEqual(s["steps"], 60)
        self.assertGreater(s["distance_m"], 1.0)
        self.assertEqual((s["isaac"]["plant_model"], s["isaac"]["labels"]),
                         ("physx", list(wire.labels_for("l1-physx"))))
        self.assertEqual(len(fake.steps), 600)      # one physics step per tick
        self.assertEqual(fake.steps, [k % 4 == 0 for k in range(600)])   # fabric on render ticks
        self.assertEqual((fake.renders, len(spy.calls)), (150, 150))
        self.assertFalse(any(robot for _st, robot in spy.calls))
        ref = amr_sim.Robot()                       # the shaping of the take's own commands
        turning = 0
        for r in rows:
            k = int(r["k"])
            if k % 2 == 0:
                ref.step(float(r["vx"]), 0.0, wire.SUBSTEP_S)
            self.assertAlmostEqual(float(r["v"]), ref.v, places=3, msg=k)
            # wz is not shaped: the yaw rate is the substep's command (the controller's limit)
            wz = max(-wire.WHEEL_MAX_ANGULAR, min(wire.WHEEL_MAX_ANGULAR, float(r["wz"])))
            self.assertAlmostEqual(float(r["w"]), wz, places=3, msg=k)
            turning += abs(wz) > 0.05
            self.assertTrue(math.isfinite(float(r["wheel_l"])))
            self.assertTrue(math.isfinite(float(r["wheel_r"])))
            self.assertAlmostEqual(float(r["wheel_l"]) + float(r["wheel_r"]),
                                   2 * ref.v / R_MODEL, places=2, msg=k)
        self.assertGreater(turning, 10)             # the take did turn


if __name__ == "__main__":
    unittest.main()
