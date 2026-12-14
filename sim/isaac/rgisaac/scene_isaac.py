"""The Isaac Sim stage of every Isaac tool: the warehouse reference (offset, deactivations,
colliders off), our layer (scene_own), the robot (kinematic first, physics optional), the
physics scene, the mannequins, the recording camera and its presets (build group F5).

Colliders: one ground collider from our layer; warehouse and rack colliders disabled, so the 2D
shelves stay drawing-only. A kinematic robot has its physics disabled (rigid bodies off, joints
off, the articulation root removed, its colliders off) and stays where update() poses it. The
warehouse's own rigid bodies are disabled too, so nothing of it moves or falls under physx.
Prims of the referenced assets that must be edited but sit inside instances are made editable
by turning their instance root non-instanceable (only where needed). build() loops on app
updates while the stage loads; the camera prim exists before play(). Asset paths and their
folders' LICENSE sha256 go to meta.json for the credits.

Runs: the Isaac Sim 6.2 container only. Mac-testable: the pure helpers (look_at_wxyz,
follow_step, floor_layers, plan_placement, wall_gaps, eye_notes, occupancy_map,
wheel_geometry_from, footprint_from_bounds, judge_physics, describe, asset_root and read_license
with a local asset root, wait_for_stage with fakes, physx_switches_of) and, with fake Isaac
modules, build()'s error mapping, make_physics_scene, _physx_views and update()'s writes, in
tests/test_scene_layout_isaac.py (our articulated robot's in tests/test_scene_layout_robot.py);
the rest is checked by smoke_g1.py at bring-up.
It must still IMPORT on the Mac: isaacsim, omni, pxr, carb and numpy are imported inside the
functions. Imports: the standard library, amr_sim, `from . import wire, scene_own`, and lazily
the 6.2 APIs (isaacsim.core.experimental.utils stage/app utilities, isaacsim.core.experimental
.prims.XformPrim for the robot's pose (and our articulated robot's twin and Decor flush),
isaacsim.core.experimental.prims.Articulation and .materials.RigidBodyMaterial for that robot's
tuning, isaacsim.storage.native for the asset root, isaacsim.core.simulation_manager
(PhysxScene, SimulationManager), omni.client for LICENSE files and pxr). The recording camera
is posed through its own USD ops (translate + orient, written in the precision the ops have,
so a reset of the op set by the camera sensor changes nothing) with look_at_wxyz: a vertical
view is well defined (image up = world +y), which the top-down preset needs.

Asset root: os.environ[wire.ENV_ASSET_ROOT] when set (it "always takes precedence"), else
Isaac's own default (isaacsim.storage.native.get_assets_root_path()). Asset paths are
wire.ENV_ASSETS / wire.ROBOT_ASSETS, relative to that root. Nothing NVIDIA-branded may be visible:
DifferentialBase or our primitive robot for anything that may reach the video; Nova Carter for
tests only, with its logo prims (names containing "logo") hidden.

Warehouse placement: ENV_PLACEMENT holds the offset and the prims to deactivate per asset once
bring-up has fixed them (smoke_g1 'occupancy' proposes them). Until then build() computes them
at run time with the same planner (collect_objects + plan_placement) and records
placement_source "computed"; describe() reports which.

Physics scene: the 6.2 API has no default physics scene, and setup_simulation does not document
which scenes it configures. So build() owns it: every UsdPhysics.Scene prim found under the
warehouse or robot references is deactivated (listed in describe()["deactivated_scenes"]), and
for robot_mode "physx" build() creates wire.PHYSICS_SCENE_PRIM (make_physics_scene:
PhysxScene(wire.PHYSICS_SCENE_PRIM), PhysxSceneAPI applied when missing, and
set_steps_per_second(wire.PHYSICS_STEPS_PER_S)) before play. After play the runner calls
check_physics(h).

Errors: ValueError for bad arguments (before anything is imported or authored);
wire.ExitError(wire.EXIT_SETUP) for setup failures (no asset root, an asset that does not load,
a stage that keeps loading, no clear area in the warehouse, a fixed placement naming a missing
prim, physics not as configured, and any other exception of an Isaac or USD call in build(),
whose traceback goes to stderr). Notes go to stderr with the prefix "scene: ".
"""
from __future__ import annotations

import hashlib
import math
import os
import sys
import time
import traceback

import amr_sim

from . import scene_own, wire

# Fixed warehouse placements, written here after bring-up from smoke_g1's 'occupancy' proposal:
# {"offset": [dx, dy, dz], "deactivate": [prim paths relative to wire.WAREHOUSE_PRIM]}.
# None: build() computes the placement at run time (placement_source "computed").
# warehouse (G1, 2026-12-05): the planner found no window because each SM_PillarPartA_9M*
# Section0 mesh holds a 0.4 m post at a wall line plus a roof brace 6-9 m up that reaches 9 m
# inwards, and its bounding box made a 9 m "wall" every 6 m. Planned on the Mac from the
# dumped objects with the posts' own footprints: window x -6..6, y -5..5, clear height 5.83 m,
# walls 4.03 m west and 3.11 m east of the area, nothing to deactivate.
ENV_PLACEMENT = {"warehouse": {"offset": [6.0, 5.0, 0.0], "deactivate": []},
                 "warehouse_multiple_shelves": None}

LICENSE_NAMES = ("LICENSE", "LICENSE.txt", "LICENSE.md")
STAGE_LOAD_TIMEOUT_S = 1200.0   # a first launch downloads the assets
SETTLE_UPDATES = 4              # app updates after the stage finished loading
LOGO_WORD = "logo"              # Nova Carter: prims whose name contains this are hidden
WHEEL_WORD = "wheel"
WHEEL_EXCLUDE = ("caster", "castor", "swivel", "swing", "pivot")

# Placement planner (plan_placement): sizes in m.
OBJECT_MAX_M = 6.0              # collect_objects descends into a prim group wider than this
OBJECT_MAX_H_M = 4.0            # (or taller); an obstacle taller than this is structural
FLOOR_MAX_THICK_M = 0.3         # floor prims are at most this thick
FLOOR_TOP_TOL_M = 0.05          # thin prims whose tops agree within this form one layer
FLOOR_MIN_AREA_M2 = 20.0        # the floor: the lowest layer with at least this much area
CLEAR_BAND_M = (0.02, 2.6)      # above the floor: what could touch the robot, a person or the view
PERIMETER_TOL_M = 0.5           # an obstacle this close to the floor's outline is structural (walls)
AREA_MARGIN_M = 0.3             # obstacles this close to the 12 x 10 m area are removed as well
WINDOW_STEP_M = 0.5
OCCUPANCY_CELL_M = 0.5
COLLECT_MAX_DEPTH = 12
BAND_MIN_SPAN_M = 1.0           # collect_objects measures the clear-band footprint of an object
                                # wider than this (or taller than OBJECT_MAX_H_M); a smaller one
                                # keeps its bounding box (G1: a 0.4 m post plus a roof brace 6-9 m
                                # up made one 9 m wide box, a "wall" every 6 m)


class SceneHandles:
    """What build() returns (attributes):
      camera_path   wire.CAMERA_PRIM
      camera        the preset name in use (wire.CAMERAS); None after set_camera_pose (an
                    explicit pose: update() then leaves the camera alone)
      robot_path    wire.ROBOT_PRIM (the asset reference, or our primitive robot)
      robot         "differential_base" | "primitive" | "nova_carter"
      robot_mode    "physx" | "kinematic" (kinematic: rigid bodies, joints and colliders off,
                    articulation root removed)
      env           "warehouse" | "warehouse_multiple_shelves" | "none"
      own           scene_own.OwnHandles
      offset        [dx, dy, dz] of the warehouse reference, so its clear area covers 0..12 x 0..10
      deactivated   prim paths deactivated inside that area (a CC BY change, listed in credits)
      colliders_disabled  prim paths whose colliders were disabled
      physics_scene wire.PHYSICS_SCENE_PRIM (physx) or None (kinematic)
      deactivated_scenes  UsdPhysics.Scene prims of the referenced assets, deactivated
      assets        [{"role", "path", "license_sha256"}] of every referenced asset
      asset_root    str, or None when nothing is referenced (env none, primitive robot)
      wheel_geometry  {"wheel_radius_m", "wheel_base_m", "left_dof", "right_dof"} or None (a
                    kinematic primitive robot; or an asset whose wheels were not identified);
                    physx primitive: read from the stage, checked against
                    scene_own.robot_articulation() (own_wheel_geometry)
      footprint_half_m  [half_length, half_width] from the robot's bounding box
    Also: stage, res (W, H), robot_z (the root height that puts the robot's lowest point on
    z = 0), bodies_disabled (warehouse rigid bodies turned off), placement_source ("fixed" |
    "computed" | None), hidden (Nova Carter logo prims), robot_physics_disabled (paths),
    robot_tuning (our articulated primitive robot: what tune_own_articulation set and read back;
    None otherwise), physx_robot (that robot's switches, wire.physx_robot_switches; None
    otherwise), look_path (wire.LOOK_PRIM with switch look=twin, else None)."""

    def __init__(self) -> None:
        self.camera_path = wire.CAMERA_PRIM
        self.camera = wire.LIVE_CAMERA
        self.robot_path = wire.ROBOT_PRIM
        self.robot = None
        self.robot_mode = None
        self.env = None
        self.own = None
        self.offset = [0.0, 0.0, 0.0]
        self.deactivated = []
        self.colliders_disabled = []
        self.physics_scene = None
        self.deactivated_scenes = []
        self.assets = []
        self.asset_root = None
        self.wheel_geometry = None
        self.footprint_half_m = [wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M]
        self.stage = None
        self.res = tuple(reversed(wire.LIVE_RES_HW))
        self.robot_z = 0.0
        self.bodies_disabled = []
        self.placement_source = None
        self.hidden = []
        self.robot_physics_disabled = []
        self.robot_tuning = None
        self.physx_robot = None
        self.look_path = None
        self._robot_view = None
        self._look_view = None      # look=twin: XformPrim of wire.LOOK_PRIM, posed by update()
        self._flush_view = None     # flush=decor: XformPrim of our Decor group, written by update()
        self._follow = None


def _log(msg):
    print("scene: %s" % msg, file=sys.stderr, flush=True)


def _finite(v, what):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError("%s must be a finite number, got %r" % (what, v))
    return float(v)


def _r4(v):
    """round(v, 4) without a negative zero."""
    r = round(float(v), 4)
    return 0.0 if r == 0 else r


def _vec3(v, what):
    if not isinstance(v, (list, tuple)) or len(v) != 3:
        raise ValueError("%s must be [x, y, z], got %r" % (what, v))
    return [_finite(c, what) for c in v]


# =============================================================================== pure helpers
def resolve_robot_mode(a, robot_mode: str | None = None) -> str:
    """robot_mode, or for None the default of a.plant_model: "physx" -> "physx", "legacy" ->
    "kinematic". ValueError for an unknown mode or plant model."""
    if robot_mode is None:
        model = getattr(a, "plant_model", None)
        table = {"physx": "physx", "legacy": "kinematic"}
        if model not in table:
            raise ValueError("no robot_mode given and a.plant_model is %r (physx | legacy)" % (model,))
        robot_mode = table[model]
    if robot_mode not in wire.ROBOT_MODES:
        raise ValueError("robot_mode must be one of %s, got %r" % (", ".join(wire.ROBOT_MODES),
                                                                  robot_mode))
    return robot_mode


def validate_args(a, robot_mode: str) -> tuple:
    """(env, robot, camera, (W, H)) of a build's namespace; ValueError for anything build()
    cannot do (checked before any Isaac import)."""
    env, robot, camera = getattr(a, "env", None), getattr(a, "robot", None), getattr(a, "camera", None)
    if env not in wire.ENV_ASSETS:
        raise ValueError("unknown env %r (known: %s)" % (env, ", ".join(wire.ENV_ASSETS)))
    if robot not in wire.ROBOT_ASSETS:
        raise ValueError("unknown robot %r (known: %s)" % (robot, ", ".join(wire.ROBOT_ASSETS)))
    if camera not in wire.CAMERAS:
        raise ValueError("unknown camera %r (known: %s)" % (camera, ", ".join(wire.CAMERAS)))
    res = getattr(a, "res", None)
    if not isinstance(res, (list, tuple)) or len(res) != 2:
        raise ValueError("a.res must be (W, H), got %r" % (res,))
    w, h = res
    if isinstance(w, bool) or isinstance(h, bool) or not isinstance(w, int) \
            or not isinstance(h, int) or w < 16 or h < 16:
        raise ValueError("a.res must be two ints >= 16, got %r" % (res,))
    return env, robot, camera, (w, h)


def physx_switches_of(a, robot: str, robot_mode: str) -> dict | None:
    """The switches of our articulated primitive robot (pure): None unless robot is "primitive"
    and robot_mode "physx"; else wire.physx_robot_switches(a.physx_robot), the defaults when the
    namespace has none. ValueError for bad switches (checked before any Isaac import)."""
    if robot != "primitive" or robot_mode != "physx":
        return None
    return wire.physx_robot_switches(getattr(a, "physx_robot", None) or {})


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _unit(v, what="vector"):
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if n < 1e-12:
        raise ValueError("zero-length %s" % what)
    return [v[0] / n, v[1] / n, v[2] / n]


def camera_axes(eye, target) -> tuple[list[float], list[float], list[float]]:
    """(right, up, back) unit vectors (world) of a USD camera at `eye` looking at `target`: the
    camera looks down its -Z (back = -forward), +Y up. World +z is up; for a (near) vertical view
    the image's up is world +y (top-down like the 2D drawing). ValueError if eye == target."""
    eye, target = _vec3(eye, "eye"), _vec3(target, "target")
    fwd = _unit(_sub(target, eye), "view direction (eye == target)")
    back = [-fwd[0], -fwd[1], -fwd[2]]
    up_hint = [0.0, 1.0, 0.0] if abs(fwd[2]) > 0.999 else [0.0, 0.0, 1.0]
    right = _unit(_cross(up_hint, back))
    up = _cross(back, right)
    return right, up, back


def look_at_wxyz(eye, target) -> tuple[float, float, float, float]:
    """The (w, x, y, z) orientation of a USD camera at `eye` looking at `target` (camera_axes as
    the columns of its rotation), for an xformOp:orient. ValueError if eye == target."""
    x, y, z = camera_axes(eye, target)
    m00, m01, m02 = x[0], y[0], z[0]
    m10, m11, m12 = x[1], y[1], z[1]
    m20, m21, m22 = x[2], y[2], z[2]
    tr = m00 + m11 + m22
    if tr > 0:
        s = 0.5 / math.sqrt(tr + 1.0)
        q = (0.25 / s, (m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s)
    elif m00 > m11 and m00 > m22:
        s = 2.0 * math.sqrt(1.0 + m00 - m11 - m22)
        q = ((m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s)
    elif m11 > m22:
        s = 2.0 * math.sqrt(1.0 + m11 - m00 - m22)
        q = ((m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s)
    else:
        s = 2.0 * math.sqrt(1.0 + m22 - m00 - m11)
        q = ((m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s)
    n = math.sqrt(sum(c * c for c in q))
    q = tuple(c / n for c in q)
    return q if q[0] >= 0 else tuple(-c for c in q)


def smoothing_alpha(dt: float, smoothing_s: float) -> float:
    """1 - exp(-dt / smoothing_s): how far the follow camera moves towards its goal in dt s of
    sim time (0 for dt <= 0; 1 without smoothing)."""
    if smoothing_s <= 0:
        return 1.0
    if dt <= 0:
        return 0.0
    return 1.0 - math.exp(-dt / smoothing_s)


def follow_step(prev: dict | None, st: dict, smoothing_s: float | None = None) -> dict:
    """The follow camera (C2) after scene state st: {"t", "eye", "target"}. Eased towards
    scene_own.camera_pose("C2", st) on SIM time (alpha = smoothing_alpha(st["t"] - prev["t"],
    smoothing_s)); the first state (prev None) or a t that went back snaps. Pure, so the same
    sequence of states gives the same framing live and offline. ValueError for a state without a
    finite t, x, y or th."""
    if smoothing_s is None:
        smoothing_s = float(scene_own.CAMERA_PRESETS["C2"]["smoothing_s"])
    if not isinstance(st, dict) or "t" not in st:
        raise ValueError("the follow camera needs the scene state's sim time t")
    t = _finite(st["t"], "t")
    eye, target = scene_own.camera_pose("C2", st)
    if prev is None or t < prev["t"]:
        return {"t": t, "eye": eye, "target": target}
    a = smoothing_alpha(t - prev["t"], smoothing_s)
    return {"t": t,
            "eye": [p + a * (g - p) for p, g in zip(prev["eye"], eye)],
            "target": [p + a * (g - p) for p, g in zip(prev["target"], target)]}


def footprint_from_bounds(lo, hi) -> list[float]:
    """[half_length, half_width] of a robot whose bounds (relative to its root, x forward) are
    lo..hi: the symmetric rectangle about the root that covers them (3 decimals)."""
    return [round(max(abs(lo[0]), abs(hi[0])), 3), round(max(abs(lo[1]), abs(hi[1])), 3)]


def wheel_geometry_from(joints: list[dict]) -> dict | None:
    """The drive wheels from a robot's joints ([{"name", "type", "child_name", "center": [x, y,
    z] | None, "size": [dx, dy, dz] | None}, ...], positions relative to the root at yaw 0):
    revolute joints whose joint or child link name contains "wheel" (casters and swivels
    excluded); with more than two, those named left/right, then the two largest. Left is the
    one with the larger y. Radius: half the larger of the wheel's x and z extents (mean of both);
    base: their y distance. None when two wheels cannot be told apart."""
    cands = []
    for j in joints:
        if j.get("type") != "revolute" or j.get("center") is None or j.get("size") is None:
            continue
        text = ("%s %s" % (j.get("name", ""), j.get("child_name") or "")).lower()
        if WHEEL_WORD not in text or any(w in text for w in WHEEL_EXCLUDE):
            continue
        cands.append(j)
    if len(cands) > 2:
        named = [j for j in cands if any(s in ("%s %s" % (j.get("name", ""), j.get("child_name") or "")).lower()
                                         for s in ("left", "right"))]
        if len(named) >= 2:
            cands = named
    if len(cands) > 2:
        cands = sorted(cands, key=lambda j: (-max(j["size"][0], j["size"][2]), j["name"]))[:2]
    if len(cands) != 2:
        return None
    right, left = sorted(cands, key=lambda j: (j["center"][1], j["name"]))
    base = left["center"][1] - right["center"][1]
    if base < 1e-3:
        return None
    radius = sum(max(j["size"][0], j["size"][2]) / 2.0 for j in (left, right)) / 2.0
    return {"wheel_radius_m": round(radius, 4), "wheel_base_m": round(base, 4),
            "left_dof": left["name"], "right_dof": right["name"]}


OWN_WHEEL_TOL_M = 1e-3     # the stage's wheel radius and base against robot_articulation()'s


def own_wheel_geometry(joints: list[dict]) -> dict:
    """The wheel geometry of our articulated primitive robot from its joints as collect_joints
    read them on the stage (wheel_geometry_from), checked against scene_own.robot_articulation()
    (no switch changes the wheels): the same joint names (left, right) and radius and base
    within OWN_WHEEL_TOL_M. wire.ExitError(EXIT_SETUP) otherwise: the stage does not hold what
    scene_own authored."""
    spec = scene_own.robot_articulation()
    want = {"wheel_radius_m": spec["wheel_radius_m"], "wheel_base_m": spec["wheel_base_m"],
            "left_dof": spec["wheel_joints"][0], "right_dof": spec["wheel_joints"][1]}
    got = wheel_geometry_from(joints)
    bad = got is None or (got["left_dof"], got["right_dof"]) != (want["left_dof"],
                                                                 want["right_dof"])
    if not bad:
        bad = any(abs(got[k] - want[k]) > OWN_WHEEL_TOL_M for k in ("wheel_radius_m",
                                                                    "wheel_base_m"))
    if bad:
        raise wire.ExitError(wire.EXIT_SETUP, "the primitive robot's wheels on the stage (%r) are "
                             "not those scene_own.robot_articulation() describes (%r)"
                             % (got, want))
    return got


def _box(o):
    return (o["min"][0], o["min"][1], o["max"][0], o["max"][1])


def _foot(o):
    """An object's footprint inside the clear band: its "band" [[x0, y0], [x1, y1]] when
    collect_objects measured one, else its bounding box's (x0, y0, x1, y1)."""
    b = o.get("band")
    if b:
        return (b[0][0], b[0][1], b[1][0], b[1][1])
    return _box(o)


def _band_or_none(band):
    """A band footprint [[x0, y0], [x1, y1]] as floats (x0 <= x1, y0 <= y1, finite), or None
    (measured: nothing inside the band). ValueError for anything else."""
    if band is None:
        return None
    try:
        (x0, y0), (x1, y1) = band
        x0, y0, x1, y1 = float(x0), float(y0), float(x1), float(y1)
    except (TypeError, ValueError):
        raise ValueError("band must be [[x0, y0], [x1, y1]] or None, got %r" % (band,))
    if not all(math.isfinite(v) for v in (x0, y0, x1, y1)) or x0 > x1 or y0 > y1:
        raise ValueError("band must be finite with x0 <= x1 and y0 <= y1, got %r" % (band,))
    return [[x0, y0], [x1, y1]]


def clip_band_xy(points, counts, indices, z_lo: float, z_hi: float):
    """The xy bounds (x0, y0, x1, y1) of the part of a polygon mesh that lies in z_lo..z_hi, or
    None when no part does (pure). points: world-space (x, y, z); counts and indices: USD's
    faceVertexCounts and faceVertexIndices. Every face edge is clipped to the band (a face that
    crosses the band has edges that do), so a tall post whose vertices sit only at its foot and
    top still gives its own footprint, and a brace above the band gives nothing."""
    lo = [math.inf, math.inf]
    hi = [-math.inf, -math.inf]
    found = False

    def take(p):
        nonlocal found
        found = True
        lo[0], lo[1] = min(lo[0], p[0]), min(lo[1], p[1])
        hi[0], hi[1] = max(hi[0], p[0]), max(hi[1], p[1])

    def at(p, q, t):
        return (p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t)

    k = 0
    for n in counts:
        face = [points[i] for i in indices[k:k + n]]
        k += n
        for a in range(len(face)):
            p, q = face[a], face[(a + 1) % len(face)]
            if (p[2] < z_lo and q[2] < z_lo) or (p[2] > z_hi and q[2] > z_hi):
                continue
            if q[2] == p[2]:
                take(p)
                take(q)
                continue
            t_lo, t_hi = (z_lo - p[2]) / (q[2] - p[2]), (z_hi - p[2]) / (q[2] - p[2])
            t0, t1 = max(0.0, min(t_lo, t_hi)), min(1.0, max(t_lo, t_hi))
            if t0 <= t1:
                take(at(p, q, t0))
                take(at(p, q, t1))
    return (lo[0], lo[1], hi[0], hi[1]) if found else None


def placement_floor(objs: list[dict]) -> tuple:
    """(floor layer or None, its members, floor_z, the prims that make the extent, notes, the
    floor_layers) of a list of objects, as plan_placement takes the floor (pure)."""
    notes = []
    layers = floor_layers(objs)
    floor = next((L for L in layers if L["area"] >= FLOOR_MIN_AREA_M2), None)
    if floor is None:
        notes.append("no floor-like layer (thin prims of %g m2 together) found: the lowest bound "
                     "is taken as the floor" % FLOOR_MIN_AREA_M2)
        return None, [], min(o["min"][2] for o in objs), objs, notes, layers
    members = floor["members"]
    floor_z = max(members, key=lambda o: (_area(o), o["max"][2]))["max"][2]
    notes.append("floor: %d prims, tops at z %g..%g, %.1f m2" % (
        len(members), _r4(floor["top_min"]), _r4(floor["top_max"]), floor["area"]))
    return floor, members, floor_z, members, notes, layers


def _overlap(a, b):
    """Overlap area of two (x0, y0, x1, y1) boxes (0 when they only touch)."""
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    return w * h if w > 1e-6 and h > 1e-6 else 0.0


def _area(o):
    return (o["max"][0] - o["min"][0]) * (o["max"][1] - o["min"][1])


def floor_layers(objects: list[dict]) -> list[dict]:
    """The thin prims of objects (at most FLOOR_MAX_THICK_M thick) in layers by their top, lowest
    first: a layer takes every thin prim whose top lies within FLOOR_TOP_TOL_M above the layer's
    lowest top (so a floor of tiles is one layer). [{"top_min", "top_max", "area" (the members'
    summed footprint, m2), "members"}] (pure)."""
    thin = sorted((o for o in objects if o["max"][2] - o["min"][2] <= FLOOR_MAX_THICK_M),
                  key=lambda o: (o["max"][2], o["path"]))
    layers = []
    for o in thin:
        top = o["max"][2]
        if not layers or top - layers[-1]["top_min"] > FLOOR_TOP_TOL_M:
            layers.append({"top_min": top, "top_max": top, "area": 0.0, "members": []})
        layer = layers[-1]
        layer["top_max"] = max(layer["top_max"], top)
        layer["area"] += _area(o)
        layer["members"].append(o)
    return layers


def _gap(near, far, lo_a, hi_a, lo_b, hi_b):
    """far - near when the spans [lo_a, hi_a] and [lo_b, hi_b] overlap, else None."""
    if min(hi_a, hi_b) - max(lo_a, lo_b) <= 1e-6:
        return None
    return far - near


def wall_gaps(window, structural) -> dict:
    """{"west", "east", "south", "north"}: the gap (m) from each edge of a window (x0, y0, x1, y1)
    to the nearest structural box (x0, y0, x1, y1) beyond it that overlaps the window's span
    along that edge; None when there is none (pure)."""
    x0, y0, x1, y1 = window
    sides = {"west": [], "east": [], "south": [], "north": []}
    for b in structural:
        if b[2] <= x0 + 1e-9:
            sides["west"].append(_gap(b[2], x0, b[1], b[3], y0, y1))
        if b[0] >= x1 - 1e-9:
            sides["east"].append(_gap(x1, b[0], b[1], b[3], y0, y1))
        if b[3] <= y0 + 1e-9:
            sides["south"].append(_gap(b[3], y0, b[0], b[2], x0, x1))
        if b[1] >= y1 - 1e-9:
            sides["north"].append(_gap(y1, b[1], b[0], b[2], x0, x1))
    return {k: (_r4(min(g for g in v if g is not None)) if any(g is not None for g in v) else None)
            for k, v in sides.items()}


def plan_placement(objects: list[dict], area: tuple[float, float] | None = None, *,
                   step: float = WINDOW_STEP_M, margin: float = AREA_MARGIN_M) -> dict | None:
    """Where the 12 x 10 m area goes inside an environment asset (pure).

    objects: [{"path", "min": [x, y, z], "max": [x, y, z]}, ...] (collect_objects: prim paths
    relative to the reference, world bounds with the reference at the origin), each with an
    optional "band": its footprint inside the clear band ([[x0, y0], [x1, y1]]; None: measured,
    nothing there, so the object is overhead at most). An obstacle's footprint (overlaps, the
    edge rule, walls_m, the map) is its band when given, else its bounding box; its height (the
    tall rule) is always the bounding box's.
    The floor is the LOWEST layer of thin prims (floor_layers) whose summed footprint reaches
    FLOOR_MIN_AREA_M2: a ceiling, ceiling tiles or a mezzanine above it never count, a floor of
    tiles does. floor_z is the top of that layer's largest member, its members' union the usable
    extent, and its members are never obstacles. Without such a layer the lowest bound is the
    floor and every object makes the extent. The notes name the floor layer and every further
    large thin layer (an outdoor ground below the hall's floor would be taken as the floor: the
    notes show it, and ENV_PLACEMENT then fixes the placement by hand).
    Obstacles reach into CLEAR_BAND_M above the floor. One is structural (never removed) when it
    is taller than OBJECT_MAX_H_M or comes within PERIMETER_TOL_M of the extent's outline (walls
    and what stands at them), else movable, whatever its length (a long shelf row inside the hall
    may go). Prims entirely above the band are overhead (ceilings, roofs, lamps, a mezzanine):
    neither floor nor obstacle.
    Every window position (x0, y0) on a `step` grid inside the extent is scored: no structural
    obstacle within `margin` of the area, then the fewest movable obstacles there, then the least
    overlap, then the nearest to the extent's centre (ties: smallest x0, y0).
    Returns {"offset": [-x0, -y0, -floor_z], "window": [x0, y0, x0 + W, y0 + H], "floor_z",
    "extent", "deactivate" (sorted paths of the movable obstacles of the window), "obstacles"
    ([{"path", "min", "max", "kind"}]), "overhead" ([{"path", "min", "max"}]), "clear_height_m"
    (from the floor to the lowest overhead prim over the window; None: nothing overhead),
    "walls_m" (wall_gaps of the window: the camera presets' eyes can be checked against them,
    eye_notes), "notes"}, or None when no window fits."""
    w, h = area if area is not None else (float(amr_sim.WORLD_W), float(amr_sim.WORLD_H))
    objs = []
    for o in objects:
        lo, hi = [float(v) for v in o["min"]], [float(v) for v in o["max"]]
        if not all(math.isfinite(v) for v in lo + hi) or any(a > b for a, b in zip(lo, hi)):
            continue
        rec = {"path": o["path"], "min": lo, "max": hi}
        if "band" in o:
            rec["band"] = _band_or_none(o["band"])
        objs.append(rec)
    if not objs:
        return None
    floor, floor_members, floor_z, base, notes, layers = placement_floor(objs)
    ext = [min(o["min"][0] for o in base), min(o["min"][1] for o in base),
           max(o["max"][0] for o in base), max(o["max"][1] for o in base)]
    floor_paths = {o["path"] for o in floor_members}
    lo_z, hi_z = floor_z + CLEAR_BAND_M[0], floor_z + CLEAR_BAND_M[1]
    for L in layers:
        if L is not floor and L["area"] >= FLOOR_MIN_AREA_M2 and L["top_min"] > floor_z:
            where = ("overhead (a ceiling, roof or mezzanine)" if all(
                o["min"][2] >= hi_z for o in L["members"]) else "in the clear band (obstacles)")
            notes.append("a further thin layer at z %g (%d prims, %.1f m2): %s"
                         % (_r4(L["top_min"]), len(L["members"]), L["area"], where))
    obstacles, overhead = [], []
    for o in objs:
        if o["path"] in floor_paths or o["max"][2] <= lo_z:
            continue
        if o["min"][2] >= hi_z:
            overhead.append(o)
            continue
        if "band" in o and o["band"] is None:     # measured: no geometry inside the band
            if o["max"][2] > hi_z:
                overhead.append(o)
            continue
        f = _foot(o)
        tall = o["max"][2] - o["min"][2] > OBJECT_MAX_H_M
        edge = (f[0] <= ext[0] + PERIMETER_TOL_M or f[2] >= ext[2] - PERIMETER_TOL_M
                or f[1] <= ext[1] + PERIMETER_TOL_M or f[3] >= ext[3] - PERIMETER_TOL_M)
        obstacles.append(dict(o, kind="structural" if tall or edge else "movable"))
    structural = [_foot(o) for o in obstacles if o["kind"] == "structural"]
    movable = [(o["path"], _foot(o)) for o in obstacles if o["kind"] == "movable"]
    nx = int(math.floor((ext[2] - ext[0] - w) / step + 1e-9))
    ny = int(math.floor((ext[3] - ext[1] - h) / step + 1e-9))
    if nx < 0 or ny < 0:
        return None
    cx, cy = (ext[0] + ext[2]) / 2.0, (ext[1] + ext[3]) / 2.0
    best = None
    for i in range(nx + 1):
        x0 = ext[0] + i * step
        for j in range(ny + 1):
            y0 = ext[1] + j * step
            win = (x0 - margin, y0 - margin, x0 + w + margin, y0 + h + margin)
            if any(_overlap(win, s) > 0 for s in structural):
                continue
            hits = [(p, _overlap(win, b)) for p, b in movable]
            hits = [(p, a) for p, a in hits if a > 0]
            key = (len(hits), round(sum(a for _p, a in hits), 6),
                   round(math.hypot(x0 + w / 2 - cx, y0 + h / 2 - cy), 6), round(x0, 6), round(y0, 6))
            if best is None or key < best[0]:
                best = (key, x0, y0, sorted(p for p, _a in hits))
    if best is None:
        return None
    _key, x0, y0, hits = best
    window = (x0, y0, x0 + w, y0 + h)
    above = [o["min"][2] - floor_z for o in overhead if _overlap(window, _box(o)) > 0]
    clear = _r4(min(above)) if above else None
    if clear is not None:
        notes.append("clear height over the area: %g m" % clear)
    return {"offset": [_r4(-x0), _r4(-y0), _r4(-floor_z)],
            "window": [_r4(v) for v in window],
            "floor_z": _r4(floor_z), "extent": [_r4(v) for v in ext],
            "deactivate": hits, "obstacles": obstacles, "overhead": overhead,
            "clear_height_m": clear, "walls_m": wall_gaps(window, structural), "notes": notes}


def eye_notes(plan: dict, eye) -> list[str]:
    """What a camera eye of the area frame (x, y on the area, z above the floor) runs into in a
    plan_placement result (pure): "outside the floor" (beyond the floor's extent), "in or behind
    the <side> wall" (past the nearest structural obstacle on that side, walls_m), "at or above
    the clear height" (clear_height_m). [] when none applies."""
    x, y, z = (float(v) for v in eye)
    win, ext, walls = plan["window"], plan["extent"], plan["walls_m"]
    out = []
    ax, ay = x + win[0], y + win[1]
    if not (ext[0] <= ax <= ext[2] and ext[1] <= ay <= ext[3]):
        out.append("outside the floor")
    width, depth = win[2] - win[0], win[3] - win[1]
    for side, beyond in (("west", -x), ("east", x - width), ("south", -y), ("north", y - depth)):
        if walls.get(side) is not None and beyond >= walls[side]:
            out.append("in or behind the %s wall (%g m beyond the area, the wall at %g m)"
                       % (side, _r4(beyond), walls[side]))
    if plan.get("clear_height_m") is not None and z >= plan["clear_height_m"]:
        out.append("at or above the clear height (%g m)" % plan["clear_height_m"])
    return out


def occupancy_map(plan: dict, cell: float = OCCUPANCY_CELL_M) -> list[str]:
    """A text map of a plan_placement result over its extent (north up): '#' structural,
    'X' movable obstacle to deactivate (inside the area), 'o' movable outside it, ':' free inside
    the area, '.' free outside it. A cell shows an obstacle that overlaps it (so a thin wall
    shows); a cell is inside the area when its centre is. The last line is the legend."""
    ext, win = plan["extent"], plan["window"]
    nx = max(1, int(math.ceil((ext[2] - ext[0]) / cell)))
    ny = max(1, int(math.ceil((ext[3] - ext[1]) / cell)))
    boxes = [(o["kind"], _foot(o)) for o in plan["obstacles"]]
    rows = []
    for j in reversed(range(ny)):
        y0 = ext[1] + j * cell
        y = y0 + cell / 2
        line = []
        for i in range(nx):
            x0 = ext[0] + i * cell
            x = x0 + cell / 2
            inside = win[0] <= x <= win[2] and win[1] <= y <= win[3]
            kinds = {k for k, b in boxes if _overlap((x0, y0, x0 + cell, y0 + cell), b) > 0}
            if "structural" in kinds:
                line.append("#")
            elif "movable" in kinds:
                line.append("X" if inside else "o")
            else:
                line.append(":" if inside else ".")
        rows.append("".join(line))
    rows.append("legend: # structural, X movable in the area (deactivated), o movable outside, "
                ": free area, . free; cell %g m, north up" % cell)
    return rows


def device_is(text, want: str) -> bool:
    """True when a device string names `want` ("cpu", "cpu:0", ...)."""
    # G1 check: str(SimulationManager.get_device()) of a CPU simulation is "cpu" (a warp device
    # alias); smoke_g1 'physics' reports the string as read.
    s = str(text).strip().lower()
    return s == want or s.startswith(want + ":")


def judge_physics(facts: dict) -> None:
    """wire.ExitError(wire.EXIT_SETUP) unless the physics facts are as configured:
    steps_per_second == wire.PHYSICS_STEPS_PER_S, dt within 1e-9 of wire.PHYSICS_DT, the device
    names wire.PHYSICS_DEVICE."""
    problems = []
    sps = facts.get("steps_per_second")
    if isinstance(sps, bool) or sps != wire.PHYSICS_STEPS_PER_S:
        problems.append("steps per second %r, not %d" % (sps, wire.PHYSICS_STEPS_PER_S))
    dt = facts.get("dt")
    if isinstance(dt, bool) or not isinstance(dt, (int, float)) or not math.isfinite(dt) \
            or abs(dt - wire.PHYSICS_DT) > 1e-9:
        problems.append("dt %r, not %g" % (dt, wire.PHYSICS_DT))
    if not device_is(facts.get("device"), wire.PHYSICS_DEVICE):
        problems.append("device %r, not %s" % (facts.get("device"), wire.PHYSICS_DEVICE))
    if problems:
        raise wire.ExitError(wire.EXIT_SETUP, "physics not as configured (scene %s): %s"
                             % (facts.get("scene"), "; ".join(problems)))


def describe(h: SceneHandles) -> dict:
    """For meta.json "scene", "assets", "asset_root" and the isaac block: {"env", "offset",
    "deactivated", "colliders_disabled", "physics_scene", "deactivated_scenes", "robot",
    "robot_mode", "robot_asset", "robot_license_sha256", "footprint_half_m", "wheel_geometry",
    "camera", "assets", "asset_root"}, then "bodies_disabled", "placement_source", "robot_z",
    "hidden", "robot_physics_disabled", "robot_tuning" and "physx_robot" (our articulated
    primitive robot's switches, else None). JSON-serialisable."""
    robot_asset = wire.ROBOT_ASSETS.get(h.robot)
    lic = None
    for a in h.assets:
        if a.get("role") == "robot":
            lic = a.get("license_sha256")
    return {"env": h.env, "offset": [float(v) for v in h.offset],
            "deactivated": list(h.deactivated), "colliders_disabled": list(h.colliders_disabled),
            "physics_scene": h.physics_scene, "deactivated_scenes": list(h.deactivated_scenes),
            "robot": h.robot, "robot_mode": h.robot_mode, "robot_asset": robot_asset,
            "robot_license_sha256": lic,
            "footprint_half_m": [float(v) for v in h.footprint_half_m],
            "wheel_geometry": dict(h.wheel_geometry) if h.wheel_geometry else None,
            "camera": h.camera, "assets": [dict(a) for a in h.assets], "asset_root": h.asset_root,
            "bodies_disabled": list(h.bodies_disabled), "placement_source": h.placement_source,
            "robot_z": float(h.robot_z), "hidden": list(h.hidden),
            "robot_physics_disabled": list(h.robot_physics_disabled),
            "robot_tuning": dict(h.robot_tuning) if h.robot_tuning is not None else None,
            "physx_robot": dict(h.physx_robot) if h.physx_robot is not None else None}


def join_url(root: str, rel: str) -> str:
    """root + rel with exactly one '/' between them."""
    return root.rstrip("/") + "/" + rel.lstrip("/")


def asset_root() -> str:
    """The asset root (see the module docstring), without a trailing '/'.
    wire.ExitError(wire.EXIT_SETUP) when Isaac finds none."""
    env = os.environ.get(wire.ENV_ASSET_ROOT, "").strip()
    if env:
        return env.rstrip("/")
    try:
        from isaacsim.storage.native import get_assets_root_path
        root = get_assets_root_path()
    except Exception as e:      # ImportError outside the container; RuntimeError when not found
        raise wire.ExitError(wire.EXIT_SETUP, "no Isaac asset root (set %s, or check the "
                             "network): %s" % (wire.ENV_ASSET_ROOT, e)) from None
    if not root:
        raise wire.ExitError(wire.EXIT_SETUP, "no Isaac asset root (set %s)" % wire.ENV_ASSET_ROOT)
    return str(root).rstrip("/")


def _is_remote(url):
    return "://" in url and not url.startswith("file:")


def _read_bytes(url):
    """The bytes at a local path or URL; None when there is no such file. OSError otherwise."""
    if not _is_remote(url):
        path = url[len("file:"):] if url.startswith("file:") else url
        if path.startswith("//"):
            path = path[2:]
        try:
            with open(path, "rb") as f:
                return f.read()
        except FileNotFoundError:
            return None
    import omni.client
    ret = omni.client.read_file(url)
    # G1 check: read_file returns (result, version, content) or (result, content); the content
    # is read through memoryview, and the Result names below are the client library's.
    result, content = ret[0], ret[-1]
    token = str(getattr(result, "name", result)).split(".")[-1].upper()
    if token in ("OK", "OK_LATEST"):
        return memoryview(content).tobytes()
    # A missing object on the S3-hosted asset root answers access denied, not "not found".
    if token in ("ERROR_NOT_FOUND", "ERROR_ACCESS_DENIED"):
        return None
    raise OSError("reading %s: %s" % (url, token))


def read_license(folder: str) -> dict | None:
    """The LICENSE file of a folder (local path or URL): {"file", "sha256", "bytes",
    "expected"} (expected: sha256 and size match wire.EXPECTED_ASSET_LICENSE), or None when the
    folder has none (LICENSE_NAMES are tried in order). OSError when a read fails otherwise."""
    for name in LICENSE_NAMES:
        url = join_url(folder, name)
        data = _read_bytes(url)
        if data is not None:
            sha = hashlib.sha256(data).hexdigest()
            exp = wire.EXPECTED_ASSET_LICENSE
            return {"file": url, "sha256": sha, "bytes": len(data),
                    "expected": sha.startswith(exp["sha256_prefix"]) and len(data) == exp["bytes"]}
    return None


def license_sha256(asset_path: str) -> str | None:
    """sha256 hex of the LICENSE file in the asset's folder, read through the asset root
    (omni.client; a local root with plain file reads), or None when there is none.
    wire.EXPECTED_ASSET_LICENSE is what bring-up expects. OSError when a read fails otherwise;
    wire.ExitError(EXIT_SETUP) without an asset root."""
    url = join_url(asset_root(), asset_path)
    lic = read_license(url.rsplit("/", 1)[0])
    return lic["sha256"] if lic else None


def wait_for_stage(app_utils, stage_utils, timeout_s: float = STAGE_LOAD_TIMEOUT_S,
                   clock=time.monotonic) -> int:
    """App updates until stage_utils.is_stage_loading() is False (at least one); returns how
    many. wire.ExitError(EXIT_SETUP) after timeout_s of the given clock."""
    t0 = clock()
    app_utils.update_app()
    n = 1
    while stage_utils.is_stage_loading():
        if clock() - t0 > timeout_s:
            raise wire.ExitError(wire.EXIT_SETUP, "the stage was still loading after %g s" % timeout_s)
        app_utils.update_app()
        n += 1
    return n


# =============================================================================== USD helpers
class _GeomBounds:
    """World bounds computed from the geometry itself (Isaac-only).

    UsdGeom.BBoxCache trusts each gprim's authored `extent` (and, with useExtentsHint, a model's
    `extentsHint`). Some Isaac 6.2 assets author extents far from their geometry: G1 found
    DifferentialBase's Cube (size 0.01, scale 50) with extent +-0.25 and its wheel Spheres
    (radius 0.005, scale 100) with extent +-0.5, so BBoxCache gave the robot +-50 m and the
    robot was posed 50 m above the floor. Here every visible Boundable of default or render
    purpose (a guide collider is left out, as BBoxCache with these purposes does) contributes
    UsdGeom.Boundable.ComputeExtentFromPlugins (from points, size, radius, ...) taken through
    its local-to-world transform; the authored extent is used only where no plugin computes
    one. Each prim's box is memoised, so collect_objects' nested walks stay linear."""

    def __init__(self):
        from pxr import Usd, UsdGeom
        self.time = Usd.TimeCode.Default()
        self.xforms = UsdGeom.XformCache(self.time)
        self.purposes = (UsdGeom.Tokens.default_, UsdGeom.Tokens.render)
        self._boxes = {}

    def _box(self, prim):
        """The world-aligned (lo, hi) of one Boundable prim, or None (no extent)."""
        from pxr import Gf, UsdGeom
        key = str(prim.GetPath())
        if key in self._boxes:
            return self._boxes[key]
        boundable = UsdGeom.Boundable(prim)
        ext = UsdGeom.Boundable.ComputeExtentFromPlugins(boundable, self.time)
        if ext is None or len(ext) != 2:
            ext = boundable.GetExtentAttr().Get(self.time)
        box = None
        if ext is not None and len(ext) == 2:
            local = Gf.Range3d(Gf.Vec3d(*ext[0]), Gf.Vec3d(*ext[1]))
            rng = Gf.BBox3d(local, self.xforms.GetLocalToWorldTransform(prim)).ComputeAlignedRange()
            if not rng.IsEmpty():
                lo, hi = rng.GetMin(), rng.GetMax()
                box = ([lo[0], lo[1], lo[2]], [hi[0], hi[1], hi[2]])
        self._boxes[key] = box
        return box

    def range(self, prim):
        """(lo, hi) world bounds of prim and everything below it (instance proxies included),
        or None when nothing there has geometry."""
        from pxr import Usd, UsdGeom
        lo, hi = [math.inf] * 3, [-math.inf] * 3
        found = False
        it = iter(Usd.PrimRange(prim, Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate)))
        for p in it:
            if p.IsA(UsdGeom.Imageable):
                img = UsdGeom.Imageable(p)
                if (img.ComputePurpose() not in self.purposes
                        or img.ComputeVisibility(self.time) == UsdGeom.Tokens.invisible):
                    it.PruneChildren()
                    continue
            if not p.IsA(UsdGeom.Boundable):
                continue
            if p.IsA(UsdGeom.PointInstancer):
                it.PruneChildren()      # its plugin extent covers the instances; the prototypes
                                        # below it sit at their own origins, not in the scene
            box = self._box(p)
            if box is None:
                continue
            found = True
            for i in range(3):
                lo[i] = min(lo[i], box[0][i])
                hi[i] = max(hi[i], box[1][i])
        return (lo, hi) if found else None

    def band(self, prim, z_lo: float, z_hi: float):
        """The xy footprint (x0, y0, x1, y1) of prim's geometry inside z_lo..z_hi (world), or None
        when none of it is there: a Mesh contributes the clip_band_xy of its world points; any
        other Boundable its world box, when that box reaches into the band. The same prims
        count as for range()."""
        from pxr import Gf, Usd, UsdGeom
        lo, hi = [math.inf] * 2, [-math.inf] * 2
        found = False
        it = iter(Usd.PrimRange(prim, Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate)))
        for p in it:
            if p.IsA(UsdGeom.Imageable):
                img = UsdGeom.Imageable(p)
                if (img.ComputePurpose() not in self.purposes
                        or img.ComputeVisibility(self.time) == UsdGeom.Tokens.invisible):
                    it.PruneChildren()
                    continue
            if not p.IsA(UsdGeom.Boundable):
                continue
            if p.IsA(UsdGeom.PointInstancer):
                it.PruneChildren()
            foot = None
            mesh = UsdGeom.Mesh(p) if p.IsA(UsdGeom.Mesh) else None
            points = mesh.GetPointsAttr().Get(self.time) if mesh else None
            if mesh and points:
                m = self.xforms.GetLocalToWorldTransform(p)
                world = [tuple(m.Transform(Gf.Vec3d(float(q[0]), float(q[1]), float(q[2]))))
                         for q in points]
                counts = mesh.GetFaceVertexCountsAttr().Get(self.time) or []
                indices = mesh.GetFaceVertexIndicesAttr().Get(self.time) or []
                foot = clip_band_xy(world, list(counts), list(indices), z_lo, z_hi)
            else:
                box = self._box(p)
                if box is not None and box[0][2] <= z_hi and box[1][2] >= z_lo:
                    foot = (box[0][0], box[0][1], box[1][0], box[1][1])
            if foot is None:
                continue
            found = True
            lo[0], lo[1] = min(lo[0], foot[0]), min(lo[1], foot[1])
            hi[0], hi[1] = max(hi[0], foot[2]), max(hi[1], foot[3])
        return (lo[0], lo[1], hi[0], hi[1]) if found else None


def _bbox_cache():
    return _GeomBounds()


def _range(cache, prim):
    return cache.range(prim)


def world_translation(stage, path: str) -> list[float]:
    """The world position of a prim's origin (Isaac-only)."""
    from pxr import Usd, UsdGeom
    m = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    t = m.ExtractTranslation()
    return [t[0], t[1], t[2]]


def world_bounds(stage, path: str) -> tuple[list[float], list[float]]:
    """(min, max) world bounds of a prim (default and render purposes), computed from the
    geometry (_GeomBounds), not from authored extents. wire.ExitError(9) when it has no
    geometry (Isaac-only)."""
    b = _range(_bbox_cache(), stage.GetPrimAtPath(path))
    if b is None:
        raise wire.ExitError(wire.EXIT_SETUP, "%s has no geometry (did the asset load?)" % path)
    return b


def collect_objects(stage, root_path: str) -> list[dict]:
    """The objects of a referenced environment for plan_placement: from the reference's children
    down, a prim is one object when it is an instance, has no children, fits OBJECT_MAX_M x
    OBJECT_MAX_H_M, or lies COLLECT_MAX_DEPTH deep; larger groups are descended into.
    [{"path" (relative to root_path), "min", "max", "instance"}] (Isaac-only)."""
    # G1 check: these size rules separate the warehouse's floor, walls and racks as expected
    # (smoke_g1 'occupancy' prints the map and the proposed placement).
    cache = _bbox_cache()
    out = []
    root = stage.GetPrimAtPath(root_path)
    prefix = root_path.rstrip("/") + "/"

    def visit(prim, depth):
        b = _range(cache, prim)
        if b is None:
            return
        lo, hi = b
        kids = list(prim.GetChildren())
        small = (max(hi[0] - lo[0], hi[1] - lo[1]) <= OBJECT_MAX_M and hi[2] - lo[2] <= OBJECT_MAX_H_M)
        if prim.IsInstance() or not kids or small or depth >= COLLECT_MAX_DEPTH:
            path = str(prim.GetPath())
            out.append({"path": path[len(prefix):] if path.startswith(prefix) else path,
                        "min": lo, "max": hi, "instance": bool(prim.IsInstance())})
            return
        for c in kids:
            visit(c, depth + 1)

    for child in root.GetChildren():
        visit(child, 1)
    if out:
        add_band_footprints(out, lambda o: stage.GetPrimAtPath(
            o["path"] if o["path"].startswith("/") else prefix + o["path"]), cache)
    return out


def band_candidates(objects: list[dict], z_lo: float, z_hi: float) -> list[dict]:
    """The objects whose clear-band footprint collect_objects measures (pure): those whose box
    reaches into z_lo..z_hi and that are wider than BAND_MIN_SPAN_M or taller than
    OBJECT_MAX_H_M; a smaller box is its own footprint."""
    return [o for o in objects
            if o["min"][2] <= z_hi and o["max"][2] >= z_lo
            and (max(o["max"][0] - o["min"][0], o["max"][1] - o["min"][1]) > BAND_MIN_SPAN_M
                 or o["max"][2] - o["min"][2] > OBJECT_MAX_H_M)]


def add_band_footprints(objects: list[dict], prim_of, cache) -> None:
    """Set "band" ([[x0, y0], [x1, y1]], or None for nothing inside the band) on each of
    band_candidates(objects), the band being CLEAR_BAND_M above the floor that placement_floor
    finds in these objects; prim_of(object) gives its prim, cache.band(prim, z_lo, z_hi) the
    footprint (Isaac-only through cache)."""
    _floor, _members, floor_z, _base, _notes, _layers = placement_floor(objects)
    z_lo, z_hi = floor_z + CLEAR_BAND_M[0], floor_z + CLEAR_BAND_M[1]
    for o in band_candidates(objects, z_lo, z_hi):
        foot = cache.band(prim_of(o), z_lo, z_hi)
        o["band"] = None if foot is None else [[foot[0], foot[1]], [foot[2], foot[3]]]


def collect_joints(stage, robot_path: str) -> list[dict]:
    """Every UsdPhysics joint under a robot (instance proxies included): {"name", "path", "type"
    ("revolute" | "prismatic" | "fixed" | the prim type), "body0", "body1", "child_name", "axis",
    "center", "size"} with the child link's bounds relative to the robot root (Isaac-only)."""
    from pxr import Usd, UsdPhysics
    cache = _bbox_cache()
    t = world_translation(stage, robot_path)
    out = []
    root = stage.GetPrimAtPath(robot_path)
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate)):
        if not prim.IsA(UsdPhysics.Joint):
            continue
        j = UsdPhysics.Joint(prim)
        if prim.IsA(UsdPhysics.RevoluteJoint):
            kind = "revolute"
        elif prim.IsA(UsdPhysics.PrismaticJoint):
            kind = "prismatic"
        elif prim.IsA(UsdPhysics.FixedJoint):
            kind = "fixed"
        else:
            kind = str(prim.GetTypeName())
        b0 = [str(p) for p in j.GetBody0Rel().GetTargets()]
        b1 = [str(p) for p in j.GetBody1Rel().GetTargets()]
        child = b1[0] if b1 else None
        center = size = None
        if child:
            cp = stage.GetPrimAtPath(child)
            b = _range(cache, cp) if cp else None
            if b is not None:
                lo, hi = b
                center = [round((lo[i] + hi[i]) / 2.0 - t[i], 4) for i in range(3)]
                size = [round(hi[i] - lo[i], 4) for i in range(3)]
        axis = None
        if kind == "revolute":
            axis = UsdPhysics.RevoluteJoint(prim).GetAxisAttr().Get()
        out.append({"name": prim.GetName(), "path": str(prim.GetPath()), "type": kind,
                    "body0": b0[0] if b0 else None, "body1": child,
                    "child_name": child.rsplit("/", 1)[-1] if child else None,
                    "axis": str(axis) if axis is not None else None,
                    "center": center, "size": size})
    return out


def editable_matches(stage, root_path: str, want) -> list:
    """The prims under root_path (instance proxies included) for which want(prim) is true, as
    editable prims: the instance root of every match inside an instance is made non-instanceable
    first (repeated for nested instancing). wire.ExitError(9) when that does not converge."""
    from pxr import Usd
    for _round in range(8):
        root = stage.GetPrimAtPath(root_path)
        if not root:
            return []
        hits = [p for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate))
                if want(p)]
        roots = set()
        for p in hits:
            if not p.IsInstanceProxy():
                continue
            q = p
            while q and q.IsInstanceProxy():
                q = q.GetParent()
            if not (q and q.IsInstance()):
                raise wire.ExitError(wire.EXIT_SETUP, "cannot edit %s: no instance root above it"
                                     % p.GetPath())
            roots.add(str(q.GetPath()))
        if not roots:
            return hits
        for path in sorted(roots):
            stage.GetPrimAtPath(path).SetInstanceable(False)
    raise wire.ExitError(wire.EXIT_SETUP, "instancing under %s is nested too deeply" % root_path)


def _disable_env_physics(stage, root_path):
    # G1 check: making an instance non-instanceable to edit its colliders keeps its look (the
    # occupancy stills) and the number of such instances stays small.
    from pxr import UsdPhysics
    hits = editable_matches(stage, root_path, lambda p: p.HasAPI(UsdPhysics.CollisionAPI)
                            or p.HasAPI(UsdPhysics.RigidBodyAPI))
    cols, bodies = [], []
    for p in hits:
        if p.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr(False)
            cols.append(str(p.GetPath()))
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
            bodies.append(str(p.GetPath()))
    return cols, bodies


def _disable_robot_physics(stage, root_path):
    """Kinematic robot: rigid bodies, joints and colliders off, the articulation root removed."""
    # G1 check: with these edits a playing timeline leaves the posed robot where it is
    # (smoke_g1 'kinematic': 100 render() calls, no drift of the root or any link).
    from pxr import UsdPhysics
    hits = editable_matches(stage, root_path, lambda p: p.HasAPI(UsdPhysics.RigidBodyAPI)
                            or p.HasAPI(UsdPhysics.CollisionAPI)
                            or p.HasAPI(UsdPhysics.ArticulationRootAPI)
                            or p.IsA(UsdPhysics.Joint))
    done = []
    for p in hits:
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
        if p.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr(False)
        if p.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(p).CreateJointEnabledAttr(False)
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            p.RemoveAPI(UsdPhysics.ArticulationRootAPI)
        done.append(str(p.GetPath()))
    return done


def _deactivate_physics_scenes(stage, roots):
    from pxr import UsdPhysics
    out = []
    for root_path in roots:
        if not stage.GetPrimAtPath(root_path):
            continue
        for p in editable_matches(stage, root_path, lambda q: q.IsA(UsdPhysics.Scene)):
            if p.IsValid() and p.IsActive():
                p.SetActive(False)
                out.append(str(p.GetPath()))
    return out


def _hide_logos(stage, root_path):
    from pxr import UsdGeom
    out = []
    for p in editable_matches(stage, root_path, lambda q: LOGO_WORD in q.GetName().lower()):
        if p.IsValid() and p.IsA(UsdGeom.Imageable):
            UsdGeom.Imageable(p).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
            out.append(str(p.GetPath()))
    return out


def _apply_offset(stage, path, offset):
    """Prepend our own translate op (xformOp:translate:rgOffset) to the reference prim, so the
    offset applies in world coordinates on top of the asset's own root transform."""
    from pxr import Gf, UsdGeom
    xf = UsdGeom.Xformable(stage.GetPrimAtPath(path))
    reset = xf.GetResetXformStack()
    ops = xf.GetOrderedXformOps()
    op = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "rgOffset")
    op.Set(Gf.Vec3d(*[float(v) for v in offset]))
    xf.SetXformOpOrder([op] + list(ops), reset)


def _license_or_log(url):
    try:
        lic = read_license(url.rsplit("/", 1)[0])
    except OSError as e:
        _log("LICENSE next to %s could not be read: %s" % (url, e))
        return None
    if lic is None:
        _log("no LICENSE next to %s" % url)
        return None
    if not lic["expected"]:
        _log("LICENSE next to %s is not the expected %s file (sha256 %s, %d bytes)"
             % (url, wire.EXPECTED_ASSET_LICENSE["name"], lic["sha256"], lic["bytes"]))
    return lic["sha256"]


def reference(stage_utils, url: str, path: str) -> None:
    """stage_utils.add_reference_to_stage(url, path); any failure there is a setup error
    (wire.ExitError(EXIT_SETUP)). Isaac-only."""
    try:
        stage_utils.add_reference_to_stage(url, path)
    except Exception as e:
        raise wire.ExitError(wire.EXIT_SETUP, "cannot reference %s at %s: %s: %s"
                             % (url, path, type(e).__name__, e)) from None


def check_loaded(stage, path: str, url: str) -> None:
    """wire.ExitError(EXIT_SETUP) unless the reference at `path` brought children (Isaac-only)."""
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid() or not list(prim.GetChildren()):
        raise wire.ExitError(wire.EXIT_SETUP, "the asset did not load: %s (at %s)" % (url, path))


def _add_env(h, stage, app_utils, stage_utils):
    rel = wire.ENV_ASSETS[h.env]
    url = join_url(h.asset_root, rel)
    # G1 check: the warehouse assets are authored in metres with Z up (smoke_g1 'occupancy'
    # reports each layer's metersPerUnit and upAxis); no unit correction is applied here.
    reference(stage_utils, url, wire.WAREHOUSE_PRIM)
    wait_for_stage(app_utils, stage_utils)
    check_loaded(stage, wire.WAREHOUSE_PRIM, url)
    placement = ENV_PLACEMENT.get(h.env)
    if placement is None:
        plan = plan_placement(collect_objects(stage, wire.WAREHOUSE_PRIM))
        if plan is None:
            raise wire.ExitError(wire.EXIT_SETUP, "no clear %g x %g m area found in %s"
                                 % (amr_sim.WORLD_W, amr_sim.WORLD_H, rel))
        placement = {"offset": plan["offset"], "deactivate": plan["deactivate"]}
        h.placement_source = "computed"
        _log("computed the placement of %s: offset %s, %d prims deactivated (fix it in "
             "scene_isaac.ENV_PLACEMENT after bring-up); %s" % (
                 h.env, plan["offset"], len(plan["deactivate"]), "; ".join(plan["notes"])))
    else:
        h.placement_source = "fixed"
    _apply_offset(stage, wire.WAREHOUSE_PRIM, placement["offset"])
    h.offset = [round(float(v), 4) for v in placement["offset"]]
    for rel_path in placement["deactivate"]:
        path = "%s/%s" % (wire.WAREHOUSE_PRIM, rel_path)
        prim = stage.GetPrimAtPath(path)
        if not prim:
            raise wire.ExitError(wire.EXIT_SETUP, "the %s placement names a prim that is not "
                                 "there: %s" % (h.env, path))
        if prim.IsInstanceProxy():      # collect_objects never descends into an instance
            raise wire.ExitError(wire.EXIT_SETUP, "the %s placement names a prim inside an "
                                 "instance: %s (name its instance root)" % (h.env, path))
        prim.SetActive(False)
        h.deactivated.append(path)
    h.colliders_disabled, h.bodies_disabled = _disable_env_physics(stage, wire.WAREHOUSE_PRIM)
    h.assets.append({"role": "env", "path": rel, "license_sha256": _license_or_log(url)})


def _add_lights(stage):
    """Lights for scenes without the warehouse (env "none"): a dome and a sun."""
    # G1 check: these intensities give a usable exposure in RaytracedLighting and
    # RealTimePathTracing (the env "none" stills of smoke_g1 'robot' and 'kinematic').
    from pxr import Gf, UsdGeom, UsdLux
    UsdGeom.Xform.Define(stage, "/World/Lights")
    UsdLux.DomeLight.Define(stage, "/World/Lights/Dome").CreateIntensityAttr(800.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(2500.0)
    sun.CreateAngleAttr(1.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(35.0, 0.0, 30.0))


def _add_robot(h, stage, app_utils, stage_utils):
    rel = wire.ROBOT_ASSETS[h.robot]
    if rel is not None:
        url = join_url(h.asset_root, rel)
        reference(stage_utils, url, wire.ROBOT_PRIM)
        wait_for_stage(app_utils, stage_utils)
        check_loaded(stage, wire.ROBOT_PRIM, url)
        if h.robot == "nova_carter":
            h.hidden = _hide_logos(stage, wire.ROBOT_PRIM)
            if not h.hidden:
                _log("no logo prim found under %s (G1: frame-check the robot)" % wire.ROBOT_PRIM)
    # G1 check: the asset's root prim carries no rotation, so its bounds relative to the root's
    # origin give the footprint and the height that puts the wheels on z = 0.
    t = world_translation(stage, wire.ROBOT_PRIM)
    lo, hi = world_bounds(stage, wire.ROBOT_PRIM)
    lo_rel, hi_rel = _sub(lo, t), _sub(hi, t)
    h.footprint_half_m = footprint_from_bounds(lo_rel, hi_rel)
    h.robot_z = round(-lo_rel[2], 4)
    if rel is not None:
        h.wheel_geometry = wheel_geometry_from(collect_joints(stage, wire.ROBOT_PRIM))
        if h.wheel_geometry is None:
            _log("the drive wheels of %s were not identified (G1: smoke_g1 'robot')" % h.robot)
        if h.robot_mode == "kinematic":
            h.robot_physics_disabled = _disable_robot_physics(stage, wire.ROBOT_PRIM)
        h.assets.append({"role": "robot", "path": rel, "license_sha256": _license_or_log(url)})
    elif h.robot_mode == "physx":           # our primitive robot, articulated by scene_own
        h.wheel_geometry = own_wheel_geometry(collect_joints(stage, wire.ROBOT_PRIM))
        h.robot_tuning = tune_own_articulation(h)
        _physx_views(h, stage)              # after the bounds and the joints: both skip an
                                            # invisible prim
    from isaacsim.core.experimental.prims import XformPrim
    # G1 check: reset_xform_op_properties keeps the world pose and leaves translate, orient and
    # scale; set_world_poses takes (N, 3) positions and (N, 4) wxyz orientations as lists.
    h._robot_view = XformPrim(wire.ROBOT_PRIM, reset_xform_op_properties=True)
    x0, y0, th0 = wire.ROBOT_START
    h._robot_view.set_world_poses(positions=[[x0, y0, h.robot_z]],
                                  orientations=[list(wire.yaw_to_quat_wxyz(th0))])


def _physx_views(h, stage):
    """The views update() writes for our articulated primitive robot (h.physx_robot; Isaac-only),
    made after its bounds and joints were read. Switch look "twin": wire.ROBOT_PRIM made
    invisible (its links still simulate), h.look_path = wire.LOOK_PRIM and h._look_view an
    XformPrim of it (reset_xform_op_properties=True) at wire.ROBOT_START, z 0. Switch flush
    "decor": h._flush_view an XformPrim of our Decor group (reset_xform_op_properties=True),
    never of the robot. The defaults (look "links", flush "off") make nothing."""
    s = h.physx_robot
    if s["look"] != "twin" and s["flush"] != "decor":
        return
    from isaacsim.core.experimental.prims import XformPrim
    if s["look"] == "twin":
        from pxr import UsdGeom
        UsdGeom.Imageable(stage.GetPrimAtPath(wire.ROBOT_PRIM)).CreateVisibilityAttr(
            UsdGeom.Tokens.invisible)
        h.look_path = wire.LOOK_PRIM
        h._look_view = XformPrim(wire.LOOK_PRIM, reset_xform_op_properties=True)
        x0, y0, th0 = wire.ROBOT_START
        h._look_view.set_world_poses(positions=[[x0, y0, 0.0]],
                                     orientations=[list(wire.yaw_to_quat_wxyz(th0))])
    if s["flush"] == "decor":
        h._flush_view = XformPrim(h.own.decor, reset_xform_op_properties=True)


def _add_camera(h, stage):
    # G1 check: RTX takes the USD camera's focal length and apertures in tenths of a scene unit,
    # as USD defines them, so CAMERA_LENS gives about 60 degrees across (the contact sheet).
    from pxr import Gf, UsdGeom
    cam = UsdGeom.Camera.Define(stage, h.camera_path)
    lens = scene_own.CAMERA_LENS
    w, hgt = h.res
    cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    cam.CreateFocalLengthAttr(float(lens["focal_length"]))
    cam.CreateHorizontalApertureAttr(float(lens["horizontal_aperture"]))
    cam.CreateVerticalApertureAttr(float(lens["horizontal_aperture"]) * hgt / w)
    cam.CreateClippingRangeAttr(Gf.Vec2f(*[float(v) for v in lens["clipping_range_m"]]))
    xf = UsdGeom.Xformable(cam)
    xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
    xf.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(1.0, 1.0, 1.0))
    x0, y0, th0 = wire.ROBOT_START
    eye, target = scene_own.camera_pose(h.camera, {"x": x0, "y": y0, "th": th0, "t": 0.0})
    write_camera_pose(stage, h.camera_path, eye, target)


def _add_robot_camera(h, stage):
    """The robot cameras (wire section 15: wire.CAM_FRONT and wire.CAM_SIDES), children of the
    robot prim so that they move with the robot: each lens at its mount above the floor (the
    robot prim sits h.robot_z up), looking along its yaw, pitched by its pitch; one lens for all
    (110 deg across), the vertical aperture from each camera's res_hw."""
    # Checked by smoke_cam (results/camera_smoke_2026-12-09.txt, PASS): a figure 5, 3, 1.5 and
    # 1.0 m ahead of the robot at wire.ROBOT_START, 3 m ahead of the robot moved 5 m and turned
    # 90 deg, and 2.0 m left, right and behind and 1.5 m left of it (the side and rear cameras)
    # gets a camera range (camgeom on the RGB and distance_to_image_plane depth) within 0.3 m of
    # the true range.
    from pxr import Gf, UsdGeom
    for c in (wire.CAM_FRONT,) + wire.CAM_SIDES:
        cam = UsdGeom.Camera.Define(stage, c.prim)
        hgt, w = c.res_hw
        cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
        cam.CreateFocalLengthAttr(wire.CAM_FOCAL_MM)
        cam.CreateHorizontalApertureAttr(wire.CAM_H_APERTURE_MM)
        cam.CreateVerticalApertureAttr(wire.CAM_H_APERTURE_MM * hgt / w)
        cam.CreateClippingRangeAttr(Gf.Vec2f(*wire.CAM_CLIP_M))
        x, y, z = c.mount
        eye = (x, y, z - h.robot_z)
        yaw, pitch = math.radians(c.yaw_deg), math.radians(c.pitch_deg)
        target = (x + math.cos(yaw) * math.cos(pitch), y + math.sin(yaw) * math.cos(pitch),
                  eye[2] + math.sin(pitch))
        xf = UsdGeom.Xformable(cam)
        xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*eye))
        xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(*look_at_wxyz(eye, target)))


def write_camera_pose(stage, camera_path: str, eye, target) -> None:
    """Pose a camera prim from eye and target through its translate and orient ops, written in
    the precision those ops have (the camera sensor may reset the op set to translate, orient,
    scale). An op order that does not start with translate, orient is replaced by our own
    translate:rgCam, orient:rgCam. Isaac-only (pxr)."""
    from pxr import Gf, UsdGeom
    w, x, y, z = look_at_wxyz(eye, target)
    prim = stage.GetPrimAtPath(camera_path)
    if not prim:
        raise wire.ExitError(wire.EXIT_SETUP, "camera prim %s is missing" % camera_path)
    xf = UsdGeom.Xformable(prim)
    T, O, S = UsdGeom.XformOp.TypeTranslate, UsdGeom.XformOp.TypeOrient, UsdGeom.XformOp.TypeScale
    ops = xf.GetOrderedXformOps()
    kinds = [op.GetOpType() for op in ops]
    if kinds[:2] != [T, O] or any(k not in (T, O, S) for k in kinds[2:]):
        xf.ClearXformOpOrder()
        ops = [xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "rgCam"),
               xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble, "rgCam")]
    t_op, o_op = ops[0], ops[1]
    P = UsdGeom.XformOp
    vec = {P.PrecisionDouble: Gf.Vec3d, P.PrecisionFloat: Gf.Vec3f, P.PrecisionHalf: Gf.Vec3h}
    quat = {P.PrecisionDouble: Gf.Quatd, P.PrecisionFloat: Gf.Quatf, P.PrecisionHalf: Gf.Quath}
    t_op.Set(vec[t_op.GetPrecision()](*[float(v) for v in eye]))
    o_op.Set(quat[o_op.GetPrecision()](w, x, y, z))


# =============================================================================== public API
def build(a, robot_mode: str | None = None) -> SceneHandles:
    """Build the stage for one process. Reads a.env, a.robot, a.camera, a.res (W, H) and, for the
    default robot_mode, a.plant_model ("physx" -> "physx", "legacy" -> "kinematic"); the mirror
    and the replay pass robot_mode="kinematic". Our primitive robot in robot_mode "physx" is
    articulated with the switches a.physx_robot (physx_switches_of; the defaults without it).
    Order: new stage; warehouse reference at wire.WAREHOUSE_PRIM with the offset, deactivations
    and colliders off (env "none": nothing); scene_own.build(...) under wire.OWN_PRIM; the robot
    at wire.ROBOT_PRIM at wire.ROBOT_START (orientation wire.yaw_to_quat_wxyz; kinematic: physics
    disabled); every UsdPhysics.Scene under the references deactivated; robot_mode "physx": the
    physics scene wire.PHYSICS_SCENE_PRIM with wire.PHYSICS_STEPS_PER_S steps per second; the
    camera prim wire.CAMERA_PRIM at preset a.camera; app updates while the stage loads. It does
    NOT play the timeline (the caller runs app_utils.play(commit=True) next) and does not call
    SimulationManager.setup_simulation (the runner does, physx only). Env "none" gets our
    visual floor and two lights instead of the warehouse. The robot cameras (section 11 of
    CONTRACT.md): a.people_look (default capsule) is the people's look, and a.range_source
    shadow or camera (default truth: none) adds the four robot cameras under the robot prim.
    ValueError for bad arguments (nothing imported yet); wire.ExitError(EXIT_SETUP) for setup
    failures (see the module docstring), and for any other exception of the Isaac or USD calls
    (its traceback goes to stderr first)."""
    robot_mode = resolve_robot_mode(a, robot_mode)
    env, robot, camera, res = validate_args(a, robot_mode)
    switches = physx_switches_of(a, robot, robot_mode)
    look = getattr(a, "people_look", "capsule")
    robot_cam = getattr(a, "range_source", "truth") != "truth"
    try:
        return _build(env, robot, robot_mode, camera, res, switches, look, robot_cam)
    except wire.ExitError:
        raise
    except Exception as e:      # an Isaac or USD call failed: a setup failure, not exit 1
        _log("the stage could not be built:\n%s" % traceback.format_exc().rstrip())
        raise wire.ExitError(wire.EXIT_SETUP, "the stage could not be built: %s: %s"
                             % (type(e).__name__, e)) from e


def _build(env, robot, robot_mode, camera, res, switches=None, look="capsule", robot_cam=False):
    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    from pxr import UsdGeom
    # G1 check: create_new_stage() makes the stage current, so add_reference_to_stage and
    # XformPrim act on it; app updates while is_stage_loading() finish the asset loads.
    h = SceneHandles()
    h.env, h.robot, h.robot_mode, h.camera, h.res = env, robot, robot_mode, camera, res
    h.physx_robot = None if switches is None else dict(switches)
    stage = stage_utils.create_new_stage()
    h.stage = stage
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, wire.WORLD_PRIM).GetPrim())
    if env != "none" or wire.ROBOT_ASSETS[robot] is not None:
        h.asset_root = asset_root()
    if env != "none":
        _add_env(h, stage, app_utils, stage_utils)
    looks = {} if look == "capsule" else {"look": look}     # the default call as before
    h.own = scene_own.build(stage, wire.OWN_PRIM, scenario=None, robot=robot,
                            articulated=switches is not None, switches=switches, **looks)
    if env == "none":
        scene_own.build_floor(stage, wire.OWN_PRIM, h.own)
        _add_lights(stage)
    _add_robot(h, stage, app_utils, stage_utils)
    h.deactivated_scenes = _deactivate_physics_scenes(stage, (wire.WAREHOUSE_PRIM, wire.ROBOT_PRIM))
    if robot_mode == "physx":
        h.physics_scene = make_physics_scene(stage)
    _add_camera(h, stage)
    if robot_cam:
        _add_robot_camera(h, stage)
    wait_for_stage(app_utils, stage_utils)
    for _ in range(SETTLE_UPDATES):
        app_utils.update_app()
    return h


def tune_own_articulation(h) -> dict:
    """The PhysX settings of our articulated primitive robot that UsdPhysics has no attribute
    for, through the Isaac Sim 6.2 wrappers on the USD backend, before play: the caster
    material's friction combine mode (RigidBodyMaterial.set_combine_modes: switch combine,
    default "min", so the frictionless casters stay frictionless against the ground's average)
    and the articulation's sleep threshold (set_sleep_thresholds of an Articulation on the
    articulation root: 0, it never sleeps; PhysxArticulationAPI is applied to the wrapped prims
    first, apply_physx_articulation_api), as scene_own.robot_articulation(h.physx_robot)
    gives them. Returns {"caster_combine_modes": get_combine_modes() as read back,
    "sleep_threshold": the value set} or, for a call that failed, "<key>_error": the robot still
    drives (its casters clear the floor; a velocity target wakes a sleeping articulation), so a
    failure is noted on stderr, not raised. Isaac-only."""
    spec = scene_own.robot_articulation(h.physx_robot)
    out = {}
    try:
        from isaacsim.core.experimental.materials import RigidBodyMaterial
        # G1 check: RigidBodyMaterial wraps the material prim scene_own authored and its
        # set_combine_modes(frictions=[...]) is accepted before play (6.2 API).
        mat = RigidBodyMaterial(h.own.robot_materials["caster"])
        mat.set_combine_modes(frictions=[spec["materials"]["caster"]["combine"]])
        out["caster_combine_modes"] = [list(m) for m in mat.get_combine_modes()]
    except Exception as e:      # noqa: BLE001 - noted, recorded, not raised (see above)
        out["caster_combine_modes_error"] = "%s: %s" % (type(e).__name__, e)
        _log("the caster material's friction combine mode was not set: %s"
             % out["caster_combine_modes_error"])
    try:
        from isaacsim.core.experimental.prims import Articulation
        # G1 check: Articulation(<the articulation root>) wraps the articulation before play (as
        # smoke 'robot' did for the assets' DOF names) and set_sleep_thresholds is a USD write.
        # G1b check (12-06): that write is prim.GetAttribute("physxArticulation:sleepThreshold")
        # .Set(...), an attribute only an applied PhysxArticulationAPI defines; scene_own does not
        # author it, so it is applied here first (apply_physx_articulation_api).
        art = Articulation(h.own.robot_root)
        for prim in art.prims:
            if apply_physx_articulation_api(prim):
                _log("applied %s to %s" % (PHYSX_ARTICULATION_API, prim.GetPath()))
        art.set_sleep_thresholds([float(spec["sleep_threshold"])])
        out["sleep_threshold"] = float(spec["sleep_threshold"])
    except Exception as e:      # noqa: BLE001 - noted, recorded, not raised (see above)
        out["sleep_threshold_error"] = "%s: %s" % (type(e).__name__, e)
        _log("the articulation's sleep threshold was not set: %s" % out["sleep_threshold_error"])
    return out


PHYSX_ARTICULATION_API = "PhysxArticulationAPI"


def apply_physx_articulation_api(prim) -> bool:
    """PhysxArticulationAPI on `prim` (an articulation root, as Articulation(...).prims gives it)
    when the prim lacks it; True when applied here, False when it was there already. Isaac Sim
    6.2's Articulation.set_sleep_thresholds (usd backend) only does
    prim.GetAttribute("physxArticulation:sleepThreshold").Set(...), and without the applied schema
    that attribute has no type: on our authored robot the write raised "Empty typeName for
    <root>.physxArticulation:sleepThreshold" (G1b, 12-06). Same way as make_physics_scene:
    PhysxSchema's Apply when pxr has it, else the schema by name (prim.AddAppliedSchema), which is
    what Apply records in the prim's apiSchemas. Isaac-only."""
    if PHYSX_ARTICULATION_API in [str(s) for s in prim.GetAppliedSchemas()]:
        return False
    try:
        from pxr import PhysxSchema
        PhysxSchema.PhysxArticulationAPI.Apply(prim)
    except ImportError:
        prim.AddAppliedSchema(PHYSX_ARTICULATION_API)
    return True


PHYSX_SCENE_API = "PhysxSceneAPI"


def make_physics_scene(stage) -> str:
    """The physics scene of a physx process on `stage` (a Usd.Stage): PhysxScene(
    wire.PHYSICS_SCENE_PRIM), which creates the UsdPhysics.Scene prim, with the PhysxSceneAPI
    schema applied when the prim lacks it (the PhysxScene setters raise RuntimeError without it,
    and the 6.2 documentation does not say the constructor applies it), then
    wire.PHYSICS_STEPS_PER_S steps per second; returns its path. build() calls it for robot_mode
    "physx"; smoke_g1 for its stepping and kinematic checks. Isaac-only."""
    from isaacsim.core.simulation_manager import PhysxScene
    scene = PhysxScene(wire.PHYSICS_SCENE_PRIM)
    prim = stage.GetPrimAtPath(wire.PHYSICS_SCENE_PRIM)
    if not prim:
        raise wire.ExitError(wire.EXIT_SETUP, "PhysxScene(%s) made no prim on this stage"
                             % wire.PHYSICS_SCENE_PRIM)
    if PHYSX_SCENE_API not in [str(s) for s in prim.GetAppliedSchemas()]:
        # G1 check: PhysxSchema still ships with 6.2's USD; else the schema is added by name
        # (prim.AddAppliedSchema), which is what Apply records in the prim's apiSchemas.
        try:
            from pxr import PhysxSchema
            PhysxSchema.PhysxSceneAPI.Apply(prim)
        except ImportError:
            prim.AddAppliedSchema(PHYSX_SCENE_API)
        _log("applied %s to %s" % (PHYSX_SCENE_API, wire.PHYSICS_SCENE_PRIM))
    scene.set_steps_per_second(wire.PHYSICS_STEPS_PER_S)
    return wire.PHYSICS_SCENE_PRIM


def read_physics_facts(h: SceneHandles) -> dict | None:
    """The wire.PHYSICS_FACT_KEYS facts as read back (physx), without judging them; None for
    kinematic handles. wire.ExitError(EXIT_SETUP) when the scene prim is missing. smoke_g1
    reports these even when check_physics would refuse them."""
    if h.physics_scene is None:
        return None
    from pxr import UsdPhysics
    prim = h.stage.GetPrimAtPath(h.physics_scene) if h.stage is not None else None
    if not prim or not prim.IsA(UsdPhysics.Scene):
        raise wire.ExitError(wire.EXIT_SETUP, "the physics scene %s is missing" % h.physics_scene)
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager
    scene = PhysxScene(h.physics_scene)
    return {"scene": h.physics_scene, "steps_per_second": int(scene.get_steps_per_second()),
            "dt": float(scene.get_dt()), "device": str(SimulationManager.get_device()),
            "deactivated_scenes": list(h.deactivated_scenes)}


def check_physics(h: SceneHandles) -> dict:
    """After play, physx only: the wire.PHYSICS_FACT_KEYS facts: {"scene": h.physics_scene,
    "steps_per_second": PhysxScene(...).get_steps_per_second(), "dt": PhysxScene(...).get_dt(),
    "device": str(SimulationManager.get_device()), "deactivated_scenes": [...]}. Raises
    wire.ExitError(wire.EXIT_SETUP) unless steps_per_second == wire.PHYSICS_STEPS_PER_S, dt is
    within 1e-9 of wire.PHYSICS_DT and the device names wire.PHYSICS_DEVICE. The runner writes
    the result to meta.json "physics" and the isaac block; smoke_g1's 'physics' check reports it
    (and every physics scene path it found) without raising. Kinematic handles: None."""
    facts = read_physics_facts(h)
    if facts is None:
        return None
    judge_physics(facts)
    return facts


def update(h: SceneHandles, st: dict, *, robot: bool = True) -> None:
    """Pose the scene from a scene state (wire.SCENE_KEYS): scene_own.update(h.own, st); the robot
    prim at (x, y, th) when robot is True (kinematic modes; physx leaves it to physics); the
    follow camera (C2) eased towards scene_own.camera_pose("C2", st) on SIM time: with
    dt = st["t"] - (the previous update's t), alpha = 1 - exp(-dt / smoothing_s) (the C2 preset's
    smoothing_s); the first update, or a t that went back, snaps. So the same sequence of states
    gives the same framing live and offline. Then, for our articulated primitive robot, the
    views _physx_views made: the twin (look=twin) at (x, y, 0) with yaw th, and the Decor
    group's pose (x, y, 0) once more through its XformPrim (flush=decor). A physx robot's own
    prim is never written.
    ValueError (before anything is written) for robot=True on a physx robot, or for a state
    without the keys and values these need (x, y and th when robot is True or a view exists)."""
    if robot and h.robot_mode != "kinematic":
        raise ValueError("update(robot=True) poses the robot prim, which a %r robot does not "
                         "allow (physics moves it)" % (h.robot_mode,))
    scene_own.check_state(st)
    views = h._look_view is not None or h._flush_view is not None
    pose = None
    if robot or views:
        pose = [_finite(st.get("x"), "x"), _finite(st.get("y"), "y"), _finite(st.get("th"), "th")]
    follow = follow_step(h._follow, st) if h.camera == "C2" else None
    scene_own.update(h.own, st)
    if robot:
        h._robot_view.set_world_poses(positions=[[pose[0], pose[1], h.robot_z]],
                                      orientations=[list(wire.yaw_to_quat_wxyz(pose[2]))])
    if follow is not None:
        write_camera_pose(h.stage, h.camera_path, follow["eye"], follow["target"])
        h._follow = follow
    if h._look_view is not None:
        # G1 check: the twin's XformPrim write shows in the next render, as the kinematic robot's
        # did at G1 (smoke 'kinematic'), so the twin follows the physics read-back.
        h._look_view.set_world_poses(positions=[[pose[0], pose[1], 0.0]],
                                     orientations=[list(wire.yaw_to_quat_wxyz(pose[2]))])
    if h._flush_view is not None:
        # G1 check: an XformPrim write of the unchanged Decor pose makes the USD op writes before
        # it show in the next render (smoke 'kinematic' mannequin_flush), so the mannequins,
        # rings and halo move with the physx robot.
        h._flush_view.set_world_poses(positions=[[pose[0], pose[1], 0.0]])


def set_camera(h: SceneHandles, name: str, st: dict | None = None) -> None:
    """Move the recording camera to preset `name` (scene_own.camera_pose), at once. For C2 the
    next update() eases on from here when st carries a sim time t (else it snaps). ValueError
    for an unknown name or C2 without st."""
    eye, target = scene_own.camera_pose(name, st)
    write_camera_pose(h.stage, h.camera_path, eye, target)
    h.camera = name
    h._follow = None
    if name == "C2" and isinstance(st, dict) and "t" in st:
        h._follow = {"t": _finite(st["t"], "t"), "eye": eye, "target": target}


def set_camera_pose(h: SceneHandles, eye, target) -> None:
    """Move the recording camera to an explicit eye and target (world metres), at once: the
    contact sheet's candidate poses. h.camera becomes None, so update() leaves this pose alone.
    ValueError for non-finite values or eye == target."""
    eye, target = _vec3(eye, "eye"), _vec3(target, "target")
    look_at_wxyz(eye, target)            # ValueError for eye == target, before anything is written
    write_camera_pose(h.stage, h.camera_path, eye, target)
    h.camera = None
    h._follow = None
