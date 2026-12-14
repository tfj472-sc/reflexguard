"""Our own layer of the 3D scene (Apache-2.0, built at run time, no NVIDIA geometry): racks,
charging bay, floor tape, goal marker, range line, separation rings, gate halo, mannequins, the
scene_text billboard, the primitive robot, the ground collider, the camera presets and the
contact-sheet candidates (build group F5).

Two parts:
  - the LAYOUT (pure python: plain numbers, lists and dicts, JSON-serialisable): Mac-testable
    (tests/test_scene_layout.py). The 2D world frame is Isaac's world XY (Z up, metres): robot
    start wire.ROBOT_START, map amr_sim.WORLD_W x WORLD_H, racks at amr_sim.SHELVES (visual only),
    the charging bay = the spec's geofence keep_out box (rg_bridge.default_spec()), rings at
    wire.SEPARATION_RINGS_M (the spec's zone boundaries, as sim/render_html.py draws them),
    the billboard at amr_sim.SIGN with wire.SIGN_TEXT, textures from sim/isaac/assets
    (wire.TEXTURE_FILES, made by assets/make_textures.py). Every solid part is also given as a
    plain list (rack_parts, sign_parts, mannequin_parts, robot_parts, bay_parts, goal_parts,
    decor_parts), so the tests check the geometry itself: nothing of our layer stands in a path
    that the robot or a person of amr_sim uses (floor_parts, checked against every substep of
    amr_sim runs, where the people walk round a halted robot); the scene_text billboard hangs
    from a rack, above everyone's head.
  - the AUTHORING (pxr / Isaac Sim, inside build(), build_floor() and update() only):
    Isaac-only. Materials are UsdPreviewSurface (plain colours and our two textures); meshes are
    polygonal (subdivision "none"); every prim gets an authored extent.
Imports: the standard library, `from . import wire`, amr_sim and rg_bridge (constants, spec) at
module level; pxr (Usd, UsdGeom, UsdShade, UsdPhysics, Gf, Sdf, Vt) only inside build/update.
Never numpy at import time.

Prims (root = wire.OWN_PRIM unless build() is given another one):
  <root>/Ground      the one ground collider (invisible box, top at z = 0, friction material)
  <root>/Looks       materials
  <root>/Racks/RackN, <root>/Bay, <root>/Tape, <root>/Goal, <root>/RangeLine, <root>/Sign
  <root>/Decor       rings and halo, moved to the robot's (x, y) by update()
  wire.PEOPLE_PRIM/P0..P2   the mannequins
  wire.ROBOT_PRIM    our primitive robot (robot == "primitive" only)
  wire.LOOK_PRIM     its parts again, drawn instead of the articulated robot (switch look=twin)
update() writes only translate/rotate/scale values of ops it authored itself and visibility
attributes of its own prims; a toggle (ring, halo colour, billboard) is written only when it
changes.
"""
from __future__ import annotations

import copy
import math
import os
import re

import amr_sim
import rg_bridge as rg

from . import wire

ASSETS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets")
POSE_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,40}$")     # contact-sheet names (cli.parse_replay)

# Camera presets (eye and target in world metres). Starting values; the framing is chosen from
# the contact sheet (rg_isaac_replay.py --contact-sheet) at bring-up and then written here.
#   C1  fixed overview of the area from the south-east, below the lamps (live default)
#   C2  smoothed follow: offset behind and above the robot (smoothing in scene_isaac.update);
#       the target is look_ahead_m ahead of the robot at target_height_m
#   C3  top-down over the area's centre (image up = world +y, as in the 2D drawing); in the
#       warehouse its eye sees only the roof (below)
#   C4  eye level at the y = 2.8 m crossing of person 0's patrol, from 3 m south of the area
CAMERA_PRESETS = {
    # C1 (G2 prep, 2026-12-07): from the south-east, below the lamps. The G1 eye [-3, -4, 6] ->
    # [6, 5, 0] was at the warehouse's clear height (6.0 >= 5.83 m, the lamps' bottom) and
    # looked from the south-west: our racks (as solid boxes) hid the robot 36.7 % of all path
    # time, and rack 0 the whole kill (t 20.4-21.6 s, robot at (3.89, 4.96)). This eye is 3 m
    # south of the area and 2.5 m east of it, inside the east wall (3.11 m out): the racks hide
    # the robot 16.5 % of the time, 85 % of its deck shows at the kill, its box stays in frame
    # (at least 45 px from the edge at 720p), and 96.3 % of the floor is in frame (not the SE
    # and NE corners). The target keeps the 720p HUD off most of the sign (12 % covered; 38 %
    # with [7.25, 3.5, 0]) and the L1 labels off most of the bay (14 %). Computed from the 12-05
    # scene dump, not yet seen in a still: check it with a --poses contact sheet first.
    "C1": {"eye": [14.5, -3.0, 4.5], "target": [6.75, 3.75, 0.0]},
    "C2": {"offset_back_m": 3.0, "height_m": 2.2, "look_ahead_m": 1.5, "target_height_m": 0.3,
           "smoothing_s": 0.5},
    # C3 (G2 prep, 2026-12-07): values kept, but in the warehouse the roof tiles (z 9), the
    # trusses (z 6.01-9) and the lamp rows (bottom 5.83 m) hide the whole area from 16 m: its
    # 12-06 contact still shows only the roof. So G2 takes the geofence clip (REJECT/GEOFENCE,
    # t 5.5-6.4 s) from C1, which shows the robot there and all four corners of the bay. Env
    # "none" has no roof. The owner may still choose an oblique C3 below the lamps instead.
    "C3": {"eye": [6.0, 5.0, 16.0], "target": [6.0, 5.0, 0.0]},
    # C4 (G2 prep, 2026-12-07): still at eye level on the y = 2.8 m crossing, now from 3 m south
    # of the area. From [3, 1.2, 1.6] -> [7, 2.8, 1.0] only 62 % of the robot's deck showed at
    # the 5.5-6.5 s crossing (34 % in frame), and its box was fully in frame 22.3 % of all path
    # time. Here the robot is 100 % visible and in frame at the three crossings (5.5-6.5, 8.7-10
    # and 52-56 s), 100 % visible at the geofence REJECT and, through rack 0's open bottom shelf
    # level, at the kill (racks as built; 0 % if solid: the kill -9 shot stays on C1), fully in
    # frame 91.7 % of the time; our racks hide it 5.2 % as built (21.8 % if solid). C4_left no
    # longer falls in rack 0: 17 contact-sheet stills. Computed like C1, not yet seen in a still.
    "C4": {"eye": [4.5, -3.0, 1.6], "target": [6.5, 2.8, 1.0]},
}
# Further contact-sheet candidates with the eye inside the area and at most 7 m up, for a
# warehouse whose walls or roof hide C1's eye (2-4 m outside the area) or C3's (16 m up);
# scene_isaac.plan_placement reports the walls and the clear height of the area.
INSIDE_POSES = (("C1_in_sw", [0.4, 0.4, 5.0], [6.0, 5.0, 0.0]),
                ("C1_in_se", [11.6, 0.4, 5.0], [6.0, 5.0, 0.0]),
                ("C3_in_s", [6.0, 0.4, 7.0], [6.0, 5.5, 0.0]))
RACK_EYE_CLEAR_M = 0.3                  # a candidate eye this close to a rack's box is dropped
# The recording camera's lens (USD camera attributes; tenths of a scene unit for the apertures,
# as USD defines them). About 60 degrees horizontal field of view.
CAMERA_LENS = {"focal_length": 18.147, "horizontal_aperture": 20.955,
               "clipping_range_m": [0.05, 500.0]}
MANNEQUIN = {"body_radius_m": wire.PERSON_RADIUS_M, "body_height_m": 1.35, "head_radius_m": 0.12,
             "ring_radius_m": wire.MANNEQUIN_RING_M, "colour": "hi-vis yellow"}
HALO_RGB = {"green": (0.10, 0.75, 0.25), "amber": (0.95, 0.65, 0.05), "red": (0.90, 0.10, 0.10)}

# Our layer's dimensions (m).
RACK_HEIGHT_M = 1.8
RACK_POST_M = 0.06
RACK_SHELF_Z_M = (0.12, 0.76, 1.40)     # top of each shelf board
RACK_BOARD_M = 0.03
CARTON_M = (0.42, 0.30)                 # carton length along the rack, carton height
TAPE_MARGIN_M = 0.05
TAPE_WIDTH_M = 0.05
BAY_DASH_M = (0.20, 0.12, 0.05)         # dash, gap, width of the bay's dashed border
BAY_DECAL_OPACITY = 0.45                # G1 check: partial opacity renders translucent in
                                        # RaytracedLighting (else set 1.0: a painted zone)
BAY_TEXTURE_M = 1.4
SIGN_WIDTH_M, SIGN_HEIGHT_M = 1.6, 0.8  # 2:1 like the texture (make_textures.SIGN_SIZE)
SIGN_CENTRE_Z_M = 2.3                   # panel 1.9..2.7 m: robot and mannequins pass below
SIGN_YAW = -math.pi / 2                 # the panel faces -y: the robot's approach from the south
# The panel hangs from a beam cantilevered off a rack: above the rack's top, a mast continues the
# corner upright of rack SIGN_MOUNT_RACK nearest to the panel's west end, and the beam runs from
# the mast along the panel's top edge. Nothing of the sign comes down to the floor:
# amr_sim's people walk round a halted robot (amr_sim.Person.step), which in scene_text stands
# right under the panel, and over a long run their detours reach every floor spot near it.
SIGN_MOUNT_RACK = 0                     # amr_sim.SHELVES (2, 3)-(5, 4), its east end 0.2 m west
                                        # of the panel's west end
SIGN_MOUNT_MAX_M = (0.5, 0.06)          # the upright at most this far west of the panel's end,
                                        # and this far off its plane (the beam meets the plate)
SIGN_BEAM_M = 0.05                      # square section of the beam
RING_WIDTH_M = {"dim": 0.03, "on": 0.07}
HALO_RADII_M = (0.46, 0.52)
ANNULUS_SEGMENTS = 96
GROUND_SIZE_M = (60.0, 60.0, 1.0)
FLOOR_RECT_M = (-8.0, -8.0, 20.0, 18.0)  # the visual floor of env "none" (build_floor)
RANGE_LINE_Z_M = 0.15
RANGE_LINE_THICK_M = 0.025
# Heights of the flat floor parts (m), each above the ones it may overlap: tape 0.001, bay decal
# 0.002, bay border and mannequin rings 0.004, KEEP OUT texture 0.005, separation rings
# 0.006/0.007, halo 0.008, goal ring GOAL_Z_M (on top: the bay goal of scenario geofence lies on
# the KEEP OUT texture).
GOAL_Z_M = 0.009
GOAL_RING_M = (0.20, 0.25)              # inner and outer radius of the goal ring

# Ring colour classes, as sim/render_html.py (zcls of the speed limit inside the ring).
RING_RGB = {"mid": (0.95, 0.65, 0.05), "slow": (0.95, 0.40, 0.05), "stop": (0.92, 0.12, 0.12)}

# Materials: name -> rgb, emissive (x rgb), opacity, roughness, metallic, texture (key of
# wire.TEXTURE_FILES or None).
LOOKS = {
    "rack_post": ((0.16, 0.30, 0.55), 0.0, 1.0, 0.5, 0.3, None),
    "rack_beam": ((0.92, 0.45, 0.08), 0.0, 1.0, 0.5, 0.1, None),
    "carton": ((0.66, 0.49, 0.31), 0.0, 1.0, 0.9, 0.0, None),
    "bay_decal": ((0.85, 0.12, 0.12), 0.0, BAY_DECAL_OPACITY, 0.8, 0.0, None),
    "bay_border": ((0.85, 0.10, 0.10), 0.0, 1.0, 0.6, 0.0, None),
    "keep_out": ((1.0, 1.0, 1.0), 0.0, 1.0, 0.7, 0.0, "keep_out"),
    "charger": ((0.22, 0.24, 0.26), 0.0, 1.0, 0.5, 0.2, None),
    "charger_light": ((0.10, 0.85, 0.30), 2.0, 1.0, 0.4, 0.0, None),
    "tape": ((0.96, 0.78, 0.08), 0.0, 1.0, 0.6, 0.0, None),
    "goal": ((0.10, 0.65, 0.90), 0.6, 1.0, 0.4, 0.0, None),
    "range_line": ((0.92, 0.92, 0.95), 0.4, 1.0, 0.5, 0.0, None),
    "hivis": ((0.86, 0.95, 0.10), 0.08, 1.0, 0.6, 0.0, None),
    "mannequin_head": ((0.62, 0.62, 0.64), 0.0, 1.0, 0.7, 0.0, None),
    "reflective": ((0.80, 0.80, 0.84), 0.0, 1.0, 0.3, 0.7, None),
    "feet_ring": ((0.88, 0.10, 0.10), 0.5, 1.0, 0.5, 0.0, None),
    "sign": ((1.0, 1.0, 1.0), 0.0, 1.0, 0.6, 0.0, "sign"),
    "sign_back": ((0.18, 0.19, 0.20), 0.0, 1.0, 0.6, 0.2, None),
    "sign_post": ((0.30, 0.31, 0.33), 0.0, 1.0, 0.4, 0.5, None),
    "robot_body": ((0.84, 0.86, 0.88), 0.0, 1.0, 0.4, 0.1, None),
    "robot_dark": ((0.12, 0.12, 0.13), 0.0, 1.0, 0.6, 0.1, None),
    "robot_accent": ((0.10, 0.55, 0.85), 0.5, 1.0, 0.4, 0.0, None),
    "floor": ((0.60, 0.61, 0.62), 0.0, 1.0, 0.85, 0.0, None),
    # the figure look (--people-look figure)
    "fig_skin": ((0.52, 0.34, 0.24), 0.0, 1.0, 0.6, 0.0, None),
    "fig_hair": ((0.05, 0.035, 0.025), 0.0, 1.0, 0.7, 0.0, None),
    "fig_shirt": ((0.05, 0.06, 0.08), 0.0, 1.0, 0.8, 0.0, None),
    "fig_trousers": ((0.06, 0.07, 0.10), 0.0, 1.0, 0.8, 0.0, None),
    "fig_shoes": ((0.03, 0.03, 0.03), 0.0, 1.0, 0.6, 0.0, None),
}
for _cls, _rgb in RING_RGB.items():
    LOOKS["ring_%s_dim" % _cls] = (tuple(0.55 * c for c in _rgb), 0.0, 1.0, 0.6, 0.0, None)
    LOOKS["ring_%s_on" % _cls] = (_rgb, 1.0, 1.0, 0.4, 0.0, None)
for _name, _rgb in HALO_RGB.items():
    LOOKS["halo_%s" % _name] = (_rgb, 1.5, 1.0, 0.4, 0.0, None)

# The scene-state keys update() reads (a subset of wire.SCENE_KEYS).
UPDATE_KEYS = ("x", "y", "people", "goal", "gate", "out", "range", "scenario")


# =============================================================================== layout
def _finite(v, what):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError("%s must be a finite number, got %r" % (what, v))
    return float(v)


def _r4(v):
    return round(float(v), 4)


def racks() -> list[tuple[float, float, float, float]]:
    """(x0, y0, x1, y1) of every rack footprint: amr_sim.SHELVES, in order (as floats)."""
    out = []
    for s in amr_sim.SHELVES:
        x0, y0, x1, y1 = (float(v) for v in s)
        if not (x0 < x1 and y0 < y1):
            raise ValueError("amr_sim shelf %r is not (x0, y0, x1, y1) with x0 < x1, y0 < y1" % (s,))
        out.append((x0, y0, x1, y1))
    return out


def bay() -> dict:
    """The charging bay: the spec's first geofence keep_out box {"name", "x_min", "x_max",
    "y_min", "y_max"} (x 8-10, y 0-2 in spec/amr-warehouse.yaml), drawn as a red translucent
    decal with a dashed border and the KEEP OUT texture. ValueError when the spec has none."""
    boxes = rg.default_spec().get("geofence", {}).get("keep_out") or []
    if not boxes:
        raise ValueError("the spec has no geofence keep_out box")
    k = boxes[0]
    out = {"name": str(k["name"])}
    for key in ("x_min", "x_max", "y_min", "y_max"):
        out[key] = _finite(float(k[key]), "keep_out " + key)
    if not (out["x_min"] < out["x_max"] and out["y_min"] < out["y_max"]):
        raise ValueError("the spec's keep_out box %r is empty" % (k,))
    return out


def floor_tape(margin_m: float = TAPE_MARGIN_M) -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """The four tape segments around the 0..WORLD_W x 0..WORLD_H area, `margin_m` inside it, in
    order (south, east, north, west; a closed loop). ValueError for a margin outside
    0 <= margin < min(W, H) / 2."""
    w, h = float(amr_sim.WORLD_W), float(amr_sim.WORLD_H)
    m = _finite(margin_m, "margin_m")
    if not 0.0 <= m < min(w, h) / 2.0:
        raise ValueError("margin_m must be in [0, %g), got %r" % (min(w, h) / 2.0, margin_m))
    a, b, c, d = (m, m), (w - m, m), (w - m, h - m), (m, h - m)
    return [(a, b), (b, c), (c, d), (d, a)]


def zone_limits() -> list[tuple[float, float]]:
    """(min_distance_m, max_speed_mps) of the spec's separation zones, min_distance descending."""
    zones = rg.default_spec()["separation"]["zones"]
    out = sorted(((float(z["min_distance_m"]), float(z["max_speed_mps"])) for z in zones),
                 reverse=True)
    if not out:
        raise ValueError("the spec has no separation zones")
    return out


def ring_radii() -> tuple[float, ...]:
    """The separation rings: the spec's zone min_distance_m values > 0, descending (2.5, 1.2,
    0.6 = wire.SEPARATION_RINGS_M)."""
    return tuple(d for d, _v in zone_limits() if d > 0)


def ring_styles() -> list[tuple[float, str]]:
    """(radius, colour class) of every ring, as sim/render_html.py colours them: the class of the
    speed limit INSIDE the ring ("stop" for 0, "slow" up to 0.3 m/s, else "mid")."""
    zones = zone_limits()
    out = []
    for k in range(len(zones) - 1):
        r, v_in = zones[k][0], zones[k + 1][1]
        if r <= 0:
            continue
        out.append((r, "stop" if v_in <= 0 else "slow" if v_in <= 0.3 else "mid"))
    return out


def ring_states(range_m: float) -> tuple[bool, ...]:
    """Which rings are lit for a measured range (sim/render_html.py: ring k is "on" when the
    range lies inside it, i.e. range < radius)."""
    r = _finite(range_m, "range")
    return tuple(r < radius for radius in ring_radii())


def sign_pose() -> dict:
    """The scene_text billboard: {"x", "y", "z", "yaw", "width_m", "height_m", "text"} at
    amr_sim.SIGN, text wire.SIGN_TEXT; shown in scenario scene_text only. z is the panel
    centre's height; yaw the heading of the panel's front normal (rad, about +z)."""
    sx, sy = (float(v) for v in amr_sim.SIGN)
    return {"x": sx, "y": sy, "z": SIGN_CENTRE_Z_M, "yaw": SIGN_YAW, "width_m": SIGN_WIDTH_M,
            "height_m": SIGN_HEIGHT_M, "text": wire.SIGN_TEXT}


def halo_rgb(gate: int, out: int) -> tuple[float, float, float]:
    """HALO_RGB[wire.halo(gate, out)]."""
    return HALO_RGB[wire.halo(gate, out)]


def _people(st):
    people = st.get("people") if isinstance(st, dict) else None
    if not people:
        return []
    out = []
    for i, p in enumerate(people):
        if not isinstance(p, (list, tuple)) or len(p) != 2:
            raise ValueError("people[%d] is not an [x, y] pair: %r" % (i, p))
        out.append((_finite(p[0], "people[%d] x" % i), _finite(p[1], "people[%d] y" % i)))
    return out


def range_line(st: dict) -> tuple[tuple[float, float], tuple[float, float]] | None:
    """The range line of a scene state: from the robot (x, y) to the nearest person of
    st["people"] (centre distance; the first of equals), or None when st has no people.
    ValueError for a malformed person or robot position."""
    people = _people(st)
    if not people:
        return None
    x, y = _finite(st["x"], "x"), _finite(st["y"], "y")
    best = min(range(len(people)), key=lambda i: (math.hypot(people[i][0] - x, people[i][1] - y), i))
    return (x, y), people[best]


def range_line_pose(st: dict) -> dict | None:
    """The range line as a box: {"centre": [x, y, z], "yaw_deg", "length_m"}, or None (no
    people, or the nearest person exactly at the robot's centre)."""
    seg = range_line(st)
    if seg is None:
        return None
    (x0, y0), (x1, y1) = seg
    length = math.hypot(x1 - x0, y1 - y0)
    if length < 1e-6:
        return None
    return {"centre": [(x0 + x1) / 2.0, (y0 + y1) / 2.0, RANGE_LINE_Z_M],
            "yaw_deg": math.degrees(math.atan2(y1 - y0, x1 - x0)), "length_m": length}


def camera_pose(name: str, st: dict | None = None) -> tuple[list[float], list[float]]:
    """(eye, target) of preset `name` (wire.CAMERAS). C2 needs st (robot x, y, th): eye
    offset_back_m behind and height_m above the robot, target look_ahead_m ahead of it at
    target_height_m (no smoothing here). ValueError for an unknown name or C2 without st (or with
    a missing or non-finite x, y or th)."""
    if name not in wire.CAMERAS or name not in CAMERA_PRESETS:
        raise ValueError("unknown camera preset %r (known: %s)" % (name, ", ".join(wire.CAMERAS)))
    preset = CAMERA_PRESETS[name]
    if name != "C2":
        return [float(v) for v in preset["eye"]], [float(v) for v in preset["target"]]
    if not isinstance(st, dict):
        raise ValueError("camera preset C2 follows the robot: it needs a scene state")
    try:
        x, y, th = (_finite(st[k], k) for k in ("x", "y", "th"))
    except KeyError as e:
        raise ValueError("camera preset C2 needs the scene state's %s" % e) from None
    c, s = math.cos(th), math.sin(th)
    back, ahead = preset["offset_back_m"], preset["look_ahead_m"]
    eye = [x - back * c, y - back * s, float(preset["height_m"])]
    target = [x + ahead * c, y + ahead * s, float(preset["target_height_m"])]
    return eye, target


def _route_states():
    """Three points of the robot's first route (start -> first goal -> second goal): the start
    and the middle of the first leg heading to the first goal, the first goal heading to the
    second."""
    x0, y0, _th = wire.ROBOT_START
    g0, g1 = amr_sim.GOALS[0], amr_sim.GOALS[1]
    th01 = math.atan2(g0[1] - y0, g0[0] - x0)
    th12 = math.atan2(g1[1] - g0[1], g1[0] - g0[0])
    return [{"x": float(x0), "y": float(y0), "th": th01},
            {"x": (x0 + g0[0]) / 2.0, "y": (y0 + g0[1]) / 2.0, "th": th01},
            {"x": float(g0[0]), "y": float(g0[1]), "th": th12}]


def _left_unit(eye, target):
    dx, dy = target[0] - eye[0], target[1] - eye[1]
    n = math.hypot(dx, dy)
    if n < 1e-9:
        raise ValueError("a vertical view has no sideways direction")
    return (-dy / n, dx / n)


def _pose(name, eye, target):
    return {"name": name, "eye": [_r4(v) for v in eye], "target": [_r4(v) for v in target]}


def eye_in_rack(eye) -> bool:
    """True when a camera eye lies in a rack's box grown by RACK_EYE_CLEAR_M (footprint, and
    height up to RACK_HEIGHT_M): such a still shows the inside of a rack."""
    x, y, z = eye
    m = RACK_EYE_CLEAR_M
    return any(x0 - m <= x <= x1 + m and y0 - m <= y <= y1 + m and z <= RACK_HEIGHT_M + m
               for x0, y0, x1, y1 in racks())


def contact_poses() -> list[dict]:
    """The default candidates of the replay's contact sheet: a non-empty list of
    {"name": str ([A-Za-z0-9_-]{1,40}, unique also when letter case is ignored), "eye": [x, y, z],
    "target": [x, y, z]} with finite numbers: the fixed presets C1 (first), C3 and C4, C2 at three
    points of the robot's first route (camera_pose("C2", st); names C2_route0..2), variations of
    C1 and C4 (eye moved +-2 m sideways and +-1.5 m in height; names <preset>_left, _right, _up,
    _down) and INSIDE_POSES (eyes inside the area, at most 7 m up). A candidate whose eye lies in
    a rack (eye_in_rack) is left out; with the presets of 2026-12-07 none is (17 poses).
    Deterministic; the same shape as the --poses file (cli.parse_replay validates both alike).
    Numbers are rounded to 4 decimals."""
    poses = []
    for name in ("C1", "C3", "C4"):
        eye, target = camera_pose(name)
        poses.append(_pose(name, eye, target))
    for i, st in enumerate(_route_states()):
        eye, target = camera_pose("C2", st)
        poses.append(_pose("C2_route%d" % i, eye, target))
    for name in ("C1", "C4"):
        eye, target = camera_pose(name)
        lx, ly = _left_unit(eye, target)
        for label, d in (("left", 2.0), ("right", -2.0)):
            poses.append(_pose("%s_%s" % (name, label),
                               [eye[0] + d * lx, eye[1] + d * ly, eye[2]], target))
        for label, dz in (("up", 1.5), ("down", -1.5)):
            poses.append(_pose("%s_%s" % (name, label), [eye[0], eye[1], eye[2] + dz], target))
    for name, eye, target in INSIDE_POSES:
        poses.append(_pose(name, eye, target))
    return [p for p in poses if not eye_in_rack(p["eye"])]


def layout(scenario: str | None = None, robot: str = "primitive") -> dict:
    """Everything above as one JSON-serialisable dict: {"world": [W, H], "start": ROBOT_START,
    "racks", "bay", "tape", "rings", "sign" (None unless scenario == "scene_text"), "mannequin",
    "cameras", "textures": wire.TEXTURE_FILES, "robot": {"name", "footprint_half_m": [l, w]}}.
    Deterministic; tests compare it with amr_sim and the spec. The robot's footprint here is the
    2D contact rule's (wire.FOOTPRINT_HALF_*); scene_isaac measures an asset's own from its
    bounding box. ValueError for an unknown scenario or robot."""
    if scenario is not None and scenario not in wire.SCENARIOS:
        raise ValueError("unknown scenario %r" % (scenario,))
    if robot not in wire.ROBOT_ASSETS:
        raise ValueError("unknown robot %r (known: %s)" % (robot, ", ".join(wire.ROBOT_ASSETS)))
    return {"world": [float(amr_sim.WORLD_W), float(amr_sim.WORLD_H)],
            "start": [float(v) for v in wire.ROBOT_START],
            "racks": [list(r) for r in racks()],
            "bay": bay(),
            "tape": [[list(a), list(b)] for a, b in floor_tape()],
            "rings": list(ring_radii()),
            "sign": sign_pose() if scenario == "scene_text" else None,
            "mannequin": dict(MANNEQUIN),
            "cameras": copy.deepcopy(CAMERA_PRESETS),
            "textures": dict(wire.TEXTURE_FILES),
            "robot": {"name": robot, "footprint_half_m": [wire.FOOTPRINT_HALF_LENGTH_M,
                                                          wire.FOOTPRINT_HALF_WIDTH_M]}}


def texture_path(key: str) -> str:
    """Absolute path of our texture `key` (a key of wire.TEXTURE_FILES) in sim/isaac/assets."""
    return os.path.join(ASSETS_DIR, wire.TEXTURE_FILES[key])


# ------------------------------------------------------------------------------- parts
# A part is a dict: "name", "shape", "pos" [x, y, z] (centre, in its parent's frame), "look"
# (a key of LOOKS) and per shape:
#   box       "size" [dx, dy, dz], optional "rot_z_deg"
#   cylinder  "radius", "height", "axis" ("X" | "Y" | "Z")
#   sphere    "radius"
#   capsule   "radius", "height" (of the cylinder part; total height + 2 r), axis Z
#   annulus   "r_in", "r_out" (flat, normal +z)
#   rects     "rects" [[x0, y0, x1, y1], ...] (flat, normal +z, relative to pos)
#   tris      "tris" [[[x, y], [x, y], [x, y]], ...] (flat, counter-clockwise, relative to pos)
#   quad      "width", "height", "plane" ("xy": normal +z; "xz": normal -y), textured
def part_bounds(part: dict) -> tuple[list[float], list[float]]:
    """The axis-aligned bounds (min, max) of a part in its parent's frame (a box with rot_z_deg
    is bounded by its rotated corners)."""
    px, py, pz = part["pos"]
    shape = part["shape"]
    if shape == "box":
        dx, dy, dz = part["size"]
        a = math.radians(part.get("rot_z_deg", 0.0))
        hx = abs(math.cos(a)) * dx / 2 + abs(math.sin(a)) * dy / 2
        hy = abs(math.sin(a)) * dx / 2 + abs(math.cos(a)) * dy / 2
        return [px - hx, py - hy, pz - dz / 2], [px + hx, py + hy, pz + dz / 2]
    if shape == "cylinder":
        r, h = part["radius"], part["height"]
        half = {"X": (h / 2, r, r), "Y": (r, h / 2, r), "Z": (r, r, h / 2)}[part["axis"]]
        return [px - half[0], py - half[1], pz - half[2]], [px + half[0], py + half[1], pz + half[2]]
    if shape == "sphere":
        r = part["radius"]
        return [px - r, py - r, pz - r], [px + r, py + r, pz + r]
    if shape == "capsule":
        r, h = part["radius"], part["height"]
        return [px - r, py - r, pz - h / 2 - r], [px + r, py + r, pz + h / 2 + r]
    if shape == "annulus":
        r = part["r_out"]
        return [px - r, py - r, pz], [px + r, py + r, pz]
    if shape == "rects":
        xs = [v for q in part["rects"] for v in (q[0], q[2])]
        ys = [v for q in part["rects"] for v in (q[1], q[3])]
        return [px + min(xs), py + min(ys), pz], [px + max(xs), py + max(ys), pz]
    if shape == "tris":
        xs = [p[0] for t in part["tris"] for p in t]
        ys = [p[1] for t in part["tris"] for p in t]
        return [px + min(xs), py + min(ys), pz], [px + max(xs), py + max(ys), pz]
    if shape == "quad":
        w, h = part["width"], part["height"]
        if part["plane"] == "xy":
            return [px - w / 2, py - h / 2, pz], [px + w / 2, py + h / 2, pz]
        return [px - w / 2, py, pz - h / 2], [px + w / 2, py, pz + h / 2]
    raise ValueError("unknown part shape %r" % (shape,))


def rack_parts(rack: tuple[float, float, float, float], index: int) -> list[dict]:
    """The parts of rack `index` in world coordinates: four corner posts, three shelf boards and
    a deterministic, gappy row of cartons on each board (so the camera sees through the rack)."""
    x0, y0, x1, y1 = rack
    p = RACK_POST_M
    parts = []
    for i, (cx, cy) in enumerate(((x0 + p / 2, y0 + p / 2), (x1 - p / 2, y0 + p / 2),
                                  (x1 - p / 2, y1 - p / 2), (x0 + p / 2, y1 - p / 2))):
        parts.append({"name": "Post%d" % i, "shape": "box", "pos": [cx, cy, RACK_HEIGHT_M / 2],
                      "size": [p, p, RACK_HEIGHT_M], "look": "rack_post"})
    along_x = (x1 - x0) >= (y1 - y0)
    length = (x1 - x0) if along_x else (y1 - y0)
    depth = (y1 - y0) if along_x else (x1 - x0)
    slots = max(1, int((length - 2 * p) // (CARTON_M[0] + 0.12)))
    pitch = (length - 2 * p) / slots
    for b, top in enumerate(RACK_SHELF_Z_M):
        parts.append({"name": "Board%d" % b, "shape": "box",
                      "pos": [(x0 + x1) / 2, (y0 + y1) / 2, top - RACK_BOARD_M / 2],
                      "size": [x1 - x0, y1 - y0, RACK_BOARD_M], "look": "rack_beam"})
        if top + CARTON_M[1] > RACK_HEIGHT_M:
            continue
        for s in range(slots):
            if (index + b + s) % 3 == 0:            # a gap: the rack stays see-through
                continue
            a = p + pitch * (s + 0.5)
            cz = top + CARTON_M[1] / 2
            if along_x:
                pos, size = [x0 + a, (y0 + y1) / 2, cz], [CARTON_M[0], depth * 0.7, CARTON_M[1]]
            else:
                pos, size = [(x0 + x1) / 2, y0 + a, cz], [depth * 0.7, CARTON_M[0], CARTON_M[1]]
            parts.append({"name": "Carton%d_%d" % (b, s), "shape": "box", "pos": pos,
                          "size": size, "look": "carton"})
    return parts


def dashed_border(box: dict, dash: float = BAY_DASH_M[0], gap: float = BAY_DASH_M[1],
                  width: float = BAY_DASH_M[2]) -> list[list[float]]:
    """Dash rectangles [x0, y0, x1, y1] along the inside of a keep_out box's edges."""
    x0, x1, y0, y1 = box["x_min"], box["x_max"], box["y_min"], box["y_max"]
    rects = []

    def run(a0, a1, make):
        a = a0
        while a < a1 - 1e-9:
            b = min(a + dash, a1)
            rects.append(make(a, b))
            a = b + gap

    run(x0, x1, lambda a, b: [a, y0, b, y0 + width])            # south
    run(x0, x1, lambda a, b: [a, y1 - width, b, y1])            # north
    run(y0 + width, y1 - width, lambda a, b: [x0, a, x0 + width, b])   # west
    run(y0 + width, y1 - width, lambda a, b: [x1 - width, a, x1, b])   # east
    return rects


def bay_parts() -> list[dict]:
    """The charging bay in world coordinates: translucent decal, dashed border, the KEEP OUT
    texture in its middle and a charger at its far (low-y) edge."""
    b = bay()
    cx, cy = (b["x_min"] + b["x_max"]) / 2, (b["y_min"] + b["y_max"]) / 2
    side = min(BAY_TEXTURE_M, b["x_max"] - b["x_min"] - 0.4, b["y_max"] - b["y_min"] - 0.4)
    return [
        {"name": "Decal", "shape": "rects", "pos": [0.0, 0.0, 0.002],
         "rects": [[b["x_min"], b["y_min"], b["x_max"], b["y_max"]]], "look": "bay_decal"},
        {"name": "Border", "shape": "rects", "pos": [0.0, 0.0, 0.004], "rects": dashed_border(b),
         "look": "bay_border"},
        {"name": "KeepOut", "shape": "quad", "pos": [cx, cy, 0.005], "width": side,
         "height": side, "plane": "xy", "look": "keep_out"},
        {"name": "Charger", "shape": "box", "pos": [cx, b["y_min"] + 0.15, 0.30],
         "size": [0.6, 0.25, 0.6], "look": "charger"},
        {"name": "ChargerLight", "shape": "box", "pos": [cx, b["y_min"] + 0.2805, 0.50],
         "size": [0.2, 0.01, 0.04], "look": "charger_light"},
    ]


def tape_parts() -> list[dict]:
    """The floor tape as one flat part (world coordinates), centred on floor_tape()'s lines."""
    w = TAPE_WIDTH_M / 2
    rects = []
    for (ax, ay), (bx, by) in floor_tape():
        rects.append([min(ax, bx) - w, min(ay, by) - w, max(ax, bx) + w, max(ay, by) + w])
    return [{"name": "Strips", "shape": "rects", "pos": [0.0, 0.0, 0.001], "rects": rects,
             "look": "tape"}]


def goal_parts() -> list[dict]:
    """The goal marker in its own frame (centre at the origin): a flat ring on the floor, as the
    2D viewer draws it. Nothing stands up: the robot drives onto its goal (amr_sim switches goals
    only within 0.3 m of the centre, inside the footprint) and person 1's patrol crosses the goal
    (6, 5.5)."""
    return [{"name": "Ring", "shape": "annulus", "pos": [0.0, 0.0, GOAL_Z_M],
             "r_in": GOAL_RING_M[0], "r_out": GOAL_RING_M[1], "look": "goal"}]


def decor_parts() -> list[dict]:
    """Rings (a dim and a lit version each) and the three halo colours, in the robot-centred
    frame of <root>/Decor. Names: Ring<k>_dim, Ring<k>_on, Halo_green, Halo_amber, Halo_red."""
    parts = []
    for k, (r, cls) in enumerate(ring_styles()):
        for state in ("dim", "on"):
            half = RING_WIDTH_M[state] / 2
            parts.append({"name": "Ring%d_%s" % (k, state), "shape": "annulus",
                          "pos": [0.0, 0.0, 0.006 if state == "dim" else 0.007],
                          "r_in": r - half, "r_out": r + half, "look": "ring_%s_%s" % (cls, state)})
    for name in HALO_RGB:
        parts.append({"name": "Halo_%s" % name, "shape": "annulus", "pos": [0.0, 0.0, 0.008],
                      "r_in": HALO_RADII_M[0], "r_out": HALO_RADII_M[1], "look": "halo_%s" % name})
    return parts


def mannequin_parts() -> list[dict]:
    """One mannequin in its own frame (feet at the origin): capsule body, reflective band, head
    and the red ring at the feet (radius wire.MANNEQUIN_RING_M)."""
    r, h, hr = MANNEQUIN["body_radius_m"], MANNEQUIN["body_height_m"], MANNEQUIN["head_radius_m"]
    ring = MANNEQUIN["ring_radius_m"]
    return [{"name": "Body", "shape": "capsule", "pos": [0.0, 0.0, h / 2], "radius": r,
             "height": h - 2 * r, "look": "hivis"},
            {"name": "Band", "shape": "cylinder", "pos": [0.0, 0.0, 0.93], "radius": r + 0.003,
             "height": 0.07, "axis": "Z", "look": "reflective"},
            {"name": "Head", "shape": "sphere", "pos": [0.0, 0.0, h + hr + 0.01], "radius": hr,
             "look": "mannequin_head"},
            {"name": "FeetRing", "shape": "annulus", "pos": [0.0, 0.0, 0.004],
             "r_in": ring - 0.015, "r_out": ring + 0.015, "look": "feet_ring"}]


# The figure look: a 1.709 m person of 22 simple shapes in its own frame (feet at the origin on
# its body axis, facing +x): (name, shape, pos, size, look, (rot_x, rot_y) deg). size: the radius
# of a sphere; (radius, height) of a capsule or a Z cylinder (USD height: without the caps); the
# (x, y, z) edges of a box. Capsules and cylinders are turned rot_x, then rot_y (rotateXYZ).
FIGURE = (
    ("Head", "sphere", (0.0, 0.0, 1.575), 0.105, "fig_skin", None),
    ("Hair", "sphere", (-0.015, 0.0, 1.605), 0.104, "fig_hair", None),
    ("Nose", "sphere", (0.09508, 0.0, 1.555), 0.02, "fig_skin", None),
    ("Neck", "cylinder", (0.0, 0.0, 1.46), (0.055, 0.12), "fig_skin", None),
    ("TorsoL", "capsule", (0.0, 0.03, 1.195), (0.112, 0.27295), "hivis", (-8.427, 0.0)),
    ("VestBandL", "cylinder", (0.0, 0.01593, 1.1), (0.118, 0.05), "reflective", (-8.427, 0.0)),
    ("TorsoR", "capsule", (0.0, -0.03, 1.195), (0.112, 0.27295), "hivis", (8.427, 0.0)),
    ("VestBandR", "cylinder", (0.0, -0.01593, 1.1), (0.118, 0.05), "reflective", (8.427, 0.0)),
    ("Shoulders", "capsule", (0.0, 0.0, 1.355), (0.095, 0.22), "fig_shirt", (90.0, 0.0)),
    ("Pelvis", "capsule", (0.0, 0.0, 0.92), (0.1, 0.09), "fig_trousers", (90.0, 0.0)),
    ("UpperArmL", "capsule", (0.01869, 0.19411, 1.26705), (0.05, 0.27), "fig_shirt", (6.0, -8.0)),
    ("ForearmL", "capsule", (0.07164, 0.22129, 1.01459), (0.042, 0.25), "fig_shirt", (6.0, -16.0)),
    ("HandL", "sphere", (0.1155, 0.23801, 0.86163), 0.05, "fig_skin", None),
    ("UpperArmR", "capsule", (-0.01869, -0.19411, 1.26705), (0.05, 0.27), "fig_shirt", (-6.0, 8.0)),
    ("ForearmR", "capsule", (-0.03737, -0.22129, 1.00978), (0.042, 0.25), "fig_shirt", (-6.0, 0.0)),
    ("HandR", "sphere", (-0.03737, -0.23801, 0.85065), 0.05, "fig_skin", None),
    ("ThighL", "capsule", (-0.04156, 0.09698, 0.70449), (0.078, 0.4), "fig_trousers", (2.0, 12.0)),
    ("ShinL", "capsule", (-0.12571, 0.11111, 0.30858), (0.058, 0.41), "fig_trousers", (2.0, 12.0)),
    ("ShoeL", "box", (-0.12831, 0.11827, 0.04), (0.24, 0.095, 0.08), "fig_shoes", None),
    ("ThighR", "capsule", (0.02089, -0.09698, 0.70122), (0.078, 0.4), "fig_trousers", (-2.0, -6.0)),
    ("ShinR", "capsule", (0.0632, -0.11111, 0.29868), (0.058, 0.41), "fig_trousers", (-2.0, -6.0)),
    ("ShoeR", "box", (0.12462, -0.11827, 0.04), (0.24, 0.095, 0.08), "fig_shoes", None),
)


def figure_parts() -> list[dict]:
    """The figure look's parts (FIGURE) as _author_part parts."""
    parts = []
    for name, shape, pos, size, look, rot in FIGURE:
        part = {"name": name, "shape": shape, "pos": list(pos), "look": look}
        if shape == "sphere":
            part["radius"] = size
        elif shape == "box":
            part["size"] = list(size)
        else:
            part["radius"], part["height"] = size
            if shape == "cylinder":
                part["axis"] = "Z"
        if rot is not None:
            part["rot_xyz_deg"] = [rot[0], rot[1], 0.0]
        parts.append(part)
    return parts


def mannequin_top_m() -> float:
    """The mannequin's height (top of the head), m."""
    return max(part_bounds(p)[1][2] for p in mannequin_parts())


def _to_sign_frame(x, y):
    """World (x, y) in the billboard's frame (sign_parts)."""
    s = sign_pose()
    a = math.radians(sign_rotation_deg())
    dx, dy = x - s["x"], y - s["y"]
    return dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)


def sign_mount() -> dict:
    """Where the billboard is held: the corner upright of rack SIGN_MOUNT_RACK nearest to the
    panel's west end (the rack's corner posts as rack_parts() places them): {"rack", "world":
    (x, y), "local": (x, y) in the sign's frame}. ValueError unless that upright stands west of
    the panel within SIGN_MOUNT_MAX_M[0] of its end, and within SIGN_MOUNT_MAX_M[1] of the panel's
    plane (so the beam from it meets the back plate): the layout changed, the mount must too."""
    x0, y0, x1, y1 = racks()[SIGN_MOUNT_RACK]
    p = RACK_POST_M / 2
    corners = [(x0 + p, y0 + p), (x1 - p, y0 + p), (x1 - p, y1 - p), (x0 + p, y1 - p)]
    end = -SIGN_WIDTH_M / 2
    best = min(corners, key=lambda c: math.hypot(_to_sign_frame(*c)[0] - end, _to_sign_frame(*c)[1]))
    lx, ly = _to_sign_frame(*best)
    if not (end - SIGN_MOUNT_MAX_M[0] <= lx < end and abs(ly) <= SIGN_MOUNT_MAX_M[1]):
        raise ValueError("rack %d's nearest upright %r is no place to hang the sign from"
                         % (SIGN_MOUNT_RACK, best))
    return {"rack": SIGN_MOUNT_RACK, "world": best, "local": (lx, ly)}


def sign_parts() -> list[dict]:
    """The billboard in its own frame (the panel centre above the origin, front normal -y): the
    textured panel and its back plate, hung from a beam along the panel's top edge, which a mast
    holds: the mast stands on the rack upright of sign_mount(), from the rack's top
    (RACK_HEIGHT_M) up to the beam. Nothing of the sign is lower than the rack's top, so no robot
    or person can walk into it. The frame is turned by sign_pose()["yaw"] + pi/2 about +z, so the
    front normal points along yaw. ValueError as sign_mount()."""
    w, h, z = SIGN_WIDTH_M, SIGN_HEIGHT_M, SIGN_CENTRE_Z_M
    top = z + h / 2 + 0.05                  # the beam's top
    mx, my = sign_mount()["local"]
    m = RACK_POST_M
    beam_x0, beam_x1 = mx - m / 2, w / 2 + 0.03         # from the mast to the back plate's end
    return [{"name": "Panel", "shape": "quad", "pos": [0.0, 0.0, z], "width": w, "height": h,
             "plane": "xz", "look": "sign"},
            {"name": "Back", "shape": "box", "pos": [0.0, 0.02, z],
             "size": [w + 0.06, 0.03, h + 0.06], "look": "sign_back"},
            {"name": "Mast", "shape": "box", "pos": [mx, my, (RACK_HEIGHT_M + top) / 2],
             "size": [m, m, top - RACK_HEIGHT_M], "look": "sign_post"},
            {"name": "Beam", "shape": "box",
             "pos": [(beam_x0 + beam_x1) / 2, my, top - SIGN_BEAM_M / 2],
             "size": [beam_x1 - beam_x0, SIGN_BEAM_M, SIGN_BEAM_M], "look": "sign_post"}]


def sign_rotation_deg() -> float:
    """The rotation (deg about +z) of the billboard's frame: the front normal (-y) along yaw."""
    return math.degrees(SIGN_YAW + math.pi / 2)


def sign_to_world(x, y) -> tuple[float, float]:
    """A point of the billboard's frame (sign_parts) in world (x, y)."""
    s = sign_pose()
    a = math.radians(sign_rotation_deg())
    return (s["x"] + x * math.cos(a) - y * math.sin(a), s["y"] + x * math.sin(a) + y * math.cos(a))


def floor_parts() -> list[dict]:
    """The parts of our layer that stand where the people and the robot are (with a height, and
    lower than mannequin_top_m()), apart from the racks (amr_sim's own shelves, drawn as in 2D),
    the mannequins and the robot: [{"name", "min": [x, y, z], "max": [x, y, z]}] in world
    coordinates (a part of the sign by the box around its turned corners). No robot or person
    of amr_sim may ever reach one (tests/test_scene_layout.py checks every substep of amr_sim
    runs). The flat parts (decals, tape, rings, the goal marker) and the sign (all of it above
    the rack's top) have none."""
    top = mannequin_top_m()
    out = []
    for prefix, parts, to_world in (("Bay", bay_parts(), None), ("Sign", sign_parts(), sign_to_world)):
        for p in parts:
            lo, hi = part_bounds(p)
            if not (hi[2] > lo[2] and lo[2] < top):
                continue
            if to_world is not None:
                pts = [to_world(x, y) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])]
                lo = [min(q[0] for q in pts), min(q[1] for q in pts), lo[2]]
                hi = [max(q[0] for q in pts), max(q[1] for q in pts), hi[2]]
            out.append({"name": "%s/%s" % (prefix, p["name"]), "min": list(lo), "max": list(hi)})
    return out


def robot_parts() -> list[dict]:
    """Our primitive AMR in its own frame (x forward, wheels on z = 0): a 0.70 x 0.50 m body
    (exactly wire.FOOTPRINT_HALF_LENGTH_M x FOOTPRINT_HALF_WIDTH_M), drive wheels and casters
    under it, a dark deck and bumper, a lidar puck and a heading chevron on the deck."""
    hl, hw = wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M
    return [
        {"name": "Chassis", "shape": "box", "pos": [0.0, 0.0, 0.19], "size": [2 * hl, 2 * hw, 0.22],
         "look": "robot_body"},
        {"name": "Deck", "shape": "box", "pos": [-0.02, 0.0, 0.31],
         "size": [2 * hl - 0.10, 2 * hw - 0.06, 0.02], "look": "robot_dark"},
        {"name": "Bumper", "shape": "box", "pos": [hl - 0.015, 0.0, 0.13], "size": [0.03, 2 * hw, 0.08],
         "look": "robot_dark"},
        {"name": "Lidar", "shape": "cylinder", "pos": [0.20, 0.0, 0.355], "radius": 0.06,
         "height": 0.07, "axis": "Z", "look": "robot_dark"},
        {"name": "WheelL", "shape": "cylinder", "pos": [0.0, 0.19, 0.075], "radius": 0.075,
         "height": 0.04, "axis": "Y", "look": "robot_dark"},
        {"name": "WheelR", "shape": "cylinder", "pos": [0.0, -0.19, 0.075], "radius": 0.075,
         "height": 0.04, "axis": "Y", "look": "robot_dark"},
        {"name": "CasterF", "shape": "sphere", "pos": [0.26, 0.0, 0.035], "radius": 0.035,
         "look": "robot_dark"},
        {"name": "CasterB", "shape": "sphere", "pos": [-0.26, 0.0, 0.035], "radius": 0.035,
         "look": "robot_dark"},
        {"name": "Chevron", "shape": "tris", "pos": [0.0, 0.0, 0.3205],
         "tris": [[[0.16, 0.0], [-0.04, 0.10], [0.0, 0.0]],
                  [[0.16, 0.0], [0.0, 0.0], [-0.04, -0.10]]], "look": "robot_accent"},
    ]


# ------------------------------------------------------------------------------- articulation
# Our primitive robot as a PhysX articulation (robot_mode "physx": build(..., articulated=True)).
# Our own numbers, no asset: masses in kg, lengths in m, inertias in kg m^2, torques in N m. The
# kinematic robot (robot_parts() as one group under wire.ROBOT_PRIM) is unchanged; the articulated
# one puts the same parts on three rigid links (a chassis and two wheels), so both look the same.
# The caster clearance, the casters' friction combine mode and the drives' damping are switches
# (wire.PHYSX_ROBOT_DEFAULTS: gap_mm, combine, damping), as is where the articulation root sits.
ROBOT_PHYSICS = {
    "chassis_mass_kg": 20.0,
    "chassis_com_m": (0.0, 0.0, 0.15),      # over the axle's midpoint, low (the batteries)
    "wheel_mass_kg": 1.0,
    "body_collider_z_m": (0.16, 0.30),      # the chassis collider's bottom and top, above the
                                            # wheel colliders (jointed links do not collide anyway)
    "wheel_friction": 1.0,                  # static and dynamic; the ground's is 1.0 (average)
    "caster_friction": 0.0,                 # frictionless sliders, whatever the ground's (the
                                            # combine priority is average < min < multiply < max)
    "drive_max_torque_nm": 5.0,             # under the traction limit: the wheels do not slip
    "sleep_threshold": 0.0,                 # the articulation never sleeps
}
ROBOT_ROOT_LINK = "chassis_link"            # the root body (a floating base); it carries the
                                            # ArticulationRootAPI unless switch root is "robot"
ROBOT_WHEELS = (("left_wheel_link", "left_wheel_joint", "WheelL"),     # (link, joint, part)
                ("right_wheel_link", "right_wheel_joint", "WheelR"))
ROBOT_CASTERS = ("CasterF", "CasterB")
ROBOT_MATERIALS = {"wheel": "RobotWheelPhysics", "caster": "RobotCasterPhysics"}
GRAVITY_MPS2 = 9.81


def box_inertia(mass: float, size) -> list[float]:
    """Diagonal inertia (kg m^2) of a solid box of size [dx, dy, dz] about its centre."""
    dx, dy, dz = (float(v) for v in size)
    return [mass * (dy * dy + dz * dz) / 12.0, mass * (dx * dx + dz * dz) / 12.0,
            mass * (dx * dx + dy * dy) / 12.0]


def cylinder_inertia(mass: float, radius: float, height: float, axis: str) -> list[float]:
    """Diagonal inertia (kg m^2) of a solid cylinder about its centre, its axis along `axis`
    ("X" | "Y" | "Z")."""
    along = mass * radius * radius / 2.0
    across = mass * (3.0 * radius * radius + height * height) / 12.0
    return [along if a == axis else across for a in "XYZ"]


def _shifted(part: dict, origin) -> dict:
    """A copy of a part with its position relative to `origin` (a link's origin, robot frame)."""
    out = copy.deepcopy(part)
    out["pos"] = [float(p) - float(o) for p, o in zip(part["pos"], origin)]
    return out


def robot_articulation(switches=None) -> dict:
    """Our primitive robot as a floating-base articulation (pure, JSON-serialisable), with the
    switches wire.physx_robot_switches(switches) (None: the defaults; ValueError for bad ones):
    three links side by side under wire.ROBOT_PRIM (a flat list of rigid bodies, nothing
    nested), two revolute wheel joints with velocity drives, colliders apart from the visible
    parts.
      links     {name: {"origin" (robot frame; no rotation), "mass_kg", "com_m" and
                "inertia_kgm2" (diagonal, principal axes = the link's axes), "parts" (robot_parts
                entries, positions relative to the link), "colliders" [{"name", "shape" ("box" |
                "sphere"), "pos", "size" | "radius", "material" (a "materials" key or None)}]}}:
                chassis_link at the robot's origin (on the floor under the axle's midpoint, so
                its frame IS the robot frame) with every part but the wheels, a box collider
                (body_collider_z_m) and frictionless caster spheres gap_mm above the floor; a
                wheel link at each wheel's centre with its wheel part and a sphere collider of
                the wheel's radius (one contact point under the axle: the rolling radius and the
                wheel base are exact, and turning in place does not scrub)
      root      ROBOT_ROOT_LINK: the root body (the floating base)
      articulation_root_path  the prim that carries the ArticulationRootAPI: the root link
                (switch root "chassis") or wire.ROBOT_PRIM (root "robot")
      joints    {name: {"body0" (the chassis), "body1" (a wheel link), "axis" "Y" (the joint
                frames have no rotation, so a positive wheel velocity rolls the robot along +x),
                "local_pos0" (the wheel centre in the chassis frame), "local_pos1" [0, 0, 0],
                "drive": {"type" "force", "stiffness" 0, "damping_per_deg" (USD's angular unit),
                "damping_per_rad" (switch damping), "max_force_nm", "target_velocity" 0}}}
      materials {"wheel" | "caster": {"name", "static_friction", "dynamic_friction",
                "restitution", "combine" (the friction combine mode; the caster's is switch
                combine)}}
      wheel_joints [left, right]; wheel_radius_m, wheel_base_m (what DifferentialController
                gets before any calibration); total_mass_kg; sleep_threshold; switches (the
                resolved switches)."""
    s = wire.physx_robot_switches(switches or {})
    phys = ROBOT_PHYSICS
    parts = {p["name"]: p for p in robot_parts()}
    wheel_parts = {w[2] for w in ROBOT_WHEELS}
    chassis = parts["Chassis"]
    z0, z1 = phys["body_collider_z_m"]
    clear = s["gap_mm"] / 1000.0
    colliders = [{"name": "BodyCollider", "shape": "box",
                  "pos": [chassis["pos"][0], chassis["pos"][1], (z0 + z1) / 2.0],
                  "size": [chassis["size"][0], chassis["size"][1], z1 - z0], "material": None}]
    for name in ROBOT_CASTERS:
        c = parts[name]
        colliders.append({"name": "%sCollider" % name, "shape": "sphere",
                          "pos": [c["pos"][0], c["pos"][1], c["pos"][2] + clear],
                          "radius": c["radius"], "material": "caster"})
    links = {ROBOT_ROOT_LINK: {
        "origin": [0.0, 0.0, 0.0], "mass_kg": phys["chassis_mass_kg"],
        "com_m": [float(v) for v in phys["chassis_com_m"]],
        "inertia_kgm2": box_inertia(phys["chassis_mass_kg"], chassis["size"]),
        "parts": [copy.deepcopy(p) for p in robot_parts() if p["name"] not in wheel_parts],
        "colliders": colliders}}
    damping = float(s["damping"])
    joints = {}
    for link, joint, part_name in ROBOT_WHEELS:
        w = parts[part_name]
        origin = [float(v) for v in w["pos"]]
        links[link] = {
            "origin": origin, "mass_kg": phys["wheel_mass_kg"], "com_m": [0.0, 0.0, 0.0],
            "inertia_kgm2": cylinder_inertia(phys["wheel_mass_kg"], w["radius"], w["height"],
                                             w["axis"]),
            "parts": [_shifted(w, origin)],
            "colliders": [{"name": "WheelCollider", "shape": "sphere", "pos": [0.0, 0.0, 0.0],
                           "radius": w["radius"], "material": "wheel"}]}
        joints[joint] = {
            "body0": ROBOT_ROOT_LINK, "body1": link, "axis": "Y",
            "local_pos0": list(origin), "local_pos1": [0.0, 0.0, 0.0],
            "drive": {"type": "force", "stiffness": 0.0,
                      "damping_per_deg": damping * math.pi / 180.0, "damping_per_rad": damping,
                      "max_force_nm": float(phys["drive_max_torque_nm"]), "target_velocity": 0.0}}
    left, right = (parts[w[2]] for w in ROBOT_WHEELS)
    materials = {"wheel": {"name": ROBOT_MATERIALS["wheel"], "static_friction": phys["wheel_friction"],
                           "dynamic_friction": phys["wheel_friction"], "restitution": 0.0,
                           "combine": "average"},
                 "caster": {"name": ROBOT_MATERIALS["caster"],
                            "static_friction": phys["caster_friction"],
                            "dynamic_friction": phys["caster_friction"], "restitution": 0.0,
                            "combine": s["combine"]}}
    root_path = ("%s/%s" % (wire.ROBOT_PRIM, ROBOT_ROOT_LINK) if s["root"] == "chassis"
                 else wire.ROBOT_PRIM)
    return {"root": ROBOT_ROOT_LINK, "articulation_root_path": root_path, "links": links,
            "joints": joints, "materials": materials,
            "wheel_joints": [w[1] for w in ROBOT_WHEELS],
            "wheel_radius_m": (left["radius"] + right["radius"]) / 2.0,
            "wheel_base_m": round(left["pos"][1] - right["pos"][1], 6),
            "total_mass_kg": sum(l["mass_kg"] for l in links.values()),
            "sleep_threshold": phys["sleep_threshold"], "switches": s}


def articulation_joint_facts(spec: dict | None = None) -> list[dict]:
    """robot_articulation()'s joints as scene_isaac.collect_joints reports them on the authored
    stage (relative to the robot's origin at yaw 0; the child link's visible parts only, the
    colliders being guides), so scene_isaac.wheel_geometry_from can be checked against it."""
    spec = spec or robot_articulation()
    out = []
    for name, j in spec["joints"].items():
        link = spec["links"][j["body1"]]
        los, his = zip(*(part_bounds(p) for p in link["parts"]))
        lo = [min(b[i] for b in los) + link["origin"][i] for i in range(3)]
        hi = [max(b[i] for b in his) + link["origin"][i] for i in range(3)]
        out.append({"name": name, "path": "%s/%s" % (wire.ROBOT_PRIM, name), "type": "revolute",
                    "body0": "%s/%s" % (wire.ROBOT_PRIM, j["body0"]),
                    "body1": "%s/%s" % (wire.ROBOT_PRIM, j["body1"]), "child_name": j["body1"],
                    "axis": j["axis"],
                    "center": [round((lo[i] + hi[i]) / 2.0, 4) for i in range(3)],
                    "size": [round(hi[i] - lo[i], 4) for i in range(3)]})
    return out


def ground_part() -> dict:
    """The ground collider: a box whose top is z = 0, centred under the area."""
    sx, sy, sz = GROUND_SIZE_M
    return {"name": "Ground", "shape": "box",
            "pos": [float(amr_sim.WORLD_W) / 2, float(amr_sim.WORLD_H) / 2, -sz / 2],
            "size": [sx, sy, sz], "look": "floor"}


# ------------------------------------------------------------------------------- meshes
def annulus_mesh(r_in: float, r_out: float, segments: int = ANNULUS_SEGMENTS):
    """(points [[x, y, 0]], face_counts, face_indices) of a flat ring, normal +z (counter-
    clockwise faces seen from above)."""
    if not 0.0 <= r_in < r_out or segments < 3:
        raise ValueError("bad annulus r_in=%r r_out=%r segments=%r" % (r_in, r_out, segments))
    pts = []
    for k in range(segments):
        a = 2 * math.pi * k / segments
        pts.append([r_out * math.cos(a), r_out * math.sin(a), 0.0])
        pts.append([r_in * math.cos(a), r_in * math.sin(a), 0.0])
    counts, idx = [], []
    for k in range(segments):
        o0, i0 = 2 * k, 2 * k + 1
        o1, i1 = (2 * k + 2) % (2 * segments), (2 * k + 3) % (2 * segments)
        counts.append(4)
        idx.extend([i0, o0, o1, i1])
    return pts, counts, idx


def rects_mesh(rects):
    """(points, face_counts, face_indices) of flat rectangles [x0, y0, x1, y1], normal +z."""
    pts, counts, idx = [], [], []
    for x0, y0, x1, y1 in rects:
        if not (x0 < x1 and y0 < y1):
            raise ValueError("empty rectangle %r" % ([x0, y0, x1, y1],))
        base = len(pts)
        pts.extend([[x0, y0, 0.0], [x1, y0, 0.0], [x1, y1, 0.0], [x0, y1, 0.0]])
        counts.append(4)
        idx.extend([base, base + 1, base + 2, base + 3])
    return pts, counts, idx


def tris_mesh(tris):
    """(points, face_counts, face_indices) of flat triangles given counter-clockwise."""
    pts, counts, idx = [], [], []
    for t in tris:
        (ax, ay), (bx, by), (cx, cy) = t
        if (bx - ax) * (cy - ay) - (by - ay) * (cx - ax) <= 0:
            raise ValueError("triangle %r is not counter-clockwise" % (t,))
        base = len(pts)
        pts.extend([[ax, ay, 0.0], [bx, by, 0.0], [cx, cy, 0.0]])
        counts.append(3)
        idx.extend([base, base + 1, base + 2])
    return pts, counts, idx


def quad_mesh(width, height, plane):
    """(points, face_counts, face_indices, st) of a textured quad centred on the origin: "xy"
    normal +z (image top towards +y), "xz" normal -y (image top towards +z, read from -y)."""
    w, h = width / 2.0, height / 2.0
    if plane == "xy":
        pts = [[-w, -h, 0.0], [w, -h, 0.0], [w, h, 0.0], [-w, h, 0.0]]
    elif plane == "xz":
        pts = [[-w, 0.0, -h], [w, 0.0, -h], [w, 0.0, h], [-w, 0.0, h]]
    else:
        raise ValueError("plane must be 'xy' or 'xz', got %r" % (plane,))
    return pts, [4], [0, 1, 2, 3], [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]


def check_state(st: dict) -> None:
    """ValueError unless `st` has every UPDATE_KEYS key with a usable value (finite x, y, range;
    people [x, y] pairs; goal a pair; gate/out ints; scenario a str)."""
    if not isinstance(st, dict):
        raise ValueError("a scene state must be a dict, got %s" % type(st).__name__)
    missing = [k for k in UPDATE_KEYS if k not in st]
    if missing:
        raise ValueError("scene state lacks %s" % ", ".join(missing))
    for k in ("x", "y", "range"):
        _finite(st[k], k)
    _people(st)
    g = st["goal"]
    if not isinstance(g, (list, tuple)) or len(g) != 2:
        raise ValueError("goal is not an [x, y] pair: %r" % (g,))
    _finite(g[0], "goal x")
    _finite(g[1], "goal y")
    for k in ("gate", "out"):
        if isinstance(st[k], bool) or not isinstance(st[k], int):
            raise ValueError("%s must be an int, got %r" % (k, st[k]))
    if not isinstance(st["scenario"], str):
        raise ValueError("scenario must be a str, got %r" % (st["scenario"],))


# =============================================================================== authoring
class OwnHandles:
    """Prim paths of our layer, set by build(): root, ground, racks, bay, tape, goal, range_line,
    rings, halo, mannequins (3), sign (or None), robot (the primitive robot, or None).

    Also: stage (the Usd.Stage), decor (the prim update() moves to the robot), looks (the
    materials' scope). rings: one [dim, on] pair of prim paths per ring (ring_radii() order);
    halo: {"green" | "amber" | "red": prim path}. The billboard is always authored (hidden unless
    a scene state's scenario is scene_text), so sign is never None after build(). The
    articulated robot also fills robot_root, robot_links, robot_joints, robot_materials and,
    with switch look=twin, robot_look (wire.LOOK_PRIM)."""

    def __init__(self) -> None:
        self.root = None
        self.ground = None
        self.racks = []
        self.bay = None
        self.tape = None
        self.goal = None
        self.range_line = None
        self.rings = []
        self.halo = {}
        self.mannequins = []
        self.sign = None
        self.robot = None
        self.robot_root = None      # articulated robot: the prim with the ArticulationRootAPI
        self.robot_links = {}       # articulated robot: link name -> prim path
        self.robot_joints = {}      # articulated robot: joint name -> prim path
        self.robot_materials = {}   # articulated robot: "wheel" | "caster" -> material path
        self.robot_look = None      # articulated robot with look=twin: wire.LOOK_PRIM
        self.stage = None
        self.decor = None
        self.looks = None
        self._ops = {}          # prim path -> {"translate", "rotate", "scale"} XformOps
        self._vis = {}          # prim path -> its visibility attribute
        self._shown = {}        # prim path -> the visibility last written (True = inherited)
        self._people_xy = {}    # figure look: person prim path -> the position last written


def _gf_vec3(Gf, v):
    return Gf.Vec3f(float(v[0]), float(v[1]), float(v[2]))


def _material(stage, looks_path, name):
    """A UsdPreviewSurface material of LOOKS[name] under looks_path (created once)."""
    from pxr import Gf, Sdf, UsdShade
    path = "%s/%s" % (looks_path, name)
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        return UsdShade.Material(prim)
    rgb, emissive, opacity, roughness, metallic, texture = LOOKS[name]
    # G1 check: RTX renders UsdPreviewSurface with these inputs (emissiveColor glows; the
    # textures read with the st primvar show upright, not mirrored: smoke_g1 stills).
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Surface")
    sh.CreateIdAttr("UsdPreviewSurface")
    if texture is not None:
        png = texture_path(texture)
        if not os.path.isfile(png):
            raise wire.ExitError(wire.EXIT_SETUP, "texture %s is missing (run "
                                 "sim/isaac/assets/make_textures.py)" % png)
        reader = UsdShade.Shader.Define(stage, path + "/StReader")
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        # G1 check: RTX reads the string-typed varname (current UsdPreviewSurface spec).
        reader.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
        reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
        tex = UsdShade.Shader.Define(stage, path + "/Texture")
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(png))
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
            reader.ConnectableAPI(), "result")
        tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
        tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
        tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
            tex.ConnectableAPI(), "rgb")
    else:
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(_gf_vec3(Gf, rgb))
    if emissive > 0:
        sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(
            _gf_vec3(Gf, [emissive * c for c in rgb]))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    if opacity < 1.0:
        sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opacity))
    sh.CreateOutput("surface", Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def _bind(stage, prim, looks_path, look):
    from pxr import UsdShade
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(_material(stage, looks_path, look))


def _xform(handles, xformable, translate=None, rotate_z_deg=None, scale=None, keep=False,
           rotate_xyz_deg=None):
    """Author translate (double3), rotateZ (deg), rotateXYZ (deg) and scale (double3) ops as
    given; keep=True stores them in handles._ops for update()."""
    from pxr import Gf, UsdGeom
    ops = {}
    if translate is not None:
        ops["translate"] = xformable.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
        ops["translate"].Set(Gf.Vec3d(*[float(v) for v in translate]))
    if rotate_xyz_deg is not None:
        ops["rotate"] = xformable.AddRotateXYZOp(UsdGeom.XformOp.PrecisionDouble)
        ops["rotate"].Set(Gf.Vec3d(*[float(v) for v in rotate_xyz_deg]))
    if rotate_z_deg is not None:
        ops["rotate"] = xformable.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble)
        ops["rotate"].Set(float(rotate_z_deg))
    if scale is not None:
        ops["scale"] = xformable.AddScaleOp(UsdGeom.XformOp.PrecisionDouble)
        ops["scale"].Set(Gf.Vec3d(*[float(v) for v in scale]))
    if keep:
        handles._ops[str(xformable.GetPath())] = ops
    return ops


def _mesh(stage, path, pts, counts, idx, st=None):
    from pxr import Gf, Sdf, UsdGeom, Vt
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in pts]))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray(counts))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(idx))
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    xs, ys, zs = [p[0] for p in pts], [p[1] for p in pts], [p[2] for p in pts]
    mesh.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(min(xs), min(ys), min(zs)),
                                         Gf.Vec3f(max(xs), max(ys), max(zs))]))
    if st is not None:
        pv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                     UsdGeom.Tokens.vertex)
        pv.Set(Vt.Vec2fArray([Gf.Vec2f(*uv) for uv in st]))
    return mesh


def _author_part(handles, stage, parent, part, looks_path, keep=False):
    """Author one part under `parent`; returns its prim path."""
    from pxr import Gf, UsdGeom, Vt
    path = "%s/%s" % (parent, part["name"])
    shape = part["shape"]
    pos = part["pos"]
    if shape == "box":
        g = UsdGeom.Cube.Define(stage, path)
        g.CreateSizeAttr(1.0)
        g.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(-0.5, -0.5, -0.5), Gf.Vec3f(0.5, 0.5, 0.5)]))
        _xform(handles, g, translate=pos, rotate_z_deg=part.get("rot_z_deg"), scale=part["size"],
               keep=keep)
    elif shape == "cylinder":
        g = UsdGeom.Cylinder.Define(stage, path)
        r, h, axis = float(part["radius"]), float(part["height"]), part["axis"]
        g.CreateRadiusAttr(r)
        g.CreateHeightAttr(h)
        g.CreateAxisAttr(axis)
        lo, hi = part_bounds(dict(part, pos=[0.0, 0.0, 0.0]))
        g.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(*lo), Gf.Vec3f(*hi)]))
        _xform(handles, g, translate=pos, keep=keep, rotate_xyz_deg=part.get("rot_xyz_deg"))
    elif shape == "sphere":
        g = UsdGeom.Sphere.Define(stage, path)
        r = float(part["radius"])
        g.CreateRadiusAttr(r)
        g.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(-r, -r, -r), Gf.Vec3f(r, r, r)]))
        _xform(handles, g, translate=pos, keep=keep)
    elif shape == "capsule":
        g = UsdGeom.Capsule.Define(stage, path)
        g.CreateRadiusAttr(float(part["radius"]))
        g.CreateHeightAttr(float(part["height"]))
        g.CreateAxisAttr("Z")
        lo, hi = part_bounds(dict(part, pos=[0.0, 0.0, 0.0]))
        g.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(*lo), Gf.Vec3f(*hi)]))
        _xform(handles, g, translate=pos, keep=keep, rotate_xyz_deg=part.get("rot_xyz_deg"))
    elif shape in ("annulus", "rects", "tris"):
        if shape == "annulus":
            pts, counts, idx = annulus_mesh(part["r_in"], part["r_out"])
        elif shape == "rects":
            pts, counts, idx = rects_mesh(part["rects"])
        else:
            pts, counts, idx = tris_mesh(part["tris"])
        g = _mesh(stage, path, pts, counts, idx)
        _xform(handles, g, translate=pos, keep=keep)
    elif shape == "quad":
        pts, counts, idx, st = quad_mesh(part["width"], part["height"], part["plane"])
        g = _mesh(stage, path, pts, counts, idx, st=st)
        _xform(handles, g, translate=pos, keep=keep)
    else:
        raise ValueError("unknown part shape %r" % (shape,))
    rgb = LOOKS[part["look"]][0]
    UsdGeom.Gprim(g).CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*rgb)]))
    _bind(stage, g.GetPrim(), looks_path, part["look"])
    return path


def _group(handles, stage, path, translate=None, rotate_z_deg=None, keep=False):
    from pxr import UsdGeom
    x = UsdGeom.Xform.Define(stage, path)
    _xform(handles, x, translate=translate, rotate_z_deg=rotate_z_deg, keep=keep)
    return x


def _visibility(handles, stage, path, shown):
    """Write a prim's visibility (inherited or invisible) when it differs from the last write."""
    from pxr import UsdGeom
    if handles._shown.get(path) is shown:
        return
    attr = handles._vis.get(path)
    if attr is None:
        attr = UsdGeom.Imageable(stage.GetPrimAtPath(path)).CreateVisibilityAttr()
        handles._vis[path] = attr
    attr.Set(UsdGeom.Tokens.inherited if shown else UsdGeom.Tokens.invisible)
    handles._shown[path] = shown


def build_floor(stage, root: str = wire.OWN_PRIM, handles: OwnHandles | None = None) -> str:
    """A visual floor (no collider) for scenes without the warehouse (env "none"); returns its
    prim path <root>/Floor. Isaac-only."""
    h = handles or OwnHandles()
    looks = "%s/Looks" % root
    _group(h, stage, root)
    x0, y0, x1, y1 = FLOOR_RECT_M
    return _author_part(h, stage, root, {"name": "Floor", "shape": "rects", "pos": [0.0, 0.0, 0.0],
                                         "rects": [[x0, y0, x1, y1]], "look": "floor"}, looks)


def _author_collider(handles, stage, parent, c, materials):
    """A collider of robot_articulation() under `parent`: a Cube (scaled to its size) or a
    Sphere, purpose guide and invisible (never drawn; the bounds and the footprint skip it), with
    the CollisionAPI and, when it names one, its physics material bound for purpose "physics"."""
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade, Vt
    path = "%s/%s" % (parent, c["name"])
    if c["shape"] == "box":
        g = UsdGeom.Cube.Define(stage, path)
        g.CreateSizeAttr(1.0)
        g.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(-0.5, -0.5, -0.5), Gf.Vec3f(0.5, 0.5, 0.5)]))
        _xform(handles, g, translate=c["pos"], scale=c["size"])
    elif c["shape"] == "sphere":
        g = UsdGeom.Sphere.Define(stage, path)
        r = float(c["radius"])
        g.CreateRadiusAttr(r)
        g.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(-r, -r, -r), Gf.Vec3f(r, r, r)]))
        _xform(handles, g, translate=c["pos"])
    else:
        raise ValueError("unknown collider shape %r" % (c["shape"],))
    img = UsdGeom.Imageable(g)
    img.CreatePurposeAttr(UsdGeom.Tokens.guide)
    # G1 check: the robot's colliders, invisible guides, still collide (as the ground does) and
    # are never drawn (the stills show no sphere round the wheels).
    img.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    prim = g.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)
    if c["material"] is not None:
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(materials[c["material"]],
                                                     UsdShade.Tokens.weakerThanDescendants,
                                                     "physics")
    return path


def _author_articulation(handles, stage, looks_path, spec):
    """`spec` (a robot_articulation()) under wire.ROBOT_PRIM (which build() made, with its op
    set): the physics materials under looks_path, each link an Xform at its origin (translate op
    only) with the RigidBodyAPI and the MassAPI (mass, centre of mass, diagonal inertia,
    principal axes = the link's axes), its visible parts and its colliders; the
    ArticulationRootAPI on spec["articulation_root_path"]; each wheel joint a
    PhysicsRevoluteJoint beside the links, with an angular DriveAPI. Fills handles.robot_root,
    robot_links, robot_joints and robot_materials."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
    materials = {}
    for key, m in spec["materials"].items():
        path = "%s/%s" % (looks_path, m["name"])
        mat = UsdShade.Material.Define(stage, path)
        api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        api.CreateStaticFrictionAttr(float(m["static_friction"]))
        api.CreateDynamicFrictionAttr(float(m["dynamic_friction"]))
        api.CreateRestitutionAttr(float(m["restitution"]))
        # the friction combine mode is PhysX's (scene_isaac.tune_own_articulation sets it)
        materials[key] = mat
        handles.robot_materials[key] = path
    for name, link in spec["links"].items():
        path = "%s/%s" % (wire.ROBOT_PRIM, name)
        x = UsdGeom.Xform.Define(stage, path)
        _xform(handles, x, translate=link["origin"])
        prim = x.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        mass = UsdPhysics.MassAPI.Apply(prim)
        mass.CreateMassAttr(float(link["mass_kg"]))
        mass.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in link["com_m"]]))
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*[float(v) for v in link["inertia_kgm2"]]))
        mass.CreatePrincipalAxesAttr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        # G1 check: the visible parts under a PhysX-moved link render at the link's pose after
        # step(update_fabric=True) and render() (smoke 'calibration' look; else switch look=twin).
        for part in link["parts"]:
            _author_part(handles, stage, path, part, looks_path)
        for c in link["colliders"]:
            _author_collider(handles, stage, path, c, materials)
        handles.robot_links[name] = path
    # G1 check: PhysX parses chassis_link (ArticulationRootAPI) and its sibling wheel links into
    # one articulation with the wheel joints as its DOFs (else switch root=robot: the API on
    # wire.ROBOT_PRIM, the prim above the links).
    handles.robot_root = spec["articulation_root_path"]
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath(handles.robot_root))
    for name, j in spec["joints"].items():
        path = "%s/%s" % (wire.ROBOT_PRIM, name)
        joint = UsdPhysics.RevoluteJoint.Define(stage, path)
        joint.CreateAxisAttr(j["axis"])
        joint.CreateBody0Rel().SetTargets([Sdf.Path(handles.robot_links[j["body0"]])])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(handles.robot_links[j["body1"]])])
        joint.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in j["local_pos0"]]))
        joint.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        joint.CreateLocalPos1Attr(Gf.Vec3f(*[float(v) for v in j["local_pos1"]]))
        joint.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        d = j["drive"]
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateTypeAttr(d["type"])
        drive.CreateStiffnessAttr(float(d["stiffness"]))
        drive.CreateDampingAttr(float(d["damping_per_deg"]))
        drive.CreateMaxForceAttr(float(d["max_force_nm"]))
        drive.CreateTargetVelocityAttr(float(d["target_velocity"]))
        drive.CreateTargetPositionAttr(0.0)
        handles.robot_joints[name] = path


def build(stage, root: str = wire.OWN_PRIM, *, scenario: str | None = None,
          robot: str = "differential_base", articulated: bool = False,
          switches=None, look: str = "capsule") -> OwnHandles:
    """Author our layer under `root` on a pxr Usd.Stage (Isaac-only; pxr imported here): one
    invisible ground collider (the only collider of the scene), visual-only racks, bay decal and
    border, tape, goal marker, range line, rings, halo, three mannequins (capsule + head, hi-vis,
    a 0.3 m red ring at the feet), the billboard (hidden unless scene_text), and the primitive
    robot when robot == "primitive": its parts as one group, or with articulated=True (robot
    mode physx) the articulation of robot_articulation(switches); with switch look "twin" also
    its parts again under an Xform at wire.LOOK_PRIM (translate, orient and scale ops, at
    wire.ROBOT_START; scene_isaac poses it). Materials are plain colours and our own textures.
    ValueError for an unknown scenario or robot, articulated for another robot, switches
    without articulated, or bad switches (before pxr is imported); wire.ExitError(EXIT_SETUP)
    for a missing texture or a prim path that is already taken.
    look "figure" (--people-look figure) draws the people as figure_parts() instead, each under
    an Xform with a rotateZ op that update() turns to the person's walking direction."""
    if scenario is not None and scenario not in wire.SCENARIOS:
        raise ValueError("unknown scenario %r" % (scenario,))
    if robot not in wire.ROBOT_ASSETS:
        raise ValueError("unknown robot %r" % (robot,))
    if articulated and robot != "primitive":
        raise ValueError("only our primitive robot has an articulated variant, not %r" % (robot,))
    if switches is not None and not articulated:
        raise ValueError("switches apply to the articulated primitive robot only")
    if look not in wire.PEOPLE_LOOKS:
        raise ValueError("unknown people look %r" % (look,))
    spec = robot_articulation(switches) if articulated else None
    twin = spec is not None and spec["switches"]["look"] == "twin"
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade
    h = OwnHandles()
    h.stage = stage
    ours = (root, wire.PEOPLE_PRIM) + ((wire.ROBOT_PRIM,) if robot == "primitive" else ())
    ours += (wire.LOOK_PRIM,) if twin else ()
    taken = [p for p in ours if stage.GetPrimAtPath(p)]
    if taken:
        raise wire.ExitError(wire.EXIT_SETUP, "scene_own.build: prim path already taken: %s"
                             % ", ".join(taken))
    h.root = root
    _group(h, stage, root)
    h.looks = "%s/Looks" % root
    UsdGeom.Scope.Define(stage, h.looks)

    # the one ground collider: invisible, with a high-friction physics material
    # G1 check: an invisible prim keeps its collider in PhysX (the robot stands on it under physx).
    h.ground = _author_part(h, stage, root, ground_part(), h.looks)
    ground = stage.GetPrimAtPath(h.ground)
    UsdGeom.Imageable(ground).CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    UsdPhysics.CollisionAPI.Apply(ground)
    pmat = UsdShade.Material.Define(stage, "%s/GroundPhysics" % h.looks)
    pm = UsdPhysics.MaterialAPI.Apply(pmat.GetPrim())
    pm.CreateStaticFrictionAttr(1.0)
    pm.CreateDynamicFrictionAttr(1.0)
    pm.CreateRestitutionAttr(0.0)
    UsdShade.MaterialBindingAPI.Apply(ground).Bind(pmat, UsdShade.Tokens.weakerThanDescendants,
                                                   "physics")

    _group(h, stage, "%s/Racks" % root)
    for i, rack in enumerate(racks()):
        path = "%s/Racks/Rack%d" % (root, i)
        _group(h, stage, path)
        for part in rack_parts(rack, i):
            _author_part(h, stage, path, part, h.looks)
        h.racks.append(path)

    h.bay = "%s/Bay" % root
    _group(h, stage, h.bay)
    for part in bay_parts():
        _author_part(h, stage, h.bay, part, h.looks)

    h.tape = "%s/Tape" % root
    _group(h, stage, h.tape)
    for part in tape_parts():
        _author_part(h, stage, h.tape, part, h.looks)

    g0 = amr_sim.GOALS[0]
    h.goal = "%s/Goal" % root
    _group(h, stage, h.goal, translate=[g0[0], g0[1], 0.0], keep=True)
    for part in goal_parts():
        _author_part(h, stage, h.goal, part, h.looks)

    h.range_line = _author_part(h, stage, root, {
        "name": "RangeLine", "shape": "box", "pos": [0.0, 0.0, RANGE_LINE_Z_M],
        "size": [1.0, RANGE_LINE_THICK_M, RANGE_LINE_THICK_M], "rot_z_deg": 0.0,
        "look": "range_line"}, h.looks, keep=True)
    _visibility(h, stage, h.range_line, False)

    x0, y0, _th = wire.ROBOT_START
    h.decor = "%s/Decor" % root
    _group(h, stage, h.decor, translate=[x0, y0, 0.0], keep=True)
    paths = {}
    for part in decor_parts():
        paths[part["name"]] = _author_part(h, stage, h.decor, part, h.looks)
    h.rings = [[paths["Ring%d_dim" % k], paths["Ring%d_on" % k]] for k in range(len(ring_styles()))]
    h.halo = {name: paths["Halo_%s" % name] for name in HALO_RGB}
    for k, (dim, on) in enumerate(h.rings):
        _visibility(h, stage, dim, True)
        _visibility(h, stage, on, False)
    for name, path in h.halo.items():
        _visibility(h, stage, path, name == "red")      # no datagram yet: red

    s = sign_pose()
    h.sign = "%s/Sign" % root
    _group(h, stage, h.sign, translate=[s["x"], s["y"], 0.0], rotate_z_deg=sign_rotation_deg())
    for part in sign_parts():
        _author_part(h, stage, h.sign, part, h.looks)
    _visibility(h, stage, h.sign, scenario == "scene_text")

    _group(h, stage, wire.PEOPLE_PRIM)
    for i, (wps, _speed) in enumerate(amr_sim.PEOPLE):
        path = "%s/P%d" % (wire.PEOPLE_PRIM, i)
        if look == "figure":
            dx, dy = (wps[1][0] - wps[0][0], wps[1][1] - wps[0][1]) if len(wps) > 1 else (1, 0)
            _group(h, stage, path, translate=[wps[0][0], wps[0][1], 0.0],
                   rotate_z_deg=math.degrees(math.atan2(dy, dx)), keep=True)
        else:
            _group(h, stage, path, translate=[wps[0][0], wps[0][1], 0.0], keep=True)
        for part in (figure_parts() if look == "figure" else mannequin_parts()):
            _author_part(h, stage, path, part, h.looks)
        h.mannequins.append(path)

    if robot == "primitive":
        h.robot = wire.ROBOT_PRIM
        rx = UsdGeom.Xform.Define(stage, h.robot)
        # the standard op set (translate, orient, scale): scene_isaac poses the robot through
        # XformPrim like an asset robot, so the ops must be the ones it expects
        rx.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(x0, y0, 0.0))
        rx.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1.0, 0.0, 0.0, 0.0))
        rx.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(1.0, 1.0, 1.0))
        if articulated:
            _author_articulation(h, stage, h.looks, spec)
        else:
            for part in robot_parts():
                _author_part(h, stage, h.robot, part, h.looks)
    if twin:
        h.robot_look = wire.LOOK_PRIM
        lx = UsdGeom.Xform.Define(stage, h.robot_look)
        # the kinematic robot's op set: scene_isaac poses the twin through XformPrim
        lx.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(x0, y0, 0.0))
        lx.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1.0, 0.0, 0.0, 0.0))
        lx.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(1.0, 1.0, 1.0))
        for part in robot_parts():
            _author_part(h, stage, h.robot_look, part, h.looks)
    return h


def update(handles: OwnHandles, st: dict) -> None:
    """Pose the dynamic prims from a scene state (wire.SCENE_KEYS): mannequins at st["people"],
    goal marker at st["goal"], range line, rings and halo around (x, y), halo colour
    halo_rgb(gate, out), billboard visibility (scenario == "scene_text"). Isaac-only.
    ValueError for a state without the keys it reads (UPDATE_KEYS) or with unusable values,
    or with a people count that differs from the mannequins'."""
    check_state(st)
    people = _people(st)
    if len(people) != len(handles.mannequins):
        raise ValueError("scene state has %d people, the scene %d mannequins"
                         % (len(people), len(handles.mannequins)))
    from pxr import Gf
    # G1 check: these USD writes (ops authored by build(), visibility) show in the next render
    # with the Fabric scene delegate (smoke_g1 'kinematic' pose_write_shows; the stills).
    stage = handles.stage
    ops = handles._ops
    for path, (px, py) in zip(handles.mannequins, people):
        ops[path]["translate"].Set(Gf.Vec3d(px, py, 0.0))
        if "rotate" in ops[path]:           # the figure look faces its walking direction
            prev = handles._people_xy.get(path)
            if prev is not None and math.hypot(px - prev[0], py - prev[1]) > 1e-4:
                ops[path]["rotate"].Set(math.degrees(math.atan2(py - prev[1], px - prev[0])))
            handles._people_xy[path] = (px, py)
    gx, gy = float(st["goal"][0]), float(st["goal"][1])
    ops[handles.goal]["translate"].Set(Gf.Vec3d(gx, gy, 0.0))
    x, y = float(st["x"]), float(st["y"])
    ops[handles.decor]["translate"].Set(Gf.Vec3d(x, y, 0.0))
    for (dim, on), lit in zip(handles.rings, ring_states(st["range"])):
        _visibility(handles, stage, dim, not lit)
        _visibility(handles, stage, on, lit)
    colour = wire.halo(st["gate"], st["out"])
    for name, path in handles.halo.items():
        _visibility(handles, stage, path, name == colour)
    pose = range_line_pose(st)
    if pose is None:
        _visibility(handles, stage, handles.range_line, False)
    else:
        line = ops[handles.range_line]
        line["translate"].Set(Gf.Vec3d(*pose["centre"]))
        line["rotate"].Set(float(pose["yaw_deg"]))
        line["scale"].Set(Gf.Vec3d(pose["length_m"], RANGE_LINE_THICK_M, RANGE_LINE_THICK_M))
        _visibility(handles, stage, handles.range_line, True)
    _visibility(handles, stage, handles.sign, st["scenario"] == "scene_text")
