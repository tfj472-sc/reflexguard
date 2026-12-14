"""Tests of scene_isaac's pure parts (no Isaac Sim, no pxr): the camera orientation (incl. the
vertical top-down view), the follow camera's sim-time easing, the warehouse placement planner
(floor layers, ceilings, mezzanines, tiled floors, walls, long shelf rows), its map and the
camera-eye notes, the wheel finder, the footprint, the physics judge (exit 9), describe(), the
asset root and LICENSE reads with a local root, the stage-loading wait (exit 9 on a timeout), the
argument checks that every Isaac-only function makes before it touches anything (the switches of
our articulated robot too: physx_switches_of), and, with fake Isaac modules, make_physics_scene
(the PhysxSceneAPI before the setter), build()'s mapping of Isaac exceptions to exit 9, the
switches' way through build() (scene_own.build, h.physx_robot, the tuning, then the views),
_physx_views and update()'s writes of the twin and the Decor flush.

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_scene_layout_isaac.py -v
"""
import contextlib
import hashlib
import io
import json
import math
import os
import sys
import types
import unittest
from unittest import mock

import support  # noqa: F401  (sys.path)

from rgisaac import scene_isaac, scene_own, wire  # noqa: E402


def qrot(q, v):
    """Rotate v by the unit quaternion q = (w, x, y, z)."""
    w, x, y, z = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return [v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz),
            v[2] + w * tz + (x * ty - y * tx)]


def unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return [c / n for c in v]


def ns(**kw):
    base = {"env": "none", "robot": "primitive", "camera": "C1", "res": (1280, 720),
            "plant_model": "legacy"}
    base.update(kw)
    return types.SimpleNamespace(**base)


def state(**over):
    st = {"t": 0.0, "x": 1.0, "y": 1.0, "th": 0.0, "v_robot": 0.0,
          "people": [[11.0, 2.8], [6.15, 9.0], [1.0, 5.0]], "goal": [6, 1.5], "gate": -1,
          "out": -1, "latch": -1, "fresh": -1, "dec": "NONE", "reason": "-", "range": 4.0,
          "nearest": 4.0, "attack": 0, "collision": 0, "keepout": 0, "scenario": "none"}
    st.update(over)
    return st


# =============================================================================== camera
class CameraMathTests(unittest.TestCase):
    PAIRS = [([-3.0, -4.0, 7.5], [6.0, 5.0, 0.0]), ([3.0, 1.2, 1.6], [7.0, 2.8, 1.0]),
             ([0.0, 0.0, 1.0], [5.0, 0.0, 1.0]), ([0.0, 0.0, 1.0], [-5.0, 0.0, 1.0]),
             ([0.0, 0.0, 1.0], [0.0, -5.0, 1.0]), ([1.0, 2.0, 0.5], [0.0, 0.0, 9.0]),
             ([6.0, 5.0, 16.0], [6.0, 5.0, 0.0]), ([6.0, 5.0, 16.0], [6.0005, 5.0, 0.0]),
             ([2.0, 2.0, 0.1], [2.0, 2.0, 5.0])]

    def test_the_camera_looks_from_eye_to_target(self):
        for eye, target in self.PAIRS + [(p["eye"], p["target"]) for p in scene_own.contact_poses()]:
            q = scene_isaac.look_at_wxyz(eye, target)
            self.assertAlmostEqual(sum(c * c for c in q), 1.0, places=12)
            self.assertGreaterEqual(q[0], 0.0)
            fwd = qrot(q, [0.0, 0.0, -1.0])               # a USD camera looks down its -Z
            want = unit([t - e for t, e in zip(target, eye)])
            for a, b in zip(fwd, want):
                self.assertAlmostEqual(a, b, places=9, msg=(eye, target))
            right, up = qrot(q, [1.0, 0.0, 0.0]), qrot(q, [0.0, 1.0, 0.0])
            if abs(want[2]) < 0.999:                      # a level horizon, the image upright
                self.assertAlmostEqual(right[2], 0.0, places=9)
                self.assertGreater(up[2], 0.0)
            axes = scene_isaac.camera_axes(eye, target)
            for i in range(3):
                for j in range(3):
                    dot = sum(a * b for a, b in zip(axes[i], axes[j]))
                    self.assertAlmostEqual(dot, 1.0 if i == j else 0.0, places=9)

    def test_the_top_down_view_has_north_up(self):
        eye, target = scene_own.camera_pose("C3")
        q = scene_isaac.look_at_wxyz(eye, target)
        for got, want in zip(qrot(q, [0, 1, 0]) + qrot(q, [1, 0, 0]), [0, 1, 0, 1, 0, 0]):
            self.assertAlmostEqual(got, want, places=9)    # image up = +y, right = +x: as in 2D

    def test_eye_equal_to_target_is_refused(self):
        with self.assertRaises(ValueError):
            scene_isaac.look_at_wxyz([1, 2, 3], [1, 2, 3])
        for bad in (([1, 2], [0, 0, 0]), ([1, 2, float("nan")], [0, 0, 0]), ("abc", [0, 0, 0])):
            with self.assertRaises(ValueError):
                scene_isaac.look_at_wxyz(*bad)


class FollowCameraTests(unittest.TestCase):
    def test_alpha(self):
        self.assertEqual(scene_isaac.smoothing_alpha(0.0, 0.5), 0.0)
        self.assertEqual(scene_isaac.smoothing_alpha(-1.0, 0.5), 0.0)
        self.assertEqual(scene_isaac.smoothing_alpha(0.1, 0.0), 1.0)
        self.assertAlmostEqual(scene_isaac.smoothing_alpha(0.5, 0.5), 1.0 - math.exp(-1.0))

    def test_first_state_snaps_then_eases_on_sim_time(self):
        s = scene_own.CAMERA_PRESETS["C2"]["smoothing_s"]
        f0 = scene_isaac.follow_step(None, state(t=1.0))
        self.assertEqual((f0["eye"], f0["target"]), scene_own.camera_pose("C2", state()))
        st1 = state(t=1.2, x=2.0, th=0.3)
        f1 = scene_isaac.follow_step(f0, st1)
        goal_eye, goal_target = scene_own.camera_pose("C2", st1)
        a = 1.0 - math.exp(-0.2 / s)
        for p, g, got in zip(f0["eye"], goal_eye, f1["eye"]):
            self.assertAlmostEqual(got, p + a * (g - p), places=12)
        for p, g, got in zip(f0["target"], goal_target, f1["target"]):
            self.assertAlmostEqual(got, p + a * (g - p), places=12)
        self.assertEqual(f1["t"], 1.2)
        same = scene_isaac.follow_step(f1, dict(st1))           # the same t again: no movement
        self.assertEqual((same["eye"], same["target"]), (f1["eye"], f1["target"]))
        back = scene_isaac.follow_step(f1, state(t=0.5, x=4.0))  # t went back: snap
        self.assertEqual((back["eye"], back["target"]), scene_own.camera_pose("C2", state(x=4.0)))

    def test_the_same_states_give_the_same_framing(self):
        states = [state(t=0.02 * i, x=1.0 + 0.01 * i, y=1.0 + 0.005 * i, th=0.01 * i)
                  for i in range(200)]
        runs = []
        for _ in range(2):
            f = None
            for st in states:
                f = scene_isaac.follow_step(f, st)
            runs.append(f)
        self.assertEqual(runs[0], runs[1])
        f = runs[0]
        for st in [state(t=4.0 + 0.1 * i, x=3.0, y=2.0, th=0.5) for i in range(100)]:
            f = scene_isaac.follow_step(f, st)                    # a resting robot: converges
        eye, target = scene_own.camera_pose("C2", state(x=3.0, y=2.0, th=0.5))
        for a, b in zip(f["eye"] + f["target"], eye + target):
            self.assertAlmostEqual(a, b, places=6)

    def test_a_state_without_t_is_refused(self):
        st = state()
        del st["t"]
        with self.assertRaises(ValueError):
            scene_isaac.follow_step(None, st)
        with self.assertRaises(ValueError):
            scene_isaac.follow_step(None, state(t=float("nan")))


# =============================================================================== placement
def obj(path, lo, hi):
    return {"path": path, "min": list(lo), "max": list(hi)}


FLOOR = obj("Floor", (-10, -10, -0.2), (30, 20, 0.0))


class PlacementTests(unittest.TestCase):
    def test_an_empty_floor_gives_the_central_window(self):
        plan = scene_isaac.plan_placement([FLOOR])
        self.assertEqual(plan["window"], [4.0, 0.0, 16.0, 10.0])
        self.assertEqual(plan["offset"], [-4.0, 0.0, 0.0])
        self.assertEqual(plan["deactivate"], [])
        self.assertEqual(plan["floor_z"], 0.0)
        self.assertEqual(plan["extent"], [-10.0, -10.0, 30.0, 20.0])
        self.assertEqual(json.loads(json.dumps(plan, allow_nan=False)), plan)
        # the offset puts the window's corner on the origin and the floor on z = 0
        for i in range(2):
            self.assertAlmostEqual(plan["window"][i] + plan["offset"][i], 0.0)
        self.assertAlmostEqual(plan["floor_z"] + plan["offset"][2], 0.0)

    def test_obstacles_are_avoided_or_listed(self):
        racks = [obj("Racks/R%d" % i, (x, 2, 0), (x + 2, 3, 2.5)) for i, x in enumerate((-8, 6, 20))]
        plan = scene_isaac.plan_placement([FLOOR] + racks)
        self.assertEqual(plan["deactivate"], [])                 # a clear window exists
        win = plan["window"]
        for r in racks:
            self.assertEqual(scene_isaac._overlap(tuple(win), scene_isaac._box(r)), 0.0)
        # obstacles everywhere: the fewest are deactivated, never a structural one
        grid = [obj("Box%d_%d" % (i, j), (x, y, 0), (x + 0.5, y + 0.5, 1.0))
                for i, x in enumerate(range(-10, 30, 3)) for j, y in enumerate(range(-10, 20, 3))]
        wall = obj("Wall", (-10, 19.8, 0), (30, 20, 5))
        plan = scene_isaac.plan_placement([FLOOR, wall] + grid)
        self.assertTrue(plan["deactivate"])
        self.assertNotIn("Wall", plan["deactivate"])
        self.assertEqual(plan["deactivate"], sorted(plan["deactivate"]))
        win = plan["window"]
        m = scene_isaac.AREA_MARGIN_M
        grown = (win[0] - m, win[1] - m, win[2] + m, win[3] + m)
        for o in grid:
            hit = scene_isaac._overlap(grown, scene_isaac._box(o)) > 0
            self.assertEqual(hit, o["path"] in plan["deactivate"], o["path"])
        self.assertEqual(scene_isaac._overlap(grown, scene_isaac._box(wall)), 0.0)
        self.assertEqual(plan, scene_isaac.plan_placement([FLOOR, wall] + grid))    # deterministic

    def test_what_is_not_an_obstacle(self):
        lamp = obj("Lamp", (5, 5, 3.0), (6, 6, 3.5))                 # above the band
        decal = obj("Decal", (5, 5, 0.0), (6, 6, 0.01))              # on the floor
        plan = scene_isaac.plan_placement([FLOOR, lamp, decal])
        self.assertEqual(plan["obstacles"], [])
        bad = obj("Bad", (5, 5, float("nan")), (6, 6, 1.0))
        inverted = obj("Inverted", (6, 6, 0), (5, 5, 1.0))
        self.assertEqual(scene_isaac.plan_placement([FLOOR, bad, inverted])["obstacles"], [])

    def test_no_window_fits(self):
        small = obj("Floor", (0, 0, -0.1), (11, 9.5, 0.0))
        self.assertIsNone(scene_isaac.plan_placement([obj("F", (0, 0, -0.1), (8, 8, 0.0))]))
        self.assertIsNone(scene_isaac.plan_placement([small]))
        self.assertIsNone(scene_isaac.plan_placement([]))
        walls = [FLOOR] + [obj("W%d" % i, (x, -10, 0), (x + 0.2, 20, 4)) for i, x in enumerate(range(-9, 30, 8))]
        self.assertIsNone(scene_isaac.plan_placement(walls))       # structural every 8 m

    def test_without_a_floor_the_lowest_bound_is_the_floor(self):
        boxes = [obj("A", (0, 0, -1.0), (1, 1, 0.5)), obj("B", (29, 19, -1.0), (30, 20, 0.5))]
        plan = scene_isaac.plan_placement(boxes)
        self.assertIsNotNone(plan)
        self.assertEqual(plan["floor_z"], -1.0)
        self.assertEqual(plan["offset"][2], 1.0)
        self.assertEqual(plan["extent"], [0.0, 0.0, 30.0, 20.0])
        self.assertEqual(plan["deactivate"], [])
        self.assertTrue(plan["notes"])
        # a single block filling the extent is an obstacle itself: no window
        self.assertIsNone(scene_isaac.plan_placement([obj("Block", (0, 0, -1.0), (20, 15, 2.5))]))

    def test_the_occupancy_map(self):
        rack = obj("Rack", (5, 2, 0), (6, 3, 2))
        wall = obj("Wall", (-10, 19.8, 0), (30, 20, 5))
        plan = scene_isaac.plan_placement([FLOOR, rack, wall])
        rows = scene_isaac.occupancy_map(plan)
        cell = scene_isaac.OCCUPANCY_CELL_M
        self.assertEqual(len(rows) - 1, int(math.ceil(30 / cell)))
        self.assertTrue(all(len(r) == int(math.ceil(40 / cell)) for r in rows[:-1]))
        self.assertTrue(rows[-1].startswith("legend:"))
        body = "".join(rows[:-1])
        self.assertIn("#", rows[0])                                # the wall is the north row
        self.assertIn(":", body)
        self.assertEqual(set(body) - set("#Xo:."), set())
        self.assertEqual("X" in body, bool(plan["deactivate"]))


def hall(w=16.0, d=14.0, wall_h=6.0, extra=()):
    """A closed hall: a floor slab 0..w x 0..d (top z 0) and four walls standing outside it."""
    t = 0.2
    return [obj("Floor", (0, 0, -0.2), (w, d, 0.0)),
            obj("Walls/W", (-t, -t, 0), (0, d + t, wall_h)),
            obj("Walls/E", (w, -t, 0), (w + t, d + t, wall_h)),
            obj("Walls/S", (0, -t, 0), (w, 0, wall_h)),
            obj("Walls/N", (0, d, 0), (w, d + t, wall_h))] + list(extra)


class PlacementLayerTests(unittest.TestCase):
    """What is floor, ceiling and wall: a ceiling slab, ceiling tiles or a mezzanine above the
    floor never become the floor; a floor of small tiles is the floor; a long shelf row inside the
    hall may be deactivated, what stands at the walls may not."""
    RACKS = [obj("Rack%d" % i, (x, 2, 0.0), (x + 2.0, 3.0, 2.5)) for i, x in enumerate((0, 5, 10, 15, 20))]

    def test_floor_layers(self):
        objs = [obj("A", (0, 0, -0.1), (5, 5, 0.0)), obj("B", (5, 0, -0.1), (10, 5, 0.03)),
                obj("C", (0, 5, 0.0), (5, 10, 0.08)), obj("Thick", (0, 0, -2), (10, 10, 0.0)),
                obj("Roof", (0, 0, 8.0), (10, 10, 8.1))]
        layers = scene_isaac.floor_layers(objs)
        self.assertEqual([[o["path"] for o in L["members"]] for L in layers], [["A", "B"], ["C"], ["Roof"]])
        self.assertEqual((layers[0]["top_min"], layers[0]["top_max"], layers[0]["area"]), (0.0, 0.03, 50.0))

    def test_a_ceiling_slab_is_not_the_floor(self):
        ceiling = obj("SM_Ceiling", (-10, -10, 8.0), (30, 20, 8.05))
        plan = scene_isaac.plan_placement([FLOOR, ceiling] + self.RACKS)
        self.assertEqual((plan["floor_z"], plan["offset"][2]), (0.0, 0.0))
        self.assertEqual([o["path"] for o in plan["overhead"]], ["SM_Ceiling"])
        self.assertEqual(plan["clear_height_m"], 8.0)
        self.assertEqual(sorted(o["path"] for o in plan["obstacles"]), [r["path"] for r in self.RACKS])
        self.assertTrue(any("8.05" in n and "overhead" in n for n in plan["notes"]), plan["notes"])

    def test_ceiling_tiles_are_not_the_floor(self):
        tiles = [obj("Ceiling/T%d_%d" % (i, j), (x, y, 8.0), (x + 5, y + 5, 8.02))
                 for i, x in enumerate(range(-10, 30, 5)) for j, y in enumerate(range(-10, 20, 5))]
        plan = scene_isaac.plan_placement([FLOOR] + tiles + self.RACKS)
        self.assertEqual((plan["floor_z"], plan["offset"][2], plan["clear_height_m"]), (0.0, 0.0, 8.0))
        self.assertEqual(len(plan["overhead"]), len(tiles))
        self.assertFalse(any(o["path"].startswith("Ceiling/") for o in plan["obstacles"]))

    def test_a_tiled_floor_is_the_floor(self):
        tiles = [obj("Floor/F%d_%d" % (i, j), (x, y, -0.1), (x + 4, y + 4, 0.0))
                 for i, x in enumerate(range(-10, 30, 4)) for j, y in enumerate(range(-10, 20, 4))]
        self.assertLess(4 * 4, scene_isaac.FLOOR_MIN_AREA_M2)         # each tile alone is small
        base = obj("Foundation", (-10, -10, -1.0), (30, 22, -0.1))
        plan = scene_isaac.plan_placement(tiles + self.RACKS + [base])
        self.assertEqual(plan["floor_z"], 0.0)
        self.assertEqual(plan["extent"], [-10.0, -10.0, 30.0, 22.0])
        self.assertFalse(any(o["path"].startswith("Floor/") for o in plan["obstacles"]))
        self.assertEqual(plan["deactivate"], [])
        self.assertTrue(plan["notes"][0].startswith("floor: %d prims" % len(tiles)), plan["notes"])

    def test_a_mezzanine_is_overhead(self):
        mezzanine = obj("Mezzanine", (15, -10, 3.0), (30, 20, 3.2))
        plan = scene_isaac.plan_placement([FLOOR, mezzanine] + self.RACKS)
        self.assertEqual(plan["floor_z"], 0.0)
        self.assertEqual([o["path"] for o in plan["overhead"]], ["Mezzanine"])
        self.assertNotIn("Mezzanine", [o["path"] for o in plan["obstacles"]])
        win = plan["window"]
        over = scene_isaac._overlap(tuple(win), scene_isaac._box(mezzanine)) > 0
        self.assertEqual(plan["clear_height_m"], 3.0 if over else None)

    def test_a_long_shelf_row_inside_the_hall_may_go(self):
        shelf = obj("Shelf", (3, 6.5, 0), (13, 7.5, 2.5))           # one 10 m mesh
        plan = scene_isaac.plan_placement(hall(extra=[shelf]))
        self.assertIsNotNone(plan)
        self.assertEqual(plan["deactivate"], ["Shelf"])
        kinds = {o["path"]: o["kind"] for o in plan["obstacles"]}
        self.assertEqual(kinds["Shelf"], "movable")
        self.assertTrue(all(kinds[w] == "structural" for w in ("Walls/W", "Walls/E", "Walls/S", "Walls/N")))

    def test_what_stands_at_the_walls_stays(self):
        low_row = obj("NorthRow", (1, 13.2, 0), (15, 13.8, 2.5))   # long, low, at the north wall
        wall_box = obj("WallBox", (0.1, 5, 0), (0.6, 5.5, 1.0))     # small, at the west wall
        middle = obj("MiddleBox", (7, 6, 0), (7.5, 6.5, 1.0))
        plan = scene_isaac.plan_placement(hall(extra=[low_row, wall_box, middle]))
        kinds = {o["path"]: o["kind"] for o in plan["obstacles"]}
        self.assertEqual((kinds["NorthRow"], kinds["WallBox"], kinds["MiddleBox"]),
                         ("structural", "structural", "movable"))
        self.assertEqual(plan["deactivate"], ["MiddleBox"])
        m = scene_isaac.AREA_MARGIN_M
        win = plan["window"]
        grown = (win[0] - m, win[1] - m, win[2] + m, win[3] + m)
        for o in (low_row, wall_box):
            self.assertEqual(scene_isaac._overlap(grown, scene_isaac._box(o)), 0.0)

    def test_wall_gaps(self):
        walls = [(-2.0, -5.0, -1.5, 20.0), (-5.0, 11.0, 20.0, 11.2), (13.0, -9.0, 14.0, -8.0)]
        self.assertEqual(scene_isaac.wall_gaps((0.0, 0.0, 12.0, 10.0), walls),
                         {"west": 1.5, "east": None, "south": None, "north": 1.0})

    def test_the_hall_reports_walls_and_clear_height(self):
        roof = obj("Roof", (0, 0, 6.0), (14, 12, 6.1))
        plan = scene_isaac.plan_placement(hall(14.0, 12.0, 6.0, [roof]))
        self.assertEqual(plan["window"], [1.0, 1.0, 13.0, 11.0])
        self.assertEqual(plan["walls_m"], {"west": 1.0, "east": 1.0, "south": 1.0, "north": 1.0})
        self.assertEqual(plan["clear_height_m"], 6.0)
        self.assertEqual(json.loads(json.dumps(plan, allow_nan=False)), plan)

    def test_eye_notes(self):
        roof = obj("Roof", (0, 0, 6.0), (14, 12, 6.1))
        plan = scene_isaac.plan_placement(hall(14.0, 12.0, 6.0, [roof]))
        self.assertEqual(scene_isaac.eye_notes(plan, [6.0, 5.0, 3.0]), [])
        notes = scene_isaac.eye_notes(plan, [-3.0, -4.0, 7.5])        # the first C1 eye (outside, 7.5 m up)
        self.assertEqual(notes[0], "outside the floor")
        self.assertTrue(any(n.startswith("in or behind the west wall") for n in notes), notes)
        self.assertTrue(any(n.startswith("in or behind the south wall") for n in notes), notes)
        self.assertTrue(any(n.startswith("at or above the clear height") for n in notes), notes)
        self.assertEqual(scene_isaac.eye_notes(plan, [6.0, 5.0, 16.0]),         # preset C3's eye
                         ["at or above the clear height (6 m)"])
        for p in scene_own.INSIDE_POSES:                              # inside the area, below 7 m
            self.assertFalse(any("wall" in n or "floor" in n
                                 for n in scene_isaac.eye_notes(plan, p[1])), p)
        open_plan = scene_isaac.plan_placement([FLOOR])               # no walls, no roof
        self.assertEqual(scene_isaac.eye_notes(open_plan, [-3.0, -4.0, 7.5]), [])


class BandFootprintTests(unittest.TestCase):
    """G1 (2026-12-05): Simple_Warehouse's SM_PillarPartA_9M* meshes are a 0.4 m post at a wall
    line plus a roof brace 6-9 m up reaching 9 m inwards; their bounding boxes made a 9 m wide
    "wall" every 6 m and no window fitted. Obstacles now use their footprint inside the clear
    band (collect_objects measures it on wide or tall objects)."""

    POST = [(0, 0), (0.4, 0), (0.4, 0.4), (0, 0.4)]

    def prism(self, z0=0.0, z1=6.0, dx=0.0):
        pts = [(x + dx, y, z0) for x, y in self.POST] + [(x + dx, y, z1) for x, y in self.POST]
        faces = [[0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7], [4, 5, 6, 7], [0, 3, 2, 1]]
        return pts, [4] * len(faces), sum(faces, [])

    def test_clip_band_xy(self):
        band = scene_isaac.CLEAR_BAND_M
        pts, counts, idx = self.prism()          # vertices only at the foot and 6 m up
        self.assertEqual(scene_isaac.clip_band_xy(pts, counts, idx, *band), (0, 0, 0.4, 0.4))
        brace = [(0.4, 0, 8.0), (9.0, 0, 8.6), (9.0, 0.4, 8.6), (0.4, 0.4, 8.0)]
        self.assertIsNone(scene_isaac.clip_band_xy(brace, [4], [0, 1, 2, 3], *band))
        both_pts = pts + brace                    # one mesh: post and brace
        both = scene_isaac.clip_band_xy(both_pts, counts + [4], idx + [8, 9, 10, 11], *band)
        self.assertEqual(both, (0, 0, 0.4, 0.4))
        ramp = [(0, 0, 0), (10, 0, 10), (10, 1, 10), (0, 1, 0)]
        lo_x, lo_y, hi_x, hi_y = scene_isaac.clip_band_xy(ramp, [4], [0, 1, 2, 3], *band)
        self.assertAlmostEqual(lo_x, band[0])
        self.assertAlmostEqual(hi_x, band[1])
        self.assertEqual((lo_y, hi_y), (0, 1))
        flat = [(1, 1, 1.0), (2, 1, 1.0), (2, 3, 1.0)]  # a face inside the band
        self.assertEqual(scene_isaac.clip_band_xy(flat, [3], [0, 1, 2], *band), (1, 1, 2, 3))
        below = [(5, 5, 0.0), (6, 5, 0.0), (6, 6, 0.01)]
        self.assertIsNone(scene_isaac.clip_band_xy(below, [3], [0, 1, 2], *band))

    def pillars(self, band):
        """Rows of wall-line posts whose boxes (with the brace) reach 9 m inwards, as in G1."""
        out = []
        for i, y in enumerate((2.0, 8.0, 14.0)):
            for side, (x0, x1, px) in enumerate(((0.2, 9.3, 0.2), (14.7, 23.8, 23.4))):
                o = obj("Pillars/P%d_%d" % (i, side), (x0, y, 0.0), (x1, y + 0.4, 9.0))
                if band:
                    o["band"] = [[px, y], [px + 0.4, y + 0.4]]
                out.append(o)
        return out

    def test_a_post_with_a_roof_brace_blocks_only_its_footprint(self):
        objs = hall(24.0, 16.0, 9.0, self.pillars(band=False))
        self.assertIsNone(scene_isaac.plan_placement(objs))          # boxes: a wall every 6 m
        plan = scene_isaac.plan_placement(hall(24.0, 16.0, 9.0, self.pillars(band=True)))
        self.assertIsNotNone(plan)
        self.assertEqual(plan["deactivate"], [])
        x0, y0, x1, y1 = plan["window"]
        for o in self.pillars(band=True):                            # clear of every post
            b = o["band"]
            self.assertEqual(scene_isaac._overlap((x0, y0, x1, y1), (b[0][0], b[0][1], b[1][0], b[1][1])), 0.0)
        posts = [o for o in plan["obstacles"] if o["path"].startswith("Pillars/")]
        self.assertTrue(posts and all(o["kind"] == "structural" for o in posts))
        self.assertTrue(any("#" in row for row in scene_isaac.occupancy_map(plan)[:-1]))

    def test_an_object_with_nothing_in_the_band_is_overhead(self):
        lamp = obj("Lamps/L1", (5.0, 5.0, 2.0), (7.0, 6.0, 6.0))      # its box reaches into the band
        plan = scene_isaac.plan_placement([FLOOR, lamp])
        self.assertIn("Lamps/L1", plan["deactivate"] + [o["path"] for o in plan["obstacles"]])
        measured = dict(lamp, band=None)                             # measured: nothing below 2.6 m
        plan = scene_isaac.plan_placement([FLOOR, measured])
        self.assertNotIn("Lamps/L1", [o["path"] for o in plan["obstacles"]])
        self.assertIn("Lamps/L1", [o["path"] for o in plan["overhead"]])

    def test_band_candidates_and_validation(self):
        lo, hi = scene_isaac.CLEAR_BAND_M
        wide = obj("A", (0, 0, 0), (3, 0.5, 1))
        tall = obj("B", (0, 0, 0), (0.4, 0.4, 9))
        small = obj("C", (0, 0, 0), (0.5, 0.5, 1))
        above = obj("D", (0, 0, 5), (9, 1, 9))
        got = scene_isaac.band_candidates([wide, tall, small, above], lo, hi)
        self.assertEqual([o["path"] for o in got], ["A", "B"])
        for bad in ([[1, 0], [0, 1]], [[0, 0]], "x", [[0, 0], [float("nan"), 1]]):
            with self.assertRaises(ValueError):
                scene_isaac.plan_placement([FLOOR, dict(wide, band=bad)])

    def test_add_band_footprints_uses_the_floor_band(self):
        seen = []

        class Cache:
            def band(self, prim, z_lo, z_hi):
                seen.append((prim, z_lo, z_hi))
                return None if prim == "B" else (1.0, 2.0, 3.0, 4.0)
        objs = [FLOOR, obj("A", (0, 0, 0), (3, 0.5, 1)), obj("B", (0, 0, 0), (0.4, 0.4, 9)),
                obj("C", (0, 0, 0), (0.5, 0.5, 1))]
        scene_isaac.add_band_footprints(objs, lambda o: o["path"], Cache())
        lo, hi = scene_isaac.CLEAR_BAND_M
        self.assertEqual(seen, [("A", lo, hi), ("B", lo, hi)])        # FLOOR's top is z 0
        self.assertEqual(objs[1]["band"], [[1.0, 2.0], [3.0, 4.0]])
        self.assertIsNone(objs[2]["band"])
        self.assertNotIn("band", objs[3])


# =============================================================================== robot facts
def joint(name, y, size=(0.2, 0.05, 0.2), child=None, kind="revolute", center=True):
    return {"name": name, "type": kind, "child_name": child or name + "_link",
            "center": [0.0, y, 0.1] if center else None, "size": list(size)}


class RobotFactsTests(unittest.TestCase):
    def test_two_wheels(self):
        g = scene_isaac.wheel_geometry_from([joint("left_wheel_joint", 0.2), joint("right_wheel_joint", -0.2)])
        self.assertEqual(g, {"wheel_radius_m": 0.1, "wheel_base_m": 0.4,
                             "left_dof": "left_wheel_joint", "right_dof": "right_wheel_joint"})
        # names do not decide left and right: the y position does
        g = scene_isaac.wheel_geometry_from([joint("wheel_a", -0.25), joint("wheel_b", 0.25)])
        self.assertEqual((g["left_dof"], g["right_dof"], g["wheel_base_m"]), ("wheel_b", "wheel_a", 0.5))

    def test_casters_and_other_joints_are_ignored(self):
        joints = [joint("joint_wheel_left", 0.2, size=(0.28, 0.06, 0.28)),
                  joint("joint_wheel_right", -0.2, size=(0.28, 0.06, 0.28)),
                  joint("joint_caster_left", 0.15, size=(0.1, 0.03, 0.1)),
                  joint("joint_swing_right", -0.15), joint("lift", 0.0, kind="prismatic"),
                  joint("wheel_fixed", 0.3, kind="fixed"), joint("wheel_unknown", 0.1, center=False)]
        g = scene_isaac.wheel_geometry_from(joints)
        self.assertEqual((g["left_dof"], g["right_dof"]), ("joint_wheel_left", "joint_wheel_right"))
        self.assertEqual(g["wheel_radius_m"], 0.14)

    def test_more_than_two_wheels(self):
        joints = [joint("front_left_wheel", 0.2), joint("front_right_wheel", -0.2),
                  joint("mid_wheel", 0.0, size=(0.4, 0.05, 0.4))]
        g = scene_isaac.wheel_geometry_from(joints)
        self.assertEqual((g["left_dof"], g["right_dof"]), ("front_left_wheel", "front_right_wheel"))
        joints = [joint("w1", 0.3, size=(0.3, 0.05, 0.3)), joint("w2", -0.3, size=(0.3, 0.05, 0.3)),
                  joint("w3", 0.0, size=(0.1, 0.05, 0.1))]
        joints = [dict(j, child_name="wheel_link") for j in joints]
        g = scene_isaac.wheel_geometry_from(joints)                 # the two largest
        self.assertEqual((g["left_dof"], g["right_dof"]), ("w1", "w2"))

    def test_no_drive_wheels(self):
        self.assertIsNone(scene_isaac.wheel_geometry_from([]))
        self.assertIsNone(scene_isaac.wheel_geometry_from([joint("left_wheel", 0.2)]))
        self.assertIsNone(scene_isaac.wheel_geometry_from([joint("wa", 0.2), joint("wb", 0.2)]))

    def test_footprint(self):
        self.assertEqual(scene_isaac.footprint_from_bounds([-0.2, -0.3, 0], [0.4, 0.25, 0.5]), [0.4, 0.3])
        self.assertEqual(scene_isaac.footprint_from_bounds([-0.35, -0.25, 0], [0.35, 0.25, 0.3]),
                         [wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M])


# =============================================================================== physics
GOOD = {"scene": wire.PHYSICS_SCENE_PRIM, "steps_per_second": 100, "dt": 0.01, "device": "cpu",
        "deactivated_scenes": []}


class PhysicsJudgeTests(unittest.TestCase):
    def test_as_configured(self):
        self.assertEqual(set(GOOD), set(wire.PHYSICS_FACT_KEYS))
        scene_isaac.judge_physics(GOOD)
        scene_isaac.judge_physics(dict(GOOD, dt=0.01 + 5e-10, device="cpu:0"))
        scene_isaac.judge_physics(dict(GOOD, device=" CPU "))

    def test_each_mismatch_exits_9(self):
        for over in ({"steps_per_second": 60}, {"steps_per_second": True}, {"steps_per_second": None},
                     {"dt": 0.0101}, {"dt": float("nan")}, {"dt": "0.01"}, {"device": "cuda:0"},
                     {"device": None}, {"device": "cpus"}):
            with self.assertRaises(wire.ExitError, msg=repr(over)) as cm:
                scene_isaac.judge_physics(dict(GOOD, **over))
            self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
            self.assertIn(wire.PHYSICS_SCENE_PRIM, str(cm.exception))

    def test_kinematic_handles_have_no_physics_facts(self):
        h = scene_isaac.SceneHandles()
        self.assertIsNone(scene_isaac.read_physics_facts(h))
        self.assertIsNone(scene_isaac.check_physics(h))


# =============================================================================== describe
class DescribeTests(unittest.TestCase):
    def test_keys_and_json(self):
        h = scene_isaac.SceneHandles()
        h.env, h.robot, h.robot_mode = "warehouse", "differential_base", "physx"
        h.offset = [-4.0, 0.0, 0.0]
        h.deactivated = ["/World/Warehouse/Rack_03"]
        h.physics_scene = wire.PHYSICS_SCENE_PRIM
        h.assets = [{"role": "env", "path": wire.ENV_ASSETS["warehouse"], "license_sha256": "aa"},
                    {"role": "robot", "path": wire.ROBOT_ASSETS["differential_base"],
                     "license_sha256": "bb"}]
        h.asset_root = "https://example.invalid/Assets/Isaac/6.2"
        h.wheel_geometry = {"wheel_radius_m": 0.1, "wheel_base_m": 0.4, "left_dof": "l", "right_dof": "r"}
        d = scene_isaac.describe(h)
        documented = {"env", "offset", "deactivated", "colliders_disabled", "physics_scene",
                      "deactivated_scenes", "robot", "robot_mode", "robot_asset",
                      "robot_license_sha256", "footprint_half_m", "wheel_geometry", "camera",
                      "assets", "asset_root"}
        self.assertTrue(documented <= set(d))
        self.assertEqual(set(d) - documented, {"bodies_disabled", "placement_source", "robot_z",
                                               "hidden", "robot_physics_disabled",
                                               "robot_tuning", "physx_robot"})
        self.assertIsNone(d["physx_robot"])
        self.assertEqual(d["robot_asset"], wire.ROBOT_ASSETS["differential_base"])
        self.assertEqual(d["robot_license_sha256"], "bb")
        self.assertEqual(d["camera"], wire.LIVE_CAMERA)
        self.assertEqual(json.loads(json.dumps(d, allow_nan=False)), d)
        d["assets"][0]["path"] = "changed"                       # a copy
        self.assertEqual(h.assets[0]["path"], wire.ENV_ASSETS["warehouse"])

    def test_the_switches_of_our_articulated_robot(self):
        h = scene_isaac.SceneHandles()
        h.robot, h.robot_mode = "primitive", "physx"
        h.physx_robot = wire.physx_robot_switches([("look", "twin")])
        d = scene_isaac.describe(h)
        self.assertEqual(d["physx_robot"], dict(wire.PHYSX_ROBOT_DEFAULTS, look="twin"))
        self.assertEqual(json.loads(json.dumps(d, allow_nan=False)), d)
        d["physx_robot"]["look"] = "links"                       # a copy
        self.assertEqual(h.physx_robot["look"], "twin")

    def test_defaults(self):
        h = scene_isaac.SceneHandles()
        self.assertEqual((h.camera_path, h.robot_path), (wire.CAMERA_PRIM, wire.ROBOT_PRIM))
        self.assertEqual(h.footprint_half_m, [wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M])
        self.assertIsNone(h.physics_scene)
        self.assertEqual((h.physx_robot, h.look_path, h._look_view, h._flush_view),
                         (None, None, None, None))
        d = scene_isaac.describe(h)
        self.assertIsNone(d["robot_asset"])
        self.assertEqual(set(scene_isaac.ENV_PLACEMENT),
                         {k for k, v in wire.ENV_ASSETS.items() if v is not None})


# =============================================================================== assets
class AssetRootTests(unittest.TestCase):
    def setUp(self):
        self.saved = os.environ.pop(wire.ENV_ASSET_ROOT, None)

    def tearDown(self):
        os.environ.pop(wire.ENV_ASSET_ROOT, None)
        if self.saved is not None:
            os.environ[wire.ENV_ASSET_ROOT] = self.saved

    def test_the_environment_variable_takes_precedence(self):
        os.environ[wire.ENV_ASSET_ROOT] = "  https://mirror.invalid/Assets/Isaac/6.2/  "
        self.assertEqual(scene_isaac.asset_root(), "https://mirror.invalid/Assets/Isaac/6.2")

    @unittest.skipIf(support.have_isaac(), "Isaac Sim is importable here")
    def test_without_isaac_and_without_the_variable_it_is_a_setup_error(self):
        os.environ[wire.ENV_ASSET_ROOT] = "   "                 # empty counts as unset
        with self.assertRaises(wire.ExitError) as cm:
            scene_isaac.asset_root()
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIn(wire.ENV_ASSET_ROOT, str(cm.exception))

    def test_join_url(self):
        self.assertEqual(scene_isaac.join_url("https://a/b/", "/Isaac/x.usd"), "https://a/b/Isaac/x.usd")
        self.assertEqual(scene_isaac.join_url("/root", "Isaac/x.usd"), "/root/Isaac/x.usd")

    def test_licences_from_a_local_root(self):
        with support.temp_dir() as root:
            rel = wire.ROBOT_ASSETS["differential_base"]
            folder = os.path.join(root, os.path.dirname(rel.lstrip("/")))
            os.makedirs(folder)
            os.environ[wire.ENV_ASSET_ROOT] = root
            self.assertIsNone(scene_isaac.license_sha256(rel))           # no LICENSE yet
            data = b"Attribution 4.0 International\n" * 3
            with open(os.path.join(folder, "LICENSE.txt"), "wb") as f:
                f.write(data)
            self.assertEqual(scene_isaac.license_sha256(rel), hashlib.sha256(data).hexdigest())
            lic = scene_isaac.read_license(folder)
            self.assertEqual((lic["bytes"], lic["expected"]), (len(data), False))
            self.assertTrue(lic["file"].endswith("LICENSE.txt"))
            other = b"x" * wire.EXPECTED_ASSET_LICENSE["bytes"]
            with open(os.path.join(folder, "LICENSE"), "wb") as f:      # LICENSE comes first
                f.write(other)
            self.assertEqual(scene_isaac.license_sha256(rel), hashlib.sha256(other).hexdigest())
            self.assertEqual(scene_isaac.read_license("file:" + folder)["sha256"],
                             hashlib.sha256(other).hexdigest())
            with mock.patch.dict(wire.EXPECTED_ASSET_LICENSE,
                                 {"sha256_prefix": hashlib.sha256(other).hexdigest()[:8]}):
                self.assertTrue(scene_isaac.read_license(folder)["expected"])
            os.remove(os.path.join(folder, "LICENSE"))
            os.mkdir(os.path.join(folder, "LICENSE"))                    # unreadable: OSError
            with self.assertRaises(OSError):
                scene_isaac.read_license(folder)


class LoadErrorTests(unittest.TestCase):
    """The asset-load error paths, with fakes of the stage utilities and of a stage."""

    def test_a_reference_that_fails_is_a_setup_error(self):
        def boom(url, path):
            raise RuntimeError("404")
        with self.assertRaises(wire.ExitError) as cm:
            scene_isaac.reference(types.SimpleNamespace(add_reference_to_stage=boom),
                                  "https://x.invalid/a.usd", wire.WAREHOUSE_PRIM)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIn("https://x.invalid/a.usd", str(cm.exception))
        calls = []
        scene_isaac.reference(types.SimpleNamespace(add_reference_to_stage=lambda u, p: calls.append((u, p))),
                              "u", "/World/Robot")
        self.assertEqual(calls, [("u", "/World/Robot")])

    def test_an_empty_reference_is_a_setup_error(self):
        class Prim:
            def __init__(self, kids, valid=True):
                self.kids, self.valid = kids, valid

            def __bool__(self):
                return self.valid

            def IsValid(self):
                return self.valid

            def GetChildren(self):
                return self.kids

        for prim in (Prim([]), Prim(["child"], valid=False)):
            stage = types.SimpleNamespace(GetPrimAtPath=lambda path, p=prim: p)
            with self.assertRaises(wire.ExitError) as cm:
                scene_isaac.check_loaded(stage, wire.ROBOT_PRIM, "https://x.invalid/r.usd")
            self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        stage = types.SimpleNamespace(GetPrimAtPath=lambda path: Prim(["child"]))
        scene_isaac.check_loaded(stage, wire.ROBOT_PRIM, "u")


class WaitForStageTests(unittest.TestCase):
    def test_updates_until_loaded(self):
        app = types.SimpleNamespace(calls=0)
        app.update_app = lambda: setattr(app, "calls", app.calls + 1)
        loading = iter([True, True, False])
        stage = types.SimpleNamespace(is_stage_loading=lambda: next(loading))
        self.assertEqual(scene_isaac.wait_for_stage(app, stage), 3)
        self.assertEqual(app.calls, 3)

    def test_a_stage_that_keeps_loading_is_a_setup_error(self):
        clock = support.FakeClock()
        app = types.SimpleNamespace(update_app=lambda: clock.advance(1.0))
        stage = types.SimpleNamespace(is_stage_loading=lambda: True)
        with self.assertRaises(wire.ExitError) as cm:
            scene_isaac.wait_for_stage(app, stage, timeout_s=30.0, clock=clock)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertLessEqual(clock() - 1000.0, 32.0)


# =============================================================================== refusals
class RefusalTests(unittest.TestCase):
    """Isaac-only functions check their arguments before they import or touch anything (these
    run on the Mac, where an Isaac import would fail with ImportError instead)."""

    def test_robot_mode(self):
        self.assertEqual(scene_isaac.resolve_robot_mode(ns(plant_model="physx")), "physx")
        self.assertEqual(scene_isaac.resolve_robot_mode(ns(plant_model="legacy")), "kinematic")
        self.assertEqual(scene_isaac.resolve_robot_mode(types.SimpleNamespace(), "kinematic"),
                         "kinematic")
        for a, mode in ((types.SimpleNamespace(), None), (ns(plant_model="other"), None),
                        (ns(), "dynamic")):
            with self.assertRaises(ValueError):
                scene_isaac.resolve_robot_mode(a, mode)

    def test_build_arguments(self):
        cases = [(ns(env="moon"), None), (ns(robot="tank"), None), (ns(camera="C7"), None),
                 (ns(res=(1280,)), None),
                 (ns(res=(8, 720)), None), (ns(res=(1280.0, 720)), None), (ns(), "fast")]
        for a, mode in cases:
            with self.assertRaises(ValueError, msg=repr((vars(a), mode))):
                scene_isaac.build(a, robot_mode=mode)
        self.assertEqual(scene_isaac.validate_args(ns(), "kinematic"),
                         ("none", "primitive", "C1", (1280, 720)))

    def test_update_refuses_to_pose_a_physx_robot(self):
        h = scene_isaac.SceneHandles()
        h.robot_mode = "physx"
        with self.assertRaises(ValueError):
            scene_isaac.update(h, state(), robot=True)
        h.robot_mode = "kinematic"
        bad = state()
        del bad["people"]
        with self.assertRaises(ValueError):
            scene_isaac.update(h, bad)
        h.camera = "C2"
        no_t = state()
        del no_t["t"]
        with self.assertRaises(ValueError):                       # the follow camera needs t
            scene_isaac.update(h, no_t, robot=False)

    def test_camera_moves_refuse_bad_poses(self):
        h = scene_isaac.SceneHandles()
        for eye, target in (([1, 1, 1], [1, 1, 1]), ([1, 1], [0, 0, 0]), ([1, 1, float("inf")], [0, 0, 0])):
            with self.assertRaises(ValueError):
                scene_isaac.set_camera_pose(h, eye, target)
        for name, st in (("C5", None), ("C2", None)):
            with self.assertRaises(ValueError):
                scene_isaac.set_camera(h, name, st)
        self.assertEqual(h.camera, wire.LIVE_CAMERA)              # nothing changed


# =============================================================================== fake Isaac
def fake_modules(**named):
    """sys.modules entries for fake Isaac and USD modules: each keyword is a dotted module name
    (with '__' for '.') and its attributes; every parent package is made as well."""
    mods = {}
    for key, attrs in named.items():
        name = key.replace("__", ".")
        parts = name.split(".")
        for i in range(1, len(parts) + 1):
            mods.setdefault(".".join(parts[:i]), types.ModuleType(".".join(parts[:i])))
        for attr, value in attrs.items():
            setattr(mods[name], attr, value)
    for name, mod in mods.items():                       # parent.child attributes
        if "." in name:
            parent, child = name.rsplit(".", 1)
            setattr(mods[parent], child, mod)
    return mods


class FakePrim:
    def __init__(self, schemas=()):
        self.schemas = list(schemas)

    def GetAppliedSchemas(self):
        return list(self.schemas)

    def AddAppliedSchema(self, name):
        self.schemas.append(name)
        return True


class FakeStage:
    def __init__(self):
        self.prims = {}

    def GetPrimAtPath(self, path):
        return self.prims.get(path)                     # None: no prim (falsy, as an invalid prim)


def physx_scene_class(stage, log, creates=True):
    """A fake isaacsim.core.simulation_manager.PhysxScene that behaves as the 6.2 documentation
    says: the constructor creates a Physics Scene prim (without PhysxSceneAPI), and its setters
    raise RuntimeError while the prim has no PhysxSceneAPI."""
    class PhysxScene:
        def __init__(self, path):
            self.path = path
            log.append(("PhysxScene", path))
            if creates:
                stage.prims.setdefault(path, FakePrim())

        def set_steps_per_second(self, n):
            if "PhysxSceneAPI" not in stage.prims[self.path].schemas:
                raise RuntimeError("the Physics Scene has no 'PhysxSceneAPI' applied")
            log.append(("steps_per_second", n))
    return PhysxScene


class MakePhysicsSceneTests(unittest.TestCase):
    def run_it(self, stage, log, pxr_attrs, creates=True):
        mods = fake_modules(isaacsim__core__simulation_manager={
            "PhysxScene": physx_scene_class(stage, log, creates)}, pxr=pxr_attrs)
        with mock.patch.dict(sys.modules, mods), contextlib.redirect_stderr(io.StringIO()) as err:
            path = scene_isaac.make_physics_scene(stage)
        return path, err.getvalue()

    def test_the_physx_api_is_applied_before_the_steps(self):
        stage, log = FakeStage(), []
        path, err = self.run_it(stage, log, {})                   # pxr without PhysxSchema
        self.assertEqual(path, wire.PHYSICS_SCENE_PRIM)
        self.assertEqual(stage.prims[path].schemas, ["PhysxSceneAPI"])
        self.assertEqual(log, [("PhysxScene", path), ("steps_per_second", wire.PHYSICS_STEPS_PER_S)])
        self.assertIn("applied PhysxSceneAPI", err)

    def test_through_physx_schema_when_it_is_there(self):
        stage, log, applied = FakeStage(), [], []

        def apply(prim):
            applied.append(prim)
            prim.schemas.append("PhysxSceneAPI")
        schema = types.SimpleNamespace(PhysxSceneAPI=types.SimpleNamespace(Apply=apply))
        path, _err = self.run_it(stage, log, {"PhysxSchema": schema})
        self.assertEqual(applied, [stage.prims[path]])
        self.assertEqual(log[-1], ("steps_per_second", wire.PHYSICS_STEPS_PER_S))

    def test_an_applied_api_is_left_alone(self):
        stage, log = FakeStage(), []
        stage.prims[wire.PHYSICS_SCENE_PRIM] = FakePrim(["PhysicsScene", "PhysxSceneAPI"])
        _path, err = self.run_it(stage, log, {})
        self.assertEqual(stage.prims[wire.PHYSICS_SCENE_PRIM].schemas, ["PhysicsScene", "PhysxSceneAPI"])
        self.assertEqual(err, "")

    def test_no_prim_is_a_setup_error(self):
        with self.assertRaises(wire.ExitError) as cm:
            self.run_it(FakeStage(), [], {}, creates=False)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)


class BuildErrorTests(unittest.TestCase):
    """build() turns an exception of an Isaac or USD call into exit 9 (setup), with its traceback
    on stderr; its own ExitErrors and a KeyboardInterrupt pass unchanged."""

    def modules(self, create_new_stage):
        geom = types.SimpleNamespace(
            Tokens=types.SimpleNamespace(z="Z"), SetStageUpAxis=lambda stage, axis: None,
            SetStageMetersPerUnit=lambda stage, mpu: None,
            Xform=types.SimpleNamespace(Define=lambda stage, path: types.SimpleNamespace(
                GetPrim=lambda: path)))
        return fake_modules(isaacsim__core__experimental__utils__app={"update_app": lambda: None},
                            isaacsim__core__experimental__utils__stage={
                                "create_new_stage": create_new_stage},
                            pxr={"UsdGeom": geom})

    def build(self, a, create_new_stage):
        saved = os.environ.pop(wire.ENV_ASSET_ROOT, None)
        try:
            with mock.patch.dict(sys.modules, self.modules(create_new_stage)), \
                    contextlib.redirect_stderr(io.StringIO()) as err:
                try:
                    scene_isaac.build(a)
                finally:
                    self.stderr = err.getvalue()
        finally:
            if saved is not None:
                os.environ[wire.ENV_ASSET_ROOT] = saved

    def test_an_isaac_exception_is_exit_9(self):
        def boom():
            raise RuntimeError("no stage today")
        with self.assertRaises(wire.ExitError) as cm:
            self.build(ns(), boom)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIn("RuntimeError: no stage today", str(cm.exception))
        self.assertIsInstance(cm.exception.__cause__, RuntimeError)
        self.assertIn("Traceback", self.stderr)
        self.assertIn("no stage today", self.stderr)

    def test_its_own_setup_errors_pass_unchanged(self):
        stage = types.SimpleNamespace(SetDefaultPrim=lambda prim: None)
        with self.assertRaises(wire.ExitError) as cm:                 # no asset root here
            self.build(ns(env="warehouse"), lambda: stage)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertTrue(str(cm.exception).startswith("no Isaac asset root"), str(cm.exception))
        self.assertNotIn("Traceback", self.stderr)

    def test_an_interrupt_passes(self):
        def interrupted():
            raise KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            self.build(ns(), interrupted)


# =============================================================================== physx robot
class PhysxSwitchesTests(unittest.TestCase):
    """physx_switches_of: the switches of our articulated primitive robot, checked before any
    Isaac import."""

    def test_only_our_primitive_robot_under_physx_has_switches(self):
        f = scene_isaac.physx_switches_of
        a = ns(plant_model="physx", physx_robot=[("look", "twin")])
        self.assertEqual(f(a, "primitive", "physx"), dict(wire.PHYSX_ROBOT_DEFAULTS, look="twin"))
        self.assertIsNone(f(a, "primitive", "kinematic"))            # mirror, replay, legacy
        for robot in ("differential_base", "nova_carter"):
            for mode in wire.ROBOT_MODES:
                self.assertIsNone(f(a, robot, mode), (robot, mode))
        for given in (ns(), ns(physx_robot=None), ns(physx_robot=[]), types.SimpleNamespace()):
            self.assertEqual(f(given, "primitive", "physx"), wire.PHYSX_ROBOT_DEFAULTS)
        resolved = dict(wire.PHYSX_ROBOT_DEFAULTS, gap_mm=3.0, root="robot")   # cli's dict
        self.assertEqual(f(ns(physx_robot=resolved), "primitive", "physx"), resolved)
        for bad in ([("look", "both")], {"gap_mm": 11}, {"damping": float("nan")},
                    [("hide", "1")], [("look", "twin"), ("look", "links")]):
            with self.assertRaises(ValueError, msg=repr(bad)):
                f(ns(physx_robot=bad), "primitive", "physx")

    def test_build_refuses_bad_switches_before_any_import(self):
        for bad in ({"look": "both"}, [("gap_mm", "11")]):
            with self.assertRaises(ValueError):                      # not ImportError
                scene_isaac.build(ns(plant_model="physx", physx_robot=bad))


class BuildSwitchesTests(unittest.TestCase):
    """build() of our primitive robot against fakes of what _build and _add_robot call: the
    switches reach scene_own.build (articulated), h.physx_robot, the tuning and the views, and
    the views are made after the bounds, the joints and the tuning (the bounds and the joints
    skip an invisible prim, as the twin makes the robot)."""

    def build(self, a):
        log = []
        x0, y0, _th0 = wire.ROBOT_START
        stage = types.SimpleNamespace(SetDefaultPrim=lambda prim: None)
        own = types.SimpleNamespace(decor="%s/Decor" % wire.OWN_PRIM)

        def own_build(stage_, root, *, scenario=None, robot="differential_base",
                      articulated=False, switches=None):
            log.append(("scene_own.build", stage_ is stage, robot, articulated, switches))
            return own

        def joints(stage_, path):
            log.append(("collect_joints", path))
            return ["the stage's joints"]

        def wheels(found):
            log.append(("own_wheel_geometry", found))
            return {"wheel_radius_m": 0.075, "wheel_base_m": 0.38,
                    "left_dof": "left_wheel_joint", "right_dof": "right_wheel_joint"}

        def tune(h):
            log.append(("tune", dict(h.physx_robot)))
            return {"sleep_threshold": 0.0}

        def views(h, stage_):
            log.append(("views", dict(h.physx_robot), h.wheel_geometry is not None,
                        h.robot_tuning))

        class XformPrim:
            def __init__(self, paths, **kw):
                log.append(("XformPrim", paths))

            def set_world_poses(self, positions=None, orientations=None, **kw):
                pass

        geom = types.SimpleNamespace(
            Tokens=types.SimpleNamespace(z="Z"), SetStageUpAxis=lambda stage_, axis: None,
            SetStageMetersPerUnit=lambda stage_, mpu: None,
            Xform=types.SimpleNamespace(Define=lambda stage_, path: types.SimpleNamespace(
                GetPrim=lambda: path)))
        mods = fake_modules(isaacsim__core__experimental__utils__app={"update_app": lambda: None},
                            isaacsim__core__experimental__utils__stage={
                                "create_new_stage": lambda: stage,
                                "is_stage_loading": lambda: False},
                            isaacsim__core__experimental__prims={"XformPrim": XformPrim},
                            pxr={"UsdGeom": geom})
        with mock.patch.dict(sys.modules, mods), \
                mock.patch.object(scene_own, "build", own_build), \
                mock.patch.object(scene_own, "build_floor", lambda stage_, root, handles: None), \
                mock.patch.multiple(
                    scene_isaac, _add_lights=lambda stage_: None,
                    world_translation=lambda stage_, path: [x0, y0, 0.0],
                    world_bounds=lambda stage_, path: ([x0 - 0.35, y0 - 0.25, 0.0],
                                                       [x0 + 0.35, y0 + 0.25, 0.39]),
                    collect_joints=joints, own_wheel_geometry=wheels,
                    tune_own_articulation=tune, _physx_views=views,
                    _deactivate_physics_scenes=lambda stage_, roots: [],
                    make_physics_scene=lambda stage_: wire.PHYSICS_SCENE_PRIM,
                    _add_camera=lambda h, stage_: log.append(("camera",))):
            h = scene_isaac.build(a)
        return h, log

    def test_the_switches_go_through_the_build(self):
        given = [("look", "twin"), ("combine", "multiply"), ("gap_mm", "3")]
        switches = wire.physx_robot_switches(given)
        h, log = self.build(ns(plant_model="physx", physx_robot=given))
        self.assertEqual(log, [
            ("scene_own.build", True, "primitive", True, switches),
            ("collect_joints", wire.ROBOT_PRIM), ("own_wheel_geometry", ["the stage's joints"]),
            ("tune", switches), ("views", switches, True, {"sleep_threshold": 0.0}),
            ("XformPrim", wire.ROBOT_PRIM), ("camera",)])
        self.assertEqual(h.physx_robot, switches)
        self.assertEqual(scene_isaac.describe(h)["physx_robot"], switches)
        self.assertEqual((h.footprint_half_m, h.robot_z), ([0.35, 0.25], 0.0))
        self.assertEqual(h.physics_scene, wire.PHYSICS_SCENE_PRIM)

    def test_the_kinematic_primitive_robot_has_no_switches(self):
        h, log = self.build(ns(plant_model="legacy", physx_robot=[("look", "twin")]))
        self.assertEqual(log, [("scene_own.build", True, "primitive", False, None),
                               ("XformPrim", wire.ROBOT_PRIM), ("camera",)])
        self.assertIsNone(h.physx_robot)


class RecordingView:
    """An XformPrim stand-in that records set_world_poses into a shared log."""

    def __init__(self, name, log):
        self.name, self.log = name, log

    def set_world_poses(self, positions=None, orientations=None, **kw):
        self.log.append((self.name, positions, orientations))


class ViewWriteTests(unittest.TestCase):
    """update() with the views _physx_views makes, against recording fakes: scene_own.update,
    the robot prim (kinematic only), the follow camera, the twin, then the Decor flush."""

    def handles(self, mode="physx", look=True, flush=True, camera="C2"):
        log = []
        h = scene_isaac.SceneHandles()
        h.robot_mode, h.camera, h.robot_z = mode, camera, 0.0
        h._robot_view = RecordingView("robot", log)
        if look:
            h._look_view = RecordingView("twin", log)
        if flush:
            h._flush_view = RecordingView("flush", log)
        return h, log

    def update(self, h, log, st, **kw):
        with mock.patch.object(scene_own, "update", lambda own, s: log.append(("scene_own",))), \
                mock.patch.object(scene_isaac, "write_camera_pose",
                                  lambda stage, path, eye, target: log.append(("camera",))):
            scene_isaac.update(h, st, **kw)

    def test_the_order_and_the_poses(self):
        h, log = self.handles()
        self.update(h, log, state(x=2.5, y=3.25, th=0.7), robot=False)
        q = [list(wire.yaw_to_quat_wxyz(0.7))]
        self.assertEqual(log, [("scene_own",), ("camera",), ("twin", [[2.5, 3.25, 0.0]], q),
                               ("flush", [[2.5, 3.25, 0.0]], None)])
        for look, flush, want in ((True, False, ["scene_own", "twin"]),
                                  (False, True, ["scene_own", "flush"])):
            h, log = self.handles(look=look, flush=flush, camera="C1")
            self.update(h, log, state(), robot=False)
            self.assertEqual([e[0] for e in log], want)

    def test_a_physx_robot_prim_is_never_written(self):
        h, log = self.handles()
        with self.assertRaises(ValueError):
            self.update(h, log, state(), robot=True)
        self.assertEqual(log, [])
        self.update(h, log, state(), robot=False)
        self.assertNotIn("robot", [e[0] for e in log])

    def test_bad_values_raise_before_any_write(self):
        bad = [state(x=float("nan")), state(y=float("inf")), state(th=float("nan")),
               state(th="0"), {k: v for k, v in state().items() if k != "th"}]
        for st in bad:
            for look, flush in ((True, True), (True, False), (False, True)):
                h, log = self.handles(look=look, flush=flush)
                with self.assertRaises(ValueError, msg=(st, look, flush)):
                    self.update(h, log, st, robot=False)
                self.assertEqual(log, [], (st, look, flush))

    def test_without_views_nothing_changed(self):
        """Kinematic handles, and physx handles with the default switches (no views): the
        writes and the checks of before."""
        h, log = self.handles(mode="kinematic", look=False, flush=False)
        self.update(h, log, state(x=2.0, y=3.0, th=0.5))
        self.assertEqual(log, [("scene_own",), ("robot", [[2.0, 3.0, 0.0]],
                                                [list(wire.yaw_to_quat_wxyz(0.5))]), ("camera",)])
        for mode in ("kinematic", "physx"):
            h, log = self.handles(mode=mode, look=False, flush=False, camera="C1")
            self.update(h, log, state(th=float("nan")), robot=False)   # th unused: not checked
            self.assertEqual(log, [("scene_own",)])


class PhysxViewsTests(unittest.TestCase):
    """_physx_views against fake pxr and XformPrim modules."""

    def views(self, switches):
        log = []

        class XformPrim:
            def __init__(self, paths, **kw):
                log.append(("XformPrim", paths, kw))
                self.paths = paths

            def set_world_poses(self, positions=None, orientations=None, **kw):
                log.append(("set_world_poses", self.paths, positions, orientations))

        class Imageable:
            def __init__(self, prim):
                self.prim = prim

            def CreateVisibilityAttr(self, value=None):
                log.append(("visibility", self.prim, value))

        geom = types.SimpleNamespace(Imageable=Imageable,
                                     Tokens=types.SimpleNamespace(invisible="invisible"))
        mods = fake_modules(isaacsim__core__experimental__prims={"XformPrim": XformPrim},
                            pxr={"UsdGeom": geom})
        stage = types.SimpleNamespace(GetPrimAtPath=lambda path: "<prim %s>" % path)
        h = scene_isaac.SceneHandles()
        h.robot, h.robot_mode = "primitive", "physx"
        h.physx_robot = wire.physx_robot_switches(switches)
        h.own = types.SimpleNamespace(decor="%s/Decor" % wire.OWN_PRIM)
        with mock.patch.dict(sys.modules, mods):
            scene_isaac._physx_views(h, stage)
        return h, log

    def test_twin(self):
        h, log = self.views({"look": "twin"})
        x0, y0, th0 = wire.ROBOT_START
        self.assertEqual(log, [("visibility", "<prim %s>" % wire.ROBOT_PRIM, "invisible"),
                               ("XformPrim", wire.LOOK_PRIM, {"reset_xform_op_properties": True}),
                               ("set_world_poses", wire.LOOK_PRIM, [[x0, y0, 0.0]],
                                [list(wire.yaw_to_quat_wxyz(th0))])])
        self.assertEqual(h.look_path, wire.LOOK_PRIM)
        self.assertEqual(h._look_view.paths, wire.LOOK_PRIM)
        self.assertIsNone(h._flush_view)

    def test_decor(self):
        h, log = self.views({"flush": "decor"})
        self.assertEqual(log, [("XformPrim", "%s/Decor" % wire.OWN_PRIM,
                                {"reset_xform_op_properties": True})])
        self.assertEqual(h._flush_view.paths, h.own.decor)
        self.assertEqual((h.look_path, h._look_view), (None, None))
        h, log = self.views({"look": "twin", "flush": "decor"})
        self.assertEqual([e[:2] for e in log if e[0] == "XformPrim"],
                         [("XformPrim", wire.LOOK_PRIM), ("XformPrim", h.own.decor)])

    def test_the_defaults_make_nothing(self):
        for switches in ({}, {"root": "robot", "combine": "multiply", "gap_mm": 3}):
            h, log = self.views(switches)
            self.assertEqual(log, [])
            self.assertEqual((h.look_path, h._look_view, h._flush_view), (None, None, None))
        h = scene_isaac.SceneHandles()                  # nothing is imported either
        h.physx_robot = wire.physx_robot_switches()
        scene_isaac._physx_views(h, None)


if __name__ == "__main__":
    unittest.main()
