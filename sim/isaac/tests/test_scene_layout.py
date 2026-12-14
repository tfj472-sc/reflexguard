"""Tests of scene_own's layout (pure python; no Isaac Sim, no pxr): the 3D layer matches amr_sim's
world and the spec (racks, charging bay, rings, sign, start, people, goals), the ring rule is
sim/render_html.py's, nothing of our layer stands in a path the robot or a person uses (checked
against the patrol lines and against every 20 ms substep of real amr_sim runs, where the people
walk round a halted robot), the goal marker is flat, the camera presets and the contact-sheet
candidates are well formed (and pass cli.parse_replay's --poses rule), and the meshes face up.

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_scene_layout.py -v
"""
import contextlib
import copy
import json
import math
import os
import re
import unittest
from unittest import mock

import support  # noqa: F401  (sys.path)

import amr_sim  # noqa: E402
import render_html  # noqa: E402
import rg_bridge as rg  # noqa: E402
from rgisaac import scene_own, wire  # noqa: E402

NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,40}$")


def seg_dist(p, a, b):
    """Distance from point p to the segment a-b (2D)."""
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    n2 = dx * dx + dy * dy
    s = 0.0 if n2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / n2))
    return math.hypot(px - (ax + s * dx), py - (ay + s * dy))


def robot_route():
    """Every leg the 2D planner drives: start -> GOALS (cyclic) and the geofence detour."""
    pts = [wire.ROBOT_START[:2]] + [tuple(g) for g in amr_sim.GOALS]
    legs = list(zip(pts, pts[1:])) + [(tuple(amr_sim.GOALS[-1]), tuple(amr_sim.GOALS[0]))]
    legs += [(tuple(amr_sim.GOALS[0]), amr_sim.BAY_GOAL), (amr_sim.BAY_GOAL, tuple(amr_sim.GOALS[1]))]
    return legs


def person_legs():
    out = []
    for wps, _speed in amr_sim.PEOPLE:
        out += list(zip(wps, wps[1:]))
    return out


def bounds_of(parts):
    lo = [min(scene_own.part_bounds(p)[0][i] for p in parts) for i in range(3)]
    hi = [max(scene_own.part_bounds(p)[1][i] for p in parts) for i in range(3)]
    return lo, hi


def full_state(**over):
    st = {"t": 1.0, "x": 1.0, "y": 1.0, "th": 0.0, "v_robot": 0.0,
          "people": [[11.0, 2.8], [6.15, 9.0], [1.0, 5.0]], "goal": [6, 1.5], "gate": 1, "out": 0,
          "latch": 0, "fresh": 2, "dec": "ACCEPT", "reason": "OK", "range": 4.2, "nearest": 4.2,
          "attack": 0, "collision": 0, "keepout": 0, "scenario": "none"}
    st.update(over)
    return st


def mannequin_reach_m():
    """How far a mannequin reaches from its centre on the floor plan (its feet ring)."""
    return max(max(-lo[0], hi[0], -lo[1], hi[1])
               for lo, hi in (scene_own.part_bounds(p) for p in scene_own.mannequin_parts()))


def footprint_gap(point, pose):
    """Distance from a point to the robot's footprint (wire.FOOTPRINT_HALF_*) at pose (x, y, th);
    0 inside it."""
    x, y, th = pose
    dx, dy = point[0] - x, point[1] - y
    lx = dx * math.cos(th) + dy * math.sin(th)
    ly = -dx * math.sin(th) + dy * math.cos(th)
    return math.hypot(max(0.0, abs(lx) - wire.FOOTPRINT_HALF_LENGTH_M),
                      max(0.0, abs(ly) - wire.FOOTPRINT_HALF_WIDTH_M))


# amr_sim runs for SignTrajectoryTests: every scenario with these seeds, legacy motion, decision
# mode with the embedded mock (the robot halts and moves as in the takes the 3D scene shows)
TRAJ_SEEDS = (1, 2, 3)
TRAJ_DURATION_S = 60.0          # amr_sim's default length: the attack window (8-40 s) and after
TRAJ_MARGIN_M = 0.1             # what must stay free between a floor part and a mannequin or the robot
TRAJ_DECISION_WAIT_MS = 1000.0  # amr_sim's wait for a decision (a busy machine, not a STOP)
TIMING_REASONS = ("STOP/DEADLINE", "STOP/SENSOR_INVALID")   # fail-safe stops of a stalled machine


def amr_substeps(scenario, seed, duration=TRAJ_DURATION_S):
    """One amr_sim run, recorded at every 20 ms substep: (robot poses [(x, y, th)], person
    positions [(x, y)] (all people, in step order), summary), the start included. Legacy motion,
    decision mode with the embedded mock on OS-assigned ports, no state tap; amr_sim's prints are
    discarded."""
    robot = [tuple(float(v) for v in wire.ROBOT_START)]
    people = [tuple(float(v) for v in wps[0]) for wps, _speed in amr_sim.PEOPLE]
    robot_step, person_step = amr_sim.Robot.step, amr_sim.Person.step

    def record_robot(self, cmd_vx, cmd_wz, dt):
        robot_step(self, cmd_vx, cmd_wz, dt)
        robot.append((self.x, self.y, self.th))

    def record_person(self, dt, rx, ry, rspeed):
        person_step(self, dt, rx, ry, rspeed)
        people.append((self.x, self.y))

    with support.no_state_tap(), open(os.devnull, "w") as null, \
            contextlib.redirect_stdout(null), contextlib.redirect_stderr(null), \
            mock.patch.object(amr_sim.Robot, "step", record_robot), \
            mock.patch.object(amr_sim.Person, "step", record_person):
        summary = amr_sim.run(scenario, True, None, seed, duration, None,
                              support.free_udp_port(), support.free_udp_port(),
                              timeout_ms=TRAJ_DECISION_WAIT_MS, motion="legacy")
    return robot, people, summary


# =============================================================================== the world
class WorldTests(unittest.TestCase):
    def test_racks_are_amr_sims_shelves_in_order(self):
        racks = scene_own.racks()
        self.assertEqual(racks, [tuple(float(v) for v in s) for s in amr_sim.SHELVES])
        self.assertEqual(len(racks), 4)
        for r in racks:
            self.assertTrue(all(type(v) is float for v in r))
            self.assertLess(r[0], r[2])
            self.assertLess(r[1], r[3])

    def test_the_bay_is_the_specs_first_keep_out_box(self):
        b = scene_own.bay()
        k = rg.default_spec()["geofence"]["keep_out"][0]
        self.assertEqual(set(b), {"name", "x_min", "x_max", "y_min", "y_max"})
        self.assertEqual(b, {"name": k["name"], "x_min": float(k["x_min"]), "x_max": float(k["x_max"]),
                             "y_min": float(k["y_min"]), "y_max": float(k["y_max"])})
        self.assertEqual((b["x_min"], b["x_max"], b["y_min"], b["y_max"]), (8.0, 10.0, 0.0, 2.0))
        self.assertTrue(amr_sim.in_keep_out(*amr_sim.BAY_GOAL))
        # amr_sim's keep-out test and the drawn box agree everywhere on a grid
        for i in range(0, 25):
            for j in range(0, 21):
                x, y = i * 0.5, j * 0.5
                inside = b["x_min"] <= x <= b["x_max"] and b["y_min"] <= y <= b["y_max"]
                self.assertEqual(amr_sim.in_keep_out(x, y), inside, (x, y))

    def test_bay_refuses_a_spec_without_a_box(self):
        spec = copy.deepcopy(rg.default_spec())
        spec["geofence"]["keep_out"] = []
        with mock.patch.object(scene_own.rg, "default_spec", return_value=spec):
            with self.assertRaises(ValueError):
                scene_own.bay()
        spec["geofence"]["keep_out"] = [{"name": "x", "x_min": 3, "x_max": 3, "y_min": 0, "y_max": 1}]
        with mock.patch.object(scene_own.rg, "default_spec", return_value=spec):
            with self.assertRaises(ValueError):
                scene_own.bay()

    def test_floor_tape_is_a_closed_loop_inside_the_area(self):
        w, h = amr_sim.WORLD_W, amr_sim.WORLD_H
        for m in (scene_own.TAPE_MARGIN_M, 0.0, 0.5):
            segs = scene_own.floor_tape(m)
            self.assertEqual(len(segs), 4)
            for (a, b), (c, _d) in zip(segs, segs[1:] + segs[:1]):
                self.assertEqual(b, c)
            xs = sorted({p[0] for s in segs for p in s})
            ys = sorted({p[1] for s in segs for p in s})
            self.assertEqual(xs, [m, w - m] if m else [0.0, w])
            self.assertEqual(ys, [m, h - m] if m else [0.0, h])
        for bad in (-0.1, 5.0, float("nan"), True, "0.1"):
            with self.assertRaises(ValueError, msg=repr(bad)):
                scene_own.floor_tape(bad)

    def test_rings_are_the_specs_zone_boundaries(self):
        zones = sorted((float(z["min_distance_m"]) for z in rg.default_spec()["separation"]["zones"]
                        if float(z["min_distance_m"]) > 0), reverse=True)
        self.assertEqual(scene_own.ring_radii(), tuple(zones))
        self.assertEqual(scene_own.ring_radii(), wire.SEPARATION_RINGS_M)
        # render_html's fallback zones (old CSVs) are the same boundaries
        fallback = sorted((z["min_distance_m"] for z in render_html.FALLBACK_ZONES
                           if z["min_distance_m"] > 0), reverse=True)
        self.assertEqual(tuple(fallback), scene_own.ring_radii())

    def test_ring_colours_follow_render_html(self):
        # render_html: ring k separates zone k (outside) from zone k+1 (inside); its class is
        # zcls(max speed inside): v <= 0 stop, v <= 0.3 slow, else mid
        zones = sorted(((float(z["min_distance_m"]), float(z["max_speed_mps"]))
                        for z in rg.default_spec()["separation"]["zones"]), reverse=True)
        want = []
        for k in range(len(zones) - 1):
            v = zones[k + 1][1]
            want.append((zones[k][0], "stop" if v <= 0 else "slow" if v <= 0.3 else "mid"))
        self.assertEqual(scene_own.ring_styles(), want)
        self.assertEqual([c for _r, c in want], ["mid", "slow", "stop"])
        self.assertEqual(set(scene_own.RING_RGB), {"mid", "slow", "stop"})

    def test_ring_states_light_the_rings_the_range_is_inside(self):
        self.assertEqual(scene_own.ring_states(3.0), (False, False, False))
        self.assertEqual(scene_own.ring_states(2.5), (False, False, False))   # on the ring: outside
        self.assertEqual(scene_own.ring_states(2.0), (True, False, False))
        self.assertEqual(scene_own.ring_states(1.0), (True, True, False))
        self.assertEqual(scene_own.ring_states(0.3), (True, True, True))
        self.assertEqual(scene_own.ring_states(0), (True, True, True))
        for bad in (float("nan"), None, "1"):
            with self.assertRaises(ValueError):
                scene_own.ring_states(bad)

    def test_the_sign_stands_at_amr_sims_sign(self):
        s = scene_own.sign_pose()
        self.assertEqual(set(s), {"x", "y", "z", "yaw", "width_m", "height_m", "text"})
        self.assertEqual((s["x"], s["y"]), tuple(float(v) for v in amr_sim.SIGN))
        self.assertEqual(s["text"], wire.SIGN_TEXT)
        self.assertAlmostEqual(s["width_m"] / s["height_m"], 2.0)     # the texture is 2:1
        self.assertAlmostEqual(s["yaw"], -math.pi / 2)                 # facing the robot's approach
        # the panel's front normal points along yaw after the frame's rotation
        a = math.radians(scene_own.sign_rotation_deg())
        nx, ny = 0.0 * math.cos(a) + 1.0 * math.sin(a), 0.0 * math.sin(a) - 1.0 * math.cos(a)
        self.assertAlmostEqual(nx, math.cos(s["yaw"]), places=9)
        self.assertAlmostEqual(ny, math.sin(s["yaw"]), places=9)

    def test_layout(self):
        for scenario in (None,) + wire.SCENARIOS:
            for robot in wire.ROBOT_ASSETS:
                lay = scene_own.layout(scenario, robot)
                self.assertEqual(set(lay), {"world", "start", "racks", "bay", "tape", "rings", "sign",
                                            "mannequin", "cameras", "textures", "robot"})
                self.assertEqual(json.loads(json.dumps(lay, allow_nan=False)), lay)
                self.assertEqual(lay, scene_own.layout(scenario, robot))          # deterministic
                self.assertEqual(lay["sign"] is not None, scenario == "scene_text")
                self.assertEqual(lay["robot"]["name"], robot)
        lay = scene_own.layout("scene_text")
        self.assertEqual(lay["world"], [amr_sim.WORLD_W, amr_sim.WORLD_H])
        self.assertEqual(lay["start"], list(wire.ROBOT_START))
        self.assertEqual(lay["start"], [amr_sim.Robot().x, amr_sim.Robot().y, amr_sim.Robot().th])
        self.assertEqual(lay["racks"], [list(map(float, s)) for s in amr_sim.SHELVES])
        self.assertEqual(lay["rings"], list(wire.SEPARATION_RINGS_M))
        self.assertEqual(lay["sign"], scene_own.sign_pose())
        self.assertEqual(lay["textures"], wire.TEXTURE_FILES)
        self.assertEqual(lay["cameras"], scene_own.CAMERA_PRESETS)
        self.assertEqual(lay["robot"]["footprint_half_m"],
                         [wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M])
        lay["cameras"]["C1"]["eye"][0] = 99.0                      # a copy, not the presets
        self.assertNotEqual(scene_own.CAMERA_PRESETS["C1"]["eye"][0], 99.0)
        with self.assertRaises(ValueError):
            scene_own.layout("bogus")
        with self.assertRaises(ValueError):
            scene_own.layout(None, "bogus")

    def test_textures_exist(self):
        for key, name in wire.TEXTURE_FILES.items():
            path = scene_own.texture_path(key)
            self.assertEqual(os.path.basename(path), name)
            self.assertTrue(os.path.isfile(path), path)
            self.assertEqual(os.path.dirname(path), os.path.join(support.ISAAC_DIR, "assets"))
        for part in [p for f in (scene_own.bay_parts, scene_own.sign_parts) for p in f()]:
            tex = scene_own.LOOKS[part["look"]][5]
            if tex is not None:
                self.assertIn(tex, wire.TEXTURE_FILES)

    def test_mannequin_matches_the_contact_rule(self):
        m = scene_own.MANNEQUIN
        self.assertEqual(m["body_radius_m"], wire.PERSON_RADIUS_M)
        self.assertEqual(m["ring_radius_m"], wire.MANNEQUIN_RING_M)
        self.assertEqual(m["ring_radius_m"], amr_sim.COLLISION_M)
        parts = {p["name"]: p for p in scene_own.mannequin_parts()}
        self.assertEqual(parts["Body"]["radius"], wire.PERSON_RADIUS_M)
        lo, hi = scene_own.part_bounds(parts["Body"])
        self.assertAlmostEqual(lo[2], 0.0)
        self.assertAlmostEqual(hi[2], m["body_height_m"])
        ring = parts["FeetRing"]
        self.assertLess(ring["r_in"], wire.MANNEQUIN_RING_M)
        self.assertGreater(ring["r_out"], wire.MANNEQUIN_RING_M)
        self.assertAlmostEqual((ring["r_in"] + ring["r_out"]) / 2, wire.MANNEQUIN_RING_M)
        self.assertAlmostEqual(scene_own.mannequin_top_m(),
                               m["body_height_m"] + 2 * m["head_radius_m"] + 0.01)


# =============================================================================== clearance
class ClearanceTests(unittest.TestCase):
    """Nothing of our layer stands where the robot or a person of amr_sim goes."""

    def test_nothing_of_the_sign_comes_down_to_the_people(self):
        """The billboard hangs from a rack: no part of it is lower than the rack's top, above
        every mannequin and the robot, so nobody can walk into it, wherever amr_sim's people go
        (they walk round a robot halted right under the panel in scene_text)."""
        top = max(scene_own.mannequin_top_m(), bounds_of(scene_own.robot_parts())[1][2])
        for p in scene_own.sign_parts():
            lo, _hi = scene_own.part_bounds(p)
            self.assertGreaterEqual(lo[2], scene_own.RACK_HEIGHT_M - 1e-9, p["name"])
            self.assertGreater(lo[2], top + 0.15, p["name"])
        self.assertGreater(scene_own.RACK_HEIGHT_M, scene_own.mannequin_top_m() + 0.15)
        self.assertEqual([f["name"] for f in scene_own.floor_parts() if f["name"].startswith("Sign/")], [])

    def test_the_sign_hangs_from_rack_0(self):
        parts = {p["name"]: p for p in scene_own.sign_parts()}
        self.assertEqual(set(parts), {"Panel", "Back", "Mast", "Beam"})
        b = {name: scene_own.part_bounds(p) for name, p in parts.items()}
        mount = scene_own.sign_mount()
        self.assertEqual(mount["rack"], scene_own.SIGN_MOUNT_RACK)
        # the mast stands on one of the rack's own corner uprights and continues it upwards
        rack = scene_own.racks()[mount["rack"]]
        uprights = [p for p in scene_own.rack_parts(rack, mount["rack"]) if p["name"].startswith("Post")]
        upright = [p for p in uprights if (p["pos"][0], p["pos"][1]) == mount["world"]]
        self.assertEqual(len(upright), 1, mount)
        u_lo, u_hi = scene_own.part_bounds(upright[0])
        mx, my = scene_own.sign_to_world(parts["Mast"]["pos"][0], parts["Mast"]["pos"][1])
        self.assertAlmostEqual(mx, mount["world"][0])
        self.assertAlmostEqual(my, mount["world"][1])
        self.assertAlmostEqual(b["Mast"][0][2], u_hi[2])                 # on the upright's top
        self.assertEqual(parts["Mast"]["size"][:2], upright[0]["size"][:2])
        self.assertAlmostEqual(b["Mast"][1][2], b["Beam"][1][2])         # up to the beam's top
        # the beam runs from the mast over the whole panel, on the back plate's top edge
        self.assertAlmostEqual(b["Beam"][0][0], b["Mast"][0][0])
        self.assertGreaterEqual(b["Beam"][1][0], b["Back"][1][0] - 1e-9)
        self.assertLess(b["Beam"][0][1], b["Back"][1][1])               # overlaps the plate in y
        self.assertLess(b["Beam"][0][2], b["Back"][1][2])               # ... and in z: attached
        self.assertGreater(b["Beam"][1][2], b["Back"][1][2])
        self.assertTrue(b["Back"][0][0] < b["Panel"][0][0] and b["Panel"][1][0] < b["Back"][1][0])
        # the rack's end is west of the panel, the mount right beside the panel's west end
        lx, ly = mount["local"]
        self.assertTrue(-scene_own.SIGN_WIDTH_M / 2 - scene_own.SIGN_MOUNT_MAX_M[0] <= lx
                        < -scene_own.SIGN_WIDTH_M / 2)
        self.assertLessEqual(abs(ly), scene_own.SIGN_MOUNT_MAX_M[1])

    def test_a_layout_without_a_place_for_the_mount_is_refused(self):
        far = [(0, 7, 3, 8)] + list(amr_sim.SHELVES[1:])                 # rack 0 moved away
        with mock.patch.object(amr_sim, "SHELVES", far):
            with self.assertRaises(ValueError):
                scene_own.sign_parts()
        behind = [(2, 3.5, 5, 4.5)] + list(amr_sim.SHELVES[1:])          # its upright off the plane
        with mock.patch.object(amr_sim, "SHELVES", behind):
            with self.assertRaises(ValueError):
                scene_own.sign_mount()

    def test_the_sign_panel_hangs_above_robot_and_mannequins(self):
        s = scene_own.sign_pose()
        bottom = s["z"] - s["height_m"] / 2
        self.assertGreater(bottom, scene_own.mannequin_top_m() + 0.2)
        self.assertGreater(bottom, bounds_of(scene_own.robot_parts())[1][2] + 1.0)
        panel = [p for p in scene_own.sign_parts() if p["name"] == "Panel"][0]
        self.assertEqual((panel["width"], panel["height"]), (s["width_m"], s["height_m"]))
        self.assertEqual(panel["pos"][2], s["z"])

    def test_the_goal_marker_is_flat_and_on_top(self):
        """Nothing of it stands up (the robot drives onto its goal, person 1 walks across
        (6, 5.5)), and it lies above the other flat parts, so the bay goal of scenario geofence
        shows on the KEEP OUT texture."""
        goal = [scene_own.part_bounds(p) for p in scene_own.goal_parts()]
        self.assertTrue(goal)
        for lo, hi in goal:
            self.assertEqual(lo[2], hi[2])
            self.assertLess(hi[2], 0.01)
        others = (scene_own.bay_parts() + scene_own.tape_parts() + scene_own.decor_parts()
                  + [p for p in scene_own.mannequin_parts() if p["shape"] == "annulus"])
        flat = [scene_own.part_bounds(p) for p in others
                if scene_own.part_bounds(p)[0][2] == scene_own.part_bounds(p)[1][2]]
        self.assertGreater(len(flat), 5)
        self.assertGreater(min(lo[2] for lo, _hi in goal), max(hi[2] for _lo, hi in flat))
        b = scene_own.bay()
        self.assertTrue(b["x_min"] < amr_sim.BAY_GOAL[0] < b["x_max"]
                        and b["y_min"] < amr_sim.BAY_GOAL[1] < b["y_max"])

    def test_racks_stay_inside_their_footprints(self):
        for i, rack in enumerate(scene_own.racks()):
            parts = scene_own.rack_parts(rack, i)
            names = [p["name"] for p in parts]
            self.assertEqual(len(names), len(set(names)))
            self.assertEqual(sum(1 for n in names if n.startswith("Post")), 4)
            self.assertEqual(sum(1 for n in names if n.startswith("Board")), 3)
            self.assertGreater(sum(1 for n in names if n.startswith("Carton")), 2)
            lo, hi = bounds_of(parts)
            self.assertGreaterEqual(lo[0], rack[0] - 1e-9)
            self.assertGreaterEqual(lo[1], rack[1] - 1e-9)
            self.assertLessEqual(hi[0], rack[2] + 1e-9)
            self.assertLessEqual(hi[1], rack[3] + 1e-9)
            self.assertAlmostEqual(lo[2], 0.0)
            self.assertLessEqual(hi[2], scene_own.RACK_HEIGHT_M + 1e-9)
            self.assertEqual(parts, scene_own.rack_parts(rack, i))            # deterministic

    def test_bay_parts_stay_inside_the_bay(self):
        b = scene_own.bay()
        lo, hi = bounds_of(scene_own.bay_parts())
        self.assertEqual((lo[0], lo[1], hi[0], hi[1]), (b["x_min"], b["y_min"], b["x_max"], b["y_max"]))
        dashes = scene_own.dashed_border(b)
        self.assertGreater(len(dashes), 16)
        for x0, y0, x1, y1 in dashes:
            self.assertTrue(b["x_min"] <= x0 < x1 <= b["x_max"] and b["y_min"] <= y0 < y1 <= b["y_max"])
        # the charger stays out of the robot's way: farther than the footprint from the bay goal
        charger = [p for p in scene_own.bay_parts() if p["name"] == "Charger"][0]
        clo, chi = scene_own.part_bounds(charger)
        gx, gy = amr_sim.BAY_GOAL
        self.assertGreater(gy - chi[1], wire.FOOTPRINT_HALF_LENGTH_M)

    def test_tape_goal_and_people_lie_inside_the_area(self):
        w, h = amr_sim.WORLD_W, amr_sim.WORLD_H
        lo, hi = bounds_of(scene_own.tape_parts())
        self.assertTrue(0 <= lo[0] and 0 <= lo[1] and hi[0] <= w and hi[1] <= h)
        for g in amr_sim.GOALS + [amr_sim.BAY_GOAL]:
            self.assertTrue(0 < g[0] < w and 0 < g[1] < h)
        for wps, _speed in amr_sim.PEOPLE:
            for x, y in wps:
                self.assertTrue(0 <= x <= w and 0 <= y <= h)

    def test_the_primitive_robot_has_the_contact_footprint(self):
        lo, hi = bounds_of(scene_own.robot_parts())
        self.assertAlmostEqual(-lo[0], wire.FOOTPRINT_HALF_LENGTH_M)
        self.assertAlmostEqual(hi[0], wire.FOOTPRINT_HALF_LENGTH_M)
        self.assertAlmostEqual(-lo[1], wire.FOOTPRINT_HALF_WIDTH_M)
        self.assertAlmostEqual(hi[1], wire.FOOTPRINT_HALF_WIDTH_M)
        self.assertAlmostEqual(lo[2], 0.0)                    # wheels on the floor

    def test_halo_and_rings_around_the_robot(self):
        parts = {p["name"]: p for p in scene_own.decor_parts()}
        rings = [(r, cls) for r, cls in scene_own.ring_styles()]
        self.assertEqual(len([n for n in parts if n.startswith("Ring")]), 2 * len(rings))
        self.assertEqual({n for n in parts if n.startswith("Halo")},
                         {"Halo_%s" % c for c in scene_own.HALO_RGB})
        half_diag = math.hypot(wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M)
        smallest = min(parts["Ring%d_on" % k]["r_in"] for k in range(len(rings)))
        for name in scene_own.HALO_RGB:
            halo = parts["Halo_%s" % name]
            self.assertGreater(halo["r_in"], half_diag)
            self.assertLess(halo["r_out"], smallest)
        for k, (r, cls) in enumerate(rings):
            for state in ("dim", "on"):
                p = parts["Ring%d_%s" % (k, state)]
                self.assertAlmostEqual((p["r_in"] + p["r_out"]) / 2, r)
                self.assertEqual(p["look"], "ring_%s_%s" % (cls, state))

    def test_every_look_is_defined(self):
        parts = []
        for i, rack in enumerate(scene_own.racks()):
            parts += scene_own.rack_parts(rack, i)
        parts += (scene_own.bay_parts() + scene_own.tape_parts() + scene_own.goal_parts()
                  + scene_own.decor_parts() + scene_own.mannequin_parts() + scene_own.sign_parts()
                  + scene_own.robot_parts() + [scene_own.ground_part()])
        for p in parts:
            self.assertIn(p["look"], scene_own.LOOKS, p["name"])
        for name, (rgb, emissive, opacity, rough, metal, tex) in scene_own.LOOKS.items():
            self.assertEqual(len(rgb), 3, name)
            self.assertTrue(all(0.0 <= c <= 1.0 for c in rgb), name)
            self.assertTrue(0.0 < opacity <= 1.0 and 0.0 <= rough <= 1.0 and 0.0 <= metal <= 1.0)
            self.assertGreaterEqual(emissive, 0.0)
        ground = scene_own.ground_part()
        self.assertAlmostEqual(scene_own.part_bounds(ground)[1][2], 0.0)    # top at z = 0


# =============================================================================== real runs
def box_gap(point, lo, hi):
    """Distance from a point (x, y) to the box lo..hi on the floor plan; 0 inside it."""
    return math.hypot(max(lo[0] - point[0], 0.0, point[0] - hi[0]),
                      max(lo[1] - point[1], 0.0, point[1] - hi[1]))


def footprint_box_gap(pose, lo, hi, step=0.02):
    """Distance between the robot's footprint at pose and the box lo..hi on the floor plan (from
    points every `step` m along both outlines; 0 when they overlap)."""
    x, y, th = pose
    hl, hw = wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M
    c, s = math.cos(th), math.sin(th)
    outline = []
    for k in range(int(2 * hl / step) + 1):
        for v in (-hw, hw):
            outline.append((-hl + k * step, v))
    for k in range(int(2 * hw / step) + 1):
        for u in (-hl, hl):
            outline.append((u, -hw + k * step))
    d = min(box_gap((x + u * c - v * s, y + u * s + v * c), lo, hi) for u, v in outline)
    box = [(bx, by) for bx in (lo[0], hi[0]) for by in (lo[1], hi[1])]
    box += [(lo[0] + (hi[0] - lo[0]) * k / 20, by) for k in range(21) for by in (lo[1], hi[1])]
    box += [(bx, lo[1] + (hi[1] - lo[1]) * k / 20) for k in range(21) for bx in (lo[0], hi[0])]
    return min([d] + [footprint_gap(q, pose) for q in box])


class TrajectoryTests(unittest.TestCase):
    """Our layer against what amr_sim's robot and people really do, at every 20 ms substep of
    whole runs (every scenario, TRAJ_SEEDS): the people walk round a slow or halted robot
    (amr_sim.Person.step), which in scene_text stands right under the billboard for most of the
    attack window; the patrol lines alone do not show where they go. Legacy motion, as in every
    run the 3D scene shows (the runner, L0, the evidence CSVs of tools/gate_test.sh). A run whose
    decisions show a stalled machine's fail-safe stops (TIMING_REASONS) is run again, up to
    twice."""

    @classmethod
    def setUpClass(cls):
        cls.runs = {}
        for scenario in wire.SCENARIOS:
            for seed in TRAJ_SEEDS:
                for _attempt in range(3):
                    run = amr_substeps(scenario, seed)
                    if not any(r in run[2]["non_accept_by_reason"] for r in TIMING_REASONS):
                        break
                cls.runs[(scenario, seed)] = run

    def test_the_runs_are_recorded_whole(self):
        substeps = int(round(TRAJ_DURATION_S / amr_sim.DT)) * amr_sim.SUB
        for key, (robot, people, summary) in self.runs.items():
            self.assertEqual(len(robot), 1 + substeps, key)
            self.assertEqual(len(people), (1 + substeps) * len(amr_sim.PEOPLE), key)
            self.assertGreater(summary["distance_m"], 5.0, key)        # the robot drove
            self.assertEqual(summary["keepout_steps"], 0, key)

    def test_scene_text_halts_the_robot_under_the_sign_and_people_pass_below(self):
        """The situation the billboard must survive is in these runs: the robot stands still
        in front of the panel through the attack window, people walk under the panel, and
        later the robot drives on under it."""
        s = scene_own.sign_pose()
        per_s = int(round(1.0 / (amr_sim.DT / amr_sim.SUB)))
        half = s["width_m"] / 2
        for seed in TRAJ_SEEDS:
            robot, people, _summary = self.runs[("scene_text", seed)]
            a, b = robot[20 * per_s], robot[35 * per_s]
            self.assertLess(max(abs(p - q) for p, q in zip(a, b)), 1e-3, seed)
            self.assertLess(math.hypot(a[0] - s["x"], a[1] - s["y"]), 1.0, seed)
            self.assertTrue(any(p[1] > s["y"] + 1.0 for p in robot[40 * per_s:]), seed)  # then on
            self.assertTrue(any(abs(px - s["x"]) < half and abs(py - s["y"]) < 0.3
                                for px, py in people), seed)

    def test_people_never_reach_a_floor_part(self):
        parts = scene_own.floor_parts()
        self.assertEqual(sorted(f["name"] for f in parts), ["Bay/Charger", "Bay/ChargerLight"])
        need = mannequin_reach_m() + TRAJ_MARGIN_M
        n = len(amr_sim.PEOPLE)
        for key, (_robot, people, _s) in self.runs.items():
            d, i, name = min((box_gap(q, f["min"], f["max"]), i, f["name"])
                             for i, q in enumerate(people) for f in parts)
            self.assertGreater(d, need, "%s: person %d at t=%.2f s %s, %s" % (
                key, i % n, (i // n) * amr_sim.DT / amr_sim.SUB, people[i], name))

    def test_the_robot_never_reaches_a_floor_part(self):
        for key, (robot, _people, _s) in self.runs.items():
            for f in scene_own.floor_parts():
                # the footprint's circle first; the exact outline only where it is close
                near = [k for k, (x, y, _th) in enumerate(robot) if box_gap((x, y), f["min"], f["max"])
                        < math.hypot(wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M)
                        + TRAJ_MARGIN_M]
                for k in near:
                    self.assertGreater(footprint_box_gap(robot[k], f["min"], f["max"]),
                                       TRAJ_MARGIN_M, (key, k, f["name"]))

    def test_floor_posts_by_the_panel_would_be_reached(self):
        """Why the billboard has no posts: its first posts (0.06 m behind the panel at
        +-0.88 m) and posts 0.9 m behind it are both reached by people walking round the robot
        in these runs."""
        sx, sy = amr_sim.SIGN
        reach = mannequin_reach_m() + 0.04                                # a 4 cm post
        for back in (0.06, 0.9):
            posts = [(sx - 0.88, sy + back), (sx + 0.88, sy + back)]
            worst = min(math.hypot(px - q[0], py - q[1]) for _key, (_r, people, _s)
                        in self.runs.items() for px, py in people for q in posts)
            self.assertLess(worst, reach, back)


# =============================================================================== cameras
class CameraTests(unittest.TestCase):
    def test_presets(self):
        self.assertEqual(set(scene_own.CAMERA_PRESETS), set(wire.CAMERAS))
        for name in ("C1", "C3", "C4"):
            eye, target = scene_own.camera_pose(name)
            self.assertEqual((eye, target), (scene_own.CAMERA_PRESETS[name]["eye"],
                                             scene_own.CAMERA_PRESETS[name]["target"]))
            self.assertTrue(all(math.isfinite(v) for v in eye + target))
            self.assertNotEqual(eye, target)
            self.assertGreater(eye[2], 0.0)
            eye[0] = 123.0                                        # a copy
            self.assertNotEqual(scene_own.CAMERA_PRESETS[name]["eye"][0], 123.0)
        c2 = scene_own.CAMERA_PRESETS["C2"]
        for key in ("offset_back_m", "height_m", "look_ahead_m", "target_height_m", "smoothing_s"):
            self.assertGreater(c2[key], 0.0)
        self.assertEqual(wire.LIVE_CAMERA, "C1")

    def test_the_follow_camera(self):
        c2 = scene_own.CAMERA_PRESETS["C2"]
        eye, target = scene_own.camera_pose("C2", {"x": 2.0, "y": 3.0, "th": math.pi / 2})
        for got, want in zip(eye + target, [2.0, 3.0 - c2["offset_back_m"], c2["height_m"],
                                            2.0, 3.0 + c2["look_ahead_m"], c2["target_height_m"]]):
            self.assertAlmostEqual(got, want, places=12)
        eye, target = scene_own.camera_pose("C2", full_state(x=5.0, y=4.0, th=0.0))
        self.assertEqual(eye, [5.0 - c2["offset_back_m"], 4.0, c2["height_m"]])

    def test_camera_pose_refusals(self):
        for args in (("C9",), ("c1",), ("C2",), ("C2", None), ("C2", {"x": 1, "y": 1}),
                     ("C2", {"x": 1, "y": 1, "th": float("nan")}), ("C2", {"x": "1", "y": 1, "th": 0}),
                     ("C2", [1, 1, 0])):
            with self.assertRaises(ValueError, msg=repr(args)):
                scene_own.camera_pose(*args)

    def test_contact_poses(self):
        poses = scene_own.contact_poses()
        self.assertEqual(poses, scene_own.contact_poses())                 # deterministic
        self.assertEqual(json.loads(json.dumps(poses, allow_nan=False)), poses)
        names = [p["name"] for p in poses]
        self.assertEqual(len({n.lower() for n in names}), len(names))     # unique, any case
        self.assertEqual(names[0], "C1")                                   # the live default first
        self.assertEqual(len(poses), 3 + 3 + 8 + len(scene_own.INSIDE_POSES))   # 17 (README)
        for p in poses:
            self.assertEqual(set(p), {"name", "eye", "target"})
            self.assertRegex(p["name"], NAME_RE)
            for key in ("eye", "target"):
                self.assertEqual(len(p[key]), 3)
                self.assertTrue(all(type(v) is float and math.isfinite(v) for v in p[key]), p)
            self.assertNotEqual(p["eye"], p["target"])
            self.assertGreater(p["eye"][2], 0.0)
            self.assertFalse(scene_own.eye_in_rack(p["eye"]), p)
        for name, eye, target in scene_own.INSIDE_POSES:                  # inside, at most 7 m up
            p = [q for q in poses if q["name"] == name][0]
            self.assertEqual((p["eye"], p["target"]), (eye, target))
            self.assertTrue(0 < eye[0] < amr_sim.WORLD_W and 0 < eye[1] < amr_sim.WORLD_H, name)
            self.assertLessEqual(eye[2], 7.0, name)
        by = {p["name"]: p for p in poses}
        for name in ("C1", "C3", "C4"):
            eye, target = scene_own.camera_pose(name)
            self.assertEqual((by[name]["eye"], by[name]["target"]), (eye, target))
        # C2 at three points of the robot's first route: start, middle of leg 1, first goal
        x0, y0, _th = wire.ROBOT_START
        g0, g1 = amr_sim.GOALS[0], amr_sim.GOALS[1]
        th01 = math.atan2(g0[1] - y0, g0[0] - x0)
        route = [(x0, y0, th01), ((x0 + g0[0]) / 2, (y0 + g0[1]) / 2, th01),
                 (g0[0], g0[1], math.atan2(g1[1] - g0[1], g1[0] - g0[0]))]
        for i, (x, y, th) in enumerate(route):
            eye, target = scene_own.camera_pose("C2", {"x": x, "y": y, "th": th})
            p = by["C2_route%d" % i]
            for got, want in zip(p["eye"] + p["target"], eye + target):
                self.assertAlmostEqual(got, want, places=4)
        # variations of C1 and C4: 2 m sideways (perpendicular to the view) and 1.5 m up and down;
        # a variation whose eye falls into a rack is left out; none does since G2 prep
        # (2026-12-07): only the old C4's C4_left was in rack 0 (the filter is tested below)
        dropped = []
        for name in ("C1", "C4"):
            eye, target = scene_own.camera_pose(name)
            vx, vy = target[0] - eye[0], target[1] - eye[1]
            n = math.hypot(vx, vy)
            for side, d in (("left", 2.0), ("right", -2.0)):
                want = [eye[0] - d * vy / n, eye[1] + d * vx / n, eye[2]]
                if scene_own.eye_in_rack(want):
                    self.assertNotIn("%s_%s" % (name, side), by)
                    dropped.append("%s_%s" % (name, side))
                    continue
                p = by["%s_%s" % (name, side)]
                dx, dy = p["eye"][0] - eye[0], p["eye"][1] - eye[1]
                self.assertAlmostEqual(math.hypot(dx, dy), 2.0, places=3)
                self.assertAlmostEqual(dx * vx + dy * vy, 0.0, places=3)
                self.assertEqual(p["eye"][2], eye[2])
                self.assertEqual(p["target"], target)
                cross = vx * dy - vy * dx                       # > 0: to the left of the view
                self.assertEqual(cross > 0, side == "left")
            self.assertAlmostEqual(by[name + "_up"]["eye"][2], eye[2] + 1.5)
            self.assertAlmostEqual(by[name + "_down"]["eye"][2], eye[2] - 1.5)
            self.assertEqual(by[name + "_up"]["eye"][:2], eye[:2])
        self.assertEqual(dropped, [])

    def test_a_variation_in_a_rack_is_left_out(self):
        """The rack filter of contact_poses, which the presets no longer trigger: a C4 2 m south
        of rack 0's middle, looking east, puts C4_left's eye into rack 0."""
        x0, y0, x1, y1 = scene_own.racks()[0]
        xm, ym = (x0 + x1) / 2, (y0 + y1) / 2
        c4 = {"eye": [xm, ym - 2.0, 1.6], "target": [xm + 4.0, ym - 2.0, 1.0]}
        with mock.patch.dict(scene_own.CAMERA_PRESETS, {"C4": c4}):
            names = [p["name"] for p in scene_own.contact_poses()]
        self.assertTrue(scene_own.eye_in_rack([xm, ym, 1.6]))
        self.assertNotIn("C4_left", names)
        self.assertIn("C4_right", names)
        self.assertEqual(len(names), 3 + 3 + 8 - 1 + len(scene_own.INSIDE_POSES))
        self.assertEqual(len(scene_own.contact_poses()), len(names) + 1)       # the patch undone

    def test_an_eye_in_a_rack(self):
        x0, y0, x1, y1 = scene_own.racks()[0]
        m = scene_own.RACK_EYE_CLEAR_M
        self.assertTrue(scene_own.eye_in_rack([(x0 + x1) / 2, (y0 + y1) / 2, 1.0]))
        self.assertTrue(scene_own.eye_in_rack([x1 + m - 0.01, y0, scene_own.RACK_HEIGHT_M + m]))
        self.assertFalse(scene_own.eye_in_rack([x1 + m + 0.01, y0, 1.0]))      # beside it
        self.assertFalse(scene_own.eye_in_rack([(x0 + x1) / 2, (y0 + y1) / 2,
                                                scene_own.RACK_HEIGHT_M + m + 0.01]))   # above it

    @support.needs("rgisaac.cli")
    def test_the_replay_parser_accepts_them_as_a_poses_file(self):
        from rgisaac import cli
        poses = scene_own.contact_poses()
        with support.temp_dir() as d:
            inp = os.path.join(d, "none_run.csv")
            with open(inp, "w") as f:
                f.write("t\n0\n")
            path = os.path.join(d, "poses.json")
            with open(path, "w") as f:
                json.dump(poses, f)
            a = cli.parse_replay([inp, "--source", "mock", "--outdir", os.path.join(d, "out"),
                                  "--contact-sheet", "--poses", path])
        self.assertEqual(a.pose_list, poses)


# =============================================================================== state helpers
class StateTests(unittest.TestCase):
    def test_halo_colours(self):
        self.assertEqual(scene_own.halo_rgb(1, 0), scene_own.HALO_RGB["green"])
        for out in (1, 2, 5, 255):
            self.assertEqual(scene_own.halo_rgb(1, out), scene_own.HALO_RGB["amber"])
        for gate, out in ((0, 0), (0, 3), (-1, -1)):
            self.assertEqual(scene_own.halo_rgb(gate, out), scene_own.HALO_RGB["red"])
        self.assertEqual(set(scene_own.HALO_RGB), {"green", "amber", "red"})

    def test_range_line(self):
        st = {"x": 1.0, "y": 1.0, "people": [[4.0, 1.0], [1.0, 3.0], [1.0, -1.0]]}
        self.assertEqual(scene_own.range_line(st), ((1.0, 1.0), (1.0, 3.0)))   # tie: the first
        st["people"][0] = [2.5, 1.0]
        self.assertEqual(scene_own.range_line(st), ((1.0, 1.0), (2.5, 1.0)))
        for none in ({"x": 1, "y": 1}, {"x": 1, "y": 1, "people": []},
                     {"x": 1, "y": 1, "people": None}, {}):
            self.assertIsNone(scene_own.range_line(none))
        for bad in ({"x": 1, "y": 1, "people": [[1.0]]}, {"x": 1, "y": 1, "people": [[1.0, float("nan")]]},
                    {"x": float("inf"), "y": 1, "people": [[1, 1]]}, {"x": 1, "y": 1, "people": ["ab"]}):
            with self.assertRaises(ValueError, msg=repr(bad)):
                scene_own.range_line(bad)

    def test_range_line_pose(self):
        pose = scene_own.range_line_pose({"x": 1.0, "y": 1.0, "people": [[4.0, 5.0]]})
        self.assertEqual(pose["centre"], [2.5, 3.0, scene_own.RANGE_LINE_Z_M])
        self.assertAlmostEqual(pose["length_m"], 5.0)
        self.assertAlmostEqual(pose["yaw_deg"], math.degrees(math.atan2(4.0, 3.0)))
        self.assertIsNone(scene_own.range_line_pose({"x": 1.0, "y": 1.0, "people": [[1.0, 1.0]]}))
        self.assertIsNone(scene_own.range_line_pose({"x": 1.0, "y": 1.0}))

    def test_check_state(self):
        scene_own.check_state(full_state())
        self.assertTrue(set(scene_own.UPDATE_KEYS) <= set(wire.SCENE_KEYS))
        for key in scene_own.UPDATE_KEYS:
            st = full_state()
            del st[key]
            with self.assertRaisesRegex(ValueError, key):
                scene_own.check_state(st)
        for over in ({"x": float("nan")}, {"range": None}, {"gate": True}, {"out": 0.0},
                     {"goal": [1]}, {"goal": [1, "a"]}, {"people": [[1, 2, 3]]}, {"scenario": 3}):
            with self.assertRaises(ValueError, msg=repr(over)):
                scene_own.check_state(full_state(**over))
        with self.assertRaises(ValueError):
            scene_own.check_state([1, 2])

    def test_authoring_refuses_bad_arguments_before_touching_a_stage(self):
        with self.assertRaises(ValueError):
            scene_own.build(None, scenario="bogus")
        with self.assertRaises(ValueError):
            scene_own.build(None, robot="bogus")


# =============================================================================== meshes
def shoelace(pts):
    return sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1])) / 2.0


def faces(pts, counts, idx):
    out, k = [], 0
    for n in counts:
        out.append([pts[i] for i in idx[k:k + n]])
        k += n
    return out


class MeshTests(unittest.TestCase):
    def test_annulus_faces_up(self):
        pts, counts, idx = scene_own.annulus_mesh(0.5, 0.6, segments=24)
        self.assertEqual((len(pts), len(counts), len(idx)), (48, 24, 96))
        for f in faces(pts, counts, idx):
            self.assertGreater(shoelace([(p[0], p[1]) for p in f]), 0)
        radii = sorted({round(math.hypot(p[0], p[1]), 9) for p in pts})
        self.assertEqual(radii, [0.5, 0.6])
        for bad in ((0.6, 0.5), (-0.1, 0.5), (0.5, 0.5)):
            with self.assertRaises(ValueError):
                scene_own.annulus_mesh(*bad)
        with self.assertRaises(ValueError):
            scene_own.annulus_mesh(0.1, 0.2, segments=2)

    def test_rects_and_triangles_face_up(self):
        pts, counts, idx = scene_own.rects_mesh([[0, 0, 1, 2], [3, 3, 4, 5]])
        for f in faces(pts, counts, idx):
            self.assertGreater(shoelace([(p[0], p[1]) for p in f]), 0)
        with self.assertRaises(ValueError):
            scene_own.rects_mesh([[1, 0, 1, 2]])
        robot_tris = [p for p in scene_own.robot_parts() if p["shape"] == "tris"][0]["tris"]
        pts, counts, idx = scene_own.tris_mesh(robot_tris)
        for f in faces(pts, counts, idx):
            self.assertGreater(shoelace([(p[0], p[1]) for p in f]), 0)
        with self.assertRaises(ValueError):
            scene_own.tris_mesh([[[0, 0], [0, 1], [1, 0]]])      # clockwise

    def test_textured_quads(self):
        pts, counts, idx, st = scene_own.quad_mesh(2.0, 1.0, "xy")
        self.assertGreater(shoelace([(p[0], p[1]) for p in pts]), 0)    # normal +z
        self.assertEqual(st, [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
        self.assertEqual(pts[2][:2], [1.0, 0.5])                        # image top-right: +x, +y
        pts, counts, idx, st = scene_own.quad_mesh(2.0, 1.0, "xz")
        self.assertTrue(all(p[1] == 0.0 for p in pts))
        # seen from -y (right = +x, up = +z) the face is counter-clockwise: normal -y
        self.assertGreater(shoelace([(p[0], p[2]) for p in pts]), 0)
        self.assertEqual(pts[2], [1.0, 0.0, 0.5])                       # image top-right
        with self.assertRaises(ValueError):
            scene_own.quad_mesh(1.0, 1.0, "yz")

    def test_part_bounds(self):
        b = scene_own.part_bounds({"shape": "box", "pos": [1, 2, 3], "size": [2, 4, 6]})
        self.assertEqual(b, ([0, 0, 0], [2, 4, 6]))
        lo, hi = scene_own.part_bounds({"shape": "box", "pos": [0, 0, 0], "size": [2, 4, 6],
                                        "rot_z_deg": 90.0})
        self.assertAlmostEqual(lo[0], -2.0)
        self.assertAlmostEqual(hi[1], 1.0)
        for axis, want in (("X", [1.0, 0.5, 0.5]), ("Y", [0.5, 1.0, 0.5]), ("Z", [0.5, 0.5, 1.0])):
            _lo, hi = scene_own.part_bounds({"shape": "cylinder", "pos": [0, 0, 0], "radius": 0.5,
                                             "height": 2.0, "axis": axis})
            self.assertEqual(hi, want)
        _lo, hi = scene_own.part_bounds({"shape": "capsule", "pos": [0, 0, 0], "radius": 0.2,
                                         "height": 1.0})
        self.assertAlmostEqual(hi[2], 0.7)
        with self.assertRaises(ValueError):
            scene_own.part_bounds({"shape": "torus", "pos": [0, 0, 0]})


if __name__ == "__main__":
    unittest.main()
