"""Tests of rgisaac.camrange: the range rules (the nearest person, a missed person held and
closing, the near-field floor, nobody, the near point never held, -1.0 on a stale image, an
invalid result or a fault), the render-lag ring (an image carries the time and pose of the
render it shows) and the field switch (the spin field chosen from the grabs' poses, and carried
with the frame to the worker).

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_camrange.py -v
"""
import io
import math
import unittest
from contextlib import redirect_stderr

import support

from rgisaac import camrange, wire  # noqa: E402
from rgisaac.camworker import Result  # noqa: E402
from test_camworker import CENTRE_BOX, image, rgb, wait_for  # noqa: E402
from test_camgeom import wall_depth  # noqa: E402

V = wire.CAM_VPERSON_MPS
NOBODY = wire.CAM_NOBODY_M
INVALID = (wire.CAM_INVALID_M, -1, wire.CAM_INVALID_M)


class RangerTests(unittest.TestCase):
    def test_the_nearest_person_closing_from_the_image_time(self):
        r = camrange.Ranger()
        res = Result(1.0, ((4.0, 0.0), (0.0, 3.0)))          # 4 m and 3 m from (0, 0)
        self.assertEqual(r.step(1.0, 0.0, 0.0, res, None), (3.0, 2, NOBODY))
        value, n, _near = r.step(1.1, 0.0, 0.0, res, None)
        self.assertAlmostEqual(value, 3.0 - V * 0.1)
        self.assertEqual(n, 2)
        value, _n, _near = r.step(1.1, 0.0, 1.0, res, None)   # the robot moved 1 m closer
        self.assertAlmostEqual(value, 2.0 - V * 0.1)

    def test_nobody(self):
        r = camrange.Ranger()
        self.assertEqual(r.step(0.0, 0.0, 0.0, Result(0.0, ()), None), (NOBODY, 0, NOBODY))
        self.assertEqual(r.step(0.1, 0.0, 0.0, Result(0.1, ((12.0, 0.0),)), None),
                         (NOBODY, 1, NOBODY))

    def test_a_missed_person_is_held_and_closes_to_the_floor(self):
        r = camrange.Ranger()
        self.assertEqual(r.step(0.0, 0.0, 0.0, Result(0.0, ((3.0, 0.0),)), None), (3.0, 1, NOBODY))
        value, n, _near = r.step(0.5, 0.0, 0.0, Result(0.5, ()), None)
        self.assertAlmostEqual(value, 3.0 - V * 0.5)
        self.assertEqual(n, 0)
        self.assertEqual(r.step(1.5, 0.0, 0.0, Result(1.45, ()), None),
                         (wire.CAM_NF_FLOOR_M, 0, NOBODY))    # 3.0 - 1.6 * 1.5 = 0.6
        self.assertEqual(r.step(1.55, 0.0, 0.0, Result(1.5, ()), None),
                         (NOBODY, 0, NOBODY))                 # held 1.55 s: forgotten

    def test_the_floor_bounds_closing_only(self):
        self.assertEqual(camrange.closing(1.0, 1.0), wire.CAM_NF_FLOOR_M)
        self.assertEqual(camrange.closing(0.4, 1.0), 0.4)
        self.assertEqual(camrange.closing(2.0, -1.0), 2.0)
        r = camrange.Ranger()
        self.assertEqual(r.step(0.0, 0.0, 0.0, Result(0.0, ((0.4, 0.0),)), None), (0.4, 1, NOBODY))

    def test_a_missed_person_beside_a_farther_one(self):
        """The newest result shows only someone farther than the held person could have walked
        away: the held person was missed and stays held."""
        r = camrange.Ranger()
        r.step(0.0, 0.0, 0.0, Result(0.0, ((2.0, 0.0),)), None)
        value, n, _near = r.step(0.1, 0.0, 0.0, Result(0.1, ((6.0, 0.0),)), None)
        self.assertAlmostEqual(value, 2.0 - V * 0.1)
        self.assertEqual(n, 1)

    def test_a_person_walking_away_is_followed(self):
        r = camrange.Ranger()
        r.step(0.0, 0.0, 0.0, Result(0.0, ((2.0, 0.0),)), None)
        self.assertEqual(r.step(0.1, 0.0, 0.0, Result(0.1, ((2.15, 0.0),)), None),
                         (2.15, 1, NOBODY))

    def test_an_invalid_result_keeps_the_held_person(self):
        """A person box without usable depth (points None): -1.0 while that result is the
        newest, and the person held before it is still held, closing from their image's time."""
        r = camrange.Ranger()
        self.assertEqual(r.step(0.0, 0.0, 0.0, Result(0.0, ((3.0, 0.0),)), None), (3.0, 1, NOBODY))
        self.assertEqual(r.step(0.1, 0.0, 0.0, Result(0.1, None), None), INVALID)
        self.assertEqual(r.step(0.15, 0.0, 0.0, Result(0.1, None), None), INVALID)
        value, n, _near = r.step(0.2, 0.0, 0.0, Result(0.2, ()), None)
        self.assertAlmostEqual(value, 3.0 - V * 0.2)
        self.assertEqual(n, 0)

    def test_invalid(self):
        r = camrange.Ranger()
        res = Result(1.0, ((3.0, 0.0),))
        self.assertEqual(r.step(1.0, 0.0, 0.0, None, None), INVALID)
        self.assertEqual(r.step(1.0, 0.0, 0.0, res, "RuntimeError: boom"), INVALID)
        self.assertEqual(r.step(1.0 + wire.CAM_MAX_AGE_S, 0.0, 0.0, res, None)[1], 1)
        self.assertEqual(r.step(1.01 + wire.CAM_MAX_AGE_S, 0.0, 0.0, res, None), INVALID)

    def test_a_near_point_alone(self):
        """Its distance from the robot's centre now, closing from its image's time."""
        r = camrange.Ranger()
        res = Result(1.0, (), (2.0, 0.0))
        self.assertEqual(r.step(1.0, 0.0, 0.0, res, None), (2.0, 0, 2.0))
        value, n, near = r.step(1.1, 0.5, 0.0, res, None)    # the robot moved 0.5 m closer
        self.assertAlmostEqual(value, 1.5 - V * 0.1)
        self.assertEqual((n, near), (0, value))

    def test_the_nearer_of_a_person_and_the_near_point(self):
        r = camrange.Ranger()
        self.assertEqual(r.step(0.0, 0.0, 0.0, Result(0.0, ((3.0, 0.0),), (2.0, 0.0)), None),
                         (2.0, 1, 2.0))
        self.assertEqual(r.step(0.1, 0.0, 0.0, Result(0.1, ((1.5, 0.0),), (2.0, 0.0)), None),
                         (1.5, 1, 2.0))

    def test_a_near_point_is_not_held(self):
        r = camrange.Ranger()
        self.assertEqual(r.step(0.0, 0.0, 0.0, Result(0.0, (), (2.0, 0.0)), None), (2.0, 0, 2.0))
        self.assertEqual(r.step(0.1, 0.0, 0.0, Result(0.1, ()), None), (NOBODY, 0, NOBODY))

    def test_invalid_with_a_near_point(self):
        """A stale result, an invalid one (a person box without usable depth) and a fault still
        give -1.0 when the result has a near point."""
        r = camrange.Ranger()
        near = (1.0, 0.0)
        self.assertEqual(r.step(0.01 + wire.CAM_MAX_AGE_S, 0.0, 0.0, Result(0.0, (), near), None),
                         INVALID)
        self.assertEqual(r.step(0.0, 0.0, 0.0, Result(0.0, None, near), None), INVALID)
        self.assertEqual(r.step(0.0, 0.0, 0.0, Result(0.0, (), near), "RuntimeError: boom"),
                         INVALID)


@support.needs_numpy
class CamRangeTests(unittest.TestCase):
    def test_an_image_carries_the_time_and_pose_of_the_render_it_shows(self):
        reads = []

        def read():
            reads.append(1)
            return rgb(), wall_depth(3.0)

        cam = camrange.CamRange(support.fake_cam_model([CENTRE_BOX]), "capsule", read)
        self.addCleanup(cam.close)
        renders = [(0.04, 0.0), (0.08, 0.5), (0.12, 1.0)]     # (t, robot x)
        for t, x in renders[:wire.CAM_LAG_RENDERS]:
            cam.grab(t, x, 0.0, 0.0)
        self.assertEqual(reads, [])                           # no image before the ring fills
        self.assertEqual(cam.step(0.1, 0.0, 0.0), INVALID)
        cam.grab(0.12, 1.0, 0.0, 0.0)
        wait_for(lambda: cam.step(0.12, 0.0, 0.0)[1] == 1)
        value, n, _near = cam.step(0.12, 0.0, 0.0)
        axis = wire.CAM_MOUNT_M[0] + 3.0 + wire.CAM_AXIS_OFFSET_M["capsule"]   # from x = 0.0
        self.assertAlmostEqual(value, axis - V * 0.08, places=2)
        self.assertEqual((n, reads), (1, [1]))

    def test_stats_count_grabs_steps_and_frames(self):
        """The diagnostics: no result before the first frame, then a valid step, then one whose
        image (t = 0.04) is older than CAM_MAX_AGE_S; one frame put and detected, one box."""
        cam = camrange.CamRange(support.fake_cam_model([CENTRE_BOX]), "capsule",
                                lambda: (rgb(), wall_depth(3.0)))
        self.addCleanup(cam.close)
        cam.grab(0.04, 0.0, 0.0, 0.0)
        cam.grab(0.08, 0.0, 0.0, 0.0)
        self.assertEqual(cam.step(0.08, 0.0, 0.0), INVALID)
        cam.grab(0.12, 0.0, 0.0, 0.0)
        wait_for(lambda: cam.step(0.12, 0.0, 0.0)[1] == 1)
        self.assertEqual(cam.step(0.04 + wire.CAM_MAX_AGE_S + 0.01, 0.0, 0.0), INVALID)
        s = cam.stats()
        self.assertEqual((s["grabs"], s["put"]), (1, 1))
        self.assertEqual(s["no_image"]["front"], 0)
        steps = s["steps"]
        self.assertGreaterEqual(steps["no_result"], 1)
        self.assertGreaterEqual(steps["valid"], 1)
        self.assertEqual((steps["too_old"], steps["fault"], steps["points_none"]), (1, 0, 0))
        self.assertAlmostEqual(s["age_ms"]["max"], 1000.0 * (wire.CAM_MAX_AGE_S + 0.01), delta=0.2)
        w = s["worker"]
        self.assertEqual((w["frames"], w["replaced"], w["boxes"]["front"]), (1, 0, 1))
        self.assertEqual(w["invalid"]["front"], 0)
        self.assertEqual(w["lat_ms"]["n"], 1)

    def test_the_side_and_rear_cameras_take_turns(self):
        """From the first full-ring grab on, one side or rear camera per grab: left, right, rear,
        left; one without an image leaves that frame front-only (two frames: two detections, then
        one)."""
        calls = []

        def read_side(i):
            calls.append(i)
            cam = wire.CAM_SIDES[i]
            return (None if i == 1 else image(cam, 0)), wall_depth(2.0, cam)

        model = support.fake_cam_model([])
        cam = camrange.CamRange(model, "figure", lambda: (rgb(), wall_depth(3.0)), read_side)
        self.addCleanup(cam.close)
        for k in range(wire.CAM_LAG_RENDERS + 1):
            cam.grab(0.04 * (k + 1), 0.0, 0.0, 0.0)
        wait_for(lambda: cam.stats()["worker"]["frames"] == 1)
        self.assertEqual(len(model.seen), 2)
        cam.grab(0.16, 0.0, 0.0, 0.0)
        wait_for(lambda: cam.stats()["worker"]["frames"] == 2)
        self.assertEqual(len(model.seen), 3)
        for t in (0.20, 0.24):
            cam.grab(t, 0.0, 0.0, 0.0)
        self.assertEqual(calls, [0, 1, 2, 0])
        self.assertEqual(cam.stats()["no_image"]["right"], 1)

    def test_a_fault_is_noted_once(self):
        cam = camrange.CamRange(support.fake_cam_model(error=RuntimeError("boom")), "figure",
                                lambda: (rgb(), wall_depth(3.0)))
        self.addCleanup(cam.close)
        for t in (0.04, 0.08, 0.12):
            cam.grab(t, 0.0, 0.0, 0.0)
        err = io.StringIO()
        with redirect_stderr(err):
            wait_for(lambda: cam.step(0.12, 0.0, 0.0) == INVALID
                     and "boom" in err.getvalue())
            cam.step(0.16, 0.0, 0.0)
        self.assertEqual(err.getvalue().count("boom"), 1)

    def test_a_spinning_robot_gets_the_spin_field(self):
        """A wall 1.0 m ahead of the robot's centre: beyond the spin field while the robot spins
        in place (2.5 rad/s), in the near field once it drives (1 m/s): each frame goes to the
        worker with its grab's length, and with one side camera's images."""
        model = support.fake_cam_model([])
        cam = camrange.CamRange(model, "figure",
                                lambda: (rgb(), wall_depth(1.0 - wire.CAM_MOUNT_M[0])),
                                lambda i: (image(wire.CAM_SIDES[i], 0),
                                           wall_depth(2.0, wire.CAM_SIDES[i])))
        self.addCleanup(cam.close)
        for k in range(3):
            cam.grab(0.04 * (k + 1), 0.0, 0.0, 0.1 * k)
        wait_for(lambda: cam.step(0.12, 0.0, 0.0)[1] == 0)
        self.assertEqual(cam.step(0.12, 0.0, 0.0), (NOBODY, 0, NOBODY))
        self.assertEqual(len(model.seen), 2)
        cam.grab(0.16, 0.04, 0.0, 0.2)
        wait_for(lambda: cam.step(0.16, 0.0, 0.0)[2] != NOBODY)
        _value, _n, near = cam.step(0.16, 0.0, 0.0)     # image of t = 0.08, the robot at (0, 0)
        self.assertAlmostEqual(near, 1.0 - V * 0.08, delta=0.02)


class FieldSwitchTests(unittest.TestCase):
    def test_the_spin_field_is_chosen_from_poses(self):
        """(t, x, y, th) of the previous grab and of this one; 0.04 s apart."""
        drive, spin = wire.CAM_NF_LENGTH_M, wire.CAM_NF_SPIN_LENGTH_M
        pi = math.pi
        cases = (
            ("the first grab", None, (0.04, 1.0, 1.0, 0.1), drive),
            ("spinning in place", (0.0, 1.0, 1.0, 0.0), (0.04, 1.002, 1.0, 0.1), spin),
            ("spinning the other way", (0.0, 1.0, 1.0, 0.0), (0.04, 1.0, 1.0, -0.1), spin),
            ("driving straight", (0.0, 1.0, 1.0, 0.0), (0.04, 1.04, 1.0, 0.0), drive),
            ("driving a curve", (0.0, 1.0, 1.0, 0.0), (0.04, 1.0, 1.02, 0.1), drive),
            ("turning slowly", (0.0, 1.0, 1.0, 0.0), (0.04, 1.0, 1.0, 0.01), drive),
            ("spinning across +-pi", (0.0, 1.0, 1.0, -pi + 0.05), (0.04, 1.0, 1.0, pi - 0.05),
             spin),
            ("still across +-pi", (0.0, 1.0, 1.0, pi - 0.001), (0.04, 1.0, 1.0, -pi + 0.001),
             drive),
        )
        for name, prev, now, want in cases:
            with self.subTest(name):
                self.assertEqual(camrange.nf_length(prev, now), want)


if __name__ == "__main__":
    unittest.main()
