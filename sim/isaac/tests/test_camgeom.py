"""Tests of rgisaac.camgeom: a box on a synthetic depth image of a flat wall ahead of the robot
camera gives the wall's known distance, the box centre's bearing, the axis offset along it, and
None without usable depth; near_point on synthetic scenes built from the camera's axes: the floor
never counts, a wall across the path within 2.5 m does, a wall beside the path or farther does
not, nor an object on too few sampled pixels, nor anything beyond the given length (the spin
field) or a rack end 0.34 m to the side; the side and rear cameras put a wall across their
heading at its known robot-frame point; to_world turns and moves a robot-frame point.

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_camgeom.py -v
"""
import math
import unittest

import support

from rgisaac import camgeom, wire  # noqa: E402

DOWN = math.radians(-wire.CAM_PITCH_DEG)
LENS_X = wire.CAM_MOUNT_M[0]


def wall_depth(dist, cam=wire.CAM_FRONT):
    """The depth image of camera cam (the front camera: the plane x = lens x + dist of the robot
    frame) of a flat wall `dist` m ahead of its lens, across its heading, filling the whole
    view."""
    import numpy as np
    h, w = cam.res_hw
    tv = (np.arange(h) + 0.5 - h / 2.0) / cam.fx
    z = dist / (math.cos(DOWN) - tv * math.sin(DOWN))
    return np.repeat(z[:, None], w, axis=1).astype(np.float32)


def scene_depth(floor=0.0, wall=None, wall_ys=None):
    """The depth image of a floor `floor` m up and, when given, a wall across the path at
    x = `wall` (robot frame) where wall_ys(y) holds (None: everywhere). Each pixel's ray is built
    from the camera's axes in the robot frame (forward, right = -y, down) and cut with the
    planes: an independent check of camgeom's expanded formulas."""
    import numpy as np
    h, w = wire.CAM_RES_HW
    tu = (np.arange(w) + 0.5 - w / 2.0) / wire.CAM_FX_PX
    tv = (np.arange(h) + 0.5 - h / 2.0) / wire.CAM_FX_PX
    forward = np.array([math.cos(DOWN), 0.0, -math.sin(DOWN)])
    right = np.array([0.0, -1.0, 0.0])
    down = np.array([-math.sin(DOWN), 0.0, -math.cos(DOWN)])
    ray = forward + tu[None, :, None] * right + tv[:, None, None] * down    # per metre of depth
    lens = np.array(wire.CAM_MOUNT_M)
    with np.errstate(divide="ignore"):
        depth = (floor - lens[2]) / ray[..., 2]
    depth[~(depth > 0)] = np.inf                                # rays that never meet the floor
    if wall is not None:
        d = (wall - lens[0]) / ray[..., 0]
        hit = d > 0
        if wall_ys is not None:
            hit &= wall_ys(lens[1] + d * ray[..., 1])
        depth = np.where(hit, np.minimum(depth, d), depth)
    return depth.astype(np.float32)


@support.needs_numpy
class AxisPointTests(unittest.TestCase):
    def test_a_known_distance(self):
        """A narrow box in the middle of the image, a wall 3.0 m ahead: the point is on the wall,
        straight ahead (2-D distance from the robot's centre: 0.35 + 3.0 m)."""
        x, y = camgeom.axis_point(wall_depth(3.0), (630.0, 200.0, 650.0, 600.0), 0.0)
        self.assertAlmostEqual(x, LENS_X + 3.0, places=2)
        self.assertAlmostEqual(y, 0.0, places=6)

    def test_the_bearing_and_the_offset(self):
        """A box right of the centre (the robot's -y): the point is on the wall at the box
        centre's bearing, and the offset moves it that far further along the bearing."""
        tu, dist = 0.5, 4.0
        u = wire.CAM_RES_HW[1] / 2.0 + tu * wire.CAM_FX_PX
        box = (u - 10.0, 340.0, u + 10.0, 380.0)            # centred on the middle row
        x, y = camgeom.axis_point(wall_depth(dist), box, 0.0)
        self.assertAlmostEqual(x, LENS_X + dist, delta=0.03)
        self.assertAlmostEqual(y / (x - LENS_X), -tu / math.cos(DOWN), places=3)
        x2, y2 = camgeom.axis_point(wall_depth(dist), box, 0.112)
        self.assertAlmostEqual(math.hypot(x2 - LENS_X, y2) - math.hypot(x - LENS_X, y), 0.112,
                               places=6)
        self.assertAlmostEqual(math.atan2(y2, x2 - LENS_X), math.atan2(y, x - LENS_X), places=9)

    def test_the_percentile_takes_the_near_surface(self):
        """A person 2.0 m ahead in front of a wall 6.0 m ahead filling a third of the window:
        the 20th percentile is the person's surface."""
        import numpy as np
        depth = wall_depth(6.0)
        near = wall_depth(2.0)
        depth[:, 635:645] = near[:, 635:645]                 # the middle third of the window
        x, _y = camgeom.axis_point(depth, (620.0, 100.0, 660.0, 700.0), 0.0)
        self.assertAlmostEqual(x, LENS_X + 2.0, delta=0.01)
        self.assertTrue(np.isfinite(depth).all())

    def test_no_usable_depth(self):
        import numpy as np
        depth = wall_depth(3.0)
        depth[:] = np.inf
        self.assertIsNone(camgeom.axis_point(depth, (600.0, 200.0, 680.0, 600.0), 0.1))
        depth[:] = 0.0
        self.assertIsNone(camgeom.axis_point(depth, (600.0, 200.0, 680.0, 600.0), 0.1))
        depth[:] = np.nan
        self.assertIsNone(camgeom.axis_point(depth, (600.0, 200.0, 680.0, 600.0), 0.1))
        self.assertIsNone(camgeom.axis_point(wall_depth(3.0), (1300.0, 0.0, 1400.0, 50.0), 0.1))


@support.needs_numpy
class NearPointTests(unittest.TestCase):
    def test_the_floor(self):
        """The floor never counts, nor a plane at the drawn range line's height (0.15 m). A floor
        0.22 m up does, from where the lowest sampled row first sees it: x and z checked against
        a floor plane."""
        self.assertIsNone(camgeom.near_point(scene_depth()))
        self.assertIsNone(camgeom.near_point(scene_depth(floor=0.15)))
        x, y = camgeom.near_point(scene_depth(floor=0.22))
        h, s = wire.CAM_RES_HW[0], wire.CAM_NF_STRIDE
        low = DOWN + math.atan(((h - 1) // s * s + 0.5 - h / 2.0) / wire.CAM_FX_PX)
        first = LENS_X + (wire.CAM_MOUNT_M[2] - 0.22) / math.tan(low)     # about 1.38 m
        self.assertGreater(x, first - 1e-4)
        self.assertLess(x, first + 0.1)
        self.assertLess(abs(y), wire.CAM_NF_HALF_WIDTH_M)

    def test_a_wall_across_the_path(self):
        x, y = camgeom.near_point(scene_depth(wall=1.8))
        self.assertAlmostEqual(x, 1.8, delta=0.02)
        self.assertLess(abs(y), 0.1)
        x, y = camgeom.near_point(scene_depth(wall=1.8, wall_ys=lambda y: y < -0.2))  # right
        self.assertAlmostEqual(x, 1.8, delta=0.02)
        self.assertAlmostEqual(y, -0.2, delta=0.03)

    def test_a_wall_beside_the_path_or_farther(self):
        self.assertIsNone(camgeom.near_point(scene_depth(wall=1.8, wall_ys=lambda y: abs(y) > 0.6)))
        self.assertIsNone(camgeom.near_point(scene_depth(wall=3.0)))

    def test_too_few_points(self):
        """An object on one point fewer than CAM_NF_MIN_POINTS sampled pixels is nothing; one
        more and it counts."""
        s, n = wire.CAM_NF_STRIDE, wire.CAM_NF_MIN_POINTS
        wall = scene_depth(wall=1.8)
        depth = scene_depth()
        row, cols = 90 * s, [160 * s + s * i for i in range(n)]     # sampled, near the middle
        depth[row, cols[:-1]] = wall[row, cols[:-1]]
        self.assertIsNone(camgeom.near_point(depth))
        depth[row, cols[-1]] = wall[row, cols[-1]]
        x, _y = camgeom.near_point(depth)
        self.assertAlmostEqual(x, 1.8, delta=0.02)

    def test_the_length_and_the_corridor(self):
        """The near field ends at `length` (the spin field: 0.6 m); a rack end 0.34 m to the side,
        where the planner passes racks, is outside the 0.30 m corridor."""
        self.assertAlmostEqual(camgeom.near_point(scene_depth(wall=1.0))[0], 1.0, delta=0.02)
        self.assertIsNone(camgeom.near_point(scene_depth(wall=1.0), length=0.6))
        x, _y = camgeom.near_point(scene_depth(wall=0.55), length=0.6)
        self.assertAlmostEqual(x, 0.55, delta=0.02)
        self.assertIsNone(camgeom.near_point(scene_depth(wall=1.8, wall_ys=lambda y: y > 0.34)))


@support.needs_numpy
class SideCameraTests(unittest.TestCase):
    def test_a_wall_at_a_known_point(self):
        """A flat wall 2.0 m from a side or rear camera's lens, across its heading: a box at the
        image's middle gives the point on the wall straight along the heading, and one right of
        the middle a point on the wall turned to the camera's right (the left camera's right is
        the robot's +x, the rear camera's the robot's +y)."""
        dist = 2.0
        side = 0.5 * dist / math.cos(DOWN)      # the wall point at tu = 0.5, the middle row
        want = {"left": ((0.0, 0.25 + dist), (side, 0.25 + dist)),
                "right": ((0.0, -0.25 - dist), (-side, -0.25 - dist)),
                "rear": ((-0.35 - dist, 0.0), (-0.35 - dist, side))}
        for cam in wire.CAM_SIDES:
            h, w = cam.res_hw
            for (wx, wy), u in zip(want[cam.name], (w / 2.0, w / 2.0 + 0.5 * cam.fx)):
                with self.subTest(cam=cam.name, u=u):
                    box = (u - 10.0, h / 2.0 - 20.0, u + 10.0, h / 2.0 + 20.0)
                    x, y = camgeom.axis_point(wall_depth(dist, cam), box, 0.0, cam)
                    self.assertAlmostEqual(x, wx, delta=0.03)
                    self.assertAlmostEqual(y, wy, delta=0.03)


class ToWorldTests(unittest.TestCase):
    def test_to_world(self):
        x, y = camgeom.to_world((1.0, 2.0, math.pi / 2), (1.0, 0.5))
        self.assertAlmostEqual(x, 0.5)
        self.assertAlmostEqual(y, 3.0)
        self.assertEqual(camgeom.to_world((1.0, 2.0, 0.0), (0.0, 0.0)), (1.0, 2.0))


if __name__ == "__main__":
    unittest.main()
