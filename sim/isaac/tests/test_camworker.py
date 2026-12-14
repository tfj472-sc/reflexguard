"""Tests of rgisaac.camworker with a stand-in model (support.fake_cam_model): the newest frame
wins while the detector is busy, a person box becomes a world point on the body axis, the depth
image's near point becomes a world point without any box, a box without depth makes only its
frame's result invalid, and an exception or an invalid frame faults the worker for good; a side
camera's box, detected on the canvas, goes through that camera's geometry, a canvas box that
starts beyond the image is dropped, and the near point comes from the front image only.

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_camworker.py -v
"""
import math
import time
import unittest

import support

from rgisaac import camworker, detector, wire  # noqa: E402
from test_camgeom import wall_depth  # noqa: E402

CENTRE_BOX = detector.Box(630.0, 200.0, 650.0, 600.0, 0.9, 0)


def wait_for(check, timeout=10.0):
    end = time.monotonic() + timeout
    while not check():
        if time.monotonic() > end:
            raise AssertionError("timed out")
        time.sleep(0.005)


def rgb():
    import numpy as np
    return np.zeros(wire.CAM_RES_HW + (3,), dtype=np.uint8)


def image(cam, marker):
    """A black RGB image of camera cam with `marker` in its top-left pixel's red value."""
    import numpy as np
    img = np.zeros(cam.res_hw + (3,), dtype=np.uint8)
    img[0, 0, 0] = marker
    return img


class ByMarker:
    """A stand-in model: detect() records the image and returns boxes[its top-left red value]
    (a side image keeps its marker at the top-left of the canvas)."""

    def __init__(self, boxes):
        self.boxes, self.seen = boxes, []

    def detect(self, img):
        self.seen.append(img)
        return list(self.boxes.get(int(img[0, 0, 0]), ()))


@support.needs_numpy
class WorkerTests(unittest.TestCase):
    def start(self, model):
        worker = camworker.Worker(model, 0.112)
        self.addCleanup(worker.close)
        return worker

    def test_the_newest_frame_wins(self):
        model = support.fake_cam_model([CENTRE_BOX])
        model.go.clear()                                     # hold the worker in detect()
        worker = self.start(model)
        depth = wall_depth(3.0)
        frames = [rgb() for _ in range(3)]
        worker.put(frames[0], depth, 1.0, (1.0, 2.0, 0.0))
        wait_for(lambda: len(model.seen) == 1)               # busy with frame 0
        worker.put(frames[1], depth, 2.0, (1.0, 2.0, 0.0))
        worker.put(frames[2], depth, 3.0, (1.0, 2.0, 0.0))   # replaces frame 1
        self.assertIsNone(worker.newest())
        model.go.set()
        wait_for(lambda: worker.newest() is not None and worker.newest().t_img == 3.0)
        self.assertEqual([id(f) for f in model.seen], [id(frames[0]), id(frames[2])])
        (x, y), = worker.newest().points
        self.assertAlmostEqual(x, 1.0 + wire.CAM_MOUNT_M[0] + 3.0 + 0.112, places=2)
        self.assertAlmostEqual(y, 2.0, places=6)
        self.assertIsNone(worker.fault)

    def test_nobody_seen(self):
        worker = self.start(support.fake_cam_model([]))
        worker.put(rgb(), wall_depth(3.0), 0.5, (0.0, 0.0, math.pi))
        wait_for(lambda: worker.newest() is not None)
        self.assertEqual(worker.newest(), camworker.Result(0.5, ()))

    def test_the_near_point(self):
        """No boxes and a wall across the path 1.8 m ahead of the robot's centre: the result's
        near point is on the wall, in the world (the robot at (1, 2) facing +y)."""
        worker = self.start(support.fake_cam_model([]))
        worker.put(rgb(), wall_depth(1.8 - wire.CAM_MOUNT_M[0]), 1.0, (1.0, 2.0, math.pi / 2))
        wait_for(lambda: worker.newest() is not None)
        result = worker.newest()
        self.assertEqual(result.points, ())
        self.assertAlmostEqual(result.near[0], 1.0, delta=0.1)
        self.assertAlmostEqual(result.near[1], 2.0 + 1.8, delta=0.02)

    def test_a_box_without_depth_makes_only_its_frame_invalid(self):
        """Not a fault, and the box is not dropped: the frame's result is invalid (points None)
        although the other box has depth; the next frame gives people again."""
        import numpy as np
        left = detector.Box(300.0, 200.0, 340.0, 600.0, 0.9, 0)
        right = detector.Box(900.0, 200.0, 940.0, 600.0, 0.9, 0)
        worker = self.start(support.fake_cam_model([left, right]))
        depth = wall_depth(3.0)
        depth[:, 640:] = np.inf                              # no depth under the right box
        worker.put(rgb(), depth, 1.0, (0.0, 0.0, 0.0))
        wait_for(lambda: worker.newest() is not None)
        self.assertEqual(worker.newest(), camworker.Result(1.0, None))
        worker.put(rgb(), wall_depth(3.0), 2.0, (0.0, 0.0, 0.0))
        wait_for(lambda: worker.newest().t_img == 2.0)
        self.assertEqual(len(worker.newest().points), 2)
        self.assertIsNone(worker.fault)

    def test_faults(self):
        import numpy as np
        cases = (
            ("an exception", support.fake_cam_model(error=RuntimeError("boom")), rgb(),
             wall_depth(3.0), "RuntimeError: boom"),
            ("an RGBA image", support.fake_cam_model(), np.zeros((720, 1280, 4), np.uint8),
             wall_depth(3.0), "not a 1280x720 RGB uint8 image"),
            ("a depth image of another size", support.fake_cam_model(), rgb(),
             np.zeros((360, 640), np.float32), "ValueError"),
        )
        for name, model, image, depth, reason in cases:
            with self.subTest(name):
                worker = self.start(model)
                worker.put(image, depth, 1.0, (0.0, 0.0, 0.0))
                wait_for(lambda: worker.fault is not None)
                self.assertIn(reason, worker.fault)
                self.assertIsNone(worker.newest())
                worker.put(rgb(), wall_depth(3.0), 2.0, (0.0, 0.0, 0.0))   # stays faulted
                time.sleep(0.05)
                self.assertIsNone(worker.newest())
                self.assertIn(reason, worker.fault)

    def test_side_camera_boxes_become_world_points(self):
        """A box in the middle of the left camera's image, a wall 2.0 m from its lens: the body
        axis 2.0 m + the offset left of that lens, i.e. (-1.362, 2.0) in the world with the robot
        at (1, 2) facing +y. The left image reached the detector at the top-left of a 1280x720
        canvas of the pad value."""
        h, w = wire.CAM_SIDES[0].res_hw                         # the left camera
        box = detector.Box(w / 2 - 10, h / 2 - 60, w / 2 + 10, h / 2 + 60, 0.9, 0)
        model = ByMarker({1: [box]})
        worker = self.start(model)
        sides = [(image(cam, n + 1), wall_depth(2.0, cam)) for n, cam in enumerate(wire.CAM_SIDES)]
        worker.put(rgb(), wall_depth(3.0), 1.0, (1.0, 2.0, math.pi / 2), sides=sides)
        wait_for(lambda: worker.newest() is not None)
        (x, y), = worker.newest().points
        self.assertAlmostEqual(x, 1.0 - (0.25 + 2.0 + 0.112), delta=0.01)
        self.assertAlmostEqual(y, 2.0, delta=0.01)
        self.assertEqual([img.shape for img in model.seen], [(720, 1280, 3)] * 4)
        canvas = model.seen[1]
        self.assertTrue((canvas[:h, :w] == sides[0][0]).all())
        self.assertTrue((canvas[h:] == wire.CAM_PAD_VALUE).all())
        self.assertTrue((canvas[:, w:] == wire.CAM_PAD_VALUE).all())

    def test_the_near_point_comes_from_the_front_camera_only(self):
        """Walls 1.0 m from the side and rear lenses, nothing in the front image: no near
        point."""
        import numpy as np
        worker = self.start(support.fake_cam_model([]))
        sides = [(image(cam, 0), wall_depth(1.0, cam)) for cam in wire.CAM_SIDES]
        worker.put(rgb(), np.full(wire.CAM_RES_HW, np.inf, np.float32), 1.0, (0.0, 0.0, 0.0),
                   sides=sides)
        wait_for(lambda: worker.newest() is not None)
        self.assertEqual(worker.newest(), camworker.Result(1.0, (), None))


@support.needs_numpy
class DetectTests(unittest.TestCase):
    def test_canvas_boxes_beyond_the_image_are_dropped(self):
        """On a side camera's canvas a box that starts right of or below its 640x360 image is
        dropped; one that starts inside it is kept as it is (not clipped)."""
        right = wire.CAM_SIDES[1]
        boxes = [detector.Box(640.0, 100.0, 700.0, 300.0, 0.9, 0),
                 detector.Box(100.0, 360.0, 140.0, 600.0, 0.8, 0),
                 detector.Box(600.0, 300.0, 660.0, 380.0, 0.7, 0)]
        self.assertEqual(camworker.detect(ByMarker({2: boxes}), right, image(right, 2)),
                         boxes[2:])


if __name__ == "__main__":
    unittest.main()
