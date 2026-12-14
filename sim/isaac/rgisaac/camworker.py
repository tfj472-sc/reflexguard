"""rgisaac.camworker: the person detector in a daemon thread beside the step loop (CONTRACT.md
section 11).

put() hands the worker a frame: the front camera's RGB and depth images, the image's sim time,
the robot pose (x, y, theta) at that time, the near field's length (camrange: the spin field
while the robot spins in place) and, per wire.CAM_SIDES camera in that order, its (RGB, depth)
pair or None when it is not in this frame (camrange hands one per frame, in turn; arrays the
worker may keep). The mailbox holds one frame and the newest
wins, so put() never waits and a slow detector only skips frames. For each frame the worker
runs the model on every image of the frame (detect()), turns each person box into a point on the
person's body axis in the world (camgeom, with that camera's geometry), takes the near field's
near point of the front depth image only, whatever the boxes give (camgeom.near_point, in the
world; None without one) and publishes Result(t_img, points, near); newest() returns the latest
Result, or None before the first.
stats() gives the worker's diagnostics so far (the take's camera stats note, rg_isaac_run).

A person box without usable depth makes its frame's Result invalid: points None, whatever the
other boxes give (the range is -1.0 while that Result is the newest; camrange); near is kept.
The worker goes on with the next frame.

Fail-safe: an exception, or a frame in which a camera's image is not an RGB uint8 image of its
res_hw with a depth image of the same size, faults the worker. It stops, and fault (the reason,
a str) stays set; the range is then -1.0 (camrange).

Runs: the GPU VM, and the Mac tests with a stand-in model (support.fake_cam_model). Imports:
collections, threading, time, camgeom and wire; numpy only in the worker thread and in detect().
"""
from __future__ import annotations

import collections
import threading
import time

from . import camgeom, wire

# points: world (x, y) per person; None: invalid (a person box without usable depth).
# near: the near field's near point in the world, or None.
Result = collections.namedtuple("Result", "t_img points near", defaults=(None,))


def detect(model, cam, rgb):
    """The person boxes (model.detect) of camera cam's RGB image. The front image goes in as it
    is. A side or rear image goes in at the top-left of a wire.CAM_RES_HW canvas filled with
    wire.CAM_PAD_VALUE, so the detector sees it at half scale (YOLOX-S misses the figure when it
    fills the frame); its boxes keep the image's pixels, and a box that starts outside the image
    (x1 >= its width or y1 >= its height) is dropped. No box is clipped."""
    if cam == wire.CAM_FRONT:
        return model.detect(rgb)
    import numpy as np
    h, w = cam.res_hw
    canvas = np.full(wire.CAM_RES_HW + (3,), wire.CAM_PAD_VALUE, dtype=np.uint8)
    canvas[:h, :w] = rgb
    return [box for box in model.detect(canvas) if box[0] < w and box[1] < h]   # x1, y1


CAMERAS = (wire.CAM_FRONT,) + wire.CAM_SIDES


def spread(ms) -> dict | None:
    """{"n", "p50", "p95", "max"} of a list of milliseconds (to 0.1 ms), or None when empty."""
    if not ms:
        return None
    v = sorted(ms)

    def at(q):
        return round(v[min(len(v) - 1, int(q * len(v)))], 1)
    return {"n": len(v), "p50": at(0.50), "p95": at(0.95), "max": round(v[-1], 1)}


class Worker:
    """The detector thread of one take. model: an object with detect(rgb) -> boxes (a
    detector.YoloxOnnx); offset: the look's axis offset (wire.CAM_AXIS_OFFSET_M)."""

    def __init__(self, model, offset: float):
        self._model, self._offset = model, offset
        self._cond = threading.Condition()
        self._frame = None          # the mailbox: the newest frame not yet taken
        self._result = None
        self._fault = None
        self._closed = False
        # Diagnostics. The counters below "ms" are written by the worker thread alone; stats()
        # copies them under the lock (one taken mid-frame may count that frame in part).
        self._stats = {"frames": 0, "replaced": 0, "ms": [], "lat_ms": [], "near_ms": 0.0,
                       "cam_ms": {c.name: 0.0 for c in CAMERAS},
                       "boxes": {c.name: 0 for c in CAMERAS},
                       "invalid": {c.name: 0 for c in CAMERAS}}
        self._thread = threading.Thread(target=self._run, name="camworker", daemon=True)
        self._thread.start()

    def put(self, rgb, depth, t_img: float, pose, length: float = wire.CAM_NF_LENGTH_M,
            sides=()) -> None:
        """Hand over a frame (the module docstring); it replaces a frame the worker has not taken
        yet. sides: per wire.CAM_SIDES camera, in that order, its (rgb, depth) pair or None (not in
        this frame); shorter (empty) leaves the rest out."""
        with self._cond:
            if self._frame is not None:
                self._stats["replaced"] += 1
            self._frame = (rgb, depth, t_img, pose, length, tuple(sides), time.monotonic())
            self._cond.notify()

    def newest(self):
        """The latest Result, or None before the first."""
        with self._cond:
            return self._result

    @property
    def fault(self):
        """None, or why the worker stopped (it does not restart)."""
        with self._cond:
            return self._fault

    def close(self, timeout: float = 5.0) -> None:
        """Stop the thread after the frame in hand (a daemon thread: never waited for longer)."""
        with self._cond:
            self._closed = True
            self._cond.notify()
        self._thread.join(timeout)

    def _run(self) -> None:
        try:
            while True:
                with self._cond:
                    while self._frame is None and not self._closed:
                        self._cond.wait()
                    if self._closed:
                        return
                    frame, self._frame = self._frame, None
                start = time.monotonic()
                result = self._detect(*frame[:-1])
                done = time.monotonic()
                with self._cond:
                    self._result = result
                    self._stats["frames"] += 1
                    self._stats["ms"].append(1000.0 * (done - start))
                    self._stats["lat_ms"].append(1000.0 * (done - frame[-1]))
        except Exception as e:      # noqa: BLE001 -- any failure faults the worker (fail-safe)
            with self._cond:
                self._fault = "%s: %s" % (type(e).__name__, e)

    def _detect(self, rgb, depth, t_img, pose, length, sides) -> Result:
        import numpy as np
        images = []
        for cam, pair in zip(CAMERAS, ((rgb, depth),) + sides):
            if pair is None:            # a side or rear camera not in this frame
                continue
            img, dep = pair
            h, w = cam.res_hw
            if not (isinstance(img, np.ndarray) and img.shape == (h, w, 3)
                    and img.dtype == np.uint8):
                raise ValueError("%s camera: not a %dx%d RGB uint8 image: %s %s"
                                 % (cam.name, w, h, getattr(img, "shape", None),
                                    getattr(img, "dtype", None)))
            dep = np.asarray(dep, dtype=np.float32).reshape(h, w)    # ValueError: another size
            images.append((cam, img, dep))
        st = self._stats
        start = time.monotonic()
        near = camgeom.near_point(images[0][2], length)
        if near is not None:
            near = camgeom.to_world(pose, near)
        st["near_ms"] += 1000.0 * (time.monotonic() - start)
        points = []
        for cam, img, dep in images:
            start = time.monotonic()
            boxes = detect(self._model, cam, img)
            st["boxes"][cam.name] += len(boxes)
            for box in boxes:
                point = camgeom.axis_point(dep, box, self._offset, cam)
                if point is None:   # not dropped: the frame is invalid, the worker goes on
                    st["invalid"][cam.name] += 1
                    st["cam_ms"][cam.name] += 1000.0 * (time.monotonic() - start)
                    return Result(t_img, None, near)
                points.append(camgeom.to_world(pose, point))
            st["cam_ms"][cam.name] += 1000.0 * (time.monotonic() - start)
        return Result(t_img, tuple(points), near)

    def stats(self) -> dict:
        """The worker's diagnostics so far: frames detected; frames replaced in the mailbox
        before the worker took them; wall ms per frame (ms) and from put() to the frame's result
        (lat_ms); the near point's and each camera's mean ms per frame (detect() and depth); per
        camera the boxes found and the frames it made invalid (a box without usable depth)."""
        with self._cond:
            s = self._stats
            n = max(1, s["frames"])
            return {"frames": s["frames"], "replaced": s["replaced"], "ms": spread(s["ms"]),
                    "lat_ms": spread(s["lat_ms"]), "near_ms": round(s["near_ms"] / n, 1),
                    "cam_ms": {k: round(v / n, 1) for k, v in s["cam_ms"].items()},
                    "boxes": dict(s["boxes"]), "invalid": dict(s["invalid"])}
