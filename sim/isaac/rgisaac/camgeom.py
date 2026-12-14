"""rgisaac.camgeom: a person box and a robot camera's depth image -> a point on the person's
body axis, in the robot frame and in the world; the front camera's depth image -> the near
field's near point (CONTRACT.md section 11).

A robot camera (a wire.RobotCamera: wire.CAM_FRONT or one of wire.CAM_SIDES): the lens at
cam.mount in the robot frame (x ahead, y left, z up), its optical axis headed cam.yaw_deg from
the robot's x (left positive) and pitched cam.pitch_deg (negative: down), a pinhole with
fx = fy = cam.fx and its centre at the centre of its image (cam.res_hw); image u to the right,
v down. Each point is worked out in the camera's own frame (from the lens: ahead along the
heading, left of it, up) and then turned by the camera's yaw into the robot frame. The depth
image holds each pixel's distance along the optical axis (wire.CAM_DEPTH_ANNOTATOR).

A box's distance is the wire.CAM_DEPTH_PCT percentile of the floor-plane distances from the lens
of the pixels with a finite, positive depth in the middle of the box (wire.CAM_DEPTH_BOX_W of its
width, wire.CAM_DEPTH_BOX_H of its height). The body axis lies that far plus the look's axis
offset (wire.CAM_AXIS_OFFSET_M) from the lens, along the floor-plane bearing of the box centre.
The robot's centre is the robot frame's origin, so the point's distance from it means what the
simulated range means: centre to centre in the floor plane.

The near field (near_point): whatever the front depth image shows in the robot's path counts,
person or not (wire.CAM_NF_*).

Runs: everywhere. Imports: math and wire; numpy only inside axis_point and near_point.
"""
from __future__ import annotations

import math

from . import wire


def _optics(cam):
    """(cos, sin) of cam's pitch below the horizontal, and its image centre (cx, cy)."""
    down = math.radians(-cam.pitch_deg)
    return math.cos(down), math.sin(down), cam.res_hw[1] / 2.0, cam.res_hw[0] / 2.0


def _to_robot(cam, ahead, left):
    """The robot-frame (x, y) of a floor-plane offset from cam's lens, `ahead` along its heading
    and `left` of it (floats or numpy arrays)."""
    yaw = math.radians(cam.yaw_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    return cam.mount[0] + c * ahead - s * left, cam.mount[1] + s * ahead + c * left


def axis_point(depth, box, offset, cam=wire.CAM_FRONT):
    """(x, y) in the robot frame (m) of the body axis of the person in `box` ((x1, y1, x2, y2)
    in pixels of cam's image, e.g. a detector.Box), from `depth` (cam's depth image, cam.res_hw,
    of distances along its optical axis) and the look's axis offset (m). None when no pixel of
    the box's middle has a finite, positive depth."""
    import numpy as np
    cos, sin, cx, cy = _optics(cam)
    h, w = depth.shape
    x1, y1, x2, y2 = (float(v) for v in box[:4])
    c0 = max(0, math.floor(x1 + wire.CAM_DEPTH_BOX_W[0] * (x2 - x1)))
    c1 = min(w, math.ceil(x1 + wire.CAM_DEPTH_BOX_W[1] * (x2 - x1)))
    r0 = max(0, math.floor(y1 + wire.CAM_DEPTH_BOX_H[0] * (y2 - y1)))
    r1 = min(h, math.ceil(y1 + wire.CAM_DEPTH_BOX_H[1] * (y2 - y1)))
    if c1 <= c0 or r1 <= r0:
        return None
    z = np.asarray(depth[r0:r1, c0:c1], dtype=np.float64)
    ok = np.isfinite(z) & (z > 0)
    if not ok.any():
        return None
    tu = (np.arange(c0, c1) + 0.5 - cx) / cam.fx      # per column: right per metre
    tv = (np.arange(r0, r1) + 0.5 - cy) / cam.fx      # per row: down per metre
    ahead = z * (cos - tv[:, None] * sin)              # floor-plane, ahead of the lens
    side = z * tu[None, :]
    dist = float(np.percentile(np.hypot(ahead, side)[ok], wire.CAM_DEPTH_PCT))
    bx = cos - ((y1 + y2) / 2.0 - cy) / cam.fx * sin  # the box centre's bearing
    by = -((x1 + x2) / 2.0 - cx) / cam.fx
    scale = (dist + offset) / math.hypot(bx, by)
    return _to_robot(cam, scale * bx, scale * by)


def near_point(depth, length=wire.CAM_NF_LENGTH_M, cam=wire.CAM_FRONT):
    """(x, y) in the robot frame (m) of the near field's near point, from `depth` (cam's, as
    axis_point's), or None. Every wire.CAM_NF_STRIDE-th row and column with a finite, positive
    depth d gives a point (pixel centres; tu, tv as in axis_point), in the camera's frame
        ahead = d * (cos - tv * sin), left = -d * tu, z = lens z - d * (sin + tv * cos)
    (cos, sin: of the pitch below the horizontal), turned by its yaw into the robot frame (x, y).
    Inside: wire.FOOTPRINT_HALF_LENGTH_M < x <= length (wire.CAM_NF_LENGTH_M, or
    wire.CAM_NF_SPIN_LENGTH_M while the robot spins in place), |y| <= wire.CAM_NF_HALF_WIDTH_M
    and z within wire.CAM_NF_Z_M. With at least wire.CAM_NF_MIN_POINTS inside, the near point is
    the inside point whose distance from the robot's centre (hypot(x, y)) is the k-th smallest,
    k = ceil(wire.CAM_NF_PCT / 100 * n), n inside points; else None.

    The front camera does not see below its lowest ray, so near the robot only tall things
    count: at 1.0 m from the robot's centre only what is above about 0.58 m, and the floor is
    first seen at about 1.6 m."""
    import numpy as np
    cos, sin, cx, cy = _optics(cam)
    s = wire.CAM_NF_STRIDE
    d = np.asarray(depth)[::s, ::s].astype(np.float64)
    rows, cols = np.nonzero(np.isfinite(d) & (d > 0))
    d = d[rows, cols]
    tu = (cols * s + 0.5 - cx) / cam.fx
    tv = (rows * s + 0.5 - cy) / cam.fx
    x, y = _to_robot(cam, d * (cos - tv * sin), -d * tu)
    z = cam.mount[2] - d * (sin + tv * cos)
    inside = ((x > wire.FOOTPRINT_HALF_LENGTH_M) & (x <= length)
              & (np.abs(y) <= wire.CAM_NF_HALF_WIDTH_M)
              & (z >= wire.CAM_NF_Z_M[0]) & (z <= wire.CAM_NF_Z_M[1]))
    n = int(np.count_nonzero(inside))
    if n < wire.CAM_NF_MIN_POINTS:
        return None
    x, y = x[inside], y[inside]
    k = math.ceil(wire.CAM_NF_PCT * n / 100)                  # 1-based
    i = np.argpartition(np.hypot(x, y), k - 1)[k - 1]
    return (float(x[i]), float(y[i]))


def to_world(pose, point):
    """(x, y) in the world of a robot-frame point, the robot at pose (x, y, theta)."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return (x + c * point[0] - s * point[1], y + s * point[0] + c * point[1])
