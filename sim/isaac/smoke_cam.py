#!/usr/bin/env python3
"""smoke_cam.py -- the robot-camera range's check in one Kit launch (CONTRACT.md section 11).

Builds the warehouse scene with the figure look and the four robot cameras (wire.CAM_FRONT and
wire.CAM_SIDES) on our primitive robot (kinematic) and loads the pinned detector (--cam-model;
onnxruntime from --cam-ort-dir when given), then renders until every robot camera gives both its
RGB and its depth image (at most wire.WARMUP_FRAMES + wire.WARMUP_EXTRA_MAX renders, as the
recorder's warm-up; else exit 9). Each case poses the robot, places person 0 at a point of the
robot's frame, facing the robot, and the other people at AWAY, where no camera sees them;
renders, grabs the four cameras' RGB and depth images, detects (camworker.detect: the side and
rear images at half scale), and prints the true range (person 0's body axis from the robot's
centre), the camera range (the nearer of the nearest person the four cameras find, as camgeom
gives it, and the front camera's near field, camgeom.near_point), each of those two, the people
detected, the cameras that saw one and the detection's time (the four images together). The
cases: the robot at wire.ROBOT_START, facing +x along a clear aisle, with person 0 each distance
of DISTANCES_M ahead (1.5 and 1.0 m are inside the near field, where the figure fills the
frame); then the robot moved and turned by MOVED, facing +y up the aisle between the racks, with
MOVED_DISTANCE_M: the cameras must follow the robot; then the robot at AROUND_AT (an open spot) with
person 0 at each point of AROUND (left, right and behind: the side and rear cameras); last, a
clear case: the robot at wire.ROBOT_START with person 0 at AWAY too. Exit 0 when in every person
case the camera range is within TOLERANCE_M of the true range and in the clear case there is none
(no person, no near point), 1 otherwise, 9 for a setup failure. Also prints onnxruntime's
version, file and providers and each camera's image shapes. Writes nothing, except with --out
DIR: per case each camera's picture, its detected boxes drawn (caseN_<name>_<camera>.png), and
the front camera's depth image (np.save: caseN_<name>_depth.npy); <name> is the case's, e.g.
5.0m, left_2.0m or clear.

Runs: inside the Isaac Sim container, not a vm/take.sh tier:
    ./python.sh /work/<src>/sim/isaac/smoke_cam.py --cam-model /in/yolox/yolox_s.onnx
"""
import math
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))

DISTANCES_M = (5.0, 3.0, 1.5, 1.0)   # robot centre to person 0's body axis, robot at ROBOT_START
MOVED = (5.0, 0.0, 90.0)         # then the robot moved (dx, dy m) and turned (deg) from there
MOVED_DISTANCE_M = 3.0
AROUND = (("left", (0.0, 2.0)), ("right", (0.0, -2.0)), ("behind", (-2.0, 0.0)),
          ("left", (0.0, 1.5)))  # then person 0 here (robot frame), the robot at AROUND_AT
AROUND_AT = (6.0, 2.5, 0.0)      # an open spot: 2 m clear to the left, right and behind (amr_sim SHELVES)
# World points no camera sees: outside the warehouse and beyond every camera's far clip
# (wire.CAM_CLIP_M, 500 m) from every robot pose of the cases (all inside the 12 x 10 m area).
# The other people stand here in every case, person 0 in the clear case.
AWAY = ((-1000.0, -1000.0), (-1000.0, -1001.5), (-1000.0, -1003.0))
TOLERANCE_M = 0.3
RENDERS = 8                      # renders per scene update: the image lag, the renderer settles


def _setup_path():
    """Put sim/isaac, sim and bridge (in this order) in front of sys.path."""
    for p in reversed((HERE, os.path.join(ROOT, "sim"), os.path.join(ROOT, "bridge"))):
        if p not in sys.path:
            sys.path.insert(0, p)


def scene_state(robot, people):
    """A scene state (wire.SCENE_KEYS) with the robot at pose `robot` and `people` [(x, y)]."""
    x, y, th = robot
    return {"t": 0.0, "x": x, "y": y, "th": th, "v_robot": 0.0, "people": [list(p) for p in people],
            "goal": [x, y], "gate": -1, "out": -1, "latch": -1, "fresh": -1, "dec": "-",
            "reason": "-", "range": 10.0, "nearest": 10.0, "attack": 0, "collision": 0,
            "keepout": 0, "scenario": "none"}


def draw_boxes(rgb, boxes):
    """A copy of an (H, W, 3) uint8 image with each box's outline drawn 2 px wide in green."""
    import numpy as np
    img = np.array(rgb, dtype=np.uint8, copy=True)
    h, w = img.shape[:2]
    for b in boxes:
        x1, y1 = max(0, int(b.x1)), max(0, int(b.y1))
        x2, y2 = min(w - 1, int(b.x2)), min(h - 1, int(b.y2))
        if x2 - x1 < 2 or y2 - y1 < 2:
            continue
        img[y1:y1 + 2, x1:x2 + 1] = img[y2 - 1:y2 + 1, x1:x2 + 1] = (0, 255, 0)
        img[y1:y2 + 1, x1:x1 + 2] = img[y1:y2 + 1, x2 - 1:x2 + 1] = (0, 255, 0)
    return img


def body(ctx, a):
    import isaacsim.core.experimental.utils.app as app_utils
    import numpy as np
    from isaacsim.core.rendering_manager import RenderingManager
    from rgisaac import camgeom, camworker, detector, recorder, scene_isaac, wire
    try:
        model = detector.YoloxOnnx(a.cam_model, ort_dir=a.cam_ort_dir)
        warm_ms = sorted(model.warm())
    except Exception as e:
        raise wire.ExitError(wire.EXIT_SETUP, "the detector could not be loaded: %s: %s"
                             % (type(e).__name__, e)) from e
    print("smoke_cam: onnxruntime %s from %s, providers %s, warm-up median %.0f ms"
          % (model.ort_version, model.ort_file, ",".join(model.providers),
             warm_ms[len(warm_ms) // 2]), flush=True)
    if a.out:
        os.makedirs(a.out, exist_ok=True)
    args = types.SimpleNamespace(env="warehouse", robot="primitive", camera=wire.LIVE_CAMERA,
                                 res=(1280, 720), plant_model="legacy", physx_robot=None,
                                 people_look="figure", range_source="camera")
    h = scene_isaac.build(args)
    app_utils.play(commit=True)
    ctx.cleanup.append(lambda: app_utils.stop(commit=True))
    cams = (wire.CAM_FRONT,) + wire.CAM_SIDES
    sensors = [recorder.make_sensor(cam.prim, cam.res_hw, annotator=(
        wire.CAM_RGB_ANNOTATOR, wire.CAM_DEPTH_ANNOTATOR)) for cam in cams]

    def read():
        """(rgb, depth) of each robot camera, in cams order."""
        return [(recorder.read_frame(sensor, wire.CAM_RGB_ANNOTATOR)[0],
                 recorder.read_frame(sensor, wire.CAM_DEPTH_ANNOTATOR)[0]) for sensor in sensors]

    def ready(images):
        return all(rgb is not None and depth is not None for rgb, depth in images)

    warm = wire.WARMUP_FRAMES + wire.WARMUP_EXTRA_MAX
    for _ in range(warm):               # get_data gives None until the annotators have data
        RenderingManager.render()
        images = read()
        if ready(images):
            break
    else:
        raise wire.ExitError(wire.EXIT_SETUP, "no RGB and depth image from every robot camera "
                             "after %d renders" % warm)
    for cam, (rgb, depth) in zip(cams, images):
        print("smoke_cam: %s camera rgb %s %s, depth %s %s"
              % (cam.name, np.shape(rgb), np.asarray(rgb).dtype, np.shape(depth),
                 np.asarray(depth).dtype), flush=True)
    x0, y0, th0 = wire.ROBOT_START
    dx, dy, turn = MOVED
    moved = (x0 + dx, y0 + dy, th0 + math.radians(turn))
    cases = [("%.1fm" % d, wire.ROBOT_START, (d, 0.0)) for d in DISTANCES_M]
    cases.append(("%.1fm" % MOVED_DISTANCE_M, moved, (MOVED_DISTANCE_M, 0.0)))
    cases += [("%s_%.1fm" % (side, math.hypot(*p)), AROUND_AT, p) for side, p in AROUND]
    cases.append(("clear", wire.ROBOT_START, None))     # nobody where a camera sees

    def metres(m):
        return "none" if m is None else "%.2f m" % m

    failed = 0
    for n, (name, robot, p0) in enumerate(cases):
        where = "%s, robot (%.1f, %.1f, %.0f deg)" % (name, robot[0], robot[1],
                                                      math.degrees(robot[2]))
        dist = None if p0 is None else math.hypot(*p0)
        for lead in (0.5, 0.0):         # a step towards the robot: the figure faces it
            if p0 is None:
                first = AWAY[0]
            else:
                k = 1.0 + lead / dist
                first = camgeom.to_world(robot, (p0[0] * k, p0[1] * k))
            scene_isaac.update(h, scene_state(robot, [first] + list(AWAY[1:])))
            for _ in range(RENDERS):
                RenderingManager.render()
        images = read()
        if not ready(images):
            print("smoke_cam: %s: no image from every robot camera: FAIL" % where, flush=True)
            failed += 1
            continue
        ranges, seen, near, detect_ms = [], [], None, 0.0
        for cam, (rgb, depth) in zip(cams, images):
            rgb = np.ascontiguousarray(np.asarray(rgb)[..., :3])   # RGBA would show in the shapes
            depth = np.asarray(depth, dtype=np.float32).reshape(cam.res_hw)
            boxes = camworker.detect(model, cam, rgb)
            detect_ms += model.last_infer_ms
            points = [camgeom.axis_point(depth, box, wire.CAM_AXIS_OFFSET_M["figure"], cam)
                      for box in boxes]
            for point in points:
                if point is not None:
                    wx, wy = camgeom.to_world(robot, point)
                    ranges.append(math.hypot(wx - robot[0], wy - robot[1]))
            if boxes:
                seen.append(cam.name)
            if cam == wire.CAM_FRONT:
                near = camgeom.near_point(depth)
            if a.out:
                stem = os.path.join(a.out, "case%d_%s" % (n, name))
                recorder.write_png("%s_%s.png" % (stem, cam.name), draw_boxes(rgb, boxes))
                if cam == wire.CAM_FRONT:
                    np.save(stem + "_depth.npy", depth)
        person = min(ranges) if ranges else None
        near = None if near is None else math.hypot(*near)     # from the robot's centre
        found = [m for m in (person, near) if m is not None]
        cam_m = min(found) if found else None
        if dist is None:
            ok = cam_m is None
        else:
            ok = cam_m is not None and abs(cam_m - dist) <= TOLERANCE_M
        failed += not ok
        print("smoke_cam: %s, true range %s, camera range %s (nearest person %s, near point %s), "
              "%d people detected, seen by %s, detect %.0f ms: %s"
              % (where, metres(dist), metres(cam_m), metres(person), metres(near), len(ranges),
                 ",".join(seen) or "no camera", detect_ms, "ok" if ok else "FAIL"), flush=True)
    print("smoke_cam: %s" % ("PASS" if not failed else "FAIL (%d of %d cases)"
                             % (failed, len(cases))), flush=True)
    return wire.EXIT_OK if not failed else wire.EXIT_ERROR


def main(argv=None):
    """cli.parse_smoke_cam before Kit, the body's modules loaded, then paths.run_main."""
    _setup_path()
    from rgisaac import cli, paths, wire
    a = cli.parse_smoke_cam(argv)
    try:
        from rgisaac import camgeom, camworker, detector, recorder, scene_isaac  # noqa: F401
    except ImportError as e:
        print("smoke_cam: cannot import its modules: %s" % e, file=sys.stderr)
        return wire.EXIT_SETUP
    return paths.run_main(lambda ctx: body(ctx, a), here=HERE, root=ROOT,
                          kit_config=wire.kit_config(wire.LIVE_RENDERER, (1280, 720),
                                                     wire.CPU_THREADS_DEFAULT))


if __name__ == "__main__":
    sys.exit(main())
