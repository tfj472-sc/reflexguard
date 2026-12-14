"""rgisaac.camrange: the camera range of one take (CONTRACT.md section 11).

Ranger holds the range rules; CamRange ties them to the renders and the detector worker.

The rules, at each step (sim time t, the robot's centre at (x, y)); distances are from the
robot's centre in the floor plane (to a person's body axis, as the simulated range):
  - CAM_INVALID_M (-1.0) when the worker has faulted, before its first result, or when the newest
    result is invalid (a person box without usable depth) or its image is older than
    CAM_MAX_AGE_S; an invalid result leaves the held person held;
  - else the nearest of: every person of the newest result, the held person while within
    CAM_MEMORY_S of their image, and the newest result's near point (never held); each distance
    closes at CAM_VPERSON_MPS from its image's time, but a closing distance never goes below
    CAM_NF_FLOOR_M (a distance already below it stays);
  - CAM_NOBODY_M (10.0) when there is nobody and no near point, and never more.
The held person is the newest result's nearest person, unless that one is farther than the held
person could have walked away since their image (at CAM_VPERSON_MPS): then the held person was
missed and stays held. People are world points, so the robot's own motion since an image counts
exactly.

The field switch (nf_length), as real AMRs switch protective fields: a grab whose robot spins
in place since the previous grab (|yaw rate| > CAM_NF_SPIN_RAD_S, the angle wrapped, and its
centre's speed < CAM_NF_SPIN_MPS) hands its frame to the worker with the near field's length
CAM_NF_SPIN_LENGTH_M; every other grab, the first included, with CAM_NF_LENGTH_M.

CamRange reads the front camera at every grab and the side and rear cameras in turn, one per
grab (left, right, rear): a frame carries the front images and that camera's, so the worker's
load per frame is two detections, not four, and each side or rear camera's people are
refreshed every third frame (the held person carries the nearest between its turns). A side
or rear camera without an image at its turn leaves that frame front-only; nothing goes while
the front camera has no image.

CamRange.stats() gives the take's camera diagnostics so far (rg_isaac_run notes them after the
take).

Runs: everywhere (CamRange's worker needs numpy). Imports: collections, math, sys, time,
camworker, wire; numpy only inside CamRange.grab.
"""
from __future__ import annotations

import collections
import math
import sys
import time

from . import camworker, wire


def closing(dist: float, dt: float) -> float:
    """A distance seen dt s ago, closed at CAM_VPERSON_MPS: never larger, and never pushed
    below CAM_NF_FLOOR_M."""
    return min(dist, max(wire.CAM_NF_FLOOR_M, dist - wire.CAM_VPERSON_MPS * dt))


def nf_length(prev, now) -> float:
    """The near field's length for a grab at now = (t, x, y, th) after the grab at prev (the
    same, or None for the first grab): CAM_NF_SPIN_LENGTH_M when the robot spun in place between
    them (|yaw rate| > CAM_NF_SPIN_RAD_S, the angle wrapped, and |speed| < CAM_NF_SPIN_MPS),
    else CAM_NF_LENGTH_M."""
    if prev is not None and now[0] > prev[0]:
        dt = now[0] - prev[0]
        turn = (now[3] - prev[3] + math.pi) % (2.0 * math.pi) - math.pi
        speed = math.hypot(now[1] - prev[1], now[2] - prev[2]) / dt
        if abs(turn) / dt > wire.CAM_NF_SPIN_RAD_S and speed < wire.CAM_NF_SPIN_MPS:
            return wire.CAM_NF_SPIN_LENGTH_M
    return wire.CAM_NF_LENGTH_M


class Ranger:
    """The range rules of one take (module docstring)."""

    def __init__(self):
        self._held = None           # (x, y, t_img) of the held person
        self._used = None           # the newest result already taken into the held person

    def step(self, t: float, x: float, y: float, result, fault) -> tuple[float, int, float]:
        """(range, people, near) at sim time t, the robot at (x, y): result is the worker's
        newest camworker.Result or None, fault its fault or None. people: the newest result's
        count; near: the distance of its near point, closing as a person's, CAM_NOBODY_M
        without one; -1 and CAM_INVALID_M with CAM_INVALID_M."""
        if (fault is not None or result is None or result.points is None
                or t - result.t_img > wire.CAM_MAX_AGE_S):
            return wire.CAM_INVALID_M, -1, wire.CAM_INVALID_M

        def dist(p):
            return math.hypot(p[0] - x, p[1] - y)

        held = self._held
        if held is not None and t - held[2] > wire.CAM_MEMORY_S:
            held = None
        if result is not self._used:
            self._used = result
            if result.points:
                q = min(result.points, key=dist)
                if held is None or dist(q) <= (dist(held)
                                               + wire.CAM_VPERSON_MPS * (result.t_img - held[2])):
                    held = (q[0], q[1], result.t_img)
        self._held = held
        found = [closing(dist(p), t - result.t_img) for p in result.points]
        if held is not None:
            found.append(closing(dist(held), t - held[2]))
        near = wire.CAM_NOBODY_M
        if result.near is not None:
            near = closing(dist(result.near), t - result.t_img)
        return min(found + [near, wire.CAM_NOBODY_M]), len(result.points), near


class CamRange:
    """The camera range of one take: the renders' pose ring, the worker and the Ranger.
    model: the detector (detect(rgb) -> boxes); look: the --people-look; read: () -> (rgb, depth)
    of the front camera after a render (either None while it has no image); read_side: (i) ->
    (rgb, depth) of wire.CAM_SIDES[i] after a render (None: the front camera only)."""

    def __init__(self, model, look: str, read, read_side=None):
        self._read, self._read_side = read, read_side
        self._turn = 0              # the wire.CAM_SIDES camera read at the next full-ring grab
        self._ring = collections.deque(maxlen=wire.CAM_LAG_RENDERS + 1)
        self._last = None           # the previous grab's (t, x, y, th)
        self._worker = camworker.Worker(model, wire.CAM_AXIS_OFFSET_M[look])
        self._ranger = Ranger()
        self._noted = False
        self._stats = {"grabs": 0, "put": 0, "grab_ms": [], "age_ms": [],
                       "no_image": {c.name: 0 for c in camworker.CAMERAS},
                       "steps": dict.fromkeys(("valid", "fault", "no_result", "points_none",
                                               "too_old"), 0)}

    def grab(self, t: float, x: float, y: float, th: float) -> None:
        """After a render at sim time t, the robot at pose (x, y, th): hand the front camera's
        images and, in turn, one side or rear camera's (the module docstring) to the worker with
        the time and pose of the render they show, CAM_LAG_RENDERS earlier, and the near field's
        length (nf_length of this grab and the previous one)."""
        import numpy as np
        prev, self._last = self._last, (t, x, y, th)
        length = nf_length(prev, self._last)
        self._ring.append((t, (x, y, th)))
        if len(self._ring) < self._ring.maxlen:
            return
        start = time.monotonic()
        st = self._stats
        st["grabs"] += 1
        rgb, depth = self._read()
        sides = ()
        if self._read_side is not None and wire.CAM_SIDES:
            k, self._turn = self._turn, (self._turn + 1) % len(wire.CAM_SIDES)
            srgb, sdepth = self._read_side(k)
            if srgb is None or sdepth is None:
                st["no_image"][wire.CAM_SIDES[k].name] += 1
            else:
                sides = tuple((np.array(srgb), np.array(sdepth)) if i == k else None
                              for i in range(len(wire.CAM_SIDES)))
        if rgb is None or depth is None:
            st["no_image"][wire.CAM_FRONT.name] += 1
        else:
            t_img, pose = self._ring[0]
            self._worker.put(np.array(rgb), np.array(depth), t_img, pose, length, sides)
            st["put"] += 1
        st["grab_ms"].append(1000.0 * (time.monotonic() - start))

    def step(self, t: float, x: float, y: float) -> tuple[float, int, float]:
        """Ranger.step with the worker's newest result and fault."""
        fault = self._worker.fault
        if fault is not None and not self._noted:
            self._noted = True
            print("camrange: the detector worker stopped (%s): the camera range is %.1f for the "
                  "rest of the take" % (fault, wire.CAM_INVALID_M), file=sys.stderr, flush=True)
        result = self._worker.newest()
        st = self._stats
        if result is not None:
            st["age_ms"].append(1000.0 * (t - result.t_img))
        if fault is not None:           # the order of Ranger.step's tests
            st["steps"]["fault"] += 1
        elif result is None:
            st["steps"]["no_result"] += 1
        elif result.points is None:
            st["steps"]["points_none"] += 1
        elif t - result.t_img > wire.CAM_MAX_AGE_S:
            st["steps"]["too_old"] += 1
        else:
            st["steps"]["valid"] += 1
        return self._ranger.step(t, x, y, result, fault)

    def close(self) -> None:
        self._worker.close()

    def stats(self) -> dict:
        """The take's camera diagnostics so far: grabs with a full ring and frames put from them;
        per camera the grabs without an image; the grab's wall ms (reads and copies); the steps
        by outcome (valid, or why the range was CAM_INVALID_M, in Ranger.step's order); the
        newest result's age at each step (sim ms); the worker's stats."""
        st = self._stats
        return {"grabs": st["grabs"], "put": st["put"], "no_image": dict(st["no_image"]),
                "grab_ms": camworker.spread(st["grab_ms"]), "steps": dict(st["steps"]),
                "age_ms": camworker.spread(st["age_ms"]), "worker": self._worker.stats()}
