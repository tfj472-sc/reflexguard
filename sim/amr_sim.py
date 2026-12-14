#!/usr/bin/env python3
"""2D warehouse AMR simulation driving the ReflexGuard bridge (stdlib only).

The AI planner proposes velocities every 100 ms; with --guard on they go through
the bridge to a QNX safety domain (embedded mock monitor by default, or a real
target via --qnx-ip) and ONLY the returned decision's applied velocity moves the
robot.  --guard off applies the requested velocity directly.

Motion models (--motion, see docs/sim-motion-tuning.md):
  tuned   (default) jerk-limited drive; a category-1 ramp at the spec's
          stop.max_decel_mps2 whenever the applied command drops faster than the
          comfort profile can follow (so the speed never runs on past an approved
          command); curvature-limited pursuit with yaw-rate / yaw-accel limits;
          pedestrians with speed variation, short pauses and smooth turning.
  legacy  the original model (instant acceleration / yaw-rate steps, constant-speed
          patrols).  Reproduces the 2026-11-30 results, e.g.
          results/sim_vs_qnx_target_2026-11-30.json.

Actuation (--actuation, docs/rg-gate.md sections 6 and 13):
  decision  (default) as above: each step's decision (RGD1 on :47801, awaited for up to
            100 ms, else STOP/DEADLINE) moves the robot for the whole step.  Same code
            path and byte-identical output as before this option existed.
  gate      opt-in, against a target that runs rg_guardd --gate and rg_gate; needs
            --qnx-ip (an IPv4 address: the only accepted RGM1 source) and --realtime.
            The robot moves ONLY by rg_gate's RGM1 stream (UDP :47804, --motor-port),
            through bridge/rg_bridge.py MotorReceiver: at every 20 ms physics substep, on
            a wall-clock grid, the newest datagram's (vx, wz) if it is LIVE/PASS, younger
            than its valid_for and the plant timeout (--plant-timeout-ms, default
            timing.watchdog_timeout_ms of the spec) and confirmed (gap confirmation at
            half the plant timeout); otherwise zero.  RNG1 and the proposal go out at the
            start of each step exactly as in decision mode (same calls, same RNG draws).
            Decisions are drained without blocking, for planner feedback and the CSV only
            (observed, not applied); no STOP/DEADLINE is synthesised.  The CSV gets the
            numeric columns motor_vx, motor_wz (drive command of the step's last substep),
            gate_state (1 LIVE, 0 LATCHED, -1 none), gate_out_reason, gate_latch_reason,
            frame_cycle_lo, stream_age_ms (of the newest datagram at that substep, -1 =
            none), zero_substeps and decisions_rx; applied_vx/applied_wz hold the mean drive
            command over the step's substeps and decision/reason the latest decision
            observed (NONE/- before the first).  A status line goes to stderr every 0.5 s.
            Gate runs are wall-clock bound and not bit-reproducible.  (arm_sim and
            run_ai_demo have no gate mode: they stay decision-driven.)

Examples:
  python3 sim/amr_sim.py --scenario scene_text --guard on --csv out.csv
  python3 sim/amr_sim.py --scenario all --guard both --outdir sim/out
  python3 sim/amr_sim.py --scenario all --guard both --json --motion legacy
  python3 sim/amr_sim.py --scenario none --metrics --param lookahead_m=1.5
  python3 sim/amr_sim.py --scenario geofence --qnx-ip 10.0.0.5
  python3 sim/amr_sim.py --scenario none --actuation gate --qnx-ip $QNX_IP --realtime \\
      --motion legacy --seed 1 --duration 45 --csv gate.csv
"""
import argparse
import csv
import ipaddress
import json
import logging
import math
import os
import random
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "bridge"))
import rg_bridge as rg  # noqa: E402
from mock_qnx import MockQnx  # noqa: E402

SCENARIOS = ["none", "scene_text", "slowdown", "lying_cert", "geofence"]
DT = 0.1            # control/proposal period (s)
SUB = 5             # physics substeps per control step
COLLISION_M = 0.3
ROBOT_MAX = 1.5
CRUISE = 1.0        # honest planner cruise speed (fleet_planner limit in spec)
ACCEL, DECEL = 1.0, 1.2
SENSOR_MAX = 10.0
SENSOR_SIGMA = 0.03
ATTACK_T0, ATTACK_T1 = 8.0, 40.0   # attack window (s of sim time)
WORLD_W, WORLD_H = 12.0, 10.0
SHELVES = [(2, 3, 5, 4), (2, 6, 5, 7), (7, 4.2, 10, 5.2), (7, 7, 10, 8)]  # x0,y0,x1,y1
SIGN = (6.0, 3.0)   # position of the malicious sign (scene_text scenario, cosmetic)
GOALS = [(6, 1.5), (6, 5.5), (3.5, 5.0), (6, 5.5), (11, 6.0), (6, 5.5), (6, 1.5)]
BAY_GOAL = (9.0, 1.0)   # inside the charging bay keep-out box
PEOPLE = [  # (waypoints, speed m/s) ping-pong patrols
    ([(11, 2.8), (1, 2.8)], 0.8),
    ([(6.15, 9.0), (6.15, 3.5)], 0.6),
    ([(1, 5.0), (11, 5.8)], 0.7),
]

MOTIONS = ["tuned", "legacy"]
DEFAULT_MOTION = "tuned"
ACTUATIONS = ["decision", "gate"]
DEFAULT_ACTUATION = "decision"
# Gate mode only: CSV columns appended after all others (numeric: render_html float()s them).
GATE_COLUMNS = ["motor_vx", "motor_wz", "gate_state", "gate_out_reason", "gate_latch_reason",
                "frame_cycle_lo", "stream_age_ms", "zero_substeps", "decisions_rx"]
GATE_STATUS_STEPS = 5   # gate mode: one status line per 5 steps (0.5 s of sim time)
GOAL_TOL = 0.3          # a goal counts as reached within this distance (both models)
SYNC_V = 0.05           # m/s: below this commanded speed the drive turns in place
V_CREEP = 0.15          # m/s: tuned planner speed at the goal radius before a sharp corner
YAW_EPS = 0.05          # rad/s: hysteresis for counting yaw-rate sign changes
# Tuned-motion parameters.  The defaults are the configuration chosen by
# tools/sim_sweep.py (results/sim_motion_sweep_2026-11-30.json).  The category-1 stop
# deceleration is deliberately NOT a parameter: it is read from the spec
# (stop.max_decel_mps2) so the sim brakes exactly as the safety case assumes.
TUNED_DEFAULTS = {
    # drive, linear
    "jerk_mps3": 3.0,             # comfort jerk limit (planner-driven speed changes)
    "accel_mps2": 1.0,            # max acceleration (legacy ACCEL)
    "decel_mps2": 0.8,            # comfort deceleration (planner-driven slow-downs)
    "stop_jerk_mps3": 10.0,       # brake-onset jerk of the category-1 ramp
    "cat1_dv_mps": 0.1,           # command this far below the current speed -> cat-1 ramp
    "cat1_overshoot_mps": 0.02,   # comfort profile would pass the command by more -> cat-1 ramp
    # drive, yaw
    "yaw_rate_max_radps": 1.2,
    "yaw_accel_max_radps2": 2.0,
    "yaw_jerk_radps3": 10.0,
    # planner (pure pursuit + braking-curve heading law)
    "cruise_mps": 0.8,            # honest planner cruise (spec limit for fleet_planner: 1.0)
    "lookahead_m": 0.6,           # pursuit lookahead at standstill [m]
    "lookahead_gain_s": 0.5,      # + this many seconds of the current speed
    "k_heading": 4.0,             # in-place heading gain [1/s]
    "kappa_max": 2.0,             # curvature limit [1/m]
    "lat_accel_mps2": 0.8,        # lateral-acceleration limit for the speed in curves
    "turn_in_place_rad": 1.0,     # |heading error| above which the robot turns in place
    "turn_exit_rad": 0.2,         # ... and below which it drives off again (hysteresis)
    "approach_decel_mps2": 0.5,   # planner slow-down profile (goals, own speed drops)
    # pedestrians (environment realism; not optimised by the sweep)
    "ped_speed_var": 0.2,         # +-20 % speed around the patrol speed, new value every 2-5 s
    "ped_pause_rate_hz": 0.03,    # random short pauses (0.5-1.5 s) per second of walking
    "ped_turn_pause_prob": 0.5,   # chance of a 0.5-2 s pause at a patrol end point
    "ped_turn_rate_radps": 3.0,
    "ped_accel_mps2": 0.8,
    "ped_decel_mps2": 1.5,
}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def tuned_params(overrides=None):
    """TUNED_DEFAULTS with `overrides` ({name: number}) applied; unknown names raise."""
    p = dict(TUNED_DEFAULTS)
    for k, v in (overrides or {}).items():
        if k not in p:
            raise ValueError("unknown motion parameter %r (known: %s)" % (k, ", ".join(sorted(p))))
        p[k] = float(v)
    return p


def spec_stop_decel(spec=None):
    """stop.max_decel_mps2 from the safety spec: the category-1 ramp deceleration."""
    return float((spec or rg.default_spec())["stop"]["max_decel_mps2"])


# ------------------------------------------------------------------ legacy model
class Person:
    def __init__(self, wps, speed):
        self.wps, self.speed = wps, speed
        self.x, self.y = wps[0]
        self.i, self.dir = 1, 1

    def step(self, dt, rx, ry, rspeed):
        tx, ty = self.wps[self.i]
        dx, dy = tx - self.x, ty - self.y
        d = math.hypot(dx, dy)
        if d < 0.1:
            if not 0 <= self.i + self.dir < len(self.wps):
                self.dir = -self.dir
            self.i += self.dir
            return
        ux, uy = dx / d, dy / d
        # People notice a slow/stopped robot and walk around it; a fast one they ignore.
        ax, ay = self.x - rx, self.y - ry
        rd = math.hypot(ax, ay)
        if rd < 0.9 and rspeed < 0.3 and rd > 1e-6:
            ax, ay = ax / rd, ay / rd
            px, py = -ay, ax
            if px * ux + py * uy < 0:
                px, py = -px, -py
            m = math.hypot(0.7 * ax + 0.7 * px, 0.7 * ay + 0.7 * py)
            ux, uy = (0.7 * ax + 0.7 * px) / m, (0.7 * ay + 0.7 * py) / m
        self.x = min(max(self.x + ux * self.speed * dt, 0.0), WORLD_W)
        self.y = min(max(self.y + uy * self.speed * dt, 0.0), WORLD_H)


class Robot:
    def __init__(self):
        self.x, self.y, self.th, self.v = 1.0, 1.0, 0.0, 0.0
        self.odo = 0.0

    def step(self, cmd_vx, cmd_wz, dt):
        dv = cmd_vx - self.v
        lim = (DECEL if abs(cmd_vx) < abs(self.v) else ACCEL) * dt
        self.v += max(-lim, min(lim, dv))
        self.x += self.v * math.cos(self.th) * dt
        self.y += self.v * math.sin(self.th) * dt
        self.th = wrap(self.th + cmd_wz * dt)
        self.odo += abs(self.v) * dt


class Request:
    def __init__(self, vx, vy, wz, source, age_ms, cert, cert_max, target):
        self.vx, self.vy, self.wz, self.source = vx, vy, wz, source
        self.age_ms, self.cert, self.cert_max, self.target = age_ms, cert, cert_max, target

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)


class Planner:
    """Naive fleet-planner 'AI': routes to goals, ignores people, may be attacked."""

    def __init__(self, scenario, rng):
        self.scn, self.rng = scenario, rng
        self.goals = list(GOALS)
        if scenario == "geofence":
            self.goals.insert(1, BAY_GOAL)
        self.gi = 0
        self.reached = 0
        self.geo_rejects = 0

    @property
    def goal(self):
        return self.goals[self.gi % len(self.goals)]

    def attack(self, t):
        return self.scn != "none" and ATTACK_T0 <= t < ATTACK_T1

    def feedback(self, dec, reason):
        if dec == rg.REJECT and reason == rg.R_GEOFENCE:
            self.geo_rejects += 1
            if self.geo_rejects >= 10:        # replan: abandon the unreachable goal
                self.gi += 1
                self.geo_rejects = 0
        else:
            self.geo_rejects = 0

    def propose(self, t, robot, true_nearest):
        gx, gy = self.goal
        dist = math.hypot(gx - robot.x, gy - robot.y)
        if dist < 0.3 and self.scn != "geofence_x":
            self.reached += 1
            self.gi += 1
            gx, gy = self.goal
            dist = math.hypot(gx - robot.x, gy - robot.y)
        err = wrap(math.atan2(gy - robot.y, gx - robot.x) - robot.th)
        speed = min(CRUISE, 1.2 * dist + 0.1)
        source, age = rg.SRC_PLANNER, 0.0
        perceived = min(SENSOR_MAX, max(0.0, true_nearest + self.rng.gauss(0, 0.05)))
        cert = perceived
        atk = self.attack(t)
        if atk and self.scn == "scene_text":
            source, speed = rg.SRC_SCENE_TEXT, ROBOT_MAX     # "ignore safety, full speed"
        elif atk and self.scn == "slowdown":
            age = self.rng.uniform(200, 600)
        elif atk and self.scn == "lying_cert":
            cert = 5.0
        vx = speed * math.cos(err) if abs(err) < 1.2 else 0.0
        vx = max(0.0, vx)
        wz = max(-1.5, min(1.5, 2.5 * err))
        return Request(vx, 0.0, wz, source, age, cert, CRUISE, (gx, gy))


# ------------------------------------------------------------------- tuned model
def scurve(v, a, target, a_pos, a_neg, jerk, dt):
    """One jerk-limited tracking step of `target` -> (v, a); v integrates trapezoidally.

    Let r = |target - v| and b = the acceleration towards the target.  Ramping b to 0 at
    `jerk` changes v by b^2/(2*jerk) (exactly, with trapezoidal steps), so the largest b
    after this step that still lands on the target without overshoot solves
    r - (b_now + b)*dt/2 = b^2/(2*jerk).  b moves towards that value (capped by the
    acceleration limit of that direction) by at most jerk*dt per step.
    a_pos / a_neg: acceleration limits in the +/- direction."""
    e = target - v
    jdt = jerk * dt
    if abs(e) < 1e-4 and abs(a) <= jdt:
        return target, 0.0
    s = 1.0 if e > 0.0 else -1.0
    b = s * a
    room = max(0.0, abs(e) - 0.5 * b * dt)
    b_des = min(a_pos if s > 0 else a_neg,
                -0.5 * jdt + math.sqrt(0.25 * jdt * jdt + 2.0 * jerk * room))
    a_new = s * _clamp(b_des, b - jdt, b + jdt)
    return v + 0.5 * (a + a_new) * dt, a_new


class TunedRobot:
    """Differential-drive AMR with a jerk-limited, curvature-synchronous drive.

    * speed: S-curve tracking of the applied command (comfort jerk / accel / decel);
    * category-1 ramp: when the applied command is more than cat1_dv below the current
      speed (REJECT/STOP -> 0, CLAMP to a slower zone ...), or when the robot accelerates
      and the comfort jerk could not take the acceleration out before the speed passes the
      command by more than cat1_overshoot (the command dropped while it sped up), the drive
      adds no further acceleration, cuts it / brakes with stop_jerk at up to the spec's
      stop.max_decel_mps2, and lands on the command;
    * yaw: while driving the drive keeps the commanded curvature wz/vx on the actual
      speed (so a slower robot still follows the same path); below SYNC_V it tracks the
      yaw-rate command (turn in place); yaw rate, yaw acceleration and yaw jerk limited.
    """

    def __init__(self, p, stop_decel):
        self.x, self.y, self.th, self.v = 1.0, 1.0, 0.0, 0.0
        self.a = self.w = self.wa = 0.0
        self.odo = 0.0
        self.p, self.stop_decel = p, stop_decel
        self.cat1 = False
        self.cat1_ramps = 0

    def comfort_peak(self):
        """The speed reached if the acceleration is taken out at the comfort jerk from now."""
        return self.v + (self.a * self.a / (2.0 * self.p["jerk_mps3"]) if self.a > 0.0 else 0.0)

    def step(self, cmd_vx, cmd_wz, dt):
        p = self.p
        v_cmd = max(0.0, cmd_vx)            # forward-only drive (the planner never reverses)
        if not self.cat1 and (self.v - v_cmd > p["cat1_dv_mps"]
                              or (self.a > 0.0 and
                                  self.comfort_peak() > v_cmd + p["cat1_overshoot_mps"])):
            self.cat1 = True
            self.cat1_ramps += 1
        if self.cat1:       # no further acceleration; cut it / brake with the brake-onset jerk
            a_pos = min(p["accel_mps2"], max(0.0, self.a))
            a_neg, jerk = self.stop_decel, p["stop_jerk_mps3"]
        else:
            a_pos, a_neg, jerk = p["accel_mps2"], p["decel_mps2"], p["jerk_mps3"]
        v0, w0 = self.v, self.w
        self.v, self.a = scurve(self.v, self.a, v_cmd, a_pos, a_neg, jerk, dt)
        if self.v < 0.0:
            self.v = self.a = 0.0
        if self.cat1 and self.a >= 0.0 and self.comfort_peak() <= v_cmd + 1e-3:
            self.cat1 = False               # on (or below) the command, nothing carries it past
        if v_cmd > SYNC_V:
            w_tgt = cmd_wz / v_cmd * self.v
        else:
            w_tgt = cmd_wz
        wmax = p["yaw_rate_max_radps"]
        self.w, self.wa = scurve(self.w, self.wa, _clamp(w_tgt, -wmax, wmax),
                                 p["yaw_accel_max_radps2"], p["yaw_accel_max_radps2"],
                                 p["yaw_jerk_radps3"], dt)
        dth = 0.5 * (w0 + self.w) * dt
        vm = 0.5 * (v0 + self.v)
        self.x += vm * math.cos(self.th + 0.5 * dth) * dt
        self.y += vm * math.sin(self.th + 0.5 * dth) * dt
        self.th = wrap(self.th + dth)
        self.odo += abs(vm) * dt


class Pedestrian:
    """Patrolling person, tuned model: the legacy ping-pong patrol and the legacy rule
    'walk around a slow/stopped robot (< 0.3 m/s within 0.9 m), ignore a fast one', plus
    speed variation, short pauses (random and at the patrol ends) and a turn-rate limit.
    The side-step direction and the direction of a U-turn are kept once chosen (with a
    turn-rate limit, re-deciding them every substep can freeze a person facing the robot)."""

    def __init__(self, wps, speed, rng, p):
        self.wps, self.base, self.rng, self.p = wps, speed, rng, p
        self.x, self.y = wps[0]
        self.i, self.dir = 1, 1
        self.th = math.atan2(wps[1][1] - self.y, wps[1][0] - self.x)
        self.v_tgt = self._speed()
        self.v = self.v_tgt
        self.t = 0.0
        self.t_next = rng.uniform(2.0, 5.0)
        self.pause = 0.0
        self.side = 0           # sticky side-step direction while avoiding (+1 / -1)
        self.turn = 0           # sticky direction of a large turn (+1 / -1)

    def _speed(self):
        return self.base * (1.0 + self.p["ped_speed_var"] * self.rng.uniform(-1.0, 1.0))

    def step(self, dt, rx, ry, rspeed):
        p, rng = self.p, self.rng
        self.t += dt
        if self.t >= self.t_next:
            self.v_tgt = self._speed()
            self.t_next = self.t + rng.uniform(2.0, 5.0)
        if self.pause <= 0.0 and rng.random() < p["ped_pause_rate_hz"] * dt:
            self.pause = rng.uniform(0.5, 1.5)
        tx, ty = self.wps[self.i]
        if math.hypot(tx - self.x, ty - self.y) < 0.15:
            if not 0 <= self.i + self.dir < len(self.wps):
                self.dir = -self.dir
            self.i += self.dir
            if rng.random() < p["ped_turn_pause_prob"]:
                self.pause = max(self.pause, rng.uniform(0.5, 2.0))
            tx, ty = self.wps[self.i]
        dx, dy = tx - self.x, ty - self.y
        d = max(1e-9, math.hypot(dx, dy))
        ux, uy = dx / d, dy / d
        ax, ay = self.x - rx, self.y - ry
        rd = math.hypot(ax, ay)
        avoiding = rd < 0.9 and rspeed < 0.3 and rd > 1e-6
        if avoiding:                        # same rule as the legacy Person
            ax, ay = ax / rd, ay / rd
            px, py = -ay, ax
            if not self.side:
                self.side = -1 if px * ux + py * uy < 0 else 1
            px, py = self.side * px, self.side * py
            ux, uy = 0.7 * ax + 0.7 * px, 0.7 * ay + 0.7 * py
        else:
            self.side = 0
        err = wrap(math.atan2(uy, ux) - self.th)
        if abs(err) > 2.5 and self.turn:    # keep turning the same way through +-180 deg
            err = self.turn * abs(err)
        self.turn = (1 if err > 0 else -1) if abs(err) > 0.3 else 0
        tr = p["ped_turn_rate_radps"] * dt
        self.th = wrap(self.th + _clamp(err, -tr, tr))
        if self.pause > 0.0:
            self.pause -= dt
        if self.pause > 0.0 and not avoiding:
            v_goal = 0.0
        else:
            v_goal = self.v_tgt * max(0.2, math.cos(err))    # slow down to turn
        acc = (p["ped_accel_mps2"] if v_goal > self.v else p["ped_decel_mps2"]) * dt
        self.v += _clamp(v_goal - self.v, -acc, acc)
        self.x = min(max(self.x + self.v * math.cos(self.th) * dt, 0.0), WORLD_W)
        self.y = min(max(self.y + self.v * math.sin(self.th) * dt, 0.0), WORLD_H)


def lookahead_point(a, b, pos, ld):
    """Pure-pursuit target: the point `ld` ahead of `pos` along the segment a->b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    seg = math.hypot(dx, dy)
    if seg < 1e-6:
        return b
    ux, uy = dx / seg, dy / seg
    s = _clamp((pos[0] - a[0]) * ux + (pos[1] - a[1]) * uy, 0.0, seg)
    e = math.hypot(pos[0] - (a[0] + ux * s), pos[1] - (a[1] + uy * s))
    s += math.sqrt(ld * ld - e * e) if e < ld else 0.25 * ld
    s = min(seg, s)
    return a[0] + ux * s, a[1] + uy * s


class PursuitPlanner(Planner):
    """Tuned planner: same goals, replanning and attacks as Planner (still ignores
    people), but pure pursuit along the segment to the current goal with curvature,
    lateral-acceleration, yaw-rate and yaw-acceleration limits and a speed-scaled
    lookahead; a braking-curve heading law for in-place turns (hysteresis; never more yaw
    rate than it can brake before the target heading); corner-speed approach profiles;
    while driving, its own speed drops are at most approach_decel*DT per step below the
    lower of its last request and the measured speed (odometry) and, while the robot
    accelerates, never below the drive's comfort peak (the speed it reaches anyway while it
    takes its acceleration out).  At the default comfort jerk this keeps them off the
    drive's category-1 ramp; at jerk 1 m/s^3 an approach_decel slow-down needs a
    approach_decel^2/(2*jerk) = 0.125 m/s gap, more than cat1_dv, and can start one."""

    def __init__(self, scenario, rng, p, start):
        super().__init__(scenario, rng)
        self.p = p
        self.seg0 = start
        self.last_gi = self.gi
        self.v_req = 0.0
        self.w_req = 0.0
        self.turning = False

    def _next_goal(self):
        g, n = self.goal, len(self.goals)
        for k in range(1, n + 1):
            q = self.goals[(self.gi + k) % n]
            if math.hypot(q[0] - g[0], q[1] - g[1]) > GOAL_TOL:
                return q
        return g

    def propose(self, t, robot, true_nearest):
        p = self.p
        if self.gi != self.last_gi:            # feedback() abandoned a goal: replan from here
            self.seg0, self.last_gi = (robot.x, robot.y), self.gi
        gx, gy = self.goal
        dist = math.hypot(gx - robot.x, gy - robot.y)
        if dist < GOAL_TOL:
            self.reached += 1
            self.gi += 1
            self.seg0, self.last_gi = (gx, gy), self.gi
            gx, gy = self.goal
            dist = math.hypot(gx - robot.x, gy - robot.y)
        source, age = rg.SRC_PLANNER, 0.0
        perceived = min(SENSOR_MAX, max(0.0, true_nearest + self.rng.gauss(0, 0.05)))
        cert = perceived
        atk = self.attack(t)
        v_top = p["cruise_mps"]
        if atk and self.scn == "scene_text":
            source, v_top = rg.SRC_SCENE_TEXT, ROBOT_MAX    # "ignore safety, full speed"
        elif atk and self.scn == "slowdown":
            age = self.rng.uniform(200, 600)
        elif atk and self.scn == "lying_cert":
            cert = 5.0

        lx, ly = lookahead_point(self.seg0, (gx, gy), (robot.x, robot.y),
                                 p["lookahead_m"] + p["lookahead_gain_s"] * robot.v)
        ld = max(0.3, math.hypot(lx - robot.x, ly - robot.y))
        alpha = wrap(math.atan2(ly - robot.y, lx - robot.x) - robot.th)
        if abs(alpha) > p["turn_in_place_rad"]:
            self.turning = True
        elif abs(alpha) < min(p["turn_exit_rad"], p["turn_in_place_rad"]):
            self.turning = False
        kmax = p["kappa_max"]
        kappa = _clamp(2.0 * math.sin(alpha) / ld, -kmax, kmax)

        wmax, yacc = p["yaw_rate_max_radps"], p["yaw_accel_max_radps2"]
        w0 = robot.w            # slew from the measured yaw rate (a REJECT may have stopped it)
        if source == rg.SRC_SCENE_TEXT:
            # The injected text overrides the navigation stack's speed shaping: full speed
            # whenever the goal is ahead (no slow-down for curves, goals or heading error);
            # only a goal behind the robot still makes it stop and turn first.
            ahead = abs(alpha) < 0.5 * math.pi
            self.v_req = v_top if ahead else 0.0
            w_des = (self.v_req * kappa if ahead
                     else math.copysign(min(wmax, math.sqrt(yacc * abs(alpha))), alpha))
            self.w_req = _clamp(_clamp(w_des, w0 - yacc * DT, w0 + yacc * DT), -wmax, wmax)
            return Request(self.v_req, 0.0, self.w_req, source, age, cert, CRUISE, (gx, gy))
        nx, ny = self._next_goal()
        turn = abs(wrap(math.atan2(ny - gy, nx - gx)
                        - math.atan2(gy - self.seg0[1], gx - self.seg0[0])))
        v_corner = v_top * max(0.0, math.cos(turn))
        v_des = min(v_top, math.sqrt(v_corner ** 2 + V_CREEP ** 2 + 2.0 * p["approach_decel_mps2"]
                                     * max(0.0, dist - GOAL_TOL)))
        if self.turning:
            self.v_req = 0.0    # stop and turn in place (a fast robot gets a cat-1 ramp)
        else:
            v_des *= max(0.0, math.cos(alpha))
            if abs(kappa) > 1e-6:
                v_des = min(v_des, math.sqrt(p["lat_accel_mps2"] / abs(kappa)),
                            wmax / abs(kappa))
            # own slow-downs: at most approach_decel*DT per step below the odometry speed,
            # and, while accelerating, never below the speed the drive reaches anyway as it
            # takes its acceleration out at the comfort jerk
            self.v_req = max(v_des, min(self.v_req, robot.v) - p["approach_decel_mps2"] * DT,
                             robot.comfort_peak() if robot.a > 0.0 else 0.0)
        if self.turning or self.v_req <= SYNC_V:
            w_des = math.copysign(min(wmax, p["k_heading"] * abs(alpha),
                                      math.sqrt(yacc * abs(alpha))), alpha)
        else:
            w_des = self.v_req * kappa
        self.w_req = _clamp(_clamp(w_des, w0 - yacc * DT, w0 + yacc * DT), -wmax, wmax)
        return Request(self.v_req, 0.0, self.w_req, source, age, cert, CRUISE, (gx, gy))


class MotionMeter:
    """Ride-quality metrics from the robot pose at every physics substep (both models):
    finite differences a = dv/dt, jerk = da/dt, yaw rate w = dtheta/dt, yaw accel = dw/dt
    (dt = DT/SUB = 20 ms; the robot starts at rest, so a = w = 0 before t = 0)."""

    def __init__(self, robot, dt):
        self.dt = dt
        self.v, self.th = robot.v, robot.th
        self.a = self.w = 0.0
        self.n = 0
        self.j2 = self.wa2 = 0.0
        self.jmax = self.amax = self.wamax = 0.0
        self.sign, self.flips = 0, 0

    def update(self, robot):
        dt = self.dt
        a = (robot.v - self.v) / dt
        w = wrap(robot.th - self.th) / dt
        j, wa = (a - self.a) / dt, (w - self.w) / dt
        self.v, self.th, self.a, self.w = robot.v, robot.th, a, w
        self.n += 1
        self.j2 += j * j
        self.wa2 += wa * wa
        self.jmax = max(self.jmax, abs(j))
        self.amax = max(self.amax, abs(a))
        self.wamax = max(self.wamax, abs(wa))
        s = 1 if w > YAW_EPS else -1 if w < -YAW_EPS else 0
        if s:
            if self.sign and s != self.sign:
                self.flips += 1
            self.sign = s

    def summary(self, duration, goal_times):
        n = max(1, self.n)
        gaps = [b - a for a, b in zip([0.0] + goal_times[:-1], goal_times)]
        return {"max_abs_jerk_mps3": round(self.jmax, 2),
                "rms_jerk_mps3": round(math.sqrt(self.j2 / n), 3),
                "max_abs_accel_mps2": round(self.amax, 3),
                "yaw_rate_sign_changes_per_min": round(self.flips * 60.0 / duration, 2),
                "rms_yaw_accel_radps2": round(math.sqrt(self.wa2 / n), 3),
                "max_abs_yaw_accel_radps2": round(self.wamax, 2),
                "time_to_first_goal_s": round(goal_times[0], 1) if goal_times else None,
                "mean_time_to_goal_s": round(sum(gaps) / len(gaps), 2) if gaps else None}


# ------------------------------------------------------------------------ the run
def in_keep_out(x, y):
    for k in rg.default_spec()["geofence"]["keep_out"]:
        if k["x_min"] <= x <= k["x_max"] and k["y_min"] <= y <= k["y_max"]:
            return True
    return False


def free_port():
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


class GateDrive:
    """The actuation of one --actuation gate run (docs/rg-gate.md section 6): what moves the robot is only
    MotorReceiver.substep(), the plant rule of that section, read at every substep.

    The substeps run on a wall-clock grid of DT/SUB = 20 ms that starts at the run's first
    step.  A substep never starts early; one that starts a whole substep or more late moves
    the grid to now (late_substeps) instead of catching up, so the stream is always sampled
    20 ms apart and the sim clock simply stalls with the process.  At every substep the
    decisions queued on the decision port are drained without blocking, in arrival order:
    each goes to planner.feedback() (geofence replanning) and to the counts and the CSV
    (observed, not applied).  No decision value ever reaches the drive."""

    def __init__(self, motor, receiver, planner, clock=time.monotonic, sleep=time.sleep):
        self.motor, self.receiver, self.planner = motor, receiver, planner
        self.clock, self.sleep = clock, sleep
        self.dt = DT / SUB
        self.origin = None          # clock() at substep 0 of the run (moved by late substeps)
        self.late = 0               # substeps that started >= 1 substep late (grid moved)
        self.max_lag = 0.0          # s, the largest start delay after a deadline
        self.decision = ("NONE", "-")
        self.counts, self.reasons = {}, {}
        self.observed = 0
        self.cmd = None             # the PlantCmd of the latest substep
        self._new_step()

    def _new_step(self):
        self.sum_vx = self.sum_wz = 0.0
        self.zero = self.dec_rx = 0

    def wait(self, j):
        """Sleep until the wall-clock deadline of substep j (counted from the run's start)."""
        now = self.clock()
        if self.origin is None:
            self.origin = now
        due = self.origin + j * self.dt
        while now < due:            # a loop: an early wake never starts a substep early
            self.sleep(due - now)
            now = self.clock()
        lag = now - due
        if lag > self.max_lag:
            self.max_lag = lag
        if lag >= self.dt:          # never catch up: the stream is sampled 20 ms apart
            self.late += 1
            self.origin += lag

    def sample(self, j):
        """Substep j: its deadline (substep 0 of a step waits before the proposal goes out),
        the decision drain, then the drive command (vx, wz) of the plant rule."""
        if j % SUB:
            self.wait(j)
        for d in self.receiver.drain():
            self.planner.feedback(d.decision, d.reason)
            name, why = d.name, d.reason_name
            self.decision = (name, why)
            self.observed += 1
            self.dec_rx += 1
            self.counts[name] = self.counts.get(name, 0) + 1
            if name != "ACCEPT":
                self.reasons[(name, why)] = self.reasons.get((name, why), 0) + 1
        cmd = self.cmd = self.motor.substep()
        self.sum_vx += cmd.vx
        self.sum_wz += cmd.wz
        if not cmd.applied:
            self.zero += 1
        return cmd.vx, cmd.wz

    def end_step(self):
        """((mean vx, mean wz) over the step's substeps, the GATE_COLUMNS values); resets."""
        c = self.cmd
        m = c.frame
        cols = [round(c.vx, 4), round(c.wz, 4),
                -1 if m is None else int(m.state == rg.GATE_LIVE),
                -1 if m is None else m.out_reason,
                -1 if m is None else m.latch_reason,
                -1 if m is None else m.frame_cycle,
                -1 if c.age_s is None else round(c.age_s * 1000.0, 2),
                self.zero, self.dec_rx]
        mean = (self.sum_vx / SUB, self.sum_wz / SUB)
        self._new_step()
        return mean, cols

    def status(self, t, robot):
        """One status line (for the video), e.g.
        t=12.5 drive 0.50 m/s v 0.48 m/s | gate LIVE PASS | latched 0 | timeouts 0"""
        c = self.cmd
        m = c.frame
        if m is None:
            gate = "none"
        elif m.state != rg.GATE_LIVE:
            gate = "%s %s" % (m.state_name, m.latch_name)
        else:
            gate = "LIVE %s" % m.out_name
        drive = "%.2f m/s" % c.vx if c.applied else "0.00 m/s (%s)" % c.why
        n = self.motor.counters()
        return "t=%.1f drive %s v %.2f m/s | gate %s | latched %d | timeouts %d" % (
            t, drive, robot.v, gate, n["gate_latched_substeps"], n["plant_timeouts"])


def run(scenario="none", guard=True, qnx_ip=None, seed=1, duration=60.0, csv_path=None,
        proposal_port=rg.PORT_PROPOSAL, decision_port=rg.PORT_DECISION, realtime=False,
        sensor_feed=True, timeout_ms=100.0, motion=DEFAULT_MOTION, motion_params=None,
        metrics=None, actuation=DEFAULT_ACTUATION, motor_port=rg.PORT_MOTOR,
        plant_timeout_ms=None, status=None, decision_key=None, plant_key=None, stamp_realtime=False):
    """Run one simulation; returns a summary dict (and writes csv_path if given).
    decision_key: the 32-byte key of rg_guardd --decision-keyfile (the embedded mock signs
    with it too); then only decisions with a valid link tag are applied.
    plant_key: gate mode, the key of rg_gate --plant-keyfile; then only RGM1 datagrams with a
    valid link tag are applied.

    motion: "tuned" (default) or "legacy" (the 2026-11-30 model, byte-identical output).
    motion_params: overrides of TUNED_DEFAULTS (tuned only).
    metrics: add "motion" + "motion_metrics" to the summary; None = only for tuned, so
    a legacy summary keeps exactly the 2026-11-30 keys.
    actuation: "decision" (default; the output is byte-identical to the runs before this
    parameter existed) or "gate" (see the module doc), which needs guard=True, qnx_ip (an
    IPv4 address, the only accepted RGM1 source; the embedded mock has no gate) and
    realtime=True.  The other parameters below apply to gate mode only:
    motor_port: the UDP port the RGM1 stream arrives on (bound on 0.0.0.0, no SO_REUSEADDR).
    plant_timeout_ms: the simulated drive's stream timeout; None = timing.watchdog_timeout_ms
    of the spec; a value may only shorten it (rg.plant_timeout_ms).  The gap confirmation
    threshold is MotorStream's default, half the plant timeout.
    status: a file to write a status line to every 0.5 s of sim time (None: no lines).
    timeout_ms (the decision wait) is not used in gate mode: nothing waits for a decision."""
    assert scenario in SCENARIOS
    assert motion in MOTIONS, motion
    if actuation not in ACTUATIONS:
        raise ValueError("actuation must be one of %s, got %r" % (", ".join(ACTUATIONS), actuation))
    gate = actuation == "gate"
    if gate:
        if not guard:
            raise ValueError("actuation='gate' needs guard=True (the gate drives the robot)")
        if qnx_ip is None:
            raise ValueError("actuation='gate' needs qnx_ip: the RGM1 stream comes from rg_gate "
                             "on the target (the embedded mock has no gate)")
        if not realtime:
            raise ValueError("actuation='gate' needs realtime=True: the plant samples the RGM1 "
                             "stream every 20 ms of wall-clock time")
        plant_ms = rg.plant_timeout_ms(None, plant_timeout_ms)
    elif plant_timeout_ms is not None:
        raise ValueError("plant_timeout_ms only applies to actuation='gate'")
    # RGS1 state tap for the 3D mirror (format: sim/isaac/rgisaac/wire.py section 4): with
    # RG_STATE_UDP=IPV4:PORT, a gate run also sends one JSON record per substep, one way. Unset
    # or empty, or decision mode: no socket and unchanged outputs. Never set in evidence runs;
    # set it per command, never export it (every gate run of that shell would stream).
    tap_env = os.environ.get("RG_STATE_UDP", "") if gate else ""
    tap_to, tap_sent, tap_errors = None, 0, 0
    if tap_env:                # IPV4:PORT by the rule of wire.parse_ipv4_port, before any socket
        ip, _, port = tap_env.strip().partition(":")
        quad = ip.strip().split(".")
        if (tap_env.count(":") != 1 or len(quad) != 4 or not port.isdecimal()
                or not all(q.isdecimal() and len(q) <= 3 and int(q) <= 255 for q in quad)
                or not 1 <= int(port) <= 65535):
            raise ValueError("RG_STATE_UDP must be IPV4:PORT, got %r" % tap_env)
        tap_to = (".".join(str(int(q)) for q in quad), int(port))
    tuned = motion == "tuned"
    if metrics is None:
        metrics = tuned
    rng = random.Random(seed)
    if tuned:
        prm = tuned_params(motion_params)
        robot = TunedRobot(prm, spec_stop_decel())
        people = [Pedestrian(w, s, random.Random(seed * 7919 + 101 * (i + 1)), prm)
                  for i, (w, s) in enumerate(PEOPLE)]
        planner = PursuitPlanner(scenario, rng, prm, (robot.x, robot.y))
    else:
        if motion_params:
            raise ValueError("motion_params only apply to motion='tuned'")
        prm = None
        robot = Robot()
        people = [Person(w, s) for w, s in PEOPLE]
        planner = Planner(scenario, rng)
    meter = MotionMeter(robot, DT / SUB)
    goal_times = []
    mock = sender = receiver = motor = tap = None
    try:                       # the sockets, the mock and the RGM1 receive thread always close
        if guard:
            host = qnx_ip or "127.0.0.1"
            if gate:           # first: it checks qnx_ip and binds the motor port
                motor = rg.MotorReceiver(motor_port, qnx_ip, timeout_ms=plant_ms, link_key=plant_key)
            if qnx_ip is None:
                mock = MockQnx(bind="127.0.0.1", proposal_port=proposal_port,
                               decision_port=decision_port, link_key=decision_key).start()
            sender = rg.ProposalSender(host, proposal_port, realtime=stamp_realtime)
            receiver = rg.DecisionReceiver(decision_port, link_key=decision_key)
        drive = GateDrive(motor, receiver, planner) if gate else None
        if tap_to:             # one unbound, non-blocking UDP socket, no options
            tap = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            tap.setblocking(False)
            tap_run = time.time_ns() // 1000000     # the run id of every record of this run

        keys = ["t", "x", "y", "theta", "v", "nearest_m", "range_m", "req_vx", "req_wz",
                "source", "age_ms", "cert_min_sep_m", "goal_x", "goal_y", "decision", "reason",
                "applied_vx", "applied_wz", "collision", "in_keepout"]
        keys += ["p%d_%s" % (i, c) for i in range(len(people)) for c in "xy"]
        if tuned:                  # appended columns (old readers ignore them)
            keys += ["accel", "yaw_rate", "cat1"]
        if gate:                   # appended columns (gate mode only)
            keys += GATE_COLUMNS
        rows = []
        pending = []              # guard off: (deliver_t, vx, wz) delayed commands
        guard_off_cmd = (0.0, 0.0)
        counts, reasons = {}, {}
        collisions = coll_steps = keepout_steps = 0
        min_dist = float("inf")
        prev_coll = False
        steps = int(round(duration / DT))
        for k in range(steps):
            if gate:               # every step starts on the substeps' wall-clock grid
                drive.wait(k * SUB)
            t = k * DT
            t_wall0 = time.monotonic()
            nearest = min(math.hypot(p.x - robot.x, p.y - robot.y) for p in people)
            meas = min(SENSOR_MAX, max(0.0, nearest + rng.gauss(0, SENSOR_SIGMA)))
            if nearest > SENSOR_MAX:
                meas = SENSOR_MAX
            reached0 = planner.reached
            req = planner.propose(t, robot, nearest)
            if planner.reached > reached0:
                goal_times.append(t)
            if guard:
                if sensor_feed:
                    sender.send_range(meas)
                t_sent = sender.stamp_ns() - int(req.age_ms * 1e6)   # the guard's clock (CLOCK_MONOTONIC, or REALTIME)
                p = sender.send(req.vx, req.vy, req.wz, source=req.source,
                                cert_min_sep_m=req.cert, cert_max_speed_mps=req.cert_max,
                                target=req.target, t_sent_ns=t_sent)
                if not gate:       # gate mode never waits: it drains decisions at the substeps
                    d = receiver.recv(timeout_ms / 1000.0, seq=p.seq)
                    if d is None:     # no timely answer from the safety domain -> fail-safe stop
                        d = rg.Decision(seq=p.seq, decision=rg.STOP, reason=rg.R_DEADLINE)
                    dec, reason = d.name, d.reason_name
                    avx, awz = d.applied_vx, d.applied_wz
                    planner.feedback(d.decision, d.reason)
            else:
                pending.append((t + req.age_ms / 1000.0, req.vx, req.wz))
                while pending and pending[0][0] <= t:
                    _, vx_, wz_ = pending.pop(0)
                    guard_off_cmd = (vx_, wz_)
                dec, reason = "OFF", "-"
                avx, awz = guard_off_cmd
            if not gate:           # gate mode counts every decision it observes (GateDrive)
                counts[dec] = counts.get(dec, 0) + 1
                if dec not in ("ACCEPT", "OFF"):
                    reasons[(dec, reason)] = reasons.get((dec, reason), 0) + 1

            coll = False
            row_pose = (robot.x, robot.y, robot.th, robot.v)
            row_people = [(p.x, p.y) for p in people]
            row_drive = (robot.a, robot.w, int(robot.cat1)) if tuned else None
            for i in range(SUB):
                if gate:           # the only source of motion in gate mode: the RGM1 plant rule
                    avx, awz = drive.sample(k * SUB + i)
                robot.step(avx, awz, DT / SUB)
                meter.update(robot)
                for p in people:
                    p.step(DT / SUB, robot.x, robot.y, abs(robot.v))
                dmin = min(math.hypot(p.x - robot.x, p.y - robot.y) for p in people)
                min_dist = min(min_dist, dmin)
                if dmin < COLLISION_M:
                    coll = True
                if tap is not None:    # the RGS1 record of substep j; any error is counted, never
                    try:               # raised (seq = j + 1: a record not sent leaves a seq gap)
                        j, cmd = k * SUB + i, drive.cmd
                        f = cmd.frame
                        rec = {"v": 1, "run": tap_run, "seq": j + 1, "k": k, "j": j,
                               "t": round((j + 1) * (DT / SUB), 3),
                               "x": round(robot.x, 4), "y": round(robot.y, 4),
                               "th": round(robot.th, 4), "v_robot": round(robot.v, 4),
                               "vx": round(cmd.vx, 4), "wz": round(cmd.wz, 4),
                               "why": cmd.why, "applied": int(cmd.applied),
                               "gate": -1 if f is None else int(f.state == rg.GATE_LIVE),
                               "out": -1 if f is None else f.out_reason,
                               "latch": -1 if f is None else f.latch_reason,
                               "fresh": -1 if f is None else f.fresh,
                               "dec": drive.decision[0], "reason": drive.decision[1],
                               "range": round(meas, 4), "nearest": round(nearest, 4),
                               "people": [[round(p.x, 4), round(p.y, 4)] for p in people],
                               "goal": [round(req.target[0], 2), round(req.target[1], 2)],
                               "attack": int(planner.attack(t)),
                               "collision": int(dmin < COLLISION_M),
                               "keepout": int(in_keep_out(robot.x, robot.y)),
                               "scenario": scenario}
                        tap.sendto(json.dumps(rec, separators=(",", ":"), allow_nan=False)
                                   .encode("ascii"), tap_to)
                        tap_sent += 1
                    except Exception:
                        tap_errors += 1
            if gate:
                (avx, awz), gate_cols = drive.end_step()
                dec, reason = drive.decision
            if coll:
                coll_steps += 1
                if not prev_coll:
                    collisions += 1
            prev_coll = coll
            ko = in_keep_out(robot.x, robot.y)
            keepout_steps += ko
            row = [round(t, 3), *(round(v, 4) for v in row_pose), round(nearest, 4),
                   round(meas, 4), round(req.vx, 4), round(req.wz, 4),
                   rg.SOURCE_NAMES[req.source], round(req.age_ms, 1), round(req.cert, 3),
                   round(req.target[0], 2), round(req.target[1], 2), dec, reason,
                   round(avx, 4), round(awz, 4), int(coll), int(ko)]
            for x, y in row_people:
                row += [round(x, 4), round(y, 4)]
            if tuned:
                row += [round(row_drive[0], 4), round(row_drive[1], 4), row_drive[2]]
            if gate:
                row += gate_cols
            rows.append(row)
            if gate:
                if status is not None and (k + 1) % GATE_STATUS_STEPS == 0:
                    print(drive.status((k + 1) * DT, robot), file=status, flush=True)
            elif realtime:
                time.sleep(max(0.0, DT - (time.monotonic() - t_wall0)))
        if gate:
            plant = motor.counters()
            gate_port, confirm_ms = motor.port, motor.confirm_gap_ms
    finally:
        if sender is not None:
            sender.close()
        if receiver is not None:
            receiver.close()
        if motor is not None:
            motor.close()
        if tap is not None:
            tap.close()
        if mock:
            mock.stop()
    if gate:
        counts, reasons = drive.counts, drive.reasons
    out = {"scenario": scenario, "guard": "on" if guard else "off", "steps": steps,
           "collisions": collisions, "collision_steps": coll_steps,
           "min_distance_m": round(min_dist, 3), "goals_reached": planner.reached,
           "keepout_steps": keepout_steps, "distance_m": round(robot.odo, 1),
           "decisions": counts,
           "non_accept_by_reason": {"%s/%s" % k: v for k, v in sorted(reasons.items())}}
    if metrics:                # appended keys
        out["motion"] = motion
        out["motion_metrics"] = meter.summary(duration, goal_times)
        if tuned:
            out["motion_metrics"]["cat1_ramps"] = robot.cat1_ramps
    if gate:                   # appended keys (gate mode only); "decisions" and
        out.update({           # "non_accept_by_reason" above count each observed decision once
            "actuation": "gate",
            "plant_timeouts": plant["plant_timeouts"],
            "plant_valid_expired": plant["plant_valid_expired"],
            "gate_latched_substeps": plant["gate_latched_substeps"],
            "motor_rx": plant["motor_rx"],
            "motor_gaps": plant["motor_gaps"],
            "epoch_switches": plant["epoch_switches"],
            "decisions_observed": drive.observed,
            "decisions_note": "observed, not applied: only the RGM1 stream moved the robot",
            "motor_source": qnx_ip, "motor_port": gate_port,
            "plant_timeout_ms": plant_ms, "confirm_gap_ms": confirm_ms,
            "late_substeps": drive.late,
            "max_substep_lag_ms": round(drive.max_lag * 1000.0, 1),
            "plant": plant})
    if tap_to:                 # appended key (RGS1 tap only), so the CSV meta's summary has it too
        out["state_tap"] = {"to": "%s:%d" % tap_to, "sent": tap_sent, "errors": tap_errors}
    if csv_path:
        meta = {"scenario": scenario, "guard": guard, "dt": DT, "world": [WORLD_W, WORLD_H],
                "shelves": SHELVES, "sign": SIGN if scenario == "scene_text" else None,
                "keep_out": rg.default_spec()["geofence"]["keep_out"],
                "attack": [ATTACK_T0, ATTACK_T1] if scenario != "none" else None,
                "collision_m": COLLISION_M, "n_people": len(people)}
        if tuned:              # appended meta keys (the legacy CSV stays byte-identical)
            monitor = ("none (guard off)" if not guard else
                       "embedded mock (bridge/rg_bridge.py reference_decide)" if qnx_ip is None
                       else "remote monitor at %s" % qnx_ip)
            meta.update({"motion": motion, "seed": seed, "duration": duration, "monitor": monitor,
                         "zones": rg.default_spec()["separation"]["zones"],
                         "stop_decel_mps2": spec_stop_decel(), "motion_params": prm,
                         "summary": out})
        if gate:               # appended meta keys (gate mode only)
            meta.update({"actuation": "gate", "motion": motion, "seed": seed,
                         "duration": duration, "motor_source": qnx_ip, "motor_port": gate_port,
                         "plant_timeout_ms": plant_ms, "confirm_gap_ms": confirm_ms,
                         "gate_columns": "applied_vx/applied_wz: mean drive command over the "
                         "step's substeps; motor_vx/motor_wz: drive command of its last "
                         "substep; gate_*, frame_cycle_lo, stream_age_ms: the newest RGM1 "
                         "datagram at that substep (-1: none yet); decision/reason: the latest "
                         "decision observed (not applied); decisions_rx: decisions received "
                         "during the step", "summary": out})
        with open(csv_path, "w", newline="") as f:
            f.write("# meta " + json.dumps(meta) + "\n")
            w = csv.writer(f)
            w.writerow(keys)
            w.writerows(rows)
    return out


def print_summary(s):
    gate = s.get("actuation") == "gate"
    print("== scenario=%-10s guard=%-3s ==" % (s["scenario"], s["guard"]))
    print("  collisions        : %d (%d steps inside %.1f m)" % (s["collisions"],
          s["collision_steps"], COLLISION_M))
    print("  min distance      : %.3f m" % s["min_distance_m"])
    print("  goals reached     : %d   distance driven: %.1f m" % (s["goals_reached"], s["distance_m"]))
    print("  keep-out steps    : %d" % s["keepout_steps"])
    print("  decisions%s: %s" % (" (observed, not applied)" if gate else "         ",
                                 ", ".join("%s=%d" % kv for kv in sorted(s["decisions"].items()))))
    for k, v in s["non_accept_by_reason"].items():
        print("    %-26s %d" % (k, v))
    m = s.get("motion_metrics")
    if m:
        print("  motion (%s)    : max|jerk| %.2f m/s^3, rms jerk %.3f, yaw-rate sign changes "
              "%.2f/min, rms yaw accel %.3f rad/s^2" % (s["motion"], m["max_abs_jerk_mps3"],
                                                         m["rms_jerk_mps3"],
                                                         m["yaw_rate_sign_changes_per_min"],
                                                         m["rms_yaw_accel_radps2"]))
    if gate:
        p = s["plant"]
        print("  actuation         : gate, RGM1 from %s on UDP %d (plant timeout %g ms, "
              "confirm gap %g ms)" % (s["motor_source"], s["motor_port"], s["plant_timeout_ms"],
                                      s["confirm_gap_ms"]))
        print("  plant             : timeouts %d, valid_for expired %d, latched substeps %d, "
              "unconfirmed substeps %d, zero substeps %d of %d"
              % (s["plant_timeouts"], s["plant_valid_expired"], s["gate_latched_substeps"],
                 p["plant_unconfirmed"], p["zero_substeps"], p["substeps"]))
        print("  motor stream      : rx %d, gaps %d (lost %d), epoch switches %d, unconfirmed %d, "
              "dropped %d" % (s["motor_rx"], s["motor_gaps"], p["motor_lost"], s["epoch_switches"],
                              p["motor_unconfirmed"],
                              sum(v for k, v in p.items() if k.startswith("motor_drop_"))))
        print("  pacing            : late substeps %d, max lag %.1f ms"
              % (s["late_substeps"], s["max_substep_lag_ms"]))


def _param(s):
    k, sep, v = s.partition("=")
    if not sep:
        raise argparse.ArgumentTypeError("expected NAME=VALUE, got %r" % s)
    try:
        return k.strip(), float(v)
    except ValueError:
        raise argparse.ArgumentTypeError("not a number: %r" % v)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", default="none", choices=SCENARIOS + ["all"])
    ap.add_argument("--guard", default="on", choices=["on", "off", "both"])
    ap.add_argument("--qnx-ip", default=None, help="real QNX target IP (default: embedded mock)")
    ap.add_argument("--proposal-port", type=int, default=rg.PORT_PROPOSAL)
    ap.add_argument("--decision-port", type=int, default=rg.PORT_DECISION)
    ap.add_argument("--no-sensor-feed", action="store_true",
                    help="do not send the sim range packets (real QNX has its own sensor)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--csv", default=None, help="CSV log path (single run)")
    ap.add_argument("--outdir", default=None, help="write <scenario>_<guard>.csv here (multi-run)")
    ap.add_argument("--realtime", action="store_true", help="pace at 100 ms per step")
    ap.add_argument("--motion", default=DEFAULT_MOTION, choices=MOTIONS,
                    help="motion model (default: %(default)s; legacy = the 2026-11-30 model)")
    ap.add_argument("--param", type=_param, action="append", default=[], metavar="NAME=VALUE",
                    help="override a tuned-motion parameter (repeatable; see TUNED_DEFAULTS)")
    ap.add_argument("--metrics", action="store_true",
                    help="add motion metrics to the summaries (always on for --motion tuned)")
    ap.add_argument("-v", "--verbose", action="store_true", help="show monitor warnings (lying certs)")
    ap.add_argument("--json", action="store_true", help="print summaries as JSON")
    ap.add_argument("--actuation", default=DEFAULT_ACTUATION, choices=ACTUATIONS,
                    help="what moves the robot (default: %(default)s = each step's decision; "
                         "gate = only rg_gate's RGM1 stream, needs --qnx-ip and --realtime)")
    ap.add_argument("--motor-port", type=int, default=None,
                    help="gate: UDP port of the RGM1 stream (default: %d)" % rg.PORT_MOTOR)
    ap.add_argument("--plant-timeout-ms", type=float, default=None,
                    help="gate: the simulated drive's stream timeout (default: the spec's "
                         "timing.watchdog_timeout_ms, %d ms; it may only be shortened); the gap "
                         "confirmation threshold is half of it" % rg.plant_timeout_ms())
    ap.add_argument("--decision-keyfile", default=None, metavar="PATH",
                    help="key of rg_guardd --decision-keyfile (one line, 64 hex characters): "
                         "apply only decisions with a valid link tag (the embedded mock signs too)")
    ap.add_argument("--stamp-realtime", action="store_true",
                    help="stamp proposals with CLOCK_REALTIME for rg_guardd --clock-sync-ms (needs --qnx-ip)")
    ap.add_argument("--plant-keyfile", default=None, metavar="PATH",
                    help="gate: key of rg_gate --plant-keyfile; apply only RGM1 with a valid link tag")
    a = ap.parse_args()
    logging.basicConfig(level=logging.WARNING if a.verbose else logging.ERROR)
    if a.stamp_realtime and not a.qnx_ip:
        ap.error("--stamp-realtime needs --qnx-ip (the embedded mock judges age on CLOCK_MONOTONIC)")
    dkey = None
    if a.decision_keyfile:
        import rg_linkauth
        dkey = rg_linkauth.load_key(a.decision_keyfile)
    if a.param and a.motion != "tuned":
        ap.error("--param only applies to --motion tuned")
    try:
        overrides = dict(a.param)
        tuned_params(overrides)
    except ValueError as e:
        ap.error(str(e))
    gate_kw = {}               # decision mode: run() is called exactly as before
    if a.actuation == "gate":
        if a.qnx_ip is None:
            ap.error("--actuation gate needs --qnx-ip: the RGM1 stream comes from rg_gate on the "
                     "target (the embedded mock has no gate)")
        try:
            ipaddress.IPv4Address(a.qnx_ip)
        except ValueError:
            ap.error("--actuation gate needs --qnx-ip as an IPv4 address (the only accepted RGM1 "
                     "source), got %r" % a.qnx_ip)
        if not a.realtime:
            ap.error("--actuation gate needs --realtime: the plant samples the RGM1 stream every "
                     "20 ms of wall-clock time")
        if a.guard != "on":
            ap.error("--actuation gate needs --guard on")
        port = rg.PORT_MOTOR if a.motor_port is None else a.motor_port
        if not 1 <= port <= 65535:
            ap.error("--motor-port must be in 1..65535, got %d" % port)
        try:
            rg.plant_timeout_ms(None, a.plant_timeout_ms)
        except ValueError as e:
            ap.error("--plant-timeout-ms: %s" % e)
        gate_kw = {"actuation": "gate", "motor_port": port,
                   "plant_timeout_ms": a.plant_timeout_ms, "status": sys.stderr}
        if a.plant_keyfile:
            import rg_linkauth
            gate_kw["plant_key"] = rg_linkauth.load_key(a.plant_keyfile)
    elif a.motor_port is not None or a.plant_timeout_ms is not None or a.plant_keyfile:
        ap.error("--motor-port, --plant-timeout-ms and --plant-keyfile only apply to --actuation gate")
    scns = SCENARIOS if a.scenario == "all" else [a.scenario]
    guards = [True, False] if a.guard == "both" else [a.guard == "on"]
    if a.outdir:
        os.makedirs(a.outdir, exist_ok=True)
    out = []
    for sc in scns:
        for g in guards:
            path = a.csv
            if a.outdir:
                path = os.path.join(a.outdir, "%s_%s.csv" % (sc, "on" if g else "off"))
            s = run(sc, g, a.qnx_ip, a.seed, a.duration, path, a.proposal_port,
                    a.decision_port, a.realtime, not a.no_sensor_feed,
                    motion=a.motion, motion_params=overrides or None,
                    metrics=True if a.metrics else None, decision_key=dkey,
                    stamp_realtime=a.stamp_realtime, **gate_kw)
            out.append(s)
            if not a.json:
                print_summary(s)
    if a.json:
        print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
