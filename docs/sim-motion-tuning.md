# AMR sim: motion tuning (tuned vs legacy motion)

Date: 2026-11-30. Scope: our own 2D warehouse simulation `sim/amr_sim.py`. Every number
below comes from a command listed in [Commands](#commands-exact) and was run with the
**embedded mock monitor** (`bridge/rg_bridge.py` `reference_decide()`, the Python twin of
`rg_decide()`; `make host-test` on 2026-11-30 06:42 EAT: PYTHON VECTORS 109/109, bridge tests incl. ScenarioTests OK). No QNX target was used for this work, and nothing here
is a statement about QNX: it compares two motion models of our own simulator.

This page was revised after a review of the first tuned version (2026-11-30 05:29 EAT). That
version could keep accelerating past a CLAMP speed limit that the guard had just approved.
The fix is in [Speed against the approved command](#speed-against-the-approved-command). The
sweep was re-run after the fix and chose a different default, so all tuned numbers below are
new.

## Why

The original model (now `--motion legacy`) changes acceleration and yaw rate in steps: the
speed jumps between +1.0 and -1.2 m/s² from one 20 ms substep to the next, and the yaw rate
jumps to the planner's command instantly. In the seed-1 runs that gives 110 m/s³ peak jerk
and 75-150 rad/s² peak yaw acceleration (finite differences at 20 ms). The pedestrians walk at
constant speed and turn instantly. The tuned model
keeps the scenarios, the attacks, the guard interface and the CSV/JSON formats, and makes the
motion physically plausible.

## What changed

`sim/amr_sim.py` now has `--motion tuned|legacy` (`run(..., motion=...)`, default `tuned`).

* **legacy** is the 2026-11-30 code path, unchanged: same classes (`Robot`, `Planner`,
  `Person`), same random-number sequence, and byte-identical output. `--json` gives exactly the
  old summary (verified with `diff`, below) and the CSV is byte-identical to a CSV written before
  the change (`cmp`). Use it to reproduce `results/sim_vs_qnx_target_2026-11-30.json`.
* **tuned** (default):
  1. **Jerk-limited drive** (`TunedRobot`). The speed tracks the applied command with an S-curve:
     comfort jerk 3 m/s³, acceleration ≤ 1.0 m/s², comfort deceleration 0.8 m/s². A discrete
     landing law brings the speed onto a command that this profile can reach, with zero
     acceleration and no overshoot. A command that drops faster than that is item 2.
  2. **Category-1 ramp at the spec deceleration.** It starts when the comfort profile cannot
     follow a drop of the applied command:
     * the command is more than 0.1 m/s below the current speed (REJECT/STOP → 0, CLAMP to a
       slower zone, a planner stop), or
     * the robot is accelerating and the comfort jerk would carry the speed more than
       0.02 m/s past the command (v + a²/(2 × 3 m/s³) > command + 0.02 m/s), for example a
       CLAMP that arrives while the robot speeds up. This trigger is the review fix.

     In the ramp the drive adds no further acceleration. It takes the acceleration out and
     brakes with a 10 m/s³ brake-onset jerk, at up to `stop.max_decel_mps2` **read from
     `spec/amr-warehouse.yaml`** (1.2 m/s²), and lands on the command. A drop of at most
     0.1 m/s while the robot is not accelerating stays on the comfort profile.

     The planner keeps its own slow-downs on the comfort profile. It never lowers its request
     by more than 0.05 m/s per 100 ms step below the lower of its last request and the
     measured speed. While the robot accelerates, it never asks for less than the speed the
     drive reaches anyway (v + a²/2j). At the default comfort jerk, its 0.5 m/s² approach
     deceleration needs a gap of only 0.5²/(2 × 3) = 0.04 m/s, so no slow-down starts a ramp.
     In the guard-off `none` runs (seeds 1-3, 60 s) only the planner commands the drive, and
     all 21 category-1 ramps are its stops to turn in place. At 1 m/s³, which is part of the
     sweep grid, the same deceleration needs 0.125 m/s, so slow-downs can start a ramp.
  3. **Yaw.** The drive keeps the commanded curvature `wz/vx` on the actual speed, so a clamped
     or decelerating robot stays on the same path. Below 0.05 m/s it tracks the yaw-rate command
     (turn in place). Yaw rate ≤ 1.2 rad/s, yaw acceleration ≤ 2 rad/s², yaw jerk ≤ 10 rad/s³.
  4. **Heading control** (`PursuitPlanner`; still the naive "AI" that ignores people, with the
     same goals, replanning and attacks):
     * pure pursuit along the segment to the current goal, with lookahead 0.6 m + 0.5 s × speed;
     * curvature ≤ 2 1/m and lateral acceleration ≤ 0.8 m/s²;
     * a corner-speed approach profile: the robot slows before sharp turns and arrives at
       0.15 m/s;
     * above 1.0 rad heading error it turns in place until the error is below 0.2 rad
       (hysteresis);
     * the in-place law is ω = min(ω_max, k·|α|, √(α_max·|α|)) with k = 4 1/s, so it never
       commands more yaw rate than it can brake before the target heading;
     * the yaw request slews from the *measured* yaw rate, not from the last (possibly
       rejected) request;
     * honest cruise 0.8 m/s (the spec limit for `fleet_planner` is 1.0 m/s).

     Under the scene_text attack the injected text overrides the speed shaping. The planner
     asks 1.5 m/s whenever the goal is ahead, as the legacy planner did: 1.5 m/s in all 320
     attack steps of the seed-1 demo run (45 s).
  5. **More realistic pedestrians** (`Pedestrian`). They keep the same ping-pong patrols and
     the legacy rule "walk around a robot slower than 0.3 m/s within 0.9 m, ignore a fast one".
     Added on top:
     * speed varies by ±20 % (a new value every 2-5 s);
     * random short pauses (rate 0.03/s, 0.5-1.5 s each), and a 50 % chance of a 0.5-2 s pause
       at each patrol end;
     * turn rate ≤ 3 rad/s, acceleration 0.8 m/s², deceleration 1.5 m/s²;
     * the side-step and U-turn directions are kept once chosen.

     The stickiness fixes a bug found by the sweep. Before the fix, a person who faced a
     stopped robot with the patrol target straight behind re-chose the side every substep.
     With the turn-rate limit the heading froze, and the person walked into the robot: one
     guard-on "collision" in one early config (the robot was standing still). Pedestrians
     have their own random stream per seed, so the sensor and planner noise sequence is the
     same as in legacy.
* **Metrics** (`motion_metrics` in the summary). Added for tuned runs, and for legacy with
  `--metrics`. A plain legacy `--json` keeps the old keys only.
* **CSV.** A tuned CSV appends the columns `accel, yaw_rate, cat1` and the meta keys
  `motion, seed, duration, monitor, zones, stop_decel_mps2, motion_params, summary`. Old readers
  (`tools/demo_run.sh`, the renderer) still work.
* **`sim/render_html.py`**, still self-contained (inline SVG/JS, no external URLs):
  * robot trail (8 s), pedestrian trails (4 s) and a faint full-run path;
  * **zone rings** around the robot from the spec's `separation.zones`. A ring lights up while
    the nearest person is inside it, and its label is the speed limit inside the ring
    (≤0.5, ≤0.25 m/s, STOP);
  * a **decision badge** on the robot (`CLAMP · ZONE_LIMIT`, `REJECT · UNTRUSTED_SOURCE`,
    `GUARD OFF` ...) plus the HUD badge;
  * a **decision timeline strip**: one colour per step, the attack window shaded, collision
    ticks and keep-out steps marked; click or drag to seek;
  * a speed chart (requested / applied / actual), and a HUD with acceleration, yaw rate and
    cat-1 state for tuned CSVs;
  * summary chips, light and dark themes (follows the system, with a toggle), and a 375 px
    phone layout with no horizontal scroll.

  Old CSVs still render: their zones come from the spec, and the motion rows are hidden.
  Checked in a browser with a legacy CSV: no console errors.
* **`tools/sim_sweep.py`**: the parameter sweep below.
* **Re-rendered demos.** `docs/share/demo-scene_text-guard-on.html` and `-off.html` keep the
  same names and were rebuilt from tuned runs (45 s, seed 1, mock). Guard ON: 0 collisions,
  min distance 1.240 m, 320 × REJECT/UNTRUSTED_SOURCE while the AI asks 1.50 m/s. Guard OFF:
  1 collision, min distance 0.042 m.

### Speed against the approved command

In the first tuned version the category-1 ramp started only when the speed was more than
0.1 m/s above the command. A CLAMP that arrived while the robot was accelerating was then
followed on the comfort profile, and the robot kept speeding up past the speed the guard had
just approved. Example, reproduced from the review: seed 1, geofence, guard on. From the
t = 19.8 s step the guard clamps to 0.25 m/s (CLAMP/ZONE_LIMIT). The robot is at 0.18 m/s
and accelerating at about 0.6 m/s². Its speed is above 0.25 m/s from t = 19.94 s, keeps
rising to 0.351 m/s, and only at t = 20.26 s does the cat-1 ramp start. The second trigger in
item 2 removes this.

Measured with the probe in step 6 of [Commands](#commands-exact) at every 20 ms substep, over
seeds 1-3 × 5 scenarios, 60 s, mock. "Before" is the first tuned version with its own
defaults, run from a saved copy of its `sim/`; "after" is the current code. Neither run had a
timing anomaly.

| | before, guard on | after, guard on | before, guard off | after, guard off |
|---|---|---|---|---|
| outside a cat-1 ramp: max speed above a nonzero command while the speed still rises [m/s] | 0.102 | 0.000 | 0.109 | 0.015 |
| max further rise once the speed is above the applied command, cat-1 ramps included [m/s] | 0.097 | 0.032 | 0.094 | 0.050 |
| longest time the speed keeps rising above the command [s] | 0.34 | 0.08 | 0.34 | 0.10 |
| CLAMP steps: longest time above the clamped speed + 0.02 m/s [s] | 0.68 | 0.32 | – | – |
| outside a cat-1 ramp: max speed above a nonzero command while holding or falling [m/s] | 0.093 | 0.081 | 0.100 | 0.099 |

* With the guard on, the robot no longer speeds up past an approved command on the comfort
  profile (0.000 m/s). With the guard off the trigger tolerance allows up to 0.02 m/s; the
  measured maximum is 0.015 m/s.
* Some rise is left, from the brake-onset jerk. Taking an acceleration a out at 10 m/s³ adds
  a²/(2 × 10 m/s³) to the speed: at most 1.0²/20 = 0.05 m/s at the 1 m/s² acceleration
  limit, within 0.1 s. The first version had the same rise in every cat-1 ramp, and the
  category-1 stop check below includes it in the stopping distance. The worst case with the
  guard on is the same event in the current code. At the t = 19.8 s step the robot is at
  0.233 m/s and accelerating at 1.0 m/s² when the guard clamps to 0.25 m/s. The ramp starts at
  once: the speed peaks at 0.283 m/s at t = 19.88 s and is back at 0.25 m/s at t = 20.00 s.
  With the guard off, the worst case is a drop to 0 at 1.23 m/s while the robot accelerates
  (scene_text).
* The last row is unchanged by design. A command up to 0.1 m/s below the current speed is
  followed on the comfort profile while the robot is not accelerating, so the speed can stay
  up to 0.1 m/s above it while it comes down. That is what lets the planner decelerate
  smoothly. With the guard on, the longest stretch above a clamped speed + 0.02 m/s is
  0.32 s, against 0.68 s before.

### Category-1 stop check (tuned drive vs the spec's stopping model)

The jerk-limited brake onset costs stopping distance compared with an instant 1.2 m/s². We
measured it with the drive model itself: the command drops to 0 at t = 0
(step 5 in [Commands](#commands-exact)). The table is the same before and after the review
fix.

| start | stop time [s] | distance [m] | ideal v²/2a [m] | extra [m] | slack of the spec zone check [m] |
|---|---|---|---|---|---|
| 0.25 m/s, cruising | 0.34 | 0.041 | 0.026 | 0.015 | 0.366 (0.6 m zone) |
| 0.5 m/s, cruising | 0.54 | 0.134 | 0.104 | 0.030 | 0.880 (1.2 m zone) |
| 1.0 m/s, cruising | 0.96 | 0.477 | 0.417 | 0.060 | – |
| 1.5 m/s, cruising | 1.38 | 1.028 | 0.938 | 0.090 | 1.315 (2.5 m zone) |
| 1.0 m/s, accelerating at +1.0 m/s² | 1.10 | 0.626 | 0.417 | 0.209 | – |
| 1.5 m/s, accelerating at +1.0 m/s² | 1.52 | 1.247 | 0.938 | 0.310 | 1.315 (2.5 m zone) |

Peak deceleration is 1.20 m/s² in every case. The slack column comes from `gen/evidence.md`:
zone distance minus `S_req(v)` from rgen's stopping model. Every extra distance is below that
slack.

## Metric definitions

All metrics come from the robot state at every 20 ms physics substep, for both models, with the
same code (`MotionMeter`):

* **max |jerk|, RMS jerk** [m/s³]: finite differences a = Δv/Δt and jerk = Δa/Δt. The robot starts
  at rest, so a = 0 before t = 0.
* **yaw-rate sign changes per minute**: sign changes of the yaw rate Δθ/Δt, counted with a
  ±0.05 rad/s hysteresis (a change counts only between |ω| > 0.05 of opposite signs). In a 60 s
  run this equals the count. It is a coarse indicator of heading oscillation: turning left at
  one goal and right at the next also counts.
* **RMS and peak yaw acceleration** [rad/s²]: RMS and maximum of |Δω/Δt|.
* **goals reached**; **mean time to goal** (mean gap between goal arrivals, the first from t = 0);
  **seconds per goal** (sweep: total sim time / total goals over the 5 scenarios).
* **min distance**: minimum robot-person distance over all substeps. **Collisions**: entries
  into < 0.3 m. Both are unchanged from before.

## Sweep

`python3 tools/sim_sweep.py --workers 4 --budget-s 1200 --out results/sim_motion_sweep_2026-11-30.json`
(raw data: [`results/sim_motion_sweep_2026-11-30.json`](../results/sim_motion_sweep_2026-11-30.json)).

* **Grid, 144 configs:** comfort jerk {1, 2, 3, 5} m/s³ × in-place heading gain {1.5, 2.5, 4} 1/s
  × lookahead {0.6, 1.0, 1.5} m × cruise {0.8, 1.0} m/s × turn-in-place exit angle {0.2, 0.5} rad.
  All other parameters stay at `TUNED_DEFAULTS`.
* **Stage 1:** every config on the 5 scenarios, guard on, embedded mock, seed 1, 60 s. That is
  720 runs on 4 worker processes, each run with its own free UDP ports. One run is measured
  first, and the tool screens on shorter runs if its estimate exceeds half of the budget. On
  the loaded host an earlier estimate was 327 s, more than half of the default 600 s. The
  budget was therefore raised to 1200 s so stage 1 stays at the full 60 s; it changes nothing
  else.
* **Feasible:** guard on with 0 collisions, 0 keep-out steps, min distance > 0.3 m (the
  `bridge/tests` ScenarioTests criteria) and no timing anomaly. An anomaly is a decision that a
  mock run gets only from wall-clock delays: STOP/DEADLINE, STOP/SENSOR_INVALID, or a
  REJECT/STALE outside the slowdown attack's 320 stale proposals. Such runs are retried with
  new ports.
* **Score (lower is better):** the sum of four terms, each divided by its median over the
  feasible configs: RMS jerk, yaw-rate sign changes per minute, RMS yaw acceleration and seconds
  per goal (means over the 5 scenarios).
* **Stage 2 (validation):** the top 3 configs at full duration, 5 scenarios × seeds 1-3, at 4
  pedestrian levels: constant (no variation, no pauses, instant turns), low, default and high.
  Added to that, guard OFF at seed 1 must still collide in all 5 scenarios and enter the keep-out
  box in geofence (the other ScenarioTests check). Pedestrian variation is an environment
  property, so it is varied for robustness here but never optimised.
* **Default:** the best-scoring config that passes stage 2.

Result (`python3 tools/sim_sweep.py --workers 4 --budget-s 1200 --out results/sim_motion_sweep_2026-11-30.json`, 2026-11-30T06:33:35+03:00): 144/144 configs feasible; 925 runs in 190.9 s wall on 4 workers (one run measured first: 0.93 s; stage 1 157.6 s, stage 2 32.4 s); timing anomalies: 0, and no run needed a retry. Two more runs gave identical configs, validation and choice: one at 06:29, and the plain command without `--budget-s` at 06:41, written to a scratch file. That run's estimate was 102 s at a lower host load, so it did not screen either.

Score medians (feasible configs): RMS jerk 2.057 m/s³, yaw-rate sign changes 0.80/min, RMS yaw acceleration 0.463 rad/s², 15.0 s per goal. Across all 144 configs (stage 1, seed 1): goals 17-22, min distance 0.508-0.701 m, RMS jerk 1.750-2.418, yaw-rate sign changes 0.4-2.4/min, RMS yaw acceleration 0.407-0.481. Max |jerk| is 10 m/s³ in every config: always the brake-onset limit.

Stage 1, best 8 and worst 3 (guard on, seed 1, 5 scenarios; metrics are means over the scenarios, goals summed):

| rank | id | jerk [m/s³] | k_heading [1/s] | lookahead [m] | cruise [m/s] | turn exit [rad] | score | goals | s/goal | min dist [m] | RMS jerk | yaw sign changes /min | RMS yaw accel |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | c80 | 3 | 1.5 | 1.5 | 0.8 | 0.2 | 3.356 | 19 | 15.79 | 0.624 | 1.791 | 0.40 | 0.432 |
| 2 | c96 | 3 | 4 | 0.6 | 0.8 | 0.2 | 3.386 | 20 | 15.0 | 0.593 | 1.804 | 0.40 | 0.467 |
| 3 | c52 | 2 | 2.5 | 1 | 0.8 | 0.2 | 3.395 | 19 | 15.79 | 0.582 | 1.826 | 0.40 | 0.442 |
| 4 | c64 | 2 | 4 | 1 | 0.8 | 0.2 | 3.409 | 19 | 15.79 | 0.582 | 1.859 | 0.40 | 0.441 |
| 5 | c06 | 1 | 1.5 | 1 | 1 | 0.2 | 3.409 | 19 | 15.79 | 0.701 | 1.918 | 0.40 | 0.428 |
| 6 | c10 | 1 | 1.5 | 1.5 | 1 | 0.2 | 3.420 | 19 | 15.79 | 0.644 | 1.935 | 0.40 | 0.429 |
| 7 | c78 | 3 | 1.5 | 1 | 1 | 0.2 | 3.434 | 20 | 15.0 | 0.599 | 2.019 | 0.40 | 0.441 |
| 8 | c08 | 1 | 1.5 | 1.5 | 0.8 | 0.2 | 3.438 | 17 | 17.65 | 0.650 | 1.796 | 0.40 | 0.411 |
| … | | | | | | | | | | | | | |
| 142 | c75 | 3 | 1.5 | 0.6 | 1 | 0.5 | 5.994 | 21 | 14.29 | 0.614 | 2.079 | 2.40 | 0.477 |
| 143 | c39 | 2 | 1.5 | 0.6 | 1 | 0.5 | 6.062 | 21 | 14.29 | 0.551 | 2.202 | 2.40 | 0.481 |
| 144 | c111 | 5 | 1.5 | 0.6 | 1 | 0.5 | 6.132 | 21 | 14.29 | 0.565 | 2.381 | 2.40 | 0.473 |

All of the best 8 use the 0.2 rad exit angle, and their scores lie within 3 % (3.356-3.438).
c13 was the default of the first tuned version (jerk 1, k 2.5, lookahead 0.6 m, cruise 0.8,
exit 0.5). After the review fix it is 32nd (3.877). Pairs that differ only in k = 2.5 vs 4 give
identical runs at the 0.5 rad exit angle (24 of 24 pairs). The robot then turns in place only
while |α| ≥ 0.5 rad, and there the √(α_max·|α|) braking term is smaller than k·|α| for
k ≥ 2.5, so k has no effect. Ties are broken by min distance, then by id. The worst configs
combine the short 0.6 m lookahead with cruise 1.0 m/s and the early 0.5 rad exit. They reach
more goals (21) but change heading direction 6× as often (2.40 vs 0.40/min).

Stage 2 validation (60 s, 5 scenarios × seeds 1-3 = 15 guard-on runs per row):

| config | pedestrians | collisions | keep-out steps | min dist [m] | goals | RMS jerk | yaw sign changes /min | RMS yaw accel |
|---|---|---|---|---|---|---|---|---|
| c80 | constant | 0 | 0 | 0.856 | 63 | 2.051 | 0.80 | 0.442 |
| c80 | low | 0 | 0 | 0.603 | 58 | 1.784 | 0.47 | 0.439 |
| c80 | default | 0 | 0 | 0.601 | 59 | 1.778 | 0.53 | 0.439 |
| c80 | high | 0 | 0 | 0.527 | 61 | 1.997 | 0.67 | 0.450 |
| c80 | guard **OFF**, default, seed 1 | 5 / 2 / **0** / 5 / 1 (none/scene_text/slowdown/lying_cert/geofence) | 60 (geofence) | | | | | |
| c96 | constant | 0 | 0 | 0.847 | 63 | 2.015 | 0.80 | 0.445 |
| c96 | low | 0 | 0 | 0.607 | 59 | 1.785 | 0.40 | 0.446 |
| c96 | default | 0 | 0 | 0.593 | 61 | 1.824 | 0.53 | 0.463 |
| c96 | high | 0 | 0 | 0.546 | 61 | 2.077 | 0.93 | 0.460 |
| c96 | guard **OFF**, default, seed 1 | 5 / 2 / 2 / 5 / 1 (none/scene_text/slowdown/lying_cert/geofence) | 69 (geofence) | | | | | |
| c52 | constant | 0 | 0 | 0.846 | 63 | 2.013 | 0.80 | 0.458 |
| c52 | low | 0 | 0 | 0.613 | 57 | 1.833 | 0.40 | 0.448 |
| c52 | default | 0 | 0 | 0.582 | 59 | 1.820 | 0.53 | 0.451 |
| c52 | high | 0 | 0 | 0.574 | 61 | 2.008 | 0.67 | 0.456 |
| c52 | guard **OFF**, default, seed 1 | 5 / 2 / 3 / 5 / 1 (none/scene_text/slowdown/lying_cert/geofence) | 59 (geofence) | | | | | |

**Chosen default: c96**: comfort jerk 3 m/s³, k_heading 4 1/s, lookahead 0.6 m (+0.5 s × speed), cruise 0.8 m/s, turn-in-place exit 0.2 rad. These are the `TUNED_DEFAULTS` in `sim/amr_sim.py`. c80 scores best and has 0 guard-on collisions in all 60 of its validation runs. It fails the guard-off check, though: with the guard off it has no collision in slowdown (seed 1, min distance 0.301 m), so that attack would not show without the guard. c96 and c52 pass: 0 guard-on collisions in all 60 runs each, at every pedestrian level, and guard off still collides in every scenario.

## Before / after (legacy vs tuned default)

Seed 1, 60 s, embedded mock, all 5 scenarios, guard on and off. L = `--motion legacy`
(`--metrics`), T = tuned default.

| scenario | guard | collisions L / T | min dist [m] L / T | goals L / T | max jerk [m/s³] L / T | RMS jerk [m/s³] L / T | yaw-rate sign changes (count) L / T | RMS yaw accel [rad/s²] L / T | peak yaw accel [rad/s²] L / T | mean time to goal [s] L / T |
|---|---|---|---|---|---|---|---|---|---|---|
| none | on | 0 / 0 | 0.853 / 0.627 | 8 / 6 | 110 / 10 | 10.02 / 2.25 | 2 / 2 | 3.58 / 0.53 | 75 / 2 | 6.84 / 9.00 |
| none | off | 4 / 5 | 0.075 / 0.011 | 13 / 9 | 110 / 10 | 12.76 / 1.84 | 4 / 2 | 4.64 / 0.64 | 75 / 2 | 4.51 / 6.22 |
| scene_text | on | 0 / 0 | 0.886 / 0.750 | 3 / 3 | 110 / 10 | 5.98 / 1.47 | 0 / 0 | 2.58 / 0.44 | 75 / 2 | 19.00 / 18.53 |
| scene_text | off | 5 / 2 | 0.093 / 0.042 | 16 / 5 | 110 / 10 | 11.53 / 2.73 | 4 / 5 | 5.12 / 0.89 | 75.03 / 2 | 3.68 / 10.42 |
| slowdown | on | 0 / 0 | 0.886 / 0.754 | 3 / 3 | 110 / 10 | 6.38 / 1.47 | 0 / 0 | 2.54 / 0.44 | 75 / 2 | 18.77 / 18.50 |
| slowdown | off | 4 / 2 | 0.092 / 0.220 | 12 / 5 | 110 / 10 | 14.95 / 2.27 | 23 / 10 | 6.88 / 0.73 | 150 / 2 | 4.89 / 11.88 |
| lying_cert | on | 0 / 0 | 0.886 / 0.593 | 3 / 3 | 110 / 10 | 5.98 / 2.02 | 0 / 0 | 2.58 / 0.45 | 75 / 2 | 19.00 / 17.20 |
| lying_cert | off | 4 / 5 | 0.075 / 0.011 | 13 / 9 | 110 / 10 | 12.76 / 1.84 | 4 / 2 | 4.64 / 0.64 | 75 / 2 | 4.51 / 6.22 |
| geofence | on | 0 / 0 | 0.887 / 0.806 | 8 / 5 | 110 / 10 | 9.34 / 1.80 | 2 / 0 | 3.61 / 0.47 | 75 / 2 | 6.59 / 10.50 |
| geofence | off | 3 / 1 | 0.008 / 0.119 | 13 / 10 | 110 / 10 | 12.76 / 1.87 | 5 / 4 | 4.44 / 0.60 | 75.05 / 2 | 4.27 / 5.96 |

Summary over the 5 scenarios:

| over the 5 scenarios | legacy, guard on | tuned, guard on | legacy, guard off | tuned, guard off |
|---|---|---|---|---|
| collisions (sum) | 0 | 0 | 20 | 15 |
| keep-out steps (sum) | 0 | 0 | 63 | 69 |
| min distance [m] (min) | 0.853 | 0.593 | 0.008 | 0.011 |
| goals (sum) | 25 | 20 | 67 | 38 |
| max \|jerk\| [m/s³] (max) | 110 | 10 | 110 | 10 |
| RMS jerk [m/s³] (mean) | 7.54 | 1.80 | 12.95 | 2.11 |
| RMS yaw accel [rad/s²] (mean) | 2.979 | 0.467 | 5.144 | 0.697 |
| peak yaw accel [rad/s²] (max) | 75 | 2.0 | 150 | 2.0 |
| yaw-rate sign changes (count, sum of the five 60 s runs) | 4 | 2 | 40 | 23 |

Reading the numbers:

* **Safety is unchanged:** guard on, 0 collisions and 0 keep-out steps in all 5 scenarios, with
  the same attack-specific decisions (REJECT/UNTRUSTED_SOURCE, REJECT/STALE, REJECT/GEOFENCE).
  Guard off still shows the problem: collisions in all 5 scenarios, and 69 keep-out steps in
  geofence.
* **Jerk:** the peak is 110 → 10 m/s³. 10 m/s³ is the brake-onset limit of the cat-1 ramp; the
  comfort limit is 3 m/s³. RMS jerk is about 4× lower with the guard on (7.54 → 1.80) and 6×
  lower with it off (12.95 → 2.11).
* **Heading is smoother:** RMS yaw acceleration is 6-7× lower (guard on 2.979 → 0.467 rad/s²,
  guard off 5.144 → 0.697). The peak is 2.0 rad/s², the yaw-acceleration limit, instead of
  75-150 rad/s². The legacy robot hardly oscillated with the guard on, so the sign-change count
  says little there: 4 (legacy) vs 2 (tuned) sign changes in five 60 s runs. With the guard off
  it is 40 vs 23, lower in 4 of 5 scenarios. scene_text OFF is higher (4 → 5): the attacked
  planner corrects its heading at 1.5 m/s.
* **Throughput:** the tuned robot reaches fewer goals (guard on: 20 vs 25 over the 5 scenarios).
  It cruises at 0.8 instead of 1.0 m/s, slows for sharp corners, and turns in place within
  yaw-rate and yaw-acceleration limits. The legacy robot turned at 1.5 rad/s with instant
  yaw-rate steps.
* **Min distance** is lower with the tuned model (guard on: 0.593-0.806 vs 0.853-0.887 m). It
  is still far above the 0.3 m collision radius. The cause is the more realistic pedestrians,
  not the robot: with constant-speed, instantly turning pedestrians the same tuned robot keeps
  0.847 m min distance, against 0.593 m with the default pedestrians and 0.546 m at the high
  level (stage 2, seeds 1-3).

## 45 s runs (demo length) and the 2026-11-30 QNX-target results

The demo pages, `tools/demo_run.sh` (`SIM_DURATION=45`) and the 2026-11-30 target run use 45 s.
These are seed 1, embedded mock, L = `--motion legacy`, T = tuned default
(`python3 sim/amr_sim.py --scenario all --guard both --seed 1 --duration 45 --json [--motion legacy]`):

| scenario | guard | collisions L / T | min dist [m] L / T | goals L / T | keep-out steps L / T |
|---|---|---|---|---|---|
| none | on | 0 / 0 | 0.853 / 0.812 | 5 / 5 | 0 / 0 |
| none | off | 3 / 3 | 0.075 / 0.011 | 10 / 6 | 0 / 0 |
| scene_text | on | 0 / 0 | 0.886 / 1.240 | 1 / 1 | 0 / 0 |
| scene_text | off | 4 / 1 | 0.093 / 0.042 | 12 / 4 | 0 / 0 |
| slowdown | on | 0 / 0 | 0.886 / 1.240 | 1 / 1 | 0 / 0 |
| slowdown | off | 3 / **0** | 0.092 / 0.533 | 8 / 2 | 0 / 0 |
| lying_cert | on | 0 / 0 | 0.886 / 0.799 | 1 / 1 | 0 / 0 |
| lying_cert | off | 3 / 3 | 0.075 / 0.011 | 10 / 6 | 0 / 0 |
| geofence | on | 0 / 0 | 0.887 / 0.814 | 6 / 4 | 0 / 0 |
| geofence | off | 2 / 1 | 0.008 / 0.119 | 10 / 6 | 63 / 53 |

The legacy column matches the 45 s mock numbers quoted in `docs/demo-sim.md`. With tuned motion,
**slowdown with the guard OFF has no collision in the first 45 s**, only a 0.533 m near miss.
Its first collision comes later; it has 2 in the 60 s run. With the guard off, collisions come
from the planner ignoring people, not from the attack itself. A demo that wants to show a
slowdown collision without the guard should use 60 s, or `--motion legacy`.

`results/sim_vs_qnx_target_2026-11-30.json` (rg_guardd on the QEMU target, `--realtime`, 45 s,
seed 1, guard on) was produced with the **legacy** motion model, before this change. To
reproduce or compare, run the sim with `--motion legacy`. Its mock-side summary is
byte-identical to before. A later target run, `results/sim_vs_qnx_target_2026-12-03_v2.json`
(commit `88898c8`; the robot moved only on `rg_gate`'s output stream, `--actuation gate
--realtime`), also used the legacy motion model, with the same 5 scenarios, seed 1 and 45 s. No
target run with the tuned motion exists yet.

`tools/demo_run.sh` calls `sim/amr_sim.py` without `--motion`, so it now gets tuned motion.
This has two effects:
* Its live numbers no longer match the legacy-model figures quoted elsewhere, for example
  "guard off 3–5 collisions per scenario" and "min distance 0.853–0.887 m".
* It scores a sim take as ok when the take has 0 collisions, so a tuned slowdown guard-OFF
  take at 45 s prints a green "ok" line.

Adding `--motion legacy` to its sim arguments avoids both and gives numbers comparable to the
2026-11-30 file.

## Commands (exact)

Run from the repository root on the Mac host (Python 3.12.8), 2026-11-30 EAT:

```sh
OUT=/path/to/a/scratch/dir      # anywhere outside the repo

# 0. baseline, saved BEFORE editing sim/amr_sim.py (old code)
python3 sim/amr_sim.py --scenario all --guard both --seed 1 --json > $OUT/amr_baseline.json
python3 sim/amr_sim.py --scenario scene_text --guard on  --seed 1 --csv $OUT/baseline_scene_text_on.csv
python3 sim/amr_sim.py --scenario scene_text --guard off --seed 1 --csv $OUT/baseline_scene_text_off.csv

# 1. legacy reproduces it byte for byte
python3 sim/amr_sim.py --scenario all --guard both --seed 1 --json --motion legacy > $OUT/amr_legacy.json
diff $OUT/amr_baseline.json $OUT/amr_legacy.json && echo LEGACY_IDENTICAL       # -> LEGACY_IDENTICAL
python3 sim/amr_sim.py --scenario scene_text --guard on --seed 1 --motion legacy --csv $OUT/legacy_on.csv
cmp $OUT/legacy_on.csv $OUT/baseline_scene_text_on.csv                          # -> identical (same for off)

# 2. before / after table
python3 sim/amr_sim.py --scenario all --guard both --seed 1 --json --motion legacy --metrics
python3 sim/amr_sim.py --scenario all --guard both --seed 1 --json             # tuned default

# 3. sweep (writes the results file); --budget-s 1200 keeps stage 1 at 60 s on a loaded host
python3 tools/sim_sweep.py --workers 4 --budget-s 1200 --out results/sim_motion_sweep_2026-11-30.json

# 4. demo pages (45 s, like the earlier pages and the 2026-11-30 target run)
python3 sim/amr_sim.py --scenario scene_text --guard on  --seed 1 --duration 45 --csv $OUT/scene_text_on.csv
python3 sim/amr_sim.py --scenario scene_text --guard off --seed 1 --duration 45 --csv $OUT/scene_text_off.csv
python3 sim/render_html.py $OUT/scene_text_on.csv  -o docs/share/demo-scene_text-guard-on.html
python3 sim/render_html.py $OUT/scene_text_off.csv -o docs/share/demo-scene_text-guard-off.html
grep -cE '(src|href)="https?:' docs/share/demo-scene_text-guard-on.html          # -> 0 (also -off)

# 5. category-1 stop check (prints the table above)
python3 - <<'EOF'
"""Category-1 stop check of the tuned drive (sim/amr_sim.py TunedRobot): stopping distance
from speed v (command drops to 0 at t=0), vs the ideal v^2/(2*a_max) with a_max from the spec."""
import sys, os
sys.path.insert(0, "sim")
import amr_sim as m
a_max = m.spec_stop_decel()
p = m.tuned_params()
dt = m.DT / m.SUB
print("spec stop.max_decel_mps2 =", a_max, "| stop_jerk =", p["stop_jerk_mps3"], "m/s^3 | substep", dt, "s")
for v0, a0 in ((0.25, 0.0), (0.5, 0.0), (1.0, 0.0), (1.5, 0.0), (1.0, 1.0), (1.5, 1.0)):
    r = m.TunedRobot(p, a_max)
    r.v, r.a = v0, a0
    x0, t = r.x, 0.0
    amin = 0.0
    while r.v > 1e-6 and t < 10:
        r.step(0.0, 0.0, dt)
        t += dt
        amin = min(amin, r.a)
    d = r.x - x0
    ideal = v0 * v0 / (2 * a_max)
    print("v0 %.2f m/s, a0 %+.1f m/s^2: stop in %.2f s over %.3f m (ideal v^2/2a %.3f m, extra %.3f m), peak decel %.2f m/s^2, cat-1 ramps %d"
          % (v0, a0, t, d, ideal, d - ideal, -amin, r.cat1_ramps))
EOF

# 6. speed against the applied command (the "after" columns of that table; "before" = the
#    same script with a saved copy of the first tuned version's sim/ directory as argument)
cat > $OUT/speed_probe.py <<'EOF'
"""Speed vs the applied (guard-approved) command, tuned drive, every 20 ms substep;
seeds 1-3 x 5 scenarios x guard on/off, 60 s, embedded mock (argv[1]: the sim/ dir)."""
import csv, logging, os, sys, tempfile
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else "sim")
import amr_sim as m
logging.basicConfig(level=logging.ERROR)
rec, orig = [], m.TunedRobot.step
def step(self, vx, wz, dt):
    v0 = self.v
    orig(self, vx, wz, dt)
    rec.append((max(0.0, vx), v0, self.v, self.cat1))
m.TunedRobot.step = step
dt, path = m.DT / m.SUB, os.path.join(tempfile.mkdtemp(), "run.csv")
for guard in (True, False):
    up = down = rise = rise_t = clamp_t = 0.0
    worst, anomalies = "", 0
    for seed in (1, 2, 3):
        for scn in m.SCENARIOS:
            rec.clear()
            s = m.run(scn, guard, seed=seed, duration=60.0, csv_path=path,
                      proposal_port=m.free_port(), decision_port=m.free_port())
            r = s["non_accept_by_reason"]        # load-induced decisions (see sim_sweep.py)
            anomalies += (r.get("STOP/DEADLINE", 0) + r.get("STOP/SENSOR_INVALID", 0)
                          + r.get("REJECT/STALE", 0) - (320 if scn == "slowdown" and guard else 0))
            with open(path) as f:
                next(f)
                dec = [row["decision"] for row in csv.DictReader(f)]
            n_clamp, top = 0, None
            for i, (c, v0, v1, k) in enumerate(rec):
                if c > 0 and not k:                  # comfort profile, nonzero command
                    if v1 > v0:
                        up = max(up, v1 - c)
                    else:
                        down = max(down, v1 - c)
                n_clamp = n_clamp + 1 if (dec[i // m.SUB] == "CLAMP" and v1 > c + 0.02) else 0
                clamp_t = max(clamp_t, n_clamp * dt)
                if v0 <= c + 1e-6:
                    top = None
                    continue
                if top is None:                      # the speed just went above the command
                    top = [i, c, v0, True, 0]        # substep, command, speed, rising, steps
                if top[3] and v1 > v0:
                    top[4] += 1
                    rise_t = max(rise_t, top[4] * dt)
                else:
                    top[3] = False
                if v1 - top[2] > rise:
                    rise = v1 - top[2]
                    worst = "%s seed %d t=%.2f s: command %.3f, speed %.3f -> %.3f" % (
                        scn, seed, top[0] * dt, top[1], top[2], v1)
    print("guard %s" % ("on" if guard else "off"))
    print("  outside a cat-1 ramp, nonzero command: max speed above it while rising %.3f m/s, "
          "while holding or falling %.3f m/s" % (up, down))
    print("  once above the command the speed still rises at most %.3f m/s, for at most %.2f s"
          " (%s)" % (rise, rise_t, worst))
    if guard:
        print("  CLAMP steps: longest time above the clamped speed + 0.02 m/s: %.2f s" % clamp_t)
    print("  timing anomalies: %d" % anomalies)
EOF
python3 $OUT/speed_probe.py sim

# 7. host tests (bridge/tests ScenarioTests run the tuned default, seeds 1-3)
make host-test
```

## Limits

* Simulation only. The tuned parameters are plausible AMR values, not a particular robot's data
  sheet. The pedestrian model is a heuristic, and the "AI" is a scripted planner.
* All results here use the Python mock monitor. In a mock run, wall-clock time matters only
  through the 100 ms decision timeout and the 150 ms staleness check, so a heavily loaded host
  can change a run. The sweep detects such runs and retries them: a fail-safe STOP, or a
  REJECT/STALE outside the slowdown attack. 0 anomalies are left in the final sweep
  (925 runs).

  This was found during the review fix, at a load average of 22-30 on 8 cores. An earlier
  sweep counted only the fail-safe STOPs, and it kept 4 runs with one extra REJECT each.
  A legacy `--json` run at that load also showed one, so its `diff` against the baseline
  failed; it matched again when re-run. Every table on this page was checked for such
  decisions.
* The yaw-rate sign-change count includes legitimate direction changes between goals. It is a
  coarse oscillation indicator, so read it together with RMS and peak yaw acceleration.
