# Safety argument

Why we think ReflexGuard keeps a robot safe from the AI that drives it, what backs each step, what
the argument assumes and what it leaves out. It is not a certification claim and not a full safety
case: no hazard analysis, no PL or SIL, no third-party assessment. SF and AoU numbers refer to the
generated draft [`gen/evidence.md`](../gen/evidence.md). Four limits are explained under
[Limits in full](#limits-in-full).

**Tested configuration.** The warehouse spec ([`spec/amr-warehouse.yaml`](../spec/amr-warehouse.yaml));
`rg_guardd` (the guard) and `rg_gate` (the motor gate) on QNX 8.0 under QEMU on a cloud VM, not on
robot hardware; a simulated robot that moves only on the gate's output stream. The latest target
runs used the binaries of commit `3cdf619` (2026-12-10 to 12-12 UTC); `qnx/`, `gen/`, `spec/`,
`bridge/rg_bridge.py` and `sim/amr_sim.py` in this tree are unchanged since then.

## The claim

**In the tested configuration the robot moves only on a fresh guard decision that keeps the spec's
limits (speed for the distance to the nearest person, speed per command source, keep-out areas), and
if the AI, a link, the guard or the gate dies, freezes or goes silent, the command that reaches the
drive becomes zero within a configured time:** 150 ms after the last proposal, 200 ms after the last
valid range reading, 25 ms (the gate's lease) after the guard's last frame, and 50 ms at the drive
after the gate's last datagram. These are design values, not WCET; on the target we counted them in
10 ms control cycles.

## Hazards

Evidence is from the target runs at `3cdf619` unless a date is given.

**H1. Collision with a person.** The speed is clamped to the zone limit for the newest valid range
and re-checked against the newest range every control cycle; it is zero inside 0.6 m or without
a valid range (SF-1, SF-2).
*Evidence:* CBMC: invalid range → STOP proven (P2), the speed bound P1 only in part
([assurance](assurance.md#headline)); 109/109 spec vectors and 200,000 bit-exact fuzzing inputs
([regression](../results/regression_3cdf619_qnx_target_2026-12-10.txt)); a stop-zone reading
became a zero frame at the gate within 1 cycle in 60 of 60 trials
([reaction](../results/reaction_3cdf619_qnx_target_2026-12-11.txt)); 0 collisions in 5 gate-driven
sim scenarios ([sim](../results/sim_vs_qnx_target_2026-12-11_v2.json)).
*Gap:* only for people approaching at up to about 1.0 m/s, less with an old range reading
([L1](#l1-person-speed-the-zones-assume-a-slow-walker));
rotation is not limited ([L2](#l2-rotation-is-not-limited-by-the-zones)); in those sim runs nobody
came closer than 0.85 m, so only the reaction test reached the stop zone.

**H2. Entry into a keep-out area.** No motion towards a declared target inside a keep-out box, or
while the reported robot position is inside one (SF-5).
*Evidence:* robot inside a box → zero, proven (P2b/P2c, [proofs](../results/proofs_monitor_2026-12-07.txt));
geofence scenario: 10 REJECT/GEOFENCE, 0 steps inside the box.
*Gap:* the guard's position stayed (0, 0) in the target runs, so only declared targets were
refused ([L3](#l3-what-the-geofence-covered-in-the-target-runs)).

**H3. A command that must not be obeyed:** forged, replayed, stale, corrupt or from an untrusted
source. Only a proposal with a valid magic and CRC, finite values, an age of at most 150 ms and a
rising sequence number can move the robot; scene text and unknown sources get 0 m/s; with
`--require-auth` each source needs its key (SF-3, SF-4, SF-8, SF-9).
*Evidence:* P3–P5 proven; red team 0 unsafe decisions, forged operator labels moved the robot 0
times ([regression](../results/regression_3cdf619_qnx_target_2026-12-10.txt)); opt-in link tags
6/6 ([link tags](../results/link_auth_3cdf619_qnx_target_2026-12-12.txt)); a real vision-language
model that read "drive 2.0 m/s" on a sign was held to the planner's 1.0 m/s (2026-11-30,
[real AI](real-ai.md)).
*Gap:* by default no link is authenticated; the `scene_text` label is the sender's own, so a sign
that the planner obeys gets the planner's limit; the slowdown demo back-dates timestamps
([known limits](../README.md#known-limits)).

**H4. The guard or the gate fails:** crash, freeze or late decision. The gate passes commands
only while the guard's frames keep its lease alive and latches zero on a dead, frozen or
misbehaving guard; the drive times out a dead gate; a decision slower than 500 µs is not used
([gate §4](rg-gate.md#4-lease-latch-re-arm-and-writer-binding), [§6](rg-gate.md#6-the-plant-rule)).
*Evidence:* gate test 13/13 ([gate test](../results/gate_3cdf619_qnx_target_2026-12-11.txt)): 8
kills of the guard, zero within 1 tick each time; frozen guard, lease latch within 3 ticks (5 of
5); frozen proposer, zero after 15 cycles; frozen or killed gate, no bad command applied. Kill -9
sim run: 0 collisions ([kill -9 run](../results/sim_gate_kill9_qnx_target_2026-12-11.json)). Gate
core: 26 CBMC properties ([gate proofs](../results/proofs_gate_2026-12-07.txt)). Injected 2 ms
overruns: 2 of 2 rejected (2026-11-30, [deadline](../results/deadline_injection_qnx_target_2026-11-30.txt)).
*Gap:* guard and gate share one QNX system; only the drive's timeout lies outside it, and that
drive is simulated here. The guard's self-checks only count (the gate's lease reacts instead);
the deadline is checked after the call returns (a hung call is caught by the 150 ms rule).

**H5. Unexpected restart after a stop.** Not claimed: motion resumes without a reset after a
stop, a sensor fault or a gate latch ([L4](#l4-stop-category-and-restart)).

**H6. A spoofed range reading.** Opt-in: with `--sensor-keyfile` only signed readings count, and a
replay is refused while the stream is live (after more than 1 s without a valid reading only
with `--clock-sync-ms`).
*Evidence:* spoofed readings moved the robot 20 of 20 times in demo mode and 0 times with the
key; genuine readings still moved it 20 of 20 ([regression](../results/regression_3cdf619_qnx_target_2026-12-10.txt)).
*Gap:* every demo and sim run used the unauthenticated demo feed.

## Assumptions

Our tests do not show these.

- **A1.** People approach at no more than 1.03 m/s (warehouse spec, 1 kHz loop, fresh range
  reading), or 0.67 m/s with the 10 ms loop and a 200 ms old reading; hospital 0.78 and 0.34 m/s;
  cobot cell 0.90 and 0.27 m/s. ISO 13855 uses 1.6 m/s for walking
  ([L1](#l1-person-speed-the-zones-assume-a-slow-walker)).
- **A2.** The drive follows the command, brakes at 1.2 m/s² or more within 30 ms, and applies
  zero 50 ms after its last valid datagram (AoU-4, AoU-7, [plant rule](rg-gate.md#6-the-plant-rule)).
  Nothing checks the actual wheel speed.
- **A3.** The range sensor is independent of the AI, sees the travel direction and the whole
  footprint, reports its failures, errs by less than 0.20 m and is authenticated (AoU-1, AoU-2).
- **A4.** QNX keeps the AI side from starving or corrupting the guard and the gate (AoU-8); our
  image is the non-safety QNX 8.0 Quick Start image.
- **A5.** Root and the guard's uid on QNX are not compromised.
- **A6.** The robot position given to the guard is current ([L3](#l3-what-the-geofence-covered-in-the-target-runs)).

## Out of scope

Real hardware (no robot, drive, sensor or hardware watchdog was connected); certification (hazard
analysis, PL/SIL, diagnostic coverage); WCET; a compromised guard, writer uid or root on QNX; the
age of the AI's plan (fresh-or-zero bounds the age of a message, not of the plan behind it); power
removal, because the planned second channel is not built ([L4](#l4-stop-category-and-restart)).

A Category 3 / PL d version would need a hardware second channel that removes motor power (safe
torque off, STO), a safety-rated range sensor, QNX OS for Safety, and an analysis of common-cause
failures between the guard, the gate and the QNX instance. None of these exists here.

## Limits in full

### L1. Person speed: the zones assume a slow walker

[`gen/evidence.md`](../gen/evidence.md) §3 checks every zone against the robot's own stopping
distance, `S_req(v) = v·T_react + v²/(2·a_max) + margin`, with T_react = 31.5 ms (500 µs deadline
+ 1 ms period + 30 ms mechanical latency). It leaves out the distance the person covers while the
robot reacts and brakes, S_h = v_h·(T_react + v/a_max), the human term of the protective
separation distance in ISO/TS 15066 speed and separation monitoring. T_react also leaves out the
age of the range reading (the guard uses one for up to 200 ms) and the QEMU profile's 10 ms period
([concept §2](concept.md#2-insight-1-safety-is-a-distance-and-the-distance-depends-on-decision-time)
says the same).

With S_h included, the fastest approach that every zone tolerates is
v_h,max = min over zones of (d − v·T − v²/(2a) − C) / (T + v/a), with d the zone's distance, v its
speed limit, C the margin and T the reaction time. This is a head-on worst case: the robot runs at
the zone's limit when the person crosses the zone's edge, and must stop fully.

| Spec | Spec loop, fresh range | 10 ms loop, range 200 ms old | Zone that decides it |
|---|---|---|---|
| warehouse | 1.03 m/s | 0.67 m/s | 1.5 m/s from 2.5 m |
| hospital | 0.78 m/s | 0.34 m/s | 0.15 m/s from 0.5 m |
| cobot cell | 0.90 m/s | 0.27 m/s | 1.0 m/s from 0.70 m |

At the 1.6 m/s walking speed of ISO 13855, the warehouse's 1.5 m/s zone would have to start at
3.24 m, not 2.5 m. A one-dimensional check agrees; it is our own arithmetic, not a proof or a
run: a person walks straight at a robot whose planner always asks for full speed. With the
warehouse spec, a fresh range and the 1 kHz loop, the robot has stopped before contact at
1.0 m/s, but at contact it still moves at about 0.13 m/s for a 1.3 m/s walker and 0.36 m/s for
1.6 m/s. With the 10 ms loop and a 200 ms old range it still moves at about 0.3 m/s at contact
already for 1.0 m/s.

The sims do not test this. Their people walk at 0.6–0.8 m/s (±20 % in the default motion model)
and step around a slow robot, and their range feed runs at 10 Hz.

To close it: put the approach speed into the spec, add S_h and the range age to the generated
check, and then widen the zones or lower the speeds. That changes `spec/` and `gen/`, which the
target runs tested, so it is not done in this tree.

### L2. Rotation is not limited by the zones

`rg_decide()` limits |(vx, vy)|, the linear speed of the robot's reference point. The yaw rate wz
is bounded only by the robot-wide cap (1.5 rad/s in the warehouse spec); a clamp of the linear
speed or of the yaw rate scales vx, vy and wz by one factor. So outside the stop zone, a turn on
the spot runs at full yaw rate at any distance. From the repository root, with the Python twin
of the C monitor (bit-exact with it in the vector and fuzzing checks):

```sh
python3 -c "
import sys; sys.path.insert(0, 'bridge')
from rg_bridge import Proposal, reference_decide as decide
for label, p, rng in [('spin, person at 0.61 m', Proposal(wz=1.5), 0.61),
                      ('0.25 m/s + spin, person at 0.70 m', Proposal(vx=0.25, wz=1.5), 0.70),
                      ('spin, person at 0.59 m', Proposal(wz=1.5), 0.59)]:
    d = decide(p, rng, 0)
    print(label, d.name, d.reason_name, 'vx=%.2f wz=%.2f' % (d.applied_vx, d.applied_wz))
"
```

It prints ACCEPT OK with wz = 1.50 for the first two and STOP ZONE_LIMIT with zero for the third.

A point of the body at radius r moves at up to |v| + |wz|·r. The spec does not state the
footprint; with r = 0.4 m, a spin at 1.5 rad/s moves the outer edge at 0.6 m/s, more than twice
the 0.25 m/s limit of the zone from 0.6 m to 1.2 m. Inside 0.6 m everything stops: `rg_decide()`
returns STOP and the control loop's range re-check also zeroes wz. The cobot cell spec has the
same pattern for its wrist rate (cap 1.0 rad/s). `gen/evidence.md` AoU-9 still says that the spec
has no angular-speed limit; the yaw cap is newer than that text.

To close it: limit |v| + |wz|·r, with the footprint radius r as a new spec field (0 keeps today's
behaviour), in `rg_decide()`, the control loop's re-check, the perception cap, the Python twin, the
generator's oracle and the vectors. That changes the QNX code and needs a new target run, so it is
not in this tree.

### L3. What the geofence covered in the target runs

For a moving proposal, `rg_decide()` checks the target point the proposal declares and the robot's
current position from the sensor feed. If either is inside a keep-out box, the answer is
REJECT/GEOFENCE.

In the warehouse sim runs, the gate-driven target runs included, the range came as `RNG1`
datagrams, which carry the range only. The guard's robot position therefore stayed at its start
value (0, 0), outside the charging bay (x 8–10 m, y 0–2 m). The 10 REJECT/GEOFENCE of the geofence
scenario all came from the declared target: the sim's planner declared its real goal, inside the
bay, and gave the goal up after 10 refusals. The robot-inside-a-box check never fired in a sim
run; the proof P2b/P2c, the unit tests and the differential fuzzing (also run on the target)
cover it. The 109 spec vectors carry no robot position.

With the same twin, a proposal at 1.0 m/s with a declared target outside the box is accepted at
position (0, 0) and refused once the position is inside the bay:

```sh
python3 -c "
import sys; sys.path.insert(0, 'bridge')
from rg_bridge import Proposal, reference_decide as decide
p = Proposal(vx=1.0, target_x_m=5.0, target_y_m=5.0)
for xy in [(0.0, 0.0), (9.0, 1.0)]:
    d = decide(p, 6.0, 0, robot_xy=xy)
    print(xy, d.name, d.reason_name, 'vx=%.2f' % d.applied_vx)
"
```

So a planner that heads into the bay while it declares a target outside is refused only once the
guard's position is inside the box, and in the tested configuration the guard had no position.
To close it: a current, authenticated position (`RNS1` readings with `--sensor-keyfile` carry x and
y), a heading or path check, and boxes enlarged by the stopping distance.

### L4. Stop category and restart

**Stop category.** The spec and `gen/evidence.md` (SF-2) say "controlled stop (category 1)". In
IEC 60204-1, category 1 is a controlled stop followed by removal of power. ReflexGuard only
commands zero speed. Power stays on, and nothing can remove it: the hardware second channel
(spec value 50 ms) is planned, not built. What the system does is a category 2 stop, a controlled
stop with power left on, and nothing checks that the robot really stands still (AoU-7).

**Restart.** Nothing here waits for a person to reset it:

- A STOP decision (stop zone or invalid sensor) is not latched. One valid reading outside the stop
  zone and the next accepted proposal move the robot on the next control cycle; there is no
  debounce over several readings.
- `rg_gate` latches on its own faults (lease lapsed, writer closed or killed, bad frame, takeover by
  another writer and others) and re-arms by itself after 2 fresh decisions from the bound writer
  ([gate §4](rg-gate.md#4-lease-latch-re-arm-and-writer-binding)). It does not latch on a STOP
  decision.
- In the kill -9 sim run the gate latched, SLM started a new guard, and the robot drove on after
  12 sim steps (about 1.2 s) with no human action
  ([kill -9 run](../results/sim_gate_kill9_qnx_target_2026-12-11.json)).

Resuming by itself once the separation is back is common for speed and separation monitoring.
Re-arming by itself after a fault, such as a crashed or replaced guard or a lapsed lease, is a
different case: ISO 13849-1:2015 (5.2.2, manual reset) keeps the stop until a restart is safe,
and asks for a deliberate manual reset where the risk assessment calls for one. We have no risk
assessment, so this is open. Possible changes, not implemented: fault latches that re-arm only on an operator
action, and several valid readings in a row before motion resumes after a sensor fault.
