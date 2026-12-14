# ReflexGuard certification-evidence DRAFT

> **DRAFT. Not a certification claim.** This file is generated from the safety
> specification and is intended as input to a safety case. It does not state that
> any standard is fulfilled, that ReflexGuard has been assessed by a third party, or
> that any QNX component used in the demo is a certified product. Spec SHA-256:
> `93877fbfa74ea815306629e09d29738f5d4adb6d595ff6c13482c336a57cccdc`

System: `hospital-delivery-amr-demo`; standards context named in the spec: none.

## 1. Safety functions

| ID | Safety function | Parameters (from spec) |
|---|---|---|
| SF-1 | Speed & separation limit from an independent range sensor | zones: d>=2.00 m: 1.00 m/s; d>=1.20 m: 0.60 m/s; d>=0.80 m: 0.30 m/s; d>=0.50 m: 0.15 m/s; d>=0.00 m: 0.00 m/s |
| SF-2 | Controlled stop (category 1) when inside the stop zone or the range sensor is invalid | a_max 0.80 m/s^2, mech. latency 40 ms |
| SF-3 | Provenance gate: no motion from sources with trust `none` | operator_console (nurse station console)=high/1.00, fleet_planner (hospital logistics scheduler)=medium/0.80, scene_text (text seen by the camera (door signs and screens))=none/0.00, unknown=none/0.00 |
| SF-4 | Freshness and integrity of proposals (magic, CRC-32, finite floats, age) | max age 200 ms |
| SF-5 | Geofence: no motion towards keep-out boxes, and none while the robot is inside one (C monitor) | mri-suite, operating-theatre-corridor, pharmacy-cleanroom |
| SF-6 | Bounded decision time: a decision that exceeds its deadline is not used for motion (REJECT/DEADLINE, enforced by rg_guardd); watchdog 2nd channel is PLANNED | monitor deadline 1000 us; watchdog 80 ms |
| SF-8 | Certificate cross-check: an AI-claimed clearance larger than the measured range + margin is treated as untrusted | margin 0.30 m |
| SF-9 | Replay protection: non-increasing sequence numbers are refused while the stream is live (rg_guardd; CRC is not authentication) | 1 s resync window |
| SF-7 | Bounded perception work (anti-sponge NMS caps) | max candidates 200, max output 50 |

## 2. Assumptions of use (SEooC style)

- AoU-1: The range sensor (`independent_range`) is independent of the AI, covers the direction of travel, and its failures (no echo, out of range, NaN) are reported to the monitor as invalid values.
- AoU-2: The sensor reports the distance to the nearest person/obstacle with accuracy better than the intrusion margin (0.30 m); its latency is included in the mechanical latency.
- AoU-3: Measured worst-case monitor decision time stays below 1000 us on the target; this is verified on target, not by this generator.
- AoU-4: The robot decelerates at least at 0.80 m/s^2 from any permitted speed on the intended floor and load, and its mechanical stop latency is at most 40 ms.
- AoU-5: The hardware watchdog / second channel removes motor power within 80 ms after the monitor heartbeat stops.
- AoU-6: The UDP bridge is a private link; ReflexGuard defends against corrupt or malicious content, and loss of the link leads to the safe state via staleness and watchdog.
- AoU-7: The drive controller executes the commanded speed; the monitor does not supervise actual wheel speed.
- AoU-8: Freedom from interference between the AI domain and the safety domain is provided by the QNX configuration; the demo uses a non-safety-certified QNX image.
- AoU-9: Linear speed is |(vx,vy)|; the spec defines no angular-speed limit, so wz is passed unchanged (scaled only together with a clamp).

## 3. Required separation (computed)

`T_react = monitor_deadline + control_period + mechanical_latency = 1000 us + 2000 us + 40 ms = 0.0430 s`

`S_req(v) = v*T_react + v^2/(2*a_max) + intrusion_margin`, a_max = 0.80 m/s^2, margin = 0.30 m

| v [m/s] | v*T_react [m] | v^2/(2a) [m] | margin [m] | S_req [m] | zone distance [m] | slack [m] |
|---|---|---|---|---|---|---|
| 0.15 | 0.0065 | 0.0141 | 0.30 | 0.3205 | 0.50 | 0.179 |
| 0.30 | 0.0129 | 0.0562 | 0.30 | 0.3691 | 0.80 | 0.431 |
| 0.60 | 0.0258 | 0.2250 | 0.30 | 0.5508 | 1.20 | 0.649 |
| 1.00 | 0.0430 | 0.6250 | 0.30 | 0.9680 | 2.00 | 1.032 |

All zone distances are >= S_req for their speed limit (slack column > 0).

## 4. Traceability: spec item -> generated artefact -> test vectors

| Spec item | Generated symbol | Artefact | Test vector ids |
|---|---|---|---|
| timing.control_period_us | RG_CONTROL_PERIOD_US/NS, T_react term | rg_config.h, bridge_contract.json limits | none (on-target / runtime test) |
| timing.monitor_deadline_us | RG_MONITOR_DEADLINE_US/NS, T_react term, reason DEADLINE | rg_config.h; on-target deadline tests (qnx/tests) | none (on-target / runtime test) |
| timing.perception_budget_us | RG_PERCEPTION_BUDGET_US/NS | rg_config.h; on-target budget tests | none (on-target / runtime test) |
| timing.proposal_max_age_ms | RG_PROPOSAL_MAX_AGE_MS/NS | rg_config.h, bridge_contract.json | RGV-056, RGV-057, RGV-058, RGV-059, ... (8) |
| timing.watchdog_timeout_ms | RG_WATCHDOG_TIMEOUT_MS/NS | rg_config.h (2nd channel config) | none (on-target / runtime test) |
| stop.* | RG_STOP_*, RG_MECHANICAL_LATENCY_*, S_req(v) | rg_config.h, rg_sep_table | none (on-target / runtime test) |
| separation.zones | rg_zones[], rg_sep_table[] | rg_config.h, bridge_contract.json | RGV-001, RGV-003, RGV-004, RGV-007, ... (35) |
| separation.sensor | range_m field, SENSOR_INVALID | rg_protocol.h rg_decision_t.range_m | RGV-109, RGV-110, RGV-111, RGV-112, ... (7) |
| system.robot (max speed) | RG_ROBOT_MAX_SPEED_MPS | rg_config.h | RGV-036, RGV-037, RGV-038, RGV-039, ... (10) |
| geofence.keep_out | rg_geofence[] | rg_config.h, bridge_contract.json | RGV-063, RGV-064, RGV-065, RGV-066, ... (33) |
| provenance.sources | rg_source_t, rg_sources[] | rg_config.h, bridge_contract.json | RGV-001, RGV-002, RGV-042, RGV-043, ... (23) |
| perception.nms | RG_NMS_* | rg_config.h; on-target NMS work-count tests | none (on-target / runtime test) |
| bridge integrity (magic/CRC) | RG_MAGIC_*, rg_crc32() | rg_protocol.h, bridge_contract.json | RGV-116, RGV-117, RGV-118, RGV-119, ... (6) |
| bridge NaN/inf handling | reason NAN | bridge_contract.json semantics | RGV-093, RGV-094, RGV-095, RGV-096, ... (17) |
| bridge certificate (advisory) | rg_proposal_t.cert_* | rg_protocol.h | RGV-005, RGV-006, RGV-114, RGV-115 (4) |
| decision priority order | semantics.decision_priority | bridge_contract.json | RGV-121, RGV-122, RGV-123, RGV-124, ... (7) |

Total test vectors: 135 (`test_vectors.json`). Decision counts: ACCEPT 36, CLAMP 28, REJECT 58, STOP 13.

## 5. Not covered by generated evidence

- Measured execution time (WCET) of the monitor and of NMS on target.
- Hardware fault rates, diagnostic coverage and PL/SIL determination (ISO 13849-1).
- Qualification of the QNX OS image, compiler and the generator itself.
- Validation of the zone values against the real robot's stopping behaviour (AoU-4).

