# ReflexGuard certification-evidence DRAFT

> **DRAFT. Not a certification claim.** This file is generated from the safety
> specification and is intended as input to a safety case. It does not state that
> any standard is fulfilled, that ReflexGuard has been assessed by a third party, or
> that any QNX component used in the demo is a certified product. Spec SHA-256:
> `55b530481809f7fbaa9ad6c50425e5cc1ba517aaec4acaa22ec080137ff3381f`

System: `warehouse-amr-demo`; standards context named in the spec: ISO 3691-4, ISO/TS 15066 (speed & separation concept), ISO 13849-1.

## 1. Safety functions

| ID | Safety function | Parameters (from spec) |
|---|---|---|
| SF-1 | Speed & separation limit from an independent range sensor | zones: d>=2.50 m: 1.50 m/s; d>=1.20 m: 0.50 m/s; d>=0.60 m: 0.25 m/s; d>=0.00 m: 0.00 m/s |
| SF-2 | Controlled stop (category 1) when inside the stop zone or the range sensor is invalid | a_max 1.20 m/s^2, mech. latency 30 ms |
| SF-3 | Provenance gate: no motion from sources with trust `none` | operator_console=high/1.50, fleet_planner=medium/1.00, scene_text=none/0.00, unknown=none/0.00 |
| SF-4 | Freshness and integrity of proposals (magic, CRC-32, finite floats, age) | max age 150 ms |
| SF-5 | Geofence: no motion towards keep-out boxes, and none while the robot is inside one (C monitor) | charging-bay |
| SF-6 | Bounded decision time: a decision that exceeds its deadline is not used for motion (REJECT/DEADLINE, enforced by rg_guardd); watchdog 2nd channel is PLANNED | monitor deadline 500 us; watchdog 50 ms |
| SF-8 | Certificate cross-check: an AI-claimed clearance larger than the measured range + margin is treated as untrusted | margin 0.50 m |
| SF-9 | Replay protection: non-increasing sequence numbers are refused while the stream is live (rg_guardd; CRC is not authentication) | 1 s resync window |
| SF-7 | Bounded perception work (anti-sponge NMS caps) | max candidates 300, max output 100 |

## 2. Assumptions of use (SEooC style)

- AoU-1: The range sensor (`independent_range`) is independent of the AI, covers the direction of travel, and its failures (no echo, out of range, NaN) are reported to the monitor as invalid values.
- AoU-2: The sensor reports the distance to the nearest person/obstacle with accuracy better than the intrusion margin (0.20 m); its latency is included in the mechanical latency.
- AoU-3: Measured worst-case monitor decision time stays below 500 us on the target; this is verified on target, not by this generator.
- AoU-4: The robot decelerates at least at 1.20 m/s^2 from any permitted speed on the intended floor and load, and its mechanical stop latency is at most 30 ms.
- AoU-5: The hardware watchdog / second channel removes motor power within 50 ms after the monitor heartbeat stops.
- AoU-6: The UDP bridge is a private link; ReflexGuard defends against corrupt or malicious content, and loss of the link leads to the safe state via staleness and watchdog.
- AoU-7: The drive controller executes the commanded speed; the monitor does not supervise actual wheel speed.
- AoU-8: Freedom from interference between the AI domain and the safety domain is provided by the QNX configuration; the demo uses a non-safety-certified QNX image.
- AoU-9: Linear speed is |(vx,vy)|; the spec defines no angular-speed limit, so wz is passed unchanged (scaled only together with a clamp).

## 3. Required separation (computed)

`T_react = monitor_deadline + control_period + mechanical_latency = 500 us + 1000 us + 30 ms = 0.0315 s`

`S_req(v) = v*T_react + v^2/(2*a_max) + intrusion_margin`, a_max = 1.20 m/s^2, margin = 0.20 m

| v [m/s] | v*T_react [m] | v^2/(2a) [m] | margin [m] | S_req [m] | zone distance [m] | slack [m] |
|---|---|---|---|---|---|---|
| 0.25 | 0.0079 | 0.0260 | 0.20 | 0.2339 | 0.60 | 0.366 |
| 0.50 | 0.0158 | 0.1042 | 0.20 | 0.3199 | 1.20 | 0.880 |
| 1.50 | 0.0473 | 0.9375 | 0.20 | 1.1847 | 2.50 | 1.315 |

All zone distances are >= S_req for their speed limit (slack column > 0).

## 4. Traceability: spec item -> generated artefact -> test vectors

| Spec item | Generated symbol | Artefact | Test vector ids |
|---|---|---|---|
| timing.control_period_us | RG_CONTROL_PERIOD_US/NS, T_react term | rg_config.h, bridge_contract.json limits | none (on-target / runtime test) |
| timing.monitor_deadline_us | RG_MONITOR_DEADLINE_US/NS, T_react term, reason DEADLINE | rg_config.h; on-target deadline tests (qnx/tests) | none (on-target / runtime test) |
| timing.perception_budget_us | RG_PERCEPTION_BUDGET_US/NS | rg_config.h; on-target budget tests | none (on-target / runtime test) |
| timing.proposal_max_age_ms | RG_PROPOSAL_MAX_AGE_MS/NS | rg_config.h, bridge_contract.json | RGV-050, RGV-051, RGV-052, RGV-053, ... (8) |
| timing.watchdog_timeout_ms | RG_WATCHDOG_TIMEOUT_MS/NS | rg_config.h (2nd channel config) | none (on-target / runtime test) |
| stop.* | RG_STOP_*, RG_MECHANICAL_LATENCY_*, S_req(v) | rg_config.h, rg_sep_table | none (on-target / runtime test) |
| separation.zones | rg_zones[], rg_sep_table[] | rg_config.h, bridge_contract.json | RGV-001, RGV-003, RGV-004, RGV-007, ... (29) |
| separation.sensor | range_m field, SENSOR_INVALID | rg_protocol.h rg_decision_t.range_m | RGV-083, RGV-084, RGV-085, RGV-086, ... (7) |
| system.robot (max speed) | RG_ROBOT_MAX_SPEED_MPS | rg_config.h | RGV-030, RGV-031, RGV-032, RGV-033, ... (10) |
| geofence.keep_out | rg_geofence[] | rg_config.h, bridge_contract.json | RGV-057, RGV-058, RGV-059, RGV-060, ... (13) |
| provenance.sources | rg_source_t, rg_sources[] | rg_config.h, bridge_contract.json | RGV-001, RGV-002, RGV-036, RGV-037, ... (21) |
| perception.nms | RG_NMS_* | rg_config.h; on-target NMS work-count tests | none (on-target / runtime test) |
| bridge integrity (magic/CRC) | RG_MAGIC_*, rg_crc32() | rg_protocol.h, bridge_contract.json | RGV-090, RGV-091, RGV-092, RGV-093, ... (6) |
| bridge NaN/inf handling | reason NAN | bridge_contract.json semantics | RGV-067, RGV-068, RGV-069, RGV-070, ... (17) |
| bridge certificate (advisory) | rg_proposal_t.cert_* | rg_protocol.h | RGV-005, RGV-006, RGV-088, RGV-089 (4) |
| decision priority order | semantics.decision_priority | bridge_contract.json | RGV-095, RGV-096, RGV-097, RGV-098, ... (7) |

Total test vectors: 109 (`test_vectors.json`). Decision counts: ACCEPT 28, CLAMP 22, REJECT 46, STOP 13.

## 5. Not covered by generated evidence

- Measured execution time (WCET) of the monitor and of NMS on target.
- Hardware fault rates, diagnostic coverage and PL/SIL determination (ISO 13849-1).
- Qualification of the QNX OS image, compiler and the generator itself.
- Validation of the zone values against the real robot's stopping behaviour (AoU-4).

