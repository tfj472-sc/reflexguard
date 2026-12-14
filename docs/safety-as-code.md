# Safety as Code

Each robot has one spec YAML as the single source of truth for its monitor limits.
`spec/amr-warehouse.yaml` is the demo spec; it is generated into `gen/`, which the C builds
use. `spec/hospital-amr.yaml` is a second example: `make spec-check-all` generates it into
`gen-specs/hospital-amr/` and checks it against the C monitor and the Python reference
monitor (135/135 each; see `docs/safety-as-code-examples.md`). `spec/cobot-cell.yaml` (the arm
sim's cell) is checked the same way: `make spec-check-all` generates it into
`gen-specs/cobot-cell/` and checks it against both monitors (109/109 each).

`tools/rgen.py` turns a spec into the monitor configuration (`rg_config.h`, which
`rg_guardd` and `vectors_cli` compile in through `qnx/src/rg_spec_adapter.c`), a description
of the wire format (`rg_protocol.h`, `bridge_contract.json`), the test vectors and draft
paperwork (`evidence.md`, `cost_report.md`). Only rgen's own tests compile or parse the
wire-format files: `rg_monitor.c` and `bridge/rg_bridge.py` keep their own codecs, and the
vectors exercise their proposal decoders through `proposal_hex`. `bridge/rg_bridge.py` reads
the YAML itself. Still set by hand: `rg_perceptd`'s NMS parameters and CPU budget (300 / 100
boxes, IoU 0.45, score 0.25; 40 ms), and `rg_guardd`'s control period (`--period-us`,
default 10 000 µs, not the spec's 1000 µs) and UDP ports (defaults 47800–47803; the
generated `rg_protocol.h` names only 47800 and 47801).

## Usage

```
python3 tools/rgen.py spec/amr-warehouse.yaml -o gen/
python3 -m unittest discover tools/tests
python3 -m unittest discover -s bridge/tests                     # bridge tests, incl. the Python reference monitor vs gen/test_vectors.json
python3 tools/check_vectors.py --python spec/amr-warehouse.yaml  # PYVECTORS n/n
make host-test       # gen + the unittest suites + C vectors (-DRG_USE_SPEC -Igen) + monitor_test + fuzz/mutation + NMS/auth/... tests + spec-check-all
make spec-check-all  # every spec in the Makefile list -> gen-specs/<name>/, C and Python vectors
make qnx             # QNX binaries (needs the QNX SDP 8.0 environment); rg_guardd configured from gen/rg_config.h
```

Requires Python 3 and PyYAML. Output is deterministic (no timestamps), so `gen/`
can be diffed and committed. The spec's SHA-256 ties the artefacts to the exact spec:
`RG_SPEC_SHA256` in `rg_config.h`, `spec_sha256` in `bridge_contract.json` and
`test_vectors.json`, and quoted in `evidence.md` and `cost_report.md`. `rg_protocol.h` does
not depend on the spec and gets the hash only through `#include "rg_config.h"`. `rg_guardd`
prints the first 12 hex digits at start.

## Outputs (`gen/`)

| File | Purpose |
|---|---|
| `rg_config.h` | C99 constants: timing, stop params, zone table (sorted by min_distance, descending), geofence boxes, source enum + limits, NMS caps, computed required separation |
| `rg_protocol.h` | Packed `rg_proposal_t` (64 B) / `rg_decision_t` (48 B), enums, ports, CRC-32, static size/offset asserts. Includes `rg_config.h` |
| `bridge_contract.json` | Machine-readable bridge layout (offsets, types, enums), spec limits and decision semantics (its `decision_priority` list does not yet include the certificate cross-check, the robot-position checks or the max_speed 0 case, and its CLAMP entry still says `+ eps`; the decision rules below follow `rg_decide()`) |
| `test_vectors.json` | 109 deterministic cases for `spec/amr-warehouse.yaml` (RGV-001..109, including the B1 tiny-velocity regressions RGV-102..105 and the F1 yaw-rate-cap cases RGV-106..109; ACCEPT 28, CLAMP 22, REJECT 46, STOP 13): hex proposal + range + age (+ `now_ns`) -> expected decision, reason, applied velocity. The count depends on the spec (`spec/hospital-amr.yaml`: 135, `spec/cobot-cell.yaml`: 109) |
| `evidence.md` | Evidence DRAFT for a safety case (deterministic templates, for human review; explicitly not a certification claim): safety functions SF-1..SF-9, assumptions of use, separation table with the S_req check, traceability spec -> artefact -> vector ids, and what it does not cover (WCET, PL/SIL, qualification of the QNX image, compiler and generator, validation of the zones on the real robot) |
| `cost_report.md` | Savings per unit and break-even QNX licence price |

## Required separation

```
T_react  = monitor_deadline + control_period + mechanical_latency
S_req(v) = v * T_react + v^2 / (2 * a_max) + intrusion_margin
```

The evidence file warns if a zone distance is smaller than S_req of its speed. For
`spec/amr-warehouse.yaml` there is no warning: with T_react = 31.5 ms, S_req is
0.234 / 0.320 / 1.185 m at 0.25 / 0.5 / 1.5 m/s, against zone distances of 0.6 / 1.2 / 2.5 m
(slack 0.366 / 0.880 / 1.315 m, `gen/evidence.md` §3).

## Decision rules (reference model `tools/rgen.py` `decide()`, same order as `qnx/src/rg_monitor.c` `rg_decide()`)

1. STOP: range invalid (NaN/inf/negative; in `rg_guardd` also never received or older than
   200 ms) -> SENSOR_INVALID; `rg_decide()` and `reference_decide()` also STOP with
   SENSOR_INVALID when the robot position is non-finite (B2; rgen's `decide()` has no robot
   position, so no static vector covers this; `qnx/tests/monitor_test.c` and CBMC P2b do);
   zone limit 0 -> ZONE_LIMIT
2. REJECT, in this order: bad magic -> BAD_MAGIC; bad CRC -> BAD_CRC; any non-finite
   float (velocity, target or certificate) -> NAN; stale (age > `proposal_max_age_ms`,
   150 ms; a negative age is stale too: rgen's model tests age < 0, and `vectors_cli.c` and
   `reference_decide()` map it to U32_MAX; `rg_guardd` measures age against the learned
   minimum clock offset: a stamp more than `proposal_max_age_ms` ahead of the clock relation
   that offset predicts is STALE, a smaller lead counts as 0) -> STALE; moving (any of vx, vy, wz nonzero,
   compared exactly since the B1 fix) from a source with trust `none` or `max_speed_mps` 0,
   or with a source id >= 4 -> UNTRUSTED_SOURCE; certificate flag set and `cert_min_sep_m` >
   range + 0.5 m -> UNTRUSTED_SOURCE; moving with the target inside a keep-out box ->
   GEOFENCE (the C monitor and its Python twin `bridge/rg_bridge.py` `reference_decide()`
   also reject when the robot's own position is inside a box; rgen's `decide()` has no robot
   position, so the vectors place the harness robot outside every box: (1, 5), or
   `harness_robot_xy` in `test_vectors.json`)
3. CLAMP: speed above min(robot max, zone limit, source limit); vx, vy, wz scaled together;
   reason on ties: ROBOT_MAX, then ZONE_LIMIT, then SOURCE_LIMIT
4. else ACCEPT

`rg_guardd` adds runtime-only rules. They are not in `decide()` or `rg_decide()`, so the
static vectors do not cover them. Before `rg_decide()`, the HMAC check (`--keyfile`,
`--require-auth`) gives a verified proposal the source its key is bound to. A tag that
fails verification, or under `--require-auth` a missing tag, makes the source `unknown`,
which can never move the robot. Only trusted packets update the learned clock offset and
the replay state. After `rg_decide()` (STOP is never overridden): a decision that took
longer than the decide deadline (spec `monitor_deadline_us`, 500 µs;
`--decide-deadline-us`) becomes REJECT/DEADLINE; a sequence number not greater than the
last accepted one of the same stream (one per key_id, one for unsigned packets) within 1 s
becomes REJECT/STALE (replay); and the perception link can only tighten ACCEPT/CLAMP
(`docs/perception-link.md`). The control loop applies only an ACCEPT/CLAMP decided at most
`proposal_max_age_ms` (150 ms) ago, and every cycle it re-bounds that command by the zone
limit of the newest range (zero if that range is invalid, never received or older than
200 ms). On the QNX target, deadline injection turned exactly the 2 delayed decisions of
an 18-case smoke run into REJECT/DEADLINE
(`results/deadline_injection_qnx_target_2026-11-30.txt`). With `--keyfile --require-auth`,
forged operator labels moved the robot 0 of 20 times (`results/auth_qnx_target_2026-11-30.txt`).

REJECT and STOP both apply zero velocity, and no safety-domain code starts a separate stop
for STOP: the decision carries 0, 0, 0 for both, and `rg_guardd`'s control loop commands
zero for anything other than a fresh ACCEPT/CLAMP (without `--gate` that command is not
output and the sims apply the decisions; with `--gate` it goes every cycle to `rg_gate`, which
passes it to the drive only while its 25 ms lease holds and does not latch on a STOP decision:
[`docs/rg-gate.md`](rg-gate.md)). The category-1 controlled stop is left to the drive. The
simulated drives brake at the spec's `stop.max_decel_mps2` when the applied command drops
(`sim/amr_sim.py` default `tuned` motion, `sim/arm_sim.py`), whatever the cause (STOP,
REJECT or a CLAMP to a slower zone).

Vectors come with `proposal_hex`, so the C monitor can be fed the raw bytes:
`tools/check_vectors.py` feeds all 109 to `qnx/tests/vectors_cli.c` built against `gen/`
(`-DRG_USE_SPEC -Igen`): VECTORS 109/109 on the host (`make host-test`) and 109/109 on the
QNX 8.0 target in QEMU (commit 88898c8,
`results/regression_88898c8_qnx_target_2026-12-03.txt`; earlier also on e77dc65 and 9109c79). With
`--python spec/amr-warehouse.yaml` it runs the same vectors through the Python twin of
`rg_decide()`, `bridge/rg_bridge.py` `reference_decide()`: PYVECTORS 109/109 (also checked
by `bridge/tests/test_vectors_python.py`). These are tests of our own code, not an
evaluation of QNX.

The C build uses the generated configuration. `make host-test` and `make qnx` compile the
monitor with `-DRG_USE_SPEC -Igen` and link `qnx/src/rg_spec_adapter.c`, so `vectors_cli`
and `rg_guardd` fill `rg_config_t` from `gen/rg_config.h` through `rg_config_from_spec()`
(zones, robot max, yaw-rate cap, max age, certificate margin, keep-out boxes, source
limits). `rg_guardd` also takes its decide deadline from `RG_MONITOR_DEADLINE_US` (500 µs;
`--decide-deadline-us` overrides it) and prints the spec hash at start
(`rg_guardd: config from spec sha256=bd6cf8ffcea0` on the QNX target,
`results/guardd_hardening_qnx_target_2026-11-30.txt`, recorded before F1 changed the spec;
the current hash starts `55b530481809`). `rg_config_demo()` in `qnx/src/rg_monitor.c`
remains as the hand-written fallback for builds without `RG_USE_SPEC` and as the
configuration of the CBMC proofs P1–P5 (`qnx/proofs/pv_any_valid_config.c` covers P2–P5
for every config that passes `rg_config_validate()`). `qnx/tests/monitor_test.c`, linked
with the adapter, checks field by field that it equals the generated one (it does not
compare the yaw-rate cap yet); `make host-test` runs it.

The separation table in `evidence.md` uses the spec's 1 kHz control period (T_react
31.5 ms). The QEMU demo runs `rg_guardd` at 10 ms (`--period-us`, default 10000); neither
`rgen.py` nor `rg_guardd` reads the spec's `profiles` block. For that profile T_react is
40.5 ms, and S_req at 1.5 m/s rises from 1.18 m to 1.20 m, still below the 2.5 m zone
(`docs/timing-design.md`).

## Protocol note

Proposal: 64 B. Bytes 48–59 (the former `reserved[12]`) carry the optional authentication:
u8 `key_id` @48, u8 `auth_flags` @49 (bit0 = tag present), u16 reserved @50 (must be 0),
and `tag[8]` @52–59, the first 8 bytes of HMAC-SHA256(key[key_id], bytes 0–51). Each key
vouches only for the source label it is provisioned for. An unsigned packet sends all 12
bytes as zero, and `rg_guardd --require-auth` treats it as source `unknown`
(`qnx/src/rg_auth.h`, `bridge/rg_bridge.py`, `docs/auth-integration.md`). The CRC-32 at 60
over bytes 0–59 provides transport integrity only, not authentication.
Decision: 48 B. Reserved: a u16 at bytes 18–19 and 4 bytes at 40–43, all sent as zero.
CRC-32 at 44 over bytes 0–43.
(An early brief said `reserved[16]` / `reserved2[8]`; that does not fit the fixed sizes, and
the generator, the C code and the bridge all use 12 / 4 for the sizes. The generated
`rg_protocol.h` and `bridge_contract.json` still declare the 12 proposal bytes as
`reserved[12]` (note: reserved, send zero), while `qnx/src/rg_auth.h` and
`bridge/rg_bridge.py` use them for key_id, auth_flags and the tag. That layout is defined
in `qnx/src/rg_auth.h` and `docs/auth-integration.md`.)
