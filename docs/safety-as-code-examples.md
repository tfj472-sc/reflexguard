# Safety as Code: three example domains

`tools/rgen.py` is not a warehouse script. The same generator, the same C monitor
(`qnx/src/rg_monitor.c`) and the same Python reference monitor
(`bridge/rg_bridge.reference_decide`) take two further, different robots (a hospital
delivery AMR and a robot-arm cell, the cobot of `sim/arm_sim.py`) from one YAML file each
to a checked configuration, with no code change.

All numbers below are counts printed by our own tools on the Mac host (2026-11-30, after
the F1 yaw-rate cap: 109 / 135 / 109 vectors).
The spec values are illustrative design inputs for simulated robots, not measured
properties of real ones, and none of the three specs claims compliance with any standard.

## Side by side

| | Warehouse AMR | Hospital delivery AMR | Cobot cell (robot arm) |
|---|---|---|---|
| Spec | `spec/amr-warehouse.yaml` | `spec/hospital-amr.yaml` | `spec/cobot-cell.yaml` |
| Generated into | `gen/` and `gen-specs/amr-warehouse/` (identical, `diff -r` empty) | `gen-specs/hospital-amr/` | `gen-specs/cobot-cell/` |
| Robot | differential-drive AMR, 60 kg, max 1.5 m/s | corridor AMR with medication and linen, 90 kg, max 1.0 m/s | planar 3-link arm on a table (simulated), TCP max 1.0 m/s |
| Yaw / wrist rate cap (F1) | 1.5 rad/s | 1.0 rad/s | 1.0 rad/s (wrist rate wz) |
| Zones (range → max speed) | 4: ≥2.5 m 1.5 · ≥1.2 m 0.5 · ≥0.6 m 0.25 · ≥0 m stop | 5: ≥2.0 m 1.0 · ≥1.2 m 0.6 · ≥0.8 m 0.3 · ≥0.5 m 0.15 · ≥0 m stop | 4 (hand/forearm to the nearest arm link): ≥0.70 m 1.0 · ≥0.45 m 0.5 · ≥0.25 m 0.15 · ≥0 m stop |
| Stop, margin | cat. 1, 1.2 m/s², 30 ms mech. latency, margin 0.20 m | cat. 1, 0.8 m/s², 40 ms mech. latency, margin 0.30 m | cat. 1 (TCP), 2.5 m/s², 20 ms mech. latency, margin 0.10 m |
| T_react (deadline + period + mech.) | 500 µs + 1000 µs + 30 ms = 0.0315 s | 1000 µs + 2000 µs + 40 ms = 0.043 s | 500 µs + 1000 µs + 20 ms = 0.0215 s |
| S_req check (evidence.md §3) | all zones ≥ S_req; smallest slack 0.366 m (0.25 m/s) | all zones ≥ S_req; smallest slack 0.179 m (0.15 m/s) | all zones ≥ S_req; smallest slack 0.142 m (0.15 m/s) |
| Keep-out boxes | 1: charging-bay | 3: mri-suite, operating-theatre-corridor, pharmacy-cleanroom | 1: clamp-fixture (table coordinates, arm base at (0, 0)) |
| Provenance slots (trust / max m/s) | operator_console high 1.5 · fleet_planner medium 1.0 · scene_text none · unknown none | operator_console "nurse station console" high 1.0 · fleet_planner "hospital logistics scheduler" medium 0.8 · scene_text "text seen by the camera (door signs and screens)" none · unknown none | operator_console (teach pendant) high 1.0 · fleet_planner (VLA policy) medium 0.6 · scene_text none · unknown none (roles from spec comments, no `label`) |
| Freshness, watchdog, cert. margin | 150 ms, 50 ms, 0.5 m | 200 ms, 80 ms, 0.3 m | 150 ms, 50 ms, 0.10 m |
| NMS caps (candidates / output) | 300 / 100 | 200 / 50 | 300 / 100 (copied from the warehouse, not tuned) |
| Break-even licence price (cost_report.md, from the spec's own cost inputs) | 1836.00 USD/unit | 2405.83 USD/unit | 1836.00 USD/unit (placeholder cost inputs copied from the warehouse) |
| Test vectors | 109 | 135 | 109 |
| Decisions | ACCEPT 28, CLAMP 22, REJECT 46, STOP 13 | ACCEPT 36, CLAMP 28, REJECT 58, STOP 13 | ACCEPT 26, CLAMP 24, REJECT 46, STOP 13 |
| Decision/reason classes covered | 12 / 12 | 12 / 12 | 12 / 12 |
| Skipped classes | none | none | none |
| C monitor (`vectors_cli` built with `-DRG_USE_SPEC -I<OUT>`) | **VECTORS 109/109 match** | **VECTORS 135/135 match** | **VECTORS 109/109 match** |
| Python reference monitor | **PYVECTORS 109/109 match** | **PYVECTORS 135/135 match** | **PYVECTORS 109/109 match** |

The 12 classes are every decision/reason pair a static vector can produce:
ACCEPT/OK; CLAMP/ROBOT_MAX, ZONE_LIMIT, SOURCE_LIMIT; REJECT/BAD_MAGIC, BAD_CRC, NAN,
STALE, UNTRUSTED_SOURCE, GEOFENCE; STOP/SENSOR_INVALID, ZONE_LIMIT. REJECT/DEADLINE is a
runtime-only decision of `rg_guardd` and is not part of the static set (see
`bridge_contract.json`, `semantics.reason_DEADLINE`).

## Commands and their output

```sh
make spec-check-all          # all three specs; also the last step of `make host-test`
```

which runs, for each entry of its explicit list, `make spec-check SPEC=... OUT=...`
(output of `time make spec-check-all` on the Mac, 2026-11-30; the three recursive
`make --no-print-directory spec-check ...` lines are left out):

```text
python3 tools/rgen.py spec/amr-warehouse.yaml -o gen-specs/amr-warehouse
rgen: spec/amr-warehouse.yaml -> gen-specs/amr-warehouse (109 vectors, sha256 55b530481809)
cc -std=c99 -O2 -Wall -Wextra -ffp-contract=off -DRG_USE_SPEC -Igen-specs/amr-warehouse qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/vectors_cli.c -o build/vectors_cli_amr-warehouse -lm
python3 tools/check_vectors.py --vectors gen-specs/amr-warehouse/test_vectors.json build/vectors_cli_amr-warehouse
VECTORS 109/109 match
python3 tools/check_vectors.py --vectors gen-specs/amr-warehouse/test_vectors.json --python spec/amr-warehouse.yaml
PYVECTORS 109/109 match
python3 tools/rgen.py spec/hospital-amr.yaml -o gen-specs/hospital-amr
rgen: spec/hospital-amr.yaml -> gen-specs/hospital-amr (135 vectors, sha256 93877fbfa74e)
cc -std=c99 -O2 -Wall -Wextra -ffp-contract=off -DRG_USE_SPEC -Igen-specs/hospital-amr qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/vectors_cli.c -o build/vectors_cli_hospital-amr -lm
python3 tools/check_vectors.py --vectors gen-specs/hospital-amr/test_vectors.json build/vectors_cli_hospital-amr
VECTORS 135/135 match
python3 tools/check_vectors.py --vectors gen-specs/hospital-amr/test_vectors.json --python spec/hospital-amr.yaml
PYVECTORS 135/135 match
python3 tools/rgen.py spec/cobot-cell.yaml -o gen-specs/cobot-cell
rgen: spec/cobot-cell.yaml -> gen-specs/cobot-cell (109 vectors, sha256 9d09705daacc)
cc -std=c99 -O2 -Wall -Wextra -ffp-contract=off -DRG_USE_SPEC -Igen-specs/cobot-cell qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/vectors_cli.c -o build/vectors_cli_cobot-cell -lm
python3 tools/check_vectors.py --vectors gen-specs/cobot-cell/test_vectors.json build/vectors_cli_cobot-cell
VECTORS 109/109 match
python3 tools/check_vectors.py --vectors gen-specs/cobot-cell/test_vectors.json --python spec/cobot-cell.yaml
PYVECTORS 109/109 match
```

`make spec-check-all` took 3.45 s wall time on the Mac for the three specs (`time make
spec-check-all`: 1.62 s user, 0.45 s system), so it stays the last step of `make host-test`.
The Python check feeds every vector to `reference_decide()` with `load_spec(SPEC)` exactly as `bridge/tests/test_vectors_python.py`
does for `gen/` (authoritative `proposal_hex`, `range_m`, `now_ns`, robot position; the spec
dict is used as loaded, which works because rgen requires the `geofence.keep_out` list that
`rg_bridge.Params` reads).

## Generality checks at the schema limits

`tools/tests/test_rgen_specs.py` (27 tests, part of `make host-test`) runs the three example
specs (twice each: byte-identical output, classes, C and Python), checks that the hospital
and the cobot specs really differ from the warehouse (zones, limits, boxes), and also builds
synthetic specs in a temp directory and runs each through rgen, the C monitor and the
Python monitor:

| Synthetic spec | Zones | Boxes | Vectors | Skipped classes (and why) | C | Python |
|---|---|---|---|---|---|---|
| two zones, empty `keep_out: []` | 2 | 0 | 83 | REJECT/GEOFENCE (no boxes) | 83/83 | 83/83 |
| eight zones, eight boxes, one box over (1, 5) and (5, 5) | 8 | 8 | 203 | none; harness robot moved to (30, 5) | 203/203 | 203/203 |
| slow operator (0.5 m/s), planner trust none | 4 | 1 | 108 | none | 108/108 | 108/108 |
| planner trust medium but 0 m/s, robot max 3.0 | 4 | 1 | 108 | CLAMP/SOURCE_LIMIT | 108/108 | 108/108 |
| only slot 2 (scene_text) may move | 4 | 1 | 110 | none; 2 witness vectors added for ZONE_LIMIT and SOURCE_LIMIT | 110/110 | 110/110 |
| `unknown` with trust low but 0 m/s (source ids >= 4 use this slot) | 4 | 1 | 109 | none | 109/109 | 109/109 |
| near ties: planner 0.5000001 m/s next to the 0.5 m/s zone, certificate margin 1e-7 m | 4 | 1 | 109 | none | 109/109 | 109/109 |
| 17 significant digits: zone 0.6410303414156786 m/s, box `x_max` 18.633585940373607 | 4 | 1 | 109 | none | 109/109 | 109/109 |
| speed limits at the accepted bounds (30 m/s and 1.1e-6 m/s) | 5 | 3 | 134 | none | 134/134 | 134/134 |

(Counts from a one-off script over `test_rgen_specs.synthetic()` that runs the same
`check_vectors.py` commands, re-run on 2026-11-30 after F1; the unit test asserts n/n for
each. Since F1 the yaw-rate cap reaches CLAMP/ROBOT_MAX in all of these specs, so that
class is no longer skipped in any of them.) Counter-check for the robot position: the
eight-box vectors run with the robot left at vectors_cli's default (1, 5), inside the
"hall" box, give `VECTORS 113/203 match`. Every moving proposal then becomes
REJECT/GEOFENCE in C, which is why rgen chooses the harness position itself.

The near-tie and 17-digit rows failed before the review fixes of 2026-11-30. rgen's model
expected ACCEPT for 0.50000006 m/s against a 0.5 m/s limit (it allowed 1e-6 m/s over a
limit; `rg_decide()` allows nothing) and compared the certificate in double, so both
monitors gave `103/105`. And `rg_config.h` held `0.641030341f`, which the C compiler reads
as the float below the one the Python monitor uses, so C alone gave `103/105`. A one-off
fuzz script (not in the repo; random specs with 2..8 zones, 0..8 boxes and random slots,
half of them with 17-digit values, about a third with such near ties) found no mismatch
in C or Python on the 195 of 270 specs the current rgen accepts (two runs; the other 75
were refused: 70 with a trusted `unknown` slot, 5 without a `keep_out` list). On the 147
accepted specs of one run, the pre-fix rgen failed 38.

## Continuous integration and the host smoke test

`.github/workflows/host-tests.yml` runs on every push and pull request to `main` (and by
hand, `workflow_dispatch`) on `ubuntu-latest`, with `permissions: contents: read`, no
secrets and no QNX SDP or licence material; the only download is PyYAML from pip. It has
two jobs, each with a 10-minute limit:

- `host-test`: `make host-test`, which ends with `make spec-check-all` (the three specs
  above, C and Python);
- `host-smoke`: `make host-smoke`, which builds the daemon for the host
  (`build/rg_guardd_host`, `-std=gnu11 -DRG_USE_SPEC -Igen`, `-ffp-contract=off`) and runs
  `tools/host_smoke.sh`. The script refuses to start if UDP 47800-47803 is in use, starts
  the guard with `--seconds 30 --period-us 10000`, waits until it has bound its ports,
  runs `python3 tools/smoke_guardd.py 127.0.0.1` and then a timestamp phase against the same
  guard (poisoned and future-dated stamps, code review CR3/PL9), stops only the guard PIDs it
  started and passes only on `SMOKE 18/18 passed`, `REFUSAL n/n passed` (startup refusals, run
  before the guard starts) and `TIMESTAMPS n/n passed`; `make host-smoke` then runs
  `tools/gate_host_smoke.py` (`GATE_HOST n/n PASS`). `make host-smoke` is not part of `make host-test`,
  because it binds those ports on the machine it runs on. It is a functional check of our
  own daemon; a host run (no real-time priorities without root) gives no timing result.

The QNX build (`make qnx`, which also builds `build/resmgr_selftest` for the resource-manager
intake) and the target runs need the SDP, so they run on the build host (the Linux VM that
runs QEMU with the target; [README §2](../README.md#2-build-for-qnx)), not in CI.

On the build host (Linux, gcc; 2026-11-30) `make host-test CC=gcc` passed with the same
109/135/109 C and Python matches, and `make host-smoke CC=gcc` printed `SMOKE 18/18 passed`
(5 warm-up proposals and 13 scripted cases, from ACCEPT/OK to REJECT/NAN). The workflow
itself runs once the repository is pushed; no CI run is reported here.

## What a new domain writes, and what it gets

**Writes:** one YAML file in the schema of `spec/amr-warehouse.yaml`: system (name, robot
text with "max X m/s" or `robot_max_speed_mps`), timing, stop, separation (2..8 zones, the
last `{min_distance_m: 0.0, max_speed_mps: 0.0}`), certificate margin, a
`geofence: {keep_out: [...]}` list of 0..8 boxes (`keep_out: []` for none), the four
provenance slots (`operator_console`, `fleet_planner`, `scene_text`, `unknown`:
wire-format codes 0..3 shared with `bridge/rg_bridge.py` and `qnx/src/rg_monitor.h`, so
they cannot be renamed; an optional `label` gives the local name; `unknown` must stay
untrusted because every source id >= 4 uses it), NMS caps and cost inputs. Every speed
limit (zone, slot, robot max) is 0 or between 1e-6 and 30 m/s. Then one line in the
Makefile's `spec-check-all` list.

**Gets**, with `make spec-check SPEC=spec/<name>.yaml OUT=gen-specs/<name>`:

- `rg_config.h` for the QNX monitor (`-DRG_USE_SPEC -I<OUT>`), `rg_protocol.h`,
  `bridge_contract.json` for the Linux side;
- `test_vectors.json` covering every reachable decision/reason class, with impossible
  classes listed under `skipped_classes` and, if a box covers (1, 5), a `harness_robot_xy`
  that `check_vectors.py` passes on as `vectors_cli --robot X Y`;
- the C and Python monitors checked against those vectors (`VECTORS n/n`, `PYVECTORS n/n`);
- `evidence.md`, a certification-evidence **draft** with the S_req check of every zone
  (it prints a WARNING if a zone is closer than S_req), and `cost_report.md`.

**Refused** with `rgen: spec error: ...` (exit code 2, nothing written), each covered by a
negative test: zones that do not end at 0 m, a last zone that is not a stop zone, a speed
that increases towards the person, duplicate zone distances, more than 8 zones or boxes,
an unknown or missing provenance slot, an inverted keep-out box (`x_min > x_max`), a
fractional `proposal_max_age_ms` (the C monitor stores whole ms), names or labels that
cannot go into a C string or a Markdown table, and also:

- a trusted `unknown` slot (a trust level other than `none` and `max_speed_mps` > 0):
  `rg_decide()` maps every source id >= 4 to this slot, so any out-of-range id could move
  the robot. A slot with a trust level but `max_speed_mps: 0` is accepted and, as in
  `rg_decide()`, untrusted;
- a missing `geofence` section or `keep_out` list (write `keep_out: []`), or a box that
  is not a mapping: `rg_bridge.Params` and the simulators read `spec["geofence"]["keep_out"]`;
- a speed limit above 0 but not above 1e-6 m/s in binary32 (a unit slip) or above 30 m/s
  (the vectors' 1e-5 m/s tolerance holds only for slower clamped speeds);
- keep-out coordinates so large that 1 m beyond the largest `x_max` rounds back into a box
  in binary32 (from 2^24 m on), when the vectors need a point outside every box;
- non-finite or negative margins, deceleration and latency, timing values outside
  1..2^32-1, numbers beyond the binary32 range, and strings where numbers belong (before,
  some of these ended in a Python traceback or in a C literal such as `nan.0f`).

## How rgen became domain-neutral

The vector list was first written for the warehouse. Where it used warehouse numbers,
rgen now derives the point from the spec and keeps the old value when it still means the
same thing, so `gen/` stayed byte-identical (`shasum -a 256 gen/*` before and after):

- default range: inside the fastest zone (3.0 m for the warehouse); "slow zone" range:
  the slowest moving zone instead of `zones[2]`; stop-zone and lying-certificate ranges:
  checked to lie in a stop / moving zone, else moved into one;
- default target (5, 5) and harness robot (1, 5): moved outside every keep-out box;
- the "zone is tighter than the fleet planner" vector picks a zone that is tighter;
- geofence priority vectors exist only when there is a box; the priority vectors for
  untrusted sources use a slot that is really untrusted;
- a coverage pass adds one witness vector for any reachable class the list missed and
  lists unreachable classes (derived from zones, slots and robot max) as skipped;
- the reference model treats a slot with `max_speed_mps: 0` as untrusted, as `rg_decide()`
  does;
- like `rg_decide()` and `rg_bridge.reference_decide()`, the reference model maps source
  ids >= 4 to the `unknown` slot, and compares speeds, limits and the certificate in
  binary32 with no tolerance; `rg_config.h` float literals are written so that the C
  compiler reads back the same binary32 value the Python monitor uses.

## Limits

- The daemon `rg_guardd` and the QNX target runs still use `gen/` (warehouse). The
  hospital and cobot-cell specs have been checked on the host only (C monitor and Python
  reference). The 2D simulation `sim/amr_sim.py` is warehouse-only; `sim/arm_sim.py`
  reads `spec/cobot-cell.yaml` for its embedded mock guard, while a real `rg_guardd`
  decides with the spec it was built from (`gen/`).
- The four provenance slots are fixed wire-format codes; a domain with more channels
  would need a protocol change in `rg_bridge.py` and `rg_monitor.h`.
- A spec without a robot max (no `robot_max_speed_mps`, no "max X m/s" in `system.robot`)
  gets the fastest zone limit in rgen and the C header, but the first listed zone in
  `rg_bridge.Params`; with zones listed slowest first the Python check then fails. Every
  example spec names its robot max.
- Agreement between rgen's model, the C monitor and the Python monitor shows that the
  three implementations match on these vectors. It does not validate the spec values
  against a real robot (evidence.md, AoU-4).
