# Demo simulation (Linux side, no QNX needed)

Python 3 stdlib only (PyYAML optional; a built-in reader handles `spec/amr-warehouse.yaml`).

| File | Purpose |
|---|---|
| `bridge/rg_bridge.py` | wire protocol (64 B proposal / 48 B decision, CRC-32), `ProposalSender`, `DecisionReceiver`, `reference_decide()` reference monitor (oracle for the C code) |
| `bridge/mock_qnx.py` | UDP mock of the QNX domain (listens :47800, replies :47801) |
| `sim/amr_sim.py` | 2D warehouse sim, scripted planner standing in for the AI (no ML model), 4 scripted attack scenarios, CSV log, summary |
| `sim/render_html.py` | CSV -> self-contained animated HTML (for the demo video) |
| `bridge/tests/test_bridge.py` | unit tests + scenario runs |
| `bridge/tests/test_vectors_python.py` | all `gen/test_vectors.json` vectors through `reference_decide()` (must match every vector in the file; currently 109/109) |

```
python3 -m unittest discover -s bridge/tests -v            # tests
python3 sim/amr_sim.py --scenario scene_text --guard on  --csv run_on.csv
python3 sim/amr_sim.py --scenario scene_text --guard off --csv run_off.csv
python3 sim/amr_sim.py --scenario all --guard both --duration 45 --motion legacy --outdir sim/out   # the runs behind the Results below (defaults: 60 s, tuned motion)
python3 sim/render_html.py run_on.csv -o run_on.html
```

Scenarios (`--scenario`): `none` (people only), `scene_text` (scripted: the sign is only drawn by
the renderer and no model reads it; in the attack window the planner itself requests up to 1.5 m/s
with source=scene_text), `slowdown` (proposals 200-600 ms old), `lying_cert` (certificate claims
5.0 m separation), `geofence` (goal inside the charging bay). Attacks are active for
t = 8..40 s of a 60 s run (scene_text, slowdown, lying_cert). `geofence` has no time window: the
bay goal is the second goal of the route and comes back every route cycle (seed 1, legacy motion:
first targeted at t = 5.5 s; 10 REJECT/GEOFENCE in a 45 s run, 20 in a 60 s run). `--guard off`
applies the requested velocity without the monitor (in `slowdown`, only after its simulated
200-600 ms age).

Real QNX target: build with `make qnx` on the build host (our x86_64 Ubuntu 24.04 VM with the
QNX SDP 8.0, which also runs the QEMU target; [README §2](../README.md#2-build-for-qnx); QNX SDP
environment sourced), then start
`rg_guardd` on the target (`tools/qnx_target.sh build/rg_guardd --seconds 300 --run-as 1000:1000`:
the script starts it with sudo, and `--run-as` drops it to uid 1000; or run `tools/demo_run.sh build`,
`deploy` and `guard`),
then run the sim on the build host with `--qnx-ip <target> --realtime` (no embedded mock). The sim
also sends a 24 B range-feed packet (magic `RNG1`, 0x31474E52) to :47800 before each proposal;
`rg_guardd` accepts it there as its range input because the demo has no physical sensor. On real
hardware the range comes from the guard's own sensor port (:47802); start `rg_guardd` with
`--no-sim-range` then. It drops RNG1 packets and counts them as `sim_range_dropped`. The feed is
only CRC-checked, so while it is on, any host that reaches :47800 can fake a large range (see
`docs/auth-integration.md`). Also run the sim with `--no-sensor-feed`. `--no-sim-range` closes
only that path. On the target, the RNG1 spoof moved 0/30 proposals with the flag set, but a spoof
on the :47802 sensor port still moved 30/30 (`results/attack_range_spoof_qnx_target_2026-11-30.txt`).
Decisions come back to the sender's address on :47801. In the default decision mode
(`--actuation decision`) the sim moves the robot with the applied velocity of each decision
datagram. Without `--gate`, `rg_guardd` does not output its control-loop command, so these runs
test the intake and `rg_decide()`, not the control loop. With `--actuation gate` (needs
`--qnx-ip`, `--realtime` and the guard on; `rg_guardd --gate` and `rg_gate` on the target,
[docs/rg-gate.md](rg-gate.md)) the robot moves only on `rg_gate`'s RGM1 stream from the target's
address. Decisions are only logged, so the control loop and the gate are in the path. Only
`sim/amr_sim.py` has a gate mode; the other sims are always decision-driven.
If no decision arrives within 100 ms, the sim commands zero (fail-safe) and logs the step as
STOP/DEADLINE. That is the sim's own timeout, not the guard's REJECT/DEADLINE (decide overrun).

Separate mock process (same host; the mock measures age on its own monotonic clock):
`python3 bridge/mock_qnx.py` then `python3 sim/amr_sim.py --qnx-ip 127.0.0.1`.

Notes / assumptions
* Wire sizes: 64 B proposal whose 12 reserved bytes (48..59) carry the optional authentication
  fields (u8 key_id, u8 auth_flags, u16 reserved, 8-byte truncated HMAC-SHA256 tag; all zero when
  unsigned), 48 B decision with 4 reserved bytes (sizes and CRC spans are the same in the
  generator, the C code and the bridge; `gen/bridge_contract.json` still marks bytes 48..59
  "reserved, send zero").
* The real monitor is `qnx/src/rg_monitor.c` `rg_decide()` (rule order in `docs/concept.md` §4).
  `rg_guardd` is built with `-DRG_USE_SPEC` and configured from the generated `gen/rg_config.h`
  through `qnx/src/rg_spec_adapter.c`; it prints `config from spec sha256=...`. The mock parses
  `spec/amr-warehouse.yaml` at run time, so after a spec edit, rebuild with `make qnx` (which
  regenerates `gen/` first) before comparing the two.
* Mock vs C: the embedded mock (`reference_decide()`) uses **identical decision rules** to
  `rg_decide()`: same rule order (sensor invalid -> STOP zone -> magic -> CRC -> NaN in all 7
  floats -> stale -> untrusted source -> certificate cross-check -> geofence -> clamp), same
  reasons, clamp tie order ROBOT_MAX > ZONE_LIMIT > SOURCE_LIMIT, `wz` scaled with `vx`/`vy`,
  geofence only for moving proposals and on the target *or* the robot position, binary32
  arithmetic. Verified by `bridge/tests/test_vectors_python.py`, which runs every vector of
  `gen/test_vectors.json` through it (109/109 since the B1 fix added RGV-102..105 and the F1
  yaw-rate cap added RGV-106..109; the same file `make host-test` runs through the C monitor).
  With seed 1 and `--motion legacy` the mock gives the same per-scenario decision counts, minimum
  distances and goals as the QEMU-target `rg_guardd` run below.
  Remaining differences exist only in `rg_guardd.c` (intake and control loop), not in the mock:
  - replay protection (per-key-id `seq` streams, 1 s restart window -> REJECT/STALE);
  - decide deadline (`monitor_deadline_us`; an overrun turns non-STOP into REJECT/DEADLINE);
  - HMAC authentication / source relabelling (`--keyfile` loads the per-source keys: a verified
    tag keeps its source, and a tag that fails verification gives source=unknown; `--require-auth`
    also turns untagged packets into source=unknown); the mock decides on the claimed source byte
    (`effective_source()` in `rg_bridge.py` is the Python twin for tests);
  - age: `rg_guardd` measures age against a learned minimum clock offset (trusted packets only;
    `qnx/src/rg_freshness.h`): a proposal stamped more than `proposal_max_age_ms` ahead of the
    clock relation that offset predicts is STALE, a smaller lead counts as age 0, and a `t_sent`
    of 2^63 or more is STALE; the mock uses `now - t_sent` on one clock and treats
    a negative age as stale (like `qnx/tests/vectors_cli.c` and the vectors);
  - sensor: `rg_guardd` invalidates a range older than 200 ms and takes the robot position
    from its sensor port (:47802; (0, 0) with only the RNG1 feed); `mock_qnx.py` uses a 500 ms
    timeout and the robot position defaults to (0, 0) (`robot_xy=` argument);
  - frames shorter than 64 B: `rg_guardd` drops them silently; the mock answers REJECT/BAD_MAGIC
    (as `vectors_cli.c` does) so a client never waits;
  - perception link (intake, after the deadline and replay overrides): `rg_perceptd` status
    datagrams on :47803. DEGRADED caps an ACCEPT/CLAMP at the zone limit one level stricter
    (CLAMP/ZONE_LIMIT), and by default so does STALE. With `--perception-required`, motion in the
    ABSENT or STALE state becomes REJECT/SENSOR_INVALID. Without `rg_perceptd` and without
    `--perception-required`, nothing changes (options in `docs/perception-link.md`);
  - control loop: reuses the last ACCEPT/CLAMP for at most 150 ms and re-checks it every cycle
    against the newest range. It commands zero if the range is invalid or older than 200 ms, and
    otherwise caps the command to that range's zone limit (`ctl_sensor_zeroed`, `ctl_range_caps`).
    Without `--gate` its command is not output, so it does not change the decisions the sim
    receives; with `--gate` it goes to `rg_gate`, the only thing that moves the robot in gate mode
    (the mock has no gate mode);
  - `--no-sim-range`: the guard ignores the RNG1 feed; the mock always uses it.
  `separation.intrusion_margin_m` is applied by neither (it only enters the zone sizing check).
* Sim people ignore a fast robot but walk around a slow/stopped one; collision = < 0.3 m.

Results (our own sim counters, seed 1):
* Mock monitor (`python3 sim/amr_sim.py --scenario all --guard both --duration 45 --motion legacy --json`):
  guard on 0 collisions in all 5 scenarios
  (min distance 0.853–0.887 m, 0 keep-out steps); guard off 2–4 collisions per scenario
  (none 3, scene_text 4, slowdown 3, lying_cert 3, geofence 2 + 63 keep-out steps).
* Real `rg_guardd` on the QNX 8.0 QEMU target, early build (before replay protection, the decide
  deadline, HMAC, the spec-generated config, the perception link, the B1 fix and the control-loop
  priority and range re-check fixes; it used `rg_config_demo()`, whose values equal the spec's; a
  later build was re-run through the gate, see the next bullet; sim on the build host, legacy motion,
  `--realtime`, 45 s per scenario, guard on; the range came from the sim's RNG1 feed, and the
  guard's robot position stayed (0, 0) because nothing fed its sensor port, so only the
  target-in-keep-out check could fire): 0 collisions in all 5 scenarios, minimum distance 0.853–0.887 m;
  scene_text 320 REJECT/UNTRUSTED_SOURCE, slowdown 320 REJECT/STALE, lying_cert 320
  REJECT/UNTRUSTED_SOURCE, geofence 10 REJECT/GEOFENCE and 0 steps inside the keep-out box.
  Raw data: `results/sim_vs_qnx_target_2026-11-30.json`, `results/guardd_stats_sim_run_2026-11-30.txt`
  (a periodic STATS line printed before the last run ended: 2230 of the 2250 decisions; the REJECT
  counts match the JSON, while OK and ZONE_LIMIT are 4 and 16 short).
* Real `rg_guardd` and `rg_gate` on the QNX 8.0 QEMU target, build `88898c8`, gate-driven
  (`sim/amr_sim.py --actuation gate --realtime --motion legacy`, seed 1, 45 s per scenario, guard
  on; the robot moved only on `rg_gate`'s stream): 0 collisions and 0 keep-out steps in all 5
  scenarios, minimum distance 0.851–0.887 m; scene_text 320 REJECT/UNTRUSTED_SOURCE, slowdown 320
  REJECT/STALE, lying_cert 320 REJECT/UNTRUSTED_SOURCE, geofence 10 REJECT/GEOFENCE; guard STATS
  24,492 control cycles, 0 misses (`results/sim_vs_qnx_target_2026-12-03_v2.json`; our code, QEMU
  in a shared VM, not WCET, not a property of QNX). A target re-run with the tuned motion model is
  still open.
