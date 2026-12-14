# sim/isaac build contract

This is the shared contract for everyone who builds `sim/isaac/`, the 3D demo package of
ReflexGuard. The scene runs in NVIDIA Isaac Sim 6.2. Several builders work in parallel. Each one
owns its files and relies on the interfaces fixed here.

Isaac Sim is used only as a simulator and visualiser for the demo. It is not part of the safety
function. In an L1 take, the robot moves only by rg_gate's RGM1 motor datagrams, evaluated by the
unchanged `rg_bridge.MotorStream`.

What the contract consists of:

- **`rgisaac/wire.py`** (complete) is the single source of truth for ports, addresses, exit
  codes, the time grid, the RGS1 record, the GO/ACK/DONE protocol and the backstops, file names,
  the VM and container layout, CSV columns, JSON keys, metrics, status lines, labels, the video
  frame slots and the render schedule.
- **The stubs** fix the final public API of every other module. Their docstrings state the
  semantics, units, clocks, threading, errors and exit codes. Each stub carries
  `__stub__ = "<group>"` until its builder has implemented it (section 6).
- **`rgisaac/cli.py`** holds the flag tables of every tool; they are contract.
- **`tests/support.py`** and **`tests/test_contract.py`** check the contract against
  `sim/amr_sim.py` and `bridge/rg_bridge.py`, and check ownership, imports and the
  public-repository rules.

Changing anything in `wire.py`, a stub's signature, a flag table, `support.py` or
`test_contract.py` is a contract change. Agree it with the owners of every user first.

Session labels used below: **G1** and **G1b** are the first two sessions on the GPU VM
(bring-up, the Isaac side alone or with `fake_gate`); **G2** is the first joint session with
the QNX target VM.

## 1. Who owns what

| Group | Files |
|---|---|
| contract | `rgisaac/__init__.py`, `rgisaac/wire.py`, every stub's API, `CONTRACT.md`, `tests/support.py`, `tests/test_contract.py`, the `.gitignore` lines for sim/isaac |
| F1 infra | `rgisaac/paths.py`, `rgisaac/cli.py` (the parser functions; the tables are contract), `README.md`; tests `test_paths.py`, `test_cli.py` |
| F2 control, fake gate | `rgisaac/control.py`, `fake_gate.py`; tests `test_control.py`, `test_fake_gate.py` |
| F3 L0 link | `rgisaac/statelink.py`, `rg_isaac_mirror.py`, the inline RGS1 tap in `sim/amr_sim.py`; tests `test_statelink.py`, `test_statelink_mirror.py`, `test_state_tap_amr.py` |
| F4 recording, offline | `rgisaac/recorder.py`, `rgisaac/replay_data.py`, `rg_isaac_replay.py`; tests `test_recorder.py`, `test_replay_data.py` |
| F5 scene, smoke | `rgisaac/scene_own.py`, `rgisaac/scene_isaac.py`, `assets/make_textures.py` and the PNGs it writes, `smoke_g1.py`; tests `test_scene_layout.py` (the pure-python layout and `contact_poses`, plus decision-mode amr_sim runs on OS-assigned ports whose trajectories our parts must stay clear of) and its `test_scene_layout_*` files |
| F6 VM scripts | `vm/bootstrap.sh`, `vm/container.sh`, `vm/take.sh`, `vm/start_retry.sh`, `vm/push_src.sh`, `vm/fetch.sh`; tests `test_container_sh.sh`, `test_vm_dry.sh` |
| L1 plant | `rgisaac/plant.py`; tests `test_plant.py`, `test_kernel_ts_linux.py` |
| L2 world2d, core | `rgisaac/world2d.py`, `rgisaac/core.py` (including `run_take`, the one tick loop); tests `test_core_loopback.py`, `test_render_stall.py`, `test_golden_status.py` |
| L3 world_isaac | `rgisaac/world_isaac.py`; test `test_world_isaac.py` |
| L4 relay, batch | `rgisaac/relay.py`, `rg_udp_relay.py`, `qnx_batch.sh`; tests `test_relay.py`, `test_qnx_batch_dry.sh` |
| L5 runner | `rg_isaac_run.py` (built last); test `test_rg_isaac_run.py` |
| P (optional; post-production: the overlay, implemented at the completeness review, and the overlap scan, added for G2) | `rgisaac/overlay.py`, `rgisaac/overlaps.py`, `rg_isaac_overlaps.py`; tests `test_overlay.py`, `test_overlaps.py`; `support.OPTIONAL_GROUPS` |
| C camera range (opt-in; section 11) | `rgisaac/detector.py`, `rgisaac/camgeom.py`, `rgisaac/camworker.py`, `rgisaac/camrange.py`, `smoke_cam.py`; tests `test_detector.py`, `test_camgeom.py`, `test_camworker.py`, `test_camrange.py` |

All paths are relative to `sim/isaac/`. Every file belongs to exactly one group;
`support.OWNERS` is the machine-readable copy of this table, and `test_contract` fails for a
`.py`, `.sh`, `.md` or `.png` file under sim/isaac without an owner. A further test file named
`tests/test_<stem>_<more>.py` (or `.sh`) belongs to the owner of `tests/test_<stem>.py`.

- Only F3 touches `sim/amr_sim.py` (the inline RGS1 tap, `RG_STATE_UDP`).
- Nobody else modifies a file outside `sim/isaac/`.
- Nobody touches `qnx/`, `gen/`, `gen-specs/`, `results/`, `spec/`, `bridge/`, `tools/` or `docs/`.
  One exception: the camera group (C) adds `tools/cam_link_test.py` (an RNG1 link test against
  the guard's host build) and `docs/camera-range.md` (the camera range's public description).

### 1.1 Cross-group dependencies and build order

| Group | Uses at run time (besides `wire`, amr_sim, rg_bridge) | Its tests also need |
|---|---|---|
| F1 | — | a fake `isaacsim` (`support.fake_isaacsim`) |
| F2 | — | — |
| F3 | mirror: F1 `paths`, `cli`; F4 `recorder`; F5 `scene_isaac` | `test_state_tap_amr`: amr_sim and `bridge/tests/test_amr_gate_mode.py`'s `FakeTarget` pattern |
| F4 | replay: F1 `paths`, `cli`; F5 `scene_isaac`, `scene_own` | — |
| F5 | `smoke_g1`: F1 `paths`, `cli`; F4 `recorder.make_sensor` | — |
| F6 | `rgisaac.wire` through `python3 -c` | — |
| L1 | — | — |
| L2 | only the objects passed in (an L1 `plant.VirtualTimePlant`, an F4 recorder or none) | `test_core_loopback`, `test_render_stall`: L1 `plant`, F2 `fake_gate` |
| L3 | F5 `scene_isaac` (`SceneHandles` with `robot_z`, `describe`, `update`); L2 `world2d.RobotView`, `World2D` (the legacy model delegates to it), `footprint_contact` | `test_world_isaac`: L2 `core.run_take` and `test_core_loopback`'s helpers |
| L4 | F2 `control` | `test_relay`: F2 `control`; `test_qnx_batch_dry.sh`: `wire` |
| L5 | everything | everything |
| P | F4 `replay_data`; F1 `cli` (the overlap scan also `paths`) | — |
| C | F1 `paths`, `cli`; F4 `recorder.make_sensor`; F5 `scene_isaac`, `scene_own`; L2 `core` (the camera hook) | `support.fake_cam_model` |

- **Unit tests never wait for another group.** A test that needs another group's module
  decorates itself with `@support.needs("rgisaac.plant", "fake_gate", ...)`: it is skipped
  while that module still carries `__stub__`. Everything else a builder tests with fakes of the
  other modules' documented APIs.
- **Build waves.** Wave 1 has no dependency on another builder: F1, F2, L1, F6, and the pure
  parts of F4 (`replay_data`, `FrameWriter`) and F5 (layout, textures). Wave 2: L2, L4, F3, the
  rest of F4 and F5, P. Wave 3: L3, then L5.
- **The integration run** comes after L5:
  `RG_ISAAC_INTEGRATION=1 python3 -m unittest discover -s sim/isaac/tests -v`. In it no module
  may still carry `__stub__`, and `support.needs` fails instead of skipping. The one exception is
  a module of an optional group (`support.OPTIONAL_GROUPS`, P, the overlay and the overlap
  scan): a stub of it would be named in a skip
  (`test_optional_stubs_are_reported_in_the_integration_run`), and a test that needs it skipped.
  Both are implemented, so today no stub is left.

## 2. Where code runs, and what it may import

| Module or script | Runs on | Tested on the Mac | Imports at module load |
|---|---|---|---|
| `wire` | everywhere | yes (`test_contract`) | standard library only (`cli` inside `meta_skeleton()`, for `mask_home`) |
| `paths`, `cli` | everywhere | yes | stdlib, `wire` (cli imports `rg_bridge` inside `parse()` only; `paths.run_main` imports `isaacsim` inside, only with a Kit config) |
| `control` | container, rg-isaac host, qnx-dev host | yes | stdlib, `wire`, `rg_bridge` |
| `relay`, `rg_udp_relay.py` | qnx-dev host (plain python3) | yes (+ a Linux-only two-address test) | stdlib, `wire`, `control` |
| `plant` | container, rg-isaac host | yes (+ Linux-only kernel stamps) | stdlib, `wire` |
| `world2d`, `core` | container, rg-isaac host (`--world 2d`) | yes | stdlib, `wire`, `amr_sim`, `rg_bridge` |
| `statelink` | container | yes | stdlib, `wire` |
| `replay_data` | container, Mac | yes | stdlib, `wire` |
| `recorder` | container (writer part also elsewhere) | the writer part | stdlib, `wire` |
| `scene_own` | container (layout part also the Mac) | the layout part | stdlib, `wire`, `amr_sim`, `rg_bridge` |
| `scene_isaac`, `world_isaac` | container only | no (fakes; `smoke_g1.py` at G1) | stdlib, `wire`, siblings, `amr_sim` |
| `overlay` | any host with python3 and an ffmpeg that has `drawtext` (the GPU VM's host; a Mac whose ffmpeg has it) | yes (ffmpeg is never run in tests) | stdlib, `wire`, `replay_data` (`cli` inside `main()`, rg_bridge's name tables inside `gate_text()`) |
| `overlaps`, `rg_isaac_overlaps.py` | the Mac (any python3; no Kit) | yes | stdlib, `wire`, `replay_data`, `cli` (`paths` inside `main()` with the entry script's `here`, `amr_sim` inside `main()` and `default_racks()`) |
| `fake_gate.py` | rg-isaac host, Mac | yes | stdlib, `rg_bridge`, `rgisaac` |
| `rg_isaac_run.py` | container; `--world 2d` on any python3 | `--world 2d` yes | its `main()` imports |
| `rg_isaac_mirror.py`, `rg_isaac_replay.py`, `smoke_g1.py` | container | the pre-Kit part and the exit path, with a fake `isaacsim` | their `main()` imports |
| `assets/make_textures.py` | Mac | yes | stdlib, `wire` |

### Import rules

- **No Isaac imports at import time.** isaacsim, omni, pxr, carb and warp are imported only
  inside the functions that need them, in every module. `test_contract` imports every module and
  entry script in a fresh interpreter and fails if one of them loads such a module.
- **No numpy at import time, in any module.** It may be imported inside a container-only
  function, and tests may use it.
  - Reason: the relay runs on qnx-dev's python3, and fake_gate and the runner's `--world 2d` run
    on rg-isaac's host python3. `vm/bootstrap.sh` installs no numpy there.
  - Frames are duck-typed (`.shape`, `.dtype`, `.tobytes()`), so recorder needs no numpy.
- **Inside `rgisaac`**, siblings are imported relatively (`from . import wire`).
- **Entry scripts and tests** first put `sim/isaac`, `sim` and `bridge` in front of `sys.path`
  (`_setup_path()` in each script, `import support` in tests). Then they use
  `from rgisaac import X`, `import amr_sim` and `import rg_bridge as rg`.
- **amr_sim and rg_bridge are imported, never copied.** This covers `MotorStream`,
  `ProposalSender`, `DecisionReceiver`, `plant_timeout_ms`, `reference_decide`, the codecs,
  `Planner`, `Person`, `Robot`, `GateDrive.status` and the scenario constants. The only
  exception is the inline tap: it imports nothing from `sim/isaac` and reproduces RGS1 itself
  (`wire.py` section 4 gives the recipe).
- **Module identity.** `paths.run_main` calls `paths.assert_own(HERE, ROOT)` after
  `SimulationApp` started and before the body (the relay calls it after its imports). It raises
  exit 9 if a module came from outside the tree. It checks only loaded modules, so every Kit tool
  imports, before `run_main`, each module of this tree its body uses (`amr_sim` with `mock_qnx`
  and `rg_bridge`, and rgisaac's recorder, scene and world modules; its `load_body_modules()`).
  The runner also calls `assert_own` there, so a foreign module exits 9 without a Kit launch.

## 3. Shared conventions

- **Units.** SI units everywhere (m, s, rad, m/s, rad/s). Other units only with a `_ms`, `_us`
  or `_ns` suffix.
- **Clocks.** "Monotonic" means `time.monotonic()` seconds of the host that reads it, the clock
  `MotorStream` uses. Proposal stamps are CLOCK_MONOTONIC ns (`wire.monotonic_ns()`), as in
  amr_sim, and so is fake_gate's guard clock that ages them: `time.monotonic_ns()` is not one
  clock for every process on every Python.
  - Kernel arrival stamps (`SO_TIMESTAMPNS`, Linux only) come from CLOCK_REALTIME.
    `plant.RxBuffer` converts them with one offset per drain (its `clock_realtime=` argument).
    It reads the monotonic clock before CLOCK_REALTIME, so a converted stamp is never later than
    the true arrival, and reads the pair again (3 tries at most, the tightest pair kept) when the
    reads lie more than 0.5 ms apart. A stamp that converts to more than 1 ms after its datagram
    was read (only a CLOCK_REALTIME step back does that) is replaced by the read time and counted
    as a drain stamp; `stamp_source` then reads "drain" for the rest of the process.
  - Every module takes injectable `clock=`/`sleep=` callables, so the tests can use
    `support.FakeClock`.
- **The time grid** (`wire.py` section 3):
  - a 10 ms tick: one physics step;
  - a substep every 2 ticks: `MotorStream.substep` and the people step;
  - a step every 10 ticks: RNG1 then RGP1, and one run.csv row;
  - a status line after every 50th tick.
  The RNG order is amr_sim's.
- **Sim time and the substep's two ticks.** The state after tick k holds for sim time
  `(k + 1) * 0.01`; substep j covers ticks 2j and 2j + 1 and ends at `(j + 1) * 0.02`.
  - Tick 2j: `plant.substep(due)` and `world.set_drive`; the command holds for both ticks.
  - Tick 2j + 1 (`wire.substep_ends(k)`) ends the substep: the legacy robot integrates its 20 ms
    there, then the people step with the robot pose of the substep's end, then the substep's
    collision and minimum-distance check (amr_sim's order), then the L1s RGS1 record.
  - After an odd tick the whole state is exact at its sim time. After an even tick the 20 ms
    models still hold their substep-start values, while a physx robot has moved one 10 ms step.
    An RGS1 record of the runner (L1s) and one of amr_sim (L0) therefore mean the same thing.
- **The render schedule and the video frame slots** (`wire.py` section 12).
  - `--render-every N`: 0 (no render ticks, no camera, no video; L1s and baselines) or a
    positive multiple of 4. Render ticks: `wire.render_due(k, N, P)`.
  - Every video has 25 frame slots per second of sim time: one per 4 ticks
    (`wire.frame_slot_due`). A slot gets a `grab` (fresh image), a `repeat` (a render tick
    skipped for lag, or no data) or a `hold` (between render ticks when N > 4). So ffmpeg's
    `-r 25` is right for every tool and every N.
  - The schedule applies on every world, with or without a video: World2D's `render()` does
    nothing, MockRenderWorld stalls, WorldIsaac renders and the Recorder grabs. Without
    `--video` the Kit runner and the mirror still build the camera and grab, and the frames are
    discarded, so a control-loop take carries the full render load.
- **Exit codes.** One table for every tool and script: `wire.EXIT_CODES`.
  - 2 usage, 3 lock busy, 4 lag abort, 5 no decisions, 6 first frame, 7 no RGM1,
    8 control timeout, 9 setup, 10 target, 11 no capacity (`start_retry.sh`), 12 output check
    (`take.sh`), 77 shell test skipped, 128 + N on signal N.
  - Exceptions carry their code: `wire.ExitError` (also 128 + N) and `wire.Abort`; `core.Abort`
    is the same class as `wire.Abort`.
  - The mirror, and a serve-mode runner waiting for a GO, exit 0 on SIGINT, SIGTERM or SIGHUP.
    A signal during a batch sends DONE interrupted and exits with 128 + N.
  - A `--video` that fails mid-run makes the mirror and the replay exit 1 (the mirror keeps
    logging state50.jsonl until it ends); `vm/take.sh` reports that 1.
- **The exit path.** Every Kit tool (runner, mirror, replay, smoke) runs the same way:
  1. before Kit: parse the command line, `paths.check_outdir`, the meta skeleton
     (`wire.meta_skeleton`, written to meta.json), `paths.write_pid` (tool.pid), the body's
     modules (section 2), and for the replay every input read; the mirror probes its RGS1 port;
     the runner checks `--json-out` and `--video`, binds its RGM1, decision and control sockets
     (held until the exit path) and creates status.log. An `ExitError` before meta.json returns
     its code at once; one after it is recorded in meta.json first, still without a Kit launch;
  2. `paths.run_main(body, here=HERE, root=ROOT, kit_config=wire.kit_config(...), meta=...)`:
     SimulationApp, `paths.install_signals()` (SIGINT, SIGTERM and SIGHUP raise
     KeyboardInterrupt with the signal recorded; SIGPIPE ignored), `assert_own`, the body, the
     exception-to-exit-code mapping, the cleanups, meta.json's `exit_code`, the flush and
     `app.close(exit_code=rc)`. Nothing calls `sys.exit()` while Kit runs.
     - A return value or `SystemExit` code that is not documented (`wire.EXIT_CODES` or
       128 + N), and any `BaseException` other than `ExitError`, `KeyboardInterrupt` and
       `SystemExit`, give 1 with a note.
     - Once the body has ended, run_main is in its exit phase: SIGINT, SIGTERM and SIGHUP are
       only recorded, except that a signal interrupts the cleanup running at that moment, once,
       so a hung cleanup can still be ended while meta.json and `app.close` always happen. The
       handlers found at the start are put back when run_main returns.
     - The recorded signal is reset at the start; a meta value JSON cannot hold is replaced by
       null or its repr, so `exit_code` always reaches meta.json.
- **Outputs.**
  - Never under the tree's `results/`. `wire.outdir_refused` defines the rule; tools refuse
    such a path with exit 2.
  - A tool never overwrites another process's files (`wire.outdir_conflicts`, exit 9). Take
    files are opened with mode `"x"`. `summary.json` and `meta.json` are rewritten only by
    their own process, through `wire.write_json_atomic`.
  - Every Isaac tool writes `tool.pid` (its PID inside the container) and records its exit code
    in meta.json; `vm/take.sh` signals that PID and takes the exit code from meta.json, because
    `docker exec` proxies no signal and `python.sh` may not pass the code through.
  - Information-only timing (lag and CPU percentiles, hitches, late substeps) goes only to
    `bench_<scenario>.json` and the smoke's `bench_smoke.json` and `report.txt`, never into a
    summary, run.csv or meta.json (`wire.BENCH_KEYS`, `wire.SUMMARY_NULL_KEYS`).
  - No JSON goes to stdout: stdout is left to Kit.
- **Log lines.** Only amr_sim-format status lines start with `t=` (amr_sim itself and the runner;
  `wire.STATUS_LINE_RE`). The relay's lines start with `t=<s> relay ` (`wire.RELAY_LINE_RE`).
  Every other note starts with the tool's name, e.g. `control: ` or `mirror: `.
- **Sockets.**
  - UDP, non-blocking, drained by the owning thread.
  - No `SO_REUSEADDR` on the RGM1, RGS1, control and relay sockets, so a collision fails
    loudly. `rg_bridge.DecisionReceiver` keeps its own, as today.
  - The runner sends ACK and DONE from its bound control socket: the relay and fake_gate accept
    control datagrams only from (runner ip, `--control-port`).
  - Tests use OS-assigned ports only (section 6).
- **Processes.** Stop a process by its PID, never by name pattern: no `pkill -f`, no `killall`.
  QNX processes are stopped with `slay -f -Q <unique name>`, as `tools/gate_test.sh` does.
  `pgrep -af` may be used to detect processes (`vm/fetch.sh`'s check that a take still runs),
  never to choose a process to signal.

## 4. The contract in wire.py, by section

| wire.py section | What it fixes | Main users |
|---|---|---|
| 1 ports, addresses | 47800-47804, 47820, 47821; `RG_ISAAC_IP` (10.146.0.10), `RG_HOST_VPC_IP` and `RG_HOST_BR_IP` (discovered, no default), `RG_QNX_IP` (192.168.122.146), `RG_STATE_UDP`, `RG_WALLCLOCK_TESTS`, `RG_ISAAC_INTEGRATION`, the VM variables (`RG_CPUSET` included) | all |
| 2 exit codes | the table, `signal_exit_code`, `exit_name`, `ExitError`, `Abort` | all |
| 3 time grid | tick, substep, step, `substep_ends`, `check_whole_steps` (every `--duration` and GO duration), scenarios, attack reasons, amr_sim constants | core, plant, cli, control, replay |
| 4 RGS1 v1 | one JSON record per substep, from the amr_sim tap (L0) or the runner's `--state-udp` (L1s) to the mirror. Exact keys and order, types, rounding, the meaning of run/seq/k/j/t, canonical encoding, at most 1024 B; the tap catches every exception; `rgs1_record`/`rgs1_encode`/`rgs1_decode`; `SCENE_KEYS` | F3, F4, F5, L2 |
| 5 control | GO/ACK/DONE wire format, fields, statuses, resend period, timeouts, exit codes, serve-mode rules; the backstops `relay_max_seconds` (from the ACK), `guard_seconds`, `gate_seconds`, `l0_timeout_s` | F2, L4, L5 |
| 6 names | take directory `<UTC>_<tier>_<name>` (tiers l1, l0, l1s, f1, smoke), `batchNN/`, the take files, `bench_<scenario>.json`, `summary.json`, `meta.json`, `tool.pid`, `status.log`, `state50.jsonl`, `frames.csv`, L0 and qnx_batch file names, the VM layout, `CONTAINER_MOUNTS`, the asset cache image | all |
| 7 CSV columns | run.csv = amr_sim's gate-mode header + `contact`, and which columns take effect at the step start or its end; state100.csv columns with units; frames.csv and its frame kinds | L2, F4, P |
| 8 JSON keys | per-take summary = amr_sim's gate-mode keys + the `isaac` block (keys and counters); the bench keys; meta.json keys (the runner's batches with their `label_source`); segments (the mirror's with each run's `sender`); physics facts; `state_tap` keys; the qnx_batch meta | L2, L5, F3, F4, F5, L4 |
| 9 metrics | `METRIC_RULES` (proposal interval <= 140 ms, range interval <= 200 ms, motor_rx >= 90 %, TIMEOUT <= 5 %, unconfirmed <= 1 %, latched <= 10 %, decisions >= 95 %, STALE in none <= 2, skipped renders <= 10 % for a live clip), outcome rules, `judge_take`; `MIRROR_RULES` and `judge_mirror` (seq gaps under 1 %, repeated frames under 5 %) | L2, L5, F3 |
| 10 status lines | amr_sim's format, produced by amr_sim's own `GateDrive.status` (see `core.status_line`), and the regexes | L2, L4 |
| 11 labels | the exact on-screen strings, `labels_for(source, offline)` (the fake source included), `l1_label_source` and `go_proves_target` (which runner batch may carry the QNX labels), the mirror's sources, the sign and KEEP OUT texts | L2, L5, F3, F4, F5, P |
| 12 recording | (H, W) for CameraSensor against ffmpeg's W x H; 1280x720 live, 1920x1080 offline; 25 frame slots per s; `FRAME_TICKS`, `check_render_every`, `render_due`, `frame_slot_due`; the camera tick rate; queue depth 8, 60 warm-up renders; the mirror's display delay; `kit_config` | F3, F4, F6, L2, L5 |
| 13 scene, physics, fake gate | prim paths (the physics scene and `LOOK_PRIM` included), asset paths, our articulated robot's switches (`PHYSX_ROBOT_DEFAULTS`, `PHYSX_ROBOT_CHOICES`, `PHYSX_ROBOT_RANGES`), footprint, rings, drive shaping, calibration targets, the fake gate's timing | F2, F5, L2, L3 |
| 14 helpers | UTC stamps, JSON files, IPv4 parsing (`is_loopback_ip` included), `wrap_angle`, `yaw_to_quat_wxyz`, `quat_wxyz_to_yaw`, `physx_robot_switches` | all |
| 15 robot-camera range (opt-in) | the pinned detector files (`CAM_MODEL_SHA256`) and the detector numbers (`CAM_SCORE_MIN`, `CAM_NMS_IOU`, `CAM_MAX_CANDIDATES`, `CAM_MAX_OUTPUT`: `spec/amr-warehouse.yaml` perception.nms); `RANGE_SOURCES`, `PEOPLE_LOOKS`; the robot cameras (`RobotCamera`, `CAM_FRONT`, `CAM_SIDES`); the range rules' constants; the run.csv columns of camera takes (`CAM_RUN_COLUMNS`); the camera labels | C, F1, F5, L2, L5 |

The tap recipe deserves a second look by F3: `test_contract.tap_bytes()` shows it in a few
lines. Every tap datagram must satisfy `wire.rgs1_encode(wire.rgs1_decode(d)) == d`.

## 5. Reference flows (where to read them)

- **The tick loop:** `core.run_take` and the module docstring of `rgisaac/core.py`. It is the
  only copy: the runner and the L2 tests call it.
- **The runner, batch by batch:** the docstring of `rg_isaac_run.py`.
- **The exit path:** `paths.run_main` (section 3).
- **The mirror:** the docstring of `rg_isaac_mirror.py`.
- **The offline pass and the contact sheet:** the docstring of `rg_isaac_replay.py`.
- **The relay:** the docstrings of `rgisaac/relay.py` and `rg_udp_relay.py`.
- **The fake gate's behaviour:** the docstring of `fake_gate.py`.
- **The batch script and the VM scripts:** their usage headers (`--help`).
- **The world protocol** that `World2D`, `MockRenderWorld` and `WorldIsaac` share: the docstring
  of `rgisaac/world2d.py`.

## 6. Tests

- **The command, from the tree root:** `python3 -m unittest discover -s sim/isaac/tests -v`.
  - One file: add `-p test_x.py`.
  - The integration run: `RG_ISAAC_INTEGRATION=1` in front (section 1.1).
  - The suite is not part of `make host-test`.
- **Imports.** Every test module starts with `import support`, which sets `sys.path`. Entry
  scripts are imported with `support.load_entry("fake_gate")`; their `main()` is guarded by
  `if __name__ == "__main__"`.
- **Stubs of other groups.** `@support.needs(...)` (section 1.1); a builder deletes the
  `__stub__` line of a module once its whole public API is implemented, and never earlier.
- **Ports.** Only OS-assigned ports, as `bridge/tests/test_amr_gate_mode.py` does. Use
  `support.bound_udp_socket()` (preferred) or `support.free_udp_port()`. Never a port in
  47800-47821; `support.assert_not_reserved` checks this.
- **amr_sim inside a test** runs inside `with support.no_state_tap():`, so an exported
  `RG_STATE_UDP` neither adds the `state_tap` key nor streams the test run into a mirror.
- **Wall-clock tests** (results that depend on timing) use `@support.wallclock_test`. They are
  skipped unless `RG_WALLCLOCK_TESTS=1`, and run only on an idle Mac or on rg-isaac's idle host.
  Prefer `support.FakeClock`.
- **Linux-only tests** (`SO_TIMESTAMPNS`, 127.0.0.2/127.0.0.3) use `@support.linux_only`.
- **Isaac-only code** is covered by fakes, e.g. `MockRenderWorld`, fake arrays, a pipe for the
  writer, and `support.fake_isaacsim()` (a fake `isaacsim` module whose `SimulationApp` records
  `close(exit_code=...)`). `@support.isaac_only` is for the rare test that needs the container.
- **Shell tests** are `tests/test_*.sh`, run with `/bin/bash`, which is bash 3.2 on macOS.
  - They are self-contained: fake `ssh`, `sshpass`, `scp`, `gcloud`, `docker`, `getfacl`,
    `nvidia-smi`, `flock`, `ss`, `ip`, `ping` and `pgrep` go first on `PATH`; temporary
    directories live outside the tree.
  - Exit 0 means pass; exit 77 means skipped on this host.
  - `test_contract.ShellTests` runs each one, so the single discover command covers them.
- **Cases each group's tests must include** (the reviews found these gaps):
  - F1 `test_paths`: `run_main` with `support.fake_isaacsim()` closes with 9 when `assert_own`
    fails, 6 when the body raises `ExitError(6)`, 143 for a KeyboardInterrupt after a recorded
    SIGTERM, 1 for another exception; a failing cleanup changes nothing; meta.json gets
    `exit_code`. `test_cli`: `--duration 45.04` and `--render-every 6` refused,
    `--robot primitive --plant-model physx` accepted (our own articulation; `--physx-robot` only
    there, with known switches and valid values), the replay needs exactly one of `--video` and
    `--contact-sheet`.
  - F2 `test_fake_gate`: 10 Hz accepted proposals keep the gate LIVE PASS continuously after the
    re-arm; `kill9` latches CLOSE_ABRUPT and re-arms after 2 ACCEPT/CLAMP decisions;
    `--script steady,kill9` acts per session. `test_control`: ACK and DONE come from the bound
    control port; a KeyboardInterrupt while waiting for a GO ends `batches()` with
    `stopped_idle`; the backstop counts from the ACK.
  - F3 `test_state_tap_amr`: a NaN in the record is counted, never raised.
  - F4 `test_recorder`: discard mode (no FIFO), holds, per-segment counters.
    `test_replay_data`: the end-of-step columns one step after the pose.
  - L2 `test_core_loopback` and `test_render_stall` go through `core.run_take`; with
    `--render-every 8` every other frame slot is a hold; the legacy robot moves on odd ticks.
  - F6 `test_container_sh.sh`: without the caller's licence variable `up` refuses; the fake
    docker's argv never contains the privacy variable; `-u 1234:1234` and every mount appear.
    `test_vm_dry.sh` and L4's `test_qnx_batch_dry.sh`: one case without any optional argument;
    qnx_batch's backstops follow `wire.guard_seconds`/`gate_seconds`/`l0_timeout_s` and the
    relay gets all four addresses.
  - P `test_overlay`: every number on screen comes from the log (the frame's sim time, the
    log's decision, `decision -` while the gate is latched, and gate under replay_data's timing
    rule); the labels are on every frame;
    a `--segment` cuts to its frames; a nan sim_t gets the labels only; contradicting labels
    are refused; the filter script parses back through both escaping levels.
    `test_overlaps` (synthetic logs): a person entering a rack (bounds, peak and the time above
    the threshold between samples), a graze below the threshold, a pass by a corner between two
    samples, two racks and two people (the windows), a log without shelves in its meta (and a
    null or malformed one), a state100 log equal to its run CSV, a mirror's state50.jsonl, the
    home directory shown as ~ (in the table, the JSON, the notes and every usage error,
    argparse's own included), the library's threshold default equal to the command line's, and
    the exit codes (0, 1 with `--fail-above`, 2, 9).
- **What `test_contract.py` checks:**
  - `wire` constants against amr_sim and rg_bridge, including one 0.5 s gate-mode amr_sim run
    (OS-assigned ports, no timing asserted);
  - every module and entry script imports without Isaac or numpy;
  - every file has an owner, and every `__stub__` marker names that owner; in the integration
    run no stub remains except an optional group's, which a skip names;
  - the flag tables are consistent;
  - RGS1 and control messages round-trip, and invalid ones are refused (a trailing newline
    included);
  - the backstops, frame slots, render schedule, quaternions, Kit config and container layout;
  - the metrics and the mirror rule;
  - every `.sh` under sim/isaac passes `bash -n` and prints its usage with `--help`, which exits
    0 and documents "Exit codes" and `--dry-run`;
  - the public-repository rules (patterns, with probes of the known variants);
  - the `.gitignore` lines, and that git ignores the internal outputs;
  - once implemented, each Kit tool calls `paths.run_main`, and has loaded its body's modules
    when it hands over to it (a fresh interpreter per tool, `run_main` replaced by a probe).
- **Also before handing over:** `python3 -m py_compile` on every `.py`, and `bash -n` plus the
  dry runs under `/bin/bash` 3.2.

## 7. Coding rules

- **Python 3.12.** The Mac's `python3` has numpy but no pxr or isaacsim; the container's Python
  3.12 has both.
- **Python style.** Standard library first; type hints as in the stubs; no new third-party
  dependency.
- **Shell scripts that run on the Mac**, including dry runs and the scripts' `--help`, must work
  under `/bin/bash` 3.2:
  - no associative arrays, `mapfile`, `${var,,}`, `|&` or `;&`;
  - `set -u` with `${x:-}` defaults;
  - under `set -u`, bash 3.2 treats an empty array as unbound: expand an array that may be empty
    as `${a[@]+"${a[@]}"}`.
- **VM scripts** target Ubuntu 24.04 (bash 5), but keep the dry-run path 3.2-clean.
- **Every shell script:**
  - starts with a usage header of comment lines, ending at the line `set -u`, that lists its
    options, environment variables and exit codes;
  - prints that header with `--help`;
  - has a `--dry-run` that prints every command that would create, start, stop, remove or signal
    something, and runs none of them. Read-only checks still run, so the dry run shows what
    `--yes` would do now: docker info, inspect and ps, id, getfacl, nvidia-smi, dpkg-query,
    `dpkg --print-architecture`, `sysctl -n`, df, reading files, local git and the archive check
    (push_src.sh), and take.sh's five-frame test encode (to `-f null`, writing nothing). A dry
    run makes no gcloud call and runs nothing in the container (`take.sh --stop --dry-run` only
    prints its `docker exec`).
- **gcloud.** Always `--configuration="$RG_GCLOUD_CONFIG"`, plus the VM name and zone from
  `RG_ISAAC_VM` and `RG_ISAAC_ZONE`. None of them has a default: `--yes` refuses without them
  and `--dry-run` prints placeholders. Never rely on the active or default configuration
  (the same pattern as `tools/release_copy.sh`).
- **Cloud and VM actions** (start, stop, create, delete) are run by the owner, one approved
  session at a time. No script starts anything on its own initiative.

## 8. Public-repository rules (every file under sim/isaac will be public)

- **No link or reference** to the git-ignored internal notes directory, and no section titles,
  dates or process labels of unpublished documents. Describe an idea where it is used. The VM
  steps the scripts rely on (driver install, image digest, the owner's licence step, viewing,
  the G1 checks) go into `sim/isaac/README.md` (F1).
- **No performance data about NVIDIA software.**
  - No frame-rate measurements, no per-frame durations, no figures relating sim time to wall
    time.
  - Nothing may claim that the Isaac process keeps pace with the wall clock. That excludes the
    words real and time joined by a space or a hyphen, the two written as one word (allowed
    only inside identifiers such as amr_sim's flag or `CLOCK_REALTIME`), and "live at"
    followed by a number.
  - Describe L1 only by its configuration: a 10 ms physics step, and motor datagrams from
    rg_gate.
  - The video's 25 frame slots per second are a configuration value. The abbreviation of
    frames per second may appear only as ffmpeg filter syntax (followed by `=`).
  - Measured timing stays in git-ignored files: `report*`, `bench*`, and the take directories
    outside the tree (state100.csv's `lag_ms` and `cpu_ms` included).
- **No NVIDIA logos or marks** in our assets.
  - Robots that may reach the video are DifferentialBase or our primitive robot.
  - Nova Carter is for tests only, with its logo prim hidden.
  - People are our own mannequins.
- **No comparison** between QNX and any other operating system, and no evaluation of
  QNX-provided software.
- **The Isaac licence acceptance** is the owner's own act.
  - `vm/container.sh` passes the caller's `ACCEPT_EULA` through, refuses to start unless the
    caller set it to `Y` in their own shell, and asks the owner to type "yes" on a terminal.
  - No tracked file contains that variable assigned to `Y`, with or without quotes. A script
    that must test for it writes `[ "${ACCEPT_EULA:-}" = "Y" ]`; a test that needs the value
    builds it from parts in a subprocess environment and never runs a real `up`.
  - `PRIVACY_CONSENT` is never set or passed: `docker run` gets only the `-e` variables
    `container.sh` lists.
  - No NGC key is stored anywhere.
- **Labels.** Footage carries exactly the labels of `wire.labels_for`. A take whose gate is
  `fake_gate.py`, or whose batch carries no proof of the target's binaries, carries
  `wire.LABEL_FAKE` and never reaches the video (`wire.l1_label_source`). Credits (CC BY asset
  names, paths, the licence link, what we changed, the trademark notice) go in the README and
  the video description, never in frames.

`test_contract.PublicRepoTests` enforces the phrase rules on every text file under sim/isaac, line
by line. The patterns are in the test, built from parts so the test itself stays clean, and
probed against the known variants.

## 9. Where this contract departs from the original design

1. **One tick loop.** `core.run_take` (L2) is the only tick loop; the runner calls it per take.
   `g.pre(k, due=..., lag=...)` gains `lag`; the state100 row, the run.csv row and the status
   line move from `g.post(k)` to `g.end_tick(k, render_due=..., rendered=..., frame=...)`.
2. **The render call and the pump.** The loop calls `world.render()` instead of
   `RenderingManager.render()`, so one loop serves Kit, the 2D world and the stall mock;
   `WorldIsaac.render()` is `RenderingManager.render()`. `pump = world.render`.
3. **Rendering is decoupled from recording.** Render ticks follow `--render-every` and
   `--render-phase` on every world. Without `--video` the Kit runner still builds the camera,
   grabs and discards; `NullRecorder` is only for `--world 2d` and `--render-every 0`.
4. **Video frame slots.** One per 4 ticks (25 per second of sim time); `--render-every` is 0 or
   a multiple of 4, and slots between render ticks are holds, so `-r 25` fits every setting.
5. **The legacy robot and the people move in the tick that ends a substep**, so the state after
   an odd tick is exact at its sim time and the runner's RGS1 means what amr_sim's does.
6. **L1s is supported.** The runner's `--state-udp` sends one RGS1 record per substep (50 per
   second, enough for 25 frame slots; the design said 100); the mirror's `--source` picks the
   labels; take.sh's tier `l1s`; `--render-every 0` turns the runner's camera off.
7. **The recorder.** `grab`, `repeat` and `hold` return the frame index; `make_sensor` and
   `read_frame` are the one way to build and read the camera (the tick rate is
   `wire.CAMERA_TICK_RATE`, 0 = autotrigger); `segments()` gives per-segment counters.
8. **The exit path.** Pre-Kit checks, `paths.run_main`, `install_signals` (SIGPIPE ignored),
   `tool.pid`, meta.json's `exit_code` read by take.sh, signals forwarded by take.sh and its
   `--stop`.
9. **Batches.**
   - The takes run inside `with batch:`, which sends DONE on exit: ok, the abort's status,
     error or interrupted.
   - Each batch uses `batch.args`: the GO's scenarios, duration and seed.
   - `batch.take_dir(scn)` returns the batch directory; `batch.take_done(scn)` counts a take.
   - In `ctl.batches(a, pump=, drain=)`, `drain[0]` must be the `RxBuffer` (the RGM1 check).
   - A signal while waiting for a GO ends `batches()` with `stopped_idle`; the runner exits 0.
   - `Control.history` (read-only) lists every accepted batch with its status, also one that
     ended before `batches()` yielded it (no-rgm1 in serve mode, a batch directory that could not
     be made, a signal during the RGM1 wait); the runner builds meta.json's `batches` from it.
   - Before its first GO wait, and in serve mode after each batch, the runner drops what queued
     unread on its control, RGM1 and decision sockets (meta.json `counters.flushed`). A GO of
     another batch that arrived during the last take is counted there, not in `go_ignored`.
10. **GateCore** gains the keywords `batch=`, `take=`, `recorder=`, `info=` and `state_to=`.
    `status` may be a tuple of files (stderr and status.log).
11. **GO carries the batch definition.** Besides the batch id, GO carries scenarios, duration,
    seed, the target binaries' source commit, the SFX and both binaries' sha256. The batch script
    decides what runs, and the sha256 values reach meta.json. The relay's command line follows
    (`--scenarios`, `--duration`, `--seed`, `--commit`, `--sfx`, `--bin-sha`).
12. **More robust control.** DONE is sent 3 times, 50 ms apart, from the bound control socket.
    The statuses `bad-go`, `error` and `interrupted` are added, and so are exit codes 3, 7, 8, 9,
    10, 11, 12, 77 and 128 + N. A signal never suppresses DONE: one DONE with the batch's own
    status goes out before the KeyboardInterrupt propagates (its repeats may be cut short).
13. **Backstops from the batch.** The relay's `--max-seconds` counts from the ACK and covers the
    RGM1 wait, each take's quiet and the takes (`wire.relay_max_seconds`); the guard's and the
    gate's `--seconds` and the L0 `timeout` follow the batch (`wire.guard_seconds`,
    `gate_seconds`, `l0_timeout_s`), equal to tools/gate_test.sh's for five 45 s takes.
14. **Durations are whole steps** (`wire.check_whole_steps`) in every parser and in GO.
15. **Per-batch directories.**
    - Per-take files go to `<outdir>/batchNN/`, because a serve-mode process runs several batches
      and per-take names would collide.
    - `--json-out` (default `<outdir>/summary.json`) is one list over all takes of the process,
      rewritten after each take.
16. **New files.** `frames.csv` maps every video frame to sim time, next to meta.json's
    `segments`. state100.csv starts with a `# meta` line, as run.csv does.
    `bench_<scenario>.json` holds the information-only timing; `tool.pid` the tool's PID.
17. **Runner flags.**
    - `--motion` accepts only `legacy`: amr_sim's tuned planner needs the tuned robot's internal
      state.
    - `--plant-model` defaults to physx with `--world isaac` and to legacy with `--world 2d` or
      `--robot primitive`; `--robot primitive --plant-model physx` drives our own articulated
      robot (scene_own.robot_articulation: a chassis and two wheel links, velocity drives,
      frictionless casters; no third-party asset; item 45).
    - `--physx-robot NAME=VALUE` (repeatable) sets that robot's switches (item 45) and is
      refused (exit 2) without `--robot primitive --plant-model physx`, or for an unknown or
      repeated switch or a bad value. `parse()` sets `a.physx_robot` to the resolved switches
      (`wire.physx_robot_switches`) for that robot, else None.
    - `--duration` defaults to 45 s (sim5) instead of amr_sim's 60 s.
    - `--camera` and `--state-udp` are new; `--realtime` is accepted and ignored.
18. **Flags of the other tools** are derived from the design's text (`cli.py` tables).
    - The mirror and smoke take `--outdir` with the alias `--out`.
    - The contact sheet is `--contact-sheet` (a switch) with candidate poses from
      `scene_own.contact_poses()`, or `--poses` (a JSON file: the standard library has no YAML
      parser).
    - `fake_gate --script` is a list of `steady | kill9[@T[+R]]`, one token per session.
    - The overlay gains `--segment`.
    - The smoke gains `--physx-robot` (item 17). `parse_smoke()` always resolves it (the
      defaults without it), and the switches are used by its builds of our primitive robot in
      robot mode physx.
19. **RGS1 key names and `t`.** The exact key names (e.g. `dec`, `v_robot`, `keepout`) and `t`
    (the end of substep j) are fixed here. state50.jsonl holds the datagrams verbatim, without
    arrival times.
20. **Label text.**
    - The L1 range label keeps the trailing period of the tiers table.
    - The L0 range label gains one.
    - An offline clip of an evidence run also gets the L0 range label: "the range label that
      applies".
    - A mock-monitor clip gets the rehearsal label.
21. **The fake gate's lease** is refreshed by its guard once per 10 ms period, as rg_guardd's
    frames refresh rg_gate's; decisions only set the held command and count toward re-arm.
22. **The physics scene** is created by `scene_isaac.build` (physx) at `wire.PHYSICS_SCENE_PRIM`
    with 100 steps per second; stray scenes of the assets are deactivated; the runner checks the
    scene and the device after play (`scene_isaac.check_physics`, exit 9).
23. **The container.** `-u 1234:1234`, every mount of `wire.CONTAINER_MOUNTS` (bootstrap creates
    them with ACLs; `up` refuses without them), `~/rg/in:/in:ro` for replay inputs pushed with
    `vm/push_src.sh --inputs`, and the asset cache image `wire.HUB_IMAGE` only with `RG_HUB=1`:
    off by default, because NVIDIA's 6.2 container page describes the Hub Workstation Cache as
    meant for a local workstation, not for multi-user servers or cloud deployments. The design
    started it from the first GPU session on; before G1 the owner chose no cache, which that
    page supports (README step 5; a local asset mirror has no tooling yet).
24. **Smaller fixes.**
    - Relay lines start `t=<s> relay ` so the status-line regex never matches them.
    - qnx_batch directories are `<UTC>_<l1|l0>`, and its default SFX is `isb<MMDDhhmmss>`; its
      meta.json has `wire.QNX_BATCH_META_KEYS`; it passes all four addresses to the relay.
    - The VM scripts use `RG_ISAAC_VM` and `RG_ISAAC_ZONE`, because `RG_VM` and `RG_VM_ZONE`
      name qnx-dev in `tools/release_copy.sh`.
    - `start_retry.sh` retries only capacity errors.
25. **abort-lag ends the process**, also in serve mode, because Kit's state is then suspect.
    `no-rgm1`, `no-decisions` and `bad-go` let a serve-mode runner wait for the next GO.

Changes made at integration, each requested by the group named or forced by a mismatch the
integration run found:

26. **The optional group** (integration run). `support.OPTIONAL_GROUPS = ("P",)`: the overlay's
    stub is named in a skip instead of failing the run, and `support.needs` skips a test that
    needs it (section 1.1). Every other stub still fails the run.
27. **Owners** (L3, L5, F3). `tests/test_world_isaac.py` (L3) and `tests/test_rg_isaac_run.py`
    (L5) moved into the tree; they and `tests/test_statelink_mirror.py` (F3) are listed in
    `support.OWNERS` and section 1.
28. **Module identity in every Kit tool** (L5). The mirror, the replay and the smoke import their
    body's modules before Kit, as the runner does, so `run_main`'s `assert_own` covers `amr_sim`,
    `mock_qnx` and the scene modules too (section 2).
29. **Whole-string patterns** (F2). The validation patterns of `wire.py` (batch id, commit,
    SFX, sha256, DONE detail, take, batch-directory and input names, RGS1's why, dec and reason)
    end in `\Z` instead of `$`, which also matched before a trailing newline: a GO with batch id
    `"abc\n"` was accepted. `_IPV4_RE` is unchanged (its input is stripped first).
30. **The calibration drives** (L3). `cli.SMOKE_CHECKS` gains `calibration` (after `kinematic`):
    `smoke_g1.py --only calibration` builds the physx stage the runner builds (env "none") and runs
    `world_isaac.calibrate` with drive shaping "none"; its report's `proposed` wheel radius and
    base go into `world_isaac.WHEEL_CALIBRATION`. With our articulated robot (the smoke's physx
    robot whenever `--robots` names it) the build takes the `--physx-robot` switches (the facts'
    `physx_robot`). The facts' `physx` (`physx_facts()`) is read before the drives, so a drive
    that raises keeps it. Two sub-steps follow the drives:
    - `look`, on the same world: 0.5 m/s for 2 s from the start in the runner's own tick order
      (`update_fabric` on render ticks only; on each of them draw, render and the frame read; no
      wrapper made and nothing else rendered in between). The start state is drawn once before
      the noise renders. It fails when physics moved the robot less than 0.5 m or the frames do
      not show the move (`look_moved`: the run's first and last frames differ beyond the noise
      floor; None when the sensor gave too few frames); stills `look_start` and `look_end`.
    - `fidelity`, after that world is closed: a new `WorldIsaac(h, "physx", "legacy")`,
      `rest_check`, then `parity_check` against `World2D("legacy")`. Information only: out of
      bounds is a fact, an exception fails the sub-step.
31. **world_isaac** (L3). `WheeledRobot` is built on `world_isaac.articulation_root(h)` (the one
    prim under `h.robot_path` with `ArticulationRootAPI`) and gets no positions or orientations:
    the robot stays where `scene_isaac.build` put it. `view()` reports the robot prim's frame,
    through the root link's full start transform (a tilt over 30 degrees, a prim height more
    than `ROOT_Z_TOL_M` (0.1 m) from `h.robot_z`, below (the robot fell) or above (it was
    lifted), or a non-unit orientation raises). Further public names: `calibrate`,
    `calibrated_geometry`, `articulation_root`, `WHEEL_CALIBRATION` (its `'primitive'` entry for
    our articulated robot, None until calibrated), `motion_stats()` (physx: the largest tilt and
    the height range since the last reset), `physx_facts()` (physx: what the articulation's
    tensor-backend getters hold; a failed read is recorded as `<key>_error`, never raised),
    `rest_check` and `parity_check` with `PARITY_SCRIPT` (information only: out of bounds is
    `ok` false, never raised; parity needs drive shaping "legacy" and compares with
    `World2D("legacy")`), and the constants of the module docstring. `calibrate`'s report holds
    `physx_facts()` as `physx` and each drive's `max_tilt_deg` and `z_span_m`, with a note for a
    tilt over `TILT_NOTE_DEG`. A physx robot without identified wheels (`wheel_geometry` None)
    exits 9.
32. **scene_isaac** (F5). `SceneHandles` gains `stage`, `res`, `robot_z` (the root height that
    puts the robot's lowest point on z = 0), `bodies_disabled`, `placement_source`, `hidden`,
    `robot_physics_disabled`, and for our articulated robot `robot_tuning`, `physx_robot` and
    `look_path`; `asset_root` is None when nothing is referenced.
    `describe(h)` adds seven keys after the documented ones (`bodies_disabled`,
    `placement_source`, `robot_z`, `hidden`, `robot_physics_disabled`, `robot_tuning`,
    `physx_robot`): readers never compare exact key sets. `update()` also draws our articulated
    robot's twin and Decor flush (item 45), and never writes a physx robot's own prim.
    `wheel_geometry` is None also for an asset robot whose wheels its joint names do not
    identify (our primitive robot has it only when articulated: read from the stage and checked
    against `robot_articulation()`). After `set_camera_pose`, `h.camera` is None and `update()`
    leaves the camera alone. The camera is posed through our own USD translate and orient ops
    (`look_at_wxyz`, image-up +y), not `ViewportManager.set_camera_view`, which has no up vector.
    `CAMERA_PRESETS["C2"]` gains `target_height_m`. `contact_poses()` drops candidates whose eye
    lies inside a rack and adds three in-area ones. The sign hangs from rack 0's upright, with
    no floor posts.
33. **The recorder and the replay** (F4). `counters()` gains `frames_queued` (the writer's
    backlog; the offline pass waits on it so it never drops a frame); written, repeated and held
    frames count when their index is given, so a per-take diff of `counters()` is exact. A repeat
    or hold before any image returns None (`frames_dropped`); after `warm_up`, the checked first
    frame is the previous image (frames.csv `sim_t` nan). Without an opener `FrameWriter` writes
    only to an existing FIFO. meta.json's `recording` holds `Recorder.counters()`, a superset of
    the listed keys. The replay's segment label is `i<N>.<scenario>`, N the 1-based track index
    in render order; its pre-Kit order is outdir, meta, pid, then the inputs.
34. **plant** (L1). `VirtualTimePlant.rx` (read-only) is the receive buffer it drains: core
    reads `stamp_source` and `rcvbuf_effective` there. The stamp rules are in section 3.
35. **statelink and the tap** (F3). `drain()` logs and counts every valid record, but keeps for
    display neither a duplicate or older seq of its run (`seq_back`) nor a record of an earlier
    run that arrives after a newer run started (`latest()` is the newest kept one). `at()`
    interpolates only between kept records of one run at most `MIRROR_HOLD_S` of sim time apart;
    otherwise it shows the earlier record while it arrived within `MIRROR_HOLD_S` of t, else
    nothing. A run first seen at seq s counts s - 1 lost, so a
    run joined late fails `judge_mirror`. The tap's seq is j + 1; a whitespace-only
    `RG_STATE_UDP` is refused like any malformed value. `oversize` and `invalid_oversize` are
    the same count. `--max-seconds` counts from the start of the frame-slot loop, `--idle-exit-s`
    from the last record (before the first, from the sink's creation).
36. **The relay** (L4). Legs 1 and 3 forward only after this batch's ACK (earlier datagrams are
    counted in `drop_a`/`drop_d`), socket C is read first in each round, and `step()` reads at
    most `relay.DRAIN_LIMIT` (1024) datagrams per socket per round. The runner sends no RNG1,
    RGP1 or pose datagram of a batch before its ACK (`wire.py` section 5), so none of its
    datagrams is dropped for that.
37. **The runner** (L5). The pre-Kit steps of section 3; with `--start-on now` it binds an
    OS-assigned 127.0.0.1 control port, never `--control-port`; `summary.json` holds one element
    per take that left a summary, an aborted take included.
38. **cli and paths** (F1). `--seed` is limited to 0..2^31-1 (the range a GO carries) in
    `parse()` and `parse_fake_gate`; abbreviated options are refused; each `parse_*` docstring
    lists its further checks under "Also:". `run_main`'s exit phase and code mapping are in
    section 3.
39. **Documentation only.** The interpretations in `wire.py`'s comments: the isaac block's
    `ticks` is the planned count while `counters.ticks` and `steps` count what completed;
    `min_distance_m` is null when no substep completed; `stamp_source`; the frames.csv segment
    labels; the summary list; the mirror rule's head-of-run loss and `MIRROR_HOLD_S`. The VM
    scripts' dry run (section 7) and `pgrep` (section 3). The wall-clock switch is
    `RG_WALLCLOCK_TESTS=1` only.

Changes made at the completeness review, each forced by a finding of that review:

40. **The fake label source** (the runner, F3, P). Takes against `fake_gate.py` were labelled as
    QNX runs. `wire.LABEL_FAKE` and the source `"fake"` are added to `LABEL_SOURCES` and
    `MIRROR_SOURCES`; `wire.go_proves_target(go)` and `wire.l1_label_source(plant_model, *,
    qnx_ip, go, peer)` decide a runner batch's labels (the L1 labels only for a GO with a clean
    commit and both binaries' sha256 from a controller outside 127.0.0.0/8, with `--qnx-ip`
    outside it; else fake); `wire.is_loopback_ip` is added to section 14. The runner passes the
    batch's source to `GateCore` as `info["label_source"]` (the isaac block's labels; without it
    the plant model's, as before), lists `label_source` in each meta.json batch, notes why a
    batch is fake, and its meta.json labels become the fake label once a batch is.
    `statelink.StateSink.run_counters()` gains each run's `"sender"` (`statelink.sender_text`),
    `wire.MIRROR_SEGMENT_KEYS` gains `"sender"` after the run counters; the mirror's tier follows
    its take directory (`mirror_tier`), and with `--source l0` its meta.json
    `counters.loopback_runs` lists runs from a 127.x sender (with a note).
41. **The overlay** (P). Implemented with the stub's API. The HUD lines are `t=<sim t floored to
    0.1 s>`, `decision <dec>/<reason>` (`decision -` while the gate is latched: a latched gate
    passes no command whatever the guard decides, and the decision column holds the latest
    decision observed, after a kill -9 the dead guard's until the new guard decides) and
    amr_sim's status-line gate text (`gate LIVE <out>`, `gate LATCHED <latch>`, `gate none`),
    then the labels (wrapped at spaces only); a frame whose
    `frames.csv` sim_t is nan gets the labels only. The script is written with FFmpeg's two
    escaping levels and, with `--segment`, ends in `trim` and `setpts` (the segment's frames must
    be one contiguous range); `ffmpeg_command(frame_range=...)` adds `-frames:v`, and the script
    goes in with `-filter_script:v` (Ubuntu 24.04's ffmpeg and later ones). RUN_LOG may be any
    log `replay_data` reads (a `state50.jsonl` by the segment's run id). Before anything is
    written the labels are checked against the log (`motor_source`, the runner's own labels, no
    L1 label for a take of `--world 2d`; a state100.csv through its take's
    `<scenario>_summary.json` next to it, `log_meta`, and without one only fake or mock) and the
    take's meta.json next to `--frames` (exit 2). Further public helpers: `t_text`,
    `gate_latched`, `gate_text`, `decision_text`, `wrap_label`, `read_frames`, `load_track`,
    `frame_times`, `frame_hud`,
    `escape_text`, `drawtext`, `build_script`, `plan`, `log_meta`, `label_problems`,
    `script_path_for`, `has_drawtext`. Exit codes: 0, 1 (ffmpeg), 2, 9 (no `drawtext` in the
    host's ffmpeg among them).
42. **`RG_CPUSET`** (F6). The README's advice to keep Kit's threads off the fake gate's CPU had
    no means: `vm/container.sh up` passes `--cpuset-cpus "$RG_CPUSET"` when it is set
    (`wire.ENV_CPUSET`; a malformed list exits 2).
43. **qnx_batch.sh's COMMIT** (L4). The refusal states the rule it applies (`wire.COMMIT_RE`: 7 to
    40 lower-case hex digits, optional -DIRTY), and a batch whose commit is `unknown` or DIRTY
    runs with a warning (its `--l1` takes are labelled fake by the runner).
44. **The README's checks** (F1). `tests/test_cli.py` matches every "G1 check:" comment of the
    code with one checklist line of the README, checks the start order of the bring-up loopbacks,
    runs the README's amr_sim lines through amr_sim's own parser (nothing runs), and checks the
    asset cache decision and the checks before an upload.

Changes made for G1b:

45. **Our articulated primitive robot** (F5, L3, F1; `--robot primitive --plant-model physx`).
    - **The robot.** `scene_own.robot_articulation(switches)` (pure) describes it with our own
      numbers and no third-party asset: robot_parts() on three rigid links side by side under
      `wire.ROBOT_PRIM` (`chassis_link`, 20 kg, the root body, and two 1 kg wheel links), two
      revolute wheel joints with angular velocity drives (stiffness 0, the damping authored per
      degree, at most 5 N m), sphere colliders of the wheel radius on the wheel links, and two
      frictionless caster spheres just above the floor; every collider is an invisible guide.
      `scene_own.build(..., articulated=True, switches=...)` authors it (`OwnHandles` gains
      `robot_root`, `robot_links`, `robot_joints`, `robot_materials` and `robot_look`).
      `scene_isaac` checks the wheels on the stage against it (`own_wheel_geometry`, within
      1 mm) and sets before play what UsdPhysics has no attribute for
      (`tune_own_articulation`: the casters' friction combine mode, a sleep threshold of 0).
      The kinematic primitive robot is unchanged.
    - **The switches** (`wire.PHYSX_ROBOT_DEFAULTS`, `PHYSX_ROBOT_CHOICES` and
      `PHYSX_ROBOT_RANGES`, resolved by `wire.physx_robot_switches`; `--physx-robot`, items 17
      and 18): `root` (the ArticulationRootAPI on `chassis_link` or on `wire.ROBOT_PRIM`),
      `look`, `flush`, `combine` (the casters' friction combine mode), `gap_mm` (their clearance
      above the floor) and `damping` (the wheel drives', per radian).
      `scene_isaac.physx_switches_of` resolves them before any Isaac import, `h.physx_robot`
      holds them, and `describe()["physx_robot"]` records them (meta.json `scene`).
    - **look=twin**: `wire.ROBOT_PRIM` is made invisible after its bounds and joints are read
      (its links still simulate), and robot_parts() again under `wire.LOOK_PRIM` are posed by
      `update()` through an XformPrim at (x, y, 0) with yaw th of the drawn state (in the
      runner, the physics read-back). **flush=decor**: `update()` also writes the Decor group's
      unchanged pose through an XformPrim, after the USD op writes of our layer. Neither writes
      the robot's own prim.
    - **world_isaac**: the height guard (`ROOT_Z_TOL_M`), `motion_stats()`, `physx_facts()`,
      `rest_check` and `parity_check` (item 31).
    - **The smoke**: `robot` reads the articulation back from the stage
      (`robot.primitive.articulation`: `articulation_problems` is [] when the stage holds
      `robot_articulation()` of the switches), and `calibration` gains the `look` and
      `fidelity` sub-steps (item 30). Our robot is the physx checks' robot whenever `--robots`
      names it.

Changes made for G2:

46. **The rack overlap scan** (P; `rg_isaac_overlaps.py`, `rgisaac/overlaps.py`). amr_sim's people
    know nothing of the racks (a person walks round a slowed robot on a 0.9 m circle;
    `amr_sim.SHELVES` is drawing only), and the 3D scene draws the logged positions as they are,
    so a mannequin can stand in a rack. The model is not changed: every take's log is scanned
    before cutting, and clips are cut around the windows. The scan reads any log `replay_data`
    reads; each body is a disc of `wire.PERSON_RADIUS_M` round the logged centre, each rack the
    footprint in the log's meta `shelves` (else `amr_sim.SHELVES`), and a person moves in a
    straight line between samples. Per person and rack, each episode with any overlap gives its
    start and end, the peak overlap (`radius - rack_sd`, the centre's SIGNED distance, so a
    centre inside counts in full), when it peaked, the time with the body more than
    `--threshold` (0.05 m) inside, and whether the centre went inside; per log, the windows
    above the threshold. A table, or one JSON object with `--json`, on stdout; a log is shown as
    given with the home directory as ~ (`cli.mask_home`), never made absolute, in every note and
    usage error too (the scan's parser masks argparse's own messages). Exit codes 0, 1 (an
    episode's peak above `--fail-above`: after the whole report, with a note on stderr; an
    unexpected error also exits 1, with a traceback instead), 2, 9 (a log that cannot be read:
    nothing is reported). `cli` imports nothing of group P: `mask_home` is F1's, and
    `overlaps.THRESHOLD_M` is the `--threshold` default of `cli.OVERLAPS_FLAGS`.
    Contract changes: `cli.OVERLAPS_FLAGS`, `FLAGS["overlaps"]`, `PROGS["overlaps"]`,
    `cli.parse_overlaps` and `cli.mask_home`; `rg_isaac_overlaps` in `support.ENTRY_SCRIPTS` and
    its three files in `support.OWNERS` (group P); `"overlaps"` in `rgisaac.__all__`.

## 10. Points this contract left to G1 and G1b

G1 and G1b have taken place. From G2 on, the takes run our primitive robot on our 2D motion
model, not the physx plant (README, The robot of G2), so the points about the PhysX
articulation no longer apply to them.

These are not decided by this contract. Record the findings in the smoke report or the take's
meta.json:

- DifferentialBase joint names and wheel geometry, and the wheel order that
  `apply_wheel_actions` expects;
- whether `setup_simulation(device="cpu")` is accepted, and the physics facts
  `scene_isaac.check_physics` reads back (steps per second, device, stray scenes);
- the CameraSensor array device, and `get_data(out=...)`;
- the camera tick rate: whether `tick_rate=0` (autotrigger) gives one fresh frame per
  `render()` while the timeline plays, or `None` is needed; whether the timeline still plays
  after minutes of `render()` pumping (the mirror runs for hours);
- the signal dispositions inside Kit (does Kit replace Python's SIGINT, SIGTERM, SIGHUP or
  SIGPIPE handlers before `install_signals` runs);
- whether `./python.sh -c 'import sys; sys.exit(7)'; echo $?` prints 7, and whether a SIGINT
  sent with `docker exec isaac-sim kill -INT <pid>` reaches the tool as KeyboardInterrupt;
- whether physics stepping and the sockets keep working for a whole take with no app update
  (`--render-every 0`, L1s), and the RAM of a second Kit process;
- confirm the Nova Carter test asset path (`wire.ROBOT_ASSETS`, taken from the 6.2
  documentation; `wire.HUB_IMAGE` matches NVIDIA's 6.2.0 container page and is unused with no
  cache), and the DifferentialBase path
  (`/Isaac/Robots/IsaacSim/DifferentialBase/differential_base.usd`: not listed on the 6.2
  wheeled-robots asset page, so `smoke_g1 --only robot,deps` must find it and its LICENSE);
- the camera presets, chosen from the contact sheet;
- the footprint and person-radius values against the asset's bounding box;
- `h264_nvenc` in Ubuntu's ffmpeg (else take.sh's `--codec x264`);
- `SO_TIMESTAMPNS` in the container's Python, and the effective `SO_RCVBUF`;
- the asset cache: no cache was chosen (README step 5); the second identical smoke launch shows
  whether the stage's assets are fetched again, and whether a local mirror is needed;
- the HUD overlay's ffmpeg: `drawtext` on the host where the overlay runs, and a default font
  that renders there (README, The HUD overlay);
- our articulated robot: whether PhysX parses `chassis_link`'s ArticulationRootAPI with its
  sibling links and joints as one articulation (else `--physx-robot root=robot`);
- whether the visible parts under a link PhysX moves render at the physics pose after
  `step(update_fabric=True)` and `render()` (the calibration's look sub-step; else
  `--physx-robot look=twin`);
- whether USD op writes of our layer show without an XformPrim write after them (the kinematic
  check's `mannequin_flush`; else `--physx-robot flush=decor`, or `look=twin`);
- the units of the tensor-backend gains: `get_dof_gains` states none (per degree, as the
  DriveAPI authors them, or per radian; `calibration.physx` records them).

Still open: whether runs that use the optional legacy pose path (relay leg 3) need a label of
their own; none is defined, and leg 3 stays off.

## 11. The robot-camera range (opt-in)

A person detector (YOLOX-S) on the images of four simulated robot cameras, with the simulator's
depth at each box, and the front depth image's near field can give the range. It is a demo input
on the unauthenticated path, not a safety sensor. The guard, the gate and their proof are
unchanged; only the range they get changes.

- **Opt-in.** With `--range-source truth` and `--people-look capsule` (the defaults) every take
  is as before, file for file (the golden status tests pass unchanged).
- **Modes.** Shadow (`--range-source shadow`): RNG1 carries the simulated range and the camera
  range is logged beside it. Camera (`--range-source camera`): RNG1 carries the camera range.
  Both need `--world isaac`, `--robot primitive` with the legacy plant, `--render-every 4
  --render-phase 0`, no `--state-udp` (RGS1 cannot carry -1.0) and a pinned `--cam-model`.
  Camera also needs `--people-look figure`: the detector misses the capsules, so the guard would
  get "nobody" next to them.
- **The cameras** (`scene_isaac`): four `wire.RobotCamera`s (name, prim, mount, yaw_deg,
  pitch_deg, res_hw, fx) under the robot prim, with one lens (`CAM_FOCAL_MM`,
  `CAM_H_APERTURE_MM`, `CAM_CLIP_M`: 110 deg across). `wire.CAM_FRONT`: `ROBOT_CAMERA_PRIM`, its
  lens at `CAM_MOUNT_M` in the robot frame, pitched `CAM_PITCH_DEG`, `CAM_RES_HW`, fx = fy =
  `CAM_FX_PX`; people and the near field. `wire.CAM_SIDES`: left, right and rear (yaw +90, -90
  and 180 deg), 640x360; people only. Every render grabs the RGB and depth of all four
  (`CAM_RGB_ANNOTATOR`, `CAM_DEPTH_ANNOTATOR`). A grab shows the scene `CAM_LAG_RENDERS` renders
  earlier, so its image time and robot pose are those of that render. At set-up the runner and
  smoke_cam render until all four give both images, at most `WARMUP_FRAMES` +
  `WARMUP_EXTRA_MAX` renders (else exit 9).
- **A person's distance** (`camgeom.axis_point`): the `CAM_DEPTH_PCT` percentile of the finite
  depth in the box's middle (`CAM_DEPTH_BOX_W` of its width, `CAM_DEPTH_BOX_H` of its height),
  placed on the body axis `CAM_AXIS_OFFSET_M[look]` further along the box centre's bearing, in
  the camera's own frame (its mount, pitch, fx and image centre), turned by its yaw into the
  robot frame, and measured in the floor plane from the robot's centre: the meaning of the
  simulated range.
- **Side and rear detection** (`camworker.detect`): the image at the top-left of a `CAM_RES_HW`
  canvas of `CAM_PAD_VALUE`, so the detector sees it at half scale (YOLOX-S misses the figure
  when it fills the frame). Boxes keep the image's pixels; a box with x1 >= its width or y1 >=
  its height is dropped; nothing is clipped.
- **Near field** (`camgeom.near_point`), as a real AMR's protective field: whatever the front
  depth image shows in the robot's path counts, person or not. Every `CAM_NF_STRIDE`-th row and
  column with a finite, positive depth gives a point in the robot frame (`axis_point`'s camera
  model). Inside: `FOOTPRINT_HALF_LENGTH_M` < x <= the field's length (from the robot's centre),
  |y| <= `CAM_NF_HALF_WIDTH_M` (the path corridor: the footprint's half width + 0.05 m; the
  planner passes racks at about 0.34 m from the robot's centre), z within `CAM_NF_Z_M` (the
  floor never counts, nor the range line scene_own draws 0.15 m up for the video). With at least `CAM_NF_MIN_POINTS` inside, the near point is the inside
  point at the `CAM_NF_PCT` percentile of their distances from the robot's centre in the floor
  plane; else none. The front camera does not see below its lowest ray, so near the robot only
  tall things count: at 1.0 m from the robot's centre only what is above about 0.58 m, and the
  floor is first seen at about 1.6 m.
- **Field switch** (`camrange.nf_length`), as real AMRs switch protective fields: the field's
  length is `CAM_NF_LENGTH_M` (the guard's outer zone), or `CAM_NF_SPIN_LENGTH_M` while the
  robot spins in place: |yaw rate| > `CAM_NF_SPIN_RAD_S` (the angle wrapped) and its centre's
  speed < `CAM_NF_SPIN_MPS`, both from this grab's (t, x, y, th) and the previous grab's. The
  first grab is not spinning. The length goes to the worker with the grab's frame.
- **The worker** (`camworker`): a daemon thread with a one-deep mailbox in which the newest
  frame wins; the step loop never waits for it. A frame holds the front camera's images and,
  in turn, one side or rear camera's (`camrange`: left, right, rear, one per grab, so each is
  refreshed every third frame and the held person carries the nearest between its turns; one
  without an image at its turn leaves that frame front-only; nothing goes while the front camera
  has no image); every person box of every image in the frame becomes a world point. Any exception or invalid frame (any
  camera's) faults it for the rest of the take. A person box without usable depth does not: it
  makes that frame's result invalid (points None), and the box is never dropped. Each result
  also carries the front depth image's near point in the world (`near`; None without one),
  whatever the boxes give.
- **The value sent** (`camrange`), each step: the nearest of the newest result's people, a
  person missing from it (held for `CAM_MEMORY_S` after its last image) and the newest result's
  near point (never held); each closes at `CAM_VPERSON_MPS` from its image's time, but a closing
  distance never goes below `CAM_NF_FLOOR_M`; nobody and no near point: `CAM_NOBODY_M`;
  `CAM_INVALID_M` (-1.0: the guard stops) when the newest result's image is older than
  `CAM_MAX_AGE_S`, before the first result, after a fault, or while the newest result is
  invalid (the held person stays held).
- **Logging.** In shadow and camera takes run.csv appends `CAM_RUN_COLUMNS` (their meanings in
  the meta's `appended_columns`) and the meta gets `range_source`; `range_m` is the value sent.
  `cam_near_m` is the near point's distance in that step: `CAM_NOBODY_M` without one,
  `CAM_INVALID_M` with the invalid range.
  After each such take the runner notes `take LABEL: camera stats {json}` on stderr
  (`CamRange.stats()`, diagnostics only): grabs and frames put, grabs without an image per
  camera, the grab's wall ms, the steps by outcome (valid, fault, no_result, points_none,
  too_old), the newest result's age per step, and the worker's frames, wall ms per frame and
  from put to result, mean ms of the near point and of each camera, boxes and invalid frames
  per camera.
- **Labels.** `labels_for(source, offline, range_source="camera")` gives `LABEL_RANGE_CAM` (the
  nearer of the people the detector finds in the four cameras and anything in the robot's path
  within `CAM_NF_LENGTH_M`, `CAM_NF_SPIN_LENGTH_M` while turning in place) and `CAM_DEPTH_NOTE`
  in place of the L1 range label; `look="figure"` adds `CAM_FIGURE_NOTE`. The runner records
  these labels; `CAM_DISCLAIMER` stands in the README.
