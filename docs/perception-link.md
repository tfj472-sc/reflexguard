# Perception link: perception under attack makes the safety domain more conservative

`rg_perceptd` ([perception-budget.md](perception-budget.md)) already bounds its
own work and time under sponge input, and reports what happened in a 48-byte
status datagram per frame. This document describes how `rg_guardd` consumes
those datagrams and turns them into a **deadline-aware degradation ladder**: the
worse the perception stage is doing, the slower the robot may move. Everything
runs inside QNX; nothing on the Linux side is trusted for it.

## Design

| Item | Value | Why |
|---|---|---|
| Thread | `perception_thread` in `rg_guardd`, `SCHED_FIFO` 52, created with **explicit attributes** (`PTHREAD_EXPLICIT_SCHED`) | priority order main 70 > control 60 > sensor 55 > **perception 52** > intake 50; a status must be absorbed before the next proposal is decided; explicit attributes so it never inherits main's 70 (lesson in [timing-design.md](timing-design.md)) |
| CPU | runmask to one CPU, auto = `ncpu - 2` (CPU 4 on the 6-CPU target), `--percept-cpu N` | never CPU 0 (system) and never the last CPU (control loop); CPU 1 is `rg_perceptd`'s default |
| Input | UDP 47803 (`--percept-port`), `recv()` with a 200 ms timeout so the thread sees `stop_all` | continues the guard's 47800-47802 and `rg_perceptd`'s default destination |
| Validation | exactly 48 bytes, magic `RGP1`, version 1; anything else is ignored and counted (`ignored=`) | the proposal port uses the same 4 magic bytes, so length and version matter |
| Shared state | `{rx_ns, bad_hist, last_frame, have, label}` under the existing mutex `mu`; the intake reads it in the same critical section as the sensor snapshot | one lock, no new lock order |
| Memory | fixed buffers, a 32-bit shift register for the frame history, no allocation in either loop | bounded, constant work per datagram and per decision |
| Failure | if 47803 cannot be bound, or the FIFO 52 thread cannot be created, the guard keeps running with the link **off** (state ABSENT; under `--perception-required` that means no motion). There is no fallback to `NULL` attributes | the guard's other duties do not depend on perception |

### A frame is "bad" when

* `truncated = 1` (NMS work budget hit or partial result after a CPU cutoff), or
* `degraded = 1` (no result within the CPU budget), or
* flags bit1 `cpu_cutoff`, bit2 `degraded` or bit4 `late` are set, or
* `cpu_us >= --percept-cpu-us` (default 40000 = spec `perception_budget_us`; 0 disables), or
* the frame id jumped (`frame_id > last + 1`): `rg_perceptd` dropped periods because it overran.
  The missed frames count as bad as well. A smaller frame id is taken as a sender restart.

### States (evaluated per decision, at the proposal's arrival time)

| State | Condition |
|---|---|
| ABSENT | no valid status received since the guard started |
| STALE | last valid status older than `--percept-stale-ms` (default 300 ms) |
| DEGRADED | a bad frame among the last `--percept-window` frames (default 10 = 1 s at 10 Hz), or the last status older than 2 periods (`2 x --percept-period-ms`, default 200 ms) but not yet stale |
| HEALTHY | otherwise: fresh status within 2 periods and no bad frame in the window |

## Policy

Applied in the intake after `rg_decide()` (and after the deadline and replay
overrides), before the decision is encoded. It **never relaxes** a decision:
STOP and REJECT pass unchanged, and an ACCEPT/CLAMP can only become a slower
CLAMP or a REJECT. No new wire reasons are introduced.

| State | `--perception-required` off (default) | `--perception-required` on |
|---|---|---|
| ABSENT | no change (keeps existing tests and deployments without `rg_perceptd` working) | motion -> REJECT, reason SENSOR_INVALID (`percept_stale_rejects`) |
| HEALTHY | no change | no change |
| DEGRADED | cap the applied speed at the zone limit **one level stricter** than the measured range's zone: 1.5 -> 0.5, 0.5 -> 0.25, 0.25 -> 0 m/s. If the cap tightens the decision: CLAMP, reason ZONE_LIMIT, `vx, vy, wz` scaled by the same factor (`percept_caps`) | same |
| STALE | same as DEGRADED (cap) | motion -> REJECT, reason SENSOR_INVALID (`percept_stale_rejects`) |

Notes:

* A decision already at or below the cap is left as it is (not counted).
* A standing-still request (`v = 0`, `wz = 0`) is never rejected for missing perception.
* The ZONE_LIMIT reason is reused for the cap, so receivers need no change; the
  guard's `STATS` line distinguishes it by `percept_caps`.
* The cap uses the zone table from the spec (`separation.zones`) and the range
  from the independent sensor, never data from the perception stage itself.

### Thresholds (command-line options)

| Option | Default | Meaning |
|---|---|---|
| `--perception-required` | off | STALE/ABSENT reject motion instead of capping |
| `--percept-port N` | 47803 | status datagram port |
| `--percept-period-ms N` | 100 | `rg_perceptd` period; HEALTHY needs a status within 2 periods |
| `--percept-stale-ms N` | 300 | no status for longer -> STALE |
| `--percept-window N` | 10 (1..32) | bad frame among the last N -> DEGRADED; also the recovery time (N clean frames) |
| `--percept-cpu-us N` | 40000 | frame `cpu_us` at or above this is bad (0 = off) |
| `--percept-cpu N` | auto (`ncpu-2`) | CPU for the perception thread; CPU 0 and the last CPU are refused (stays unpinned) |

### STATS additions

`| percept state=... required=... rx= ignored= bad_frames= gaps= percept_caps= percept_stale_rejects= decisions_absent= healthy= degraded= stale= pin_rc= prio_rc= | by_label clean=caps/decisions sponge=caps/decisions other=...`

`by_label` groups decisions by the `label` byte of the **last** status
received (0 clean, 1 sponge, 2 other, as written by `tools/frames_mix.py`). It
is test evidence only; the policy never looks at the label.

### Security note

The status datagram is not authenticated by default (opt-in since the link tag:
`rg_perceptd --keyfile PATH` and `rg_guardd --percept-keyfile PATH`, see
[`docs/auth-integration.md`](auth-integration.md) sections 4 and 8; the guard's check is
host-tested only, and `rg_perceptd --keyfile` compiles but has not run on the target). A
forged "degraded" or a missing status can only make the guard more
conservative. A forged "healthy" stream can at most hold the guard at its
baseline behaviour (the policy never relaxes below what `rg_decide()` allows),
so the link cannot be used to raise speed. Under `--perception-required` a
forger on the network could keep motion enabled while the real `rg_perceptd` is
dead. `rg_perceptd` sends to 127.0.0.1 by default, but the guard listens on
:47803 on every interface and has no option to listen on loopback only, so give
both the link key before relying on that mode in deployment.

## Tests

`tools/percept_link_test.py` runs on the build host (the Linux VM that runs QEMU
with the target; [README §2](../README.md#2-build-for-qnx)) against the target
(`192.168.122.146`); the guard runs **without** `--require-auth` and the
proposals are unsigned (source = operator, 1.4 m/s request, range 3.0 m unless
stated).

* `policy` mode emulates `rg_perceptd` status datagrams at 10 Hz in phases
  (absent, healthy, junk, degraded, recover, frame-id gap, silent, STOP case)
  and checks each decision.
* `observe` mode only sends proposals while the real `rg_perceptd` feeds the guard.

Full logs: [results/perception_link_qnx_target_2026-11-30.txt](../results/perception_link_qnx_target_2026-11-30.txt).

## Results (our own software only)

QNX 8.0 Quick Start target in QEMU (6 CPUs) on the build host, a shared cloud
VM, 2026-11-30. These are counts and times of **our programs in our virtualised
setup** (our code, QEMU in a shared VM, not WCET, not a property of QNX).

### Emulated status (policy mode)

| Phase | Request | Expected | Not required (run A) | Required (run B) |
|---|---|---|---|---|
| absent | 1.4 @ 3.0 m | unchanged / REJECT SENSOR_INVALID | 10/10 ACCEPT 1.4 | 10/10 REJECT SENSOR_INVALID |
| healthy | 1.4 @ 3.0 m | ACCEPT 1.4 | 20/20 | 20/20 |
| junk (bad magic, 40 B, version 2, all "truncated") | 1.4 @ 3.0 m | ignored, ACCEPT 1.4 | 20/20 (18 datagrams ignored) | 20/20 |
| degraded | 1.4 @ 3.0 m | CLAMP ZONE_LIMIT 0.5 | 20/20 | 20/20 |
| degraded | 0.4 @ 1.5 m | CLAMP ZONE_LIMIT 0.25 | 20/20 | 20/20 |
| degraded | 0.2 @ 1.5 m | ACCEPT 0.2 (below cap) | 10/10 | 10/10 |
| recover (15 clean frames > window) | 1.4 @ 3.0 m | ACCEPT 1.4 | 20/20 | 20/20 |
| frame-id gap | 1.4 @ 3.0 m | CLAMP 0.5 | 10/10 | 10/10 |
| silent (> 300 ms) | 1.4 @ 3.0 m | CLAMP 0.5 / REJECT SENSOR_INVALID | 20/20 CLAMP 0.5 | 20/20 REJECT SENSOR_INVALID |
| silent | 0.0 @ 3.0 m | ACCEPT (standing still) | 10/10 | 10/10 |
| person at 0.4 m | 1.4 @ 0.4 m | STOP (never relaxed) | 5/5 | 5/5 |
| verdict | | | **PASS** | **PASS** |

Control loop during both runs: 0 misses; decision time max 2.1 us (A), 58.8 us (B), below the 500 us deadline.

### Real `rg_perceptd` + `rg_guardd` (run C)

`rg_perceptd --frames demo_mix.csv --mode bounded --seconds 60` (alternating
5 s clean / 5 s sponge windows) and `rg_guardd` (perception not required) on
the target, operator proposals at about 20 Hz from the build host for 62 s.

| Measure | Value |
|---|---|
| status datagrams sent / received by the guard | 599 / 599 (0 ignored, 0 frame-id gaps) |
| bad frames (all sponge frames: NMS work budget truncated them) | 299 |
| decisions while the last status was a **sponge** frame (perceptd running) | **587, all capped to 0.5 m/s** |
| decisions while the last status was a **clean** frame | 526: 438 ACCEPT 1.4, 88 capped (the 10-frame recovery window after each sponge window) |
| decisions after `rg_perceptd` exited (STALE, not required) | 99, all capped to 0.5 m/s |
| decisions applied above 0.5 m/s while perception was degraded or stale | 0 |
| `percept_caps` total | 774 of 1212 decisions |
| guard control loop | 7508 cycles, 0 misses (deadline 5 ms) |
| guard decision time | avg 1.1 us, max 121 us (deadline 500 us, 0 deadline overrides) |
| `rg_perceptd` | 599/599 frames on time, 0 dropped, 299 NMS-truncated |
| threads (pidin, run D) | perception thread FIFO 52, runmask 0x10 (CPU 4); control runmask 0x20 (CPU 5) |

1-s timeline of the guard's decisions in run C (c = all capped, a = all accepted, m = mixed):

```
amcccccmaaamcccccmaaamcccccmaaamcccccmaaamcccccmaaamcccccccccc
```

Each sponge window is capped from its first frame (the first truncated status
moves the state to DEGRADED immediately); the guard returns to full speed one
window (10 frames, 1 s) after the last bad frame.

## Limits

* Frames are synthetic (`sponge_gen`); in bounded mode every sponge frame is
  truncated by the NMS work budget, so "sponge window" and "DEGRADED" coincide
  here. A real detector may produce truncations on benign crowded scenes too;
  then the cap is the intended conservative behaviour.
* The ladder has one speed step plus reject; finer steps (e.g. by how many
  frames in the window were bad) are possible within the same state machine.
* Freshness uses the guard's arrival time, not `t_done_ns`, so it also works
  when the sender's clock differs (emulation from the build host).
* The status datagram is unauthenticated unless `--percept-keyfile` is given (see Security note).
