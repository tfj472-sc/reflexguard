# Threads, priorities and CPUs, as built

This page lists every thread of `rg_guardd`, `rg_gate` and `rg_perceptd`. For each one it gives:

* its `SCHED_FIFO` priority, and how the thread gets it;
* the CPU it is pinned to (its runmask);
* what it waits in;
* which recorded output shows these values.

The page also lists what our SLM files set. It describes the code of this tree and our recorded target
runs as built. It adds no design reasons; where the code gives one, it is in the code's comments.

The target is the QNX 8.0 Quick Start Target Image under QEMU with 6 CPUs (CPU 0 to 5). The CPU numbers
below are for that target. The recorded values describe our own programs on that target, not QNX
itself ([results/README.md](../results/README.md)).

## `rg_guardd` ([`qnx/src/rg_guardd.c`](../qnx/src/rg_guardd.c))

`main()` starts at the priority it was launched with: `50f` under
[`qnx/config/slm-gate.xml`](../qnx/config/slm-gate.xml), or the shell's priority. It reads its key files
and drops its privileges (`--run-as`). It then switches itself to FIFO 70 and creates the other threads.

| Thread | Priority | How it gets it | CPU (6-CPU target) | Waits in | Recorded |
|---|---|---|---|---|---|
| main | FIFO 70 | `set_prio(70)` in `main()`, after the privilege drop | not pinned (runmask 0x3f) | `sleep(1)`; it prints a `STATS` line every 5 s and ends the run after `--seconds` or a SIGTERM/SIGINT | pidin `70f NANOSLEEP` (a) |
| sensor (UDP 47802) | FIFO 55 | created with default (`NULL`) attributes after main is at FIFO 70, so it starts at FIFO 70; its first statement is `set_prio(55)` | not pinned | a socket receive with a 200 ms timeout | pidin `55f REPLY` (a) |
| intake (UDP 47800, replies to 47801) | FIFO 50 | as the sensor thread: starts at FIFO 70, then `set_prio(50)` | not pinned | a socket receive with a 200 ms timeout | pidin `50f REPLY` (a) |
| control | FIFO 60 | as the sensor thread: starts at FIFO 70, then `set_prio(60)`; then it pins itself | the last CPU: CPU 5 (runmask 0x20) | `MsgReceivePulse()` on a private channel created with `_NTO_CHF_FIXED_PRIORITY`. The period timer (`timer_create(CLOCK_MONOTONIC)`, `TIMER_TOLERANCE`, 10 ms) sends a pulse that carries priority 60. Every cycle the thread checks its own policy and priority | pidin `60f RECEIVE` (a); runmask 0x20 (b); `ctl_prio_bad=0` in every guard `STATS` line of (c) |
| perception link (UDP 47803) | FIFO 52 | explicit attributes (`PTHREAD_EXPLICIT_SCHED`). If it cannot be created, the guard runs without it (no fallback thread) | `--percept-cpu`, by default CPU ncpu-2 with 4 or more CPUs: CPU 4 (runmask 0x10) | a socket receive | pidin `52f REPLY` (a); runmask 0x10 (b); `pin_rc=0 prio_rc=0` (c) |
| gate writer (`--gate` only) | FIFO 59 | explicit attributes | `--gate-cpu`, by default CPU ncpu-3 with 5 or more CPUs: CPU 3 (`--gate-cpu 3` in `slm-gate.xml`) | a semaphore (100 ms timeout), then one `write()` per new frame to `rg_gate`'s `/dev/rg_motor`, which it keeps open (reopened after an error) | `gate_pin_rc=0 gate_prio_rc=0` (c) |

* (a) pidin on the target, on an earlier build (2026-11-30, without `--gate`):
  [results/guardd_hardening_qnx_target_2026-11-30.txt](../results/guardd_hardening_qnx_target_2026-11-30.txt),
  section 5. With the test-only `--inject-pulse-prio-inherit` (the old pulse setting), the control
  thread showed `10f` (section 4; [timing-design.md](timing-design.md), Lessons).
* (b) [results/perception_link_qnx_target_2026-11-30.txt](../results/perception_link_qnx_target_2026-11-30.txt),
  run D: the control thread 0x20, the perception-link thread 0x10, every other thread 0x3f.
* (c) [results/gate_3cdf619_qnx_target_2026-12-11.txt](../results/gate_3cdf619_qnx_target_2026-12-11.txt),
  the guard's `STATS` lines.

`REPLY` in pidin means that the thread has sent a message and waits for the reply. On QNX a socket
receive is such a message, sent to the network stack (io-sock).

## `rg_gate` ([`qnx/src/rg_gate.c`](../qnx/src/rg_gate.c))

`main()` keeps the priority it was launched with (`50f` under `slm-gate.xml`) and is not pinned. As root it
creates its channel with `dispatch_create()` and attaches `/dev/rg_motor`. It then drops its privileges
(`--run-as`) and starts three threads in this order: lease, output, dispatch.

Each thread is created with explicit attributes at FIFO 54. It pins itself to `--cpu`, reads its runmask
back, raises itself to its priority, and reads its policy and priority back. A mismatch makes the gate
exit with 1.

| Thread | Priority | CPU (6-CPU target) | Waits in | Recorded (d) |
|---|---|---|---|---|
| main | the launch priority (`50f` under `slm-gate.xml`) | not pinned | 100 ms steps: it prints the event ring (`GATE EV`) and a `GATE STATS` line every 1 s, and runs the stop path | — |
| lease | FIFO 66 | `--cpu`, by default 2: CPU 2 (runmask 0x4) | `MsgReceivePulse()` on a private channel created with `_NTO_CHF_FIXED_PRIORITY`. The timer pulse comes every period (10 ms) at priority 66, with `TIMER_TOLERANCE` 10 µs. Every tick the thread checks its own priority | `lease=0x4/66` |
| dispatch | FIFO 64 | CPU 2 | `dispatch_block()`: the write, read and close handlers of `/dev/rg_motor` | `dispatch=0x4/64` |
| output | FIFO 54 | CPU 2 | a semaphore. It sends one RGM1 datagram per tick, and one at once when the output drops to zero | `output=0x4/54` |

* (d) The `GATE up` line of each gate start in
  [results/gate_3cdf619_qnx_target_2026-12-11.txt](../results/gate_3cdf619_qnx_target_2026-12-11.txt),
  for example `lease=0x4/66 output=0x4/54 dispatch=0x4/64`. The `GATE start` line shows
  `cpu=2 runmask=0x4 ncpu=6`.

Further details:

* **`--cpu`.** The gate refuses CPU 0, the last CPU and a CPU the target does not have (exit 2). `--cpu -1` leaves the three threads unpinned.
* **Handler priority.** The lease channel is created with `_NTO_CHF_FIXED_PRIORITY`; the dispatch
  channel, from `dispatch_create()`, is not. QNX therefore runs each handler of `/dev/rg_motor` at the
  priority of the client whose message it handles: 59 for the guard's gate writer, and a status reader's
  own priority for a read. FIFO 64 is the priority the dispatch thread is given.
  * The gate's results files do not record handler priorities.
  * For our intake resource manager, which is not linked into `rg_guardd`, the on-target selftest
    recorded a handler running at its client's priority 8, below the thread's own 10
    ([results/resmgr_selftest_qnx_target_2026-11-30.txt](../results/resmgr_selftest_qnx_target_2026-11-30.txt)).
* **Shared mutex.** One mutex guards the gate's state. It is of QNX's default kind, which uses priority
  inheritance.

## `rg_perceptd` ([`qnx/src/rg_perceptd.c`](../qnx/src/rg_perceptd.c))

| Thread | Priority | How it gets it | CPU (6-CPU target) | Waits in | Recorded |
|---|---|---|---|---|---|
| main | FIFO 40 (`--prio` + 10) | `pthread_setschedparam()` on itself, after the worker is created; the result is `main_prio_rc` | not pinned | sleeps until the next report (every 5 s); stops after `--seconds` | pidin `40f NANOSLEEP` (e); `main_prio_rc=0` (b, run C) |
| perception worker | FIFO 30 (`--prio`) | explicit attributes | `--cpu`, default CPU 1 (runmask 0x2). A value that is CPU 0, the last CPU (with 3 or more CPUs) or not below ncpu falls back to CPU 1 | its 100 ms period. A timer on the thread's own CPU-time clock (`pthread_getcpuclockid()`, `SIGEV_SIGNAL_THREAD_INIT`) signals it when a frame uses up its CPU budget ([perception-budget.md](perception-budget.md)) | pidin `30f NANOSLEEP` (e); `pin_rc=0 runmask=0x2` (b, run C) |

* (e) [results/guardd_hardening_qnx_target_2026-11-30.txt](../results/guardd_hardening_qnx_target_2026-11-30.txt),
  section 7.

`rg_perceptd` has no privilege drop and no SLM component. Our runs started it with sudo
([perception-budget.md](perception-budget.md)).

## Pinned threads on the 6-CPU target

| CPU | Threads pinned there | Set by |
|---|---|---|
| 0 | none of ours | — |
| 1 | `rg_perceptd` worker (30) | its `--cpu` default |
| 2 | `rg_gate` lease (66), dispatch (64), output (54) | `rg_gate --cpu`, default 2 (also in `slm-gate.xml`) |
| 3 | `rg_guardd` gate writer (59) | `--gate-cpu 3` in `slm-gate.xml` (the default on 6 CPUs) |
| 4 | `rg_guardd` perception link (52) | its default, ncpu-2 |
| 5 | `rg_guardd` control (60) | the last CPU |
| any | `rg_guardd` main (70), sensor (55) and intake (50); `rg_gate` main; `rg_perceptd` main (40); every other process on the target | not pinned |

The runmasks restrict our threads only. No CPU is reserved for them, and other processes, io-sock for
example, can run on CPUs 1 to 5 as well ([timing-design.md](timing-design.md): the control CPU is not
exclusive). Not all of these processes ran together: the gate runs did not start `rg_perceptd`.

## Priorities, highest first

| Priority | Thread |
|---|---|
| 70 | `rg_guardd` main |
| 66 | `rg_gate` lease |
| 64 | `rg_gate` dispatch (its handlers run at the client's priority) |
| 60 | `rg_guardd` control |
| 59 | `rg_guardd` gate writer |
| 55 | `rg_guardd` sensor |
| 54 | `rg_gate` output |
| 52 | `rg_guardd` perception link |
| 50 | `rg_guardd` intake; `rg_gate` main under `slm-gate.xml` |
| 40 | `rg_perceptd` main |
| 30 | `rg_perceptd` worker |

Priorities above the unprivileged maximum need the `PROCMGR_AID_PRIORITY` ability. After the privilege
drop, `rg_guardd` keeps the subrange 1..70 and `rg_gate` keeps 1..66, both locked
([qnx-integration.md](qnx-integration.md), section 3; [rg-gate.md](rg-gate.md), section 2).

## SLM files

`SLM:priority` sets only the priority that a process starts with. `rg_guardd` and `rg_gate` then set
their threads' priorities themselves, as above.

| File | Status | What it sets |
|---|---|---|
| [`qnx/config/slm-gate.xml`](../qnx/config/slm-gate.xml) | ran on the target in `tools/gate_test.sh` (T9 and the kill -9 sim run; [rg-gate.md](rg-gate.md), section 10) | **`rg_gate`:** `50f`, `--cpu 2`, `--run-as 1004:1004`. It depends on nothing and waits for its own device. **`rg_guardd`:** `50f`, `--gate-cpu 3`, `--run-as 1001:1001`. It depends on `rg_gate` with `state="stateless"`. **Both:** `repair` restart (`backoff="1"`); stopped with SIGTERM, 500 ms timeout; no `SLM:runmask` |
| [`qnx/config/slm-test-guardd.xml`](../qnx/config/slm-test-guardd.xml) | ran on the target (restart test, [results/slm_restart_qnx_target_2026-11-30.txt](../results/slm_restart_qnx_target_2026-11-30.txt)) | `rg_guardd` only: no `SLM:priority`, `--run-as 1000:1000`, `repair` restart |
| [`qnx/config/slm-reflexguard.xml`](../qnx/config/slm-reflexguard.xml) | a pre-gate sketch: never run, and not runnable as is | **Components:** `rg_range_sensor` (`55f`); `rg_guardd` (`50f`, `--run-as 1001:1001`, no `--gate`); `rg_telemetry` (`10r`, `SLM:runmask` 1, so CPU 0 only). **Why it cannot run:** it has no `rg_gate` component; `rg_range_sensor` and `rg_telemetry` have no source in this repository; the `rg_guardd` component waits for `/dev/reflexguard/status`, which `rg_guardd` does not create: its intake resource manager is not linked in ([resmgr-intake.md](resmgr-intake.md)) |

## Where the code sets these values

| Program | Priorities | CPUs |
|---|---|---|
| `rg_guardd` | `set_prio()` in `main()` (70), `sensor_thread()` (55), `intake_thread()` (50) and `control_thread()` (`CTL_PRIO`, 60); explicit attributes in `main()` (perception link, 52) and `gate_start()` (`GATE_PRIO`, 59) | `pin_last_cpu()` (control), `pin_cpu()` (perception link), `gate_pin()` (gate writer) |
| `rg_gate` | `LEASE_PRIO` (66), `DISPATCH_PRIO` (64), `OUT_PRIO` (54), `START_PRIO` (54); `start_thread()`, `thread_setup()` | `--cpu` in `main()`, `thread_setup()` |
| `rg_perceptd` | `g_prio` (30, `--prio`); `main()` raises itself to `g_prio` + 10 | `pin_runmask()` (`g_cpu`, `--cpu`) |
