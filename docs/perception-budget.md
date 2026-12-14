# Time-budgeted perception stage (`rg_perceptd`)

`qnx/src/rg_perceptd.c` is the perception stage of ReflexGuard as a QNX 8.0
process. It shows the *OS-level* half of the anti-sponge defence: the
work-budgeted NMS from [nms-defence.md](nms-defence.md) bounds the number of
operations, and a per-frame timer that our code arms on the thread's own
CPU-time clock ([pthread_getcpuclockid()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/pthread_getcpuclockid.html) and
[timer_create()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/t/timer_create.html), documented QNX 8.0
calls our code relies on) lets our signal handler abandon the
`rg_nms_bounded()` pass in progress. The budget counts CPU time, not latency.
It can only stop code that is safe to abandon (not the `--mode reference`
baseline, see below). Both run in our own
software; the `--mode reference` switch runs the vulnerable baseline in the
same program so the difference is visible in our own counters.

## Design

| Item | Value | Why |
|---|---|---|
| Thread | one periodic perception thread, `SCHED_FIFO` 30 | below every `rg_guardd` thread (main 70, control 60, gate writer 59 with `--gate`, sensor 55, perception link 52, intake 50), above best effort |
| Period / deadline | 100 ms / 40 ms (`--period-ms`, `--deadline-ms`) | 10 Hz camera; 40 ms is the spec's per-frame CPU-time budget (`timing.perception_budget_us: 40000` in `spec/amr-warehouse.yaml`), used here as the latency deadline too; both defaults are hard-coded in `rg_perceptd.c`, not read from `gen/rg_config.h` |
| CPU pinning | `ThreadCtl(_NTO_TCTL_RUNMASK)`, one CPU, default CPU 1 (`--cpu`) | never CPU 0 (system services, sshd) and, with 3 or more CPUs, never the last CPU (control loop); a `--cpu` value that breaks these rules falls back to CPU 1, which is the last CPU on a 2-CPU target (with 1 CPU the thread is not pinned) |
| Release | `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` at `r0 + k * period` | absolute releases, no drift |
| Overrun policy | 1-deep mailbox: frames whose period passed while busy are **dropped** (counted), the newest is processed at once | a real camera overwrites the frame buffer |
| Frames | CSV from `tools/sponge_gen.py` / `tools/frames_mix.py`, loaded once at start-up into static arrays (256 Ki boxes, 1024 frames) | no malloc in the loop |
| NMS work budget (a) | `rg_nms_bounded()`, K = 300, M = 100, `--nms-budget` IoUs (default 8000) | IoU-count bound, independent of n (filtering and top-K selection stay O(n log K) per pass) |
| CPU-time budget (b) | `pthread_getcpuclockid()` + `timer_create()` + `SIGEV_SIGNAL_THREAD_INIT(SIGUSR1)`, armed per frame at `--cpu-budget-us` (default 40000) | a timer on the thread's **own** CPU-time clock (documented behaviour: see [pthread_getcpuclockid()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/pthread_getcpuclockid.html)); when it expires, our `SIGUSR1` handler abandons the NMS pass in progress (bounded mode) or only records the overrun (reference mode) |
| Safety nets | `alarm(seconds + 20)`; worker created with explicit attributes; main (reporting) runs at FIFO 40, raised after the worker is created | lessons from `qnx/tests/budget_spike.c` (see [timing-design.md](timing-design.md)) |

### Anytime NMS under the CPU budget

In `--mode bounded` each frame runs NMS as *iterative deepening* of the IoU
work budget: 2000, then x8 per pass, up to the configured `--nms-budget`
(`--anytime-first 0` = one pass). Because `rg_nms_bounded()` emits boxes
best-first, every pass returns an exact prefix of the full result, and each
completed pass is at least as good as the one before.

* Each pass writes into the spare half of a double buffer; when it completes,
  one store (`g_best = spare`) makes it the published result. A cutoff can
  therefore never expose a half-written result.
* The CPU-time timer's signal handler does `siglongjmp()` back to the frame
  loop **only while a pass is running** (`g_jmp_armed`). The interrupted code
  is `rg_nms_bounded()`: pure computation on caller-owned static memory, no
  locks, no malloc, so abandoning it is safe. A timer expiry outside a pass
  (between arming the timer and the first pass, i.e. during the level set-up
  and `sigsetjmp()`, or between two passes) only sets `g_budget_fired`. The
  timer is one-shot and the loop never checks the flag, so the remaining
  passes of that frame run without a CPU cutoff (bounded only by their IoU
  budgets and by K and M), and the frame is not counted as `cpu_cutoff`.
  Closing the gap needs, before each pass, `g_jmp_armed = 1` followed by a
  check of `g_budget_fired`.
* After a cutoff the frame publishes the best completed pass (`truncated = 1`,
  `cpu_cutoff`), or, if no pass completed, `n_out = 0` and the
  **perception degraded** flag. `rg_guardd`'s perception link
  ([perception-link.md](perception-link.md)) counts such a frame as bad. It
  does the same for any truncated, cut-off, degraded or late frame, a frame
  with `cpu_us` >= 40000 (`--percept-cpu-us`) and a frame-id gap. While a bad
  frame is among the last 10 (`--percept-window`), it caps motion one zone
  level stricter than the measured range allows (STALE: the same cap, or
  REJECT/SENSOR_INVALID with `--perception-required`). The guard never reads
  obstacles from this datagram, so `n_out = 0` cannot mean "free path". Run C
  of [results/perception_link_qnx_target_2026-11-30.txt](../results/perception_link_qnx_target_2026-11-30.txt)
  ran this program in bounded mode on `demo_mix.csv`; its bad frames were
  NMS-truncated ones, with no cutoffs or degraded frames. All 587 decisions
  during sponge windows were capped to 0.5 m/s, and none was applied above
  0.5 m/s while perception was degraded or stale.

In `--mode reference` the same timer is armed, but `rg_nms_reference()` cannot
be abandoned (it holds malloc'd memory and may be inside malloc). The handler
only records the overrun, so the counter `cpu_cutoffs` there means "overrun
detected, not stoppable": a timer alone is not a defence; it needs an
algorithm that can be cut off.

IoU accounting in bounded mode counts the IoUs of **completed** passes
(e.g. 2000 + 8000 = 10000 for a frame that hits the 8000 budget); the work of
an interrupted pass is not counted (the CPU time is, in `cpu_us`).

## Output

* `STATS` every 5 s and `SUMMARY` at the end: `frames on_time late dropped
  cpu_cutoffs nms_truncated degraded capped iou_ops iou_max cpu_us_max
  lat_us_max`, plus on-time/late split for clean and sponge frames.
  `late` = completion more than the deadline after the release.
  `dropped` = periods skipped because the thread was still busy.
* One UDP datagram per frame to `127.0.0.1:47803` (`--udp HOST:PORT`,
  `--no-udp`). Port 47803 is `rg_guardd`'s perception-status input
  (`--percept-port`; the guard uses 47800 for proposals in, 47801 for
  decisions out, 47802 for the range sensor and 47803 for perception status;
  see [perception-link.md](perception-link.md)). While a guard runs on the
  same target, a run with the default destination feeds its perception link.
  That link turns STALE when `rg_perceptd` exits and then caps motion (with
  `--perception-required`: rejects it), and `--listen` cannot bind 47803 next
  to the guard. For standalone runs use `--no-udp`, or `--udp 127.0.0.1:N`
  with `--listen --port N`.
* `rg_perceptd --listen [--port N] [--seconds N]` prints the datagrams.

### UDP datagram layout (48 bytes, little-endian, version 1)

`rg_guardd` parses this layout (exactly 48 bytes, magic `RGP1`, version 1). It
reads `flags` bits 1 (cpu_cutoff), 2 (degraded) and 4 (late), plus
`frame_id`, `truncated`, `degraded`, `label` and `cpu_us`, so a layout change
needs a new version number and a matching change in `rg_guardd.c`. The
datagram is not authenticated (see the Security note in
[perception-link.md](perception-link.md)).

| offset | size | field | meaning |
|---:|---:|---|---|
| 0 | 4 | magic | ASCII `RGP1` |
| 4 | 2 | version | 1 |
| 6 | 2 | flags | bit0 nms_truncated, bit1 cpu_cutoff, bit2 degraded, bit3 capped (n above threshold > K, sponge hint), bit4 late, bit5 reference mode |
| 8 | 4 | frame_id | release number (one per period) |
| 12 | 4 | src_frame | frame id in the CSV |
| 16 | 4 | n_in | candidates offered to NMS |
| 20 | 4 | n_out | boxes in the published result |
| 24 | 1 | truncated | 1 if the result is partial (work budget or CPU cutoff) |
| 25 | 1 | degraded | 1 if no result was produced within the CPU budget |
| 26 | 1 | mode | 0 bounded, 1 reference |
| 27 | 1 | label | 0 clean, 1 sponge, 2 other |
| 28 | 4 | cpu_us | thread CPU time used by the frame |
| 32 | 4 | latency_us | completion minus release |
| 36 | 4 | iou_ops | IoU computations (saturated at 2^32-1) |
| 40 | 8 | t_done_ns | `CLOCK_MONOTONIC` at completion |

Python: `struct.unpack("<4sHHIIIIBBBBIIIQ", data)`.

## Demo frames

`qnx/tests/data/demo_mix.csv` (about 1 MB) was made with

```
python3 tools/sponge_gen.py --seed 7 --clean 4 --sponge 5000,20000 --out /tmp/src.csv
python3 tools/frames_mix.py --in /tmp/src.csv \
    --pattern clean:50,id=4:50,clean:50,id=5:50 --out qnx/tests/data/demo_mix.csv
```

One loop is 200 periods (20 s): 5 s clean (4 frames, 222-455 candidates),
5 s sponge with 5,278 candidates, 5 s clean, 5 s sponge with 20,214
candidates. `frames_mix.py` writes the playlist as `#PLAY,<id>,<count>`
comment lines, so `nms_test --from-file` still reads the file. The frames are
**synthetic** (see the disclaimer in [nms-defence.md](nms-defence.md)): not
detector output and not the real Phantom Sponges perturbation.

## Build and run

On the build host (the Linux VM with the QNX SDP 8.0 that also runs QEMU with the target; [README §2](../README.md#2-build-for-qnx)):

```
. ~/qnx800/qnxsdp-env.sh
make qnx        # builds build/rg_perceptd with these flags, with the other QNX binaries
# or by hand:
qcc -Vgcc_ntox86_64 -O2 -Wall -std=gnu99 -Iqnx/src \
    qnx/src/rg_perceptd.c qnx/src/rg_nms.c -o /tmp/rg_perceptd -lm -lsocket
```

On the target (first copy the binary and `qnx/tests/data/demo_mix.csv` to
`/tmp` there; `tools/demo_run.sh deploy` does this under suffixed names, and
`tools/demo_run.sh percept bounded|reference|cpubudget` then starts these three
configurations. Real-time priority needs privileges, and `rg_perceptd` has no
privilege drop like `rg_guardd --run-as`, so when started with `sudo` it runs
as root for the whole run; run detached, read the log):

```
sudo /tmp/rg_perceptd --listen --seconds 66 > /tmp/listen.log &
sudo /tmp/rg_perceptd --frames /tmp/demo_mix.csv --mode bounded   --seconds 60 > /tmp/A.log
sudo /tmp/rg_perceptd --frames /tmp/demo_mix.csv --mode reference --seconds 60 > /tmp/B.log
# CPU budget as the only defence (no NMS work budget, K = M = 1024, 0.5 ms budget):
sudo /tmp/rg_perceptd --frames /tmp/demo_mix.csv --mode bounded --nms-budget 0 \
    --k 1024 --m 1024 --cpu-budget-us 500 --seconds 30 > /tmp/C.log
```

`STATS` and `SUMMARY` hold totals and maxima only; per-frame values
(`cpu_us`, `lat_us`, `iou`) come from `--log-frames` (FRAME lines) or from a
listener (PKT lines). The 66 s listener above only covers run A (and the first
seconds of run B), so to reproduce the per-frame figures of runs B and C, add
`--log-frames` to those commands or start a listener for each run.

## Results (our own software only)

QNX 8.0 Quick Start target in QEMU (6 CPUs) on the build host, a shared cloud
VM, 2026-11-30. Perception thread pinned to CPU 1 (`pin_rc=0`, `runmask=0x2`),
CPU-time timer created (`timer_rc=0`). Demo mix above: 50 % clean, 50 % sponge
periods. These are counts and times of **our program in our virtualised
setup** (our code, QEMU in a shared VM, not WCET, not a property of QNX); they are not an evaluation of QNX and are not compared with any
other OS.

### Per run

The raw logs of runs A-C are not in `results/`. A later run of the same
program with run A's command line on `demo_mix.csv` (run C in
[results/perception_link_qnx_target_2026-11-30.txt](../results/perception_link_qnx_target_2026-11-30.txt))
gave the same counters: 599/599 on time, 0 dropped, 0 cutoffs, 299
NMS-truncated, 3,054,740 IoUs and at most 10,000 per frame (max CPU per
frame 1.9 ms; our code, QEMU in a shared VM, not WCET, not a property of QNX).

| run | mode | NMS work budget | CPU budget | frames | on time | late | dropped periods | CPU-budget cutoffs | NMS-budget truncations | degraded | IoU ops (total) | max IoU ops / frame | max CPU / frame |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (60 s) | bounded | 8000, K=300, M=100 | 40 ms | 599 | **599** | **0** | 0 | 0 | 299 | 0 | 3,054,740 | 10,000 | 2.1 ms |
| B (60 s) | reference | none | 40 ms (detect only) | 462 | 293 | **169** | **141** | 168 (overruns detected, not stoppable) | - | 0 | 5,475,640,384 | 200,010,135 | 940 ms |
| C (30 s) | bounded, CPU budget only | none, K=M=1024 | 0.5 ms | 300 | 300 | 0 | 0 | 150 | 0 | 46 | 320,370 | 18,000 | - |

All values in this table are counts and observed values of our code (our code, QEMU in a shared VM, not WCET, not a property of QNX).

`late` = completion more than 40 ms after release. Run A: 300 clean + 299
sponge frames all on time. Run B: every sponge frame was late (168 of 168) and
one clean frame (the first one after a 20k-candidate frame, which started
late); 141 periods were dropped because a 20k-candidate frame kept the thread
busy for about 0.94 s. UDP: the listener received 599 of 599 datagrams in run A.

### Per frame type

| frame (candidates) | A bounded: n_out, IoU ops, CPU (median) | B reference: IoU ops, CPU | C CPU budget 0.5 ms: outcome |
|---|---|---|---|
| clean (222-455) | full result (not truncated; same IoU counts as the reference), 139-329 IoUs, < 0.2 ms | 139-329 IoUs, < 0.2 ms | full result, no cutoff |
| sponge 5,278 | 79 boxes, truncated at budget (2000 + 8000 IoUs), 0.58 ms | 12,502,631 IoUs, about 79 ms (late, never dropped) | cut off: partial result of 27 boxes (95 frames) or 42 boxes (5 frames) |
| sponge 20,214 | 77 boxes, truncated, 1.44 ms | 200,010,135 IoUs, up to about 0.94 s (late; drops about 8 periods per frame on average, at most 9: 141 dropped periods over the 18 such frames processed) | cut off: degraded flag (46 frames) or partial 26 boxes (4 frames) |

Observations:

* With both budgets the CPU time of our program stayed below 2.2 ms on every
  frame of this run (6 distinct synthetic frames; an observed maximum of our
  code, QEMU in a shared VM, not WCET, not a property of QNX), a factor of
  about 18 below the 40 ms CPU budget, so our code recorded 0 CPU-budget
  cutoffs (`cpu_cutoffs`, run A). The NMS work budget
  does the work; the timer is the backstop for anything the operation count
  does not cover.
* With the CPU budget as the only defence (run C) our code cut off every
  sponge frame (`cpu_cutoffs` = 150, the 150 sponge frames) and every frame
  still finished on time. It produced the two
  intended outcomes: the best completed anytime pass, or the degraded flag
  when not even the first pass (top-K over 20k candidates plus 2000 IoUs) fit.
* `capped` (more than K candidates above threshold) was set on every sponge
  frame that produced a result in runs A and C (it is only known after a pass
  completes, so degraded frames do not report it).

## Limits

* Frames are synthetic (sponge_gen). The CPU budget covers our NMS stage only,
  not a detector forward pass (none runs here).
* Iterative deepening repeats the top-K selection on each pass (O(n log K)
  each); that is the cost of being interruptible without changing
  `rg_nms_bounded()`.
* The perception thread is pinned to a single CPU (`--cpu`, default 1);
  multi-CPU runmasks are not used.
* `siglongjmp()` out of the signal handler is only safe because the
  interrupted code is `rg_nms_bounded()` (no locks, no malloc, caller-owned
  memory). Do not extend `g_jmp_armed` regions to code that allocates, locks
  or does I/O.
* The reference baseline mallocs inside the loop; that is part of what it
  represents.
* `cpu_us` is measured from just before the timer is armed to just after it
  is disarmed, so it includes our own cutoff path. Size the budget with a
  margin.
