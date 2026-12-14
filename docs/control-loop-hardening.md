# Control-loop hardening (rg_guardd)

Two defects in the periodic control loop of `qnx/src/rg_guardd.c`, found on the QNX 8.0
QEMU target and fixed on 2026-11-30. Raw evidence, with every command:
[`results/guardd_hardening_qnx_target_2026-11-30.txt`](../results/guardd_hardening_qnx_target_2026-11-30.txt).
All numbers are from our own programs about our own threads.

## 1. The "FIFO 60" control thread ran at priority 10

Our period timer's pulse was set up with `SIGEV_PULSE_PRIO_INHERIT`, and we had started the
guard from a shell at priority 10. `pidin` showed our control thread at FIFO 10 (`10f`): below
the intake (50) and the sensor thread (55) it is meant to outrank.
`budget_spike.c` had the same code.

**Fix** (`control_thread()`, `budget_spike.c` `control_loop_hrtimer()`), two measures:

* the pulse carries the control priority explicitly (`SIGEV_PULSE_INIT(&ev, coid, 60, ...)`);
* the private channel is created with `_NTO_CHF_FIXED_PRIORITY`, which the QNX 8.0
  [`ChannelCreate()`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channelcreate.html) reference describes as suppressing priority inheritance.

**Self-check:** every cycle the control thread reads its own policy and priority
(`pthread_getschedparam`, QNX `sched_curpriority`) and counts `ctl_prio_bad` when it is not
SCHED_FIFO at 60; `ctl_prio_min` is the lowest priority it has seen. `--inject-pulse-prio-inherit`
(test only) brings back the old pulse so the check can be seen failing.

| our control thread | before | after |
|---|---|---|
| rg_guardd, pidin | `10f` | `60f` (root and `--run-as 1000:1000`) |
| rg_guardd self-check | `ctl_prio_bad=1202` of 1202 cycles, `ctl_prio_min=10` | `ctl_prio_bad=0`, `ctl_prio_min=60` |
| budget_spike, pidin | `10f` | `60f`, `prio_bad_cycles=0` |
| budget_spike 10 1 10 10000, late wake-ups (our code, QEMU in a shared VM; not WCET, not a property of QNX) | 116 of 1101 cycles ≥ 1 ms late | none of 1101 cycles ≥ 500 µs late |

Deadline misses (10 ms period, 5 ms deadline) were 0 in both budget_spike runs; only the
lateness histogram (results file, section 7) shows the difference. Neither the 18/18 smoke
test nor the miss counters could catch this defect, because they check decisions and
lateness, not priority. `rg_perceptd` was checked and left unchanged:
it wakes with `clock_nanosleep` and uses a signal for its CPU budget. pidin
shows its periodic thread at `30f`.

## 2. A decision was reused without the newest range

`control_step()` reuses the last ACCEPT/CLAMP for up to `proposal_max_age_ms` (150 ms).
That decision was made with the range of its own time. If a person stepped closer, or the
range sensor fell silent, the loop kept commanding the old speed until the decision expired.

**Fix:** every cycle the loop reads the newest range under the same mutex. It applies the
same validity rule as the intake (now one shared helper): finite, ≥ 0, received, ≤ 200 ms old.

* invalid range: command zero, `ctl_sensor_zeroed++`;
* valid range: cap |(vx, vy)| to that range's zone limit, using the same `cfg` zone table and
  first-match rule as `rg_decide()`. A zero-speed zone gives zero. vx, vy and wz are scaled
  by one factor, like `rg_decide()`'s clamp. `ctl_range_caps++`.

The check only tightens: it never increases a command, and STOP/REJECT stay zero. The
counters only count cycles where a non-zero command was actually reduced. Both are appended
at the end of the STATS line, and the existing fields are unchanged.

**Evidence:** `tools/range_recheck_test.py`, run on the build host (the cloud VM that runs
QEMU with the target; [README §2](../README.md#2-build-for-qnx)) against the guard on the
target. The phases are judged from the guard's own STATS deltas:

* steady, 3.0 m, 1.4 m/s at 20 Hz: caps 0, zeroed 0 (PASS);
* step-in, one ACCEPT at 3.0 m then 140 ms of 1.0 m readings, 13 events: caps 182 (PASS);
* sensor-silent, proposals continue and the range stops: zeroed 4 (PASS).

At 20 Hz proposals the zeroed gap is at most 50 ms (the next proposal is a STOP). With
slower or stalled proposals it can be the full 150 ms. Control-loop misses were 0 in every run.

## Further control-loop fixes (`5e5cafe`)

Five more changes to `qnx/src/rg_guardd.c`, each of which only tightens safety behaviour.
They were checked on host builds (macOS clang, Linux gcc) and cross-compiled with qcc. The
`88898c8` build, which contains them, ran on the QNX target (regression 7/7, gate test 13/13);
the stall handling of item 2 is the one with a target count (below). The hold check and the
setup-failure exits ran on host builds only. Commands and output of the host checks:
[`results/guardd_ctl_fixes_host_2026-11-30.txt`](../results/guardd_ctl_fixes_host_2026-11-30.txt)
(host build, functional only: no timing claims).

**1. Hold from proposal time.** The control loop used to hold the last ACCEPT/CLAMP while
`now - t_decided <= proposal_max_age_ms`. A proposal that was already 145 ms old when it was
decided could therefore drive the motors until about 295 ms after it was sent. The intake now
stores, with each decision, its estimate of when the proposal was sent, on the guard's own
clock. It uses the age that it already computes from the learned minimum offset:

    age    = (arrival - t_sent) - min_offset        (ns, as before)
    t_prop = arrival - max(age, 0)
    hold   while  now - t_prop <= proposal_max_age_ms   (coded as t_prop >= now - max_age: no overflow)

The 145 ms old proposal is now held for about 5 ms more. The "ever decided" test
(`ctl_stale_zeroed` counts only after a first decision) and `t_decided_ns` in the decision
packet are unchanged.

Check (a script recorded in the results file): one ACCEPT of 1.4 m/s at 3.0 m, then a 1.0 m
range for 0.4 s. Every control cycle that still holds the decision is capped once, so the
`ctl_range_caps` delta is the number of held cycles (10 ms period):

| Linux gcc host build | proposal 140 ms old on arrival | fresh proposal |
|---|---|---|
| before `5e5cafe` (`rg_guardd.c` of `d5870eb`) | 15 held cycles | 15 |
| `5e5cafe` | 1 | 15 |

On the macOS host build, `5e5cafe` gave the same 1 and 15.

**2. Miss resync and `ctl_overruns`.** Before this change, both of our loops (the QNX pulse
loop and the host `clock_nanosleep` loop) kept their old release schedule after a stall. Now
each cycle computes `late = now - release`. If `late >= period`, the `floor(late / period)`
releases it overran are skipped and added to **`ctl_overruns`, the number of cycles that
never ran**; the late cycle itself counts once in `ctl_misses`. In the QNX build, a pulse our
loop takes more than half a period before the release it expects runs no control step, is
not counted, and leaves `release` unchanged. `ctl_overruns=N` is appended at the very end of
the STATS line, and no existing field moved.

On the QNX target (`88898c8`, `tools/gate_test.sh` T4a), each of two 1 s SIGSTOPs of
`rg_guardd` at a 10 ms period added 99 to `ctl_overruns` ([`results/gate_88898c8_qnx_target_2026-12-03.txt`](../results/gate_88898c8_qnx_target_2026-12-03.txt); our code, QEMU in a shared VM,
functional counts, not WCET, not a property of QNX).

Host builds of our code, functional counts: after a 0.3 s stop, the old host loop ran about 30
late cycles back to back and counted each one as a miss.

| one 0.3 s SIGSTOP, 10 ms period, between two STATS lines | ctl_misses | ctl_overruns | cycles |
|---|---|---|---|
| Linux gcc host build, before `5e5cafe` (`rg_guardd.c` of `d5870eb`) | +30 | (none) | +501 |
| Linux gcc host build, `5e5cafe` | +1 | +29 | +471 |
| macOS clang host build, `5e5cafe` | +1 | +30 | +470 |

These rows are functional counts from host builds (a SIGSTOP stall), not timing measurements.

**3. Exit on setup failure.** If `ChannelCreate`, `ConnectAttach`, `timer_create` or the
`TIMER_ABSTIME` `timer_settime` fails, the control thread prints the call and `strerror`
and calls `exit(1)`, so that SLM restarts the process. Before, the thread stayed at FIFO 60
and spun on `MsgReceivePulse == -1`: there was no control loop, and the spinning starved
everything below it. `MsgReceivePulse` errors are also bounded now. After 10 consecutive
failures (`CTL_RX_ERR_MAX`; EINTR does not count) the process prints the error and exits(1).
The host loop does the same if `clock_nanosleep`/`nanosleep` fails with anything other than
EINTR. A failed `TIMER_TOLERANCE` is still only a warning. `--period-us` must now be > 0,
because the resync divides by the period. The timer interval is now split into seconds and
nanoseconds, so a period of 1 s or more is no longer an invalid `timer_settime` (which would
now exit). (Later, code review CR14 bounded `--tolerance-us` to 0..999999 (`4f63ba8`) and
`--period-us` to 1..1000000, at most 1 s (`88898c8`); the refusals were tested on host builds
only, see [docs/reviews/open-findings-2026-12-07.md](reviews/open-findings-2026-12-07.md).)
With `--gate`, a guard that exits on one of these paths sends no FINAL frame. `rg_gate` then
sees the close and latches CLOSE_ABRUPT (zero output), or, if the guard never bound, stays
latched from its start; its lease is the backstop. On the target, killing the guard latched
CLOSE_ABRUPT in every trial (`tools/gate_test.sh` T3 3/3, T9 under SLM 5/5), and a 1 s SIGSTOP
ran out the lease (T4a: LATCHED/LEASE) ([`results/gate_88898c8_qnx_target_2026-12-03.txt`](../results/gate_88898c8_qnx_target_2026-12-03.txt); [rg-gate.md](rg-gate.md) section 10). The
`exit(1)` paths themselves were not run there. Without `--gate`, the decision-driven sims stop
on their own timeout. A hardware driver watchdog is still planned.

**4. `CTL_SPEED_EPS`** is `RG_SPEED_EPS_MPS` when that macro is defined, else `1e-6f`.
Limit: `gen/rg_config.h` cannot be included in `rg_guardd.c`, because it and `rg_monitor.h`
define types with the same names (see `rg_spec_adapter.c`). So today the macro is not
visible there and the fallback is used. It equals the current spec value (`1e-06f`). To
make it truly spec-driven, `rg_spec_adapter.c` would need a small accessor. That file is not
part of this change. Later (`4f63ba8`) `rg_spec_adapter.c` gained that accessor,
`rg_spec_speed_eps()`: under `RG_USE_SPEC`, `main()` now takes the value from the spec, and
`1e-6f` is used only in builds without it.

**5. Host build.** The non-QNX branch now builds on macOS (clang) and Linux (gcc) with:

    cc -std=gnu11 -O2 -Wall -Wextra -ffp-contract=off -DRG_USE_SPEC -Igen qnx/src/rg_guardd.c \
       qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/src/rg_privileges.c qnx/src/rg_auth.c \
       qnx/src/rg_gate_core.c -o build/rg_guardd_host -lm -lpthread

(`make host-smoke` builds exactly this, then runs the host smoke tests.)

The build has 0 warnings with both compilers. macOS has neither `clock_nanosleep` nor
`TIMER_ABSTIME`, so it sleeps the remaining relative time with `nanosleep`. Linux keeps
`clock_nanosleep(TIMER_ABSTIME)`. At start, a host build prints
`rg_guardd: host build (no QNX pulses, priorities or pinning; functional tests only)`.
Limits: no pulse/timer path, no CPU pinning, and no QNX priority semantics. Unprivileged
Linux shows `ctl_prio_bad` = every cycle. Host lateness depends on the desktop OS. A host
run checks decisions and counters (the smoke test passes 18/18), never timing.

**Leftover (not changed).** When perception is DEGRADED or STALE, the intake caps each
decision one zone level stricter, using the range at decision time. The per-cycle fresh-range
cap in `control_step()` uses the plain zone limit of the newest range. So while a decision is
held, a closer range is capped to its own zone limit, not to one level stricter. This lasts
at most until the hold expires (≤ `proposal_max_age_ms` after the proposal was sent) or the
next proposal, whichever comes first.

Also in `5e5cafe`: `budget_spike` prints its real deadline (`misses(>Nus)`, period/2)
instead of a fixed `misses(>500us)`. `tools/range_recheck_test.py` runs the sensor-silent
phase at 10 Hz with the range sent 50 ms after each proposal. Each phase's PASS now also
needs misses and `ctl_prio_bad` deltas of 0, and the script prints the `ctl_overruns` delta.
The unused `import math` is gone. Not done: `min_offset_ns` per stream. A stream whose clock
offset is larger than another stream's looks older under today's shared minimum, so it is
judged more strictly. Separate minimums would make it look fresher, which is not
tighten-only, so this needs a design decision first.
