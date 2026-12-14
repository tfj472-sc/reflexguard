# Daemon review findings: status on 2026-12-07

Status of the daemon findings CR3, CR4, CR7, CR8, CR9, CR12, CR13 and CR14 of the
2026-11-30 code review ([code-review-2026-11-30.json](code-review-2026-11-30.json); CRn is
entry n of its `confirmed` list, as in [docs/backlog.md](../backlog.md)), for the code at
`1c4c0f1`. Its QNX sources are those of `88898c8`, the latest commit with target results,
plus the CR9 change of `1c4c0f1` (2026-12-07). Target results of `88898c8`: regression 7/7
([results/regression_88898c8_qnx_target_2026-12-03.txt](../../results/regression_88898c8_qnx_target_2026-12-03.txt))
and gate test 13/13
([results/gate_88898c8_qnx_target_2026-12-03.txt](../../results/gate_88898c8_qnx_target_2026-12-03.txt)).
`make host-test` passes on `1c4c0f1` (2026-12-07, development host).

**Update, 2026-12-14.** CR4 and CR7 now have an opt-in fix, `rg_guardd --clock-sync-ms S`
(`c8aeb08`): ages on CLOCK_REALTIME with no learned baseline, assuming clocks synced to within S;
host-tested only, not yet run on the target. Without the flag both stay open as described below
([docs/auth-integration.md](../auth-integration.md) section 4). The CR9 change was compiled with
`qcc` and ran on the target at `3cdf619`, whose binaries passed the target regression 7/7 on
2026-12-10
([results/regression_3cdf619_qnx_target_2026-12-10.txt](../../results/regression_3cdf619_qnx_target_2026-12-10.txt)):
its smoke and red-team steps ran the guard with `--run-as 1000:1000` and without `--gate`, so
after the privilege drop, and the smoke passed 18/18. No test reads the abilities held after the
drop, so that file does not record them.

| Finding | Status | Commits |
|---|---|---|
| CR3 (high) signed overflow in the proposal age | fixed; ran on the target, overflow cases on the host only | `4f63ba8` |
| CR4 (high) one clock-offset baseline for all streams, never rises | open; documented limit | none |
| CR7 (medium) the first trusted packet after a start sets the baseline | open; documented limit | none |
| CR8 (medium) root kept without `--run-as` | fixed; the refusal is in no committed results file | `d5870eb`, `4f63ba8` |
| CR9 (medium) `PATHSPACE` kept after the drop | fixed in code; ran on the target in `3cdf619` (see the update above) | `1c4c0f1` |
| CR12 (low) long keyfile lines split | fixed; refusal tested on the host only | `4f63ba8` |
| CR13 (low) `rg_perceptd` budget expiry between anytime passes ignored | open; documented limit | none |
| CR14 (low) control-timer setup, `--period-us` and `--tolerance-us` checks | fixed; refusals tested on the host only | `5e5cafe`, `4f63ba8`, `88898c8` |

## CR3: signed overflow in the proposal age (fixed)

* `4f63ba8`: `qnx/src/rg_freshness.h` computes the age with overflow-checked differences.
  A `t_sent` of 2^63 or more is STALE and teaches nothing, and a trusted proposal stamped
  more than `proposal_max_age` ahead of the learned clock relation is STALE.
* Host: `qnx/tests/freshness_test.c` under UBSan in `make host-test` (138/138), and the
  TIMESTAMPS phase of `tools/host_smoke.sh` (overflow stamps sent to a running host build;
  not re-run for this note).
* Target: the `88898c8` regression runs this code with ordinary stamps.
* Remaining: `t_decided_ns` is still returned to every sender. Not adopted, by design: a
  bound on how far one trusted proposal moves the baseline (the `rg_freshness.h` header
  explains why).

## CR4: one clock-offset baseline for all streams (open)

* No code change: the CR3 rules keep one baseline for all senders, and it never moves up.
* Documented in README "Known limits" (since `4f63ba8`) and in the limits paragraph of
  `qnx/src/rg_freshness.h`.

## CR7: the first trusted packet after a start sets the baseline (open)

* No code change. Documented in README "Known limits" (since `4f63ba8`) and in
  `qnx/src/rg_freshness.h`.

## CR8: root kept without `--run-as` (fixed)

* `d5870eb`: `qnx/config/slm-reflexguard.xml` passes `--run-as 1001:1001`
  (`slm-test-guardd.xml` and `slm-gate.xml` pass `--run-as` too).
* `4f63ba8`: in the QNX build, a start as root without `--run-as` or `--allow-root` exits
  with 1; `--allow-root` keeps root on purpose and prints a warning.
* Host: no test; the host build accepts `--allow-root` and ignores it.
* Target: the `88898c8` regression starts the guard as root six times, four with
  `--allow-root` and two with `--run-as 1000:1000`; the gate test starts it with
  `--run-as 1001:1001`. No committed results file shows the refusal itself.

## CR9: `PATHSPACE` kept after the drop (fixed; on the target in `3cdf619`)

* `1c4c0f1` (2026-12-07): `rg_priv_defaults()` sets `need_pathspace = 0`, and
  `rg_guardd` `main()` sets 0 in every mode (with `--gate` it was 0 already, since
  `5db6b11`). `rg_gate` sets 0 itself and does not change.
* Why the guard does not need it: `rg_guardd.c` and the five sources linked with it call
  no `resmgr_attach()`, `pathmgr_*()` or `name_attach()`. With `--gate` the guard only
  `open()`s `rg_gate`'s node, as a client; without `--gate` it makes a subset of the
  calls it makes with `--gate`.
* Evidence: in every mode the drop now asks for the same abilities as
  `rg_guardd --run-as 1001:1001 --gate` on `88898c8`, which ran on the target (the guard
  prints its `gate on` line only after a successful drop). The commit message of
  `1c4c0f1` describes a host check of the requested abilities.
* Not run on the host: `make host-test` builds neither `rg_guardd.c` nor `rg_privileges.c`;
  `make host-smoke` builds both but never passes `--run-as`, and on the host
  `rg_priv_drop()` is a stub. The first `qcc` build and target run was the `3cdf619`
  regression of 2026-12-10 (see the update above).
* Remaining: `qnx/config/secpol/reflexguard.policy` still gives `pathspace` to
  `rg_guardd_t` (mode B, written for the planned `/dev/reflexguard` intake, not booted).
  `lock_down()` does not DENY|LOCK `PATHSPACE` for the non-root domain; that would also
  change `rg_gate`'s drop, which ran on the target as it is. `docs/share/pitch-deck.html`
  dates its list of kept abilities, `PATHSPACE` included, to the 2026-11-30 target run;
  update it after the next target run.

## CR12: long keyfile lines (fixed)

* `4f63ba8`: a keyfile line longer than 255 characters refuses the whole keyfile (exit 1).
  Before, the tail of such a line was parsed as a key line of its own.
* Host: three keyfile cases in the REFUSAL phase of `tools/host_smoke.sh` (two refusals,
  one control).
* Target: the `88898c8` regression's `--keyfile` steps load a valid keyfile with this
  code; the refusal ran only on the host.

## CR13: `rg_perceptd` budget expiry between anytime passes (open)

* No code change: `qnx/src/rg_perceptd.c` is unchanged since `43dffbc` (2026-11-30).
  Documented in README "Known limits" (since `7e132ec`).
* The review's fix is two lines in `percept_thread()`: check `g_budget_fired` right after
  `g_jmp_armed = 1`, and OR it into `cpu_cut` after the loop. No host test builds
  `rg_perceptd`, so the fix needs a target run (docs/perception-budget.md).

## CR14: control-timer setup and flag checks (fixed)

* `5e5cafe` (2026-11-30, after the review): a failed `ChannelCreate`, `ConnectAttach`,
  `timer_create` or absolute `timer_settime` exits with 1 through `ctl_fatal()`; a failed
  `TIMER_TOLERANCE` call only warns.
* `4f63ba8`: `--period-us` and `--tolerance-us` must be whole numbers, `--tolerance-us`
  0..999999. `88898c8`: `--period-us` 1..1000000.
* Host: nine flag cases in the REFUSAL phase of `tools/host_smoke.sh` (seven refusals, two
  controls).
* Target: the `88898c8` runs use valid flags; the refusals ran only on the host.
* Remaining: a stop request still waits for the next control pulse, at most one period
  (at most 1 s).
