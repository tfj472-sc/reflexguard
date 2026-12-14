# Advice channel: untrusted advisors can only tighten the guard

**Status (2026-11-30).** The advice table is a portable C99 module with unit tests and CBMC proofs, all run
on the Mac host.

* **It is not connected to `rg_guardd` yet.** The daemon still calls `rg_decide()` and has no advice
  intake. `rg_auth` knows no advisor keys yet.
* **Nothing in this document has run on the QNX target.**

| | |
|---|---|
| Code | `qnx/src/rg_advice.h` (API and rules), `qnx/src/rg_advice.c` |
| Proofs | `qnx/proofs/pa_advice.c`, run by `qnx/proofs/run_proofs_advice.sh` |
| Proof results | `results/proofs_advice_2026-11-30.txt` |
| Unit tests | `qnx/tests/advice_test.c` (part of `make host-test`) |

## Why

The range sensor sees distance, not meaning. Other sources can see what the range sensor cannot:

* a vision-language model that spots a wet floor or a loose cable;
* an image detector;
* a worker's phone app ("wet floor here");
* the warehouse system (planned work areas).

These sources are untrusted. They can be wrong, and a printed sign can fool them. So the guard lets them
make a decision **stricter, and never looser**.

## What it does

**Two kinds of advice, nothing else.**

* **Keep-out box.** If the robot or the proposal's target is inside an active box, the decision becomes
  REJECT with zero velocity.
* **Linear speed cap.** A moving command is scaled down to the smallest active cap. Direction and
  curvature are kept, and the result never turns around. A cap below 1 mm/s rejects motion.

No message can remove, shorten or relax advice, not even the advisor's own.

**Time-limited.** Every entry has a TTL. When it expires, the guard returns exactly to the spec baseline,
bit for bit (PA3).

**Budgets that fail safe.** Each advisor has two limits: a number of active entries, and a total keep-out
area in cm², rounded up.

* An advisor over its budget latches STOP.
* A full table also latches STOP.

The guard never evicts an active entry and never drops a request silently, because either would loosen
the guard. Only the operator clears the latch, together with the whole table.

**A post-filter that is monotone by construction.** `rg_adv_tighten()` runs after `rg_decide()`.

* Its last step keeps every velocity component no larger than the base decision's component, and in the
  same direction.
* It fails closed on a malformed base decision and on a non-finite position.
* The cap test squares the speed in double precision, where every float square is exact. In float, tiny
  components would underflow and hide the speed from the cap.
* The clamped output is tested against the cap once more (the backstop). If it fails, there is no motion,
  whatever `sqrt` returned.

## What is machine-checked

CBMC 6.11 with CaDiCaL. Every proof uses `--unwinding-assertions` and the memory-safety checks.

**Input model.** Everything the code reads is nondeterministic:

* every float is any bit pattern, including NaN, ±inf and subnormals;
* all 16 table slots hold arbitrary contents;
* the latch byte is arbitrary;
* time is any `uint64`;
* the base decision is arbitrary, or for PAC and PAD, the real `rg_decide()` output for any config that
  `rg_config_validate()` accepts;
* the double `sqrt` used by the clamp returns any double.

The table state is arbitrary, so the properties hold for every state the table can reach, whatever
sequence of advice, expiries and clears led there.

| Property | Result (Mac host, loaded) |
|---|---|
| PA1: never more permissive. The verdict never drops; motion only where the base allowed it; every component finite, no larger, same direction; `seq`, `range_m` and the time fields untouched | proven, 210 s |
| PA2: a latched table gives STOP with zero velocity | proven, together with PA7 (1398 s) |
| PA3: with no active advice, the base decision comes out bit for bit | proven, 200 s |
| PA4, PA6: `rg_adv_add()` returns exactly the specified outcome. It never changes or removes an active entry, never clears the latch, stores exactly the request (box or cap bit for bit, expiry = now + TTL), and counts an area that covers the box | proven, 1762 s |
| PA5: only the operator clears | proven, 30 s |
| PA7: inside an active keep-out, under a cap below 1 mm/s, or with a non-finite position, there is no motion (a moving base becomes REJECT, or STOP for a non-finite position) | proven, together with PA2 (1398 s) |
| PA8: a command that may move stays within the smallest active cap | proven, 348 s (any cap test, see below) |
| PAC1, PAC2, PAC8: PA1, PA2/PA7 and PA8 on `rg_decide()`'s real output, for any validated config | proven: 249 s, 585 s, 504 s |
| PAD2, PAD8: PA2/PA7 and PA8 through `rg_decide_advised()` itself | proven: 1338 s, 451 s |

**PA8 and the cap test.** `rg_advice.c` runs its cap test, `within_cap()`, before clamping and again on
the clamped output.

* **How PA8 is proven.** The PA8 jobs build with `-DRG_ADV_PROOF_UF`. In that build, `within_cap()` is an
  uninterpreted function in both the code and the harness. CBMC knows only that equal arguments give equal
  results.
* **What that shows.** PA8 then holds for every possible cap test, including the real one. The real
  body is one line: `vx² + vy² <= cap²`, with the squares in double.
* **Why not the real arithmetic.** A proof with the real arithmetic must show that two separately built
  double multipliers agree. That did not finish in 60 minutes.
* **What covers the real cap test.** The other proofs run the real code. The seeded bug
  `cap_test_ignores_vy` is caught by the harness's own concrete PA8 formula.

**Not vacuous.** Five cover checks reach the paths that matter:

* a cap clamps a moving command, also on a real `rg_decide()` decision;
* an advice keep-out rejects a moving command, also through `rg_decide_advised()`;
* the latch stops a moving command.

**Seeded bugs.** All 25 mutants are caught, each by the property that names its effect. Examples:

* ignore the latch;
* keep the speed on REJECT;
* let the last cap win;
* remove the backstop;
* evict when full;
* drop an over-budget request;
* clear the latch on add;
* an off-by-one budget;
* let an advisor clear;
* a `rg_decide_advised()` that skips the advice.

## What is tested

`qnx/tests/advice_test.c` runs 47 scenario checks:

* a VLM keep-out, with the target or the robot inside;
* caps, and a later looser cap that must not win;
* expiry;
* the budget latch and the operator clear;
* the area exactly at the budget, and over it;
* a full table without eviction;
* 12 malformed requests;
* non-finite positions;
* tiny velocities.

It also runs a random comparison against the base decision. 5,000,000 cases gave 0 looser, 0 keep-out
misses, 0 cap misses and 0 backstop rejects.

## Found while building it

* **Float underflow in the cap test, the same class as bug B1 in the monitor.** Computed in single
  precision, the squared speed of a command with tiny components underflowed to 0, so the cap did not see
  it. The random test found it. The fix computes the squares in double and rejects motion for caps below
  1 mm/s.
* **CBMC's `sqrtf` model.** For a subnormal argument it may pick a different root in each call. So the
  composition proof runs `rg_decide()` once and applies the advice to that result, and PAD checks the
  wrapper separately.
* **Multi-property runs.** CBMC keeps checking every other property after the first violation. Cover and
  mutant runs therefore use `--stop-on-fail`, and the runner checks that a cover stops on its own
  assertion.

## Limits

1. **Not wired into `rg_guardd`.** To wire it in, the daemon needs:
   * an advice intake;
   * advisor keys in `rg_auth` (today it has operator and planner labels only);
   * a call to `rg_adv_tighten()` in the decision path.
2. **The decision is held between proposals.** The control loop holds a decision for up to 150 ms, so the
   advice must be re-applied every control cycle. Otherwise a new keep-out waits up to the hold time.
3. **Time rule.** Adding and applying advice must use one monotonic guard clock, never a time taken from a
   message.
4. **Keep-outs are point checks.** They test the robot position and the proposal target when the decision
   is made, like the base geofence. A thin box can be crossed between decisions.
5. **Any advisor can stop the robot.** That is by design, and recovery is an operator clear of the whole
   table.
6. **RAM only.** A restart of the process clears the table and the latch.
7. **The operator is identified by a caller byte.** Authenticating the operator is the caller's job.
8. **Budgets can add up to more than the table holds.** An advisor within its budget can therefore hit
   FULL, which latches STOP.
9. **Caps limit the linear speed, not the yaw rate.**
10. **No escape rule yet.** Inside an active keep-out, the robot cannot move out on its own; that is a
    liveness question these proofs do not address.

## Re-run

```bash
make host-test                                           # includes build/advice_test
build/advice_test 5000000                                # the random comparison, 5M cases
JOBS=5 qnx/proofs/run_proofs_advice.sh --mutants         # 11 proofs, 5 covers, 25 seeded bugs
qnx/proofs/run_proofs_advice.sh --only 'PA8|M:cap'       # a subset (bash regex on the job name)
qnx/proofs/run_proofs_advice.sh --long                   # adds PA8 with the real cap test (slow)
```

Environment: `PROOF_TIMEOUT` (default 10800 s per proof), `FAIL_TIMEOUT` (default 1800 s per cover or
mutant), `JOBS`, `CBMC`, `SAT`.
