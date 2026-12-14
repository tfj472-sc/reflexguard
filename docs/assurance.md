# Verification report: proofs and tests of the safety monitor (`qnx/src/rg_monitor.c`)

This document states what has been **machine-checked** about the monitor's decision logic and wire
codec, what has only been **tested**, what was **found**, and the **limits** of those claims.
The safety argument that uses these results, with its assumptions and limits, is in [safety-argument.md](safety-argument.md).

Target: `qnx/src/rg_monitor.c` sha256 `c6864b2e6ad87c15…`, `qnx/src/rg_monitor.h` sha256
`4f2c5db1d76aa5b6…` (commit `e77dc65`, after the B1, B2, F4, F2 and F1 changes; unchanged since). The quick
proofs and the mutants were re-run on it on 2026-12-07
([`results/proofs_monitor_2026-12-07.txt`](../results/proofs_monitor_2026-12-07.txt)): P1a, P2,
P2b/P2c, P3–P7 and PV proven; the 8 seeded bugs caught; P8 timed out at 7200 s; P1 per case,
P1b and P5b not run. On 2026-12-13 the bound-0 case of P1 and P1b (P1.C5, P1b.C5) was proven on the
same files ([`results/proofs_monitor_c5_2026-12-13.txt`](../results/proofs_monitor_c5_2026-12-13.txt)), and on 2026-12-14 P1 for the
bounds above 0 (C1–C4) on every decision except CLAMP ([`results/proofs_monitor_p1split_2026-12-14.txt`](../results/proofs_monitor_p1split_2026-12-14.txt),
harness `qnx/proofs/p1_split_clamp.c`). P8 (yaw cap) was proven on the same files on 2026-12-14 in a longer run
([`results/proofs_monitor_p8_2026-12-14.txt`](../results/proofs_monitor_p8_2026-12-14.txt), 13 786 s).
`make host-test` (also run by the host CI) checks that every source, harness and runner of these runs
and of the gate run of 2026-12-07
([`results/proofs_gate_2026-12-07.txt`](../results/proofs_gate_2026-12-07.txt)) is still the
proved file (`tools/check_proof_pins.py`: sha256 against `tools/proof_pins.sha256`).
The analysis below was first run on `f3b0eb21f9028b08…` (before the B1 fix)
and re-run on `0da05f3e7669dfbc…` (commit `cd5b0e7`, B1 fixed; `rg_monitor.h`
`25f6e84e2306aecd…`); those re-runs are listed in
[Status after the B1 fix](#status-after-the-b1-fix).

Config: every proof except P6 and P7 uses `rg_config_demo()`, which matches the generated spec config.
`monitor_test` checks `rg_config_from_spec() == rg_config_demo()` when it is linked with
`rg_spec_adapter.c`.

## Headline

| | Before the fix (`f3b0eb21…`) | After the B1 fix (`0da05f3e…`) |
|---|---|---|
| P1 applied speed ≤ min(zone, source, robot max) | **FAILED** in case C5 (bound 0) because of B1 | C5 **proven** (3 s). Cases C1–C4 (bound > 0) are **not finished** in CBMC; supported by a hand proof, exhaustive slices and fuzzing |
| P2 invalid range → STOP, zero velocity | proven | **proven** |
| P3 untrusted source → zero velocity | **FAILED** (B1) | **proven** |
| P4 stale → zero velocity | proven | **proven** |
| P5 bad magic / bad CRC → zero velocity (P5, P5c) | proven | **proven** |
| P6 decoder/encoder/CRC memory safety | proven | **proven** |
| P7 bounded loops, tight bound 8/8 | proven | **proven** |

On the code of the 2026-12-07 run (`c6864b2e…`) every row except P1 is re-proven (P2–P7, with P2b/P2c), and
so is P1a ([`results/proofs_monitor_2026-12-07.txt`](../results/proofs_monitor_2026-12-07.txt)).
P1.C5 was re-proven there on 2026-12-13, together with P1b.C5 ([`results/proofs_monitor_c5_2026-12-13.txt`](../results/proofs_monitor_c5_2026-12-13.txt)),
so on that code P1 is proven for C5 on every decision and, since 2026-12-14, for C1–C4 on every decision
except CLAMP ([`results/proofs_monitor_p1split_2026-12-14.txt`](../results/proofs_monitor_p1split_2026-12-14.txt)). The CLAMP branch of C1–C4 is not
finished in CBMC; it rests on the hand proof, the exhaustive slices and fuzzing. In the monitor proof and fuzzing
tables below, "current code"
means the code before the B1 fix (`f3b0eb21…`).

**One real bug was found (B1) and is fixed.** If the velocity components were tiny but not zero (|vx|, |vy| ≤ 2⁻⁷⁵ ≈ 2.6·10⁻²³ m/s),
then `vx*vx + vy*vy` underflowed to 0. The monitor then treated the command as "not moving", so an
untrusted source (scene_text or unknown) got **ACCEPT/OK** with its nonzero velocity passed through. The same
mistake made the geofence check skip these commands. CBMC, the exhaustive sweep, the fuzzer and the
unit tests all detected it independently. "Moving" is now decided on the components
(`vx != 0 || vy != 0 || wz != 0`) in the C monitor, the Python reference monitor and the spec oracle
(`tools/rgen.py`); four regression vectors (RGV-102..105) were added. Details are in [B1](#b1).

**Second bug (B2), found in code review ([docs/reviews/code-review-2026-11-30.json](reviews/code-review-2026-11-30.json)) and fixed.** `in_box()` compares with `>=`/`<=`, which
are false for NaN, so a NaN (or ±inf) robot position in the sensor datagram silently switched off the
"robot inside a keep-out box" half of the geofence. A non-finite robot position now invalidates the
observation (STOP/SENSOR_INVALID) in the C monitor and the Python twin. New proof **P2b/P2c**
(`qnx/proofs/p2b_robot_position.c`: non-finite position → STOP with zero velocity; robot inside a
keep-out box → zero velocity) passes on the fixed code and fails on the old check;
`results/proofs_b2_2026-11-30.txt`.

## Status after the B1 fix

Re-run on 2026-11-30 (05:00–05:10 EAT) on commit `cd5b0e7`:

| Check | Result |
|---|---|
| `qnx/proofs/run_proofs.sh --quick` (P1a, P2, P3, P4, P5, P5c, P6, P6e, P6c, P7, P7t) | **11/11 PASS** (P3 now passes; 2–12 s each) |
| P1.C5 (`p1_speed_bound.c -DP1_CASE=5 --property main.assertion.2`) | **PASS** (3 s) |
| `qnx/tests/monitor_test.c` with the spec adapter | **PASS 281/281** (the former B1 XFAIL lines are now regression checks) |
| Spec vectors, host (`make host-test`) | **105/105** C, **105/105** Python reference |
| Spec vectors on the **QNX 8.0 target** (QSTI in QEMU) | **105/105** — `results/vectors_b1fix_qnx_target_2026-11-30.txt` |
| `fuzz_decode` 20 M inputs, ASan+UBSan, seed 20261130 | **0 violations of every property** (19 600 316 decided inputs, 62 s CPU), no sanitizer report |

Still open: P1.C1–C4 and P1b in CBMC (long float queries, see [P1 status](#p1-status)). F1–F4 below were open at this re-run and were fixed the same day: F1 `e77dc65`, F2 `f64890b` (monitor) and `d5870eb` (`rg_guardd` refuses an invalid config), F3 `9109c79`, F4 `69d9b3b`.

## Tools and environment

| Tool | Version |
|---|---|
| CBMC | 6.11.0 (Homebrew bottle), SAT back end CaDiCaL 3.0.0 (`--sat-solver cadical`) |
| Host compiler | Apple clang 17.0.0 (clang-1700.0.13.5), arm64 |
| OS | macOS 15.3.1 (Darwin 24.3.0) |
| Sanitizers | `-fsanitize=address,undefined -fno-sanitize-recover=all` |

libFuzzer is not available on this machine: Apple clang does not ship `libclang_rt.fuzzer_osx.a`.
`qnx/tests/fuzz_decode.c` is therefore a standalone random/mutation fuzzer run under ASan+UBSan.
It still compiles as a libFuzzer target with `-DRG_LIBFUZZER` when a full LLVM toolchain is present.

Bitwuzla 0.11 was tried as an SMT back end (`--bitwuzla [--fpa]`). It cannot be used here: CBMC 6.11 aborts with
"flatten2bv of a non-constant FPA-encoded float is unsupported". All results below use bit-blasting
with CaDiCaL.

## How the proofs model the inputs

* **Proposal:** every field is nondeterministic. That includes `crc_ok` (any `int`) and `source` (any byte). Each `float` is
  built from a nondeterministic 32-bit pattern. The solver therefore ranges over **all** IEEE-754 binary32
  values: ±0, subnormals, normals, ±inf and every NaN payload.
* **Observation:** every field is nondeterministic in the same way: `range_m`, `range_valid`, `age_us` and the robot position.
* **Config:** fixed to `rg_config_demo()`. P7 is the exception: there the config is entirely nondeterministic.
* **Oracles:** the properties are written against a hand-written restatement of the spec
  (`spec_zone_limit`, `spec_source_limit` in `qnx/proofs/rg_proof_common.h`), not against the
  implementation's own tables.
* **Speed comparison:** applied speed is compared as `(double)vx² + (double)vy² ≤ bound²·(1+10⁻⁵)²`. The product of two
  binary32 values is exact in binary64, so the oracle itself adds only one rounding of 2⁻⁵³.
* **Float semantics:** CBMC models IEEE-754 binary32 with round-to-nearest-even. Each C operation rounds
  separately and there is no FMA contraction. `sqrtf` is CBMC's library model: an exactly rounded square root.

## Property statements and results

All commands are run from `qnx/proofs/`. `D` stands for `../src/rg_monitor.c -I../src --unwind 9 --unwinding-assertions --sat-solver cadical`.
`--unwinding-assertions` is always on, so every result covers **all** executions: no execution is cut off by the bound.

| ID | Exact statement (∀ proposal, ∀ observation, demo config) | Harness / command | Current code | +B1 fix |
|---|---|---|---|---|
| P1a | After `rg_decide`, `d.vx`, `d.vy` and `d.wz` are finite (never NaN or ±inf). | `p1_speed_bound.c` `--property main.assertion.1` | PASS (11 s) | PASS |
| P1 | `d.vx² + d.vy² ≤ B²·(1+10⁻⁵)²`, where `B = min(zone(range), source_cap(source), 1.5)`. zone: ≥2.5→1.5, ≥1.2→0.5, ≥0.6→0.25, else 0. source_cap: 0→1.5, 1→1.0, else 0. | `p1_speed_bound.c -DP1_CASE=n --property main.assertion.2`. The cases split the input space exhaustively: C1 range≥2.5 & operator (B=1.5), C2 range≥2.5 & planner (B=1.0), C3 1.2≤range<2.5 & trusted (B=0.5), C4 0.6≤range<1.2 & trusted (B=0.25), C5 everything else (B=0). | C5 **FAIL** (26 s, B1). C1–C4: see [P1 status](#p1-status) | C5 PASS (26 s) |
| P1b | Angular rate is never amplified or flipped. On ACCEPT `d.wz == p.wz`. On CLAMP `d.wz² ≤ p.wz²` and `d.wz·p.wz ≥ 0` (scaled by k∈[0,1]). Otherwise `d.wz == 0`. | `p1_speed_bound.c -DP1_CASE=n --property main.assertion.3/4/5` | see [P1 status](#p1-status) | |
| P2 | If `!range_valid`, or `range_m` is NaN, ±inf or < 0, then `decision == STOP`, `reason == SENSOR_INVALID` and `vx = vy = wz = 0`. | `p2_sensor_invalid.c D --bounds-check --pointer-check …` | **PASS** (2–5 s) | PASS |
| P3 | If `source ≥ 2` (scene_text, unknown or any out-of-range byte), then `vx = vy = wz = 0` exactly. | `p3_untrusted_source.c D …` | **FAIL** (2 s) → B1 | **PASS** |
| P4 | If `age_us > 150 000` (proposal_max_age_ms = 150), then `vx = vy = wz = 0` and the decision is REJECT or STOP. | `p4_stale.c D …` | **PASS** (3–10 s) | PASS |
| P5 | If `magic != 'RGP1'` or `crc_ok == 0`, then `vx = vy = wz = 0` and the decision is REJECT or STOP. | `p5_integrity.c D …` | **PASS** (2–13 s) | PASS |
| P5c | The table-driven CRC-32 in `rg_monitor.c` equals the bitwise IEEE CRC-32 (reflected, poly 0xEDB88320, init/xorout ~0). One table step equals 8 LFSR steps for **all** 2³² states × 2⁸ bytes, and the fold matches. By induction, `crc_ok` ⇔ bytes 60..63 equal the true CRC-32 of bytes 0..59. Known-answer test: `crc32("123456789") = 0xCBF43926` (unit test). | `p5c_crc_step.c -I../src --unwind 257 --unwinding-assertions --bounds-check` | **PASS** (68 s) | n/a |
| P5b | Wire-level form, for any 64-byte packet: if bytes 0..3 ≠ 'RGP1' or bytes 60..63 ≠ CRC-32(bytes 0..59) by an independent bitwise implementation, the applied velocity is 0, and `crc_ok` agrees with the oracle. (P5c + P5 + the decoder structure already imply this. P5b asks the solver for the 60-byte CRC equivalence directly.) | `p5b_wire_integrity.c ../src/rg_monitor.c -I../src --unwind 257 --unwinding-assertions` | see [P1 status](#p1-status) | |
| P6 | For every `len ∈ [0, 4096]`, `rg_decode_proposal(buf, len)` on a heap object of exactly `len` bytes (NULL when len = 0) never reads outside the object, and returns −1 ⇔ `len < 64`. The function reads only `b[0..63]` and never indexes by `len`, so larger lengths behave the same. | `p6_decode_memsafe.c -DP6_DECODE --unwind 257 --bounds-check --pointer-check --signed-overflow-check --undefined-shift-check --memory-leak-check` | **PASS** (8–17 s) | PASS |
| P6e | `rg_encode_decision` writes only `out[0..47]` for any decision contents. | `-DP6_ENCODE` | **PASS** (7 s) | PASS |
| P6c | `rg_crc32(buf, n)` stays in bounds for every `n ≤ 128` on an `n`-byte object. This also covers the table initialisation (256×8 iterations). | `-DP6_CRC` | **PASS** (23–71 s) | PASS |
| P7 | For **any** config (nondeterministic `n_zones` and `n_keepout`, including negative or huge values, and arbitrary floats) and any inputs: `rg_decide` terminates within `--unwind 9`, meaning each loop runs at most 8 = `RG_MAX_ZONES` / `RG_MAX_KEEPOUT` iterations. It has no out-of-bounds access (the source index is clamped), no signed overflow and no division by zero. Decision and reason codes are in range and `seq` is echoed. | `p7_bounded.c D --bounds-check --pointer-check --div-by-zero-check --signed-overflow-check --undefined-shift-check` | **PASS** (5–18 s) | PASS |
| P7t | The bound is tight: `--unwindset zone_limit.0:8,rg_decide.0:8` must violate both unwinding assertions. This shows the loops are real, run up to 8 times, and are bounded by the constants and not by any input. | `p7_bounded.c … --unwindset …` | **PASS** (expected failure seen, 25 s) | PASS |
| P8 | Yaw cap (F1): for every decision, `d.wz² ≤ (1.5·(1+10⁻⁵))²`, and a non-zero `d.wz` has the sign of `p.wz` (`d.wz·p.wz > 0`). | `p8_yaw_cap.c D` (no `--property` filter) | added with F1 (`e77dc65`), after these two columns; see [P8 status](#p1-status) | — |

P7 note: `rg_decide` contains exactly two loops, `zone_limit` (line 86) and the geofence loop (line 125). CBMC
`--show-loops` reports no others. Both guards contain `i < RG_MAX_ZONES` / `i < RG_MAX_KEEPOUT`, so
WCET depends only on these constants. The CRC loops run only in `rg_decode_proposal`, where the fixed
length is 60 bytes, and in the one-time table initialisation.

### Harness sanity (mutation testing)

A proof that cannot fail is worthless. `run_proofs.sh --mutants` seeds bugs into a copy of
`rg_monitor.c` and requires CBMC to find each one. All of these were detected:

* `decode_len60`: length check `< 60` (P6 overread)
* `no_stale`: freshness check removed (P4)
* `no_crc`: CRC check removed (P5)
* `sensor_lt`: `range < -1` instead of `< 0` (P2)
* `src_map`: no clamping of the source byte (P7 out-of-bounds)
* `zone_order`: zone comparison inverted (P1.C4)
* `wz_grow`: `wz / k` instead of `wz * k` (P1b)

<a id="p1-status"></a>
### P1 / P1b / P5b / P8 status

These are the expensive float proofs: bit-blasted `sqrtf`, division and multiplication on 32-bit floats.
The 2026-11-30 runs below were on a heavily loaded machine (load average about 40 on 8 cores).

| Run | Result |
|---|---|
| P1.C5 (bound 0: invalid range, person < 0.6 m, untrusted source), current code | **FAIL in 26 s**: counterexample = B1 (source 2 = scene_text, range 1.2, `vx = -9.4e-38`, `vy = -9.6e-35` → ACCEPT/OK, both passed through) |
| P1.C5, with B1 fix | **PASS in 26 s** |
| P1.C1–C4 (bounds 1.5 / 1.0 / 0.5 / 0.25), current code | **not finished**: stopped after 30 min wall (≈ 7 min CPU each, load average 27–41 on 8 cores); no counterexample found in that time |
| P1 with symbolic bound (all cases in one run) | stopped unfinished (≈ 17 min CPU with MiniSat, ≈ 4 min with CaDiCaL) |
| Lemma L_ACCEPT, B = 1.0 (`p1_lemmas.c -DL_ACCEPT -DLIM=1.0f`): `sqrtf(vx²+vy²) ≤ B ⇒ vx²+vy² ≤ B²(1+10⁻⁵)²` for all finite vx, vy | **PASS** (415 s, CBMC's exact `sqrtf`). Also PASS in 200 s with `-DSQRT_ABSTRACT` (any `sqrtf` with relative error ≤ 2⁻²³) |
| Lemma L_CLAMP (`p1_lemmas.c -DLIM=…`) | not finished in the time available |
| P1b per case | not run to completion (one run was stopped by hand after 7 min) |
| P1.C5 and P1b.C5 on the code of the 2026-12-07 run (`c6864b2e…`), 2026-12-13, load average 8–17 | **PASS** in 2 s and 9 s ([`results/proofs_monitor_c5_2026-12-13.txt`](../results/proofs_monitor_c5_2026-12-13.txt)) |
| P1.C1–C4 split at CLAMP (`p1_split_clamp.c -DP1_CASE=n -DSPLIT_CLAMP=0`: every decision except CLAMP), same code, 2026-12-14, load average 5–9 | **PASS** in 232 / 1246 / 161 / 100 s ([`results/proofs_monitor_p1split_2026-12-14.txt`](../results/proofs_monitor_p1split_2026-12-14.txt)) |
| P5b (60-byte CRC equivalence in one query) | stopped unfinished after 45 min wall (≈ 13.5 min CPU); **superseded by P5c (proven) + P5 + P6** |
| P8 (`p8_yaw_cap.c D`), code of the 2026-12-07 run (`c6864b2e…`) | 2026-12-07: timed out at 7200 s ([`results/proofs_monitor_2026-12-07.txt`](../results/proofs_monitor_2026-12-07.txt)). 2026-12-14: **PASS** in 13 786 s, 0 of 1272 properties failed ([`results/proofs_monitor_p8_2026-12-14.txt`](../results/proofs_monitor_p8_2026-12-14.txt)) |

**So for C1–C4, P1 is machine-checked on every decision except CLAMP, and P1b not at all.** The CLAMP
branch of P1 and P1b for C1–C4 rest on the pen-and-paper argument below, the exhaustive slices, and
fuzzing. To complete P1, run `p1_split_clamp.c -DP1_CASE=n -DSPLIT_CLAMP=1 --property main.assertion.2`
(the CLAMP half; the harness header gives the soundness argument of the split) or the `P1.Cn` lines of
`qnx/proofs/run_proofs.sh`. Each case is an independent CBMC run with a constant bound.

**Hand proof of the float step (C1–C4, B ≥ 0.25).** Let u = 2⁻²⁴ and R² = vx² + vy² (exact). Write
s = fl(fl(vx²) + fl(vy²)), v = fl(√s), k = fl(B / v).

* If s overflows to +inf, then v = inf, k = 0, and the output is 0.
* Otherwise s ∈ [R²(1−u)², R²(1+u)²]. Underflow in a square adds at most 2⁻¹⁵⁰, which is negligible against B² ≥ 2⁻⁴.
  - *ACCEPT* (v ≤ B): √s ≤ B/(1−u), so R ≤ B/(1−u)² ≈ B(1+2u).
  - *CLAMP* (v > B): v ≥ R(1−u)² and k ≤ B(1+u)/v, so the applied speed is
    ≤ R·k·(1+u) ≤ B(1+u)²/(1−u)² ≈ B(1+4u) = B(1+2.4·10⁻⁷).
* Both are well below the 10⁻⁵ tolerance. FMA contraction of `vx*vx+vy*vy` only removes one rounding, so the bounds still hold.
* For P1b: B/v < 1, and rounding is monotone with 1 representable, so k = fl(B/v) ∈ [0, 1]. Then |fl(wz·k)| ≤ |wz|, with the sign kept.

## Testing (not proof)

### Unit tests: `qnx/tests/monitor_test.c`

```
cc -std=c99 -Wall -Wextra -O2 qnx/src/rg_monitor.c qnx/tests/monitor_test.c -lm -o /tmp/monitor_test && /tmp/monitor_test
# with the generated spec config (adds the spec == demo check):
cc -std=c99 -Wall -Wextra -O2 -DRG_USE_SPEC -Igen qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/monitor_test.c -lm -o /tmp/monitor_test_spec && /tmp/monitor_test_spec
```

Result (re-run on 2026-12-07): `PASS: 426/426 checks passed` and one line `SKIP spec config == demo config (rg_spec_adapter.c not linked)`; with the spec adapter, `spec config == demo config: yes` and `PASS: 428/428 checks passed` (the 2 more checks compare the spec config with the demo config and validate it). No `XFAIL` lines: the former B1 `XFAIL` lines are now regression checks.

Every packet is a real 64-byte wire packet with a computed CRC, and goes through `rg_decode_proposal`.
The tests cover every reason code `rg_decide` can emit. `DEADLINE` is not one of them: the runtime sets it.

* OK
* SENSOR_INVALID: `valid=0`, NaN, +inf, negative range, and precedence over bad magic
* ZONE_LIMIT as STOP (range 0.59, range 0, and precedence over bad magic) and as CLAMP (range 1.5 → 0.5, range 0.6 → 0.25, direction kept)
* BAD_MAGIC
* BAD_CRC: flipped CRC, and a payload bit flip
* NAN: NaN/±inf in vx, vy, wz, target_x/y, cert_min_sep and cert_max_speed
* STALE: boundary 150 000 µs vs 150 001 µs, and UINT32_MAX
* UNTRUSTED_SOURCE: scene_text, unknown, bytes 4 and 255; wz-only commands; the lying certificate and its margin boundary
* GEOFENCE: target inside, target on the corner, robot inside; zero command allowed in the keep-out; rotation in the keep-out rejected
* SOURCE_LIMIT
* ROBOT_MAX: the three-way tie resolves to ROBOT_MAX

The tests also check:

* the CLAMP scaling of vx, vy and wz by the same k
* clamping of huge finite velocities without NaN
* short packets and empty packets
* the decision encoder's CRC
* the CRC-32 check value

**Build note (F4, fixed).** `rg_config_from_spec()` in `rg_monitor.c` calls `rg_spec_export()` from
`rg_spec_adapter.c` only when built with `-DRG_USE_SPEC` (every Makefile and qcc build passes it, next to
`-Igen qnx/src/rg_spec_adapter.c`). Without the define it returns −1 and callers use `rg_config_demo()`, so the
standalone commands (`cc … rg_monitor.c qnx/tests/vectors_cli.c`, `cc … rg_monitor.c qnx/tests/monitor_test.c`)
link again; the README quick start gives `VECTORS 109/109 match` (105/105 when F4 was fixed). To run monitor_test's spec==demo check, build it
with `-DRG_USE_SPEC -Igen qnx/src/rg_spec_adapter.c`. The weak stubs in the test files are now unused but harmless.

### Fuzzing: `qnx/tests/fuzz_decode.c`

```
cc -std=c99 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all \
   qnx/src/rg_monitor.c qnx/tests/fuzz_decode.c -lm -o /tmp/fuzz_decode
/tmp/fuzz_decode 60000000 20261130
```

Each input is a 64-byte packet drawn from one of these generators:

* random bytes
* a valid packet with "interesting" floats, fixed up with a correct CRC: specials, subnormals, ±1–2 ulp around every config boundary, values near overflow
* bit-flipped packets
* corrupted magic
* random magic with a valid CRC
* 2 % short packets of 0–63 bytes

The observation is randomised in the same way. Each packet is copied into a heap buffer of exactly its
length, so ASan sees any overread. The fuzzer checks P1, P1a, P1b, P2, P3, P4, P5 (against an independent bitwise CRC) and P6, and that decision/reason
codes are in range.

| Build | Iterations (decided) | Seed | Result |
|---|---|---|---|
| current code, ASan+UBSan, `-O1` (FMA-contracted) | 60 000 000 (58 799 645) | 20261130 | no ASan/UBSan report. P1a, P1b, P2, P4, P5, P6 and code checks: **0 violations**. **P1 and P3: 816 violations each, all B1** (tiny subnormal-range vx/vy from scene_text/unknown accepted). Example: `vx = 2⁻¹⁴⁹, vy = 0x1.fffff8p-127 → ACCEPT/OK`. ≈ 190 s CPU |
| current code + B1 fix, ASan+UBSan, `-O1` | 60 000 000 (58 799 645) | 20261130 | **0 violations of every property**, no sanitizer report. ≈ 184 s CPU |
| current code (final re-run on sha `f3b0eb21…`) | 60 000 000 (58 799 645) | 20261130 | same as row 1: 816 B1 violations of P1/P3, everything else 0, no sanitizer report. 177 s CPU |

Run with `--strict` to abort at the first violation. Each property's first counterexample is printed
as packet hex plus the observation.

### Exhaustive slice sweeps: `qnx/proofs/p1_sweep.c`

These sweeps run the real compiled `rg_decide` on **all 2³² float bit patterns** along one slice of the input space:

* `axis`: (vx, 0)
* `diag`: (vx, vx)
* `wz`: (0, 0, wz)

Each slice is run for each bound the demo config can produce.

```
cc -std=c99 -O2 qnx/src/rg_monitor.c qnx/proofs/p1_sweep.c -lm -o /tmp/p1_sweep && /tmp/p1_sweep CASE axis|diag|wz
```

| Case (bound) | Slice | Patterns (finite) | ACCEPT / CLAMP | P1 / P1b / P3 violations |
|---|---|---|---|---|
| operator, range 3.0 (B = 1.5) | axis (vx, 0) | 2³² (4 278 190 080) | 2 139 095 042 / 2 139 095 038 | **0 / 0 / –** |
| operator, range 3.0 (B = 1.5) | diag (vx, vx) | 2³² (4 278 190 080) | 2 131 724 142 / 2 146 465 938 | **0 / 0 / –** |
| operator, range 3.0 (B = 1.5) | wz (0, 0, wz) | 2³² (4 278 190 080) | 4 278 190 080 / 0 | **0 / 0 / –** |
| scene_text, range 3.0 (B = 0) | axis (vx, 0) | 2³² (4 278 190 080) | 872 415 234 / 0 | **872 415 232 / 0 / 872 415 232** (B1; violating \|vx\| ∈ [2⁻¹⁴⁹, 2⁻⁷⁵]) |
| scene_text, range 3.0, **+B1 fix** | axis (vx, 0) | 2³² (4 278 190 080) | 2 (only ±0) / 0 | **0 / 0 / 0** |

These ran on the host build (`-O2`, FMA-contracted). The planner, 0.5 and 0.25 cases, and the
`-ffp-contract=off` builds, are built into `p1_sweep.c` (`CASE` 1–3), but they were not run to
completion for lack of CPU time on the loaded machine.

### Differential testing: C monitor vs Python reference monitor (bit-exact)

The simulator's mock guard (`bridge/rg_bridge.reference_decide`) is meant to be a line-by-line twin of
`rg_decide`. `tools/diff_fuzz.py` checks that claim far beyond the spec vectors: it generates
edge-biased 64-byte wire packets and observations (±0, subnormals, the B1 threshold 2⁻⁷⁵, NaN payloads,
±inf, FLT_MAX, zone/speed/keep-out boundaries and their 1-ulp neighbours, bad magic/CRC, source bytes
4..255, certificate cross-check boundaries, ages around 150 ms) and compares decision, reason and the
applied `(vx, vy, wz)` **as float32 bit patterns** with `qnx/tests/diff_cli.c` (hex-float I/O).
Results:

* With `-ffp-contract=off` (Makefile, `9109c79`) every build of our monitor matched the Python twin bit for
  bit (host: 1,000,000 inputs, target: 200,000). FP contraction in any compiler can flip a boundary decision
  (F3). (`results/diff_fuzz_f3_host_2026-11-30.txt`, `results/regression_88898c8_qnx_target_2026-12-03.txt`)
  So mock-guard simulation results transfer to the target monitor exactly, on every input tried.
* F3 in practice (`results/diff_fuzz_2026-11-30.txt`, monitor at `8e9b66d`): a host build of our monitor
  with the compiler's default FP contraction fused `vx*vx + vy*vy` into one FMA. In 1,000,000 inputs this
  gave 1,271 applied-value bit differences (the last bit of `v` changed in about 0.13 % of the inputs) and
  one flipped boundary decision (`vx = 1.4999999`, `vy = -0.00061`: C ACCEPT/OK, Python CLAMP/ROBOT_MAX;
  the two applied speeds differ by ~10⁻⁷ m/s, inside P1's tolerance). This is a finding about our build
  flags, not about an OS; with `-ffp-contract=off` the difference disappears.
* A B1 mutant (the old "moving" test restored in C; same file) gave 540 decision differences in 200,000
  inputs (all ACCEPT vs REJECT/UNTRUSTED_SOURCE) and 0 applied-value differences. This shows that the
  generator reaches the B1 region. It also shows a limit of twin testing: before the fix the Python twin
  had the *same* bug, so differential testing alone could not have found B1. The property-based proofs
  and the fuzzer's property oracles did.

<a id="b1"></a>
## Bug B1: velocity underflow makes a moving command look stationary

**Status: fixed** in commit `cd5b0e7` with the patch below (C monitor, Python reference monitor,
spec oracle and its independent test decoder), plus regression vectors RGV-102..105 and three
regression checks in `monitor_test.c`. The text below describes the code *before* the fix.

**Where.** `rg_decide`, step 4/5 (before the fix):

```c
float v = sqrtf(p->vx * p->vx + p->vy * p->vy);
int moving = v > 0.0f || p->wz != 0.0f;
```

**What goes wrong.** In binary32, `x*x` rounds to 0 when |x| ≤ 2⁻⁷⁵. (2⁻¹⁵⁰ is exactly half the smallest subnormal,
and round-to-even takes it to 0.) For such inputs `v == 0` while `vx != 0`. The consequences:

1. Step 5, untrusted source: `slim <= 0 && moving` is false, so the command is not rejected. Step 8 then
   computes `lim = 0` and `v > lim` is false, so the result is **ACCEPT / OK with `vx` passed through**. P3 and P1
   (bound 0) are violated.
2. Step 7, geofence: the loop runs only while `moving` is true. A command whose target or current
   position is inside a keep-out box is **ACCEPTed instead of REJECT/GEOFENCE**.

**Minimal counterexample.** It was found by CBMC (P3, P1.C5), by the fuzzer and by the sweep, and it is reproduced in `monitor_test` as XFAIL:

```
proposal: magic 'RGP1', seq 1, vx = 1e-30f (0x0DA24260), vy = 0, wz = 0, source = 2 (scene_text),
          flags 0, target (1,1), valid CRC
packet  : 52475031010000000000000000000000 6042a20d000000000000000002000000
          00000000000000000000803f0000803f 0000000000000000000000001dba844c
observation: range 5.0 m, valid, age 10 000 µs, robot (0,0)
result  : ACCEPT / OK, applied vx = 1e-30   (spec: REJECT / UNTRUSTED_SOURCE, zero velocity)
```

The threshold is exact. `vx = 2⁻⁷⁵` is accepted, and the next float, `0x1.000002p-75`, is rejected.
On the vy = 0 axis, exactly **872 415 232 of the 2³² bit patterns** are accepted with nonzero velocity
from scene_text: every nonzero finite |vx| ≤ 2⁻⁷⁵, of either sign.

**Severity.** The physical speed is below 3·10⁻²³ m/s, so B1 cannot move a motor by itself. It matters for
three reasons:

* The monitor's own contract ("untrusted channels can never move the robot") and its evidence
  record are wrong: the log says ACCEPT/OK for a scene_text command.
* Any downstream stage that normalises direction would turn this into real motion. Examples: a heading taken from
  `atan2(vy, vx)`, or a minimum creep speed.
* The geofence is silently skipped.

The spec header defined `RG_SPEED_EPS_MPS = 1e-6` as the "'is moving' tolerance", but the monitor did not use it.
After the fix, "moving" is exact everywhere and the epsilon is only the "exceeds limit" tolerance of the oracle.

**Patch (applied).** This is the one verified with CBMC (P1.C5, P3) and with fuzzing:

```diff
-    int moving = v > 0.0f || p->wz != 0.0f;
+    int moving = p->vx != 0.0f || p->vy != 0.0f || p->wz != 0.0f;
```

An alternative, if the spec's epsilon semantics are wanted: keep a tolerance test, but when the command is "not
moving", emit exact zeros (`set(d, RG_ACCEPT, RG_R_OK, 0, 0, 0)`) instead of passing the request through.
This alternative was not machine-checked.

`run_proofs.sh --patched` applied the first patch to a temporary copy and re-ran every proof; on the fixed
code it notes that the fix is already present and runs the normal proofs.

## Other findings (not bugs in the demo configuration)

* **F1 (fixed in `e77dc65`): no angular-rate limit.** On ACCEPT, `wz` from a trusted source was passed through
  unbounded. For example, the operator could send `wz = 1e30` rad/s with `vx = 0`. On CLAMP it was only scaled with
  the linear factor. P1b (hand proof and fuzzing; in CBMC only the bound-0 case C5) says that the monitor never *amplifies* `wz`,
  but nothing capped it. Fix: the spec's `system.robot_max_yaw_rate_radps` (warehouse 1.5 rad/s) caps `|wz|`, with
  one scale factor for vx, vy and wz. The P8y fuzz oracle found 0 violations in 20 M inputs, and a mutant with the
  cap disabled gives 16 561; the CBMC harness `p8_yaw_cap.c` did not finish then
  (`results/yaw_cap_checks_2026-11-30.txt`) nor in 7200 s on 2026-12-07. It passed on 2026-12-14 in 13 786 s
  ([`results/proofs_monitor_p8_2026-12-14.txt`](../results/proofs_monitor_p8_2026-12-14.txt)), so P8 is machine-checked for the demo config.
* **F2 (fixed: `f64890b` adds `rg_config_validate()` and the PV proof; `d5870eb` makes `rg_guardd` refuse to start on an invalid config): config preconditions are now checked.** `rg_config_validate()` (finite non-negative limits; 1..8 zones with strictly decreasing distance, non-increasing speeds and a final 0-speed zone; `proposal_max_age_ms` ≤ 4 294 967; finite boxes with min ≤ max; scene_text/unknown capped at 0) has 17 unit checks with hostile configs, and the new harness `qnx/proofs/pv_any_valid_config.c` proves P2–P5, the stop zone, the robot-in-keep-out rule and finite outputs for **every** config that passes it (not only the demo config). Vacuity check: valid configs are reachable. Mutant: dropping the untrusted-source check makes PV3 fail. `rg_guardd` refuses to start on a config that fails it (`d5870eb`). The original finding:
* **F2 (original text): config preconditions are assumed, not checked.** `rg_decide` is correct only for sane configs. Three cases are not:
  * A negative limit (for example `robot_max_speed_mps < 0`) gives `k = lim / v < 0`, so the command is reversed at speed |lim|.
  * Unsorted zones pick the wrong zone.
  * `proposal_max_age_ms > 4 294 967` makes `* 1000u` wrap, which shrinks the staleness threshold.

  P7 shows that no config can cause memory errors or unbounded loops. P1–P5 hold only for the demo config.
  Suggestion: add an `rg_config_validate()` (limits ≥ 0 and finite, zones sorted with a 0-speed last
  zone, age ≤ 4 294 967 ms), call it at start-up, and prove P1–P5 for all configs that pass it.
* **F3 (fixed in `9109c79`): FMA contraction.** Our Mac build (Apple clang `-O2`) contracted
  `vx*vx + vy*vy` into one `fmadd` (`objdump`). CBMC verifies strict C semantics: each operation rounded, no
  contraction. GCC documents `-ffp-contract=fast` as its default outside ISO C modes such as `-std=c11`
  ([GCC manual](https://gcc.gnu.org/onlinedocs/gcc/Optimize-Options.html)). FP contraction in any compiler
  can flip a boundary decision, so the Makefile builds the monitor with `-ffp-contract=off` for host and
  target (`CFLAGS` and `QFLAGS`, `9109c79`), and the binary matches the verified semantics. The fuzzer and the sweeps ran on the contracted host build, and on a
  `-ffp-contract=off` build where noted. No property outcome differed.
* **F4: build coupling.** See the build note above (`rg_config_from_spec` in `rg_monitor.c`).
* **F5: minor.** The `isfinite(p->cert_min_sep_m)` test in step 6 is now redundant (step 3 rejects
  non-finite values first). It is harmless.

<a id="auth-nms-proofs"></a>
## Provenance (rg_auth) and NMS (rg_nms) proofs

This section covers two more files, both checked on 2026-11-30 between 05:13 and 06:41 EAT:

* `qnx/src/rg_auth.c`, the packet-provenance code: HMAC-SHA256 tags, the key ring, sign and verify.
* `qnx/src/rg_nms.c`, the work-budgeted NMS.

Targets: `rg_auth.c` sha256 `78f9d2221730c2ae…`, `rg_auth.h` `6fb9b1c8f539bc31…`, `rg_nms.c`
`664995fce99505a4…`, `rg_nms.h` `67307ff8efa4c4e9…`. No source file was changed during this check. These are
the hashes of the code before the B3 fix: `d3f977e` then applied both diffs below, and today's `rg_auth.c`
(sha256 `34d66b83eea55405…`) is byte-identical to the "patched copy", so the "On the patched copy" lines
describe the current code.

**How the results were checked.** The harnesses were written and run once (the first run). Each claimed
line was then re-run independently with the same flags (the second run), with added vacuity checks: an
injected `assert(0)` or a `__CPROVER_cover` goal had to be reachable. Only lines that the second run confirmed are listed as proven
here. Lines that only the first run reports are listed under "Not confirmed".

Every line used CBMC 6.11.0 with `--sat-solver cadical` and `--unwinding-assertions`, so a PASS covers every
execution within the stated input bounds. The machine was shared and heavily loaded (load average 6–26, with
swapping), so the times are wall-clock times under that load. Logs of the first run, including the
unconfirmed lines: `results/proofs_auth_2026-11-30.txt` and `results/proofs_nms_2026-11-30.txt`. Runners:
`qnx/proofs/run_proofs_auth.sh` and `qnx/proofs/run_proofs_nms.sh`.

Naming: the results file and `run_proofs_auth.sh` call the auth findings F1–F3. Here they are **AF1**, **AF2**
and **B3**, so that they do not clash with the monitor findings F1–F5 above. The NMS documentation gap that the
results file calls D1 is **ND1** here.

### Models used

* **REAL**: the code as it is, with the real SHA-256 and HMAC.
* **UF** (uninterpreted MAC): a temporary copy in which only the definition line of `rg_hmac_sha256` is
  renamed. The runner checks that exactly one line differs.
  * The harness supplies `rg_hmac_sha256` as a function that returns an **arbitrary** 32-byte value. A claim
    proved in UF therefore holds for every MAC function, HMAC-SHA256 included.
  * In A1 and A1s, the UF stub also **asserts** the call precondition under which the real HMAC is memory
    safe: key_len ≤ 64, `key[0..key_len)` readable, 52 readable message bytes and 32 writable output bytes.
  * A7h proves that the real HMAC is memory safe under exactly that precondition. Together they give memory
    safety of verify and sign for the real code (assume-guarantee). The single-run real-SHA version of A1
    did not finish: it hit the 900 s alarm twice.
* **Keyring conditions:**
  * KR_WF: every in-use slot has len ≤ 64, and all other bytes are arbitrary.
  * KR_API: every slot is one that `rg_keyring_init`, `rg_keyring_wipe` or `rg_keyring_set` can produce.
    That is, a slot not in use, or in use with len 16..64 and source operator or planner.
* **K16** (NMS only): `rg_nms.c` unchanged, compiled against a temporary copy of `rg_nms.h` with
  `RG_NMS_MAX_K = 16` instead of 1024. The copy was checked to differ from the real header only in that
  constant. K and M still range over all of uint32, so K = 0, K = 1, K > n and the clamp are covered.

### rg_auth.c: confirmed results

Each line runs with `qnx/proofs/run_proofs_auth.sh --only '<ID regex>'` from the repository root. In the
Result column, the first time is from the first run and the second from the confirming re-run.

| ID | Model | Statement (bounds as stated) | Result |
|---|---|---|---|
| A1 | UF + A7h | `rg_auth_verify` is memory safe for every 64-byte packet, NULL or non-NULL `pkt`/`keyring`/`source_out`, and every KR_WF keyring. It returns one of the 7 codes, and NULL gives ERR_ARG. `source_out` is UNKNOWN on every error and the slot's source on OK. The packet is never written. HMAC is called only under the precondition above. | **PASS** (6 s / 9 s). Vacuity: the OK path and the end of `main` are reachable |
| A1s | UF + A7h | `rg_auth_sign` is memory safe for any packet, any key_id byte and every KR_WF keyring. The status is OK, ARG, KEY_ID or SOURCE_MISMATCH. On error the packet is untouched. On OK, bytes 0..47 are untouched and bytes 48..51 are (key_id, 1, 0, 0). OK happens only for an in-use slot whose source equals `pkt[28]`. | **PASS** (14 s / 20 s). Vacuity checked |
| A7h | REAL | `rg_hmac_sha256` is memory safe and leak-free for every key length ≤ 64 with message length 52, on heap objects of exactly that size. This is the only call shape `compute_tag` uses. | **PASS** (70 s / 45 s). No vacuity check |
| A2 | UF | For any packet and any KR_API keyring, verify returns OK only if all of these hold: the flag bit is set, key_id < 8, the slot is in use, the reserved bytes are 0, `pkt[28]` equals the key's bound source, and `source_out == pkt[28]` ∈ {operator, planner}. Every error gives UNKNOWN. An empty slot or an out-of-range key_id never authenticates. | **PASS** (67 s). Confirmed indirectly, on the current code only: the vacuity run (same flags, 31 s) failed only on the injected assertion (1 of 858). So the 857 original properties held, and OK is reachable |
| A2w | UF | Starting from arbitrary keyring bytes, after `rg_keyring_wipe` or `rg_keyring_init`, verify never returns OK. Sign returns ERR_KEY_ID for every key_id without touching the packet. | **PASS** (11 s / 15 s). No vacuity check |
| A3 | UF | For any packet and any KR_WF keyring, verify computes the MAC if and only if the cheap checks pass. It does so exactly once, over exactly `(slot[pkt[48]].key, slot.len, pkt, 52)`. It returns OK if and only if the tag equals MAC[0..7] and `pkt[28]` equals the slot's source. A wrong tag gives ERR_BAD_TAG. | **PASS** (2 s / 2 s). Vacuity checked |
| A3r | REAL | With a concrete key 0x40..0x5f in slot 1 (planner) and a concrete packet, over all 2⁶⁴ tag values, verify returns OK if and only if the tag is `e5 82 22 d2 f8 75 b8 79`. That value was computed independently with Python's `hmac` module. Every other tag gives ERR_BAD_TAG. | **PASS** (7 s / 5 s) |
| A4 | REAL | For all n ≤ 8 and all contents of a and b (heap objects of exactly n bytes), `rg_auth_ct_equal(a,b,n) == (memcmp(a,b,n) == 0)`, and it equals an independent byte-loop oracle. The result is 0 or 1, the accesses stay in bounds and the inputs are unchanged. | **PASS** (2 s / 2 s) |
| A4t | REAL | With n = 8, `--unwindset rg_auth_ct_equal.0:8` must violate the unwinding assertion. This shows that the loop really runs 8 times. | **Expected failure seen** (1 s / 1 s) |
| A4s | structure (no solver) | The GOTO program of `rg_auth_ct_equal` has exactly one conditional jump, `IF !(i < n)`, and `i` is assigned only 0 and i+1. So there is no early exit and no data-dependent branch. | **goto=ok** in both runs. The -O2 arm64 assembly (Apple clang 17) branches only on n: `cbz x2` for n = 0, and `subs x2,x2,#1; b.ne` for the loop. Re-checked for this document |
| A6 | REAL | For any prior contents, `rg_keyring_wipe` and `rg_keyring_init` zero all 536 keyring bytes, every key byte included. They write nothing outside the keyring (a guard object stays unchanged). Called with NULL, both do nothing. | **PASS** (9 s / 6 s). No vacuity check |

**On the patched copy.** This is `rg_auth.c` with `a1_slot_usable.diff` and `a5_parse_wipe.diff` applied to
a temporary copy. In the confirming run these all **PASS**:

* A1 and A1s.
* A3 with `-DA3_PATCHED`, the patched "usable slot" definition.
* A1r, A1rs and A2r, the raw-keyring versions (see AF1 and AF2).

**Unit tests.** These were re-run for this document with Apple clang 17 `-O2`:

* `qnx/tests/auth_test.c`: **565/565** on the current code, and **565/565** with both patches applied.
* `qnx/tests/nms_test.c`: **1862 checks, 0 failed**.

**Not confirmed.** The first run reports these as PASS, but the confirming run did not reach them, so they
are not counted as proven here:

* A7H (519 s): the real HMAC is memory safe for every key length ≤ 72, which includes the key-hashing path,
  and every message length ≤ 64.
* A9 (165 s, UF): if sign returns OK, verify on the signed packet returns OK with the slot's source.
* A9t (169 s): uses an idealised injective MAC and a Dolev-Yao attacker. A packet that reuses the observed tag
  but changes bytes 0..51 is rejected.
* On the patched copy: A2, A2w, A6, A3r and A9.

**Not finished** (no result either way):

* A5, `rg_keyring_parse_line` (memory safety, frame, KR_API kept, return-code spec). Line length ≤ 96 (600 s),
  ≤ 40 (840 s) and ≤ 12 (360 s) all stayed in propositional reduction. It also did not finish on the patched
  copy at ≤ 12 (360 s). The cost comes from `rg_keyring_set`'s `memcpy` of a symbolic length into
  `&kr->slot[id]` with a symbolic id.
* A7, `rg_sha256_update` streaming with 3 arbitrary splits: L ≤ 130 (600 s), ≤ 72 (840 s) and ≤ 24
  (420 s, 2.1 GB RSS).
* A8, the exact contract of `rg_keyring_set`.
  * With a symbolic key_id and len ≤ 255 it timed out at 600 s.
  * The per-key_id runs for 0, 1 and 2 with len ≤ 72 ran short of memory and were stopped by hand after about
    8 min.
  * key_id 3..7 and ≥ 8 were not run.
* The single-run real-SHA A1 (verify on the real HMAC, with both KR_WF and raw keyrings): the 900 s alarm,
  twice.

**What this leaves open:**

* **The keyring invariant is not machine-checked.** A1, A2 and A3 assume a KR_WF or KR_API keyring. A5 and A8,
  which would show that the API keeps that invariant, did not finish. The invariant rests on three things:
  * reading `rg_keyring_set` (`rg_auth.c:128–139`: len 16..64, source operator or planner, slot zeroed
    before the copy);
  * A6 (init and wipe give all-zero slots);
  * the unit tests.
* **Different-key forgery is not provable.** "A packet tagged under a different key never verifies" is false
  in absolute terms, because 64-bit truncated tags must collide for some messages. It rests on HMAC-SHA256
  being a PRF. A2 and A3 are what was proved instead.

### rg_auth.c: findings

**AF1 (A1r/A1rs): over-read with a hand-filled slot of len > 64. Not reachable through the API.** Without the
KR_WF condition, verify and sign are not memory safe.

* **Verify counterexample:** key_id `pkt[48] = 6`, slot 6 = {in_use 255, len 246}, flags 255, reserved 0.
  `rg_hmac_sha256` then takes the key-hashing path and hashes 246 bytes from keyring offset 405 of a 536-byte
  object, which runs past its end.
* **Sign counterexample:** key_id 6, slot 6 = {in_use 128, len 255, source 0}, `pkt[28] = 0`.
* **Native reproduction:** `qnx/proofs/auth_repro_1.c`, built with `cc -g -fsanitize=address,undefined`, with
  the keyring malloc'd at exactly 536 bytes. ASan reports a heap-buffer-overflow: a READ of size 1 just past
  the 536-byte region, with the stack `sha256_block ← rg_sha256_update ← rg_sha256 ← rg_hmac_sha256`.
* For slots 0..6 the over-read runs into the next slot. That is still undefined behaviour in C, but CBMC's
  object-level bounds check does not flag it.

Why this is not a bug in ReflexGuard:

* `rg_guardd.c` builds the keyring only with `rg_keyring_init` and `rg_keyring_parse_line` (line 589).
* `rg_keyring_parse_line` calls `rg_keyring_set`, which rejects len > 64: `rg_keyring_set(len = 246)` returns −1.
* Outside `rg_auth.c`, no ReflexGuard source writes keyring slot fields. `auth_test.c` only reads them.
* The packet only picks a key_id, and that is checked to be < 8.

Only code that fills or corrupts the public `rg_keyring_t` by hand reaches AF1.

**AF2 (A2r): an empty-key or foreign-source slot authenticates. Not reachable through the API.** Without the
KR_API condition, slot 0 = {in_use 128, len 0, source 128} with `pkt[28] = 128` gives **RG_AUTH_OK with
source_out = 128**. With len 0 the HMAC key is empty, so anyone can mint valid tags for that key_id.
`qnx/proofs/auth_repro_2.c` reproduces this: the tag is HMAC(empty key, bytes 0..51) and needs no secret.
The API rejects every such slot:

| Call | Result |
|---|---|
| `rg_keyring_set`, source 128, len 0 | −1 |
| `rg_keyring_set`, source 128, len 16 | −2 |
| `rg_keyring_set`, operator, len 0 | −1 |
| `rg_keyring_set`, source 2, len 16 | −2 |
| parse `0 operator` (empty key) | −1 |
| parse with source `9` | −2 |
| parse with source `2` | −2 |
| parse with a 2-byte key | −1 |

After those calls, no slot is in use.

**Hardening for AF1 and AF2.** `qnx/proofs/a1_slot_usable.diff` (applied in `d3f977e` as `slot_usable()` in `rg_auth.c`) makes verify and sign
accept only slots that `rg_keyring_set` could have written: in use, len 16..64, and source operator or
planner. With it, A1r, A1rs and A2r pass (confirmed) and `auth_test` passes 565/565.

<a id="b3"></a>
### Bug B3: `rg_keyring_parse_line` leaves decoded key bytes on the stack on a malformed line

**Status: fixed in `d3f977e`** (`qnx/proofs/a5_parse_wipe.diff` applied). The bug was found by code
review and `-O2` assembly inspection during the CBMC work, **not by CBMC**. At C level the `memset` is an
observable store, so CBMC, which checks C semantics, cannot see that the compiler removes it.

**Where.** `rg_auth.c:171`, the error branch of the hex-key loop:

```c
if (hi < 0 || lo < 0 || n >= sizeof key) { memset(key, 0, sizeof key); return -1; }
```

**What goes wrong.** `key` is a local array and is dead after the `return`, so Apple clang 17 at `-O2` (arm64)
removes this `memset` as a dead store. The three error branches (non-hex digit, odd digit count, more than 64
key bytes) jump straight to the function epilogue, which does the stack-guard check and `ret` and writes nothing
to `key[]`. The volatile wipe loop further down is not on these branches. A key-file line with a malformed key
therefore leaves the bytes decoded so far on the stack. The success path and the "trailing junk" path (`*p != 0`
after the key) do go through the volatile wipe.

**Evidence:**

* **Assembly.** The first run reported this, and it was re-checked for this document on `rg_auth.c`
  `78f9d222…` (`cc -std=c99 -O2 -S`, Apple clang 17.0.0). In `_rg_keyring_parse_line`, the `hi < 0`,
  `lo < 0` and `n >= 64` tests (`tbnz w13,#31`, `tbnz w14,#31`, `b.hi`) branch to the epilogue block. The
  64 `strb wzr` stores of the volatile wipe come after the `rg_keyring_set` call and are not on those branches.
* **Runtime (confirming run).** `qnx/proofs/auth_repro_3.c`, built with `cc -O2` and no sanitizer, scans the
  stack from a sibling frame after each call.
  * After the lines "bad hex digit" and "odd digit count", the decoded 16-byte key is **found**.
  * After "trailing junk" (−1) and a valid line (0), it is not found.
  * On the patched copy at `-O2`, it is found in 0 of 2 cases.
  * With `-fsanitize=address,undefined` the `memset` is kept, so a sanitizer build cannot show this.

**Impact: low, and very low for `rg_guardd`.** Secret bytes stay on the stack. That matters only together with
a separate memory-disclosure bug, or for a long-running caller of the library function that carries on after
a bad line. In `rg_guardd.c` (`main`, lines 589–590), a negative return makes the daemon print an error,
`fclose` the file and `return 1`, so the process exits at once. On that same path the daemon also leaves
`line[256]` (the same key in hex) and the keys already loaded unwiped, because `memset(line, …)` runs only on
the success path. So inside `rg_guardd` the extra exposure from B3 is negligible.

**Patch (applied in `d3f977e`).** In `qnx/proofs/a5_parse_wipe.diff`, the error branch sets `bad = 1; break;`
instead of returning, and the result becomes `r = (bad || *p) ? -1 : rg_keyring_set(…)`. Every path after the
key buffer is declared then reaches the existing volatile wipe. What has been checked:

* The patched copy leaves no key residue at `-O2` (confirming run).
* Its `-O2` code reaches the 64 volatile stores (first run).
* `auth_test` passes 565/565 with the patch (this document).

A5 did not finish on the patched copy, so CBMC has not checked the refactor.

### rg_nms.c: confirmed results

| ID | Model | Statement | Result |
|---|---|---|---|
| N5 | REAL | `rg_nms_iou_bound` and `rg_nms_heap_bound` have no unsigned wrap-around, no signed overflow, no bad shift and no lossy conversion, for **all** uint32 K, M and n. The harness has no assumptions. `iou_bound == 0` iff `min(M, min(K,1024)) < 2`. | **PASS** (6 s / 2 s; 0 of 725 failed, and the overflow checks are instrumented). The confirming run shows that the `rg_floor_log2` loop runs at most 10 times: `rg_floor_log2.0:11` passes and `:10` fails. The listed command (`--unwind 12`) on its own shows only "at most 11" |
| N5x | native, exhaustive (not CBMC) | For every K, M in [0, 1100] ∪ {2³¹, 2³²−2, 2³²−1}, with Kc = min(K,1024) and Mc = min(M,Kc): `iou_bound == (Mc−1)(2Kc−Mc)/2 == Σ_{t=0}^{Mc−2}(Kc−1−t)`, ≤ 523 776, and monotone in K and in M. Also, with L = ⌊log₂ Kc⌋, `heap_bound == n(1+2L) + 2·Kc·L` in 128-bit arithmetic for every K in [0, 1100] and n in [0, 4096] ∪ [2³²−4097, 2³²−1]. | **24 182 016 checks, 0 failed** (0.9 s / 0.8 s). K or M above 1100 rest on the clamp, which only the 3 large samples check |
| N9r | REAL | `rg_nms_reference` with n ≤ 2, all float bit patterns and any cfg: `n_in == n`, `n_after_threshold == #(score ≥ thr ∧ valid)`, `n_invalid == #(score ≥ thr ∧ ¬valid)` and rc ≥ 0. It is memory safe and leaks nothing (`--memory-leak-check`). `qsort` is replaced by an insertion-sort model, because CBMC 6.11 has no body for it. | **PASS** (71 s / 15 s; 0 of 999). All 4 cover goals are reached. The out-of-memory path is not covered (no `--malloc-may-fail`) |
| N2-K16 | K16 | n ≤ 2, any cfg: `iou_ops ≤ rg_nms_iou_bound(K,M)`; budget > 0 ⇒ `iou_ops ≤ budget`; truncated ⇒ `iou_ops == budget`; `rc == n_out ≤ M`; `n_kept_topk == min(n_after_threshold, K)`; `capped == (n_after_threshold > K)`; `heap_ops ≤` the heap bound. | **PASS** (95 s / 22 s; 0 of 767), **but the budget part is vacuous at n ≤ 2.** The cover goal `truncated != 0` is unreachable: with n ≤ 2 there is at most one IoU operation, and it always sees `iou_ops = 0 < budget`. The heap-bound part is weak: heap_ops ≤ 1 at n ≤ 2, while the bound is ≥ 2. The IoU-bound part reduces to "no IoU when M < 2 or K < 2, at most 1 otherwise". The count and cap parts are meaningful |
| N3-K16 | K16 | n ≤ 2, any cfg: every `out[t]` is the index (< n) of a candidate. The outputs are in strictly decreasing rank (no duplicates, scores non-increasing), and every output is among the K best candidates. If any candidate exists and M ≥ 1, then rc ≥ 1 and `out[0]` is the best candidate. | **PASS** (128 s / 40 s; 0 of 883). The covers are reached (rc = 2, capped, reordered). As in N2, "for any budget" is not exercised |
| N7-K16 | K16 | n ≤ 2, `class_i = i`, any cfg: `rc == min(M, #candidates)`, and `out[t]` is the candidate of rank exactly t. So heap insert, replace-root and sort are exact. | **PASS** (49 s / 22 s; 0 of 878). The covers are reached, including the reordering sort and the heap replace-root path |
| N9-K16 | K16 | n ≤ 2, any cfg: the `rg_nms_bounded` stats `n_in`, `n_after_threshold` and `n_invalid` equal the restated spec, and rc ≥ 0. | **PASS** (88 s / 20 s; 0 of 842). All 4 covers are reached, including the K = 0 branch |

`qnx/proofs/run_proofs_nms.sh --small-k` runs the K16 lines. The exact `cbmc` command lines are in
`results/proofs_nms_2026-11-30.txt`. With n ≤ 2, every K ≥ 2 should behave the same, so the K16 results for
N3, N7 and N9 should carry over to K = 1024 at n ≤ 2. That is an argument by inspection, not a machine check:
none of them was run with the real constant.

**Not finished or not run** (no result either way):

* **N1, memory safety and the argument contract of `rg_nms_bounded`.** With the real `RG_NMS_MAX_K = 1024` it
  timed out at 900 s, even for n ≤ 1. On the K16 model, n ≤ 2 timed out at 290 s. **So memory safety of
  `rg_nms_bounded` is not machine-checked on either model.** It rests on the unit tests (`nms_test`,
  1862/1862) and on reading the code.
* N2 with the real constant, n ≤ 2: timed out at 900 s.
* N2t, the tightness witness (K = 3 < n = 4, M = 3, expected to fail): timed out at 600 s, so tightness is not
  machine-shown. The unit test at `qnx/tests/nms_test.c:204` checks that disjoint boxes reach the bound
  exactly for K = M = 300.
* N1r (`rg_nms_reference` with `--malloc-may-fail --malloc-fail-null --memory-leak-check`, n ≤ 3): timed out
  at 660 s.
* N4 (bounded == reference when neither capped nor truncated): timed out at 290 s on K16 with n ≤ 2. Not run
  with the real constant.
* N6 and N8 were written and syntax-checked, but never run:
  * N6: the anytime prefix, and truncated iff the unbudgeted IoU count exceeds the budget.
  * N8: no same-class overlap above `iou_thresh`, plus maximality.
* N5's polynomial identities inside CBMC: timed out at 600 s (multiplier equivalence). N5x replaces them.
* Mutation testing (`run_proofs_nms.sh --mutants`, 5 seeded bugs): written, not run.

The cause is that `rg_nms_ws` holds 1024-entry arrays indexed by data-dependent heap positions. Even K16 with
constant geometry at n ≤ 1 gave 887 249 variables and 3 981 351 clauses.

So the work-budget guarantee of `rg_nms_bounded` (IoU operations ≤ the budget, and ≤ the closed-form bound) is
machine-checked only where it is trivial (n ≤ 2). The bound formulas themselves are fully checked (N5, N5x).

### rg_nms.c: findings

**ND1 (N9h): a documentation gap, not a bug.** `rg_nms.h` calls a box valid when "all coordinates finite, w >
0, h > 0, finite corners". `rg_box_valid` also requires a finite area `w*h`.

* **Counterexample** (CBMC, n = 1, confirmed): `cx = cy = −1.9999999` (`0xBFFFFFFF`), `w = 1.9999999`
  (`0x3FFFFFFF`), `h = FLT_MAX` (`0x7F7FFFFF`), `score = score_thresh = −1.9999999`.
* **Effect:** the corners are finite (x1 = −3, x2 = −1, y1 = −1.70141173e38, y2 = 1.70141173e38), but
  `w*h = +inf`. Both `rg_nms_reference` and `rg_nms_bounded` return rc = 0, `n_after_threshold = 0` and
  `n_invalid = 1`.
* **Native replay:** `qnx/proofs/nms_repro_1.c` reproduces it under ASan+UBSan. The sanitizers are clean and it
  prints `REPRODUCED`.
* **Reachability:** the input can reach the daemon, because `rg_perceptd`'s `load_frames` reads box fields from
  the start-up frames CSV. The effect is fail-safe: the box is dropped and counted as invalid.
* **Fix:** add "finite area" to the validity rule in `rg_nms.h`.

No counterexample to any stated property of `rg_nms.c` was found. The only other failure came from a harness
setting: the first N2-K16 run used `--unwind 3`, which is too small for the `rg_floor_log2` loop. This is fixed
in the runner.

### Reproduce (rg_auth, rg_nms)

```
qnx/proofs/run_proofs_auth.sh                  # written for rg_auth.c before d3f977e (JOBS=3, PROOF_TIMEOUT=900); --full adds A5L/A7L and the real-SHA A1
qnx/proofs/run_proofs_auth.sh --patched        # temporary copy + a1_slot_usable.diff + a5_parse_wipe.diff (both already in rg_auth.c since d3f977e)
qnx/proofs/run_proofs_auth.sh --only '^A1 '    # a single line
qnx/proofs/run_proofs_nms.sh --small-k         # the K16 reduced model (the bounded-path lines above)
cd qnx/proofs && cc -O2 -I../src auth_repro_3.c ../src/rg_auth.c -o /tmp/r3 && /tmp/r3   # today's code: 0 of 2 malformed lines leave the key (B3 fixed)
```

`run_proofs_auth.sh` has not been updated for `d3f977e`: without a flag it still expects the raw-keyring
violations that the slot hardening removed, and `--patched` re-applies diffs that are already in `rg_auth.c`.
To see B3, build the reproducer against the code before the fix (`git show d3f977e^:qnx/src/rg_auth.c`).

## Limits of these claims

* **C source, not the binary.** The proofs are about the C source as CBMC interprets it. They are not about the compiler
  (qcc/GCC/clang), the QNX libm `sqrtf`, the QNX kernel, the CPU's FPU modes (for example flush-to-zero or
  denormals-are-zero, which would *change* B1's threshold), or the hardware. Compiler and FPU deviations are covered only by the compiled-code tests:
  the fuzzer, the sweeps and the unit tests. Those ran on the macOS/arm64 host; on the QNX x86_64 target
  only the spec vectors and the differential test (200,000 inputs) ran.
* **Floats.** P1 uses a relative tolerance of 10⁻⁵ to absorb rounding in `sqrtf`, the division and the multiplication.
  A rough error analysis gives about 10 units of 2⁻²⁴ ≈ 6·10⁻⁷. This tolerance is a margin on the speed, not a physical safety margin.
  Applied speeds can exceed the limit by ~10⁻⁷ relative. Exact properties (P2–P5, the zero checks in
  P1.C5) use no tolerance.
* **Config fixed to demo values** for P1, P1b and P8. P2–P5 also hold for every config that passes
  `rg_config_validate()` (`qnx/proofs/pv_any_valid_config.c`, see F2). If the spec changes, the `spec_*` oracles in
  `qnx/proofs/rg_proof_common.h` must change too, and `monitor_test` flags a spec/demo mismatch.
* **Inputs are trusted to be what they claim.** The observation (`range_m`, `age_us`) is assumed to
  come from the QNX side. The proofs say nothing about whether the range sensor or the intake's age
  estimate is correct, or about timing (the deadline is enforced by the runtime, not here).
* **Bounded P6.** P6 covers `len ≤ 4096` and P6c covers `n ≤ 128`. The arguments for larger values are by inspection:
  the decoder never indexes by `len`, and the CRC loop reads `buf[i]` for `i < len`, which is the caller's contract.
* **Not covered:** `rg_nms.c` beyond the [NMS proofs above](#auth-nms-proofs), and the daemons (`rg_guardd.c`,
  `rg_perceptd.c`).

## Reproduce everything

```
brew install cbmc                       # 6.11.0
qnx/proofs/run_proofs.sh --quick --mutants   # quick proofs + mutation sanity; P8 timed out at the default PROOF_TIMEOUT of 7200 s on 2026-12-07 and took 13 786 s on 2026-12-14, so set PROOF_TIMEOUT=18000 and allow about 4 h
qnx/proofs/run_proofs.sh                     # + P1/P1b per case and P5b (slow, hours on a loaded laptop)
qnx/proofs/run_proofs.sh --patched           # same, against rg_monitor.c + B1 fix
```
