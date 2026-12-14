# Plan as written on 2026-11-30 (not updated)

Kept as a record of the plan for 2026-11-30 to 2026-12-15; for what is done, see [README.md "Status"](../README.md#status) and [results/README.md](../results/README.md).

Deadline: 2026-12-15 (submit on 12-14 evening to keep a buffer). Environment: QNX 8.0 Quick Start Target Image in QEMU on the x86 Ubuntu host with KVM.

**Never cut:** one rule (speed & separation with independent sensor), one attack (scene-text injection, ideally plus slowdown), the QNX domain (intake + monitor + pinned loop), the bridge, evidence counts (our own deadline hits / test pass counts / sim counters). All of these exist now.

**Cut order (first to go):** 1) formal proof, 2) Raspberry Pi 5 hardware, 3) certificates (signed/lying-certificate polish), 4) evidence/cost simplified (short draft instead of full mapping).

Status on 11-30: much of the original plan is already done (see `README.md` "Status"). Paths below are the real ones.

| Date | Work | Done when | Status |
|---|---|---|---|
| 11-30 (Mon) | Spike results (core pinning, hrtimer, CPU-time timer, SCHED_SPORADIC); repo layout | spike log in repo | done (`qnx/tests/budget_spike.c`) |
| 11-30 | Monitor `qnx/src/rg_monitor.c`, daemon `qnx/src/rg_guardd.c` (UDP intake, sensor, pinned 10 ms loop) | smoke test on target | done (18/18) |
| 11-30 | `tools/rgen.py` → `gen/`; vectors vs C monitor | vectors match on host and target | done (101/101) |
| 11-30 | Bounded NMS `qnx/src/rg_nms.c` + `qnx/tests/nms_test.c` | host tests pass | done (1862 checks) |
| 11-30 | `bridge/`, `sim/` with 4 attacks; sim vs real target | guard on/off counts logged | done (target: 0 collisions in 5 scenarios) |
| 12-01 | Privilege drop (`--run-as`), SLM config, secpol: on-target test | daemon runs non-root under SLM; kill → restart | written, test pending |
| 12-02 | `tools/redteam.py` results; replay protection on target | red-team counts logged | written, results pending |
| 12-03 | CPU-time budget inside the runtime (from the spike); per-decision deadline timer path | budget/deadline counters in `STATS` | planned |
| 12-04 | Bounded NMS in a perception path (detector output → `rg_nms_bounded()`) | op counters in a run | planned |
| 12-05 | C build uses `gen/rg_config.h` instead of `rg_config_demo()`; Makefile | clean build from README | planned |
| 12-06 | CBMC results for `qnx/proofs/` | results written down | planned (first cut candidate) |
| 12-07 | Resource-manager intake (optional) | local client gets decisions | planned (cut candidate) |
| 12-08 – 12-11 | Full run on target; fill remaining `[TODO]`s in docs | results table final | — |
| 12-12 | Record demo video (`docs/video-script.md`); codelab PR | raw footage done | — |
| 12-13 | Edit video (< 3 min), Devpost text, `docs/judges.md` paths verified | video link works | — |
| 12-14 | Clean-clone build test from README; licence check; submit | submitted with buffer | — |
| 12-15 | Buffer only | nothing risky started | — |

## Daily rule

End each day with a working demo path, even if reduced. If a day slips by more than half a day, apply the next item on the cut list immediately.

## Checks before submitting

* Public repo with OSS licence (Apache-2.0 present).
* One category selected: Robotics & Medical.
* Build/run instructions state QNX SDP 8.0, Quick Start Target Image, QEMU x86_64, toolchain.
* Evidence of QNX use with file/function pointers (`docs/judges.md`).
* No QNX-vs-other-OS comparison and no benchmark of QNX-provided software anywhere; no "WCET-guaranteed" wording.
* All `[TODO` markers gone (`grep -rn "TODO" docs README.md`).
