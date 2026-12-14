# Work-budgeted NMS (anti-sponge defence)

## Problem

Many detectors, including the YOLOv3-v5 models attacked in the paper below, emit
many candidate boxes and then run Non-Maximum Suppression (NMS). NMS-free
detectors (YOLOv10, YOLO26, RT-DETR) skip it; TrackFlood (arXiv 2609.33948)
reports that the latency attack then moves to tracker data association. Classic
greedy NMS costs O(n^2) IoU computations in the number of candidates n. *Sponge*
attacks such as Phantom Sponges (WACV 2023, arXiv 2205.13618) add a universal
adversarial perturbation (digital; evaluated on dataset images and a video) that
makes the detector emit thousands of candidates (up to about 19,000). In the
paper (arXiv v3, Table 1; YOLOv5s on BDD) NMS time rises from 2.2 ms to 37.1 ms
at the strongest setting, where only 18% of the original objects are still
detected; the setting highlighted in its introduction keeps 77% of the objects
at about 13 ms NMS. At the strongest setting the total time per image is 58.9 ms
against 24 ms clean, on the authors' hardware. Against a per-frame budget like
the 40 ms CPU-time budget `perception_budget_us` in `spec/amr-warehouse.yaml`,
such a frame would overrun: the robot loses its eyes through lateness, and at
that setting the detector also loses most real detections.

## Design (`qnx/src/rg_nms.{h,c}`)

`rg_nms_reference()` is the vulnerable baseline (sort everything, O(n^2)
suppression, malloc). `rg_nms_bounded()` is the defence:

1. **Filter** by `score_thresh`; drop non-finite or zero/negative-area boxes.
2. **Top-K** (`max_candidates`, 300 in `nms_test` and `rg_perceptd`) with a
   fixed-size min-heap: O(n log K).
3. **Greedy suppression** over at most K boxes (class-aware), stopping after
   `max_output` boxes (100 in both).
4. **Work budget** (`work_budget`, max IoU computations): if it runs out the
   loop stops and the result is returned with `truncated = 1`. Boxes are
   emitted best-score-first, so the partial result is an exact prefix of the
   full result (anytime behaviour).

The C API has no defaults. These values match `perception.nms` in
`spec/amr-warehouse.yaml`, but neither program reads the generated `RG_NMS_*`
constants in `gen/rg_config.h` yet; both also hard-code the 0.25 score and 0.45
IoU thresholds.

No malloc: the caller supplies an `rg_nms_ws` workspace (29,696 bytes, i.e. 29 KiB,
at `RG_NMS_MAX_K` = 1024, static or stack) and the output index array. `stats`
reports `n_in`, `n_after_threshold`, `n_kept_topk`, `n_out`, `n_invalid`,
`iou_ops`, `heap_ops`, `truncated` and `capped` (more valid candidates at or
above the score threshold than K: a cheap sponge hint, not proof of an attack;
the busy clean frame 0 of `sample_frames.csv`, 330 candidates, sets it too).

Tie-break (higher score, then lower index) is the same in both functions, so
whenever `n_after_threshold <= K` and the budget is not hit the two outputs are
identical (tested on 60 clean frames and 300 random overlapping frames).

## Worst-case operation-count bound (not a WCET)

With `K = min(max_candidates, 1024)`, `M = min(max_output, K)`, `L = floor(log2 K)`:

```
iou_ops  <= (M-1)(K-1) - (M-1)(M-2)/2        (M >= 2, else 0)    independent of n
heap_ops <= n_after_threshold * (1 + 2L) + 2*K*L                 linear in n
```

For K = 300, M = 100 this is 24,750 IoU computations, whether the frame has 300
or 100,000 candidates. The t-th emitted box is compared with at most K-1-t
lower-ranked boxes and we stop once M boxes are out. The tests assert both
bounds on every clean, fuzz and file frame, on each sponge-table size and on each
of the 10 budgets in the budget sweep, and check that non-overlapping adversarial
input reaches the IoU bound exactly (so it is tight, not just an upper limit).

Limits of the claim: the bound is on *operation counts* of this function. It
does not bound the detector's own forward pass, and an attacker who can inject
many boxes with scores *higher* than real objects can push real low-score
detections out of the top K (the cap prevents delay, not displacement).
At system level it is now paired with a CPU-time budget around our NMS stage
only (in `rg_perceptd`; no detector forward pass runs there), and `rg_guardd`
counts a frame as bad when it is truncated, degraded, cut off by the CPU budget,
late, at or over the CPU threshold, or missing (frame-id gap)
([perception-link.md](perception-link.md)). The `capped` flag is sent in the
status datagram (flags bit 3), but the guard's policy does not use it.

Status and prior art: `rg_nms_bounded()` is a tested library (1862 host checks pass);
it now runs inside the QNX perception daemon `qnx/src/rg_perceptd.c` (built by
`make qnx`) on synthetic CSV frames; no detector forward pass runs there yet. By
default `rg_perceptd` runs it as an anytime loop (IoU budget 2000, then 8000)
under a 40 ms per-frame CPU-time budget (`--cpu-budget-us`, the value of the
spec's `perception_budget_us`) and sends one 48-byte status datagram per frame
to `rg_guardd` on UDP 47803; the guard caps speed one zone level stricter while
a bad frame is among its last 10 statuses ([perception-link.md](perception-link.md)).
In our own program's counts on the QNX 8.0 target in QEMU, bounded mode finished
599 of 599 frames within the 40 ms deadline with at most 10,000 IoUs per frame
(299 NMS-budget truncations), while the reference baseline in the same program
was late on 168 of 168 sponge frames ([perception-budget.md](perception-budget.md),
runs A and B; the bounded-mode SUMMARY of a combined run with the guard is in
[results/perception_link_qnx_target_2026-11-30.txt](../results/perception_link_qnx_target_2026-11-30.txt)).
Capping admitted work before doing it is not new, and not new for NMS either: the
Phantom Sponges paper itself names limiting the number of candidates passed to
NMS as a possible mitigation (and warns that this can cost real detections), the
latency-attack survey arXiv 2609.36732 discusses pre-NMS top-k caps as admission
caps (its Section 8.4), TrackShield (arXiv 2610.19278) uses a hard admission
guard on tracker association and TrackFlood (arXiv 2609.33948) a bounded-admission
layer. We use the same idea for NMS and report it as "bounded by construction",
with operation counts of our own code, not as an analysed WCET.

## Run

```
cc -std=c99 -O2 -Wall -Wextra qnx/src/rg_nms.c qnx/tests/nms_test.c -o /tmp/nms_test -lm
/tmp/nms_test                                  # tests + op-count table (about 5 s: reference at n <= 50k)
/tmp/nms_test --full                           # also runs the reference at n = 100k (about 30 s)
python3 tools/sponge_gen.py --out qnx/tests/data/sample_frames.csv
/tmp/nms_test --from-file qnx/tests/data/sample_frames.csv
```

On QNX, build the same two files with `qcc` (standard C + `<math.h>` only).

## Synthetic data disclaimer

`tools/sponge_gen.py` produces **synthetic stand-ins**, not detector output and
not the real Phantom Sponges perturbation. "Sponge" frames add thousands of
small, mutually non-overlapping boxes with scores just above the threshold to a
clean scene; that mimics the *effect on NMS input size* only. The test
generator in `nms_test.c` builds the same kind of input (non-overlapping boxes,
one class: the worst case for the O(n^2) loop).

## Results (operation counts of our own code; no timing, no OS comparison)

K = 300, M = 100, score >= 0.25, IoU > 0.45. Sponge-style input: 30 real objects
plus phantoms.

| input size n | candidates above threshold | reference iou_ops | bounded iou_ops | bound |
|---:|---:|---:|---:|---:|
| 300 | 300 | 44,850 | 24,750 | 24,750 |
| 1,000 | 1,000 | 499,500 | 24,750 | 24,750 |
| 10,000 | 10,000 | 49,995,000 | 24,750 | 24,750 |
| 50,000 | 50,000 | 1,249,975,000 | 24,750 | 24,750 |
| 100,000 | 100,000 | 4,999,950,000 | 24,750 | 24,750 |

The n = 100,000 reference count is measured only with `--full` (4,999,950,000;
1866 checks pass); the default run prints the analytic n(n-1)/2 for that row.

Generated sample frames (`qnx/tests/data/sample_frames.csv`):

| frame | n_in | above threshold | reference iou_ops | bounded iou_ops |
|---|---:|---:|---:|---:|
| clean 0 | 438 | 330 | 378 | 338 (capped: 330 > K) |
| clean 1 | 194 | 136 | 125 | 125 (same output) |
| clean 2 | 344 | 213 | 201 | 201 (same output) |
| sponge 2k | 2,303 | 2,224 | 1,999,234 | 4,591 |
| sponge 5k | 5,312 | 5,154 | 12,497,655 | 9,691 |
| sponge 20k | 20,443 | 20,298 | 200,010,331 | 1,105 |

`nms_test` compares the two outputs only on frames that are not capped. Compared
directly (outside `nms_test`), clean 0 and sponge 2k/5k give the same boxes as
the reference (50, 100 and 100); sponge 20k gives 89 boxes, the first 89 of the
reference's 100, because only 89 of its top 300 candidates survive suppression.
`capped` is set on the busy clean frame 0 as well.

Work budget (n = 15,030, unbudgeted run needs 24,750 IoUs): budget 500 gives 2
boxes (the two best), budget 5,000 gives 18 boxes, budget >= 24,750 gives the
full 100; every partial result is a prefix of the full one.
