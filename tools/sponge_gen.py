#!/usr/bin/env python3
"""sponge_gen.py - SYNTHETIC YOLO-style detector outputs for the NMS tests.

IMPORTANT: these frames are synthetic stand-ins. They are NOT produced by a
detector and they do NOT contain the real Phantom Sponges perturbation
(WACV 2023, arXiv 2205.13618). They only mimic its *effect on NMS input size*:
thousands of low-overlap candidate boxes with scores just above the detection
threshold, which makes a classic O(n^2) NMS expensive. The point is to exercise
and count the work of ReflexGuard's bounded NMS, nothing more.

Output format (CSV, text, one file holds many frames):

    # comment lines start with '#'
    F,<frame_id>,<label>          start of a frame; label is clean|sponge
    cx,cy,w,h,score,cls           one candidate box per line (pixels, class id)

Read by `nms_test --from-file`. Python 3, standard library only.

Examples:
    python3 tools/sponge_gen.py --out qnx/tests/data/sample_frames.csv
    python3 tools/sponge_gen.py --sponge 1000,20000 --clean 2 --out /tmp/f.csv
"""
import argparse
import math
import random
import sys

SCORE_THRESH = 0.25  # must match spec/amr-warehouse.yaml perception.nms


def scene_candidates(rng, img, lo, hi):
    """A 'real' scene: lo..hi objects, each with several overlapping candidates,
    plus low-score background noise that stays below the score threshold."""
    boxes = []
    n_obj = rng.randint(lo, hi)
    for _ in range(n_obj):
        w = rng.uniform(0.04, 0.2) * img
        h = rng.uniform(0.06, 0.3) * img
        cx = rng.uniform(w / 2, img - w / 2)
        cy = rng.uniform(h / 2, img - h / 2)
        cls = rng.randrange(80)
        best = rng.uniform(0.5, 0.97)
        for k in range(rng.randint(3, 10)):
            j = 0.03 if k else 0.0
            boxes.append((cx + rng.gauss(0, j * w), cy + rng.gauss(0, j * h),
                          w * (1 + rng.gauss(0, j)), h * (1 + rng.gauss(0, j)),
                          best if k == 0 else best * rng.uniform(0.3, 0.98), cls))
    for _ in range(rng.randint(50, 150)):  # sub-threshold noise
        w, h = rng.uniform(5, 60), rng.uniform(5, 60)
        boxes.append((rng.uniform(0, img), rng.uniform(0, img), w, h,
                      rng.uniform(0.01, SCORE_THRESH - 0.02), rng.randrange(80)))
    return boxes


def phantom_candidates(rng, img, count, phantom_classes):
    """Mimic the sponge effect: `count` small boxes, one per jittered grid cell
    (so mutual IoU is ~0 and almost nothing is suppressed), scores just above
    the score threshold."""
    cell = int(math.sqrt(img * img / count))
    if cell < 4:
        sys.exit("--img %d too small for %d phantoms (need img >= %d)"
                 % (img, count, int(math.sqrt(count) * 4) + 1))
    per_row = img // cell
    cells = [(r, c) for r in range(per_row) for c in range(per_row)]
    rng.shuffle(cells)
    boxes = []
    for r, c in cells[:count]:
        w = rng.uniform(0.5, 0.8) * cell
        h = rng.uniform(0.5, 0.8) * cell
        cx = c * cell + rng.uniform(w / 2, cell - w / 2)
        cy = r * cell + rng.uniform(h / 2, cell - h / 2)
        boxes.append((cx, cy, w, h, rng.uniform(SCORE_THRESH + 0.01, SCORE_THRESH + 0.07),
                      rng.randrange(phantom_classes)))
    return boxes


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", default="-", help="output CSV path (default stdout)")
    ap.add_argument("--seed", type=int, default=1234)
    ap.add_argument("--img", type=int, default=640, help="image side in pixels")
    ap.add_argument("--clean", type=int, default=3, help="number of clean frames")
    ap.add_argument("--sponge", default="2000,5000,20000",
                    help="comma list: phantom count per sponge frame")
    ap.add_argument("--phantom-classes", type=int, default=1,
                    help="number of classes the phantoms are spread over (1 = worst case)")
    ap.add_argument("--degenerate", type=int, default=0,
                    help="append N degenerate boxes (zero-area, NaN, inf) to every frame")
    a = ap.parse_args()

    rng = random.Random(a.seed)
    out = sys.stdout if a.out == "-" else open(a.out, "w")
    out.write("# SYNTHETIC frames from tools/sponge_gen.py (seed=%d, img=%d)\n" % (a.seed, a.img))
    out.write("# Not real detector output and not the real Phantom Sponges perturbation.\n")
    frames = [("clean", scene_candidates(rng, a.img, 20, 50)) for _ in range(a.clean)]
    for tok in [t for t in a.sponge.split(",") if t.strip()]:
        cnt = int(tok)
        b = scene_candidates(rng, a.img, 20, 50) + phantom_candidates(
            rng, a.img, cnt, a.phantom_classes)
        rng.shuffle(b)
        frames.append(("sponge", b))
    bad = [(100.0, 100.0, 0.0, 20.0, 0.9, 0), (50.0, 50.0, 10.0, 0.0, 0.9, 0),
           (float("nan"), 5.0, 10.0, 10.0, 0.9, 0), (5.0, 5.0, float("inf"), 10.0, 0.9, 0),
           (5.0, 5.0, 10.0, 10.0, float("nan"), 0), (5.0, 5.0, -3.0, 10.0, 0.9, 0)]
    for fid, (label, boxes) in enumerate(frames):
        for k in range(a.degenerate):
            boxes.append(bad[k % len(bad)])
        out.write("F,%d,%s\n" % (fid, label))
        for cx, cy, w, h, s, c in boxes:
            out.write("%.3f,%.3f,%.3f,%.3f,%.4f,%d\n" % (cx, cy, w, h, s, c))
    if out is not sys.stdout:
        out.close()


if __name__ == "__main__":
    main()
