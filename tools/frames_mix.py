#!/usr/bin/env python3
"""frames_mix.py - compose a demo frame schedule from tools/sponge_gen.py output.

The frames themselves are SYNTHETIC (see tools/sponge_gen.py): not detector
output and not the real Phantom Sponges perturbation. This tool only picks
frames from one or more sponge_gen CSV files and says in which order, and how
many times, rg_perceptd should play them (e.g. alternating clean / sponge
windows for the demo).

Output = a normal sponge_gen-format CSV (frames renumbered 0..k-1, only the
frames the schedule uses) followed by playlist lines hidden in comments, so
`nms_test --from-file` still reads the file unchanged:

    #PLAY,<frame_id>,<count>      play frame <frame_id> for <count> periods

rg_perceptd expands the playlist in order and loops it. Without #PLAY lines
it plays every frame once, in file order, and loops.

Pattern syntax (--pattern, comma separated windows, played in order):
    clean:50        50 periods, cycling through all frames labelled clean
    sponge:30       30 periods, cycling through all frames labelled sponge
    id=4:20         20 periods of source frame 4 (ids as in the input file;
                    with several --in files use FILE_INDEX/ID, e.g. id=1/3:20)

Python 3, standard library only.

Example (the demo file shipped in qnx/tests/data/):
    python3 tools/sponge_gen.py --seed 7 --clean 4 --sponge 5000,20000 --out /tmp/src.csv
    python3 tools/frames_mix.py --in /tmp/src.csv \\
        --pattern clean:50,id=4:50,clean:50,id=5:50 --out qnx/tests/data/demo_mix.csv
"""
import argparse
import sys


def read_frames(path):
    """Return list of (src_id, label, [box lines]) in file order."""
    frames = []
    cur = None
    with open(path) as f:
        for line in f:
            if not line.strip() or line.startswith("#"):
                continue
            if line.startswith("F,"):
                parts = line.rstrip("\r\n").split(",", 2)
                cur = (int(parts[1]), parts[2] if len(parts) > 2 else "", [])
                frames.append(cur)
            elif cur is None:
                sys.exit("%s: box line before first F line" % path)
            else:
                cur[2].append(line if line.endswith("\n") else line + "\n")
    return frames


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--in", dest="inputs", action="append", required=True,
                    help="sponge_gen CSV (repeatable)")
    ap.add_argument("--pattern", default="clean:50,sponge:50",
                    help="comma list of windows, e.g. clean:50,id=4:50")
    ap.add_argument("--out", default="-", help="output CSV (default stdout)")
    a = ap.parse_args()

    srcs = [read_frames(p) for p in a.inputs]
    used = []          # list of (file_idx, position) in output order
    out_id = {}        # (file_idx, position) -> new frame id
    play = []          # (new id, count)

    def use(key):
        if key not in out_id:
            out_id[key] = len(used)
            used.append(key)
        return out_id[key]

    for win in [w.strip() for w in a.pattern.split(",") if w.strip()]:
        sel, _, cnt = win.rpartition(":")
        if not sel or not cnt.isdigit() or int(cnt) <= 0:
            sys.exit("bad window %r (want selector:count)" % win)
        cnt = int(cnt)
        if sel.startswith("id="):
            ref = sel[3:]
            fi, _, fid = ref.rpartition("/")
            fi = int(fi) if fi else 0
            if fi >= len(srcs):
                sys.exit("window %r: no input file %d" % (win, fi))
            pos = [k for k, fr in enumerate(srcs[fi]) if fr[0] == int(fid)]
            if not pos:
                sys.exit("window %r: frame id %s not found" % (win, fid))
            keys = [(fi, pos[0])]
        else:
            keys = [(fi, k) for fi, fr_list in enumerate(srcs)
                    for k, fr in enumerate(fr_list) if fr[1] == sel]
            if not keys:
                sys.exit("window %r: no frames labelled %r" % (win, sel))
        # cycle through the selected frames, one period each, run-length encoded
        for i in range(cnt):
            nid = use(keys[i % len(keys)])
            if play and play[-1][0] == nid:
                play[-1] = (nid, play[-1][1] + 1)
            else:
                play.append((nid, 1))

    out = sys.stdout if a.out == "-" else open(a.out, "w")
    out.write("# SYNTHETIC frame mix from tools/frames_mix.py (inputs: %s)\n"
              % " ".join(a.inputs))
    out.write("# Frames come from tools/sponge_gen.py: not real detector output and\n")
    out.write("# not the real Phantom Sponges perturbation.\n")
    out.write("# pattern: %s\n" % a.pattern)
    for nid, (fi, k) in enumerate(used):
        src_id, label, boxes = srcs[fi][k]
        out.write("# frame %d = input %d frame %d, %d candidates\n"
                  % (nid, fi, src_id, len(boxes)))
        out.write("F,%d,%s\n" % (nid, label))
        out.writelines(boxes)
    for nid, cnt in play:
        out.write("#PLAY,%d,%d\n" % (nid, cnt))
    if out is not sys.stdout:
        out.close()
    total = sum(c for _, c in play)
    sys.stderr.write("frames_mix: %d distinct frames, %d playlist entries, %d periods per loop\n"
                     % (len(used), len(play), total))


if __name__ == "__main__":
    main()
