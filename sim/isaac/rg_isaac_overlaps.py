#!/usr/bin/env python3
"""rg_isaac_overlaps.py -- scans run logs for people whose bodies lie inside the racks, so clips
can be cut around those windows (post-production, on the Mac; no Kit). (Build group P.)

amr_sim's people know nothing of the racks: a person walks round a slowed robot on a 0.9 m
circle, and amr_sim.SHELVES is drawing only. The 3D scene draws the logged positions as they are,
so a mannequin can stand in a rack. Scan every take's log before cutting.

Runs: any python3 (the Mac); standard library + rgisaac (overlaps, replay_data, wire, cli, paths)
+ amr_sim (its SHELVES, for a log whose meta has none). Every flag: rgisaac/cli.py
OVERLAPS_FLAGS, e.g. from the tree root:
    python3 sim/isaac/rg_isaac_overlaps.py <take>/batch01/*_state100.csv
    python3 sim/isaac/rg_isaac_overlaps.py <inputs>/sim5_*.csv <inputs>/kill9.csv --json

LOG: any log the replay reads: the runner's <scenario>_run.csv or <scenario>_state100.csv,
amr_sim's gate CSV (sim5_*.csv, kill9.csv, an L0 <scenario>_run.csv) or a mirror's state50.jsonl
(one report per run).
Each body is a disc of wire.PERSON_RADIUS_M (0.2 m) around the logged centre, each rack the
footprint in the log's meta "shelves" (else amr_sim.SHELVES); between samples a person moves in
a straight line, as the replay draws it. Per person and rack, every episode with any overlap:
start and end (s of sim time), the peak overlap (how far the body reaches past the rack's
outline, from the centre's signed distance: a centre 0.49 m inside gives 0.69 m), when it
peaked, the time with the body more than --threshold inside, and whether the centre went
inside. Per log, the windows: every span with a body more than --threshold inside.

Output: a table on stdout, or with --json one JSON object; notes on stderr ("overlaps: ").
Logs are shown as given, with the home directory as ~ (in usage errors too).
Exit codes: 0 done; 1 with --fail-above M when an episode's peak exceeds M (after the whole
report, with a note on stderr; an unexpected error also exits 1, with a Python traceback
instead); 2 usage; 9 setup (a log that cannot be read: nothing is reported).
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))


def _setup_path():
    """Put sim/isaac, sim and bridge (in this order) in front of sys.path."""
    for p in reversed((HERE, os.path.join(ROOT, "sim"), os.path.join(ROOT, "bridge"))):
        if p not in sys.path:
            sys.path.insert(0, p)


_setup_path()

from rgisaac import overlaps  # noqa: E402


def main(argv=None):
    """rgisaac.overlaps.main with this tree's module check (paths.assert_own). Returns the exit
    code."""
    return overlaps.main(argv, here=HERE, root=ROOT)


if __name__ == "__main__":
    sys.exit(main())
