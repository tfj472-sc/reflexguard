"""People inside racks: scans run logs for the logged people's bodies inside the rack footprints,
so the editor can cut clips around those windows (post-production, phase P).

Why: amr_sim's people know nothing of the racks. A person walks round a robot slower than 0.3 m/s
on a 0.9 m circle, and amr_sim.SHELVES is drawing only, so where the robot passes close to a rack
a logged person can stand partly or wholly inside it. The 3D scene draws the logged positions as
they are (scene_own puts each mannequin at its logged centre, the racks fill the SHELVES
footprints), so the mannequin then stands in the rack. The model is not changed; clips are cut
around these windows instead, and every take's log is scanned before cutting.

tests/test_overlaps.py: a person entering a rack, a graze below the threshold, a pass by a
corner between two samples, two racks, a log without shelves in its meta, a state100 log, a
mirror's state50.jsonl, the home directory shown as ~, and main()'s exit codes and outputs.

Runs: the Mac (any python3; no Kit). Mac-testable: yes.
Imports: the standard library, `from . import cli, replay_data, wire` (cli: parse_overlaps,
mask_home and the --threshold default); paths inside main() (only with `here`), amr_sim inside
main() and default_racks(). Never numpy or an Isaac module.
Command line: cli.parse_overlaps (OVERLAPS_FLAGS), through the entry script
    python3 sim/isaac/rg_isaac_overlaps.py LOG [LOG ...] [--threshold M] [--fail-above M] [--json]
LOG: any log replay_data reads (read_any, kind from the name): the runner's <scenario>_run.csv
or <scenario>_state100.csv, amr_sim's gate CSV (sim5_*.csv, kill9.csv, an L0 <scenario>_run.csv),
a decision-mode amr_sim CSV, or a mirror's state50.jsonl (one report per run id).

Geometry (2D, metres, sim time in s):
  body     a disc of wire.PERSON_RADIUS_M around the logged person centre (the mannequin's
           radius);
  rack     the axis-aligned footprint (x0, y0, x1, y1) from the log's meta "shelves" when the
           key is there and not null, else amr_sim.SHELVES (the footprints scene_own's racks
           fill; a state100.csv or a state50.jsonl has no shelves). A note says when the meta's
           shelves differ from amr_sim.SHELVES, which the 3D scene draws;
  overlap  radius - rack_sd(centre, rack), rack_sd the SIGNED distance from the centre to the
           footprint (negative inside): how far the body reaches past the rack's outline. A
           centre 0.49 m inside a rack gives 0.69 m; an unsigned distance would stop at the
           radius;
  path     between two samples a person moves in a straight line, linearly in sim time, as
           replay_data.Track.at and the replay draw it. rack_sd is convex, so along one such
           segment the overlap set is one interval: episode bounds, peaks and the time above the
           threshold are computed on the segments (golden-section minimum, bisection to the
           crossings), so they follow the path the replay draws between the samples, not only
           the samples. Logs of one take at different rates draw different paths: an L1 take's
           run.csv (a row every 0.1 s) draws chords of the people's 20 ms steps, which its
           state100.csv (a row per 10 ms physics step: the positions the live scene is drawn
           from) follows, so the two can differ by a few mm and about 10 ms.
Report, per log (one per run of a state50.jsonl):
  episodes  per person (p0, p1, p2: the logs' p<i>_x/p<i>_y columns) and rack (its index in
            the rack list), every maximal span of sim time with overlap > 0: start_s, end_s,
            peak_m (the largest overlap), peak_t_s (when), above_s (the time with overlap >
            --threshold inside the episode), centre_inside (rack_sd < 0 at some time) and
            centre_sd_m (the centre's least signed distance: negative inside). Sorted by start,
            then person, then rack;
  windows   the union over every person and rack of the spans with overlap > --threshold (what
            to cut around), above_s their total, peak_m the largest peak (None without an
            episode).
Output: the table on stdout, or with --json one JSON object (wire.json_text): person_radius_m,
threshold_m, fail_above_m and logs (the reports). The tool runs no Kit, so its report goes to
stdout; notes go to stderr prefixed "overlaps: ". A log is shown as given on the command line
with the home directory as ~ (cli.mask_home), never made absolute; every note and every usage
error is masked the same way.
Exit codes: 0 done; 1 with --fail-above M when an episode's peak exceeds M (the whole report is
printed first, then a note on stderr; an uncaught exception also ends the entry script with 1,
with a traceback instead of that note); 2 usage; 9 setup (a log that cannot be read: nothing is
reported; amr_sim not importable; a module from outside the tree).
"""
from __future__ import annotations

import csv
import math
import sys

from . import cli, replay_data, wire

# The --threshold default of cli.OVERLAPS_FLAGS, the one value for the command line and the
# library: "visible" is the body more than 5 cm inside.
THRESHOLD_M = next(f.default for f in cli.OVERLAPS_FLAGS if f.dest == "threshold")
_SEARCH_STEPS = 64              # golden-section and bisection steps per segment (~1e-13 of it)
_GOLD = (math.sqrt(5.0) - 1.0) / 2.0
_T_DIGITS, _M_DIGITS = 3, 4     # JSON rounding: sim times (s), lengths (m)
_MERGE_EPS = 1e-9               # intervals this close (s) join: a segment's end is the next's start


def _note(msg: str) -> None:
    try:
        sys.stderr.write("overlaps: %s\n" % cli.mask_home(msg))
        sys.stderr.flush()
    except Exception:           # noqa: BLE001 - stderr itself is gone: nothing could carry it
        pass


# --------------------------------------------------------------------------- geometry
def rack_sd(x: float, y: float, rack) -> float:
    """The signed distance (m) from the point (x, y) to the footprint rack = (x0, y0, x1, y1):
    outside it the distance to the footprint, inside it minus the distance to its nearest side
    (0 on the outline). Convex in (x, y) and 1-Lipschitz."""
    x0, y0, x1, y1 = rack
    dx = max(x0 - x, x - x1)
    dy = max(y0 - y, y - y1)
    if dx > 0.0 or dy > 0.0:
        return math.hypot(max(dx, 0.0), max(dy, 0.0))
    return max(dx, dy)


def overlap_m(x: float, y: float, rack, radius: float = wire.PERSON_RADIUS_M) -> float:
    """How far a body of `radius` centred at (x, y) reaches past the rack's outline (m):
    radius - rack_sd. Positive: the body overlaps the rack; above radius: the centre is
    inside."""
    return radius - rack_sd(x, y, rack)


def check_racks(value, what: str = "shelves") -> list[tuple[float, float, float, float]]:
    """value as a list of (x0, y0, x1, y1) float tuples. ValueError unless it is a list of
    4-number lists or tuples (finite, not bool) with x0 < x1 and y0 < y1."""
    if not isinstance(value, (list, tuple)):
        raise ValueError("%s must be a list of [x0, y0, x1, y1], got %r" % (what, value))
    racks = []
    for i, r in enumerate(value):
        if not (isinstance(r, (list, tuple)) and len(r) == 4
                and all(type(v) in (int, float) and math.isfinite(v) for v in r)
                and r[0] < r[2] and r[1] < r[3]):
            raise ValueError("%s[%d] must be [x0, y0, x1, y1] with x0 < x1 and y0 < y1, got %r"
                             % (what, i, r))
        racks.append(tuple(float(v) for v in r))
    return racks


def default_racks() -> list[tuple[float, float, float, float]]:
    """amr_sim.SHELVES as floats: the footprints the 3D scene's racks fill (imported, never
    copied)."""
    import amr_sim
    return check_racks(amr_sim.SHELVES, "amr_sim.SHELVES")


def racks_of(meta: dict) -> tuple[list[tuple[float, float, float, float]], str]:
    """(racks, source) of a log: the meta's "shelves" (source "meta") when the key is there and
    not null, else default_racks() (source "amr_sim"). ValueError for malformed shelves."""
    shelves = meta.get("shelves") if isinstance(meta, dict) else None
    if shelves is None:
        return default_racks(), "amr_sim"
    return check_racks(shelves, "the meta's shelves"), "meta"


# --------------------------------------------------------------------------- segments
def _segment_min(f) -> tuple[float, float]:
    """(u, f(u)) at the minimum of a convex f on [0, 1]: golden-section search, the ends
    included."""
    lo, hi = 0.0, 1.0
    c, d = hi - _GOLD * (hi - lo), lo + _GOLD * (hi - lo)
    fc, fd = f(c), f(d)
    for _ in range(_SEARCH_STEPS):
        if fc <= fd:                    # convex: a minimum lies in [lo, d]
            hi, d, fd = d, c, fc
            c = hi - _GOLD * (hi - lo)
            fc = f(c)
        else:
            lo, c, fc = c, d, fd
            d = lo + _GOLD * (hi - lo)
            fd = f(d)
    best = min((fc, c), (fd, d), (f(0.0), 0.0), (f(1.0), 1.0))
    return best[1], best[0]


def _crossing(f, lo: float, hi: float, level: float, rising: bool) -> float:
    """The u in [lo, hi] where the monotone f crosses `level` (bisection): f falls through it
    (f(lo) >= level > f(hi)) or rises through it (rising: f(lo) < level <= f(hi))."""
    for _ in range(_SEARCH_STEPS):
        mid = 0.5 * (lo + hi)
        if (f(mid) < level) == rising:  # mid lies on lo's side of the crossing
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _merge(intervals):
    """Time intervals (t0, t1, ...) sorted by t0, joined where they touch or overlap; the extra
    fields of a touch interval (sd_min, t_min) keep the lowest sd_min."""
    out = []
    for iv in sorted(intervals, key=lambda v: v[0]):
        if out and iv[0] <= out[-1][1] + _MERGE_EPS:
            last = out[-1]
            merged = (last[0], max(last[1], iv[1]))
            if len(iv) > 2:
                merged += min(last[2:], iv[2:])
            out[-1] = merged
        else:
            out.append(tuple(iv))
    return out


def _pair_intervals(times, pts, rack, radius: float, threshold: float):
    """(touch, above) for one person's path pts (sample positions at `times`) and one rack:
    touch, the merged spans with overlap > 0 as (t0, t1, sd_min, t_min); above, the merged spans
    with overlap > threshold as (t0, t1). A single sample gives spans of length 0."""
    levels = (radius, radius - threshold)        # rack_sd below these: overlap > 0, > threshold
    sd = [rack_sd(x, y, rack) for x, y in pts]
    touch, above = [], []
    if len(pts) == 1:
        if sd[0] < levels[0]:
            touch.append((times[0], times[0], sd[0], times[0]))
        if sd[0] < levels[1]:
            above.append((times[0], times[0]))
    for k in range(len(pts) - 1):
        (ax, ay), (bx, by) = pts[k], pts[k + 1]
        ga, gb = sd[k], sd[k + 1]
        if 0.5 * (ga + gb - math.hypot(bx - ax, by - ay)) >= levels[0]:
            continue                    # 1-Lipschitz: rack_sd stays at or above the level here

        def f(u, ax=ax, ay=ay, bx=bx, by=by):
            return rack_sd(ax + u * (bx - ax), ay + u * (by - ay), rack)

        um, gm = _segment_min(f)
        if gm >= levels[0]:
            continue
        ta, tb = times[k], times[k + 1]
        for level, out in zip(levels, (touch, above)):
            if gm >= level:
                continue
            u0 = 0.0 if ga < level else _crossing(f, 0.0, um, level, rising=False)
            u1 = 1.0 if gb < level else _crossing(f, um, 1.0, level, rising=True)
            span = (ta + u0 * (tb - ta), ta + u1 * (tb - ta))
            out.append(span + (gm, ta + um * (tb - ta)) if out is touch else span)
    return _merge(touch), _merge(above)


# --------------------------------------------------------------------------- scanning
def scan_track(track, racks, *, radius: float = wire.PERSON_RADIUS_M,
               threshold: float = THRESHOLD_M) -> dict:
    """The report of one replay_data Track against `racks` (a list of (x0, y0, x1, y1)): the
    keys of the module docstring's report (episodes, windows, above_s, peak_m) plus kind, run,
    scenario, t0_s and t1_s. Unrounded floats. ValueError when the samples' people count
    changes, or for a negative radius or threshold."""
    if not (radius >= 0.0 and threshold >= 0.0):
        raise ValueError("radius and threshold must be >= 0, got %r and %r" % (radius, threshold))
    samples = track.samples
    times = [s["t"] for s in samples]
    n_people = len(samples[0]["people"])
    for s in samples:
        if len(s["people"]) != n_people:
            raise ValueError("%s: the people count changes at t=%g (%d, then %d)"
                             % (track.path, s["t"], n_people, len(s["people"])))
    episodes, windows = [], []
    for i in range(n_people):
        pts = [(float(s["people"][i][0]), float(s["people"][i][1])) for s in samples]
        for j, rack in enumerate(racks):
            touch, above = _pair_intervals(times, pts, rack, radius, threshold)
            windows += above
            for t0, t1, sd_min, t_min in touch:
                inside = sum(max(0.0, min(b, t1) - max(a, t0)) for a, b in above)
                episodes.append({"person": "p%d" % i, "rack": j, "start_s": t0, "end_s": t1,
                                 "peak_m": radius - sd_min, "peak_t_s": t_min,
                                 "above_s": inside, "centre_inside": sd_min < 0.0,
                                 "centre_sd_m": sd_min})
    episodes.sort(key=lambda e: (e["start_s"], e["person"], e["rack"]))
    windows = [(a, b) for a, b in _merge(windows)]
    return {"kind": track.kind, "run": track.run, "scenario": track.scenario,
            "t0_s": track.t0, "t1_s": track.t1, "episodes": episodes, "windows": windows,
            "above_s": sum(b - a for a, b in windows),
            "peak_m": max((e["peak_m"] for e in episodes), default=None)}


def scan_log(path: str, *, radius: float = wire.PERSON_RADIUS_M,
             threshold: float = THRESHOLD_M) -> list[dict]:
    """Read `path` (replay_data.read_any, the kind from its name) and scan each of its tracks
    against its racks (racks_of its meta): one report per track (scan_track's keys, plus
    log = cli.mask_home(path), racks_from = "meta" | "amr_sim" and racks), in the file's order.
    ValueError or OSError when the log cannot be read or its shelves are malformed."""
    reports = []
    for track in replay_data.read_any(path):
        racks, source = racks_of(track.meta)
        report = {"log": cli.mask_home(path)}
        report.update(scan_track(track, racks, radius=radius, threshold=threshold))
        report.update({"racks_from": source, "racks": [list(r) for r in racks]})
        reports.append(report)
    return reports


# --------------------------------------------------------------------------- output
def _r(value, digits):
    return None if value is None else round(value, digits)


def report_json(reports, *, radius: float, threshold: float, fail_above: float | None) -> dict:
    """The --json object: person_radius_m, threshold_m, fail_above_m and logs (the reports, sim
    times rounded to 3 decimals and lengths to 4)."""
    logs = []
    for rep in reports:
        logs.append({
            "log": rep["log"], "kind": rep["kind"], "run": rep["run"],
            "scenario": rep["scenario"], "t0_s": _r(rep["t0_s"], _T_DIGITS),
            "t1_s": _r(rep["t1_s"], _T_DIGITS), "racks_from": rep["racks_from"],
            "racks": rep["racks"],
            "episodes": [{"person": e["person"], "rack": e["rack"],
                          "start_s": _r(e["start_s"], _T_DIGITS),
                          "end_s": _r(e["end_s"], _T_DIGITS), "peak_m": _r(e["peak_m"], _M_DIGITS),
                          "peak_t_s": _r(e["peak_t_s"], _T_DIGITS),
                          "above_s": _r(e["above_s"], _T_DIGITS),
                          "centre_inside": e["centre_inside"],
                          "centre_sd_m": _r(e["centre_sd_m"], _M_DIGITS)}
                         for e in rep["episodes"]],
            "windows": [[_r(a, _T_DIGITS), _r(b, _T_DIGITS)] for a, b in rep["windows"]],
            "above_s": _r(rep["above_s"], _T_DIGITS), "peak_m": _r(rep["peak_m"], _M_DIGITS)})
    return {"person_radius_m": radius, "threshold_m": threshold, "fail_above_m": fail_above,
            "logs": logs}


def table(reports, *, radius: float, threshold: float) -> str:
    """The readable report: a header line, then per log its line, one line per episode and the
    windows line."""
    lines = ["body radius %.3f m; 'above' is the time with the body more than %.3f m inside a "
             "rack" % (radius, threshold)]
    for rep in reports:
        run = "" if rep["run"] is None else " (run %s)" % rep["run"]
        source = "the log's meta" if rep["racks_from"] == "meta" else "amr_sim.SHELVES"
        lines.append("")
        lines.append("%s%s: %s, scenario %s, sim t %.2f-%.2f s, %d rack%s from %s"
                     % (rep["log"], run, rep["kind"], rep["scenario"], rep["t0_s"], rep["t1_s"],
                        len(rep["racks"]), "" if len(rep["racks"]) == 1 else "s", source))
        if not rep["episodes"]:
            lines.append("  no body overlaps a rack")
            continue
        lines.append("  %-6s %4s %9s %8s %7s %9s %8s  %s"
                     % ("person", "rack", "start s", "end s", "peak m", "peak at", "above s",
                        "centre inside"))
        for e in rep["episodes"]:
            centre = ("yes, %.3f m deep" % -e["centre_sd_m"]) if e["centre_inside"] else "no"
            lines.append("  %-6s %4d %9.2f %8.2f %7.3f %9.2f %8.2f  %s"
                         % (e["person"], e["rack"], e["start_s"], e["end_s"], e["peak_m"],
                            e["peak_t_s"], e["above_s"], centre))
        if rep["windows"]:
            spans = ", ".join("%.2f-%.2f" % (a, b) for a, b in rep["windows"])
            lines.append("  windows with a body more than %.3f m inside: %s s (%.2f s in all)"
                         % (threshold, spans, rep["above_s"]))
        else:
            lines.append("  no body is more than %.3f m inside a rack" % threshold)
    return "\n".join(lines) + "\n"


# --------------------------------------------------------------------------- main
def main(argv: list[str] | None = None, *, here: str | None = None,
         root: str | None = None) -> int:
    """cli.parse_overlaps; amr_sim imported (exit 9 when it cannot be); with `here` and `root`
    (the entry script's), paths.assert_own; every log read and scanned (exit 9 when one cannot
    be read: each failure is noted, nothing is reported); then the table, or the JSON object
    with --json, on stdout. Returns 0, or 1 with --fail-above M when an episode's peak exceeds
    M."""
    try:
        a = cli.parse_overlaps(argv)
    except SystemExit as e:
        if e.code is None:
            return wire.EXIT_OK
        return e.code if isinstance(e.code, int) and not isinstance(e.code, bool) \
            else wire.EXIT_USAGE
    radius = wire.PERSON_RADIUS_M
    try:
        try:
            import amr_sim  # noqa: F401  (default_racks, and the check of the meta's shelves)
        except ImportError as e:
            raise wire.ExitError(wire.EXIT_SETUP, "cannot import amr_sim (run "
                                 "sim/isaac/rg_isaac_overlaps.py, or put sim/isaac, sim and "
                                 "bridge on PYTHONPATH): %s" % e) from None
        if here is not None:
            from . import paths
            paths.assert_own(here, root)
        reports, failed = [], 0
        for path in a.logs:
            shown = cli.mask_home(path)
            try:
                reports += scan_log(path, radius=radius, threshold=a.threshold)
            except (OSError, ValueError, csv.Error) as e:
                msg = cli.mask_home(str(e))
                _note("cannot read %s" % (msg if shown in msg else "%s: %s" % (shown, msg)))
                failed += 1
        if failed:
            raise wire.ExitError(wire.EXIT_SETUP, "%d of %d logs cannot be read: nothing "
                                 "reported" % (failed, len(a.logs)))
        drawn = default_racks()
        for rep in reports:
            if rep["racks_from"] == "meta" and [tuple(r) for r in rep["racks"]] != drawn:
                _note("%s: the meta's shelves differ from amr_sim.SHELVES, which the 3D scene "
                      "draws: scanned against the meta's" % rep["log"])
        if a.json:
            sys.stdout.write(wire.json_text(report_json(reports, radius=radius,
                                                        threshold=a.threshold,
                                                        fail_above=a.fail_above)))
        else:
            sys.stdout.write(table(reports, radius=radius, threshold=a.threshold))
        sys.stdout.flush()
        if a.fail_above is not None:
            over = [(rep, e) for rep in reports for e in rep["episodes"]
                    if e["peak_m"] > a.fail_above]
            if over:
                rep, e = max(over, key=lambda v: v[1]["peak_m"])
                _note("%d of %d episodes peak above --fail-above %g m; the largest: %.3f m, %s "
                      "in rack %d at t=%.2f s in %s (exit %d)"
                      % (len(over), sum(len(r["episodes"]) for r in reports), a.fail_above,
                         e["peak_m"], e["person"], e["rack"], e["peak_t_s"], rep["log"],
                         wire.EXIT_ERROR))
                return wire.EXIT_ERROR
        return wire.EXIT_OK
    except wire.ExitError as e:
        _note("%s (exit %d)" % (e, e.code))
        return e.code
