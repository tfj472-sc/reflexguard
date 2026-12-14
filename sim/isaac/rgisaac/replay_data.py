"""Readers of run logs for the offline pass, and interpolation to the video's frame slots (build
group F4).

Readers for amr_sim gate CSVs (10 Hz, pose at the step start), the runner's state100.csv and the
mirror's state50.jsonl; interpolation to 25 frame slots per second; deterministic offline
renders. tests/test_replay_data.py covers continuity, exact endpoints, the heading wrap, the
10 Hz pose at the step start and the end-of-step columns one step later.

Runs: the Mac and the Isaac container (rg_isaac_replay.py). Mac-testable: yes. Imports: the
standard library and `from . import wire`. Never numpy or an Isaac module.

Every reader returns Tracks whose samples are scene states: dicts with every wire.SCENE_KEYS key,
same meaning and units as the RGS1 fields of the same name, sorted by t (sim time, s). Values a
log does not have take the RGS1 "unknown" values: gate/out/latch/fresh -1, dec "NONE",
reason "-". Interpolation (Track.at, interpolate_state): x, y, v_robot and the people coordinates
linear; th along the shorter arc (result wrapped to [-pi, pi) with wire.wrap_angle); every other
key held from the sample at or before t. At a sample's own t the result equals that sample
(exact endpoints). Rendering is deterministic: the same inputs and flags give the same sequence
of states.

Reader rules shared by the CSV readers: the first line is '# meta ' + a JSON object (the meta
gives the scenario: a name of wire.SCENARIOS); later lines starting with '#' are comments (as
sim/render_html.py reads them); blank lines are ignored. A data row that does not parse (field
count, a number that is not finite, a flag outside 0/1, a code outside its range) or whose time
does not increase is skipped and counted (Track.counters "skipped"; "rows" counts every data
row). Headings already within +-round(pi, 4) are kept as logged (amr_sim's wrapped and rounded
values), anything else is wrapped. A file without a usable row raises ValueError. A run CSV
whose meta has a summary with "steps" (amr_sim's gate and tuned CSVs, the runner's run CSV) must
hold exactly that many data rows, none skipped, or ValueError: both write the file once, at the
end of the run, one row per step, so anything else is a truncated or damaged copy.
"""
from __future__ import annotations

import bisect
import csv
import json
import math
import os

from . import wire

KINDS = ("run_csv", "state100", "state50")

TH_LIMIT = round(math.pi, 4)    # amr_sim's wrapped heading after round(th, 4): |th| <= 3.1416
LINEAR_KEYS = ("x", "y", "v_robot")
# The end-of-step values of a sample with no step before it (and of decision-mode gate fields).
UNKNOWN_END = {"gate": -1, "out": -1, "latch": -1, "fresh": -1, "dec": "NONE", "reason": "-",
               "collision": 0, "keepout": 0}
MAX_FRAME_SLOTS = 10_000_000    # frame_times refuses longer spans (a guard against bad input)
_FRAME_EPS = 1e-9               # frame_times: a slot within this of t1 is still included
_TICK_EPS = 1e-6                # state100: |t_sim - (k + 1) * TICK_S| must be within this
_N_PEOPLE_COLS = tuple("p%d_%s" % (i, c) for i in range(wire.N_PEOPLE) for c in "xy")
STATE100_USED = ("k", "t_sim", "x", "y", "yaw", "v", "gate_state", "gate_out", "gate_latch",
                 "gate_fresh", "decision", "reason", "range_m", "nearest_m") + _N_PEOPLE_COLS + (
                 "goal_x", "goal_y", "collision", "keepout")


def detect_kind(path: str) -> str:
    """"state100" for *_state100.csv, "state50" for *.jsonl, "run_csv" for any other *.csv
    (runner <scenario>_run.csv, amr_sim sim5_*.csv / kill9.csv / L0 <scenario>_run.csv, also a
    decision-mode CSV without gate columns). ValueError otherwise.
    Only the file name counts (letter case ignored); the file is not opened."""
    name = os.path.basename(os.fspath(path)).lower()
    if name.endswith("_state100.csv"):
        return "state100"
    if name.endswith(".jsonl"):
        return "state50"
    if name.endswith(".csv"):
        return "run_csv"
    raise ValueError("cannot tell the log kind of %r from its name (*.csv, *_state100.csv or "
                     "*.jsonl); give --kind" % (os.fspath(path),))


def wrap_angle(a: float) -> float:
    """wire.wrap_angle (amr_sim.wrap): (a + pi) % (2 pi) - pi, in [-pi, pi)."""
    return wire.wrap_angle(a)


def _heading(value: float) -> float:
    """A logged heading as a scene th: kept when already within +-TH_LIMIT, else wrapped."""
    return value if -TH_LIMIT <= value <= TH_LIMIT else wrap_angle(value)


def _copy_value(v):
    if isinstance(v, list):
        return [_copy_value(x) for x in v]
    return v


def _copy_state(st: dict) -> dict:
    return {k: _copy_value(v) for k, v in st.items()}


def _lerp(p: float, q: float, u: float) -> float:
    return (1.0 - u) * p + u * q


def _finite_time(t) -> float:
    if isinstance(t, bool) or not isinstance(t, (int, float)):
        raise ValueError("sim time must be a number, got %r" % (t,))
    t = float(t)
    if not math.isfinite(t):
        raise ValueError("sim time must be finite, got %r" % (t,))
    return t


def interpolate_state(a: dict, b: dict, t: float) -> dict:
    """The scene state at sim time t between samples a and b (a["t"] <= t <= b["t"], same
    track), per the rules of the module docstring; the result's "t" is t.
    At t == b["t"] the result is a copy of b, at t == a["t"] a copy of a (exact endpoints).
    ValueError for t outside [a["t"], b["t"]] or not finite. The result is a new dict (its lists
    are copies): changing it never changes a sample."""
    t = _finite_time(t)
    ta, tb = a["t"], b["t"]
    if t < ta or t > tb:
        raise ValueError("t=%r is outside the samples' span [%r, %r]" % (t, ta, tb))
    if t == tb:
        return _copy_state(b)
    if t == ta:
        return _copy_state(a)
    u = (t - ta) / (tb - ta)
    out = _copy_state(a)
    out["t"] = t
    for key in LINEAR_KEYS:
        if key in a and key in b:
            out[key] = _lerp(a[key], b[key], u)
    if "th" in a and "th" in b:
        out["th"] = wrap_angle(a["th"] + u * wrap_angle(b["th"] - a["th"]))
    pa, pb = a.get("people"), b.get("people")
    if isinstance(pa, list) and isinstance(pb, list) and len(pa) == len(pb):
        out["people"] = [[_lerp(p[0], q[0], u), _lerp(p[1], q[1], u)] for p, q in zip(pa, pb)]
    return out


def frame_times(t0: float, t1: float, rate: int = wire.VIDEO_RATE) -> list[float]:
    """The frame-slot sim times t0 + n / rate for n = 0, 1, ... while <= t1 (+1e-9), each rounded
    to 6 decimals.
    [] when t1 < t0. ValueError for a rate that is not a positive int, a bound that is not a
    finite number, or more than MAX_FRAME_SLOTS slots."""
    if isinstance(rate, bool) or not isinstance(rate, int) or rate < 1:
        raise ValueError("rate must be a positive int, got %r" % (rate,))
    t0 = _finite_time(t0)
    t1 = _finite_time(t1)
    if (t1 - t0) * rate > MAX_FRAME_SLOTS:
        raise ValueError("%g s at %d frame slots per s is more than %d slots"
                         % (t1 - t0, rate, MAX_FRAME_SLOTS))
    out = []
    limit = t1 + _FRAME_EPS
    n = 0
    while True:
        t = t0 + n / rate
        if t > limit:
            return out
        out.append(round(t, 6))
        n += 1


class Track:
    """One run's samples on sim time.

    Attributes: path (str), kind (KINDS), scenario (str), meta (the CSV '# meta' object, or {}),
    run (the RGS1 run id for state50 tracks, else None), samples (list of scene states, sorted by
    t, at least one), segment (a label for frames.csv: "i<N>.<scenario>", set by the replay),
    counters (reader counters: "rows", "skipped").

    Track(path, kind, scenario, samples, meta=None, run=None, counters=None): ValueError for an
    unknown kind or scenario, no samples, or sample times that are not finite and strictly
    increasing."""

    def __init__(self, path: str, kind: str, scenario: str, samples: list[dict], *,
                 meta: dict | None = None, run: int | None = None,
                 counters: dict | None = None) -> None:
        if kind not in KINDS:
            raise ValueError("track kind must be one of %s, got %r" % (", ".join(KINDS), kind))
        if scenario not in wire.SCENARIOS:
            raise ValueError("unknown scenario %r" % (scenario,))
        if not samples:
            raise ValueError("%s: a track needs at least one sample" % (path,))
        times = []
        for s in samples:
            t = _finite_time(s.get("t"))
            if times and t <= times[-1]:
                raise ValueError("%s: sample times must increase (%r after %r)"
                                 % (path, t, times[-1]))
            times.append(t)
        self.path = path
        self.kind = kind
        self.scenario = scenario
        self.meta = {} if meta is None else meta
        self.run = run
        self.samples = samples
        self.segment = None
        self.counters = ({"rows": len(samples), "skipped": 0} if counters is None
                         else dict(counters))
        self._times = times

    @property
    def t0(self) -> float:
        return self._times[0]

    @property
    def t1(self) -> float:
        return self._times[-1]

    def at(self, t: float) -> dict:
        """The interpolated scene state at sim time t, clamped to [t0, t1].
        The result's "t" is the clamped time; at a sample's own t it equals that sample (a copy).
        ValueError for a t that is not a finite number."""
        t = _finite_time(t)
        times = self._times
        if t <= times[0]:
            return _copy_state(self.samples[0])
        if t >= times[-1]:
            return _copy_state(self.samples[-1])
        i = bisect.bisect_right(times, t) - 1          # times[i] <= t < times[i + 1]
        if times[i] == t:
            return _copy_state(self.samples[i])
        return interpolate_state(self.samples[i], self.samples[i + 1], t)

    def __repr__(self) -> str:
        return ("Track(%r, kind=%r, scenario=%r, run=%r, samples=%d, t=[%g, %g])"
                % (self.path, self.kind, self.scenario, self.run, len(self.samples), self.t0,
                   self.t1))


# ------------------------------------------------------------------------------ CSV parsing
def _num(text: str) -> float:
    v = float(text)
    if not math.isfinite(v):
        raise ValueError("not a finite number: %r" % (text,))
    return v


def _int(text: str, lo: int, hi: int) -> int:
    """An integer field (also written as an integral float), lo <= value <= hi."""
    try:
        v = int(text)
    except ValueError:
        f = _num(text)
        if not f.is_integer():
            raise ValueError("not an integer: %r" % (text,)) from None
        v = int(f)
    if not lo <= v <= hi:
        raise ValueError("%d outside %d..%d" % (v, lo, hi))
    return v


def _read_meta_csv(path: str):
    """(meta, header, data rows) of a CSV whose first line is '# meta ' + a JSON object."""
    with open(path, newline="", encoding="utf-8") as f:
        first = f.readline()
        if not first.startswith(wire.CSV_META_PREFIX):
            raise ValueError("%s: the first line is not a %r line" % (path, wire.CSV_META_PREFIX))
        try:
            meta = json.loads(first[len(wire.CSV_META_PREFIX):])
        except ValueError as e:
            raise ValueError("%s: the meta line is not JSON (%s)" % (path, e)) from None
        if not isinstance(meta, dict):
            raise ValueError("%s: the meta line is not a JSON object" % path)
        reader = csv.reader(line for line in f if not line.startswith("#"))
        header = next(reader, None)
        while header == []:
            header = next(reader, None)
        if header is None:
            raise ValueError("%s: no header line" % path)
        if len(set(header)) != len(header):
            raise ValueError("%s: repeated column names in the header" % path)
        rows = [r for r in reader if r]
    return meta, header, rows


def _scenario(meta: dict, path: str) -> str:
    scenario = meta.get("scenario")
    if scenario not in wire.SCENARIOS:
        raise ValueError("%s: the meta has no known scenario (got %r)" % (path, scenario))
    return scenario


def _attack_window(meta: dict, scenario: str, path: str):
    """(t0, t1) of the meta's "attack" window, None for none; without the key amr_sim's own
    rule: wire.ATTACK_WINDOW_S for every scenario but none."""
    if "attack" not in meta:
        return None if scenario == "none" else tuple(wire.ATTACK_WINDOW_S)
    w = meta["attack"]
    if w is None:
        return None
    if not (isinstance(w, list) and len(w) == 2
            and all(type(v) in (int, float) and math.isfinite(v) for v in w) and w[0] < w[1]):
        raise ValueError("%s: the meta's attack window must be null or [t0, t1] with t0 < t1, "
                         "got %r" % (path, w))
    return (float(w[0]), float(w[1]))


def _in_window(window, t: float) -> int:
    return int(window is not None and window[0] <= t < window[1])


def _people(get) -> list[list[float]]:
    return [[_num(get("p%d_x" % i)), _num(get("p%d_y" % i))] for i in range(wire.N_PEOPLE)]


def read_run_csv(path: str) -> Track:
    """A gate CSV (wire.AMR_GATE_CSV_COLUMNS, optionally + wire.RUN_CSV_APPENDED) or a
    decision-mode amr_sim CSV (wire.AMR_BASE_COLUMNS, possibly followed by the tuned model's
    columns; no gate columns: gate fields -1). Unknown extra columns are ignored.

    Timing (wire.RUN_CSV_START_COLUMNS, wire.RUN_CSV_END_COLUMNS): a row's start-of-step columns
    hold at the row's t; its end-of-step columns describe the step [t, t + 0.1) as a whole or its
    end and take effect at t + 0.1, the next row's time. So sample k sits at row k's t and carries
    row k's start-of-step values (x, y, theta -> th, v -> v_robot, p*_x/p*_y -> people,
    goal_x/goal_y -> goal, range_m -> range, nearest_m -> nearest) and row k-1's end-of-step
    values (gate_state -> gate, gate_out_reason -> out, gate_latch_reason -> latch, decision ->
    dec, reason, collision, in_keepout -> keepout); sample 0 has the unknown values for those.
    The last row's end-of-step values are not shown (no pose is logged after the last step).
    A decision-mode CSV (no gate columns) holds its decision, reason and applied_* from the row's
    own t: there the step's decision is made synchronously at the step start.
    fresh is -1 (amr_sim's CSV has no fresh column); attack comes from the meta's "attack" window
    ([t0, t1) of sim time, at the sample's t; none -> 0); scenario from the meta. ValueError on a
    file without the '# meta ' line or the base columns.

    Also ValueError for some but not all gate columns, a meta "actuation" of "gate" without them,
    an unknown scenario or a malformed attack window, and, when the meta's "summary" has an int
    "steps", for a data-row count other than that or any skipped row (a truncated or damaged
    copy: amr_sim and the runner write the whole file at the end of the run, one row per step;
    a CSV without that summary, such as a legacy decision-mode one, is not checked).
    "Row k-1" is the previous row kept: after a skipped row the next sample carries the
    end-of-step values of the row before the gap.
    A sample's collision is that of the step before it (amr_sim: any substep of that step),
    its keepout the robot centre at the step's end; sample 0 has 0 for both."""
    meta, header, rows = _read_meta_csv(path)
    missing = [c for c in wire.AMR_BASE_COLUMNS if c not in header]
    if missing:
        raise ValueError("%s: not an amr_sim run CSV: missing columns %s" % (path, missing))
    have_gate = [c for c in wire.AMR_GATE_COLUMNS if c in header]
    if have_gate and len(have_gate) != len(wire.AMR_GATE_COLUMNS):
        raise ValueError("%s: some gate columns but not all (%s)" % (path, have_gate))
    gate = bool(have_gate)
    if meta.get("actuation") == "gate" and not gate:
        raise ValueError("%s: the meta says actuation gate but the header has no gate columns"
                         % path)
    scenario = _scenario(meta, path)
    window = _attack_window(meta, scenario, path)
    col = {name: i for i, name in enumerate(header)}
    samples = []
    end = dict(UNKNOWN_END)             # the end-of-step values of the previous row kept
    n_rows = skipped = 0
    for fields in rows:
        n_rows += 1
        if len(fields) != len(header):
            skipped += 1
            continue

        def get(name, _f=fields):
            return _f[col[name]]

        try:
            t = _num(get("t"))
            start = {"t": t, "x": _num(get("x")), "y": _num(get("y")),
                     "th": _heading(_num(get("theta"))), "v_robot": _num(get("v")),
                     "people": _people(get), "goal": [_num(get("goal_x")), _num(get("goal_y"))],
                     "range": _num(get("range_m")), "nearest": _num(get("nearest_m"))}
            row_end = {"dec": get("decision"), "reason": get("reason"),
                       "collision": _int(get("collision"), 0, 1),
                       "keepout": _int(get("in_keepout"), 0, 1)}
            if gate:
                row_end.update({"gate": _int(get("gate_state"), -1, 1),
                                "out": _int(get("gate_out_reason"), -1, 255),
                                "latch": _int(get("gate_latch_reason"), -1, 255), "fresh": -1})
            else:
                row_end.update({"gate": -1, "out": -1, "latch": -1, "fresh": -1})
        except ValueError:
            skipped += 1
            continue
        if samples and t <= samples[-1]["t"]:
            skipped += 1
            continue
        if gate:
            dec, reason = end["dec"], end["reason"]
        else:                           # decision mode: the step's own decision, at its start
            dec, reason = row_end["dec"], row_end["reason"]
        samples.append({"t": t, "x": start["x"], "y": start["y"], "th": start["th"],
                        "v_robot": start["v_robot"], "people": start["people"],
                        "goal": start["goal"], "gate": end["gate"], "out": end["out"],
                        "latch": end["latch"], "fresh": end["fresh"], "dec": dec,
                        "reason": reason, "range": start["range"], "nearest": start["nearest"],
                        "attack": _in_window(window, t), "collision": end["collision"],
                        "keepout": end["keepout"], "scenario": scenario})
        end = row_end
    summary = meta.get("summary")
    steps = summary.get("steps") if isinstance(summary, dict) else None
    if isinstance(steps, int) and not isinstance(steps, bool) and (n_rows != steps or skipped):
        raise ValueError("%s: %d data rows (%d skipped), but its meta's summary counts %d steps: "
                         "a truncated or damaged copy (the file is written once, at the end of "
                         "the run, one row per step)" % (path, n_rows, skipped, steps))
    if not samples:
        raise ValueError("%s: no usable data row (%d rows, %d skipped)" % (path, n_rows, skipped))
    return Track(path, "run_csv", scenario, samples, meta=meta,
                 counters={"rows": n_rows, "skipped": skipped})


def read_state100(path: str) -> Track:
    """The runner's <scenario>_state100.csv: one sample per tick at t = t_sim (yaw -> th,
    v -> v_robot, gate_state/gate_out/gate_latch/gate_fresh -> gate/out/latch/fresh,
    decision -> dec, range_m -> range, nearest_m -> nearest; attack from the meta's scenario and
    wire.ATTACK_WINDOW_S). Every column holds for its row's t_sim (the 20 ms models' hold after
    an even tick included); lag_ms and cpu_ms are never read.

    attack is evaluated at the start of the tick's step ((k // 10) * 0.1 s), as an RGS1 record's
    attack is planner.attack(k_step * DT). A row whose t_sim is not (k + 1) * 0.01 is skipped
    (counted). ValueError without the '# meta ' line, a known scenario or the columns used."""
    meta, header, rows = _read_meta_csv(path)
    missing = [c for c in STATE100_USED if c not in header]
    if missing:
        raise ValueError("%s: not a state100.csv: missing columns %s" % (path, missing))
    scenario = _scenario(meta, path)
    window = None if scenario == "none" else tuple(wire.ATTACK_WINDOW_S)
    col = {name: i for i, name in enumerate(header)}
    samples = []
    n_rows = skipped = 0
    for fields in rows:
        n_rows += 1
        if len(fields) != len(header):
            skipped += 1
            continue

        def get(name, _f=fields):
            return _f[col[name]]

        try:
            k = _int(get("k"), 0, wire.MAX_SAFE_INT)
            t = _num(get("t_sim"))
            if abs(t - (k + 1) * wire.TICK_S) > _TICK_EPS:
                raise ValueError("t_sim %r is not tick %d's" % (t, k))
            step_start = (k // wire.STEP_TICKS) * wire.STEP_S
            sample = {"t": t, "x": _num(get("x")), "y": _num(get("y")),
                      "th": _heading(_num(get("yaw"))), "v_robot": _num(get("v")),
                      "people": _people(get), "goal": [_num(get("goal_x")), _num(get("goal_y"))],
                      "gate": _int(get("gate_state"), -1, 1),
                      "out": _int(get("gate_out"), -1, 255),
                      "latch": _int(get("gate_latch"), -1, 255),
                      "fresh": _int(get("gate_fresh"), -1, 255),
                      "dec": get("decision"), "reason": get("reason"),
                      "range": _num(get("range_m")), "nearest": _num(get("nearest_m")),
                      "attack": _in_window(window, step_start),
                      "collision": _int(get("collision"), 0, 1),
                      "keepout": _int(get("keepout"), 0, 1), "scenario": scenario}
        except ValueError:
            skipped += 1
            continue
        if samples and t <= samples[-1]["t"]:
            skipped += 1
            continue
        samples.append(sample)
    if not samples:
        raise ValueError("%s: no usable data row (%d rows, %d skipped)" % (path, n_rows, skipped))
    return Track(path, "state100", scenario, samples, meta=meta,
                 counters={"rows": n_rows, "skipped": skipped})


def read_state50(path: str) -> list[Track]:
    """The mirror's state50.jsonl: each line wire.rgs1_decode()d (canonical); invalid lines are
    skipped and counted; one Track per run id, in first-appearance order; samples are the
    records (every RGS1 key kept), sorted by t; duplicate (run, seq) lines are dropped.

    Counting: an invalid line (or a blank one) belongs to the run of the latest valid line
    before it (to the first run when it comes first); a track's "rows" counts its lines and
    "skipped" its invalid lines, duplicates and records of a t it already has (the first kept).
    The track's scenario is its first record's. ValueError when no line is a valid record."""
    runs = {}                           # run id -> {"records", "seqs", "rows", "skipped"}
    order = []
    current = None
    pending = 0                         # invalid lines before the first valid one
    n_lines = 0
    with open(path, "rb") as f:
        for raw in f:
            n_lines += 1
            current, pending = _state50_line(raw[:-1] if raw.endswith(b"\n") else raw, runs,
                                             order, current, pending)
    if not order:
        raise ValueError("%s: no valid RGS1 record (%d lines)" % (path, n_lines))
    tracks = []
    for run in order:
        entry = runs[run]
        samples = []
        for rec in sorted(entry["records"], key=lambda r: (r["t"], r["seq"])):
            if samples and rec["t"] == samples[-1]["t"]:
                entry["skipped"] += 1
                continue
            samples.append(rec)
        tracks.append(Track(path, "state50", samples[0]["scenario"], samples, meta={}, run=run,
                            counters={"rows": entry["rows"], "skipped": entry["skipped"]}))
    return tracks


def _state50_line(line, runs, order, current, pending):
    """One state50.jsonl line (without its newline) into `runs` (run id -> {"records", "seqs",
    "rows", "skipped"}) and `order`; returns the new (current entry, pending invalid lines)."""
    try:
        rec = wire.rgs1_decode(line)
    except (wire.WireError, TypeError):
        if current is None:
            return current, pending + 1
        current["rows"] += 1
        current["skipped"] += 1
        return current, pending
    run = rec["run"]
    entry = runs.get(run)
    if entry is None:
        entry = runs[run] = {"records": [], "seqs": set(), "rows": 0, "skipped": 0}
        order.append(run)
        entry["rows"] += pending
        entry["skipped"] += pending
        pending = 0
    entry["rows"] += 1
    if rec["seq"] in entry["seqs"]:
        entry["skipped"] += 1
    else:
        entry["seqs"].add(rec["seq"])
        entry["records"].append(rec)
    return entry, pending


def read_any(path: str, kind: str = "auto") -> list[Track]:
    """detect_kind (kind "auto") and the matching reader; always a list of Tracks.
    ValueError for an unknown kind; OSError when the file cannot be read."""
    if kind == "auto":
        kind = detect_kind(path)
    if kind == "run_csv":
        return [read_run_csv(path)]
    if kind == "state100":
        return [read_state100(path)]
    if kind == "state50":
        return read_state50(path)
    raise ValueError("unknown log kind %r (auto or one of %s)" % (kind, ", ".join(KINDS)))
