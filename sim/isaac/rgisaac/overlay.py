"""HUD overlay: burns the labels, the HUD (sim time, the guard's decision and reason, the gate
state) into a clip with ffmpeg's drawtext filter, every value read from the run's own log, so
every number on screen comes from our logs and the 3D half of the kill -9 shot can be aligned on
the kill line (t >= 20.0) with the console (phase P).

tests/test_overlay.py: every number comes from the log; the labels are present; sim t is burned
in; a --segment picks only that segment's frames; frames whose sim_t is nan carry the labels
only; a clip cannot get labels its log or take contradicts.

Runs: any host with python3 and an ffmpeg whose filter list has drawtext (an ffmpeg built with
libfreetype): the GPU VM's host (Ubuntu's ffmpeg), or a Mac whose ffmpeg lists it
(`ffmpeg -hide_banner -filters | grep drawtext`). Mac-testable: yes (the filter script and the
command; ffmpeg itself is not run in tests).
Imports: the standard library, `from . import wire, replay_data`; cli inside main() and
rg_bridge's gate name tables inside gate_text() (amr_sim's status-line names, never copied).
Never numpy or an Isaac module.
Command line: cli.parse_overlay (OVERLAY_FLAGS); run from the tree root as
    PYTHONPATH=sim/isaac:sim:bridge python3 -m rgisaac.overlay RUN_LOG --video IN.mp4 \\
        --source l1-physx --out OUT.mp4 [--frames frames.csv [--segment LABEL]] [--offline] \\
        [--dry-run]
RUN_LOG: any log replay_data reads: a gate CSV (the runner's <scenario>_run.csv, amr_sim's L0 or
evidence CSV), a state100.csv, or a mirror's state50.jsonl (several runs: --segment names the
run id, as the mirror's frames.csv does).
Frame mapping: frame n -> sim time from frames.csv (every kind: grab, repeat and hold rows give
the sim time of the image shown; a nan sim_t, e.g. the warm-up image before a segment's first
grab, gets the labels only), or n / wire.VIDEO_RATE without --frames (frames 0 .. the log's end).
With --segment, only the rows of that segment are used and the output is cut to their frame
range (which must be contiguous). A frame whose sim time lies outside the log's span is refused
(exit 2): the log does not belong to that segment.
Text rules: only the labels of wire.labels_for and values read from the log: "t=<sim t, floored
to 0.1 s>" (so t=20.0 first shows at the kill line), "decision <dec>/<reason>" (the guard's
latest decision, observed; "decision -" while the gate is latched, see decision_text), "gate
<amr_sim's status-line gate text>" (LIVE <out>, LATCHED <latch reason> or none), with
replay_data's timing rule for a gate CSV's end-of-step columns; no timing values of any process,
no performance figures.
Label checks before anything is written (exit 2): a log whose RGM1 source (the CSV meta's
motor_source) is a loopback address takes only --source fake or mock; a runner log's own isaac
labels must be those of --source; a take of the runner's --world 2d (the network check, no 3D
scene) never takes l1-physx or l1-legacy; a runner state100.csv, whose meta names neither the
RGM1 source nor the labels (wire.STATE100_META_KEYS), is checked with its take's
<scenario>_summary.json next to it (log_meta), and without that summary takes only fake or mock
(the operator is told to give the take's <scenario>_run.csv); with --frames, the take's
meta.json next to it must agree (the mirror's labels, and with --source l0 a segment whose
sender is a loopback address is refused, every segment's sender being checked without
--segment; the replay's labels with --offline; the runner's batch label_source of a bNN
segment, or of every batch without one).
Outputs: --out (never overwritten: exit 9 when it exists) and the filter script next to it,
<out without extension>.hud.txt (mode "x"; written for --dry-run too, so the printed command
runs as it is). Exit codes: 0; 1 ffmpeg failed; 2 usage, a refused label or segment, or a frame
outside the log; 9 setup (an unreadable input, --out or the script exists, no ffmpeg or no
drawtext in it, rg_bridge not importable).
"""
from __future__ import annotations

import csv
import json
import math
import os
import shlex
import subprocess
import sys

from . import replay_data, wire

# Layout (pixels; the same at 720p and 1080p): the HUD top left, the labels at the bottom left.
HUD_X, HUD_Y, HUD_STEP, HUD_SIZE = 24, 24, 40, 30
LABEL_X, LABEL_BOTTOM, LABEL_STEP, LABEL_SIZE = 24, 20, 30, 22
LABEL_WRAP = 70                 # characters per label line (split at spaces, text unchanged)
BOX = "box=1:boxcolor=black@0.55:boxborderw=6"
FONT_COLOUR = "white"
SCRIPT_SUFFIX = ".hud.txt"
FFMPEG = "ffmpeg"
_T_EPS = 1e-6                   # tolerance of the checks of the frames' sim times (s)
_LEVEL1 = "\\':"                # drawtext option value: escaped with a backslash
_LEVEL2 = "\\'[],;"             # filtergraph description: escaped with a backslash


def _note(msg: str) -> None:
    try:
        sys.stderr.write("overlay: %s\n" % msg)
        sys.stderr.flush()
    except Exception:           # noqa: BLE001 - stderr itself is gone: nothing could carry it
        pass


# --------------------------------------------------------------------------- HUD text
def t_text(t: float) -> str:
    """'t=<sim t floored to 0.1 s>': 't=20.0' first shows at t >= 20.0 (the kill line)."""
    tenths = math.floor(float(t) * 10.0 + 1e-6)
    return "t=%d.%d" % (tenths // 10, tenths % 10)


def gate_latched(sample: dict) -> bool:
    """True when the sample's gate is LATCHED (amr_sim's gate_state 0; 1 is LIVE, -1 none)."""
    gate = sample.get("gate", -1)
    return gate is not None and gate >= 0 and gate != 1


def gate_text(sample: dict) -> str:
    """amr_sim's status-line gate text of a sample: "gate none" before the first RGM1, "gate LIVE
    <out name>", or "gate LATCHED <latch name>" (rg_bridge's name tables)."""
    import rg_bridge as rg          # the name tables are imported, never copied
    gate = sample.get("gate", -1)
    if gate is None or gate < 0:
        return "gate none"
    if gate == 1:
        out = sample.get("out", -1)
        return "gate LIVE %s" % rg.OUT_NAMES.get(out, "OUT_%s" % out)
    latch = sample.get("latch", -1)
    return "gate LATCHED %s" % rg.LATCH_NAMES.get(latch, "LATCH_%s" % latch)


def decision_text(sample: dict) -> str:
    """The decision line of a sample: "decision <dec>/<reason>" (the guard's latest decision,
    observed), or "decision -" while the gate is latched. A latched gate passes no command
    whatever the guard decides, and the log's decision column holds the latest decision
    observed: at the start latch the guard's first, after a kill -9 the dead guard's until the
    new guard's first decision. "decision ACCEPT/OK" next to "gate LATCHED CLOSE_ABRUPT" would
    read as an accepted motion while the gate holds the robot."""
    if gate_latched(sample):
        return "decision -"
    return "decision %s/%s" % (sample.get("dec", "NONE"), sample.get("reason", "-"))


def hud_lines(sample: dict | None, labels: tuple[str, ...]) -> list[str]:
    """The HUD text of one frame from a scene state (replay_data sample, its "t" the frame's sim
    time): "t=<sim t floored to 0.1 s>", the decision badge (decision_text: "decision
    <dec>/<reason>", "decision -" while the gate is latched), the gate "gate LIVE PASS" / "gate
    LATCHED <latch name>" / "gate none", then the labels. sample None (a frame whose sim time is
    unknown): the labels only."""
    if sample is None:
        return list(labels)
    return [t_text(sample["t"]), decision_text(sample), gate_text(sample)] + list(labels)


def wrap_label(label: str, width: int = LABEL_WRAP) -> list[str]:
    """A label as lines of at most `width` characters, split at spaces (a longer word stays
    whole); " ".join(lines) == label."""
    lines, cur = [], ""
    for word in label.split(" "):
        if cur and len(cur) + 1 + len(word) > width:
            lines.append(cur)
            cur = word
        else:
            cur = word if not cur else cur + " " + word
    lines.append(cur)
    return lines


# --------------------------------------------------------------------------- inputs
def read_frames(path: str, segment: str | None = None) -> list[tuple[int, float | None]]:
    """frames.csv (wire.FRAMES_COLUMNS) as [(frame, sim_t or None for nan)], in file order; with
    `segment`, that segment's rows only. wire.ExitError: EXIT_SETUP when the file cannot be read
    or is not a frames.csv; EXIT_USAGE when `segment` has no row, or its rows are not one
    contiguous frame range (a cut would take other segments' frames), or, without `segment`,
    when the file holds more than one segment (one log cannot belong to all of them)."""
    try:
        with open(path, newline="", encoding="ascii") as f:
            rows = list(csv.reader(f))
    except (OSError, UnicodeDecodeError) as e:
        raise wire.ExitError(wire.EXIT_SETUP, "--frames %s cannot be read: %s"
                             % (path, e)) from None
    if not rows or tuple(rows[0]) != wire.FRAMES_COLUMNS:
        raise wire.ExitError(wire.EXIT_SETUP, "--frames %s is not a frames.csv (header %s)"
                             % (path, ",".join(wire.FRAMES_COLUMNS)))
    out, seen, labels = [], set(), []
    for i, row in enumerate(rows[1:], 2):
        if not row:
            continue
        try:
            if len(row) != len(wire.FRAMES_COLUMNS):
                raise ValueError("%d fields" % len(row))
            frame = int(row[0])
            sim_t = float(row[2])
            if frame < 0 or frame in seen or row[1] not in wire.FRAME_KINDS:
                raise ValueError("frame %r kind %r" % (row[0], row[1]))
        except ValueError as e:
            raise wire.ExitError(wire.EXIT_SETUP, "--frames %s line %d: %s"
                                 % (path, i, e)) from None
        seen.add(frame)
        if row[3] != "-" and row[3] not in labels:
            labels.append(row[3])
        if segment is not None and row[3] != segment:
            continue
        out.append((frame, sim_t if math.isfinite(sim_t) else None))
    if segment is None and len(labels) > 1:
        raise wire.ExitError(wire.EXIT_USAGE, "--frames %s holds %d segments (%s): give --segment"
                             % (path, len(labels), ", ".join(labels[:6])
                                + (", ..." if len(labels) > 6 else "")))
    if segment is not None:
        if not out:
            raise wire.ExitError(wire.EXIT_USAGE, "--segment %s: no frame of %s belongs to it"
                                 % (segment, path))
        frames = [f for f, _t in out]
        if frames != list(range(frames[0], frames[0] + len(frames))):
            raise wire.ExitError(wire.EXIT_USAGE, "--segment %s: its frames in %s are not one "
                                 "contiguous range" % (segment, path))
    return out


def load_track(path: str, segment: str | None = None) -> replay_data.Track:
    """The log's track (replay_data.read_any). A log of several runs (state50.jsonl) needs a
    segment that names one of its run ids. A segment label "bNN.T.<scenario>" (runner) or
    "iN.<scenario>" (replay) must name the log's scenario. wire.ExitError: EXIT_SETUP for a log
    that cannot be read, EXIT_USAGE for a segment that does not fit it."""
    try:
        tracks = replay_data.read_any(path)
    except (OSError, ValueError) as e:
        raise wire.ExitError(wire.EXIT_SETUP, "RUN_LOG %s cannot be read: %s" % (path, e)) from None
    if len(tracks) > 1:
        runs = [t.run for t in tracks]
        if segment is None or not segment.isdecimal() or int(segment) not in runs:
            raise wire.ExitError(wire.EXIT_USAGE, "RUN_LOG %s holds %d runs (%s): give --frames "
                                 "and --segment <run id>" % (path, len(tracks),
                                                             ", ".join(map(str, runs))))
        track = tracks[runs.index(int(segment))]
    else:
        track = tracks[0]
        if (segment is not None and segment.isdecimal() and track.run is not None
                and int(segment) != track.run):
            raise wire.ExitError(wire.EXIT_USAGE, "--segment %s is not the run of %s (%s)"
                                 % (segment, path, track.run))
    if segment is not None and "." in segment:
        scenario = segment.rsplit(".", 1)[1]
        if scenario in wire.SCENARIOS and scenario != track.scenario:
            raise wire.ExitError(wire.EXIT_USAGE, "--segment %s is scenario %s, but %s is "
                                 "scenario %s" % (segment, scenario, path, track.scenario))
    return track


def frame_times(track: replay_data.Track, frames_csv: str | None = None,
                segment: str | None = None, rate: int = wire.VIDEO_RATE):
    """[(frame, sim_t or None)]: frames.csv's rows (only `segment`'s), or frames 0 .. the log's
    end at n / rate. wire.ExitError(EXIT_USAGE) for a frame whose sim time lies outside the
    log's span [t0, t1 + one step] (the log does not belong to those frames)."""
    if frames_csv is None:
        if segment is not None:
            raise wire.ExitError(wire.EXIT_USAGE, "--segment needs --frames")
        n_last = int(math.floor(track.t1 * rate + _T_EPS))
        return [(n, round(n / rate, 6)) for n in range(n_last + 1)]
    rows = read_frames(frames_csv, segment)
    lo, hi = track.t0 - _T_EPS, track.t1 + wire.STEP_S + _T_EPS
    for frame, sim_t in rows:
        if sim_t is not None and not lo <= sim_t <= hi:
            raise wire.ExitError(wire.EXIT_USAGE, "frame %d of %s is at sim t %g, outside the "
                                 "log %s (%g .. %g s): the log does not belong to these frames"
                                 % (frame, frames_csv, sim_t, track.path, track.t0, track.t1))
    return rows


def frame_hud(track: replay_data.Track, rows, labels: tuple[str, ...]) -> list[tuple[int, list]]:
    """[(frame, hud_lines)] of every row: the sample of the log at the frame's sim time (replay_data
    Track.at: positions interpolated, every other value held from the sample at or before it)
    with "t" set to the frame's own sim time; None sim time: the labels only."""
    out = []
    for frame, sim_t in rows:
        if sim_t is None:
            out.append((frame, hud_lines(None, labels)))
            continue
        sample = track.at(sim_t)
        sample["t"] = sim_t
        out.append((frame, hud_lines(sample, labels)))
    return out


# --------------------------------------------------------------------------- the filter script
def escape_text(text: str) -> str:
    """A drawtext text value escaped for a filtergraph script: first the option value's level
    (\\ ' :), then the filtergraph's (\\ ' [ ] , ;), each with a backslash (FFmpeg's filtergraph
    escaping rules)."""
    level1 = "".join("\\" + c if c in _LEVEL1 else c for c in text)
    return "".join("\\" + c if c in _LEVEL2 else c for c in level1)


def drawtext(text: str, x: int, y: str, size: int, enable: tuple[int, int] | None = None) -> str:
    """One drawtext filter (expansion off, so '%' stays literal); enable (a, b): only on frames
    a..b of the filter's input."""
    parts = ["drawtext=text=%s" % escape_text(text), "expansion=none", "x=%d" % x, "y=%s" % y,
             "fontsize=%d" % size, "fontcolor=%s" % FONT_COLOUR, BOX]
    if enable is not None:
        parts.append("enable='between(n,%d,%d)'" % enable)
    return ":".join(parts)


def _runs(per_frame, slot):
    """[(text, first, last)]: consecutive frames whose line `slot` is the same text, merged."""
    out = []
    for frame, lines in per_frame:
        text = lines[slot] if slot < len(lines) else None
        if out and text is not None and out[-1][0] == text and out[-1][2] == frame - 1:
            out[-1] = (text, out[-1][1], frame)
        elif text is not None:
            out.append((text, frame, frame))
    return out


def build_script(per_frame, labels: tuple[str, ...], frame_range=None) -> str:
    """The filtergraph script: one drawtext per run of equal text of each HUD line (enabled on
    its frames), one per label line (every frame), then, with frame_range (first, last), the
    cut: trim=start_frame=first:end_frame=last + 1 and setpts=PTS-STARTPTS. One filter per
    line, joined by commas."""
    dynamic = [lines[:len(lines) - len(labels)] if len(lines) > len(labels) else []
               for _f, lines in per_frame]
    slots = max((len(d) for d in dynamic), default=0)
    stripped = [(frame, d) for (frame, _l), d in zip(per_frame, dynamic)]
    filters = []
    for slot in range(slots):
        for text, first, last in _runs(stripped, slot):
            filters.append(drawtext(text, HUD_X, str(HUD_Y + slot * HUD_STEP), HUD_SIZE,
                                    (first, last)))
    label_lines = [line for label in labels for line in wrap_label(label)]
    for i, line in enumerate(label_lines):
        from_bottom = len(label_lines) - i
        filters.append(drawtext(line, LABEL_X, "h-%d" % (LABEL_BOTTOM + from_bottom * LABEL_STEP),
                                LABEL_SIZE))
    if frame_range is not None:
        first, last = frame_range
        filters.append("trim=start_frame=%d:end_frame=%d" % (first, last + 1))
        filters.append("setpts=PTS-STARTPTS")
    if not filters:
        filters.append("null")
    return ",\n".join(filters) + "\n"


def plan(csv_path: str, *, labels: tuple[str, ...], frames_csv: str | None = None,
         segment: str | None = None, rate: int = wire.VIDEO_RATE):
    """(script text, frame_range or None, track, rows) of one overlay: frame_range is the
    segment's (first, last) frame with --segment, else None."""
    track = load_track(csv_path, segment)
    rows = frame_times(track, frames_csv, segment, rate)
    frame_range = (rows[0][0], rows[-1][0]) if segment is not None else None
    script = build_script(frame_hud(track, rows, labels), labels, frame_range)
    return script, frame_range, track, rows


def filter_script(csv_path: str, *, labels: tuple[str, ...], frames_csv: str | None = None,
                  segment: str | None = None, rate: int = wire.VIDEO_RATE) -> str:
    """An ffmpeg filtergraph script (drawtext with enable='between(n,a,b)' ranges) that burns the
    HUD of every frame into the video, frame n mapped to sim time by frames.csv (only `segment`'s
    rows when given, and then cut to their frames with trim) or by n / rate."""
    return plan(csv_path, labels=labels, frames_csv=frames_csv, segment=segment, rate=rate)[0]


def ffmpeg_command(video: str, script_path: str, out: str, *,
                   frame_range: tuple[int, int] | None = None) -> list[str]:
    """The ffmpeg argv that applies the filter script (libx264, -crf 18, yuv420p, +faststart; -n:
    never overwrite); frame_range (first, last) adds -frames:v last - first + 1, which ends the
    run at the segment's last frame (the script's trim cuts the output to that range).
    -filter_script:v is understood by Ubuntu 24.04's ffmpeg and by later ones (which call it
    deprecated in favour of -/filter)."""
    argv = [FFMPEG, "-nostdin", "-hide_banner", "-n", "-i", video, "-filter_script:v", script_path,
            "-map", "0:v:0", "-an"]
    if frame_range is not None:
        first, last = frame_range
        argv += ["-frames:v", str(last - first + 1)]
    return argv + ["-c:v", "libx264", "-crf", "18", "-pix_fmt", "yuv420p", "-movflags",
                   "+faststart", out]


# --------------------------------------------------------------------------- label checks
def _segment_batch(segment: str | None) -> int | None:
    """The batch number of a runner segment label "bNN.T.<scenario>", else None."""
    if not segment or not segment.startswith("b"):
        return None
    head = segment[1:].split(".", 1)[0]
    return int(head) if head.isdecimal() else None


def _take_file_name(track_meta: dict, kind: str) -> str:
    """'<scenario>_run.csv' or '<scenario>_summary.json' of the meta's scenario (wire.take_file),
    with the placeholder <scenario> for a meta without a known one."""
    scenario = track_meta.get("scenario")
    if scenario in wire.SCENARIOS:
        return wire.take_file(scenario, kind)
    return "<scenario>" + wire.TAKE_FILE_SUFFIX[kind]


def log_meta(track: replay_data.Track) -> dict:
    """The meta object label_problems reads for RUN_LOG: the log's own '# meta' object. A runner
    state100.csv's meta names neither the RGM1 source nor the labels (wire.STATE100_META_KEYS):
    for one, a copy that adds the "motor_source" and the "summary" of its take summary,
    <scenario>_summary.json in the same directory (as the runner writes them; the summary a
    run.csv's meta carries), when that file is a JSON object whose isaac block has the labels and
    names the state100's batch_id and take. Otherwise the copy has neither (noted when the file
    is there), and label_problems accepts only fake and mock for the log."""
    if track.kind != "state100":
        return track.meta
    meta = dict(track.meta)
    path = os.path.join(os.path.dirname(os.path.abspath(track.path)),
                        wire.take_file(track.scenario, "summary"))
    if not os.path.isfile(path):
        return meta
    try:
        with open(path, encoding="utf-8") as f:
            summary = json.load(f)
    except (OSError, ValueError) as e:
        _note("%s cannot be read (%s): not used" % (path, e))
        return meta
    isaac = summary.get("isaac") if isinstance(summary, dict) else None
    if not isinstance(isaac, dict) or not isinstance(isaac.get("labels"), list):
        _note("%s holds no take summary with an isaac block and its labels: not used" % path)
        return meta
    if any(isaac.get(k) != meta.get(k) for k in ("batch_id", "take")):
        _note("%s is the summary of batch_id %s take %s, not of %s (batch_id %s take %s): not used"
              % (path, isaac.get("batch_id"), isaac.get("take"), track.path,
                 meta.get("batch_id"), meta.get("take")))
        return meta
    meta["motor_source"] = summary.get("motor_source")
    meta["summary"] = summary
    return meta


def label_problems(source: str, offline: bool, track_meta: dict, take_meta: dict | None,
                   segment: str | None = None, kind: str | None = None) -> list[str]:
    """Why --source (and --offline) contradict the log or its take; [] when they agree. Pure.
    track_meta: the log's '# meta' object ({} for state50; for a state100.csv, log_meta's);
    take_meta: the meta.json next to --frames, or None; kind: the log's replay_data kind (a
    "state100" log whose track_meta has no summary with the labels takes only fake and mock)."""
    problems = []
    live = list(wire.labels_for(source))
    motor = track_meta.get("motor_source")
    if isinstance(motor, str) and source not in ("fake", "mock"):
        try:
            if wire.is_loopback_ip(motor):
                problems.append("the log's RGM1 source is %s, a loopback address: a fake gate on "
                                "the same host, so --source fake" % motor)
        except ValueError:
            pass
    summary = track_meta.get("summary")
    isaac = summary.get("isaac") if isinstance(summary, dict) else None
    own = isaac.get("labels") if isinstance(isaac, dict) else None
    if isinstance(own, list) and own != live:
        problems.append("the log's own labels are %s, not those of --source %s"
                        % (json.dumps(own), source))
    # The runner labels a --world 2d batch by its plant model like any other (l1-legacy), but such
    # a take has no 3D scene: a state100.csv's meta says so as "world", a run.csv's in its isaac
    # block (a run.csv's top-level "world" is read too, but it is amr_sim's [width, height], a
    # list, so it never equals "2d").
    if source in ("l1-physx", "l1-legacy") and (
            track_meta.get("world") == "2d"
            or (isinstance(isaac, dict) and isaac.get("world") == "2d")):
        problems.append("the take ran with --world 2d (the network check, no 3D scene in the "
                        "loop): the labels of --source %s name the 3D scene" % source)
    if kind == "state100" and not isinstance(own, list) and source not in ("fake", "mock"):
        problems.append("RUN_LOG is a state100.csv, whose meta names neither the RGM1 source nor "
                        "the labels, and no usable %s of its take is next to it: give the take's "
                        "%s instead" % (_take_file_name(track_meta, "summary"),
                                        _take_file_name(track_meta, "run")))
    if not isinstance(take_meta, dict):
        return problems
    tool = take_meta.get("tool")
    if tool == "rg_isaac_mirror.py":
        if take_meta.get("labels") != live:
            problems.append("the mirror take's labels are %s, not those of --source %s"
                            % (json.dumps(take_meta.get("labels")), source))
        if source == "l0":              # the --segment's run, or every run without --segment
            for seg in take_meta.get("segments") or []:
                if not isinstance(seg, dict):
                    continue
                sender = seg.get("sender")
                if (segment is not None and seg.get("segment") != segment) \
                        or not isinstance(sender, str):
                    continue
                try:
                    if wire.is_loopback_ip(sender.rpartition(":")[0]):
                        problems.append("segment %s came from %s, a loopback address: a bring-up "
                                        "test on the mirror's host, so --source fake"
                                        % (seg.get("segment"), sender))
                except ValueError:
                    pass
    elif tool == "rg_isaac_replay.py":
        if not offline:
            problems.append("a replay take is rendered afterwards: add --offline")
        elif take_meta.get("labels") != list(wire.labels_for(source, True)):
            problems.append("the replay take's labels are %s, not those of --source %s"
                            % (json.dumps(take_meta.get("labels")), source))
    elif tool == "rg_isaac_run.py":     # the bNN segment's batch, or every batch without one
        n = _segment_batch(segment)
        for b in take_meta.get("batches") or []:
            if not isinstance(b, dict) or (n is not None and b.get("n") != n):
                continue
            if b.get("label_source") not in (None, source):
                problems.append("batch %s of the runner take is labelled %s, not %s"
                                % (b.get("n"), b.get("label_source"), source))
    return problems


def _take_meta(frames_csv: str | None):
    """The meta.json next to --frames (a dict), or None when there is none or it is unreadable
    (noted)."""
    if frames_csv is None:
        return None
    path = os.path.join(os.path.dirname(os.path.abspath(frames_csv)), wire.FILE_META)
    if not os.path.isfile(path):
        _note("no %s next to %s: the take's labels are not checked" % (wire.FILE_META, frames_csv))
        return None
    try:
        with open(path, encoding="utf-8") as f:
            meta = json.load(f)
    except (OSError, ValueError) as e:
        _note("%s cannot be read (%s): the take's labels are not checked" % (path, e))
        return None
    return meta if isinstance(meta, dict) else None


def script_path_for(out: str) -> str:
    """The filter script next to --out: <out without extension>.hud.txt."""
    return os.path.splitext(out)[0] + SCRIPT_SUFFIX


def has_drawtext(ffmpeg: str = FFMPEG) -> bool:
    """True when `ffmpeg -hide_banner -filters` lists drawtext. wire.ExitError(EXIT_SETUP) when
    ffmpeg cannot be run."""
    try:
        r = subprocess.run([ffmpeg, "-hide_banner", "-filters"], stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, universal_newlines=True, timeout=60)
    except (OSError, subprocess.SubprocessError) as e:
        raise wire.ExitError(wire.EXIT_SETUP, "cannot run %s: %s" % (ffmpeg, e)) from None
    return any(line.split()[1:2] == ["drawtext"] for line in r.stdout.splitlines())


# --------------------------------------------------------------------------- main
def main(argv: list[str] | None = None) -> int:
    """cli.parse_overlay, the label checks, the drawtext check of ffmpeg (not for --dry-run),
    write the filter script next to --out, run ffmpeg (or print it with --dry-run). Returns a
    wire exit code; nothing is written when a check refuses."""
    from . import cli
    try:
        a = cli.parse_overlay(argv)
    except SystemExit as e:
        if e.code is None:
            return wire.EXIT_OK
        return e.code if isinstance(e.code, int) and not isinstance(e.code, bool) \
            else wire.EXIT_USAGE
    try:
        if os.path.lexists(a.out):
            raise wire.ExitError(wire.EXIT_SETUP, "--out %s exists: never overwritten" % a.out)
        try:
            import rg_bridge  # noqa: F401  (gate_text's name tables)
        except ImportError as e:
            raise wire.ExitError(wire.EXIT_SETUP, "cannot import rg_bridge (run with "
                                 "PYTHONPATH=sim/isaac:sim:bridge from the tree root): %s"
                                 % e) from None
        script, frame_range, track, rows = plan(a.csv, labels=a.labels, frames_csv=a.frames,
                                                segment=a.segment)
        problems = label_problems(a.source, a.offline, log_meta(track), _take_meta(a.frames),
                                  a.segment, track.kind)
        if problems:
            raise wire.ExitError(wire.EXIT_USAGE, "refused, the labels would not fit this clip: "
                                 + "; ".join(problems))
        if not a.dry_run and not has_drawtext():
            raise wire.ExitError(wire.EXIT_SETUP, "this ffmpeg has no drawtext filter (built "
                                 "without libfreetype): run the overlay on the GPU VM's host, "
                                 "or with an ffmpeg whose filter list has drawtext")
        script_path = script_path_for(a.out)
        try:
            with open(script_path, "x", encoding="utf-8") as f:
                f.write(script)
        except FileExistsError:
            raise wire.ExitError(wire.EXIT_SETUP, "%s exists: remove it, or give another --out "
                                 "(never overwritten)" % script_path) from None
        except OSError as e:
            raise wire.ExitError(wire.EXIT_SETUP, "cannot write %s: %s"
                                 % (script_path, e)) from None
        cmd = ffmpeg_command(a.video, script_path, a.out, frame_range=frame_range)
        timed = [t for _f, t in rows if t is not None]
        _note("%d frames%s, sim t %s .. %s, labels %s; filter script %s"
              % (len(rows), " (segment %s, frames %d..%d)" % ((a.segment,) + frame_range)
                 if frame_range else "", t_text(timed[0]) if timed else "-",
                 t_text(timed[-1]) if timed else "-", a.source, script_path))
        if a.dry_run:
            print(" ".join(shlex.quote(x) for x in cmd))
            return wire.EXIT_OK
        try:
            rc = subprocess.run(cmd).returncode
        except OSError as e:
            raise wire.ExitError(wire.EXIT_SETUP, "cannot run %s: %s" % (FFMPEG, e)) from None
        if rc != 0:
            _note("ffmpeg exited %d (exit %d)" % (rc, wire.EXIT_ERROR))
            return wire.EXIT_ERROR
        return wire.EXIT_OK
    except wire.ExitError as e:
        _note("%s (exit %d)" % (e, e.code))
        return e.code


if __name__ == "__main__":
    sys.exit(main())
