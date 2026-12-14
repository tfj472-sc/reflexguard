"""Tests of rgisaac/overlay.py, the HUD overlay (build group P).

Run from the tree root:  python3 -m unittest discover -s sim/isaac/tests -p test_overlay.py -v

What is shown (including what reviews found):
  - every number on screen comes from the log: the only number of the HUD is the frame's sim
    time (frames.csv's sim_t, or n / 25 without it), floored to 0.1 s, and the decision and gate
    lines are the log's values under replay_data's timing rule (a gate CSV's end-of-step columns
    show from the next row's t), except that the decision line is "decision -" while the gate
    is latched (the kill -9 shot: never the dead guard's ACCEPT/OK next to LATCHED);
  - the labels are present on every frame, exactly (wrapped at spaces only), and sim t is burned
    in: the filter script, parsed back with FFmpeg's two escaping levels, enables exactly the
    expected text on each frame;
  - a --segment picks only that segment's frames (the script cuts to them with trim, the command
    stops after their count), and frames whose sim_t is nan carry the labels only;
  - a segment that is missing, split, of another scenario or outside the log is refused, and a
    mirror's state50.jsonl is read by the segment's run id;
  - labels the log or its take contradicts are refused (exit 2): a loopback RGM1 source needs
    --source fake (or mock), a runner log's own labels, the mirror take's labels and senders, the
    replay's --offline, the runner's batch label_source;
  - (G2 pre-flight review) a take of the runner's --world 2d never gets l1-physx or l1-legacy
    (a state100's "world" or a run.csv's isaac block says "2d"; a run.csv's top-level "world",
    amr_sim's [width, height], is read too but never equals "2d"); a state100.csv is checked
    with its take summary next to it, as its run.csv is (a fake gate's state100 no longer takes
    --source l1-legacy --offline), and without a usable one (missing, unreadable, another
    take's) it takes only fake and mock;
  - main(): --dry-run writes the script and prints the command, nothing is overwritten (exit 9),
    no drawtext in ffmpeg is exit 9, a failed ffmpeg exit 1.
ffmpeg itself is never run here (subprocess.run is replaced in the main() tests).
"""
import contextlib
import csv
import io
import json
import math
import os
import shlex
import unittest
from unittest import mock

import support

import rg_bridge as rg  # noqa: E402
from rgisaac import cli, overlay, wire  # noqa: E402

REMOTE = "192.168.122.146"
LABELS = wire.labels_for("evidence")


def row_values(t, dec, reason, gate, out, latch):
    """One gate CSV row (wire.RUN_CSV_COLUMNS) with the given end-of-step values."""
    v = dict.fromkeys(wire.RUN_CSV_COLUMNS, 0)
    v.update({"t": round(t, 1), "x": round(1.0 + 0.05 * t, 4), "y": 1.0, "theta": 0.0, "v": 0.5,
              "nearest_m": 3.0, "range_m": 3.0, "source": "fleet_planner", "age_ms": 0,
              "goal_x": 6, "goal_y": 1.5, "decision": dec, "reason": reason,
              "p0_x": 11.0, "p0_y": 2.8, "p1_x": 6.15, "p1_y": 9.0, "p2_x": 1.0, "p2_y": 5.0,
              "gate_state": gate, "gate_out_reason": out, "gate_latch_reason": latch})
    return [v[c] for c in wire.RUN_CSV_COLUMNS]


# 30 steps: ACCEPT/OK with the gate LIVE PASS, REJECT/STALE with LIVE HOLD, then STOP with the
# gate LATCHED CLOSE_ABRUPT (rg_bridge's codes).
STEPS = ([("ACCEPT", "OK", 1, 0, 0)] * 10 + [("REJECT", "STALE", 1, 4, 0)] * 10
         + [("STOP", "DEADLINE", 0, 2, 4)] * 10)


def write_gate_csv(path, scenario="none", steps=STEPS, **meta_over):
    meta = {"scenario": scenario, "actuation": "gate", "motor_source": REMOTE}
    meta.update(meta_over)
    with open(path, "w", newline="") as f:
        f.write(wire.CSV_META_PREFIX + json.dumps(meta) + "\n")
        w = csv.writer(f, lineterminator="\n")
        w.writerow(wire.RUN_CSV_COLUMNS)
        for k, (dec, reason, gate, out, latch) in enumerate(steps):
            w.writerow(row_values(k * wire.STEP_S, dec, reason, gate, out, latch))
    return path


def write_frames(path, rows):
    """frames.csv rows: (frame, kind, sim_t or None, segment)."""
    with open(path, "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(wire.FRAMES_COLUMNS)
        for frame, kind, t, seg in rows:
            w.writerow((frame, kind, "nan" if t is None else "%.3f" % t, seg))
    return path


# A runner take's identity, as its state100 meta and its summary's isaac block both name it.
TAKE_ID = {"batch": 1, "batch_id": "l1_20261207T080000Z", "take": 1}


def take_summary(label_source, motor_source=REMOTE, world="isaac", **isaac_over):
    """A runner take summary as core writes it (<scenario>_summary.json, the summary of run.csv's
    meta): amr_sim's keys, the RGM1 source, and the isaac block of a take of `world` labelled
    with label_source's labels."""
    s = dict.fromkeys(wire.AMR_GATE_SUMMARY_KEYS)
    s.update({"scenario": "none", "guard": "on", "steps": len(STEPS), "actuation": "gate",
              "motor_source": motor_source})
    block = wire.isaac_block_skeleton()
    block.update(TAKE_ID)
    block.update({"world": world, "plant_model": "legacy", "robot": "primitive",
                  "labels": list(wire.labels_for(label_source))})
    block.update(isaac_over)
    s["isaac"] = block
    return s


def write_state100(path, ticks=len(STEPS) * wire.STEP_TICKS, **meta_over):
    """A runner <scenario>_state100.csv: the '# meta ' line with wire.STATE100_META_KEYS (no RGM1
    source, no labels), the header and one row per tick, ACCEPT/OK with the gate LIVE PASS."""
    meta = dict.fromkeys(wire.STATE100_META_KEYS)
    meta.update(TAKE_ID)
    meta.update({"v": 1, "columns": dict(wire.STATE100_UNITS), "scenario": "none", "seed": 1,
                 "duration": ticks * wire.TICK_S, "dt": wire.TICK_S, "world": "isaac",
                 "plant_model": "legacy", "robot": "primitive", "source_commit": "0123456"})
    meta.update(meta_over)
    with open(path, "w", newline="") as f:
        f.write(wire.CSV_META_PREFIX + json.dumps(meta) + "\n")
        w = csv.writer(f, lineterminator="\n")
        w.writerow(wire.STATE100_COLUMNS)
        for k in range(ticks):
            v = dict.fromkeys(wire.STATE100_COLUMNS, 0)
            v.update({"k": k, "t_sim": round((k + 1) * wire.TICK_S, 2), "x": 1.0 + 0.005 * k,
                      "y": 1.0, "v": 0.5, "wheel_l": "nan", "wheel_r": "nan", "vx": 0.5,
                      "why": "PASS", "applied": 1, "gate_state": 1, "gate_fresh": 2,
                      "decision": "ACCEPT", "reason": "OK", "range_m": 3.0, "nearest_m": 3.0,
                      "p0_x": 11.0, "p0_y": 2.8, "p1_x": 6.15, "p1_y": 9.0, "p2_x": 1.0,
                      "p2_y": 5.0, "goal_x": 6, "goal_y": 1.5, "frame": -1})
            w.writerow([v[c] for c in wire.STATE100_COLUMNS])
    return path


def expected_dynamic(t, steps=STEPS):
    """The HUD lines of a gate CSV built from `steps` at sim time t: the row before t's step
    gives the end-of-step values (replay_data's rule); before the first step's end: unknown.
    While the gate is latched the decision line is "decision -" (overlay.decision_text)."""
    k = int(math.floor(t / wire.STEP_S + 1e-6))
    tenths = int(math.floor(t * 10 + 1e-6))
    lines = ["t=%d.%d" % (tenths // 10, tenths % 10)]
    if k < 1:
        return lines + ["decision NONE/-", "gate none"]
    dec, reason, gate, out, latch = steps[min(k, len(steps)) - 1]
    if gate == 1:
        return lines + ["decision %s/%s" % (dec, reason), "gate LIVE %s" % rg.OUT_NAMES[out]]
    return lines + ["decision -", "gate LATCHED %s" % rg.LATCH_NAMES[latch]]


# A kill -9 as the gate CSV logs it (the 88898c8 kill9 run's pattern, shortened): the old guard's
# ACCEPT/OK with the gate LIVE PASS; the kill: the gate LATCHED CLOSE_ABRUPT while the decision
# column still holds the dead guard's ACCEPT/OK; the new guard's first decision CLAMP/ZONE_LIMIT
# one step before the re-arm; then CLAMP/ZONE_LIMIT with the gate LIVE PASS again.
KILL9_STEPS = ([("ACCEPT", "OK", 1, 0, 0)] * 5 + [("ACCEPT", "OK", 0, 2, 4)] * 4
               + [("CLAMP", "ZONE_LIMIT", 0, 2, 4)] + [("CLAMP", "ZONE_LIMIT", 1, 0, 0)] * 4)


# ------------------------------------------------------------------ reading the script back
def _unescape(text, quotes=True):
    """FFmpeg's av_get_token without delimiters: quotes removed (when `quotes`), a backslash
    escapes the next character."""
    out, i, quoted = [], 0, False
    while i < len(text):
        c = text[i]
        if c == "\\" and i + 1 < len(text) and not quoted:
            out.append(text[i + 1])
            i += 2
            continue
        if c == "'" and quotes:
            quoted = not quoted
            i += 1
            continue
        out.append(c)
        i += 1
    return "".join(out)


def _split(text, seps):
    """Split at the separators that are neither escaped nor quoted (escapes kept)."""
    parts, cur, i, quoted = [], [], 0, False
    while i < len(text):
        c = text[i]
        if c == "\\" and i + 1 < len(text) and not quoted:
            cur.append(text[i:i + 2])
            i += 2
            continue
        if c == "'":
            quoted = not quoted
        if c in seps and not quoted:
            parts.append("".join(cur))
            cur = []
        else:
            cur.append(c)
        i += 1
    parts.append("".join(cur))
    return parts


def parse_script(script):
    """[(name, {option: value})] of a filtergraph script, both escaping levels undone."""
    filters = []
    for desc in _split(script, ","):
        desc = desc.strip()
        if not desc:
            continue
        name, _eq, args = desc.partition("=")
        opts = {}
        for pair in _split(_unescape(args), ":"):
            if not pair:
                continue
            key, _eq, value = pair.partition("=")
            opts[key] = _unescape(value, quotes=False)
        filters.append((name, opts))
    return filters


def texts_per_frame(script, frames):
    """{frame: (dynamic texts in HUD order, label texts in order)} of a script."""
    out = {f: ([], []) for f in frames}
    for name, opts in parse_script(script):
        if name != "drawtext":
            continue
        enable = opts.get("enable")
        if enable is None:
            for f in frames:
                out[f][1].append(opts["text"])
            continue
        a, b = (int(v) for v in enable[len("between(n,"):-1].split(","))
        for f in frames:
            if a <= f <= b:
                out[f][0].append((int(opts["y"]), opts["text"]))
    return {f: ([t for _y, t in sorted(d)], labels) for f, (d, labels) in out.items()}


class Case(unittest.TestCase):
    def setUp(self):
        tmp = support.temp_dir()
        self.dir = tmp.__enter__()
        self.addCleanup(tmp.__exit__, None, None, None)

    def path(self, name):
        return os.path.join(self.dir, name)


class TextTests(Case):
    def test_hud_lines(self):
        sample = {"t": 19.96, "dec": "REJECT", "reason": "STALE", "gate": 1, "out": 4, "latch": 0}
        self.assertEqual(overlay.hud_lines(sample, LABELS),
                         ["t=19.9", "decision REJECT/STALE", "gate LIVE HOLD"] + list(LABELS))
        self.assertEqual(overlay.hud_lines(None, LABELS), list(LABELS))
        # no gate columns (a decision-mode CSV) or no RGM1 yet: the decision as logged
        self.assertEqual(overlay.decision_text({"dec": "STOP", "reason": "DEADLINE", "gate": -1}),
                         "decision STOP/DEADLINE")
        self.assertEqual(overlay.decision_text({}), "decision NONE/-")

    def test_a_latched_gate_blanks_the_decision(self):
        """While the gate is latched the decision line is "decision -", never the decision the
        log holds (the latest observed: after a kill -9 the dead guard's ACCEPT/OK, which next
        to "gate LATCHED CLOSE_ABRUPT" would read as an accepted motion)."""
        sample = {"t": 20.5, "dec": "ACCEPT", "reason": "OK", "gate": 0, "out": 2, "latch": 4}
        self.assertEqual(overlay.hud_lines(sample, LABELS),
                         ["t=20.5", "decision -", "gate LATCHED CLOSE_ABRUPT"] + list(LABELS))
        for latch in (1, 2, 4, 12):                           # START, LEASE, CLOSE_ABRUPT, STOP
            self.assertEqual(overlay.decision_text({"dec": "ACCEPT", "reason": "OK", "gate": 0,
                                                    "latch": latch}), "decision -")
        self.assertTrue(overlay.gate_latched({"gate": 0}))
        for gate in (1, -1, None):
            self.assertFalse(overlay.gate_latched({"gate": gate}), gate)
        self.assertFalse(overlay.gate_latched({}))
        self.assertEqual(overlay.t_text(20.0), "t=20.0")      # the kill line shows at t >= 20
        self.assertEqual(overlay.t_text(19.999), "t=19.9")
        self.assertEqual(overlay.t_text(0.0), "t=0.0")
        self.assertEqual(overlay.gate_text({"gate": 1, "out": 0}), "gate LIVE PASS")
        self.assertEqual(overlay.gate_text({"gate": -1, "out": -1}), "gate none")
        self.assertEqual(overlay.gate_text({"gate": 1, "out": 3}), "gate LIVE LEASE")

    def test_the_gate_text_is_amr_sims_status_line_text(self):
        """The HUD's gate line is the status line's, so the two halves of the kill -9 shot read
        alike: 'gate LATCHED CLOSE_ABRUPT' as in 't=... | gate LATCHED CLOSE_ABRUPT | ...'."""
        line = "t=20.5 drive 0.00 m/s (LATCHED) v 0.00 m/s | gate LATCHED CLOSE_ABRUPT | " \
               "latched 25 | timeouts 0"
        m = wire.STATUS_LINE_RE.match(line)
        self.assertIsNotNone(m)
        self.assertEqual("gate " + m.group(4), overlay.gate_text({"gate": 0, "latch": 4}))

    def test_labels_wrap_at_spaces_only(self):
        for source in wire.LABEL_SOURCES:
            for label in wire.labels_for(source, offline=True):
                lines = overlay.wrap_label(label)
                self.assertEqual(" ".join(lines), label)
                self.assertTrue(all(len(x) <= overlay.LABEL_WRAP for x in lines), lines)

    def test_escaping_round_trips_through_both_levels(self):
        for text in ("t=20.0", "rg_gate's motor datagrams.", "a:b,c'd\\e[f];g%h",
                     wire.LABEL_L1_PHYSX, wire.LABEL_FAKE, "x, y: [z]"):
            script = overlay.drawtext(text, 24, "h-50", 22, (3, 7)) + "\n"
            (name, opts), = parse_script(script)
            self.assertEqual(name, "drawtext")
            self.assertEqual(opts["text"], text)
            self.assertEqual(opts["enable"], "between(n,3,7)")
            self.assertEqual(opts["expansion"], "none")


class ScriptTests(Case):
    def test_every_number_comes_from_the_log_and_sim_t_is_burned_in(self):
        csv_path = write_gate_csv(self.path("none_run.csv"))
        track = overlay.load_track(csv_path)
        rows = overlay.frame_times(track)
        self.assertEqual(rows[0], (0, 0.0))
        self.assertEqual(rows[-1][0], int(round(2.9 * wire.VIDEO_RATE)))
        script = overlay.filter_script(csv_path, labels=LABELS)
        got = texts_per_frame(script, [f for f, _t in rows])
        for frame, t in rows:
            dynamic, labels = got[frame]
            self.assertEqual(dynamic, expected_dynamic(t), frame)
            self.assertEqual(" ".join(labels), " ".join(LABELS))
            for line in dynamic[1:]:
                self.assertFalse(any(c.isdigit() for c in line), line)   # names, never numbers
        self.assertNotIn("trim=", script)

    def test_the_kill9_latch_shows_no_stale_decision(self):
        """The kill -9 shot: from the latch to the re-arm every frame shows "decision -" next to
        "gate LATCHED CLOSE_ABRUPT" (not the dead guard's ACCEPT/OK, not the new guard's first
        decision either: the latched gate passes neither); after the re-arm the new guard's
        CLAMP/ZONE_LIMIT next to "gate LIVE PASS"."""
        csv_path = write_gate_csv(self.path("kill9.csv"), steps=KILL9_STEPS)
        track = overlay.load_track(csv_path)
        rows = overlay.frame_times(track)
        got = texts_per_frame(overlay.filter_script(csv_path, labels=LABELS),
                              [f for f, _t in rows])
        seen = set()
        for frame, t in rows:
            dynamic, _labels = got[frame]
            self.assertEqual(dynamic, expected_dynamic(t, KILL9_STEPS), frame)
            if dynamic[2].startswith("gate LATCHED"):
                self.assertEqual(dynamic[1], "decision -", frame)
            seen.add(tuple(dynamic[1:]))
        self.assertEqual(seen, {("decision NONE/-", "gate none"),
                                ("decision ACCEPT/OK", "gate LIVE PASS"),
                                ("decision -", "gate LATCHED CLOSE_ABRUPT"),
                                ("decision CLAMP/ZONE_LIMIT", "gate LIVE PASS")})

    def test_frames_csv_maps_frames_and_a_segment_is_cut(self):
        csv_path = write_gate_csv(self.path("slowdown_run.csv"), scenario="slowdown")
        rows = []
        for i in range(10):                                   # take 1: another scenario
            rows.append((i, "grab", 0.04 * i, "b01.1.none"))
        rows.append((10, "repeat", None, "b01.2.slowdown"))   # the previous take's image: nan
        rows.append((11, "hold", None, "b01.2.slowdown"))
        for i in range(12, 70):                               # take 2, with holds and a repeat
            t = 0.04 * ((i - 12) // 2 * 2)
            rows.append((i, "grab" if i % 2 == 0 else "hold", t, "b01.2.slowdown"))
        rows.append((70, "grab", 0.0, "b01.3.lying_cert"))
        frames = write_frames(self.path("frames.csv"), rows)
        script, frame_range, _track, got_rows = overlay.plan(
            csv_path, labels=LABELS, frames_csv=frames, segment="b01.2.slowdown")
        self.assertEqual(frame_range, (10, 69))
        self.assertEqual([f for f, _t in got_rows], list(range(10, 70)))
        self.assertTrue(script.rstrip().endswith("trim=start_frame=10:end_frame=70,\n"
                                                 "setpts=PTS-STARTPTS"))
        texts = texts_per_frame(script, range(0, 71))
        for frame, _kind, t, _seg in rows:
            dynamic, labels = texts[frame]
            self.assertEqual(" ".join(labels), " ".join(LABELS))
            if 12 <= frame < 70:
                self.assertEqual(dynamic, expected_dynamic(t), frame)
            else:                                 # nan sim time, or not this segment's frame
                self.assertEqual(dynamic, [], frame)
        cmd = overlay.ffmpeg_command("in.mp4", "s.txt", "out.mp4", frame_range=frame_range)
        self.assertEqual(cmd[cmd.index("-frames:v") + 1], "60")

    def test_segment_refusals(self):
        csv_path = write_gate_csv(self.path("none_run.csv"))
        frames = write_frames(self.path("frames.csv"), [
            (0, "grab", 0.0, "b01.1.none"), (1, "grab", 0.04, "b01.2.slowdown"),
            (2, "grab", 0.08, "b01.1.none"), (3, "grab", 9.0, "b01.3.none")])
        cases = (("b02.1.none", "no frame"),               # no such segment
                 ("b01.1.none", "contiguous"),             # rows 0 and 2: not one range
                 ("b01.2.slowdown", "is scenario slowdown"),
                 ("b01.3.none", "outside the log"))       # sim t 9.0, the log ends at 2.9
        for segment, phrase in cases:
            with self.subTest(segment=segment):
                with self.assertRaises(wire.ExitError) as cm:
                    overlay.plan(csv_path, labels=LABELS, frames_csv=frames, segment=segment)
                self.assertEqual(cm.exception.code, wire.EXIT_USAGE)
                self.assertIn(phrase, str(cm.exception))
        with self.assertRaises(wire.ExitError) as cm:
            overlay.frame_times(overlay.load_track(csv_path), None, "b01.1.none")
        self.assertEqual(cm.exception.code, wire.EXIT_USAGE)
        with self.assertRaises(wire.ExitError) as cm:          # several takes, no --segment
            overlay.plan(csv_path, labels=LABELS, frames_csv=frames)
        self.assertEqual(cm.exception.code, wire.EXIT_USAGE)
        self.assertIn("give --segment", str(cm.exception))
        one = write_frames(self.path("one_frames.csv"), [(0, "repeat", None, "-"),
                                                         (1, "grab", 0.04, "b01.1.none")])
        self.assertEqual(overlay.read_frames(one), [(0, None), (1, 0.04)])   # "-" is no segment
        bad = self.path("bad_frames.csv")
        with open(bad, "w") as f:
            f.write("frame,kind,t,segment\n")
        with self.assertRaises(wire.ExitError) as cm:
            overlay.read_frames(bad)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)

    def test_a_mirror_state50_is_read_by_the_segments_run_id(self):
        def rec(run, j, dec):
            return wire.rgs1_encode(wire.rgs1_record(
                run=run, seq=j + 1, k=j // 5, j=j, x=1.0, y=1.0, th=0.0, v_robot=0.0, vx=0.0,
                wz=0.0, why="PASS", applied=True, gate=1, out=0, latch=0, fresh=2, dec=dec,
                reason="OK", range_m=3.0, nearest=3.0, people=[[1, 2], [3, 4], [5, 6]],
                goal=(6, 1.5), attack=False, collision=False, keepout=False, scenario="none"))
        path = self.path("state50.jsonl")
        with open(path, "wb") as f:
            for j in range(50):
                f.write(rec(111, j, "ACCEPT") + b"\n")
            for j in range(50):
                f.write(rec(222, j, "CLAMP") + b"\n")
        frames = write_frames(self.path("frames.csv"),
                              [(i, "grab", 0.02 + 0.04 * i, "111") for i in range(20)]
                              + [(20 + i, "grab", 0.02 + 0.04 * i, "222") for i in range(20)])
        with self.assertRaises(wire.ExitError) as cm:
            overlay.load_track(path)
        self.assertIn("give --frames and --segment <run id>", str(cm.exception))
        script, frame_range, track, _rows = overlay.plan(path, labels=LABELS, frames_csv=frames,
                                                         segment="222")
        self.assertEqual((track.run, frame_range), (222, (20, 39)))
        texts = texts_per_frame(script, range(20, 40))
        self.assertTrue(all(texts[f][0][1] == "decision CLAMP/OK" for f in range(20, 40)))


class LabelCheckTests(Case):
    def test_a_loopback_rgm1_source_takes_only_fake_or_mock(self):
        meta = {"motor_source": "127.0.0.1"}
        for source in ("l0", "evidence", "l1-physx", "l1-legacy"):
            self.assertTrue(overlay.label_problems(source, False, meta, None), source)
        for source in ("fake", "mock"):
            self.assertEqual(overlay.label_problems(source, False, meta, None), [], source)
        self.assertEqual(overlay.label_problems("evidence", False, {"motor_source": REMOTE},
                                                None), [])

    def test_a_runner_logs_own_labels_must_match(self):
        meta = {"motor_source": REMOTE,
                "summary": {"isaac": {"labels": list(wire.labels_for("fake"))}}}
        self.assertIn("own labels", overlay.label_problems("l1-physx", False, meta, None)[0])
        self.assertEqual(overlay.label_problems("fake", False, meta, None), [])

    def test_the_take_meta_must_agree(self):
        mirror = {"tool": "rg_isaac_mirror.py", "labels": list(wire.labels_for("l0")),
                  "segments": [{"segment": "111", "sender": "127.0.0.1:40000"},
                               {"segment": "222", "sender": "10.146.0.2:51000"}]}
        P = overlay.label_problems
        self.assertEqual(P("l0", False, {}, mirror, "222"), [])
        self.assertIn("loopback", P("l0", False, {}, mirror, "111")[0])
        self.assertIn("mirror take's labels", P("fake", False, {}, mirror, "111")[0])
        replay = {"tool": "rg_isaac_replay.py",
                  "labels": list(wire.labels_for("evidence", offline=True))}
        self.assertIn("--offline", P("evidence", False, {}, replay)[0])
        self.assertEqual(P("evidence", True, {}, replay), [])
        self.assertTrue(P("l0", True, {}, replay))
        runner = {"tool": "rg_isaac_run.py", "batches": [{"n": 1, "label_source": "fake"},
                                                         {"n": 2, "label_source": "l1-physx"}]}
        self.assertIn("labelled fake", P("l1-physx", False, {}, runner, "b01.1.none")[0])
        self.assertEqual(P("l1-physx", False, {}, runner, "b02.1.none"), [])

    def test_without_a_segment_every_run_and_batch_is_checked(self):
        # A frames.csv of one segment needs no --segment: a loopback run or a fake batch
        # anywhere in the take must still refuse the QNX labels.
        P = overlay.label_problems
        mirror = {"tool": "rg_isaac_mirror.py", "labels": list(wire.labels_for("l0")),
                  "segments": [{"segment": "111", "sender": "127.0.0.1:40000"}]}
        self.assertIn("loopback", P("l0", False, {}, mirror)[0])
        mirror["segments"][0]["sender"] = "10.146.0.2:51000"
        self.assertEqual(P("l0", False, {}, mirror), [])
        runner = {"tool": "rg_isaac_run.py", "batches": [{"n": 1, "label_source": "fake"}]}
        self.assertIn("labelled fake", P("l1-physx", False, {}, runner)[0])
        self.assertEqual(P("fake", False, {}, runner), [])
        runner["batches"][0]["label_source"] = "l1-physx"
        self.assertEqual(P("l1-physx", False, {}, runner), [])

    def test_a_2d_world_take_never_takes_the_l1_labels(self):
        """G2 pre-flight finding: the runner labels a --world 2d batch by its plant model, so a
        network-check take against the QNX target carries l1-legacy, yet it has no 3D scene,
        which both L1 labels name. A state100 says "2d" as its "world", a run.csv in its isaac
        block; a run.csv's top-level "world" is read too, but it is amr_sim's [width, height], a
        list, so it never equals "2d"."""
        P = overlay.label_problems
        state100 = dict(TAKE_ID, scenario="none", world="2d", plant_model="legacy")
        run_2d = {"world": [12.0, 10.0], "motor_source": REMOTE,
                  "summary": take_summary("l1-legacy", world="2d")}
        for source in ("l1-legacy", "l1-physx"):
            for offline in (False, True):
                for name, meta in (("state100", state100), ("run.csv", run_2d)):
                    with self.subTest(source=source, offline=offline, log=name):
                        self.assertTrue(any("--world 2d" in p
                                            for p in P(source, offline, meta, None)))
        self.assertEqual(len(P("l1-legacy", True, run_2d, None)), 1)     # the world alone
        self.assertEqual(P("l1-legacy", True, dict(run_2d, summary=take_summary("l1-legacy")),
                           None), [])
        self.assertEqual(P("l1-legacy", False, {"world": [12.0, 10.0], "motor_source": REMOTE},
                           None), [])
        self.assertEqual(P("l1-legacy", True, dict(state100, world="isaac"), None), [])
        for source in ("l0", "evidence", "mock", "fake"):     # the 3D scene: the L1 labels' claim
            self.assertFalse(any("--world 2d" in p for p in P(source, False, state100, None)),
                             source)

    def test_a_state100_without_its_take_summary_takes_only_fake_or_mock(self):
        """A state100.csv's meta names neither the RGM1 source nor the labels: without its take
        summary (log_meta) nothing backs a QNX label, so only fake and mock pass, and the
        refusal names the take's run.csv."""
        P = overlay.label_problems
        meta = dict(TAKE_ID, scenario="none", world="isaac", plant_model="legacy")
        for source in ("l1-legacy", "l1-physx", "l0", "evidence"):
            for offline in (False, True):
                problems = P(source, offline, meta, None, kind="state100")
                self.assertEqual(len(problems), 1, problems)
                self.assertIn("no usable none_summary.json", problems[0])
                self.assertIn("give the take's none_run.csv", problems[0])
        for source in ("fake", "mock"):
            self.assertEqual(P(source, True, meta, None, kind="state100"), [], source)
        self.assertEqual(P("l1-legacy", True, meta, None), [])          # other kinds: as before
        checked = dict(meta, motor_source=REMOTE, summary=take_summary("l1-legacy"))
        self.assertEqual(P("l1-legacy", True, checked, None, kind="state100"), [])
        no_labels = dict(checked, summary=take_summary("l1-legacy", labels=None))
        self.assertEqual(len(P("l1-legacy", True, no_labels, None, kind="state100")), 1)
        self.assertIn("<scenario>_run.csv", P("l0", False, {}, None, kind="state100")[0])

    def test_a_state100_is_checked_with_its_take_summary(self):
        """G2 pre-flight finding: with a state100.csv the loopback and own-labels checks never
        ran, so a fake gate's state100 took --source l1-legacy --offline while the same take's
        run.csv was refused. log_meta adds the take summary next to it (the summary run.csv's
        meta carries), so both logs of a take give the same problems for every source."""
        summary = take_summary("fake", motor_source="127.0.0.1")
        state100 = overlay.load_track(write_state100(self.path("none_state100.csv")))
        run_csv = overlay.load_track(write_gate_csv(
            self.path("none_run.csv"), motor_source="127.0.0.1", world=[12.0, 10.0],
            summary=summary))
        with open(self.path("none_summary.json"), "w") as f:
            f.write(wire.json_text(summary))
        meta = overlay.log_meta(state100)
        self.assertEqual((meta["motor_source"], meta["summary"]), ("127.0.0.1", summary))
        self.assertNotIn("summary", state100.meta)                 # the track's meta is untouched
        self.assertIs(overlay.log_meta(run_csv), run_csv.meta)
        for source in wire.LABEL_SOURCES:
            for offline in (False, True):
                with self.subTest(source=source, offline=offline):
                    got = overlay.label_problems(source, offline, meta, None, kind="state100")
                    self.assertEqual(got, overlay.label_problems(
                        source, offline, overlay.log_meta(run_csv), None, kind="run_csv"))
                    self.assertEqual(bool(got), source != "fake")
        got = overlay.label_problems("l1-legacy", True, meta, None, kind="state100")
        self.assertTrue(any("loopback address" in p for p in got), got)
        self.assertTrue(any("own labels" in p for p in got), got)

    def test_a_summary_that_is_not_the_takes_is_not_used(self):
        """log_meta uses only a JSON object whose isaac block has the labels and names the
        state100's batch_id and take; anything else is noted (a missing file is not) and the
        state100 is then refused for every label but fake and mock."""
        state100 = overlay.load_track(write_state100(self.path("none_state100.csv")))
        good = take_summary("l1-legacy")
        cases = (("missing", None, None),
                 ("another batch", wire.json_text(take_summary("l1-legacy", batch_id="l1_other")),
                  "batch_id l1_other"),
                 ("another take", wire.json_text(take_summary("l1-legacy", take=2)), "take 2"),
                 ("no labels", wire.json_text(take_summary("l1-legacy", labels=None)),
                  "no take summary"),
                 ("the process's list", wire.json_text([good]), "no take summary"),
                 ("not JSON", "{", "cannot be read"))
        path = self.path("none_summary.json")
        for name, text, noted in cases:
            with self.subTest(summary=name):
                if text is not None:
                    with open(path, "w") as f:
                        f.write(text)
                err = io.StringIO()
                with contextlib.redirect_stderr(err):
                    meta = overlay.log_meta(state100)
                self.assertNotIn("summary", meta)
                self.assertNotIn("motor_source", meta)
                if noted is None:
                    self.assertEqual(err.getvalue(), "")
                else:
                    self.assertIn(noted, err.getvalue())
                    self.assertIn("not used", err.getvalue())
                self.assertTrue(overlay.label_problems("l1-legacy", True, meta, None,
                                                       kind="state100"))
                self.assertEqual(overlay.label_problems("fake", True, meta, None,
                                                        kind="state100"), [])
        with open(path, "w") as f:
            f.write(wire.json_text(good))
        meta = overlay.log_meta(state100)
        self.assertEqual(overlay.label_problems("l1-legacy", True, meta, None, kind="state100"),
                         [])


class MainTests(Case):
    def setUp(self):
        super().setUp()
        self.csv = write_gate_csv(self.path("none_run.csv"))
        self.video = self.path("live.mp4")
        open(self.video, "w").close()
        self.out = self.path("hud.mp4")

    def run_main(self, *extra, source="evidence"):
        err, out = io.StringIO(), io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(out):
            rc = overlay.main([self.csv, "--video", self.video, "--source", source, "--out",
                               self.out] + list(extra))
        return rc, out.getvalue(), err.getvalue()

    def test_dry_run_writes_the_script_and_prints_the_command(self):
        rc, out, err = self.run_main("--dry-run")
        self.assertEqual(rc, 0, err)
        script_path = overlay.script_path_for(self.out)
        self.assertEqual(script_path, self.path("hud.hud.txt"))
        with open(script_path) as f:
            script = f.read()
        self.assertEqual(script, overlay.filter_script(self.csv, labels=LABELS))
        self.assertEqual(shlex.split(out), overlay.ffmpeg_command(self.video, script_path,
                                                                  self.out))
        self.assertFalse(os.path.exists(self.out))
        rc, _out, err = self.run_main("--dry-run")          # the script is never overwritten
        self.assertEqual(rc, wire.EXIT_SETUP)
        self.assertIn("exists", err)

    def test_nothing_is_written_for_refused_labels_or_an_existing_out(self):
        rc, _out, err = self.run_main("--dry-run", source="l1-physx")
        self.assertEqual(rc, 0, err)                         # an amr_sim CSV has no own labels
        os.remove(overlay.script_path_for(self.out))
        loop = write_gate_csv(self.path("loop_run.csv"), motor_source="127.0.0.1")
        err_io = io.StringIO()
        with contextlib.redirect_stderr(err_io), contextlib.redirect_stdout(io.StringIO()):
            rc = overlay.main([loop, "--video", self.video, "--source", "l0", "--out", self.out,
                               "--dry-run"])
        self.assertEqual(rc, wire.EXIT_USAGE)
        self.assertIn("--source fake", err_io.getvalue())
        self.assertFalse(os.path.exists(overlay.script_path_for(self.out)))
        open(self.out, "w").close()
        rc, _out, err = self.run_main("--dry-run")
        self.assertEqual(rc, wire.EXIT_SETUP)
        self.assertIn("never overwritten", err)

    def test_ffmpeg_without_drawtext_or_failing(self):
        filters = mock.Mock(stdout=" .. null  V->V  Pass the source unchanged.\n")
        with mock.patch.object(overlay.subprocess, "run", return_value=filters) as run:
            rc, _out, err = self.run_main()
        self.assertEqual(rc, wire.EXIT_SETUP)
        self.assertIn("no drawtext", err)
        self.assertEqual(run.call_count, 1)
        self.assertFalse(os.path.exists(overlay.script_path_for(self.out)))   # nothing written
        listed = mock.Mock(stdout=" TS drawtext  V->V  Draw text on top of video frames.\n")
        for rc_ff, want in ((0, wire.EXIT_OK), (1, wire.EXIT_ERROR)):
            with self.subTest(ffmpeg=rc_ff):
                done = mock.Mock(returncode=rc_ff)
                with mock.patch.object(overlay.subprocess, "run",
                                       side_effect=[listed, done]) as run:
                    rc, _out, err = self.run_main()
                self.assertEqual(rc, want, err)
                argv = run.call_args_list[1][0][0]
                self.assertEqual(argv, overlay.ffmpeg_command(
                    self.video, overlay.script_path_for(self.out), self.out))
                os.remove(overlay.script_path_for(self.out))

    def test_the_command(self):
        cmd = overlay.ffmpeg_command("in.mp4", "in.hud.txt", "out.mp4")
        self.assertEqual(cmd[0], "ffmpeg")
        for flag, value in (("-i", "in.mp4"), ("-filter_script:v", "in.hud.txt"),
                            ("-c:v", "libx264"), ("-crf", "18"), ("-pix_fmt", "yuv420p"),
                            ("-movflags", "+faststart")):
            self.assertEqual(cmd[cmd.index(flag) + 1], value)
        self.assertIn("-n", cmd)                              # never overwrite
        self.assertNotIn("-frames:v", cmd)
        self.assertEqual(cmd[-1], "out.mp4")

    def test_a_fake_gates_state100_is_refused_as_its_run_csv_is(self):
        """The G2 pre-flight finding end to end: a fake gate's take (RGM1 from 127.0.0.1,
        labelled fake) as --source l1-legacy --offline is refused for its state100.csv as for
        its run.csv, and nothing is written; --source fake passes for both; a state100.csv
        without its take summary is refused with the name of the take's run.csv."""
        batch = self.path("batch01")
        os.mkdir(batch)
        summary = take_summary("fake", motor_source="127.0.0.1")
        run_csv = write_gate_csv(os.path.join(batch, "none_run.csv"), motor_source="127.0.0.1",
                                 world=[12.0, 10.0], summary=summary)
        state100 = write_state100(os.path.join(batch, "none_state100.csv"))
        with open(os.path.join(batch, "none_summary.json"), "w") as f:
            f.write(wire.json_text(summary))
        alone = self.path("alone")
        os.mkdir(alone)
        alone = write_state100(os.path.join(alone, "none_state100.csv"))
        script = overlay.script_path_for(self.out)

        def dry(log, source):
            err = io.StringIO()
            with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
                rc = overlay.main([log, "--video", self.video, "--source", source, "--offline",
                                   "--out", self.out, "--dry-run"])
            return rc, err.getvalue()
        for log in (run_csv, state100):
            with self.subTest(log=os.path.basename(log)):
                rc, err = dry(log, "l1-legacy")
                self.assertEqual(rc, wire.EXIT_USAGE, err)
                self.assertIn("loopback address", err)
                self.assertIn("own labels", err)
                self.assertFalse(os.path.exists(script))
                rc, err = dry(log, "fake")
                self.assertEqual(rc, wire.EXIT_OK, err)
                os.remove(script)
        rc, err = dry(alone, "l1-legacy")
        self.assertEqual(rc, wire.EXIT_USAGE, err)
        self.assertIn("give the take's none_run.csv", err)
        self.assertFalse(os.path.exists(script))
        rc, err = dry(alone, "fake")
        self.assertEqual(rc, wire.EXIT_OK, err)

    def test_the_fake_source_parses(self):
        a = cli.parse_overlay([self.csv, "--video", self.video, "--source", "fake", "--out",
                               self.out, "--dry-run"])
        self.assertEqual(a.labels, (wire.LABEL_FAKE,))


if __name__ == "__main__":
    unittest.main()
