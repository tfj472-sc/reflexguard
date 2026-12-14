"""tests/test_replay_data.py -- the log readers and the interpolation of the offline pass (build
group F4).

Pass criteria: continuity (no jump at a sample, the left and right limits equal the sample);
exact endpoints (at a sample's own t the state is that sample, also at the track's ends and when
clamped); the heading wraps along the shorter arc through +-pi, never through 0; the 10 Hz pose
of a run CSV sits at the step start (row k's pose at row k's t, sample 0 the start pose of the
run); the end-of-step columns (decision, reason, gate_*, collision, in_keepout) take effect one
step after the pose (row k's at row k + 1's t), except a decision-mode CSV's decision and reason;
state100 rows hold at their own t_sim; state50 tracks per run id, sorted, duplicates dropped,
invalid lines counted; every reader refuses a file it cannot read with ValueError. Two real
amr_sim CSVs (a decision-mode run with the embedded mock and a short gate-mode run, OS-assigned
ports, RG_STATE_UDP removed) are read as they are written.
"""
import csv
import io
import json
import math
import os
import unittest

import support  # noqa: F401  (sys.path)

import amr_sim  # noqa: E402
from rgisaac import replay_data as rd, wire  # noqa: E402

SCENE_KEYS = wire.SCENE_KEYS


# ------------------------------------------------------------------------------ synthetic logs
def gate_values(k):
    """The column values of gate-CSV row k (start-of-step values a function of k, end-of-step
    values tagged with k so the one-step shift is visible)."""
    return {"t": round(k * 0.1, 3), "x": round(1.0 + 0.1 * k, 4), "y": round(1.0 + 0.05 * k, 4),
            "theta": round(0.01 * k, 4), "v": round(0.02 * k, 4),
            "nearest_m": round(5.0 - 0.01 * k, 4), "range_m": round(5.0 - 0.011 * k, 4),
            "req_vx": 0.5, "req_wz": 0.0, "source": "fleet_planner", "age_ms": 0.0,
            "cert_min_sep_m": 0.0, "goal_x": 6, "goal_y": 1.5,
            "decision": ("ACCEPT", "CLAMP", "REJECT", "STOP")[k % 4], "reason": "R%d" % k,
            "applied_vx": 0.5, "applied_wz": 0.0, "collision": int(k % 5 == 3),
            "in_keepout": int(k % 7 == 4),
            "p0_x": round(11.0 - 0.08 * k, 4), "p0_y": 2.8, "p1_x": 6.15,
            "p1_y": round(9.0 - 0.06 * k, 4), "p2_x": round(1.0 + 0.07 * k, 4), "p2_y": 5.0,
            "motor_vx": 0.5, "motor_wz": 0.0, "gate_state": int(k % 3 != 0),
            "gate_out_reason": k % 6, "gate_latch_reason": k % 13, "frame_cycle_lo": k,
            "stream_age_ms": 1.5, "zero_substeps": 0, "decisions_rx": 1, "contact": int(k == 2),
            "accel": 0.0, "yaw_rate": 0.0, "cat1": 0}


def gate_meta(scenario="slowdown", attack=(8.0, 40.0), **over):
    meta = dict.fromkeys(wire.AMR_GATE_META_KEYS)
    meta.update({"scenario": scenario, "guard": True, "dt": 0.1, "world": [12.0, 10.0],
                 "attack": None if attack is None else list(attack), "collision_m": 0.3,
                 "n_people": 3, "actuation": "gate", "motion": "legacy", "seed": 1,
                 "duration": 1.0, "summary": {}})
    meta.update(over)
    return meta


def write_csv(path, header, rows, meta, comments=()):
    with open(path, "w", newline="") as f:
        f.write(wire.CSV_META_PREFIX + json.dumps(meta) + "\n")
        for line in comments:
            f.write(line + "\n")
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    return path


def rows_of(header, ks, over=None):
    """Rows k of `ks` in `header` order; over: {k: {column: value}} replaces values."""
    out = []
    for k in ks:
        v = gate_values(k)
        v.update((over or {}).get(k, {}))
        out.append([v[c] for c in header])
    return out


def state100_values(k):
    v = {"k": k, "t_sim": round((k + 1) * 0.01, 2), "lag_ms": "not-read", "cpu_ms": "x",
         "x": round(1.0 + 0.001 * k, 4), "y": 1.0, "yaw": round(-3.1 + 0.002 * k, 4),
         "v": round(0.005 * k, 4), "w": 0.0, "wheel_l": "nan", "wheel_r": "nan", "vx": 0.5,
         "wz": 0.0, "why": "PASS", "applied": 1, "age_ms": 3.0, "gate_state": 1,
         "gate_out": 0, "gate_latch": 0, "gate_fresh": k % 3, "frame_flags": 0, "pub_seq": k,
         "boot_epoch": 7, "decision": "ACCEPT", "reason": "R%d" % k, "range_m": 4.0,
         "nearest_m": round(4.0 - 0.001 * k, 4), "p0_x": 11.0, "p0_y": 2.8, "p1_x": 6.15,
         "p1_y": 9.0, "p2_x": 1.0, "p2_y": 5.0, "goal_x": 6, "goal_y": 1.5,
         "collision": int(k == 5), "contact": 0, "keepout": int(k == 6), "render_due": 0,
         "rendered": 0, "frame": -1}
    return v


def state100_meta(scenario="slowdown"):
    meta = dict.fromkeys(wire.STATE100_META_KEYS)
    meta.update({"v": 1, "columns": list(wire.STATE100_COLUMNS), "scenario": scenario,
                 "seed": 1, "duration": 45.0, "dt": 0.01, "batch": 1, "batch_id": "test",
                 "take": 1, "world": "2d", "plant_model": "legacy", "robot": "primitive",
                 "source_commit": "unknown"})
    return meta


RAW = {"why": "PASS", "applied": True, "gate": 1, "out": 0, "latch": 0, "fresh": 2,
       "dec": "ACCEPT", "reason": "-", "range_m": 3.0, "nearest": 3.0, "vx": 0.5, "wz": 0.0,
       "goal": (6, 1.5), "attack": False, "collision": False, "keepout": False}


def rgs1(run, seq, j, scenario="none", **over):
    kw = dict(RAW)
    kw.update({"run": run, "seq": seq, "k": j // wire.SUBSTEPS_PER_STEP, "j": j,
               "x": 1.0 + 0.01 * j, "y": 1.0, "th": 0.001 * j, "v_robot": 0.1,
               "people": [(11.0 - 0.016 * j, 2.8), (6.15, 9.0), (1.0, 5.0)],
               "scenario": scenario})
    kw.update(over)
    return wire.rgs1_encode(wire.rgs1_record(**kw))


def write_text(path, text):
    with open(path, "w") as f:
        f.write(text)
    return path


def write_lines(path, lines):
    with open(path, "wb") as f:
        for line in lines:
            f.write(line + b"\n")
    return path


# ============================================================================= interpolation
def sample(t, x=0.0, y=0.0, th=0.0, v=0.0, **over):
    st = {"t": t, "x": x, "y": y, "th": th, "v_robot": v,
          "people": [[1.0 + t, 2.0], [3.0, 4.0 - t], [5.0, 6.0]], "goal": [6, 1.5], "gate": 1,
          "out": 0, "latch": 0, "fresh": 2, "dec": "ACCEPT", "reason": "-", "range": 2.0,
          "nearest": 2.1, "attack": 0, "collision": 0, "keepout": 0, "scenario": "none"}
    st.update(over)
    return st


class InterpolationTests(unittest.TestCase):
    def test_linear_keys_and_held_keys(self):
        a = sample(1.0, x=0.0, y=10.0, v=0.0, dec="REJECT", gate=0, range=1.5)
        b = sample(2.0, x=1.0, y=12.0, v=1.0, dec="ACCEPT", gate=1, range=2.5)
        st = rd.interpolate_state(a, b, 1.25)
        self.assertEqual(st["t"], 1.25)
        self.assertAlmostEqual(st["x"], 0.25, places=12)
        self.assertAlmostEqual(st["y"], 10.5, places=12)
        self.assertAlmostEqual(st["v_robot"], 0.25, places=12)
        self.assertAlmostEqual(st["people"][0][0], 2.25, places=12)
        self.assertAlmostEqual(st["people"][1][1], 2.75, places=12)
        for key in ("dec", "gate", "range", "goal", "nearest", "scenario", "out", "latch"):
            self.assertEqual(st[key], a[key], key)
        self.assertEqual(list(st), list(a))

    def test_exact_endpoints(self):
        a = sample(0.1, x=0.1, th=3.1416)           # round(pi, 4) > pi: kept as logged
        b = sample(0.3, x=0.3, th=-3.1416)
        self.assertEqual(rd.interpolate_state(a, b, 0.1), a)
        self.assertEqual(rd.interpolate_state(a, b, 0.3), b)
        self.assertEqual(rd.interpolate_state(a, b, 0.3)["x"], 0.3)  # not 0.30000000000000004

    def test_the_heading_takes_the_shorter_arc_through_pi(self):
        a, b = sample(0.0, th=3.0), sample(1.0, th=-3.0)
        prev = a["th"]
        for n in range(1, 100):
            th = rd.interpolate_state(a, b, n / 100.0)["th"]
            self.assertTrue(-math.pi <= th < math.pi, th)
            self.assertGreater(abs(th), 2.99, th)              # never through 0
            self.assertLess(abs(rd.wrap_angle(th - prev)), 0.01)
            prev = th
        mid = rd.interpolate_state(a, b, 0.5)["th"]
        self.assertAlmostEqual(abs(mid), math.pi, places=9)
        self.assertAlmostEqual(rd.interpolate_state(a, b, 0.25)["th"], 3.0 + (math.pi - 3.0) / 2,
                               places=12)
        c, d = sample(0.0, th=-0.2), sample(1.0, th=0.2)        # across 0 the short way too
        self.assertAlmostEqual(rd.interpolate_state(c, d, 0.5)["th"], 0.0, places=12)

    def test_the_result_is_a_copy(self):
        a, b = sample(0.0), sample(1.0)
        for t in (0.0, 0.5, 1.0):
            st = rd.interpolate_state(a, b, t)
            st["people"][0][0] = 99.0
            st["goal"][0] = 99.0
        self.assertEqual(a, sample(0.0))
        self.assertEqual(b, sample(1.0))

    def test_t_outside_the_samples_is_refused(self):
        a, b = sample(1.0), sample(2.0)
        for t in (0.999, 2.001, float("nan"), float("inf"), "1.5", None):
            with self.subTest(t=t), self.assertRaises(ValueError):
                rd.interpolate_state(a, b, t)

    def test_wrap_angle_is_amr_sims(self):
        for a in (0.0, math.pi, -math.pi, 3.2, -3.2, 7.0, -100.0, 1e-12):
            self.assertEqual(rd.wrap_angle(a), amr_sim.wrap(a))
            self.assertEqual(rd.wrap_angle(a), wire.wrap_angle(a))


class FrameTimesTests(unittest.TestCase):
    def test_slots(self):
        ts = rd.frame_times(0.0, 1.0)
        self.assertEqual(len(ts), 26)
        self.assertEqual(ts[:3], [0.0, 0.04, 0.08])
        self.assertEqual(ts[-1], 1.0)
        self.assertEqual(rd.frame_times(0.01, 0.13), [0.01, 0.05, 0.09, 0.13])
        self.assertEqual(rd.frame_times(0.0, 0.039), [0.0])
        self.assertEqual(rd.frame_times(2.0, 2.0), [2.0])
        self.assertEqual(rd.frame_times(1.0, 0.5), [])
        self.assertEqual(len(rd.frame_times(0.0, 45.0)), 45 * wire.VIDEO_RATE + 1)
        self.assertEqual(rd.frame_times(0.0, 1.0, rate=10)[1], 0.1)
        for t in rd.frame_times(0.02, 44.98):
            self.assertEqual(t, round(t, 6))

    def test_refusals(self):
        for kw in ({"rate": 0}, {"rate": 2.5}, {"rate": True}, {"t1": float("inf")},
                   {"t0": float("nan")}, {"t1": 1e9}):
            args = {"t0": 0.0, "t1": 1.0, "rate": 25}
            args.update(kw)
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                rd.frame_times(**args)


class TrackTests(unittest.TestCase):
    def track(self, samples):
        return rd.Track("mem", "run_csv", "none", samples)

    def test_clamped_and_exact_at_every_sample(self):
        samples = [sample(0.1 * k, x=math.sin(k), y=k * k * 0.01, th=rd.wrap_angle(0.7 * k),
                          v=0.1 * k) for k in range(30)]
        tr = self.track(samples)
        self.assertEqual((tr.t0, tr.t1), (0.0, samples[-1]["t"]))
        for s in samples:
            self.assertEqual(tr.at(s["t"]), s)
        self.assertEqual(tr.at(-5.0), samples[0])
        self.assertEqual(tr.at(1e6), samples[-1])

    def test_continuity(self):
        samples = [sample(0.1 * k, x=math.sin(k), y=math.cos(k), th=rd.wrap_angle(0.9 * k),
                          v=0.2 * k) for k in range(20)]
        tr = self.track(samples)
        eps = 1e-7
        for s in samples[1:-1]:
            for t in (s["t"] - eps, s["t"] + eps):
                st = tr.at(t)
                for key in ("x", "y", "v_robot"):
                    self.assertLess(abs(st[key] - s[key]), 1e-4, (key, t))
                self.assertLess(abs(rd.wrap_angle(st["th"] - s["th"])), 1e-4)
                self.assertLess(abs(st["people"][0][0] - s["people"][0][0]), 1e-4)
        prev = tr.at(0.0)                           # 25 frame slots per s: small steps only
        for t in rd.frame_times(tr.t0, tr.t1):
            st = tr.at(t)
            self.assertLess(abs(st["x"] - prev["x"]), 0.5)
            self.assertLess(abs(rd.wrap_angle(st["th"] - prev["th"])), 0.5)
            prev = st

    def test_a_heading_across_pi_over_frame_slots(self):
        ths = [2.9, 3.05, 3.1416, -3.05, -2.9]
        tr = self.track([sample(0.1 * k, th=th) for k, th in enumerate(ths)])
        prev = None
        for t in rd.frame_times(tr.t0, tr.t1):
            th = tr.at(t)["th"]
            self.assertGreater(abs(th), 2.85)
            if prev is not None:
                self.assertLess(abs(rd.wrap_angle(th - prev)), 0.1)
            prev = th

    def test_refusals(self):
        with self.assertRaises(ValueError):
            rd.Track("mem", "other", "none", [sample(0.0)])
        with self.assertRaises(ValueError):
            rd.Track("mem", "run_csv", "unknown", [sample(0.0)])
        with self.assertRaises(ValueError):
            rd.Track("mem", "run_csv", "none", [])
        with self.assertRaises(ValueError):
            rd.Track("mem", "run_csv", "none", [sample(0.1), sample(0.1)])
        with self.assertRaises(ValueError):
            self.track([sample(0.0)]).at(float("nan"))
        tr = self.track([sample(0.0)])
        self.assertEqual(tr.at(3.0), sample(0.0))
        self.assertEqual(tr.counters, {"rows": 1, "skipped": 0})
        self.assertIsNone(tr.segment)


# ============================================================================== run CSV
class RunCsvTests(unittest.TestCase):
    def setUp(self):
        self.tmp_ctx = support.temp_dir()
        self.tmp = self.tmp_ctx.__enter__()
        self.addCleanup(self.tmp_ctx.__exit__, None, None, None)

    def path(self, name):
        return os.path.join(self.tmp, name)

    def gate_csv(self, ks=range(6), header=wire.AMR_GATE_CSV_COLUMNS, meta=None, over=None):
        return write_csv(self.path("gate.csv"), header, rows_of(header, ks, over),
                         gate_meta() if meta is None else meta)

    def test_pose_at_the_step_start_and_end_of_step_values_one_step_later(self):
        tr = rd.read_run_csv(self.gate_csv())
        self.assertEqual((tr.kind, tr.scenario, tr.run), ("run_csv", "slowdown", None))
        self.assertEqual(tr.counters, {"rows": 6, "skipped": 0})
        self.assertEqual(tr.meta["actuation"], "gate")
        for k, s in enumerate(tr.samples):
            v = gate_values(k)
            self.assertEqual(tuple(s), SCENE_KEYS)
            self.assertEqual((s["t"], s["x"], s["y"], s["th"], s["v_robot"]),
                             (v["t"], v["x"], v["y"], v["theta"], v["v"]))
            self.assertEqual(s["people"], [[v["p0_x"], v["p0_y"]], [v["p1_x"], v["p1_y"]],
                                           [v["p2_x"], v["p2_y"]]])
            self.assertEqual((s["goal"], s["range"], s["nearest"]),
                             ([6.0, 1.5], v["range_m"], v["nearest_m"]))
            self.assertEqual(s["fresh"], -1)
            if k == 0:
                self.assertEqual({key: s[key] for key in rd.UNKNOWN_END}, rd.UNKNOWN_END)
                continue
            p = gate_values(k - 1)                  # row k-1's end of step, at row k's t
            self.assertEqual((s["dec"], s["reason"], s["gate"], s["out"], s["latch"],
                              s["collision"], s["keepout"]),
                             (p["decision"], p["reason"], p["gate_state"], p["gate_out_reason"],
                              p["gate_latch_reason"], p["collision"], p["in_keepout"]))
        self.assertNotIn("R5", [s["reason"] for s in tr.samples])   # the last row's: not shown

    def test_end_of_step_values_hold_until_the_next_row(self):
        tr = rd.read_run_csv(self.gate_csv())
        for t in rd.frame_times(tr.t0, tr.t1):
            k = int(round(t * 1000)) // 100         # the row at or before t
            want = "-" if k == 0 else "R%d" % (k - 1)
            self.assertEqual(tr.at(t)["reason"], want, t)

    def test_the_column_timing_follows_wire(self):
        start = ("t", "x", "y", "theta", "v", "nearest_m", "range_m", "goal_x", "goal_y") \
            + tuple("p%d_%s" % (i, c) for i in range(3) for c in "xy")
        end = ("decision", "reason", "collision", "in_keepout", "gate_state", "gate_out_reason",
               "gate_latch_reason")
        self.assertTrue(set(start) <= set(wire.RUN_CSV_START_COLUMNS))
        self.assertTrue(set(end) <= set(wire.RUN_CSV_END_COLUMNS))

    def test_the_runners_run_csv_and_the_tuned_columns(self):
        header = wire.RUN_CSV_COLUMNS
        tr = rd.read_run_csv(write_csv(self.path("none_run.csv"), header,
                                       rows_of(header, range(3)), gate_meta(
                                           appended_columns={"contact": wire.CONTACT_NOTE})))
        self.assertEqual(len(tr.samples), 3)
        self.assertNotIn("contact", tr.samples[0])
        tuned = wire.AMR_BASE_COLUMNS + ("accel", "yaw_rate", "cat1") + wire.AMR_GATE_COLUMNS
        tr2 = rd.read_run_csv(write_csv(self.path("t.csv"), tuned, rows_of(tuned, range(3)),
                                        gate_meta()))
        self.assertEqual([s["x"] for s in tr2.samples], [s["x"] for s in tr.samples])

    def test_a_decision_mode_csv(self):
        header = wire.AMR_BASE_COLUMNS
        meta = {"scenario": "scene_text", "guard": True, "dt": 0.1, "attack": [8.0, 40.0]}
        tr = rd.read_run_csv(write_csv(self.path("dec.csv"), header, rows_of(header, range(5)),
                                       meta))
        for k, s in enumerate(tr.samples):
            v = gate_values(k)
            self.assertEqual((s["dec"], s["reason"]), (v["decision"], v["reason"]))  # own row
            self.assertEqual((s["gate"], s["out"], s["latch"], s["fresh"]), (-1, -1, -1, -1))
            want = (0, 0) if k == 0 else (gate_values(k - 1)["collision"],
                                          gate_values(k - 1)["in_keepout"])
            self.assertEqual((s["collision"], s["keepout"]), want)

    def test_the_attack_window_at_the_samples_t(self):
        ks = (79, 80, 399, 400)
        tr = rd.read_run_csv(self.gate_csv(ks=ks))
        self.assertEqual([s["attack"] for s in tr.samples], [0, 1, 1, 0])
        tr = rd.read_run_csv(self.gate_csv(ks=ks, meta=gate_meta("none", attack=None)))
        self.assertEqual([s["attack"] for s in tr.samples], [0, 0, 0, 0])
        meta = gate_meta("geofence")
        del meta["attack"]                          # no key: amr_sim's own window
        tr = rd.read_run_csv(self.gate_csv(ks=ks, meta=meta))
        self.assertEqual([s["attack"] for s in tr.samples], [0, 1, 1, 0])
        tr = rd.read_run_csv(self.gate_csv(ks=ks, meta=gate_meta(attack=(1.0, 8.0))))
        self.assertEqual([s["attack"] for s in tr.samples], [1, 0, 0, 0])

    def test_skipped_rows_are_counted(self):
        header = wire.AMR_GATE_CSV_COLUMNS
        rows = rows_of(header, range(8), {2: {"x": "nan"}, 4: {"gate_state": 2},
                                          5: {"collision": "yes"}})
        rows.insert(3, rows[1])                     # a repeated t
        rows.insert(7, rows[6][:-1])                # a short row
        path = write_csv(self.path("bad.csv"), header, rows, gate_meta(),
                         comments=("# a comment line", ""))
        with open(path, "a") as f:
            f.write("\n# trailing comment\n")
        tr = rd.read_run_csv(path)
        self.assertEqual(tr.counters, {"rows": 10, "skipped": 5})
        self.assertEqual([s["t"] for s in tr.samples], [0.0, 0.1, 0.3, 0.6, 0.7])
        # after a gap the next sample carries the end of the row before the gap
        self.assertEqual([s["reason"] for s in tr.samples], ["-", "R0", "R1", "R3", "R6"])

    def test_refusals(self):
        header = wire.AMR_GATE_CSV_COLUMNS
        good = rows_of(header, range(2))
        cases = {
            "no meta line": lambda p: write_text(p, ",".join(header) + "\n"),
            "meta not json": lambda p: write_text(p, "# meta {nope\n" + ",".join(header)),
            "meta not an object": lambda p: write_csv(p, header, good, [1, 2]),
            "no header": lambda p: write_text(p, "# meta {\"scenario\": \"none\"}\n"),
            "base column missing": lambda p: write_csv(
                p, tuple(c for c in header if c != "theta"),
                rows_of(tuple(c for c in header if c != "theta"), range(2)), gate_meta()),
            "some gate columns": lambda p: write_csv(
                p, header[:-2], rows_of(header[:-2], range(2)), gate_meta()),
            "gate meta without gate columns": lambda p: write_csv(
                p, wire.AMR_BASE_COLUMNS, rows_of(wire.AMR_BASE_COLUMNS, range(2)), gate_meta()),
            "unknown scenario": lambda p: write_csv(p, header, good, gate_meta("sim5")),
            "bad attack window": lambda p: write_csv(p, header, good, gate_meta(attack=(40, 8))),
            "attack not a pair": lambda p: write_csv(p, header, good, gate_meta(attack=(8,))),
            "repeated column": lambda p: write_csv(p, header + ("x",), [r + [1] for r in good],
                                                   gate_meta()),
            "no usable row": lambda p: write_csv(p, header, rows_of(header, [0], {0: {
                "t": "nan"}}), gate_meta()),
        }
        for name, make in cases.items():
            path = self.path(name.replace(" ", "_") + ".csv")
            make(path)
            with self.subTest(case=name), self.assertRaises(ValueError):
                rd.read_run_csv(path)

    def test_a_truncated_or_damaged_copy_is_refused(self):
        """With the meta's summary "steps" (amr_sim and the runner write the file once, at the
        end, one row per step) the data rows must be exactly that many and all usable: a copy
        cut short, cut inside its last row, with a row too many or a damaged row is refused;
        without an int "steps" nothing is checked."""
        header = wire.AMR_GATE_CSV_COLUMNS
        meta = gate_meta(summary={"steps": 6})
        full = write_csv(self.path("full.csv"), header, rows_of(header, range(6)), meta)
        tr = rd.read_run_csv(full)
        self.assertEqual((len(tr.samples), tr.counters), (6, {"rows": 6, "skipped": 0}))
        with open(full, "rb") as f:
            data = f.read()
        cases = {
            "rows missing at the end": write_csv(self.path("short.csv"), header,
                                                 rows_of(header, range(4)), meta),
            "cut inside the last row": self.path("cut.csv"),
            "a row too many": write_csv(self.path("long.csv"), header,
                                        rows_of(header, range(7)), meta),
            "a damaged row": write_csv(self.path("damaged.csv"), header,
                                       rows_of(header, range(6), {3: {"x": "nan"}}), meta),
        }
        with open(cases["cut inside the last row"], "wb") as f:
            f.write(data[:-40])
        for name, path in cases.items():
            with self.subTest(case=name):
                with self.assertRaisesRegex(ValueError, "truncated or damaged"):
                    rd.read_run_csv(path)
                with self.assertRaisesRegex(ValueError, "truncated or damaged"):
                    rd.read_any(path)
        for summary in ({}, {"steps": "6"}, {"steps": True}, None):
            path = write_csv(self.path("unchecked.csv"), header, rows_of(header, range(4)),
                             gate_meta(summary=summary))
            with self.subTest(summary=summary):
                self.assertEqual(len(rd.read_run_csv(path).samples), 4)

    def test_a_heading_outside_pi_is_wrapped(self):
        tr = rd.read_run_csv(self.gate_csv(ks=range(3), over={1: {"theta": 3.1416},
                                                              2: {"theta": 4.0}}))
        self.assertEqual(tr.samples[1]["th"], 3.1416)           # amr_sim's rounding: kept
        self.assertAlmostEqual(tr.samples[2]["th"], 4.0 - 2 * math.pi, places=12)

    def test_determinism(self):
        path = self.gate_csv(ks=range(20))
        a, b = rd.read_run_csv(path), rd.read_run_csv(path)
        self.assertEqual(a.samples, b.samples)
        ts = rd.frame_times(a.t0, a.t1)
        self.assertEqual([a.at(t) for t in ts], [b.at(t) for t in ts])


class RealAmrSimCsvTests(unittest.TestCase):
    """amr_sim's own CSVs, read as written: a decision-mode run (embedded mock, legacy, 2 s of
    sim time) and a 0.5 s gate-mode run with nothing answering (as test_contract runs it)."""

    @classmethod
    def setUpClass(cls):
        cls.tmp_ctx = support.temp_dir()
        cls.tmp = cls.tmp_ctx.__enter__()
        cls.dec_csv = os.path.join(cls.tmp, "sim5_scene_text.csv")
        with support.no_state_tap():
            cls.dec = amr_sim.run("scene_text", True, None, 1, 2.0, cls.dec_csv,
                                  support.free_udp_port(), support.free_udp_port(),
                                  motion="legacy")
        cls.gate_csv = os.path.join(cls.tmp, "none_run.csv")
        sink = support.bound_udp_socket()
        try:
            with support.no_state_tap():
                amr_sim.run("none", True, qnx_ip="127.0.0.1", seed=1, duration=0.5,
                            csv_path=cls.gate_csv, proposal_port=sink.getsockname()[1],
                            decision_port=support.free_udp_port(), realtime=True,
                            motion="legacy", actuation="gate",
                            motor_port=support.free_udp_port(), status=io.StringIO())
        finally:
            sink.close()

    @classmethod
    def tearDownClass(cls):
        cls.tmp_ctx.__exit__(None, None, None)

    @staticmethod
    def raw_rows(path):
        with open(path, newline="") as f:
            f.readline()
            rows = list(csv.DictReader(f))
        return rows

    def test_the_decision_mode_run(self):
        tr = rd.read_any(self.dec_csv)[0]
        rows = self.raw_rows(self.dec_csv)
        self.assertEqual(len(tr.samples), 20)
        self.assertEqual(tr.counters, {"rows": 20, "skipped": 0})
        s0 = tr.samples[0]                          # the pose at the step start: the start pose
        self.assertEqual((s0["t"], s0["x"], s0["y"], s0["th"]), (0.0,) + wire.ROBOT_START)
        for s, row in zip(tr.samples, rows):
            self.assertEqual((s["t"], s["x"], s["y"], s["th"], s["v_robot"]),
                             tuple(float(row[c]) for c in ("t", "x", "y", "theta", "v")))
            self.assertEqual((s["dec"], s["reason"]), (row["decision"], row["reason"]))
            self.assertEqual(s["scenario"], "scene_text")
        moved = [s for s in tr.samples if (s["x"], s["y"]) != wire.ROBOT_START[:2]]
        self.assertTrue(moved, "the robot never moved in the decision-mode run")

    def test_the_gate_mode_run(self):
        tr = rd.read_any(self.gate_csv)[0]
        self.assertEqual(len(tr.samples), wire.take_steps(0.5))
        for s in tr.samples:
            self.assertEqual((s["gate"], s["out"], s["latch"], s["fresh"]), (-1, -1, -1, -1))
            self.assertEqual((s["dec"], s["reason"], s["attack"]), ("NONE", "-", 0))
            self.assertEqual((s["x"], s["y"]), wire.ROBOT_START[:2])   # no RGM1: never moved
        self.assertEqual(tr.meta["actuation"], "gate")
        self.assertEqual(tr.meta["summary"]["steps"], len(tr.samples))

    def test_a_cut_copy_of_the_gate_mode_run_is_refused(self):
        """amr_sim's own gate CSV, its last row or its last two rows cut off (as an interrupted
        copy leaves it): refused, where before it was read as a shorter run."""
        with open(self.gate_csv, "rb") as f:
            data = f.read()
        last = data.rstrip(b"\n").rfind(b"\n") + 1
        for name, cut in (("inside the last row", data[:last + 5]),
                          ("the last row", data[:last]),
                          ("the last two rows", data[:data[:last - 1].rfind(b"\n") + 1])):
            path = os.path.join(self.tmp, "cut_%d.csv" % len(cut))
            with open(path, "wb") as f:
                f.write(cut)
            with self.subTest(cut=name), self.assertRaisesRegex(ValueError, "truncated"):
                rd.read_any(path)


# ============================================================================== state100
class State100Tests(unittest.TestCase):
    def setUp(self):
        self.tmp_ctx = support.temp_dir()
        self.tmp = self.tmp_ctx.__enter__()
        self.addCleanup(self.tmp_ctx.__exit__, None, None, None)

    def write(self, ks, scenario="slowdown", over=None, name="slowdown_state100.csv"):
        header = wire.STATE100_COLUMNS
        rows = []
        for k in ks:
            v = state100_values(k)
            v.update((over or {}).get(k, {}))
            rows.append([v[c] for c in header])
        return write_csv(os.path.join(self.tmp, name), header, rows, state100_meta(scenario))

    def test_every_column_holds_at_its_own_t_sim(self):
        tr = rd.read_any(self.write(range(10)))[0]
        self.assertEqual((tr.kind, tr.scenario, tr.counters), ("state100", "slowdown",
                                                               {"rows": 10, "skipped": 0}))
        for k, s in enumerate(tr.samples):
            v = state100_values(k)
            self.assertEqual(tuple(s), SCENE_KEYS)
            self.assertEqual((s["t"], s["x"], s["th"], s["v_robot"], s["fresh"], s["reason"],
                              s["collision"], s["keepout"], s["nearest"]),
                             (v["t_sim"], v["x"], v["yaw"], v["v"], v["gate_fresh"], v["reason"],
                              v["collision"], v["keepout"], v["nearest_m"]))
            self.assertEqual((s["gate"], s["out"], s["latch"], s["dec"]), (1, 0, 0, "ACCEPT"))
        self.assertEqual(tr.t0, 0.01)

    def test_attack_at_the_ticks_step_start(self):
        tr = rd.read_any(self.write((798, 799, 800, 801, 3999, 4000)))[0]
        self.assertEqual([(s["t"], s["attack"]) for s in tr.samples],
                         [(7.99, 0), (8.0, 0), (8.01, 1), (8.02, 1), (40.0, 1), (40.01, 0)])
        tr = rd.read_any(self.write((800, 801), scenario="none", name="none_state100.csv"))[0]
        self.assertEqual([s["attack"] for s in tr.samples], [0, 0])

    def test_skipped_rows(self):
        tr = rd.read_any(self.write(range(6), over={1: {"x": "nan"}, 2: {"t_sim": 0.5},
                                                    3: {"gate_state": 3}}))[0]
        self.assertEqual(tr.counters, {"rows": 6, "skipped": 3})
        self.assertEqual([s["t"] for s in tr.samples], [0.01, 0.05, 0.06])

    def test_refusals(self):
        header = tuple(c for c in wire.STATE100_COLUMNS if c != "yaw")
        path = write_csv(os.path.join(self.tmp, "x_state100.csv"), header, [], state100_meta())
        with self.assertRaises(ValueError):
            rd.read_state100(path)
        meta = state100_meta()
        meta["scenario"] = None
        path = write_csv(os.path.join(self.tmp, "y_state100.csv"), wire.STATE100_COLUMNS, [], meta)
        with self.assertRaises(ValueError):
            rd.read_state100(path)
        with self.assertRaises(ValueError):         # a header and no row
            rd.read_state100(self.write([]))


# ============================================================================== state50
class State50Tests(unittest.TestCase):
    def setUp(self):
        self.tmp_ctx = support.temp_dir()
        self.tmp = self.tmp_ctx.__enter__()
        self.addCleanup(self.tmp_ctx.__exit__, None, None, None)
        self.path = os.path.join(self.tmp, wire.FILE_STATE50)

    def test_runs_order_duplicates_and_invalid_lines(self):
        r1, r2 = 1733212345678, 1733212399999
        lines = [b"garbage before the first record",
                 rgs1(r1, 1, 0), rgs1(r1, 3, 2), rgs1(r1, 2, 1),          # out of order
                 rgs1(r1, 3, 2),                                           # duplicate (run, seq)
                 b"{\"v\": 1}",                                            # invalid
                 rgs1(r2, 1, 0, scenario="slowdown"),
                 rgs1(r1, 4, 3),                                           # r1 again: its track
                 rgs1(r2, 2, 1, scenario="slowdown").replace(b",", b", "),  # not canonical
                 rgs1(r2, 3, 2, scenario="slowdown"),
                 b""]                                                      # a blank line
        write_lines(self.path, lines)
        tracks = rd.read_any(self.path)
        self.assertEqual([t.run for t in tracks], [r1, r2])
        a, b = tracks
        self.assertEqual((a.kind, a.scenario, b.scenario), ("state50", "none", "slowdown"))
        self.assertEqual([s["seq"] for s in a.samples], [1, 2, 3, 4])
        self.assertEqual([s["t"] for s in a.samples], [0.02, 0.04, 0.06, 0.08])
        self.assertEqual([s["j"] for s in b.samples], [0, 2])
        self.assertEqual(tuple(a.samples[0]), wire.RGS1_KEYS)              # every key kept
        self.assertTrue(set(SCENE_KEYS) <= set(a.samples[0]))
        # an undecodable line belongs to the run of the latest valid line before it: r1 has
        # its 5 records, the leading garbage, the duplicate, the invalid object and the
        # non-canonical line (it follows an r1 record); r2 its 2 records and the blank line
        self.assertEqual(a.counters, {"rows": 8, "skipped": 4})
        self.assertEqual(b.counters, {"rows": 3, "skipped": 1})
        self.assertEqual(a.meta, {})

    def test_records_of_the_same_t_keep_the_first(self):
        write_lines(self.path, [rgs1(7, 1, 0), rgs1(7, 2, 0, x=5.0), rgs1(7, 3, 1)])
        tr = rd.read_state50(self.path)[0]
        self.assertEqual([s["seq"] for s in tr.samples], [1, 3])
        self.assertEqual(tr.counters, {"rows": 3, "skipped": 1})

    def test_the_end_of_substep_time(self):
        write_lines(self.path, [rgs1(7, n + 1, j) for n, j in enumerate((4, 9, 14))])
        tr = rd.read_state50(self.path)[0]
        self.assertEqual([s["t"] for s in tr.samples], [0.1, 0.2, 0.3])    # = run.csv rows 1..3
        self.assertEqual(tr.at(0.15)["x"], (tr.samples[0]["x"] + tr.samples[1]["x"]) / 2)

    def test_refusals(self):
        write_lines(self.path, [])
        with self.assertRaises(ValueError):
            rd.read_state50(self.path)
        write_lines(self.path, [b"not json", b"{}"])
        with self.assertRaises(ValueError):
            rd.read_state50(self.path)


# ============================================================================== kinds
class KindTests(unittest.TestCase):
    def test_detect_kind(self):
        cases = {"sim5_none.csv": "run_csv", "kill9.csv": "run_csv", "none_run.csv": "run_csv",
                 "/in/a/slowdown_state100.csv": "state100", "state50.jsonl": "state50",
                 "X.JSONL": "state50", "dec.CSV": "run_csv", "none_STATE100.csv": "state100"}
        for name, kind in cases.items():
            self.assertEqual(rd.detect_kind(name), kind, name)
        for bad in ("run.txt", "state50.json", "csv", ""):
            with self.subTest(name=bad), self.assertRaises(ValueError):
                rd.detect_kind(bad)

    def test_read_any(self):
        with support.temp_dir() as tmp:
            path = write_csv(os.path.join(tmp, "run.txt"), wire.AMR_GATE_CSV_COLUMNS,
                             rows_of(wire.AMR_GATE_CSV_COLUMNS, range(2)), gate_meta())
            with self.assertRaises(ValueError):
                rd.read_any(path)                   # auto: the name tells nothing
            tracks = rd.read_any(path, "run_csv")
            self.assertEqual([t.kind for t in tracks], ["run_csv"])
            with self.assertRaises(ValueError):
                rd.read_any(path, "csv")
            with self.assertRaises(OSError):
                rd.read_any(os.path.join(tmp, "missing.csv"))
        self.assertEqual(rd.KINDS, ("run_csv", "state100", "state50"))


if __name__ == "__main__":
    unittest.main()
