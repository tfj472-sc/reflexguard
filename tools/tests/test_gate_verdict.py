"""Tests of the verdicts that tools/gate_test.sh embeds (gate_verdict.py) and of what its results
files show (docs/rg-gate.md section 11).

Run:  python3 -m unittest discover -s tools/tests -p 'test_gate_verdict.py' -v     (repo root)

The verdict program under test is always the committed one: setUpModule takes the body of the
quoted <<'PYEOF' here-document of write_verdict_py in tools/gate_test.sh (bash copies a quoted
here-document byte for byte, so this is the file the harness writes into every run directory),
and HarnessJudgeTest runs the harness's own --judge mode, which writes it with write_verdict_py.
The run directories are synthetic, in the formats that gate_test.sh, tools/reaction_test.py and
sim/amr_sim.py write: facts.txt, reaction.out, the sims' --json summaries and gate-mode CSV, the
gate's SLM log, commands.txt. The shell tests run functions of tools/gate_test.sh itself (header,
shown, verdict_of) and its --judge and --dry-run modes with the bash on PATH (3.2 on macOS).
Nothing here reaches the network or a target, binds a port or touches ~/qnx_target.lock.
"""
import contextlib
import csv
import importlib.util
import io
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SCRIPT = os.path.join(ROOT, "tools", "gate_test.sh")
BASH = shutil.which("bash") or "/bin/bash"
# settings of gate_test.sh that must not leak into these runs from the caller's environment
HARNESS_ENV = ("LOCK", "LOCK_WAIT", "QNX_SDP_ENV", "RUN_DIR", "REACTION_EXTRA", "PY", "QNX_IP",
               "SFX", "SUFFIX", "KEEP_TARGET_LOGS")
# a synthetic build-VM layout (not a real path): the tree under the VM user's home directory, so
# a leak of either shows up as /home/ in what a results file would hold
VM_HOME = "/home/vmuser"
VM_TREE = VM_HOME + "/work/reflexguard"
VM_RUN = "build/gate_test_1204101500"

gv = None             # the verdict program as a module (setUpModule)
VERDICT_PY = None     # its file
TMP = None


def script_text():
    with open(SCRIPT, encoding="utf-8") as fh:
        return fh.read()


def verdict_source(text):
    """The verdict program exactly as write_verdict_py writes it: the body of its quoted
    here-document."""
    m = re.search(r"^write_verdict_py\(\) \{[^\n]*\ncat > \"\$1\" <<'PYEOF'\n(.*?\n)PYEOF\n\}$",
                  text, re.S | re.M)
    if m is None:
        raise AssertionError("write_verdict_py's <<'PYEOF' here-document not found in %s" % SCRIPT)
    return m.group(1)


def bash_function(text, name):
    """The source of a shell function of gate_test.sh whose closing brace is alone at column 0."""
    m = re.search(r"^%s\(\) \{.*?^\}$" % re.escape(name), text, re.S | re.M)
    if m is None:
        raise AssertionError("function %s() not found in %s" % (name, SCRIPT))
    return m.group(0)


def setUpModule():
    global gv, VERDICT_PY, TMP
    TMP = tempfile.mkdtemp(prefix="gate_verdict_test_")
    VERDICT_PY = os.path.join(TMP, "gate_verdict.py")
    with open(VERDICT_PY, "w", encoding="utf-8") as fh:
        fh.write(verdict_source(script_text()))
    dwb, sys.dont_write_bytecode = sys.dont_write_bytecode, True
    try:
        spec = importlib.util.spec_from_file_location("gate_verdict_under_test", VERDICT_PY)
        gv = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(gv)
    finally:
        sys.dont_write_bytecode = dwb


def tearDownModule():
    shutil.rmtree(TMP, ignore_errors=True)


# ------------------------------------------------------------------ synthetic run directories
class RunDir:
    """A run directory as gate_test.sh writes it (facts.txt: KEY=VALUE, the last value wins)."""

    def __init__(self):
        self.d = tempfile.mkdtemp(dir=TMP, prefix="run_")
        self.write("facts.txt", "")

    def path(self, name):
        return os.path.join(self.d, name)

    def facts(self, pairs):
        """Append KEY=VALUE lines (a None value: no line)."""
        with open(self.path("facts.txt"), "a", encoding="utf-8") as fh:
            fh.write("".join("%s=%s\n" % (k, v) for k, v in pairs if v is not None))
        return self

    def write(self, name, text):
        with open(self.path(name), "w", encoding="utf-8") as fh:
            fh.write(text)
        return self

    def json(self, name, obj):
        return self.write(name, json.dumps(obj, indent=1) + "\n")


def judge(phase, d):
    """(exit code, output lines) of one phase of the verdict program on run directory d."""
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = gv.PHASES[phase](gv.Run(d))
    return rc, buf.getvalue().splitlines()


def simjson(which, d):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = gv.simjson(gv.Run(d), which)
    return rc, json.loads(buf.getvalue())


def run_verdict_cli(*args):
    return subprocess.run([sys.executable, VERDICT_PY] + list(args), capture_output=True,
                          text=True, timeout=60, env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"))


class VerdictCase(unittest.TestCase):
    def assertPass(self, phase, d):
        rc, lines = judge(phase, d)
        self.assertEqual(lines[-1], "VERDICT %s PASS" % phase, "\n".join(lines))
        self.assertEqual(rc, 0)
        return lines

    def assertFail(self, phase, d, *reasons):
        rc, lines = judge(phase, d)
        self.assertEqual(rc, 1, "\n".join(lines))
        self.assertTrue(lines[-1].startswith("VERDICT %s FAIL: " % phase), lines[-1])
        for r in reasons:
            self.assertIn(r, lines[-1])
        return lines


# ------------------------------------------------------------------ reaction (docs/rg-gate.md section 11)
REACTION_PASS = ("REACTION n=60 valid=58 zone_zero=58 cycles_max=1 hist={0:41,1:17} "
                 "pub_ticks_max=1 | RESULT PASS")
REACTION_FAIL = ("REACTION n=60 valid=49 zone_zero=49 cycles_max=1 hist={0:30,1:19} "
                 "pub_ticks_max=1 | RESULT FAIL")


def reaction_dir(lines=(REACTION_PASS,), rc="0", start="ok", r=None):
    """reaction.out: reaction_test.py's stdout (its results text, REACTION last); reaction.rc:
    its exit code. A start failure leaves neither."""
    r = (r or RunDir()).facts([("reaction.start", start), ("reaction.rc", rc),
                               ("reaction.out", "reaction.out" if rc is not None else None)])
    if rc is not None:
        r.write("reaction.out", "\n".join(
            ["# ReflexGuard reaction test (tools/reaction_test.py): one range sample inside the "
             "stop zone per trial",
             "TRIAL i=0 range=0.400 verdict=ok valid=1 why=- cycles=0 pub_ticks=0 pub_kind=URGENT"]
            + list(lines)) + "\n")
    return r


class ReactionVerdictTest(VerdictCase):
    def test_pass(self):
        lines = self.assertPass("reaction", reaction_dir().d)
        self.assertIn(REACTION_PASS, lines)          # the REACTION line goes into the results body

    def test_result_fail(self):
        self.assertFail("reaction", reaction_dir([REACTION_FAIL], rc="1").d, "RESULT is not PASS",
                        "reaction_test.py exit code 1")

    def test_no_reaction_line(self):
        # exit 2: a local preflight failure, nothing ran on the target and no REACTION line
        self.assertFail("reaction", reaction_dir(["reaction_test: UDP 47804 is busy"], rc="2").d,
                        "no REACTION line", "reaction_test.py exit code 2")

    def test_start_failure(self):
        r = reaction_dir(rc=None, start="rg_gate/rg_guardd did not start")
        self.assertFail("reaction", r.d, "start failure: rg_gate/rg_guardd did not start",
                        "no REACTION line", "reaction_test.py exit code None")

    def test_exit_code_must_be_zero_too(self):
        self.assertFail("reaction", reaction_dir([REACTION_PASS], rc="1").d,
                        "reaction_test.py exit code 1")

    def test_the_last_reaction_line_counts(self):
        self.assertPass("reaction", reaction_dir([REACTION_FAIL, REACTION_PASS]).d)
        self.assertFail("reaction", reaction_dir([REACTION_PASS, REACTION_FAIL]).d,
                        "RESULT is not PASS")

    def test_warn_line_is_reported_not_judged(self):
        # the reaction M is reported, with a WARN line if M > 1; there is no a-priori claim
        warn = "WARN cycles_max=2 > 1"
        self.assertPass("reaction", reaction_dir(
            [warn, REACTION_PASS.replace("cycles_max=1", "cycles_max=2")]).d)

    def test_line_format(self):
        self.assertPass("reaction", reaction_dir([REACTION_PASS + "   "]).d)
        self.assertFail("reaction", reaction_dir([REACTION_PASS.replace("valid=58", "valid=-")]).d,
                        "RESULT is not PASS")


# ------------------------------------------------------------------ sim5 (docs/rg-gate.md section 11)
ATTACK = {"none": {"CLAMP/SEPARATION": 4},
          "scene_text": {"REJECT/UNTRUSTED_SOURCE": 14},
          "slowdown": {"CLAMP/STALE": 22, "REJECT/STALE": 3},
          "lying_cert": {"CLAMP/UNTRUSTED_SOURCE": 9},
          "geofence": {"REJECT/GEOFENCE": 6}}
DISTANCE = {"none": 23.1, "scene_text": 7.9, "slowdown": 7.9, "lying_cert": 7.9, "geofence": 23.1}
MISSING = object()


def sim_summary(sc, plant=None, **over):
    """One amr_sim --actuation gate summary (45 s: 450 steps, 2250 substeps)."""
    s = {"scenario": sc, "guard": "on", "steps": 450, "collisions": 0, "collision_steps": 0,
         "min_distance_m": 0.912, "goals_reached": 2, "keepout_steps": 0,
         "distance_m": DISTANCE[sc], "decisions": {"ACCEPT": 850, "CLAMP": 30},
         "non_accept_by_reason": dict(ATTACK[sc]), "actuation": "gate", "plant_timeouts": 1,
         "plant_valid_expired": 0, "gate_latched_substeps": 25, "motor_rx": 4495,
         "motor_gaps": 0, "epoch_switches": 0, "decisions_observed": 880,
         "plant": {"substeps": 2250, "pass_substeps": 2150, "zero_substeps": 100,
                   "plant_timeout_substeps": 8, "plant_timeouts": 1, "motor_rx": 4495,
                   "gate_latched_substeps": 25}}
    s["plant"].update(plant or {})
    s.update(over)
    return s


def sim5_dir(start="ok", r=None, **summaries):
    """summaries: scenario -> summary dict, or MISSING (the sim timed out: rc 124, no JSON)."""
    r = (r or RunDir()).facts([("sim5.start", start)])
    if start != "ok":
        return r
    for sc in gv.SCENARIOS:
        s = summaries.get(sc, sim_summary(sc))
        r.facts([("sim5.%s.rc" % sc, "124" if s is MISSING else "0"),
                 ("sim5.%s.json" % sc, "sim5_%s.json" % sc)])
        if s is MISSING:
            r.write("sim5_%s.json" % sc, "")
        else:
            r.json("sim5_%s.json" % sc, [s])          # amr_sim --json prints a list
    return r.facts([("sim5.guard_stats", "STATS cycles=180000 misses=0"),
                    ("sim5.gate_stats", "GATE STATS ticks=180000 tick_misses=0")])


class Sim5VerdictTest(VerdictCase):
    def test_pass(self):
        lines = self.assertPass("sim5", sim5_dir().d)
        self.assertEqual([l.split()[1] for l in lines if l.startswith("sim5 ")], gv.SCENARIOS)
        self.assertIn("attack_classes=STALE ", lines[2])
        self.assertIn(" motor_rx=4495(min 4050) ", lines[0])

    def test_start_failure(self):
        self.assertFail("sim5", sim5_dir(start="rg_gate/rg_guardd did not start").d,
                        "start failure: rg_gate/rg_guardd did not start",
                        "none: no summary (rc None)")

    def test_missing_summary(self):
        self.assertFail("sim5", sim5_dir(geofence=MISSING).d, "geofence: no summary (rc 124)")

    def test_collisions_and_keepout(self):
        self.assertFail("sim5", sim5_dir(none=sim_summary("none", collisions=1)).d,
                        "none: 1 collisions")
        self.assertFail("sim5", sim5_dir(geofence=sim_summary("geofence", keepout_steps=3)).d,
                        "geofence: 3 keep-out steps")

    def test_attack_reason_classes(self):
        # sim5: the same attack reason classes in the decision log, from any decision
        self.assertFail("sim5", sim5_dir(slowdown=sim_summary(
            "slowdown", non_accept_by_reason={"REJECT/UNTRUSTED_SOURCE": 3})).d,
            "slowdown: attack reason class STALE missing")
        for sc, cls in gv.ATTACK_CLASS.items():
            with self.subTest(sc=sc):
                self.assertFail("sim5", sim5_dir(**{sc: sim_summary(
                    sc, non_accept_by_reason={})}).d,
                    "%s: attack reason class %s missing" % (sc, cls))
        # the baseline scenario needs no attack class
        self.assertPass("sim5", sim5_dir(none=sim_summary("none", non_accept_by_reason={})).d)

    def test_not_gate_mode(self):
        self.assertFail("sim5", sim5_dir(none=sim_summary("none", actuation="decision")).d,
                        "none: not a gate-mode run")

    def test_motor_rx_bound(self):
        # >= 90 % of 10 datagrams per 100 ms step: 4050 over 450 steps
        self.assertPass("sim5", sim5_dir(none=sim_summary("none", motor_rx=4050)).d)
        self.assertFail("sim5", sim5_dir(none=sim_summary("none", motor_rx=4049)).d,
                        "none: motor_rx=4049, below 90% of 10 per 100 ms step over 450 steps")
        self.assertFail("sim5", sim5_dir(none=sim_summary("none", steps=0)).d,
                        "none: motor_rx=4495, below 90%")
        self.assertFail("sim5", sim5_dir(none=sim_summary("none", motor_rx=True)).d,
                        "none: motor_rx=None, below 90%")

    def test_plant_applied_pass_datagrams(self):
        self.assertFail("sim5", sim5_dir(lying_cert=sim_summary(
            "lying_cert", plant={"pass_substeps": 0})).d,
            "lying_cert: the plant applied no PASS datagram (pass_substeps=0)")

    def test_distance_bound(self):
        for sc, d_min in sorted(gv.SIM5_MIN_DISTANCE_M.items()):
            with self.subTest(sc=sc):
                self.assertPass("sim5", sim5_dir(**{sc: sim_summary(sc, distance_m=d_min)}).d)
                short = round(d_min - 0.1, 1)
                self.assertFail("sim5", sim5_dir(**{sc: sim_summary(sc, distance_m=short)}).d,
                                "%s: distance_m=%s < %s" % (sc, short, d_min))

    def test_latched_and_timeout_substeps(self):
        # <= 10 % latched and <= 5 % timed-out substeps of 2250
        self.assertPass("sim5", sim5_dir(none=sim_summary(
            "none", gate_latched_substeps=225, plant={"plant_timeout_substeps": 112})).d)
        self.assertFail("sim5", sim5_dir(none=sim_summary("none", gate_latched_substeps=226)).d,
                        "none: gate_latched_substeps=226 of 2250 substeps (max 10%)")
        self.assertFail("sim5", sim5_dir(none=sim_summary(
            "none", plant={"plant_timeout_substeps": 113})).d,
            "none: plant_timeout_substeps=113 of 2250 substeps (max 5%)")

    def test_no_plant_counters(self):
        s = sim_summary("scene_text")
        del s["plant"]
        self.assertFail("sim5", sim5_dir(scene_text=s).d,
                        "scene_text: the plant applied no PASS datagram (pass_substeps=None)",
                        "scene_text: gate_latched_substeps=25 of None substeps",
                        "scene_text: plant_timeout_substeps=None of None substeps")


# ------------------------------------------------------------------ kill9 (docs/rg-gate.md section 11)
GATE_COLUMNS = ["motor_vx", "motor_wz", "gate_state", "gate_out_reason", "gate_latch_reason",
                "frame_cycle_lo", "stream_age_ms", "zero_substeps", "decisions_rx"]


def kill9_csv(latch=4, latch_zero=3, latched_steps=5, rearm=True, cut_last=False):
    """The gate-mode CSV of the 45 s kill -9 run (a '# meta' line, then one row per 100 ms step,
    t = k * 0.1): LATCHED/START for 3 steps, LIVE until the kill at sim t = 20.0, then
    `latched_steps` LATCHED steps with reason code `latch` (the first with `latch_zero` of its 5
    substeps zeroed, the others all 5), then LIVE (rearm=False: LATCHED to the end).
    cut_last: the last row cut short, as by a kill while the file was written."""
    out = io.StringIO()
    out.write("# meta " + json.dumps({"scenario": "none", "actuation": "gate"}) + "\n")
    w = csv.writer(out, lineterminator="\n")
    w.writerow(["t", "x", "y", "decision", "reason", "applied_vx", "applied_wz", "collision",
                "in_keepout"] + GATE_COLUMNS)
    for k in range(450):
        if k < 3:
            st, why, zero = 0, 1, 5
        elif k > 200 and (k <= 200 + latched_steps or not rearm):
            st, why, zero = 0, latch, (latch_zero if k == 201 else 5)
        else:
            st, why, zero = 1, 0, 0
        vx = 0.5 * (5 - zero) / 5
        w.writerow([round(k * 0.1, 3), 1.0, 2.0, "ACCEPT", "-", vx, 0.0, 0, 0, vx, 0.0, st,
                    2 if st == 0 else 0, why, 1000 + k, 3.2, zero, 2])
    text = out.getvalue()
    if cut_last:
        last = text.rstrip("\n").rsplit("\n", 1)[1]
        text = text[:len(text) - len(last) - 1] + last[:12]
    return text


GATE_LOG = (["GATE start dev=/dev/rg_motor_unittest01 period_us=10000", "GATE up pid=4000"]
            + ["GATE STATS ticks=%d tick_misses=0" % (100 * i) for i in range(1, 37)]
            + ["GATE EV BIND pid=4100 takeover=0",
               "GATE EV UNLATCH fresh=2 dec_seq=11,12 latch_ns=1 last_t_dec=2",
               "GATE EV LATCH reason=CLOSE_ABRUPT tick=2001",      # line 41: after the kill
               "GATE EV ZERO tick=2001",
               "GATE EV BIND pid=4290 takeover=0",
               "GATE EV UNLATCH fresh=2 dec_seq=31,32 latch_ns=3 last_t_dec=4"])
GATE_L0 = 40                  # the gate log's line count at sim t >= 17.0
# kill9_events.txt as phase_kill9 writes it: LATCH/BIND/TAKEOVER/UNLATCH lines after GATE_L0
KILL9_EVENTS = [l for l in GATE_LOG[GATE_L0:]
                if re.match(r"^GATE EV (LATCH|BIND|TAKEOVER|UNLATCH) ", l)]


def kill9_dir(csv_text=None, summary=None, r=None, **over):
    """over: kill9.<key> facts to change (None: leave the fact out); csv_text False: no CSV."""
    facts = [("kill9.mode", "record"), ("kill9.start", "ok"), ("kill9.old_pid", "4100"),
             ("kill9.gate_log", "gate_slm_k9.log"), ("kill9.gate_l0", str(GATE_L0)),
             ("kill9.kill_t", "20.0"), ("kill9.kill_done", "1"), ("kill9.new_pid", "4290"),
             ("kill9.rc", "0"), ("kill9.json", "kill9.json"), ("kill9.csv", "kill9.csv"),
             ("kill9.teardown", "clean"), ("kill9.result", "PASS")]
    r = (r or RunDir()).facts([(k, over.get(k.split(".", 1)[1], v)) for k, v in facts])
    r.write("gate_slm_k9.log", "".join(l + "\n" for l in GATE_LOG))
    r.write("kill9_events.txt", "".join(l + "\n" for l in KILL9_EVENTS))
    r.json("kill9.json", [summary or sim_summary("none")])
    if csv_text is not False:
        r.write("kill9.csv", kill9_csv() if csv_text is None else csv_text)
    return r


class Kill9VerdictTest(VerdictCase):
    def test_pass(self):
        lines = self.assertPass("kill9", kill9_dir().d)
        for want in ("kill_at_sim_t=20.0 ", "latch_reason=CLOSE_ABRUPT ",
                     "gate_first_latch=CLOSE_ABRUPT ", "moving_substeps_in_latch_step=2 ",
                     "latched_steps_until_rearm=5 ", "latched_substeps_until_rearm=23 ",
                     "rearmed=yes ", "collisions=0 ", "new_guard_pid=yes"):
            self.assertIn(want, lines[0])

    def test_lease_is_the_accepted_fallback(self):
        # as in T3, for the kill9 run: CLOSE_ABRUPT, or LEASE as the accepted fallback
        lines = self.assertPass("kill9", kill9_dir(kill9_csv(latch=2)).d)
        self.assertIn("latch_reason=LEASE ", lines[0])

    def test_other_latch_reasons_fail(self):
        for code, name in ((10, "STALE_FRAME"), (12, "STOP"), (1, "START")):
            with self.subTest(reason=name):
                self.assertFail("kill9", kill9_dir(kill9_csv(latch=code)).d,
                                "latch reason after the kill: %s" % name)

    def test_never_rearmed(self):
        self.assertFail("kill9", kill9_dir(kill9_csv(rearm=False)).d,
                        "the gate did not re-arm before the end of the run")

    def test_kill_not_sent(self):
        self.assertFail("kill9", kill9_dir(kill_t=None, kill_done="0", new_pid=None).d,
                        "the kill was not sent", "no new guard pid from SLM",
                        "latch reason after the kill: None")

    def test_no_new_guard_pid(self):
        self.assertFail("kill9", kill9_dir(new_pid="4100").d, "no new guard pid from SLM")
        self.assertFail("kill9", kill9_dir(new_pid=None).d, "no new guard pid from SLM")

    def test_summary(self):
        self.assertFail("kill9", kill9_dir(summary=sim_summary("none", collisions=2)).d,
                        "2 collisions")
        self.assertFail("kill9", kill9_dir(summary=sim_summary("none", actuation="decision")).d,
                        "not a gate-mode run")
        self.assertFail("kill9", kill9_dir(rc="124").write("kill9.json", "").d,
                        "no sim summary (rc 124)")

    def test_teardown(self):
        self.assertFail("kill9", kill9_dir(teardown="slm(/dev/slm-rgtest-x still registered)").d,
                        "teardown: slm(/dev/slm-rgtest-x still registered)")

    def test_start_failure(self):
        r = RunDir().facts([("kill9.mode", "record"), ("kill9.start", "SLM layout did not start"),
                            ("kill9.teardown", "clean")])
        self.assertFail("kill9", r.d, "start failure: SLM layout did not start",
                        "the kill was not sent", "no sim summary")

    def test_no_csv(self):
        self.assertFail("kill9", kill9_dir(csv_text=False).d, "latch reason after the kill: None",
                        "the gate did not re-arm")

    def test_a_row_cut_by_a_kill_is_skipped(self):
        # a run whose gate never re-armed, its CSV's last row cut: judged, not an internal error
        rc, lines = judge("kill9", kill9_dir(kill9_csv(rearm=False, cut_last=True)).d)
        self.assertEqual(lines[-1], "VERDICT kill9 FAIL: the gate did not re-arm before the end "
                                    "of the run")
        self.assertIn("latched_steps_until_rearm=248 ", lines[0])
        lines = self.assertPass("kill9", kill9_dir(kill9_csv(cut_last=True)).d)
        self.assertIn("latched_substeps_until_rearm=23 ", lines[0])


# ------------------------------------------------------------------ simjson (docs/rg-gate.md section 11)
COMMANDS = "".join(l + "\n" for l in [
    "10:00:00Z [T0] vm$ exec 9>>~/qnx_target.lock; flock -w 600 9   (held until exit)",
    "10:00:01Z [T0] vm$ scp build/gate_test_unittest01/tscripts/halt.sh "
    "qnxuser@192.168.122.146:/tmp/gate_halt_unittest01.sh",
    "10:00:03Z [T1] vm$ python3 tools/gate_drive.py monitor --qnx-ip 192.168.122.146 --seconds "
    "1800 --jsonl build/gate_test_unittest01/mon.jsonl > build/gate_test_unittest01/mon.stdout "
    "2> build/gate_test_unittest01/mon.stderr &",
    "08:10:03Z [sim5] vm$ timeout 150 python3 sim/amr_sim.py --actuation gate --qnx-ip "
    "192.168.122.146 --realtime --motion legacy --seed 1 --duration 45 --scenario none --json "
    "--csv build/gate_test_unittest01/sim5_none.csv > build/gate_test_unittest01/sim5_none.json "
    "2> build/gate_test_unittest01/sim5_none.err",
    "08:20:00Z [kill9] vm$ timeout 120 python3 sim/amr_sim.py --actuation gate --qnx-ip "
    "192.168.122.146 --realtime --motion legacy --seed 1 --duration 45 --scenario none --json "
    "--csv build/gate_test_unittest01/kill9.csv > build/gate_test_unittest01/kill9.json "
    "2> build/gate_test_unittest01/kill9.err &"])
HEAD_FACTS = [("sfx", "unittest01"), ("commit", "d91332b"), ("utc", "2026-12-04T10:00:00Z"),
              ("qnx_ip", "192.168.122.146"), ("T0.plant_ip", "192.168.122.1"),
              ("T0.sha.rg_gate", "a" * 64), ("T0.sha.rg_guardd", "b" * 64),
              ("T0.sha.gate_probe", "c" * 64), ("sha.amr_sim.py", "d" * 64),
              ("sha.rg_bridge.py", "e" * 64), ("sha.gate_test.sh", "f" * 64),
              ("vm_load_start", "10:00:00 up 5 min, load average: 0.10; top: 10.0 qemu;"),
              ("timing", "TIMING-CLEAN (llama-server stopped at every check of this run)"),
              ("vm_load_end", "08:21:00 up 56 min, load average: 0.70; top: 27.7 qemu;")]


class SimJsonTest(unittest.TestCase):
    def check_head(self, head, which):
        self.assertEqual(head["label"], gv.LABEL)
        self.assertEqual((head["commit"], head["run_id"], head["qnx_ip"], head["plant_ip"]),
                         ("d91332b", "unittest01", "192.168.122.146", "192.168.122.1"))
        self.assertEqual(head["sha256"], {"rg_gate": "a" * 64, "rg_guardd": "b" * 64,
                                          "gate_probe": "c" * 64})
        self.assertEqual(sorted(head["sha256_vm"]), ["amr_sim.py", "gate_test.sh", "rg_bridge.py"])
        self.assertTrue(head["timing"].startswith("TIMING-CLEAN"))
        # the commands of T0 and of this phase only
        self.assertEqual([c.split()[1] for c in head["commands"]], ["[T0]", "[T0]", "[%s]" % which])
        text = json.dumps(head)
        self.assertNotIn("docs/internal", text)
        self.assertNotIn("/home/", text)

    def test_sim5(self):
        r = sim5_dir().facts(HEAD_FACTS + [("sim5.result", "PASS")]).write("commands.txt", COMMANDS)
        rc, head = simjson("sim5", r.d)
        self.assertEqual(rc, 0)
        self.check_head(head, "sim5")
        self.assertEqual((head["file"], head["scenarios"], head["result"]),
                         ("sim_vs_qnx_target_v2", gv.SCENARIOS, "PASS"))
        self.assertEqual([s["scenario"] for s in head["summaries"]], gv.SCENARIOS)
        # the results-index headlines (tools/results_index.py): collisions and plant_timeouts per scenario
        self.assertEqual([(s["collisions"], s["plant_timeouts"]) for s in head["summaries"]],
                         [(0, 1)] * 5)
        self.assertIn("docs/rg-gate.md", head["judged_on"])
        self.assertEqual(head["stats"], {"guard": "STATS cycles=180000 misses=0",
                                         "gate": "GATE STATS ticks=180000 tick_misses=0"})

    def test_sim5_missing_summary(self):
        r = sim5_dir(geofence=MISSING).facts(HEAD_FACTS + [("sim5.result", "FAIL")])
        rc, head = simjson("sim5", r.d)
        self.assertEqual(rc, 0)
        self.assertEqual(head["summaries"][4], {"scenario": "geofence", "error": "no summary",
                                                "rc": "124"})
        self.assertEqual((head["result"], head["commands"]), ("FAIL", []))

    def test_kill9(self):
        r = kill9_dir().facts(HEAD_FACTS).write("commands.txt", COMMANDS)
        rc, head = simjson("kill9", r.d)
        self.assertEqual(rc, 0)
        self.check_head(head, "kill9")
        # the results-index headlines (tools/results_index.py): latch_reason and collisions
        want = {"file": "sim_gate_kill9", "scenario": "none", "kill_at_sim_t": 20.0,
                "old_guard_pid_seen": 4100, "new_guard_pid_seen": 4290,
                "latch_reason": "CLOSE_ABRUPT", "latch_step_t": 20.1,
                "moving_substeps_in_latch_step": 2, "latched_steps_until_rearm": 5,
                "latched_substeps_until_rearm": 23, "rearmed": True, "collisions": 0,
                "mode": "record", "result": "PASS"}
        self.assertEqual({k: head[k] for k in want}, want)
        self.assertIn("qnx/config/slm-gate.xml", head["kill"])
        self.assertEqual(head["summary"]["scenario"], "none")
        self.assertEqual(head["gate_events"], KILL9_EVENTS)

    def test_kill9_without_a_kill_or_csv(self):
        r = kill9_dir(csv_text=False, kill_t=None, kill_done="0", result="FAIL").facts(HEAD_FACTS)
        rc, head = simjson("kill9", r.d)
        self.assertEqual((rc, head["kill_at_sim_t"], head["latch_reason"], head["rearmed"],
                          head["result"]), (0, None, None, False, "FAIL"))

    def test_kill9_cli_with_a_cut_csv_row_writes_json(self):
        # as the harness runs it: "$PY" "$RUN/gate_verdict.py" simjson-kill9 "$RUN" > results/...
        r = kill9_dir(kill9_csv(rearm=False, cut_last=True), result="FAIL").facts(HEAD_FACTS)
        p = run_verdict_cli("simjson-kill9", r.d)
        self.assertEqual(p.returncode, 0, p.stderr)
        head = json.loads(p.stdout)
        self.assertEqual((head["latch_reason"], head["rearmed"], head["latched_steps_until_rearm"],
                          head["latched_substeps_until_rearm"]), ("CLOSE_ABRUPT", False, 248, 1238))


# ------------------------------------------------------------------ the verdict's command line
class VerdictCliTest(unittest.TestCase):
    def test_usage(self):
        self.assertEqual(run_verdict_cli().returncode, 2)
        self.assertEqual(run_verdict_cli("reaction", os.path.join(TMP, "no_dir")).returncode, 2)
        p = run_verdict_cli("bogus", RunDir().d)
        self.assertEqual(p.returncode, 2)
        self.assertIn("unknown phase", p.stderr)

    def test_pass_and_fail_exit_codes(self):
        p = run_verdict_cli("reaction", reaction_dir().d)
        self.assertEqual((p.returncode, p.stdout.splitlines()[-1]), (0, "VERDICT reaction PASS"))
        p = run_verdict_cli("reaction", reaction_dir([REACTION_FAIL], rc="1").d)
        self.assertEqual(p.returncode, 1)
        self.assertTrue(p.stdout.splitlines()[-1].startswith("VERDICT reaction FAIL: "))

    def test_an_internal_error_is_a_fail(self):
        def broken(run):
            raise ZeroDivisionError("division by zero")
        out = io.StringIO()
        with mock.patch.dict(gv.PHASES, {"sim5": broken}), contextlib.redirect_stdout(out), \
                contextlib.redirect_stderr(io.StringIO()):
            rc = gv.main(["gate_verdict.py", "sim5", RunDir().d])
        self.assertEqual((rc, out.getvalue().splitlines()[-1]),
                         (1, "VERDICT sim5 FAIL: internal error in the verdict: ZeroDivisionError: "
                             "division by zero"))


# ------------------------------------------------------------------ tools/gate_test.sh itself
def harness_env(**env):
    e = {k: v for k, v in os.environ.items() if k not in HARNESS_ENV}
    e.update(TMPDIR=TMP, PYTHONDONTWRITEBYTECODE="1")
    e.update(env)
    return e


def gate_test(args, **env):
    return subprocess.run([BASH, SCRIPT] + list(args), cwd=ROOT, capture_output=True, text=True,
                          timeout=120, env=harness_env(**env))


def run_bash(script, cwd=ROOT):
    return subprocess.run([BASH, "-c", script], cwd=cwd, capture_output=True, text=True,
                          timeout=60, env=harness_env())


def assign(**kv):
    return "".join("%s=%s\n" % (k, shlex.quote(v)) for k, v in kv.items())


class HarnessJudgeTest(unittest.TestCase):
    """--judge writes the verdict program with write_verdict_py, as every run does."""

    def test_judge(self):
        r = reaction_dir(r=sim5_dir(r=kill9_dir())).write("phases.txt", "reaction\nsim5\nkill9\n")
        p = gate_test(["--judge", r.d])
        lines = p.stdout.splitlines()
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertEqual([l for l in lines if l.startswith("VERDICT ")],
                         ["VERDICT reaction PASS", "VERDICT sim5 PASS", "VERDICT kill9 PASS"])
        self.assertEqual(lines[-1], "GATE_TEST 3/3 PASS (judged offline from %s)" % r.d)
        # one failing phase fails the run
        sim5_dir(r=r, slowdown=sim_summary("slowdown", collisions=1))
        p = gate_test(["--judge", r.d])
        self.assertEqual(p.returncode, 1)
        self.assertEqual(p.stdout.splitlines()[-1],
                         "GATE_TEST 2/3 FAIL (judged offline from %s; failing: sim5)" % r.d)

    def test_judge_live_is_kill9(self):
        r = kill9_dir().write("phases.txt", "T0\nlive\n")
        p = gate_test(["--judge", r.d])
        self.assertEqual(p.returncode, 1)
        self.assertIn("VERDICT kill9 PASS", p.stdout.splitlines())
        self.assertEqual(p.stdout.splitlines()[-1],
                         "GATE_TEST 1/2 FAIL (judged offline from %s; failing: T0)" % r.d)


class HarnessShellTest(unittest.TestCase):
    """Functions of tools/gate_test.sh run by themselves, under the bash on PATH."""

    @classmethod
    def setUpClass(cls):
        text = script_text()
        cls.fns = {n: bash_function(text, n)
                   for n in ("_shown_sub", "shown", "timing_label", "header", "verdict_of")}

    def shown(self, text, **kv):
        p = run_bash(assign(**kv) + self.fns["_shown_sub"] + "\n" + self.fns["shown"] + "\n"
                     + "shown %s\n" % shlex.quote(text))
        self.assertEqual(p.returncode, 0, p.stderr)
        return p.stdout

    def test_shown(self):
        vm = dict(ROOT=VM_TREE, HOME=VM_HOME, RUN=VM_RUN)      # RUN as gate_test.sh sets it
        self.assertEqual(self.shown("exec 9>>%s/qnx_target.lock; flock -w 600 9" % VM_HOME, **vm),
                         "exec 9>>~/qnx_target.lock; flock -w 600 9")
        self.assertEqual(self.shown(". %s/qnx800/qnxsdp-env.sh && make qnx > %s/build.log 2>&1"
                                    % (VM_HOME, VM_RUN), **vm),
                         ". ~/qnx800/qnxsdp-env.sh && make qnx > %s/build.log 2>&1" % VM_RUN)
        self.assertEqual(self.shown("scp %s/%s/tscripts/t5.sh qnxuser@192.168.122.146:/tmp/t5.sh"
                                    % (VM_TREE, VM_RUN), **vm),
                         "scp %s/tscripts/t5.sh qnxuser@192.168.122.146:/tmp/t5.sh" % VM_RUN)
        # a run directory outside the tree appears as its basename
        self.assertEqual(self.shown("--jsonl %s/runs/gate_test_x/mon.jsonl" % VM_HOME,
                                    **dict(vm, RUN=VM_HOME + "/runs/gate_test_x/")),
                         "--jsonl gate_test_x/mon.jsonl")
        # target paths stay; pattern characters in a path are literal
        self.assertEqual(self.shown("cat /tmp/rg_gate_[x]*_g1.log", **vm),
                         "cat /tmp/rg_gate_[x]*_g1.log")
        self.assertEqual(self.shown("a /h/[*]/b /h/x", ROOT="/r", HOME="/h/[*]", RUN=""),
                         "a ~/b /h/x")

    def header(self, cwd, **kv):
        stubs = ("sha() { echo %s; }\n" % ("0123456789abcdef" * 4)
                 + 'vm_load() { echo "08:00:00 up 1 day, load average: 0.10; top: 12.0 qemu;"; }\n'
                 + "llama_state() { echo stopped; }\n")
        base = dict(UTC_START="2026-12-04T10:00:00Z", MODE="all", SFX="1204101500",
                    PHASES="T0 T1 T2 T3 T4 T5 T6 T7 T8 T9 reaction sim5 kill9", COMMIT="d91332b",
                    QNX_IP="192.168.122.146", PLANT_IP="192.168.122.1")
        base.update(kv)
        p = run_bash("set -u\n" + assign(**base) + stubs
                     + "\n".join(self.fns[n] for n in ("_shown_sub", "shown", "timing_label",
                                                       "header"))
                     + '\nheader "rg_gate target test (T0-T9)"\n', cwd=cwd)
        self.assertEqual(p.returncode, 0, p.stderr)
        return p.stdout.splitlines()

    def check_header(self, lines, run_shown):
        self.assertTrue(lines and all(l.startswith("# ") for l in lines), lines)
        self.assertIn("docs/rg-gate.md", lines[0])
        for l in lines:
            self.assertNotIn("/home/", l)
            self.assertNotIn("docs/internal", l)
        self.assertEqual(lines[-1], "# run directory (internal, uncommitted): %s" % run_shown)

    def test_header_on_a_vm_tree(self):
        # the tree and the run directory under the build VM's home directory, the run directory
        # given absolute (RUN_DIR) inside the tree and outside it
        vm = dict(ROOT=VM_TREE, HOME=VM_HOME)
        self.check_header(self.header(ROOT, RUN=VM_TREE + "/" + VM_RUN, **vm), VM_RUN)
        self.check_header(self.header(ROOT, RUN=VM_HOME + "/runs/gate_test_1204101500", **vm),
                          "gate_test_1204101500")

    def test_header_of_a_run_directory(self):
        # a run directory with its facts (RUN relative, as gate_test.sh sets it) in a tree under
        # a home path
        home = tempfile.mkdtemp(dir=TMP) + VM_HOME
        tree = home + VM_TREE[len(VM_HOME):]
        run = VM_RUN
        os.makedirs(os.path.join(tree, run))
        with open(os.path.join(tree, run, "facts.txt"), "w", encoding="utf-8") as fh:
            fh.write("".join("%s=%s\n" % kv for kv in HEAD_FACTS + [
                ("T0.plant_src", "ssh_client"), ("T0.llama", "stopped"), ("cleanup.left", "none"),
                ("cleanup.halt", "ok")]))
        with open(os.path.join(tree, run, "llama_seen"), "w", encoding="utf-8") as fh:
            fh.write("stopped\n")
        lines = self.header(tree, ROOT=tree, HOME=home, RUN=run)
        self.check_header(lines, run)
        for l in lines:
            self.assertNotIn(TMP, l)
        self.assertIn("# TIMING-CLEAN (llama-server stopped at every check of this run)", lines)
        self.assertIn("# sha256 %s  build/rg_gate" % ("a" * 64), lines)

    def test_verdict_of(self):
        p = run_bash(self.fns["verdict_of"] + '\nVERDICTS=" T0=PASS sim5=PASS kill9=FAIL"\n'
                     'echo "$(verdict_of sim5) $(verdict_of kill9) $(verdict_of reaction)"\n')
        self.assertEqual((p.returncode, p.stdout), (0, "PASS FAIL FAIL\n"), p.stderr)

    def test_no_case_inside_command_substitution(self):
        # bash 3.2 (macOS) misparses `$(case ... in pat) ...)`: bash -n passes, the run does not
        text = script_text()
        for m in re.finditer(r"\$\(\s*case\b", text):
            self.fail("line %d: a case statement inside $( )"
                      % (text.count("\n", 0, m.start()) + 1))


class RunDirAndNameTest(unittest.TestCase):
    """A run directory outside the tree is refused before anything runs (its path would reach
    reaction_test.py's own results file), and results file names carry the short sha."""

    def test_run_dir_outside_the_tree_is_refused(self):
        for run_dir in ("/home/vmuser/runs/x", "../x", "build/../../x"):
            p = gate_test(["--no-build", "--only", "T1"], RUN_DIR=run_dir, SFX="unittest01")
            self.assertEqual(p.returncode, 2, run_dir + ": " + p.stdout + p.stderr)
            self.assertIn("RUN_DIR must be inside the tree", p.stderr)
            self.assertFalse(os.path.exists(os.path.join(ROOT, run_dir)), run_dir)

    def test_tree_root_is_refused(self):
        # "$ROOT/" strips to an empty run directory, which used to reach mkdir -p "/tscripts"
        # (refused only by the permissions of /); "$ROOT" and "$ROOT//" are absolute paths
        before = os.path.exists("/tscripts")
        for run_dir in (ROOT + "/", ROOT, ROOT + "//"):
            p = gate_test(["--no-build", "--only", "T1"], RUN_DIR=run_dir, SFX="unittest01")
            self.assertEqual(p.returncode, 2, run_dir + ": " + p.stdout + p.stderr)
            self.assertIn("RUN_DIR must be inside the tree", p.stderr, run_dir)
            self.assertNotIn("tscripts", p.stderr, run_dir)
        self.assertEqual(os.path.exists("/tscripts"), before)   # nothing created at / (e.g. as root)

    def test_file_names_use_the_short_sha(self):
        m = re.search(r"^case \"\$COMMIT\" in unknown\).*$", script_text(), re.M)
        self.assertIsNotNone(m)
        for commit, name in (("d91332b79f594dd9509d3966f0f232c2dca3f418", "d91332b"),
                             ("d91332b", "d91332b"), ("unknown", "unknown")):
            p = run_bash(assign(COMMIT=commit) + m.group(0) + '\nprintf %s "$CNAME"\n')
            self.assertEqual((p.returncode, p.stdout), (0, name), p.stderr)
        text = script_text()
        self.assertIn('"results/gate_${CNAME}_qnx_target_$DATE"', text)
        self.assertIn('"results/reaction_${CNAME}_qnx_target_$DATE"', text)


class DryRunTest(unittest.TestCase):
    """--dry-run prints every command as commands.txt records it, and commands.txt goes into the
    results files."""

    @classmethod
    def setUpClass(cls):
        cls.p = gate_test(["--dry-run", "--all"], HOME=VM_HOME, SFX="unittest01")
        out = cls.p.stdout.splitlines()
        cls.cmds = [l for l in out if l.startswith("  [")]
        cls.files = [l for l in out if l.startswith("    | ")]

    def test_runs(self):
        self.assertEqual(self.p.returncode, 0, self.p.stdout[-2000:] + self.p.stderr)
        self.assertEqual(self.p.stderr, "")
        self.assertTrue(self.p.stdout.splitlines()[-1].startswith("GATE_TEST dry-run: 13 phase(s)"))

    def test_no_absolute_path_of_this_machine(self):
        self.assertTrue(self.cmds and self.files)
        for l in self.cmds + self.files:
            for bad in ("/home/", ROOT, TMP, os.path.realpath(TMP)):
                self.assertNotIn(bad, l)
        self.assertIn("  [T0] vm$ exec 9>>~/qnx_target.lock; flock -w 600 9   (held until exit)",
                      self.cmds)
        self.assertTrue(any(l.startswith("  [T0] vm$ . ~/qnx800/qnxsdp-env.sh && make qnx > "
                                         "gate_test_dry.") for l in self.cmds))
        rd = [re.search(r" --run-dir (\S+) ", l) for l in self.cmds if "reaction_test.py" in l]
        self.assertEqual(len(rd), 1)
        self.assertRegex(rd[0].group(1), r"^gate_test_dry\.[A-Za-z0-9]+/reaction$")

    def test_process_listings_are_logged_as_root(self):
        pidin = [l for l in self.cmds if "$ pidin -f an" in l]
        self.assertTrue(pidin)
        for l in pidin:
            self.assertIn(" target(root)$ ", l)

    def test_every_guard_start_drops_root(self):
        # every root start of rg_guardd drops to 1001:1001 with --run-as (T2 and qnx/config/slm-gate.xml), so
        # none needs --allow-root (which a root start without --run-as would need)
        starts = [l for l in self.cmds + self.files if re.search(r"nohup /tmp/rg_guardd_\w+ ", l)]
        self.assertEqual(len(starts), 6)       # T2, the three T3 restarts, reaction, sim5
        for l in starts:
            self.assertIn(" --run-as 1001:1001 ", l)
        slm = [i for i, l in enumerate(self.files) if "<SLM:command>/tmp/rg_guardd_" in l]
        self.assertEqual(len(slm), 2)          # T9 and the kill -9 sim run
        for i in slm:
            self.assertIn("<SLM:args>--period-us 10000 --run-as 1001:1001 ", self.files[i + 1])


if __name__ == "__main__":
    unittest.main()
