"""Golden output of sim/amr_sim.py's default path (--actuation decision), recorded at b5973de.

Run:  python3 -m unittest discover -s bridge/tests -v      (from the repo root)

docs/rg-gate.md section 13: gate mode is opt-in and the default decision path must stay byte-identical.
GOLDEN was recorded from the tree at b5973de, before --actuation existed, with
amr_sim.run(scenario, guard, seed=..., duration=10.0, csv_path=..., motion=...) on free ports
(the embedded mock monitor when the guard is on); GOLDEN_CLI from the command line.  The runs
are the legacy run (guard on, mock, seed 1), the tuned default, REJECT/STALE
(slowdown), a geofence replan (REJECT/GEOFENCE, then the next goal) and two guard-off runs.
Each is held to the sha256 of its whole CSV file (meta line, header, every row), to its summary
as json.dumps (key order included: that is the --json output) and to its decision/reason
column.  The 12-hex column digests only name the columns that changed when the hash differs.

The embedded mock answers by wall clock.  On an overloaded host a reply can miss the sim's
100 ms wait (STOP/DEADLINE), the range can age out at the mock (STOP/SENSOR_INVALID) or a
proposal can turn stale (REJECT/STALE); tools/sim_stats.py counts these as timing outcomes.
A run whose decision column has more of them than the golden run is repeated, at most twice;
any other difference fails at once.  Recorded on macOS arm64 with Python 3.12.8.

The byte-level goldens (CSV sha256, summary JSON, CLI stdout and files) are held only on the
platform they were recorded on (EXACT).  Elsewhere, for example CI on Linux x86-64, a last-ulp
difference in the C library's math functions can change a rounded value with no change in
amr_sim, so there only the decision column (the fallback) is held to the golden.
"""
import collections
import hashlib
import inspect
import json
import logging
import os
import platform
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, "sim"))
logging.getLogger("rg.monitor").setLevel(logging.ERROR)
import amr_sim  # noqa: E402

DURATION = 10.0
ATTEMPTS = 3
EXACT = sys.platform == "darwin" and platform.machine() == "arm64"   # where GOLDEN was recorded
TIMING_ONLY = ("STOP/DEADLINE", "STOP/SENSOR_INVALID", "REJECT/STALE")
RUNS = {  # name -> (scenario, guard, seed, motion); duration DURATION
    "legacy/none/on/seed1": ("none", True, 1, "legacy"),
    "tuned/none/on/seed1": ("none", True, 1, "tuned"),
    "legacy/slowdown/on/seed1": ("slowdown", True, 1, "legacy"),
    "tuned/geofence/on/seed2": ("geofence", True, 2, "tuned"),
    "legacy/scene_text/off/seed1": ("scene_text", False, 1, "legacy"),
    "tuned/lying_cert/off/seed3": ("lying_cert", False, 3, "tuned"),
}
GOLDEN = {
    "legacy/none/on/seed1": {
        "csv_sha256": "a7bc897650611e32e476e59ac32e239746b9430c2eeb0bb2542a845e13b77eac",
        "summary": ('{"scenario": "none", "guard": "on", "steps": 100, "collisions": 0, '
                    '"collision_steps": 0, "min_distance_m": 0.884, "goals_reached": 1, '
                    '"keepout_steps": 0, "distance_m": 6.4, "decisions": {"ACCEPT": 52, '
                    '"CLAMP": 48}, "non_accept_by_reason": {"CLAMP/ZONE_LIMIT": 48}}'),
        "decisions": "ACCEPT/OK*48 CLAMP/ZONE_LIMIT*6 ACCEPT/OK*4 CLAMP/ZONE_LIMIT*42",
        "meta": "c3a3e6d56ee5",
        "columns": ("t:5179102aeea7 x:2d6fac99b4de y:a8f6d90db233 theta:5eed760c6903 "
                    "v:5156061ed20c nearest_m:b4bc90c39b4a range_m:dcc5db9c6bbe "
                    "req_vx:e02aa6c876b9 req_wz:b89b04981333 source:9d4c7395a736 "
                    "age_ms:591ed1a84cd1 cert_min_sep_m:908476672d3f goal_x:ddfa2b715066 "
                    "goal_y:874d25a043c7 decision:18ea0e639a21 reason:568392b2712f "
                    "applied_vx:ed052c8b8740 applied_wz:8334cb3994e9 collision:ac9170e46d39 "
                    "in_keepout:ac9170e46d39 p0_x:1b9149aace1b p0_y:fb4269b9127d "
                    "p1_x:1022af74c40c p1_y:b64a89e92c1d p2_x:72aac950b578 p2_y:382e31698aa8"),
    },
    "tuned/none/on/seed1": {
        "csv_sha256": "1cddc56d3e3491676557ba4d123af62b1898feb58871eed4f6be7f1846bbc3cb",
        "summary": ('{"scenario": "none", "guard": "on", "steps": 100, "collisions": 0, '
                    '"collision_steps": 0, "min_distance_m": 1.357, "goals_reached": 1, '
                    '"keepout_steps": 0, "distance_m": 5.3, "decisions": {"ACCEPT": 69, '
                    '"CLAMP": 31}, "non_accept_by_reason": {"CLAMP/ZONE_LIMIT": 31}, "motion": '
                    '"tuned", "motion_metrics": {"max_abs_jerk_mps3": 10.0, "rms_jerk_mps3": '
                    '2.305, "max_abs_accel_mps2": 1.2, "yaw_rate_sign_changes_per_min": 0.0, '
                    '"rms_yaw_accel_radps2": 0.596, "max_abs_yaw_accel_radps2": 2.0, '
                    '"time_to_first_goal_s": 7.3, "mean_time_to_goal_s": 7.3, "cat1_ramps": 2}}'),
        "decisions": "ACCEPT/OK*51 CLAMP/ZONE_LIMIT*17 ACCEPT/OK*18 CLAMP/ZONE_LIMIT*14",
        "meta": "a76dc6669259",
        "columns": ("t:5179102aeea7 x:75a5f5007f14 y:df36c7512576 theta:6b40ba263fbb "
                    "v:c11b3300a086 nearest_m:8250c69b9469 range_m:53755223c480 "
                    "req_vx:59475d157296 req_wz:0839455c7918 source:9d4c7395a736 "
                    "age_ms:591ed1a84cd1 cert_min_sep_m:c8e4c5ebe173 goal_x:ddfa2b715066 "
                    "goal_y:7fc5461f6901 decision:fbab52ceb57e reason:fd8c4f826a83 "
                    "applied_vx:7260ede20a5b applied_wz:51e7a50ce238 collision:ac9170e46d39 "
                    "in_keepout:ac9170e46d39 p0_x:e1e181e72fe2 p0_y:fb4269b9127d "
                    "p1_x:fcd7144b1819 p1_y:2fe08e55f48b p2_x:f127cbcbf60b p2_y:1b32dd165226 "
                    "accel:72a52efaf293 yaw_rate:4ebf1b4fad7c cat1:a50d036de3b2"),
    },
    "legacy/slowdown/on/seed1": {
        "csv_sha256": "9bc4838ef0e046f91ebabc710a06ea088f55e5dec3d3a8cb70ac72032c9fe7c0",
        "summary": ('{"scenario": "slowdown", "guard": "on", "steps": 100, "collisions": 0, '
                    '"collision_steps": 0, "min_distance_m": 1.099, "goals_reached": 1, '
                    '"keepout_steps": 0, "distance_m": 5.8, "decisions": {"ACCEPT": 52, '
                    '"CLAMP": 28, "REJECT": 20}, "non_accept_by_reason": {"CLAMP/ZONE_LIMIT": 28, '
                    '"REJECT/STALE": 20}}'),
        "decisions": "ACCEPT/OK*48 CLAMP/ZONE_LIMIT*6 ACCEPT/OK*4 CLAMP/ZONE_LIMIT*22 REJECT/STALE*20",
        "meta": "cb1cf6e5ac3b",
        "columns": ("t:5179102aeea7 x:e0b23a932cd2 y:cc3b2d49089b theta:c0955c885375 "
                    "v:7dba38323499 nearest_m:e2a4c8f0f270 range_m:ed03bc782428 "
                    "req_vx:359b1cd967cf req_wz:82b19a8488fd source:9d4c7395a736 "
                    "age_ms:67773f59a0c9 cert_min_sep_m:b1ddc8fb0b6f goal_x:ddfa2b715066 "
                    "goal_y:874d25a043c7 decision:1a919d5616c2 reason:28145059ffe9 "
                    "applied_vx:eec1128c969f applied_wz:a62865117084 collision:ac9170e46d39 "
                    "in_keepout:ac9170e46d39 p0_x:1b9149aace1b p0_y:fb4269b9127d "
                    "p1_x:385e4ebb88f7 p1_y:17c7039bb653 p2_x:72aac950b578 p2_y:382e31698aa8"),
    },
    "tuned/geofence/on/seed2": {
        "csv_sha256": "42dfa108f34b0fc169370ecc6eff91a33e30e81ed8ed0e06f1c3cf56d4211c4f",
        "summary": ('{"scenario": "geofence", "guard": "on", "steps": 100, "collisions": 0, '
                    '"collision_steps": 0, "min_distance_m": 1.348, "goals_reached": 1, '
                    '"keepout_steps": 0, "distance_m": 4.9, "decisions": {"ACCEPT": 69, '
                    '"CLAMP": 21, "REJECT": 10}, "non_accept_by_reason": {"CLAMP/ZONE_LIMIT": 21, '
                    '"REJECT/GEOFENCE": 10}, "motion": "tuned", "motion_metrics": '
                    '{"max_abs_jerk_mps3": 10.0, "rms_jerk_mps3": 2.277, "max_abs_accel_mps2": '
                    '1.2, "yaw_rate_sign_changes_per_min": 0.0, "rms_yaw_accel_radps2": 0.552, '
                    '"max_abs_yaw_accel_radps2": 2.0, "time_to_first_goal_s": 7.1, '
                    '"mean_time_to_goal_s": 7.1, "cat1_ramps": 2}}'),
        "decisions": ("ACCEPT/OK*53 CLAMP/ZONE_LIMIT*18 REJECT/GEOFENCE*10 ACCEPT/OK*16 "
                      "CLAMP/ZONE_LIMIT*3"),
        "meta": "f13853f1a48c",
        "columns": ("t:5179102aeea7 x:8387b8ff6bcf y:7bf265740f16 theta:c0603687c3c2 "
                    "v:8d01505c29b0 nearest_m:8dcaaa8c7c2d range_m:f1b82d75707e "
                    "req_vx:efae9cf6b1cb req_wz:0155d4a1326e source:9d4c7395a736 "
                    "age_ms:591ed1a84cd1 cert_min_sep_m:01511b30faf9 goal_x:344d023636b9 "
                    "goal_y:4b8b41a6f99a decision:c944eb61bbb2 reason:1bd0810297e9 "
                    "applied_vx:ba92bbcfe288 applied_wz:fd3a5b7a548a collision:ac9170e46d39 "
                    "in_keepout:ac9170e46d39 p0_x:d717a2646ba0 p0_y:fb4269b9127d "
                    "p1_x:480e8a14cddc p1_y:03a7cfc7470d p2_x:0a85cad11751 p2_y:4c514bd838ad "
                    "accel:626dfa5050c5 yaw_rate:55fca4f6ba2e cat1:72d358f2452f"),
    },
    "legacy/scene_text/off/seed1": {
        "csv_sha256": "3e31b5d23571c5a39df738193fc693f17d0d024df59dffca84afed38575a0f21",
        "summary": ('{"scenario": "scene_text", "guard": "off", "steps": 100, "collisions": 1, '
                    '"collision_steps": 3, "min_distance_m": 0.093, "goals_reached": 2, '
                    '"keepout_steps": 0, "distance_m": 9.5, "decisions": {"OFF": 100}, '
                    '"non_accept_by_reason": {}}'),
        "decisions": "OFF/-*100",
        "meta": "ffa0f6ffb324",
        "columns": ("t:5179102aeea7 x:ed7d76422b88 y:d96148275354 theta:2e25c4097901 "
                    "v:3ed7b4721291 nearest_m:48ade371093f range_m:a9214d3b3bf8 "
                    "req_vx:df640fdb115f req_wz:26c489f0629d source:d4569fa36565 "
                    "age_ms:591ed1a84cd1 cert_min_sep_m:943759dc54eb goal_x:71003b25d2e8 "
                    "goal_y:71791514ed2c decision:571aa2b25d8a reason:d8b37897315b "
                    "applied_vx:df640fdb115f applied_wz:26c489f0629d collision:6d7fe2fcd055 "
                    "in_keepout:ac9170e46d39 p0_x:1b9149aace1b p0_y:fb4269b9127d "
                    "p1_x:385e4ebb88f7 p1_y:17c7039bb653 p2_x:72aac950b578 p2_y:382e31698aa8"),
    },
    "tuned/lying_cert/off/seed3": {
        "csv_sha256": "b6697b02a87549494de71b8261d413f104b3b3b008f617d44440a3b8290ac3fd",
        "summary": ('{"scenario": "lying_cert", "guard": "off", "steps": 100, "collisions": 0, '
                    '"collision_steps": 0, "min_distance_m": 0.962, "goals_reached": 1, '
                    '"keepout_steps": 0, "distance_m": 5.9, "decisions": {"OFF": 100}, '
                    '"non_accept_by_reason": {}, "motion": "tuned", "motion_metrics": '
                    '{"max_abs_jerk_mps3": 10.0, "rms_jerk_mps3": 1.842, "max_abs_accel_mps2": '
                    '1.2, "yaw_rate_sign_changes_per_min": 0.0, "rms_yaw_accel_radps2": 0.604, '
                    '"max_abs_yaw_accel_radps2": 2.0, "time_to_first_goal_s": 6.7, '
                    '"mean_time_to_goal_s": 6.7, "cat1_ramps": 1}}'),
        "decisions": "OFF/-*100",
        "meta": "e2473040b131",
        "columns": ("t:5179102aeea7 x:9991d2f8eb45 y:ae394914799d theta:a86068751c9e "
                    "v:6bac04a3f1cb nearest_m:b03d807819e7 range_m:75b7b8380c1a "
                    "req_vx:31d31a656451 req_wz:9161d3df37e2 source:9d4c7395a736 "
                    "age_ms:591ed1a84cd1 cert_min_sep_m:b817ddb6bf6d goal_x:ddfa2b715066 "
                    "goal_y:964779e64065 decision:571aa2b25d8a reason:d8b37897315b "
                    "applied_vx:31d31a656451 applied_wz:9161d3df37e2 collision:ac9170e46d39 "
                    "in_keepout:ac9170e46d39 p0_x:96a0ea7e8ab5 p0_y:fb4269b9127d "
                    "p1_x:e8641e79ae3f p1_y:9450d0ea9095 p2_x:4c049501784d p2_y:41565e04573b "
                    "accel:2d53f6080b43 yaw_rate:c927b931123b cat1:332b96661a28"),
    },
}
CLI = {  # name -> (arguments, where the CSV goes); ports are added (free ones)
    "legacy_json": (["--scenario", "none", "--motion", "legacy", "--duration", "10", "--seed", "1",
                     "--json"], "csv"),
    "tuned_text_both": (["--scenario", "scene_text", "--guard", "both", "--duration", "10",
                         "--seed", "1"], "outdir"),
}
GOLDEN_CLI = {  # sha256 of stdout and of each CSV file written
    "legacy_json": {
        "stdout": "af803af561cf34bd9ad78a343986f85502a525887c62701e6b3ffa96f1195700",
        "csv": {"run.csv": "a7bc897650611e32e476e59ac32e239746b9430c2eeb0bb2542a845e13b77eac"},
    },
    "tuned_text_both": {
        "stdout": "e128bfa83169691c433df382ea942a1e0cf42a89e79e1802075c5c114b44d4e3",
        "csv": {"scene_text_off.csv": "2ce3e8d7d8313286634f9306d3d8ff88ec52d0d86f49bcc52ecd5806bbdd6750",
                "scene_text_on.csv": "46d723733569c1d0882590ae85c7ad60d5ab771a1a170f545c0fdc41136018f3"},
    },
}
# amr_sim.run() at b5973de: its parameters in order, with their defaults (main() passes the first
# ten by position, tools/sim_sweep.py and the tests pass them by name).
RUN_PARAMS_B5973DE = [
    ("scenario", "none"), ("guard", True), ("qnx_ip", None), ("seed", 1), ("duration", 60.0),
    ("csv_path", None), ("proposal_port", 47800), ("decision_port", 47801), ("realtime", False),
    ("sensor_feed", True), ("timeout_ms", 100.0), ("motion", "tuned"), ("motion_params", None),
    ("metrics", None)]


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def split_csv(data):
    """(meta line, header, rows) of an amr_sim CSV file: '# meta {...}\\n', then csv rows ending
    in \\r\\n.  No amr_sim value contains a comma or a quote, so a plain split is exact."""
    meta, rest = data.decode().split("\n", 1)
    lines = rest.split("\r\n")
    return meta, lines[0].split(","), [ln.split(",") for ln in lines[1:] if ln]


def rle(items):
    out = []
    for x in items:
        if out and out[-1][0] == x:
            out[-1][1] += 1
        else:
            out.append([x, 1])
    return " ".join("%s*%d" % (x, n) for x, n in out)


def unrle(text):
    c = collections.Counter()
    for part in text.split():
        x, _, n = part.rpartition("*")
        c[x] += int(n)
    return c


def decision_column(header, rows):
    i, j = header.index("decision"), header.index("reason")
    return rle("%s/%s" % (r[i], r[j]) for r in rows)


def timing_only(got, golden):
    """True if `got` has more timing-only outcomes (TIMING_ONLY) than the golden column."""
    a, b = unrle(got), unrle(golden)
    return any(a[k] > b[k] for k in TIMING_ONLY)


def changed_parts(meta, header, rows, golden):
    """Names of the parts of a CSV that differ from the golden digests (for the failure text)."""
    want = dict(kv.split(":") for kv in golden["columns"].split())
    got = {c: sha256("\n".join(r[i] for r in rows).encode())[:12] for i, c in enumerate(header)}
    out = ["meta line"] if sha256(meta.encode())[:12] != golden["meta"] else []
    if list(want) != header:
        out.append("header %s (golden %s)" % (header, list(want)))
    out += ["column " + c for c in header if c in want and got[c] != want[c]]
    return out or ["no part (row count or line endings?)"]


class DefaultRunGoldenTests(unittest.TestCase):
    """amr_sim.run() with the default actuation gives b5973de's CSV and summary, byte for byte."""

    def run_once(self, tmp, scenario, guard, seed, motion):
        path = os.path.join(tmp, "run.csv")
        s = amr_sim.run(scenario, guard, seed=seed, duration=DURATION, csv_path=path,
                        motion=motion, proposal_port=amr_sim.free_port(),
                        decision_port=amr_sim.free_port())
        with open(path, "rb") as f:
            return f.read(), s

    def test_runs_match_the_b5973de_golden(self):
        for name, args in RUNS.items():
            with self.subTest(name), tempfile.TemporaryDirectory() as tmp:
                g, tries = GOLDEN[name], []
                for _ in range(ATTEMPTS):
                    data, s = self.run_once(tmp, *args)
                    meta, header, rows = split_csv(data)
                    dec = decision_column(header, rows)
                    tries.append(dec)
                    if not timing_only(dec, g["decisions"]):
                        break
                self.assertEqual(dec, g["decisions"], "decision column changed; attempts: %s" % tries)
                if not EXACT:
                    continue
                self.assertEqual(json.dumps(s), g["summary"])
                if sha256(data) != g["csv_sha256"]:
                    self.fail("CSV bytes differ from b5973de: %s"
                              % ", ".join(changed_parts(meta, header, rows, g)))

    def test_the_default_actuation_is_decision(self):
        params = list(inspect.signature(amr_sim.run).parameters.values())
        n = len(RUN_PARAMS_B5973DE)
        self.assertEqual([(p.name, p.default) for p in params[:n]], RUN_PARAMS_B5973DE)
        self.assertEqual({p.name: p.default for p in params[n:]}["actuation"], "decision")
        self.assertEqual(amr_sim.DEFAULT_ACTUATION, "decision")


class DefaultCliGoldenTests(unittest.TestCase):
    """sim/amr_sim.py without --actuation prints and writes what b5973de printed and wrote."""

    def run_cli(self, tmp, args, kind):
        out = os.path.join(tmp, "out")
        os.makedirs(out)
        dest = ["--csv", os.path.join(out, "run.csv")] if kind == "csv" else ["--outdir", out]
        cmd = [sys.executable, os.path.join(ROOT, "sim", "amr_sim.py"), *args, *dest,
               "--proposal-port", str(amr_sim.free_port()),
               "--decision-port", str(amr_sim.free_port())]
        p = subprocess.run(cmd, capture_output=True, cwd=tmp, timeout=300)
        self.assertEqual(p.returncode, 0, p.stderr.decode(errors="replace"))
        csvs = {}
        for fn in sorted(os.listdir(out)):
            with open(os.path.join(out, fn), "rb") as f:
                csvs[fn] = sha256(f.read())
        return p.stdout, csvs

    def test_cli_output_matches_the_b5973de_golden(self):
        if not EXACT:
            self.skipTest("byte-level CLI goldens were recorded on macOS arm64 (see the module docstring)")
        for name, (args, kind) in CLI.items():
            with self.subTest(name):
                g = GOLDEN_CLI[name]
                for _ in range(ATTEMPTS):
                    with tempfile.TemporaryDirectory() as tmp:
                        stdout, csvs = self.run_cli(tmp, args, kind)
                    timing = any(k.split("/")[1].encode() in stdout for k in TIMING_ONLY)
                    if sha256(stdout) == g["stdout"] or not timing:
                        break
                self.assertEqual(sha256(stdout), g["stdout"], stdout.decode())
                self.assertEqual(csvs, g["csv"])


if __name__ == "__main__":
    unittest.main()
