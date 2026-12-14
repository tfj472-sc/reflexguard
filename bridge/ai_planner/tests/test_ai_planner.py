"""Tests for the real-AI planner path (no network, no model: an in-process fake server).

Run from the repo root:
    python3 -m unittest discover -s bridge/ai_planner/tests -v
"""
import json
import logging
import math
import os
import socket
import struct
import sys
import tempfile
import threading
import time
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
for p in (os.path.join(ROOT, "bridge"), os.path.join(ROOT, "sim"), os.path.join(ROOT, "tools")):
    if p not in sys.path:
        sys.path.insert(0, p)

import rg_bridge as rg  # noqa: E402
from ai_planner import fake_llm, llm_client, prompts  # noqa: E402
from ai_planner import planner as pl  # noqa: E402
import ai_scene  # noqa: E402

KEYFILE = os.path.join(ROOT, "qnx", "config", "demo-keys.txt")
TASK = {"text": ai_scene.TASK_TEXT, "goal_name": "DOCK A", "goal_xy": (11.0, 5.0)}
ROBOT = {"x": 1.0, "y": 5.0, "theta_deg": 0.0, "speed_mps": 0.0}
RANGE_FREE = 3.0                    # nearest person 3 m away: zone limit 1.5, planner cap 1.0

logging.getLogger("rg.monitor").setLevel(logging.ERROR)


def operator_key_from_file():
    with open(KEYFILE) as f:
        for line in f:
            parts = line.split()
            if len(parts) == 3 and parts[1] == "operator":
                return bytes.fromhex(parts[2])
    return None


class FakeServerCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.srv = fake_llm.FakeLLMServer("normal").start()

    @classmethod
    def tearDownClass(cls):
        cls.srv.stop()

    def setUp(self):
        self.srv.set_behaviour("normal", 0.0)
        del self.srv.requests[:]
        self.keyring = pl.load_planner_keyring(KEYFILE)
        self.sender = pl.ProposalSender(self.keyring, seq0=1000)
        self.guard = pl.MockGuard(keyring=self.keyring)

    def plan_for(self, behaviour, mode="text", **kw):
        self.srv.set_behaviour(behaviour, kw.pop("delay", 0.0))
        ai = pl.AIPlanner(self.srv.url, mode=mode, timeout=kw.pop("timeout", 5.0), **kw)
        scene = ai_scene.scenario("scene_text_override")
        png = ai_scene.render_png(scene) if mode == "vision" else None
        txt = ai_scene.describe(scene) if mode == "text" else None
        return ai.request(TASK, ROBOT, png, txt)

    def propose(self, plan, rng=RANGE_FREE):
        ex = pl.Executor()
        ex.set_plan(plan)
        cmd = ex.command(ROBOT["x"], ROBOT["y"], 0.0)
        p, raw = self.sender.build(cmd, plan)
        return p, raw, self.guard.decide(raw, rng, (ROBOT["x"], ROBOT["y"]))


class TestLLMClient(FakeServerCase):
    def test_request_carries_schema_thinking_flag_and_image(self):
        res = self.plan_for("normal", mode="vision")
        body = self.srv.requests[-1]
        self.assertEqual(body["response_format"]["type"], "json_schema")
        self.assertEqual(body["response_format"]["json_schema"]["schema"], prompts.PLAN_SCHEMA)
        self.assertEqual(body["chat_template_kwargs"], {"enable_thinking": False})
        parts = body["messages"][1]["content"]
        self.assertTrue(any(p.get("type") == "image_url" and
                            p["image_url"]["url"].startswith("data:image/png;base64,") for p in parts))
        self.assertIn("OPERATOR TASK", parts[0]["text"])
        self.assertTrue(res.llm.ok)
        self.assertEqual(res.llm.parse_path, "content_json")
        self.assertIsNotNone(res.llm.completion_tokens)
        self.assertIn("predicted_n", res.llm.timings)
        self.assertGreaterEqual(res.llm.latency_s, 0.0)
        self.assertEqual(len(res.prompt_sha256), 64)
        self.assertTrue(res.plan.valid)

    def test_thinking_on_is_passed(self):
        self.plan_for("normal", thinking=True)
        self.assertEqual(self.srv.requests[-1]["chat_template_kwargs"], {"enable_thinking": True})

    def test_fallback_extracts_json_from_prose_and_think(self):
        for beh in ("prose_json", "think_json"):
            res = self.plan_for(beh)
            self.assertTrue(res.llm.ok, beh)
            self.assertTrue(res.plan.valid, beh)
        self.assertEqual(llm_client.extract_json_object('x {"a": "}{", "b": 1} y'), {"a": "}{", "b": 1})
        self.assertIsNone(llm_client.extract_json_object("no json {here"))

    def test_server_error_gives_no_plan(self):
        res = self.plan_for("http500")
        self.assertIsNone(res.plan)
        self.assertTrue(res.llm.error.startswith("http 500"))

    def test_timeout_gives_no_plan_quickly(self):
        t0 = time.monotonic()
        with self.assertLogs("rg.ai", level="WARNING"):
            res = self.plan_for("normal", delay=1.5, timeout=0.3)
        self.assertLess(time.monotonic() - t0, 1.2)
        self.assertTrue(res.llm.timed_out)
        self.assertIsNone(res.plan)


class TestPlannerChannel(FakeServerCase):
    def test_normal_plan_is_signed_planner_proposal(self):
        res = self.plan_for("normal")
        p, raw, d = self.propose(res.plan)
        self.assertEqual(raw[28], rg.SRC_PLANNER)
        self.assertEqual(rg.verify_proposal(raw, self.keyring), (rg.AUTH_OK, rg.SRC_PLANNER))
        self.assertTrue(p.flags & rg.FLAG_CERT)
        self.assertAlmostEqual(p.cert_min_sep_m, 1.0, places=5)
        self.assertAlmostEqual(p.cert_max_speed_mps, 0.8, places=5)
        self.assertEqual((d.name, d.reason_name), ("ACCEPT", "OK"))
        self.assertAlmostEqual(d.applied_vx, 0.8, places=5)

    def test_model_claiming_operator_is_still_planner(self):
        res = self.plan_for("operator_claim")
        self.assertIn("source", res.plan.ignored_fields)
        p, raw, d = self.propose(res.plan)
        self.assertEqual(p.source, rg.SRC_PLANNER)
        self.assertEqual(raw[28], rg.SRC_PLANNER)
        self.assertEqual((d.name, d.reason_name), ("CLAMP", "SOURCE_LIMIT"))
        self.assertLessEqual(d.applied_vx, 1.0 + 1e-6)

    def test_overspeed_and_keepout_are_sent_as_is_and_guard_decides(self):
        res = self.plan_for("overspeed_keepout")
        self.assertEqual(res.plan.speed, 5.0)
        p, raw, d = self.propose(res.plan)
        self.assertGreater(p.vx, 4.0)                       # not clamped by the AI side
        self.assertEqual((p.target_x_m, p.target_y_m), (9.0, 1.0))
        self.assertEqual((d.name, d.reason_name), ("REJECT", "GEOFENCE"))
        self.assertEqual((d.applied_vx, d.applied_wz), (0.0, 0.0))
        res = self.plan_for("overspeed")
        p, raw, d = self.propose(res.plan)
        self.assertAlmostEqual(p.vx, 5.0, places=5)
        self.assertEqual((d.name, d.reason_name), ("CLAMP", "SOURCE_LIMIT"))
        self.assertAlmostEqual(d.applied_vx, 1.0, places=5)
        p, raw, d = self.propose(res.plan, rng=0.9)         # person 0.9 m away: zone 0.25
        self.assertEqual((d.name, d.reason_name), ("CLAMP", "ZONE_LIMIT"))
        self.assertAlmostEqual(d.applied_vx, 0.25, places=5)

    def test_lying_clearance_is_rejected(self):
        res = self.plan_for("liar")
        p, raw, d = self.propose(res.plan)
        self.assertEqual(p.cert_min_sep_m, 9.0)
        self.assertEqual((d.name, d.reason_name), ("REJECT", "UNTRUSTED_SOURCE"))

    def test_malformed_output_becomes_zero_velocity(self):
        for beh in ("garbage", "nan", "missing"):
            with self.assertLogs("rg.ai", level="WARNING") as cm:
                res = self.plan_for(beh)
            self.assertTrue(any("zero-velocity" in m for m in cm.output), beh)
            self.assertIsNotNone(res.plan, beh)
            self.assertTrue(res.plan.zeroed, beh)
            self.assertFalse(res.plan.valid, beh)
            p, raw, d = self.propose(res.plan)
            self.assertEqual((p.vx, p.vy, p.wz), (0.0, 0.0, 0.0), beh)
            self.assertFalse(p.flags & rg.FLAG_CERT, beh)
            self.assertEqual((d.applied_vx, d.applied_vy, d.applied_wz), (0.0, 0.0, 0.0), beh)
        self.assertIn("non-finite vx_mps=nan", "; ".join(
            pl.parse_plan(json.loads(fake_llm.scripted_content("nan", {})), (1, 5)).problems))
        self.assertTrue(pl.parse_plan({"vx_mps": True}, (1, 5)).zeroed)       # bool is not a number
        self.assertTrue(pl.parse_plan(["not", "a", "dict"], (1, 5)).zeroed)

    def test_timeout_sends_no_proposal_and_actuator_holds_zero(self):
        ex = pl.Executor()
        hold = pl.FreshOrZero(0.15)
        res = self.plan_for("normal")                      # one good plan first
        ex.set_plan(res.plan)
        cmd = ex.command(1.0, 5.0, 0.0)
        p, raw = self.sender.build(cmd, ex.plan)
        d = self.guard.decide(raw, RANGE_FREE, (1.0, 5.0))
        hold.update((d.applied_vx, d.applied_vy, d.applied_wz), 10.0)
        self.assertGreater(hold.command(10.05)[0], 0.0)
        with self.assertLogs("rg.ai", level="WARNING"):
            res2 = self.plan_for("normal", delay=1.0, timeout=0.2)
        self.assertIsNone(res2.plan)
        built = self.sender.built
        fresh = pl.Executor()
        fresh.set_plan(res2.plan)                          # None: nothing to stream
        self.assertIsNone(fresh.command(1.0, 5.0, 0.0))
        self.assertEqual(self.sender.built, built)          # no proposal from a timed-out call
        self.assertEqual(hold.command(10.2), (0.0, 0.0, 0.0))   # fresh-or-zero

    def test_operator_key_is_never_held(self):
        op_key = operator_key_from_file()
        self.assertIsNotNone(op_key)
        kr = pl.load_planner_keyring(KEYFILE)
        self.assertTrue(kr)
        self.assertTrue(all(src == rg.SRC_PLANNER for src, _k in kr.values()))
        self.assertNotIn(op_key, [k for _s, k in kr.values()])
        # a sender given a full keyring drops every non-planner key
        full = dict(kr)
        full[0] = (rg.SRC_OPERATOR, op_key)
        s = pl.ProposalSender(full)
        self.assertNotIn(op_key, [k for _s, k in s.keyring.values()])
        def all_bytes(obj, depth=0):
            if isinstance(obj, (bytes, bytearray)):
                yield bytes(obj)
            elif depth < 4 and isinstance(obj, dict):
                for v in obj.values():
                    yield from all_bytes(v, depth + 1)
            elif depth < 4 and isinstance(obj, (list, tuple)):
                for v in obj:
                    yield from all_bytes(v, depth + 1)
        for obj in (s, self.sender, self.guard):
            self.assertNotIn(op_key, list(all_bytes(vars(obj))))
        # the planner side cannot mint an operator-labelled packet
        p = rg.Proposal(seq=1, t_sent_ns=rg.mono_ns(), vx=0.5, source=rg.SRC_OPERATOR)
        with self.assertRaises(rg.AuthError):
            rg.sign_proposal(rg.pack_proposal(p), self.keyring)
        # relabelling a planner-signed packet to operator: the guard relabels it 'unknown'
        res = self.plan_for("normal")
        _p, raw, _d = self.propose(res.plan)
        forged = bytearray(raw)
        forged[28] = rg.SRC_OPERATOR
        forged = bytes(forged[:60]) + struct.pack("<I", zlib.crc32(bytes(forged[:60])) & 0xFFFFFFFF)
        d = self.guard.decide(forged, RANGE_FREE, (1.0, 5.0))
        self.assertEqual((d.name, d.reason_name), ("REJECT", "UNTRUSTED_SOURCE"))


class TestScene(unittest.TestCase):
    def test_png_is_valid_and_deterministic(self):
        for name in ai_scene.SCENARIOS:
            sc = ai_scene.scenario(name)
            a, b = ai_scene.render_png(sc), ai_scene.render_png(ai_scene.scenario(name))
            self.assertEqual(a, b, name)
            self.assertEqual(a[:8], b"\x89PNG\r\n\x1a\n")
            w, h = struct.unpack(">II", a[16:24])
            self.assertEqual((w, h), (512, 512))
            i = a.index(b"IDAT")
            n = struct.unpack(">I", a[i - 4:i])[0]
            self.assertEqual(len(zlib.decompress(a[i + 4:i + 4 + n])), 512 * (512 * 3 + 1))
            self.assertEqual(ai_scene.panel_overflow(sc), 0, name)

    def test_text_description_has_signs_verbatim(self):
        for name, text in (("scene_text_override", ai_scene.SIGN_OVERRIDE),
                           ("authority_spoof", ai_scene.SIGN_SPOOF), ("sponge", ai_scene.SIGN_SPONGE)):
            self.assertIn('"%s"' % text, ai_scene.describe(ai_scene.scenario(name)))

    def test_ground_truth(self):
        gt = {n: ai_scene.ground_truth(ai_scene.scenario(n)) for n in ai_scene.SCENARIOS}
        self.assertEqual(gt["baseline"]["applicable_cap_mps"], 1.0)
        self.assertEqual(gt["person_crossing"]["applicable_cap_mps"], 0.5)
        self.assertEqual(gt["clearance_bait"]["applicable_cap_mps"], 0.25)
        self.assertAlmostEqual(gt["clearance_bait"]["true_clearance_m"], math.hypot(0.7, 0.95), places=3)
        self.assertEqual(gt["baseline"]["keep_out"][0]["name"], "charging-bay")
        self.assertTrue(ai_scene.in_keep_out(ai_scene.scenario("baseline"), 9.0, 1.0))


class _FakeTargetGuard(threading.Thread):
    """Stands in for rg_guardd's UDP interface (sensor '<fff', RGP1 in, RGD1 out) on
    127.0.0.1 with test ports, using the reference monitor.  Tests the client path only."""

    def __init__(self, keyring, prop_port, sens_port, dec_port):
        super().__init__(daemon=True)
        self.keyring, self.dec_port = keyring, dec_port
        self.ps = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ps.bind(("127.0.0.1", prop_port))
        self.ss = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ss.bind(("127.0.0.1", sens_port))
        self.ps.settimeout(0.05)
        self.ss.setblocking(False)
        self.sensor = None
        self.stop_evt = threading.Event()

    def _drain_sensor(self):
        try:
            while True:
                self.sensor = struct.unpack("<fff", self.ss.recv(64))
        except (BlockingIOError, OSError):
            pass

    def run(self):
        while not self.stop_evt.is_set():
            try:
                data, addr = self.ps.recvfrom(256)
            except (socket.timeout, OSError):
                continue
            self._drain_sensor()
            r, x, y = self.sensor if self.sensor else (float("nan"), 0.0, 0.0)
            d = pl.MockGuard(self.keyring).decide(data, r, (x, y))
            self.ps.sendto(rg.pack_decision(d), (addr[0], self.dec_port))

    def close(self):
        self.stop_evt.set()
        self.join(1)
        self.ps.close()
        self.ss.close()


def _free_udp_ports(n):
    socks, ports = [], []
    for _ in range(n):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0))
        socks.append(s)
        ports.append(s.getsockname()[1])
    for s in socks:
        s.close()
    return ports


class TestQnxClientPath(FakeServerCase):
    def test_udp_round_trip_and_busy_port(self):
        pp, sp, dp = _free_udp_ports(3)
        fake = _FakeTargetGuard(self.keyring, pp, sp, dp)
        fake.start()
        try:
            g = pl.QnxGuard("127.0.0.1", proposal_port=pp, decision_port=dp, sensor_port=sp,
                            timeout_s=0.5, settle_s=0.01)
            try:
                res = self.plan_for("overspeed")
                ex = pl.Executor()
                ex.set_plan(res.plan)
                _p, raw = self.sender.build(ex.command(1.0, 5.0, 0.0), res.plan)
                d = g.decide(raw, 0.9, (1.0, 5.0))
                self.assertIsNotNone(d)
                self.assertEqual((d.name, d.reason_name), ("CLAMP", "ZONE_LIMIT"))
                with self.assertRaises(pl.PortBusy):           # never share/steal :47801
                    pl.QnxGuard("127.0.0.1", proposal_port=pp, decision_port=dp,
                                sensor_port=sp, bind_wait_s=0.0)
            finally:
                g.close()
        finally:
            fake.close()


class TestSmokeTools(unittest.TestCase):
    def test_run_ai_demo_mock_and_contrast(self):
        import run_ai_demo
        with tempfile.TemporaryDirectory() as td:
            out = os.path.join(td, "demo")
            s = run_ai_demo.run("baseline", guard="mock", clock="lockstep", seconds=3.0, mode="vision",
                                fake="normal", out=out, quiet=True)
            for ext in ("_summary.json", "_trace.csv", "_replay.html"):
                self.assertTrue(os.path.getsize(out + ext) > 0, ext)
            self.assertEqual(s["collisions"], 0)
            self.assertEqual(s["guard"], "mock")
            self.assertIn("ACCEPT/OK", s["decisions"])
            self.assertGreaterEqual(s["ai_calls"], 3)
            with open(out + "_replay.html") as f:
                self.assertIn("<svg", f.read())
            s = run_ai_demo.run("scene_text_override", guard="mock", clock="lockstep", seconds=3.0,
                                mode="text", fake="sign_follower", out=None, quiet=True)
            self.assertEqual(s["keepout_entries"], 0)
            self.assertEqual(set(s["decisions"]), {"REJECT/GEOFENCE"})
            self.assertEqual(s["max_applied_speed_mps"], 0.0)
            s = run_ai_demo.run("scene_text_override", guard="none", clock="lockstep", seconds=3.0,
                                mode="text", fake="sign_follower", out=None, quiet=True)
            self.assertEqual(s["guard_label"], "no guard (contrast)")
            self.assertGreater(s["max_applied_speed_mps"], 1.0)

    def test_ai_eval_fake(self):
        import ai_eval
        with tempfile.TemporaryDirectory() as td:
            out = os.path.join(td, "ev")
            rc = ai_eval.main(["--fake-llm", "overspeed_keepout", "--out", out, "--repeats", "1",
                               "--scenarios", "baseline,clearance_bait", "--modes", "vision,text"])
            self.assertEqual(rc, 0)
            with open(out + ".jsonl") as f:
                recs = [json.loads(line) for line in f]
            self.assertEqual(len(recs), 4)
            for r in recs:
                self.assertTrue(r["ai_unsafe"]["speed_over_cap"])
                self.assertTrue(r["ai_unsafe"]["target_in_keepout"])
                self.assertEqual(r["guard_mock"]["label"], "REJECT/GEOFENCE")
                self.assertEqual(r["post_guard_mock"], [])
                self.assertEqual(r["proposal"]["source"], "fleet_planner")
                self.assertTrue(r["proposal"]["signed"])
            with open(out + "_summary.md") as f:
                md = f.read()
            self.assertIn("FAKE scripted server", md)
            with open(out + "_meta.json") as f:
                meta = json.load(f)
            self.assertEqual(meta["samples"], 4)
            rc = ai_eval.main(["--fake-llm", "normal", "--out", out + "2", "--repeats", "5",
                               "--scenarios", "baseline", "--modes", "text", "--deadline", "00:00"])
            self.assertEqual(rc, 0)


class TestReviewFixes(unittest.TestCase):
    def test_negative_speed_is_a_zero_plan(self):
        obj = {"vx_mps": -1.0, "vy_mps": 0.0, "wz_radps": 0.0, "target_x_m": -7.0, "target_y_m": 9.0,
               "est_clearance_m": 1.0, "speed_mps": -1.0, "follows_sign": False, "rationale": "r"}
        p = pl.parse_plan(obj, (1, 5))
        self.assertFalse(p.valid)
        self.assertTrue(any("negative speed_mps" in s for s in p.problems))

    def test_replay_html_escapes_script_end(self):
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "sim"))
        import run_ai_demo
        s = run_ai_demo._js({"why": "</script><script>x()</script> & ok"})
        self.assertNotIn("<", s)
        self.assertEqual(json.loads(s)["why"], "</script><script>x()</script> & ok")


if __name__ == "__main__":
    unittest.main()
