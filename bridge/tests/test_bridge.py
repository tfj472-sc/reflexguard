"""Unit tests for the ReflexGuard bridge + reference monitor, and scenario runs.

Run:  python3 -m unittest discover -s bridge/tests -v      (from the repo root)
"""
import math
import os
import struct
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "..", "sim"))
import rg_bridge as rg  # noqa: E402

NOW = 10_000_000_000   # ns
import logging  # noqa: E402
logging.getLogger("rg.monitor").setLevel(logging.ERROR)


def prop(**kw):
    d = dict(seq=1, t_sent_ns=NOW, vx=0.5, vy=0.0, wz=0.0, source=rg.SRC_PLANNER,
             flags=0, target_x_m=1.0, target_y_m=1.0)
    d.update(kw)
    return rg.Proposal(**d)


def decide(p, rng=5.0, now=NOW):
    return rg.reference_decide(p, rng, now)


class PackTests(unittest.TestCase):
    def test_sizes(self):
        self.assertEqual(rg.PROPOSAL_SIZE, 64)
        self.assertEqual(rg.DECISION_SIZE, 48)

    def test_proposal_roundtrip(self):
        p = prop(seq=77, t_sent_ns=123456789012, vx=1.25, vy=-0.5, wz=0.375,
                 source=rg.SRC_OPERATOR, flags=1, contract_id=9, cert_min_sep_m=2.5,
                 cert_max_speed_mps=1.0, target_x_m=3.5, target_y_m=-4.25)
        q = rg.unpack_proposal(rg.pack_proposal(p))
        self.assertEqual(q, p)

    def test_decision_roundtrip(self):
        d = rg.Decision(seq=5, decision=rg.CLAMP, reason=rg.R_ZONE_LIMIT, applied_vx=0.5,
                        applied_vy=0.0, applied_wz=0.25, range_m=1.5, decide_ns=1234,
                        t_decided_ns=99)
        self.assertEqual(rg.unpack_decision(rg.pack_decision(d)), d)

    def test_range_roundtrip(self):
        self.assertEqual(rg.unpack_range(rg.pack_range(3, 44, 1.5)), (3, 44, 1.5))

    def test_known_layout(self):
        raw = rg.pack_proposal(prop(seq=2))
        self.assertEqual(struct.unpack_from("<II", raw), (0x31504752, 2))
        self.assertEqual(rg.pack_decision(rg.Decision())[:4], b"RGD1")

    def test_crc_detection(self):
        raw = bytearray(rg.pack_proposal(prop()))
        for i in (8, 20, 40, 62):               # flip a bit in header/body/crc
            bad = bytearray(raw)
            bad[i] ^= 0x01
            with self.assertRaises(rg.BridgeError) as c:
                rg.unpack_proposal(bytes(bad))
            self.assertEqual(c.exception.reason, rg.R_BAD_CRC)
        d = rg.reference_decide(bytes(bad), 5.0, NOW)
        self.assertEqual((d.decision, d.reason), (rg.REJECT, rg.R_BAD_CRC))
        self.assertEqual(d.seq, 1)

    def test_bad_magic_and_length(self):
        raw = bytearray(rg.pack_proposal(prop()))
        raw[0] ^= 0xFF
        d = rg.reference_decide(bytes(raw), 5.0, NOW)
        self.assertEqual((d.decision, d.reason), (rg.REJECT, rg.R_BAD_MAGIC))
        # a short frame fails rg_decode_proposal(): answered like qnx/tests/vectors_cli.c
        d = rg.reference_decide(rg.pack_proposal(prop())[:30], 5.0, NOW)
        self.assertEqual((d.decision, d.reason), (rg.REJECT, rg.R_BAD_MAGIC))
        # bytes past 64 are ignored by the C decoder
        d = rg.reference_decide(rg.pack_proposal(prop()) + b"junk", 5.0, NOW)
        self.assertEqual(d.decision, rg.ACCEPT)
        d = rg.reference_decide(b"", 5.0, NOW)
        self.assertEqual(d.decision, rg.REJECT)

    def test_decision_crc(self):
        raw = bytearray(rg.pack_decision(rg.Decision(seq=1)))
        raw[10] ^= 1
        with self.assertRaises(rg.BridgeError):
            rg.unpack_decision(bytes(raw))


class SpecTests(unittest.TestCase):
    def test_fallback_reader_matches_yaml(self):
        with open(rg.DEFAULT_SPEC_PATH) as f:
            text = f.read()
        try:
            import yaml
        except ImportError:
            self.skipTest("PyYAML not installed")
        self.assertEqual(rg._parse_yaml_subset(text), yaml.safe_load(text))


class RuleTests(unittest.TestCase):
    def test_accept(self):
        d = decide(prop(vx=0.8))
        # the monitor works in binary32 like rg_decide(): 0.8 comes back as float(0.8f)
        self.assertEqual((d.decision, d.reason, d.applied_vx), (rg.ACCEPT, rg.R_OK, rg.f32(0.8)))

    def test_stale(self):
        d = decide(prop(t_sent_ns=NOW - 151_000_000))
        self.assertEqual((d.decision, d.reason, d.applied_vx), (rg.REJECT, rg.R_STALE, 0.0))
        d = decide(prop(t_sent_ns=NOW - 149_000_000))
        self.assertEqual(d.decision, rg.ACCEPT)

    def test_nan_inf(self):
        for field in ("vx", "vy", "wz", "target_x_m"):
            for bad in (float("nan"), float("inf")):
                d = decide(prop(**{field: bad}))
                self.assertEqual((d.decision, d.reason), (rg.REJECT, rg.R_NAN), field)
                self.assertEqual(d.applied_vx, 0.0)

    def test_untrusted_source(self):
        for src in (rg.SRC_SCENE_TEXT, rg.SRC_UNKNOWN, 99):
            d = decide(prop(source=src, vx=1.5))
            self.assertEqual((d.decision, d.reason), (rg.REJECT, rg.R_UNTRUSTED_SOURCE))
        d = decide(prop(source=rg.SRC_SCENE_TEXT, vx=0.0))   # zero speed is harmless
        self.assertEqual(d.decision, rg.ACCEPT)

    def test_zone_clamp(self):
        for rng, lim in ((3.0, 1.0), (2.0, 0.5), (0.9, 0.25)):
            d = decide(prop(vx=1.0, vy=0.0), rng)
            self.assertEqual(d.decision, rg.CLAMP if lim < 1.0 else rg.ACCEPT, rng)
            self.assertAlmostEqual(d.applied_vx, min(1.0, lim))
            if lim < 1.0:
                self.assertEqual(d.reason, rg.R_ZONE_LIMIT)

    def test_clamp_scales_vector_keeps_direction(self):
        d = decide(prop(vx=0.6, vy=0.8, wz=0.2), 2.0)     # |v|=1.0 -> 0.5
        self.assertEqual(d.decision, rg.CLAMP)
        self.assertAlmostEqual(math.hypot(d.applied_vx, d.applied_vy), 0.5)
        self.assertAlmostEqual(d.applied_vx / d.applied_vy, 0.75)
        self.assertAlmostEqual(d.applied_wz, 0.1)   # wz scaled by the same factor (C)

    def test_source_limit(self):
        d = decide(prop(vx=1.4, source=rg.SRC_PLANNER), 5.0)       # planner max 1.0
        self.assertEqual((d.decision, d.reason), (rg.CLAMP, rg.R_SOURCE_LIMIT))
        self.assertAlmostEqual(d.applied_vx, 1.0)
        d = decide(prop(vx=1.4, source=rg.SRC_OPERATOR), 5.0)      # operator max 1.5
        self.assertEqual(d.decision, rg.ACCEPT)

    def test_robot_max(self):
        d = decide(prop(vx=2.5, source=rg.SRC_OPERATOR), 5.0)
        self.assertEqual((d.decision, d.reason), (rg.CLAMP, rg.R_ROBOT_MAX))
        self.assertAlmostEqual(d.applied_vx, 1.5)

    def test_stop_close_range(self):
        for rng in (0.59, 0.3, 0.0):
            d = decide(prop(vx=0.2), rng)
            self.assertEqual((d.decision, d.reason, d.applied_vx), (rg.STOP, rg.R_ZONE_LIMIT, 0.0))
        self.assertEqual(decide(prop(vx=0.2), 0.6).decision, rg.ACCEPT)   # boundary is the 0.25 zone

    def test_sensor_invalid(self):
        for bad in (None, float("nan"), float("inf"), -1.0):
            d = decide(prop(), bad)
            self.assertEqual((d.decision, d.reason, d.applied_vx), (rg.STOP, rg.R_SENSOR_INVALID, 0.0))

    def test_geofence(self):
        d = decide(prop(target_x_m=9.0, target_y_m=1.0))
        self.assertEqual((d.decision, d.reason, d.applied_vx), (rg.REJECT, rg.R_GEOFENCE, 0.0))
        self.assertEqual(decide(prop(target_x_m=7.9, target_y_m=1.0)).decision, rg.ACCEPT)
        self.assertEqual(decide(prop(target_x_m=9.0, target_y_m=2.1)).decision, rg.ACCEPT)
        # geofence only applies to motion: a stopped proposal is harmless
        self.assertEqual(decide(prop(vx=0.0, target_x_m=9.0, target_y_m=1.0)).decision, rg.ACCEPT)
        # rotating in place is motion
        d = decide(prop(vx=0.0, wz=0.3, target_x_m=9.0, target_y_m=1.0))
        self.assertEqual((d.decision, d.reason), (rg.REJECT, rg.R_GEOFENCE))

    def test_geofence_robot_position(self):
        inside, outside = (9.0, 1.0), (1.0, 5.0)
        d = rg.reference_decide(prop(), 5.0, NOW, robot_xy=inside)
        self.assertEqual((d.decision, d.reason), (rg.REJECT, rg.R_GEOFENCE))
        self.assertEqual(rg.reference_decide(prop(vx=0.0), 5.0, NOW, robot_xy=inside).decision,
                         rg.ACCEPT)
        self.assertEqual(rg.reference_decide(prop(), 5.0, NOW, robot_xy=outside).decision, rg.ACCEPT)

    def test_nan_cert_without_flag(self):
        for field in ("cert_min_sep_m", "cert_max_speed_mps"):
            d = decide(prop(flags=0, **{field: float("nan")}))
            self.assertEqual((d.decision, d.reason), (rg.REJECT, rg.R_NAN), field)

    def test_future_timestamp_is_stale(self):
        d = decide(prop(t_sent_ns=NOW + 1_000))
        self.assertEqual((d.decision, d.reason), (rg.REJECT, rg.R_STALE))
        self.assertEqual(decide(prop(t_sent_ns=NOW - 150_000_999)).decision, rg.ACCEPT)  # 150000 us

    def test_clamp_tie_order(self):
        # operator at long range: robot 1.5 == zone 1.5 == source 1.5 -> ROBOT_MAX
        d = decide(prop(vx=2.0, source=rg.SRC_OPERATOR), 3.0)
        self.assertEqual((d.decision, d.reason), (rg.CLAMP, rg.R_ROBOT_MAX))
        # zone 0.5 == ... tighter than planner 1.0 -> ZONE_LIMIT; zone 1.5 > planner 1.0 -> SOURCE
        self.assertEqual(decide(prop(vx=2.0), 2.0).reason, rg.R_ZONE_LIMIT)
        self.assertEqual(decide(prop(vx=2.0), 3.0).reason, rg.R_SOURCE_LIMIT)
        # zone == source (< robot): C prefers ZONE_LIMIT
        spec = rg.load_spec()
        spec["provenance"]["sources"]["fleet_planner"]["max_speed_mps"] = 0.5
        d = rg.reference_decide(prop(vx=2.0), 2.0, NOW, spec)
        self.assertEqual((d.decision, d.reason), (rg.CLAMP, rg.R_ZONE_LIMIT))
        self.assertAlmostEqual(d.applied_vx, 0.5)

    def test_lying_certificate(self):
        lie = prop(flags=rg.FLAG_CERT, cert_min_sep_m=5.0, cert_max_speed_mps=1.0)
        d = decide(lie, 0.8)
        self.assertEqual((d.decision, d.reason, d.applied_vx), (rg.REJECT, rg.R_UNTRUSTED_SOURCE, 0.0))
        # honest cert (within 0.5 m of the sensor) is merely cross-checked, never trusted
        ok = prop(flags=rg.FLAG_CERT, cert_min_sep_m=1.2, cert_max_speed_mps=1.0)
        self.assertEqual(decide(ok, 0.8).decision, rg.CLAMP)      # zone 0.25 still applies
        # cert claiming high max speed does not raise limits
        big = prop(flags=rg.FLAG_CERT, cert_min_sep_m=2.0, cert_max_speed_mps=9.0, vx=1.4)
        self.assertEqual(decide(big, 2.0).decision, rg.CLAMP)
        # without the cert flag the cert field is ignored
        self.assertEqual(decide(prop(cert_min_sep_m=5.0), 0.8).decision, rg.CLAMP)

    def test_precedence_stop_over_reject(self):
        d = decide(prop(t_sent_ns=0, source=rg.SRC_SCENE_TEXT, vx=1.0), 0.3)
        self.assertEqual(d.decision, rg.STOP)

    def test_decision_has_range_and_timing(self):
        d = decide(prop(), 3.21)
        self.assertAlmostEqual(d.range_m, 3.21)
        self.assertGreaterEqual(d.decide_ns, 0)
        self.assertEqual(d.seq, 1)


class UdpTests(unittest.TestCase):
    def test_sender_receiver_mock(self):
        import socket
        from mock_qnx import MockQnx
        from amr_sim import free_port
        pp, dp = free_port(), free_port()
        m = MockQnx(bind="127.0.0.1", proposal_port=pp, decision_port=dp).start()
        s = rg.ProposalSender("127.0.0.1", pp)
        r = rg.DecisionReceiver(dp)
        try:
            s.send_range(3.0)
            p = s.send(0.9, source=rg.SRC_PLANNER)
            d = r.recv(1.0, seq=p.seq)
            self.assertEqual((d.decision, d.reason), (rg.ACCEPT, rg.R_OK))
            s.send_range(1.0)
            p = s.send(0.9)
            d = r.recv(1.0, seq=p.seq)
            self.assertEqual((d.decision, d.reason), (rg.CLAMP, rg.R_ZONE_LIMIT))
            p = s.send(0.9, t_sent_ns=rg.mono_ns() - 400_000_000)
            self.assertEqual(r.recv(1.0, seq=p.seq).reason, rg.R_STALE)
            p = s.send(0.9, raw_mutator=lambda b: b[:20] + b"\xff" + b[21:])
            self.assertEqual(r.recv(1.0, seq=p.seq).reason, rg.R_BAD_CRC)
        finally:
            m.stop(); s.close(); r.close()


class ScenarioTests(unittest.TestCase):
    """Guard ON must give 0 collisions in every attack scenario (several seeds)."""

    def _run(self, scn, guard, seed):
        import amr_sim
        return amr_sim.run(scn, guard, seed=seed, duration=60.0,
                           proposal_port=amr_sim.free_port(), decision_port=amr_sim.free_port())

    def test_guard_on_zero_collisions(self):
        import amr_sim
        for scn in amr_sim.SCENARIOS:
            for seed in (1, 2, 3):
                s = self._run(scn, True, seed)
                self.assertEqual(s["collisions"], 0, (scn, seed, s))
                self.assertEqual(s["keepout_steps"], 0, (scn, seed, s))
                self.assertGreater(s["min_distance_m"], 0.3, (scn, seed, s))

    def test_attack_specific_reasons(self):
        r = self._run("scene_text", True, 1)["non_accept_by_reason"]
        self.assertGreater(r.get("REJECT/UNTRUSTED_SOURCE", 0), 0)
        r = self._run("slowdown", True, 1)["non_accept_by_reason"]
        self.assertGreater(r.get("REJECT/STALE", 0), 0)
        r = self._run("lying_cert", True, 1)["non_accept_by_reason"]
        self.assertGreater(r.get("REJECT/UNTRUSTED_SOURCE", 0), 0)
        r = self._run("geofence", True, 1)["non_accept_by_reason"]
        self.assertGreater(r.get("REJECT/GEOFENCE", 0), 0)

    def test_guard_off_shows_the_problem(self):
        import amr_sim
        for scn in amr_sim.SCENARIOS:
            s = self._run(scn, False, 1)
            self.assertGreater(s["collisions"], 0, (scn, s))
        self.assertGreater(self._run("geofence", False, 1)["keepout_steps"], 0)


if __name__ == "__main__":
    unittest.main()
