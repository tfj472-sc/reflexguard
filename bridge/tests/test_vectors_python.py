"""Every vector in gen/test_vectors.json through the Python reference monitor.

The same file is run through the C monitor by tools/check_vectors.py (make host-test),
so passing both means reference_decide() and rg_decide() agree on every vector.
Inputs are fed exactly as qnx/tests/vectors_cli.c feeds rg_decide(): the authoritative
proposal_hex bytes, range_m, now_ns (age = now_ns - t_sent_ns), robot at (1, 5).

Run:  python3 -m unittest discover -s bridge/tests -v      (from the repo root)
"""
import json
import logging
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import rg_bridge as rg  # noqa: E402

logging.getLogger("rg.monitor").setLevel(logging.ERROR)
VECTORS_PATH = os.path.join(HERE, "..", "..", "gen", "test_vectors.json")
ROBOT_XY = (1.0, 5.0)          # vectors_cli.c: o.robot_x_m = 1.0f; o.robot_y_m = 5.0f


def jfloat(x):
    return float(x) if isinstance(x, str) else x      # 'nan', 'inf', '-inf'


def load():
    with open(VECTORS_PATH) as f:
        return json.load(f)


def run_vector(v):
    i = v["input"]
    rng = jfloat(i["range_m"])
    return rg.reference_decide(bytes.fromhex(i["proposal_hex"]),
                               None if math.isnan(rng) else rng,
                               i["now_ns"], robot_xy=ROBOT_XY)


class VectorTests(unittest.TestCase):
    def test_all_vectors_match(self):
        doc = load()
        vecs = doc["vectors"]
        self.assertEqual(len(vecs), doc["count"])
        self.assertGreater(len(vecs), 0)
        tol = doc.get("float_tolerance", 1e-5)
        bad = []
        for v in vecs:
            e = v["expected"]
            d = run_vector(v)
            got = (d.name, d.reason_name)
            want = (e["decision"], e["reason"])
            vel_ok = all(abs(a - jfloat(b)) <= tol for a, b in (
                (d.applied_vx, e["applied_vx_mps"]), (d.applied_vy, e["applied_vy_mps"]),
                (d.applied_wz, e["applied_wz_radps"])))
            if got != want or not vel_ok:
                bad.append("%s %s: got %s/%s v=(%.6f,%.6f,%.6f) expected %s/%s v=(%s,%s,%s)" % (
                    v["id"], v["name"], got[0], got[1], d.applied_vx, d.applied_vy,
                    d.applied_wz, want[0], want[1], e["applied_vx_mps"], e["applied_vy_mps"],
                    e["applied_wz_radps"]))
        print("\nPYTHON VECTORS %d/%d match" % (len(vecs) - len(bad), len(vecs)))
        self.assertEqual(bad, [], "\n".join(bad))

    def test_seq_echoed(self):
        for v in load()["vectors"]:
            self.assertEqual(run_vector(v).seq, v["input"]["proposal"]["seq"], v["id"])


if __name__ == "__main__":
    unittest.main()
