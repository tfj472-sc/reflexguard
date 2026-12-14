import hashlib
import json
import math
import os
import pathlib
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import rgen  # noqa: E402

SPEC = os.path.join(ROOT, "spec", "amr-warehouse.yaml")
FILES = ["rg_config.h", "rg_protocol.h", "bridge_contract.json",
         "test_vectors.json", "evidence.md", "cost_report.md"]


def read_all(d):
    return {f: pathlib.Path(d, f).read_bytes() for f in FILES}


class RgenTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix="rgen_test_")
        cls.out1 = os.path.join(cls.tmp, "a")
        cls.out2 = os.path.join(cls.tmp, "b")
        rgen.main([SPEC, "-o", cls.out1])
        rgen.main([SPEC, "-o", cls.out2])
        cls.vec = json.loads(pathlib.Path(cls.out1, "test_vectors.json").read_text())

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_deterministic(self):
        self.assertEqual(read_all(self.out1), read_all(self.out2))

    def test_sha_in_header(self):
        sha = hashlib.sha256(pathlib.Path(SPEC).read_bytes()).hexdigest()
        hdr = pathlib.Path(self.out1, "rg_config.h").read_text()
        self.assertIn('#define RG_SPEC_SHA256 "%s"' % sha, hdr)

    def test_vector_count_and_coverage(self):
        vs = self.vec["vectors"]
        self.assertGreaterEqual(len(vs), 60)
        self.assertEqual(self.vec["count"], len(vs))
        self.assertEqual(len({v["id"] for v in vs}), len(vs))
        decs = {v["expected"]["decision"] for v in vs}
        self.assertEqual(decs, {"ACCEPT", "CLAMP", "REJECT", "STOP"})
        reasons = {v["expected"]["reason"] for v in vs}
        for r in ("STALE", "BAD_CRC", "BAD_MAGIC", "NAN", "UNTRUSTED_SOURCE",
                  "ZONE_LIMIT", "SOURCE_LIMIT", "ROBOT_MAX", "GEOFENCE", "SENSOR_INVALID"):
            self.assertIn(r, reasons)

    def test_formula_values(self):
        c = rgen.load_spec(SPEC)
        self.assertAlmostEqual(c.t_react_s, 0.0315, places=9)
        self.assertAlmostEqual(c.required_sep(1.5), 1.5 * 0.0315 + 2.25 / 2.4 + 0.2, places=9)
        self.assertAlmostEqual(c.required_sep(0.5), 0.5 * 0.0315 + 0.25 / 2.4 + 0.2, places=9)
        self.assertAlmostEqual(c.required_sep(0.25), 0.25 * 0.0315 + 0.0625 / 2.4 + 0.2, places=9)
        hdr = pathlib.Path(self.out1, "rg_config.h").read_text()
        self.assertIn("#define RG_T_REACT_S 0.0315f", hdr)
        bc = json.loads(pathlib.Path(self.out1, "bridge_contract.json").read_text())
        z = bc["limits"]["zones_desc_by_min_distance"]
        self.assertEqual([x["min_distance_m"] for x in z], [2.5, 1.2, 0.6, 0.0])
        self.assertAlmostEqual(z[0]["required_separation_m"], 1.18475, places=6)

    def test_cost(self):
        txt = pathlib.Path(self.out1, "cost_report.md").read_text()
        self.assertIn("1836.00", txt)
        self.assertIn("less than", txt)

    def test_contract_layout(self):
        bc = json.loads(pathlib.Path(self.out1, "bridge_contract.json").read_text())
        p = bc["messages"]["rg_proposal_t"]
        d = bc["messages"]["rg_decision_t"]
        self.assertEqual(p["size_bytes"], 64)
        self.assertEqual(d["size_bytes"], 48)
        self.assertEqual(p["fields"][-1], {"name": "crc32", "type": "uint32_t", "offset": 60, "size": 4})
        self.assertEqual(d["fields"][-1]["offset"], 44)

    def test_vectors_vs_independent_decoder(self):
        """Decode proposal_hex with struct and apply the rules written out
        independently of rgen.decide()."""
        for v in self.vec["vectors"]:
            raw = bytes.fromhex(v["input"]["proposal_hex"])
            self.assertEqual(len(raw), 64)
            (magic, seq, t, vx, vy, wz, src, flags, cid, cs, cv, tx, ty,
             crc) = struct.unpack("<IIQfffBBHffff12xI", raw)
            rng = v["input"]["range_m"]
            rng = {"nan": float("nan"), "inf": float("inf"), "-inf": float("-inf")}.get(rng, rng)
            age = v["input"]["age_ms"]
            crc_ok = crc == zlib.crc32(raw[:60]) & 0xFFFFFFFF
            if not (math.isfinite(rng) and rng >= 0):
                exp = ("STOP", "SENSOR_INVALID")
            elif rng < 0.6 - 1e-6:
                exp = ("STOP", "ZONE_LIMIT")
            elif magic != 0x31504752:
                exp = ("REJECT", "BAD_MAGIC")
            elif not crc_ok:
                exp = ("REJECT", "BAD_CRC")
            elif not all(math.isfinite(x) for x in (vx, vy, wz, cs, cv, tx, ty)):
                exp = ("REJECT", "NAN")
            elif age < 0 or age > 150:
                exp = ("REJECT", "STALE")
            else:
                moving = vx != 0.0 or vy != 0.0 or wz != 0.0  # exact (bug B1)
                inbox = 8.0 <= tx <= 10.0 and 0.0 <= ty <= 2.0
                if moving and src >= 2:
                    exp = ("REJECT", "UNTRUSTED_SOURCE")
                elif (flags & 1) and cs > rng + 0.5:  # lying certificate
                    exp = ("REJECT", "UNTRUSTED_SOURCE")
                elif moving and inbox:
                    exp = ("REJECT", "GEOFENCE")
                else:
                    zl = 1.5 if rng >= 2.5 else 0.5 if rng >= 1.2 else 0.25
                    sl = 1.5 if src == 0 else 1.0
                    lim = min(1.5, zl, sl)
                    sp = math.hypot(vx, vy)
                    wmax = 1.5            # system.robot_max_yaw_rate_radps (F1)
                    k = lim / sp if sp > lim + 1e-6 else 1.0
                    if sp > lim + 1e-6:
                        why = "ROBOT_MAX" if lim == 1.5 else "ZONE_LIMIT" if zl == lim else "SOURCE_LIMIT"
                        exp = ("CLAMP", why)
                    else:
                        exp = ("ACCEPT", "OK")
                    if abs(wz * k) > wmax + 1e-6 and wmax / abs(wz) < k:
                        exp = ("CLAMP", "ROBOT_MAX")     # the yaw cap is the tighter limit
            got = (v["expected"]["decision"], v["expected"]["reason"])
            self.assertEqual(got, exp, v["id"] + " " + v["name"])

    def test_c_header(self):
        cc = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
        if not cc:
            self.skipTest("no C compiler")
        src = os.path.join(self.tmp, "t.c")
        with open(src, "w") as fh:
            fh.write('''#include <stdio.h>
#include "rg_protocol.h"
int main(void) {
    unsigned char b[64] = {0};
    if (sizeof(rg_proposal_t) != 64 || sizeof(rg_decision_t) != 48) return 1;
    if (RG_ZONE_COUNT != 4 || rg_zones[0].min_distance_m < rg_zones[1].min_distance_m) return 2;
    if (rg_required_separation_m(1.5f) < 1.18f || rg_required_separation_m(1.5f) > 1.19f) return 3;
    b[0] = 'a'; b[1] = 'b';
    if (rg_crc32(b, 2) != 0x%08X) return 4;
    return 0;
}
''' % (zlib.crc32(b"ab") & 0xFFFFFFFF))
        base = [cc, "-std=c99", "-pedantic", "-I", self.out1]
        r = subprocess.run(base + ["-fsyntax-only", src], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        exe = os.path.join(self.tmp, "t.out")
        r = subprocess.run(base + [src, "-o", exe], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(subprocess.run([exe]).returncode, 0)


class PyYamlHintTest(unittest.TestCase):
    def test_hint_without_pyyaml(self):
        # a fresh interpreter in which 'import yaml' fails: rgen stops before any work and names
        # an install line for Ubuntu and a venv one for the rest (PEP 668 refuses pip --user on
        # Ubuntu's and Homebrew's Pythons, and a venv refuses --user)
        code = ("import runpy, sys; sys.modules['yaml'] = None; sys.argv = ['rgen.py']; "
                "runpy.run_path(%r, run_name='__main__')" % os.path.join(ROOT, "tools", "rgen.py"))
        r = subprocess.run([sys.executable, "-I", "-c", code], capture_output=True, text=True,
                           timeout=60)
        self.assertEqual((r.returncode, r.stdout), (1, ""), r.stderr)
        self.assertTrue(r.stderr.startswith("rgen: PyYAML is required ("), r.stderr)
        self.assertIn("Ubuntu: sudo apt install python3-yaml", r.stderr)
        self.assertIn("elsewhere: python3 -m pip install pyyaml in a venv", r.stderr)


if __name__ == "__main__":
    unittest.main()
