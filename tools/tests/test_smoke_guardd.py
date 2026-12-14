#!/usr/bin/env python3
"""tools/smoke_guardd.py's target address: the first argument, else $QNX_IP, else 192.168.122.146.

  python3 -m unittest tools/tests/test_smoke_guardd.py

Each case imports the module in a fresh interpreter with the given sys.argv and environment and
prints QNX. Importing sends nothing (tools/host_smoke.sh imports it too); main() is never called.
"""

import os
import subprocess
import sys
import unittest

TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT = "192.168.122.146"


def target(argv, qnx_ip=None):
    env = dict((k, v) for k, v in os.environ.items() if k != "QNX_IP")
    if qnx_ip is not None:
        env["QNX_IP"] = qnx_ip
    code = ("import sys; sys.argv = %r; sys.path.insert(0, %r); import smoke_guardd; print(smoke_guardd.QNX)"
            % (["smoke_guardd.py"] + argv, TOOLS_DIR))
    r = subprocess.run([sys.executable, "-I", "-c", code], env=env, stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE, universal_newlines=True, timeout=60)
    if r.returncode != 0:
        raise AssertionError(r.stderr)
    return r.stdout.strip()


class SmokeGuarddTargetTest(unittest.TestCase):
    def test_argument_first(self):
        self.assertEqual(target(["192.0.2.1"], "192.0.2.2"), "192.0.2.1")
        self.assertEqual(target(["127.0.0.1"]), "127.0.0.1")

    def test_qnx_ip_without_argument(self):
        self.assertEqual(target([], "192.0.2.2"), "192.0.2.2")

    def test_default(self):
        self.assertEqual(target([]), DEFAULT)

    def test_empty_values_count_as_not_given(self):
        # e.g. python3 tools/smoke_guardd.py "$QNX_IP" with QNX_IP unset or empty
        self.assertEqual(target([""], "192.0.2.2"), "192.0.2.2")
        self.assertEqual(target([""], ""), DEFAULT)
        self.assertEqual(target([], ""), DEFAULT)


if __name__ == "__main__":
    unittest.main()
