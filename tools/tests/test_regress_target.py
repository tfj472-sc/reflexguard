#!/usr/bin/env python3
"""Tests of tools/regress_target.sh pieces that need no VM and no target.

  python3 -m unittest tools/tests/test_regress_target.py

wait_free (defined inside run_all) is cut out of the script as it is and run in bash with a stub
TSH that answers the way the target's ssh can: a full listing, a listing with a guard in it, part of
a listing from an ssh that failed or timed out, nothing at all. seq and sleep are stubbed, so a wait
is 3 polls and takes no time. Nothing here runs ssh, sshpass or the script itself.
"""

import os
import re
import shutil
import subprocess
import tempfile
import unittest

TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(TOOLS_DIR, "regress_target.sh")
BASH = "/bin/bash" if os.path.exists("/bin/bash") else shutil.which("bash")

# pidin -f an output (process id and name, as tools/tests/test_reaction_test.py answers it); no
# rg_guardd in LISTING
LISTING = "     pid name\n       1 procnto-smp-instr\n  123457 sbin/devc-pty\n"
GUARD = "  987654 tmp/rg_guardd_reg4242\n"

# TSH answers call k with $DIR/out<k> and exit status $DIR/rc<k> (the last answer repeats) and
# records each command; seq gives 3 polls instead of 60, sleep does not wait
STUBS = r'''
TSH() {
  local n k
  n=$(( $(cat "$DIR/calls") + 1 )); echo "$n" > "$DIR/calls"
  printf '%s\n' "$1" >> "$DIR/cmds"
  k=$n; [ "$k" -le "$NANS" ] || k=$NANS
  cat "$DIR/out$k"
  return "$(cat "$DIR/rc$k")"
}
seq() { echo 1; echo 2; echo 3; }
sleep() { :; }
'''


def script_text():
    with open(SCRIPT, encoding="utf-8") as f:
        return f.read()


def wait_free_source():
    m = re.search(r"^  wait_free\(\) \{.*?return 1; \}$", script_text(), re.M | re.S)
    if not m:
        raise AssertionError("wait_free() not found in tools/regress_target.sh")
    return m.group(0)


class WaitFreeTest(unittest.TestCase):
    """wait_free returns 0 (no rg_guardd of anyone running) only for a listing that came back:
    the ssh succeeded and printed something, and none of it is an rg_guardd."""

    def run_wait_free(self, answers):
        with tempfile.TemporaryDirectory(prefix="rg_regress_test_") as d:
            for k, (out, rc) in enumerate(answers, 1):
                with open(os.path.join(d, "out%d" % k), "w") as f:
                    f.write(out)
                with open(os.path.join(d, "rc%d" % k), "w") as f:
                    f.write(str(rc))
            with open(os.path.join(d, "calls"), "w") as f:
                f.write("0")
            script = STUBS + wait_free_source() + '\nwait_free; echo "rc=$?"\n'
            env = dict(os.environ, DIR=d, NANS=str(len(answers)))
            p = subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=30, env=env)
            with open(os.path.join(d, "calls")) as f:
                calls = int(f.read())
            with open(os.path.join(d, "cmds")) as f:
                cmds = f.read().splitlines()
        self.assertEqual(p.stderr, "")
        return p.stdout.strip(), calls, cmds

    def test_clean_listing_is_free(self):
        self.assertEqual(self.run_wait_free([(LISTING, 0)])[:2], ("rc=0", 1))

    def test_running_guard_is_not_free(self):
        self.assertEqual(self.run_wait_free([(LISTING + GUARD, 0)])[:2], ("rc=1", 3))

    def test_failed_listing_is_not_free(self):
        # part of a listing from an ssh that failed (255): the missing part may hold a guard
        self.assertEqual(self.run_wait_free([(LISTING, 255)])[:2], ("rc=1", 3))

    def test_timed_out_listing_is_not_free(self):
        # TSH's timeout 60 exits 124 after printing what came back so far
        self.assertEqual(self.run_wait_free([(LISTING, 124)])[:2], ("rc=1", 3))

    def test_empty_listing_is_not_free(self):
        self.assertEqual(self.run_wait_free([("", 0)])[:2], ("rc=1", 3))

    def test_free_after_a_failed_listing(self):
        self.assertEqual(self.run_wait_free([(LISTING, 255), (LISTING, 0)])[:2], ("rc=0", 2))

    def test_listing_runs_as_root(self):
        cmds = self.run_wait_free([(LISTING, 0)])[2]
        self.assertEqual(cmds, ["echo qnxuser | sudo -S -p '' sh -c 'pidin -f an'"])


class ScriptTest(unittest.TestCase):
    def test_script_parses(self):
        p = subprocess.run([BASH, "-n", SCRIPT], capture_output=True, text=True, timeout=30)
        self.assertEqual((p.returncode, p.stderr), (0, ""))

    def test_tsh_is_bounded(self):
        m = re.search(r"^TSH\(\) \{(.*)\}$", script_text(), re.M)
        self.assertIsNotNone(m)
        self.assertIn("timeout 60 ", m.group(1))
        self.assertIn("< /dev/null", m.group(1))


if __name__ == "__main__":
    unittest.main()
