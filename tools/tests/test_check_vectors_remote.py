#!/usr/bin/env python3
"""The --remote recipe of tools/check_vectors.py's usage text, with a fake sshpass, no network:

  python3 -m unittest tools/tests/test_check_vectors_remote.py

check_vectors.py --remote "QNX_SUDO=0 tools/qnx_target.sh BINARY" must copy the binary to the
target before it runs it, pass the host-key options on the scp and on the ssh call, give the
binary every vector line on its stdin and read its answers. A fake sshpass comes first on PATH
(with a fake ssh and scp that only record a call and fail). For scp it copies the file into a
temporary directory that stands for the target; for ssh it runs the remote command with sh, with
/tmp/ mapped into that directory, and it refuses a command that names sudo. The binary is a
stand-in for vectors_cli_qnx: it keeps its arguments and its stdin and prints the expected
answers of the vectors file. So this checks the plumbing only; make host-test checks the C
monitor itself.
"""

import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(TOOLS_DIR)
CHECK = os.path.join(TOOLS_DIR, "check_vectors.py")
VECTORS = os.path.join(REPO, "gen", "test_vectors.json")
HOSTKEY_OPTS = "-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null"

# fake sshpass -p PASS scp|ssh [-q] [-o OPT]... ARGS: one line per call in $FAKE_LOG
FAKE_SSHPASS = r"""#!/bin/sh
printf '%s\n' "$*" >> "$FAKE_LOG"
[ "$1" = -p ] || exit 90
prog=$3
shift 3
while [ $# -gt 0 ]; do
  case "$1" in -o) shift 2 ;; -q) shift ;; *) break ;; esac
done
case "$prog" in
  scp) cp "$1" "$FAKE_ROOT${2#*:}" ;;
  ssh) case "$2" in *sudo*) exit 91 ;; esac
       exec sh -c "$(printf '%s' "$2" | sed "s|/tmp/|$FAKE_ROOT/tmp/|g")" ;;
  *) exit 92 ;;
esac
"""


def write(path, text, mode=0o644):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(text)
    os.chmod(path, mode)


@unittest.skipUnless(os.path.exists("/bin/bash"), "tools/qnx_target.sh runs with /bin/bash")
class CheckVectorsRemoteTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="rg_check_vectors_remote_")
        self.addCleanup(shutil.rmtree, self.dir, True)
        fake = os.path.join(self.dir, "fakebin")
        self.log = os.path.join(self.dir, "calls.log")
        self.root = os.path.join(self.dir, "target")
        os.makedirs(os.path.join(self.root, "tmp"))
        write(os.path.join(fake, "sshpass"), FAKE_SSHPASS, 0o755)
        for name in ("ssh", "scp"):
            write(os.path.join(fake, name), '#!/bin/sh\necho "%s $*" >> "$FAKE_LOG"\nexit 99\n' % name,
                  0o755)
        # nothing may stand in front of the fakes (no exported bash functions or BASH_ENV)
        env = dict((k, v) for k, v in os.environ.items()
                   if not k.startswith(("QNX_", "FAKE_", "BASH_FUNC_")) and k not in ("BASH_ENV", "ENV"))
        env.update({"PATH": fake + os.pathsep + os.environ.get("PATH", ""), "LC_ALL": "C",
                    "QNX_IP": "192.0.2.1", "FAKE_LOG": self.log, "FAKE_ROOT": self.root})
        self.env = env

    def stand_in(self, doc):
        """The vectors_cli_qnx stand-in, not executable here: only the copy on the 'target' runs,
        after the remote command's chmod +x."""
        answers = os.path.join(self.dir, "answers.txt")
        with open(answers, "w") as f:
            for v in doc["vectors"]:
                e = v["expected"]
                f.write("%s %s %.6f %.6f %.6f\n" % (e["decision"], e["reason"], e["applied_vx_mps"],
                                                     e["applied_vy_mps"], e["applied_wz_radps"]))
        self.got_args = os.path.join(self.dir, "got_args.txt")
        self.got_stdin = os.path.join(self.dir, "got_stdin.txt")
        binary = os.path.join(self.dir, "build", "vectors_cli_qnx")
        write(binary, '#!/bin/sh\nprintf "%%s\\n" "$*" > "%s"\ncat > "%s"\ncat "%s"\n'
              % (self.got_args, self.got_stdin, answers))
        return binary

    def run_check(self, binary, vectors=VECTORS):
        argv = [sys.executable, "-I", CHECK, "--remote", "QNX_SUDO=0 tools/qnx_target.sh " + binary]
        if vectors != VECTORS:
            argv[3:3] = ["--vectors", vectors]
        return subprocess.run(argv, cwd=REPO, env=self.env, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, universal_newlines=True, timeout=120)

    def test_recipe_copies_then_runs_with_hostkey_options(self):
        with open(VECTORS) as f:
            doc = json.load(f)
        n = len(doc["vectors"])
        r = self.run_check(self.stand_in(doc))
        self.assertEqual(r.returncode, 0, r.stdout[-2000:] + r.stderr[-2000:])
        self.assertEqual(r.stdout.splitlines()[-1], "VECTORS %d/%d match" % (n, n))
        with open(self.log) as f:
            calls = f.read().splitlines()
        self.assertEqual(len(calls), 2, calls)
        self.assertTrue(calls[0].startswith("-p qnxuser scp " + HOSTKEY_OPTS), calls[0])
        self.assertTrue(calls[0].endswith(" qnxuser@192.0.2.1:/tmp/vectors_cli_qnx"), calls[0])
        self.assertTrue(calls[1].startswith("-p qnxuser ssh " + HOSTKEY_OPTS), calls[1])
        self.assertIn("qnxuser@192.0.2.1 chmod +x /tmp/vectors_cli_qnx && /tmp/vectors_cli_qnx", calls[1])
        self.assertNotIn("sudo", calls[1])
        with open(self.got_stdin) as f:
            self.assertEqual(f.read().splitlines(),
                             ["%s %s %s" % (v["input"]["proposal_hex"], v["input"]["range_m"],
                                            v["input"]["age_ms"]) for v in doc["vectors"]])

    def test_recipe_passes_the_harness_robot_position(self):
        with open(VECTORS) as f:
            doc = json.load(f)
        doc["harness_robot_xy"] = [2.5, 7.0]
        vectors = os.path.join(self.dir, "robot_vectors.json")
        with open(vectors, "w") as f:
            json.dump(doc, f)
        r = self.run_check(self.stand_in(doc), vectors)
        n = len(doc["vectors"])
        self.assertEqual(r.returncode, 0, r.stdout[-2000:] + r.stderr[-2000:])
        self.assertEqual(r.stdout.splitlines()[-1], "VECTORS %d/%d match" % (n, n))
        with open(self.got_args) as f:
            self.assertEqual(f.read(), "--robot 2.5 7.0\n")


if __name__ == "__main__":
    unittest.main()
