#!/usr/bin/env python3
"""Tests for tools/release_copy.sh: --dry-run and --yes in a temporary git repository, no network.

  python3 -m unittest tools/tests/test_release_copy.py

A fake gcloud/ssh/scp/sshpass comes first on PATH; it only records a call and fails. The --yes
tests put a second fake gcloud before it (checked to be the one found on PATH), which records the
call, copies the scp source to a local file and answers as a test says; only they set RG_VM,
RG_GCLOUD_CONFIG and RG_VM_ZONE, to dummy values. No code path here can reach a VM. HOME points at
the temp dir, so the user's git configuration is not read.
"""

import hashlib
import os
import re
import shutil
import subprocess
import tarfile
import tempfile
import unittest

TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(TOOLS_DIR, "release_copy.sh")
GIT = shutil.which("git")
BASH = "/bin/bash" if os.path.exists("/bin/bash") else shutil.which("bash")


def git(repo, *args, env=None):
    return subprocess.run([GIT, "-C", repo, "-c", "user.name=t", "-c", "user.email=t@example.invalid",
                           "-c", "commit.gpgsign=false", "-c", "tag.gpgsign=false",
                           "-c", "core.hooksPath=/dev/null"] + list(args),
                          env=env, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          universal_newlines=True).stdout.strip()


def write(path, text, mode=0o644):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(text)
    os.chmod(path, mode)


# The fake gcloud of the --yes tests: one line per call in $FAKE_LOG ("gcloud", then every
# argument, tab-separated); scp copies its source to $FAKE_RECV; $FAKE_MODE picks the answer
# (step 1 is the ssh call whose command says EXISTS, step 3 the one that says READY).
YES_GCLOUD = r"""#!/bin/sh
printf 'gcloud' >> "$FAKE_LOG"
for a in "$@"; do printf '\t%s' "$a" >> "$FAKE_LOG"; done
printf '\n' >> "$FAKE_LOG"
case "$FAKE_MODE:$2:$*" in
  exists:ssh:*EXISTS*) echo EXISTS; exit 3 ;;
  step1fail:ssh:*EXISTS*) echo "ssh: connect to host: Connection timed out" >&2; exit 255 ;;
  scpfail:scp:*) exit 1 ;;
  step3fail:ssh:*READY*) exit 1 ;;
esac
if [ "$2" = scp ]; then cp "$3" "$FAKE_RECV" || exit 1; fi
exit 0
"""


@unittest.skipUnless(GIT and BASH, "needs git and bash")
class ReleaseCopyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.mkdtemp(prefix="rg_release_copy_test_")
        cls.fake = os.path.join(cls.dir, "fakebin")
        cls.calls = os.path.join(cls.dir, "remote_calls.log")
        for name in ("gcloud", "ssh", "scp", "sshpass"):
            write(os.path.join(cls.fake, name),
                  '#!/bin/sh\necho "%s $*" >> "%s"\nexit 99\n' % (name, cls.calls), 0o755)
        cls.fake_yes = os.path.join(cls.dir, "fakebin_yes")
        write(os.path.join(cls.fake_yes, "gcloud"), YES_GCLOUD, 0o755)
        # (no exported bash functions or BASH_ENV: nothing may stand in front of the fakes)
        env = dict((k, v) for k, v in os.environ.items()
                   if not k.startswith(("RG_", "GIT_", "FAKE_", "BASH_FUNC_"))
                   and k not in ("XDG_CONFIG_HOME", "BASH_ENV", "ENV"))
        env.update({"PATH": cls.fake + os.pathsep + os.environ.get("PATH", ""),
                    "HOME": cls.dir, "GIT_CONFIG_NOSYSTEM": "1", "LC_ALL": "C"})
        cls.env = env
        cls.repo = cls.make_repo("repo")
        cls.sha1 = git(cls.repo, "rev-parse", "v-test", env=env)
        cls.sha2 = git(cls.repo, "rev-parse", "HEAD", env=env)
        cls.nfiles = len(git(cls.repo, "ls-files", env=env).splitlines())

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.dir, ignore_errors=True)

    @classmethod
    def make_repo(cls, name, extra=None, executables=True):
        """A repo with the script, a plain file, an executable and a path with a space; commit 1
        is tagged v-test, commit 2 (HEAD, branch main) changes README.md."""
        repo = os.path.join(cls.dir, name)
        os.makedirs(repo)
        git(repo, "init", "-q", env=cls.env)
        git(repo, "symbolic-ref", "HEAD", "refs/heads/main", env=cls.env)
        with open(SCRIPT) as f:
            write(os.path.join(repo, "tools", "release_copy.sh"), f.read(),
                  0o755 if executables else 0o644)
        write(os.path.join(repo, "README.md"), "one\n")
        if executables:
            write(os.path.join(repo, "tools", "run.sh"), "#!/bin/sh\necho run\n", 0o755)
        write(os.path.join(repo, "docs", "notes with space.txt"), "n\n")
        for rel, text in (extra or {}).items():
            write(os.path.join(repo, rel), text)
        git(repo, "add", "-A", env=cls.env)
        git(repo, "commit", "-q", "-m", "one", env=cls.env)
        git(repo, "tag", "v-test", env=cls.env)
        write(os.path.join(repo, "README.md"), "two\n")
        git(repo, "commit", "-q", "-am", "two", env=cls.env)
        return repo

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="tmp_", dir=self.dir)
        if os.path.exists(self.calls):
            os.remove(self.calls)

    def run_copy(self, *args, repo=None, env_extra=None):
        repo = repo or self.repo
        env = dict(self.env, TMPDIR=self.tmp)
        env.update(env_extra or {})
        p = subprocess.run([BASH, os.path.join(repo, "tools", "release_copy.sh")] + list(args),
                           cwd=repo, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                           universal_newlines=True, timeout=120)
        return p.returncode, p.stdout, p.stderr

    def assertNothingSent(self):
        self.assertFalse(os.path.exists(self.calls), "a remote tool was called")
        self.assertEqual(os.listdir(self.tmp), [], "the temp dir was not removed")

    def vm_lines(self, out):
        return [l for l in out.splitlines() if l.lstrip().startswith("gcloud compute ")]

    def run_yes(self, mode):
        """--yes with the fake gcloud of the --yes tests and dummy VM coordinates; returns rc,
        stdout, stderr, the recorded gcloud calls (argument lists) and the scp copy's path."""
        out_dir = tempfile.mkdtemp(prefix="yes_", dir=self.dir)
        log, recv = os.path.join(out_dir, "gcloud.log"), os.path.join(out_dir, "copy.tgz")
        path = self.fake_yes + os.pathsep + self.env["PATH"]
        self.assertEqual(shutil.which("gcloud", path=path), os.path.join(self.fake_yes, "gcloud"))
        rc, out, err = self.run_copy("--yes", env_extra={
            "PATH": path, "RG_VM": "fake-vm", "RG_GCLOUD_CONFIG": "fake-config",
            "RG_VM_ZONE": "fake-zone", "FAKE_MODE": mode, "FAKE_LOG": log, "FAKE_RECV": recv})
        calls = []
        if os.path.exists(log):
            with open(log) as f:
                calls = [line.rstrip("\n").split("\t") for line in f]
        self.assertFalse(os.path.exists(self.calls), "ssh, scp or sshpass was called")
        self.assertEqual(os.listdir(self.tmp), [], "the temp dir was not removed")
        return rc, out, err, calls, recv

    def test_dry_run_head(self):
        rc, out, err = self.run_copy("--dry-run")
        self.assertEqual(rc, 0, out + err)
        self.assertIn("commit %s (ref: HEAD -> refs/heads/main; tags: none)" % self.sha2, out)
        self.assertIn("NOTE: no tag points at %s" % self.sha2[:7], out)
        self.assertIn("%d files of the commit + ./COMMIT" % self.nfiles, out)
        self.assertIn("checked here: ./COMMIT (line 1 = the commit), the tar's commit id, all %d "
                      "files (path, blob id, executable bit)" % self.nfiles, out)
        commit = out.split("release_copy: ./COMMIT:\n", 1)[1].splitlines()[:4]
        self.assertEqual(commit[0].strip(), self.sha2)
        self.assertEqual(commit[1].strip(), "ref: HEAD -> refs/heads/main")
        self.assertEqual(commit[2].strip(), "tags: none")
        self.assertRegex(commit[3].strip(), r"^utc: \d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ$")
        vm = self.vm_lines(out)
        self.assertEqual(len(vm), 3)
        name = re.search(r"~/rg-release/(%s-\d{8}T\d{6}Z)\.tgz" % self.sha2[:7], vm[1]).group(1)
        self.assertIn("mkdir -p ~/rg-release && cd ~/rg-release && if [ -e %s ] || [ -e %s.tgz ]; "
                      "then echo EXISTS; exit 3; fi && mkdir %s" % (name, name, name), vm[0])
        self.assertIn("cd ~/rg-release/%s && " % name, vm[2])
        self.assertIn('[ "$(head -n 1 COMMIT)" = %s ]' % self.sha2, vm[2])
        for line in vm:
            self.assertIn("<RG_VM>", line)
            self.assertIn("--configuration=<RG_GCLOUD_CONFIG> --zone=<RG_VM_ZONE> --quiet", line)
        # what runs or lands on the VM: never ~/reflexguard, never a deletion
        remote = [vm[0].split("--command=", 1)[1], re.search(r"<RG_VM>:(\S+)", vm[1]).group(1),
                  vm[2].split("--command=", 1)[1]]
        self.assertEqual(remote[1], "~/rg-release/%s.tgz" % name)
        for part in remote:
            self.assertNotIn("reflexguard", part)
            self.assertNotRegex(part, r"\brm\b")
        self.assertIn("DRY RUN OK: nothing was sent", out)
        self.assertNothingSent()

    def test_dry_run_of_a_tag(self):
        rc, out, err = self.run_copy("--dry-run", "v-test")
        self.assertEqual(rc, 0, out + err)
        self.assertIn("commit %s (ref: v-test -> refs/tags/v-test; tags: v-test)" % self.sha1, out)
        self.assertNotIn("no tag points at", out)
        self.assertIn("  %s\n  ref: v-test -> refs/tags/v-test\n  tags: v-test\n" % self.sha1, out)
        self.assertIn("~/rg-release/%s-" % self.sha1[:7], out)
        self.assertNothingSent()

    def test_uncommitted_changes_are_not_sent(self):
        path = os.path.join(self.repo, "README.md")
        write(path, "dirty\n")
        try:
            rc, out, err = self.run_copy("--dry-run")
        finally:
            write(path, "two\n")
        self.assertEqual(rc, 0, out + err)
        self.assertIn("NOTE: this checkout has uncommitted changes; they are not sent", out)
        self.assertIn("all %d files (path, blob id, executable bit)" % self.nfiles, out)
        self.assertNothingSent()

    def test_mode_is_required(self):
        for args in ((), ("--dry-run", "--yes"), ("--bogus",), ("--dry-run", "a", "b")):
            rc, out, err = self.run_copy(*args)
            self.assertEqual(rc, 2, (args, out, err))
            self.assertNotIn("DRY RUN OK", out)
        rc, _, err = self.run_copy()
        self.assertIn("choose --dry-run", err)
        self.assertNothingSent()

    def test_yes_needs_the_vm_from_the_environment(self):
        rc, out, err = self.run_copy("--yes")
        self.assertEqual(rc, 2, out + err)
        self.assertIn("--yes needs RG_VM (no default", err)
        rc, out, err = self.run_copy("--yes", env_extra={"RG_VM": "x", "RG_GCLOUD_CONFIG": "y"})
        self.assertEqual(rc, 2, out + err)
        self.assertIn("--yes needs RG_VM_ZONE", err)
        self.assertNothingSent()

    def test_bad_ref_and_bad_tokens(self):
        rc, _, err = self.run_copy("--dry-run", "no-such-ref")
        self.assertEqual(rc, 2)
        self.assertIn("not a commit: no-such-ref", err)
        rc, _, err = self.run_copy("--dry-run", env_extra={"RG_VM": "a b;rm"})
        self.assertEqual(rc, 2)
        self.assertIn("RG_VM may use [A-Za-z0-9_.-] only", err)
        self.assertNothingSent()

    def test_tree_without_executables(self):
        repo = self.make_repo("repo_noexec", executables=False)
        rc, out, err = self.run_copy("--dry-run", repo=repo)
        self.assertEqual(rc, 0, out + err)
        self.assertIn("all 3 files (path, blob id, executable bit)", out)
        self.assertNothingSent()

    def test_archive_that_differs_from_the_tree_is_refused(self):
        # export-ignore keeps a tracked file out of git archive: the check here must catch it
        repo = self.make_repo("repo_ignore", {".gitattributes": "skip.txt export-ignore\n",
                                              "skip.txt": "s\n"})
        rc, out, err = self.run_copy("--dry-run", repo=repo)
        self.assertEqual(rc, 2, out + err)
        self.assertIn("archive check FAILED, nothing sent", err)
        self.assertIn("< skip.txt", err)
        self.assertNotIn("gcloud compute", out)
        self.assertNothingSent()

    def test_help_has_the_checklist(self):
        rc, out, _ = self.run_copy("--help")
        self.assertEqual(rc, 0)
        for item in ("Release checklist", "1. Tag", "2. git archive + ./COMMIT",
                     "3. flock ~/qnx_target.lock", "4. llama-server stopped",
                     "5. uptime and top 3 recorded", "6. No --allow-load",
                     "7. Regression under the name tools/results_index.py lists",
                     "--out results/regression_$(head -c 7 COMMIT)_qnx_target_$(date -u +%F).txt",
                     "8. Copy the results files back unchanged"):
            self.assertIn(item, out)
        self.assertNothingSent()

    def test_help_from_the_tools_directory(self):
        p = subprocess.run([BASH, "./release_copy.sh", "--help"], cwd=os.path.join(self.repo, "tools"),
                           env=dict(self.env, TMPDIR=self.tmp), stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, universal_newlines=True, timeout=120)
        self.assertEqual((p.returncode, p.stderr), (0, ""))
        self.assertIn("Release checklist", p.stdout)
        self.assertNothingSent()

    def test_dry_run_from_a_long_path(self):
        # git 2.39.5 (Apple Git-154) get-tar-commit-id printed nothing and returned 1 when started
        # in a directory whose path is longer than 128 characters; the check must still pass
        repo = self.make_repo(os.path.join("d" * 60, "e" * 60, "repo_long"))
        self.assertGreater(len(os.path.realpath(repo)), 128)
        rc, out, err = self.run_copy("--dry-run", repo=repo)
        self.assertEqual(rc, 0, out + err)
        self.assertIn("checked here: ./COMMIT (line 1 = the commit), the tar's commit id, all %d "
                      "files (path, blob id, executable bit)" % self.nfiles, out)
        self.assertIn("DRY RUN OK: nothing was sent", out)
        self.assertNothingSent()

    def test_yes_runs_the_three_vm_steps_in_order(self):
        rc, out, err, calls, recv = self.run_yes("ok")
        self.assertEqual(rc, 0, out + err)
        self.assertEqual([c[:3] for c in calls], [["gcloud", "compute", "ssh"],
                                                  ["gcloud", "compute", "scp"],
                                                  ["gcloud", "compute", "ssh"]])
        ssh1, scp, ssh3 = calls
        gc = ["--configuration=fake-config", "--zone=fake-zone", "--quiet"]
        self.assertEqual(ssh1[3:7], ["fake-vm"] + gc)
        self.assertEqual(ssh3[3:7], ["fake-vm"] + gc)
        self.assertEqual(scp[5:], gc)
        name = re.match(r"fake-vm:~/rg-release/(%s-\d{8}T\d{6}Z)\.tgz$" % self.sha2[:7],
                        scp[4]).group(1)
        self.assertEqual((len(ssh1), len(ssh3)), (8, 8))
        self.assertTrue(ssh1[7].startswith("--command=") and ssh3[7].startswith("--command="))
        step1, step3 = ssh1[7][len("--command="):], ssh3[7][len("--command="):]
        self.assertEqual(step1, "mkdir -p ~/rg-release && cd ~/rg-release && if [ -e {0} ] || "
                                "[ -e {0}.tgz ]; then echo EXISTS; exit 3; fi && mkdir {0}".format(name))
        # what was copied: the commit's files plus ./COMMIT, with the sha256 that step 3 checks
        with open(recv, "rb") as f:
            tgz_sha = hashlib.sha256(f.read()).hexdigest()
        self.assertIn('cd ~/rg-release/%s && [ "$(sha256sum < ../%s.tgz | cut -c1-64)" = %s ]'
                      % (name, name, tgz_sha), step3)
        self.assertIn('tar -xzf ../%s.tgz && [ "$(head -n 1 COMMIT)" = %s ]' % (name, self.sha2), step3)
        with tarfile.open(recv) as t:
            files = sorted(m.name for m in t.getmembers() if m.isfile())
            commit = t.extractfile("COMMIT").read().decode()
        self.assertEqual(commit.splitlines()[0], self.sha2)
        tree = git(self.repo, "ls-tree", "-r", "--name-only", self.sha2, env=self.env).splitlines()
        self.assertEqual(files, sorted(tree + ["COMMIT"]))
        for cmd in (step1, step3):
            self.assertNotIn("reflexguard", cmd)
            self.assertNotRegex(cmd, r"\brm\b")
            # the remote commands parse as sh (-n: read only, nothing is run)
            p = subprocess.run(["/bin/sh", "-n", "-c", cmd], stdout=subprocess.PIPE,
                               stderr=subprocess.PIPE, universal_newlines=True, timeout=60)
            self.assertEqual(p.returncode, 0, p.stderr)
        self.assertIn("RELEASE COPY OK: commit %s in ~/rg-release/%s on the VM" % (self.sha2, name), out)

    def test_yes_refuses_an_existing_directory_on_the_vm(self):
        rc, out, err, calls, recv = self.run_yes("exists")
        self.assertEqual(rc, 3, out + err)
        self.assertIn("  vm: EXISTS", out)
        self.assertRegex(out, r"REFUSED: ~/rg-release/%s-\d{8}T\d{6}Z or \S+\.tgz exists on the "
                              r"VM; nothing sent" % self.sha2[:7])
        self.assertEqual([c[2] for c in calls], ["ssh"])
        self.assertFalse(os.path.exists(recv))

    def test_yes_stops_at_the_first_failed_step(self):
        for mode, msg, steps in (("step1fail", "FAILED: VM step 1 (exit 255); nothing sent", ["ssh"]),
                                 ("scpfail", "FAILED: the copy;", ["ssh", "scp"]),
                                 ("step3fail", "FAILED: check or extract on the VM;", ["ssh", "scp", "ssh"])):
            with self.subTest(mode=mode):
                rc, out, err, calls, _ = self.run_yes(mode)
                self.assertEqual(rc, 1, out + err)
                self.assertIn(msg, out)
                self.assertNotIn("RELEASE COPY OK", out)
                self.assertEqual([c[2] for c in calls], steps)


if __name__ == "__main__":
    unittest.main()
