"""Tests of rgisaac.paths (build group F1): module identity (rgisaac, amr_sim and rg_bridge load
from this tree, and a foreign module is refused with exit 9), the source COMMIT, output directories,
tool.pid, the signal dispositions, and run_main's exit path with a fake isaacsim
(support.fake_isaacsim): close with 9 when assert_own fails, 6 for ExitError(6), 143 for a
KeyboardInterrupt after a recorded SIGTERM, 1 for another exception; a failing cleanup changes
nothing; meta.json gets exit_code, after every cleanup and before app.close. A signal still pending
when the body ends is only recorded, and the dispositions run_main found are back once it returns.
Subprocess runs send a real SIGINT and SIGTERM to a tool whose fake app ends the process inside
close(), as Kit's fast shutdown does, and to a process that goes on after run_main returned.

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_paths.py -v
Signals sent to this test process go only to a handler of rgisaac.paths, checked first; every
test restores the dispositions it changed. Temporary directories live outside the tree; nothing
is created under the tree's results/.
"""
import contextlib
import io
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import textwrap
import threading
import time
import types
import unittest
from unittest import mock

import support

import amr_sim  # noqa: E402,F401  (loaded from this tree through support's sys.path)
import rg_bridge  # noqa: E402,F401
from rgisaac import paths, wire  # noqa: E402

SIGNALS = tuple(getattr(signal, n) for n in ("SIGINT", "SIGTERM", "SIGHUP", "SIGPIPE")
                if hasattr(signal, n))
UTC_ISO_RE = re.compile(r"^[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}Z$")
SHA = "0123456789abcdef0123456789abcdef01234567"
KIT_CONFIG = wire.kit_config(wire.LIVE_RENDERER, (1280, 720), wire.CPU_THREADS_DEFAULT)
_MISSING = object()


@contextlib.contextmanager
def saved_signals():
    """Restore the dispositions of SIGINT, SIGTERM, SIGHUP and SIGPIPE afterwards."""
    saved = {s: signal.getsignal(s) for s in SIGNALS}
    try:
        yield
    finally:
        for s, handler in saved.items():
            if handler is not None:
                signal.signal(s, handler)


@contextlib.contextmanager
def fake_modules(**mods):
    """Put modules into sys.modules for the block (a value None removes the entry); the previous
    entries are restored afterwards."""
    saved = {name: sys.modules.get(name, _MISSING) for name in mods}
    try:
        for name, mod in mods.items():
            if mod is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = mod
        yield
    finally:
        for name, old in saved.items():
            if old is _MISSING:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = old


def module_at(name, path):
    mod = types.ModuleType(name)
    mod.__file__ = path
    return mod


def send_own_signal(signum):
    """Send `signum` to this process, but only when a handler of rgisaac.paths will take it (a
    missing handler would end the test run); then give the handler time to raise."""
    handler = signal.getsignal(signum)
    if getattr(handler, "__module__", None) != paths.__name__:
        raise AssertionError("no rgisaac.paths handler for signal %d: %r" % (signum, handler))
    signal.raise_signal(signum)
    for _ in range(200):            # the handler runs at the next bytecode; never this long
        time.sleep(0.01)


def read_json(path):
    with open(path) as f:
        return json.load(f)


class TreeTests(unittest.TestCase):
    def test_tree_root_is_this_tree(self):
        root = paths.tree_root()
        self.assertEqual(root, os.path.realpath(support.ROOT))
        self.assertTrue(os.path.isabs(root))
        self.assertTrue(os.path.isfile(os.path.join(root, "sim", "isaac", "rgisaac", "paths.py")))

    def test_sys_path_entries(self):
        self.assertEqual(paths.sys_path_entries(support.ROOT),
                         [support.ISAAC_DIR, support.SIM_DIR, support.BRIDGE_DIR])
        rel = os.path.relpath(support.ROOT)
        self.assertEqual(paths.sys_path_entries(rel), paths.sys_path_entries(support.ROOT))

    def test_module_file(self):
        self.assertEqual(paths.module_file("rgisaac.wire"), os.path.realpath(wire.__file__))
        self.assertIsNone(paths.module_file("rg_never_loaded_module_xyz"))
        with fake_modules(rg_fake_no_file=types.ModuleType("rg_fake_no_file")):
            self.assertIsNone(paths.module_file("rg_fake_no_file"))


class ModuleIdentityTests(unittest.TestCase):
    def test_rgisaac_amr_sim_and_rg_bridge_load_from_this_tree(self):
        root = paths.tree_root()
        for name in ("rgisaac", "rgisaac.paths", "rgisaac.wire", "amr_sim", "rg_bridge"):
            path = paths.module_file(name)
            self.assertIsNotNone(path, name)
            self.assertTrue(path.startswith(root + os.sep), (name, path))
        self.assertTrue(paths.module_file("rgisaac").startswith(
            os.path.realpath(support.ISAAC_DIR) + os.sep))
        paths.assert_own(support.ISAAC_DIR, support.ROOT)            # no exception

    def test_a_foreign_module_is_refused_with_exit_9(self):
        with support.temp_dir() as d:
            foreign = os.path.join(d, "mock_qnx.py")
            with fake_modules(mock_qnx=module_at("mock_qnx", foreign)):
                with self.assertRaises(wire.ExitError) as cm:
                    paths.assert_own(support.ISAAC_DIR, support.ROOT)
        e = cm.exception
        self.assertEqual(e.code, wire.EXIT_SETUP)
        self.assertIn("mock_qnx loaded from %s, not from %s"
                      % (os.path.realpath(foreign), os.path.realpath(support.ROOT)), str(e))

    def test_an_rgisaac_module_must_come_from_sim_isaac(self):
        outside_here = os.path.join(support.ROOT, "sim", "rg_shadow.py")   # under root only
        with fake_modules(**{"rgisaac.zz_shadow": module_at("rgisaac.zz_shadow", outside_here)}):
            with self.assertRaises(wire.ExitError) as cm:
                paths.assert_own(support.ISAAC_DIR, support.ROOT)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIn("rgisaac.zz_shadow loaded from", str(cm.exception))
        self.assertIn(os.path.realpath(support.ISAAC_DIR), str(cm.exception))

    def test_a_loaded_module_without_a_file_is_refused(self):
        with fake_modules(rg_bridge=types.ModuleType("rg_bridge")):
            with self.assertRaises(wire.ExitError) as cm:
                paths.assert_own(support.ISAAC_DIR, support.ROOT)
        self.assertIn("rg_bridge loaded from <no file>", str(cm.exception))

    def test_every_offender_is_named(self):
        with support.temp_dir() as d:
            with fake_modules(amr_sim=module_at("amr_sim", os.path.join(d, "amr_sim.py")),
                              mock_qnx=module_at("mock_qnx", os.path.join(d, "mock_qnx.py"))):
                with self.assertRaises(wire.ExitError) as cm:
                    paths.assert_own(support.ISAAC_DIR, support.ROOT)
        msg = str(cm.exception)
        self.assertIn("amr_sim loaded from", msg)
        self.assertIn("; mock_qnx loaded from", msg)

    def test_a_module_that_is_not_loaded_is_skipped(self):
        with fake_modules(mock_qnx=None):
            paths.assert_own(support.ISAAC_DIR, support.ROOT)
        with fake_modules(mock_qnx=None):       # sys.modules[name] = None blocks an import
            sys.modules["mock_qnx"] = None
            paths.assert_own(support.ISAAC_DIR, support.ROOT)

    def test_the_tree_comes_first_in_a_fresh_interpreter(self):
        """An entry script's path setup wins over a same-named module earlier on sys.path; a
        same-named module imported before the setup (as Kit could) is refused."""
        code = textwrap.dedent("""
            import sys
            shadow, isaac, root, early = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
            sys.path.insert(0, shadow)
            if early == "1":
                import amr_sim                    # the shadow, imported before the setup
            sys.path[:0] = [isaac]
            from rgisaac import paths, wire
            sys.path[:0] = paths.sys_path_entries(root)
            import amr_sim, rg_bridge, rgisaac
            try:
                paths.assert_own(isaac, root)
                print("own")
            except wire.ExitError as e:
                print("exit %d: %s" % (e.code, e))
            """)
        with support.temp_dir() as d:
            with open(os.path.join(d, "amr_sim.py"), "w") as f:
                f.write("SHADOW = True\n")
            for early, expect in (("0", "own"), ("1", "exit 9: amr_sim loaded from")):
                r = subprocess.run([support.PYTHON, "-c", code, d, support.ISAAC_DIR,
                                    support.ROOT, early], cwd=d, stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, universal_newlines=True, timeout=120)
                self.assertEqual(r.returncode, 0, r.stderr)
                self.assertTrue(r.stdout.startswith(expect), (early, r.stdout, r.stderr))


class SourceCommitTests(unittest.TestCase):
    def commit(self, text):
        with support.temp_dir() as root:
            if text is not None:
                with open(os.path.join(root, wire.SOURCE_COMMIT_FILE), "w", newline="") as f:
                    f.write(text)
            return paths.source_commit(root)

    def test_no_file(self):
        self.assertEqual(self.commit(None), ("unknown", False))

    def test_release_copy_and_push_formats(self):
        self.assertEqual(self.commit("%s\nref: main\ntags: none\nutc: x\n" % SHA), (SHA, False))
        self.assertEqual(self.commit(SHA + "-DIRTY\n"), (SHA + "-DIRTY", True))
        self.assertEqual(self.commit(SHA + "\r\n"), (SHA, False))
        self.assertEqual(self.commit(SHA), (SHA, False))
        self.assertEqual(self.commit("1234567\n"), ("1234567", False))
        self.assertEqual(self.commit("unknown\n"), ("unknown", False))

    def test_lines_that_do_not_match_are_unknown(self):
        for bad in ("", "\n", "not a sha\n", SHA.upper() + "\n", "123456\n", SHA + "0\n",
                    SHA + "-dirty\n", "-DIRTY\n", "\n" + SHA + "\n", "\xff" * 7 + "\n"):
            self.assertEqual(self.commit(bad), ("unknown", False), repr(bad))

    def test_an_unreadable_commit_file_is_unknown(self):
        with support.temp_dir() as root:
            os.mkdir(os.path.join(root, wire.SOURCE_COMMIT_FILE))
            self.assertEqual(paths.source_commit(root), ("unknown", False))


class CheckOutdirTests(unittest.TestCase):
    """A fake tree root in a temporary directory, with its own results/."""

    def setUp(self):
        self.ctx = support.temp_dir()
        self.root = self.ctx.__enter__()
        self.addCleanup(self.ctx.__exit__, None, None, None)
        self.results = os.path.join(self.root, "results")
        os.mkdir(self.results)

    def code(self, *args, **kw):
        with self.assertRaises(wire.ExitError) as cm:
            paths.check_outdir(*args, **kw)
        return cm.exception.code, str(cm.exception)

    def test_results_is_refused_with_exit_2_and_nothing_is_created(self):
        for path in (self.results, os.path.join(self.results, "take"),
                     os.path.join(self.root, "sim", "..", "results", "a", "b")):
            code, msg = self.code(path, self.root)
            self.assertEqual(code, wire.EXIT_USAGE, path)
            self.assertIn("results/", msg)
        link = os.path.join(self.root, "link_to_results")
        os.symlink(self.results, link)
        self.assertEqual(self.code(os.path.join(link, "take"), self.root)[0], wire.EXIT_USAGE)
        self.assertEqual(os.listdir(self.results), [])

    def test_no_path_is_refused_with_exit_2(self):
        for path in (None, "", "   "):
            self.assertEqual(self.code(path, self.root)[0], wire.EXIT_USAGE, repr(path))

    def test_a_new_directory_is_created_and_returned_absolute(self):
        target = os.path.join(self.root, "out", "takes", "20261205T101500Z_smoke_g1")
        out = paths.check_outdir(os.path.relpath(target), self.root)
        self.assertEqual(out, target)
        self.assertTrue(os.path.isabs(out) and os.path.isdir(out))
        self.assertEqual(paths.check_outdir(target, self.root), target)       # still clean
        self.assertEqual(paths.check_outdir(os.path.join(self.root, "results_x"), self.root),
                         os.path.join(self.root, "results_x"))

    def test_take_sh_files_may_exist(self):
        d = os.path.join(self.root, "take")
        os.mkdir(d)
        for name in ("live.fifo", "live.mkv", "render.fifo", "ffmpeg.log", "preview.jpg"):
            open(os.path.join(d, name), "w").close()
        self.assertEqual(paths.check_outdir(d, self.root), d)

    def test_another_process_files_are_refused_with_exit_9(self):
        for name in wire.PROCESS_OWN_NAMES + ("batch01", "batch123"):
            d = tempfile.mkdtemp(dir=self.root)
            path = os.path.join(d, name)
            if name in (wire.CONTACT_DIR, "batch01", "batch123"):
                os.mkdir(path)
            else:
                open(path, "w").close()
            code, msg = self.code(d, self.root)
            self.assertEqual(code, wire.EXIT_SETUP, name)
            self.assertIn(name, msg)

    def test_create_false_does_not_create(self):
        target = os.path.join(self.root, "not_made")
        self.assertEqual(paths.check_outdir(target, self.root, create=False), target)
        self.assertFalse(os.path.exists(target))
        self.assertEqual(self.code(self.results, self.root, create=False)[0], wire.EXIT_USAGE)

    def test_a_file_in_the_way_is_refused_with_exit_9(self):
        f = os.path.join(self.root, "a_file")
        open(f, "w").close()
        for create in (True, False):
            self.assertEqual(self.code(f, self.root, create=create)[0], wire.EXIT_SETUP)
        self.assertEqual(self.code(os.path.join(f, "below"), self.root)[0], wire.EXIT_SETUP)

    @unittest.skipIf(hasattr(os, "geteuid") and os.geteuid() == 0, "root can list anything")
    def test_an_unlistable_directory_is_refused_with_exit_9(self):
        d = os.path.join(self.root, "locked")
        os.mkdir(d)
        os.chmod(d, 0)
        self.addCleanup(os.chmod, d, 0o700)
        self.assertEqual(self.code(d, self.root)[0], wire.EXIT_SETUP)


class WritePidTests(unittest.TestCase):
    def test_tool_pid_holds_this_pid_and_is_never_overwritten(self):
        with support.temp_dir() as d:
            path = paths.write_pid(d)
            self.assertEqual(path, os.path.join(d, wire.FILE_TOOL_PID))
            with open(path) as f:
                self.assertEqual(f.read(), "%d\n" % os.getpid())
            with self.assertRaises(wire.ExitError) as cm:
                paths.write_pid(d)
            self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
            with open(path) as f:
                self.assertEqual(f.read(), "%d\n" % os.getpid())

    def test_a_missing_directory_is_exit_9(self):
        with support.temp_dir() as d:
            with self.assertRaises(wire.ExitError) as cm:
                paths.write_pid(os.path.join(d, "missing"))
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)

    @unittest.skipIf(hasattr(os, "geteuid") and os.geteuid() == 0, "root can write anything")
    def test_a_read_only_directory_is_exit_9(self):
        with support.temp_dir() as d:
            os.chmod(d, 0o500)
            try:
                with self.assertRaises(wire.ExitError) as cm:
                    paths.write_pid(d)
            finally:
                os.chmod(d, 0o700)
            self.assertEqual(os.listdir(d), [])
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)


class SignalTests(unittest.TestCase):
    def setUp(self):
        ctx = saved_signals()
        ctx.__enter__()
        self.addCleanup(ctx.__exit__, None, None, None)

    def test_dispositions(self):
        paths.install_signals()
        handlers = [signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)]
        for h in handlers:
            self.assertTrue(callable(h))
            self.assertEqual(h.__module__, paths.__name__)
        self.assertEqual(len(set(handlers)), 1)
        self.assertEqual(signal.getsignal(signal.SIGPIPE), signal.SIG_IGN)
        paths.install_signals()                                    # idempotent
        self.assertEqual(signal.getsignal(signal.SIGTERM), handlers[0])
        self.assertEqual(signal.getsignal(signal.SIGPIPE), signal.SIG_IGN)

    def test_the_handler_records_the_signal_and_raises_keyboardinterrupt(self):
        paths.install_signals()
        handler = signal.getsignal(signal.SIGTERM)
        with self.assertRaises(KeyboardInterrupt):
            handler(signal.SIGTERM, None)
        self.assertEqual(paths.last_signal(), signal.SIGTERM)

    def test_a_real_sighup_raises_keyboardinterrupt(self):
        paths.install_signals()
        with self.assertRaises(KeyboardInterrupt):
            send_own_signal(signal.SIGHUP)
        self.assertEqual(paths.last_signal(), signal.SIGHUP)


class RunMainTests(unittest.TestCase):
    """run_main with support.fake_isaacsim(): SimulationApp records close(exit_code=...)."""

    def setUp(self):
        ctx = saved_signals()
        ctx.__enter__()
        self.addCleanup(ctx.__exit__, None, None, None)
        tmp = support.temp_dir()
        self.dir = tmp.__enter__()
        self.addCleanup(tmp.__exit__, None, None, None)
        self.meta_path = os.path.join(self.dir, wire.FILE_META)

    def run_tool(self, body, *, kit=True, here=support.ISAAC_DIR, meta=True, meta_path=True,
                 app_cls=None, log=None):
        """Returns (rc, closes of the one app or None, notes, meta.json on disk or None,
        stderr). log: a callable that gets every note after it was appended to notes."""
        notes = []

        def note(msg):
            notes.append(msg)
            if log is not None:
                log(msg)
        m = wire.meta_skeleton("smoke", "smoke_g1.py", ["--out", self.dir]) if meta else None
        if m is not None:
            wire.write_json_atomic(self.meta_path, m)
        err = io.StringIO()
        with support.fake_isaacsim() as fake, contextlib.redirect_stderr(err):
            if app_cls is not None:
                sys.modules["isaacsim"].SimulationApp = app_cls
            try:
                rc = paths.run_main(body, here=here, root=support.ROOT,
                                    kit_config=KIT_CONFIG if kit else None, meta=m,
                                    meta_path=self.meta_path if meta_path else None,
                                    log=note)
            except KeyboardInterrupt:       # a test failure, not the end of the test run
                raise AssertionError("a KeyboardInterrupt escaped run_main") from None
            instances = list(fake.instances)
        self.assertLessEqual(len(instances), 1)
        closes = instances[0].closes if instances else None
        on_disk = read_json(self.meta_path) if os.path.exists(self.meta_path) else None
        return rc, closes, notes, on_disk, err.getvalue()

    def test_ok_closes_with_0_and_meta_gets_exit_code(self):
        seen = {}

        def body(ctx):
            seen["app"] = ctx.app
            seen["meta"] = ctx.meta
            seen["handler"] = signal.getsignal(signal.SIGTERM)
            self.assertEqual(ctx.cleanup, [])
        rc, closes, notes, meta, _err = self.run_tool(body)
        self.assertEqual((rc, closes), (0, [0]))
        self.assertIsInstance(seen["app"], support.FakeKitApp)
        self.assertEqual(seen["app"].config, KIT_CONFIG)
        self.assertEqual(seen["handler"].__module__, paths.__name__)   # installed for the body
        self.assertEqual(meta["exit_code"], 0)
        self.assertRegex(meta["utc_end"], UTC_ISO_RE)
        self.assertEqual(list(meta), list(wire.META_KEYS))
        self.assertEqual(seen["meta"]["exit_code"], 0)
        self.assertEqual(notes[-1], "exit 0 (ok)")

    def test_assert_own_failure_closes_with_9_before_the_body(self):
        called = []
        with support.temp_dir() as elsewhere:
            rc, closes, notes, meta, _err = self.run_tool(lambda ctx: called.append(1),
                                                          here=elsewhere)
        self.assertEqual((rc, closes, called), (9, [9], []))
        self.assertEqual(meta["exit_code"], 9)
        self.assertTrue(any("rgisaac loaded from" in n for n in notes), notes)

    def test_exit_error_6_closes_with_6(self):
        def body(ctx):
            raise wire.ExitError(wire.EXIT_FIRST_FRAME, "first frame (720, 1280, 4) uint8")
        rc, closes, notes, meta, _err = self.run_tool(body)
        self.assertEqual((rc, closes, meta["exit_code"]), (6, [6], 6))
        self.assertTrue(any("first frame (720, 1280, 4)" in n for n in notes), notes)

    def test_an_abort_closes_with_its_code(self):
        def body(ctx):
            raise wire.Abort("no-decisions")
        rc, closes, _notes, meta, _err = self.run_tool(body)
        self.assertEqual((rc, closes, meta["exit_code"]), (5, [5], 5))

    def test_keyboardinterrupt_after_a_recorded_sigterm_closes_with_143(self):
        def body(ctx):
            send_own_signal(signal.SIGTERM)
            return 0
        rc, closes, notes, meta, _err = self.run_tool(body)
        self.assertEqual((rc, closes, meta["exit_code"]), (143, [143], 143))
        self.assertEqual(paths.last_signal(), signal.SIGTERM)
        self.assertIn("interrupted by signal 15 (exit 143)", notes)

    def test_keyboardinterrupt_without_a_signal_is_sigint_130(self):
        def term(ctx):
            send_own_signal(signal.SIGTERM)

        def ctrl_c(ctx):
            raise KeyboardInterrupt
        self.assertEqual(self.run_tool(term)[0], 143)
        rc, closes, _notes, meta, _err = self.run_tool(ctrl_c)     # the SIGTERM is not reused
        self.assertEqual((rc, closes, meta["exit_code"]), (130, [130], 130))
        self.assertIsNone(paths.last_signal())

    def test_another_exception_closes_with_1_and_prints_its_traceback(self):
        def body(ctx):
            raise RuntimeError("boom")
        rc, closes, notes, meta, err = self.run_tool(body)
        self.assertEqual((rc, closes, meta["exit_code"]), (1, [1], 1))
        self.assertIn("Traceback", err)
        self.assertIn("RuntimeError: boom", err)
        self.assertTrue(any("unexpected error RuntimeError: boom" in n for n in notes), notes)

    def test_systemexit(self):
        for code, expect in ((wire.EXIT_LAG_ABORT, 4), (0, 0), (None, 1), ("message", 1),
                             (42, 1), (True, 1)):
            def body(ctx, code=code):
                raise SystemExit(code)
            rc, closes, notes, _meta, _err = self.run_tool(body)
            self.assertEqual((rc, closes), (expect, [expect]), repr(code))
            self.assertTrue(any("SystemExit" in n for n in notes), notes)

    def test_the_body_return_value(self):
        for value, expect in ((None, 0), (0, 0), (wire.EXIT_NO_RGM1, 7), (129, 129), (42, 1),
                              ("7", 1), (True, 1), (7.0, 1)):
            rc, closes, notes, meta, _err = self.run_tool(lambda ctx, v=value: v)
            self.assertEqual((rc, closes, meta["exit_code"]), (expect, [expect], expect),
                             repr(value))
            if expect == 1:
                self.assertTrue(any("not a documented exit code" in n for n in notes), notes)

    def test_cleanups_run_in_reverse_and_a_failing_one_changes_nothing(self):
        for outcome, expect in ((None, 0), (wire.ExitError(wire.EXIT_FIRST_FRAME), 6)):
            order = []

            def fail():
                order.append("fail")
                raise ValueError("cleanup broke")

            def leave():
                order.append("exit")
                raise SystemExit(3)

            def stop():
                order.append("interrupt")
                raise KeyboardInterrupt

            def body(ctx, outcome=outcome):
                ctx.cleanup.append(lambda: order.append("first"))
                ctx.cleanup.append(fail)
                ctx.cleanup.append(leave)
                ctx.cleanup.append(stop)
                ctx.cleanup.append(lambda: order.append("last"))
                if outcome is not None:
                    raise outcome
            rc, closes, notes, meta, err = self.run_tool(body)
            self.assertEqual(order, ["last", "interrupt", "exit", "fail", "first"])
            self.assertEqual((rc, closes, meta["exit_code"]), (expect, [expect], expect))
            self.assertIn("ValueError: cleanup broke", err)
            self.assertTrue(any("<locals>.fail failed (ValueError: cleanup broke)" in n
                                for n in notes), notes)
            self.assertTrue(any("<locals>.leave failed (SystemExit: 3)" in n for n in notes), notes)

    def test_a_signal_during_a_cleanup_ends_only_that_cleanup(self):
        order = []

        def hangs():
            order.append("hangs")
            send_own_signal(signal.SIGTERM)       # the exit-path handler interrupts it once
            order.append("never")

        def body(ctx):
            ctx.cleanup.append(lambda: order.append("first"))
            ctx.cleanup.append(hangs)
        rc, closes, notes, meta, _err = self.run_tool(body)
        self.assertEqual(order, ["hangs", "first"])
        self.assertEqual((rc, closes, meta["exit_code"]), (0, [0], 0))
        self.assertTrue(any("interrupted by a signal" in n for n in notes), notes)
        self.assertTrue(any("signal 15 arrived during the exit path" in n for n in notes), notes)
        self.assertIsNone(paths.last_signal())           # exit-phase signals are only noted

    def test_the_exit_path_runs_cleanups_then_meta_json_then_close(self):
        """The replay and the mirror put meta["segments"] into meta from a cleanup: meta.json is
        written after every cleanup and before app.close (review finding: no test of F1 held this
        order)."""
        events = []
        meta_path = self.meta_path
        segment = dict.fromkeys(wire.SEGMENT_KEYS, 0)
        segment["segment"] = "b01.1.none"

        class OrderedApp(support.FakeKitApp):
            def close(self, wait_for_replicator=True, skip_cleanup=False, exit_code=0):
                on_disk = read_json(meta_path)
                events.append(("close", exit_code, on_disk["exit_code"], on_disk["segments"]))
                super().close(exit_code=exit_code)

        def body(ctx):
            def put_segments():
                events.append(("cleanup", read_json(meta_path)["exit_code"]))
                ctx.meta["segments"] = [segment]
            ctx.cleanup.append(put_segments)
            raise wire.ExitError(wire.EXIT_FIRST_FRAME, "first frame")
        rc, closes, _notes, meta, _err = self.run_tool(body, app_cls=OrderedApp)
        self.assertEqual((rc, closes), (6, [6]))
        self.assertEqual(events, [("cleanup", None), ("close", 6, 6, [segment])])
        self.assertEqual(meta["segments"], [segment])

    def test_a_signal_pending_when_the_body_ends_is_only_recorded(self):
        """A signal still pending when the body ends is handled when run_main switches to the
        exit-path handler (signal.signal runs pending handlers first, the body's handler still in
        place). It is recorded and noted; the body's own outcome is the exit code, and run_main
        returns it (review finding: it escaped as KeyboardInterrupt, with exit code 1)."""
        original = paths._leave_body_phase
        delivered = []

        def first_switch_meets_a_signal():
            if not delivered:
                delivered.append(signal.SIGTERM)
                signal.raise_signal(signal.SIGTERM)     # handled at once by the handler in place
            original()

        def returns(ctx):
            return None

        def fails(ctx):
            raise wire.ExitError(wire.EXIT_FIRST_FRAME, "first frame")

        def breaks(ctx):
            raise RuntimeError("boom")

        def leaves(ctx):
            raise SystemExit(wire.EXIT_LAG_ABORT)

        def interrupted(ctx):
            send_own_signal(signal.SIGINT)
        for body, expect in ((returns, 0), (fails, 6), (breaks, 1), (leaves, 4),
                             (interrupted, 130)):
            del delivered[:]
            with mock.patch.object(paths, "_leave_body_phase", first_switch_meets_a_signal):
                rc, closes, notes, meta, _err = self.run_tool(body)
            self.assertEqual(delivered, [signal.SIGTERM], body.__name__)
            self.assertEqual((rc, closes, meta["exit_code"]), (expect, [expect], expect),
                             body.__name__)
            self.assertIn("signal 15 arrived during the exit path (recorded; the exit code stays "
                          "%d)" % expect, notes)
            self.assertEqual(paths.last_signal(),
                             signal.SIGINT if body is interrupted else None, body.__name__)

    def test_a_signal_while_the_outcome_is_mapped_is_only_recorded(self):
        """The first note after the body is made while the body's handler is still installed: a
        signal raised inside it is recorded, never raised out of the mapping."""
        def fails(ctx):
            raise wire.ExitError(wire.EXIT_FIRST_FRAME, "first frame")

        def returns_junk(ctx):
            return 42

        def breaks(ctx):
            raise RuntimeError("boom")

        def ctrl_c(ctx):
            raise KeyboardInterrupt
        for body, expect in ((fails, 6), (returns_junk, 1), (breaks, 1), (ctrl_c, 130)):
            seen = []

            def log(msg, seen=seen):
                if not seen:
                    seen.append(signal.getsignal(signal.SIGTERM))
                    signal.raise_signal(signal.SIGTERM)
            rc, closes, notes, meta, _err = self.run_tool(body, log=log)
            self.assertEqual(seen[0].__module__, paths.__name__, body.__name__)
            self.assertEqual((rc, closes, meta["exit_code"]), (expect, [expect], expect),
                             body.__name__)
            self.assertEqual(sum("signal 15 arrived during the exit path" in n for n in notes), 1,
                             notes)

    def test_a_foreign_handler_raising_at_the_switch_is_noted(self):
        """Kit may install its own handler during the body. When it raises for a signal pending
        at the switch to the exit-path handler, run_main notes it, switches again and goes on
        with the body's exit code."""
        original = paths._leave_body_phase
        calls = []

        def foreign(signum, frame):
            raise RuntimeError("a handler that is not ours")

        def switch():
            calls.append(1)
            if len(calls) == 1:
                signal.raise_signal(signal.SIGHUP)      # the foreign handler raises
            original()

        def body(ctx):
            signal.signal(signal.SIGHUP, foreign)       # as Kit might during the body
            return wire.EXIT_NO_RGM1
        with mock.patch.object(paths, "_leave_body_phase", switch):
            rc, closes, notes, meta, _err = self.run_tool(body)
        self.assertEqual((rc, closes, meta["exit_code"]), (7, [7], 7))
        self.assertEqual(len(calls), 2)
        self.assertTrue(any("the handler being replaced raised RuntimeError (attempt 1 of 3)" in n
                            for n in notes), notes)

    def test_another_base_exception_closes_with_1_and_run_main_returns(self):
        class Cancelled(BaseException):
            pass

        def body(ctx):
            raise Cancelled("cancelled")
        for kit in (True, False):
            rc, closes, notes, meta, err = self.run_tool(body, kit=kit)
            self.assertEqual((rc, closes, meta["exit_code"]), (1, [1] if kit else None, 1))
            self.assertIn("Cancelled: cancelled", err)
            self.assertTrue(any("unexpected error Cancelled: cancelled (exit 1)" in n
                                for n in notes), notes)

    def test_the_dispositions_found_are_restored_when_run_main_returns(self):
        """Once run_main returns (without Kit, or when app.close returns), SIGINT, SIGTERM and
        SIGHUP have the handlers they had before it, so the caller and interpreter shutdown can
        be interrupted again (review finding: the exit-path handler stayed and only recorded)."""
        def callers(signum, frame):
            raise AssertionError("not called in this test")
        seen = []

        def returns(ctx):
            seen.append(signal.getsignal(signal.SIGTERM))

        def interrupted(ctx):
            seen.append(signal.getsignal(signal.SIGTERM))
            send_own_signal(signal.SIGTERM)
        for kit in (True, False):
            for body, expect in ((returns, 0), (interrupted, 143)):
                for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                    signal.signal(s, callers)
                rc = self.run_tool(body, kit=kit)[0]
                self.assertEqual(rc, expect)
                self.assertEqual(seen.pop().__module__, paths.__name__)   # ours during the body
                for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                    self.assertIs(signal.getsignal(s), callers, (kit, body.__name__, s))
                self.assertEqual(signal.getsignal(signal.SIGPIPE), signal.SIG_IGN)

    def test_install_signals_from_a_cleanup_never_ends_the_exit_phase(self):
        """install_signals puts the raising handler back, but within run_main's exit phase it
        only records: a signal after the cleanups never escapes the exit path."""
        sent = []

        def log(msg):
            if msg.startswith("exit ") and not sent:      # after every cleanup, before close
                sent.append(signal.getsignal(signal.SIGTERM))
                signal.raise_signal(signal.SIGTERM)

        def body(ctx):
            ctx.cleanup.append(paths.install_signals)
        rc, closes, _notes, meta, _err = self.run_tool(body, log=log)
        self.assertEqual(sent[0].__module__, paths.__name__)
        self.assertEqual((rc, closes, meta["exit_code"]), (0, [0], 0))

    def test_install_signals_handler_raises_again_after_run_main(self):
        """With install_signals' handler installed before run_main, it is back afterwards and
        raises again: the exit phase ended with run_main."""
        paths.install_signals()
        self.assertEqual(self.run_tool(lambda ctx: None, kit=False)[0], 0)
        handler = signal.getsignal(signal.SIGTERM)
        self.assertEqual(handler.__module__, paths.__name__)
        with self.assertRaises(KeyboardInterrupt):
            handler(signal.SIGTERM, None)
        self.assertEqual(paths.last_signal(), signal.SIGTERM)

    def test_without_kit(self):
        seen = {}

        def body(ctx):
            seen["app"] = ctx.app
            seen["handler"] = signal.getsignal(signal.SIGINT)
            return wire.EXIT_NO_DECISIONS
        rc, closes, _notes, meta, _err = self.run_tool(body, kit=False)
        self.assertEqual((rc, closes, seen["app"]), (5, None, None))
        self.assertEqual(seen["handler"].__module__, paths.__name__)
        self.assertEqual(meta["exit_code"], 5)

    def test_a_kit_start_failure_is_exit_1_without_an_app(self):
        class Broken:
            def __init__(self, config):
                raise RuntimeError("no GPU")
        called = []
        rc, closes, _notes, meta, err = self.run_tool(lambda ctx: called.append(1),
                                                      app_cls=Broken)
        self.assertEqual((rc, closes, called, meta["exit_code"]), (1, None, [], 1))
        self.assertIn("RuntimeError: no GPU", err)

    def test_no_isaacsim_module_is_exit_1(self):
        with fake_modules(isaacsim=None):
            sys.modules["isaacsim"] = None          # import isaacsim raises ImportError
            notes = []
            with contextlib.redirect_stderr(io.StringIO()):
                rc = paths.run_main(lambda ctx: 0, here=support.ISAAC_DIR, root=support.ROOT,
                                    kit_config=KIT_CONFIG, log=notes.append)
        self.assertEqual(rc, 1)

    def test_meta_without_a_path_is_updated_but_not_written(self):
        held = {}

        def body(ctx):
            held["meta"] = ctx.meta
            return ctx.meta                                    # a dict is not an exit code
        rc, _closes, _notes, meta, _err = self.run_tool(body, meta_path=False)
        self.assertEqual(rc, 1)
        self.assertEqual(held["meta"]["exit_code"], 1)
        self.assertRegex(held["meta"]["utc_end"], UTC_ISO_RE)
        self.assertIsNone(meta["exit_code"])                   # the skeleton on disk is unchanged

    def test_a_meta_write_failure_is_noted_and_changes_nothing(self):
        m = wire.meta_skeleton("smoke", "smoke_g1.py", [])
        notes = []
        with support.fake_isaacsim() as fake, contextlib.redirect_stderr(io.StringIO()):
            rc = paths.run_main(lambda ctx: None, here=support.ISAAC_DIR, root=support.ROOT,
                                kit_config=KIT_CONFIG, meta=m,
                                meta_path=os.path.join(self.dir, "missing", wire.FILE_META),
                                log=notes.append)
            closes = fake.instances[0].closes
        self.assertEqual((rc, closes, m["exit_code"]), (0, [0], 0))
        self.assertTrue(any("meta.json not written" in n for n in notes), notes)

    def test_a_meta_value_json_cannot_hold_still_records_the_exit_code(self):
        def body(ctx):
            ctx.meta["counters"] = {"nan": float("nan"), "obj": object(), 3: (1, 2)}
            raise wire.ExitError(wire.EXIT_FIRST_FRAME)
        rc, closes, notes, meta, _err = self.run_tool(body)
        self.assertEqual((rc, closes, meta["exit_code"]), (6, [6], 6))
        self.assertIsNone(meta["counters"]["nan"])
        self.assertTrue(meta["counters"]["obj"].startswith("<object object"))
        self.assertEqual(meta["counters"]["3"], [1, 2])
        self.assertTrue(any("JSON cannot hold" in n for n in notes), notes)
        self.assertEqual([n for n in os.listdir(self.dir) if n.startswith(".")], [])

    def test_a_failing_close_and_a_failing_log_never_break_the_exit_path(self):
        class BadClose(support.FakeKitApp):
            def close(self, wait_for_replicator=True, skip_cleanup=False, exit_code=0):
                super().close(exit_code=exit_code)
                raise RuntimeError("close failed")

        def bad_log(msg):
            raise OSError("log gone")
        m = wire.meta_skeleton("smoke", "smoke_g1.py", [])
        err = io.StringIO()
        with support.fake_isaacsim() as fake, contextlib.redirect_stderr(err):
            sys.modules["isaacsim"].SimulationApp = BadClose
            rc = paths.run_main(lambda ctx: wire.EXIT_NO_RGM1, here=support.ISAAC_DIR,
                                root=support.ROOT, kit_config=KIT_CONFIG, meta=m,
                                meta_path=self.meta_path, log=bad_log)
            closes = fake.instances[0].closes
        self.assertEqual((rc, closes), (7, [7]))
        self.assertEqual(read_json(self.meta_path)["exit_code"], 7)
        self.assertIn("app.close failed", err.getvalue())
        self.assertIn("the log callable failed", err.getvalue())

    def test_the_default_log_prefixes_the_tool_name(self):
        m = wire.meta_skeleton("l1", "rg_isaac_run.py", [])
        err = io.StringIO()
        with support.fake_isaacsim(), contextlib.redirect_stderr(err):
            rc = paths.run_main(lambda ctx: None, here=support.ISAAC_DIR, root=support.ROOT,
                                kit_config=KIT_CONFIG, meta=m)
        self.assertEqual(rc, 0)
        self.assertIn("run: exit 0 (ok)\n", err.getvalue())


TOOL_SCRIPT = textwrap.dedent("""
    import os, sys, time, types
    tests_dir, meta_path = sys.argv[1], sys.argv[2]
    sys.path.insert(0, tests_dir)
    import support                                 # sim/isaac, sim and bridge on sys.path
    from rgisaac import paths, wire

    class App:                                     # Kit's fast shutdown: close() ends the process
        def __init__(self, config):
            pass

        def close(self, wait_for_replicator=True, skip_cleanup=False, exit_code=0):
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(exit_code)

    mod = types.ModuleType("isaacsim")
    mod.SimulationApp = App
    sys.modules["isaacsim"] = mod
    meta = wire.meta_skeleton("smoke", "smoke_g1.py", sys.argv[1:])
    wire.write_json_atomic(meta_path, meta)

    def body(ctx):
        print("ready", flush=True)
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            time.sleep(0.05)
        return 0

    paths.run_main(body, here=support.ISAAC_DIR, root=support.ROOT,
                   kit_config={"headless": True}, meta=meta, meta_path=meta_path)
    print("close returned", flush=True)
    sys.exit(99)
    """)

# run_main without Kit returns; the process then goes on with its own work, as an entry script
# or interpreter shutdown does (the review's probe: signals no longer stopped it).
AFTER_RETURN_SCRIPT = textwrap.dedent("""
    import sys, time
    tests_dir, meta_path = sys.argv[1], sys.argv[2]
    sys.path.insert(0, tests_dir)
    import support
    from rgisaac import paths, wire
    meta = wire.meta_skeleton("smoke", "smoke_g1.py", sys.argv[1:])
    rc = paths.run_main(lambda ctx: None, here=support.ISAAC_DIR, root=support.ROOT, meta=meta,
                        meta_path=meta_path)
    print("ready %d" % rc, flush=True)
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        time.sleep(0.05)
    print("still running", flush=True)
    sys.exit(99)
    """)


class ProcessExitTests(unittest.TestCase):
    """A real signal to a tool process whose app ends the process in close(exit_code=rc), and to
    a process that goes on after run_main returned."""

    def run_and_signal(self, signum, script=TOOL_SCRIPT, ready="ready"):
        with support.temp_dir() as d:
            meta_path = os.path.join(d, wire.FILE_META)
            proc = subprocess.Popen([support.PYTHON, "-c", script, support.TESTS_DIR,
                                     meta_path], cwd=d, stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE, universal_newlines=True)
            watchdog = threading.Timer(120.0, proc.kill)     # never wait forever for "ready"
            watchdog.start()
            try:
                first = proc.stdout.readline()
                self.assertEqual(first.strip(), ready, proc.stderr.read() if not first else "")
                proc.send_signal(signum)
                out, err = proc.communicate(timeout=60)
            finally:
                watchdog.cancel()
                if proc.poll() is None:
                    proc.kill()
                    proc.communicate()
            return proc.returncode, out, err, read_json(meta_path)

    def test_signals_after_run_main_returned_end_the_process(self):
        """SIGTERM ends it at once (the default disposition is back); SIGINT raises
        KeyboardInterrupt from Python's own handler, which ends it with the signal too."""
        for signum in (signal.SIGTERM, signal.SIGINT):
            rc, out, err, meta = self.run_and_signal(signum, AFTER_RETURN_SCRIPT, "ready 0")
            self.assertEqual(rc, -signum, err)
            self.assertNotIn("still running", out)
            self.assertEqual(meta["exit_code"], 0)

    def test_sigint_from_take_sh_ends_the_tool_with_130(self):
        rc, out, err, meta = self.run_and_signal(signal.SIGINT)
        self.assertEqual(rc, 130, err)
        self.assertEqual(meta["exit_code"], 130)
        self.assertNotIn("close returned", out)
        self.assertIn("interrupted by signal 2 (exit 130)", err)

    def test_sigterm_ends_the_tool_with_143(self):
        rc, _out, err, meta = self.run_and_signal(signal.SIGTERM)
        self.assertEqual(rc, 143, err)
        self.assertEqual(meta["exit_code"], 143)


if __name__ == "__main__":
    unittest.main()
