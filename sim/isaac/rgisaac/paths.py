"""Module identity, the source tree, output-path checks and the one exit path of every entry
script (build group F1).

Module identity: the Python modules live in the package sim/isaac/rgisaac, so no same-named
module inside Kit can shadow them, and every entry script asserts that rgisaac, amr_sim and
rg_bridge were loaded from this tree. Source identity: meta.json records line 1 of the tree's
COMMIT file, with the DIRTY marker of a dev push. Outputs never go under the tree's results/.

The exit path (run_main) exists because Kit ends the process inside app.close(exit_code=...)
(fast shutdown): an exit code reaches the caller only if every error after SimulationApp started
goes through one place that closes the outputs, writes meta.json and then calls app.close.

Signals. While the body runs, SIGINT, SIGTERM and SIGHUP raise KeyboardInterrupt in the main
thread with the signal recorded (install_signals); SIGPIPE is ignored. Once the body has ended
(returned or raised), run_main enters the exit phase before it does anything else, with a plain
attribute store, which runs no pending signal handler: from then on a signal is recorded and
noted and never cuts the exit path short, also when it was still pending while the body's outcome
was being mapped. The one exception: a signal interrupts the cleanup callable running at that
moment (once), so a cleanup that hangs can still be ended with a second signal while meta.json,
the flush and app.close still happen. When run_main returns (without Kit, or when app.close
returns), the SIGINT, SIGTERM and SIGHUP dispositions it found are put back, so the caller and
interpreter shutdown can be interrupted again; SIGPIPE stays ignored (Python's own default).

Runs: everywhere (Mac, qnx-dev host, rg-isaac host, Isaac container). Mac-testable: yes
(tests/test_paths.py; run_main with a fake `isaacsim` module in sys.modules whose SimulationApp
records close(exit_code=...)). Imports: the standard library and `from . import wire` only;
run_main imports isaacsim.SimulationApp inside the function, only when given a kit_config.
"""
from __future__ import annotations

import math
import os
import signal
import sys
import traceback
from typing import Callable

from . import wire

# The modules whose __file__ assert_own() checks, besides every loaded rgisaac.* submodule.
OWN_TOP_LEVEL = ("rgisaac", "amr_sim", "rg_bridge", "mock_qnx")

# The signals install_signals() turns into KeyboardInterrupt (those this platform has).
_INTERRUPT_SIGNALS = tuple(getattr(signal, name) for name in ("SIGINT", "SIGTERM", "SIGHUP")
                           if hasattr(signal, name))
_COMMIT_LINE_MAX = 256          # COMMIT line 1 is at most 46 characters; read no more than this

# Note prefixes of the entry scripts (CONTRACT.md: every note starts with the tool's name).
_NOTE_NAMES = {"rg_isaac_run.py": "run", "rg_isaac_mirror.py": "mirror",
               "rg_isaac_replay.py": "replay", "smoke_g1.py": "smoke",
               "rg_udp_relay.py": "relay", "fake_gate.py": "fake_gate"}


class _SignalState:
    """What the signal handlers of this module share with run_main."""

    def __init__(self):
        self.last = None            # the last signal install_signals' handler raised for
        self.exit_phase = False     # run_main's body has ended: a signal only records (_on_signal)
        self.armed = False          # exit path: interrupt the running cleanup (one-shot)
        self.exit_path = []         # signals that arrived during the exit phase, in order

    def reset(self):
        self.last = None
        self.exit_phase = False
        self.armed = False
        self.exit_path = []


_STATE = _SignalState()


# ------------------------------------------------------------------------------- the tree
def tree_root() -> str:
    """The absolute path of the source tree that holds this package: the directory with
    sim/isaac/rgisaac/paths.py, resolved with os.path.realpath (three levels above rgisaac/)."""
    rgisaac_dir = os.path.dirname(os.path.realpath(__file__))
    return os.path.dirname(os.path.dirname(os.path.dirname(rgisaac_dir)))


def sys_path_entries(root: str) -> list[str]:
    """[<root>/sim/isaac, <root>/sim, <root>/bridge]: what an entry script puts in front of
    sys.path before importing rgisaac, amr_sim or rg_bridge (sim/isaac first)."""
    root = os.path.abspath(root)
    return [os.path.join(root, "sim", "isaac"), os.path.join(root, "sim"),
            os.path.join(root, "bridge")]


def module_file(name: str) -> str | None:
    """realpath of sys.modules[name].__file__, or None if the module is not loaded or has none."""
    mod = sys.modules.get(name)
    path = getattr(mod, "__file__", None) if mod is not None else None
    if not isinstance(path, str) or not path:
        return None
    return os.path.realpath(path)


def _is_under(path: str, base: str) -> bool:
    """True when the (real) path `path` is `base` or lies below it."""
    return path == base or path.startswith(base.rstrip(os.sep) + os.sep)


def assert_own(here: str, root: str) -> None:
    """Check that rgisaac (and every loaded rgisaac.* submodule), amr_sim, rg_bridge and mock_qnx,
    where loaded, come from this tree: each module's __file__ (realpath) is under `root`, and
    rgisaac's is under `here` (= <root>/sim/isaac). A module of OWN_TOP_LEVEL that is not loaded is
    skipped. run_main calls it after SimulationApp started and before the body.
    Raises wire.ExitError(wire.EXIT_SETUP, "<module> loaded from <path>, not from <root>").

    The rgisaac.* submodules are held to the rgisaac rule (under `here`). A loaded module without
    a file (a namespace package, an object put into sys.modules) is refused too. Every offending
    module is named in the one message, separated by "; "."""
    here_real = os.path.realpath(here)
    root_real = os.path.realpath(root)
    loaded = dict(sys.modules)              # a snapshot: other threads may import meanwhile
    names = [n for n in OWN_TOP_LEVEL if loaded.get(n) is not None]
    names += sorted(n for n in loaded if n.startswith("rgisaac.") and loaded[n] is not None)
    problems = []
    for name in names:
        base = here_real if name.split(".", 1)[0] == "rgisaac" else root_real
        path = module_file(name)
        if path is None:
            problems.append("%s loaded from <no file>, not from %s" % (name, base))
        elif not _is_under(path, base):
            problems.append("%s loaded from %s, not from %s" % (name, path, base))
    if problems:
        raise wire.ExitError(wire.EXIT_SETUP, "; ".join(problems))


def source_commit(root: str) -> tuple[str, bool]:
    """(commit, dirty) from line 1 of <root>/COMMIT, the file tools/release_copy.sh and
    vm/push_src.sh write: line 1 is a full sha (push_src.sh --sha) or '<sha>-DIRTY' (--dev).
    Returns ("unknown", False) without the file or with a line that does not match
    wire.COMMIT_RE; dirty is True when the line ends with wire.DIRTY_SUFFIX. Never runs git.

    An unreadable file (a directory, no permission) counts as no file; meta.json then shows
    "unknown", which no take that may reach the video is allowed to have."""
    path = os.path.join(root, wire.SOURCE_COMMIT_FILE)
    try:
        with open(path, encoding="ascii", errors="replace") as f:
            line = f.readline(_COMMIT_LINE_MAX)
    except OSError:
        return ("unknown", False)
    line = line.strip()
    if not wire.COMMIT_RE.fullmatch(line):
        return ("unknown", False)
    return (line, line.endswith(wire.DIRTY_SUFFIX))


# ------------------------------------------------------------------------------- outputs
def check_outdir(path: str, root: str, *, create: bool = True) -> str:
    """Validate an output directory and return its absolute path. Pure Python: every entry script
    calls it BEFORE SimulationApp, so a refused or taken directory never costs a Kit launch.

    - wire.outdir_refused(path, root) -> wire.ExitError(wire.EXIT_USAGE, reason): never under the
      tree's results/;
    - create=True: os.makedirs(path, exist_ok=True) (OSError -> ExitError(EXIT_SETUP));
    - wire.outdir_conflicts(path) non-empty -> ExitError(EXIT_SETUP): a tool process never
      overwrites another one's meta.json, tool.pid, summary.json, status.log, state50.jsonl,
      frames.csv, reports, contact/ or batchNN directories (vm/take.sh's FIFO, video and ffmpeg
      log may exist).

    Also: no path (None or blank) -> ExitError(EXIT_USAGE); a path that exists but is not a
    directory, or a directory that cannot be listed -> ExitError(EXIT_SETUP). With create=False
    a missing directory is returned as it is (nothing is created)."""
    if not isinstance(path, str) or not path.strip():
        raise wire.ExitError(wire.EXIT_USAGE, "no output directory given")
    reason = wire.outdir_refused(path, root)
    if reason is not None:
        raise wire.ExitError(wire.EXIT_USAGE, reason)
    out = os.path.abspath(path)
    if create:
        try:
            os.makedirs(out, exist_ok=True)
        except OSError as e:
            raise wire.ExitError(wire.EXIT_SETUP, "cannot create the output directory %s: %s"
                                 % (out, e)) from None
    if os.path.lexists(out) and not os.path.isdir(out):
        raise wire.ExitError(wire.EXIT_SETUP, "%s exists and is not a directory" % out)
    try:
        taken = wire.outdir_conflicts(out)
    except OSError as e:
        raise wire.ExitError(wire.EXIT_SETUP, "cannot list the output directory %s: %s"
                             % (out, e)) from None
    if taken:
        raise wire.ExitError(wire.EXIT_SETUP, "%s already holds %s of another tool process "
                             "(a tool never overwrites them: use a new directory)"
                             % (out, ", ".join(taken)))
    return out


def write_pid(outdir: str) -> str:
    """Create <outdir>/wire.FILE_TOOL_PID with mode "x": str(os.getpid()) and a newline (the PID in
    this process's own PID namespace; vm/take.sh signals it through `docker exec ... kill -INT`).
    Called before SimulationApp, after check_outdir. Returns the path. FileExistsError ->
    wire.ExitError(EXIT_SETUP). The file stays after the exit (a record of the take).

    Any other OSError (a missing directory, no permission, a full disk) is EXIT_SETUP as well; a
    file this call created but could not finish is removed again."""
    path = os.path.join(outdir, wire.FILE_TOOL_PID)
    try:
        f = open(path, "x")
    except FileExistsError:
        raise wire.ExitError(wire.EXIT_SETUP, "%s exists: another tool process owns %s"
                             % (path, outdir)) from None
    except OSError as e:
        raise wire.ExitError(wire.EXIT_SETUP, "cannot create %s: %s" % (path, e)) from None
    try:
        with f:
            f.write("%d\n" % os.getpid())
    except OSError as e:
        try:
            os.unlink(path)
        except OSError:
            pass
        raise wire.ExitError(wire.EXIT_SETUP, "cannot write %s: %s" % (path, e)) from None
    return path


# ------------------------------------------------------------------------------- signals
def _on_signal(signum, frame):
    """install_signals' handler: record the signal and raise KeyboardInterrupt (Python runs
    signal handlers in the main thread, so it is raised there, as by Python's SIGINT handler).
    In run_main's exit phase it follows the exit-path rule instead (_on_signal_exit_path): a
    signal still pending when the body ended is recorded, never raised out of the mapping of the
    body's outcome."""
    # G1 check: a SIGINT sent with `docker exec isaac-sim kill -INT <pid of tool.pid>` (vm/take.sh)
    # reaches this handler while Kit runs; Python runs it once the main thread is back in Python
    # code (after the current render() or step() call returns). If that Python code is one of
    # Kit's own callbacks, Kit may swallow the KeyboardInterrupt (NVIDIA's 6.2 known issues: a
    # standalone script may need Ctrl-C twice); then `vm/take.sh --stop <take dir>` sends another
    # SIGINT, which raises again here.
    if _STATE.exit_phase:
        _on_signal_exit_path(signum, frame)
        return
    _STATE.last = signum
    raise KeyboardInterrupt


def _on_signal_exit_path(signum, frame):
    """The exit-phase rule (run_main's handler once the body has ended): record the signal;
    interrupt the cleanup callable running at this moment, once (the flag is cleared before
    raising)."""
    _STATE.exit_path.append(signum)
    if _STATE.armed:
        _STATE.armed = False
        raise KeyboardInterrupt


def install_signals() -> None:
    """The signal dispositions of every entry script, set from the main thread (run_main does it
    right after SimulationApp starts, since Kit may replace Python's handlers; without Kit at the
    start of run_main):
      SIGINT, SIGTERM, SIGHUP -> a handler that records the signal number (last_signal()) and
        raises KeyboardInterrupt in the main thread, as Python's own SIGINT handler does;
      SIGPIPE -> signal.SIG_IGN, so a write to a FIFO whose ffmpeg is gone raises BrokenPipeError
        (the recorder's failure path) instead of ending the process.
    Idempotent. The relay and fake_gate use their own flag handlers instead (should_stop).
    Called from another thread, signal.signal raises ValueError (run_main maps it to exit 1).
    It never ends run_main's exit phase (only run_main does, when it returns), so a call from a
    cleanup cannot make a signal cut the exit path short."""
    # G1 check: Kit may replace Python's SIGINT, SIGTERM, SIGHUP or SIGPIPE handlers while
    # SimulationApp starts, which is why run_main calls this after SimulationApp(...);
    # smoke_g1 --only signals reports the dispositions before and after this call.
    for sig in _INTERRUPT_SIGNALS:
        signal.signal(sig, _on_signal)
    if hasattr(signal, "SIGPIPE"):
        signal.signal(signal.SIGPIPE, signal.SIG_IGN)


def last_signal() -> int | None:
    """The number of the last signal install_signals' handler turned into KeyboardInterrupt, or
    None. Signals of run_main's exit phase are only recorded for its notes, not here."""
    return _STATE.last


def _leave_body_phase() -> None:
    """Switch SIGINT, SIGTERM and SIGHUP to the exit-path handler (Kit may have installed its own
    during the body). Called once _STATE.exit_phase is set: signal.signal() runs the handler of a
    signal still pending before it switches, and ours then only records it. From another thread
    signal.signal is impossible; the dispositions then stay as they are. Any other exception (a
    handler that is not ours, raising for a pending signal) propagates: _exit_path notes it and
    tries again."""
    for sig in _INTERRUPT_SIGNALS:
        try:
            signal.signal(sig, _on_signal_exit_path)
        except (ValueError, OSError):
            pass


def _save_signals() -> dict:
    """The SIGINT, SIGTERM and SIGHUP dispositions now ({signum: handler}; None: a handler that
    was not set from Python, which cannot be put back)."""
    saved = {}
    for sig in _INTERRUPT_SIGNALS:
        try:
            saved[sig] = signal.getsignal(sig)
        except (ValueError, OSError):
            saved[sig] = None
    return saved


def _restore_signals(saved: dict, note) -> None:
    """Put back the dispositions _save_signals() found, once the exit path is over. Never raises:
    from another thread nothing can be put back; a handler that raises for a signal still pending
    while it is replaced is noted, and the switch is tried again (three times at most)."""
    for sig, handler in saved.items():
        if handler is None:
            continue
        for attempt in (1, 2, 3):
            try:
                signal.signal(sig, handler)
                break
            except (ValueError, OSError, TypeError):
                break
            except BaseException as e:
                note("signal %d: the handler being replaced raised %s while the found one was "
                     "put back (attempt %d of 3)" % (sig, type(e).__name__, attempt))


# ------------------------------------------------------------------------------- run_main
class ToolContext:
    """What run_main passes to the body (attributes):
      app        the SimulationApp, or None without Kit
      meta       the meta.json dict (or None); run_main sets exit_code and utc_end and writes it
      meta_path  where meta.json is written (or None)
      cleanup    a list of callables the body appends to (rec.close, sink.close, file closes,
                 core.close_all, ...); run_main calls them in reverse order, each guarded"""

    def __init__(self, app=None, meta: dict | None = None, meta_path: str | None = None):
        self.app = app
        self.meta = meta
        self.meta_path = meta_path
        self.cleanup: list[Callable[[], object]] = []


def _tool_name(meta) -> str:
    """The note prefix: the short name of meta["tool"] (or of sys.argv[0])."""
    tool = meta.get("tool") if isinstance(meta, dict) else None
    if not isinstance(tool, str) or not tool:
        tool = os.path.basename(sys.argv[0]) if sys.argv and sys.argv[0] else ""
    if tool in _NOTE_NAMES:
        return _NOTE_NAMES[tool]
    stem = tool[:-3] if tool.endswith(".py") else tool
    return stem or "rgisaac"


def _stderr_note(name: str) -> Callable[[str], None]:
    def note(msg: str) -> None:
        try:
            sys.stderr.write("%s: %s\n" % (name, msg))
            sys.stderr.flush()
        except Exception:
            pass                    # stderr itself is gone: nothing else could carry the note
    return note


def _guarded_note(log: Callable[[str], None], fallback: Callable[[str], None]):
    """The caller's log, falling back to stderr when it raises (a note never breaks the exit
    path)."""
    def note(msg: str) -> None:
        try:
            log(msg)
        except Exception as e:
            fallback("%s (the log callable failed: %s: %s)" % (msg, type(e).__name__, e))
    return note


def _print_traceback(exc: BaseException) -> None:
    try:
        traceback.print_exception(type(exc), exc, exc.__traceback__, file=sys.stderr)
    except Exception:
        pass


def _documented(code) -> bool:
    return (isinstance(code, int) and not isinstance(code, bool)
            and (code in wire.EXIT_CODES or wire.is_signal_exit(code)))


def _body_exit_code(value, note) -> int:
    """The body's return value as an exit code: None -> EXIT_OK; a documented code
    (wire.EXIT_CODES, 128 + N) -> itself; anything else -> EXIT_ERROR, noted."""
    if value is None:
        return wire.EXIT_OK
    if _documented(value):
        return value
    note("the body returned %r, which is not a documented exit code: exit %d"
         % (value, wire.EXIT_ERROR))
    return wire.EXIT_ERROR


def _jsonable(obj):
    """A copy of obj that json.dumps(allow_nan=False) accepts: non-finite floats -> None, tuples
    -> lists, dict keys -> str, any other object -> its repr."""
    if obj is None or isinstance(obj, (bool, int, str)):
        return obj
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {str(k): _jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_jsonable(v) for v in obj]
    return repr(obj)


def _write_meta(path: str, meta: dict, note) -> None:
    try:
        wire.write_json_atomic(path, meta)
        return
    except (TypeError, ValueError) as e:        # a value JSON cannot hold (NaN, an object)
        note("meta.json holds a value JSON cannot hold (%s); writing it with such values "
             "replaced by null or their repr" % e)
    except Exception as e:                      # OSError: a full disk, a removed directory
        note("meta.json not written to %s: %s: %s" % (path, type(e).__name__, e))
        return
    try:
        wire.write_json_atomic(path, _jsonable(meta))
    except Exception as e:
        note("meta.json not written to %s: %s: %s" % (path, type(e).__name__, e))


def _run_cleanup(fn, note) -> None:
    """Call one cleanup; an exception (also a KeyboardInterrupt from a signal that interrupted
    it) is printed and noted, never raised."""
    try:
        _STATE.armed = True
        try:
            fn()
        finally:
            _STATE.armed = False
    except BaseException as e:
        _STATE.armed = False
        name = getattr(fn, "__qualname__", None) or repr(fn)
        if isinstance(e, KeyboardInterrupt):
            note("cleanup %s interrupted by a signal; the exit path goes on" % name)
        else:
            _print_traceback(e)
            note("cleanup %s failed (%s: %s); the exit path goes on" % (name, type(e).__name__, e))


def _flush() -> None:
    for stream in (sys.stdout, sys.stderr):
        try:
            if stream is not None:
                stream.flush()
        except Exception:
            pass


def _exit_path(ctx: ToolContext, rc: int, note) -> None:
    """Step 5 of run_main: cleanups (reverse order, each guarded), meta.json, flush, app.close.
    Runs in the exit phase (_STATE.exit_phase set by the caller)."""
    for attempt in (1, 2, 3):
        try:
            _leave_body_phase()
            break
        except BaseException as e:      # a handler that is not ours raised for a pending signal
            note("switching to the exit-path signal handler: the handler being replaced raised "
                 "%s (attempt %d of 3); the exit path goes on" % (type(e).__name__, attempt))
    try:
        cleanups = list(ctx.cleanup or ())
    except Exception as e:
        note("ctx.cleanup is not a list of callables (%s); no cleanup ran" % e)
        cleanups = []
    for fn in reversed(cleanups):
        _run_cleanup(fn, note)
    if ctx.meta is not None:
        try:
            ctx.meta["exit_code"] = rc
            ctx.meta["utc_end"] = wire.utc_iso()
        except Exception as e:
            note("meta is not a dict (%s: %s); exit_code not recorded" % (type(e).__name__, e))
        else:
            if ctx.meta_path:
                _write_meta(ctx.meta_path, ctx.meta, note)
    for signum in list(_STATE.exit_path):
        note("signal %d arrived during the exit path (recorded; the exit code stays %d)"
             % (signum, rc))
    try:
        name = wire.exit_name(rc)
    except ValueError:
        name = "undocumented"
    note("exit %d (%s)" % (rc, name))
    _flush()
    if ctx.app is not None:
        # G1 check: app.close(exit_code=rc) ends the process with rc through Kit's fast shutdown
        # (6.2 API: close(wait_for_replicator=True, skip_cleanup=False, exit_code=0)); and
        # whether ./python.sh passes that code on to docker exec. vm/take.sh reads meta.json's
        # exit_code either way.
        try:
            ctx.app.close(exit_code=rc)
        except Exception as e:
            _print_traceback(e)
            note("app.close failed (%s: %s)" % (type(e).__name__, e))
            _flush()


def run_main(body: Callable[[ToolContext], int | None], *, here: str, root: str,
             kit_config: dict | None = None, meta: dict | None = None,
             meta_path: str | None = None, log: Callable[[str], None] | None = None) -> int:
    """The one exit path of every entry script that writes meta.json (runner, mirror, replay,
    smoke_g1 must use it; the relay and fake_gate may). The caller has already parsed its command
    line, run check_outdir, written the meta skeleton (wire.meta_skeleton, exit_code null) and
    write_pid(), all before Kit. Then:
      1. kit_config given (wire.kit_config(...)): `from isaacsim import SimulationApp`;
         ctx.app = SimulationApp(kit_config) (an exception here: traceback, rc EXIT_ERROR, no
         app); then install_signals(). Without Kit: install_signals();
      2. assert_own(here, root);
      3. rc = body(ctx), None meaning EXIT_OK;
      4. wire.ExitError (wire.Abort included) -> e.code; KeyboardInterrupt ->
         wire.signal_exit_code(last_signal() or SIGINT); SystemExit -> its int code (else 1);
         any other Exception -> its traceback to stderr, wire.EXIT_ERROR;
      5. finally: ctx.cleanup in reverse order (an exception there is printed, never raised, and
         never changes rc); meta["exit_code"] = rc and meta["utc_end"] = wire.utc_iso(), written
         with wire.write_json_atomic(meta_path, meta) (guarded); sys.stdout and sys.stderr
         flushed; ctx.app.close(exit_code=rc) when there is an app (Kit's fast shutdown ends the
         process there).
    Returns rc (reached without Kit, or when close returns). A tool that ends 0 on an idle signal
    (the mirror, a serve-mode runner waiting for a GO) catches that KeyboardInterrupt in its body
    and returns 0. log: notes (default stderr, prefixed with the tool's name).

    Details: the recorded signal is reset at the start (one run per process; tests call it more
    than once). A return value or SystemExit code that is not a documented exit code (an int of
    wire.EXIT_CODES or 128 + N) becomes EXIT_ERROR, with a note; so does any other BaseException
    (traceback printed), so run_main always returns rc. The exit phase starts with the first
    statement after the body (module docstring): from then on a signal is recorded and noted and
    never raises, except into a running cleanup. A meta dict with a value JSON cannot hold is
    written with such values replaced (null, or their repr), so exit_code still reaches meta.json.
    The last note before the flush is "exit <rc> (<name>)". When run_main returns, the SIGINT,
    SIGTERM and SIGHUP dispositions it found at its start are put back."""
    fallback = _stderr_note(_tool_name(meta))
    note = fallback if log is None else _guarded_note(log, fallback)
    ctx = ToolContext(meta=meta, meta_path=meta_path)
    saved = _save_signals()
    _STATE.reset()
    rc = wire.EXIT_ERROR
    # Each `_STATE.exit_phase = True` below is the first statement after the body: a plain store
    # runs no pending signal handler, so a signal that arrives while the body's exception
    # propagates is handled only after the exit phase began (recorded, never raised).
    try:
        if kit_config is not None:
            # G1 check: the documented 6.2 import is `from isaacsim import SimulationApp`
            # (the class lives in isaacsim.simulation_app), and Omniverse modules may only be
            # imported after it was created: nothing above imports one.
            from isaacsim import SimulationApp
            ctx.app = SimulationApp(kit_config)
        install_signals()
        assert_own(here, root)
        result = body(ctx)
        _STATE.exit_phase = True
        rc = _body_exit_code(result, note)
    except wire.ExitError as e:
        _STATE.exit_phase = True
        rc = e.code
        note("%s (exit %d)" % (e, rc))
    except KeyboardInterrupt:
        _STATE.exit_phase = True
        signum = _STATE.last or signal.SIGINT
        rc = wire.signal_exit_code(signum)
        note("interrupted by signal %d (exit %d)" % (signum, rc))
    except SystemExit as e:
        _STATE.exit_phase = True
        rc = e.code if _documented(e.code) else wire.EXIT_ERROR
        note("SystemExit(%r) inside the tool: nothing may call sys.exit() while Kit runs; "
             "exit %d (%s)" % (e.code, rc, "its code" if rc == e.code else
                               "not a documented exit code"))
    except BaseException as e:          # any other Exception, or a BaseException of a library
        _STATE.exit_phase = True
        rc = wire.EXIT_ERROR
        _print_traceback(e)
        note("unexpected error %s: %s (exit %d)" % (type(e).__name__, e, rc))
    finally:
        _STATE.exit_phase = True        # also if one of the clauses above failed
        try:
            _exit_path(ctx, rc, note)
        finally:
            _restore_signals(saved, note)
            _STATE.exit_phase = False
    return rc
