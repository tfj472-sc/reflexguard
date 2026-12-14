"""Shared test support for sim/isaac/tests (contract stage; complete).

Every test module starts with `import support` (before importing rgisaac, amr_sim, rg_bridge or an
entry script): it puts sim/isaac, sim and bridge in front of sys.path. Run the whole suite from the
tree root:
    python3 -m unittest discover -s sim/isaac/tests -v
one file:
    python3 -m unittest discover -s sim/isaac/tests -p test_plant.py -v
the integration run (after every group delivered: no stub may remain, nothing may be skipped
for a missing dependency; only a stub of an OPTIONAL_GROUPS group is reported as a skip):
    RG_ISAAC_INTEGRATION=1 python3 -m unittest discover -s sim/isaac/tests -v
The suite is not part of `make host-test`.

Rules this module serves (CONTRACT.md "Tests"): OS-assigned ports only, never 47800-47821
(free_udp_port, bound_udp_socket); wall-clock tests skipped unless RG_WALLCLOCK_TESTS=1
(@wallclock_test); Linux-only tests skipped elsewhere (@linux_only); Isaac-only code covered by
fakes, with @isaac_only for the rare test that needs the real thing; time through FakeClock;
another group's module that is still a stub skips the test that needs it (@needs); amr_sim runs
inside a test never see the caller's RG_STATE_UDP (no_state_tap); the camera worker's tests use
a stand-in for the person detector (fake_cam_model). Standard library only.
"""
import contextlib
import importlib
import importlib.util
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import types
import unittest

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ISAAC_DIR = os.path.dirname(TESTS_DIR)          # sim/isaac
SIM_DIR = os.path.dirname(ISAAC_DIR)            # sim
ROOT = os.path.dirname(SIM_DIR)                 # the tree root
BRIDGE_DIR = os.path.join(ROOT, "bridge")
RESERVED_PORTS = range(47800, 47822)            # == rgisaac.wire.RESERVED_PORTS
BASH = "/bin/bash" if os.path.exists("/bin/bash") else (shutil.which("bash") or "bash")
PYTHON = sys.executable or "python3"
ENV_WALLCLOCK = "RG_WALLCLOCK_TESTS"            # == rgisaac.wire.ENV_WALLCLOCK_TESTS
ENV_INTEGRATION = "RG_ISAAC_INTEGRATION"        # == rgisaac.wire.ENV_INTEGRATION
ENV_STATE_UDP = "RG_STATE_UDP"                  # == rgisaac.wire.ENV_STATE_UDP
ISAAC_MODULE_ROOTS = ("isaacsim", "omni", "pxr", "carb", "warp")
ENTRY_SCRIPTS = ("rg_isaac_run", "rg_isaac_mirror", "rg_isaac_replay", "rg_udp_relay",
                 "fake_gate", "smoke_g1", "rg_isaac_overlaps", "smoke_cam")

# Every file of sim/isaac and its build group (CONTRACT.md section 1). A test file named
# tests/test_<stem>_<more>.py or .sh belongs to the owner of tests/test_<stem>.py (or .sh).
GROUPS = ("contract", "F1", "F2", "F3", "F4", "F5", "F6", "L1", "L2", "L3", "L4", "L5", "P", "C")
OWNERS = {
    "CONTRACT.md": "contract", "rgisaac/__init__.py": "contract", "rgisaac/wire.py": "contract",
    "tests/support.py": "contract", "tests/test_contract.py": "contract",
    "README.md": "F1", "rgisaac/paths.py": "F1", "rgisaac/cli.py": "F1",
    "tests/test_paths.py": "F1", "tests/test_cli.py": "F1",
    "rgisaac/control.py": "F2", "fake_gate.py": "F2",
    "tests/test_control.py": "F2", "tests/test_fake_gate.py": "F2",
    "rgisaac/statelink.py": "F3", "rg_isaac_mirror.py": "F3",
    "tests/test_statelink.py": "F3", "tests/test_state_tap_amr.py": "F3",
    "tests/test_statelink_mirror.py": "F3",
    "rgisaac/recorder.py": "F4", "rgisaac/replay_data.py": "F4", "rg_isaac_replay.py": "F4",
    "tests/test_recorder.py": "F4", "tests/test_replay_data.py": "F4",
    "rgisaac/scene_own.py": "F5", "rgisaac/scene_isaac.py": "F5",
    "assets/make_textures.py": "F5", "assets/keep_out.png": "F5",
    "assets/sign_ignore_safety.png": "F5", "smoke_g1.py": "F5", "tests/test_scene_layout.py": "F5",
    "vm/bootstrap.sh": "F6", "vm/container.sh": "F6", "vm/take.sh": "F6",
    "vm/start_retry.sh": "F6", "vm/push_src.sh": "F6", "vm/fetch.sh": "F6",
    "tests/test_container_sh.sh": "F6", "tests/test_vm_dry.sh": "F6",
    "rgisaac/plant.py": "L1", "tests/test_plant.py": "L1", "tests/test_kernel_ts_linux.py": "L1",
    "rgisaac/world2d.py": "L2", "rgisaac/core.py": "L2", "tests/test_core_loopback.py": "L2",
    "tests/test_render_stall.py": "L2", "tests/test_golden_status.py": "L2",
    "rgisaac/world_isaac.py": "L3", "tests/test_world_isaac.py": "L3",
    "rgisaac/relay.py": "L4", "rg_udp_relay.py": "L4", "qnx_batch.sh": "L4",
    "tests/test_relay.py": "L4", "tests/test_qnx_batch_dry.sh": "L4",
    "rg_isaac_run.py": "L5", "tests/test_rg_isaac_run.py": "L5",
    "rgisaac/overlay.py": "P", "tests/test_overlay.py": "P",
    "rgisaac/overlaps.py": "P", "rg_isaac_overlaps.py": "P", "tests/test_overlaps.py": "P",
    # C: the opt-in robot-camera range (CONTRACT.md section 11).
    "rgisaac/detector.py": "C", "rgisaac/camgeom.py": "C", "rgisaac/camworker.py": "C",
    "rgisaac/camrange.py": "C", "smoke_cam.py": "C", "tests/test_detector.py": "C",
    "tests/test_camgeom.py": "C", "tests/test_camworker.py": "C", "tests/test_camrange.py": "C",
}
# Groups whose delivery is optional (CONTRACT.md section 1.1). In the integration run a stub of
# such a group is reported (a skip that names it) instead of failing the run, and a test that
# needs it is skipped; every other group's stub fails the run.
OPTIONAL_GROUPS = ("P",)


def setup_paths():
    """sim/isaac, sim and bridge in front of sys.path (sim/isaac first); idempotent."""
    for p in (BRIDGE_DIR, SIM_DIR, ISAAC_DIR):
        if p in sys.path:
            sys.path.remove(p)
        sys.path.insert(0, p)


setup_paths()


def owner_of(relpath):
    """The build group of a file (path relative to sim/isaac, '/'-separated), or None: OWNERS,
    else for tests/test_<stem>_<more>.(py|sh) the owner of the longest owned tests/test_<stem>
    of the same suffix."""
    if relpath in OWNERS:
        return OWNERS[relpath]
    head, ext = os.path.splitext(relpath)
    if relpath.startswith("tests/test_") and ext in (".py", ".sh"):
        best = None
        for path, group in OWNERS.items():
            stem, sext = os.path.splitext(path)
            if sext == ext and path.startswith("tests/test_") and head.startswith(stem + "_"):
                if best is None or len(stem) > len(best[0]):
                    best = (stem, group)
        if best is not None:
            return best[1]
    return None


# ------------------------------------------------------------------------------- ports
def bound_udp_socket(host="127.0.0.1", timeout=None):
    """A UDP socket bound to an OS-assigned port on `host` (never one of RESERVED_PORTS). Prefer
    this to free_udp_port(): nothing can take the port between the check and the use."""
    for _ in range(50):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.bind((host, 0))
        except BaseException:
            s.close()
            raise
        if s.getsockname()[1] not in RESERVED_PORTS:
            s.settimeout(timeout)
            return s
        s.close()
    raise RuntimeError("no OS-assigned UDP port outside 47800-47821 after 50 tries")


def free_udp_port(host="127.0.0.1"):
    """An OS-assigned UDP port that was free a moment ago (never one of RESERVED_PORTS), for code
    that binds its own socket (amr_sim.free_port's pattern). Racy by nature; keep the window short."""
    s = bound_udp_socket(host)
    try:
        return s.getsockname()[1]
    finally:
        s.close()


def assert_not_reserved(port):
    """AssertionError for a port in 47800-47821 (tests never use them)."""
    if port in RESERVED_PORTS:
        raise AssertionError("port %d is reserved for the real system (47800-47821)" % port)


# ------------------------------------------------------------------------------- clocks
class FakeClock:
    """A manual monotonic clock for clock= / sleep= injection.

    clock() and clock.monotonic() return the current time (s); clock.monotonic_ns() the same in
    ns; clock.sleep(dt) records dt and advances by max(0, dt); clock.advance(dt) advances without
    recording. clock.time() is a CLOCK_REALTIME stand-in offset from the monotonic one by
    `realtime_offset` (s), for code that converts kernel stamps (plant.RxBuffer clock_realtime=)."""

    def __init__(self, start=1000.0, realtime_offset=1.7e9):
        self.t = float(start)
        self.realtime_offset = float(realtime_offset)
        self.sleeps = []

    def __call__(self):
        return self.t

    def monotonic(self):
        return self.t

    def monotonic_ns(self):
        return int(round(self.t * 1e9))

    def time(self):
        return self.t + self.realtime_offset

    def sleep(self, dt):
        self.sleeps.append(dt)
        if dt > 0:
            self.t += dt

    def advance(self, dt):
        if dt < 0:
            raise ValueError("a monotonic clock never goes back")
        self.t += dt


# ------------------------------------------------------------------------------- skips
def wallclock_enabled():
    return os.environ.get(ENV_WALLCLOCK, "") == "1"


def wallclock_test(obj):
    """Skip unless RG_WALLCLOCK_TESTS=1: tests whose result depends on wall-clock timing (run
    them only on an idle Mac or on rg-isaac's idle host)."""
    return unittest.skipUnless(wallclock_enabled(),
                               "wall-clock test: set %s=1 to run" % ENV_WALLCLOCK)(obj)


def integration_enabled():
    return os.environ.get(ENV_INTEGRATION, "") == "1"


def linux_only(obj):
    """Skip unless running on Linux (SO_TIMESTAMPNS, 127.0.0.2/127.0.0.3 without aliases)."""
    return unittest.skipUnless(sys.platform.startswith("linux"), "Linux only")(obj)


def have_isaac():
    """True when the isaacsim package can be imported (never on the Mac); nothing is imported."""
    return importlib.util.find_spec("isaacsim") is not None


def isaac_only(obj):
    """Skip unless Isaac Sim is importable (inside the container); Mac tests use fakes instead."""
    return unittest.skipUnless(have_isaac(), "needs Isaac Sim (container only)")(obj)


def have_numpy():
    return importlib.util.find_spec("numpy") is not None


def needs_numpy(obj):
    """Skip unless numpy is importable (tests may use it; host-python modules may not)."""
    return unittest.skipUnless(have_numpy(), "needs numpy")(obj)


def isaac_modules_loaded():
    """Names in sys.modules that belong to Isaac Sim, Omniverse, USD or Warp (sorted)."""
    return sorted(m for m in sys.modules if m.split(".", 1)[0] in ISAAC_MODULE_ROOTS)


def stub_group(name):
    """The build group of module `name` ("rgisaac.plant", or an entry script such as
    "fake_gate") while it is still a contract stub (its __stub__ attribute), else None."""
    mod = importlib.import_module(name)
    return getattr(mod, "__stub__", None)


def needs(*names):
    """Decorator for a test (method or class) that needs other groups' modules: skipped while any
    of `names` ("rgisaac.plant", "fake_gate", ...) is still a stub. Under RG_ISAAC_INTEGRATION=1
    a stub fails the test instead (the integration run tolerates no stubs), unless every pending
    stub belongs to one of OPTIONAL_GROUPS: then the test is still skipped."""
    groups = [stub_group(n) for n in names]
    pending = ["%s (%s)" % (n, g) for n, g in zip(names, groups) if g]
    if not pending:
        return lambda obj: obj
    msg = "needs %s, still a stub" % ", ".join(pending)
    if integration_enabled() and any(g and g not in OPTIONAL_GROUPS for g in groups):
        def fail(obj):
            if isinstance(obj, type):
                def setUpClass(cls):
                    raise AssertionError(msg)
                obj.setUpClass = classmethod(setUpClass)
                return obj

            def failing(*_a, **_k):
                raise AssertionError(msg)
            failing.__name__ = getattr(obj, "__name__", "test")
            return failing
        return fail
    return unittest.skip(msg)


# ------------------------------------------------------------------------------- environment
@contextlib.contextmanager
def no_state_tap():
    """Remove RG_STATE_UDP from os.environ for the block (restored afterwards): every in-test
    amr_sim.run call goes inside one, so a caller's exported tap neither changes the run's keys
    nor streams the test run into a live mirror."""
    saved = os.environ.pop(ENV_STATE_UDP, None)
    try:
        yield
    finally:
        if saved is not None:
            os.environ[ENV_STATE_UDP] = saved


class FakeKitApp:
    """A stand-in for isaacsim.SimulationApp in Mac tests of paths.run_main and the Kit entry
    scripts: records its config and every close(exit_code=...) call (closes), never exits."""

    instances = []

    def __init__(self, config=None):
        self.config = config
        self.closes = []
        FakeKitApp.instances.append(self)

    def close(self, wait_for_replicator=True, skip_cleanup=False, exit_code=0):
        self.closes.append(exit_code)


@contextlib.contextmanager
def fake_isaacsim():
    """A fake `isaacsim` module (SimulationApp = FakeKitApp) in sys.modules for the block; the
    real one, if any, is restored afterwards. Yields FakeKitApp (its .instances list is
    cleared on entry)."""
    saved = sys.modules.get("isaacsim")
    mod = types.ModuleType("isaacsim")
    mod.SimulationApp = FakeKitApp
    FakeKitApp.instances = []
    sys.modules["isaacsim"] = mod
    try:
        yield FakeKitApp
    finally:
        if saved is not None:
            sys.modules["isaacsim"] = saved
        else:
            sys.modules.pop("isaacsim", None)


# ------------------------------------------------------------------------------- files, processes
@contextlib.contextmanager
def temp_dir(prefix="rg_isaac_test_"):
    """A temporary directory (outside the tree), removed afterwards."""
    d = tempfile.mkdtemp(prefix=prefix)
    try:
        yield d
    finally:
        shutil.rmtree(d, ignore_errors=True)


def load_entry(name):
    """Import an entry script of sim/isaac (e.g. "fake_gate") as a module without running its
    main(): entry scripts guard main() with `if __name__ == "__main__"`."""
    if name not in ENTRY_SCRIPTS:
        raise ValueError("not an entry script: %r" % (name,))
    return importlib.import_module(name)


def run_python(script, *args, timeout=60, env=None, cwd=ROOT):
    """Run a Python script of the tree (path relative to ROOT or absolute) with this interpreter;
    returns subprocess.CompletedProcess with text stdout/stderr."""
    path = script if os.path.isabs(script) else os.path.join(ROOT, script)
    return subprocess.run([PYTHON, path] + [str(a) for a in args], cwd=cwd, env=env,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          universal_newlines=True, timeout=timeout)


def run_bash(script, *args, timeout=300, env=None, cwd=ROOT):
    """Run a shell script with /bin/bash (macOS: bash 3.2); returns CompletedProcess (text)."""
    path = script if os.path.isabs(script) else os.path.join(ROOT, script)
    return subprocess.run([BASH, path] + [str(a) for a in args], cwd=cwd, env=env,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          universal_newlines=True, timeout=timeout)


def write_executable(path, text):
    """Write a fake tool (e.g. a fake ssh for a dry run) and make it executable."""
    with open(path, "w") as f:
        f.write(text)
    os.chmod(path, 0o755)
    return path


# ------------------------------------------------------------------------------- person detector
class _FakeCamModel:
    def __init__(self, boxes, error):
        self.boxes, self.error = list(boxes), error
        self.seen = []                  # every image detect() was given, in order
        self.go = threading.Event()     # detect() waits for it; clear it to hold the worker
        self.go.set()

    def detect(self, rgb, conf=None, classes=None):
        self.seen.append(rgb)
        if not self.go.wait(10):
            raise RuntimeError("fake_cam_model: never released")
        if self.error is not None:
            raise self.error
        return list(self.boxes)


def fake_cam_model(boxes=(), error=None):
    """A stand-in for detector.YoloxOnnx (detect() only) for the camera worker's tests: detect()
    records the image in .seen, waits while .go is clear, then raises `error` when given, else
    returns `boxes` (detector.Box values)."""
    return _FakeCamModel(boxes, error)
