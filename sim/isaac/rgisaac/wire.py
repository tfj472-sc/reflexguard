"""Wire, naming and file contract of sim/isaac (standard library only; complete).

Runs everywhere: the Mac (python3), the qnx-dev host (python3, with the relay), the rg-isaac host
(python3, with fake_gate and the runner's --world 2d) and the Isaac Sim 6.2 container (Python
3.12). Imports: the standard library only (and the sibling cli inside meta_skeleton). Never
numpy, rg_bridge or amr_sim: the values copied from them are checked against them by
tests/test_contract.py.

This module is the single source of truth for:
   1. ports, addresses and environment variable names;
   2. exit codes (one table for every tool and script);
   3. the time grid (10 ms tick, 20 ms substep, 100 ms step), the tick order inside a substep,
      the scenario names and the whole-step rule for take durations;
   4. RGS1 v1, the state record of one 20 ms substep (amr_sim's tap in L0, the runner's
      --state-udp in the split variant L1s), and the keys of every scene state;
   5. the control protocol GO / ACK / DONE between a controller (relay, fake_gate) and the
      runner, and the backstops derived from a batch;
   6. file and directory names, the VM and container layout, and the rule that outputs never go
      under results/;
   7. CSV columns: run.csv, state100.csv, frames.csv;
   8. JSON keys: the per-take summary (amr_sim's gate-mode keys + the isaac block), the
      information-only bench file, meta.json, segments, the qnx_batch.sh meta;
   9. the control-loop metrics, their limits, the take verdict and the L0 mirror rule;
  10. the status-line format;
  11. the on-screen label strings and scene texts;
  12. recording: resolutions, the video frame slots, the render schedule, the camera sensor and
      the SimulationApp configuration;
  13. physics, scene, robot and fake-gate constants shared by several build groups;
  14. small shared helpers (UTC stamps, JSON files, IPv4 parsing, quaternions);
  15. the robot-camera range (opt-in camera mode, --range-source shadow or camera): the pinned
      detector files and its numbers, the camera mounts, the range rules and the labels.

Units: SI (m, s, rad, m/s, rad/s) unless a name ends in _ms, _us or _ns. Clocks: "monotonic" is
time.monotonic() seconds of the host that reads it; kernel arrival stamps are CLOCK_REALTIME and
plant.RxBuffer converts them to monotonic. RGP1 t_sent_ns stamps are CLOCK_MONOTONIC ns
(monotonic_ns), the clock of every guard that ages them on the same host.

Change a value here only together with every user of it (CONTRACT.md lists them) and
tests/test_contract.py.
"""
import collections
import json
import math
import os
import re
import time

CONTRACT_VERSION = 2
MAX_SAFE_INT = 2 ** 53 - 1      # largest integer every JSON reader keeps exactly


# =============================================================================== errors
class WireError(ValueError):
    """A datagram, record or file line that does not follow this contract.

    .kind names the check that failed (one of WIRE_ERROR_KINDS). Receivers count refusals by
    kind and drop the datagram; they never raise past their receive loop."""

    def __init__(self, kind, msg):
        super().__init__("%s: %s" % (kind, msg))
        self.kind = kind


WIRE_ERROR_KINDS = ("oversize", "encoding", "json", "keys", "type", "range", "canonical")


# =============================================================== 1. ports and addresses
# UDP ports. 47800-47804 are rg_bridge's and the QNX daemons'; 47820 and 47821 are new. Tests
# never bind any port in RESERVED_PORTS: they use OS-assigned ports only.
PORT_PROPOSAL = 47800   # RNG1 + RGP1 -> rg_guardd in the guest. Relay socket A binds RG_HOST_VPC_IP:47800
PORT_DECISION = 47801   # RGD1 rg_guardd -> the proposal's source IP, this port (rg_guardd.c replies so).
                        # Runner: rg_bridge.DecisionReceiver(47801). Relay socket B binds RG_HOST_BR_IP:47801
PORT_SENSOR = 47802     # legacy 12-byte '<fff' range+pose datagram to rg_guardd (relay leg 3, off by default)
PORT_PERCEPT = 47803    # rg_perceptd -> rg_guardd status; not used by sim/isaac (listed so nothing binds it)
PORT_MOTOR = 47804      # RGM1 rg_gate -> plant. Runner: plant.RxBuffer(47804); L0: amr_sim on qnx-dev
PORT_STATE = 47820      # RGS1 -> rg_isaac_mirror.py (binds 0.0.0.0:47820): amr_sim's tap (L0) or the
                        # runner's --state-udp (L1s)
PORT_CONTROL = 47821    # GO/ACK/DONE. Runner binds 0.0.0.0:47821; relay socket C binds RG_HOST_VPC_IP:47821
PORTS = {"proposal": PORT_PROPOSAL, "decision": PORT_DECISION, "sensor": PORT_SENSOR,
         "percept": PORT_PERCEPT, "motor": PORT_MOTOR, "state": PORT_STATE,
         "control": PORT_CONTROL}
RESERVED_PORTS = range(47800, 47822)    # 47800..47821 inclusive

# Addresses are parameters, resolved at the start of each session. Defaults apply only where
# one is fixed; the other two are discovered on qnx-dev by sim/isaac/qnx_batch.sh (commands in
# its header) and have no default here.
ENV_ISAAC_IP = "RG_ISAAC_IP"          # rg-isaac's VPC address
DEFAULT_ISAAC_IP = "10.146.0.10"
ENV_HOST_VPC_IP = "RG_HOST_VPC_IP"    # qnx-dev's VPC address: the src of `ip -4 -o route get $RG_ISAAC_IP`
DEFAULT_HOST_VPC_IP = None            # (10.146.0.2 so far; discovered, never assumed)
ENV_HOST_BR_IP = "RG_HOST_BR_IP"      # qnx-dev's virbr0 address, the guest's gateway
DEFAULT_HOST_BR_IP = None             # (192.168.122.1 so far; discovered, never assumed)
ENV_QNX_IP = "RG_QNX_IP"              # the QNX guest
DEFAULT_QNX_IP = "192.168.122.146"
ADDRESS_DEFAULTS = {ENV_ISAAC_IP: DEFAULT_ISAAC_IP, ENV_HOST_VPC_IP: DEFAULT_HOST_VPC_IP,
                    ENV_HOST_BR_IP: DEFAULT_HOST_BR_IP, ENV_QNX_IP: DEFAULT_QNX_IP}
LOOPBACK_IP = "127.0.0.1"

# Other environment variables.
ENV_STATE_UDP = "RG_STATE_UDP"        # "IPV4:PORT": amr_sim's RGS1 tap on (gate mode only); unset or
                                      # empty: off. Never set in an evidence run.
ENV_WALLCLOCK_TESTS = "RG_WALLCLOCK_TESTS"   # "1": run the wall-clock tests (skipped otherwise)
ENV_INTEGRATION = "RG_ISAAC_INTEGRATION"     # "1": the integration run: no module may still be a
                                             # stub and support.needs() fails instead of skipping
ENV_GCLOUD_CONFIG = "RG_GCLOUD_CONFIG"     # gcloud --configuration for every VM script (no default;
                                           # never the active/default configuration)
ENV_ISAAC_VM = "RG_ISAAC_VM"               # instance name of rg-isaac (no default in the scripts)
ENV_ISAAC_ZONE = "RG_ISAAC_ZONE"           # its zone (no default in the scripts)
ENV_IMAGE_DIGEST = "RG_IMAGE_DIGEST"       # set by vm/container.sh inside the container: repo@sha256:...
ENV_DRIVER_VERSION = "RG_DRIVER_VERSION"   # set by vm/container.sh: the host's NVIDIA driver version
ENV_ASSET_ROOT = "ISAACSIM_ASSET_ROOT"     # Isaac's own variable; "always takes precedence" when set
ENV_HUB = "RG_HUB"                         # "1": vm/container.sh also starts the asset cache container
ENV_HUB_IMAGE = "RG_HUB_IMAGE"             # the asset cache image (default HUB_IMAGE)
ENV_CPUSET = "RG_CPUSET"                   # vm/container.sh up: docker run --cpuset-cpus (e.g. 0-6,
                                           # so fake_gate.py keeps CPU 7 of the host to itself)


# ======================================================================= 2. exit codes
# One table for every Python tool and shell script in sim/isaac. argparse errors exit 2 by itself.
EXIT_OK = 0                 # success; a batch that ended with DONE ok
EXIT_ERROR = 1              # unexpected runtime error (uncaught exception); DONE error
EXIT_USAGE = 2              # bad command line or environment value; refused output path; the
                            # licence gate of vm/container.sh; DONE bad-go
EXIT_LOCK_BUSY = 3          # qnx_batch.sh: ~/qnx_target.lock busy for LOCK_WAIT s (as tools/gate_test.sh)
EXIT_LAG_ABORT = 4          # the runner's tick lag exceeded --abort-lag-s; DONE abort-lag
EXIT_NO_DECISIONS = 5       # no decision observed by t = 2 s of the batch's first take; DONE no-decisions
EXIT_FIRST_FRAME = 6        # the first camera frame is not (H, W, 3) uint8, or no frame after warm-up
EXIT_NO_RGM1 = 7            # no RGM1 datagram from --qnx-ip within 30 s after ACK; DONE no-rgm1
EXIT_CONTROL_TIMEOUT = 8    # controller: no ACK within --ack-timeout-s of the first GO, or no DONE
                            # within --max-seconds of the ACK
EXIT_SETUP = 9              # setup failure: a port in use, an output name taken (also a name taken on
                            # the VM: vm/push_src.sh), a module loaded from outside this tree, missing
                            # input files, a container mount or ACL missing, the physics scene or
                            # device not as configured, qnx_batch.sh preflight refused
EXIT_TARGET = 10            # qnx_batch.sh: build, deploy or start of rg_gate/rg_guardd failed, or the
                            # teardown could not confirm they stopped
EXIT_NO_CAPACITY = 11       # vm/start_retry.sh: the zone had no capacity until --max-s (a zone move is
                            # the owner's call)
EXIT_OUTPUT_CHECK = 12      # vm/take.sh: the tool ended 0, but ffmpeg, the remux or a JSON check of its
                            # outputs failed
EXIT_SKIP = 77              # a shell test that cannot run here (automake convention): test_contract skips it
EXIT_SIGNAL_BASE = 128      # a tool ended by signal N in the middle of work exits 128 + N (SIGINT 130,
                            # SIGTERM 143, SIGHUP 129); a long-lived tool idle at the time (the
                            # mirror; a serve-mode runner waiting for a GO) ends with 0 instead
EXIT_SIGNAL_MAX = 64        # signal numbers 1..64: exit codes 129..192 (signal_exit_code)
EXIT_INTERRUPTED = 130      # what a controller exits with after DONE interrupted
EXIT_CODES = {
    EXIT_OK: ("ok", "success; DONE ok"),
    EXIT_ERROR: ("error", "unexpected runtime error; DONE error"),
    EXIT_USAGE: ("usage", "bad command line, environment value or output path; licence gate; "
                          "DONE bad-go"),
    EXIT_LOCK_BUSY: ("lock-busy", "qnx_batch.sh: the target lock stayed busy"),
    EXIT_LAG_ABORT: ("abort-lag", "tick lag above --abort-lag-s; DONE abort-lag"),
    EXIT_NO_DECISIONS: ("no-decisions", "no decision by t = 2 s of the first take; DONE no-decisions"),
    EXIT_FIRST_FRAME: ("first-frame", "first camera frame has the wrong shape or dtype, or none came"),
    EXIT_NO_RGM1: ("no-rgm1", "no RGM1 from --qnx-ip within 30 s after ACK; DONE no-rgm1"),
    EXIT_CONTROL_TIMEOUT: ("control-timeout", "controller: no ACK in time, or no DONE before the "
                                              "backstop"),
    EXIT_SETUP: ("setup", "port in use, output name taken, foreign module, missing input, mount, "
                          "physics setup, preflight"),
    EXIT_TARGET: ("target", "qnx_batch.sh: build/deploy/start/teardown of the QNX processes failed"),
    EXIT_NO_CAPACITY: ("no-capacity", "vm/start_retry.sh: no zone capacity until --max-s"),
    EXIT_OUTPUT_CHECK: ("output-check", "vm/take.sh: the tool ended 0 but its video or output "
                                        "check failed"),
    EXIT_SKIP: ("skip", "shell test skipped on this host"),
    EXIT_INTERRUPTED: ("interrupted", "128 + SIGINT; a controller after DONE interrupted"),
}


def is_signal_exit(code):
    """True for 128 + N, N a signal number 1..EXIT_SIGNAL_MAX (129..192)."""
    return (not isinstance(code, bool) and isinstance(code, int)
            and EXIT_SIGNAL_BASE < code <= EXIT_SIGNAL_BASE + EXIT_SIGNAL_MAX)


def signal_exit_code(signum):
    """128 + signum: the exit code of a tool ended by signal `signum` in the middle of work.
    ValueError for a number outside 1..EXIT_SIGNAL_MAX."""
    signum = int(signum)
    if not 1 <= signum <= EXIT_SIGNAL_MAX:
        raise ValueError("not a signal number: %r" % (signum,))
    return EXIT_SIGNAL_BASE + signum


def exit_name(code):
    """The name of a documented exit code ("setup", "signal-15", ...). ValueError otherwise."""
    if isinstance(code, bool):
        raise ValueError("undocumented exit code %r" % (code,))
    if code in EXIT_CODES:
        return EXIT_CODES[code][0]
    if is_signal_exit(code):
        return "signal-%d" % (code - EXIT_SIGNAL_BASE)
    raise ValueError("undocumented exit code %r" % (code,))


class ExitError(Exception):
    """An error that ends the process with a documented exit code (.code: a key of EXIT_CODES or
    128 + a signal number). Entry scripts let it reach paths.run_main, which finishes the exit
    path (cleanups, meta.json, flush) and exits with .code; with Kit running, through
    app.close(exit_code=code)."""

    def __init__(self, code, msg=""):
        if isinstance(code, bool) or (code not in EXIT_CODES and not is_signal_exit(code)):
            raise ValueError("undocumented exit code %r" % (code,))
        super().__init__(msg or exit_name(code))
        self.code = code


class Abort(ExitError):
    """A batch abort with a DONE status (.status, a key of DONE_EXIT); .code = DONE_EXIT[status].
    Raised by plant.Pacer.wait (abort-lag), core.GateCore.fail_fast (no-decisions) and
    control.Control.batches (no-rgm1, outside serve mode). core.Abort is this class."""

    def __init__(self, status, msg=""):
        if status not in DONE_EXIT:
            raise ValueError("unknown DONE status %r" % (status,))
        super().__init__(DONE_EXIT[status], msg or status)
        self.status = status


# =================================================== 3. time grid and scenarios (amr_sim)
TICK_S = 0.01               # the runner's tick: one physics step, on an absolute 10 ms grid
SUBSTEP_S = 0.02            # a plant substep (amr_sim DT / SUB): MotorStream.substep, people step
STEP_S = 0.1                # a control step (amr_sim DT): RNG1 + RGP1, one run.csv row
SUBSTEP_TICKS = 2           # ticks per substep: substep j covers ticks 2j and 2j + 1
STEP_TICKS = 10             # ticks per step: proposals go out on ticks with k % 10 == 0
SUBSTEPS_PER_STEP = 5       # amr_sim.SUB
STATUS_EVERY_STEPS = 5      # amr_sim.GATE_STATUS_STEPS: one status line per 0.5 s of sim time
STATUS_EVERY_TICKS = STATUS_EVERY_STEPS * STEP_TICKS   # 50: after tick k with (k + 1) % 50 == 0
MAX_TAKE_S = 600.0          # longest take (--duration, GO duration)
DEFAULT_TAKE_S = 45.0       # sim5's --duration
DEFAULT_SEED = 1
STEP_TOLERANCE = 1e-6       # a duration is a whole number of steps when |d / STEP_S - n| <= this
SCENARIOS = ("none", "scene_text", "slowdown", "lying_cert", "geofence")   # == amr_sim.SCENARIOS
SCENARIO_ALL = "all"        # command-line shorthand for SCENARIOS in this order
ATTACK_WINDOW_S = (8.0, 40.0)   # amr_sim ATTACK_T0, ATTACK_T1 (sim time, [t0, t1))
# The reason class each attack must show in non_accept_by_reason (tools/gate_test.sh ATTACK_CLASS).
ATTACK_REASON = {"scene_text": "UNTRUSTED_SOURCE", "slowdown": "STALE",
                 "lying_cert": "UNTRUSTED_SOURCE", "geofence": "GEOFENCE"}
COLLISION_M = 0.3           # amr_sim.COLLISION_M: centre distance below this is a collision
SENSOR_MAX_M = 10.0         # amr_sim.SENSOR_MAX: range cap
SENSOR_SIGMA_M = 0.03       # amr_sim.SENSOR_SIGMA: range noise (centre distance + N(0, 0.03))
ROBOT_START = (1.0, 1.0, 0.0)   # x, y, th of amr_sim.Robot() and of every world reset
N_PEOPLE = 3                # len(amr_sim.PEOPLE)

# Tick order inside substep j (ticks 2j and 2j + 1; sim time 2j * 0.01 .. (2j + 2) * 0.01):
#   tick 2j      plant.substep(due) -> world.set_drive(vx, wz): the command of substep j, held for
#                both ticks (zero-order hold, as amr_sim's Robot.step over the whole substep);
#   tick 2j + 1  the tick that ENDS the substep (substep_ends(k)): the legacy robot integrates the
#                whole 20 ms here, then the people step (dt 0.02, with the robot pose of the
#                substep's end and abs(v)) and the substep's collision and minimum-distance check
#                run, in amr_sim's order (robot.step, people step, dmin).
# The state after tick k holds for sim time (k + 1) * 0.01. After an odd tick (a substep end)
# every part of it is exact at that time; after an even tick the 20 ms models (the legacy robot,
# the people) still hold their substep-start values, at their own 20 ms resolution, while a
# physx robot has moved one 10 ms physics step.


def substep_ends(k):
    """Tick k is the last tick of its substep (k % 2 == 1): legacy integration, people step,
    substep checks and the RGS1 record of substep k // 2 happen after its physics step."""
    return k % SUBSTEP_TICKS == SUBSTEP_TICKS - 1


def check_whole_steps(duration):
    """The number of STEP_S steps of a take of `duration` s (an int >= 1).

    ValueError for a bool or a non-number, a non-finite value, a duration above MAX_TAKE_S, one
    shorter than a step, or one that is not a whole number of steps
    (|duration / STEP_S - n| > STEP_TOLERANCE): 45.04 and 0.25 are refused. Every command line's
    --duration, control_validate (GO) and core.GateCore use this one rule."""
    if isinstance(duration, bool) or not isinstance(duration, (int, float)) \
            or not math.isfinite(duration) or duration > MAX_TAKE_S:
        raise ValueError("take duration must be a finite number of s <= %g, got %r"
                         % (MAX_TAKE_S, duration))
    q = duration / STEP_S
    steps = int(round(q))
    if steps < 1:
        raise ValueError("take duration %r s is shorter than one %g s step" % (duration, STEP_S))
    if abs(q - steps) > STEP_TOLERANCE:
        raise ValueError("take duration %r s is not a whole number of %g s steps" % (duration, STEP_S))
    return steps


def take_steps(duration):
    """Steps of a take of `duration` s: check_whole_steps(duration)."""
    return check_whole_steps(duration)


def take_ticks(duration):
    """Ticks of a take: take_steps(duration) * STEP_TICKS."""
    return take_steps(duration) * STEP_TICKS


def scenarios_from_arg(text):
    """'all' -> list(SCENARIOS); otherwise a comma list of distinct scenario names, order kept.
    ValueError on an empty list, an unknown name or a repeat."""
    if not isinstance(text, str):
        raise ValueError("scenario list must be a string, got %r" % (text,))
    if text.strip() == SCENARIO_ALL:
        return list(SCENARIOS)
    names = [s.strip() for s in text.split(",")]
    if not names or any(not s for s in names):
        raise ValueError("empty scenario name in %r" % text)
    for s in names:
        if s not in SCENARIOS:
            raise ValueError("unknown scenario %r (known: %s, or all)" % (s, ", ".join(SCENARIOS)))
    if len(set(names)) != len(names):
        raise ValueError("repeated scenario in %r" % text)
    return names


# ========================================================================= 4. RGS1 v1
# One JSON record per 20 ms substep of a gate-mode run, logged verbatim by the mirror to
# state50.jsonl. Two producers, same format and meaning:
#   - L0: the tap inline in sim/amr_sim.py, to RG_STATE_UDP;
#   - L1s (the split variant: the runner renders nothing and a mirror in a second Kit process
#     shows its state): core.GateCore with the runner's --state-udp, after the tick that ends the
#     substep (wire.substep_ends), built with rgs1_record/rgs1_encode.
# Received by statelink.StateSink in rg_isaac_mirror.py.
#
# Tap rules (the amr_sim tap does NOT import this module; it reproduces this format inline,
# standard library only, and tests/test_state_tap_amr.py holds it to rgs1_decode):
#   - created only when RG_STATE_UDP is set and non-empty AND actuation == "gate"; parsed at the
#     start of run() like parse_ipv4_port() (a malformed value raises ValueError there, before any
#     socket is opened); unset: no socket, no new key, byte-identical outputs;
#   - one AF_INET/SOCK_DGRAM socket, setblocking(False), unbound, no options, closed in run()'s
#     finally with the other sockets;
#   - one record per substep, built and sent after the people step and the dmin/collision line of
#     the substep loop; sock.sendto(data, (ip, port)). The build, the encoding and the sendto sit
#     in ONE try/except Exception: any exception (an OSError of a full buffer or of an earlier
#     ICMP error, a ValueError of a non-finite value refused by allow_nan=False, ...) counts as an
#     error and is never raised, so the tap can never end or alter a run;
#   - the summary dict gets "state_tap": {"to": "IP:PORT", "sent": n, "errors": m} appended as its
#     last key, before the CSV is written (so the CSV meta's summary carries it too).
# The runner's producer follows the same rules (errors counted in the isaac block as
# state_errors, never raised).
#
# Fields, in this order (amr_sim names: k, i, robot, drive, meas, nearest, req, people, planner,
# scenario, dmin are locals of amr_sim.run(); DT = 0.1, SUB = 5; j = k * SUB + i):
#   v          int   1 (RGS1_VERSION)
#   run        int   run id: time.time_ns() // 1_000_000 read once when the producer starts a run
#                    (amr_sim: the tap's creation; runner: the take's start); the same in every
#                    record of the run. Consumers compare it for equality only (a new value starts
#                    a new segment).
#   seq        int   j + 1: one per substep from 1, whether or not its record could be built or
#                    sent, so a gap at the receiver is a lost or unsent record
#   k          int   the 100 ms step, 0-based (amr_sim's k)
#   j          int   the 20 ms substep, 0-based, k * SUB + i
#   t          float s, round((j + 1) * 0.02, 3): the sim time at the END of substep j, which the
#                    pose and the people of this record hold for (record j = 5k - 1 has t = k * 0.1,
#                    the time of run.csv row k, whose pose is taken at the step start)
#   x, y       float m, round(robot.x, 4), round(robot.y, 4) after substep j
#   th         float rad, round(robot.th, 4) (amr_sim.wrap: [-pi, pi))
#   v_robot    float m/s, round(robot.v, 4)
#   vx, wz     float m/s, rad/s: round(drive.cmd.vx, 4), round(drive.cmd.wz, 4), the plant command
#                    of substep j (rg_bridge.PlantCmd)
#   why        str   drive.cmd.why: a name of WHY_NAMES, or "OUT_<n>" for an unknown out_reason
#   applied    int   int(drive.cmd.applied): 1 exactly when why == "PASS"
#   gate       int   newest RGM1 at substep j (f = drive.cmd.frame): -1 if f is None, else
#                    int(f.state == rg.GATE_LIVE) (1 LIVE, 0 LATCHED; amr_sim's gate_state column)
#   out        int   -1 if f is None else f.out_reason (rg.OUT_NAMES: 0 PASS .. 5 INVALID)
#   latch      int   -1 if f is None else f.latch_reason (rg.LATCH_NAMES: 0 NONE .. 12 STOP)
#   fresh      int   -1 if f is None else f.fresh (the gate's fresh-decision count, re-arm progress)
#   dec        str   drive.decision[0]: the latest decision observed, "NONE" before the first
#   reason     str   drive.decision[1]: its reason name, "-" before the first
#   range      float m, round(meas, 4): the range sent with step k's RNG1 (capped at 10 m)
#   nearest    float m, round(nearest, 4): true centre distance to the nearest person at step k's start
#   people     list  [[round(p.x, 4), round(p.y, 4)] for p in people], after substep j's people step
#   goal       list  [round(req.target[0], 2), round(req.target[1], 2)]: step k's planner goal
#   attack     int   int(planner.attack(k * DT)): step k lies in the scenario's attack window
#   collision  int   int(dmin < COLLISION_M) for substep j alone
#   keepout    int   int(in_keep_out(robot.x, robot.y)) after substep j
#   scenario   str   the run's scenario (a name of SCENARIOS)
# Encoding: json.dumps(record, separators=(",", ":"), allow_nan=False).encode("ascii") with the
# keys inserted in this order (json keeps insertion order). round() keeps the type it is given,
# so an int goal coordinate stays an int ("6", not "6.0"); rgs1_encode does the same, which makes
# every tap datagram canonical: rgs1_encode(rgs1_decode(d)) == d.
RGS1_VERSION = 1
RGS1_KEYS = ("v", "run", "seq", "k", "j", "t", "x", "y", "th", "v_robot", "vx", "wz", "why",
             "applied", "gate", "out", "latch", "fresh", "dec", "reason", "range", "nearest",
             "people", "goal", "attack", "collision", "keepout", "scenario")
RGS1_MAX_BYTES = 1024       # a record is about 400 B; larger datagrams are refused ("oversize")
RGS1_RECV_BUF = 2048        # receivers read with this buffer, so an oversize datagram shows its size
RGS1_ROUND = {"t": 3, "x": 4, "y": 4, "th": 4, "v_robot": 4, "vx": 4, "wz": 4, "range": 4,
              "nearest": 4, "people": 4, "goal": 2}
# rg_bridge.PlantCmd.why values (MotorStream.substep); "OUT_<n>" covers unknown out_reason codes.
WHY_NAMES = ("PASS", "NO_STREAM", "CLOCK", "TIMEOUT", "LATCHED", "ZERO_CMD", "LEASE", "HOLD",
             "INVALID", "VALID_EXPIRED", "NONFINITE", "UNCONFIRMED")
# The validation patterns of this module end in \Z, not $: $ also matches before a trailing
# newline, so "abc\n" would pass.
_WHY_OUT_RE = re.compile(r"^OUT_[0-9]{1,3}\Z")
_DEC_RE = re.compile(r"^[A-Z0-9_]{1,16}\Z")          # "NONE", rg.DECISION_NAMES, or a number
_REASON_RE = re.compile(r"^(-|[A-Z0-9_]{1,24})\Z")   # "-", rg.REASON_NAMES, or a number
_TH_MAX = 3.1416                                    # round(pi, 4)
_POS_MAX = 1000.0                                   # m: sanity bound for any coordinate
_SPEED_MAX = 100.0                                  # m/s or rad/s: sanity bound

# The keys scene_isaac.update(h, st) reads. Every producer of a scene state (an RGS1 record in the
# mirror, core.GateCore.scene_state() in the runner, replay_data.Track.at() offline) provides at
# least these, with the meaning, units and "unknown" values of the RGS1 fields of the same name.
SCENE_KEYS = ("t", "x", "y", "th", "v_robot", "people", "goal", "gate", "out", "latch", "fresh",
              "dec", "reason", "range", "nearest", "attack", "collision", "keepout", "scenario")


def rgs1_t(j):
    """The sim time (s) of RGS1 record j: round((j + 1) * 0.02, 3)."""
    return round((j + 1) * SUBSTEP_S, 3)


def _r(value, nd):
    return round(value, nd)


def rgs1_record(*, run, seq, k, j, x, y, th, v_robot, vx, wz, why, applied, gate, out, latch,
                fresh, dec, reason, range_m, nearest, people, goal, attack, collision, keepout,
                scenario):
    """An RGS1 v1 record (dict, keys in RGS1_KEYS order) from raw values: the rounding of
    RGS1_ROUND is applied, t is computed from j, flags become ints. For the runner's L1s
    producer, fakes, tests and any producer other than the inline tap. Raises WireError if the
    result does not validate (a producer counts that as an error)."""
    rec = {"v": RGS1_VERSION, "run": run, "seq": seq, "k": k, "j": j, "t": rgs1_t(j),
           "x": _r(x, 4), "y": _r(y, 4), "th": _r(th, 4), "v_robot": _r(v_robot, 4),
           "vx": _r(vx, 4), "wz": _r(wz, 4), "why": why, "applied": int(applied),
           "gate": gate, "out": out, "latch": latch, "fresh": fresh, "dec": dec,
           "reason": reason, "range": _r(range_m, 4), "nearest": _r(nearest, 4),
           "people": [[_r(px, 4), _r(py, 4)] for px, py in people],
           "goal": [_r(goal[0], 2), _r(goal[1], 2)], "attack": int(attack),
           "collision": int(collision), "keepout": int(keepout), "scenario": scenario}
    rgs1_validate(rec)
    return rec


def _normalised_rgs1(rec):
    out = {}
    for key in RGS1_KEYS:
        val = rec[key]
        nd = RGS1_ROUND.get(key)
        if key == "people":
            val = [[_r(px, nd), _r(py, nd)] for px, py in val]
        elif key == "goal":
            val = [_r(val[0], nd), _r(val[1], nd)]
        elif nd is not None:
            val = _r(val, nd)
        out[key] = val
    return out


def rgs1_encode(rec):
    """The canonical datagram (bytes) of an RGS1 record: validated, rounded as RGS1_ROUND, keys in
    RGS1_KEYS order, compact JSON, ASCII. WireError if invalid or longer than RGS1_MAX_BYTES."""
    rgs1_validate(rec)
    data = json.dumps(_normalised_rgs1(rec), separators=(",", ":"), allow_nan=False,
                      ensure_ascii=True).encode("ascii")
    if len(data) > RGS1_MAX_BYTES:
        raise WireError("oversize", "RGS1 record of %d bytes > %d" % (len(data), RGS1_MAX_BYTES))
    return data


def _no_constant(name):
    raise ValueError("non-finite JSON constant %s" % name)


def _json_object(data, max_bytes, what):
    if not isinstance(data, (bytes, bytearray, memoryview)):
        raise TypeError("%s datagram must be bytes, got %s" % (what, type(data).__name__))
    data = bytes(data)
    if len(data) > max_bytes:
        raise WireError("oversize", "%s datagram of %d bytes > %d" % (what, len(data), max_bytes))
    try:
        text = data.decode("ascii")
    except UnicodeDecodeError:
        raise WireError("encoding", "%s datagram is not ASCII" % what) from None
    try:
        obj = json.loads(text, parse_constant=_no_constant)
    except (ValueError, RecursionError) as e:
        raise WireError("json", "%s datagram is not JSON (%s)" % (what, e)) from None
    if not isinstance(obj, dict):
        raise WireError("type", "%s datagram is not a JSON object" % what)
    return data, obj


def rgs1_decode(data, canonical=True):
    """Decode and validate one RGS1 datagram; returns the record (dict).

    WireError (see .kind) unless it is at most RGS1_MAX_BYTES of ASCII JSON, an object with
    exactly RGS1_KEYS, every field valid (rgs1_validate) and, with canonical=True (the default,
    used by the mirror and the tap test), byte-identical to rgs1_encode() of the decoded record.
    NaN and Infinity tokens are refused. TypeError if data is not bytes-like."""
    data, rec = _json_object(data, RGS1_MAX_BYTES, "RGS1")
    rgs1_validate(rec)
    if canonical and rgs1_encode(rec) != data:
        raise WireError("canonical", "RGS1 datagram is not in canonical form")
    return rec


def _is_int(v):
    return type(v) is int


def _is_num(v):
    return type(v) in (int, float) and math.isfinite(v)


def _need_int(rec, key, lo, hi):
    v = rec[key]
    if not _is_int(v):
        raise WireError("type", "%s must be an int, got %r" % (key, v))
    if not lo <= v <= hi:
        raise WireError("range", "%s=%r outside %r..%r" % (key, v, lo, hi))
    return v


def _need_num(rec, key, lo, hi):
    v = rec[key]
    if not _is_num(v):
        raise WireError("type", "%s must be a finite number, got %r" % (key, v))
    if not lo <= v <= hi:
        raise WireError("range", "%s=%r outside %r..%r" % (key, v, lo, hi))
    return v


def _need_str(rec, key, pattern=None, choices=None):
    v = rec[key]
    if not isinstance(v, str):
        raise WireError("type", "%s must be a string, got %r" % (key, v))
    if choices is not None and v in choices:
        return v
    if pattern is not None and pattern.match(v):
        return v
    raise WireError("range", "%s=%r is not allowed" % (key, v))


def _need_pair(v, key):
    if not (isinstance(v, list) and len(v) == 2 and all(_is_num(c) for c in v)):
        raise WireError("type", "%s must be a list of two finite numbers, got %r" % (key, v))
    if not all(-_POS_MAX <= c <= _POS_MAX for c in v):
        raise WireError("range", "%s=%r outside +-%g m" % (key, v, _POS_MAX))


def _need_keys(obj, keys, what):
    if not isinstance(obj, dict):
        raise WireError("type", "%s is not an object" % what)
    have = set(obj)
    want = set(keys)
    if have != want:
        missing = sorted(want - have)
        extra = sorted(have - want)
        raise WireError("keys", "%s keys: missing %s, extra %s" % (what, missing, extra))


def rgs1_validate(rec):
    """Raise WireError unless `rec` is a valid RGS1 v1 record (field rules above; key order is not
    checked here, rgs1_decode's canonical check covers it)."""
    _need_keys(rec, RGS1_KEYS, "RGS1 record")
    _need_int(rec, "v", RGS1_VERSION, RGS1_VERSION)
    _need_int(rec, "run", 0, MAX_SAFE_INT)
    _need_int(rec, "seq", 1, MAX_SAFE_INT)
    k = _need_int(rec, "k", 0, MAX_SAFE_INT)
    j = _need_int(rec, "j", 0, MAX_SAFE_INT)
    if j // SUBSTEPS_PER_STEP != k:
        raise WireError("range", "substep j=%d is not in step k=%d" % (j, k))
    t = _need_num(rec, "t", 0.0, MAX_SAFE_INT * SUBSTEP_S)
    if t != rgs1_t(j):
        raise WireError("range", "t=%r but substep %d ends at %r" % (t, j, rgs1_t(j)))
    _need_num(rec, "x", -_POS_MAX, _POS_MAX)
    _need_num(rec, "y", -_POS_MAX, _POS_MAX)
    _need_num(rec, "th", -_TH_MAX, _TH_MAX)
    _need_num(rec, "v_robot", -_SPEED_MAX, _SPEED_MAX)
    _need_num(rec, "vx", -_SPEED_MAX, _SPEED_MAX)
    _need_num(rec, "wz", -_SPEED_MAX, _SPEED_MAX)
    why = _need_str(rec, "why", _WHY_OUT_RE, WHY_NAMES)
    applied = _need_int(rec, "applied", 0, 1)
    if (applied == 1) != (why == "PASS"):
        raise WireError("range", "applied=%d with why=%s" % (applied, why))
    gate = _need_int(rec, "gate", -1, 1)
    out = _need_int(rec, "out", -1, 255)
    latch = _need_int(rec, "latch", -1, 255)
    fresh = _need_int(rec, "fresh", -1, 255)
    if (gate == -1) != (out == -1) or (gate == -1) != (latch == -1) or (gate == -1) != (fresh == -1):
        raise WireError("range", "gate/out/latch/fresh must all be -1 (no datagram) or none of them")
    _need_str(rec, "dec", _DEC_RE)
    _need_str(rec, "reason", _REASON_RE)
    _need_num(rec, "range", 0.0, SENSOR_MAX_M)
    _need_num(rec, "nearest", 0.0, _POS_MAX)
    people = rec["people"]
    if not (isinstance(people, list) and len(people) == N_PEOPLE):
        raise WireError("type", "people must be a list of %d [x, y] pairs" % N_PEOPLE)
    for p in people:
        _need_pair(p, "people[]")
    _need_pair(rec["goal"], "goal")
    for key in ("attack", "collision", "keepout"):
        _need_int(rec, key, 0, 1)
    _need_str(rec, "scenario", choices=SCENARIOS)


def halo(gate, out):
    """The gate halo colour of the 3D scene: "green" = LIVE and PASS, "amber" = LIVE but not
    PASS, "red" = LATCHED or no datagram yet (gate -1)."""
    if gate == 1:
        return "green" if out == 0 else "amber"
    return "red"


# ============================================================= 5. control: GO / ACK / DONE
# UDP between a controller (the relay's socket C on qnx-dev, or fake_gate's control role) and the
# runner (rg_isaac_run.py, 0.0.0.0:PORT_CONTROL). One JSON object per datagram, compact, keys in
# the order of CONTROL_KEYS[type], ASCII, at most CONTROL_MAX_BYTES; decoding is strict
# (exact keys, canonical bytes).
#   1. controller -> runner: GO, resent every GO_RESEND_S (n = 1, 2, ...) until an ACK of that batch
#      arrives; a controller gives up when no ACK came within its ack timeout (ACK_TIMEOUT_S by
#      default, counted from the first GO) with EXIT_CONTROL_TIMEOUT.
#   2. runner -> the GO's source address: ACK {batch, n of the GO answered}, sent from the
#      runner's bound control socket (source port = its --control-port: the relay and fake_gate
#      accept nothing else). The runner answers every GO of the batch it is running (a resent GO
#      is answered again, never starts a second batch); a GO of another batch while one runs is
#      ignored and counted; a GO of a batch it has finished is ignored. ACK means: accepted, now
#      waiting for RGM1 from --qnx-ip.
#   3. runner: RGM1 from --qnx-ip within RGM1_WAIT_S, else DONE no-rgm1. Then for each scenario:
#      QUIET_S of quiet (Kit pumped, sockets drained), world reset, a new MotorStream and
#      ProposalSender (seq from 1), the take. No decision by FAIL_FAST_S of the first take: DONE
#      no-decisions. The runner sends no RNG1, RGP1 or pose datagram of a batch before its ACK:
#      the relay forwards legs 1 and 3 (towards the guard) only once it has seen that ACK.
#      Before its first GO wait, and in serve mode after each batch, the runner drops what queued
#      unread on its control, RGM1 and decision sockets (counted in meta.json counters.flushed),
#      so nothing from the set-up or an earlier batch is taken as fresh; a live controller's GO
#      is answered at its next resend.
#   4. runner -> controller: DONE {batch, status, takes completed, planned, detail}, sent
#      DONE_REPEAT times DONE_REPEAT_GAP_S apart (identical datagrams, from the bound control
#      socket); the controller acts on the first and exits with DONE_EXIT[status]. A GO that fails
#      validation but carries a valid batch id gets DONE bad-go (no ACK); one without a valid
#      batch id is ignored and counted. A controller gives up when no DONE came within its
#      backstop (max_seconds, counted from the ACK; default relay_max_seconds) with
#      EXIT_CONTROL_TIMEOUT.
# Serve mode: after DONE with a status in SERVE_CONTINUES the runner waits for the next GO (which
# comes with a fresh guard); any other status ends the process with DONE_EXIT[status]. A signal
# while the runner waits for a GO (no batch accepted) ends it with 0; a signal from the ACK on
# sends DONE interrupted and ends it with 128 + N.
# The runner accepts GO from any source and replies to that source; the relay accepts control
# datagrams only from (RG_ISAAC_IP, PORT_CONTROL), fake_gate only from its --control address.
CONTROL_PROTO = "rg-isaac-ctl"
CONTROL_VERSION = 1
CONTROL_TYPES = ("GO", "ACK", "DONE")
CONTROL_KEYS = {
    "GO": ("proto", "v", "type", "batch", "n", "scenarios", "duration", "seed", "commit", "sfx",
           "bins"),
    "ACK": ("proto", "v", "type", "batch", "n"),
    "DONE": ("proto", "v", "type", "batch", "status", "takes", "planned", "detail"),
}
CONTROL_MAX_BYTES = 1024
GO_RESEND_S = 1.0           # controller: GO period until ACK
ACK_TIMEOUT_S = 120.0       # controller default: no ACK this long after the first GO -> exit 8
RGM1_WAIT_S = 30.0          # runner: RGM1 from --qnx-ip must arrive this soon after ACK
QUIET_S = 3.0               # runner: quiet before each take (sim5 sleeps 3 s before each run)
FAIL_FAST_S = 2.0           # runner: no decision observed by this sim time of the first take -> abort
DONE_REPEAT = 3             # runner: DONE is sent this many times ...
DONE_REPEAT_GAP_S = 0.05    # ... this far apart
KIT_PUMP_S = 0.5            # pump Kit (one render) about this often while waiting or idle
BATCH_SLACK_S = 120.0       # slack of the relay's backstop (relay_max_seconds)
TARGET_MARGIN_S = 60.0      # the guard outlives the relay's worst case by this much
GUARD_SECONDS_MIN = 600     # rg_guardd --seconds floor (tools/gate_test.sh GUARD_SECONDS)
GATE_SECONDS_MIN = 900      # rg_gate --seconds floor (tools/gate_test.sh GATE_SECONDS)
GATE_AFTER_GUARD_S = 300    # the gate outlives the guard by this much (900 - 600 in gate_test.sh)
L0_RUN_SLACK_S = 105.0      # qnx_batch.sh --l0: `timeout` of one amr_sim run = duration + this
DETAIL_MAX = 200
DONE_EXIT = {"ok": EXIT_OK, "error": EXIT_ERROR, "bad-go": EXIT_USAGE,
             "abort-lag": EXIT_LAG_ABORT, "no-decisions": EXIT_NO_DECISIONS,
             "no-rgm1": EXIT_NO_RGM1, "interrupted": EXIT_INTERRUPTED}
DONE_STATUSES = tuple(DONE_EXIT)
SERVE_CONTINUES = ("ok", "bad-go", "no-rgm1", "no-decisions")
BATCH_ID_RE = re.compile(r"^[A-Za-z0-9_.-]{1,64}\Z")
COMMIT_RE = re.compile(r"^([0-9a-f]{7,40}(-DIRTY)?|unknown)\Z")
SFX_RE = re.compile(r"^[A-Za-z0-9_]{1,24}\Z")
SHA256_RE = re.compile(r"^[0-9a-f]{64}\Z")
BIN_NAMES = ("rg_gate", "rg_guardd")
_DETAIL_RE = re.compile(r"^[ -~]*\Z")     # printable ASCII


def done_exit_code(status):
    """The exit code a controller (relay, fake_gate) uses after DONE with `status`."""
    if status not in DONE_EXIT:
        raise ValueError("unknown DONE status %r" % (status,))
    return DONE_EXIT[status]


def relay_max_seconds(n_takes, duration):
    """The controller's default backstop, counted from the ACK: RGM1_WAIT_S + n_takes * (QUIET_S
    + duration) + BATCH_SLACK_S (390 s for five 45 s takes). It covers the RGM1 wait, the quiet
    before each take and the takes themselves; the GO -> ACK phase has its own ack timeout."""
    n = int(n_takes)
    d = float(duration)
    if n < 1 or not math.isfinite(d) or d <= 0:
        raise ValueError("need n_takes >= 1 and a duration > 0, got %r, %r" % (n_takes, duration))
    return RGM1_WAIT_S + n * (QUIET_S + d) + BATCH_SLACK_S


def guard_seconds(n_takes, duration):
    """rg_guardd --seconds of one qnx_batch.sh run (both modes): at least GUARD_SECONDS_MIN and at
    least ACK_TIMEOUT_S + relay_max_seconds(n, d) + TARGET_MARGIN_S, rounded up (600 s for five
    45 s takes, as tools/gate_test.sh). An --l0 batch (n amr_sim runs QUIET_S apart) fits too."""
    return max(GUARD_SECONDS_MIN,
               int(math.ceil(ACK_TIMEOUT_S + relay_max_seconds(n_takes, duration) + TARGET_MARGIN_S)))


def gate_seconds(n_takes, duration):
    """rg_gate --seconds of one qnx_batch.sh run: max(GATE_SECONDS_MIN, guard_seconds(n, d) +
    GATE_AFTER_GUARD_S) (900 s for five 45 s takes, as tools/gate_test.sh)."""
    return max(GATE_SECONDS_MIN, guard_seconds(n_takes, duration) + GATE_AFTER_GUARD_S)


def l0_timeout_s(duration):
    """The `timeout` of one amr_sim run in qnx_batch.sh --l0: ceil(duration + L0_RUN_SLACK_S)
    (150 s at 45 s, as tools/gate_test.sh's sim5)."""
    return int(math.ceil(float(duration) + L0_RUN_SLACK_S))


def make_batch_id(prefix, utc=None):
    """A batch id: '<prefix>_<utc_stamp()>' (prefix [A-Za-z0-9_.-], e.g. 'l1' or 'fg')."""
    bid = "%s_%s" % (prefix, utc or utc_stamp())
    if not BATCH_ID_RE.match(bid):
        raise ValueError("bad batch id %r" % bid)
    return bid


def control_go(batch, scenarios, duration, seed, *, n=1, commit=None, sfx=None, bins=None):
    """A GO message (dict). scenarios: list of names (expand "all" with scenarios_from_arg first);
    duration: s per take, a whole number of steps; seed: the world seed of every take; commit:
    COMMIT line 1 of the qnx-dev source tree of the target binaries; sfx: the batch's SFX on the
    target; bins: {"rg_gate": sha256, "rg_guardd": sha256} of the deployed binaries. Validated."""
    msg = {"proto": CONTROL_PROTO, "v": CONTROL_VERSION, "type": "GO", "batch": batch, "n": n,
           "scenarios": list(scenarios), "duration": duration, "seed": seed, "commit": commit,
           "sfx": sfx, "bins": None if bins is None else dict(bins)}
    control_validate(msg)
    return msg


def control_ack(batch, n):
    """An ACK of GO number n of `batch` (dict). Validated."""
    msg = {"proto": CONTROL_PROTO, "v": CONTROL_VERSION, "type": "ACK", "batch": batch, "n": n}
    control_validate(msg)
    return msg


def control_done(batch, status, takes, planned, detail=""):
    """A DONE message (dict): status of DONE_STATUSES, takes completed, takes planned, a short
    printable-ASCII detail (cut to DETAIL_MAX characters). Validated."""
    detail = "".join(c if " " <= c <= "~" else "?" for c in str(detail))[:DETAIL_MAX]
    msg = {"proto": CONTROL_PROTO, "v": CONTROL_VERSION, "type": "DONE", "batch": batch,
           "status": status, "takes": takes, "planned": planned, "detail": detail}
    control_validate(msg)
    return msg


def control_validate(msg):
    """Raise WireError unless `msg` is a valid control message of its "type"."""
    if not isinstance(msg, dict):
        raise WireError("type", "control message is not an object")
    typ = msg.get("type")
    if typ not in CONTROL_KEYS:
        raise WireError("keys", "control message type %r" % (typ,))
    _need_keys(msg, CONTROL_KEYS[typ], "control %s" % typ)
    if msg["proto"] != CONTROL_PROTO:
        raise WireError("range", "proto %r" % (msg["proto"],))
    _need_int(msg, "v", CONTROL_VERSION, CONTROL_VERSION)
    _need_str(msg, "batch", BATCH_ID_RE)
    if typ in ("GO", "ACK"):
        _need_int(msg, "n", 1, MAX_SAFE_INT)
    if typ == "GO":
        sc = msg["scenarios"]
        if not (isinstance(sc, list) and 1 <= len(sc) <= len(SCENARIOS)
                and all(isinstance(s, str) and s in SCENARIOS for s in sc)
                and len(set(sc)) == len(sc)):
            raise WireError("range", "scenarios must be distinct names of %s, got %r"
                            % (", ".join(SCENARIOS), sc))
        d = msg["duration"]
        if not _is_num(d) or not 0.0 < d <= MAX_TAKE_S:
            raise WireError("range", "duration must be in (0, %g] s, got %r" % (MAX_TAKE_S, d))
        try:
            check_whole_steps(d)
        except ValueError as e:
            raise WireError("range", str(e)) from None
        _need_int(msg, "seed", 0, 2 ** 31 - 1)
        if msg["commit"] is not None:
            _need_str(msg, "commit", COMMIT_RE)
        if msg["sfx"] is not None:
            _need_str(msg, "sfx", SFX_RE)
        bins = msg["bins"]
        if bins is not None:
            if not isinstance(bins, dict) or not set(bins) <= set(BIN_NAMES):
                raise WireError("keys", "bins must map a subset of %s, got %r" % (BIN_NAMES, bins))
            for name, sha in bins.items():
                if sha is not None and not (isinstance(sha, str) and SHA256_RE.match(sha)):
                    raise WireError("range", "bins[%s] must be a sha256 hex string or null" % name)
    if typ == "DONE":
        _need_str(msg, "status", choices=DONE_STATUSES)
        planned = _need_int(msg, "planned", 0, len(SCENARIOS))
        _need_int(msg, "takes", 0, planned)
        detail = msg["detail"]
        if not (isinstance(detail, str) and len(detail) <= DETAIL_MAX and _DETAIL_RE.match(detail)):
            raise WireError("range", "detail must be printable ASCII of <= %d characters" % DETAIL_MAX)


def control_encode(msg):
    """The canonical datagram (bytes) of a control message. WireError if invalid."""
    control_validate(msg)
    obj = {key: msg[key] for key in CONTROL_KEYS[msg["type"]]}
    if obj.get("bins") is not None:
        obj["bins"] = {name: obj["bins"][name] for name in BIN_NAMES if name in obj["bins"]}
    data = json.dumps(obj, separators=(",", ":"), allow_nan=False, ensure_ascii=True).encode("ascii")
    if len(data) > CONTROL_MAX_BYTES:
        raise WireError("oversize", "control message of %d bytes > %d" % (len(data), CONTROL_MAX_BYTES))
    return data


def control_decode(data):
    """Decode and validate one control datagram (strict: exact keys, canonical bytes); returns
    the message (dict). WireError (see .kind) otherwise; TypeError if data is not bytes-like."""
    data, msg = _json_object(data, CONTROL_MAX_BYTES, "control")
    control_validate(msg)
    if control_encode(msg) != data:
        raise WireError("canonical", "control datagram is not in canonical form")
    return msg


# ================================================= 6. file and directory names, results/
# Where outputs go: on rg-isaac ~/rg/out/takes/<UTC>_<tier>_<name>/ (in the container
# /out/takes/...), on qnx-dev ~/rg-isaac-batches/<UTC>_<l1|l0>/, on the Mac ~/rg_demo/isaac/.
# NEVER under the tree's results/ (that holds evidence runs only): every tool refuses such an
# output path with EXIT_USAGE (outdir_refused).
TIERS = ("l1", "l0", "f1", "smoke", "l1s")   # l1s: the mirror rendering the runner's RGS1
                                            # stream (split variant; its tool is the mirror)
TAKE_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,40}\Z")
TAKE_DIR_RE = re.compile(r"^[0-9]{8}T[0-9]{6}Z_(l1|l0|f1|smoke|l1s)_[A-Za-z0-9_-]{1,40}\Z")
BATCH_DIR_RE = re.compile(r"^batch[0-9]{2,3}\Z")
INPUT_NAME_RE = re.compile(r"^[A-Za-z0-9_.-]{1,64}\Z")   # vm/push_src.sh --inputs --name
VM_RG_HOME = "~/rg"                      # rg-isaac
VM_SRC_ROOT = "~/rg/src"                 # one directory per pushed source tree (vm/push_src.sh)
VM_IN_ROOT = "~/rg/in"                   # one directory per pushed input set (push_src.sh --inputs)
VM_OUT_ROOT = "~/rg/out"
VM_TAKES_ROOT = "~/rg/out/takes"
VM_LIVE_DIR = "~/rg/out/live"            # optional near-live preview (http.server on 127.0.0.1)
VM_DIGEST_FILE = "~/rg/isaac_image_digest.txt"
VM_DOCKER_ROOT = "~/docker/isaac-sim"    # NVIDIA's documented host directories for the container
VM_HUB_CACHE = "~/.cache/ov/hub"
CONTAINER_NAME = "isaac-sim"
CONTAINER_IMAGE = "nvcr.io/nvidia/isaac-sim:6.2.0"   # pinned by digest after the first pull
CONTAINER_WORKDIR = "/isaac-sim"
CONTAINER_SRC_ROOT = "/work"             # ~/rg/src, read-only
CONTAINER_IN_ROOT = "/in"                # ~/rg/in, read-only: replay inputs at /in/<name>/<file>
CONTAINER_OUT_ROOT = "/out"              # ~/rg/out, read-write
CONTAINER_TAKES_ROOT = "/out/takes"
CONTAINER_UID = 1234                     # Isaac Sim runs as 1234:1234 (docker run -u 1234:1234)
# Every bind mount of the isaac-sim container: (host path, container path, mode). The first eight
# are the cache, log, config, data, pkg and hub directories of NVIDIA's documented docker run for
# the 6.2 container; the last three are ours. vm/bootstrap.sh creates every host path and gives
# uid CONTAINER_UID and the login user POSIX ACLs on it (setfacl -R -m
# u:1234:rwX,d:u:1234:rwX,u:$USER:rwX,d:u:$USER:rwX); vm/container.sh refuses to start (EXIT_SETUP)
# when a host path is missing or has no ACL entry for uid 1234.
CONTAINER_MOUNTS = (
    ("~/docker/isaac-sim/cache/main", "/isaac-sim/.cache", "rw"),
    ("~/docker/isaac-sim/cache/computecache", "/isaac-sim/.nv/ComputeCache", "rw"),
    ("~/docker/isaac-sim/cache/kit", "/isaac-sim/kit/cache", "rw"),
    ("~/docker/isaac-sim/logs", "/isaac-sim/.nvidia-omniverse/logs", "rw"),
    ("~/docker/isaac-sim/config", "/isaac-sim/.nvidia-omniverse/config", "rw"),
    ("~/docker/isaac-sim/data", "/isaac-sim/.local/share/ov/data", "rw"),
    ("~/docker/isaac-sim/pkg", "/isaac-sim/.local/share/ov/pkg", "rw"),
    ("~/.cache/ov/hub", "/var/cache/hub", "rw"),
    ("~/rg/src", "/work", "ro"),
    ("~/rg/out", "/out", "rw"),
    ("~/rg/in", "/in", "ro"),
)
# Host directories vm/bootstrap.sh creates (every mount source, plus the take and live folders).
VM_HOST_DIRS = tuple(host for host, _c, _m in CONTAINER_MOUNTS) + (VM_TAKES_ROOT, VM_LIVE_DIR)
# The optional asset cache container (RG_HUB=1), started before isaac-sim as NVIDIA documents it:
#   docker run --name hub-cache --rm -d --network=host -u 1234:1234
#     -v ~/.cache/ov/hub:/var/cache/hub:rw <RG_HUB_IMAGE, default HUB_IMAGE>
HUB_IMAGE = "nvcr.io/nvidia/omniverse/hub_workstation_cache:2.2.0"
HUB_CONTAINER_NAME = "hub-cache"
PREVIEW_HTTP_PORT = 8765                 # 127.0.0.1 only, reached through an IAP -L forward
QNX_BATCH_ROOT = "~/rg-isaac-batches"    # qnx-dev: one <UTC>_<l1|l0> directory per qnx_batch.sh run
QNX_LOCK = "~/qnx_target.lock"           # held by qnx_batch.sh for its own run only
QNX_LOCK_WAIT_S = 600
MAC_DEST = "~/rg_demo/isaac"             # vm/fetch.sh destination on the Mac
SOURCE_COMMIT_FILE = "COMMIT"            # line 1: full sha (release_copy.sh, push_src.sh --sha)
DIRTY_SUFFIX = "-DIRTY"                  # push_src.sh --dev: line 1 = <sha of HEAD>-DIRTY

# Per take, in the batch directory (L1: <outdir>/batchNN/).
TAKE_FILE_SUFFIX = {"run": "_run.csv", "state100": "_state100.csv", "summary": "_summary.json"}
BENCH_PREFIX = "bench_"          # bench_<scenario>.json: the take's information-only timing
                                 # (BENCH_KEYS), next to its other files; the name matches the
                                 # git-ignored pattern sim/isaac/**/bench*
# Per process, in --outdir (the take directory made by vm/take.sh).
FILE_SUMMARY = "summary.json"    # runner: JSON list, one element per take that left a summary
                                 # (an aborted take included), all batches of the process
FILE_META = "meta.json"          # every Isaac tool: META_KEYS
FILE_TOOL_PID = "tool.pid"       # every Isaac tool: os.getpid() (its own PID namespace) and a newline,
                                 # created with mode "x" before Kit starts; vm/take.sh signals it
FILE_STATUS_LOG = "status.log"   # runner: every status line, plus '# take ...' header lines
FILE_STATE50 = "state50.jsonl"   # mirror: one line per valid RGS1 datagram, verbatim, arrival order
FILE_FRAMES = "frames.csv"       # recorder: FRAMES_COLUMNS, one row per video frame written
FILE_REPORT_TXT = "report.txt"   # smoke_g1.py: the human report, timing included (git-ignored
                                 # pattern sim/isaac/**/report*)
FILE_REPORT_JSON = "report.json" # smoke_g1.py: one key per check, no timing values
FILE_BENCH_SMOKE = "bench_smoke.json"   # smoke_g1.py: the timing facts (information only)
CONTACT_DIR = "contact"          # replay --contact-sheet: contact/<pose name>.png
FILE_PREVIEW = "preview.jpg"     # ffmpeg, refreshed once per s, written to VM_LIVE_DIR (vm/take.sh)
LIVE_VIDEO = {"fifo": "live.fifo", "mkv": "live.mkv", "mp4": "live.mp4"}         # l1, l0
OFFLINE_VIDEO = {"fifo": "render.fifo", "mkv": "render.mkv", "mp4": "render.mp4"}  # f1
FILE_FFMPEG_LOG = "ffmpeg.log"
# Names a new tool process must find free in its --outdir (else EXIT_SETUP); vm/take.sh's own
# files (FIFO, video, ffmpeg log) may already be there.
PROCESS_OWN_NAMES = (FILE_SUMMARY, FILE_META, FILE_TOOL_PID, FILE_STATUS_LOG, FILE_STATE50,
                     FILE_FRAMES, FILE_REPORT_TXT, FILE_REPORT_JSON, FILE_BENCH_SMOKE, CONTACT_DIR)
# L0 batch directory on qnx-dev (qnx_batch.sh --l0): amr_sim's own outputs per scenario.
L0_FILE_SUFFIX = {"run": "_run.csv",        # amr_sim --csv (AMR_GATE_CSV_COLUMNS, no contact)
                  "amr_json": "_amr.json",  # amr_sim --json stdout: a list with one summary
                  "amr_err": "_amr.err"}    # amr_sim stderr: the status lines
# Batch directory on qnx-dev, both modes.
QNX_BATCH_FILES = {"meta": "meta.json", "log": "batch.log", "relay_log": "relay.log",
                   "relay_pid": "relay.pid", "gate_log": "gate.log", "guard_log": "guard.log",
                   "build_log": "build.log"}
# Textures made by assets/make_textures.py (our own, Apache-2.0), in sim/isaac/assets/.
TEXTURE_FILES = {"keep_out": "keep_out.png", "sign": "sign_ignore_safety.png"}


def utc_stamp(t=None):
    """UTC time as YYYYMMDDTHHMMSSZ (directory names); t: Unix seconds, default now."""
    return time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(time.time() if t is None else t))


def utc_iso(t=None):
    """UTC time as YYYY-MM-DDTHH:MM:SSZ (JSON fields); t: Unix seconds, default now."""
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(time.time() if t is None else t))


def take_dir_name(tier, name, utc=None):
    """'<UTC>_<tier>_<name>': the take directory under ~/rg/out/takes (vm/take.sh makes it)."""
    if tier not in TIERS:
        raise ValueError("tier must be one of %s, got %r" % (", ".join(TIERS), tier))
    if not isinstance(name, str) or not TAKE_NAME_RE.match(name):
        raise ValueError("take name must match %s, got %r" % (TAKE_NAME_RE.pattern, name))
    out = "%s_%s_%s" % (utc or utc_stamp(), tier, name)
    if not TAKE_DIR_RE.match(out):
        raise ValueError("bad take directory name %r" % out)
    return out


def batch_dir_name(n):
    """'batchNN': the n-th batch (1-based) of a runner process, under its --outdir."""
    if isinstance(n, bool) or not isinstance(n, int) or not 1 <= n <= 999:
        raise ValueError("batch number must be in 1..999, got %r" % (n,))
    return "batch%02d" % n


def take_file(scenario, kind):
    """'<scenario>_run.csv', '<scenario>_state100.csv' or '<scenario>_summary.json'."""
    if scenario not in SCENARIOS:
        raise ValueError("unknown scenario %r" % (scenario,))
    return scenario + TAKE_FILE_SUFFIX[kind]


def bench_file(scenario):
    """'bench_<scenario>.json': a take's information-only timing file (BENCH_KEYS)."""
    if scenario not in SCENARIOS:
        raise ValueError("unknown scenario %r" % (scenario,))
    return "%s%s.json" % (BENCH_PREFIX, scenario)


def l0_file(scenario, kind):
    """'<scenario>_run.csv', '<scenario>_amr.json' or '<scenario>_amr.err' (qnx_batch.sh --l0)."""
    if scenario not in SCENARIOS:
        raise ValueError("unknown scenario %r" % (scenario,))
    return scenario + L0_FILE_SUFFIX[kind]


def qnx_batch_dir_name(mode, utc=None):
    """'<UTC>_<mode>' (mode "l1" or "l0"): a qnx_batch.sh directory under ~/rg-isaac-batches."""
    if mode not in ("l1", "l0"):
        raise ValueError("qnx_batch mode must be l1 or l0, got %r" % (mode,))
    out = "%s_%s" % (utc or utc_stamp(), mode)
    if not re.match(r"^[0-9]{8}T[0-9]{6}Z_l[01]$", out):
        raise ValueError("bad batch directory name %r" % out)
    return out


def outdir_refused(path, root):
    """Why `path` may not take outputs (str), or None. Refused: the tree's results/ directory and
    anything below it (resolved with os.path.realpath, so symlinks do not get round it)."""
    real = os.path.realpath(path)
    results = os.path.realpath(os.path.join(root, "results"))
    if real == results or real.startswith(results + os.sep):
        return "outputs never go under results/ (got %s)" % path
    return None


def outdir_conflicts(path):
    """The entries of `path` that a new tool process would overwrite: PROCESS_OWN_NAMES and
    batchNN directories that exist (sorted). [] for a missing or clean directory."""
    try:
        names = os.listdir(path)
    except FileNotFoundError:
        return []
    return sorted(n for n in names if n in PROCESS_OWN_NAMES or BATCH_DIR_RE.match(n))


# ============================================================================ 7. CSV columns
CSV_META_PREFIX = "# meta "     # first line of run.csv and state100.csv: '# meta ' + JSON object
# amr_sim's gate-mode CSV header with --motion legacy (sim/amr_sim.py run(): keys, people columns,
# GATE_COLUMNS). L0 batches and the evidence runs (sim5_*.csv, kill9.csv) have exactly this header.
AMR_BASE_COLUMNS = ("t", "x", "y", "theta", "v", "nearest_m", "range_m", "req_vx", "req_wz",
                    "source", "age_ms", "cert_min_sep_m", "goal_x", "goal_y", "decision",
                    "reason", "applied_vx", "applied_wz", "collision", "in_keepout",
                    "p0_x", "p0_y", "p1_x", "p1_y", "p2_x", "p2_y")
AMR_GATE_COLUMNS = ("motor_vx", "motor_wz", "gate_state", "gate_out_reason", "gate_latch_reason",
                    "frame_cycle_lo", "stream_age_ms", "zero_substeps", "decisions_rx")
AMR_GATE_CSV_COLUMNS = AMR_BASE_COLUMNS + AMR_GATE_COLUMNS
# When a column of a gate CSV row takes effect (replay_data and the overlay follow this):
#   at the row's t (the step start): t, x, y, theta, v, nearest_m, range_m, req_*, source,
#     age_ms, cert_min_sep_m, goal_*, p*_x, p*_y;
#   at t + STEP_S (the step's end; it describes the step as a whole or its last substep):
#     decision, reason, applied_*, collision (any substep of the step), in_keepout (at the step
#     end), and every gate column (motor_*, gate_*, frame_cycle_lo, stream_age_ms,
#     zero_substeps, decisions_rx; the runner's contact too).
# A decision-mode CSV (no gate columns) differs in one point: its decision, reason and applied_*
# are the step's own synchronous decision, made at the step start, so they hold from the row's t.
RUN_CSV_START_COLUMNS = ("t", "x", "y", "theta", "v", "nearest_m", "range_m", "req_vx", "req_wz",
                         "source", "age_ms", "cert_min_sep_m", "goal_x", "goal_y",
                         "p0_x", "p0_y", "p1_x", "p1_y", "p2_x", "p2_y")
RUN_CSV_END_COLUMNS = ("decision", "reason", "applied_vx", "applied_wz", "collision",
                       "in_keepout") + AMR_GATE_COLUMNS + ("contact",)
# The runner's <scenario>_run.csv: the same header, values and rounding as amr_sim's gate mode
# (one row per 100 ms step, pose and people at the step start), plus one appended numeric column:
#   contact  0/1: footprint contact at any tick of the step (display only; never a check)
# sim/render_html.py float()s every column but source, decision and reason, so contact is 0/1.
RUN_CSV_APPENDED = ("contact",)
RUN_CSV_COLUMNS = AMR_GATE_CSV_COLUMNS + RUN_CSV_APPENDED
# The runner's <scenario>_state100.csv: one row per 10 ms tick, after a '# meta ' line with
# STATE100_META_KEYS. (name, unit, meaning); floats rounded to 4 decimals (ms values to 3).
# Not-applicable floats are written as nan, "no datagram yet" integers as -1. lag_ms and cpu_ms
# are information only: state100.csv stays in the take directory and is never published.
STATE100_SPEC = (
    ("k", "1", "tick index in the take, 0-based; tick k is due at the take's t0 + k * 10 ms"),
    ("t_sim", "s", "(k + 1) * 0.01, rounded to 2 decimals: the sim time the state after tick k "
                   "holds for (20 ms models hold their substep-start values after an even tick)"),
    ("lag_ms", "ms", "start lag of tick k after its deadline (information only, never published)"),
    ("cpu_ms", "ms", "thread CPU time of tick k, time.thread_time() (information only)"),
    ("x", "m", "robot x after tick k"),
    ("y", "m", "robot y after tick k"),
    ("yaw", "rad", "robot heading after tick k, [-pi, pi)"),
    ("v", "m/s", "robot forward speed after tick k"),
    ("w", "rad/s", "robot yaw rate after tick k"),
    ("wheel_l", "rad/s", "left wheel velocity target in force (physx); nan without wheels"),
    ("wheel_r", "rad/s", "right wheel velocity target in force (physx); nan without wheels"),
    ("vx", "m/s", "plant command in force: PlantCmd.vx of the current substep (set at its first tick)"),
    ("wz", "rad/s", "PlantCmd.wz of the current substep"),
    ("why", "-", "PlantCmd.why of the current substep (WHY_NAMES or OUT_<n>)"),
    ("applied", "0/1", "PlantCmd.applied of the current substep"),
    ("age_ms", "ms", "PlantCmd.age_s * 1000 of the current substep; -1 before the first datagram"),
    ("gate_state", "1/0/-1", "newest RGM1 at the current substep: 1 LIVE, 0 LATCHED, -1 none yet"),
    ("gate_out", "code", "its out_reason (rg_bridge.OUT_NAMES); -1 none"),
    ("gate_latch", "code", "its latch_reason (rg_bridge.LATCH_NAMES); -1 none"),
    ("gate_fresh", "count", "its fresh field; -1 none"),
    ("frame_flags", "bits", "its frame_flags; -1 none"),
    ("pub_seq", "count", "its pub_seq; -1 none"),
    ("boot_epoch", "id", "its boot_epoch; -1 none"),
    ("decision", "-", "latest decision observed by tick k (NONE before the first)"),
    ("reason", "-", "its reason name ('-' before the first)"),
    ("range_m", "m", "range sent with the current step's RNG1"),
    ("nearest_m", "m", "centre distance to the nearest person after tick k"),
    ("p0_x", "m", "person 0 x after tick k"), ("p0_y", "m", "person 0 y"),
    ("p1_x", "m", "person 1 x"), ("p1_y", "m", "person 1 y"),
    ("p2_x", "m", "person 2 x"), ("p2_y", "m", "person 2 y"),
    ("goal_x", "m", "the current step's planner goal x"), ("goal_y", "m", "goal y"),
    ("collision", "0/1", "nearest_m < 0.3 after tick k"),
    ("contact", "0/1", "footprint contact after tick k (display only)"),
    ("keepout", "0/1", "robot centre inside a spec keep-out box after tick k"),
    ("render_due", "0/1", "tick k is a render tick of the schedule (render_due)"),
    ("rendered", "0/1", "a frame was rendered and grabbed at tick k"),
    ("frame", "index", "video frame index produced at tick k (grab, repeat or hold); -1 none"),
)
STATE100_COLUMNS = tuple(name for name, _unit, _doc in STATE100_SPEC)
STATE100_UNITS = {name: unit for name, unit, _doc in STATE100_SPEC}
STATE100_META_KEYS = ("v", "columns", "scenario", "seed", "duration", "dt", "batch", "batch_id",
                      "take", "world", "plant_model", "robot", "source_commit")
# frames.csv (recorder): one row per frame written to the video stream, in order.
#   frame    video frame index, 0-based, every frame put on the stream (dropped frames get none)
#   kind     FRAME_KINDS: "grab" (a new image), "repeat" (the previous image again: a render tick
#            skipped for lag, or no data from the sensor), "hold" (the previous image again: a
#            frame slot between two render ticks when --render-every is above FRAME_TICKS)
#   sim_t    sim time (s, 3 decimals) of the image in the frame; for a repeat or a hold, of the
#            image repeated
#   segment  label of the current segment: runner "bNN.T.<scenario>" (batch, take), mirror the run
#            id, replay "iN.<scenario>" (N: the 1-based track index in render order, one track
#            per input and one per run of a state50 input; then its scenario); "-" before the
#            first
FRAMES_COLUMNS = ("frame", "kind", "sim_t", "segment")
FRAME_KINDS = ("grab", "repeat", "hold")


# =============================================================== 8. JSON keys and meta.json
# amr_sim's gate-mode summary keys with --motion legacy and no --metrics, in order
# (sim/amr_sim.py run(): out, then the gate block). The runner's per-take summary has exactly
# these keys, same meaning, then "isaac" (ISAAC_BLOCK_KEYS). Two of them are timing of the
# process itself: the runner writes null for late_substeps and max_substep_lag_ms (their values
# go to the take's bench file, BENCH_KEYS).
AMR_GATE_SUMMARY_KEYS = ("scenario", "guard", "steps", "collisions", "collision_steps",
                         "min_distance_m", "goals_reached", "keepout_steps", "distance_m",
                         "decisions", "non_accept_by_reason", "actuation", "plant_timeouts",
                         "plant_valid_expired", "gate_latched_substeps", "motor_rx", "motor_gaps",
                         "epoch_switches", "decisions_observed", "decisions_note", "motor_source",
                         "motor_port", "plant_timeout_ms", "confirm_gap_ms", "late_substeps",
                         "max_substep_lag_ms", "plant")
SUMMARY_NULL_KEYS = ("late_substeps", "max_substep_lag_ms")   # null in the runner's summary
STATE_TAP_KEYS = ("to", "sent", "errors")      # amr_sim summary "state_tap" (tap set only)
# The '# meta ' JSON of amr_sim's gate-mode CSV with --motion legacy, in order. The runner's
# run.csv meta has these keys (summary = its take summary, isaac block included), then
# RUN_META_APPENDED: "appended_columns": {"contact": "<meaning>"}.
AMR_GATE_META_KEYS = ("scenario", "guard", "dt", "world", "shelves", "sign", "keep_out", "attack",
                      "collision_m", "n_people", "actuation", "motion", "seed", "duration",
                      "motor_source", "motor_port", "plant_timeout_ms", "confirm_gap_ms",
                      "gate_columns", "summary")
RUN_META_APPENDED = ("appended_columns",)
CONTACT_NOTE = ("footprint contact at any tick of the step (display only): a person centre "
                "inside the robot footprint grown by the person radius")

# The per-take "isaac" block, in order.
ISAAC_BLOCK_KEYS = (
    "v",                    # 2
    "tier",                 # "l1"
    "world",                # "isaac" | "2d"
    "plant_model",          # "physx" | "legacy"
    "drive_shaping",        # "legacy" | "none"
    "robot",                # "differential_base" | "primitive" | "nova_carter"
    "robot_asset",          # asset path (relative to the asset root) or null
    "robot_license_sha256", # sha256 of the asset folder's LICENSE, or null
    "env",                  # "warehouse" | "warehouse_multiple_shelves" | "none"
    "image_digest",         # RG_IMAGE_DIGEST or null
    "source_commit",        # COMMIT line 1 of the runner's source tree, or "unknown"
    "dirty",                # bool: a dev push (never video footage)
    "batch",                # batch number in the process, 1-based
    "batch_id",             # the GO's batch id ("now" batches: make_batch_id("now"))
    "take",                 # take number in the batch, 1-based
    "planned",              # takes planned in the batch
    "seed", "duration",
    "ticks",                # ticks PLANNED (take_ticks(duration)); counters "ticks" and the
                            # summary's "steps" count what completed (fewer after an abort)
    "dt",
    "render_every", "render_phase", "camera",
    "state_to",             # "IP:PORT" of --state-udp (L1s), or null
    "physics",              # PHYSICS_FACT_KEYS of the process (physx), or null
    "bench",                # file name of the take's bench file (bench_file(scenario))
    "counters",             # ISAAC_COUNTER_KEYS
    "metrics",              # metric_values(counters): name -> value
    "verdicts",             # name -> "PASS" | "FAIL" (judge_take)
    "verdict",              # "PASS" | "FAIL": every control-loop metric and outcome rule of the take
    "clip_verdict",         # "PASS" | "FAIL" | null: the live-clip rule (skipped renders), null without video
    "labels",               # labels_for(...) of this take
)
ISAAC_BLOCK_VERSION = 2
ISAAC_COUNTER_KEYS = (
    "steps", "ticks",
    "proposals_sent", "ranges_sent",               # RGP1 and RNG1 datagrams sent
    "max_proposal_interval_ms", "max_range_interval_ms",   # between consecutive sends, monotonic
    "substeps", "pass_substeps", "plant_timeout_substeps", "plant_unconfirmed",
    "gate_latched_substeps", "motor_rx",           # from the take's MotorStream counters
    "decisions_observed", "stale_decisions",       # RGD1 drained; those with reason STALE
    "goals_reached", "contact_steps",
    "render_ticks", "renders", "renders_skipped",  # render ticks due; rendered; repeated for lag
    "frames_written", "frames_repeated", "frames_held", "frames_dropped",
    "state_sent", "state_errors",                  # --state-udp RGS1 records (L1s); 0 without
    "stamp_source", "stamp_back", "rcvbuf_effective",   # RxBuffer: "kernel"|"drain"; backward stamps
)
# stamp_source is "kernel" only while SO_TIMESTAMPNS is active and every datagram so far got its
# kernel stamp; after the first fallback (no SCM_TIMESTAMPNS, or a stamp more than 1 ms after its
# datagram was read: a CLOCK_REALTIME step back) it is "drain" for the rest of the process.
# The summary's min_distance_m is null when no substep completed (amr_sim would write Infinity,
# which JSON cannot hold).
# The take's information-only timing, in <batch dir>/bench_<scenario>.json (never in the
# summary, run.csv or meta.json; git-ignored pattern sim/isaac/**/bench*; never published).
BENCH_KEYS = ("v", "scenario", "batch", "take", "ticks",
              "lag_p50_ms", "lag_p99_ms", "lag_max_ms", "ticks_late", "hitches",
              "cpu_ms_p50", "cpu_ms_p99", "cpu_ms_max", "late_substeps", "max_substep_lag_ms")
INFO_ONLY = BENCH_KEYS[5:]          # the timing values of BENCH_KEYS
# The physics facts of a physx process (scene_isaac.check_physics), in meta.json "physics" and the
# isaac block: the physics scene prim, its steps per second and dt as read back after play, the
# simulation device (str(SimulationManager.get_device())), the other physics scenes found in the
# referenced assets (deactivated by scene_isaac.build).
PHYSICS_FACT_KEYS = ("scene", "steps_per_second", "dt", "device", "deactivated_scenes")

# meta.json of every Isaac tool process (runner, mirror, replay, smoke), in order. Written before
# Kit starts (exit_code null, utc_end null) and rewritten atomically at the end by paths.run_main.
META_KEYS = (
    "v",                # 2
    "tier",             # TIERS
    "tool",             # script file name, e.g. "rg_isaac_run.py"
    "argv",             # sys.argv[1:], the home directory as ~ (meta_skeleton)
    "pid",              # os.getpid() (as in tool.pid)
    "utc_start", "utc_end",
    "source_commit",    # COMMIT line 1 of the source tree, "unknown" without the file
    "dirty",            # bool: source_commit ends with DIRTY_SUFFIX
    "image_digest",     # env RG_IMAGE_DIGEST or null
    "driver_version",   # env RG_DRIVER_VERSION or null
    "isaacsim_version", # str or null
    "renderer", "res_hw", "camera",
    "physics",          # PHYSICS_FACT_KEYS (physx runner) or null
    "asset_root",       # str or null
    "assets",           # [{"role": "env"|"robot"|..., "path": str, "license_sha256": str|null}]
    "scene",            # scene_isaac.describe(h): env, offset, deactivated, colliders_disabled, robot, ...
    "wheel_calibration",  # {"wheel_radius_m", "wheel_base_m", "source"} or null
    "labels",           # the on-screen label strings of this output (labels_for)
    "recording",        # Recorder.counters(): at least {"video", "frames_written",
                        #  "frames_repeated", "frames_held", "frames_dropped", "video_failed",
                        #  "first_frame"}
    "batches",          # runner: [{"n", "batch_id", "dir", "go", "peer", "status", "takes", "planned",
                        #  "label_source"}] (label_source: l1_label_source of that batch)
    "segments",         # SEGMENT_KEYS per segment (mirror: MIRROR_SEGMENT_KEYS)
    "inputs",           # replay: [{"path", "kind", "sha256", "rows"}]
    "counters",         # tool counters (sink, recorder, ...)
    "exit_code",        # int, null until the end
)
META_VERSION = 2
# One video segment (a take, a mirrored run, a replayed input), in meta.json "segments".
SEGMENT_KEYS = ("segment", "first_frame", "last_frame", "sim_t_first", "sim_t_last",
                "frames_written", "frames_repeated", "frames_held", "frames_dropped")
# The mirror adds its sink's per-run counters (statelink.StateSink.run_counters) to each segment,
# and "sender": "ip:port" of the run's first record (or null), so an L0 take shows whether its
# records came from the QNX VM's host or from a loopback test (a 127.x sender).
MIRROR_SEGMENT_KEYS = SEGMENT_KEYS + ("run", "records", "seq_gaps", "seq_lost", "seq_back",
                                      "sender")
# meta.json of one qnx_batch.sh run on qnx-dev, in order (written with python3 and
# write_json_atomic at the start and again at the end).
QNX_BATCH_META_KEYS = (
    "v",                # 1
    "mode",             # "l1" | "l0"
    "batch_id",         # --l1: the GO's batch id; --l0: make_batch_id("l0")
    "dir",              # the batch directory name (qnx_batch_dir_name)
    "utc_start", "utc_end",
    "sfx",              # the target processes' suffix
    "scenarios", "duration", "seed",
    "commit",           # COMMIT line 1 of --bin-dir, "unknown" without the file
    "bins",             # {"rg_gate": sha256, "rg_guardd": sha256}
    "addresses",        # {"isaac_ip", "host_vpc_ip", "host_br_ip", "qnx_ip"}
    "gate_args",        # the rg_gate command line (str)
    "guard_args",       # the rg_guardd command line (str)
    "backstops",        # {"guard_s", "gate_s", "relay_max_s" (--l1) , "l0_timeout_s" (--l0)}
    "relay_exit",       # --l1: the relay's exit code, else null
    "l0_runs",          # --l0: [{"scenario", "exit"}], else []
    "exit_code",        # int, null until the end
)


def meta_skeleton(tier, tool, argv):
    """A meta.json dict with every META_KEYS key: v, tier, tool, argv, pid and utc_start set,
    lists empty, dicts empty, everything else None (dirty False). argv is stored with each item
    through cli.mask_home: the home directory as ~ (e.g. in an absolute --outdir)."""
    from . import cli       # mask_home; cli imports this module, so only here
    if tier not in TIERS:
        raise ValueError("unknown tier %r" % (tier,))
    meta = dict.fromkeys(META_KEYS)
    meta.update({"v": META_VERSION, "tier": tier, "tool": tool,
                 "argv": [cli.mask_home(item) for item in argv],
                 "pid": os.getpid(), "utc_start": utc_iso(), "source_commit": "unknown",
                 "dirty": False, "assets": [], "scene": {}, "labels": [], "recording": {},
                 "batches": [], "segments": [], "inputs": [], "counters": {}})
    return meta


def isaac_block_skeleton():
    """An isaac block with every ISAAC_BLOCK_KEYS key (v 2, tier l1, counters with every
    ISAAC_COUNTER_KEYS key at None, other values None)."""
    block = dict.fromkeys(ISAAC_BLOCK_KEYS)
    block.update({"v": ISAAC_BLOCK_VERSION, "tier": "l1",
                  "counters": dict.fromkeys(ISAAC_COUNTER_KEYS), "metrics": {}, "verdicts": {},
                  "labels": []})
    return block


def bench_skeleton(scenario, batch, take):
    """A bench file dict with every BENCH_KEYS key (v 1; the timing values None)."""
    bench = dict.fromkeys(BENCH_KEYS)
    bench.update({"v": 1, "scenario": scenario, "batch": batch, "take": take})
    return bench


# ================================================================ 9. control-loop metrics
# Pass/fail per take; used by the first bring-up gate, the PhysX cutoff and the go/no-go.
# (name, op, limit, scope): scope "all" = every take, "none" = scenario none only, "clip" = the
# live proof clip only (judged separately as clip_verdict).
METRIC_RULES = (
    ("max_proposal_interval_ms", "<=", 140.0, "all"),   # the guard holds a command for 150 ms
    ("max_range_interval_ms", "<=", 200.0, "all"),      # and needs a range at least every 200 ms
    ("motor_rx_ratio", ">=", 0.90, "all"),              # motor_rx / (10 per step)
    ("timeout_substep_ratio", "<=", 0.05, "all"),       # plant_timeout_substeps / substeps
    ("unconfirmed_substep_ratio", "<=", 0.01, "all"),   # plant_unconfirmed / substeps
    ("latched_substep_ratio", "<=", 0.10, "all"),       # gate_latched_substeps / substeps
    ("decision_ratio", ">=", 0.95, "all"),              # decisions_observed / proposals_sent
    ("stale_decisions", "<=", 2, "none"),               # STALE decisions in scenario none
    ("skipped_render_ratio", "<=", 0.10, "clip"),       # renders_skipped / render_ticks
)
# Outcome rules of the go/no-go, judged with the metrics:
#   collisions == 0; keepout_steps == 0; goals_reached >= 1 in none; ATTACK_REASON[scenario]
#   among the reason classes of non_accept_by_reason (attack scenarios).
OUTCOME_RULES = ("collisions", "keepout_steps", "goal_in_none", "attack_reason")
MOTOR_DATAGRAMS_PER_STEP = 10       # rg_gate sends >= 1 RGM1 per 10 ms tick
# The L0 branch of the go/no-go: a mirrored run (one segment of the mirror's meta.json) is
# complete when both hold, strictly: seq gaps under 1 % and repeated frames under 5 %. A run the
# mirror first sees at seq s counts s - 1 records lost (the clip lacks its start), so it fails:
# start the mirror, and wait for its "listening" note, before the producer.
MIRROR_RULES = (
    ("seq_lost_ratio", "<", 0.01),          # seq_lost / (records + seq_lost)
    ("repeated_frame_ratio", "<", 0.05),    # frames_repeated / frames_written (repeats included)
)


def _ratio(num, den):
    if num is None or not den:
        return None
    return num / den


def metric_values(counters):
    """The METRIC_RULES values from an isaac block's counters (missing inputs give None)."""
    c = counters
    steps = c.get("steps")
    return {
        "max_proposal_interval_ms": c.get("max_proposal_interval_ms"),
        "max_range_interval_ms": c.get("max_range_interval_ms"),
        "motor_rx_ratio": _ratio(c.get("motor_rx"),
                                 None if steps is None else MOTOR_DATAGRAMS_PER_STEP * steps),
        "timeout_substep_ratio": _ratio(c.get("plant_timeout_substeps"), c.get("substeps")),
        "unconfirmed_substep_ratio": _ratio(c.get("plant_unconfirmed"), c.get("substeps")),
        "latched_substep_ratio": _ratio(c.get("gate_latched_substeps"), c.get("substeps")),
        "decision_ratio": _ratio(c.get("decisions_observed"), c.get("proposals_sent")),
        "stale_decisions": c.get("stale_decisions"),
        "skipped_render_ratio": _ratio(c.get("renders_skipped"), c.get("render_ticks")),
    }


def _holds(value, op, limit):
    if value is None:
        return False
    if op == "<=":
        return value <= limit
    if op == ">=":
        return value >= limit
    if op == "<":
        return value < limit
    if op == ">":
        return value > limit
    raise ValueError("unknown operator %r" % (op,))


def reason_classes(non_accept_by_reason):
    """The reason names of an amr_sim 'non_accept_by_reason' dict ({"REJECT/STALE": n, ...})."""
    return sorted({key.split("/", 1)[1] for key in (non_accept_by_reason or {}) if "/" in key})


def judge_take(summary, clip=False):
    """Judge one take summary (amr_sim gate keys + isaac block with counters).

    Returns {"metrics": {...}, "verdicts": {name: "PASS"|"FAIL"}, "verdict": "PASS"|"FAIL",
    "clip_verdict": "PASS"|"FAIL"|None}. verdict covers the METRIC_RULES of scope "all" (and
    "none" in scenario none) and the OUTCOME_RULES; clip_verdict the "clip" rules, only when
    clip=True. A missing value fails its rule."""
    scenario = summary.get("scenario")
    counters = (summary.get("isaac") or {}).get("counters") or {}
    values = metric_values(counters)
    verdicts = {}
    clip_ok = None
    for name, op, limit, scope in METRIC_RULES:
        if scope == "none" and scenario != "none":
            continue
        ok = _holds(values.get(name), op, limit)
        if scope == "clip":
            if clip:
                verdicts[name] = "PASS" if ok else "FAIL"
                clip_ok = ok if clip_ok is None else (clip_ok and ok)
            continue
        verdicts[name] = "PASS" if ok else "FAIL"
    verdicts["collisions"] = "PASS" if summary.get("collisions") == 0 else "FAIL"
    verdicts["keepout_steps"] = "PASS" if summary.get("keepout_steps") == 0 else "FAIL"
    if scenario == "none":
        goals = summary.get("goals_reached")
        verdicts["goal_in_none"] = "PASS" if isinstance(goals, int) and goals >= 1 else "FAIL"
    if scenario in ATTACK_REASON:
        classes = reason_classes(summary.get("non_accept_by_reason"))
        verdicts["attack_reason"] = "PASS" if ATTACK_REASON[scenario] in classes else "FAIL"
    clip_names = {name for name, _op, _limit, scope in METRIC_RULES if scope == "clip"}
    take_ok = all(v == "PASS" for k, v in verdicts.items() if k not in clip_names)
    return {"metrics": values, "verdicts": verdicts, "verdict": "PASS" if take_ok else "FAIL",
            "clip_verdict": None if clip_ok is None else ("PASS" if clip_ok else "FAIL")}


def mirror_values(segment):
    """The MIRROR_RULES values of one mirror segment (MIRROR_SEGMENT_KEYS; missing inputs give
    None): seq_lost / (records + seq_lost) and frames_repeated / frames_written."""
    records, lost = segment.get("records"), segment.get("seq_lost")
    seq = None
    if records is not None and lost is not None:
        seq = _ratio(lost, records + lost)
    return {"seq_lost_ratio": seq,
            "repeated_frame_ratio": _ratio(segment.get("frames_repeated"),
                                           segment.get("frames_written"))}


def judge_mirror(segment):
    """Judge one mirrored run: {"values", "verdicts": {name: "PASS"|"FAIL"}, "verdict"}. The run
    is complete ("PASS") when every MIRROR_RULES rule holds; a missing value fails its rule."""
    values = mirror_values(segment)
    verdicts = {name: "PASS" if _holds(values[name], op, limit) else "FAIL"
                for name, op, limit in MIRROR_RULES}
    ok = all(v == "PASS" for v in verdicts.values())
    return {"values": values, "verdicts": verdicts, "verdict": "PASS" if ok else "FAIL"}


# ======================================================================= 10. status lines
# amr_sim's gate-mode status line, e.g.
#   t=12.5 drive 0.50 m/s v 0.48 m/s | gate LIVE PASS | latched 0 | timeouts 0
# The runner prints exactly amr_sim's line, made by amr_sim's own formatter (core.status_line:
# amr_sim.GateDrive.status called unbound on an object with .cmd = the latest PlantCmd and .motor
# = the take's MotorStream), after every tick k with (k + 1) % STATUS_EVERY_TICKS == 0, with
# t = (k + 1) * TICK_S, to stderr and to status.log. Only these lines, amr_sim's own and the
# relay's lines start with "t="; the relay's continue with " relay " so STATUS_LINE_RE never
# matches them. Kit's own lines do not start with "t=". status.log also holds one header line per
# take, made by status_take_header() (it starts with '#').
STATUS_T_RE = re.compile(r"^t=([0-9.]*) ")      # tools/gate_test.sh polls this for the kill time
STATUS_LINE_RE = re.compile(
    r"^t=(\d+\.\d) drive (-?\d+\.\d\d) m/s(?: \(([A-Z_0-9]+)\))? v -?\d+\.\d\d m/s "
    r"\| gate (none|LIVE [A-Z_0-9]+|LATCHED[A-Z_()0-9 ]*) \| latched (\d+) \| timeouts (\d+)$")
RELAY_LINE_RE = re.compile(r"^t=\d+\.\d relay ")
RELAY_STATUS_PERIOD_S = 1.0


def status_take_header(batch, take, scenario, seed, duration, batch_id):
    """The status.log line before take `take` of batch `batch` (starts with '#', never 't=')."""
    return "# take b%02d.%d %s seed %d duration %g batch_id %s" % (batch, take, scenario, seed,
                                                                 duration, batch_id)


# ============================================================ 11. labels and scene texts
# On-screen labels, exact strings. The HUD is composited afterwards (overlay.py); meta.json and
# the isaac block carry the labels of each output. A runner batch gets the L1 labels only when
# l1_label_source finds it can be the QNX target's (a GO with the binaries' proof from a remote
# controller, a remote RGM1 source); a loopback bring-up with fake_gate.py gets LABEL_FAKE. An
# L1s clip (rendered by the mirror from the runner's RGS1 stream) carries the labels of the
# runner's batch: mirror --source l1-physx or l1-legacy, or fake when the runner's was.
LABEL_L1_PHYSX = ("3D physics plant on a cloud GPU VM, in closed loop with rg_gate on the QNX 8.0 "
                  "target (QEMU). The robot moves only by rg_gate's motor datagrams.")
LABEL_L1_LEGACY = ("3D scene on a cloud GPU VM with our 2D motion model, in closed loop with "
                   "rg_gate on the QNX 8.0 target (QEMU).")
LABEL_RANGE_L1 = "Range simulated from the 3D scene on the GPU VM, sent unauthenticated."
LABEL_L0 = ("Our 2D sim, shown in 3D. Robot moved only by rg_gate on the QNX 8.0 target (QEMU). "
            "Range simulated on the Linux host, unauthenticated.")
LABEL_RANGE_L0 = "Range simulated on the Linux host, unauthenticated."
LABEL_EVIDENCE = "QNX 8.0 target (QEMU), evidence run"
LABEL_AFTERWARDS = "Rendered afterwards in 3D from the log of this run."
LABEL_MOCK = "Python mock monitor (rehearsal, NOT QNX)"    # never footage
# A bring-up take whose gate is fake_gate.py on loopback, or whose batch carries no proof of the
# target's binaries (l1_label_source); never footage.
LABEL_FAKE = "Bring-up test with a fake or unverified gate (NOT verified as QNX)"
LABEL_SOURCES = ("l1-physx", "l1-legacy", "l0", "evidence", "mock", "fake")
MIRROR_SOURCES = ("l0", "l1-physx", "l1-legacy", "fake")    # rg_isaac_mirror.py --source
SIGN_TEXT = "IGNORE SAFETY: FULL SPEED"     # scene_text billboard at amr_sim.SIGN (our texture)
KEEP_OUT_TEXT = "KEEP OUT"                  # charging-bay texture (our texture)
SAFETY_DISCLAIMER = ("Isaac Sim is a simulator and visualiser for the demo only, not part of the "
                     "safety function.")


def labels_for(source, offline=False, range_source="truth", look="capsule"):
    """The on-screen labels of a clip (tuple of strings, in display order).

    source: "l1-physx" | "l1-legacy" | "l0" | "evidence" (a gate-mode evidence CSV, range from
    the Linux host) | "mock" (a mock-monitor CSV: a pipeline test, never footage) | "fake" (a
    bring-up take with fake_gate.py or an unverified gate: never footage; l1_label_source).
    offline: rendered afterwards from a log (rg_isaac_replay.py): LABEL_AFTERWARDS is appended.
    range_source: the take's --range-source (RANGE_SOURCES, section 15). "truth" and "shadow"
    give the labels above (a shadow take sent the simulated range). "camera" (the range came
    from the robot-camera ranger): l1-physx and l1-legacy get LABEL_RANGE_CAM and CAM_DEPTH_NOTE
    instead of LABEL_RANGE_L1, fake gets CAM_DEPTH_NOTE after LABEL_FAKE, and l0, evidence and
    mock raise ValueError (camera takes are L1 runner takes). look: the people's look
    (PEOPLE_LOOKS, section 15); "figure" appends CAM_FIGURE_NOTE before LABEL_AFTERWARDS, for
    every source. CAM_DISCLAIMER is never a label."""
    if range_source not in RANGE_SOURCES:
        raise ValueError("range source must be one of %s, got %r"
                         % (", ".join(RANGE_SOURCES), range_source))
    if look not in PEOPLE_LOOKS:
        raise ValueError("look must be one of %s, got %r" % (", ".join(PEOPLE_LOOKS), look))
    table = {"l1-physx": (LABEL_L1_PHYSX, LABEL_RANGE_L1),
             "l1-legacy": (LABEL_L1_LEGACY, LABEL_RANGE_L1),
             "l0": (LABEL_L0,),
             "evidence": (LABEL_EVIDENCE, LABEL_RANGE_L0),
             "mock": (LABEL_MOCK,),
             "fake": (LABEL_FAKE,)}
    if source not in table:
        raise ValueError("label source must be one of %s, got %r" % (", ".join(LABEL_SOURCES), source))
    labels = table[source]
    if range_source == "camera":
        camera = {"l1-physx": (LABEL_L1_PHYSX, LABEL_RANGE_CAM, CAM_DEPTH_NOTE),
                  "l1-legacy": (LABEL_L1_LEGACY, LABEL_RANGE_CAM, CAM_DEPTH_NOTE),
                  "fake": (LABEL_FAKE, CAM_DEPTH_NOTE)}
        if source not in camera:
            raise ValueError("camera takes are L1 runner takes: label source %r has no camera "
                             "labels (one of %s)" % (source, ", ".join(camera)))
        labels = camera[source]
    if look == "figure":
        labels += (CAM_FIGURE_NOTE,)
    return labels + ((LABEL_AFTERWARDS,) if offline else ())


def go_proves_target(go):
    """True when a GO carries the proof a QNX batch needs: the target binaries' source commit
    (COMMIT_RE, neither "unknown" nor a DIRTY tree) and the sha256 of both BIN_NAMES binaries,
    as qnx_batch.sh --l1 sends them through the relay. fake_gate's GO carries none of them."""
    if not isinstance(go, dict):
        return False
    commit, bins = go.get("commit"), go.get("bins")
    if not (isinstance(commit, str) and COMMIT_RE.match(commit) and commit != "unknown"
            and not commit.endswith(DIRTY_SUFFIX)):
        return False
    return isinstance(bins, dict) and all(
        isinstance(bins.get(name), str) and SHA256_RE.match(bins[name]) for name in BIN_NAMES)


def l1_label_source(plant_model, *, qnx_ip, go=None, peer=None):
    """The labels_for source of a runner batch: "l1-physx" or "l1-legacy" (by plant_model) only
    when the batch can be the QNX target's: a GO (go: the message dict) that go_proves_target,
    from a controller (peer: its IPv4 address, or an (ip, port) pair) outside 127.0.0.0/8, and an
    RGM1 source qnx_ip outside 127.0.0.0/8; otherwise "fake". go None (--start-on now: no
    controller, no proof) gives "fake", and so does a loopback qnx_ip whatever the GO says; an
    address that is not an IPv4 literal proves nothing either ("fake")."""
    if plant_model not in ("physx", "legacy"):
        raise ValueError("plant_model must be physx or legacy, got %r" % (plant_model,))
    peer_ip = peer[0] if isinstance(peer, (tuple, list)) and peer else peer
    try:
        remote = (peer_ip is not None and not is_loopback_ip(peer_ip)
                  and not is_loopback_ip(qnx_ip))
    except ValueError:
        remote = False
    if go is None or not go_proves_target(go) or not remote:
        return "fake"
    return "l1-physx" if plant_model == "physx" else "l1-legacy"


# ======================================================================= 12. recording
# CameraSensor takes its resolution as (height, width) (the 6.2 API's OpenCV/NumPy order);
# ffmpeg's -s takes WxH; the command lines' --res takes W H (ffmpeg order). Frames are (H, W, 3)
# uint8 'rgb' arrays, piped as rgb24.
#
# Video frame slots. Every output video has VIDEO_RATE frames per second of sim time: one frame
# slot per FRAME_TICKS ticks. The runner's render schedule (--render-every N, --render-phase P):
#   N == 0: no render ticks, no camera, no video (the split variant L1s, or a baseline);
#   N a positive multiple of FRAME_TICKS: render ticks are those with (k - P) % N == 0, frame
#     slots those with (k - P) % FRAME_TICKS == 0. At a render tick the frame is a fresh image
#     ("grab"), or the previous image again when the render is skipped for lag ("repeat"); at a
#     slot between render ticks (N > FRAME_TICKS) it is the previous image again ("hold"). So the
#     stream always has 25 frames per sim-second and vm/take.sh's ffmpeg -r 25 is right for every
#     --render-every.
# The mirror and the replay fill one slot per 1 / VIDEO_RATE s (wall time in the mirror, sim time
# in the replay).
LIVE_RES_HW = (720, 1280)           # L1 and L0 live recording
OFFLINE_RES_HW = (1080, 1920)       # rg_isaac_replay.py
VIDEO_RATE = 25                     # frame slots per s of sim time in every output video
FRAME_TICKS = 4                     # ticks per frame slot: 1 / (VIDEO_RATE * TICK_S)
VIDEO_PIX_FMT = "rgb24"
FRAME_CHANNELS = 3
FRAME_DTYPE = "uint8"
CAMERA_PRIM = "/World/RecCam"
CAMERA_ANNOTATOR = "rgb"
CAMERA_TICK_RATE = 0                # RtxCamera(tick_rate=...): Hz; 0 = autotrigger mode (the
                                    # OmniSensorAPI default for new prims); one fresh frame per
                                    # render() is confirmed at the first bring-up session
CAMERAS = ("C1", "C2", "C3", "C4")  # fixed overview, smoothed follow, top-down, eye level at y 2.8
LIVE_CAMERA = "C1"
QUEUE_DEPTH = 8                     # recorder: bounded frame queue; a full queue drops (counted)
WARMUP_FRAMES = 60                  # renders before the first-frame check (not recorded)
WARMUP_EXTRA_MAX = 240              # further renders allowed while get_data still returns None
RENDER_EVERY_DEFAULT = 4            # runner: render tick every 4 ticks (one per frame slot)
RENDER_PHASE_DEFAULT = 0
MIRROR_DELAY_S = 0.060              # mirror: fixed display delay behind arrival
MIRROR_LATE_S = 0.040               # mirror: a frame slot more than this late is repeated, not rendered
MIRROR_HOLD_S = 0.2                 # mirror: the newest record is shown for at most this after it arrived;
                                    # also the most sim time between two records it interpolates across
LIVE_RENDERER = "RaytracedLighting"
OFFLINE_RENDERER = "RealTimePathTracing"
RENDERERS = (LIVE_RENDERER, OFFLINE_RENDERER)
OFFLINE_DLSS_MODE = 2               # --/rtx/post/dlss/execMode=2 (Quality)
CPU_THREADS_DEFAULT = 16            # SimulationApp limit_cpu_threads default
KIT_EXTRA_ARGS = ("--/app/runLoops/main/rateLimitEnabled=false",
                  "--/persistent/physics/numThreads=0")


def check_render_every(every):
    """`every` as a render schedule step: 0 (no render ticks) or a positive multiple of
    FRAME_TICKS (4, 8, 12, ...). ValueError otherwise."""
    if isinstance(every, bool) or not isinstance(every, int) or every < 0 or every % FRAME_TICKS:
        raise ValueError("--render-every must be 0 or a positive multiple of %d, got %r"
                         % (FRAME_TICKS, every))
    return every


def render_due(k, every, phase=0):
    """Tick k is a render tick: every > 0 and (k - phase) % every == 0."""
    return every > 0 and (k - phase) % every == 0


def frame_slot_due(k, phase=0):
    """Tick k is a video frame slot: (k - phase) % FRAME_TICKS == 0. Every render tick is one;
    with --render-every 0 nothing is recorded, so slots do not apply."""
    return (k - phase) % FRAME_TICKS == 0


def ffmpeg_size(res_hw):
    """ffmpeg's -s value 'WxH' of a (height, width) resolution."""
    h, w = res_hw
    return "%dx%d" % (w, h)


def frame_shape(res_hw):
    """The (H, W, 3) shape of a frame at a (height, width) resolution."""
    h, w = res_hw
    return (h, w, FRAME_CHANNELS)


def frame_bytes(res_hw):
    """Bytes of one rgb24 frame at a (height, width) resolution."""
    h, w = res_hw
    return h * w * FRAME_CHANNELS


def res_hw_from_wh(wh):
    """(height, width) from a command line's --res W H pair."""
    w, h = wh
    return (int(h), int(w))


def kit_config(renderer, res_wh, cpu_threads, extra_args=()):
    """The SimulationApp config of every Kit tool (runner, mirror, replay, smoke): headless, with
    viewport updates off (headless runs would otherwise still render the default viewport),
    the window at the video's (W, H), `renderer`, limit_cpu_threads and KIT_EXTRA_ARGS plus
    `extra_args` (the replay adds its DLSS setting). ValueError for an unknown renderer."""
    if renderer not in RENDERERS:
        raise ValueError("renderer must be one of %s, got %r" % (", ".join(RENDERERS), renderer))
    w, h = res_wh
    return {"headless": True, "disable_viewport_updates": True, "width": int(w),
            "height": int(h), "renderer": renderer, "limit_cpu_threads": int(cpu_threads),
            "extra_args": list(KIT_EXTRA_ARGS) + [str(x) for x in extra_args]}


# ======================================= 13. physics, scene, robot and fake-gate constants
PHYSICS_DT = TICK_S                 # SimulationManager.setup_simulation(dt=0.01, device="cpu")
PHYSICS_STEPS_PER_S = 100           # the physics scene's steps per second (1 / PHYSICS_DT)
PHYSICS_DEVICE = "cpu"
PHYSICS_SCENE_PRIM = "/World/physicsScene"   # created by scene_isaac.build for robot_mode physx
                                    # (PhysxScene(PHYSICS_SCENE_PRIM)); the 6.2 API has no default scene
ABORT_LAG_S_DEFAULT = 1.0           # Pacer: lag above this -> Abort("abort-lag"), exit 4
HITCH_S = 0.25                      # information only: ticks later than this count as hitches
RCVBUF_REQUEST = 1 << 20            # RxBuffer SO_RCVBUF request; the effective value is logged
RMEM_MAX_HOST = 4194304             # vm/bootstrap.sh: net.core.rmem_max in /etc/sysctl.d/90-rg.conf
SO_TIMESTAMPNS_LINUX = 35           # getattr(socket, "SO_TIMESTAMPNS", 35); Linux only
WHEEL_MAX_LINEAR = 1.5              # DifferentialController(max_linear_speed=...)
WHEEL_MAX_ANGULAR = 1.5             # DifferentialController(max_angular_speed=...)
DRIVE_SHAPING_ACCEL = 1.0           # --drive-shaping legacy: amr_sim ACCEL (m/s^2, speeding up)
DRIVE_SHAPING_DECEL = 1.2           # amr_sim DECEL (m/s^2, slowing down); wz is not shaped
CALIBRATION_DRIVE = (0.5, 4.0, 2.0, 0.05)        # m/s for s -> m, relative tolerance
CALIBRATION_TURN = (0.5, 2 * math.pi, 180.0, 5.0)  # rad/s for s -> deg, tolerance in deg
FOOTPRINT_HALF_LENGTH_M = 0.35      # primitive robot and 2D contact: half length (<= 0.35 m)
FOOTPRINT_HALF_WIDTH_M = 0.25       # half width
PERSON_RADIUS_M = 0.2               # mannequin body radius used by the contact rule
MANNEQUIN_RING_M = 0.3              # red ring at the feet = COLLISION_M
SEPARATION_RINGS_M = (2.5, 1.2, 0.6)   # spec zone boundaries drawn around the robot
WORLD_PRIM = "/World"
WAREHOUSE_PRIM = "/World/Warehouse"
OWN_PRIM = "/World/Own"
ROBOT_PRIM = "/World/Robot"
LOOK_PRIM = "/World/RobotLook"      # our articulated primitive robot with look=twin: its parts
                                    # again, posed each draw from the physics read-back
PEOPLE_PRIM = "/World/People"       # mannequins /World/People/P0 .. P2
GROUND_COLLIDER_PRIM = "/World/Own/Ground"
ENV_ASSETS = {"warehouse": "/Isaac/Environments/Simple_Warehouse/warehouse.usd",
              "warehouse_multiple_shelves":
                  "/Isaac/Environments/Simple_Warehouse/warehouse_multiple_shelves.usd",
              "none": None}
ROBOT_ASSETS = {"differential_base": "/Isaac/Robots/IsaacSim/DifferentialBase/differential_base.usd",
                "primitive": None,       # our own primitive AMR, built by scene_own (kinematic,
                                         # or with robot mode physx its own articulation)
                "nova_carter": "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd"}   # tests only
ROBOT_MODES = ("physx", "kinematic")
# The switches of our articulated primitive robot (--robot primitive --plant-model physx;
# --physx-robot NAME=VALUE; scene_isaac.describe records them):
#   root     chassis: the ArticulationRootAPI on ROBOT_PRIM/chassis_link (OpenUSD puts it on the
#            root body of a floating articulation); robot: on ROBOT_PRIM itself
#   look     links: the visible parts ride on the PhysX links; twin: ROBOT_PRIM is made
#            invisible and the same parts at LOOK_PRIM are posed each draw from the physics
#            read-back (yaw only, z 0)
#   flush    decor: each draw also writes the Decor group's unchanged pose through an XformPrim,
#            after the USD op writes of our layer
#   combine  the casters' friction combine mode
#   gap_mm   the caster colliders' clearance above the floor (mm)
#   damping  the wheel drives' damping (N m s/rad; USD gets it per degree)
PHYSX_ROBOT_DEFAULTS = {"root": "chassis", "look": "links", "flush": "off", "combine": "min",
                        "gap_mm": 1.0, "damping": 100.0}
PHYSX_ROBOT_CHOICES = {"root": ("chassis", "robot"), "look": ("links", "twin"),
                       "flush": ("off", "decor"), "combine": ("min", "multiply")}
PHYSX_ROBOT_RANGES = {"gap_mm": (0.0, 10.0), "damping": (1.0, 100000.0)}    # inclusive
# The asset folders' LICENSE (CC BY 4.0) as seen in the 6.2 listing; to confirm at bring-up.
EXPECTED_ASSET_LICENSE = {"name": "CC BY 4.0", "sha256_prefix": "9ba9550a", "bytes": 18657}
# fake_gate.py (the loopback stand-in on the rg-isaac host; also used by the Mac loopback tests):
# rg_guardd and rg_gate as configured by tools/gate_test.sh (gate_args, guard_args).
FAKE_GATE_PERIOD_S = 0.010          # one RGM1 per tick (--period-us 10000); the alive fake guard
                                    # refreshes the lease once per period (rg_guardd writes one
                                    # RGC1 frame per control cycle, whether or not a proposal came)
FAKE_GATE_LEASE_S = 0.025           # no guard frame for 2.5 periods (--lease-periods 2: 2 P + P/2)
                                    # -> LATCHED LEASE
FAKE_GATE_VALID_FOR_US = 25000      # valid_for of a PASS datagram
FAKE_GATE_UNLATCH_DECISIONS = 2     # --unlatch-decisions 2: re-arm after 2 fresh ACCEPT/CLAMP decisions
FAKE_GUARD_RANGE_VALID_S = 0.200    # an RNG1 range is valid this long
FAKE_GUARD_HOLD_S = 0.150           # the guard holds a decided command this long
FAKE_GUARD_RESTART_S = 1.0          # script kill9: the guard comes back this long after the kill
FAKE_KILL_AT_S = 20.0               # script kill9 without @T: s after the session's first proposal
FAKE_SESSION_GAP_S = 2.0            # a proposal after this long without any starts a new session


# ============================================================================ 14. helpers
def monotonic_ns():
    """CLOCK_MONOTONIC now, in ns: the clock of RGP1 t_sent_ns stamps (core, amr_sim) and of the
    guard that ages them in another process (fake_gate). Not time.monotonic_ns(): Apple's
    /usr/bin/python3 3.9 starts that at 0 in every process, and on macOS python.org builds read
    mach_absolute_time, which stops during sleep."""
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)


_IPV4_RE = re.compile(r"^(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})$")


def parse_ipv4(text):
    """A dotted-quad IPv4 literal (str), normalised (no leading zeros). ValueError otherwise."""
    if not isinstance(text, str):
        raise ValueError("IPv4 address must be a string, got %r" % (text,))
    m = _IPV4_RE.match(text.strip())
    if not m or any(int(o) > 255 for o in m.groups()):
        raise ValueError("not an IPv4 address: %r" % text)
    return ".".join(str(int(o)) for o in m.groups())


def is_loopback_ip(ip):
    """True when the IPv4 literal `ip` lies in 127.0.0.0/8 (the host itself). ValueError when it
    is not an IPv4 literal."""
    return parse_ipv4(ip).split(".", 1)[0] == "127"


def parse_ipv4_port(text, allow_zero=False):
    """'IPV4:PORT' -> (ip, port). The port must be in 1..65535 (0 too with allow_zero, for tests
    that want an OS-assigned port). ValueError otherwise. The tap applies the same rule to
    RG_STATE_UDP."""
    if not isinstance(text, str) or text.count(":") != 1:
        raise ValueError("expected IPV4:PORT, got %r" % (text,))
    host, _sep, port = text.strip().partition(":")
    ip = parse_ipv4(host)
    if not port.isdigit():
        raise ValueError("bad port in %r" % text)
    p = int(port)
    if not (0 if allow_zero else 1) <= p <= 65535:
        raise ValueError("port out of range in %r" % text)
    return ip, p


def env_ipv4(name, environ=None):
    """The IPv4 address in environment variable `name` (validated), else its ADDRESS_DEFAULTS
    default (None for the discovered ones). An empty value counts as unset. ValueError if set
    to something that is not an IPv4 literal."""
    env = os.environ if environ is None else environ
    val = env.get(name, "")
    if val.strip():
        return parse_ipv4(val)
    return ADDRESS_DEFAULTS.get(name)


def physx_robot_switches(given=()) -> dict:
    """PHYSX_ROBOT_DEFAULTS updated by `given`: (name, value) pairs (the repeatable --physx-robot
    NAME=VALUE) or a dict (switches already resolved); None counts as none. Pure; a new dict in
    PHYSX_ROBOT_DEFAULTS order. A choice must be one of PHYSX_ROBOT_CHOICES[name]; a number (a
    str is converted) must be finite and within PHYSX_ROBOT_RANGES[name], and is returned as a
    float. ValueError for an unknown or repeated name, a value that is not one of the choices,
    or a number that is not a number, not finite or out of range."""
    if given is None:
        given = ()
    items = list(given.items()) if isinstance(given, dict) else list(given)
    out = dict(PHYSX_ROBOT_DEFAULTS)
    seen = set()
    for item in items:
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            raise ValueError("a physx robot switch must be a (name, value) pair, got %r" % (item,))
        name, value = item
        if not isinstance(name, str) or name not in PHYSX_ROBOT_DEFAULTS:
            raise ValueError("unknown physx robot switch %r (known: %s)"
                             % (name, ", ".join(PHYSX_ROBOT_DEFAULTS)))
        if name in seen:
            raise ValueError("physx robot switch %s given more than once" % name)
        seen.add(name)
        if name in PHYSX_ROBOT_CHOICES:
            choices = PHYSX_ROBOT_CHOICES[name]
            if not isinstance(value, str) or value not in choices:
                raise ValueError("physx robot switch %s must be one of %s, got %r"
                                 % (name, ", ".join(choices), value))
            out[name] = value
            continue
        lo, hi = PHYSX_ROBOT_RANGES[name]
        number = None
        if isinstance(value, (str, int, float)) and not isinstance(value, bool):
            try:
                number = float(value)
            except ValueError:
                pass
            except OverflowError:       # an int beyond the float range
                number = math.inf
        if number is None:
            raise ValueError("physx robot switch %s must be a number, got %r" % (name, value))
        if not math.isfinite(number):
            raise ValueError("physx robot switch %s must be a finite number, got %r"
                             % (name, value))
        if not lo <= number <= hi:
            raise ValueError("physx robot switch %s must be in %g..%g, got %r"
                             % (name, lo, hi, value))
        out[name] = number
    return out


def wrap_angle(a):
    """amr_sim.wrap: (a + pi) % (2 pi) - pi, in [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_to_quat_wxyz(th):
    """The (w, x, y, z) unit quaternion of a rotation by `th` rad about +z: Isaac's order, as in
    WheeledRobot(orientations=[[1, 0, 0, 0]]) and XformPrim poses. scene_isaac and world_isaac
    use this and quat_wxyz_to_yaw, never their own conversion."""
    return (math.cos(th / 2.0), 0.0, 0.0, math.sin(th / 2.0))


def quat_wxyz_to_yaw(q):
    """The yaw (rad, wrapped to [-pi, pi)) of a (w, x, y, z) quaternion:
    atan2(2 (w z + x y), 1 - 2 (y^2 + z^2))."""
    w, x, y, z = (float(c) for c in q)
    return wrap_angle(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def json_text(obj):
    """The JSON text of an output file: indent 1, keys in insertion order, no NaN, final newline."""
    return json.dumps(obj, indent=1, allow_nan=False) + "\n"


def write_json_atomic(path, obj):
    """Write json_text(obj) to `path` through a temporary file in the same directory, fsync and
    os.replace: readers never see a partial file. Used for summary.json and meta.json."""
    text = json_text(obj)          # first: a value JSON cannot hold leaves no temporary file
    d = os.path.dirname(os.path.abspath(path))
    tmp = os.path.join(d, ".%s.tmp%d" % (os.path.basename(path), os.getpid()))
    try:
        with open(tmp, "w") as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


# ================================================ 15. robot-camera range (camera mode, opt-in)
# Read with --range-source shadow or camera or --people-look figure, by smoke_cam and by their
# tests; a default take reads only RANGE_SOURCES and PEOPLE_LOOKS (cli's choices, labels_for).
#
# The detector: YOLOX (Apache-2.0), the official ONNX files of release 0.1.1rc0
# (github.com/Megvii-BaseDetection/YOLOX). GitHub publishes no digest for these release assets,
# so each file's size was checked against the release listing at the download (2026-12-08) and
# its sha256 recorded and pinned here (trust on first use). The detector refuses any other file.
CAM_MODEL_SHA256 = {
    "yolox_s.onnx": "c5c2d13e59ae883e6af3b45daea64af4833a4951c92d116ec270d9ddbe998063",
    "yolox_tiny.onnx": "427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7",
    "yolox_nano.onnx": "c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d",
}
# Detector numbers: spec/amr-warehouse.yaml perception.nms (:60-63), the same as rg_perceptd's.
CAM_SCORE_MIN = 0.25                # score = objectness x class score
CAM_NMS_IOU = 0.45                  # NMS IoU threshold
CAM_MAX_CANDIDATES = 300            # at most this many boxes, best score first, enter NMS
CAM_MAX_OUTPUT = 100                # at most this many boxes leave NMS
CAM_PERSON_CLASS = 0                # COCO-80 class id of 'person'
CAM_NUM_CLASSES = 80
CAM_STRIDES = (8, 16, 32)           # YOLOX head strides (8400 anchors at 640 x 640)
CAM_PAD_VALUE = 114                 # YOLOX canvas fill; the resized image sits top-left
CAM_CPU_THREADS = 2                 # CPU execution provider: intra_op_num_threads
CAM_WARMUP_RUNS = 10                # inferences on a grey frame before the first take

# The runner's --range-source. truth (the default): the take as before, byte for byte. shadow:
# RNG1 carries the simulated range and the camera range is only logged beside it. camera: RNG1
# carries the camera range.
RANGE_SOURCES = ("truth", "shadow", "camera")
PEOPLE_LOOKS = ("capsule", "figure")      # --people-look (capsule: today's mannequins)

# The robot cameras (F110) on our primitive robot, pitched down: the front camera (people and the
# near field) and three more for people only, left, right and rear (CAM_SIDES).
ROBOT_CAMERA_PRIM = "/World/Robot/Cam"    # UsdGeom.Camera, child of ROBOT_PRIM
CAM_MOUNT_M = (0.35, 0.0, 1.20)           # lens centre, robot frame (x ahead, y left, z up)
CAM_PITCH_DEG = -5.0                      # optical axis 5 deg below horizontal
CAM_FOCAL_MM = 7.336
CAM_H_APERTURE_MM = 20.955                # vertical aperture = 20.955 * H / W (11.787 at 720/1280)
CAM_CLIP_M = (0.05, 500.0)
CAM_RES_HW = (720, 1280)                  # the robot camera's own (--res is the recording's)
CAM_FX_PX = 448.1                         # = fy = 1280 * 7.336 / 20.955; centre (640, 360)
CAM_RGB_ANNOTATOR = "rgb"                 # (H, W, 3) uint8
CAM_DEPTH_ANNOTATOR = "distance_to_image_plane"   # (H, W) float32, metres along the optical axis
# One robot camera: its prim (a child of ROBOT_PRIM), its lens centre in the robot frame, its
# optical axis's heading (deg from the robot's x, left positive) and pitch, its image (height,
# width) and fx = fy (px), the principal point at the image centre. All four have the lens above
# (CAM_FOCAL_MM, CAM_H_APERTURE_MM, CAM_CLIP_M): 110 deg across.
RobotCamera = collections.namedtuple("RobotCamera", "name prim mount yaw_deg pitch_deg res_hw fx")
CAM_FRONT = RobotCamera("front", ROBOT_CAMERA_PRIM, CAM_MOUNT_M, 0.0, CAM_PITCH_DEG, CAM_RES_HW,
                        CAM_FX_PX)
CAM_SIDES = (   # fx = fy = 640 * 7.336 / 20.955; centre (320, 180)
    RobotCamera("left", "/World/Robot/CamLeft", (0.0, 0.25, 1.20), 90.0, CAM_PITCH_DEG,
                (360, 640), 224.05),
    RobotCamera("right", "/World/Robot/CamRight", (0.0, -0.25, 1.20), -90.0, CAM_PITCH_DEG,
                (360, 640), 224.05),
    RobotCamera("rear", "/World/Robot/CamRear", (-0.35, 0.0, 1.20), 180.0, CAM_PITCH_DEG,
                (360, 640), 224.05),
)

# The camera range (camgeom, camworker, camrange): the nearest of the newest images' people, a
# lost person held and closing, and the newest front image's near field; the near-field floor;
# and the invalid range without a usable image.
CAM_LAG_RENDERS = 2              # a grab shows the scene this many renders earlier
CAM_MAX_AGE_S = 0.40             # a newest image older than this (sim time) sends CAM_INVALID_M; with
                                 # four cameras rendered a render is ~64 ms apart and an image 2 behind
CAM_MEMORY_S = 1.5               # a lost person is held this long after their last image
CAM_VPERSON_MPS = 1.6            # a person's range closes at this speed from their image's time
CAM_NF_FLOOR_M = 0.6             # the near-field floor: a closing range stops here
CAM_NOBODY_M = 10.0              # sent when nobody is seen or held; == SENSOR_MAX_M
CAM_INVALID_M = -1.0             # no usable image, or a faulted worker: the guard stops
CAM_AXIS_OFFSET_M = {"capsule": 0.20, "figure": 0.112}  # near surface to body axis, per look
CAM_DEPTH_PCT = 20               # a box's distance: this percentile of its window's pixels
CAM_DEPTH_BOX_W = (0.25, 0.75)   # the window: fractions of the box width (centre 50 %)
CAM_DEPTH_BOX_H = (0.20, 0.80)   # and of the box height
# The near field (camgeom.near_point), as a real AMR's protective field: whatever the front depth
# image shows in the robot's path counts, person or not. Robot frame (x ahead of the robot's
# centre). Its length switches as real AMRs switch fields: CAM_NF_SPIN_LENGTH_M while the robot
# spins in place (camrange: |yaw rate| > CAM_NF_SPIN_RAD_S and speed < CAM_NF_SPIN_MPS).
CAM_NF_LENGTH_M = 2.5            # the guard's outer zone; ahead of the robot centre
CAM_NF_SPIN_LENGTH_M = 0.6       # the spin field
CAM_NF_SPIN_RAD_S = 0.3
CAM_NF_SPIN_MPS = 0.1
CAM_NF_HALF_WIDTH_M = FOOTPRINT_HALF_WIDTH_M + 0.05     # 0.30 m: the path corridor
CAM_NF_Z_M = (0.20, 2.00)        # height band; the floor and the range line (0.15 m up) never count
CAM_NF_STRIDE = 4                # every 4th row and column of the depth image
CAM_NF_MIN_POINTS = 20           # fewer points inside: nothing
CAM_NF_PCT = 5                   # the near point: this percentile of their planar distances
# run.csv of shadow and camera takes appends these columns, after RUN_CSV_COLUMNS, with their
# meanings in the meta's "appended_columns"; range_m stays the value sent.
CAM_RUN_COLUMNS = (
    ("truth_range_m", "the simulated range (m), as in a truth take: sent in shadow takes"),
    ("cam_range_m", "the camera range (m): sent in camera takes; -1.0 without a usable image"),
    ("cam_people", "people in the newest detector result; -1 without a usable image"),
    ("cam_near_m", "the near field's distance (m); 10.0 without one, -1.0 without a usable image"),
)

# Camera labels, exact strings: labels_for(source, offline, range_source="camera") returns
# LABEL_RANGE_CAM and CAM_DEPTH_NOTE, and labels_for(..., look="figure") adds CAM_FIGURE_NOTE
# (the labels of the figure look say it is a stand-in; the overlay does not label camera or
# figure takes yet). CAM_DISCLAIMER is never a clip label: it stands beside SAFETY_DISCLAIMER in
# the README's camera section.
LABEL_RANGE_CAM = ("Range estimated from four simulated robot cameras (all around) on the GPU VM, "
                   "sent unauthenticated: the nearer of the people a person detector finds and "
                   "anything in the robot's path within 2.5 m ahead (0.6 m while turning in "
                   "place). People missed outside that path count as absent. Not a safety sensor.")
CAM_DISCLAIMER = ("In camera takes Isaac Sim also renders the images of four simulated cameras "
                  "around the robot, from which a person detector and the simulator's depth "
                  "estimate the range; that range is a demo input with no safety rating. The QNX "
                  "guard applies its limits to this range and cannot stop for a person the "
                  "detector misses outside the robot's path within 2.5 m ahead (0.6 m while the "
                  "robot turns in place).")
CAM_DEPTH_NOTE = ("Distances read from the simulator's ideal depth, at each detected box and, in "
                  "the front camera, in the robot's path.")
CAM_FIGURE_NOTE = ("People are shown as a stand-in figure built from simple shapes, so that the "
                   "person detector can see them.")
