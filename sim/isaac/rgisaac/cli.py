"""Command lines of every sim/isaac Python tool (build group F1; the flag TABLES are contract).

Every tool parses its whole command line before Kit starts, so --help and argument errors are
instant and never cost a Kit launch. The runner takes amr_sim's gate-mode flags (same names) plus
the Isaac flags; the mirror, the replay, the relay, fake_gate, smoke_g1, the overlay, the
overlap scan and smoke_cam (the opt-in robot-camera range's check) have their own tables below.

Runs: everywhere; every parse_* runs before SimulationApp. Mac-testable: yes (tests/test_cli.py).
Imports: the standard library and `from . import wire`; rg_bridge only inside parse() (for
rg_bridge.plant_timeout_ms). Never an Isaac module.

The tables below are the final flag sets, names, defaults and choices. F1 implements
build_parser() from them (argparse, prog = PROGS[tool], description = the entry script's
docstring) and the parse_* functions with the cross-flag checks their docstrings list. Errors go
through parser.error() (exit wire.EXIT_USAGE = 2). Adding or changing a flag is a contract change.

Flag fields:
  opts     option strings; a name without a leading '-' is a positional argument
  dest     attribute name in the namespace
  kind     "str" | "int" | "float" | "bool" (store_true) | "ipv4" (wire.parse_ipv4) |
           "hostport" (wire.parse_ipv4_port -> (ip, port)) | "path" | "scenario" (a name or
           "all") | "scenario_list" (wire.scenarios_from_arg -> list) | "list" (comma list -> list
           of str; choices apply to each element; "all" -> every choice but "all") |
           "kv" (NAME=VALUE, repeatable -> list of (name, value)) | "res" (W H -> (W, H) ints)
  default  the value when absent (string defaults of typed kinds are converted like input)
  choices  allowed values, or None
  nargs    argparse nargs, or None
  metavar  argparse metavar, or None
  required True: must be given -- unless `env` names an environment variable that is set and
           non-empty, which then supplies the value (the relay's addresses)
  env      environment variable whose non-empty value replaces `default`, or None
  help     one line for --help (an argparse %-format string: '%%' is a literal percent sign)

Beyond the parse_* docstrings, every parser also: refuses abbreviated options (allow_abbrev
False: only the full flag names of the tables are accepted); refuses non-finite numbers and empty
paths at the type level; refuses an output path of any kind (--outdir, --json-out, --video of the
runner, mirror and replay, --jsonl, --pid-file, the overlay's --out) under the tree's results/;
names the environment variable when its value cannot be used (exit 2). Regular-expression checks
match the whole value (re.fullmatch). Setup problems found while parsing (rg_bridge not importable,
the safety spec unreadable) exit wire.EXIT_SETUP with a message instead of a traceback. The
overlap scan's parser shows the home directory as ~ in every error message, argparse's own
included (mask_home).
"""
from __future__ import annotations

import argparse
import ast
import collections
import functools
import json
import math
import os
import re
import sys

from . import wire

Flag = collections.namedtuple("Flag", "opts dest kind default choices nargs metavar required env help")


def _f(opts, dest, kind, default=None, *, choices=None, nargs=None, metavar=None, required=False,
       env=None, help=""):
    return Flag(tuple(opts), dest, kind, default, None if choices is None else tuple(choices),
                nargs, metavar, required, env, help)


KINDS = ("str", "int", "float", "bool", "ipv4", "hostport", "path", "scenario", "scenario_list",
         "list", "kv", "res")
ROBOT_CHOICES = tuple(wire.ROBOT_ASSETS)          # differential_base, primitive, nova_carter
ENV_CHOICES = tuple(wire.ENV_ASSETS)              # warehouse, warehouse_multiple_shelves, none
SMOKE_CHECKS = ("robot", "occupancy", "camera", "stepping", "physics", "kinematic",
                "calibration", "signals", "timing", "sockets", "deps")

# --------------------------------------------------------------- rg_isaac_run.py (L1 runner)
RUN_FLAGS = (
    # amr_sim's gate flags (same names; sim5 passes these to amr_sim)
    _f(("--actuation",), "actuation", "str", "gate", choices=("gate",),
       help="accepted for amr_sim compatibility: the runner is always driven by RGM1"),
    _f(("--qnx-ip",), "qnx_ip", "ipv4", None, required=True, metavar="IPV4",
       help="proposal destination and the ONLY accepted RGM1 source (L1: RG_HOST_VPC_IP; "
            "loopback: 127.0.0.1)"),
    _f(("--realtime",), "realtime", "bool", False,
       help="accepted for amr_sim compatibility and ignored: ticks follow an absolute 10 ms grid"),
    _f(("--motion",), "motion", "str", "legacy", choices=("legacy",),
       help="planner and people model: amr_sim's legacy model (tuned is not supported)"),
    _f(("--seed",), "seed", "int", wire.DEFAULT_SEED, help="world seed of every take (a GO overrides it)"),
    _f(("--duration",), "duration", "float", wire.DEFAULT_TAKE_S,
       help="s per take, a whole number of 0.1 s steps (a GO overrides it)"),
    _f(("--scenario",), "scenario", "scenario", "none", choices=wire.SCENARIOS + (wire.SCENARIO_ALL,),
       help="scenario of --start-on now (all = five takes); a GO carries its own list"),
    _f(("--proposal-port",), "proposal_port", "int", wire.PORT_PROPOSAL),
    _f(("--decision-port",), "decision_port", "int", wire.PORT_DECISION),
    _f(("--motor-port",), "motor_port", "int", wire.PORT_MOTOR),
    _f(("--plant-timeout-ms",), "plant_timeout_ms", "float", None,
       help="simulated drive's stream timeout (default: the spec's timing.watchdog_timeout_ms; "
            "may only be shortened)"),
    # Isaac flags
    _f(("--world",), "world", "str", "isaac", choices=("isaac", "2d"),
       help="isaac: Kit scene; 2d: plain python3, no Kit, no camera"),
    _f(("--plant-model",), "plant_model", "str", None, choices=("physx", "legacy"),
       help="physx articulation or amr_sim's 2D model (default: physx with --world isaac, "
            "legacy with --world 2d or --robot primitive)"),
    _f(("--drive-shaping",), "drive_shaping", "str", "legacy", choices=("legacy", "none"),
       help="physx: v follows the plant command within amr_sim's legacy accel/decel limits"),
    _f(("--robot",), "robot", "str", "differential_base", choices=ROBOT_CHOICES),
    _f(("--physx-robot",), "physx_robot", "kv", None, metavar="NAME=VALUE",
       help="our articulated primitive robot (--robot primitive --plant-model physx): repeatable "
            "NAME=VALUE, the names and values of wire.PHYSX_ROBOT_DEFAULTS"),
    _f(("--env",), "env", "str", "warehouse", choices=ENV_CHOICES),
    _f(("--render-every",), "render_every", "int", wire.RENDER_EVERY_DEFAULT,
       help="render tick every N ticks: 0 (no renders, no camera, no video) or a multiple of 4 "
            "(one video frame per 4 ticks; 8 shows each image for two frames)"),
    _f(("--render-phase",), "render_phase", "int", wire.RENDER_PHASE_DEFAULT,
       help="render ticks are those with (k - phase) %% every == 0"),
    _f(("--res",), "res", "res", (wire.LIVE_RES_HW[1], wire.LIVE_RES_HW[0]), nargs=2,
       metavar=("W", "H"), help="video width and height (ffmpeg order; the camera gets (H, W))"),
    _f(("--renderer",), "renderer", "str", wire.LIVE_RENDERER, choices=wire.RENDERERS),
    _f(("--cpu-threads",), "cpu_threads", "int", wire.CPU_THREADS_DEFAULT,
       help="SimulationApp limit_cpu_threads"),
    _f(("--video",), "video", "path", None, metavar="FIFO",
       help="rgb24 frames to this FIFO (vm/take.sh starts ffmpeg on it first); without it the "
            "camera still renders and grabs, and the frames are discarded"),
    _f(("--outdir",), "outdir", "path", None, required=True, metavar="DIR",
       help="the take directory: meta.json, tool.pid, status.log, summary.json, batchNN/ "
            "(never under results/)"),
    _f(("--json-out",), "json_out", "path", None, metavar="PATH",
       help="the summary list (default: <outdir>/summary.json); never stdout"),
    _f(("--serve",), "serve", "bool", False,
       help="long-lived: one batch per GO until a signal or a fatal DONE"),
    _f(("--start-on",), "start_on", "str", "go", choices=("go", "now"),
       help="go: wait for GO on --control-port; now: one batch at once, no control messages"),
    _f(("--control-port",), "control_port", "int", wire.PORT_CONTROL,
       help="GO/ACK/DONE port with --start-on go (with --start-on now an OS-assigned "
            "127.0.0.1 port is bound instead, never this one)"),
    _f(("--abort-lag-s",), "abort_lag_s", "float", wire.ABORT_LAG_S_DEFAULT,
       help="abort the batch (exit 4) when a tick starts this late"),
    _f(("--camera",), "camera", "str", wire.LIVE_CAMERA, choices=wire.CAMERAS,
       help="the one live camera (C1 overview, C2 follow, C3 top-down, C4 eye level)"),
    _f(("--state-udp",), "state_udp", "hostport", None, metavar="IPV4:PORT",
       help="split variant L1s: one RGS1 record per substep to this mirror address "
            "(rg_isaac_mirror.py --source l1-physx or l1-legacy); usually with --render-every 0"),
    # the robot-camera range (opt-in; wire section 15); the defaults are the take as before
    _f(("--range-source",), "range_source", "str", "truth", choices=wire.RANGE_SOURCES,
       help="truth: RNG1 carries the simulated range; shadow: the same, with the camera range "
            "logged beside it; camera: RNG1 carries the camera range"),
    _f(("--cam-model",), "cam_model", "path", None, metavar="ONNX",
       help="a pinned YOLOX ONNX file (wire.CAM_MODEL_SHA256); shadow and camera need it"),
    _f(("--cam-ort-dir",), "cam_ort_dir", "path", None, metavar="DIR",
       help="an onnxruntime installed with pip --target, put in front of sys.path before the "
            "lazy import"),
    _f(("--people-look",), "people_look", "str", "capsule", choices=wire.PEOPLE_LOOKS,
       help="capsule: the mannequins; figure: a 1.71 m figure the person detector can see"),
)

# --------------------------------------------------------------- rg_isaac_mirror.py (L0, L1s)
MIRROR_FLAGS = (
    _f(("--state-port",), "state_port", "int", wire.PORT_STATE, help="RGS1 UDP port"),
    _f(("--bind",), "bind", "ipv4", "0.0.0.0", metavar="IPV4"),
    _f(("--source",), "source", "str", "l0", choices=wire.MIRROR_SOURCES,
       help="whose state is mirrored, for the labels: l0 (amr_sim's tap), the runner's "
            "--state-udp (l1-physx, l1-legacy), or fake (a loopback bring-up with fake_gate.py)"),
    _f(("--outdir", "--out"), "outdir", "path", None, required=True, metavar="DIR",
       help="the take directory: state50.jsonl, frames.csv, meta.json, tool.pid "
            "(never under results/)"),
    _f(("--video",), "video", "path", None, metavar="FIFO",
       help="rgb24 frames to this FIFO; without it the frames are grabbed and discarded"),
    _f(("--res",), "res", "res", (wire.LIVE_RES_HW[1], wire.LIVE_RES_HW[0]), nargs=2,
       metavar=("W", "H")),
    _f(("--renderer",), "renderer", "str", wire.LIVE_RENDERER, choices=wire.RENDERERS),
    _f(("--cpu-threads",), "cpu_threads", "int", wire.CPU_THREADS_DEFAULT),
    _f(("--robot",), "robot", "str", "differential_base", choices=ROBOT_CHOICES),
    _f(("--env",), "env", "str", "warehouse", choices=ENV_CHOICES),
    _f(("--camera",), "camera", "str", wire.LIVE_CAMERA, choices=wire.CAMERAS),
    _f(("--delay-ms",), "delay_ms", "float", wire.MIRROR_DELAY_S * 1000.0,
       help="fixed display delay behind arrival"),
    _f(("--idle-exit-s",), "idle_exit_s", "float", 0.0,
       help="exit after this long without a record, counted from the last record or, before "
            "the first, from the moment the mirror listens (0: run until a signal)"),
    _f(("--max-seconds",), "max_seconds", "float", 0.0,
       help="backstop counted from the start of the frame-slot loop, after Kit's start and "
            "the warm-up (0: none)"),
)

# --------------------------------------------------------------- rg_isaac_replay.py (F1 offline)
REPLAY_FLAGS = (
    _f(("inputs",), "inputs", "path", None, nargs="+", metavar="INPUT",
       help="gate CSV (runner <scenario>_run.csv, amr_sim sim5_*.csv / kill9.csv / L0 "
            "<scenario>_run.csv), <scenario>_state100.csv or state50.jsonl; rendered in order "
            "(on rg-isaac: /in/<name>/<file>, pushed with vm/push_src.sh --inputs)"),
    _f(("--kind",), "kind", "str", "auto", choices=("auto", "run_csv", "state100", "state50")),
    _f(("--source",), "source", "str", None, required=True, choices=wire.LABEL_SOURCES,
       help="origin of the log, for the labels (l1-physx, l1-legacy, l0, evidence, mock, "
            "fake)"),
    _f(("--outdir", "--out"), "outdir", "path", None, required=True, metavar="DIR"),
    _f(("--video",), "video", "path", None, metavar="FIFO",
       help="rgb24 frames to this FIFO (exactly one of --video and --contact-sheet)"),
    _f(("--res",), "res", "res", (wire.OFFLINE_RES_HW[1], wire.OFFLINE_RES_HW[0]), nargs=2,
       metavar=("W", "H")),
    _f(("--renderer",), "renderer", "str", wire.OFFLINE_RENDERER, choices=wire.RENDERERS),
    _f(("--dlss",), "dlss", "int", wire.OFFLINE_DLSS_MODE, choices=(0, 1, 2, 3),
       help="--/rtx/post/dlss/execMode (2 = Quality)"),
    _f(("--camera",), "camera", "str", wire.LIVE_CAMERA, choices=wire.CAMERAS),
    _f(("--robot",), "robot", "str", "differential_base", choices=ROBOT_CHOICES),
    _f(("--env",), "env", "str", "warehouse", choices=ENV_CHOICES),
    _f(("--cpu-threads",), "cpu_threads", "int", wire.CPU_THREADS_DEFAULT),
    _f(("--t0",), "t0", "float", 0.0, help="first sim time rendered (s)"),
    _f(("--t1",), "t1", "float", None, help="last sim time rendered (s; default: the end)"),
    _f(("--contact-sheet",), "contact_sheet", "bool", False,
       help="stills of every candidate camera pose into <outdir>/contact/ instead of a video"),
    _f(("--poses",), "poses", "path", None, metavar="POSES.json",
       help="the contact sheet's poses: a JSON list of {name, eye, target} "
            "(default: scene_own.contact_poses())"),
)

# --------------------------------------------------------------- rg_udp_relay.py (qnx-dev, L1)
RELAY_FLAGS = (
    _f(("--vpc-ip",), "vpc_ip", "ipv4", None, required=True, env=wire.ENV_HOST_VPC_IP,
       metavar="IPV4", help="qnx-dev's VPC address: socket A :47800 and socket C :47821"),
    _f(("--br-ip",), "br_ip", "ipv4", None, required=True, env=wire.ENV_HOST_BR_IP,
       metavar="IPV4", help="qnx-dev's virbr0 address: socket B :47801"),
    _f(("--isaac-ip",), "isaac_ip", "ipv4", wire.DEFAULT_ISAAC_IP, env=wire.ENV_ISAAC_IP,
       metavar="IPV4", help="rg-isaac: the only accepted source on A and C"),
    _f(("--qnx-ip",), "qnx_ip", "ipv4", wire.DEFAULT_QNX_IP, env=wire.ENV_QNX_IP,
       metavar="IPV4", help="the guest: leg 1 destination, the only accepted source on B"),
    _f(("--go",), "go", "str", None, required=True, metavar="BATCH", help="batch id of the GO"),
    _f(("--scenarios",), "scenarios", "scenario_list", "none", metavar="LIST",
       help="comma list or all"),
    _f(("--duration",), "duration", "float", wire.DEFAULT_TAKE_S,
       help="s per take, a whole number of 0.1 s steps"),
    _f(("--seed",), "seed", "int", wire.DEFAULT_SEED),
    _f(("--commit",), "commit", "str", None, help="COMMIT line 1 of the binaries' source tree"),
    _f(("--sfx",), "sfx", "str", None, help="the batch's SFX on the target"),
    _f(("--bin-sha",), "bin_sha", "kv", None, metavar="NAME=SHA256",
       help="repeatable: rg_gate=<sha256>, rg_guardd=<sha256>"),
    _f(("--max-seconds",), "max_seconds", "float", None,
       help="backstop counted from the ACK (default: wire.relay_max_seconds: RGM1 wait + "
            "takes * (quiet + duration) + 120 s)"),
    _f(("--ack-timeout-s",), "ack_timeout_s", "float", wire.ACK_TIMEOUT_S,
       help="no ACK this long after the first GO: exit 8"),
    _f(("--pid-file",), "pid_file", "path", None),
    _f(("--leg3",), "leg3", "bool", False,
       help="also relay the 12-byte '<fff' datagrams RG_HOST_VPC_IP:47802 -> guest :47802 (off)"),
    _f(("--leg4",), "leg4", "bool", False,
       help="contingency: relay RGM1 RG_HOST_BR_IP:47804 -> rg-isaac :47804 (off)"),
    _f(("--status-every-s",), "status_every_s", "float", wire.RELAY_STATUS_PERIOD_S),
)

# --------------------------------------------------------------- fake_gate.py (loopback stand-in)
FAKE_GATE_FLAGS = (
    _f(("--listen",), "listen", "hostport", "%s:%d" % (wire.LOOPBACK_IP, wire.PORT_PROPOSAL),
       metavar="IPV4:PORT", help="fake guard: RNG1 and RGP1 in"),
    _f(("--plant",), "plant", "hostport", "%s:%d" % (wire.LOOPBACK_IP, wire.PORT_MOTOR),
       metavar="IPV4:PORT", help="fake gate: RGM1 out, one per 10 ms"),
    _f(("--decisions-to",), "decisions_to", "hostport", None, metavar="IPV4:PORT",
       help="RGD1 destination (default: the proposal's source IP, port 47801, as rg_guardd)"),
    _f(("--script",), "script", "str", "steady", metavar="LIST",
       help="comma list of steady | kill9[@T[+R]], one per session (a session starts with the "
            "first proposal after 2 s without any; the last token repeats): the guard is killed "
            "T s after the session's first proposal (default 20) and back R s later (default 1)"),
    _f(("--control",), "control", "hostport", None, metavar="IPV4:PORT",
       help="controller role: GO to this runner control address"),
    _f(("--go",), "go", "str", None, metavar="BATCH", help="batch id prefix (default fg_<UTC>)"),
    _f(("--batches",), "batches", "int", 1, help="GO batches, one after the other"),
    _f(("--scenarios",), "scenarios", "scenario_list", "none", metavar="LIST"),
    _f(("--duration",), "duration", "float", wire.DEFAULT_TAKE_S,
       help="s per take, a whole number of 0.1 s steps"),
    _f(("--seed",), "seed", "int", wire.DEFAULT_SEED),
    _f(("--ack-timeout-s",), "ack_timeout_s", "float", wire.ACK_TIMEOUT_S),
    _f(("--seconds",), "seconds", "float", 1800.0, help="backstop, 0 < S <= 7200"),
    _f(("--jsonl",), "jsonl", "path", None, help="send log (created, never overwritten)"),
    _f(("--epoch",), "epoch", "int", None, help="RGM1 boot_epoch (default: from the clock)"),
)

# --------------------------------------------------------------- smoke_g1.py (bring-up checks)
SMOKE_FLAGS = (
    _f(("--renderer",), "renderer", "str", wire.LIVE_RENDERER, choices=wire.RENDERERS),
    _f(("--outdir", "--out"), "outdir", "path", None, required=True, metavar="DIR",
       help="report.txt, report.json, bench_smoke.json and stills (never under results/)"),
    _f(("--only",), "only", "list", "all", choices=SMOKE_CHECKS + ("all",), metavar="LIST"),
    _f(("--robots",), "robots", "list", ",".join(ROBOT_CHOICES), choices=ROBOT_CHOICES,
       metavar="LIST"),
    _f(("--physx-robot",), "physx_robot", "kv", None, metavar="NAME=VALUE",
       help="our articulated primitive robot (--robot primitive --plant-model physx): repeatable "
            "NAME=VALUE, the names and values of wire.PHYSX_ROBOT_DEFAULTS"),
    _f(("--envs",), "envs", "list", "warehouse,warehouse_multiple_shelves",
       choices=("warehouse", "warehouse_multiple_shelves"), metavar="LIST"),
    _f(("--cpu-threads",), "cpu_threads", "int", wire.CPU_THREADS_DEFAULT),
    _f(("--pump-s",), "pump_s", "float", 180.0,
       help="camera check: pump render() this long, then report whether the timeline still plays"),
)

# --------------------------------------------------------------- overlay (phase P, Mac)
OVERLAY_FLAGS = (
    _f(("csv",), "csv", "path", None, metavar="RUN_CSV", help="the take's run.csv (or amr_sim CSV)"),
    _f(("--video",), "video", "path", None, required=True, metavar="IN.mp4"),
    _f(("--frames",), "frames", "path", None, metavar="frames.csv",
       help="frame -> sim time map (default: 25 frame slots per s from t = 0)"),
    _f(("--segment",), "segment", "str", None, metavar="LABEL",
       help="only the frames of this frames.csv segment (e.g. b01.2.slowdown of a serve-mode "
            "live.mkv); needs --frames"),
    _f(("--source",), "source", "str", None, required=True, choices=wire.LABEL_SOURCES),
    _f(("--offline",), "offline", "bool", False, help="add the 'rendered afterwards' label"),
    _f(("--out",), "out", "path", None, required=True, metavar="OUT.mp4"),
    _f(("--dry-run",), "dry_run", "bool", False, help="print the ffmpeg command, run nothing"),
)

# ----------------------------------------------------------- rg_isaac_overlaps.py (phase P, Mac)
OVERLAPS_FLAGS = (
    _f(("logs",), "logs", "path", None, nargs="+", metavar="LOG",
       help="a log the replay reads: the runner's <scenario>_run.csv or <scenario>_state100.csv, "
            "amr_sim's gate CSV (sim5_*.csv, kill9.csv, an L0 <scenario>_run.csv) or a mirror's "
            "state50.jsonl"),
    _f(("--threshold",), "threshold", "float", 0.05, metavar="M",
       help="a body more than M inside a rack counts as visible: the 'above' times and the "
            "windows"),
    _f(("--fail-above",), "fail_above", "float", None, metavar="M",
       help="exit 1 when an episode's peak overlap exceeds M (the report is still printed)"),
    _f(("--json",), "json", "bool", False, help="print one JSON object instead of the table"),
)

# --------------------------------------------------------------- smoke_cam.py (camera check)
SMOKE_CAM_FLAGS = (
    _f(("--cam-model",), "cam_model", "path", None, required=True, metavar="ONNX",
       help="a pinned YOLOX ONNX file (wire.CAM_MODEL_SHA256)"),
    _f(("--cam-ort-dir",), "cam_ort_dir", "path", None, metavar="DIR",
       help="an onnxruntime installed with pip --target, put in front of sys.path before the "
            "lazy import"),
    _f(("--out",), "out", "path", None, metavar="DIR",
       help="also write each case's pictures of the four robot cameras there, detected boxes "
            "drawn (PNG), and the front camera's depth (.npy)"),
)

FLAGS = {"run": RUN_FLAGS, "mirror": MIRROR_FLAGS, "replay": REPLAY_FLAGS, "relay": RELAY_FLAGS,
         "fake_gate": FAKE_GATE_FLAGS, "smoke": SMOKE_FLAGS, "overlay": OVERLAY_FLAGS,
         "overlaps": OVERLAPS_FLAGS, "smoke_cam": SMOKE_CAM_FLAGS}
PROGS = {"run": "rg_isaac_run.py", "mirror": "rg_isaac_mirror.py",
         "replay": "rg_isaac_replay.py", "relay": "rg_udp_relay.py", "fake_gate": "fake_gate.py",
         "smoke": "smoke_g1.py", "overlay": "python3 -m rgisaac.overlay",
         "overlaps": "rg_isaac_overlaps.py", "smoke_cam": "smoke_cam.py"}


# ======================================================================== the parsers
_RGISAAC_DIR = os.path.dirname(os.path.realpath(__file__))
_ISAAC_DIR = os.path.dirname(_RGISAAC_DIR)
_ROOT = os.path.dirname(os.path.dirname(_ISAAC_DIR))    # the tree root, as paths.tree_root()
_SEED_MAX = 2 ** 31 - 1          # the largest seed a GO carries (wire.control_validate)
_U32_MAX = 0xFFFFFFFF            # RGM1 boot_epoch is a u32 (rg_bridge.MOTOR_FMT)
_RES_W = (16, 7680)              # --res W range (even values only)
_RES_H = (16, 4320)              # --res H range (even values only)
_FAKE_SECONDS_MAX = 7200.0       # fake_gate --seconds upper bound
_WILDCARD_IP = "0.0.0.0"
# Every output path of each tool: refused under the tree's results/ (wire.outdir_refused).
_OUTPUT_PATHS = {"run": ("outdir", "json_out", "video"), "mirror": ("outdir", "video"),
                 "replay": ("outdir", "video"), "relay": ("pid_file",), "fake_gate": ("jsonl",),
                 "smoke": ("outdir",), "overlay": ("out",), "overlaps": (), "smoke_cam": ()}
# The file whose module docstring is the tool's --help description.
_DOC_FILES = {tool: os.path.join(_ISAAC_DIR, prog) for tool, prog in PROGS.items()
              if prog.endswith(".py")}
_DOC_FILES["overlay"] = os.path.join(_RGISAAC_DIR, "overlay.py")
_INT_RE = re.compile(r"[+-]?[0-9]+")
_SECONDS_RE = re.compile(r"[0-9]+(?:\.[0-9]+)?|\.[0-9]+")
_POSE_NAME_RE = re.compile(r"[A-Za-z0-9_-]{1,40}")
_POSE_KEYS = ("name", "eye", "target")
_DETECTABLE_INPUTS = (".csv", ".jsonl")   # replay_data.detect_kind's domain (--kind auto)


# ------------------------------------------------------------------------ kind converters
def _type_error(msg: str) -> argparse.ArgumentTypeError:
    return argparse.ArgumentTypeError(msg)


def _int(text: str) -> int:
    s = text.strip()
    if not _INT_RE.fullmatch(s):
        raise _type_error("not an integer: %r" % text)
    return int(s)


def _float(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        raise _type_error("not a number: %r" % text) from None
    if not math.isfinite(value):
        raise _type_error("not a finite number: %r" % text)
    return value


def _path(text: str) -> str:
    if not text.strip():
        raise _type_error("empty path")
    return text


def _ipv4(text: str) -> str:
    try:
        return wire.parse_ipv4(text)
    except ValueError as e:
        raise _type_error(str(e)) from None


def _hostport(text: str) -> tuple[str, int]:
    try:
        return wire.parse_ipv4_port(text)
    except ValueError as e:
        raise _type_error(str(e)) from None


def _scenario_list(text: str) -> list[str]:
    try:
        return wire.scenarios_from_arg(text)
    except ValueError as e:
        raise _type_error(str(e)) from None


def _kv(text: str) -> tuple[str, str]:
    name, sep, value = text.partition("=")
    name, value = name.strip(), value.strip()
    if not sep or not name:
        raise _type_error("expected NAME=VALUE, got %r" % text)
    return (name, value)


def _list_type(choices):
    """The "list" kind: a comma list of distinct names, each one of `choices` (when given);
    "all" (when a choice) stands alone for every choice but "all", in table order."""
    def convert(text: str) -> list[str]:
        items = [s.strip() for s in text.split(",")]
        if any(not s for s in items):
            raise _type_error("empty name in %r" % text)
        if len(set(items)) != len(items):
            raise _type_error("repeated name in %r" % text)
        if choices is None:
            return items
        for s in items:
            if s not in choices:
                raise _type_error("unknown name %r (choose from %s)" % (s, ", ".join(choices)))
        if "all" in items:
            if len(items) != 1:
                raise _type_error("'all' cannot be combined with other names: %r" % text)
            return [c for c in choices if c != "all"]
        return items
    convert.__name__ = "list"
    return convert


_TYPES = {"str": str, "int": _int, "float": _float, "ipv4": _ipv4, "hostport": _hostport,
          "path": _path, "scenario": str, "scenario_list": _scenario_list, "kv": _kv, "res": _int}


class _TupleAction(argparse.Action):
    """Stores the values of a fixed-nargs option as a tuple (the "res" kind: (W, H))."""

    def __call__(self, parser, namespace, values, option_string=None):
        setattr(namespace, self.dest, tuple(values))


class _EnvDefaultError:
    """The default of a flag whose environment variable holds an unusable value; the parse_*
    functions refuse it (exit 2) when the flag was not given on the command line."""

    def __init__(self, name: str, value: str, problem: str):
        self.text = "environment variable %s=%r: %s" % (name, value, problem)

    def __str__(self) -> str:
        return self.text


# ------------------------------------------------------------------------ paths shown
# A home directory occurrence is masked when it starts the text or follows one of these
# characters, and ends the text or is followed by one of the others: a path prefix, not a part
# of a longer name.
_HOME_BEFORE = "\\s'\"=:,;(\\[{<"
_HOME_AFTER = "/\\s'\":,;)\\]}>"


def mask_home(text: str, home: str | None = None) -> str:
    """text with the home directory written as ~: every occurrence of `home` (default $HOME), and
    of its realpath when that differs, that starts the text or follows whitespace, a quote or
    one of =:,;([{<, and ends the text or is followed by /, whitespace, a quote or one of
    :,;)]}>. So "/Users/u/x.csv" becomes "~/x.csv" and "'/Users/u'" "'~'", while "/Users/u2/x"
    and "/backup/Users/u/x" are left alone. A home of "" or "/" masks nothing. How the overlap
    scan shows a path given on its command line (as given, never made absolute)."""
    if home is None:
        home = os.environ.get("HOME", "")
    homes = []
    for h in (home, os.path.realpath(home) if home else ""):
        h = h.rstrip("/")
        if h and h not in homes:
            homes.append(h)
    for h in sorted(homes, key=len, reverse=True):
        text = re.sub("(?<![^%s])%s(?=[%s]|\\Z)" % (_HOME_BEFORE, re.escape(h), _HOME_AFTER),
                      "~", text)
    return text


class _ArgumentParser(argparse.ArgumentParser):
    """argparse with the contract's usage exit code."""

    def error(self, message):
        self.print_usage(sys.stderr)
        self.exit(wire.EXIT_USAGE, "%s: error: %s\n" % (self.prog, message))


class _HomeMaskingParser(_ArgumentParser):
    """An _ArgumentParser whose every error message shows the home directory as ~ (mask_home at
    the time of the error), argparse's own included: an unknown argument or a refused value is
    quoted as given, after the shell has expanded a ~ in it."""

    def error(self, message):
        super().error(mask_home(message))


# The parser class of a tool when not _ArgumentParser: the overlap scan never shows the home
# directory, in its usage errors either.
_PARSER_CLASSES = {"overlaps": _HomeMaskingParser}


@functools.lru_cache(maxsize=None)
def _description(tool: str) -> str:
    """The module docstring of the tool's entry script (read with ast; nothing is imported)."""
    path = _DOC_FILES[tool]
    try:
        with open(path, encoding="utf-8") as f:
            doc = ast.get_docstring(ast.parse(f.read(), filename=path))
    except (OSError, SyntaxError, ValueError) as e:
        return "(%s: the description in %s could not be read: %s)" % (PROGS[tool], path, e)
    return doc or "(%s: no docstring in %s)" % (PROGS[tool], path)


def _display(f: Flag) -> str:
    """How messages name a flag: its first option string, or a positional's metavar."""
    return f.opts[0] if f.opts[0].startswith("-") else (f.metavar or f.dest)


def _help(f: Flag, default, required: bool) -> str:
    extra = []
    if f.kind != "bool" and default is not None and not isinstance(default, _EnvDefaultError):
        extra.append("default: %(default)s")
    if f.env is not None:
        extra.append(("required unless %s is set" if required else "env %s") % f.env)
    text = f.help or ""
    if extra:
        text = (text + " " if text else "") + "(" + "; ".join(extra) + ")"
    return text


def _env_default(f: Flag, raw: str):
    convert = _list_type(f.choices) if f.kind == "list" else _TYPES[f.kind]
    try:
        return convert(raw)
    except argparse.ArgumentTypeError as e:
        return _EnvDefaultError(f.env, raw, str(e))


def _add_flag(parser: argparse.ArgumentParser, f: Flag, environ) -> None:
    default, required = f.default, f.required
    if f.env is not None:
        raw = environ.get(f.env, "")
        if isinstance(raw, str) and raw.strip():
            default, required = _env_default(f, raw), False
    kw = {"help": _help(f, default, required)}
    if f.kind == "bool":
        kw.update(action="store_true", default=False)
    else:
        kw["default"] = default
        kw["type"] = _list_type(f.choices) if f.kind == "list" else _TYPES[f.kind]
        if f.kind == "kv":
            kw["action"] = "append"
        elif f.kind == "res":
            kw["action"] = _TupleAction
        if f.choices is not None and f.kind != "list":
            kw["choices"] = f.choices
        if f.nargs is not None:
            kw["nargs"] = f.nargs
        if f.metavar is not None:
            kw["metavar"] = f.metavar
    if f.opts[0].startswith("-"):
        if required:
            kw["required"] = True
        parser.add_argument(*f.opts, dest=f.dest, **kw)
    else:
        if f.opts != (f.dest,):
            raise ValueError("positional %r must be named after its dest %r" % (f.opts, f.dest))
        parser.add_argument(f.dest, **kw)


def build_parser(tool: str, environ: dict | None = None) -> argparse.ArgumentParser:
    """The argparse parser of `tool` (a key of FLAGS), built from its table: every Flag becomes one
    argument with its kind's type function, choices, nargs, metavar and help (defaults shown);
    an `env` value from `environ` (default os.environ) replaces the default and lifts `required`.
    Raises KeyError for an unknown tool.

    An env value that its kind's converter refuses becomes a default the parse_* functions
    refuse (exit 2, naming the variable), only when the flag is not on the command line. An
    empty or blank env value counts as unset (as wire.env_ipv4). Abbreviated options are
    refused (allow_abbrev=False); errors exit wire.EXIT_USAGE (the overlap scan's with the home
    directory shown as ~)."""
    flags = FLAGS[tool]
    environ = os.environ if environ is None else environ
    parser_class = _PARSER_CLASSES.get(tool, _ArgumentParser)
    parser = parser_class(prog=PROGS[tool], description=_description(tool),
                          formatter_class=argparse.RawDescriptionHelpFormatter,
                          allow_abbrev=False)
    for f in flags:
        _add_flag(parser, f, environ)
    return parser


# ------------------------------------------------------------------------ shared checks
def _parse(tool: str, argv, environ=None):
    """Parse argv with the tool's parser; refuse unusable env defaults and output paths under
    results/; set a.tool. Returns (parser, namespace)."""
    parser = build_parser(tool, environ)
    a = parser.parse_args(argv)
    flags = {f.dest: f for f in FLAGS[tool]}
    for dest in flags:
        if isinstance(getattr(a, dest, None), _EnvDefaultError):
            parser.error(str(getattr(a, dest)))
    for dest in _OUTPUT_PATHS[tool]:
        path = getattr(a, dest)
        if path is not None:
            reason = wire.outdir_refused(path, _ROOT)
            if reason is not None:
                parser.error("%s: %s" % (_display(flags[dest]), reason))
    a.tool = tool
    return parser, a


def _need(parser, ok: bool, msg: str) -> None:
    if not ok:
        parser.error(msg)


def _check_port(parser, port: int, name: str) -> None:
    _need(parser, 1 <= port <= 65535, "%s must be in 1..65535, got %d" % (name, port))


def _check_duration(parser, duration: float) -> int:
    try:
        return wire.check_whole_steps(duration)
    except ValueError as e:
        parser.error("--duration: %s" % e)


def _check_seed(parser, seed: int) -> None:
    _need(parser, 0 <= seed <= _SEED_MAX,
          "--seed must be in 0..%d (the range a GO carries), got %d" % (_SEED_MAX, seed))


def _check_res(parser, res: tuple[int, int]) -> None:
    w, h = res
    _need(parser, w % 2 == 0 and h % 2 == 0 and _RES_W[0] <= w <= _RES_W[1]
          and _RES_H[0] <= h <= _RES_H[1],
          "--res W H: both even, %d <= W <= %d and %d <= H <= %d, got %d %d"
          % (_RES_W + _RES_H + (w, h)))


def _check_cpu_threads(parser, n: int) -> None:
    _need(parser, n >= 1, "--cpu-threads must be >= 1, got %d" % n)


def _check_positive(parser, value: float, name: str) -> None:
    _need(parser, value > 0, "%s must be > 0, got %g" % (name, value))


def _check_not_negative(parser, value: float, name: str) -> None:
    _need(parser, value >= 0, "%s must be >= 0, got %g" % (name, value))


def _check_batch_id(parser, batch: str, name: str) -> None:
    _need(parser, wire.BATCH_ID_RE.fullmatch(batch) is not None,
          "%s must match %s, got %r" % (name, wire.BATCH_ID_RE.pattern, batch))


def _physx_robot(parser, pairs) -> dict:
    """wire.physx_robot_switches of the --physx-robot pairs (None: the defaults); its
    ValueError becomes a usage error."""
    try:
        return wire.physx_robot_switches(pairs or ())
    except ValueError as e:
        parser.error("--physx-robot: %s" % e)


# ------------------------------------------------------------------------ rg_isaac_run.py
def parse(argv: list[str] | None = None) -> argparse.Namespace:
    """rg_isaac_run.py's command line (RUN_FLAGS). Runs before SimulationApp; imports no Isaac module.

    Checks (each a parser.error, exit 2): --qnx-ip an IPv4 literal; ports in 1..65535;
    --plant-timeout-ms accepted by rg_bridge.plant_timeout_ms(None, value); --duration
    wire.check_whole_steps; --seed >= 0; --render-every wire.check_render_every (0 or a positive
    multiple of 4) and 0 <= --render-phase < max(--render-every, 4); --render-every 0 refuses
    --video; --res W H even, 16 <= W <= 7680, 16 <= H <= 4320; --cpu-threads >= 1;
    --abort-lag-s > 0; --serve needs --start-on go; --world 2d refuses --plant-model physx and
    --video; --state-udp port in 1..65535; --outdir not under results/ (wire.outdir_refused).
    --robot primitive --plant-model physx drives our own articulated robot
    (scene_own.robot_articulation); --physx-robot only with these two, its names and values as
    wire.physx_robot_switches accepts them.
    Adds: scenarios (list; "all" expanded in wire.SCENARIOS order), res_hw ((H, W)),
    plant_model (resolved: legacy for --world 2d or --robot primitive, else physx), json_out
    (default <outdir>/summary.json), outdir (absolute), steps and ticks of --duration,
    tool = "run". state_udp stays (ip, port) or None (the "hostport" kind). physx_robot: the
    switches (wire.physx_robot_switches of the --physx-robot pairs) for --robot primitive
    --plant-model physx, else None.

    Also: --seed at most 2^31 - 1 (what a GO carries); --json-out and --video not under results/
    either; a given --json-out is made absolute. rg_bridge not importable or the spec unreadable:
    exit wire.EXIT_SETUP with a message.

    The robot-camera range (wire section 15): --range-source truth refuses --cam-model and
    --cam-ort-dir. Shadow and camera need --world isaac, --robot primitive (the camera mount is
    on our primitive robot) with the legacy plant, --render-every 4 --render-phase 0 (the camera
    grabs at each render), no --state-udp (RGS1 cannot carry -1.0) and --cam-model with a pinned
    file name (wire.CAM_MODEL_SHA256); camera also needs --people-look figure (the detector misses
    the capsule people). --people-look figure needs --world isaac."""
    p, a = _parse("run", argv)
    for name, port in (("--proposal-port", a.proposal_port), ("--decision-port", a.decision_port),
                       ("--motor-port", a.motor_port), ("--control-port", a.control_port)):
        _check_port(p, port, name)
    try:
        import rg_bridge as rg          # inside parse() only (CONTRACT.md section 2)
    except ImportError as e:
        p.exit(wire.EXIT_SETUP, "%s: cannot import rg_bridge (sim/isaac, sim and bridge must be "
                                "on sys.path): %s\n" % (p.prog, e))
    try:
        rg.plant_timeout_ms(None, a.plant_timeout_ms)
    except ValueError as e:
        p.error("--plant-timeout-ms: %s" % e)
    except OSError as e:
        p.exit(wire.EXIT_SETUP, "%s: cannot read the safety spec for the plant timeout: %s\n"
               % (p.prog, e))
    steps = _check_duration(p, a.duration)
    _check_seed(p, a.seed)
    try:
        wire.check_render_every(a.render_every)
    except ValueError as e:
        p.error(str(e))
    phase_end = max(a.render_every, wire.FRAME_TICKS)
    _need(p, 0 <= a.render_phase < phase_end,
          "--render-phase must be in 0..%d with --render-every %d, got %d"
          % (phase_end - 1, a.render_every, a.render_phase))
    _need(p, not (a.render_every == 0 and a.video is not None),
          "--render-every 0 means no render ticks and no camera: it refuses --video")
    _check_res(p, a.res)
    _check_cpu_threads(p, a.cpu_threads)
    _check_positive(p, a.abort_lag_s, "--abort-lag-s")
    _need(p, not a.serve or a.start_on == "go", "--serve needs --start-on go")
    if a.world == "2d":
        _need(p, a.plant_model != "physx",
              "--world 2d has no physics scene: it refuses --plant-model physx")
        _need(p, a.video is None, "--world 2d has no camera: it refuses --video")
    if a.state_udp is not None:
        _check_port(p, a.state_udp[1], "--state-udp port")
    a.scenarios = wire.scenarios_from_arg(a.scenario)
    a.res_hw = wire.res_hw_from_wh(a.res)
    if a.plant_model is None:
        a.plant_model = "legacy" if a.world == "2d" or a.robot == "primitive" else "physx"
    pairs = a.physx_robot
    primitive_physx = a.robot == "primitive" and a.plant_model == "physx"
    _need(p, not pairs or primitive_physx,
          "--physx-robot applies to --robot primitive --plant-model physx only")
    a.physx_robot = _physx_robot(p, pairs) if primitive_physx else None
    a.outdir = os.path.abspath(a.outdir)
    a.json_out = (os.path.join(a.outdir, wire.FILE_SUMMARY) if a.json_out is None
                  else os.path.abspath(a.json_out))
    a.steps = steps
    a.ticks = wire.take_ticks(a.duration)
    _need(p, a.people_look == "capsule" or a.world == "isaac",
          "--people-look figure needs --world isaac")
    if a.range_source == "truth":
        _need(p, a.cam_model is None and a.cam_ort_dir is None,
              "--cam-model and --cam-ort-dir need --range-source shadow or camera")
        return a
    need = "--range-source %s needs" % a.range_source
    _need(p, a.world == "isaac", "%s --world isaac" % need)
    _need(p, a.robot == "primitive" and a.plant_model == "legacy",
          "%s --robot primitive with the legacy plant (the camera mount is on our primitive "
          "robot)" % need)
    _need(p, a.render_every == wire.RENDER_EVERY_DEFAULT
          and a.render_phase == wire.RENDER_PHASE_DEFAULT,
          "%s --render-every %d --render-phase %d (the camera grabs at each render)"
          % (need, wire.RENDER_EVERY_DEFAULT, wire.RENDER_PHASE_DEFAULT))
    _need(p, a.state_udp is None, "%s no --state-udp (RGS1 cannot carry -1.0)" % need)
    _need(p, a.cam_model is not None, "%s --cam-model" % need)
    _check_cam_model(p, a.cam_model)
    _need(p, a.range_source != "camera" or a.people_look == "figure",
          "--range-source camera needs --people-look figure (the detector misses the capsule "
          "people, so the guard would get nobody next to them)")
    return a


def _check_cam_model(parser, path: str) -> None:
    """The --cam-model file name must be one of wire.CAM_MODEL_SHA256 (the file itself is
    checked when the detector loads it, before the take)."""
    base = os.path.basename(path)
    _need(parser, base in wire.CAM_MODEL_SHA256,
          "--cam-model: %s is not a pinned model file (pinned: %s)"
          % (base, ", ".join(sorted(wire.CAM_MODEL_SHA256))))


# ------------------------------------------------------------------------ rg_isaac_mirror.py
def parse_mirror(argv: list[str] | None = None) -> argparse.Namespace:
    """rg_isaac_mirror.py's command line (MIRROR_FLAGS). Checks: --state-port in 1..65535;
    --delay-ms >= 0; --idle-exit-s >= 0; --max-seconds >= 0; --res as in parse(); --outdir not
    under results/. Adds res_hw, delay_s (= delay_ms / 1000), outdir (absolute),
    labels (wire.labels_for(source)), tool = "mirror".

    Also: --cpu-threads >= 1; --video not under results/."""
    p, a = _parse("mirror", argv)
    _check_port(p, a.state_port, "--state-port")
    _check_not_negative(p, a.delay_ms, "--delay-ms")
    _check_not_negative(p, a.idle_exit_s, "--idle-exit-s")
    _check_not_negative(p, a.max_seconds, "--max-seconds")
    _check_res(p, a.res)
    _check_cpu_threads(p, a.cpu_threads)
    a.res_hw = wire.res_hw_from_wh(a.res)
    a.delay_s = a.delay_ms / 1000.0
    a.outdir = os.path.abspath(a.outdir)
    a.labels = wire.labels_for(a.source)
    return a


# ------------------------------------------------------------------------ rg_isaac_replay.py
def _finite_number(v) -> bool:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return False
    try:
        return math.isfinite(float(v))
    except OverflowError:
        return False


def _xyz(v, what: str) -> list[float]:
    if not (isinstance(v, list) and len(v) == 3 and all(_finite_number(c) for c in v)):
        raise ValueError("%s must be [x, y, z] of finite numbers, got %r" % (what, v))
    return [float(c) for c in v]


def _check_poses(data) -> list[dict]:
    """The contact-sheet poses rule (shared by --poses and scene_own.contact_poses()): a non-empty
    list of {"name", "eye", "target"} objects (exactly these keys), names [A-Za-z0-9_-]{1,40} and
    unique also when letter case is ignored (each still is contact/<name>.png, and a Mac disk
    ignores case; rg_isaac_replay.check_poses has the same rule), eye and target [x, y, z] of
    finite numbers and not the same point. Returns the poses with float coordinates, in order.
    ValueError otherwise."""
    if not isinstance(data, list) or not data:
        raise ValueError("must be a non-empty JSON list of {name, eye, target} objects")
    poses, seen = [], set()
    for i, pose in enumerate(data):
        if not isinstance(pose, dict) or set(pose) != set(_POSE_KEYS):
            raise ValueError("pose %d must be an object with exactly the keys name, eye, target, "
                             "got %r" % (i, pose))
        name = pose["name"]
        if not isinstance(name, str) or not _POSE_NAME_RE.fullmatch(name):
            raise ValueError("pose %d: name must match [A-Za-z0-9_-]{1,40}, got %r" % (i, name))
        if name.lower() in seen:
            raise ValueError("pose name %r is repeated (letter case ignored)" % name)
        seen.add(name.lower())
        eye = _xyz(pose["eye"], "pose %s: eye" % name)
        target = _xyz(pose["target"], "pose %s: target" % name)
        if eye == target:
            raise ValueError("pose %s: eye and target are the same point" % name)
        poses.append({"name": name, "eye": eye, "target": target})
    return poses


def _no_json_constant(name: str):
    raise ValueError("%s is not a finite number" % name)


def _read_poses(parser, path: str) -> list[dict]:
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f, parse_constant=_no_json_constant)
    except OSError as e:
        parser.error("--poses %s: %s" % (path, e))
    except ValueError as e:             # JSONDecodeError, UnicodeDecodeError, NaN/Infinity
        parser.error("--poses %s: not a valid JSON file: %s" % (path, e))
    try:
        return _check_poses(data)
    except ValueError as e:
        parser.error("--poses %s: %s" % (path, e))


def parse_replay(argv: list[str] | None = None) -> argparse.Namespace:
    """rg_isaac_replay.py's command line (REPLAY_FLAGS). Checks: every input exists; --kind other
    than auto applies to every input; 0 <= t0 < t1 when --t1 is given; exactly one of --video
    and --contact-sheet; --poses only with --contact-sheet, and its file parses as a non-empty
    JSON list of {"name": [A-Za-z0-9_-]{1,40}, unique, "eye": [x, y, z], "target": [x, y, z]}
    (finite numbers); --res as in parse(); --outdir not under results/. Adds res_hw, outdir
    (absolute), labels (wire.labels_for(source, offline=True)), pose_list (the parsed poses, or
    None for scene_own.contact_poses()), tool = "replay".

    Also: every input is a regular file; with --kind auto every input name must let
    replay_data.detect_kind decide (*.csv or *.jsonl, letter case ignored, as detect_kind does),
    else give --kind; --t0 >= 0 without --t1 too; pose names unique also when letter case is
    ignored, and eye and target of a pose differ; --cpu-threads >= 1; --video not under
    results/."""
    p, a = _parse("replay", argv)
    for path in a.inputs:
        _need(p, os.path.isfile(path), "input %s: no such file" % path)
        _need(p, a.kind != "auto" or os.path.basename(path).lower().endswith(_DETECTABLE_INPUTS),
              "input %s: --kind auto needs a *.csv or *.jsonl name; give --kind" % path)
    _check_not_negative(p, a.t0, "--t0")
    _need(p, a.t1 is None or a.t0 < a.t1,
          "--t1 must be greater than --t0, got --t0 %g --t1 %s" % (a.t0, a.t1))
    _need(p, (a.video is None) != (not a.contact_sheet),
          "give exactly one of --video and --contact-sheet")
    _need(p, a.poses is None or a.contact_sheet, "--poses needs --contact-sheet")
    a.pose_list = _read_poses(p, a.poses) if a.poses is not None else None
    _check_res(p, a.res)
    _check_cpu_threads(p, a.cpu_threads)
    a.res_hw = wire.res_hw_from_wh(a.res)
    a.outdir = os.path.abspath(a.outdir)
    a.labels = wire.labels_for(a.source, offline=True)
    return a


# ------------------------------------------------------------------------ rg_udp_relay.py
def parse_relay(argv: list[str] | None = None, environ: dict | None = None) -> argparse.Namespace:
    """rg_udp_relay.py's command line (RELAY_FLAGS; addresses default from RG_HOST_VPC_IP,
    RG_HOST_BR_IP, RG_ISAAC_IP, RG_QNX_IP in `environ`, default os.environ; qnx_batch.sh passes
    all four explicitly). Checks: --go matches wire.BATCH_ID_RE; --duration
    wire.check_whole_steps; --seed in 0..2^31-1; --commit matches wire.COMMIT_RE; --sfx matches
    wire.SFX_RE; --bin-sha names in wire.BIN_NAMES with sha256 hex values, each at most once;
    --max-seconds > 0; --ack-timeout-s > 0; --status-every-s > 0; the four addresses pairwise
    distinct. Adds bins (dict or None), max_seconds (default
    wire.relay_max_seconds(len(scenarios), duration), counted from the ACK), tool = "relay".

    Also: none of the four addresses is 0.0.0.0 (the relay binds and filters exact addresses);
    --pid-file not under results/."""
    p, a = _parse("relay", argv, environ)
    _check_batch_id(p, a.go, "--go")
    _check_duration(p, a.duration)
    _check_seed(p, a.seed)
    _need(p, a.commit is None or wire.COMMIT_RE.fullmatch(a.commit) is not None,
          "--commit must match %s, got %r" % (wire.COMMIT_RE.pattern, a.commit))
    _need(p, a.sfx is None or wire.SFX_RE.fullmatch(a.sfx) is not None,
          "--sfx must match %s, got %r" % (wire.SFX_RE.pattern, a.sfx))
    bins = None
    if a.bin_sha is not None:
        bins = {}
        for name, sha in a.bin_sha:
            _need(p, name in wire.BIN_NAMES, "--bin-sha: unknown binary %r (known: %s)"
                  % (name, ", ".join(wire.BIN_NAMES)))
            _need(p, wire.SHA256_RE.fullmatch(sha) is not None,
                  "--bin-sha %s: not a sha256 hex string (64 lower-case hex digits): %r"
                  % (name, sha))
            _need(p, name not in bins, "--bin-sha %s given more than once" % name)
            bins[name] = sha
    if a.max_seconds is not None:
        _check_positive(p, a.max_seconds, "--max-seconds")
    _check_positive(p, a.ack_timeout_s, "--ack-timeout-s")
    _check_positive(p, a.status_every_s, "--status-every-s")
    addresses = (("--vpc-ip", a.vpc_ip), ("--br-ip", a.br_ip), ("--isaac-ip", a.isaac_ip),
                 ("--qnx-ip", a.qnx_ip))
    for i, (name, ip) in enumerate(addresses):
        _need(p, ip != _WILDCARD_IP, "%s may not be %s: the relay binds and filters exact "
              "addresses" % (name, _WILDCARD_IP))
        for other, other_ip in addresses[i + 1:]:
            _need(p, ip != other_ip, "%s and %s are both %s: the four addresses must differ"
                  % (name, other, ip))
    a.bins = bins
    if a.max_seconds is None:
        a.max_seconds = wire.relay_max_seconds(len(a.scenarios), a.duration)
    return a


# ------------------------------------------------------------------------ fake_gate.py
def _seconds(text: str, token: str) -> float:
    if not _SECONDS_RE.fullmatch(text):
        raise ValueError("bad time %r in %r (seconds, e.g. 20 or 1.5)" % (text, token))
    value = float(text)
    if not value > 0:
        raise ValueError("the times in %r must be > 0" % token)
    return value


def _script_steps(text: str) -> list[tuple]:
    """--script as script_steps: ("steady",) or ("kill9", T, R) per token, in order."""
    tokens = [t.strip() for t in text.split(",")]
    if any(not t for t in tokens):
        raise ValueError("empty token in %r" % text)
    steps = []
    for token in tokens:
        if token == "steady":
            steps.append(("steady",))
            continue
        if not token.startswith("kill9"):
            raise ValueError("unknown token %r (steady or kill9[@T[+R]])" % token)
        rest = token[len("kill9"):]
        kill_at, restart = wire.FAKE_KILL_AT_S, wire.FAKE_GUARD_RESTART_S
        if rest:
            if not rest.startswith("@"):
                raise ValueError("bad token %r (steady or kill9[@T[+R]])" % token)
            t_text, plus, r_text = rest[1:].partition("+")
            kill_at = _seconds(t_text, token)
            if plus:
                restart = _seconds(r_text, token)
        steps.append(("kill9", kill_at, restart))
    return steps


def parse_fake_gate(argv: list[str] | None = None) -> argparse.Namespace:
    """fake_gate.py's command line (FAKE_GATE_FLAGS). Checks: --script tokens are 'steady' or
    'kill9[@T[+R]]' with T > 0 and R > 0 (seconds; defaults wire.FAKE_KILL_AT_S and
    wire.FAKE_GUARD_RESTART_S); 0 < --seconds <= 7200; --batches >= 1; --go matches
    wire.BATCH_ID_RE; --duration wire.check_whole_steps; --control needed for --go and
    --batches > 1. Adds script_steps (list of ("steady",) or ("kill9", T, R), one per session in
    order; the last applies to every later session), tool = "fake_gate".

    Also: the longest batch id, <--go>_<--batches>, matches wire.BATCH_ID_RE; --seed in
    0..2^31-1 and --ack-timeout-s > 0 (the GO's rules); --epoch in 0..2^32-1 (RGM1 boot_epoch
    is a u32); --jsonl not under results/."""
    p, a = _parse("fake_gate", argv)
    try:
        a.script_steps = _script_steps(a.script)
    except ValueError as e:
        p.error("--script: %s" % e)
    _need(p, 0 < a.seconds <= _FAKE_SECONDS_MAX,
          "--seconds must be in (0, %g], got %g" % (_FAKE_SECONDS_MAX, a.seconds))
    _need(p, a.batches >= 1, "--batches must be >= 1, got %d" % a.batches)
    if a.go is not None:
        _check_batch_id(p, a.go, "--go")
        _check_batch_id(p, "%s_%d" % (a.go, a.batches), "the batch id <--go>_<n>")
    _check_duration(p, a.duration)
    _need(p, a.control is not None or (a.go is None and a.batches == 1),
          "--go and --batches > 1 need --control (the controller role)")
    _check_seed(p, a.seed)
    _check_positive(p, a.ack_timeout_s, "--ack-timeout-s")
    _need(p, a.epoch is None or 0 <= a.epoch <= _U32_MAX,
          "--epoch must be in 0..%d (RGM1 boot_epoch), got %s" % (_U32_MAX, a.epoch))
    return a


# ------------------------------------------------------------------------ smoke_g1.py
def parse_smoke(argv: list[str] | None = None) -> argparse.Namespace:
    """smoke_g1.py's command line (SMOKE_FLAGS). Checks: --pump-s >= 0; --outdir not under
    results/. Adds checks (the --only list with "all" expanded to SMOKE_CHECKS), outdir
    (absolute), tool = "smoke".

    Also: --cpu-threads >= 1. checks keeps the order given on the command line. physx_robot is
    always the switches (wire.physx_robot_switches of the --physx-robot pairs; the defaults
    without any), whatever --robots names."""
    p, a = _parse("smoke", argv)
    _check_not_negative(p, a.pump_s, "--pump-s")
    _check_cpu_threads(p, a.cpu_threads)
    a.physx_robot = _physx_robot(p, a.physx_robot)
    a.checks = list(a.only)
    a.outdir = os.path.abspath(a.outdir)
    return a


# ------------------------------------------------------------------------ overlay
def parse_overlay(argv: list[str] | None = None) -> argparse.Namespace:
    """The overlay command line (OVERLAY_FLAGS). Checks: the CSV and --video exist; --out differs
    from --video; --segment needs --frames. Adds labels (wire.labels_for(source, offline)),
    tool = "overlay".

    Also: --frames exists when given; --out differs from every input (the CSV and --frames too;
    compared by realpath); --out not under results/."""
    p, a = _parse("overlay", argv)
    inputs = [("RUN_CSV", a.csv), ("--video", a.video)]
    if a.frames is not None:
        inputs.append(("--frames", a.frames))
    for name, path in inputs:
        _need(p, os.path.isfile(path), "%s %s: no such file" % (name, path))
    out_real = os.path.realpath(a.out)
    for name, path in inputs:
        _need(p, os.path.realpath(path) != out_real,
              "--out must differ from %s (%s)" % (name, path))
    _need(p, a.segment is None or a.frames is not None, "--segment needs --frames")
    a.labels = wire.labels_for(a.source, a.offline)
    return a


# ------------------------------------------------------------------------ rg_isaac_overlaps.py
def parse_overlaps(argv: list[str] | None = None) -> argparse.Namespace:
    """rg_isaac_overlaps.py's command line (OVERLAPS_FLAGS). Checks: every LOG is a regular file
    whose name lets replay_data.detect_kind decide (*.csv or *.jsonl, letter case ignored);
    --threshold >= 0; --fail-above >= 0 when given. Adds tool = "overlaps".

    Also: a LOG or a value in a message is shown as given, with the home directory as ~: the
    tool's parser (_HomeMaskingParser) passes every error message through mask_home, argparse's
    own included. The tool writes no file, so no output path is checked."""
    p, a = _parse("overlaps", argv)
    for path in a.logs:
        _need(p, os.path.isfile(path), "LOG %s: no such file" % path)
        _need(p, os.path.basename(path).lower().endswith(_DETECTABLE_INPUTS),
              "LOG %s: not a *.csv or *.jsonl name, so its kind is unknown" % path)
    _check_not_negative(p, a.threshold, "--threshold")
    if a.fail_above is not None:
        _check_not_negative(p, a.fail_above, "--fail-above")
    return a


# ------------------------------------------------------------------------ smoke_cam.py
def parse_smoke_cam(argv: list[str] | None = None) -> argparse.Namespace:
    """smoke_cam.py's command line (SMOKE_CAM_FLAGS). Checks: the --cam-model file name is one
    of wire.CAM_MODEL_SHA256. Adds tool = "smoke_cam"."""
    p, a = _parse("smoke_cam", argv)
    _check_cam_model(p, a.cam_model)
    return a
