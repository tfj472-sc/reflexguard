#!/bin/bash
# rg_gate on the QNX 8.0 target: T0-T9, the reaction test and the gate-driven sims (docs/rg-gate.md
# sections 9-13), and the video scene (--live). Runs ON THE BUILD VM, from an
# extracted source tree (the git archive + ./COMMIT copy that tools/release_copy.sh makes, like
# tools/regress_target.sh).
#
#   tools/gate_test.sh [--all | --live] [--allow-load] [--no-build] [--only LIST] [--out FILE]
#   tools/gate_test.sh --dry-run [--all | --live]   print every command, touch nothing
#   tools/gate_test.sh --judge RUNDIR               re-judge a copied-back run directory offline
#
#   (default) T0-T9 (about 12 min), results/gate_<shortsha>_qnx_target_<date>.txt
#   --all     T0-T9, then the reaction test (tools/reaction_test.py in attach mode, which writes
#             results/reaction_<shortsha>_qnx_target_<date>.txt itself), the 5-scenario
#             gate-driven sim and the kill -9 sim run (about 20 min); also writes
#             results/sim_vs_qnx_target_<date>_v2.json, results/sim_gate_kill9_qnx_target_<date>.json
#             (every name gets _r2, _r3, ... when taken: never overwritten)
#   --live    the video scene: T0, our SLM configuration, gate-driven sim, kill -9 of the guard
#             at sim t = 20 s, pidin of both processes and the gate's event lines; its record stays
#             in the run directory (rehearsals are not results)
#   --allow-load  run while llama-server runs; every file is then labelled NOT TIMING-CLEAN
#             (without it the script refuses to run, exit 2)
#   --no-build    deploy build/{rg_gate,rg_guardd,gate_probe} as they are (default: make qnx)
#   --only LIST   comma list of T1..T8, T9, reaction, sim5, kill9: T0 always runs, and a session
#             phase brings the session phases before it (T3 needs T1 and T2); all are judged
#   --out FILE    the gate results file (default: the first free results/gate_..._rN.txt name)
#
# Environment: QNX_IP (default 192.168.122.146), SFX (or SUFFIX; unique run id, [A-Za-z0-9_],
# 6..24 chars, default <UTC MMDDhhmmss>), LOCK (~/qnx_target.lock), LOCK_WAIT (600 s),
# RUN_DIR (default build/gate_test_<SFX>), QNX_SDP_ENV (~/qnx800/qnxsdp-env.sh), PY (python3),
# REACTION_EXTRA (extra arguments for tools/reaction_test.py, e.g. "--trials 60 --seed 7").
# Results files name no absolute path of the VM: paths in the tree are relative to it (keep
# RUN_DIR inside the tree), the home directory is ~.
#
# Target discipline (as in tools/resmgr_smoke.sh): plain tokens only in remote commands
# (SFX, IPs, PIDs and paths are checked); the whole run holds ~/qnx_target.lock (flock -w,
# exit 3 if busy); `timeout 60` on every ssh, `timeout 120` on every scp; unique names
# /tmp/rg_gate_<SFX>, /tmp/rg_guardd_<SFX>, /tmp/gate_probe_<SFX>, /dev/rg_motor_<SFX>,
# /dev/slm-rgtest-<SFX>; root starts are `sudo sh -c 'nohup ... --seconds N > log 2>&1 &'`; every
# stop is `slay -f -Q <unique name>` (SIGCONT first, SIGKILL after 15 s; always sent, and a
# failed pidin never counts as stopped), never pkill -f, never `slay slm` (our slm is stopped
# with slmctl and a kill of the pids whose arguments name /dev/slm-rgtest-<SFX>; the teardown counts as
# clean only once that path is gone); every SIGSTOP/SIGCONT pair and every kill-and-restart runs
# inside ONE detached root shell on the target (a dropped ssh cannot leave a process stopped:
# gate_probe --stall blocks every blockable signal between its SIGSTOP and its SIGCONT); every
# restart there first tests a stop marker, which cleanup creates first, together with removing
# our binaries and killing a script still in flight by its recorded pid (no restart after the
# lock is released); cleanup ignores further INT/TERM/HUP; our VM drivers are stopped by PID
# (SIGCONT, then SIGTERM). The full logs come back into the run directory; deploy and start
# failures count as FAIL.
# Exit 0 only on `GATE_TEST n/n PASS`; 1 on FAIL, 2 usage or refused, 3 lock busy.
#
# Phases (criteria: docs/rg-gate.md section 11; judged by the embedded gate_verdict.py on our own counters):
#   T0 preflight: header (UTC, commit, sha256 of the three binaries, VM load, llama-server),
#      `id qnxuser` (uid not 1001/1004/1005), plant address (first field of $SSH_CLIENT on the
#      target, else virbr0), UDP 47801/47804 free here, no leftover rg_gate*/rg_guardd*/
#      gate_probe* or /dev/slm-rgtest-* on the target (the image's own slm paths, such as
#      /dev/slm-init, are not ours and are left alone), >= 5 target CPUs, make qnx, deploy.
#   T1 gate alone 10 s; T2 live 30 s; T3 kill -9 of rg_guardd x3; T4 SIGSTOP of rg_guardd
#      (1 s x2, 60 ms x3); T5 SIGSTOP of rg_gate 1 s; T6 SIGSTOP of the scripted proposer (gate_drive.py)
#      2 s x3; T7 kill -9 of rg_gate; T8 permissions and a second writer: one session (T1-T8) with one
#      monitor; T9 our SLM configuration qnx/config/slm-gate.xml: 5 guard kills and 1 gate kill,
#      35 s apart, then the verified teardown. Every LEASE drop (T4, and T3/T9 when the close
#      is not seen) is judged on the gate's own ticks_since_frame: first zero datagram <= 4
#      ticks after the last accepted frame, no PASS after its 3rd tick (docs/rg-gate.md section 9; +2 when
#      the gate's tick_misses/tick_overruns grew, + datagrams lost in between). sim5 also needs
#      each run driven by rg_gate's stream (motor_rx, plant PASS substeps, distance driven,
#      bounded latched and timed-out substeps).
# Timing values: only our own counts (datagrams, ticks, cycles); plant-side records are the
# build VM's view (gate_drive.py); never a QNX time against a VM time; no OS comparison.
# Labels: QNX 8.0 QSTI in QEMU, nested virtualisation, not WCET.
set -u -o pipefail
exec 3>&1     # progress and dry-run lines go to fd 3, so command substitutions stay data-only

ROOT=$(cd "$(dirname "$0")/.." && pwd) || exit 2
cd "$ROOT" || exit 2
PY=${PY:-python3}

# ---------------------------------------------------------------- arguments
MODE=default; DRY=0; ALLOW_LOAD=0; BUILD=1; ONLY=""; OUT=""; JUDGE_DIR=""
usage() { sed -n '2,/^set -u/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; }
die() { echo "gate_test: $*" >&2; exit 2; }
while [ $# -gt 0 ]; do
  case "$1" in
    --all) MODE=all ;;
    --live) MODE=live ;;
    --allow-load) ALLOW_LOAD=1 ;;
    --dry-run) DRY=1 ;;
    --no-build) BUILD=0 ;;
    --only) [ $# -ge 2 ] || die "--only needs a list"; ONLY=$2; shift ;;
    --out) [ $# -ge 2 ] || die "--out needs a file"; OUT=$2; shift ;;
    --judge) [ $# -ge 2 ] || die "--judge needs a run directory"; MODE=judge; JUDGE_DIR=$2; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown argument '$1' (see --help)" ;;
  esac
  shift
done

# ---------------------------------------------------------------- configuration (docs/rg-gate.md sections 8-9)
QNX_IP=${QNX_IP:-192.168.122.146}
SFX=${SFX:-${SUFFIX:-$(date -u +%m%d%H%M%S)}}
LOCK=${LOCK:-$HOME/qnx_target.lock}
LOCK_WAIT=${LOCK_WAIT:-600}
QNX_SDP_ENV=${QNX_SDP_ENV:-$HOME/qnx800/qnxsdp-env.sh}
PERIOD_US=10000; LEASE_PERIODS=2; K=2
WRITER_UID=1001; READER_GID=1005; GATE_RUNAS=1004:1004; GUARD_RUNAS=1001:1001
GATE_CPU=2; GUARD_GATE_CPU=3; MOTOR_PORT=47804
GATE_SECONDS=900; GUARD_SECONDS=600           # target backstops (--seconds; the guard 600 s)
SESSION_S=1800                                # VM drivers' --seconds backstop
SCENARIOS="none scene_text slowdown lying_cert geofence"

valid_ip() {
  local ip=$1 o
  [[ $ip =~ ^[0-9]{1,3}\.[0-9]{1,3}\.[0-9]{1,3}\.[0-9]{1,3}$ ]] || return 1
  for o in ${ip//./ }; do [ "$o" -le 255 ] || return 1; done
}
isnum() { case "$1" in ''|*[!0-9]*) return 1 ;; *) return 0 ;; esac; }

case "$SFX" in ''|*[!A-Za-z0-9_]*) die "SFX must match [A-Za-z0-9_]+" ;; esac
[ "${#SFX}" -ge 6 ] && [ "${#SFX}" -le 24 ] || die "SFX must be 6..24 characters (it names our files and processes)"
valid_ip "$QNX_IP" || die "QNX_IP must be a dotted quad"
isnum "$LOCK_WAIT" || die "LOCK_WAIT must be an integer"
REACTION_EXTRA=${REACTION_EXTRA:-}
case "$REACTION_EXTRA" in *[!A-Za-z0-9_./=:,\ -]*) die "REACTION_EXTRA may use [A-Za-z0-9_./=:, -] only" ;; esac
case "$ONLY" in *[!A-Za-z0-9_,.]*) die "--only takes a comma list such as T3,T9,sim5" ;; esac
[ -n "$OUT" ] && [ -e "$OUT" ] && die "--out $OUT exists (results files are never overwritten)"

GATE_NAME=rg_gate_$SFX; GUARD_NAME=rg_guardd_$SFX; PROBE_NAME=gate_probe_$SFX
RGATE=/tmp/$GATE_NAME; RGUARD=/tmp/$GUARD_NAME; RPROBE=/tmp/$PROBE_NAME
DEV=/dev/rg_motor_$SFX
# cleanup creates it first: every restart in our target scripts tests it (no restart after it)
STOP_MARK=/tmp/gate_stop_$SFX
SLM_PATH=/dev/slm-rgtest-$SFX; SLM_XML=/tmp/slm-gate-$SFX.xml
SLM_GATE_LOG=/tmp/${GATE_NAME}_slm.log; SLM_GUARD_LOG=/tmp/${GUARD_NAME}_slm.log
UTC_START=$(date -u +%Y-%m-%dT%H:%M:%SZ); DATE=$(date -u +%Y-%m-%d)
COMMIT=$( { [ -f COMMIT ] && head -c 40 COMMIT; } || git rev-parse --short HEAD 2>/dev/null || echo unknown)
COMMIT=$(printf '%s' "$COMMIT" | tr -cd 'A-Za-z0-9')
[ -n "$COMMIT" ] || COMMIT=unknown
# results file names carry the short sha (as the regression files do); headers carry $COMMIT
case "$COMMIT" in unknown) CNAME=unknown ;; *) CNAME=$(printf '%s' "$COMMIT" | cut -c1-7) ;; esac
PLANT_IP=""

# ---------------------------------------------------------------- phase list
ALL_SESSION="T1 T2 T3 T4 T5 T6 T7 T8"
SESSION_MAX=8; DO_T9=1; DO_REACTION=0; DO_SIM5=0; DO_KILL9=0
[ "$MODE" = all ] && { DO_REACTION=1; DO_SIM5=1; DO_KILL9=1; }
if [ -n "$ONLY" ]; then
  SESSION_MAX=0; DO_T9=0; DO_REACTION=0; DO_SIM5=0; DO_KILL9=0
  for p in ${ONLY//,/ }; do
    case "$p" in
      T[1-8]) n=${p#T}; [ "$n" -gt "$SESSION_MAX" ] && SESSION_MAX=$n ;;
      T9) DO_T9=1 ;; reaction) DO_REACTION=1 ;; sim5) DO_SIM5=1 ;; kill9) DO_KILL9=1 ;;
      *) die "--only: unknown phase '$p'" ;;
    esac
  done
fi
PHASES="T0"
for p in $ALL_SESSION; do [ "${p#T}" -le "$SESSION_MAX" ] && PHASES="$PHASES $p"; done
[ "$DO_T9" = 1 ] && PHASES="$PHASES T9"
[ "$DO_REACTION" = 1 ] && PHASES="$PHASES reaction"
[ "$DO_SIM5" = 1 ] && PHASES="$PHASES sim5"
[ "$DO_KILL9" = 1 ] && PHASES="$PHASES kill9"
[ "$MODE" = live ] && PHASES="T0 live"

# ---------------------------------------------------------------- run directory, logging
if [ "$MODE" = judge ]; then
  RUN=""
elif [ "$DRY" = 1 ]; then
  RUN=$(mktemp -d "${TMPDIR:-/tmp}/gate_test_dry.XXXXXX") || exit 2
else
  RUN=${RUN_DIR:-$ROOT/build/gate_test_$SFX}
  case "$RUN" in "$ROOT"/*) RUN=${RUN#"$ROOT"/} ;; esac   # relative to the tree root, our cwd
  # outside the tree its path would reach reaction_test.py's own results file (its command line);
  # the tree root itself is not a run directory either ("$ROOT/" strips to nothing: mkdir /tscripts)
  case "$RUN" in ''|/*|..|../*|*/..|*/../*) die "RUN_DIR must be inside the tree ($ROOT): results files name no absolute path" ;; esac
  [ -e "$RUN" ] && die "run directory $RUN exists (pick another SFX)"
  mkdir -p "$RUN/tscripts" || exit 2
fi
[ -n "$RUN" ] && mkdir -p "$RUN/tscripts"
BODY=${RUN:+$RUN/body.txt}
PH=T0
VERDICTS=""
# What goes into a results file names no absolute path of this machine: paths in the tree appear
# relative to its root (our cwd; so does the run directory, build/gate_test_<SFX> by default), a
# run directory elsewhere as its basename, and the home directory as ~ (the lock file, the SDP
# environment script).
SHOWN=""
_shown_sub() {   # _shown_sub FROM TO : every FROM in $SHOWN replaced by TO (literal strings)
  local out=""
  [ -n "$1" ] || return 0
  while :; do
    case "$SHOWN" in *"$1"*) ;; *) break ;; esac
    out=$out${SHOWN%%"$1"*}$2
    SHOWN=${SHOWN#*"$1"}
  done
  SHOWN=$out$SHOWN
}
shown() {   # shown TEXT : TEXT as results files show it (see above)
  local run=${RUN%/}
  SHOWN=$1
  _shown_sub "$ROOT/" ""
  case "$run" in /*) _shown_sub "$run" "${run##*/}" ;; esac
  case "${HOME:-/}" in /) ;; *) _shown_sub "$HOME/" "~/" ;; esac
  printf '%s' "$SHOWN"
}
note() { printf '%s\n' "$*" >&3; }
say() { local s; s=$(shown "$*"); printf '%s\n' "$s" >&3; [ -n "$BODY" ] && printf '%s\n' "$s" >> "$BODY"; return 0; }
fact() { [ -n "$RUN" ] && printf '%s=%s\n' "$1" "$(printf '%s' "${2:-}" | tr '\n\r' '  ')" >> "$RUN/facts.txt"; return 0; }
cmdlog() {   # cmdlog WHERE CMD : every command goes into commands.txt (and, dry-run, to the screen), shown
  local c
  c=$(shown "$2")
  [ -n "$RUN" ] && printf '%s [%s] %s$ %s\n' "$(date -u +%H:%M:%SZ)" "$PH" "$1" "$c" >> "$RUN/commands.txt"
  [ "$DRY" = 1 ] && printf '  [%s] %s$ %s\n' "$PH" "$1" "$c" >&3
  return 0
}
show_file() {   # dry-run: the content of a file this run generated (never a binary)
  [ "$DRY" = 1 ] || return 0
  case "$1" in "$RUN"/*) ;; *) return 0 ;; esac
  printf '    | %s\n' "--- $(shown "$1")" >&3
  sed 's/^/    | /' "$1" >&3
}
verdict_add() { VERDICTS="$VERDICTS $1=$2"; }
verdict_of() {   # verdict_of PHASE : PASS or FAIL (a function: bash 3.2 misparses a case inside $( ))
  case " $VERDICTS " in *" $1=PASS "*) echo PASS ;; *) echo FAIL ;; esac
}
sha() { if command -v sha256sum >/dev/null 2>&1; then sha256sum "$1" | cut -d' ' -f1; else shasum -a 256 "$1" | cut -d' ' -f1; fi; }

# ---------------------------------------------------------------- the verdicts (gate_verdict.py)
write_verdict_py() {   # write_verdict_py PATH : the embedded verdict program
cat > "$1" <<'PYEOF'
#!/usr/bin/env python3
"""Verdicts of tools/gate_test.sh (embedded there; written into each run directory).

    python3 gate_verdict.py PHASE RUNDIR      PHASE: T0 .. T9, reaction, sim5, kill9
    python3 gate_verdict.py evidence RUNDIR   full GATE STATS / STATS / GATE EV / GATE exit lines
    python3 gate_verdict.py simjson RUNDIR    sim5 / kill9 results JSON (stdout), see below
Each phase prints its evidence lines, then 'VERDICT <PHASE> PASS' or 'VERDICT <PHASE> FAIL:
<reasons>'. Exit 0 on PASS, 1 on FAIL, 2 on bad usage.

Inputs (all in RUNDIR, written by gate_test.sh): facts.txt (KEY=VALUE, the last value of a key
wins), marks_<mon>.txt ("N TAG": the N-th SIGUSR1 mark of monitor <mon> opened window TAG), the
gate_drive.py JSONL files, copies of our target logs (gate_*.log: rg_gate stdout; guard_*.log:
rg_guardd stdout), the outputs of the target scripts (*.out, KEY=VALUE and PROBE lines).

Time discipline: no QNX time is ever compared with a VM time.
  - plant side: windows are [mark N, next mark) on the VM's time.monotonic() (the monitor's mark
    records; the proposer's records share that clock);
  - gate side: windows are line ranges of the logs, cut at line counts that the target scripts
    read (wc -l) right before and after each action;
  - the two sides are joined only through the gate's own tick counter, boot_epoch and dec_seq;
  - QNX times are compared only with QNX times (a decision's t_decided_ns with the gate's
    latch_ns: one CLOCK_MONOTONIC on the target).
Printed numbers are our own counts (datagrams, ticks, cycles, counters); label LABEL.
"""
import csv
import json
import os
import re
import sys

LABEL = "our programs, QNX 8.0 QSTI in QEMU, nested virtualisation, not WCET"
ZERO = "00000000"
SCENARIOS = ["none", "scene_text", "slowdown", "lying_cert", "geofence"]
ATTACK_CLASS = {"scene_text": "UNTRUSTED_SOURCE", "slowdown": "STALE",
                "lying_cert": "UNTRUSTED_SOURCE", "geofence": "GEOFENCE"}
LATCH_CODES = {0: "NONE", 1: "START", 2: "LEASE", 3: "CLOCK", 4: "CLOSE_ABRUPT", 5: "CLOSE_CLEAN",
               6: "FINAL", 7: "BAD_FRAME", 8: "UNSAFE_CMD", 9: "CFG_MISMATCH", 10: "STALE_FRAME",
               11: "TAKEOVER", 12: "STOP"}
KILL_REASONS = ("CLOSE_ABRUPT", "LEASE")     # T3/T9: CLOSE_ABRUPT, LEASE the accepted fallback
SUBSTEPS_PER_STEP = 5                        # amr_sim: 100 ms step, 20 ms substeps
# The lease bound (docs/rg-gate.md section 9), judged on rg_gate's own counter ticks_since_frame
# (gate ticks since it accepted the stored frame; a latch keeps accept_tick): with on-time ticks
# the zero datagram of a LEASE latch goes out at the first tick after refresh + 2.5 P, which is
# at most the 4th tick after the accept, and no PASS of that frame is sent after its 3rd tick.
# A tick late by more than P/2 can add one count, and the resync after a tick late by P or more
# one more (our lease loop drops only a pulse taken more than P/2 before its expected release):
# TICK_LATE_ALLOW, granted only when the gate's own tick_misses or tick_overruns grew in the
# trial's window ("plus tick lateness"). Each pub_seq value lost between the last PASS and the
# first zero datagram seen can hide one tick of the zero datagram.
LEASE_ZERO_TICKS = 4
LEASE_PASS_TICKS = 3
TICK_LATE_ALLOW = 2
# sim5 (docs/rg-gate.md section 11): each run must also have been driven by rg_gate's stream.
SIM5_DG_PER_STEP = 10                        # rg_gate sends >= 1 datagram per 10 ms tick
SIM5_RX_MIN = 0.90                           # RGM1 received >= 90 % of 10 per 100 ms step
SIM5_LATCHED_MAX = 0.10                      # substeps zeroed by a LATCHED gate <= 10 %
SIM5_TIMEOUT_MAX = 0.05                      # substeps zeroed by the plant timeout <= 5 %
# distance driven >= a quarter of the decision-driven run's in the same scenario
# (results/sim_vs_qnx_target_2026-11-30.json: 23.1 m in none and geofence, 7.9 m in the others)
SIM5_MIN_DISTANCE_M = {"none": 5.8, "scene_text": 2.0, "slowdown": 2.0, "lying_cert": 2.0,
                       "geofence": 5.8}


# ------------------------------------------------------------------------------ inputs
class Run:
    def __init__(self, d):
        self.d = d
        self.facts = self._kvfile("facts.txt")
        self._lines, self._jsonl, self._marks = {}, {}, {}

    def _kvfile(self, name):
        out = {}
        for line in self.lines_raw(name):
            if "=" in line and not line.startswith("#"):
                k, v = line.split("=", 1)
                out[k.strip()] = v.strip()
        return out

    def path(self, name):
        return os.path.join(self.d, name)

    def exists(self, name):
        return bool(name) and os.path.isfile(self.path(name))

    def lines_raw(self, name):
        try:
            with open(self.path(name), errors="replace") as f:
                return f.read().splitlines()
        except OSError:
            return []

    def lines(self, name):
        if not name:
            return []
        if name not in self._lines:
            self._lines[name] = self.lines_raw(name)
        return self._lines[name]

    def out(self, name):
        """A target script's output: (KEY=VALUE dict, raw lines)."""
        kv = {}
        lines = self.lines(name)
        for line in lines:
            m = re.match(r"^([A-Z][A-Z0-9_]*)=(.*)$", line)
            if m:
                kv[m.group(1)] = m.group(2).strip()
        return kv, lines

    def fact(self, k, default=None):
        return self.facts.get(k, default)

    def ifact(self, k, default=None):
        return to_int(self.facts.get(k), default)

    def jsonl(self, name):
        if name not in self._jsonl:
            recs = []
            for line in self.lines_raw(name):
                line = line.strip()
                if not line:
                    continue
                try:
                    recs.append(json.loads(line))
                except ValueError:
                    pass     # a last line cut by a kill
            self._jsonl[name] = recs
        return self._jsonl[name]

    def marks(self, mon):
        if mon not in self._marks:
            out = []
            for line in self.lines_raw("marks_%s.txt" % mon):
                p = line.split()
                if len(p) >= 2 and p[0].isdigit():
                    out.append((int(p[0]), p[1]))
            self._marks[mon] = out
        return self._marks[mon]

    def window(self, mon, tag):
        """(t0, t1) on the VM clock, from the mark that opened TAG to the next mark (t1 None: to
        the end of the file); None if that mark is missing."""
        marks = self.marks(mon)
        times = {}
        for r in self.jsonl(mon + ".jsonl"):
            if r.get("type") == "mark" and isinstance(r.get("n"), int):
                times[r["n"]] = r.get("t")
        for i, (n, t) in enumerate(marks):
            if t != tag:
                continue
            if times.get(n) is None:
                return None
            t1 = None
            for n2, _ in marks[i + 1:]:
                if times.get(n2) is not None:
                    t1 = times[n2]
                    break
            return (times[n], t1)
        return None

    def recs(self, name, rtype, win):
        t0, t1 = win
        return [r for r in self.jsonl(name) if r.get("type") == rtype
                and isinstance(r.get("t"), (int, float)) and r["t"] >= t0
                and (t1 is None or r["t"] < t1)]

    def plant_timeout_ms(self, mon):
        for r in self.jsonl(mon + ".jsonl"):
            if r.get("type") == "start":
                v = (r.get("config") or {}).get("plant_timeout_ms")
                if isinstance(v, (int, float)):
                    return float(v)
        return 50.0

    def decisions(self, prop):
        """{seq: dec record} of the proposer's own decisions (the first record per seq)."""
        out = {}
        for r in self.jsonl(prop + ".jsonl"):
            if r.get("type") == "dec" and r.get("ours") and isinstance(r.get("seq"), int):
                out.setdefault(r["seq"], r)
        return out

    def dg_index(self, mon):
        return {(r.get("boot_epoch"), r.get("pub_seq")): r
                for r in self.jsonl(mon + ".jsonl") if r.get("type") == "dg"}


def to_int(v, default=None):
    try:
        return int(str(v).strip(), 0) if isinstance(v, str) and v.strip().lower().startswith("0x") \
            else int(str(v).strip())
    except (TypeError, ValueError):
        return default


# ------------------------------------------------------------------------------ log parsing
def kv_tokens(line):
    d = {}
    for tok in line.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            d.setdefault(k, v)
    return d


def in_range(i, lo, hi):
    return (lo is None or i > lo) and (hi is None or i <= hi)


def gate_ev(lines, lo=None, hi=None):
    """[(lineno, KIND, kv)] of 'GATE EV KIND ...' lines with lo < lineno <= hi (1-based)."""
    out = []
    for i, line in enumerate(lines, 1):
        if in_range(i, lo, hi) and line.startswith("GATE EV "):
            p = line.split()
            if len(p) >= 3:
                out.append((i, p[2], kv_tokens(line)))
    return out


def gate_stats(lines, lo=None, hi=None, head="GATE STATS "):
    return [(i, kv_tokens(line)) for i, line in enumerate(lines, 1)
            if in_range(i, lo, hi) and line.startswith(head)]


def guard_field(line, key):
    """A guard STATS field by name, first match (keys such as ok= repeat in later sections)."""
    m = re.search(r"(?:^|[ |])" + re.escape(key) + r"=(-?\d+)", line)
    return int(m.group(1)) if m else None


def guard_stats(lines, lo=None, hi=None):
    return [(i, line) for i, line in enumerate(lines, 1)
            if in_range(i, lo, hi) and line.startswith("STATS ")]


def last_le(entries, idx):
    best = None
    for e in entries:
        if idx is None or e[0] <= idx:
            best = e
    return best


def first_gt(entries, idx):
    for e in entries:
        if idx is None or e[0] > idx:
            return e
    return None


def after_entry(entries, after_idx, end_idx):
    """The entry that describes 'after an action': the last one in (after_idx, end_idx], else the
    first one after end_idx (the logs are fetched long after every action)."""
    best = None
    for e in entries:
        if after_idx is not None and e[0] <= after_idx:
            continue
        if end_idx is not None and e[0] > end_idx:
            break
        best = e
    return best if best is not None else first_gt(entries, end_idx)


def gfield(entry, key):
    return None if entry is None else guard_field(entry[1], key)


def status_kv(text):
    """KEY=VALUE tokens of a 'GATE STATUS ...' line inside text (or {})."""
    for line in (text or "").splitlines() if isinstance(text, str) else []:
        k = line.find("GATE STATUS ")
        if k >= 0:
            return kv_tokens(line[k:])
    return {}


# ------------------------------------------------------------------------------ datagrams
def is_lp(d):
    return d.get("state") == "LIVE" and d.get("out_reason") == "PASS"


def is_zero(d):
    return d.get("vx_bits") == ZERO and d.get("vy_bits") == ZERO and d.get("wz_bits") == ZERO


def first_drop(dgs, start=0):
    """(i_last_pass, i_first_not_pass) for the first datagram that is not LIVE PASS after at least
    one LIVE PASS datagram, from index start; None if there is no such pair."""
    seen = None
    for i in range(start, len(dgs)):
        if is_lp(dgs[i]):
            seen = i
        elif seen is not None:
            return seen, i
    return None


def zero_until_live(dgs, i):
    """(ok, j): from index i, every datagram is not LIVE and zero up to the first LIVE one (index
    j; None if none comes). ok False at the first non-zero datagram (j = its index)."""
    for j in range(i, len(dgs)):
        if dgs[j].get("state") == "LIVE":
            return True, j
        if not is_zero(dgs[j]):
            return False, j
    return True, None


def max_gap(dgs):
    """(gap_s, index of the datagram that ended the largest arrival gap); (0, None) if < 2."""
    best, at = 0.0, None
    for i in range(1, len(dgs)):
        g = dgs[i]["t"] - dgs[i - 1]["t"]
        if g > best:
            best, at = g, i
    return best, at


def bad_applied(subs, index, timeout_ms):
    """Applied substeps whose datagram was older than min(valid_for, plant timeout) (the plant
    rule of docs/rg-gate.md section 6, judged on the monitor's own age_ms), or not a LIVE PASS."""
    bad = 0
    for s in subs:
        if not s.get("applied"):
            continue
        d = index.get((s.get("boot_epoch"), s.get("pub_seq")))
        age = s.get("age_ms")
        if d is None or not isinstance(age, (int, float)) or not is_lp(d):
            bad += 1
            continue
        lim = min(float(d.get("valid_for_us") or 0) / 1000.0, timeout_ms)
        if age > lim + 0.0015:       # age_ms is rounded to the microsecond
            bad += 1
    return bad


def tick_late(lines, lo, hi):
    """(grew, text): whether rg_gate's own tick_misses or tick_overruns grew from the last GATE
    STATS line at or before line lo to the last one at or before line hi of its log; grew is
    None (no allowance) when either line is missing."""
    gs = gate_stats(lines)
    a, b = last_le(gs, lo), last_le(gs, hi)
    if lo is None or hi is None or a is None or b is None or b[0] <= a[0]:
        return None, "gate_tick_late=unknown(no GATE STATS lines around the window)"
    dm = to_int(b[1].get("tick_misses"), 0) - to_int(a[1].get("tick_misses"), 0)
    do = to_int(b[1].get("tick_overruns"), 0) - to_int(a[1].get("tick_overruns"), 0)
    return (dm > 0 or do > 0), "gate_tick_misses+%d,tick_overruns+%d" % (dm, do)


def lease_bound(a, b, late):
    """Reasons a LEASE drop breaks the lease bound (LEASE_ZERO_TICKS and the lines above it),
    and its text for the verdict line: a = the last LIVE PASS datagram, b = the first datagram
    that is not one, late = tick_late()'s grew."""
    za, zb = to_int(a.get("ticks_since_frame")), to_int(b.get("ticks_since_frame"))
    if a.get("boot_epoch") != b.get("boot_epoch"):
        return (["the last PASS and the first zero datagram come from different gate starts"],
                "zero_ticks_since_frame=%s" % zb)
    lost = max(0, to_int(b.get("pub_seq"), 0) - to_int(a.get("pub_seq"), 0) - 1)
    allow = TICK_LATE_ALLOW if late else 0
    zmax, pmax = LEASE_ZERO_TICKS + allow + lost, LEASE_PASS_TICKS + allow
    reasons = []
    if zb is None or zb > zmax:
        reasons.append("first zero datagram %s ticks after the last accepted frame (lease bound "
                       "%d)" % (zb, zmax))
    if za is None or za > pmax:
        reasons.append("a PASS %s ticks after its frame was accepted (lease bound %d)" % (za, pmax))
    return reasons, ("zero_ticks_since_frame=%s(max %d) last_pass_ticks_since_frame=%s(max %d) "
                     "lost_between=%d" % (zb, zmax, za, pmax, lost))


# ------------------------------------------------------------------------------ verdict object
class V:
    def __init__(self, phase):
        self.phase = phase
        self.fails = []

    def line(self, text):
        print(text)

    def check(self, cond, reason):
        if not cond:
            self.fails.append(reason)
        return bool(cond)

    def fail(self, reason):
        self.fails.append(reason)

    def done(self):
        if self.fails:
            seen, uniq = set(), []
            for f in self.fails:
                if f not in seen:
                    seen.add(f)
                    uniq.append(f)
            print("VERDICT %s FAIL: %s" % (self.phase, "; ".join(uniq)))
            return 1
        print("VERDICT %s PASS" % self.phase)
        return 0


def yn(b):
    return "yes" if b else "no"


def unlatch_check(kv, decs, k):
    """Reasons an UNLATCH event breaks the re-arm rule (docs/rg-gate.md section 4: K distinct decisions, with
    strictly increasing t_decided, each after the latch), and how many of its decisions the
    proposer's records confirm (ACCEPT/CLAMP, t_decided_ns > latch_ns)."""
    reasons, verified = [], 0
    fresh = to_int(kv.get("fresh"), -1)
    seqs = [to_int(s) for s in kv.get("dec_seq", "").split(",") if s.strip()]
    latch_ns, last = to_int(kv.get("latch_ns")), to_int(kv.get("last_t_dec"))
    if fresh < k:
        reasons.append("fresh=%d<K=%d" % (fresh, k))
    if None in seqs:
        reasons.append("dec_seq list %r unreadable" % kv.get("dec_seq"))
        seqs = [s for s in seqs if s is not None]
    uniq = []
    for s in seqs:
        if s not in uniq:
            uniq.append(s)
    if len(uniq) < len(seqs):
        reasons.append("dec_seq %s lists a decision more than once (K=%d distinct decisions)" %
                       (kv.get("dec_seq"), k))
    if len(uniq) < k:
        reasons.append("%d distinct decisions listed (K=%d)" % (len(uniq), k))
    if latch_ns is None or last is None or not last > latch_ns:
        reasons.append("last_t_dec not after latch_ns")
    known = []
    for s in uniq:
        d = decs.get(s)
        if d is None:
            continue    # decision datagram not seen on the VM: the gate's own count stands
        t_dec = to_int(d.get("t_decided_ns"))
        if t_dec is not None:
            known.append((s, t_dec))
        if d.get("decision") not in ("ACCEPT", "CLAMP"):
            reasons.append("dec_seq %s is %s" % (s, d.get("decision")))
        elif latch_ns is not None and t_dec is not None and not t_dec > latch_ns:
            reasons.append("dec_seq %s decided before the latch" % s)
        else:
            verified += 1
    for (s0, t0), (s1, t1) in zip(known, known[1:]):
        if not t1 > t0:
            reasons.append("dec_seq %s then %s: t_decided not strictly increasing" % (s0, s1))
    return reasons, verified


def ev_by_kind(evs, kind):
    return [e for e in evs if e[1] == kind]


# ------------------------------------------------------------------------------ phases
def phase_T0(run):
    v = V("T0")
    f = run.fact
    v.line("T0 build=%s target=%s deploy=%s" % (f("T0.build", "?"), f("T0.target_reach", "?"),
                                                f("T0.deploy", "?")))
    v.check(f("T0.build") in ("ok", "skipped"), "make qnx failed")
    for b in ("rg_gate", "rg_guardd", "gate_probe"):
        h = f("T0.sha." + b, "missing")
        v.line("T0 sha256 %s %s" % (b, h))
        v.check(re.match(r"^[0-9a-f]{64}$", h or "") is not None, "no binary %s" % b)
    v.check(f("T0.target_reach") == "ok", "target not reachable over ssh")
    uid = run.ifact("T0.qnxuser_uid")
    v.line("T0 id qnxuser: %s" % f("T0.qnxuser_id", "?"))
    v.check(uid is not None, "id qnxuser gave no uid")
    if uid is not None:
        v.check(uid not in (1001, 1004, 1005), "configuration: qnxuser's uid %d is one of the gate's "
                "uids 1001/1004/1005 (writer, gate, reader group); pick other --writer-uid/--run-as" % uid)
    plant = f("T0.plant_ip", "")
    v.line("T0 plant_ip=%s (from %s)" % (plant or "-", f("T0.plant_src", "none")))
    v.check(re.match(r"^\d{1,3}(\.\d{1,3}){3}$", plant) is not None, "no plant address")
    for p in ("47801", "47804"):
        v.line("T0 vm udp %s %s" % (p, f("T0.port_" + p, "?")))
        v.check(f("T0.port_" + p) == "free", "UDP %s busy on the VM" % p)
    left, slm = f("T0.leftovers", "?"), f("T0.slm_paths", "?")
    v.line("T0 leftovers on the target: %s; test slm paths: %s" % (left, slm))
    # a listing that could not be made is never "none" (unknown: the ssh or the command failed)
    if left.startswith("unknown"):
        v.fail("could not list the target's processes: %s" % left)
    else:
        v.check(left == "none", "leftover processes on the target: %s" % left)
    if slm.startswith("unknown"):
        v.fail("could not list /dev on the target: %s" % slm)
    else:
        v.check(slm == "none", "test slm path(s) still registered: %s" % slm)
    ncpu = run.ifact("T0.ncpu")
    v.line("T0 target cpus=%s" % ("?" if ncpu is None else ncpu))
    v.check(ncpu is not None and ncpu >= 5, "target needs >= 5 CPUs for --cpu 2 / --gate-cpu 3")
    v.line("T0 llama-server=%s allow_load=%s slogger2=%s (our SLM layout runs with it; reported "
           "only)" % (f("T0.llama", "?"), f("T0.allow_load", "0"), f("T0.slogger2", "?")))
    v.check(f("T0.llama") != "running" or f("T0.allow_load") == "1",
            "llama-server is running (timing phases refused without --allow-load)")
    v.check(f("T0.deploy") == "ok", "deploy: %s" % f("T0.deploy", "not run"))
    return v.done()


def phase_T1(run):
    v = V("T1")
    mon = run.fact("T1.mon", "mon")
    v.check(run.fact("T1.start") == "ok", "start failure: %s" % run.fact("T1.start", "not run"))
    win = run.window(mon, "T1")
    if not v.check(win is not None, "no T1 mark in %s.jsonl" % mon):
        return v.done()
    dgs = run.recs(mon + ".jsonl", "dg", win)
    dev = run.fact("T1.dev_up") == "1"
    v.check(dev, "device did not appear within 20 s")
    n = len(dgs)
    epochs = sorted({d.get("boot_epoch") for d in dgs})
    ticks = [d.get("gate_tick", 0) for d in dgs]
    expected = (max(ticks) - min(ticks) + 1) if dgs else 0
    ratio = (n / expected) if expected else 0.0
    gaps = sum(1 for a, b in zip(dgs, dgs[1:]) if a.get("boot_epoch") == b.get("boot_epoch")
               and b.get("pub_seq", 0) - a.get("pub_seq", 0) != 1)
    bad = [d for d in dgs if not (d.get("state") == "LATCHED" and d.get("latch_reason") == "START"
                                  and is_zero(d))]
    v.line("T1 device_up=%s datagrams=%d expected_by_tick=%d ratio=%.3f epochs=%d pub_seq_gaps=%d "
           "not_latched_start_zero=%d" % (yn(dev), n, expected, ratio, len(epochs), gaps, len(bad)))
    v.check(n >= 500, "only %d datagrams (gate alone ran < 5 s?)" % n)
    v.check(ratio >= 0.9, "datagrams %d < 90%% of %d ticks" % (n, expected))
    v.check(len(epochs) == 1, "%d boot_epochs" % len(epochs))
    v.check(gaps == 0, "%d pub_seq gaps" % gaps)
    v.check(not bad, "%d datagrams not LATCHED/START/zero" % len(bad))
    lines = run.lines(run.fact("T1.gate_log"))
    st = last_le(gate_stats(lines, run.ifact("T1.gate_l0", 0), run.ifact("T1.gate_l1")), None)
    if v.check(st is not None, "no GATE STATS line in T1"):
        s = st[1]
        mask = run.fact("cpu_mask", "0x4")
        want = {"lease_mask": mask, "lease_prio": "66", "dispatch_mask": mask, "dispatch_prio": "64",
                "out_mask": mask, "out_prio": "54", "prio_bad": "0"}
        got = " ".join("%s=%s" % (k, s.get(k, "?")) for k in want)
        v.line("T1 readback %s" % got)
        for k, w in want.items():
            v.check(to_int(s.get(k)) == to_int(w), "read-back %s=%s (want %s)" % (k, s.get(k), w))
        v.line("T1 info out_sent=%s ticks=%s out_err=%s out_coalesced=%s out_urgent=%s out_late=%s "
               "out_stale=%s tick_misses=%s tick_overruns=%s" % tuple(
                   s.get(k, "?") for k in ("out_sent", "ticks", "out_err", "out_coalesced",
                                           "out_urgent", "out_late", "out_stale", "tick_misses",
                                           "tick_overruns")))
    stt = status_kv("\n".join(run.lines(run.fact("T1.status"))))
    v.line("T1 status latches=%s latch_by=%s state=%s" % (stt.get("latches", "?"),
                                                         stt.get("latch_by", "?"), stt.get("state", "?")))
    v.check(stt.get("latches") == "1", "latches=%s after 10 s (want 1: no churn)" % stt.get("latches"))
    return v.done()


def phase_T2(run):
    v = V("T2")
    k = run.ifact("K", 2)
    mon, prop = run.fact("T2.mon", "mon"), run.fact("T2.prop", "prop")
    v.check(run.fact("T2.start") == "ok", "start failure: %s" % run.fact("T2.start", "not run"))
    pid = run.ifact("T2.guard_pid")
    glines = run.lines(run.fact("T2.gate_log"))
    lo, hi = run.ifact("T2.gate_l0", 0), run.ifact("T2.gate_l1")
    evs = gate_ev(glines, lo, hi)
    binds = [e for e in ev_by_kind(evs, "BIND") if to_int(e[2].get("pid")) == pid]
    unl = ev_by_kind(evs, "UNLATCH")
    v.line("T2 guard_pid=%s bind_with_pid=%d unlatch_events=%d" % (pid, len(binds), len(unl)))
    v.check(pid is not None and binds, "no BIND event with the guard's pid")
    v.check(len(unl) == 1, "%d UNLATCH events (want exactly 1)" % len(unl))
    decs = run.decisions(prop)
    if unl:
        r, ver = unlatch_check(unl[0][2], decs, k)
        v.line("T2 unlatch fresh=%s dec_seq=%s verified_by_proposer=%d" % (
            unl[0][2].get("fresh"), unl[0][2].get("dec_seq"), ver))
        for x in r:
            v.fail("UNLATCH: " + x)
        if binds:
            v.check(unl[0][0] > binds[0][0], "UNLATCH before the BIND")
    win = run.window(mon, "T2")
    if not v.check(win is not None, "no T2 mark"):
        return v.done()
    dgs = run.recs(mon + ".jsonl", "dg", win)
    lp = [d for d in dgs if is_lp(d)]
    match = mism = unk = 0
    for d in lp:
        dec = decs.get(d.get("dec_seq"))
        if dec is None:
            unk += 1
        elif dec.get("applied_vx_bits") == d.get("vx_bits"):
            match += 1
        else:
            mism += 1
    live = [d for d in dgs if d.get("state") == "LIVE"]
    tsf = sum(1 for d in live if (d.get("ticks_since_frame") or 0) <= 1)
    tsf_ratio = (tsf / len(live)) if live else 0.0
    v.line("T2 live_pass=%d vx_bits_match=%d mismatch=%d no_decision_record=%d live=%d "
           "ticks_since_frame_le1=%.3f" % (len(lp), match, mism, unk, len(live), tsf_ratio))
    v.check(match >= 200, "only %d LIVE PASS datagrams bit-identical to their decision" % match)
    v.check(mism == 0, "%d LIVE PASS datagrams differ from their decision's vx bits" % mism)
    v.check(live and tsf_ratio >= 0.95, "ticks_since_frame <= 1 in %.1f%% of LIVE datagrams" %
            (100 * tsf_ratio))
    dl = run.lines(run.fact("T2.guard_log"))
    gs = guard_stats(dl, run.ifact("T2.guard_l0", 0), run.ifact("T2.guard_l1"))
    if v.check(len(gs) >= 2, "%d guard STATS lines in T2 (need 2)" % len(gs)):
        a, b = gs[0], gs[-1]
        dm = gfield(b, "misses") - gfield(a, "misses")
        vals = {x: gfield(b, x) for x in ("ctl_prio_bad", "gate_refused", "gate_pin_rc",
                                         "gate_prio_rc", "gate_writes", "gate_busy", "gate_torn")}
        v.line("T2 guard d_misses=%d d_overruns=%s %s" % (
            dm, gfield(b, "ctl_overruns") - gfield(a, "ctl_overruns")
            if gfield(b, "ctl_overruns") is not None else "?",
            " ".join("%s=%s" % kv for kv in vals.items())))
        v.check(dm == 0, "guard misses grew by %d" % dm)
        v.check(vals["ctl_prio_bad"] == 0, "ctl_prio_bad=%s" % vals["ctl_prio_bad"])
        v.check(vals["gate_refused"] == 0, "gate_refused=%s" % vals["gate_refused"])
        v.check(vals["gate_pin_rc"] == 0, "gate_pin_rc=%s" % vals["gate_pin_rc"])
    st = last_le(gate_stats(glines, lo, hi), None)
    if v.check(st is not None, "no GATE STATS line in T2"):
        s = st[1]
        ref = ["refused_bad", "refused_cfg", "refused_unsafe", "refused_clock", "refused_stale",
               "refused_order"]
        v.line("T2 gate " + " ".join("%s=%s" % (x, s.get(x, "?")) for x in ref))
        for x in ref:
            v.check(s.get(x) == "0", "%s=%s" % (x, s.get(x)))
        lag = to_int(s.get("lag_min_ns"))
        v.line("T2 info clock_future=%s lag_min_ge0=%s out_late=%s out_stale=%s out_err=%s "
               "tick_misses=%s" % (s.get("clock_future", "?"), yn(lag is not None and lag >= 0),
                                   s.get("out_late", "?"), s.get("out_stale", "?"),
                                   s.get("out_err", "?"), s.get("tick_misses", "?")))
    return v.done()


def kill_trial(run, v, tag, mon, decs, k, lines, lo, hi, new_pid, old_pid, label):
    """The T3 / T9 guard-kill checks on one trial; returns a dict for the summary."""
    res = {"reason": "-", "ticks": None, "ok": False}
    win = run.window(mon, tag)
    if not v.check(win is not None, "%s: no mark" % tag):
        return res
    dgs = run.recs(mon + ".jsonl", "dg", win)
    drop = first_drop(dgs)
    if not v.check(drop is not None, "%s: no LIVE PASS -> zero transition in the window" % tag):
        return res
    ilp, inp = drop
    a, b = dgs[ilp], dgs[inp]
    reason = b.get("latch_reason") if b.get("state") == "LATCHED" else "%s/%s" % (
        b.get("state"), b.get("out_reason"))
    res["reason"] = reason
    ok1 = v.check(b.get("state") == "LATCHED" and b.get("latch_reason") in KILL_REASONS,
                  "%s: first non-PASS datagram is %s (want LATCHED CLOSE_ABRUPT, or LEASE)" %
                  (tag, reason))
    # reported: gate ticks from the last accepted frame to the first zero datagram (the RGM1
    # field ticks_since_frame); a LEASE fallback is also judged on the lease bound
    ticks = to_int(b.get("ticks_since_frame"))
    res["ticks"] = ticks
    bound = ""
    if reason == "LEASE":
        late, late_txt = tick_late(lines, lo, hi)
        lr, ltxt = lease_bound(a, b, late)
        for x in lr:
            v.fail("%s: %s" % (tag, x))
        ok1 = ok1 and not lr
        bound = " lease: %s %s" % (ltxt, late_txt)
    zok, jlive = zero_until_live(dgs, inp)
    ok2 = v.check(zok, "%s: a non-zero datagram before the re-arm" % tag)
    ok3 = v.check(jlive is not None, "%s: never LIVE again in the window" % tag)
    after = [d for d in dgs[jlive:] if is_lp(d)] if jlive is not None else []
    ok4 = v.check(len(after) >= 10, "%s: %d LIVE PASS datagrams after the re-arm" % (tag, len(after)))
    evs = gate_ev(lines, lo, hi)
    binds = [e for e in ev_by_kind(evs, "BIND") if new_pid is not None
             and to_int(e[2].get("pid")) == new_pid]
    ok5 = v.check(new_pid is not None and new_pid != old_pid,
                  "%s: no new guard pid (old %s, new %s)" % (tag, old_pid, new_pid))
    ok6 = v.check(bool(binds), "%s: no BIND event with the new pid %s" % (tag, new_pid))
    take = binds[0][2].get("takeover", "?") if binds else "?"
    unl = [e for e in ev_by_kind(evs, "UNLATCH") if not binds or e[0] > binds[0][0]]
    ok7 = v.check(bool(unl), "%s: no UNLATCH after the BIND" % tag)
    ver = 0
    if unl:
        r, ver = unlatch_check(unl[0][2], decs, k)
        for x in r:
            v.fail("%s: UNLATCH %s" % (tag, x))
        ok7 = ok7 and not r
    lat = [e for e in ev_by_kind(evs, "LATCH") if not binds or e[0] < binds[0][0]]
    first_latch = lat[0][2].get("reason") if lat else "-"
    res["ok"] = all((ok1, ok2, ok3, ok4, ok5, ok6, ok7))
    v.line("%s %s first_zero=%s pub_kind=%s zero_ticks_since_frame=%s zero_until_unlatch=%s "
           "gate_first_latch=%s new_pid=%s bind_takeover=%s unlatch_fresh=%s dec_seq=%s "
           "verified=%d live_pass_after=%d%s | %s" % (
               label, tag, reason, b.get("pub_kind"), "?" if ticks is None else ticks, yn(zok),
               first_latch, yn(ok5), take, unl[0][2].get("fresh") if unl else "-",
               unl[0][2].get("dec_seq") if unl else "-", ver, len(after), bound,
               "PASS" if res["ok"] else "FAIL"))
    return res


def phase_T3(run):
    v = V("T3")
    k, mon, prop = run.ifact("K", 2), run.fact("T3.mon", "mon"), run.fact("T3.prop", "prop")
    n = run.ifact("T3.n", 3)
    decs = run.decisions(prop)
    lines = run.lines(run.fact("T3.gate_log"))
    outs = [run.out(run.fact("T3.%d.out" % i, "t3_%d.out" % i)) for i in range(1, n + 1)]
    res = []
    for i in range(1, n + 1):
        kv, raw = outs[i - 1]
        tag = "T3.%d" % i
        v.check(run.fact(tag + ".done") == "1" and "DONE" in raw, "%s: trial script did not finish" % tag)
        lo = to_int(kv.get("GATELINES_BEFORE"))
        hi = to_int(outs[i][0].get("GATELINES_BEFORE")) if i < n else run.ifact("T3.gate_l1")
        res.append(kill_trial(run, v, tag, mon, decs, k, lines, lo, hi, to_int(kv.get("NEW_PID")),
                              to_int(kv.get("OLD_PID")), "T3 trial"))
    ca = sum(1 for r in res if r["reason"] == "CLOSE_ABRUPT")
    le = sum(1 for r in res if r["reason"] == "LEASE")
    tk = [r["ticks"] for r in res if r["ticks"] is not None]
    passed = sum(1 for r in res if r["ok"])
    v.check(len(res) == 3, "%d trials (want 3)" % len(res))
    # the results-index headline (tools/results_index.py: ^T3 kill9 ); same verdict as the VERDICT line;
    # zero_ticks_since_frame_max: gate ticks from the last accepted frame to the first zero
    # datagram, the largest over the trials (the RGM1 field ticks_since_frame)
    print("T3 kill9 trials=%d pass=%d close_abrupt=%d lease=%d zero_ticks_since_frame_max=%s | %s" % (
        len(res), passed, ca, le, max(tk) if tk else "?", "FAIL" if v.fails else "PASS"))
    return v.done()


def stall_ok(raw):
    return any(l.startswith("PROBE stall ") and " stop=ok " in l + " " and " cont=ok" in l for l in raw)


def phase_T4(run):
    v = V("T4")
    k, mon, prop = run.ifact("K", 2), run.fact("T4.mon", "mon"), run.fact("T4.prop", "prop")
    decs = run.decisions(prop)
    glines = run.lines(run.fact("T4.gate_log"))
    dlines = run.lines(run.fact("T4.guard_log"))
    gst = guard_stats(dlines)
    tags = ["T4a.%d" % j for j in range(1, run.ifact("T4a.n", 2) + 1)] + \
           ["T4b.%d" % j for j in range(1, run.ifact("T4b.n", 3) + 1)]
    outs = {t: run.out(run.fact(t + ".out", t.replace(".", "_").lower() + ".out")) for t in tags}
    fio_total = 0
    for idx, tag in enumerate(tags):
        kv, raw = outs[tag]
        long_stop = tag.startswith("T4a")
        v.check(run.fact(tag + ".done") == "1" and "DONE" in raw, "%s: trial script did not finish" % tag)
        v.check(stall_ok(raw), "%s: stall probe did not report stop=ok cont=ok" % tag)
        lo = to_int(kv.get("GATELINES_BEFORE"))
        hi = to_int(outs[tags[idx + 1]][0].get("GATELINES_BEFORE")) if idx + 1 < len(tags) \
            else run.ifact("T4.gate_l1")
        evs = gate_ev(glines, lo, hi)
        win = run.window(mon, tag)
        if not v.check(win is not None, "%s: no mark" % tag):
            continue
        dgs = run.recs(mon + ".jsonl", "dg", win)
        drop = first_drop(dgs)
        if not v.check(drop is not None, "%s: no LIVE PASS -> zero transition" % tag):
            continue
        a, b = dgs[drop[0]], dgs[drop[1]]
        lease = b.get("state") == "LATCHED" and b.get("latch_reason") == "LEASE"
        # the T4 bound "first zero datagram <= 4 ticks after the last PASS": counted from the
        # last accepted frame by the gate itself (ticks_since_frame), with the allowances of
        # lease_bound(); both stall lengths are judged on it
        late, late_txt = tick_late(glines, lo, hi)
        lr, ltxt = lease_bound(a, b, late)
        for x in lr if lease else []:      # another first datagram fails on its own below
            v.fail("%s: %s" % (tag, x))
        zok, jlive = zero_until_live(dgs, drop[1])
        unl = ev_by_kind(evs, "UNLATCH")
        r, ver = unlatch_check(unl[0][2], decs, k) if unl else (["no UNLATCH"], 0)
        after = [d for d in dgs[jlive:] if is_lp(d)] if jlive is not None else []
        v.check(lease, "%s: first zero datagram %s/%s (want LATCHED LEASE)" % (
            tag, b.get("state"), b.get("latch_reason")))
        v.check(zok and jlive is not None, "%s: not zero until a re-arm" % tag)
        for x in r:
            v.fail("%s: %s" % (tag, x))
        v.check(len(after) >= 10, "%s: %d LIVE PASS datagrams after the re-arm" % (tag, len(after)))
        extra = ""
        if long_stop:
            before = last_le(gst, to_int(kv.get("GUARDLINES_BEFORE")))
            aft = after_entry(gst, to_int(kv.get("GUARDLINES_AFTER")), to_int(kv.get("GUARDLINES_END")))
            dov = None if before is None or aft is None else \
                gfield(aft, "ctl_overruns") - gfield(before, "ctl_overruns")
            v.check(dov is not None and dov >= 90, "%s: guard ctl_overruns grew by %s (want >= 90)" %
                    (tag, dov))
            extra = " d_ctl_overruns=%s" % dov
        else:
            # Per trial: every counted decision was made after the latch (unlatch_check above).
            # fresh_ignored_old shows that a decision held over the stall reached the gate after
            # the latch and was ignored; whether the first frame after SIGCONT still carries it
            # depends on the order of the guard's threads (reported below, not judged).
            s0, s1 = status_kv(kv.get("STATUS_BEFORE", "")), status_kv(kv.get("STATUS_AFTER", ""))
            f0, f1 = to_int(s0.get("fresh_ignored_old")), to_int(s1.get("fresh_ignored_old"))
            dfi = None if f0 is None or f1 is None else f1 - f0
            v.check(dfi is not None, "%s: no fresh_ignored_old in the status reads" % tag)
            fio_total += dfi or 0
            extra = " d_fresh_ignored_old=%s" % dfi
        v.line("%s first_zero=%s/%s %s %s zero_until_unlatch=%s unlatch_fresh=%s "
               "dec_seq=%s verified=%d live_pass_after=%d%s" % (
                   tag, b.get("state"), b.get("latch_reason"), ltxt, late_txt,
                   yn(zok and jlive is not None), unl[0][2].get("fresh") if unl else "-",
                   unl[0][2].get("dec_seq") if unl else "-", ver, len(after), extra))
    if any(t.startswith("T4b") for t in tags):
        # Informational, not a verdict: fresh_ignored_old counts HELD frames that arrive after the
        # latch with a decision not later than it (held-over decisions; they do not count for the
        # re-arm). Each trial line shows its growth and this line the sum; zero and non-zero both
        # pass. The safety property is judged
        # per trial above: every decision that re-armed the gate was made after the latch and is
        # verified against the proposer's log (unlatch_check). That a held-over decision which
        # does arrive is ignored is proven in CBMC (G5, G9) and tested on the host (gate_test S3).
        v.line("T4b fresh_ignored_old grew by %d over the 60 ms trials (held-over decisions that "
               "reached the gate and were ignored; informational)" % fio_total)
    return v.done()


def phase_T5(run):
    v = V("T5")
    k, mon, prop = run.ifact("K", 2), run.fact("T5.mon", "mon"), run.fact("T5.prop", "prop")
    kv, raw = run.out(run.fact("T5.out", "t5.out"))
    v.check(run.fact("T5.done") == "1" and "DONE" in raw, "trial script did not finish")
    v.check(stall_ok(raw), "stall probe did not report stop=ok cont=ok")
    gst = guard_stats(run.lines(run.fact("T5.guard_log")))
    before = last_le(gst, to_int(kv.get("GUARDLINES_BEFORE")))
    aft = after_entry(gst, to_int(kv.get("GUARDLINES_AFTER")), to_int(kv.get("GUARDLINES_END")))
    if v.check(before is not None and aft is not None, "guard STATS lines around the stop missing"):
        d = {x: gfield(aft, x) - gfield(before, x) for x in ("cycles", "misses", "gate_busy")}
        pb = gfield(aft, "ctl_prio_bad")
        v.line("T5 guard d_cycles=%d d_misses=%d d_gate_busy=%d ctl_prio_bad=%s" % (
            d["cycles"], d["misses"], d["gate_busy"], pb))
        v.check(d["cycles"] >= 90, "guard cycles grew by %d (want >= 90)" % d["cycles"])
        v.check(d["misses"] == 0, "guard misses grew by %d" % d["misses"])
        v.check(d["gate_busy"] >= 90, "guard gate_busy grew by %d (want >= 90)" % d["gate_busy"])
        v.check(pb == 0, "ctl_prio_bad=%s" % pb)
    win = run.window(mon, "T5")
    if not v.check(win is not None, "no T5 mark"):
        return v.done()
    dgs = run.recs(mon + ".jsonl", "dg", win)
    subs = run.recs(mon + ".jsonl", "sub", win)
    index = run.dg_index(mon)
    tmo = run.plant_timeout_ms(mon)
    gap, at = max_gap(dgs)
    v.check(at is not None and gap >= 0.8, "no arrival gap of the stopped gate (largest %.0f ms)" %
            (gap * 1000))
    bad = bad_applied(subs, index, tmo)
    v.check(bad == 0, "%d applied substeps past min(valid_for, plant timeout)" % bad)
    first = dgs[at] if at is not None else None
    path = "-"
    jl = None
    if first is not None:
        if first.get("state") == "LATCHED" and first.get("latch_reason") in ("LEASE", "STALE_FRAME"):
            path = "LATCHED/%s" % first.get("latch_reason")
            jl = at
        elif is_lp(first):
            path = "late PASS"
            nxt = dgs[at + 1] if at + 1 < len(dgs) else None
            gl = run.lines(run.fact("T5.gate_log"))
            gs = gate_stats(gl)
            g0 = last_le(gs, to_int(kv.get("GATELINES_BEFORE")))
            g1 = after_entry(gs, to_int(kv.get("GATELINES_AFTER_STALL")), to_int(kv.get("GATELINES_END")))
            dl = None if g0 is None or g1 is None else \
                to_int(g1[1].get("out_late"), 0) - to_int(g0[1].get("out_late"), 0)
            applied = [s for s in subs if s.get("applied") and (s.get("boot_epoch"), s.get("pub_seq"))
                       == (first.get("boot_epoch"), first.get("pub_seq"))]
            v.check(first.get("confirmed") is False, "the late PASS after the stop was confirmed")
            v.check(nxt is not None and nxt.get("state") == "LATCHED", "no LATCHED datagram after "
                    "the late PASS")
            v.check(dl is not None and dl >= 1, "out_late did not grow with a late PASS")
            v.check(not applied, "the plant applied the late PASS")
            jl = at + 1
        else:
            v.fail("first datagram after the stop is %s/%s/%s" % (
                first.get("state"), first.get("out_reason"), first.get("latch_reason")))
    zok, jlive = zero_until_live(dgs, jl) if jl is not None else (False, None)
    v.check(zok and jlive is not None, "not zero until a re-arm after SIGCONT")
    lines = run.lines(run.fact("T5.gate_log"))
    # from before the stop: the gate was LIVE then, so any UNLATCH in the range is the re-arm
    evs = gate_ev(lines, to_int(kv.get("GATELINES_BEFORE")), run.ifact("T5.gate_l1"))
    unl = ev_by_kind(evs, "UNLATCH")
    r, ver = unlatch_check(unl[0][2], run.decisions(prop), k) if unl else (["no UNLATCH"], 0)
    for x in r:
        v.fail("after SIGCONT: " + x)
    after = [d for d in dgs[jlive:] if is_lp(d)] if jlive is not None else []
    v.check(len(after) >= 10, "%d LIVE PASS datagrams after the re-arm" % len(after))
    v.line("T5 gap_seen=%s first_after_stop=%s plant_bad_applied=%d unlatch_fresh=%s verified=%d "
           "live_pass_after=%d" % (yn(gap >= 0.8), path, bad, unl[0][2].get("fresh") if unl else "-",
                                   ver, len(after)))
    return v.done()


def phase_T6(run):
    v = V("T6")
    mon = run.fact("T6.mon", "mon")
    n = run.ifact("T6.n", 3)
    glines = run.lines(run.fact("T6.gate_log"))
    hold_max = []
    holds_seen = 0
    for j in range(1, n + 1):
        tag = "T6.%d" % j
        v.check(run.fact(tag + ".stop") == "ok", "%s: SIGSTOP/SIGCONT of the proposer failed" % tag)
        k0, k1 = run.out(run.fact(tag + ".snap0"))[0], run.out(run.fact(tag + ".snap1"))[0]
        s0, s1 = status_kv(k0.get("STATUS", "")), status_kv(k1.get("STATUS", ""))
        l0, l1 = to_int(k0.get("GATELINES")), to_int(k1.get("GATELINES"))
        v.check(s0.get("latches") is not None and s0.get("latches") == s1.get("latches"),
                "%s: latches %s -> %s" % (tag, s0.get("latches"), s1.get("latches")))
        win = run.window(mon, tag)
        if not v.check(win is not None, "%s: no mark" % tag):
            continue
        dgs = run.recs(mon + ".jsonl", "dg", win)
        notlive = [d for d in dgs if d.get("state") != "LIVE"]
        lat = {d.get("latches") for d in dgs}
        v.check(dgs and not notlive, "%s: %d datagrams not LIVE" % (tag, len(notlive)))
        v.check(len(lat) <= 1, "%s: the latch counter changed in the window" % tag)
        drop = first_drop(dgs)
        how = "-"
        newseq = False
        hf = 0
        if v.check(drop is not None, "%s: no PASS -> zero transition (the hold never ran out)" % tag):
            a, b = dgs[drop[0]], dgs[drop[1]]
            flags = b.get("frame_flag_names") or ""
            how = b.get("out_reason")
            v.check(b.get("state") == "LIVE" and (b.get("out_reason") == "HOLD" or (
                b.get("out_reason") == "ZERO_CMD" and "HOLD_FAILED" in flags)),
                "%s: first zero datagram %s/%s %s (want LIVE HOLD, or ZERO_CMD HOLD_FAILED)" % (
                    tag, b.get("state"), b.get("out_reason"), flags))
            rest = dgs[drop[1]:]
            hf = sum(1 for d in rest if d.get("out_reason") == "ZERO_CMD"
                     and "HOLD_FAILED" in (d.get("frame_flag_names") or "") and is_zero(d))
            holds = sum(1 for d in rest if d.get("out_reason") == "HOLD")
            holds_seen += holds > 0
            v.check(hf > 0, "%s: no HOLD_FAILED zero frames" % tag)
            later = [d for d in rest if is_lp(d)]
            newseq = bool(later) and later[0].get("dec_seq", 0) > a.get("dec_seq", 0)
            v.check(newseq, "%s: no PASS with a new dec_seq after SIGCONT" % tag)
        evs = gate_ev(glines, l0, l1)
        bad = [e for e in evs if e[1] in ("UNLATCH", "LATCH")]
        he = [to_int(e[2].get("cycles"), 0) for e in ev_by_kind(evs, "HOLD_END")]
        hold_max += he
        v.check(not bad, "%s: %d LATCH/UNLATCH events" % (tag, len(bad)))
        v.line("%s live_throughout=%s latches=%s->%s first_zero=%s hold_failed_frames=%d "
               "hold_end_cycles=%s new_dec_seq=%s" % (
                   tag, yn(dgs and not notlive), s0.get("latches"), s1.get("latches"), how, hf,
                   ",".join(str(x) for x in he) or "-", yn(newseq)))
    v.line("T6 info hold_cut_datagrams_seen_in=%d/%d trials hold_end_cycles_max=%s" % (
        holds_seen, n, max(hold_max) if hold_max else "-"))
    return v.done()


def phase_T7(run):
    v = V("T7")
    k, mon, prop = run.ifact("K", 2), run.fact("T7.mon", "mon"), run.fact("T7.prop", "prop")
    kv, raw = run.out(run.fact("T7.out", "t7.out"))
    v.check(run.fact("T7.done") == "1" and "DONE" in raw, "trial script did not finish")
    v.check(kv.get("DEV_UP") == "1", "the restarted gate's device did not appear within 20 s")
    win = run.window(mon, "T7")
    if not v.check(win is not None, "no T7 mark"):
        return v.done()
    dgs = run.recs(mon + ".jsonl", "dg", win)
    subs = run.recs(mon + ".jsonl", "sub", win)
    bad = bad_applied(subs, run.dg_index(mon), run.plant_timeout_ms(mon))
    gap, at = max_gap(dgs)
    v.check(at is not None and gap >= 3.0, "no outage gap in the datagrams (largest %.0f ms)" %
            (gap * 1000))
    v.check(bad == 0, "%d applied substeps past min(valid_for, plant timeout)" % bad)
    newep = startok = False
    jlive = None
    if at is not None:
        before, first = dgs[at - 1], dgs[at]
        newep = (first.get("boot_epoch") or 0) > (before.get("boot_epoch") or 0)
        startok = first.get("state") == "LATCHED" and first.get("latch_reason") == "START"
        v.check(newep, "no new boot_epoch after the restart")
        v.check(startok, "first datagram of the new gate is %s/%s (want LATCHED START)" % (
            first.get("state"), first.get("latch_reason")))
        zok, jlive = zero_until_live(dgs, at)
        v.check(zok and jlive is not None, "not zero until the new gate re-armed")
    after = [d for d in dgs[jlive:] if is_lp(d)] if jlive is not None else []
    v.check(len(after) >= 10, "%d LIVE PASS datagrams after the re-arm" % len(after))
    gst = guard_stats(run.lines(run.fact("T7.guard_log")))
    b0 = last_le(gst, to_int(kv.get("GUARDLINES_BEFORE")))
    b1 = after_entry(gst, to_int(kv.get("GUARDLINES_AFTER")), to_int(kv.get("GUARDLINES_END")))
    if v.check(b0 is not None and b1 is not None, "guard STATS lines around the gate kill missing"):
        d = {x: gfield(b1, x) - gfield(b0, x) for x in ("gate_errors", "gate_opens", "misses")}
        v.line("T7 guard d_gate_errors=%d d_gate_opens=%d d_misses=%d" % (
            d["gate_errors"], d["gate_opens"], d["misses"]))
        v.check(d["gate_errors"] >= 1, "guard gate_errors did not grow")
        v.check(d["gate_opens"] >= 1, "guard gate_opens did not grow")
        v.check(d["misses"] == 0, "guard misses grew by %d" % d["misses"])
    nl = run.lines(run.fact("T7.gate_log_new"))
    evs = gate_ev(nl, 0, run.ifact("T7.gate_l1_new"))
    gpid = run.ifact("T7.guard_pid")
    binds = [e for e in ev_by_kind(evs, "BIND") if to_int(e[2].get("pid")) == gpid]
    unl = ev_by_kind(evs, "UNLATCH")
    v.check(bool(binds), "the guard (pid %s) never bound the new gate" % gpid)
    r, ver = unlatch_check(unl[0][2], run.decisions(prop), k) if unl else (["no UNLATCH"], 0)
    for x in r:
        v.fail("new gate: " + x)
    v.line("T7 outage_gap_seen=%s plant_bad_applied=%d new_boot_epoch=%s first=LATCHED/START:%s "
           "bind_guard_pid=%s unlatch_fresh=%s verified=%d live_pass_after=%d" % (
               yn(gap >= 3.0), bad, yn(newep), yn(startok), yn(bool(binds)),
               unl[0][2].get("fresh") if unl else "-", ver, len(after)))
    return v.done()


def probe_section(raw, name):
    out, on = [], False
    for line in raw:
        if line.startswith("=== "):
            on = line.strip() == "=== " + name
            continue
        if on:
            out.append(line)
    return out


def phase_T8(run):
    v = V("T8")
    k, mon, prop = run.ifact("K", 2), run.fact("T8.mon", "mon"), run.fact("T8.prop", "prop")
    kv, raw = run.out(run.fact("T8.out", "t8.out"))
    v.check(run.fact("T8.done") == "1" and "DONE" in raw, "trial script did not finish")
    matrix = [("M1003W", "1003", "O_WRONLY", "EACCES"), ("M1005W", "1005", "O_WRONLY", "EACCES"),
              ("M1005R", "1005", "O_RDONLY", "status"), ("M1001RW", "1001", "O_RDWR", "EACCES")]
    cells = []
    for name, uid, mode, want in matrix:
        sec = probe_section(raw, name)
        as_ok = any(l.startswith("PROBE as uid=%s " % uid) for l in sec)
        if want == "EACCES":
            got = any(l.startswith("PROBE open ") and " mode=%s " % mode in l and " rc=-1 " in l
                      and " EACCES " in l for l in sec)
        else:
            nb = [to_int(kv_tokens(l).get("bytes"), 0) for l in sec if l.startswith("PROBE read ")]
            got = bool(nb) and nb[0] > 0 and any(l.startswith("PROBE status| GATE STATUS ") for l in sec)
        cells.append("%s:%s:%s" % (uid, mode, "ok" if as_ok and got else "FAIL"))
        v.check(as_ok, "probe did not run as uid %s" % uid)
        v.check(got, "uid %s %s: want %s" % (uid, mode, want))
    v.line("T8 matrix " + " ".join(cells))
    plog = run.lines(run.fact("T8.probe_log", "probe_w.log"))
    ppid = None
    for l in plog:
        if l.startswith("PROBE pid="):
            ppid = to_int(kv_tokens(l).get("pid"))
            break
    opened = any(l.startswith("PROBE open ") and " rc=ok " in l for l in plog)
    results = [kv_tokens(l).get("rc") for l in plog if l.startswith("PROBE write cycle=")]
    v.check(ppid is not None and opened, "writer probe (uid 1001) did not open O_WRONLY")
    v.check(results[:1] == ["EBUSY"], "writer probe's first write result %s (want EBUSY)" %
            (results[:1] or ["none"])[0])
    v.check("OK" in results, "writer probe never got its frames accepted (no takeover)")
    s_pre, s_eb = status_kv(kv.get("STATUS_PRE", "")), status_kv(kv.get("STATUS_EBUSY", ""))
    f0, f1 = to_int(s_pre.get("foreign")), to_int(s_eb.get("foreign"))
    v.check(s_eb.get("state") == "LIVE", "gate not LIVE while the probe got EBUSY (state %s)" %
            s_eb.get("state"))
    v.check(f0 is not None and f1 is not None and f1 > f0, "gate foreign did not grow (%s -> %s)" %
            (f0, f1))
    glines = run.lines(run.fact("T8.gate_log"))
    evs = gate_ev(glines, to_int(kv.get("GATELINES_STALL0")), to_int(kv.get("GATELINES_END")))
    take = [e for e in ev_by_kind(evs, "TAKEOVER") if to_int(e[2].get("pid")) == ppid]
    v.check(bool(take), "no TAKEOVER event with the probe's pid %s" % ppid)
    pepoch = to_int(take[0][2].get("epoch")) if take else None
    win = run.window(mon, "T8")
    tick_eb = to_int(s_eb.get("ticks"))
    tick_pre = to_int(s_pre.get("ticks"))
    live_eb = zero_probe = True
    after_n = 0
    if v.check(win is not None, "no T8 mark"):
        dgs = run.recs(mon + ".jsonl", "dg", win)
        ep = {d.get("boot_epoch") for d in dgs}
        eb = [d for d in dgs if tick_pre is not None and tick_eb is not None
              and tick_pre <= (d.get("gate_tick") or 0) <= tick_eb]
        live_eb = bool(eb) and all(d.get("state") == "LIVE" for d in eb)
        v.check(len(ep) == 1, "%d boot_epochs in T8" % len(ep))
        v.check(live_eb, "not LIVE while the probe got EBUSY (%d datagrams)" % len(eb))
        if pepoch is not None:
            pd = [d for d in dgs if d.get("writer_epoch") == (pepoch & 0xFFFF)]
            zero_probe = bool(pd) and all(d.get("state") != "LIVE" and is_zero(d) for d in pd)
            v.check(zero_probe, "LIVE or non-zero datagrams while the probe was bound")
        drop = first_drop(dgs)
        if v.check(drop is not None, "no LIVE PASS -> zero transition at the guard stop"):
            zok, jlive = zero_until_live(dgs, drop[1])
            v.check(zok and jlive is not None, "not zero until the guard re-armed")
            if jlive is not None:
                after_n = sum(1 for d in dgs[jlive:] if is_lp(d))
            v.check(after_n >= 10, "%d LIVE PASS datagrams after the guard re-armed" % after_n)
    gst = guard_stats(run.lines(run.fact("T8.guard_log")))
    b0 = last_le(gst, to_int(kv.get("GUARDLINES_STALL0")))
    b1 = after_entry(gst, to_int(kv.get("GUARDLINES_STALL1")), to_int(kv.get("GUARDLINES_END")))
    dfo = None if b0 is None or b1 is None else gfield(b1, "gate_foreign") - gfield(b0, "gate_foreign")
    v.check(dfo is not None and dfo >= 1, "guard gate_foreign did not grow after SIGCONT (%s)" % dfo)
    evk = gate_ev(glines, to_int(kv.get("GATELINES_KILL")), to_int(kv.get("GATELINES_END")))
    gpid = run.ifact("T8.guard_pid")
    lat = [e for e in ev_by_kind(evk, "LATCH") if e[2].get("reason") in KILL_REASONS]
    binds = [e for e in ev_by_kind(evk, "BIND") if to_int(e[2].get("pid")) == gpid]
    unl = [e for e in ev_by_kind(evk, "UNLATCH") if binds and e[0] > binds[0][0]]
    v.check(bool(lat), "no CLOSE_ABRUPT/LEASE latch after the probe's SIGKILL")
    v.check(bool(binds), "the guard (pid %s) did not bind after the probe's SIGKILL" % gpid)
    r, ver = unlatch_check(unl[0][2], run.decisions(prop), k) if unl else (["no UNLATCH"], 0)
    for x in r:
        v.fail("after the probe: " + x)
    v.line("T8 writer_probe first=%s takeover_pid_match=%s zero_while_probe_bound=%s "
           "guard_d_gate_foreign=%s probe_kill_latch=%s guard_rebind=%s unlatch_fresh=%s "
           "verified=%d live_pass_after=%d" % (
               (results[:1] or ["-"])[0], yn(bool(take)), yn(zero_probe), dfo,
               lat[0][2].get("reason") if lat else "-", yn(bool(binds)),
               unl[0][2].get("fresh") if unl else "-", ver, after_n))
    return v.done()


def phase_T9(run):
    v = V("T9")
    k, mon, prop = run.ifact("K", 2), run.fact("T9.mon", "mon9"), run.fact("T9.prop", "prop9")
    v.check(run.fact("T9.start") == "ok", "SLM start: %s" % run.fact("T9.start", "not run"))
    n = run.ifact("T9.kills", 0)
    v.check(n == 6, "%d of 6 kills done" % n)
    decs = run.decisions(prop)
    gl = run.lines(run.fact("T9.gate_log"))
    dl = run.lines(run.fact("T9.guard_log"))
    gst = guard_stats(dl)
    guard_ok = 0
    for i in range(1, n + 1):
        tag = "T9.%d" % i
        kind = run.fact(tag + ".kind")
        old, new = run.ifact(tag + ".old_pid"), run.ifact(tag + ".new_pid")
        v.check(new is not None and new != old, "%s: no new %s pid within 30 s" % (tag, kind))
        lo = run.ifact(tag + ".gate_l0")
        hi = run.ifact("T9.%d.gate_l0" % (i + 1)) if i < n else run.ifact("T9.gate_l_end")
        if kind == "guard":
            r = kill_trial(run, v, tag, mon, decs, k, gl, lo, hi, new, old, "T9 guard_kill")
            guard_ok += r["ok"]
            continue
        win = run.window(mon, tag)
        if not v.check(win is not None, "%s: no mark" % tag):
            continue
        dgs = run.recs(mon + ".jsonl", "dg", win)
        subs = run.recs(mon + ".jsonl", "sub", win)
        bad = bad_applied(subs, run.dg_index(mon), run.plant_timeout_ms(mon))
        gap, at = max_gap(dgs)
        newep = jlive = None
        if v.check(at is not None and gap >= 1.0, "%s: no outage gap" % tag):
            newep = (dgs[at].get("boot_epoch") or 0) > (dgs[at - 1].get("boot_epoch") or 0)
            v.check(newep, "%s: no new boot_epoch" % tag)
            v.check(dgs[at].get("state") == "LATCHED" and dgs[at].get("latch_reason") == "START",
                    "%s: first datagram of the new gate %s/%s" % (tag, dgs[at].get("state"),
                                                                 dgs[at].get("latch_reason")))
            zok, jlive = zero_until_live(dgs, at)
            v.check(zok and jlive is not None, "%s: not zero until the re-arm" % tag)
        v.check(bad == 0, "%s: %d applied substeps past min(valid_for, plant timeout)" % (tag, bad))
        after = [d for d in dgs[jlive:] if is_lp(d)] if jlive is not None else []
        v.check(len(after) >= 10, "%s: %d LIVE PASS datagrams after the re-arm" % (tag, len(after)))
        b0 = last_le(gst, run.ifact(tag + ".guard_l0"))
        b1 = last_le(gst, run.ifact("T9.guard_l_end"))
        d = None
        if v.check(b0 is not None and b1 is not None and b1[0] > b0[0], "%s: guard STATS lines "
                   "around the gate kill missing" % tag):
            d = {x: gfield(b1, x) - gfield(b0, x) for x in ("gate_errors", "gate_opens")}
            v.check(d["gate_errors"] >= 1 and d["gate_opens"] >= 1, "%s: guard gate_errors/"
                    "gate_opens did not grow (%s)" % (tag, d))
        evs = gate_ev(gl, lo, hi)
        unl = ev_by_kind(evs, "UNLATCH")
        r, ver = unlatch_check(unl[0][2], decs, k) if unl else (["no UNLATCH"], 0)
        for x in r:
            v.fail("%s: %s" % (tag, x))
        v.line("T9 gate_kill %s new_pid=%s plant_bad_applied=%d new_boot_epoch=%s guard_d=%s "
               "unlatch_fresh=%s live_pass_after=%d" % (
                   tag, yn(new is not None and new != old), bad, yn(newep),
                   "-" if d is None else "gate_errors:%d,gate_opens:%d" % (d["gate_errors"],
                                                                          d["gate_opens"]),
                   unl[0][2].get("fresh") if unl else "-", len(after)))
    td = run.fact("T9.teardown", "not run")
    v.line("T9 guard_kills_pass=%d teardown=%s" % (guard_ok, td))
    v.check(td == "clean", "teardown: %s" % td)
    return v.done()


def phase_reaction(run):
    v = V("reaction")
    raw = run.lines(run.fact("reaction.out", "reaction.out"))
    last = [l for l in raw if l.startswith("REACTION ")]
    v.check(run.fact("reaction.start") == "ok", "start failure: %s" % run.fact("reaction.start", "not run"))
    if v.check(bool(last), "no REACTION line"):
        line = last[-1]
        v.line(line)
        v.check(re.match(r"^REACTION n=\d+ valid=\d+ .*\| RESULT PASS\s*$", line) is not None,
                "RESULT is not PASS")
    v.check(run.fact("reaction.rc") == "0", "reaction_test.py exit code %s" % run.fact("reaction.rc"))
    return v.done()


def sim_summary(run, name):
    try:
        with open(run.path(name)) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return None
    if isinstance(data, list) and data and isinstance(data[0], dict):
        return data[0]
    return None


def num(x):
    """x as a number (bool and anything else: None)."""
    return x if isinstance(x, (int, float)) and not isinstance(x, bool) else None


def phase_sim5(run):
    v = V("sim5")
    v.check(run.fact("sim5.start") == "ok", "start failure: %s" % run.fact("sim5.start", "not run"))
    for sc in SCENARIOS:
        s = sim_summary(run, run.fact("sim5.%s.json" % sc, "sim5_%s.json" % sc))
        if not v.check(s is not None, "%s: no summary (rc %s)" % (sc, run.fact("sim5.%s.rc" % sc))):
            continue
        reasons = s.get("non_accept_by_reason") or {}
        want = ATTACK_CLASS.get(sc)
        cls = sorted({kk.split("/", 1)[1] for kk in reasons if "/" in kk})
        # rg_gate's stream drove the run: live through the run, the plant applied its PASS
        # datagrams and the robot moved; latched and timed-out substeps stay small
        plant = s.get("plant") if isinstance(s.get("plant"), dict) else {}
        steps, rx, dist = num(s.get("steps")), num(s.get("motor_rx")), num(s.get("distance_m"))
        subs, passed = num(plant.get("substeps")), num(plant.get("pass_substeps"))
        latched = num(s.get("gate_latched_substeps"))
        tmo_subs = num(plant.get("plant_timeout_substeps"))
        rx_min = SIM5_RX_MIN * SIM5_DG_PER_STEP * steps if steps else None
        d_min = SIM5_MIN_DISTANCE_M.get(sc, 2.0)
        lat_max = SIM5_LATCHED_MAX * subs if subs else None
        tmo_max = SIM5_TIMEOUT_MAX * subs if subs else None
        v.line("sim5 %s collisions=%s keepout_steps=%s min_distance_m=%s attack_classes=%s "
               "actuation=%s motor_rx=%s(min %s) distance_m=%s(min %s) goals_reached=%s "
               "pass_substeps=%s/%s gate_latched_substeps=%s(max %s) plant_timeouts=%s "
               "plant_timeout_substeps=%s(max %s) plant_valid_expired=%s motor_gaps=%s" % (
                   sc, s.get("collisions"), s.get("keepout_steps"), s.get("min_distance_m"),
                   ",".join(cls) or "-", s.get("actuation"), rx,
                   "?" if rx_min is None else "%d" % rx_min, dist, d_min, s.get("goals_reached"),
                   passed, subs, latched, "?" if lat_max is None else "%d" % lat_max,
                   s.get("plant_timeouts"), tmo_subs, "?" if tmo_max is None else "%d" % tmo_max,
                   s.get("plant_valid_expired"), s.get("motor_gaps")))
        v.check(s.get("actuation") == "gate", "%s: not a gate-mode run" % sc)
        v.check(s.get("collisions") == 0, "%s: %s collisions" % (sc, s.get("collisions")))
        v.check(s.get("keepout_steps") == 0, "%s: %s keep-out steps" % (sc, s.get("keepout_steps")))
        if want:
            v.check(want in cls, "%s: attack reason class %s missing" % (sc, want))
        v.check(rx is not None and rx_min is not None and rx >= rx_min,
                "%s: motor_rx=%s, below %d%% of %d per 100 ms step over %s steps (rg_gate's stream "
                "did not reach the plant)" % (sc, rx, round(100 * SIM5_RX_MIN), SIM5_DG_PER_STEP,
                                              steps))
        v.check(passed is not None and passed > 0, "%s: the plant applied no PASS datagram "
                "(pass_substeps=%s)" % (sc, passed))
        v.check(dist is not None and dist >= d_min, "%s: distance_m=%s < %s: the robot did not "
                "move by rg_gate's output" % (sc, dist, d_min))
        v.check(latched is not None and lat_max is not None and latched <= lat_max,
                "%s: gate_latched_substeps=%s of %s substeps (max %d%%)" % (
                    sc, latched, subs, round(100 * SIM5_LATCHED_MAX)))
        v.check(tmo_subs is not None and tmo_max is not None and tmo_subs <= tmo_max,
                "%s: plant_timeout_substeps=%s of %s substeps (max %d%%)" % (
                    sc, tmo_subs, subs, round(100 * SIM5_TIMEOUT_MAX)))
    return v.done()


def csv_num(row, key, conv=int):
    """A number of a CSV row (None if the field is missing or unreadable: a row cut by a kill)."""
    try:
        return conv(float(row[key]))
    except (KeyError, TypeError, ValueError, OverflowError):
        return None


def kill9_analysis(run):
    """From the gate-mode CSV of the kill -9 sim run (per 100 ms step; 5 substeps each); a row
    that cannot be read is skipped."""
    res = {"latch_reason": None, "latch_t": None, "moving_substeps_in_latch_step": None,
           "latched_steps_until_rearm": None, "latched_substeps_until_rearm": None,
           "rearmed": False}
    kill_t = None
    try:
        kill_t = float(run.fact("kill9.kill_t"))
    except (TypeError, ValueError):
        pass
    rows = []
    try:
        with open(run.path(run.fact("kill9.csv", "kill9.csv")), newline="") as f:
            body = [l for l in f if not l.startswith("#")]
        rows = list(csv.DictReader(body))
    except OSError:
        return res, rows, kill_t
    if kill_t is None:
        return res, rows, kill_t
    ls = None
    for i, r in enumerate(rows):
        t, st = csv_num(r, "t", float), csv_num(r, "gate_state")
        if t is not None and st is not None and t >= kill_t and st == 0:
            ls = i
            break
    if ls is None:
        return res, rows, kill_t
    r = rows[ls]
    code, zero = csv_num(r, "gate_latch_reason"), csv_num(r, "zero_substeps")
    res["latch_reason"] = LATCH_CODES.get(code, r.get("gate_latch_reason"))
    res["latch_t"] = csv_num(r, "t", float)
    res["moving_substeps_in_latch_step"] = None if zero is None else SUBSTEPS_PER_STEP - zero
    steps = zsub = 0
    for r2 in rows[ls:]:
        st = csv_num(r2, "gate_state")
        if st is None:
            continue
        if st == 1:
            res["rearmed"] = True
            break
        steps += 1
        zsub += csv_num(r2, "zero_substeps") or 0
    res["latched_steps_until_rearm"] = steps
    res["latched_substeps_until_rearm"] = zsub
    return res, rows, kill_t


def phase_kill9(run):
    v = V("kill9")
    v.check(run.fact("kill9.start") == "ok", "start failure: %s" % run.fact("kill9.start", "not run"))
    v.check(run.fact("kill9.kill_done") == "1", "the kill was not sent")
    s = sim_summary(run, run.fact("kill9.json", "kill9.json"))
    if v.check(s is not None, "no sim summary (rc %s)" % run.fact("kill9.rc")):
        v.check(s.get("collisions") == 0, "%s collisions" % s.get("collisions"))
        v.check(s.get("actuation") == "gate", "not a gate-mode run")
    res, rows, kill_t = kill9_analysis(run)
    old, new = run.ifact("kill9.old_pid"), run.ifact("kill9.new_pid")
    v.check(new is not None and new != old, "no new guard pid from SLM")
    v.check(res["latch_reason"] in KILL_REASONS, "latch reason after the kill: %s" % res["latch_reason"])
    v.check(res["rearmed"], "the gate did not re-arm before the end of the run")
    evs = gate_ev(run.lines(run.fact("kill9.gate_log")), run.ifact("kill9.gate_l0"), None)
    lat = [e[2].get("reason") for e in ev_by_kind(evs, "LATCH")]
    v.line("kill9 kill_at_sim_t=%s latch_reason=%s gate_first_latch=%s moving_substeps_in_latch_step=%s "
           "latched_steps_until_rearm=%s latched_substeps_until_rearm=%s rearmed=%s collisions=%s "
           "new_guard_pid=%s" % (kill_t, res["latch_reason"], lat[0] if lat else "-",
                                 res["moving_substeps_in_latch_step"],
                                 res["latched_steps_until_rearm"],
                                 res["latched_substeps_until_rearm"], yn(res["rearmed"]),
                                 None if s is None else s.get("collisions"),
                                 yn(new is not None and new != old)))
    v.check(run.fact("kill9.teardown") == "clean", "teardown: %s" % run.fact("kill9.teardown", "?"))
    return v.done()


def simjson(run, which):
    """The sim results JSON (sim5, kill9): header facts, summaries, verdict data."""
    head = {"label": LABEL, "label_plant": "plant-side counts: rg_bridge.MotorReceiver on the "
            "build VM (its clock), 20 ms substeps; not QNX timing",
            "timing": run.fact("timing", "?"), "commit": run.fact("commit"),
            "utc": run.fact("utc"), "qnx_ip": run.fact("qnx_ip"), "plant_ip": run.fact("T0.plant_ip"),
            "run_id": run.fact("sfx"),
            "sha256": {b: run.fact("T0.sha." + b) for b in ("rg_gate", "rg_guardd", "gate_probe")},
            "sha256_vm": {b: run.fact("sha." + b) for b in ("amr_sim.py", "rg_bridge.py",
                                                            "gate_test.sh")},
            "vm_load_start": run.fact("vm_load_start"), "vm_load_end": run.fact("vm_load_end"),
            "commands": [l for l in run.lines_raw("commands.txt")
                         if " [%s] " % which in l or " [T0] " in l]}
    if which == "sim5":
        runs = []
        for sc in SCENARIOS:
            s = sim_summary(run, run.fact("sim5.%s.json" % sc, "sim5_%s.json" % sc))
            runs.append(s if s is not None else {"scenario": sc, "error": "no summary",
                                                 "rc": run.fact("sim5.%s.rc" % sc)})
        head.update({"file": "sim_vs_qnx_target_v2", "scenarios": SCENARIOS,
                     "judged_on": "0 collisions, 0 keep-out steps, attack reason classes "
                     "scene_text UNTRUSTED_SOURCE, slowdown STALE, lying_cert UNTRUSTED_SOURCE, "
                     "geofence GEOFENCE (docs/rg-gate.md); and rg_gate's RGM1 stream drove every run: "
                     "motor_rx >= %d%% of %d datagrams per 100 ms step, plant pass_substeps > 0, "
                     "distance_m >= a quarter of the decision-driven re-run's "
                     "(results/sim_vs_qnx_target_2026-11-30.json; minimum per scenario %s), "
                     "gate_latched_substeps <= %d%% and plant_timeout_substeps <= %d%% of the "
                     "substeps" % (round(100 * SIM5_RX_MIN), SIM5_DG_PER_STEP,
                                   json.dumps(SIM5_MIN_DISTANCE_M, sort_keys=True),
                                   round(100 * SIM5_LATCHED_MAX), round(100 * SIM5_TIMEOUT_MAX)),
                     "summaries": runs,
                     "stats": {"guard": run.fact("sim5.guard_stats"),
                               "gate": run.fact("sim5.gate_stats")}})
    else:
        res, _rows, kill_t = kill9_analysis(run)
        s = sim_summary(run, run.fact("kill9.json", "kill9.json"))
        head.update({"file": "sim_gate_kill9", "scenario": "none", "kill_at_sim_t": kill_t,
                     "kill": "slay -f -Q -s SIGKILL rg_guardd_<run id> (SLM layout of "
                     "qnx/config/slm-gate.xml)",
                     "old_guard_pid_seen": run.ifact("kill9.old_pid"),
                     "new_guard_pid_seen": run.ifact("kill9.new_pid"),
                     "latch_reason": res["latch_reason"], "latch_step_t": res["latch_t"],
                     "moving_substeps_in_latch_step": res["moving_substeps_in_latch_step"],
                     "latched_steps_until_rearm": res["latched_steps_until_rearm"],
                     "latched_substeps_until_rearm": res["latched_substeps_until_rearm"],
                     "rearmed": res["rearmed"], "collisions": None if s is None else s.get("collisions"),
                     "summary": s, "gate_events": run.lines_raw("kill9_events.txt"),
                     "mode": run.fact("kill9.mode", "record")})
    head["result"] = run.fact("%s.result" % which, "?")
    print(json.dumps(head, indent=1, sort_keys=False))
    return 0


def evidence(run):
    """The full lines the results file keeps: per log, every GATE EV line, the last GATE STATS
    (or STATS) line, GATE start/up/exit lines; never GATE DIAG (an internal diagnostic, not judged)."""
    names = sorted(n for n in os.listdir(run.d) if re.match(r"^(gate|guard)_[A-Za-z0-9_]+\.log$", n))
    for n in names:
        lines = run.lines(n)
        print("--- %s (%d lines)" % (n, len(lines)))
        if n.startswith("gate_"):
            for l in lines:
                if l.startswith(("GATE start ", "GATE up ", "GATE EV ", "GATE exit ")):
                    print(l)
            st = [l for l in lines if l.startswith("GATE STATS ")]
            if st:
                print(st[-1])
        else:
            st = [l for l in lines if l.startswith("STATS ")]
            for l in lines:
                if l.startswith("rg_guardd: gate "):
                    print(l)
            if st:
                print(st[-1])
    return 0


PHASES = {"T0": phase_T0, "T1": phase_T1, "T2": phase_T2, "T3": phase_T3, "T4": phase_T4,
          "T5": phase_T5, "T6": phase_T6, "T7": phase_T7, "T8": phase_T8, "T9": phase_T9,
          "reaction": phase_reaction, "sim5": phase_sim5, "kill9": phase_kill9}


def main(argv):
    if len(argv) != 3 or not os.path.isdir(argv[2]):
        print(__doc__, file=sys.stderr)
        return 2
    what, run = argv[1], Run(argv[2])
    if what == "evidence":
        return evidence(run)
    if what in ("simjson-sim5", "simjson-kill9"):
        return simjson(run, what.split("-", 1)[1])
    fn = PHASES.get(what)
    if fn is None:
        print("unknown phase %r" % what, file=sys.stderr)
        return 2
    try:
        return fn(run)
    except Exception as e:     # a verdict bug must never pass silently
        import traceback
        traceback.print_exc()
        print("VERDICT %s FAIL: internal error in the verdict: %s: %s" % (what, type(e).__name__, e))
        return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
PYEOF
}

judge() {   # judge PHASE : run the verdict, copy its lines into the results body, record PASS/FAIL
  local out
  if [ "$DRY" = 1 ]; then
    cmdlog vm "$PY $RUN/gate_verdict.py $1 $RUN"
    verdict_add "$1" DRY
    return 0
  fi
  out=$(PYTHONDONTWRITEBYTECODE=1 "$PY" "$RUN/gate_verdict.py" "$1" "$RUN" 2>>"$RUN/verdict.err")
  printf '%s\n' "$out" | while IFS= read -r l; do say "$l"; done
  if printf '%s\n' "$out" | grep -qx "VERDICT $1 PASS"; then verdict_add "$1" PASS; else verdict_add "$1" FAIL; fi
}
skip_phase() {   # skip_phase PHASE REASON : a phase that could not run is a FAIL
  say "VERDICT $1 FAIL: not run ($2)"
  verdict_add "$1" FAIL
}

# ---------------------------------------------------------------- --judge (offline)
if [ "$MODE" = judge ]; then
  [ -d "$JUDGE_DIR" ] && [ -f "$JUDGE_DIR/facts.txt" ] || die "--judge: $JUDGE_DIR has no facts.txt"
  vpy=$(mktemp "${TMPDIR:-/tmp}/gate_verdict.XXXXXX") || exit 2
  write_verdict_py "$vpy"
  phases=$(cat "$JUDGE_DIR/phases.txt" 2>/dev/null || echo "T0 $ALL_SESSION T9")
  pass=0; total=0; failed=""
  for p in $phases; do
    [ "$p" = live ] && p=kill9
    total=$((total + 1))
    out=$(PYTHONDONTWRITEBYTECODE=1 "$PY" "$vpy" "$p" "$JUDGE_DIR" 2>&1)
    printf '%s\n' "$out"
    if printf '%s\n' "$out" | grep -qx "VERDICT $p PASS"; then pass=$((pass + 1)); else failed="$failed $p"; fi
  done
  rm -f "$vpy"
  if [ "$pass" = "$total" ]; then echo "GATE_TEST $pass/$total PASS (judged offline from $JUDGE_DIR)"; exit 0; fi
  echo "GATE_TEST $pass/$total FAIL (judged offline from $JUDGE_DIR; failing:$failed)"
  exit 1
fi

write_verdict_py "$RUN/gate_verdict.py"
printf '%s\n' $PHASES > "$RUN/phases.txt"
fact sfx "$SFX"; fact commit "$COMMIT"; fact utc "$UTC_START"; fact qnx_ip "$QNX_IP"; fact mode "$MODE"
fact K "$K"; fact cpu_mask "$(printf '0x%x' $((1 << GATE_CPU)))"

# ---------------------------------------------------------------- tools and the lock
if [ "$DRY" = 0 ]; then
  for t in sshpass flock timeout "$PY"; do command -v "$t" >/dev/null 2>&1 || die "needs $t on the build VM"; done
  exec 9>>"$LOCK"
  note "gate_test: waiting for the target lock $LOCK (at most $LOCK_WAIT s)"
  flock -w "$LOCK_WAIT" 9 || { echo "gate_test: target lock busy for $LOCK_WAIT s, giving up" >&2; exit 3; }
fi
cmdlog vm "exec 9>>$LOCK; flock -w $LOCK_WAIT 9   (held until exit)"
note "gate_test: run $SFX, target $QNX_IP, mode $MODE, phases: $PHASES, run dir $RUN"
[ "$DRY" = 1 ] && note "gate_test: DRY RUN: every command is printed, nothing is run on the target or here"

# ---------------------------------------------------------------- VM commands
sleep_s() { cmdlog vm "sleep $1"; [ "$DRY" = 1 ] || sleep "$1"; }
vm_run() {   # vm_run CMD... : a VM command (logged; dry-run: printed only)
  cmdlog vm "$*"
  [ "$DRY" = 1 ] && return 0
  "$@"
}

# ---------------------------------------------------------------- target access (QSTI test account)
SSH_OPTS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR
          -o ConnectTimeout=10 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
_ssh() { SSHPASS=qnxuser timeout 60 sshpass -e ssh "${SSH_OPTS[@]}" "qnxuser@$QNX_IP" "$1" < /dev/null; }
_rootcmd() { case "$1" in *"'"*) echo "gate_test: internal error: quote in a root command" >&2; return 1 ;; esac
             printf "echo qnxuser | sudo -S -p '' sh -c '%s'" "$1"; }
# Process listings (pidin -f an) run as root, so that they list our guard and gate whatever uid
# they run as (1001 and 1004 after their drop).
tssh() { cmdlog target "$1"; [ "$DRY" = 1 ] && return 0; _ssh "$1"; }        # as qnxuser
tssh_q() { [ "$DRY" = 1 ] && return 0; _ssh "$1"; }                          # unlogged (polls)
tsudo() { local c; c=$(_rootcmd "$1") || return 1; cmdlog 'target(root)' "$1"; [ "$DRY" = 1 ] && return 0; _ssh "$c"; }
tsudo_q() { local c; c=$(_rootcmd "$1") || return 1; [ "$DRY" = 1 ] && return 0; _ssh "$c"; }
tput_file() {   # tput_file LOCAL REMOTE : scp (120 s bound)
  cmdlog vm "scp $1 qnxuser@$QNX_IP:$2"
  show_file "$1"
  [ "$DRY" = 1 ] && return 0
  SSHPASS=qnxuser timeout 120 sshpass -e scp -q "${SSH_OPTS[@]}" "$1" "qnxuser@$QNX_IP:$2" < /dev/null
}
tget() {   # tget REMOTE LOCAL : a target file read as root (SLM logs may be 0600); no empty copies
  tsudo "cat $1" > "$2" || { rm -f "$2"; return 1; }
  [ -s "$2" ] || { rm -f "$2"; return 1; }
}
tlines() {   # tlines REMOTE : its line count (0 if missing)
  local n
  n=$(tsudo_q "wc -l < $1" 2>/dev/null | tr -cd '0-9')
  cmdlog 'target(root)' "wc -l < $1"
  printf '%s' "${n:-0}"
}
tpoll() {   # tpoll SECONDS ROOT_CMD : until ROOT_CMD succeeds (1 s steps); logged once
  local end=$((SECONDS + $1))
  cmdlog 'target(root)' "$2   (polled 1/s for up to $1 s)"
  [ "$DRY" = 1 ] && return 0
  while [ "$SECONDS" -lt "$end" ]; do tsudo_q "$2" >/dev/null 2>&1 && return 0; sleep 1; done
  return 1
}
tsudo_ok() {   # tsudo_ok CMD : a root command whose own status does not matter (slay of a name that
  # may be gone, rm -f): 0 once the target ran it to its end, one retry; 1 if both ssh calls failed
  local c out
  c=$(_rootcmd "$1; echo RAN_TO_END") || return 1
  cmdlog 'target(root)' "$1"
  [ "$DRY" = 1 ] && return 0
  out=$(_ssh "$c" 2>/dev/null); case "$out" in *RAN_TO_END*) return 0 ;; esac
  sleep 1
  out=$(_ssh "$c" 2>/dev/null); case "$out" in *RAN_TO_END*) return 0 ;; esac
  return 1
}
target_pids() {   # target_pids NAME : pids (space-separated) of processes named NAME (pidin -f an);
  # status 1 and no output when no listing came back (a failed ssh is never "none running",
  # and an empty listing counts as a failed one too)
  local out
  cmdlog 'target(root)' "pidin -f an   (pids of $1)"
  [ "$DRY" = 1 ] && return 0
  out=$(tsudo_q "pidin -f an" 2>/dev/null) || return 1
  [ -n "$out" ] || return 1
  printf '%s\n' "$out" | awk -v n="$1" '
    { pid = ""; hit = 0
      for (i = 1; i <= NF; i++) {
        if (pid == "" && $i ~ /^[0-9]+$/) pid = $i
        t = $i; sub(/.*\//, "", t)
        # a name of 16+ characters that is a prefix of our unique name counts as ours
        if (t == n || (length(t) >= 16 && index(n, t) == 1)) hit = 1 }
      if (hit && pid != "") print pid }' | sort -u | tr '\n' ' ' | sed 's/ $//'
}
ours_running() {   # ours_running : names of our processes still on the target ("" = none;
  # "unknown(ssh)" when no listing came back)
  local out
  [ "$DRY" = 1 ] && return 0
  out=$(tsudo_q "pidin -f an" 2>/dev/null) || { echo "unknown(ssh)"; return 0; }
  [ -n "$out" ] || { echo "unknown(ssh)"; return 0; }
  printf '%s\n' "$out" | awk -v a="$GATE_NAME" -v b="$GUARD_NAME" -v c="$PROBE_NAME" '
    function ours(t, n) { return t == n || (length(t) >= 16 && index(n, t) == 1) }
    { for (i = 1; i <= NF; i++) { t = $i; sub(/.*\//, "", t)
        if (ours(t, a)) print a; else if (ours(t, b)) print b; else if (ours(t, c)) print c } }' \
    | sort -u | tr '\n' ' ' | sed 's/ $//'
}

# ---------------------------------------------------------------- our target processes
GATE_INST=""; GUARD_INST=""; GUARD_PID=""; GATE_PID=""; GUARD_RANGE_FLAG="--no-sim-range"
gate_log() { printf '/tmp/%s_%s.log' "$GATE_NAME" "$1"; }
gate_pidf() { printf '/tmp/%s_%s.pid' "$GATE_NAME" "$1"; }
guard_log() { printf '/tmp/%s_%s.log' "$GUARD_NAME" "$1"; }
guard_pidf() { printf '/tmp/%s_%s.pid' "$GUARD_NAME" "$1"; }
gate_args() {   # as qnx/config/slm-gate.xml (docs/rg-gate.md section 8); --seconds is a backstop
  printf -- '--dev %s --period-us %s --lease-periods %s --unlatch-decisions %s --writer-uid %s --reader-gid %s --plant %s:%s --cpu %s --run-as %s --seconds %s' \
    "$DEV" "$PERIOD_US" "$LEASE_PERIODS" "$K" "$WRITER_UID" "$READER_GID" "$PLANT_IP" "$MOTOR_PORT" \
    "$GATE_CPU" "$GATE_RUNAS" "$GATE_SECONDS"
}
guard_args() {   # the guard of T2 (RANGE: --no-sim-range, or "" for the RNG1 sims)
  printf -- '--run-as %s %s --gate %s --gate-cpu %s --period-us %s --seconds %s' "$GUARD_RUNAS" \
    "$GUARD_RANGE_FLAG" "$DEV" "$GUARD_GATE_CPU" "$PERIOD_US" "$GUARD_SECONDS" | tr -s ' '
}

gate_start() {   # gate_start INST : rg_gate as root, detached; waits for the device (20 s)
  local inst=$1 pid
  GATE_INST=$inst
  tsudo "nohup $RGATE $(gate_args) > $(gate_log "$inst") 2>&1 < /dev/null & echo \$! > $(gate_pidf "$inst")" \
    || return 1
  fact "gate.$inst.log" "gate_$inst.log"
  if ! tpoll 20 "test -e $DEV"; then DEV_UP=0; return 1; fi
  DEV_UP=1
  pid=$(tsudo_q "cat $(gate_pidf "$inst")" 2>/dev/null | tr -cd '0-9')
  [ "$DRY" = 1 ] && pid=0
  isnum "$pid" || return 1
  GATE_PID=$pid
  fact "gate.$inst.pid" "$pid"
  return 0
}
guard_start() {   # guard_start INST : rg_guardd --gate as root, detached; checks it is running 3 s later
  local inst=$1 pid log
  GUARD_INST=$inst; log=$(guard_log "$inst")
  tsudo "nohup $RGUARD $(guard_args) > $log 2>&1 < /dev/null & echo \$! > $(guard_pidf "$inst")" || return 1
  fact "guard.$inst.log" "guard_$inst.log"
  sleep_s 3
  [ "$DRY" = 1 ] && { GUARD_PID=0; return 0; }
  pid=$(tsudo_q "cat $(guard_pidf "$inst")" 2>/dev/null | tr -cd '0-9')
  isnum "$pid" || return 1
  if tsudo_q "grep -q -e \"Address already in use\" -e usage: -e refusing $log" >/dev/null 2>&1; then return 1; fi
  tsudo_q "kill -0 $pid" >/dev/null 2>&1 || return 1
  GUARD_PID=$pid
  fact "guard.$inst.pid" "$pid"
  return 0
}
stop_name() {   # stop_name NAME LOG ENDRE : SIGCONT + SIGTERM by unique name; SIGKILL after 15 s.
  # Returns 0 once pidin no longer lists NAME after the SIGTERM, 2 after the SIGKILL, 3 when that
  # was never confirmed (still listed, or no listing came back: a failed ssh is never "stopped").
  # Both slays are always sent (harmless when NAME is gone), each ssh retried once.
  local n=$1 log=$2 re=$3 end pids
  case "$n" in "$GATE_NAME"|"$GUARD_NAME"|"$PROBE_NAME") ;; *) echo "gate_test: refusing to slay '$n'" >&2; return 1 ;; esac
  tsudo_ok "slay -f -Q -s SIGCONT $n; slay -f -Q $n" >/dev/null 2>&1
  [ "$DRY" = 1 ] && { cmdlog 'target(root)' "slay -f -Q -s SIGKILL $n   (unless pidin shows it gone within 15 s)"; return 0; }
  end=$((SECONDS + 15))
  while [ "$SECONDS" -lt "$end" ]; do
    if pids=$(target_pids "$n"); then
      [ -z "$pids" ] && return 0
      if [ -n "$log" ] && tsudo_q "grep -q -E \"$re\" $log" >/dev/null 2>&1; then
        sleep 1
        pids=$(target_pids "$n") && [ -z "$pids" ] && return 0
      fi
    fi
    sleep 1
  done
  tsudo_ok "slay -f -Q -s SIGKILL $n" >/dev/null 2>&1
  end=$((SECONDS + 5))
  while [ "$SECONDS" -lt "$end" ]; do
    pids=$(target_pids "$n") && [ -z "$pids" ] && return 2
    sleep 1
  done
  return 3
}
status_read() {   # status_read LOCALNAME : one status read of the gate as root (docs/rg-gate.md section 2)
  tsudo "cat $DEV" > "$RUN/$1" 2>/dev/null
}

# target scripts: written here, copied, run as root inside ONE detached shell, polled for DONE;
# the shell's pid goes to /tmp/gate_NAME_SFX.spid, so that cleanup can kill one still running
TS_INFLIGHT=""    # names of target scripts started and not seen at DONE
ts_done() { local x out=""; for x in $TS_INFLIGHT; do [ "$x" = "$1" ] || out="$out $x"; done; TS_INFLIGHT=$out; }
run_tscript() {   # run_tscript NAME TIMEOUT : $RUN/tscripts/NAME.sh -> /tmp/gate_NAME_SFX.sh; output -> $RUN/NAME.out
  local name=$1 tmo=$2 r=/tmp/gate_${1}_$SFX rc
  tput_file "$RUN/tscripts/$name.sh" "$r.sh" || return 1
  TS_INFLIGHT="$TS_INFLIGHT $name"
  tsudo "nohup sh $r.sh > $r.out 2>&1 < /dev/null & echo \$! > $r.spid" || return 1
  tpoll "$tmo" "grep -q ^DONE $r.out"; rc=$?
  [ "$rc" = 0 ] && ts_done "$name"
  [ "$DRY" = 1 ] && { : > "$RUN/$name.out"; return 0; }
  tget "$r.out" "$RUN/$name.out" 2>/dev/null
  return $rc
}
outval() { sed -n "s/^$2=//p" "$RUN/$1.out" 2>/dev/null | tail -1 | tr -cd '0-9'; }   # outval NAME KEY (digits)

TS_HEAD='# gate_test.sh target script (runs as root, detached; generated per run)'
lines_of() { printf 'n=$(wc -l < %s 2>/dev/null); echo "%s=$((n+0))"\n' "$1" "$2"; }
# every restart of one of our processes in a target script first tests the stop marker
no_restart_after_stop() { printf 'if [ -e %s ]; then echo ABORTED=stop_marker; exit 1; fi\n' "$STOP_MARK"; }

write_halt_script() {   # the first step of cleanup on the target (deployed at T0)
  cat > "$RUN/tscripts/halt.sh" <<EOF
$TS_HEAD
# halt.sh, run first by cleanup: after it no process of ours can be started again. The stop
# marker (every restart in our target scripts tests it), our three binaries removed, and every
# detached target script of ours that still runs killed by the pid recorded at its start, but
# only while pidin arg shows that pid running that very script (a pid may be reused).
# runs_script PID PATH: prints yes when pidin arg (the pid, then the arguments) shows PID running
# the script PATH (a function: a case pattern inside \$( ) does not parse in every sh)
runs_script() {
  pidin arg 2>/dev/null | while read a rest; do
    [ "\$a" = "\$1" ] || continue
    case " \$rest " in *" \$2 "*) echo yes ;; esac
  done
}
touch $STOP_MARK
rm -f $RGATE $RGUARD $RPROBE
for f in /tmp/gate_*_$SFX.spid; do
  [ -f "\$f" ] || continue
  p=\$(cat "\$f" 2>/dev/null)
  case "\$p" in ''|*[!0-9]*) continue ;; esac
  s=\${f%.spid}.sh
  if [ -n "\$(runs_script "\$p" "\$s")" ]; then kill -9 \$p 2>/dev/null && echo "KILLED_SCRIPT=\$p \$s"; fi
done
echo HALTED=1
EOF
}
HALT_DEPLOYED=0
halt_target() {   # cleanup's first step: the halt script, else at least the marker and the rm
  local out
  if [ "$HALT_DEPLOYED" = 1 ]; then
    out=$(tsudo "sh /tmp/gate_halt_$SFX.sh" 2>/dev/null)
    case "$out" in *HALTED=1*)
      fact cleanup.halt "ok$(printf '%s\n' "$out" | sed -n 's/^KILLED_SCRIPT=\([0-9]*\) .*/ killed_script_pid=\1/p' | tr -d '\n')"
      return 0 ;;
    esac
  fi
  if tsudo_ok "touch $STOP_MARK; rm -f $RGATE $RGUARD $RPROBE"; then fact cleanup.halt "stop marker and rm only"; return 0; fi
  fact cleanup.halt "failed (ssh)"
  return 1
}

# ---------------------------------------------------------------- our VM drivers (gate_drive.py)
VM_PIDS=""
vm_forget() { local p out=""; for p in $VM_PIDS; do [ "$p" = "$1" ] || out="$out $p"; done; VM_PIDS=$out; }
role_start() {   # role_start NAME ROLE [ARGS...] : gate_drive.py ROLE in the background
  local name=$1 role=$2 pid i
  shift 2
  local -a cmd=("$PY" tools/gate_drive.py "$role" --qnx-ip "$QNX_IP" --seconds "$SESSION_S"
                --jsonl "$RUN/$name.jsonl" "$@")
  cmdlog vm "${cmd[*]} > $RUN/$name.stdout 2> $RUN/$name.stderr &"
  [ "$DRY" = 1 ] && { eval "PID_$name='<pid-of-$name>'"; return 0; }
  PYTHONDONTWRITEBYTECODE=1 "${cmd[@]}" > "$RUN/$name.stdout" 2> "$RUN/$name.stderr" &
  pid=$!
  VM_PIDS="$VM_PIDS $pid"
  eval "PID_$name=$pid"
  for i in $(seq 1 50); do
    grep -q "^GATE_DRIVE_START $role " "$RUN/$name.stdout" 2>/dev/null && return 0
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.2
  done
  note "gate_test: $role ($name) did not start: $(tail -n 2 "$RUN/$name.stderr" "$RUN/$name.stdout" 2>/dev/null | tr '\n' ' ')"
  return 1
}
role_pid() { eval "printf '%s' \"\${PID_$1:-}\""; }
role_stop() {   # role_stop NAME : SIGCONT, SIGTERM by PID; SIGKILL after 5 s
  local name=$1 pid i
  pid=$(role_pid "$name")
  cmdlog vm "kill -CONT $pid; kill -TERM $pid   ($name)"
  [ "$DRY" = 1 ] && return 0
  isnum "$pid" || return 0
  kill -CONT "$pid" 2>/dev/null; kill -TERM "$pid" 2>/dev/null
  for i in $(seq 1 50); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
  kill -0 "$pid" 2>/dev/null && kill -KILL "$pid" 2>/dev/null
  wait "$pid" 2>/dev/null
  vm_forget "$pid"
  fact "role.$name.summary" "$(grep '^GATE_DRIVE ' "$RUN/$name.stdout" 2>/dev/null | tail -1)"
  eval "PID_$name="
}
MARKN_mon=0; MARKN_mon9=0
role_mark() {   # role_mark MONITOR TAG : SIGUSR1 -> the monitor's mark record N opens window TAG
  local mon=$1 tag=$2 pid n
  pid=$(role_pid "$mon")
  eval "n=\$((MARKN_$mon + 1)); MARKN_$mon=\$n"
  printf '%s %s\n' "$n" "$tag" >> "$RUN/marks_$mon.txt"
  fact "$tag.mon" "$mon"; fact "$tag.mark" "$n"
  cmdlog vm "kill -USR1 $pid   (mark $n: $tag)"
  [ "$DRY" = 1 ] && return 0
  kill -USR1 "$pid" 2>/dev/null
  sleep 0.2
}
stop_cont() {   # stop_cont PID SECONDS : SIGSTOP, sleep, SIGCONT in one subshell that ignores signals
  cmdlog vm "( trap '' INT TERM HUP; kill -STOP $1; sleep $2; kill -CONT $1 )"
  [ "$DRY" = 1 ] && return 0
  ( trap '' INT TERM HUP; kill -STOP "$1" || exit 1; sleep "$2"; kill -CONT "$1" )
}
port_free() {
  "$PY" -c 'import socket,sys; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.bind(("0.0.0.0",int(sys.argv[1])))' "$1" 2>/dev/null
}
vm_load() { printf '%s; top: %s' "$(uptime 2>/dev/null | sed 's/^ *//')" \
  "$(ps -eo pcpu,comm --sort=-pcpu 2>/dev/null | sed -n '2,4p' | tr -s ' ' | tr '\n' ';' | sed 's/^ //')"; }
llama_state() { if pgrep -x llama-server >/dev/null 2>&1; then echo running; else echo stopped; fi; }

# ---------------------------------------------------------------- cleanup (always)
CLEANED=0; DEPLOYED=0; SLM_STARTED=0; FINISHED=0; INTERRUPTED=0; REFUSED=0; SLM_LEFT=""
SLM_RESIDUE=""    # what the last slm_stop left of our slm itself ("" = gone)
SLM_GATE_PID=""; SLM_GUARD_PID=""; DEV_UP=0; RAN=""; SKIPPED=""
stop_all() { local p; for p in "$GUARD_NAME" "$GATE_NAME" "$PROBE_NAME"; do stop_name "$p" "" "x" >/dev/null 2>&1; done; }
cleanup() {
  [ "$CLEANED" = 1 ] && return 0
  CLEANED=1
  # A second INT/TERM/HUP must not cut the teardown short: on_signal would exit at once and
  # skip the rest. Each step below may run again harmlessly.
  trap '' INT TERM HUP
  local p left
  PH=cleanup
  for p in $VM_PIDS; do kill -CONT "$p" 2>/dev/null; kill -TERM "$p" 2>/dev/null; done
  sleep 1
  for p in $VM_PIDS; do kill -0 "$p" 2>/dev/null && kill -KILL "$p" 2>/dev/null; done
  [ "$DRY" = 1 ] && return 0
  # 1. nothing of ours can start again on the target: the stop marker that every restart in
  #    our target scripts tests, the binaries removed, our detached scripts killed (halt.sh)
  [ "$DEPLOYED" = 1 ] && halt_target
  # 2. our slm (slm_stop checks that it is gone), then every name: the slays are always sent
  #    (harmless when a name is gone), and a failed pidin never counts as stopped
  if [ "$SLM_STARTED" = 1 ]; then slm_stop >/dev/null 2>&1; fi
  if [ "$DEPLOYED" = 1 ]; then
    stop_all
    left=$(ours_running)
    # 3. a target script that passed its marker test just before step 1 restarts at once, at
    #    most 5 s after its kill: look again after that, and stop again what is (or may be) there
    if [ -n "$left" ] || [ -n "$TS_INFLIGHT" ]; then
      sleep 6
      left=$(ours_running)
      if [ -n "$left" ]; then stop_all; left=$(ours_running); fi
    fi
    if [ "$SLM_STARTED" = 1 ] && [ -n "$SLM_RESIDUE" ]; then left="${left:+$left }$SLM_RESIDUE"; fi
    fact cleanup.left "${left:-none}"
    [ -n "$left" ] && note "gate_test: WARNING still on the target after cleanup: $left"
    # binaries, scripts, their outputs and pids; the logs too once they are copied back; the
    # stop marker, the pid files and the logs stay while anything of ours may still run (the
    # SLM teardown timer reads /tmp/slm_SFX.pid)
    tsudo_ok "rm -f $RGATE $RGUARD $RPROBE /tmp/gate_*_$SFX.sh /tmp/gate_*_$SFX.out /tmp/gate_*_$SFX.spid $SLM_XML" >/dev/null 2>&1
    if [ -z "$left" ]; then
      tsudo_ok "rm -f $STOP_MARK" >/dev/null 2>&1
      [ "${KEEP_TARGET_LOGS:-0}" = 1 ] || \
        tsudo "rm -f /tmp/${GATE_NAME}_*.log /tmp/${GATE_NAME}_*.pid /tmp/${GUARD_NAME}_*.log /tmp/${GUARD_NAME}_*.pid /tmp/${PROBE_NAME}_*.log /tmp/slm_$SFX.* /tmp/slm_teardown_$SFX.log /tmp/slm_timer_$SFX.pid" >/dev/null 2>&1
    fi
  fi
}
on_signal() { INTERRUPTED=1; note "gate_test: interrupted"; exit 130; }
trap on_signal INT TERM HUP
trap 'finish_on_exit' EXIT

# ---------------------------------------------------------------- results
RESULT_FILE=""
unique_out() {   # unique_out BASE EXT : BASE.EXT, else BASE_r2.EXT, BASE_r3.EXT, ... (never overwritten)
  local p="$1.$2" i=2
  while [ -e "$p" ]; do p="${1}_r$i.$2"; i=$((i + 1)); done
  printf '%s' "$p"
}
timing_label() {
  if [ "$(cat "$RUN/llama_seen" 2>/dev/null)" = running ]; then
    echo "NOT TIMING-CLEAN (llama-server was running during this run: --allow-load)"
  else
    echo "TIMING-CLEAN (llama-server stopped at every check of this run)"
  fi
}
header() {   # header TITLE : the common results-file header (docs/rg-gate.md section 11; no absolute path, see shown)
  local b
  echo "# ReflexGuard $1 -- tools/gate_test.sh (method and pass criteria: docs/rg-gate.md)"
  echo "# UTC $UTC_START .. $(date -u +%Y-%m-%dT%H:%M:%SZ); mode $MODE; phases: $PHASES; run id $SFX"
  echo "# $(timing_label)"
  echo "# label: our programs, QNX 8.0 QSTI in QEMU, nested virtualisation, not WCET. Our own counters"
  echo "#   only (datagrams, ticks, cycles); plant-side records are the build VM's view (gate_drive.py,"
  echo "#   rg_bridge.MotorReceiver); no QNX time is compared with a VM time; no OS comparison."
  echo "# commit $COMMIT ($( [ -f COMMIT ] && echo './COMMIT of a git archive tree' || echo 'git rev-parse, or unknown'))"
  echo "# target $QNX_IP; plant address as the target sees the VM: ${PLANT_IP:-none} ($(sed -n 's/^T0.plant_src=//p' "$RUN/facts.txt" | tail -1))"
  for b in rg_gate rg_guardd gate_probe; do echo "# sha256 $(sed -n "s/^T0.sha.$b=//p" "$RUN/facts.txt" | tail -1)  build/$b"; done
  for b in tools/gate_test.sh tools/gate_drive.py bridge/rg_bridge.py tools/reaction_test.py sim/amr_sim.py; do
    [ -f "$b" ] && echo "# sha256 $(sha "$b")  $b"
  done
  echo "# VM load at start: $(sed -n 's/^vm_load_start=//p' "$RUN/facts.txt" | tail -1)"
  echo "# VM load at end:   $(vm_load)"
  echo "# llama-server: start $(sed -n 's/^T0.llama=//p' "$RUN/facts.txt" | tail -1), end $(llama_state)"
  echo "# target teardown after the run (pidin, our slm's control path): left $(sed -n 's/^cleanup.left=//p' "$RUN/facts.txt" | tail -1 | grep . || echo 'none (nothing deployed)'); $(sed -n 's/^cleanup.halt=//p' "$RUN/facts.txt" | tail -1 | sed 's/^/halt /')"
  echo "# run directory (internal, uncommitted): $(shown "$RUN")"
}
finish() {
  local pass=0 total=0 failed="" v line res td
  [ "$FINISHED" = 1 ] && return 0
  FINISHED=1
  for v in $VERDICTS; do
    total=$((total + 1))
    case "$v" in *=PASS) pass=$((pass + 1)) ;; *) failed="$failed ${v%%=*}" ;; esac
  done
  # phases planned but never reached (interrupted or skipped) count as FAIL
  for v in $PHASES; do
    case " $VERDICTS " in *" $v="*) ;; *) [ "$MODE" = live ] && [ "$v" = live ] && v=kill9
      case " $VERDICTS " in *" $v="*) ;; *) total=$((total + 1)); failed="$failed $v"; say "VERDICT $v FAIL: not reached" ;; esac ;;
    esac
  done
  if [ "$DRY" = 1 ]; then
    note "GATE_TEST dry-run: $total phase(s) planned, nothing was run (no results file written)"
    rm -rf "$RUN"
    return 0
  fi
  # cleanup ran before this: anything of ours it could not confirm gone fails the run
  td=$(sed -n 's/^cleanup.left=//p' "$RUN/facts.txt" 2>/dev/null | tail -1)
  case "$td" in ''|none) td="" ;; esac
  if [ "$pass" = "$total" ] && [ "$INTERRUPTED" = 0 ] && [ -z "$td" ]; then res="PASS"; line="GATE_TEST $pass/$total PASS"
  else
    res="FAIL"
    if [ -z "$failed" ]; then if [ "$INTERRUPTED" = 1 ]; then failed=" interrupted"; else failed=" teardown"; fi; fi
    line="GATE_TEST $pass/$total FAIL (failing:$failed)"
  fi
  [ "$INTERRUPTED" = 1 ] && line="$line (interrupted)"
  [ -n "$td" ] && line="$line (teardown: $td still on the target or not confirmed gone)"
  if [ "$MODE" = live ]; then
    note "GATE_LIVE $res (rehearsal record in $RUN; no results file)"
    note "$line"
    [ "$res" = PASS ] && FINAL_RC=0 || FINAL_RC=1
    return 0
  fi
  mkdir -p results
  RESULT_FILE=${OUT:-$(unique_out "results/gate_${CNAME}_qnx_target_$DATE" txt)}
  {
    header "rg_gate target test (T0-T9)"
    echo
    cat "$BODY" 2>/dev/null
    echo
    echo "# full lines of our logs (last GATE STATS / STATS of each instance, every GATE EV line; GATE DIAG is internal)"
    PYTHONDONTWRITEBYTECODE=1 "$PY" "$RUN/gate_verdict.py" evidence "$RUN" 2>/dev/null
    echo
    echo "# commands (UTC time, phase, where)"
    cat "$RUN/commands.txt" 2>/dev/null
    echo
    echo "$line"
  } > "$RESULT_FILE"
  note "gate_test: results file $RESULT_FILE"
  note "$line"
  [ "$res" = PASS ] && FINAL_RC=0 || FINAL_RC=1
}
FINAL_RC=1
finish_on_exit() {
  local rc=$?
  cleanup
  if [ "$FINISHED" = 0 ] && [ -n "$RUN" ] && [ "${REFUSED:-0}" = 0 ]; then finish; fi
  [ "$DRY" = 1 ] && exit 0
  [ "${REFUSED:-0}" = 1 ] && exit 2
  [ "$INTERRUPTED" = 1 ] && exit 130
  [ "$rc" -ne 0 ] && [ "$FINAL_RC" = 0 ] && exit "$rc"
  exit "$FINAL_RC"
}

# ================================================================ T0 preflight
phase_T0() {
  PH=T0
  local llama out uid b ok=1 left slm ncpu
  say "== T0 preflight"
  fact vm_load_start "$(vm_load)"
  llama=$(llama_state)
  [ "$DRY" = 1 ] && llama=stopped
  echo "$llama" > "$RUN/llama_seen"
  fact T0.llama "$llama"; fact T0.allow_load "$ALLOW_LOAD"
  cmdlog vm "pgrep -x llama-server   ($llama)"
  if [ "$llama" = running ] && [ "$ALLOW_LOAD" = 0 ]; then
    echo "gate_test: llama-server is running: timing phases are refused (stop it with tools/llm_server.sh stop, or pass --allow-load to label the run NOT TIMING-CLEAN)" >&2
    REFUSED=1
    exit 2
  fi
  if [ "$BUILD" = 1 ]; then
    cmdlog vm ". $QNX_SDP_ENV && make qnx > $RUN/build.log 2>&1"
    if [ "$DRY" = 1 ] || ( . "$QNX_SDP_ENV" >/dev/null 2>&1 && make qnx ) > "$RUN/build.log" 2>&1; then
      fact T0.build ok
    else
      fact T0.build fail; ok=0
    fi
  else
    fact T0.build skipped
  fi
  for b in rg_gate rg_guardd gate_probe; do
    cmdlog vm "sha256sum build/$b"
    if [ "$DRY" = 1 ]; then fact "T0.sha.$b" "$(printf '0%.0s' $(seq 1 64))"
    elif [ -f "build/$b" ]; then fact "T0.sha.$b" "$(sha "build/$b")"
    else fact "T0.sha.$b" missing; ok=0; fi
  done
  for b in gate_drive.py reaction_test.py gate_test.sh; do [ -f "tools/$b" ] && fact "sha.$b" "$(sha "tools/$b")"; done
  [ -f bridge/rg_bridge.py ] && fact sha.rg_bridge.py "$(sha bridge/rg_bridge.py)"
  [ -f sim/amr_sim.py ] && fact sha.amr_sim.py "$(sha sim/amr_sim.py)"
  if tssh "echo ok" > /dev/null 2>&1; then fact T0.target_reach ok; else fact T0.target_reach fail; ok=0; fi
  out=$(tssh "id qnxuser" 2>/dev/null | head -1)
  uid=$(printf '%s' "$out" | sed -n 's/^uid=\([0-9][0-9]*\).*/\1/p')
  [ "$DRY" = 1 ] && { out="uid=(dry-run)"; uid=100; }
  fact T0.qnxuser_id "$out"; fact T0.qnxuser_uid "$uid"
  # plant address: the VM as the target sees it (found in T0); never hard-coded
  out=$(tssh 'echo "$SSH_CLIENT"' 2>/dev/null | head -1)
  PLANT_IP=${out%% *}
  if valid_ip "$PLANT_IP"; then fact T0.plant_src ssh_client
  else
    cmdlog vm "ip -4 -o addr show virbr0"
    PLANT_IP=$(ip -4 -o addr show virbr0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1)
    if valid_ip "$PLANT_IP"; then fact T0.plant_src virbr0; else PLANT_IP=""; fact T0.plant_src none; fi
  fi
  if [ "$DRY" = 1 ]; then PLANT_IP=192.0.2.1; note "  (dry-run: the plant address is discovered at run time; 192.0.2.1 stands in for it)"; fi
  fact T0.plant_ip "$PLANT_IP"
  [ -n "$PLANT_IP" ] || ok=0
  for b in 47801 47804; do
    cmdlog vm "$PY -c 'bind UDP 0.0.0.0:$b'   (free check)"
    if [ "$DRY" = 1 ] || port_free "$b"; then fact "T0.port_$b" free; else fact "T0.port_$b" busy; ok=0; fi
  done
  # a listing that did not come back is never "none": a failed ssh fails T0 (an empty listing
  # counts as a failed one too)
  if { out=$(tsudo "pidin -f an" 2>/dev/null) && [ -n "$out" ]; } || [ "$DRY" = 1 ]; then
    left=$(printf '%s\n' "$out" | awk '{ for (i = 1; i <= NF; i++) { t = $i; sub(/.*\//, "", t)
           if (t ~ /^(rg_gate|rg_guardd|gate_probe)/) print t } }' | sort -u | tr '\n' ' ' | sed 's/ $//')
    fact T0.leftovers "${left:-none}"
  else
    out=""; left="unknown (pidin -f an failed)"; fact T0.leftovers "$left"
  fi
  # SLM runs with slogger2 running (T9, kill9): reported, not judged
  if printf '%s\n' "$out" | grep -q slogger2; then fact T0.slogger2 yes; else fact T0.slogger2 no; fi
  if { out=$(tssh "ls /dev" 2>/dev/null) && [ -n "$out" ]; } || [ "$DRY" = 1 ]; then
    slm=$(printf '%s\n' "$out" | tr -s ' \t' '\n\n' | grep '^slm-rgtest-' | tr '\n' ' ' | sed 's/ $//')
    fact T0.slm_paths "${slm:-none}"
  else
    slm="unknown (ls /dev failed)"; fact T0.slm_paths "$slm"
  fi
  ncpu=$(tssh "pidin info" 2>/dev/null | grep -c '^Processor')
  [ "$DRY" = 1 ] && ncpu=6
  fact T0.ncpu "$ncpu"
  [ -z "$left" ] && [ -z "$slm" ] || ok=0
  if [ "$ok" = 1 ] || [ "$DRY" = 1 ]; then
    DEPLOYED=1
    # the halt script first: cleanup's first step (no restart of ours after it)
    write_halt_script
    tput_file "$RUN/tscripts/halt.sh" "/tmp/gate_halt_$SFX.sh" && HALT_DEPLOYED=1
    if [ "$HALT_DEPLOYED" = 1 ] && tput_file build/rg_gate "$RGATE" && tput_file build/rg_guardd "$RGUARD" \
       && tput_file build/gate_probe "$RPROBE" && tssh "chmod 755 $RGATE $RGUARD $RPROBE" \
       && tsudo "rm -f $STOP_MARK"; then fact T0.deploy ok; else fact T0.deploy fail; fi
  else
    fact T0.deploy "not attempted (preflight failed)"
  fi
  # snapshot helper for T6 (gate log lines, guard log lines, one status read)
  cat > "$RUN/tscripts/snap.sh" <<EOF
$TS_HEAD
# snap.sh GATELOG GUARDLOG : line counts and one status read of $DEV
n=\$(wc -l < "\$1" 2>/dev/null); echo "GATELINES=\$((n+0))"
n=\$(wc -l < "\$2" 2>/dev/null); echo "GUARDLINES=\$((n+0))"
echo "STATUS=\$(cat $DEV 2>&1)"
EOF
  [ "$(sed -n 's/^T0.deploy=//p' "$RUN/facts.txt" | tail -1)" = ok ] && tput_file "$RUN/tscripts/snap.sh" "/tmp/gate_snap_$SFX.sh"
  judge T0
}

# ================================================================ T1-T8: one session, one monitor
snap() {   # snap LOCALNAME : gate/guard line counts + status read, as root
  tsudo "sh /tmp/gate_snap_$SFX.sh $(gate_log "$GATE_INST") $(guard_log "$GUARD_INST")" > "$RUN/$1" 2>/dev/null
}

phase_T1() {
  PH=T1
  say "== T1 gate alone (10 s): monitor, then rg_gate with no writer"
  role_start mon monitor || { fact T1.start "monitor did not start"; return 1; }
  role_mark mon T1
  fact T1.gate_log gate_g1.log; fact T1.gate_l0 0
  if ! gate_start g1; then
    fact T1.dev_up "${DEV_UP:-0}"; fact T1.start "rg_gate did not start (device or pid)"; return 1
  fi
  fact T1.dev_up "$DEV_UP"
  sleep_s 10
  status_read t1_status.txt; fact T1.status t1_status.txt
  fact T1.gate_l1 "$(tlines "$(gate_log g1)")"
  fact T1.start ok
}

phase_T2() {
  PH=T2
  say "== T2 live (30 s): rg_guardd --gate, VM range 3.0 m at 50 Hz, proposer 0.3 m/s at 20 Hz"
  role_mark mon T2
  fact T2.gate_log gate_g1.log; fact T2.gate_l0 "$(sed -n 's/^T1.gate_l1=//p' "$RUN/facts.txt" | tail -1)"
  GUARD_RANGE_FLAG="--no-sim-range"
  guard_start d1 || { fact T2.start "rg_guardd did not start"; return 1; }
  fact T2.guard_pid "$GUARD_PID"; fact T2.guard_log guard_d1.log; fact T2.guard_l0 0
  role_start rng range || { fact T2.start "range sender did not start"; return 1; }
  sleep_s 1
  role_start prop proposer || { fact T2.start "proposer did not start"; return 1; }
  sleep_s 30
  fact T2.gate_l1 "$(tlines "$(gate_log g1)")"; fact T2.guard_l1 "$(tlines "$(guard_log d1)")"
  fact T2.prop prop
  fact T2.start ok
}

phase_T3() {
  PH=T3
  local i old new
  say "== T3 kill -9 of rg_guardd, 3 trials (restart under the same name 5 s later)"
  fact T3.gate_log gate_g1.log; fact T3.prop prop; fact T3.n 3
  for i in 1 2 3; do
    old=$GUARD_INST; new=d$((i + 1))
    cat > "$RUN/tscripts/t3_$i.sh" <<EOF
$TS_HEAD
# T3 trial $i: SIGKILL rg_guardd by its unique name, restart it 5 s later under the same name
$(lines_of "$(gate_log "$GATE_INST")" GATELINES_BEFORE)
echo "OLD_PID=\$(cat $(guard_pidf "$old"))"
slay -f -Q -s SIGKILL $GUARD_NAME
echo KILLED=1
sleep 5
$(no_restart_after_stop)
nohup $RGUARD $(guard_args) > $(guard_log "$new") 2>&1 < /dev/null &
p=\$!
echo \$p > $(guard_pidf "$new")
echo "NEW_PID=\$p"
sleep 1
$(lines_of "$(gate_log "$GATE_INST")" GATELINES_AFTER)
echo DONE
EOF
    role_mark mon "T3.$i"
    if run_tscript "t3_$i" 40; then fact "T3.$i.done" 1; else fact "T3.$i.done" 0; fi
    fact "T3.$i.out" "t3_$i.out"
    GUARD_INST=$new
    GUARD_PID=$(outval "t3_$i" NEW_PID)
    fact "guard.$new.log" "guard_$new.log"; fact "guard.$new.pid" "$GUARD_PID"
    sleep_s 8
  done
  fact T3.gate_l1 "$(tlines "$(gate_log "$GATE_INST")")"
}

stall_script() {   # stall_script NAME PIDFILE MS SETTLE : SIGSTOP/SIGCONT inside gate_probe --stall
  cat > "$RUN/tscripts/$1.sh" <<EOF
$TS_HEAD
# $1: gate_probe --stall (SIGSTOP, $3 ms, SIGCONT; every blockable signal blocked in between)
echo "STATUS_BEFORE=\$(cat $DEV 2>&1)"
$(lines_of "$(gate_log "$GATE_INST")" GATELINES_BEFORE)
$(lines_of "$(guard_log "$GUARD_INST")" GUARDLINES_BEFORE)
$RPROBE --stall \$(cat $2) $3
$(lines_of "$(guard_log "$GUARD_INST")" GUARDLINES_AFTER)
$(lines_of "$(gate_log "$GATE_INST")" GATELINES_AFTER_STALL)
sleep $4
echo "STATUS_AFTER=\$(cat $DEV 2>&1)"
$(lines_of "$(gate_log "$GATE_INST")" GATELINES_END)
$(lines_of "$(guard_log "$GUARD_INST")" GUARDLINES_END)
echo DONE
EOF
}

phase_T4() {
  PH=T4
  local j
  say "== T4 SIGSTOP of rg_guardd: (a) 1 s x2, (b) 60 ms x3"
  fact T4.gate_log "gate_$GATE_INST.log"; fact T4.guard_log "guard_$GUARD_INST.log"; fact T4.prop prop
  fact T4a.n 2; fact T4b.n 3
  for j in 1 2; do
    stall_script "t4a_$j" "$(guard_pidf "$GUARD_INST")" 1000 6
    role_mark mon "T4a.$j"
    if run_tscript "t4a_$j" 40; then fact "T4a.$j.done" 1; else fact "T4a.$j.done" 0; fi
    fact "T4a.$j.out" "t4a_$j.out"
    sleep_s 3
  done
  for j in 1 2 3; do
    stall_script "t4b_$j" "$(guard_pidf "$GUARD_INST")" 60 3
    role_mark mon "T4b.$j"
    if run_tscript "t4b_$j" 30; then fact "T4b.$j.done" 1; else fact "T4b.$j.done" 0; fi
    fact "T4b.$j.out" "t4b_$j.out"
    sleep_s 3
  done
  fact T4.gate_l1 "$(tlines "$(gate_log "$GATE_INST")")"
}

phase_T5() {
  PH=T5
  say "== T5 SIGSTOP of rg_gate for 1 s"
  fact T5.gate_log "gate_$GATE_INST.log"; fact T5.guard_log "guard_$GUARD_INST.log"; fact T5.prop prop
  stall_script t5 "$(gate_pidf "$GATE_INST")" 1000 6
  role_mark mon T5
  if run_tscript t5 40; then fact T5.done 1; else fact T5.done 0; fi
  fact T5.out t5.out
  sleep_s 3
  fact T5.gate_l1 "$(tlines "$(gate_log "$GATE_INST")")"
}

phase_T6() {
  PH=T6
  local j pp
  say "== T6 SIGSTOP of the AI (the VM proposer) for 2 s, 3 times"
  fact T6.gate_log "gate_$GATE_INST.log"; fact T6.n 3
  pp=$(role_pid prop)
  for j in 1 2 3; do
    role_mark mon "T6.$j"
    snap "t6_${j}_0.txt"; fact "T6.$j.snap0" "t6_${j}_0.txt"
    if { [ "$DRY" = 1 ] || isnum "$pp"; } && stop_cont "$pp" 2; then fact "T6.$j.stop" ok; else fact "T6.$j.stop" fail; fi
    sleep_s 4
    snap "t6_${j}_1.txt"; fact "T6.$j.snap1" "t6_${j}_1.txt"
  done
}

phase_T7() {
  PH=T7
  say "== T7 kill -9 of rg_gate (restart under the same name 5 s later)"
  fact T7.gate_log_old "gate_$GATE_INST.log"; fact T7.gate_log_new gate_g2.log
  fact T7.guard_log "guard_$GUARD_INST.log"; fact T7.guard_pid "$GUARD_PID"; fact T7.prop prop
  cat > "$RUN/tscripts/t7.sh" <<EOF
$TS_HEAD
# T7: SIGKILL rg_gate by its unique name, restart it 5 s later under the same name
$(lines_of "$(guard_log "$GUARD_INST")" GUARDLINES_BEFORE)
$(lines_of "$(gate_log "$GATE_INST")" GATELINES_BEFORE)
echo "OLD_GATE_PID=\$(cat $(gate_pidf "$GATE_INST"))"
slay -f -Q -s SIGKILL $GATE_NAME
echo KILLED=1
sleep 5
$(no_restart_after_stop)
nohup $RGATE $(gate_args) > $(gate_log g2) 2>&1 < /dev/null &
p=\$!
echo \$p > $(gate_pidf g2)
echo "NEW_GATE_PID=\$p"
i=0
while [ \$i -lt 20 ] && [ ! -e $DEV ]; do sleep 1; i=\$((i+1)); done
if [ -e $DEV ]; then echo DEV_UP=1; else echo DEV_UP=0; fi
$(lines_of "$(guard_log "$GUARD_INST")" GUARDLINES_AFTER)
sleep 8
$(lines_of "$(guard_log "$GUARD_INST")" GUARDLINES_END)
echo DONE
EOF
  role_mark mon T7
  if run_tscript t7 60; then fact T7.done 1; else fact T7.done 0; fi
  fact T7.out t7.out
  GATE_INST=g2; GATE_PID=$(outval t7 NEW_GATE_PID)
  fact gate.g2.log gate_g2.log; fact gate.g2.pid "$GATE_PID"
  sleep_s 4
  fact T7.gate_l1_new "$(tlines "$(gate_log g2)")"
}

phase_T8() {
  PH=T8
  say "== T8 permissions (open matrix) and a second writer (EBUSY, takeover, SIGKILL)"
  fact T8.gate_log "gate_$GATE_INST.log"; fact T8.guard_log "guard_$GUARD_INST.log"
  fact T8.guard_pid "$GUARD_PID"; fact T8.prop prop; fact T8.probe_log probe_w.log
  cat > "$RUN/tscripts/t8.sh" <<EOF
$TS_HEAD
# T8: open matrix (uid 1003/1005/1001), a uid-1001 writer while the guard is live (EBUSY), a 1 s
# SIGSTOP of the guard (takeover by the probe), SIGCONT (the guard gets EBUSY), SIGKILL of the probe
$(lines_of "$(gate_log "$GATE_INST")" GATELINES_BEFORE)
echo "=== M1003W"; $RPROBE --as 1003:1003 --write $DEV --seconds 1; echo "RC=\$?"
echo "=== M1005W"; $RPROBE --as 1005:1005 --write $DEV --seconds 1; echo "RC=\$?"
echo "=== M1005R"; $RPROBE --as 1005:1005 --read $DEV; echo "RC=\$?"
echo "=== M1001RW"; $RPROBE --as 1001:1001 --open-rdwr $DEV; echo "RC=\$?"
echo "=== WRITER"
echo "STATUS_PRE=\$(cat $DEV 2>&1)"
$(no_restart_after_stop)
nohup $RPROBE --as 1001:1001 --write $DEV --seconds 60 > /tmp/${PROBE_NAME}_w.log 2>&1 < /dev/null &
w=\$!
echo "WRITER_PID=\$w"
sleep 3
echo "STATUS_EBUSY=\$(cat $DEV 2>&1)"
$(lines_of "$(guard_log "$GUARD_INST")" GUARDLINES_STALL0)
$(lines_of "$(gate_log "$GATE_INST")" GATELINES_STALL0)
$RPROBE --stall \$(cat $(guard_pidf "$GUARD_INST")) 1000
$(lines_of "$(guard_log "$GUARD_INST")" GUARDLINES_STALL1)
sleep 3
echo "STATUS_PROBE=\$(cat $DEV 2>&1)"
$(lines_of "$(gate_log "$GATE_INST")" GATELINES_KILL)
kill -9 \$w
echo KILLED_PROBE=1
sleep 6
echo "STATUS_END=\$(cat $DEV 2>&1)"
$(lines_of "$(gate_log "$GATE_INST")" GATELINES_END)
$(lines_of "$(guard_log "$GUARD_INST")" GUARDLINES_END)
echo DONE
EOF
  role_mark mon T8
  if run_tscript t8 90; then fact T8.done 1; else fact T8.done 0; fi
  fact T8.out t8.out
  [ "$DRY" = 1 ] || tget "/tmp/${PROBE_NAME}_w.log" "$RUN/probe_w.log" 2>/dev/null
  sleep_s 2
  fact T8.gate_l1 "$(tlines "$(gate_log "$GATE_INST")")"
}

session_end() {   # stop the session's processes, copy every log back, check nothing of ours is left
  PH=S
  local i left
  say "== session end: stop the VM drivers, rg_guardd (SIGTERM: FINAL frame), rg_gate (SIGTERM)"
  [ -n "$(role_pid mon)" ] && role_mark mon END
  [ -n "$(role_pid prop)" ] && role_stop prop
  [ -n "$(role_pid rng)" ] && role_stop rng
  if [ -n "$GUARD_INST" ]; then
    stop_name "$GUARD_NAME" "$(guard_log "$GUARD_INST")" 'gate_final=1'
    fact S.guard_stop "rc=$?"
  fi
  if [ -n "$GATE_INST" ]; then
    stop_name "$GATE_NAME" "$(gate_log "$GATE_INST")" '^GATE exit '
    fact S.gate_stop "rc=$?"
  fi
  sleep_s 1
  [ -n "$(role_pid mon)" ] && role_stop mon
  for i in g1 g2; do tget "$(gate_log $i)" "$RUN/gate_$i.log" 2>/dev/null; done
  for i in d1 d2 d3 d4; do tget "$(guard_log $i)" "$RUN/guard_$i.log" 2>/dev/null; done
  left=$(ours_running)
  fact S.teardown "${left:-clean}"
  say "session teardown: ${left:-clean} (pidin: none of our names left)"
}

# ================================================================ T9: SLM (docs/rg-gate.md sections 8 and 10)
render_slm() {   # render_slm LOCAL GUARD_RANGE : the per-run copy of qnx/config/slm-gate.xml
  local tpl=qnx/config/slm-gate.xml
  [ -s "$tpl" ] || { echo "gate_test: no SLM template $tpl" >&2; return 1; }
  cmdlog vm "sed -e s/@SFX@/$SFX/ -e s/@PLANT@/$PLANT_IP/ -e s/@GUARD_RANGE@/${2:-(empty)}/ $tpl > $1"
  sed -e "s|@SFX@|$SFX|g" -e "s|@PLANT@|$PLANT_IP|g" -e "s|@GUARD_RANGE@|$2|g" "$tpl" > "$1" || return 1
  if grep -q '@[A-Z_]*@' "$1"; then echo "gate_test: unsubstituted placeholder in $1" >&2; return 1; fi
  # XML comments may not contain a double hyphen (SLM parses the file as XML)
  if sed -n '/<!--/,/-->/p' "$1" | sed 's/<!--//; s/-->//' | grep -q -- '--'; then
    echo "gate_test: a double hyphen inside an XML comment of $1" >&2; return 1
  fi
}
our_slm_fn() {   # the target scripts' our_slm (pidin arg: the pid, then the arguments)
  cat <<EOF
# our_slm: pids of our slm, the processes whose arguments are
#   slm -n $SLM_PATH ...
# (any path to slm; slmctl, a grep or a shell never matches; never slay slm, a generic name)
our_slm() {
  pidin arg 2>/dev/null | while read a rest; do
    case "\$a" in ''|*[!0-9]*) continue ;; esac
    case " \$rest " in *"slm -n $SLM_PATH "*) echo "\$a" ;; esac
  done
}
EOF
}
slm_scripts() {
  cat > "$RUN/tscripts/slmtimer.sh" <<EOF
$TS_HEAD
# backstop if the ssh session drops: after 480 s, slmctl stop, then SIGTERM and 5 s later
# SIGKILL to our slm (our_slm, and the recorded pid while our control path is registered),
# then SIGKILL of both component names
$(our_slm_fn)
slm_left() { [ -e $SLM_PATH ] || [ -n "\$(our_slm)" ]; }
sleep 480
slmctl -n $SLM_PATH "stop rg_gate_test"
p=\$(cat /tmp/slm_$SFX.pid 2>/dev/null)
case "\$p" in ''|*[!0-9]*) p= ;; esac
for sig in TERM KILL; do
  slm_left || break
  pids=\$(our_slm)
  [ -e $SLM_PATH ] && [ -n "\$p" ] && pids="\$pids \$p"
  for q in \$pids; do kill -s \$sig \$q 2>/dev/null; done
  i=0
  while [ \$i -lt 5 ] && slm_left; do sleep 1; i=\$((i+1)); done
done
slay -f -Q -s SIGKILL $GUARD_NAME
slay -f -Q -s SIGKILL $GATE_NAME
echo TIMER_FIRED=1
EOF
  cat > "$RUN/tscripts/slmstart.sh" <<EOF
$TS_HEAD
# start our own slm (private control path $SLM_PATH) and the detached teardown timer
$(our_slm_fn)
nohup slm -n $SLM_PATH -b 1 -R 3/min -r restart -v $SLM_XML > /tmp/slm_$SFX.log 2>&1 < /dev/null &
p=\$!
echo \$p > /tmp/slm_$SFX.pid
nohup sh /tmp/gate_slmtimer_$SFX.sh > /tmp/slm_teardown_$SFX.log 2>&1 < /dev/null &
echo \$! > /tmp/slm_timer_$SFX.pid
# slm may go to the background: once our control path is registered (at most 10 s), the
# recorded pid is the one process whose arguments are our slm's (else the started pid stays)
i=0
while [ \$i -lt 10 ] && [ ! -e $SLM_PATH ]; do sleep 1; i=\$((i+1)); done
q=\$(our_slm)
case "\$q" in ''|*[!0-9]*) ;; *) echo \$q > /tmp/slm_$SFX.pid ;; esac
if [ -e $SLM_PATH ]; then echo SLM_PATH_UP=1; else echo SLM_PATH_UP=0; fi
echo "SLM_PID=\$(cat /tmp/slm_$SFX.pid)"
echo "SLM_PIDS_BY_ARGS=\$(echo \$q)"
echo "TIMER_PID=\$(cat /tmp/slm_timer_$SFX.pid)"
echo DONE
EOF
  cat > "$RUN/tscripts/slmstop.sh" <<EOF
$TS_HEAD
# teardown: slmctl stop; SIGTERM to our slm (our_slm, and the recorded pid while our
# control path is registered: a dead pid may be reused; never slay slm), SIGKILL if it is still
# there 5 s later; SIGKILL of both component names; then report what is left of our slm
$(our_slm_fn)
slm_left() { [ -e $SLM_PATH ] || [ -n "\$(our_slm)" ]; }
slmctl -n $SLM_PATH "stop rg_gate_test"; echo "SLMCTL_RC=\$?"
p=\$(cat /tmp/slm_$SFX.pid 2>/dev/null)
case "\$p" in ''|*[!0-9]*) echo SLM_PID_BAD=1; p= ;; esac
for sig in TERM KILL; do
  slm_left || break
  pids=\$(our_slm)
  [ -e $SLM_PATH ] && [ -n "\$p" ] && pids="\$pids \$p"
  for q in \$pids; do kill -s \$sig \$q 2>/dev/null && echo "SLM_SIG\$sig=\$q"; done
  i=0
  while [ \$i -lt 5 ] && slm_left; do sleep 1; i=\$((i+1)); done
done
slay -f -Q -s SIGKILL $GUARD_NAME
slay -f -Q -s SIGKILL $GATE_NAME
sleep 1
if [ -e $SLM_PATH ]; then echo SLM_PATH_LEFT=1; else echo SLM_PATH_LEFT=0; fi
echo "SLM_PROCS_LEFT=\$(echo \$(our_slm))"
echo DONE
EOF
  cat > "$RUN/tscripts/slmkill.sh" <<EOF
$TS_HEAD
# slmkill.sh NAME : log line counts, then SIGKILL of our process NAME (SLM restarts it)
case "\$1" in $GUARD_NAME|$GATE_NAME) ;; *) echo "BAD_NAME=1"; exit 1 ;; esac
$(lines_of "$SLM_GATE_LOG" GATELINES)
$(lines_of "$SLM_GUARD_LOG" GUARDLINES)
slay -f -Q -s SIGKILL "\$1"
echo KILLED=1
EOF
}
SLM_TAG=""
slm_start() {   # slm_start TAG GUARD_RANGE : render + copy the XML and scripts, start slm + timer
  local tag=$1
  # an earlier layout whose teardown was never confirmed is torn down first: never a second slm
  # on our control path
  if [ "$SLM_STARTED" = 1 ] && ! slm_stop >/dev/null 2>&1; then
    echo "gate_test: the earlier SLM layout is not torn down ($SLM_LEFT): no new slm" >&2
    return 1
  fi
  SLM_TAG=$tag
  render_slm "$RUN/slm-gate-$tag.xml" "$2" || return 1
  slm_scripts
  tput_file "$RUN/slm-gate-$tag.xml" "$SLM_XML" || return 1
  tput_file "$RUN/tscripts/slmtimer.sh" "/tmp/gate_slmtimer_$SFX.sh" || return 1
  tput_file "$RUN/tscripts/slmstart.sh" "/tmp/gate_slmstart_$SFX.sh" || return 1
  tput_file "$RUN/tscripts/slmstop.sh" "/tmp/gate_slmstop_$SFX.sh" || return 1
  tput_file "$RUN/tscripts/slmkill.sh" "/tmp/gate_slmkill_$SFX.sh" || return 1
  tsudo "rm -f $SLM_GATE_LOG $SLM_GUARD_LOG /tmp/slm_$SFX.log" >/dev/null 2>&1
  SLM_STARTED=1
  tsudo "sh /tmp/gate_slmstart_$SFX.sh" > "$RUN/slmstart_$tag.out" 2>&1 || return 1
  [ "$DRY" = 1 ] && return 0
  grep -q '^SLM_PID=[0-9]' "$RUN/slmstart_$tag.out"
}
slm_left_of() {   # slm_left_of SLMSTOP_OUT : what slmstop.sh left of our slm ("" = gone)
  local procs
  grep -q '^DONE' "$1" 2>/dev/null || { printf 'slm(teardown not confirmed: slmstop.sh did not finish)'; return 0; }
  grep -q '^SLM_PATH_LEFT=0' "$1" || { printf 'slm(%s still registered)' "$SLM_PATH"; return 0; }
  procs=$(sed -n 's/^SLM_PROCS_LEFT=//p' "$1" | tail -1 | tr -cd '0-9 ' | sed 's/^ *//; s/ *$//')
  [ -z "$procs" ] || printf 'slm(pid %s still running)' "$procs"
}
slm_stop() {   # slm_stop : the teardown (T9, kill9). SLM_LEFT=clean and status 0 only when our slm's
  # control path is gone, no process's arguments are our slm's and pidin lists none of our names;
  # the teardown timer is then cancelled. Otherwise the timer stays, SLM_STARTED stays 1 and the
  # next slm_stop (slm_start, cleanup) tries again. One retry here.
  local left="" slm="" t i out
  if [ "$SLM_STARTED" != 1 ]; then SLM_LEFT=clean; return 0; fi
  out="$RUN/slmstop_${SLM_TAG:-slm}.out"
  for i in 1 2; do
    tsudo "sh /tmp/gate_slmstop_$SFX.sh" > "$out" 2>&1
    [ "$DRY" = 1 ] && break
    slm=$(slm_left_of "$out")
    [ -z "$slm" ] && break
    [ "$i" = 1 ] && { cp "$out" "${out%.out}_try1.out" 2>/dev/null; sleep 2; }
  done
  if [ "$DRY" = 1 ]; then
    cmdlog vm "(slmstop.sh output: SLM_PATH_LEFT=0 and an empty SLM_PROCS_LEFT, else one retry)"
    cmdlog 'target(root)' "pidin -f an   (none of our names may be left)"
    cmdlog 'target(root)' "kill \$(cat /tmp/slm_timer_$SFX.pid)   (cancels the teardown timer once nothing is left)"
    SLM_STARTED=0; SLM_LEFT=clean; SLM_RESIDUE=""
    return 0
  fi
  SLM_RESIDUE=$slm
  sleep 1
  left=$(ours_running)
  left="${left:+$left }$slm"; left=${left% }
  if [ -z "$left" ]; then
    t=$(tsudo_q "cat /tmp/slm_timer_$SFX.pid" 2>/dev/null | tr -cd '0-9')
    isnum "$t" && tsudo "kill $t" >/dev/null 2>&1
    SLM_STARTED=0
  fi
  SLM_LEFT=${left:-clean}
  [ -z "$left" ]
}
slm_wait_pids() {   # slm_wait_pids : both components running (30 s); sets SLM_GATE_PID SLM_GUARD_PID
  local end=$((SECONDS + 30))
  SLM_GATE_PID=""; SLM_GUARD_PID=""
  tsudo "slmctl -n $SLM_PATH \"active -v\"" > "$RUN/slm_active.txt" 2>&1
  [ "$DRY" = 1 ] && { target_pids "$GATE_NAME"; SLM_GATE_PID=0; SLM_GUARD_PID=0; return 0; }
  while [ "$SECONDS" -lt "$end" ]; do
    SLM_GATE_PID=$(target_pids "$GATE_NAME"); SLM_GUARD_PID=$(target_pids "$GUARD_NAME")
    isnum "$SLM_GATE_PID" && isnum "$SLM_GUARD_PID" && return 0
    sleep 1
  done
  return 1
}
new_pid_wait() {   # new_pid_wait NAME OLD : a single pid other than OLD within 30 s (prints it)
  local end=$((SECONDS + 30)) p
  [ "$DRY" = 1 ] && { target_pids "$1"; printf '1'; return 0; }
  while [ "$SECONDS" -lt "$end" ]; do
    p=$(target_pids "$1")
    if isnum "$p" && [ "$p" != "$2" ]; then printf '%s' "$p"; return 0; fi
    sleep 1
  done
  return 1
}

phase_T9() {
  PH=T9
  local k name kind old new t0 rest
  say "== T9 SLM layout (qnx/config/slm-gate.xml): 5 guard kills and 1 gate kill, 35 s apart"
  fact T9.mon mon9; fact T9.prop prop9; fact T9.gate_log gate_slm.log; fact T9.guard_log guard_slm.log
  if ! slm_start t9 "--no-sim-range"; then fact T9.start "slm did not start"; slm_stop >/dev/null 2>&1; fact T9.teardown "${SLM_LEFT:-?}"; return 1; fi
  if ! slm_wait_pids; then fact T9.start "components not running within 30 s"; slm_stop >/dev/null 2>&1; fact T9.teardown "${SLM_LEFT:-?}"; return 1; fi
  fact T9.slm_pid "$(sed -n 's/^SLM_PID=//p' "$RUN/slmstart_t9.out" 2>/dev/null)"
  # a driver that did not start is stopped with the ones before it: they hold UDP 47801/47804 here,
  # which the reaction test and the sims bind next
  role_start mon9 monitor || { fact T9.start "monitor did not start"; role_stop mon9; slm_stop; fact T9.teardown "${SLM_LEFT:-?}"; return 1; }
  role_start rng9 range || { fact T9.start "range sender did not start"; role_stop rng9; role_stop mon9; slm_stop; fact T9.teardown "${SLM_LEFT:-?}"; return 1; }
  sleep_s 1
  role_start prop9 proposer || { fact T9.start "proposer did not start"; role_stop prop9; role_stop rng9; role_stop mon9; slm_stop; fact T9.teardown "${SLM_LEFT:-?}"; return 1; }
  fact T9.start ok
  sleep_s 8
  old_guard=$SLM_GUARD_PID; old_gate=$SLM_GATE_PID
  for k in 1 2 3 4 5 6; do
    if [ "$k" -le 5 ]; then kind=guard; name=$GUARD_NAME; old=$old_guard; else kind=gate; name=$GATE_NAME; old=$old_gate; fi
    t0=$SECONDS
    role_mark mon9 "T9.$k"
    fact "T9.$k.kind" "$kind"; fact "T9.$k.old_pid" "$old"
    tsudo "sh /tmp/gate_slmkill_$SFX.sh $name" > "$RUN/t9_$k.out" 2>&1
    fact "T9.$k.gate_l0" "$(sed -n 's/^GATELINES=//p' "$RUN/t9_$k.out" | tail -1)"
    fact "T9.$k.guard_l0" "$(sed -n 's/^GUARDLINES=//p' "$RUN/t9_$k.out" | tail -1)"
    if new=$(new_pid_wait "$name" "$old"); then
      fact "T9.$k.new_pid" "$new"
    else
      fact "T9.$k.new_pid" ""
      say "T9 kill $k: no new $kind pid within 30 s: stopping the SLM phase (fallback: T3/T7 cover the latch with script restarts)"
      fact T9.kills "$k"
      break
    fi
    if [ "$kind" = guard ]; then old_guard=$new; else old_gate=$new; fi
    fact T9.kills "$k"
    if [ "$k" -lt 6 ]; then
      rest=$((35 - (SECONDS - t0))); [ "$rest" -gt 0 ] || rest=1
      [ "$DRY" = 1 ] && rest=35
      sleep_s "$rest"
    else
      sleep_s 15
    fi
  done
  role_mark mon9 T9.end
  fact T9.gate_l_end "$(tlines "$SLM_GATE_LOG")"; fact T9.guard_l_end "$(tlines "$SLM_GUARD_LOG")"
  role_stop prop9; role_stop rng9
  slm_stop
  fact T9.teardown "$SLM_LEFT"
  sleep_s 1
  role_stop mon9
  tget "$SLM_GATE_LOG" "$RUN/gate_slm.log" 2>/dev/null
  tget "$SLM_GUARD_LOG" "$RUN/guard_slm.log" 2>/dev/null
  tget "/tmp/slm_$SFX.log" "$RUN/slm_t9.log" 2>/dev/null
  say "T9 teardown: $SLM_LEFT"
}

# ================================================================ --all: reaction, sims
phase_reaction() {
  PH=reaction
  local rc out
  say "== reaction: tools/reaction_test.py (attach mode) against rg_guardd --gate --no-sim-range and rg_gate"
  GUARD_RANGE_FLAG="--no-sim-range"
  out=$(unique_out "results/reaction_${CNAME}_qnx_target_$DATE" txt)
  if ! gate_start gR || ! guard_start dR; then
    fact reaction.start "rg_gate/rg_guardd did not start"
  else
    fact reaction.start ok
    # Attach mode (its docstring): the guard and the gate run already; it binds UDP 47801/47804
    # here (no gate_drive.py role of ours runs now), counts our fd 9 lock as held, reads the
    # gate and guard logs on the target for its cross-check with rg_gate's own react counters,
    # and writes the results file itself (header, trials, last line REACTION ... | RESULT).
    local -a cmd=("$PY" tools/reaction_test.py --qnx-ip "$QNX_IP" --gate-log "$(gate_log gR)"
                  --guard-log "$(guard_log dR)" --run-dir "$RUN/reaction" --out "$out")
    [ "$ALLOW_LOAD" = 1 ] && cmd+=(--allow-load)
    # shellcheck disable=SC2206
    [ -n "$REACTION_EXTRA" ] && cmd+=($REACTION_EXTRA)
    cmdlog vm "timeout 1500 ${cmd[*]} > $RUN/reaction.out 2> $RUN/reaction.err"
    if [ "$DRY" = 0 ]; then
      PYTHONDONTWRITEBYTECODE=1 timeout 1500 "${cmd[@]}" > "$RUN/reaction.out" 2> "$RUN/reaction.err"
      rc=$?
    else rc=0; fi
    fact reaction.rc "$rc"; fact reaction.out reaction.out
  fi
  stop_name "$GUARD_NAME" "$(guard_log dR)" 'gate_final=1'
  stop_name "$GATE_NAME" "$(gate_log gR)" '^GATE exit '
  tget "$(gate_log gR)" "$RUN/gate_gR.log" 2>/dev/null; tget "$(guard_log dR)" "$RUN/guard_dR.log" 2>/dev/null
  judge reaction
  [ "$DRY" = 1 ] && return 0
  if [ -f "$out" ]; then say "reaction results file (written by reaction_test.py): $out"
  else say "reaction: no results file (reaction_test.py exit $(sed -n 's/^reaction.rc=//p' "$RUN/facts.txt" | tail -1); see $RUN/reaction.err)"; fi
}

phase_sim5() {
  PH=sim5
  local s rc out
  say "== sim5: 5 scenarios, gate-driven amr_sim (guard with its RNG1 range path, no --no-sim-range)"
  GUARD_RANGE_FLAG=""
  if ! gate_start gS || ! guard_start dS; then
    fact sim5.start "rg_gate/rg_guardd did not start"
  else
    fact sim5.start ok
    for s in $SCENARIOS; do
      sleep_s 3
      cmdlog vm "timeout 150 $PY sim/amr_sim.py --actuation gate --qnx-ip $QNX_IP --realtime --motion legacy --seed 1 --duration 45 --scenario $s --json --csv $RUN/sim5_$s.csv > $RUN/sim5_$s.json 2> $RUN/sim5_$s.err"
      if [ "$DRY" = 0 ]; then
        PYTHONDONTWRITEBYTECODE=1 timeout 150 "$PY" sim/amr_sim.py --actuation gate --qnx-ip "$QNX_IP" --realtime \
          --motion legacy --seed 1 --duration 45 --scenario "$s" --json --csv "$RUN/sim5_$s.csv" \
          > "$RUN/sim5_$s.json" 2> "$RUN/sim5_$s.err"
        rc=$?
      else rc=0; fi
      fact "sim5.$s.rc" "$rc"; fact "sim5.$s.json" "sim5_$s.json"
    done
  fi
  stop_name "$GUARD_NAME" "$(guard_log dS)" 'gate_final=1'
  stop_name "$GATE_NAME" "$(gate_log gS)" '^GATE exit '
  tget "$(gate_log gS)" "$RUN/gate_gS.log" 2>/dev/null; tget "$(guard_log dS)" "$RUN/guard_dS.log" 2>/dev/null
  fact sim5.guard_stats "$(grep '^STATS ' "$RUN/guard_dS.log" 2>/dev/null | tail -1)"
  fact sim5.gate_stats "$(grep '^GATE STATS ' "$RUN/gate_gS.log" 2>/dev/null | tail -1)"
  judge sim5
  [ "$DRY" = 1 ] && return 0
  fact sim5.result "$(verdict_of sim5)"
  [ "$(llama_state)" = running ] && echo running > "$RUN/llama_seen"
  fact timing "$(timing_label)"
  fact vm_load_end "$(vm_load)"
  out=$(unique_out "results/sim_vs_qnx_target_${DATE}_v2" json)
  PYTHONDONTWRITEBYTECODE=1 "$PY" "$RUN/gate_verdict.py" simjson-sim5 "$RUN" > "$out"
  say "sim5 results file: $out"
}

phase_kill9() {   # phase_kill9 record|live : the kill -9 sim run under our SLM configuration (docs/rg-gate.md section 11)
  local mode=$1 pid t kill_t="" gl0 new spid tailpid=""
  PH=kill9
  fact kill9.mode "$mode"
  say "== kill9: gate-driven amr_sim (scenario none, 45 s), SLM layout, SIGKILL of rg_guardd at sim t = 20 s"
  if ! slm_start k9 "" || ! slm_wait_pids; then
    fact kill9.start "SLM layout did not start"; slm_stop >/dev/null 2>&1; fact kill9.teardown "${SLM_LEFT:-?}"
    judge kill9; return 1
  fi
  fact kill9.start ok; fact kill9.old_pid "$SLM_GUARD_PID"; fact kill9.gate_log gate_slm_k9.log
  if [ "$mode" = live ]; then
    note "---- SLM layout (per-run copy of qnx/config/slm-gate.xml)"
    grep -E '<SLM:(command|args|depend|waitfor)' "$RUN/slm-gate-k9.xml" | sed 's/^ */  /' >&3
    note "---- pidin of both processes (before the kill)"
    tsudo "pidin" 2>/dev/null | awk -v a="$GATE_NAME" -v b="$GUARD_NAME" 'NR == 1 || index($0, a) || index($0, b)' >&3
  fi
  cmdlog vm "timeout 120 $PY sim/amr_sim.py --actuation gate --qnx-ip $QNX_IP --realtime --motion legacy --seed 1 --duration 45 --scenario none --json --csv $RUN/kill9.csv > $RUN/kill9.json 2> $RUN/kill9.err &"
  cmdlog vm "(poll $RUN/kill9.err every 0.2 s: gate log line count at sim t >= 17.0, the kill below at the first status line with t >= 20.0)"
  [ "$mode" = live ] && cmdlog vm "tail -f $RUN/kill9.err   (the sim's status lines on screen)"
  if [ "$DRY" = 0 ]; then
    PYTHONDONTWRITEBYTECODE=1 timeout 120 "$PY" sim/amr_sim.py --actuation gate --qnx-ip "$QNX_IP" --realtime \
      --motion legacy --seed 1 --duration 45 --scenario none --json --csv "$RUN/kill9.csv" \
      > "$RUN/kill9.json" 2> "$RUN/kill9.err" &
    pid=$!; VM_PIDS="$VM_PIDS $pid"
    if [ "$mode" = live ]; then tail -n +1 -f "$RUN/kill9.err" >&3 & tailpid=$!; VM_PIDS="$VM_PIDS $tailpid"; fi
    # the kill goes out when the sim's own status line says t >= 20.0 (sim time, VM clock)
    gl0=""
    for _ in $(seq 1 600); do
      t=$(sed -n 's/^t=\([0-9.]*\) .*/\1/p' "$RUN/kill9.err" 2>/dev/null | tail -1)
      if [ -n "$t" ] && [ -z "$gl0" ] && awk -v t="$t" 'BEGIN { exit !(t >= 17.0) }'; then gl0=$(tlines "$SLM_GATE_LOG"); fi
      if [ -n "$t" ] && awk -v t="$t" 'BEGIN { exit !(t >= 20.0) }'; then kill_t=$t; break; fi
      kill -0 "$pid" 2>/dev/null || break
      sleep 0.2
    done
  else
    gl0=0; kill_t=20.0
  fi
  fact kill9.gate_l0 "${gl0:-0}"
  if [ -n "$kill_t" ]; then
    tsudo "slay -f -Q -s SIGKILL $GUARD_NAME" >/dev/null 2>&1
    fact kill9.kill_t "$kill_t"; fact kill9.kill_done 1
    if new=$(new_pid_wait "$GUARD_NAME" "$SLM_GUARD_PID"); then fact kill9.new_pid "$new"; fi
  else
    fact kill9.kill_done 0
  fi
  if [ "$mode" = live ]; then
    sleep_s 3
    note "---- rg_gate events after the kill (GATE EV lines of its SLM log)"
    tget "$SLM_GATE_LOG" "$RUN/gate_slm_k9.log" 2>/dev/null
    tail -n +"$(( ${gl0:-0} + 1 ))" "$RUN/gate_slm_k9.log" 2>/dev/null | grep '^GATE EV ' \
      | grep -Ev ' (ZERO|REACT|HOLD_END) ' >&3
    note "---- pidin of both processes (after the kill: SLM restarted rg_guardd)"
    tsudo "pidin" 2>/dev/null | awk -v a="$GATE_NAME" -v b="$GUARD_NAME" 'NR == 1 || index($0, a) || index($0, b)' >&3
  fi
  if [ "$DRY" = 0 ]; then
    wait "$pid" 2>/dev/null; fact kill9.rc "$?"; vm_forget "$pid"
    [ -n "$tailpid" ] && { kill "$tailpid" 2>/dev/null; wait "$tailpid" 2>/dev/null; vm_forget "$tailpid"; }
  fi
  fact kill9.json kill9.json; fact kill9.csv kill9.csv
  slm_stop
  fact kill9.teardown "$SLM_LEFT"
  tget "$SLM_GATE_LOG" "$RUN/gate_slm_k9.log" 2>/dev/null
  tget "$SLM_GUARD_LOG" "$RUN/guard_slm_k9.log" 2>/dev/null
  [ "$DRY" = 1 ] || tail -n +"$(( ${gl0:-0} + 1 ))" "$RUN/gate_slm_k9.log" 2>/dev/null \
    | grep -E '^GATE EV (LATCH|BIND|TAKEOVER|UNLATCH) ' > "$RUN/kill9_events.txt"
  judge kill9
  [ "$DRY" = 1 ] && return 0
  fact kill9.result "$(verdict_of kill9)"
  [ "$(llama_state)" = running ] && echo running > "$RUN/llama_seen"
  fact timing "$(timing_label)"
  fact vm_load_end "$(vm_load)"
  if [ "$mode" = record ]; then spid=$(unique_out "results/sim_gate_kill9_qnx_target_$DATE" json)
  else spid="$RUN/kill9_live.json"; fi
  PYTHONDONTWRITEBYTECODE=1 "$PY" "$RUN/gate_verdict.py" simjson-kill9 "$RUN" > "$spid"
  say "kill9 record: $spid"
}

# ================================================================ main
phase_T0
if ! case " $VERDICTS " in *" T0=PASS "*|*" T0=DRY "*) true ;; *) false ;; esac; then
  for p in $PHASES; do [ "$p" = T0 ] || skip_phase "$p" "T0 failed"; done
  exit 1
fi

if [ "$MODE" = live ]; then
  phase_kill9 live
  exit 0
fi

if [ "$SESSION_MAX" -ge 1 ]; then
  sok=1
  for p in $ALL_SESSION; do
    [ "${p#T}" -le "$SESSION_MAX" ] || break
    if [ "$sok" = 1 ] && [ "$p" != T1 ] && [ "$p" != T2 ] && [ "$DRY" = 0 ]; then
      # the next phase needs both our processes; a missing one ends the session (FAIL, not run)
      r=$(ours_running)
      case " $r " in *" $GATE_NAME "*) ;; *) sok=0; why="rg_gate not running before $p" ;; esac
      case " $r " in *" $GUARD_NAME "*) ;; *) sok=0; why="rg_guardd not running before $p" ;; esac
    fi
    if [ "$sok" = 1 ]; then
      "phase_$p" || { sok=0; why="$p could not start: $(sed -n "s/^$p.start=//p" "$RUN/facts.txt" | tail -1)"; RAN="$RAN $p"; continue; }
      RAN="$RAN $p"
    else
      SKIPPED="$SKIPPED $p"      # every phase after the first stop is skipped for the same reason
    fi
  done
  session_end
  PH=judge
  for p in $RAN; do judge "$p"; done
  for p in $SKIPPED; do skip_phase "$p" "$why"; done
fi
if [ "$DO_T9" = 1 ]; then phase_T9; judge T9; fi
[ "$DO_REACTION" = 1 ] && phase_reaction
[ "$DO_SIM5" = 1 ] && phase_sim5
[ "$DO_KILL9" = 1 ] && phase_kill9 record
fact vm_load_end "$(vm_load)"
[ "$(llama_state)" = running ] && echo running > "$RUN/llama_seen"
exit 0
