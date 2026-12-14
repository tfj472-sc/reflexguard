#!/bin/bash
# One L1 or L0 batch against the QNX 8.0 guest, run ON qnx-dev from a release copy
# (tools/release_copy.sh), under tmux. (Build group L4.)
#
#   sim/isaac/qnx_batch.sh --l1 [--scenarios LIST|all] [--duration S] [--seed N] [--bin-dir DIR] [--leg4] [--dry-run]
#   sim/isaac/qnx_batch.sh --l0 [--scenarios LIST|all] [--duration S] [--seed N] [--bin-dir DIR] [--dry-run]
#   defaults: --scenarios none, --duration 45 (a whole number of 0.1 s steps), --seed 1
#   (0..2^31-1), --bin-dir: the tree this script is in (the release copy)
#   --l1: the runner (rg_isaac_run.py, serve mode) must already wait for a GO on rg-isaac. After
#     an --l1 batch that ended on a signal or a backstop (exit 8 or 128 + N), the runner may still
#     be running that batch: nothing tells it. The next relay forwards nothing to the guest before
#     the ACK of its own batch, so such leftovers never reach the fresh guard, but the runner ACKs
#     only when idle: restart the runner, or wait until its log shows that batch's DONE, before
#     the next batch (else the next relay may give up after 120 s without an ACK, exit 8).
#   --leg4 (--l1 only): the contingency when the guest's RGM1 does not reach rg-isaac directly
#     (no NAT on the bridge): rg_gate sends RGM1 to "$RG_HOST_BR_IP":47804 and the relay forwards
#     it from "$RG_HOST_VPC_IP" to rg-isaac :47804 (its leg 4). It adds a user-space hop to the
#     motor path, so use it only when the direct path is missing.
#
# Backstops, derived from the batch with rgisaac/wire.py (computed with "$PY" -c, n = number of
# scenarios, d = --duration):
#   GUARD_S = wire.guard_seconds(n, d)   (at least 600, as tools/gate_test.sh)
#   GATE_S  = wire.gate_seconds(n, d)    (at least 900; the gate outlives the guard)
#   RELAY_S = wire.relay_max_seconds(n, d), counted by the relay from the ACK (--l1)
#   L0_S    = wire.l0_timeout_s(d), the `timeout` of each amr_sim run (150 at 45 s) (--l0)
#
# Steps:
#   1. exec 9>>"$LOCK"; flock -w "$LOCK_WAIT" 9 || exit 3   (held until this script exits; never
#      across scripts: each harness holds the lock for its own run only; the relay and amr_sim
#      run with fd 9 closed)
#   2. trap: teardown on EXIT; INT, TERM and HUP exit with 128 + N through it
#   then the batch directory (refused when it exists) and meta.json
#   3. preflight (exit 9 when refused): llama-server not running (pgrep -x llama-server); the
#      addresses (below); ss -uln shows nothing on RG_HOST_VPC_IP:47800, RG_HOST_BR_IP:47801,
#      RG_HOST_VPC_IP:47821 (and RG_HOST_BR_IP:47804 with --leg4) or a wildcard address on those
#      ports (--l1), or anything on 47801 and 47804 (--l0, where amr_sim binds them); no rg_* or
#      gate_probe* process on the target, ours or another harness's (pidin -f an as root: a guard,
#      a gate or an rg_perceptd left running would act on this batch; e.g. rg_perceptd's status
#      on UDP 47803 makes the fresh guard cap its decisions); no /dev/slm-rgtest-* path (ls /dev:
#      an SLM configuration of tools/gate_test.sh left behind); a listing that does not come back
#      refuses too; timeout 20 ping -c 3 "$RG_ISAAC_IP" answers
#   4. binaries: <bin-dir>/build/rg_gate and build/rg_guardd, else `. "$QNX_SDP_ENV" && make qnx`
#      in <bin-dir>, logged to build.log; both sha256 and line 1 of <bin-dir>/COMMIT go into the
#      batch's meta.json (and, for --l1, into the GO through the relay's --bin-sha and --commit).
#      COMMIT line 1 must match wire.COMMIT_RE (7 to 40 lower-case hex digits, optional -DIRTY),
#      else exit 9; without the file the commit is "unknown". An unknown or DIRTY commit is
#      warned about on stderr: such a batch cannot tie its binaries to a clean source, and the
#      runner labels its --l1 takes "fake" (wire.l1_label_source), never footage
#   5. deploy /tmp/rg_gate_<SFX> and /tmp/rg_guardd_<SFX> (sshpass scp, timeout 120)
#   6. gate, as root with nohup, tools/gate_test.sh's gate_args with the derived backstop:
#        rg_gate --dev /dev/rg_motor_<SFX> --period-us 10000 --lease-periods 2 --unlatch-decisions 2
#          --writer-uid 1001 --reader-gid 1005 --plant <PLANT>:47804 --cpu 2 --run-as 1004:1004
#          --seconds <GATE_S>
#      PLANT: --l1 "$RG_ISAAC_IP" (RGM1 straight to rg-isaac; with --leg4 "$RG_HOST_BR_IP", the
#      relay's socket E), --l0 "$RG_HOST_BR_IP" (amr_sim here); then wait up to 20 s (wall clock)
#      for the device
#   7. guard, as root with nohup, tools/gate_test.sh's guard_args with the RNG1 range path (no
#      --no-sim-range, as sim5):
#        rg_guardd --run-as 1001:1001 --gate /dev/rg_motor_<SFX> --gate-cpu 3 --period-us 10000
#          --seconds <GUARD_S>
#      running 3 s later, or exit 10. One fresh guard per batch (the sender clock baseline).
#      For five 45 s takes both lines equal gate_test.sh's (900 and 600).
#   8. --l1: the relay (it binds its three sockets last, so its GO also proves they are bound),
#        with all four addresses explicit; started in the background and waited for, so that a
#        signal reaches the trap at once:
#          "$PY" sim/isaac/rg_udp_relay.py --vpc-ip "$RG_HOST_VPC_IP" --br-ip "$RG_HOST_BR_IP"
#            --isaac-ip "$RG_ISAAC_IP" --qnx-ip "$RG_QNX_IP" --go <batch id> --scenarios ...
#            --duration ... --seed ... --max-seconds <RELAY_S> --commit <COMMIT line 1> --sfx <SFX>
#            --bin-sha rg_gate=<sha> --bin-sha rg_guardd=<sha> --pid-file <dir>/relay.pid
#            [--leg4] > <dir>/relay.log 2>&1
#        GO until ACK (120 s); it exits on DONE, on its backstop (RELAY_S after the ACK) or a signal.
#        Watch it with: tail -f <dir>/relay.log. Its end is noted with its exit code and the
#        relay.log lines that tell it: the first note of a datagram dropped before the ACK (an
#        earlier batch still running?), the DONE and stop lines, the lines that end in ': exit N'
#        (no ACK, no DONE, a setup error, a signal during the setup, an unexpected error) and,
#        after a lone drop note (a killed relay), the last status line; only without any of them
#        (an argparse error, a traceback before main) the last line (after a run: the counters).
#      --l0: per scenario, 3 s apart, as sim5, with the state tap on (each run waited for):
#          RG_STATE_UDP=<RG_ISAAC_IP>:47820 timeout <L0_S> "$PY" sim/amr_sim.py --actuation gate
#            --qnx-ip "$RG_QNX_IP" --realtime --motion legacy --seed N --duration S --scenario X
#            --json --csv <dir>/X_run.csv > <dir>/X_amr.json 2> <dir>/X_amr.err
#   9. teardown (the EXIT trap, also on errors and signals; further INT/TERM/HUP ignored
#      meanwhile): the relay or the running amr_sim by its PID if still alive (SIGTERM, SIGKILL
#      after 5 s); slay -f -Q rg_guardd_<SFX>, then rg_gate_<SFX> (SIGCONT first, SIGKILL after
#      15 s of wall clock, then up to 5 s more, as gate_test.sh's stop_name; never pkill -f,
#      never killall); pidin must list neither name; fetch gate.log and guard.log; remove our
#      /tmp files on the target (a log that could not be fetched stays there with its pid file,
#      named in a WARNING; all logs and pid files stay when a process could not be confirmed
#      gone); meta.json's exit_code and utc_end; exit, which releases the lock. Only processes
#      this batch started are stopped: on the host by the PIDs it recorded, on the target by
#      names that carry its SFX (the preflight made sure that no rg_* process ran before it).
#
# Addresses (parameters, never fixed in this script): RG_ISAAC_IP (default wire.DEFAULT_ISAAC_IP,
# 10.146.0.10); RG_QNX_IP (default wire.DEFAULT_QNX_IP, 192.168.122.146); RG_HOST_VPC_IP (--l1;
# default: discovered, the src of `ip -4 -o route get "$RG_ISAAC_IP"`); RG_HOST_BR_IP (default:
# discovered, the IPv4 address of virbr0: ip -4 -o addr show virbr0). Dotted quads, not 0.0.0.0,
# pairwise distinct (exit 2 for a bad value; exit 9 when discovery fails).
# Batch directory: "$RG_BATCH_ROOT"/<UTC>_<l1|l0>/ (rgisaac/wire.py qnx_batch_dir_name; refused
# when it exists), with meta.json (wire.QNX_BATCH_META_KEYS, written with "$PY" and
# wire.write_json_atomic at the start, after the deploy, after each --l0 run and at the end),
# batch.log (every command and note, UTC times), relay.log, relay.pid (while the relay runs),
# gate.log, guard.log, build.log (when it built) and, for --l0, <scenario>_run.csv,
# <scenario>_amr.json, <scenario>_amr.err. Never under results/ (exit 2). Batch id: l1_<UTC> or
# l0_<UTC> (wire.make_batch_id), the UTC of the batch directory.
# --dry-run: print every command and run none of them (only "$PY" -c computes the values from
# rgisaac/wire.py); 192.0.2.1 and 192.0.2.2 stand in for the discovered VPC and bridge
# addresses; no lock, no directory, nothing on the target. Works under macOS /bin/bash 3.2 with
# fake ssh, sshpass, scp, flock, ss, ip, ping and pgrep first on PATH
# (tests/test_qnx_batch_dry.sh), with and without the optional arguments.
#
# Environment: RG_ISAAC_IP, RG_QNX_IP, RG_HOST_VPC_IP, RG_HOST_BR_IP (above); SFX (unique run id,
# [A-Za-z0-9_], 6..24 characters, default isb<UTC MMDDhhmmss>); LOCK (~/qnx_target.lock);
# LOCK_WAIT (600); QNX_SDP_ENV (~/qnx800/qnxsdp-env.sh); RG_BATCH_ROOT (~/rg-isaac-batches);
# PY (python3).
# Exit codes (rgisaac/wire.py): 0 ok; --l1: the relay's code (1 error, 2 bad-go, 4 abort-lag,
# 5 no-decisions, 7 no-rgm1, 8 control timeout, 9 setup, 130 interrupted, 128 + N when the relay
# died of signal N); --l0: 1 when an amr_sim run failed; 2 usage (also a bad environment value or
# a batch root under results/); 3 lock busy; 9 preflight refused or setup (a tool missing, the
# batch directory taken, a malformed COMMIT); 10 target build, deploy, start or teardown failed
# (10 also replaces any other code when the teardown cannot confirm that rg_gate and rg_guardd
# stopped, and replaces 0 when gate.log or guard.log could not be fetched); 128 + N on signal N
# (SIGHUP 129, SIGINT 130, SIGTERM 143).
set -u
usage() { sed -n '2,/^set -u/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; }
exec 3>&1     # dry-run lines go to fd 3, so redirected calls and command substitutions stay data-only

HERE=$(cd "$(dirname "$0")" && pwd -P) || exit 2
ROOT=$(cd "$HERE/../.." && pwd -P) || exit 2
PY=${PY:-python3}

# ---------------------------------------------------------------- arguments
MODE=""; DRY=0; SCEN_ARG=none; DURATION_ARG=45; SEED_ARG=1; BIN_DIR_ARG=$ROOT; LEG4=0
die() { echo "qnx_batch: $*" >&2; exit 2; }
while [ $# -gt 0 ]; do
  case "$1" in
    --l1|--l0)
      [ -z "$MODE" ] || [ "$MODE" = "${1#--}" ] || die "--l1 and --l0 exclude each other"
      MODE=${1#--} ;;
    --scenarios) [ $# -ge 2 ] || die "--scenarios needs a list"; SCEN_ARG=$2; shift ;;
    --duration) [ $# -ge 2 ] || die "--duration needs a number of s"; DURATION_ARG=$2; shift ;;
    --seed) [ $# -ge 2 ] || die "--seed needs a number"; SEED_ARG=$2; shift ;;
    --bin-dir) [ $# -ge 2 ] || die "--bin-dir needs a directory"; BIN_DIR_ARG=$2; shift ;;
    --leg4) LEG4=1 ;;
    --dry-run) DRY=1 ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown argument '$1' (see --help)" ;;
  esac
  shift
done
[ -n "$MODE" ] || die "give --l1 or --l0 (see --help)"
[ "$LEG4" = 0 ] || [ "$MODE" = l1 ] || die "--leg4 needs --l1 (an --l0 batch runs no relay)"

# ---------------------------------------------------------------- values from rgisaac/wire.py
# Python programs passed with -c: they contain no single quote.
PLAN_PY='
import os, sys
sys.path.insert(0, sys.argv[1])
from rgisaac import wire
mode, scen, dur, seed, root_env, commit = sys.argv[2:8]
tree = os.path.dirname(os.path.dirname(sys.argv[1]))
def bad(msg):
    sys.stderr.write("qnx_batch: " + msg + "\n")
    sys.exit(wire.EXIT_USAGE)
try:
    names = wire.scenarios_from_arg(scen)
except ValueError as e:
    bad("--scenarios: %s" % e)
try:
    d = float(dur)
    wire.check_whole_steps(d)
except ValueError as e:
    bad("--duration %r: %s" % (dur, e))
if not (seed.isdigit() and seed.isascii() and int(seed) <= 2 ** 31 - 1):
    bad("--seed must be an integer in 0..%d (the range a GO carries), got %r" % (2 ** 31 - 1, seed))
root = os.path.abspath(os.path.expanduser(root_env or wire.QNX_BATCH_ROOT))
if "\n" in root:
    bad("RG_BATCH_ROOT may not contain a newline")
why = wire.outdir_refused(root, tree)
if why:
    bad("RG_BATCH_ROOT: " + why)
n = len(names)
out = [("scenarios", ",".join(names)), ("scen_words", " ".join(names)), ("n_takes", n),
       ("duration", repr(d)), ("seed", int(seed)),
       ("guard_s", wire.guard_seconds(n, d)), ("gate_s", wire.gate_seconds(n, d)),
       ("relay_s", repr(wire.relay_max_seconds(n, d))), ("l0_s", wire.l0_timeout_s(d)),
       ("batch_root", root), ("isaac_ip", wire.DEFAULT_ISAAC_IP), ("qnx_ip", wire.DEFAULT_QNX_IP),
       ("port_proposal", wire.PORT_PROPOSAL), ("port_decision", wire.PORT_DECISION),
       ("port_control", wire.PORT_CONTROL), ("port_motor", wire.PORT_MOTOR),
       ("port_state", wire.PORT_STATE), ("lock", os.path.expanduser(wire.QNX_LOCK)),
       ("lock_wait", wire.QNX_LOCK_WAIT_S),
       ("commit_ok", 1 if wire.COMMIT_RE.fullmatch(commit) else 0)]
for key, value in out:
    print("%s=%s" % (key, value))
'
META_PY='
import sys
sys.path.insert(0, sys.argv[1])
from rgisaac import wire
dest = sys.argv[2]
kv = dict(a.partition("=")[::2] for a in sys.argv[3:])
def s(k):
    return kv.get(k) or None
def i(k):
    v = s(k)
    return None if v is None else int(v)
def f(k):
    v = s(k)
    return None if v is None else float(v)
mode = kv["mode"]
backstops = {"guard_s": i("guard_s"), "gate_s": i("gate_s")}
if mode == "l1":
    backstops["relay_max_s"] = f("relay_max_s")
else:
    backstops["l0_timeout_s"] = i("l0_timeout_s")
runs = []
if mode == "l0":
    for item in kv.get("l0_runs", "").split():
        name, _sep, code = item.partition(":")
        runs.append({"scenario": name, "exit": int(code)})
meta = dict.fromkeys(wire.QNX_BATCH_META_KEYS)
meta.update({
    "v": 1, "mode": mode, "batch_id": s("batch_id"), "dir": s("dir"),
    "utc_start": s("utc_start"), "utc_end": s("utc_end"), "sfx": s("sfx"),
    "scenarios": [x for x in kv.get("scenarios", "").split(",") if x],
    "duration": f("duration"), "seed": i("seed"), "commit": s("commit"),
    "bins": {"rg_gate": s("sha_gate"), "rg_guardd": s("sha_guard")},
    "addresses": {"isaac_ip": s("isaac_ip"), "host_vpc_ip": s("host_vpc_ip"),
                  "host_br_ip": s("host_br_ip"), "qnx_ip": s("qnx_ip")},
    "gate_args": s("gate_args"), "guard_args": s("guard_args"), "backstops": backstops,
    "relay_exit": i("relay_exit") if mode == "l1" else None, "l0_runs": runs,
    "exit_code": i("exit_code")})
if tuple(meta) != wire.QNX_BATCH_META_KEYS:
    sys.exit("qnx_batch: meta.json keys differ from wire.QNX_BATCH_META_KEYS")
if dest == "-":
    sys.stdout.write(wire.json_text(meta))
else:
    wire.write_json_atomic(dest, meta)
'

isnum() { case "$1" in ''|*[!0-9]*) return 1 ;; *) return 0 ;; esac; }
valid_ip() {   # valid_ip TEXT : a dotted quad without leading zeros
  local rest=$1 o n=0
  case "$rest" in ''|*[!0-9.]*|.*|*.|*..*) return 1 ;; esac
  while :; do
    o=${rest%%.*}
    case "$o" in ''|0?*) return 1 ;; esac
    [ "${#o}" -le 3 ] && [ "$o" -le 255 ] || return 1
    n=$((n + 1))
    [ "$rest" = "$o" ] && break
    rest=${rest#*.}
  done
  [ "$n" = 4 ]
}

BIN_DIR=$(cd "$BIN_DIR_ARG" 2>/dev/null && pwd -P) || die "--bin-dir $BIN_DIR_ARG: no such directory"
COMMIT=unknown
if [ -f "$BIN_DIR/COMMIT" ]; then
  COMMIT=$(head -n 1 "$BIN_DIR/COMMIT" | tr -d '\r')
fi
plan=$("$PY" -c "$PLAN_PY" "$HERE" "$MODE" "$SCEN_ARG" "$DURATION_ARG" "$SEED_ARG" \
       "${RG_BATCH_ROOT:-}" "$COMMIT") || exit 2
SCENARIOS=""; SCEN_WORDS=""; N_TAKES=""; DURATION=""; SEED=""; GUARD_S=""; GATE_S=""; RELAY_S=""
L0_S=""; BATCH_ROOT=""; DEF_ISAAC_IP=""; DEF_QNX_IP=""; PORT_PROPOSAL=""; PORT_DECISION=""
PORT_CONTROL=""; PORT_MOTOR=""; PORT_STATE=""; DEF_LOCK=""; DEF_LOCK_WAIT=""; COMMIT_OK=""
while IFS= read -r line; do
  val=${line#*=}
  case "${line%%=*}" in
    scenarios) SCENARIOS=$val ;; scen_words) SCEN_WORDS=$val ;; n_takes) N_TAKES=$val ;;
    duration) DURATION=$val ;; seed) SEED=$val ;; guard_s) GUARD_S=$val ;; gate_s) GATE_S=$val ;;
    relay_s) RELAY_S=$val ;; l0_s) L0_S=$val ;; batch_root) BATCH_ROOT=$val ;;
    isaac_ip) DEF_ISAAC_IP=$val ;; qnx_ip) DEF_QNX_IP=$val ;;
    port_proposal) PORT_PROPOSAL=$val ;; port_decision) PORT_DECISION=$val ;;
    port_control) PORT_CONTROL=$val ;; port_motor) PORT_MOTOR=$val ;; port_state) PORT_STATE=$val ;;
    lock) DEF_LOCK=$val ;; lock_wait) DEF_LOCK_WAIT=$val ;; commit_ok) COMMIT_OK=$val ;;
    *) die "internal error: unexpected line from the wire.py helper: $line" ;;
  esac
done <<EOF
$plan
EOF
for v in "$SCENARIOS" "$N_TAKES" "$DURATION" "$SEED" "$GUARD_S" "$GATE_S" "$RELAY_S" "$L0_S" \
         "$BATCH_ROOT" "$DEF_ISAAC_IP" "$DEF_QNX_IP" "$PORT_MOTOR" "$PORT_STATE" "$DEF_LOCK" \
         "$COMMIT_OK"; do
  [ -n "$v" ] || die "internal error: the wire.py helper left a value out"
done

# ---------------------------------------------------------------- environment (exit 2 if bad)
SFX=${SFX:-}
if [ -n "$SFX" ]; then
  case "$SFX" in *[!A-Za-z0-9_]*) die "SFX must match [A-Za-z0-9_]+" ;; esac
  [ "${#SFX}" -ge 6 ] && [ "${#SFX}" -le 24 ] || die "SFX must be 6..24 characters (it names our files and processes)"
fi
LOCK=${LOCK:-$DEF_LOCK}
LOCK_WAIT=${LOCK_WAIT:-$DEF_LOCK_WAIT}
isnum "$LOCK_WAIT" || die "LOCK_WAIT must be a whole number of s"
QNX_SDP_ENV=${QNX_SDP_ENV:-$HOME/qnx800/qnxsdp-env.sh}
RG_ISAAC_IP=${RG_ISAAC_IP:-$DEF_ISAAC_IP}
RG_QNX_IP=${RG_QNX_IP:-$DEF_QNX_IP}
RG_HOST_VPC_IP=${RG_HOST_VPC_IP:-}
RG_HOST_BR_IP=${RG_HOST_BR_IP:-}
for v in RG_ISAAC_IP RG_QNX_IP RG_HOST_VPC_IP RG_HOST_BR_IP; do
  eval "val=\$$v"
  [ -z "$val" ] && continue
  valid_ip "$val" || die "$v must be a dotted quad (no leading zeros), got '$val'"
  [ "$val" != 0.0.0.0 ] || die "$v may not be 0.0.0.0: the relay binds and filters exact addresses"
done
[ "$COMMIT_OK" = 1 ] || { echo "qnx_batch: $BIN_DIR/COMMIT line 1 is not a commit (7 to 40 lower-case hex digits, optional -DIRTY, as wire.COMMIT_RE): '$COMMIT'" >&2; exit 9; }
case "$COMMIT" in      # no COMMIT file, or a dev tree: the binaries' source cannot be proven
  unknown|*-DIRTY)
    labels=""
    [ "$MODE" = l1 ] && labels=", and the runner labels this batch's takes fake (never footage)"
    echo "qnx_batch: WARNING: the commit of $BIN_DIR is '$COMMIT' (no COMMIT file, or a DIRTY tree): meta.json cannot tie the binaries to a clean source commit$labels. Takes that may reach the video run from a release copy (tools/release_copy.sh writes COMMIT)." >&2 ;;
esac

# ---------------------------------------------------------------- state
GATE_NAME=""; GUARD_NAME=""; RGATE=""; RGUARD=""; DEV=""
GATE_LOG=""; GATE_PIDF=""; GUARD_LOG=""; GUARD_PIDF=""
DIR=""; DIR_NAME=""; BATCH_ID=""; UTC_ISO=""; UTC_END=""; BLOG=""; PH=setup
SHA_GATE=""; SHA_GUARD=""; GATE_ARGS=""; GUARD_ARGS=""; PLANT_IP=""
RELAY_PID=""; L0_PID=""; RELAY_RC=""; L0_RUNS=""; L0_FAILED=0
DEPLOYED=0; META_OK=0; TORN_DOWN=0; EXIT_CODE=""; GATE_TRIED=0; GUARD_TRIED=0
PERIOD_US=10000; LEASE_PERIODS=2; K=2; WRITER_UID=1001; READER_GID=1005
GATE_RUNAS=1004:1004; GUARD_RUNAS=1001:1001; GATE_CPU=2; GUARD_GATE_CPU=3
SSH_OPTS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR
          -o ConnectTimeout=10 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)

# ---------------------------------------------------------------- logging
now_hms() { date -u +%H:%M:%SZ; }
note() {   # note TEXT : to stderr and batch.log
  printf 'qnx_batch: %s\n' "$*" >&2
  [ -n "$BLOG" ] && printf '%s %s\n' "$(now_hms)" "$*" >> "$BLOG"
  return 0
}
cmdlog() {   # cmdlog WHERE CMD : every command goes into batch.log (and, dry run, to fd 3: stdout)
  [ "$DRY" = 1 ] && printf '  [%s] %s$ %s\n' "$PH" "$1" "$2" >&3
  [ -n "$BLOG" ] && printf '%s [%s] %s$ %s\n' "$(now_hms)" "$PH" "$1" "$2" >> "$BLOG"
  return 0
}
fail() {   # fail CODE TEXT : note and exit (the EXIT trap tears down)
  local code=$1
  shift
  note "$*: exit $code"
  exit "$code"
}
sleep_s() { cmdlog host "sleep $1"; [ "$DRY" = 1 ] || sleep "$1"; }
sha() { if command -v sha256sum >/dev/null 2>&1; then sha256sum "$1" | cut -d' ' -f1; else shasum -a 256 "$1" | cut -d' ' -f1; fi; }

write_meta() {   # meta.json (wire.QNX_BATCH_META_KEYS) through wire.write_json_atomic
  [ "$DRY" = 1 ] && return 0
  [ "$META_OK" = 1 ] || return 0
  "$PY" -c "$META_PY" "$HERE" "$DIR/meta.json" "${META_ARGS[@]}" \
    || note "WARNING: meta.json could not be written"
}
meta_args() {   # the current values for META_PY (an empty value becomes null)
  META_ARGS=("mode=$MODE" "batch_id=$BATCH_ID" "dir=$DIR_NAME" "utc_start=$UTC_ISO"
             "utc_end=$UTC_END" "sfx=$SFX" "scenarios=$SCENARIOS" "duration=$DURATION"
             "seed=$SEED" "commit=$COMMIT" "sha_gate=$SHA_GATE" "sha_guard=$SHA_GUARD"
             "isaac_ip=$RG_ISAAC_IP" "host_vpc_ip=$RG_HOST_VPC_IP" "host_br_ip=$RG_HOST_BR_IP"
             "qnx_ip=$RG_QNX_IP" "gate_args=$GATE_ARGS" "guard_args=$GUARD_ARGS"
             "guard_s=$GUARD_S" "gate_s=$GATE_S" "relay_max_s=$RELAY_S" "l0_timeout_s=$L0_S"
             "relay_exit=$RELAY_RC" "l0_runs=$L0_RUNS" "exit_code=$EXIT_CODE")
}
meta() { meta_args; write_meta; }

# ---------------------------------------------------------------- target access (QSTI test account)
_ssh() { SSHPASS=qnxuser timeout 60 sshpass -e ssh "${SSH_OPTS[@]}" "qnxuser@$RG_QNX_IP" "$1" < /dev/null 3>&- 9>&-; }
_rootcmd() { case "$1" in *"'"*) echo "qnx_batch: internal error: quote in a root command" >&2; return 1 ;; esac
             printf "echo qnxuser | sudo -S -p '' sh -c '%s'" "$1"; }
tssh() { cmdlog target "$1"; [ "$DRY" = 1 ] && return 0; _ssh "$1"; }
tsudo() { local c; c=$(_rootcmd "$1") || return 1; cmdlog 'target(root)' "$1"; [ "$DRY" = 1 ] && return 0; _ssh "$c"; }
tsudo_q() { local c; c=$(_rootcmd "$1") || return 1; [ "$DRY" = 1 ] && return 0; _ssh "$c"; }
tsudo_ok() {   # tsudo_ok CMD : a root command whose own status does not matter (a slay of a name
  # that may be gone, rm -f): 0 once the target ran it to its end, one retry; 1 if both failed
  local c out
  c=$(_rootcmd "$1; echo RAN_TO_END") || return 1
  cmdlog 'target(root)' "$1"
  [ "$DRY" = 1 ] && return 0
  out=$(_ssh "$c" 2>/dev/null); case "$out" in *RAN_TO_END*) return 0 ;; esac
  sleep 1
  out=$(_ssh "$c" 2>/dev/null); case "$out" in *RAN_TO_END*) return 0 ;; esac
  return 1
}
tput_file() {   # tput_file LOCAL REMOTE : scp (120 s bound)
  cmdlog host "scp $1 qnxuser@$RG_QNX_IP:$2"
  [ "$DRY" = 1 ] && return 0
  SSHPASS=qnxuser timeout 120 sshpass -e scp -q "${SSH_OPTS[@]}" "$1" "qnxuser@$RG_QNX_IP:$2" < /dev/null 3>&- 9>&-
}
tget() {   # tget REMOTE LOCAL : a target file read as root; no empty copies
  local c
  c=$(_rootcmd "cat $1") || return 1
  cmdlog 'target(root)' "cat $1   (to $2)"
  [ "$DRY" = 1 ] && return 0
  _ssh "$c" > "$2" 2>/dev/null || { rm -f "$2"; return 1; }
  [ -s "$2" ] || { rm -f "$2"; return 1; }
}
listing() {   # listing : pidin -f an as root; status 1 when no listing came back (or an empty one)
  local out
  out=$(tsudo_q "pidin -f an" 2>/dev/null) || return 1
  [ -n "$out" ] || return 1
  printf '%s\n' "$out"
}
target_pids() {   # target_pids NAME : pids of processes named NAME (a name of 16+ characters that
  # is a prefix of NAME counts: pidin may cut names); status 1 when no listing came back
  local out
  out=$(listing) || return 1
  printf '%s\n' "$out" | awk -v n="$1" '
    { pid = ""; hit = 0
      for (i = 1; i <= NF; i++) {
        if (pid == "" && $i ~ /^[0-9]+$/) pid = $i
        t = $i; sub(/.*\//, "", t)
        if (t == n || (length(t) >= 16 && index(n, t) == 1)) hit = 1 }
      if (hit && pid != "") print pid }' | sort -u | tr '\n' ' ' | sed 's/ $//'
}
ours_running() {   # ours_running : our names still listed ("" none; "unknown(ssh)" no listing)
  local out
  out=$(listing) || { echo "unknown(ssh)"; return 0; }
  printf '%s\n' "$out" | awk -v a="$GATE_NAME" -v b="$GUARD_NAME" '
    function ours(t, n) { return t == n || (length(t) >= 16 && index(n, t) == 1) }
    { for (i = 1; i <= NF; i++) { t = $i; sub(/.*\//, "", t)
        if (ours(t, a)) print a; else if (ours(t, b)) print b } }' | sort -u | tr '\n' ' ' | sed 's/ $//'
}

# ---------------------------------------------------------------- our target processes
gate_args() {   # tools/gate_test.sh gate_args, with this batch's plant address and backstop
  printf -- '--dev %s --period-us %s --lease-periods %s --unlatch-decisions %s --writer-uid %s --reader-gid %s --plant %s:%s --cpu %s --run-as %s --seconds %s' \
    "$DEV" "$PERIOD_US" "$LEASE_PERIODS" "$K" "$WRITER_UID" "$READER_GID" "$PLANT_IP" "$PORT_MOTOR" \
    "$GATE_CPU" "$GATE_RUNAS" "$GATE_S"
}
guard_args() {   # tools/gate_test.sh guard_args with the RNG1 range path (no --no-sim-range)
  printf -- '--run-as %s --gate %s --gate-cpu %s --period-us %s --seconds %s' "$GUARD_RUNAS" \
    "$DEV" "$GUARD_GATE_CPU" "$PERIOD_US" "$GUARD_S"
}
tpoll() {   # tpoll SECONDS ROOT_CMD : until ROOT_CMD succeeds, 1 s apart, for SECONDS of wall clock
  # (as gate_test.sh's tpoll: a slow ssh call does not stretch the wait beyond one call)
  local end=$((SECONDS + $1))
  while [ "$SECONDS" -lt "$end" ]; do
    tsudo_q "$2" >/dev/null 2>&1 && return 0
    sleep 1
  done
  return 1
}
gate_start() {   # rg_gate as root, detached; waits up to 20 s (wall clock) for its device
  local pid
  GATE_TRIED=1
  tsudo "nohup $RGATE $GATE_ARGS > $GATE_LOG 2>&1 < /dev/null & echo \$! > $GATE_PIDF" || return 1
  cmdlog 'target(root)' "test -e $DEV   (polled 1/s for up to 20 s)"
  cmdlog 'target(root)' "cat $GATE_PIDF"
  [ "$DRY" = 1 ] && return 0
  tpoll 20 "test -e $DEV" || { note "the device $DEV did not appear within 20 s"; return 1; }
  pid=$(tsudo_q "cat $GATE_PIDF" 2>/dev/null | tr -cd '0-9')
  isnum "$pid" || { note "no pid of rg_gate in $GATE_PIDF"; return 1; }
  note "rg_gate running (pid $pid on the target), device $DEV"
}
guard_start() {   # rg_guardd as root, detached; running 3 s later and no usage error in its log
  local pid
  GUARD_TRIED=1
  tsudo "nohup $RGUARD $GUARD_ARGS > $GUARD_LOG 2>&1 < /dev/null & echo \$! > $GUARD_PIDF" || return 1
  sleep_s 3
  cmdlog 'target(root)' "cat $GUARD_PIDF; kill -0 <its pid>; grep -q -e \"Address already in use\" -e usage: -e refusing $GUARD_LOG   (must not match)"
  [ "$DRY" = 1 ] && return 0
  pid=$(tsudo_q "cat $GUARD_PIDF" 2>/dev/null | tr -cd '0-9')
  isnum "$pid" || { note "no pid of rg_guardd in $GUARD_PIDF"; return 1; }
  if tsudo_q "grep -q -e \"Address already in use\" -e usage: -e refusing $GUARD_LOG" >/dev/null 2>&1; then
    note "rg_guardd refused to run (see guard.log)"; return 1
  fi
  tsudo_q "kill -0 $pid" >/dev/null 2>&1 || { note "rg_guardd (pid $pid) is not running 3 s after its start"; return 1; }
  note "rg_guardd running (pid $pid on the target)"
}
stop_target() {   # stop_target NAME : SIGCONT + SIGTERM by its unique name; SIGKILL after 15 s.
  # 0 once pidin no longer lists NAME after the SIGTERM, 2 after the SIGKILL, 3 never confirmed
  # (still listed, or no listing came back: a failed ssh is never "stopped"). The waits are wall
  # clock (SECONDS), as gate_test.sh's stop_name: a slow listing does not stretch them.
  local n=$1 end pids
  case "$n" in "$GATE_NAME"|"$GUARD_NAME") ;; *) echo "qnx_batch: refusing to slay '$n'" >&2; return 3 ;; esac
  tsudo_ok "slay -f -Q -s SIGCONT $n; slay -f -Q $n" >/dev/null 2>&1
  if [ "$DRY" = 1 ]; then
    cmdlog 'target(root)' "slay -f -Q -s SIGKILL $n   (unless pidin -f an shows it gone within 15 s)"
    return 0
  fi
  end=$((SECONDS + 15))
  while [ "$SECONDS" -lt "$end" ]; do
    if pids=$(target_pids "$n"); then [ -z "$pids" ] && return 0; fi
    sleep 1
  done
  tsudo_ok "slay -f -Q -s SIGKILL $n" >/dev/null 2>&1
  end=$((SECONDS + 5))
  while [ "$SECONDS" -lt "$end" ]; do
    if pids=$(target_pids "$n"); then [ -z "$pids" ] && return 2; fi
    sleep 1
  done
  return 3
}

# ---------------------------------------------------------------- host children (by PID only)
stop_child() {   # stop_child PID WHAT : SIGTERM to our own child, SIGKILL after 5 s, then wait
  local pid=$1 what=$2 i=0
  [ -n "$pid" ] || return 0
  cmdlog host "kill -TERM $pid   ($what, only while it runs; SIGKILL after 5 s)"
  [ "$DRY" = 1 ] && return 0
  if kill -0 "$pid" 2>/dev/null; then
    kill -TERM "$pid" 2>/dev/null
    while [ "$i" -lt 50 ] && kill -0 "$pid" 2>/dev/null; do sleep 0.1; i=$((i + 1)); done
    if kill -0 "$pid" 2>/dev/null; then
      note "$what (pid $pid) still runs 5 s after SIGTERM: SIGKILL"
      kill -KILL "$pid" 2>/dev/null
    fi
  fi
  wait "$pid" 2>/dev/null
  note "$what (pid $pid) stopped: exit $?"
}

# ---------------------------------------------------------------- teardown (the EXIT trap)
on_signal() { note "signal $(($1 - 128)): tearing down"; exit "$1"; }
teardown() {
  local rc=$? left="" r_guard=0 r_gate=0 kept="" rmlist
  [ "$TORN_DOWN" = 1 ] && return 0
  TORN_DOWN=1
  trap '' INT TERM HUP          # a second signal must not cut the teardown short
  PH=teardown
  stop_child "$RELAY_PID" relay
  [ -n "$RELAY_PID" ] && [ -f "$DIR/relay.pid" ] && [ "$DRY" = 0 ] && { note "removing the relay's stale pid file"; rm -f "$DIR/relay.pid"; }
  stop_child "$L0_PID" amr_sim
  if [ "$DEPLOYED" = 1 ]; then
    stop_target "$GUARD_NAME"; r_guard=$?
    stop_target "$GATE_NAME"; r_gate=$?
    [ "$r_guard" = 2 ] && note "rg_guardd needed SIGKILL"
    [ "$r_gate" = 2 ] && note "rg_gate needed SIGKILL"
    [ "$r_guard" = 3 ] && note "rg_guardd: its stop was not confirmed"
    [ "$r_gate" = 3 ] && note "rg_gate: its stop was not confirmed"
    # the last word: a listing that names neither (a failed listing never counts as stopped)
    cmdlog 'target(root)' "pidin -f an   (none of our names may be left)"
    [ "$DRY" = 1 ] || left=$(ours_running)
    # the logs of the processes we started (or tried to); one that cannot be fetched is the only
    # copy of that process's record, so it stays on the target with its pid file
    if [ "$GATE_TRIED" = 1 ] && ! tget "$GATE_LOG" "$DIR/gate.log"; then
      note "gate.log could not be fetched"; kept="$GATE_LOG $GATE_PIDF"
    fi
    if [ "$GUARD_TRIED" = 1 ] && ! tget "$GUARD_LOG" "$DIR/guard.log"; then
      note "guard.log could not be fetched"; kept="${kept:+$kept }$GUARD_LOG $GUARD_PIDF"
    fi
    if [ -z "$left" ]; then
      rmlist="$RGATE $RGUARD"
      case " $kept " in *" $GATE_LOG "*) ;; *) rmlist="$rmlist $GATE_LOG $GATE_PIDF" ;; esac
      case " $kept " in *" $GUARD_LOG "*) ;; *) rmlist="$rmlist $GUARD_LOG $GUARD_PIDF" ;; esac
      tsudo_ok "rm -f $rmlist" >/dev/null 2>&1 \
        || note "WARNING: our /tmp files on the target could not be removed"
      if [ -n "$kept" ]; then
        note "WARNING: not fetched, so left on the target ($RG_QNX_IP): $kept (copy them before the target stops; the batch directory lacks them)"
        [ "$rc" = 0 ] && rc=10
      fi
    else
      tsudo_ok "rm -f $RGATE $RGUARD" >/dev/null 2>&1
      note "WARNING: still on the target or not confirmed gone: $left (its logs and pid files stay in /tmp there)"
      rc=10
    fi
  fi
  if [ "$DRY" = 1 ]; then
    EXIT_CODE=$rc
    meta_args
    echo "  meta.json (as written at the end):" >&3
    "$PY" -c "$META_PY" "$HERE" - "${META_ARGS[@]}" | sed 's/^/    | /' >&3
    note "dry run: nothing was run; exit $rc"
    exit "$rc"
  fi
  EXIT_CODE=$rc
  UTC_END=$(date -u +%Y-%m-%dT%H:%M:%SZ)
  meta
  if [ "$META_OK" = 1 ]; then note "batch directory $DIR: exit $rc"; else note "exit $rc"; fi
  exit "$rc"
}

# ---------------------------------------------------------------- preflight helpers
udp_busy() {   # udp_busy SS_OUTPUT PORT ADDR|any : print the ss lines bound on PORT at ADDR or a
  # wildcard address (any: at any address); status 0 when there is one
  printf '%s\n' "$1" | awk -v port="$2" -v ip="$3" '
    { loc = ""
      for (i = 1; i <= NF; i++) if (index($i, ":") > 0) { loc = $i; break }
      if (loc == "" || !match(loc, /:[^:]*$/)) next
      p = substr(loc, RSTART + 1); a = substr(loc, 1, RSTART - 1)
      gsub(/\[/, "", a); gsub(/\]/, "", a); sub(/%.*/, "", a)
      if (p != port) next
      if (ip == "any" || a == ip || a == "0.0.0.0" || a == "*" || a == "::" || a == "::ffff:" ip) {
        print; found = 1 } }
    END { exit found ? 0 : 1 }'
}
discover() {   # the addresses that were not given: RG_HOST_VPC_IP (--l1) and RG_HOST_BR_IP
  local out rc=0
  if [ -z "$RG_HOST_VPC_IP" ] && [ "$MODE" = l1 ]; then
    cmdlog host "ip -4 -o route get $RG_ISAAC_IP   (RG_HOST_VPC_IP: its src address)"
    if [ "$DRY" = 1 ]; then
      RG_HOST_VPC_IP=192.0.2.1; note "dry run: 192.0.2.1 stands in for RG_HOST_VPC_IP"
    else
      out=$(ip -4 -o route get "$RG_ISAAC_IP" 2>&1)
      RG_HOST_VPC_IP=$(printf '%s\n' "$out" | awk '{ for (i = 1; i < NF; i++) if ($i == "src") { print $(i + 1); exit } }')
      if valid_ip "$RG_HOST_VPC_IP"; then note "RG_HOST_VPC_IP discovered: $RG_HOST_VPC_IP"
      else note "refused: RG_HOST_VPC_IP could not be discovered (ip route get: $out)"; RG_HOST_VPC_IP=""; rc=1; fi
    fi
  fi
  if [ -z "$RG_HOST_BR_IP" ]; then
    cmdlog host "ip -4 -o addr show virbr0   (RG_HOST_BR_IP: its inet address)"
    if [ "$DRY" = 1 ]; then
      RG_HOST_BR_IP=192.0.2.2; note "dry run: 192.0.2.2 stands in for RG_HOST_BR_IP"
    else
      out=$(ip -4 -o addr show virbr0 2>&1)
      RG_HOST_BR_IP=$(printf '%s\n' "$out" | awk '{ for (i = 1; i < NF; i++) if ($i == "inet") { split($(i + 1), a, "/"); print a[1]; exit } }')
      if valid_ip "$RG_HOST_BR_IP"; then note "RG_HOST_BR_IP discovered: $RG_HOST_BR_IP"
      else note "refused: RG_HOST_BR_IP could not be discovered (ip addr show virbr0: $out)"; RG_HOST_BR_IP=""; rc=1; fi
    fi
  fi
  return "$rc"
}
distinct() {   # the addresses in use must differ pairwise (and none may be 0.0.0.0)
  local a b va vb
  for a in RG_ISAAC_IP RG_QNX_IP RG_HOST_VPC_IP RG_HOST_BR_IP; do
    eval "va=\$$a"
    [ -n "$va" ] || continue
    for b in RG_ISAAC_IP RG_QNX_IP RG_HOST_VPC_IP RG_HOST_BR_IP; do
      [ "$a" = "$b" ] && break
      eval "vb=\$$b"
      [ "$va" = "$vb" ] && { note "refused: $a and $b are both $va"; return 1; }
    done
    [ "$va" != 0.0.0.0 ] || { note "refused: $a is 0.0.0.0"; return 1; }
  done
  return 0
}
preflight() {
  local ok=1 out left spec p specs
  PH=preflight
  cmdlog host "pgrep -x llama-server   (must find none)"
  if [ "$DRY" = 0 ] && pgrep -x llama-server >/dev/null 2>&1; then
    note "refused: llama-server is running (stop it with tools/llm_server.sh stop)"; ok=0
  fi
  discover || ok=0
  distinct || ok=0
  # the relay's sockets: A, B, C (and E with --leg4)
  specs="${RG_HOST_VPC_IP:--}:$PORT_PROPOSAL ${RG_HOST_BR_IP:--}:$PORT_DECISION ${RG_HOST_VPC_IP:--}:$PORT_CONTROL"
  [ "$LEG4" = 1 ] && specs="$specs ${RG_HOST_BR_IP:--}:$PORT_MOTOR"
  if [ "$MODE" = l1 ]; then
    cmdlog host "ss -uln   (nothing on $(printf '%s' "$specs" | sed 's/ /, /g') or a wildcard address on those ports)"
  else
    cmdlog host "ss -uln   (nothing on $PORT_DECISION or $PORT_MOTOR, any address: amr_sim binds 0.0.0.0)"
  fi
  if [ "$DRY" = 0 ]; then
    if ! out=$(ss -uln 2>&1); then
      note "refused: ss -uln failed: $out"; ok=0
    elif [ "$MODE" = l1 ]; then
      for spec in $specs; do
        case "$spec" in -:*) continue ;; esac     # an address whose discovery already refused
        if left=$(udp_busy "$out" "${spec##*:}" "${spec%:*}"); then
          note "refused: UDP $spec is taken: $(printf '%s' "$left" | tr -s ' \n' '  ')"; ok=0
        fi
      done
    else
      for p in "$PORT_DECISION" "$PORT_MOTOR"; do
        if left=$(udp_busy "$out" "$p" any); then
          note "refused: UDP port $p is taken: $(printf '%s' "$left" | tr -s ' \n' '  ')"; ok=0
        fi
      done
    fi
  fi
  # no rg_* process (ours from an earlier batch, gate_test.sh's, demo_run.sh's rg_perceptd, ...)
  # and no gate_probe*: each would act on this batch's guard, gate or ports
  cmdlog 'target(root)' "pidin -f an   (no rg_* or gate_probe* process may be left)"
  if [ "$DRY" = 0 ]; then
    if out=$(listing); then
      left=$(printf '%s\n' "$out" | awk '{ for (i = 1; i <= NF; i++) { t = $i; sub(/.*\//, "", t)
             if (t ~ /^(rg_|gate_probe)/) print t } }' | sort -u | tr '\n' ' ' | sed 's/ $//')
      [ -z "$left" ] || { note "refused: left on the target: $left"; ok=0; }
    else
      note "refused: no process listing came back from the target ($RG_QNX_IP)"; ok=0
    fi
  fi
  # an SLM test configuration of tools/gate_test.sh --live left behind (the image's own slm
  # paths, such as /dev/slm-init, are not ours and are left alone)
  cmdlog target "ls /dev   (no slm-rgtest-* may be left)"
  if [ "$DRY" = 0 ]; then
    if out=$(_ssh "ls /dev" 2>/dev/null) && [ -n "$out" ]; then
      left=$(printf '%s\n' "$out" | tr -s ' \t' '\n\n' | grep '^slm-rgtest-' | sort -u | sed 's|^|/dev/|' | tr '\n' ' ' | sed 's/ $//')
      [ -z "$left" ] || { note "refused: left on the target: $left"; ok=0; }
    else
      note "refused: no /dev listing came back from the target ($RG_QNX_IP)"; ok=0
    fi
  fi
  cmdlog host "timeout 20 ping -c 3 $RG_ISAAC_IP"
  if [ "$DRY" = 0 ] && ! timeout 20 ping -c 3 "$RG_ISAAC_IP" >/dev/null 2>&1 3>&- 9>&-; then
    note "refused: $RG_ISAAC_IP does not answer ping"; ok=0
  fi
  [ "$ok" = 1 ] || fail 9 "preflight refused"
}

# ---------------------------------------------------------------- 1. the lock
PH=lock
if [ "$DRY" = 1 ]; then
  note "DRY RUN: every command is printed; nothing is run on the target or here"
else
  for t in flock sshpass timeout ss ip ping pgrep "$PY"; do
    command -v "$t" >/dev/null 2>&1 || { echo "qnx_batch: needs $t on this host" >&2; exit 9; }
  done
  exec 9>>"$LOCK" || { echo "qnx_batch: cannot open the lock file $LOCK" >&2; exit 9; }
  note "waiting for the target lock $LOCK (at most $LOCK_WAIT s)"
  flock -w "$LOCK_WAIT" 9 || { echo "qnx_batch: the target lock $LOCK stayed busy for $LOCK_WAIT s: exit 3" >&2; exit 3; }
fi
cmdlog host "exec 9>>$LOCK; flock -w $LOCK_WAIT 9   (held until this script exits)"

# ---------------------------------------------------------------- 2. the trap
trap 'on_signal 129' HUP
trap 'on_signal 130' INT
trap 'on_signal 143' TERM
trap teardown EXIT

# ---------------------------------------------------------------- the batch directory, meta.json
PH=setup
STAMP=$(date -u '+%Y%m%dT%H%M%SZ|%Y-%m-%dT%H:%M:%SZ|%m%d%H%M%S')
UTC=${STAMP%%|*}; rest=${STAMP#*|}; UTC_ISO=${rest%%|*}; MMDDHHMMSS=${rest#*|}
SFX=${SFX:-isb$MMDDHHMMSS}
DIR_NAME=${UTC}_$MODE
BATCH_ID=${MODE}_$UTC
DIR=$BATCH_ROOT/$DIR_NAME
GATE_NAME=rg_gate_$SFX; GUARD_NAME=rg_guardd_$SFX
RGATE=/tmp/$GATE_NAME; RGUARD=/tmp/$GUARD_NAME; DEV=/dev/rg_motor_$SFX
GATE_LOG=/tmp/$GATE_NAME.log; GATE_PIDF=/tmp/$GATE_NAME.pid
GUARD_LOG=/tmp/$GUARD_NAME.log; GUARD_PIDF=/tmp/$GUARD_NAME.pid
cmdlog host "mkdir -p $BATCH_ROOT && mkdir $DIR"
if [ "$DRY" = 0 ]; then
  [ ! -e "$DIR" ] || fail 9 "the batch directory $DIR exists"
  mkdir -p "$BATCH_ROOT" && mkdir "$DIR" || fail 9 "cannot make the batch directory $DIR"
  BLOG=$DIR/batch.log
  META_OK=1
  : > "$BLOG"
fi
note "--$MODE batch $BATCH_ID: scenarios $SCENARIOS, $DURATION s each, seed $SEED; SFX $SFX; backstops: guard $GUARD_S s, gate $GATE_S s, $( [ "$MODE" = l1 ] && echo "relay $RELAY_S s after the ACK" || echo "amr_sim $L0_S s per run"); target $RG_QNX_IP; directory $DIR"
meta

# ---------------------------------------------------------------- 3. preflight
preflight
case "$MODE" in
  l1) if [ "$LEG4" = 1 ]; then PLANT_IP=$RG_HOST_BR_IP; else PLANT_IP=$RG_ISAAC_IP; fi ;;
  l0) PLANT_IP=$RG_HOST_BR_IP ;;
esac
GATE_ARGS=$(gate_args); GUARD_ARGS=$(guard_args)
note "addresses: rg-isaac $RG_ISAAC_IP, this host's VPC ${RG_HOST_VPC_IP:-(not used)}, bridge $RG_HOST_BR_IP, guest $RG_QNX_IP; RGM1 to $PLANT_IP:$PORT_MOTOR$( [ "$LEG4" = 1 ] && echo " (--leg4: the relay forwards it to $RG_ISAAC_IP:$PORT_MOTOR)")"

# ---------------------------------------------------------------- 4. binaries
PH=binaries
if [ -f "$BIN_DIR/build/rg_gate" ] && [ -f "$BIN_DIR/build/rg_guardd" ]; then
  note "binaries: $BIN_DIR/build (no build)"
else
  cmdlog host "(cd $BIN_DIR && . $QNX_SDP_ENV && make qnx) > $DIR/build.log 2>&1"
  if [ "$DRY" = 0 ]; then
    [ -f "$QNX_SDP_ENV" ] || fail 10 "build/rg_gate or build/rg_guardd is missing and $QNX_SDP_ENV does not exist"
    ( cd "$BIN_DIR" && . "$QNX_SDP_ENV" >/dev/null 2>&1 && make qnx ) > "$DIR/build.log" 2>&1 3>&- 9>&- \
      || fail 10 "make qnx failed in $BIN_DIR (see build.log)"
    [ -f "$BIN_DIR/build/rg_gate" ] && [ -f "$BIN_DIR/build/rg_guardd" ] \
      || fail 10 "make qnx made no build/rg_gate or build/rg_guardd"
  fi
fi
cmdlog host "sha256sum $BIN_DIR/build/rg_gate $BIN_DIR/build/rg_guardd"
if [ "$DRY" = 1 ]; then
  SHA_GATE=$(printf '0%.0s' $(seq 1 64)); SHA_GUARD=$SHA_GATE
else
  SHA_GATE=$(sha "$BIN_DIR/build/rg_gate"); SHA_GUARD=$(sha "$BIN_DIR/build/rg_guardd")
fi
for v in "$SHA_GATE" "$SHA_GUARD"; do
  case "$v" in *[!0-9a-f]*) fail 10 "not a sha256: '$v'" ;; esac
  [ "${#v}" = 64 ] || fail 10 "not a sha256: '$v'"
done
note "commit $COMMIT; sha256 rg_gate $SHA_GATE, rg_guardd $SHA_GUARD"
meta

# ---------------------------------------------------------------- 5. deploy
PH=deploy
DEPLOYED=1
tput_file "$BIN_DIR/build/rg_gate" "$RGATE" && tput_file "$BIN_DIR/build/rg_guardd" "$RGUARD" \
  && tssh "chmod 755 $RGATE $RGUARD" || fail 10 "deploy to the target failed"
meta

# ---------------------------------------------------------------- 6. gate, 7. guard
PH=gate
gate_start || fail 10 "rg_gate did not start"
PH=guard
guard_start || fail 10 "rg_guardd did not start"

# ---------------------------------------------------------------- 8. the batch
RC=0
if [ "$MODE" = l1 ]; then
  PH=relay
  RELAY_CMD=("$PY" "$HERE/rg_udp_relay.py" --vpc-ip "$RG_HOST_VPC_IP" --br-ip "$RG_HOST_BR_IP"
             --isaac-ip "$RG_ISAAC_IP" --qnx-ip "$RG_QNX_IP" --go "$BATCH_ID"
             --scenarios "$SCENARIOS" --duration "$DURATION" --seed "$SEED"
             --max-seconds "$RELAY_S" --commit "$COMMIT" --sfx "$SFX"
             --bin-sha "rg_gate=$SHA_GATE" --bin-sha "rg_guardd=$SHA_GUARD"
             --pid-file "$DIR/relay.pid")
  [ "$LEG4" = 1 ] && RELAY_CMD+=(--leg4)
  cmdlog host "${RELAY_CMD[*]} > $DIR/relay.log 2>&1 &   (fd 9 closed; waited for)"
  if [ "$DRY" = 1 ]; then
    RELAY_PID="<relay pid>"
  else
    PYTHONDONTWRITEBYTECODE=1 "${RELAY_CMD[@]}" > "$DIR/relay.log" 2>&1 < /dev/null 3>&- 9>&- &
    RELAY_PID=$!
    note "relay running (pid $RELAY_PID): GO $BATCH_ID to $RG_ISAAC_IP until the ACK; watch it with: tail -f $DIR/relay.log"
    wait "$RELAY_PID"
    RELAY_RC=$?
    RELAY_PID=""
    # How the relay ended (step 8): the first note of a datagram dropped before the ACK (the relay
    # repeats it every 100th time), the DONE line (wire.DONE_STATUSES have digits too: no-rgm1),
    # the stop line, the notes that end in ': exit N' (rg_udp_relay.py's and relay.py's: no ACK, no
    # DONE, a setup error, a signal during the setup, an unexpected error) and, when the drop note
    # is the only match (a relay killed after the ACK), the last status line; only without any of
    # them (an argparse error, a traceback before main) the last line (after a run: the counters)
    RELAY_END=$(awk '/dropped: no ACK of / { if (!hint++) print; next } /^t=[0-9]+\.[0-9] relay / { status = $0 }
                     /DONE [a-z0-9-]+ of |stopping the relay of |: exit [0-9]+$/ { print; other = 1 }
                     END { if (hint && !other && status != "") print status }' "$DIR/relay.log" 2>/dev/null)
    [ -n "$RELAY_END" ] || RELAY_END=$(tail -n 1 "$DIR/relay.log" 2>/dev/null)
    note "relay exit $RELAY_RC: ${RELAY_END:-relay.log is empty}"
    RC=$RELAY_RC
  fi
else
  PH=amr_sim
  for s in $SCEN_WORDS; do
    sleep_s 3
    L0_CMD=(timeout "$L0_S" "$PY" "$ROOT/sim/amr_sim.py" --actuation gate --qnx-ip "$RG_QNX_IP"
            --realtime --motion legacy --seed "$SEED" --duration "$DURATION" --scenario "$s"
            --json --csv "$DIR/${s}_run.csv")
    cmdlog host "RG_STATE_UDP=$RG_ISAAC_IP:$PORT_STATE ${L0_CMD[*]} > $DIR/${s}_amr.json 2> $DIR/${s}_amr.err &   (fd 9 closed; waited for)"
    if [ "$DRY" = 1 ]; then
      rc=0
    else
      RG_STATE_UDP="$RG_ISAAC_IP:$PORT_STATE" PYTHONDONTWRITEBYTECODE=1 "${L0_CMD[@]}" \
        > "$DIR/${s}_amr.json" 2> "$DIR/${s}_amr.err" < /dev/null 3>&- 9>&- &
      L0_PID=$!
      wait "$L0_PID"
      rc=$?
      L0_PID=""
      note "amr_sim $s: exit $rc"
    fi
    L0_RUNS="$L0_RUNS $s:$rc"
    [ "$rc" = 0 ] || L0_FAILED=1
    meta
  done
  [ "$L0_FAILED" = 0 ] || RC=1
fi
exit "$RC"
