#!/usr/bin/env bash
# demo_run.sh - one orchestrator for recording the ReflexGuard demo video.
#
# Runs ON THE BUILD VM (x86_64 Ubuntu, repo ~/reflexguard, QNX SDP 8.0 in ~/qnx800) against
# the QNX 8.0 Quick Start Target in QEMU (default 192.168.122.146, the documented QSTI test
# account qnxuser/qnxuser). Every step prints a banner for the screen recording.
# Shot list and recording procedure: docs/demo-runbook.md.
#
# usage: tools/demo_run.sh [--dry-run] [--mock] COMMAND [ARGS]
#
#   preflight                tools, build outputs, target reachable, stray rg_* processes
#   build                    make qnx (sources $QNX_SDP/qnxsdp-env.sh)
#   deploy                   copy binaries + frames to NEW unique names /tmp/<name>_demoHHMMSS on
#                            the target; keyfile qnx/config/demo-keys.txt -> root-owned, mode 0400
#   guard [--auth]           start rg_guardd detached (--run-as 1000:1000); --auth adds
#                            --keyfile <deployed keys> --require-auth; log in /tmp on the target
#   percept [bounded|reference|cpubudget] [SECONDS]
#                            start rg_perceptd detached on qnx/tests/data/demo_mix.csv
#   smoke                    tools/smoke_guardd.py   (guard without --auth; expect SMOKE 18/18)
#   redteam                  tools/redteam.py        (guard without --auth)
#   auth                     tools/auth_smoke.py     (guard with --auth; expect AUTH SMOKE PASS)
#   vectors                  gen/test_vectors.json through vectors_cli ON THE TARGET (expect 109/109)
#   sim SCENARIO [on|off] [--duration S] [--seed N] [--realtime]
#                            SCENARIO = none scene_text slowdown lying_cert geofence all
#                            on:  --realtime against the target's rg_guardd (with --mock: the
#                                 Python mock monitor bridge/mock_qnx.py on 127.0.0.1)
#                            off: the AI's request is applied directly (no monitor, no target)
#                            writes CSV, summary and animated HTML into ~/demo_out
#   stats [guard|percept] [--follow [N]]   latest STATS line from the daemon's own log
#   threads                  pidin lines (thread priorities) of the processes this script started
#   nms [--full]             IoU operation counts of our NMS on the sample frames (host build);
#                            --full also runs the whole suite (adversarial table, check count)
#   rgen                     Safety as Code: regenerate gen/ from spec/amr-warehouse.yaml
#   stop [all|guard|percept] slay ONLY the names recorded in ~/demo_out/started.txt
#   reset                    stop all + move this take's outputs to ~/demo_out/take_<time>/
#
# --dry-run  print target and tool commands instead of running them (plumbing check anywhere)
# --mock     sim only: use bridge/mock_qnx.py on 127.0.0.1 instead of the QNX target (rehearsal)
# env: QNX_IP QNX_USER QNX_PASS QNX_SDP DEMO_OUT RUN_AS PERIOD_US GUARD_SECONDS SIM_DURATION
#      SIM_SEED PYTHON NO_COLOR
#
# Rules kept by this script: it never slays generic names and never uses pkill -f (only the
# unique names it deployed and recorded); every target command has a timeout; daemons run
# detached with their output in a log file, because interactive SSH output can stall under load.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${DEMO_OUT:-$HOME/demo_out}"
QNX_IP="${QNX_IP:-192.168.122.146}"
QNX_USER="${QNX_USER:-qnxuser}"
QNX_PASS="${QNX_PASS:-qnxuser}"      # documented QSTI test account, not a secret
QNX_SDP="${QNX_SDP:-$HOME/qnx800}"
RUN_AS="${RUN_AS:-1000:1000}"
PERIOD_US="${PERIOD_US:-10000}"      # QEMU demo profile: 10 ms control period (1 ms on bare metal)
GUARD_SECONDS="${GUARD_SECONDS:-1800}" # safety net: a forgotten guard exits by itself after 30 min
SIM_DURATION="${SIM_DURATION:-45}"   # same as results/sim_vs_qnx_target_2026-11-30.json
SIM_SEED="${SIM_SEED:-1}"
PY="${PYTHON:-python3}"
set_paths() {  # state files live in $OUT; --dry-run uses $OUT/dry-run so it never touches real state
  STATE="$OUT/deployed.env"          # names of the current deployment
  STARTED="$OUT/started.txt"         # processes started by this script and not stopped yet
  HISTORY="$OUT/history.txt"         # every start (stats can read the log after a stop)
  FED="$OUT/percept_fed.txt"         # guard logs whose perception link rg_perceptd has fed
  GAP_FILE="$OUT/last_guard_traffic" # when the last tool that talks to the guard finished
}
set_paths
DRY=0
MOCK=0
MOCK_PID=''
export QNX_IP                        # read by tools/redteam.py and tools/auth_smoke.py
export SSHPASS="$QNX_PASS"           # sshpass -e: keeps the password off the process list
cd "$REPO"

# ---------------------------------------------------------------- output helpers
if [ -t 1 ] && [ -z "${NO_COLOR:-}" ]; then
  C_B=$'\033[1;97;44m'; C_OK=$'\033[1;30;42m'; C_BAD=$'\033[1;97;41m'; C_W=$'\033[1;33m'
  C_DIM=$'\033[2m'; C_0=$'\033[0m'
else
  C_B=''; C_OK=''; C_BAD=''; C_W=''; C_DIM=''; C_0=''
fi
W=78
rule() { printf '%*s' "$W" '' | tr ' ' '='; }
banner() {  # big step banner for the recording
  printf '\n%s%s%s\n%s%-*s%s\n%s%s%s\n' "$C_B" "$(rule)" "$C_0" "$C_B" "$W" "  REFLEXGUARD | $*" "$C_0" \
    "$C_B" "$(rule)" "$C_0"
}
result() {  # result ok|bad TEXT : one big coloured result line
  local c="$C_OK"
  [ "$1" = ok ] || c="$C_BAD"
  shift
  printf '%s%-*s%s\n' "$c" "$W" "  >> $*" "$C_0"
}
note() { printf '  %s\n' "$*"; }
cmdline() { printf '%s  %s%s\n' "$C_DIM" "$*" "$C_0"; }   # the command being run, for viewers
warn() { printf '%s  ! %s%s\n' "$C_W" "$*" "$C_0" >&2; }
die() { printf '%s  FAILED: %s %s\n' "$C_BAD" "$*" "$C_0" >&2; exit 1; }
indent() { awk -v m="${1:-100000}" 'NR <= m { print "  | " $0 }'; }  # reads all input: no SIGPIPE
need() { command -v "$1" >/dev/null 2>&1 || die "$1 not found${2:+ ($2)}"; }
usage() { awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"; }

with_timeout() {  # with_timeout SECONDS CMD... ; Ctrl-C still reaches CMD
  local secs=$1
  shift
  if command -v timeout >/dev/null 2>&1; then timeout --foreground -k 5 "$secs" "$@"; return; fi
  if command -v gtimeout >/dev/null 2>&1; then gtimeout --foreground -k 5 "$secs" "$@"; return; fi
  "$@" <&0 &                     # fallback (macOS without coreutils)
  local pid=$! rc=0 wd
  ( sleep "$secs" && kill -TERM "$pid" && sleep 5 && kill -KILL "$pid" ) >/dev/null 2>&1 &
  wd=$!
  wait "$pid" || rc=$?
  kill "$wd" 2>/dev/null || true
  wait "$wd" 2>/dev/null || true
  return "$rc"
}

shown() {  # shown ARGS... : the command line as a viewer would type it
  local a s=''
  for a in "$@"; do
    case "$a" in *[[:space:]\'\"\$\|\&\;\<\>]*) s="$s '$a'" ;; *) s="$s $a" ;; esac
  done
  printf '%s' "${s# }"
}
run_local() {  # run_local SECONDS CMD...  (printed, not run, under --dry-run)
  local secs=$1
  shift
  cmdline "vm\$ $(shown "$@")"
  if [ "$DRY" = 1 ]; then printf '    [dry-run] not run\n' >&2; return 0; fi
  with_timeout "$secs" "$@"
}

# ---------------------------------------------------------------- target access
SSH_OPTS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR
          -o ConnectTimeout=10 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
tssh() {  # tssh SECONDS 'REMOTE COMMAND'  (as $QNX_USER, stdin closed, timeout)
  local secs=$1
  shift
  if [ "$DRY" = 1 ]; then printf '    [dry-run] ssh %s@%s %s\n' "$QNX_USER" "$QNX_IP" "$*" >&2; return 0; fi
  need sshpass "sudo apt-get install -y sshpass"
  with_timeout "$secs" sshpass -e ssh "${SSH_OPTS[@]}" "$QNX_USER@$QNX_IP" "$@" </dev/null
}
tscp() {  # tscp SECONDS LOCAL_FILE REMOTE_PATH
  if [ "$DRY" = 1 ]; then printf '    [dry-run] scp %s %s@%s:%s\n' "$2" "$QNX_USER" "$QNX_IP" "$3" >&2; return 0; fi
  need sshpass
  with_timeout "$1" sshpass -e scp -q "${SSH_OPTS[@]}" "$2" "$QNX_USER@$QNX_IP:$3" </dev/null
}
tput_private() {  # tput_private SECONDS LOCAL_FILE REMOTE_PATH : created with umask 077
  if [ "$DRY" = 1 ]; then printf '    [dry-run] ssh ... "umask 077 && cat > %s" < %s\n' "$3" "$2" >&2; return 0; fi
  need sshpass
  with_timeout "$1" sshpass -e ssh "${SSH_OPTS[@]}" "$QNX_USER@$QNX_IP" "umask 077 && cat > $3" <"$2"
}
as_root() { printf "echo '%s' | sudo -S -p '' %s" "$QNX_PASS" "$*"; }  # remote command string

remote_start() {  # remote_start NAME LOG ARGS... : detached on the target, as root via sudo
  local name=$1 log=$2
  shift 2
  local cmd
  cmd="$(as_root "/tmp/$name $*")"
  cmdline "qnx\$ sudo /tmp/$name $*  > $log 2>&1 &"
  # no tty and every fd redirected, so ssh returns at once; nohup only if the image has it
  tssh 20 "NH=; command -v nohup >/dev/null 2>&1 && NH=nohup; \$NH sh -c \"$cmd\" > $log 2>&1 < /dev/null & echo detached" >/dev/null \
    || die "could not start $name on $QNX_IP (ssh failed or timed out; see preflight)"
}

pidin_all() { tssh 25 pidin 2>/dev/null || true; }
proc_names() {  # proc_names PIDIN_TEXT SUBSTRING : process basenames containing SUBSTRING
  printf '%s\n' "$1" | awk -v s="$2" 'NR > 1 { for (i = 1; i <= NF; i++) { k = $i; sub(/.*\//, "", k); if (index(k, s)) print k } }' | sort -u
}
# a pidin token names our process if its basename is NAME, or a prefix of it of 16+ characters
# (tolerates a truncated name column; our names are unique per deployment)
MATCH_AWK='function ours(t, n) { sub(/.*\//, "", t); return t == n || (length(t) >= 16 && index(n, t) == 1) }'
is_running() {  # is_running NAME : process present in pidin
  [ "$DRY" = 1 ] && return 0
  local out
  out="$(pidin_all)"
  awk -v n="$1" "$MATCH_AWK"' NR > 1 { for (i = 1; i <= NF; i++) if (ours($i, n)) f = 1 } END { exit !f }' <<<"$out"
}
show_threads() {  # show_threads NAME... : pidin header + every thread line of those processes
  [ "$DRY" = 1 ] && { tssh 25 pidin; return 0; }
  local out
  out="$(pidin_all)"
  [ -n "$out" ] || { note "(no pidin output from the target)"; return 0; }
  awk -v names="$*" "$MATCH_AWK"'
    BEGIN { n = split(names, want, " ") }
    NR == 1 { print; next }
    { line[NR] = $0; pid[NR] = $1
      for (i = 1; i <= NF; i++) for (j = 1; j <= n; j++) if (ours($i, want[j])) keep[$1] = 1 }
    END { for (i = 2; i <= NR; i++) if (pid[i] in keep) print line[i] }' <<<"$out"
}
remote_tail() {  # remote_tail LOG [LINES] : last lines of a log on the target ('' under --dry-run)
  tssh 20 "tail -n ${2:-8} $1 2>/dev/null || cat $1" 2>/dev/null || true
}

# ---------------------------------------------------------------- local state
GUARD_BIN=''; PERCEPT_BIN=''; VECTORS_BIN=''; FRAMES_FILE=''; KEYS_FILE=''; DEPLOYED_AT=''
load_state() {
  [ -f "$STATE" ] || return 1
  local k v
  while IFS='=' read -r k v; do
    case "$k" in
      GUARD_BIN|PERCEPT_BIN|VECTORS_BIN|FRAMES_FILE|KEYS_FILE|DEPLOYED_AT) printf -v "$k" '%s' "$v" ;;
    esac
  done <"$STATE"
  [ -n "$GUARD_BIN" ]
}
need_state() { load_state || die "nothing deployed yet: run 'tools/demo_run.sh deploy' first"; }
record_started() {  # record_started NAME ROLE MODE LOG
  local rec="$1 $2 $3 $4 $(date +%s)"
  printf '%s\n' "$rec" >>"$STARTED"
  printf '%s\n' "$rec" >>"$HISTORY"
}
unrecord() {  # unrecord LOG : drop the started.txt entry with that log
  [ -f "$STARTED" ] || return 0
  awk -v l="$1" '$4 != l' "$STARTED" >"$STARTED.tmp" && mv "$STARTED.tmp" "$STARTED"
}
last_field() {  # last_field FILE ROLE N : field N (1 name, 3 mode, 4 log) of ROLE's last entry
  [ -f "$1" ] || return 0
  awk -v r="$2" -v f="$3" '$2 == r { v = $f } END { if (v != "") print v }' "$1"
}
NAME_RE='^rg_(guardd|perceptd)_demo[0-9]{6}$'
valid_name() { [[ "$1" =~ $NAME_RE ]]; }

udp_port_free() {  # the sim, smoke, redteam and auth tools all bind UDP 47801 on this machine
  [ "$DRY" = 1 ] && return 0
  "$PY" - "$1" <<'EOF'
import socket, sys
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.bind(("0.0.0.0", int(sys.argv[1])))
except OSError as e:
    sys.exit("  UDP %s is busy here (%s): another sim/smoke/redteam/auth run is still active" % (sys.argv[1], e))
EOF
}

# Every tool numbers its proposals from 1. The guard accepts a restarted sequence only after 1 s
# of silence (replay protection), so keep >= 2 s between tools that talk to it; otherwise the
# first proposals of a run become REJECT/STALE and the counts drift from results/.
quiet_gap() {
  [ "$DRY" = 1 ] && return 0
  [ -f "$GAP_FILE" ] || return 0
  local last now d
  last="$(cat "$GAP_FILE" 2>/dev/null || true)"
  [[ "$last" =~ ^[0-9]+$ ]] || return 0
  now="$(date +%s)"
  d=$((now - last))
  if [ "$d" -ge 0 ] && [ "$d" -lt 3 ]; then sleep $((3 - d)); fi
}
mark_traffic() { [ "$DRY" = 1 ] || date +%s >"$GAP_FILE"; }

guard_mode_now() { last_field "$STARTED" guard 3; }
require_guard() {  # require_guard plain|auth|any : a guard started by this script must be running
  local mode name hint='guard'
  [ "$1" = auth ] && hint='guard --auth'
  mode="$(guard_mode_now)"
  name="$(last_field "$STARTED" guard 1)"
  [ -n "$mode" ] || die "no guard started by this script is running: run 'tools/demo_run.sh $hint' first"
  if [ "$1" = auth ] && [ "$mode" != auth ]; then
    die "this step needs the guard started with --auth: run 'tools/demo_run.sh guard --auth' first"
  fi
  if [ "$1" = plain ] && [ "$mode" != plain ]; then
    die "the guard runs with --auth: unsigned test traffic would all be REJECT/UNTRUSTED_SOURCE. Run 'tools/demo_run.sh guard' (without --auth) first"
  fi
  is_running "$name" || die "$name is not running any more (it exits after GUARD_SECONDS=$GUARD_SECONDS s): run 'tools/demo_run.sh $hint'"
}

pretty_stats() {  # one rg_guardd STATS line -> one segment per line
  printf '%s\n' "$1" | awk -F' [|] ' '{ for (i = 1; i <= NF; i++) printf "  %s %s\n", (i == 1 ? ">" : "|"), $i }'
}
guard_stats_line() {  # latest STATS line of the guard log $1
  remote_tail "$1" 8 | grep '^STATS' | tail -n 1 || true
}

# ---------------------------------------------------------------- commands
cmd_preflight() {
  banner "PRE-FLIGHT: tools, build outputs, QNX target, stray processes"
  local f bad=0 out names ours
  for f in "$PY" sshpass timeout make; do
    if command -v "$f" >/dev/null 2>&1; then note "ok    $f"; else warn "missing $f"; bad=1; fi
  done
  if [ -f "$QNX_SDP/qnxsdp-env.sh" ]; then note "ok    QNX SDP env $QNX_SDP/qnxsdp-env.sh"; else warn "no $QNX_SDP/qnxsdp-env.sh"; fi
  for f in build/rg_guardd build/rg_perceptd build/vectors_cli_qnx qnx/tests/data/demo_mix.csv qnx/config/demo-keys.txt; do
    if [ -f "$f" ]; then note "ok    $f"; else warn "missing $f (run: tools/demo_run.sh build)"; fi
  done
  if command -v pgrep >/dev/null 2>&1; then
    out="$(pgrep -a qemu-system 2>/dev/null || true)"
    if [ -n "$out" ]; then
      note "QEMU instances on this VM (exactly one should use the QNX disk image):"
      printf '%s\n' "$out" | awk '{ print "  | pid " $1 ": " substr($0, index($0, $2), 110) }'
    else
      warn "no qemu-system process: start the QNX GUI with ~/run-qnx-gui.sh"
    fi
  fi
  if udp_port_free 47801; then note "ok    UDP 47801 free on this VM (decisions come back here)"; else bad=1; fi
  cmdline "qnx\$ uname -a"
  if out="$(tssh 15 'uname -a')"; then
    note "ok    target $QNX_IP: ${out:-<dry-run>}"
  else
    warn "target $QNX_IP not reachable by ssh (QEMU still booting? wrong IP?)"
    bad=1
  fi
  out="$(pidin_all)"
  names="$(proc_names "$out" rg_)"
  ours=''
  if load_state; then ours="$GUARD_BIN $PERCEPT_BIN"; fi
  if [ -n "$names" ]; then
    note "rg_* processes on the target now:"
    local n
    for n in $names; do
      case " $ours " in
        *" $n "*) note "  $n   (started by this script)" ;;
        *) warn "  $n   NOT started by this script: left alone; if it holds UDP 47800-47803, stop it yourself" ;;
      esac
    done
  else
    note "ok    no rg_* processes on the target"
  fi
  if load_state; then
    note "deployed: $GUARD_BIN, $PERCEPT_BIN, $VECTORS_BIN, $FRAMES_FILE, $KEYS_FILE ($DEPLOYED_AT)"
    cmdline "qnx\$ ls -l /tmp/$KEYS_FILE"
    tssh 15 "ls -l /tmp/$KEYS_FILE" | indent || warn "deployed keyfile missing on the target: run deploy again"
  else
    note "nothing deployed yet (run: tools/demo_run.sh deploy)"
  fi
  if [ -s "$STARTED" ]; then note "recorded as started by this script:"; indent <"$STARTED"; fi
  note "local time $(date '+%H:%M:%S %Z')"
  if [ "$bad" = 0 ]; then result ok "pre-flight passed"; else result bad "pre-flight found problems (see above)"; return 1; fi
}

cmd_build() {
  banner "BUILD: make qnx with QNX SDP 8.0 (qcc -Vgcc_ntox86_64)"
  cmdline "vm\$ source $QNX_SDP/qnxsdp-env.sh && make qnx"
  if [ "$DRY" = 1 ]; then printf '    [dry-run] not run\n' >&2; return 0; fi
  [ -f "$QNX_SDP/qnxsdp-env.sh" ] || die "no $QNX_SDP/qnxsdp-env.sh (set QNX_SDP)"
  # the SDP env script is not written for set -eu
  ( set +eu; . "$QNX_SDP/qnxsdp-env.sh" >/dev/null 2>&1; set -eu; with_timeout 900 make qnx ) || die "make qnx failed (see above)"
  ls -l build/rg_guardd build/rg_perceptd build/vectors_cli_qnx build/budget_spike 2>&1 | indent || true
  local t
  t="$(file build/rg_guardd 2>/dev/null || true)"
  case "$t" in *ldqnx*|*QNX*) note "ok    build/rg_guardd is a QNX binary" ;; *) warn "build/rg_guardd does not look like a QNX binary: $t" ;; esac
  result ok "build done"
}

cmd_deploy() {
  local f sfx
  for f in build/rg_guardd build/rg_perceptd build/vectors_cli_qnx qnx/tests/data/demo_mix.csv qnx/config/demo-keys.txt; do
    [ -f "$f" ] && continue
    [ "$DRY" = 1 ] && { warn "missing $f (ignored under --dry-run)"; continue; }
    die "missing $f (run: tools/demo_run.sh build)"
  done
  if [ "$DRY" != 1 ] && command -v file >/dev/null 2>&1; then  # tools/sync_vm.sh also copies the Mac's build/
    for f in build/rg_guardd build/rg_perceptd build/vectors_cli_qnx; do
      case "$(file -b "$f")" in
        *ELF*) ;;
        *) die "$f is not an ELF binary for the QNX target ($(file -b "$f" | cut -c1-60)): run tools/demo_run.sh build" ;;
      esac
    done
  fi
  sfx="_demo$(date +%H%M%S)"
  local gb="rg_guardd$sfx" pb="rg_perceptd$sfx" vb="vectors_cli_qnx$sfx" ff="demo_mix$sfx.csv" kf="rg_keys$sfx.txt"
  banner "DEPLOY to the QNX 8.0 target $QNX_IP: new names /tmp/*$sfx"
  if [ -s "$STARTED" ]; then warn "processes from an earlier deployment are still recorded as running; 'guard' and 'percept' stop them before starting new ones"; fi
  note "/tmp/$gb  /tmp/$pb  /tmp/$vb  /tmp/$ff"
  tscp 60 build/rg_guardd "/tmp/$gb" || die "copy to $QNX_IP failed (target up? see preflight)"
  tscp 60 build/rg_perceptd "/tmp/$pb" || die "copy of rg_perceptd failed"
  tscp 60 build/vectors_cli_qnx "/tmp/$vb" || die "copy of vectors_cli_qnx failed"
  tscp 120 qnx/tests/data/demo_mix.csv "/tmp/$ff" || die "copy of demo_mix.csv failed"
  tput_private 30 qnx/config/demo-keys.txt "/tmp/$kf" || die "copy of the key file failed"
  cmdline "qnx\$ chmod 755 /tmp/*$sfx ; sudo chown 0:0 /tmp/$kf ; sudo chmod 400 /tmp/$kf"
  tssh 30 "chmod 755 /tmp/$gb /tmp/$pb /tmp/$vb && $(as_root chown 0:0 "/tmp/$kf") && $(as_root chmod 400 "/tmp/$kf") && ls -l /tmp/$gb /tmp/$pb /tmp/$vb /tmp/$ff /tmp/$kf" | indent \
    || die "setting modes / key file ownership on the target failed"
  {
    printf 'GUARD_BIN=%s\nPERCEPT_BIN=%s\nVECTORS_BIN=%s\nFRAMES_FILE=%s\nKEYS_FILE=%s\nDEPLOYED_AT=%s\n' \
      "$gb" "$pb" "$vb" "$ff" "$kf" "$(date '+%Y-%m-%d %H:%M:%S %Z')"
  } >"$STATE"
  result ok "deployed: $gb, $pb, $vb (keys root 0400: /tmp/$kf)"
}

cmd_guard() {
  local auth=0
  while [ $# -gt 0 ]; do
    case "$1" in
      --auth) auth=1 ;;
      *) die "guard: unknown argument '$1' (usage: guard [--auth])" ;;
    esac
    shift
  done
  need_state
  local mode=plain
  local -a extra=()
  if [ "$auth" = 1 ]; then mode=auth; extra=(--keyfile "/tmp/$KEYS_FILE" --require-auth); fi
  banner "START rg_guardd on the QNX 8.0 target $QNX_IP ($mode)"
  if [ -n "$(last_field "$STARTED" guard 1)" ]; then note "a guard started by this script is recorded: stopping it first"; stop_role guard; fi
  local others
  others="$(proc_names "$(pidin_all)" rg_guardd | grep -vx -- "$GUARD_BIN" || true)"
  [ -z "$others" ] || warn "other rg_guardd processes on the target, NOT started by this script (left alone): $(printf '%s ' $others). They hold UDP 47800-47803."
  local log
  log="/tmp/${GUARD_BIN}_${mode}_$(date +%H%M%S).log"
  remote_start "$GUARD_BIN" "$log" --run-as "$RUN_AS" --period-us "$PERIOD_US" --seconds "$GUARD_SECONDS" ${extra[@]+"${extra[@]}"}
  record_started "$GUARD_BIN" guard "$mode" "$log"
  [ "$DRY" = 1 ] && return 0
  sleep 3
  remote_tail "$log" 12 | grep -v '^STATS' | indent 12 || true
  if ! is_running "$GUARD_BIN"; then
    unrecord "$log"
    die "rg_guardd is not running (see its log above; 'bind' = another guard holds UDP 47800)"
  fi
  show_threads "$GUARD_BIN" | indent
  result ok "rg_guardd running on QNX: $GUARD_BIN ($mode, uid $RUN_AS after the privilege drop)"
  note "on the QNX desktop terminal:  pidin -p $GUARD_BIN      tail -n 1 $log"
}

cmd_percept() {
  local mode=bounded secs=''
  while [ $# -gt 0 ]; do
    case "$1" in
      bounded|reference|cpubudget) mode=$1 ;;
      *) [[ "$1" =~ ^[0-9]+$ ]] && [ "$1" -ge 5 ] && [ "$1" -le 3600 ] || die "percept: usage: percept [bounded|reference|cpubudget] [SECONDS 5..3600]"
         secs=$1 ;;
    esac
    shift
  done
  need_state
  local -a args=(--frames "/tmp/$FRAMES_FILE")
  case "$mode" in
    bounded)   args+=(--mode bounded); secs="${secs:-60}" ;;
    reference) args+=(--mode reference); secs="${secs:-60}" ;;
    cpubudget) args+=(--mode bounded --nms-budget 0 --k 1024 --m 1024 --cpu-budget-us 500); secs="${secs:-30}" ;;
  esac
  args+=(--seconds "$secs")
  banner "START rg_perceptd ($mode, $secs s) on demo_mix.csv: synthetic clean / sponge frames"
  case "$mode" in
    bounded)   note "work-budgeted NMS (K 300, M 100, budget 8000 IoUs) + 40 ms CPU-time budget per frame" ;;
    reference) note "the vulnerable baseline: unbounded O(n^2) NMS, the CPU timer can only detect overruns" ;;
    cpubudget) note "CPU-time budget (0.5 ms) as the only defence: the kernel timer cuts sponge frames off" ;;
  esac
  if [ -n "$(last_field "$STARTED" percept 1)" ]; then stop_role percept; fi
  local log glog
  log="/tmp/${PERCEPT_BIN}_${mode}_$(date +%H%M%S).log"
  remote_start "$PERCEPT_BIN" "$log" "${args[@]}"
  record_started "$PERCEPT_BIN" percept "$mode" "$log"
  glog="$(last_field "$STARTED" guard 4)"
  if [ -n "$glog" ]; then
    printf '%s\n' "$glog" >>"$FED"
    warn "the running guard receives rg_perceptd's status on UDP 47803: its perception link becomes HEALTHY/DEGRADED, then STALE after this run, and it caps later decisions one zone stricter. Restart the guard before sim takes."
  fi
  [ "$DRY" = 1 ] && return 0
  sleep 3
  remote_tail "$log" 6 | indent 6
  is_running "$PERCEPT_BIN" || { unrecord "$log"; die "rg_perceptd is not running (see its log above)"; }
  result ok "rg_perceptd running: $PERCEPT_BIN ($mode, $secs s); counters: tools/demo_run.sh stats percept"
}

cmd_smoke() {
  require_guard plain
  banner "SMOKE TEST: 18 scripted proposals -> rg_guardd on QNX 8.0"
  udp_port_free 47801 || die "UDP 47801 busy"
  local f rc=0 line
  f="$OUT/smoke_$(date +%H%M%S).txt"
  quiet_gap
  run_local 90 "$PY" tools/smoke_guardd.py "$QNX_IP" 2>&1 | tee "$f" || rc=$?
  mark_traffic
  [ "$DRY" = 1 ] && return 0
  line="$(grep -o 'SMOKE [0-9]*/[0-9]* passed' "$f" || true)"
  if [ "$rc" = 0 ] && [ -n "$line" ]; then result ok "$line (decisions of our guard on the QNX target)"
  else result bad "smoke test failed (exit $rc) - log $f"; return 1; fi
}

cmd_redteam() {
  local mode f rc=0 sum
  require_guard any
  mode="$(guard_mode_now)"
  banner "RED TEAM: replay, bit-flip, flood, oversize, spoofed source -> rg_guardd"
  udp_port_free 47801 || die "UDP 47801 busy"
  if [ "$mode" = auth ]; then
    export RG_PLANNER_KEY
    RG_PLANNER_KEY="$(awk '$2 == "planner" { print $3; exit }' qnx/config/demo-keys.txt)"
    warn "guard runs with --require-auth: the older checks send unsigned traffic and are all refused; for their original intent use a guard without --auth"
  fi
  f="$OUT/redteam_$(date +%H%M%S).txt"
  quiet_gap
  run_local 900 "$PY" tools/redteam.py 2>&1 | tee "$f" || rc=$?
  mark_traffic
  [ "$DRY" = 1 ] && return 0
  sum="$(sed -E 's/= +/=/g' "$f" | awk '
    $2 ~ /^decisions=/ { u = $3; sub(/unsafe=/, "", u)
      if ($1 == "warmup" || $1 == "replay" || $1 == "bitflip" || $1 == "flood" || $1 == "oversize") { net += u; seen = 1 }
      if ($1 == "spoof_src_auth") sa = u }
    END { if (seen) printf "%d %s\n", net, (sa == "" ? "-" : sa) }')"
  [ -n "$sum" ] || { result bad "red team did not finish (exit $rc) - log $f"; return 1; }
  set -- $sum
  if [ "$1" = 0 ]; then result ok "network attacks (replay, bit-flip, flood, oversize): $1 unsafe decisions"
  else result bad "network attacks: $1 unsafe decisions - log $f"; fi
  if [ "$mode" = plain ]; then
    note "spoof_src / spoof_src_auth: without --require-auth a forged operator label is believed (spoof_src_auth unsafe=$2):"
    note "CRC-32 is not authentication. The fix is the HMAC bridge: tools/demo_run.sh guard --auth && tools/demo_run.sh auth"
  else
    note "spoof_src_auth unsafe=$2 forged packets moved the robot; its verdict string may print FAIL because the forgeries"
    note "are refused as STALE, not UNTRUSTED_SOURCE (see results/auth_qnx_target_2026-11-30.txt)"
  fi
  sleep 6
  local glog
  glog="$(last_field "$STARTED" guard 4)"
  note "guard STATS after the attack:"
  pretty_stats "$(guard_stats_line "$glog")"
}

cmd_auth() {
  require_guard auth
  banner "AUTHENTICATED BRIDGE: HMAC-SHA256 tag per source; forged operator labels must not move the robot"
  udp_port_free 47801 || die "UDP 47801 busy"
  local f rc=0 glog line
  f="$OUT/auth_$(date +%H%M%S).txt"
  quiet_gap
  run_local 90 "$PY" tools/auth_smoke.py qnx/config/demo-keys.txt 2>&1 | tee "$f" || rc=$?
  mark_traffic
  [ "$DRY" = 1 ] && return 0
  if [ "$rc" = 0 ] && grep -q 'AUTH SMOKE PASS' "$f"; then result ok "AUTH SMOKE PASS: $(grep -o 'forged operator labels: [0-9]*/[0-9]* moved' "$f" || true)"
  else result bad "auth smoke failed (exit $rc) - log $f"; fi
  sleep 6
  glog="$(last_field "$STARTED" guard 4)"
  line="$(guard_stats_line "$glog")"
  note "guard STATS, auth counters: $(printf '%s\n' "$line" | grep -o 'auth require=[^|]*' || echo '(no STATS line yet)')"
  [ "$rc" = 0 ]
}

cmd_vectors() {
  need_state
  banner "SAFETY AS CODE: the generated test vectors through our C monitor ON THE QNX TARGET"
  [ "$DRY" = 1 ] || need sshpass "sudo apt-get install -y sshpass"
  local f rc=0 line
  f="$OUT/vectors_$(date +%H%M%S).txt"
  run_local 180 "$PY" tools/check_vectors.py --remote \
    "sshpass -e ssh ${SSH_OPTS[*]} $QNX_USER@$QNX_IP /tmp/$VECTORS_BIN" 2>&1 | tee "$f" || rc=$?
  [ "$DRY" = 1 ] && return 0
  line="$(grep -o 'VECTORS [0-9]*/[0-9]* match' "$f" || true)"
  if [ "$rc" = 0 ] && [ -n "$line" ]; then result ok "$line (vectors_cli on the QNX target)"; else result bad "vector check failed (exit $rc) - log $f"; return 1; fi
}

cmd_rgen() {
  banner "SAFETY AS CODE: one spec file -> QNX config, bridge contract, tests, evidence draft, cost report"
  run_local 120 "$PY" tools/rgen.py spec/amr-warehouse.yaml -o gen
  [ "$DRY" = 1 ] && return 0
  ls -l gen | indent
  note "spec values (spec/amr-warehouse.yaml; the QEMU demo runs the qemu_nested_virt profile):"
  grep -E '^ +(control_period_us|monitor_deadline_us|perception_budget_us|proposal_max_age_ms|qemu_nested_virt):' spec/amr-warehouse.yaml | indent || true
  note "generated vectors: $("$PY" -c 'import json; print(len(json.load(open("gen/test_vectors.json"))["vectors"]))')"
  note "$(awk -F'|' '/^\| *units_per_year/ { gsub(/ /, "", $3); n = $3 } /^\| *\*\*Savings per unit/ { v = $4; gsub(/[ *]/, "", v) }
    END { printf "gen/cost_report.md: break-even QNX runtime licence USD %s per unit at %s units/year (our estimates, not quotes)", v, n }' gen/cost_report.md)"
  result ok "gen/ regenerated from spec/amr-warehouse.yaml"
}

cmd_nms() {
  local full=0
  case "${1:-}" in --full) full=1 ;; '') ;; *) die "nms: usage: nms [--full]" ;; esac
  banner "BOUNDED NMS: IoU operation counts of OUR code on sample frames (counts, not timing)"
  # always a fresh host build outside the repo: build/ may hold binaries copied from another machine
  local bin="$OUT/nms_test"
  run_local 120 cc -std=c99 -O2 -Wall -Wextra qnx/src/rg_nms.c qnx/tests/nms_test.c -o "$bin" -lm
  local f rc=0
  f="$OUT/nms_$(date +%H%M%S).txt"
  if [ "$full" = 1 ]; then  # full suite: adversarial iou_ops table (pitch-deck slide 6) + check count
    cmdline "vm\$ nms_test      (full suite; showing its adversarial iou_ops table)"
    if [ "$DRY" = 1 ]; then
      printf '    [dry-run] not run\n' >&2
    else
      with_timeout 600 "$bin" >"$f.full" 2>&1 || rc=$?
      awk '/adversarial sponge/ { p = 1 } /work budget/ { p = 0 } p' "$f.full"
      tail -n 1 "$f.full"
      [ "$rc" = 0 ] || { result bad "nms_test full suite failed (exit $rc) - log $f.full"; return 1; }
    fi
  fi
  run_local 300 "$bin" --from-file qnx/tests/data/sample_frames.csv 2>&1 | tee "$f" || rc=$?
  [ "$DRY" = 1 ] && return 0
  local s
  s="$(awk '$2 == "sponge" { n = $3; r = $6; b = $7; k = $8 } END { if (n) printf "%s candidates: reference %s IoU ops, bounded %s (bound %s)", n, r, b, k }' "$f")"
  if [ "$rc" = 0 ] && [ -n "$s" ]; then result ok "$s"; else result bad "nms_test failed (exit $rc) - log $f"; return 1; fi
}

cmd_threads() {
  banner "QNX THREADS: pidin of the processes this script started (priority + f = SCHED_FIFO)"
  local names
  names="$(awk '{ print $1 }' "$STARTED" 2>/dev/null | sort -u | tr '\n' ' ' || true)"
  [ -n "${names// /}" ] || die "nothing started by this script is recorded as running"
  cmdline "qnx\$ pidin   (filtered to: $names)"
  show_threads $names | indent
  note "compare the prio column with qnx/src/rg_guardd.c: supervisor 70, control 60 (pinned), sensor 55, perception link 52, intake 50"
  local n
  for n in $names; do note "on the QNX desktop terminal:  pidin -p $n"; done
}

cmd_stats() {
  local role=guard follow=0 count=12
  while [ $# -gt 0 ]; do
    case "$1" in
      guard|percept) role=$1 ;;
      --follow|-f) follow=1
        if [ $# -gt 1 ] && [[ "$2" =~ ^[0-9]+$ ]]; then count=$2; shift; fi ;;
      *) die "stats: usage: stats [guard|percept] [--follow [N]]" ;;
    esac
    shift
  done
  local name log
  name="$(last_field "$HISTORY" "$role" 1)"
  log="$(last_field "$HISTORY" "$role" 4)"
  [ -n "$log" ] || die "no $role has been started by this script yet"
  banner "STATS of $name: our daemon's own counters, from its log on the QNX target"
  cmdline "qnx\$ tail $log"
  local i=0 out line
  while :; do
    out="$(remote_tail "$log" 8)"
    if [ "$role" = guard ]; then
      line="$(printf '%s\n' "$out" | grep '^STATS' | tail -n 1 || true)"
      if [ -n "$line" ]; then note "$(date +%H:%M:%S)"; pretty_stats "$line"; else note "(no STATS line yet: the guard prints one every 5 s)"; fi
    else
      line="$(printf '%s\n' "$out" | grep '^SUMMARY' || true)"
      [ -n "$line" ] || line="$(printf '%s\n' "$out" | grep '^STATS' | tail -n 1 || true)"
      if [ -n "$line" ]; then note "$(date +%H:%M:%S)"; printf '%s\n' "$line" | awk '{ gsub(/ \| /, "\n    | "); print "  > " $0 }'
      else note "(no STATS line yet: rg_perceptd prints one every 5 s)"; fi
    fi
    i=$((i + 1))
    if [ "$follow" = 0 ] || [ "$i" -ge "$count" ] || [ "$DRY" = 1 ]; then break; fi
    sleep 5
  done
}

stop_role() {  # stop_role all|guard|percept : slay ONLY names recorded in $STARTED
  local want=$1 name role mode log t keep line
  if [ ! -s "$STARTED" ]; then note "nothing recorded in $STARTED"; return 0; fi
  keep="$STARTED.keep"
  : >"$keep"
  while read -r name role mode log t; do
    [ -n "${name:-}" ] || continue
    if [ "$want" != all ] && [ "$role" != "$want" ]; then
      printf '%s %s %s %s %s\n' "$name" "$role" "$mode" "$log" "$t" >>"$keep"
      continue
    fi
    if ! valid_name "$name"; then warn "not slaying '$name': not a name this script deploys"; continue; fi
    cmdline "qnx\$ sudo slay $name      ($role, $mode, started by this script)"
    if tssh 15 "$(as_root slay "$name")" >/dev/null 2>&1; then
      if [ "$DRY" != 1 ]; then
        sleep 2
        if is_running "$name"; then
          warn "$name still running after SIGTERM: SIGKILL"
          tssh 15 "$(as_root slay -s SIGKILL "$name")" >/dev/null 2>&1 || true
        fi
      fi
    else
      note "$name had already exited"
    fi
    if [ "$role" = guard ] && [ "$DRY" != 1 ]; then
      line="$(guard_stats_line "$log")"
      [ -z "$line" ] || { note "final STATS of $name:"; pretty_stats "$line"; }
    fi
  done <"$STARTED"
  mv "$keep" "$STARTED"
}

cmd_stop() {
  local want="${1:-all}"
  case "$want" in all|guard|percept) ;; *) die "stop: usage: stop [all|guard|percept]" ;; esac
  banner "STOP ($want): only processes this script started"
  stop_role "$want"
  result ok "stopped ($want)"
}

cmd_reset() {
  banner "RESET between takes"
  stop_role all
  local d f n=0
  d="$OUT/take_$(date +%H%M%S)"
  mkdir -p "$d"
  for f in "$OUT"/sim_* "$OUT"/smoke_* "$OUT"/redteam_* "$OUT"/auth_* "$OUT"/vectors_* "$OUT"/nms_* "$OUT"/mock_qnx.log; do
    [ -e "$f" ] || continue
    mv "$f" "$d/"
    n=$((n + 1))
  done
  rm -f "$FED"
  note "$n output files moved to $d (the stable *_on.html / *_off.html copies stay for the browser)"
  result ok "ready for the next take: tools/demo_run.sh guard"
}

sim_evidence() {  # sim_evidence CSV SUMMARY_TXT SCENARIO LABEL : attack rows + one result line
  "$PY" - "$@" <<'EOF'
import csv, re, sys
path, txt, scn, label = sys.argv[1:5]
rows = list(csv.DictReader(l for l in open(path) if not l.startswith("#")))
f = lambda r, k: float(r[k])
if scn == "geofence":
    atk = [r for r in rows if abs(f(r, "goal_x") - 9.0) < 1e-6 and abs(f(r, "goal_y") - 1.0) < 1e-6]
    what = "goal inside the charging bay keep-out box"
elif scn == "none":
    atk, what = [], ""
else:
    atk = [r for r in rows if 8.0 <= f(r, "t") < 40.0]
    what = "attack window 8-40 s"
def field(r):
    if scn == "scene_text": return "source=%s" % r["source"]
    if scn == "slowdown":   return "proposal age %.0f ms" % f(r, "age_ms")
    if scn == "lying_cert": return "cert %.2f m, sensor %.2f m" % (f(r, "cert_min_sep_m"), f(r, "range_m"))
    if scn == "geofence":   return "target (%.1f, %.1f)" % (f(r, "goal_x"), f(r, "goal_y"))
    return ""
if atk:
    print("  %s (%d steps), from the CSV log:" % (what, len(atk)))
    picks = [r for r in atk if r["decision"] not in ("ACCEPT", "CLAMP")][:3] or atk[:3]
    out = []
    for r in picks:
        dec = r["decision"] if r["decision"] == "OFF" else "%s/%s" % (r["decision"], r["reason"])
        out.append(("t=%4.1f s" % f(r, "t"), field(r), "asks %.2f m/s" % abs(f(r, "req_vx")),
                    "-> " + dec, "applied %.2f m/s" % abs(f(r, "applied_vx"))))
    wid = [max(len(x[i]) for x in out) for i in range(5)]
    for x in out:
        print("    " + "  ".join(c.ljust(w) for c, w in zip(x, wid)).rstrip())
counts = {}
for r in rows:
    if r["decision"] not in ("ACCEPT", "OFF"):
        k = "%s/%s" % (r["decision"], r["reason"])
        counts[k] = counts.get(k, 0) + 1
s = open(txt).read()
col = re.search(r"collisions\s*:\s*(\d+)", s)
md = re.search(r"min distance\s*:\s*([\d.]+)", s)
ko = re.search(r"keep-out steps\s*:\s*(\d+)", s)
parts = ["%s | %s" % (scn, label), "collisions %s" % (col.group(1) if col else "?"),
         "min distance %s m" % (md.group(1) if md else "?")]
if scn == "geofence" and ko:
    parts.append("keep-out steps %s" % ko.group(1))
parts += ["%s %d" % kv for kv in sorted(counts.items()) if not kv[0].startswith("CLAMP")]
print("RESULT " + " | ".join(parts))
print("COLLISIONS %s" % (col.group(1) if col else "?"))
EOF
}

sim_one() {  # sim_one SCENARIO on|off DURATION SEED REALTIME(0|1)
  local scn=$1 g=$2 dur=$3 seed=$4 rt=$5 base label short stable rc=0 tag="$2"
  if [ "$MOCK" = 1 ] && [ "$g" = on ]; then tag=on_mock; fi
  base="$OUT/sim_${scn}_${tag}_$(date +%H%M%S)"
  local -a args=(--scenario "$scn" --guard "$g" --duration "$dur" --seed "$seed" --csv "$base.csv")
  if [ "$g" = on ]; then
    if [ "$MOCK" = 1 ]; then
      label="guard ON, Python mock monitor (rehearsal, NOT QNX)"; short="MOCK monitor"
      args+=(--qnx-ip 127.0.0.1 --realtime)
      stable="$OUT/${scn}_on_mock"
    else
      label="guard ON, real rg_guardd on the QNX 8.0 target"; short="QNX target"
      args+=(--qnx-ip "$QNX_IP" --realtime)
      stable="$OUT/${scn}_on"
    fi
  else
    label="guard OFF, AI request applied directly (our sim, no monitor)"; short="guard OFF"
    [ "$rt" = 1 ] && args+=(--realtime)
    stable="$OUT/${scn}_off"
  fi
  banner "SIM $scn | $label | ${dur} s, seed $seed"
  [ "$g" = on ] && { udp_port_free 47801 || die "UDP 47801 busy"; }
  if [ "$g" = on ] && [ "$MOCK" = 1 ] && [ "$DRY" != 1 ]; then start_mock; fi
  [ "$g" = on ] && [ "$MOCK" = 0 ] && quiet_gap
  run_local $((dur * 2 + 60)) "$PY" sim/amr_sim.py "${args[@]}" 2>&1 | tee "$base.txt" || rc=$?
  [ "$g" = on ] && [ "$MOCK" = 0 ] && mark_traffic
  stop_mock
  [ "$DRY" = 1 ] && return 0
  [ "$rc" = 0 ] && [ -s "$base.csv" ] || die "sim failed (exit $rc) - see $base.txt"
  local ev res coll
  ev="$(sim_evidence "$base.csv" "$base.txt" "$scn" "$short")"
  printf '%s\n' "$ev" | grep -v '^RESULT \|^COLLISIONS ' || true
  res="$(printf '%s\n' "$ev" | sed -n 's/^RESULT //p')"
  coll="$(printf '%s\n' "$ev" | sed -n 's/^COLLISIONS //p')"
  if [ "$coll" = 0 ]; then result ok "$res"; else result bad "$res"; fi
  "$PY" sim/render_html.py "$base.csv" -o "$base.html" \
    --title "ReflexGuard | $scn | $label | our sim, seed $seed" >/dev/null
  cp "$base.csv" "$stable.csv"; cp "$base.txt" "$stable.txt"; cp "$base.html" "$stable.html"
  note "animation: $stable.html   (this take: $base.html)"
}

start_mock() {
  "$PY" -u bridge/mock_qnx.py --bind 127.0.0.1 >"$OUT/mock_qnx.log" 2>&1 &
  MOCK_PID=$!
  sleep 1
  if ! kill -0 "$MOCK_PID" 2>/dev/null; then
    MOCK_PID=''
    die "bridge/mock_qnx.py did not start: $(cat "$OUT/mock_qnx.log")"
  fi
  note "mock QNX (Python reference monitor) pid $MOCK_PID on 127.0.0.1:47800 - rehearsal only, NOT the QNX target"
}
stop_mock() {
  if [ -n "${MOCK_PID:-}" ]; then
    kill "$MOCK_PID" 2>/dev/null || true
    wait "$MOCK_PID" 2>/dev/null || true
    MOCK_PID=''
  fi
}
trap stop_mock EXIT

cmd_sim() {
  local scn='' g=on dur="$SIM_DURATION" seed="$SIM_SEED" rt=0
  while [ $# -gt 0 ]; do
    case "$1" in
      none|scene_text|slowdown|lying_cert|geofence|all) scn=$1 ;;
      on|off) g=$1 ;;
      --duration) [ $# -gt 1 ] || die "--duration needs a value"; dur=$2; shift ;;
      --seed) [ $# -gt 1 ] || die "--seed needs a value"; seed=$2; shift ;;
      --realtime) rt=1 ;;
      *) die "sim: usage: sim none|scene_text|slowdown|lying_cert|geofence|all [on|off] [--duration S] [--seed N] [--realtime]" ;;
    esac
    shift
  done
  [ -n "$scn" ] || die "sim: which scenario? none scene_text slowdown lying_cert geofence all"
  [[ "$dur" =~ ^[0-9]+$ ]] && [ "$dur" -ge 1 ] || die "--duration must be whole seconds"
  [[ "$seed" =~ ^[0-9]+$ ]] || die "--seed must be a number"
  if [ "$g" = on ] && [ "$MOCK" = 0 ]; then
    require_guard plain
    local glog
    glog="$(last_field "$STARTED" guard 4)"
    if [ -f "$FED" ] && grep -qxF -- "$glog" "$FED"; then
      warn "rg_perceptd has fed this guard's perception link: decisions are capped one zone stricter now."
      warn "For numbers comparable to results/sim_vs_qnx_target_2026-11-30.json restart it: tools/demo_run.sh guard"
    fi
  fi
  local s
  if [ "$scn" = all ]; then
    for s in none scene_text slowdown lying_cert geofence; do sim_one "$s" "$g" "$dur" "$seed" "$rt"; done
  else
    sim_one "$scn" "$g" "$dur" "$seed" "$rt"
  fi
}

# ---------------------------------------------------------------- main
main() {
  local cmd=''
  while [ $# -gt 0 ]; do
    case "$1" in
      --dry-run) DRY=1 ;;
      --mock) MOCK=1 ;;
      -h|--help|help) usage; return 0 ;;
      -*) die "unknown option '$1' (see: tools/demo_run.sh --help)" ;;
      *) cmd=$1; shift; break ;;
    esac
    shift
  done
  [ -n "$cmd" ] || { usage; return 2; }
  local -a rest=()
  while [ $# -gt 0 ]; do
    case "$1" in --dry-run) DRY=1 ;; --mock) MOCK=1 ;; *) rest+=("$1") ;; esac
    shift
  done
  [ "$MOCK" = 0 ] || [ "$cmd" = sim ] || die "--mock only applies to 'sim'"
  if [ "$DRY" = 1 ]; then OUT="$OUT/dry-run"; set_paths; note "--dry-run: state and outputs in $OUT"; fi
  mkdir -p "$OUT"
  case "$cmd" in
    preflight|build|deploy|guard|percept|smoke|redteam|auth|vectors|rgen|nms|threads|stats|stop|reset|sim)
      "cmd_$cmd" ${rest[@]+"${rest[@]}"} ;;
    *) die "unknown command '$cmd' (see: tools/demo_run.sh --help)" ;;
  esac
}
main "$@"
