#!/bin/bash
# Shell test of sim/isaac/qnx_batch.sh (build group L4), run with /bin/bash (3.2 on macOS) by
# tests/test_contract.py or directly. Nothing reaches a VM, the QNX target or the network: fake
# flock, ssh, sshpass, scp, ss, ip, ping, pgrep, timeout, make, sleep, pkill and killall come
# first on PATH, the environment starts empty (env -i), HOME is a temporary directory, and "$PY"
# is a wrapper that runs python3 for the wire.py helpers but stands in for rg_udp_relay.py and
# amr_sim.py. The fake sshpass emulates the target (pidin, ls /dev, nohup starts, the device,
# slay, cat, rm) in a state directory. The fake flock takes a real flock(2) on fd 9, so the test
# can probe the lock from outside. No port is bound.
#
# What is shown:
#   - the dry runs, once without any optional argument (--l1, --l0) and once with all of them:
#     exit 0, nothing run (no fake is called), the gate and guard flags equal tools/gate_test.sh's
#     gate_args/guard_args (its own dry run, sim5's RNG1 path), the backstops follow
#     wire.guard_seconds/gate_seconds/relay_max_seconds/l0_timeout_s, the relay gets all four
#     addresses, the printed meta.json has wire.QNX_BATCH_META_KEYS; --leg4 sends RGM1 to the
#     bridge address and starts the relay with its leg 4;
#   - usage errors exit 2 and a malformed COMMIT 9, before the lock and without any call;
#   - runs against the fake target: flock -w on fd 9 before anything else (a lock held by another
#     process gives 3), fd 9 (and 3) closed in the relay and amr_sim; preflight (llama-server,
#     discovery, ss -uln before any bind, any rg_* or gate_probe* process or /dev/slm-rgtest-*
#     path on the target, ping) refuses with 9 and deploys nothing; deploy and start failures
#     give 10; the relay's code or amr_sim's failure becomes the exit code; the teardown stops the
#     guard before the gate, fetches the logs, removes our files, writes meta.json's exit_code; a
#     log it cannot fetch stays on the target (10 instead of 0); a stop it cannot confirm gives
#     10; the stop and device waits are wall-clock deadlines (15 s and 5 s, 20 s); every address
#     is a parameter;
#   - INT, TERM and HUP while the relay (--l1) or amr_sim (--l0) runs: the trap stops it by its
#     PID (SIGKILL after 5 s when it ignores SIGTERM), tears the target down and exits 128 + N;
#     further signals during the teardown change nothing; the lock is held while the batch runs
#     and during the teardown, and free once the script has ended;
#   - no pkill -f and no killall, in the script or in what it runs.
# The slow cases (each waits out one of those deadlines) run in the background, side by side with
# the rest, each with its own fake target, home and call log. With RG_WALLCLOCK_TESTS=1 one more
# case shows that a slow target listing does not stretch the 15 s wait before SIGKILL (a
# wall-clock result: run it on an idle host).
# Exit 0 pass, 1 fail, 77 skipped (no python3).
set -u
HERE=$(cd "$(dirname "$0")" && pwd -P) || exit 1
ISAAC=$(dirname "$HERE")
ROOT=$(cd "$ISAAC/../.." && pwd -P) || exit 1
QB=$ISAAC/qnx_batch.sh
PY_REAL=$(command -v python3) || { echo "skip: no python3"; exit 77; }
T=$(mktemp -d "${TMPDIR:-/tmp}/rg_test_qnx_batch.XXXXXX") || exit 1
T=$(cd "$T" && pwd -P) || exit 1
STATE=$T/state
cleanup() {   # every process this test or a fake started is ended by its recorded PID
  local f p
  for f in "$STATE"/*.pid "$T"/par/*/qb.pid "$T"/par/*/state/*.pid; do
    [ -f "$f" ] || continue
    p=$(cat "$f" 2>/dev/null)
    case "$p" in ''|*[!0-9]*) continue ;; esac
    kill -KILL "$p" 2>/dev/null
  done
  rm -rf "$T"
}
trap cleanup EXIT

N=0; FAILS=0
ok() { N=$((N + 1)); echo "ok $N - $1"; }
bad() { N=$((N + 1)); FAILS=$((FAILS + 1)); echo "not ok $N - $1"; printf '%s\n' "${2:-}" | sed 's/^/#   /' | head -n 60; }
expect_rc() { if [ "$RC" -eq "$1" ]; then ok "$2"; else bad "$2 (exit $RC, wanted $1)" "$OUT"; fi; }
expect_in() { case "$OUT" in *"$1"*) ok "$2" ;; *) bad "$2: '$1' missing" "$OUT" ;; esac; }
expect_not_in() { case "$OUT" in *"$1"*) bad "$2: '$1' present" "$OUT" ;; *) ok "$2" ;; esac; }
log_has() { if grep -qF -- "$1" "$LOG"; then ok "$2"; else bad "$2: '$1' not in the call log" "$(cat "$LOG")"; fi; }
log_lacks() { if grep -qF -- "$1" "$LOG"; then bad "$2: '$1' in the call log" "$(cat "$LOG")"; else ok "$2"; fi; }
log_empty() { if [ -s "$LOG" ]; then bad "$1: calls were made" "$(cat "$LOG")"; else ok "$1"; fi; }
first_line() { grep -nF -- "$1" "$LOG" | head -n 1 | cut -d: -f1; }
log_before() {   # log_before A B WHAT : the first line with A comes before the first with B
  local a b
  a=$(first_line "$1"); b=$(first_line "$2")
  if [ -n "$a" ] && [ -n "$b" ] && [ "$a" -lt "$b" ]; then ok "$3"; else bad "$3 ('$1' line ${a:-none}, '$2' line ${b:-none})" "$(cat "$LOG")"; fi
}
stamp() {   # stamp EVENT NAME : the Unix time (whole s) of the first "EVENT<tab>NAME..." line
  grep -F -- "$1	$2" "$LOG" | head -n 1 | awk -F '\t' '{ print $NF }'
}
calls_between() {   # calls_between A B TEXT : call-log lines with TEXT between the first A line
  # and the first B line (-1 when either is missing)
  local a b
  a=$(first_line "$1"); b=$(first_line "$2")
  if [ -z "$a" ] || [ -z "$b" ]; then echo -1; return 0; fi
  sed -n "${a},${b}p" "$LOG" | grep -cF -- "$3"
}
expect_polls() {   # expect_polls A B TEXT MAX WHAT : 1..MAX polls (TEXT) between A and B
  local n
  n=$(calls_between "$1" "$2" "$3")
  if [ "$n" -ge 1 ] && [ "$n" -le "$4" ]; then ok "$5 ($n polls)"; else bad "$5 ($n polls, wanted 1..$4)" "$(cat "$LOG")"; fi
}
expect_gap() {   # expect_gap FROM TO MIN MAX WHAT : MIN <= TO - FROM (whole s) <= MAX (MAX "" = any)
  if [ -n "$1" ] && [ -n "$2" ] && [ $(($2 - $1)) -ge "$3" ] && { [ -z "$4" ] || [ $(($2 - $1)) -le "$4" ]; }; then
    ok "$5 ($(($2 - $1)) s)"
  else
    bad "$5 (from '$1' to '$2', wanted ${3}..${4:-})" "$(grep -e '^slay' -e '^started' -e '^rm-files' "$LOG")"
  fi
}
wire_py() { "$PY_REAL" -c "import sys; sys.path.insert(0, sys.argv[1]); from rgisaac import wire; print($1)" "$ISAAC"; }
wait_file() {   # wait_file FILE SECONDS : status 0 once FILE exists
  local i=0 n=$(($2 * 20))
  while [ ! -e "$1" ] && [ "$i" -lt "$n" ]; do /bin/sleep 0.05; i=$((i + 1)); done
  [ -e "$1" ]
}
wallclock() { [ "${RG_WALLCLOCK_TESTS:-}" = 1 ]; }
stop_recorded() {   # stop_recorded FILE... : SIGKILL to the PID each file records (a fake that a
  # failing case left running), then the files are removed
  local f p
  for f in "$@"; do
    [ -f "$f" ] || continue
    p=$(cat "$f" 2>/dev/null)
    case "$p" in ''|*[!0-9]*) ;; *) kill -KILL "$p" 2>/dev/null ;; esac
    rm -f "$f"
  done
}

# ---------------------------------------------------------------- the lock, probed from outside
lock_state() {   # lock_state FILE : prints free or busy (a non-blocking flock, released at once)
  "$PY_REAL" -c 'import fcntl, sys
f = open(sys.argv[1], "a")
try:
    fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
except BlockingIOError:
    print("busy")
else:
    print("free")' "$1"
}
expect_lock() {   # expect_lock free|busy WHAT : the state of the default lock ~/qnx_target.lock
  local s
  s=$(lock_state "$TH/qnx_target.lock")
  if [ "$s" = "$1" ]; then ok "$2"; else bad "$2 (the lock is $s)" ""; fi
}
HOLDER=""
hold_lock() {   # hold_lock FILE : a python3 in the background holds flock(LOCK_EX) on FILE
  rm -f "$STATE/lock_held"
  "$PY_REAL" -c 'import fcntl, sys, time
f = open(sys.argv[1], "a")
fcntl.flock(f, fcntl.LOCK_EX)
open(sys.argv[2], "w").close()
time.sleep(120)' "$1" "$STATE/lock_held" &
  HOLDER=$!
  echo "$HOLDER" > "$STATE/holder.pid"
  wait_file "$STATE/lock_held" 20 || bad "the lock holder did not take the lock" ""
}
release_lock() {
  [ -n "$HOLDER" ] || return 0
  kill -TERM "$HOLDER" 2>/dev/null
  wait "$HOLDER" 2>/dev/null
  rm -f "$STATE/holder.pid" "$STATE/lock_held"
  HOLDER=""
}

# ---------------------------------------------------------------- fakes, first on PATH
BIN=$T/bin; TH=$T/home; TGT=$T/target
mkdir -p "$BIN" "$TH" "$STATE" "$T/tmp" "$TGT"
LOG=$T/calls.log
: > "$LOG"
ln -s "$PY_REAL" "$BIN/python3"
cat > "$BIN/fake" <<'EOF'
#!/bin/bash
# one fake for many tools ($0's name): logs "name args..." (tab-separated), then answers
set -f
n=${0##*/}
line=$n; for a in "$@"; do line="$line	$a"; done
printf '%s\n' "$line" >> "$FAKE_LOG"
case "$n" in
  flock)
    if { : >&9; } 2>/dev/null; then printf 'flock-fd9\topen\n' >> "$FAKE_LOG"; else printf 'flock-fd9\tclosed\n' >> "$FAKE_LOG"; fi
    [ "${1:-}" = -w ] && [ "${3:-}" = 9 ] || { echo "fake flock: wanted -w SECONDS 9" >&2; exit 64; }
    # a real flock(2) on fd 9, as flock(1) takes it: the lock belongs to the open file
    # description, which outlives this process; it waits up to -w s, then exits 1
    exec "$PY_REAL" -c 'import fcntl, sys, time
end = time.monotonic() + float(sys.argv[1])
while True:
    try:
        fcntl.flock(9, fcntl.LOCK_EX | fcntl.LOCK_NB)
        sys.exit(0)
    except BlockingIOError:
        if time.monotonic() >= end:
            sys.exit(1)
        time.sleep(0.05)' "$2" ;;
  pgrep) [ "${FAKE_LLAMA:-0}" = 1 ] && { echo 4242; exit 0; }; exit 1 ;;
  ip)
    case "$*" in
      "-4 -o route get "*)
        [ "${FAKE_NO_ROUTE:-0}" = 1 ] && { echo "RTNETLINK answers: Network is unreachable" >&2; exit 2; }
        echo "$5 via 10.146.0.1 dev ens4 src ${FAKE_VPC:-10.146.0.2} uid 1000 \    cache" ;;
      "-4 -o addr show virbr0")
        [ "${FAKE_NO_VIRBR:-0}" = 1 ] && { echo 'Device "virbr0" does not exist.' >&2; exit 1; }
        echo "4: virbr0    inet ${FAKE_BR:-192.168.122.1}/24 brd 192.168.122.255 scope global virbr0\       valid_lft forever preferred_lft forever" ;;
      *) exit 1 ;;
    esac ;;
  ss)
    echo "State  Recv-Q Send-Q   Local Address:Port    Peer Address:Port Process"
    echo "UNCONN 0      0        127.0.0.53%lo:53           0.0.0.0:*"
    for a in ${FAKE_SS:-}; do echo "UNCONN 0      0        $a           0.0.0.0:*"; done ;;
  ping) exit "${FAKE_PING_RC:-0}" ;;
  timeout) shift; exec "$@" ;;
  sleep)   # fractions are real; "sleep 1" (the poll interval) takes 0.2 s; other whole seconds
           # take none; with FAKE_SLEEP_REAL=1 every sleep is real
    case "${FAKE_SLEEP_REAL:-0}:${1:-}" in
      1:*|*:*.*) exec /bin/sleep "$1" ;;
      *:1) exec /bin/sleep 0.2 ;;
    esac ;;
  make)
    [ "${FAKE_MAKE:-ok}" = ok ] || { echo "fake make: error" >&2; exit 2; }
    mkdir -p build && echo gate > build/rg_gate && echo guard > build/rg_guardd ;;
  sshpass) exec "$FAKE_BIN/target.sh" "$@" ;;
  *) echo "fake $n: must not be called" >&2; exit 97 ;;
esac
exit 0
EOF
cat > "$BIN/target.sh" <<'EOF'
#!/bin/bash
# The fake QNX target behind sshpass: "sshpass -e ssh OPTS qnxuser@IP CMD" and
# "sshpass -e scp -q OPTS SRC qnxuser@IP:DEST". State in $FAKE_TARGET: procs/<name> (its pid),
# files/<basename>, dev (rg_gate's device), gate_args, guard_args, slow_slay_started. Starts,
# slays and the rm carry the Unix time (whole s) in the call log.
S=$FAKE_TARGET
[ "${1:-}" = -e ] && [ "${SSHPASS:-}" = qnxuser ] || { echo "fake sshpass: wanted -e and SSHPASS" >&2; exit 98; }
shift
tool=$1; shift
last=""; prev=""
for a in "$@"; do prev=$last; last=$a; done
if [ "$tool" = scp ]; then
  printf 'scp\t%s\t%s\n' "$prev" "$last" >> "$FAKE_LOG"
  [ "${FAKE_SCP:-ok}" = ok ] || exit 1
  cp "$prev" "$S/files/${last##*/}" || exit 1
  exit 0
fi
[ "$tool" = ssh ] || exit 98
pre="echo qnxuser | sudo -S -p '' sh -c '"
case "$last" in "$pre"*) root=root; inner=${last#"$pre"}; inner=${inner%"'"} ;; *) root=user; inner=$last ;; esac
printf 'target\t%s\t%s\t%s\n' "$prev" "$root" "$inner" >> "$FAKE_LOG"
word() { local i=$1; shift; eval "printf '%s' \"\${$i:-}\""; }
now() { /bin/date +%s; }
case "$inner" in
  "pidin -f an")
    [ "${FAKE_PIDIN:-ok}" = ok ] || exit 255
    [ -z "${FAKE_PIDIN_DELAY:-}" ] || /bin/sleep "$FAKE_PIDIN_DELAY"
    echo "     pid name"
    echo "       1 procnto-smp-instr"
    echo "    4097 proc/boot/slogger2"
    for f in "$S"/procs/*; do [ -f "$f" ] && printf '%8s /tmp/%s\n' "$(cat "$f")" "${f##*/}"; done
    [ -z "${FAKE_LEFTOVER:-}" ] || printf '%8s /tmp/%s\n' 999 "$FAKE_LEFTOVER" ;;
  "ls /dev")
    [ "${FAKE_LSDEV:-ok}" = ok ] || exit 255
    printf '%s\n' null zero shmem slm-init ${FAKE_SLM:-} ;;
  "nohup /tmp/rg_gate_"*|"nohup /tmp/rg_guardd_"*)
    rest=${inner#nohup /tmp/}; name=${rest%% *}; args=${rest#* }; args=${args%% > *}
    pidf=${inner##*> }
    printf 'started\t%s\t%s\n' "$name" "$(now)" >> "$FAKE_LOG"
    case "$name" in rg_gate_*) kind=gate; pid=4101 ;; *) kind=guard; pid=4102 ;; esac
    printf '%s\n' "$args" > "$S/${kind}_args"
    echo "$pid" > "$S/files/${pidf##*/}"
    echo "$kind log of $name" > "$S/files/$name.log"
    if [ "$kind" = gate ]; then
      echo "$pid" > "$S/procs/$name"
      [ "${FAKE_GATE:-ok}" = nodev ] || : > "$S/dev"
    else
      case "${FAKE_GUARD:-ok}" in
        dies) ;;
        usage) echo "usage: rg_guardd ..." >> "$S/files/$name.log"; echo "$pid" > "$S/procs/$name" ;;
        *) echo "$pid" > "$S/procs/$name" ;;
      esac
    fi ;;
  "test -e /dev/rg_motor_"*)
    [ -z "${FAKE_DEV_DELAY:-}" ] || /bin/sleep "$FAKE_DEV_DELAY"
    [ -e "$S/dev" ] ;;
  "cat /tmp/"*)
    case "$inner" in *.log) case "$inner" in *"${FAKE_CAT_FAIL:-/none/}"*) exit 1 ;; esac ;; esac
    cat "$S/files/${inner##*/}" ;;
  "grep -q -e "*) grep -q -e "Address already in use" -e usage: -e refusing "$S/files/${inner##*/}" ;;
  "kill -0 "*) p=${inner#kill -0 }; grep -lx "$p" "$S"/procs/* >/dev/null 2>&1 ;;
  "slay -f -Q -s SIGCONT "*)
    name=$(word 6 $inner); name=${name%;}
    printf 'slay-term\t%s\t%s\n' "$name" "$(now)" >> "$FAKE_LOG"
    case "$name" in "${FAKE_SLOW_SLAY:-/none/}"*) : > "$S/slow_slay_started"; /bin/sleep "${FAKE_SLOW_S:-4}" ;; esac
    [ "$name" = "${FAKE_STUCK:-}" ] || [ "$name" = "${FAKE_STUCK_HARD:-}" ] || rm -f "$S/procs/$name"
    echo RAN_TO_END ;;
  "slay -f -Q -s SIGKILL "*)
    name=$(word 6 $inner); name=${name%;}
    printf 'slay-kill\t%s\t%s\n' "$name" "$(now)" >> "$FAKE_LOG"
    [ "$name" = "${FAKE_STUCK_HARD:-}" ] || rm -f "$S/procs/$name"
    echo RAN_TO_END ;;
  "rm -f "*)
    printf 'rm-files\t%s\n' "$(now)" >> "$FAKE_LOG"
    files=${inner#rm -f }; files=${files%; echo RAN_TO_END}
    for f in $files; do rm -f "$S/files/${f##*/}"; done
    echo RAN_TO_END ;;
  "chmod 755 "*) ;;
  *) printf 'target-unknown\t%s\n' "$inner" >> "$FAKE_LOG"; exit 1 ;;
esac
EOF
cat > "$BIN/fakepy" <<'EOF'
#!/bin/bash
# "$PY" of the runs: python3, except for the relay and amr_sim, which are stood in for here
fd9=closed; { : >&9; } 2>/dev/null && fd9=open
fd3=closed; { : >&3; } 2>/dev/null && fd3=open
case "${1:-}" in
  */rg_udp_relay.py)
    line=relay; for a in "$@"; do line="$line	$a"; done
    printf '%s\n' "$line" >> "$FAKE_LOG"
    printf 'relay-fds\t9=%s\t3=%s\n' "$fd9" "$fd3" >> "$FAKE_LOG"
    echo $$ > "$FAKE_STATE/relay.pid"
    pidf=""; batch=""; prev=""
    for a in "$@"; do [ "$prev" = --pid-file ] && pidf=$a; [ "$prev" = --go ] && batch=$a; prev=$a; done
    [ -n "$pidf" ] && echo $$ > "$pidf"
    # relay.log as rg_udp_relay.py writes it: notes on stderr ("relay: "), status lines on stdout;
    # in FAKE_RELAY_END, @B@ stands for the --go batch id
    case "${FAKE_RELAY:-rc:0}" in
      rc:*)
        # a run that ends with exit N: FAKE_RELAY_END between the ACK and the last status line
        # (default: the DONE of an ok batch), the counters last
        rc=${FAKE_RELAY:-rc:0}; rc=${rc#rc:}
        echo "t=0.0 relay leg1 0/0 leg2 0/0 drop 0 ctl go"
        echo "relay: ACK of $batch n 1 0.52 s after the first GO" >&2
        printf '%s\n' "${FAKE_RELAY_END-relay: DONE ok of @B@: takes 1/1}" | sed "s/@B@/$batch/g" >&2
        echo "t=1.0 relay leg1 20/20 leg2 10/10 drop 0 ctl done:ok exit $rc"
        echo "relay: counters leg1_rx=20 leg1_tx=20 leg2_rx=10 leg2_tx=10" >&2
        rm -f "$pidf" "$FAKE_STATE/relay.pid"; exit "$rc" ;;
      early:*)
        # exit N without the end of a run (a usage or setup error, a signal during the setup, an
        # unexpected error): FAKE_RELAY_END alone (nothing when empty), no status line, no counters
        rc=${FAKE_RELAY#early:}
        [ -z "${FAKE_RELAY_END:-}" ] || printf '%s\n' "$FAKE_RELAY_END" | sed "s/@B@/$batch/g" >&2
        rm -f "$pidf" "$FAKE_STATE/relay.pid"; exit "$rc" ;;
      block)
        trap 'printf "relay-got\tTERM\n" >> "$FAKE_LOG"; rm -f "$pidf" "$FAKE_STATE/relay.pid"; exit 143' TERM
        : > "$FAKE_STATE/relay_started"
        while :; do /bin/sleep 0.05; done ;;
      deaf)
        trap 'printf "relay-ignored\tTERM\n" >> "$FAKE_LOG"' TERM
        : > "$FAKE_STATE/relay_started"
        while :; do /bin/sleep 0.05; done ;;
    esac ;;
  */amr_sim.py)
    line=amr_sim; for a in "$@"; do line="$line	$a"; done
    printf '%s\n' "$line" >> "$FAKE_LOG"
    printf 'amr-env\tRG_STATE_UDP=%s\t9=%s\t3=%s\n' "${RG_STATE_UDP:-unset}" "$fd9" "$fd3" >> "$FAKE_LOG"
    scn=""; csv=""; prev=""
    for a in "$@"; do [ "$prev" = --scenario ] && scn=$a; [ "$prev" = --csv ] && csv=$a; prev=$a; done
    [ -n "$csv" ] && echo "# meta {}" > "$csv"
    echo "[{\"scenario\": \"$scn\"}]"
    echo "t=0.5 drive 0.50 m/s v 0.48 m/s | gate LIVE PASS | latched 0 | timeouts 0" >&2
    if [ "${FAKE_AMR:-ok}" = block ]; then
      echo $$ > "$FAKE_STATE/amr.pid"
      trap 'printf "amr-got\tTERM\n" >> "$FAKE_LOG"; rm -f "$FAKE_STATE/amr.pid"; exit 143' TERM
      : > "$FAKE_STATE/amr_started"
      while :; do /bin/sleep 0.05; done
    fi
    case " ${FAKE_AMR_FAIL:-} " in *" $scn "*) exit 1 ;; esac
    exit 0 ;;
  *) exec "$PY_REAL" "$@" ;;
esac
EOF
chmod +x "$BIN/fake" "$BIN/target.sh" "$BIN/fakepy"
for t in flock ssh sshpass scp ss ip ping pgrep timeout make sleep pkill killall sudo; do
  ln -s fake "$BIN/$t"
done
TPATH=$BIN:/usr/bin:/bin:/usr/sbin:/sbin

# a bin dir (a release copy's build/ and COMMIT)
BD=$T/release
mkdir -p "$BD/build"
echo "fake rg_gate" > "$BD/build/rg_gate"
echo "fake rg_guardd" > "$BD/build/rg_guardd"
SHA=0123456789abcdef0123456789abcdef01234567
echo "$SHA" > "$BD/COMMIT"
sha_of() { if command -v sha256sum >/dev/null 2>&1; then sha256sum "$1" | cut -d' ' -f1; else shasum -a 256 "$1" | cut -d' ' -f1; fi; }
SHA_GATE=$(sha_of "$BD/build/rg_gate"); SHA_GUARD=$(sha_of "$BD/build/rg_guardd")

reset() {
  rm -rf "$TGT" "$TH/rg-isaac-batches" "$STATE"/relay_started "$STATE"/amr_started
  mkdir -p "$TGT/procs" "$TGT/files"
  : > "$LOG"
}
qb() {   # qb [NAME=VALUE...] -- ARGS... : qnx_batch.sh in an empty environment; sets RC and OUT
  local envs=()
  while [ $# -gt 0 ] && [ "$1" != -- ]; do envs+=("$1"); shift; done
  shift
  reset
  RC=0
  OUT=$(env -i HOME="$TH" PATH="$TPATH" TMPDIR="$T/tmp" LC_ALL=C FAKE_LOG="$LOG" FAKE_BIN="$BIN" \
        FAKE_TARGET="$TGT" FAKE_STATE="$STATE" PY_REAL="$PY_REAL" PY="$BIN/fakepy" \
        ${envs[@]+"${envs[@]}"} /bin/bash "$QB" "$@" 2>&1 < /dev/null) || RC=$?
}
batch_dir() { ls -d "$TH"/rg-isaac-batches/*_l[01] 2>/dev/null | head -n 1; }
meta_is() {   # meta_is EXPR WHAT : a Python expression over m (meta.json) and wire is true
  local d out
  d=$(batch_dir)
  out=$("$PY_REAL" -c '
import json, sys
sys.path.insert(0, sys.argv[1])
from rgisaac import wire
m = json.load(open(sys.argv[2]))
ok = tuple(m) == wire.QNX_BATCH_META_KEYS and eval(sys.argv[3])
print("yes" if ok else "no: %s" % json.dumps(m))
' "$ISAAC" "$d/meta.json" "$1" 2>&1)
  case "$out" in yes) ok "$2" ;; *) bad "$2: $1" "$out" ;; esac
}
dry_meta_is() {   # dry_meta_is EXPR WHAT : the same over the meta.json a dry run prints
  local out
  out=$(printf '%s\n' "$OUT" | sed -n 's/^    | //p' | "$PY_REAL" -c '
import json, sys
sys.path.insert(0, sys.argv[1])
from rgisaac import wire
m = json.loads(sys.stdin.read())
ok = tuple(m) == wire.QNX_BATCH_META_KEYS and eval(sys.argv[2])
print("yes" if ok else "no: %s" % json.dumps(m))
' "$ISAAC" "$1" 2>&1)
  case "$out" in yes) ok "$2" ;; *) bad "$2: $1" "$out" ;; esac
}
nohup_args() {   # nohup_args NAME LOGSUFFIX : the arguments of the printed nohup line of /tmp/NAME
  printf '%s\n' "$OUT" | sed -n "s|.*nohup /tmp/$1 \\(.*\\) > /tmp/$1$2 2>&1.*|\\1|p" | head -n 1
}
target_empty() {   # target_empty WHAT : nothing of ours runs on the (current) fake target
  if [ -z "$(ls "$TGT/procs" 2>/dev/null)" ]; then ok "$1"; else bad "$1: processes left" "$(ls "$TGT/procs")"; fi
}

# ---------------------------------------------------------------- slow cases, in the background
par_start() {   # par_start ID [NAME=VALUE...] -- ARGS... : qnx_batch.sh in the background, with its
  # own fake target, home, state and call log under $T/par/ID
  local id=$1 d envs=()
  shift
  d=$T/par/$id
  rm -rf "$d"
  mkdir -p "$d/target/procs" "$d/target/files" "$d/home" "$d/state" "$d/tmp"
  : > "$d/calls.log"
  while [ $# -gt 0 ] && [ "$1" != -- ]; do envs+=("$1"); shift; done
  shift
  (
    env -i HOME="$d/home" PATH="$TPATH" TMPDIR="$d/tmp" LC_ALL=C FAKE_LOG="$d/calls.log" \
      FAKE_BIN="$BIN" FAKE_TARGET="$d/target" FAKE_STATE="$d/state" PY_REAL="$PY_REAL" \
      PY="$BIN/fakepy" ${envs[@]+"${envs[@]}"} /bin/bash "$QB" "$@" > "$d/out" 2>&1 < /dev/null &
    echo $! > "$d/qb.pid"
    wait $!
    echo $? > "$d/rc"
  ) &
  echo $! > "$STATE/par_$id.pid"
}
par_join() {   # par_join ID : waits (at most 180 s) for it; RC, OUT, LOG, TGT and TH are its own then
  local id=$1 d p i=0
  d=$T/par/$id
  while [ ! -f "$d/rc" ] && [ "$i" -lt 3600 ]; do /bin/sleep 0.05; i=$((i + 1)); done
  p=$(cat "$STATE/par_$id.pid" 2>/dev/null)
  if [ ! -f "$d/rc" ]; then
    kill -KILL $(cat "$d/qb.pid" 2>/dev/null) $p 2>/dev/null
    echo 124 > "$d/rc"
  fi
  [ -n "$p" ] && wait "$p" 2>/dev/null
  rm -f "$STATE/par_$id.pid"
  RC=$(cat "$d/rc"); OUT=$(cat "$d/out" 2>/dev/null)
  LOG=$d/calls.log; TGT=$d/target; TH=$d/home
}
par_done() { LOG=$T/calls.log; TGT=$T/target; TH=$T/home; }

# each waits out a wall-clock deadline of the script: 15 s to SIGKILL and 5 s more, 20 s for the
# device. Each target listing (or device test) takes 2 s here, so a deadline allows at most 8
# polls in 15 s (3 in 5 s, 10 in 20 s), whereas counting rounds would always make 15 (5, 20).
par_start stuck_hard FAKE_STUCK_HARD=rg_gate_tsfx000001 SFX=tsfx000001 FAKE_PIDIN_DELAY=2 \
  -- --l1 --bin-dir "$BD"
par_start stuck FAKE_STUCK=rg_guardd_tsfx000002 SFX=tsfx000002 FAKE_PIDIN_DELAY=2 \
  -- --l1 --bin-dir "$BD"
par_start nodev FAKE_GATE=nodev SFX=tsfx000005 FAKE_DEV_DELAY=2 -- --l1 --bin-dir "$BD"
if wallclock; then
  # a listing that takes 1 s and real 1 s sleeps: the SIGKILL still comes about 15 s after the
  # SIGTERM (counting 15 rounds would take 30 s)
  par_start slowlist FAKE_STUCK=rg_guardd_tsfx000006 SFX=tsfx000006 FAKE_SLEEP_REAL=1 \
    FAKE_PIDIN_DELAY=1 -- --l1 --bin-dir "$BD"
fi

# ================================================================ help, static checks
qb -- --help
expect_rc 0 "--help"
expect_in "Exit codes" "--help documents the exit codes"
expect_in "--dry-run" "--help documents --dry-run"
expect_in "--leg4" "--help documents --leg4"
code=$(grep -v '^[[:space:]]*#' "$QB" | grep -E 'pkill|killall' || true)
if [ -z "$code" ]; then ok "no pkill and no killall in the script's code"; else bad "pkill/killall in the code" "$code"; fi

# ================================================================ dry runs
G1=$(wire_py "wire.gate_seconds(1, 45.0)"); D1=$(wire_py "wire.guard_seconds(1, 45.0)")
R1=$(wire_py "wire.relay_max_seconds(1, 45.0)"); L1S=$(wire_py "wire.l0_timeout_s(45.0)")
qb -- --l1 --dry-run
expect_rc 0 "--l1 --dry-run, no optional argument"
log_empty "--l1 --dry-run runs nothing"
expect_in "flock -w 600 9   (held until this script exits)" "dry run: the lock on fd 9"
expect_in "--plant 10.146.0.10:47804 --cpu 2 --run-as 1004:1004 --seconds $G1 >" "dry run --l1: RGM1 to rg-isaac, gate backstop wire.gate_seconds"
expect_in "--period-us 10000 --seconds $D1 >" "dry run: guard backstop wire.guard_seconds"
expect_in "--vpc-ip 192.0.2.1 --br-ip 192.0.2.2 --isaac-ip 10.146.0.10 --qnx-ip 192.168.122.146 --go l1_" "dry run --l1: the relay gets all four addresses"
expect_in "--max-seconds $R1 --commit " "dry run --l1: relay backstop wire.relay_max_seconds"
expect_in "--scenarios none --duration 45.0 --seed 1" "dry run --l1: the defaults"
expect_in "ss -uln   (nothing on 192.0.2.1:47800, 192.0.2.2:47801, 192.0.2.1:47821 or a wildcard" "dry run --l1: ss -uln checks the three relay addresses"
expect_in "timeout 20 ping -c 3 10.146.0.10" "dry run: ping of rg-isaac"
expect_in "pidin -f an   (no rg_* or gate_probe* process may be left)" "dry run: leftovers on the target"
expect_in "target\$ ls /dev   (no slm-rgtest-* may be left)" "dry run: leftover SLM test paths on the target"
expect_in "kill -TERM <relay pid>" "dry run: the teardown stops the relay by its PID"
expect_not_in "--no-sim-range" "dry run: the guard keeps the RNG1 range path"
expect_not_in "--leg4" "dry run --l1: no leg 4 unless asked"
dry_meta_is 'm["mode"] == "l1" and m["exit_code"] == 0 and m["backstops"] == {"guard_s": wire.guard_seconds(1, 45.0), "gate_s": wire.gate_seconds(1, 45.0), "relay_max_s": wire.relay_max_seconds(1, 45.0)} and m["addresses"] == {"isaac_ip": "10.146.0.10", "host_vpc_ip": "192.0.2.1", "host_br_ip": "192.0.2.2", "qnx_ip": "192.168.122.146"} and m["l0_runs"] == []' \
  "dry run --l1: the printed meta.json"
order=$(printf '%s\n' "$OUT" | sed -n -e 's/.*\] host\$ ss -uln.*/ss/p' -e 's/.*rg_udp_relay\.py --vpc-ip.*/relay/p' \
        -e 's/.*slay -f -Q -s SIGCONT rg_guardd_.*/guard/p' -e 's/.*slay -f -Q -s SIGCONT rg_gate_.*/gate/p' | tr '\n' ' ')
[ "$order" = "ss relay guard gate " ] && ok "dry run: ss -uln before the relay, the guard's slay before the gate's" \
  || bad "dry run order: $order" "$OUT"
mkdir -p "$T/empty"
qb -- --l1 --bin-dir "$T/empty" --dry-run
expect_rc 0 "--l1 --dry-run without build/rg_gate and build/rg_guardd"
expect_in "(cd $T/empty && . $TH/qnx800/qnxsdp-env.sh && make qnx) > " "dry run without build/: the build command"
log_empty "dry run without build/: nothing built"

qb -- --l1 --leg4 --dry-run
expect_rc 0 "--l1 --leg4 --dry-run"
log_empty "--l1 --leg4 --dry-run runs nothing"
expect_in "--plant 192.0.2.2:47804 --cpu 2" "dry run --leg4: RGM1 to the bridge address (the relay's socket E)"
expect_in " --leg4 > " "dry run --leg4: the relay runs its leg 4"
expect_in "192.0.2.1:47821, 192.0.2.2:47804 or a wildcard" "dry run --leg4: ss -uln checks socket E's address too"
qb -- --l0 --leg4 --dry-run
expect_rc 2 "--leg4 with --l0 is a usage error"
log_empty "--l0 --leg4 runs nothing"

qb -- --l0 --dry-run
expect_rc 0 "--l0 --dry-run, no optional argument"
log_empty "--l0 --dry-run runs nothing"
expect_in "--plant 192.0.2.2:47804" "dry run --l0: RGM1 to the bridge address"
expect_in "RG_STATE_UDP=10.146.0.10:47820 timeout $L1S $BIN/fakepy $ROOT/sim/amr_sim.py " "dry run --l0: the tap on, timeout wire.l0_timeout_s"
expect_in "--actuation gate --qnx-ip 192.168.122.146 --realtime --motion legacy --seed 1 --duration 45.0 --scenario none --json --csv " "dry run --l0: amr_sim's gate-mode flags, as sim5"
expect_in "ss -uln   (nothing on 47801 or 47804" "dry run --l0: ss -uln checks amr_sim's ports"
expect_not_in "rg_udp_relay.py" "dry run --l0: no relay"
expect_not_in "route get" "dry run --l0: no VPC discovery"
dry_meta_is 'm["mode"] == "l0" and m["relay_exit"] is None and m["backstops"] == {"guard_s": 600, "gate_s": 900, "l0_timeout_s": 150} and m["addresses"]["host_vpc_ip"] is None' \
  "dry run --l0: the printed meta.json"

G5=$(wire_py "wire.gate_seconds(5, 120.0)"); D5=$(wire_py "wire.guard_seconds(5, 120.0)")
R5=$(wire_py "wire.relay_max_seconds(5, 120.0)"); L5S=$(wire_py "wire.l0_timeout_s(120.0)")
qb -- --l1 --scenarios all --duration 120 --seed 7 --bin-dir "$BD" --dry-run
expect_rc 0 "--l1 --dry-run with every optional argument"
log_empty "--l1 --dry-run with arguments runs nothing"
expect_in "--scenarios none,scene_text,slowdown,lying_cert,geofence --duration 120.0 --seed 7 --max-seconds $R5 --commit $SHA " "dry run: the batch and its backstop in the GO"
expect_in "--seconds $G5 >" "dry run: a long batch's gate backstop (wire.gate_seconds)"
expect_in "--seconds $D5 >" "dry run: a long batch's guard backstop (wire.guard_seconds)"
expect_not_in "make qnx" "dry run with build/: no build"
expect_in "scp $BD/build/rg_gate qnxuser@192.168.122.146:/tmp/rg_gate_isb" "dry run: deploy from --bin-dir"
qb -- --l0 --scenarios slowdown,geofence --duration 120 --seed 7 --bin-dir "$BD" --dry-run
expect_rc 0 "--l0 --dry-run with every optional argument"
expect_in "timeout $L5S $BIN/fakepy " "dry run --l0: timeout wire.l0_timeout_s(120)"
n=$(printf '%s\n' "$OUT" | grep -c 'sim/amr_sim.py --actuation gate')
[ "$n" = 2 ] && ok "dry run --l0: one amr_sim run per scenario" || bad "amr_sim runs: $n" "$OUT"

# the gate and guard flags equal tools/gate_test.sh's (its own dry run, sim5: the RNG1 path)
if [ -f "$ROOT/tools/gate_test.sh" ]; then
  GT=$(env -i HOME="$TH" PATH="$TPATH" TMPDIR="$T/tmp" LC_ALL=C FAKE_LOG="$T/gt_calls.log" \
       FAKE_BIN="$BIN" SFX=testsfx01 /bin/bash "$ROOT/tools/gate_test.sh" --dry-run --only sim5 2>&1)
  gt_gate=$(printf '%s\n' "$GT" | sed -n 's|.*nohup /tmp/rg_gate_testsfx01 \(.*\) > /tmp/rg_gate_testsfx01_gS.log 2>&1.*|\1|p' | head -n 1)
  gt_guard=$(printf '%s\n' "$GT" | sed -n 's|.*nohup /tmp/rg_guardd_testsfx01 \(.*\) > /tmp/rg_guardd_testsfx01_dS.log 2>&1.*|\1|p' | head -n 1)
  for mode in l0 l1; do
    if [ "$mode" = l0 ]; then
      qb SFX=testsfx01 RG_HOST_BR_IP=192.0.2.1 -- --l0 --scenarios all --dry-run
    else
      qb SFX=testsfx01 RG_ISAAC_IP=192.0.2.1 RG_HOST_VPC_IP=10.146.0.2 -- --l1 --scenarios all --dry-run
    fi
    qb_gate=$(nohup_args rg_gate_testsfx01 .log); qb_guard=$(nohup_args rg_guardd_testsfx01 .log)
    if [ -n "$gt_gate" ] && [ "$qb_gate" = "$gt_gate" ]; then ok "--$mode: rg_gate flags equal gate_test.sh's gate_args"
    else bad "--$mode: rg_gate flags differ from gate_test.sh's" "qnx_batch: $qb_gate
gate_test: $gt_gate"; fi
    if [ -n "$gt_guard" ] && [ "$qb_guard" = "$gt_guard" ]; then ok "--$mode: rg_guardd flags equal gate_test.sh's guard_args (RNG1 path)"
    else bad "--$mode: rg_guardd flags differ from gate_test.sh's" "qnx_batch: $qb_guard
gate_test: $gt_guard"; fi
  done
else
  ok "# skip: tools/gate_test.sh is not in this tree"
fi

# ================================================================ usage errors: exit 2, nothing run
for args in "" "--l1 --l0" "--l2" "--l1 --duration 45.04" "--l1 --duration abc" "--l1 --scenarios bogus" \
            "--l1 --scenarios none,none" "--l1 --seed -1" "--l1 --seed 2147483648" "--l1 --bin-dir $T/missing" \
            "--l1 --scenarios" "--l0 --leg4"; do
  # shellcheck disable=SC2086
  qb -- $args --dry-run
  expect_rc 2 "usage error: '$args'"
  log_empty "usage error '$args' runs nothing"
done
for envv in SFX=abc SFX=bad-sfx! RG_ISAAC_IP=10.146.0 RG_QNX_IP=0.0.0.0 RG_HOST_BR_IP=192.168.122.01 \
            LOCK_WAIT=abc "RG_BATCH_ROOT=$ROOT/results/isaac"; do
  qb "$envv" -- --l1
  expect_rc 2 "bad environment value $envv"
  log_empty "bad environment value $envv runs nothing"
done
mkdir -p "$T/badcommit/build"
cp "$BD/build/rg_gate" "$BD/build/rg_guardd" "$T/badcommit/build/"
echo "not a commit" > "$T/badcommit/COMMIT"
qb -- --l1 --bin-dir "$T/badcommit"
expect_rc 9 "a malformed COMMIT is refused (9)"
log_empty "a malformed COMMIT is refused before the lock"
expect_in "7 to 40 lower-case hex digits, optional -DIRTY" "the refusal states the rule it applies (wire.COMMIT_RE)"
echo "${SHA%????????????????????????????????}" > "$T/badcommit/COMMIT"
qb -- --l1 --bin-dir "$T/badcommit" --dry-run
expect_rc 0 "a short (7 hex digit) COMMIT is accepted, as wire.COMMIT_RE says"
expect_not_in "WARNING" "a clean short COMMIT is not warned about"
rm "$T/badcommit/COMMIT"
qb -- --l1 --bin-dir "$T/badcommit" --dry-run
expect_rc 0 "no COMMIT file: the batch still runs (commit unknown)"
expect_in "WARNING: the commit of $T/badcommit is 'unknown'" "no COMMIT file is warned about"
expect_in "the runner labels this batch's takes fake" "the warning says the --l1 takes are labelled fake"
qb -- --l0 --bin-dir "$T/badcommit" --dry-run
expect_in "WARNING: the commit of $T/badcommit is 'unknown'" "--l0 warns about an unknown commit too"
expect_not_in "labels this batch's takes fake" "--l0 takes get their labels from the mirror, not the runner"
qb -- --l1 --bin-dir "$BD" --dry-run
expect_not_in "WARNING" "a release copy's clean COMMIT is not warned about"

# ================================================================ runs against the fake target
qb -- --l1 --bin-dir "$BD"
expect_rc 0 "--l1 against the fake target, the relay ends 0"
log_has "flock	-w	600	9" "flock -w 600 on fd 9"
log_has "flock-fd9	open" "fd 9 is the lock file while flock runs"
log_before "flock	-w" "pgrep	-x	llama-server" "the lock comes before everything else"
log_before "ss	-uln" "relay	" "ss -uln before the relay binds"
log_has "ip	-4	-o	route	get	10.146.0.10" "the VPC address discovered from the route to rg-isaac"
log_has "ip	-4	-o	addr	show	virbr0" "the bridge address discovered from virbr0"
log_has "ping	-c	3	10.146.0.10" "ping of rg-isaac"
log_has "timeout	20	ping" "ping is bounded"
log_has "timeout	60	sshpass	-e	ssh" "every ssh is bounded by timeout 60"
log_has "timeout	120	sshpass	-e	scp" "every scp is bounded by timeout 120"
log_has "	user	ls /dev" "the target's /dev is listed (leftover SLM test paths)"
log_has "scp	$BD/build/rg_gate	qnxuser@192.168.122.146:/tmp/rg_gate_isb" "rg_gate deployed under its unique name"
log_has "scp	$BD/build/rg_guardd	qnxuser@192.168.122.146:/tmp/rg_guardd_isb" "rg_guardd deployed under its unique name"
SFXRUN=$(sed -n 's/^scp	.*:\/tmp\/rg_gate_\(.*\)$/\1/p' "$LOG" | head -n 1)
want="--dev /dev/rg_motor_$SFXRUN --period-us 10000 --lease-periods 2 --unlatch-decisions 2 --writer-uid 1001 --reader-gid 1005 --plant 10.146.0.10:47804 --cpu 2 --run-as 1004:1004 --seconds $G1"
[ "$(cat "$TGT/gate_args" 2>/dev/null)" = "$want" ] && ok "rg_gate started with gate_test.sh's flags (plant rg-isaac)" || bad "rg_gate flags" "$(cat "$TGT/gate_args" 2>/dev/null)"
want="--run-as 1001:1001 --gate /dev/rg_motor_$SFXRUN --gate-cpu 3 --period-us 10000 --seconds $D1"
[ "$(cat "$TGT/guard_args" 2>/dev/null)" = "$want" ] && ok "rg_guardd started with gate_test.sh's flags (RNG1 path)" || bad "rg_guardd flags" "$(cat "$TGT/guard_args" 2>/dev/null)"
log_has "	--vpc-ip	10.146.0.2	--br-ip	192.168.122.1	--isaac-ip	10.146.0.10	--qnx-ip	192.168.122.146	--go	l1_" "the relay gets all four addresses"
log_has "	--max-seconds	$R1	--commit	$SHA	--sfx	$SFXRUN	--bin-sha	rg_gate=$SHA_GATE	--bin-sha	rg_guardd=$SHA_GUARD	--pid-file	" "the relay gets the backstop, COMMIT, SFX and both sha256"
log_lacks "--leg4" "no leg 4 unless asked"
log_has "relay-fds	9=closed	3=closed" "the relay runs without the lock's fd 9"
log_before "slay-term	rg_guardd_$SFXRUN" "slay-term	rg_gate_$SFXRUN" "the teardown stops the guard before the gate"
log_has "rm -f /tmp/rg_gate_$SFXRUN /tmp/rg_guardd_$SFXRUN /tmp/rg_gate_$SFXRUN.log /tmp/rg_gate_$SFXRUN.pid /tmp/rg_guardd_$SFXRUN.log /tmp/rg_guardd_$SFXRUN.pid" "the teardown removes our files on the target"
log_lacks "slay-kill" "no SIGKILL needed"
log_lacks "target-unknown" "every target command is one the fake knows"
log_lacks "pkill" "no pkill"
log_lacks "killall" "no killall"
D=$(batch_dir)
[ -s "$D/gate.log" ] && [ -s "$D/guard.log" ] && [ -s "$D/batch.log" ] && [ -s "$D/relay.log" ] \
  && ok "gate.log, guard.log, batch.log and relay.log in the batch directory" || bad "batch files" "$(ls -la "$D" 2>&1)"
[ ! -e "$D/relay.pid" ] && ok "no relay.pid left" || bad "relay.pid left" ""
[ -z "$(ls "$TGT/files" 2>/dev/null)" ] && ok "nothing of ours left in the target's /tmp" || bad "target files left" "$(ls "$TGT/files")"
meta_is 'm["exit_code"] == 0 and m["relay_exit"] == 0 and m["utc_end"] is not None and m["commit"] == "'"$SHA"'" and m["bins"] == {"rg_gate": "'"$SHA_GATE"'", "rg_guardd": "'"$SHA_GUARD"'"} and m["dir"] == "'"${D##*/}"'" and m["batch_id"] == "l1_" + m["dir"][:-3] and m["sfx"] == "'"$SFXRUN"'"' \
  "meta.json at the end of an --l1 batch"
expect_lock free "the lock is free after the batch"

qb FAKE_RELAY=rc:5 -- --l1 --bin-dir "$BD"
expect_rc 5 "the relay's exit code is the batch's (5 no-decisions)"
meta_is 'm["exit_code"] == 5 and m["relay_exit"] == 5' "meta.json records the relay's code"

# The closing note tells how the relay ended: the first note of a datagram dropped before the
# ACK (with the last status line when no line below matched: killed after the ACK), relay.log's
# DONE and stop lines and those that end in ': exit N' (no ACK, no DONE, a setup error, a signal
# during the setup, an unexpected error); only without any of them (an argparse error, a traceback
# before main) its last line, never the counters that end a run. The exit code stays the relay's.
relay_end() {   # relay_end MODE WHAT LINE... : an --l1 batch whose relay writes LINEs and exits N,
  # after a run (MODE rc:N, its counters last) or without the end of one (early:N, LINEs alone)
  local mode=$1 what=$2 rc=${1#*:} lines
  shift 2
  lines=$(printf '%s\n' "$@")
  qb "FAKE_RELAY=$mode" "FAKE_RELAY_END=$lines" -- --l1 --bin-dir "$BD"
  expect_rc "$rc" "$what: the batch exits with the relay's code"
  meta_is 'm["exit_code"] == '"$rc"' and m["relay_exit"] == '"$rc" "$what: meta.json records the relay's code"
  expect_not_in "counters leg1_rx" "$what: the note is not relay.log's last line (the counters)"
}
qb -- --l1 --bin-dir "$BD"
expect_in "qnx_batch: relay exit 0: relay: DONE ok of l1_" "the closing note shows the relay's DONE line"
expect_not_in "counters leg1_rx" "the closing note is not relay.log's last line (the counters)"
grep -q "relay exit 0: relay: DONE ok of l1_.*: takes 1/1$" "$(batch_dir)/batch.log" \
  && ok "batch.log has the closing note" || bad "closing note in batch.log" "$(cat "$(batch_dir)/batch.log")"
relay_end rc:7 "DONE no-rgm1" "relay: DONE no-rgm1 of @B@: takes 0/1 (no RGM1 from 192.168.122.146 within 30 s)"
expect_in "relay exit 7: relay: DONE no-rgm1 of l1_" "a DONE status with a digit (no-rgm1) is shown"
drop="relay: socket A: datagram from 10.146.0.10:40001 dropped: no ACK of @B@ yet (an earlier batch still running on the runner?)"
relay_end rc:8 "no ACK" "$drop" "$drop (100 so far)" "$drop (200 so far)" "relay: no ACK of @B@ within 120 s of the first GO: exit 8"
expect_in "relay exit 8: relay: socket A: datagram from 10.146.0.10:40001 dropped: no ACK of l1_" \
  "no ACK: the first note of a datagram dropped before the ACK is shown"
n=$(printf '%s\n' "$OUT" | grep -c "dropped: no ACK of")
[ "$n" = 1 ] && ok "no ACK: that note once, not its repeats" || bad "no ACK: $n notes of dropped datagrams" "$OUT"
expect_in "relay: no ACK of l1_" "no ACK: the relay's no-ACK line is shown"
expect_in " within 120 s of the first GO: exit 8" "no ACK: the line is shown whole"
relay_end rc:8 "no DONE" "relay: no DONE of @B@ within 400 s of the ACK: exit 8"
expect_in "relay exit 8: relay: no DONE of l1_" "no DONE: the relay's backstop line is shown"
relay_end rc:130 "a stop" "relay: stopping the relay of @B@: exit 130 interrupted"
expect_in "relay exit 130: relay: stopping the relay of l1_" "a stop: the relay's stop line is shown"
relay_end early:9 "a setup error" "relay: cannot bind socket A to 10.146.0.2:47800: [Errno 98] Address already in use: exit 9"
expect_in "relay exit 9: relay: cannot bind socket A to 10.146.0.2:47800: [Errno 98] Address already in use: exit 9" \
  "a setup error: the relay's line is shown whole"
relay_end early:143 "a signal during the setup" "relay: pid 4242; sockets A 10.146.0.2:47800 (leg 1 in from 10.146.0.10)" \
  "relay: signal 15 during the setup: exit 143"
expect_in "relay exit 143: relay: signal 15 during the setup: exit 143" "a signal during the setup: the relay's line is shown"
expect_not_in "relay: pid 4242" "a signal during the setup: not the notes before it"
relay_end early:1 "an unexpected error" "relay: unexpected error: ValueError('x'): exit 1" \
  "Traceback (most recent call last):" '  File "rg_udp_relay.py", line 1, in main' "ValueError: x"
expect_in "relay exit 1: relay: unexpected error: ValueError('x'): exit 1" "an unexpected error: the relay's line, which names it, is shown"
expect_not_in "Traceback" "an unexpected error: not its traceback"
relay_end early:2 "an argparse error" "usage: rg_udp_relay.py [-h] --vpc-ip IPV4 --br-ip IPV4 [--isaac-ip IPV4]" \
  "rg_udp_relay.py: error: the following arguments are required: --go"
expect_in "relay exit 2: rg_udp_relay.py: error: the following arguments are required: --go" \
  "an argparse error: relay.log's last line is shown"
expect_not_in "usage: rg_udp_relay.py" "an argparse error: not the usage before it"
relay_end early:1 "a traceback before main" "Traceback (most recent call last):" \
  '  File "rg_udp_relay.py", line 54, in <module>' "ModuleNotFoundError: No module named 'rgisaac'"
expect_in "relay exit 1: ModuleNotFoundError: No module named 'rgisaac'" "a traceback before main: its last line, the error, is shown"
relay_end early:137 "killed after the ACK" "$drop" "relay: ACK of @B@ n 1 0.52 s after the first GO" \
  "t=1.0 relay leg1 20/20 leg2 10/10 drop 1 ctl acked"
expect_in "relay exit 137: relay: socket A: datagram from 10.146.0.10:40001 dropped" "killed after the ACK: the drop note is shown"
expect_in "on the runner?)"$'\n'"t=1.0 relay leg1 20/20 leg2 10/10 drop 1 ctl acked" "killed after the ACK: then the last status line"
relay_end early:137 "an empty relay.log"
expect_in "relay exit 137: relay.log is empty" "an empty relay.log: the note says so"

qb RG_ISAAC_IP=10.9.8.7 RG_QNX_IP=192.168.50.60 RG_HOST_VPC_IP=10.9.8.1 RG_HOST_BR_IP=192.168.50.1 -- --l1 --bin-dir "$BD"
expect_rc 0 "every address is a parameter"
log_lacks "ip	-4" "given addresses are not discovered"
log_has "	--vpc-ip	10.9.8.1	--br-ip	192.168.50.1	--isaac-ip	10.9.8.7	--qnx-ip	192.168.50.60	" "the relay gets the given addresses"
log_has "ping	-c	3	10.9.8.7" "ping goes to the given rg-isaac"
log_has "qnxuser@192.168.50.60" "the target is the given guest"
grep -q -- "--plant 10.9.8.7:47804 " "$TGT/gate_args" && ok "RGM1 goes to the given rg-isaac" || bad "plant address" "$(cat "$TGT/gate_args")"

qb -- --l1 --leg4 --bin-dir "$BD"
expect_rc 0 "--l1 --leg4 against the fake target"
grep -q -- "--plant 192.168.122.1:47804 " "$TGT/gate_args" && ok "--leg4: RGM1 to the bridge address (the relay's socket E)" || bad "--leg4 plant" "$(cat "$TGT/gate_args")"
log_has "	--pid-file	$(batch_dir)/relay.pid	--leg4" "--leg4: the relay runs its leg 4"

qb -- --l0 --scenarios none,slowdown --bin-dir "$BD"
expect_rc 0 "--l0 against the fake target"
n=$(grep -c '^amr_sim	' "$LOG")
[ "$n" = 2 ] && ok "--l0: one amr_sim run per scenario" || bad "--l0 runs: $n" "$(cat "$LOG")"
log_has "amr-env	RG_STATE_UDP=10.146.0.10:47820	9=closed	3=closed" "--l0: the state tap on, without the lock's fd 9"
log_has "timeout	$L1S	" "--l0: each run bounded by wire.l0_timeout_s"
log_lacks "relay	" "--l0: no relay"
log_lacks "route	get" "--l0: no VPC discovery"
grep -q -- "--plant 192.168.122.1:47804 " "$TGT/gate_args" && ok "--l0: RGM1 to the bridge address" || bad "--l0 plant" "$(cat "$TGT/gate_args")"
D=$(batch_dir)
[ -s "$D/none_amr.json" ] && [ -s "$D/slowdown_amr.err" ] && [ -s "$D/slowdown_run.csv" ] && ok "--l0: amr_sim's outputs per scenario" || bad "--l0 outputs" "$(ls "$D")"
meta_is 'm["exit_code"] == 0 and m["relay_exit"] is None and m["l0_runs"] == [{"scenario": "none", "exit": 0}, {"scenario": "slowdown", "exit": 0}] and m["batch_id"].startswith("l0_")' \
  "--l0: meta.json"
qb FAKE_AMR_FAIL=slowdown -- --l0 --scenarios none,slowdown,geofence --bin-dir "$BD"
expect_rc 1 "--l0: a failed amr_sim run gives 1"
meta_is 'm["exit_code"] == 1 and [r["exit"] for r in m["l0_runs"]] == [0, 1, 0]' "--l0: every run's exit in meta.json"

# the lock: held by another process, it stays busy for LOCK_WAIT s: 3, nothing done
hold_lock "$TH/qnx_target.lock"
qb LOCK_WAIT=1 -- --l1 --bin-dir "$BD"
expect_rc 3 "the lock stays busy: 3"
log_has "flock	-w	1	9" "flock waits LOCK_WAIT s"
log_lacks "sshpass" "lock busy: nothing on the target"
[ -z "$(batch_dir)" ] && ok "lock busy: no batch directory" || bad "lock busy made a directory" ""
release_lock
expect_lock free "the lock holder is gone"
qb "LOCK=$T/other.lock" LOCK_WAIT=5 -- --l1 --bin-dir "$BD"
expect_rc 0 "LOCK and LOCK_WAIT are honoured"
log_has "flock	-w	5	9" "LOCK_WAIT"
[ -f "$T/other.lock" ] && ok "LOCK names the lock file" || bad "LOCK file" ""

# preflight refusals: 9, nothing deployed
for case_ in "FAKE_LLAMA=1|--l1" "FAKE_SS=192.168.122.1:47801|--l1" "FAKE_SS=0.0.0.0:47800|--l1" \
             "FAKE_SS=10.146.0.2:47800|--l1" "FAKE_SS=10.146.0.2:47821|--l1" \
             "FAKE_SS=[::]:47821|--l1" "FAKE_SS=192.168.122.1:47804|--l1 --leg4" \
             "FAKE_SS=127.0.0.1:47804|--l0" "FAKE_SS=*:47801|--l0" \
             "FAKE_LEFTOVER=rg_guardd_1203101500|--l1" "FAKE_LEFTOVER=rg_perceptd_demo123456|--l1" \
             "FAKE_LEFTOVER=gate_probe_t0sfx|--l0" "FAKE_LEFTOVER=rg_gate_other01|--l0" \
             "FAKE_SLM=slm-rgtest-t0sfx|--l1" "FAKE_LSDEV=fail|--l1" \
             "FAKE_PIDIN=fail|--l1" "FAKE_PING_RC=1|--l1" \
             "FAKE_NO_VIRBR=1|--l0" "FAKE_NO_ROUTE=1|--l1" "FAKE_VPC=192.168.122.1|--l1"; do
  envv=${case_%|*}; mode=${case_#*|}
  # shellcheck disable=SC2086
  qb "$envv" -- $mode --bin-dir "$BD"
  expect_rc 9 "preflight refuses ($envv, $mode)"
  if grep -q '^scp	' "$LOG" || grep -q 'nohup' "$LOG"; then bad "preflight refusal $envv deployed something" "$(cat "$LOG")"; else ok "nothing deployed after the refusal ($envv)"; fi
  meta_is 'm["exit_code"] == 9' "meta.json records the refusal ($envv)"
  case "$envv" in
    FAKE_LEFTOVER=*) expect_in "refused: left on the target: ${envv#FAKE_LEFTOVER=}" "the leftover process is named ($envv)" ;;
    FAKE_SLM=*) expect_in "refused: left on the target: /dev/${envv#FAKE_SLM=}" "the leftover SLM path is named" ;;
    FAKE_LSDEV=*) expect_in "refused: no /dev listing came back" "a /dev listing that does not come back refuses" ;;
    FAKE_SS=*) expect_in "refused: UDP " "the taken port is named ($envv, $mode)" ;;
  esac
done
for case_ in "FAKE_SS=127.0.0.1:47800|--l1" "FAKE_SS=192.168.122.1:47800|--l1" \
             "FAKE_SS=192.168.122.1:47804|--l1" "FAKE_LEFTOVER=slogger2|--l1"; do
  envv=${case_%|*}; mode=${case_#*|}
  # shellcheck disable=SC2086
  qb "$envv" -- $mode --bin-dir "$BD"
  expect_rc 0 "no refusal: $envv with $mode does not collide with this batch"
done

# an existing batch directory
mkdir -p "$TH/rg-isaac-batches"
names=$("$PY_REAL" -c 'import time
for i in range(-2, 20): print(time.strftime("%Y%m%dT%H%M%SZ_l1", time.gmtime(time.time() + i)))')
RC=0
OUT=$(for d in $names; do mkdir -p "$TH/rg-isaac-batches/$d"; done
      env -i HOME="$TH" PATH="$TPATH" TMPDIR="$T/tmp" LC_ALL=C FAKE_LOG="$LOG" FAKE_BIN="$BIN" \
        FAKE_TARGET="$TGT" FAKE_STATE="$STATE" PY_REAL="$PY_REAL" PY="$BIN/fakepy" \
        /bin/bash "$QB" --l1 --bin-dir "$BD" 2>&1 < /dev/null) || RC=$?
expect_rc 9 "an existing batch directory is refused (9)"
expect_in "exists" "the refusal names the directory"
rm -rf "$TH/rg-isaac-batches"

# build when build/ is missing; failures of the build, the deploy and the starts give 10
mkdir -p "$T/src"
echo "$SHA-DIRTY" > "$T/src/COMMIT"
echo ": fake SDP environment" > "$T/sdp-env.sh"
qb "QNX_SDP_ENV=$T/sdp-env.sh" -- --l1 --bin-dir "$T/src"
expect_rc 0 "build/ missing: make qnx in --bin-dir"
log_has "make	qnx" "make qnx ran"
[ -f "$(batch_dir)/build.log" ] && ok "build.log in the batch directory" || bad "no build.log" ""
log_has "	--commit	$SHA-DIRTY	" "a DIRTY COMMIT reaches the GO"
expect_in "WARNING: the commit of $T/src is '$SHA-DIRTY'" "a DIRTY COMMIT is warned about"
rm -rf "$T/src/build"
qb "QNX_SDP_ENV=$T/sdp-env.sh" FAKE_MAKE=fail -- --l1 --bin-dir "$T/src"
expect_rc 10 "a failed build gives 10"
log_lacks "scp	" "nothing deployed after a failed build"
qb "QNX_SDP_ENV=$T/missing-env.sh" -- --l1 --bin-dir "$T/src"
expect_rc 10 "no SDP environment for a needed build gives 10"
qb FAKE_SCP=fail -- --l1 --bin-dir "$BD"
expect_rc 10 "a failed deploy gives 10"
log_has "slay-term	rg_guardd_" "after a failed deploy the teardown still runs"
log_lacks "relay	" "no relay after a failed deploy"
log_lacks "cat /tmp/rg_gate_" "after a failed deploy no log is fetched (no process was started)"
for g in dies usage; do
  qb FAKE_GUARD=$g -- --l1 --bin-dir "$BD"
  expect_rc 10 "a guard that does not run ($g) gives 10"
  log_lacks "relay	" "no relay without a running guard ($g)"
  meta_is 'm["exit_code"] == 10 and m["relay_exit"] is None' "meta.json after a failed guard start ($g)"
done

# a log that cannot be fetched stays on the target (with its pid file), named in a WARNING; the
# batch's 0 becomes 10, any other code stays
qb FAKE_CAT_FAIL=rg_guardd_ SFX=tsfx000003 -- --l1 --bin-dir "$BD"
expect_rc 10 "guard.log not fetched: 10 instead of the relay's 0"
expect_in "guard.log could not be fetched" "the missing log is noted"
expect_in "WARNING: not fetched, so left on the target (192.168.122.146): /tmp/rg_guardd_tsfx000003.log /tmp/rg_guardd_tsfx000003.pid" "the WARNING names what stays on the target"
log_has "rm -f /tmp/rg_gate_tsfx000003 /tmp/rg_guardd_tsfx000003 /tmp/rg_gate_tsfx000003.log /tmp/rg_gate_tsfx000003.pid; echo RAN_TO_END" "the binaries and the fetched gate log are removed"
[ -f "$TGT/files/rg_guardd_tsfx000003.log" ] && [ -f "$TGT/files/rg_guardd_tsfx000003.pid" ] \
  && ok "the guard's log and pid file stay on the target" || bad "the guard's log was removed" "$(ls "$TGT/files")"
[ ! -e "$TGT/files/rg_gate_tsfx000003.log" ] && ok "the fetched gate log is removed on the target" || bad "gate log left" ""
D=$(batch_dir)
[ -s "$D/gate.log" ] && [ ! -e "$D/guard.log" ] && ok "gate.log fetched, no empty guard.log" || bad "batch files" "$(ls -la "$D")"
meta_is 'm["exit_code"] == 10 and m["relay_exit"] == 0' "meta.json: exit 10, the relay's 0 kept"
qb FAKE_CAT_FAIL=rg_ FAKE_RELAY=rc:5 SFX=tsfx000004 -- --l1 --bin-dir "$BD"
expect_rc 5 "logs not fetched after a relay failure: the relay's code stays"
log_has "rm -f /tmp/rg_gate_tsfx000004 /tmp/rg_guardd_tsfx000004; echo RAN_TO_END" "neither log is removed"
[ -f "$TGT/files/rg_gate_tsfx000004.log" ] && [ -f "$TGT/files/rg_guardd_tsfx000004.log" ] \
  && ok "both logs stay on the target" || bad "logs removed" "$(ls "$TGT/files")"

# ================================================================ the slow cases (background)
# rg_gate survives SIGTERM and SIGKILL: the stop is not confirmed; 10 overrides the relay's 0
par_join stuck_hard
expect_rc 10 "rg_gate not confirmed gone: 10"
log_has "slay-kill	rg_gate_tsfx000001" "SIGKILL after the SIGTERM did not stop it"
expect_in "still on the target or not confirmed gone: rg_gate_tsfx000001" "the leftover is named"
log_lacks "rm -f /tmp/rg_gate_tsfx000001 /tmp/rg_guardd_tsfx000001 /tmp/rg_gate_tsfx000001.log" "its logs stay on the target"
meta_is 'm["exit_code"] == 10 and m["relay_exit"] == 0' "meta.json: exit 10, the relay's 0 kept"
expect_gap "$(stamp slay-term rg_gate_tsfx000001)" "$(stamp slay-kill rg_gate_tsfx000001)" 14 "" \
  "SIGKILL 15 s of wall clock after the SIGTERM"
expect_polls "slay-term	rg_gate_tsfx000001" "slay-kill	rg_gate_tsfx000001" "	pidin -f an" 8 \
  "the 15 s are a deadline, not a count of 2 s listings"
expect_gap "$(stamp slay-kill rg_gate_tsfx000001)" "$(stamp rm-files "")" 4 "" \
  "then 5 s of wall clock before giving up"
# 3 polls at most in the 5 s, plus the final listing that names what is left
expect_polls "slay-kill	rg_gate_tsfx000001" "rm-files	" "	pidin -f an" 4 \
  "the 5 s are a deadline too"
# rg_guardd survives SIGTERM only: SIGKILL stops it
par_join stuck
expect_rc 0 "a guard that needed SIGKILL is stopped"
expect_in "rg_guardd needed SIGKILL" "the SIGKILL is noted"
expect_gap "$(stamp slay-term rg_guardd_tsfx000002)" "$(stamp slay-kill rg_guardd_tsfx000002)" 14 "" \
  "the guard's SIGKILL 15 s of wall clock after its SIGTERM"
expect_polls "slay-term	rg_guardd_tsfx000002" "slay-kill	rg_guardd_tsfx000002" "	pidin -f an" 8 \
  "the guard's 15 s are a deadline as well"
target_empty "after the SIGKILL nothing of ours runs on the target"
# the device never appears: 10 after 20 s of wall clock, no guard, the gate stopped
par_join nodev
expect_rc 10 "no device within 20 s gives 10"
log_lacks "nohup /tmp/rg_guardd_" "no guard without the gate's device"
log_has "slay-term	rg_gate_" "the gate is stopped after its failed start"
expect_gap "$(stamp started rg_gate_tsfx000005)" "$(stamp slay-term rg_gate_tsfx000005)" 19 "" \
  "the device is awaited for 20 s of wall clock"
expect_polls "started	rg_gate_tsfx000005" "slay-term	rg_gate_tsfx000005" "	test -e /dev/rg_motor_" 10 \
  "the 20 s are a deadline, not a count of 2 s device tests"
if wallclock; then
  par_join slowlist
  expect_rc 0 "a slow listing: the guard is still stopped"
  expect_gap "$(stamp slay-term rg_guardd_tsfx000006)" "$(stamp slay-kill rg_guardd_tsfx000006)" 14 20 \
    "a 1 s listing does not stretch the 15 s before SIGKILL"
else
  ok "# skip: the slow-listing case needs RG_WALLCLOCK_TESTS=1 (wall clock)"
fi
par_done

# ================================================================ signals while the batch runs
sig_start() {   # sig_start MODE [NAME=VALUE...] : qnx_batch.sh --MODE in the background, with a
  # relay and an amr_sim that block, until that one runs; SIG_PID is the script's PID
  local mode=$1 marker
  shift
  reset
  stop_recorded "$STATE/relay.pid" "$STATE/amr.pid"
  # a background job of this shell starts with SIGINT ignored, which bash cannot trap: python
  # restores the default before it executes bash (same PID)
  env -i HOME="$TH" PATH="$TPATH" TMPDIR="$T/tmp" LC_ALL=C FAKE_LOG="$LOG" FAKE_BIN="$BIN" \
    FAKE_TARGET="$TGT" FAKE_STATE="$STATE" PY_REAL="$PY_REAL" PY="$BIN/fakepy" FAKE_RELAY=block \
    FAKE_AMR=block "$@" \
    "$PY_REAL" -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execv("/bin/bash", ["/bin/bash"] + sys.argv[1:])' \
    "$QB" "--$mode" --bin-dir "$BD" > "$T/sig.out" 2>&1 < /dev/null &
  SIG_PID=$!
  echo "$SIG_PID" > "$STATE/qnx_batch.pid"
  marker=$STATE/relay_started; [ "$mode" = l0 ] && marker=$STATE/amr_started
  wait_file "$marker" 30 || bad "--$mode: the relay or amr_sim never started" "$(cat "$T/sig.out")"
}
sig_finish() {   # sig_finish : waits up to 30 s for the script to end; sets RC and OUT
  local i=0
  while kill -0 "$SIG_PID" 2>/dev/null && [ "$i" -lt 600 ]; do /bin/sleep 0.05; i=$((i + 1)); done
  if kill -0 "$SIG_PID" 2>/dev/null; then
    kill -KILL "$SIG_PID" 2>/dev/null
    bad "qnx_batch.sh did not end within 30 s" "$(cat "$T/sig.out")"
  fi
  RC=0
  wait "$SIG_PID" || RC=$?
  rm -f "$STATE/qnx_batch.pid"
  OUT=$(cat "$T/sig.out")
}
for s in TERM:143 INT:130 HUP:129; do
  sig=${s%:*}; want=${s#*:}
  sig_start l1
  expect_lock busy "SIG$sig: the lock is held while the relay runs"
  kill -"$sig" "$SIG_PID" 2>/dev/null
  sig_finish
  expect_rc "$want" "SIG$sig while the relay runs: exit $want"
  log_has "relay-got	TERM" "SIG$sig: the trap stops the relay by its PID (SIGTERM)"
  log_before "relay-got	TERM" "slay-term	rg_guardd_" "SIG$sig: the relay first, then the target"
  log_before "slay-term	rg_guardd_" "slay-term	rg_gate_" "SIG$sig: the guard before the gate"
  expect_in "signal $((want - 128)): tearing down" "SIG$sig is noted"
  meta_is "m[\"exit_code\"] == $want and m[\"relay_exit\"] is None" "SIG$sig: meta.json records exit $want"
  target_empty "SIG$sig: nothing of ours runs on the target"
  [ ! -f "$STATE/relay.pid" ] && ok "SIG$sig: the relay is gone" || bad "SIG$sig: the relay is still recorded" ""
  expect_lock free "SIG$sig: the lock is free once the script has ended"
done

# --l0: SIGTERM while amr_sim runs
sig_start l0
expect_lock busy "--l0: the lock is held while amr_sim runs"
kill -TERM "$SIG_PID" 2>/dev/null
sig_finish
expect_rc 143 "--l0: SIGTERM while amr_sim runs: exit 143"
log_has "amr-got	TERM" "--l0: the trap stops amr_sim by its PID (SIGTERM)"
log_before "amr-got	TERM" "slay-term	rg_guardd_" "--l0: amr_sim first, then the target"
log_before "slay-term	rg_guardd_" "slay-term	rg_gate_" "--l0: the guard before the gate"
pid=$(cat "$STATE/amr.pid" 2>/dev/null)
if [ -z "$pid" ]; then ok "--l0: amr_sim is gone"; else bad "--l0: amr_sim (pid $pid) still runs" ""; fi
stop_recorded "$STATE/amr.pid"
meta_is 'm["exit_code"] == 143 and m["relay_exit"] is None and m["l0_runs"] == []' "--l0 SIGTERM: meta.json records exit 143"
target_empty "--l0 SIGTERM: nothing of ours runs on the target"
log_has "rm -f /tmp/rg_gate_" "--l0 SIGTERM: our files on the target are removed"
expect_lock free "--l0: the lock is free once the script has ended"

# more signals while the teardown runs (the guard's slay is slowed down): ignored, the teardown
# completes, the exit code stays the first signal's, the lock is held until the end
sig_start l1 FAKE_SLOW_SLAY=rg_guardd_ FAKE_SLOW_S=4
kill -TERM "$SIG_PID" 2>/dev/null
if wait_file "$TGT/slow_slay_started" 30; then
  expect_lock busy "the lock is still held during the teardown"
  kill -TERM "$SIG_PID" 2>/dev/null; kill -INT "$SIG_PID" 2>/dev/null; kill -HUP "$SIG_PID" 2>/dev/null
  ok "TERM, INT and HUP sent again during the teardown"
else
  bad "the teardown never reached the guard's slay" "$(cat "$T/sig.out")"
fi
sig_finish
expect_rc 143 "signals during the teardown: still the first signal's 143"
log_has "slay-term	rg_gate_" "signals during the teardown: the gate is still stopped"
log_has "rm -f /tmp/rg_gate_" "signals during the teardown: our files are still removed"
n=$(printf '%s\n' "$OUT" | grep -c "tearing down")
[ "$n" = 1 ] && ok "signals during the teardown: they start nothing new" || bad "'tearing down' noted $n times" "$OUT"
meta_is 'm["exit_code"] == 143' "signals during the teardown: meta.json records 143"
target_empty "signals during the teardown: nothing of ours runs on the target"
expect_lock free "signals during the teardown: the lock is free once the script has ended"

# a relay that ignores SIGTERM: SIGKILL by its PID 5 s later
sig_start l1 FAKE_RELAY=deaf
kill -TERM "$SIG_PID" 2>/dev/null
sig_finish
expect_rc 143 "a relay that ignores SIGTERM: exit 143"
log_has "relay-ignored	TERM" "it got SIGTERM first"
expect_in "still runs 5 s after SIGTERM: SIGKILL" "then SIGKILL by its PID"
pid=$(cat "$STATE/relay.pid" 2>/dev/null)
if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then bad "the deaf relay still runs" ""; else ok "the deaf relay is gone"; fi
stop_recorded "$STATE/relay.pid"

echo "1..$N"
if [ "$FAILS" -eq 0 ]; then echo "# all $N passed"; exit 0; fi
echo "# $FAILS of $N failed"
exit 1
