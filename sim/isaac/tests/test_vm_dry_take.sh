#!/bin/bash
# Shell test of sim/isaac/vm/take.sh (build group F6), run with /bin/bash (3.2 on macOS) by
# tests/test_contract.py or directly. Dry runs (one without any optional argument), the refusals
# (the test encode included), --stop, and real runs in which a fake docker starts a fake tool
# (python) on this host and a fake ffmpeg copies the FIFO's bytes: exit codes from meta.json (a
# null exit_code is never a success), the output checks (exit 12), the FIFO unblocked and removed,
# a SIGTERM to take.sh forwarded to the tool as SIGINT exactly once (also when a second signal
# comes during the forwarding), and a Ctrl-C to take.sh's process group, as tmux sends it, which
# reaches neither ffmpeg, the forwarding nor the remux. Fake docker, ffmpeg, ffprobe, setsid (a
# real new session, made by python), timeout and df come first on PATH; the environment starts
# empty; HOME is a temporary directory. take.sh's in-container kill-if-tool command runs for real,
# against a fake /proc, and the fake docker lets it signal only processes this test started; every
# process the test started is gone when it ends. Exit 0 pass, 1 fail, 77 skipped (no python3).
set -u
HERE=$(cd "$(dirname "$0")" && pwd) || exit 1
ISAAC=$(dirname "$HERE")
TAKE=$ISAAC/vm/take.sh
PY_REAL=$(command -v python3) || { echo "skip: no python3"; exit 77; }
T=$(mktemp -d "${TMPDIR:-/tmp}/rg_test_vm_dry_take.XXXXXX") || exit 1
ours() { case "$(ps -p "$1" -o command= 2>/dev/null)" in *"$T"*|*"$TAKE"*) return 0 ;; esac; return 1; }
cleanup() {   # stop what is left of the processes this test started, then remove the temp dir
  local p
  if [ -f "$T/pids" ]; then
    while read -r p; do ours "$p" && kill -KILL "$p" 2>/dev/null; done < "$T/pids"   # ours only
  fi
  rm -rf "$T"
}
trap cleanup EXIT
T=$(cd "$T" && pwd -P) || exit 1
: > "$T/pids"

N=0; FAILS=0
ok() { N=$((N + 1)); echo "ok $N - $1"; }
bad() { N=$((N + 1)); FAILS=$((FAILS + 1)); echo "not ok $N - $1"; printf '%s\n' "${2:-}" | sed 's/^/#   /' | head -n 40; }
expect_rc() { if [ "$RC" -eq "$1" ]; then ok "$2"; else bad "$2 (exit $RC, wanted $1)" "$OUT"; fi; }
expect_in() { case "$OUT" in *"$1"*) ok "$2" ;; *) bad "$2: '$1' missing" "$OUT" ;; esac; }
expect_not_in() { case "$OUT" in *"$1"*) bad "$2: '$1' present" "$OUT" ;; *) ok "$2" ;; esac; }
log_has() { grep -qF -- "$1" "$LOG" && ok "$2" || bad "$2: '$1' not called" "$(cat "$LOG")"; }
log_lacks() { grep -qF -- "$1" "$LOG" && bad "$2: '$1' was called" "$(cat "$LOG")" || ok "$2"; }
tab() { local IFS='	'; printf '%s' "$*"; }   # the arguments joined by tabs, as the fakes log them

# ---------------------------------------------------------------- the host layout and the fakes
mkdir -p "$T/home" "$T/bin" "$T/proc"
TH=$T/home; RGH=$TH/rg; TAKES=$RGH/out/takes; LIVE=$RGH/out/live
mkdir -p "$TAKES" "$LIVE" "$RGH/in" "$RGH/src/src1/sim/isaac"
for f in rg_isaac_run.py rg_isaac_mirror.py rg_isaac_replay.py smoke_g1.py; do : > "$RGH/src/src1/sim/isaac/$f"; done
printf '%s\n' 0123456789abcdef0123456789abcdef01234567 "ref: test" > "$RGH/src/src1/COMMIT"
LOG=$T/calls.log; BIN=$T/bin
cat > "$BIN/fake" <<'EOF'
#!/bin/bash
n=${0##*/}
line=$n; for a in "$@"; do line="$line	$a"; done
printf '%s\n' "$line" >> "$FAKE_LOG"
last=""; for a in "$@"; do last=$a; done
case "$n" in
  docker)
    case "$1" in
      container) [ "${FAKE_STATE:-running}" = running ] && r=true || r=false; echo "$r ${FAKE_OUT_SRC:-}" ;;
      exec)
        shift
        if [ "$1" = -w ]; then shift 2; fi
        shift                                            # the container's name
        case "$1" in
          ./python.sh)                                   # the tool: its /proc entry, then the tool
            mkdir -p "$FAKE_PROC/$$"
            printf 'python3\0%s\0' "${FAKE_CMDLINE:-$2}" > "$FAKE_PROC/$$/cmdline"
            shift 2; exec "$FAKE_PY" "$FAKE_TOOL" "$@" ;;
          bash)                                          # take.sh's kill-if-tool, run for real
            [ "$2 $4" = "-c kill-if-tool" ] || { echo "fake docker: unexpected bash call" >&2; exit 99; }
            grep -qx -- "$5" "$FAKE_PIDS" || { echo "fake docker: $5 was not started by the test" >&2; exit 1; }
            sleep "${FAKE_EXEC_DELAY:-0}"
            exec bash -c "$(printf '%s' "$3" | sed "s#/proc/#$FAKE_PROC/#g")" "$4" "$5" "$6" ;;
          *) exit 99 ;;
        esac ;;
      *) exit 99 ;;
    esac ;;
  ffmpeg)
    in=""; prev=""; mkv=""
    for a in "$@"; do [ "$prev" != -i ] || in=$a; case "$a" in *.mkv) mkv=$a ;; esac; prev=$a; done
    case "$in" in
      /dev/zero)                                         # take.sh's test encode
        [ "${FAKE_ENC_FAIL:-}" != 1 ] || { echo "fake ffmpeg: the encoder cannot open" >&2; exit 1; }
        case " $* " in *" h264_nvenc "*)
          [ "${FAKE_NO_NVENC:-}" != 1 ] || { echo "Unknown encoder 'h264_nvenc'" >&2; exit 1; } ;; esac ;;
      *.fifo)
        echo $$ >> "$FAKE_PIDS"
        [ "${FAKE_FFMPEG_FAIL:-}" != 1 ] || { echo "fake ffmpeg: failing at once" >&2; exit 1; }
        exec cat "$in" > "$mkv" ;;                       # one frame per byte, until end of file
      *.mkv)
        [ -s "$in" ] || { echo "fake ffmpeg: $in holds no frames" >&2; exit 1; }
        if [ -n "${FAKE_REMUX_DELAY:-}" ]; then : > "$FAKE_MARK"; sleep "$FAKE_REMUX_DELAY"; fi
        cp "$in" "$last" ;;
      *) exit 99 ;;
    esac ;;
  ffprobe) [ -s "$last" ] || exit 1; wc -c < "$last" | tr -d ' ' ;;
  setsid)
    [ "${1:-}" != -w ] || shift
    # a session of its own, as util-linux setsid makes it (it forks only for a process group
    # leader, and take.sh's children never lead one)
    exec "$FAKE_PY" -c 'import os, sys; os.setsid(); os.execvp(sys.argv[1], sys.argv[1:])' "$@" ;;
  timeout)
    exec "$FAKE_PY" -c 'import subprocess, sys
try:
    sys.exit(subprocess.run(sys.argv[2:], timeout=float(sys.argv[1])).returncode)
except subprocess.TimeoutExpired:
    sys.exit(124)' "$@" ;;
  df) echo "Filesystem 1024-blocks Used Available Capacity Mounted on"
      echo "/dev/fake 1000000000 1 ${FAKE_DF_KB:-104857600} 1% /" ;;
  *) exit 99 ;;                                          # gcloud, ssh, scp, sudo: never used
esac
exit 0
EOF
chmod +x "$BIN/fake"
for t in docker ffmpeg ffprobe setsid timeout df gcloud ssh scp sudo; do ln -s fake "$BIN/$t"; done
ln -s "$PY_REAL" "$BIN/python3"
cat > "$T/faketool.py" <<'EOF'
"""The fake tool: what take.sh expects of every Isaac tool (tool.pid, meta.json with exit_code,
rgb24 bytes into --video), on this host; FAKE_TOOL_MODE picks a behaviour. Every SIGINT is
counted (meta.json "sigints"); FAKE_LINGER keeps wait_int counting that many s after the first."""
import json, os, signal, sys, time
args = sys.argv[1:]
src = os.environ["FAKE_OUT_SRC"]
host = lambda p: src + p[len("/out"):] if p.startswith("/out/") else p
outdir = host(args[args.index("--outdir") + 1])
video = host(args[args.index("--video") + 1]) if "--video" in args else None
mode = os.environ.get("FAKE_TOOL_MODE", "ok")
rc = int(os.environ.get("FAKE_TOOL_EXIT", "0"))
stop = []
signal.signal(signal.SIGINT, lambda signum, frame: stop.append(signum))
with open(os.environ["FAKE_PIDS"], "a") as f:
    f.write("%d\n" % os.getpid())
with open(os.path.join(outdir, "tool.pid"), "x") as f:
    f.write("%d\n" % os.getpid())

def until_sigint():
    end = time.monotonic() + 120                # a backstop: the test fails instead of hanging
    while not stop and time.monotonic() < end:
        time.sleep(0.05)
    end = time.monotonic() + float(os.environ.get("FAKE_LINGER", "0"))
    while time.monotonic() < end:               # a further SIGINT would be counted
        time.sleep(0.05)
    return 130 if stop else 1

if video and mode != "never_open":
    with open(video, "wb") as fifo:
        fifo.write(b"\x10" * 96)
        if mode == "wait_int":
            rc = until_sigint()
elif mode == "wait_int":
    rc = until_sigint()
if mode != "no_meta":                           # null_exit: the skeleton's exit_code, never set
    with open(os.path.join(outdir, "meta.json"), "w") as f:
        json.dump({"v": 2, "exit_code": None if mode == "null_exit" else rc, "sigints": len(stop)}, f)
if mode == "bad_summary":
    with open(os.path.join(outdir, "summary.json"), "w") as f:
        f.write("[{")
elif "--qnx-ip" in args:
    with open(os.path.join(outdir, "summary.json"), "w") as f:
        json.dump([], f)
sys.exit(rc)
EOF
cat > "$T/pgdrive.py" <<'EOF'
"""Run a command as the leader of its own process group, as tmux runs a foreground job, and send
it signals by plan. argv: OUT PIDS STEP... -- COMMAND...; a step is wait:<glob> (up to 60 s),
sleep:<s>, pg:<SIG> (to the whole group, as a Ctrl-C in the terminal) or pid:<SIG> (to the command
alone). Its PID goes to PIDS; exits with its status (128 + N after signal N); SIGKILL after 120 s."""
import glob, os, signal, subprocess, sys, time
i = sys.argv.index("--")
out, pids, steps, cmd = sys.argv[1], sys.argv[2], sys.argv[3:i], sys.argv[i + 1:]
p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=open(out, "w"), stderr=subprocess.STDOUT,
                     preexec_fn=os.setpgrp)
with open(pids, "a") as f:
    f.write("%d\n" % p.pid)
for step in steps:
    kind, arg = step.split(":", 1)
    if kind == "wait":
        end = time.monotonic() + 60
        while not glob.glob(arg) and time.monotonic() < end and p.poll() is None:
            time.sleep(0.05)
    elif kind == "sleep":
        time.sleep(float(arg))
    elif p.poll() is None:
        sig = getattr(signal, "SIG" + arg)
        try:
            os.killpg(p.pid, sig) if kind == "pg" else p.send_signal(sig)
        except ProcessLookupError:              # it ended just now
            pass
try:
    rc = p.wait(timeout=120)
except subprocess.TimeoutExpired:
    os.killpg(p.pid, signal.SIGKILL)
    rc = p.wait()
sys.exit(128 - rc if rc < 0 else rc)
EOF
TPATH=$BIN:/usr/bin:/bin:/usr/sbin:/sbin
ENVS=(HOME="$TH" PATH="$TPATH" TMPDIR="$T" LC_ALL=C FAKE_LOG="$LOG" FAKE_PIDS="$T/pids"
      FAKE_OUT_SRC="$RGH/out" FAKE_PY="$PY_REAL" FAKE_TOOL="$T/faketool.py" FAKE_PROC="$T/proc")

tk() {   # take.sh in an empty environment plus NAME=VALUE pairs given before --; sets RC and OUT
  local envs=() p i=0
  while [ $# -gt 0 ] && [ "$1" != -- ]; do envs+=("$1"); shift; done
  shift
  : > "$LOG"
  env -i "${ENVS[@]}" ${envs[@]+"${envs[@]}"} /bin/bash "$TAKE" "$@" > "$T/tk.out" 2>&1 < /dev/null &
  p=$!
  echo "$p" >> "$T/pids"
  while kill -0 "$p" 2>/dev/null && [ "$i" -lt 2400 ]; do sleep 0.05; i=$((i + 1)); done
  if kill -0 "$p" 2>/dev/null; then kill -KILL "$p"; echo "take: KILLED by the test after 120 s" >> "$T/tk.out"; fi
  wait "$p"; RC=$?
  OUT=$(cat "$T/tk.out")
}
pg() {   # the same with take.sh leading its own process group (pgdrive.py): NAME=VALUE... -- STEP... -- ARGS
  local envs=()
  while [ $# -gt 0 ] && [ "$1" != -- ]; do envs+=("$1"); shift; done
  shift
  : > "$LOG"
  RC=0
  env -i "${ENVS[@]}" ${envs[@]+"${envs[@]}"} "$PY_REAL" "$T/pgdrive.py" "$T/pg.out" "$T/pids" "$@" || RC=$?
  OUT=$(cat "$T/pg.out")
}
dir_of() { printf '%s\n' "$OUT" | sed -n 's/^take: take \([^:]*\): .*/\1/p' | head -n 1; }
forwardings() { grep -c "^$(tab docker exec isaac-sim bash -c)" "$LOG"; }   # docker exec calls of kill-if-tool
sigints_of() { "$PY_REAL" -c 'import json, sys; print(json.load(open(sys.argv[1]))["sigints"])' "$TAKES/$1/meta.json" 2>/dev/null; }
NL='
'

# ---------------------------------------------------------------- dry runs
tk -- --tier l1 --name t1 --src src1 --dry-run
expect_rc 0 "take --dry-run, no optional argument and no TOOL_ARGS"
D=$(dir_of)
case "$D" in [0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]T[0-9][0-9][0-9][0-9][0-9][0-9]Z_l1_t1) ok "the take directory is <UTC>_l1_t1 ($D)" ;; *) bad "take directory '$D'" "$OUT" ;; esac
TD=$TAKES/$D
expect_in "+ mkdir $TD$NL" "the take directory (printed)"
expect_in "+ mkfifo -m 0666 $TD/live.fifo$NL" "the FIFO, mode 0666"
expect_in "+ setsid -w nice -n 10 ffmpeg -nostdin -nostats -y -f rawvideo -pix_fmt rgb24 -s 1280x720 -r 25 -i $TD/live.fifo -map 0 -c:v h264_nvenc -preset p5 -cq 20 -pix_fmt yuv420p $TD/live.mkv -map 0 -vf fps=1 -update 1 -q:v 4 $LIVE/preview.jpg 2> $TD/ffmpeg.log &" "ffmpeg on the FIFO: nvenc, 25 frame slots per s, the preview"
expect_in "+ setsid -w docker exec -w /isaac-sim isaac-sim ./python.sh /work/src1/sim/isaac/rg_isaac_run.py --outdir /out/takes/$D --video /out/takes/$D/live.fifo --res 1280 720$NL" "the runner with the take's own --outdir, --video and --res"
FF_AT=$(printf '%s\n' "$OUT" | grep -n '^+ setsid -w nice' | cut -d: -f1)
TOOL_AT=$(printf '%s\n' "$OUT" | grep -n '^+ setsid -w docker exec' | cut -d: -f1)
[ -n "$FF_AT" ] && [ -n "$TOOL_AT" ] && [ "$FF_AT" -lt "$TOOL_AT" ] && ok "ffmpeg starts before the tool" || bad "order" "$OUT"
expect_in "+ setsid -w timeout 10 bash -c ': > \"\$1\"' fifo-eof $TD/live.fifo   (only while ffmpeg still runs)" "the FIFO's end of file, in a session of its own"
expect_in "+ setsid -w ffmpeg -nostdin -hide_banner -loglevel error -i $TD/live.mkv -c copy -movflags +faststart $TD/live.mp4" "the remux to mp4, in a session of its own"
expect_in "+ setsid -w ffprobe -v error -select_streams v:0 -count_packets" "the frame count"
expect_in "+ rm -f $TD/live.fifo" "the FIFO is removed afterwards"
expect_in "sys.exit(3)' $TD/meta.json" "meta.json is checked for the tool's exit code"
expect_in "$TD/summary.json   (when it exists)" "the runner's summary.json is checked"
expect_in "DRY RUN OK" "the dry run says so"
[ -z "$(ls -A "$TAKES")" ] && ok "the dry run creates nothing" || bad "created" "$(ls -A "$TAKES")"
OUT=$(cat "$LOG")
expect_in "$(tab ffmpeg -nostdin -hide_banner -loglevel error -f rawvideo -pix_fmt rgb24 -s 1280x720 -r 25 -i /dev/zero -frames:v 5 -c:v h264_nvenc -preset p5 -cq 20 -pix_fmt yuv420p -f null -)" "the test encode runs, with the take's own codec options"
expect_not_in "$(tab docker exec)" "the dry run runs no tool"
expect_not_in "$(tab setsid)" "the dry run starts nothing"

tk -- --tier f1 --name r1 --src src1 --dry-run -- /in/set1/sim5_none.csv --source evidence
expect_rc 0 "take --dry-run f1 with TOOL_ARGS"
D=$(dir_of); TD=$TAKES/$D
expect_in "-s 1920x1080 -r 25 -i $TD/render.fifo -map 0 -c:v libx264 -preset slow -crf 18 -pix_fmt yuv420p $TD/render.mkv 2> " "f1: render.fifo, 1920x1080, libx264 slow, no preview"
expect_in "./python.sh /work/src1/sim/isaac/rg_isaac_replay.py --outdir /out/takes/$D --video /out/takes/$D/render.fifo --res 1920 1080 /in/set1/sim5_none.csv --source evidence$NL" "the replay with its inputs"
log_has "$(tab -s 1920x1080 -r 25 -i /dev/zero -frames:v 5 -c:v libx264 -preset slow -crf 18)" "f1's test encode uses its own codec and size"
tk -- --tier l0 --name m1 --src src1 --codec x264 --dry-run -- --source l0
expect_rc 0 "take --dry-run l0 --codec x264"
expect_in "-c:v libx264 -preset veryfast -crf 18 -pix_fmt yuv420p" "x264 for a live take"
expect_in "/sim/isaac/rg_isaac_mirror.py " "l0 runs the mirror"
expect_in "-vf fps=1 -update 1 -q:v 4 $LIVE/preview.jpg" "a live take refreshes the preview"
tk -- --tier l1s --name s1 --src src1 --res 1920 1080 --dry-run -- --source l1-physx
expect_rc 0 "take --dry-run l1s --res 1920 1080"
expect_in "/sim/isaac/rg_isaac_mirror.py " "l1s runs the mirror"
expect_in "-s 1920x1080 " "--res sets ffmpeg's -s"
expect_in " --res 1920 1080 --source l1-physx$NL" "--res is passed to the tool"
tk -- --tier smoke --name g1 --src src1 --dry-run -- --renderer RaytracedLighting
expect_rc 0 "take --dry-run smoke"
expect_not_in "mkfifo" "smoke has no FIFO"
expect_not_in "ffmpeg" "smoke has no ffmpeg"
expect_in "./python.sh /work/src1/sim/isaac/smoke_g1.py --outdir /out/takes/" "smoke runs smoke_g1.py"
expect_in " --renderer RaytracedLighting$NL" "smoke gets no --video and no --res"
log_lacks "ffmpeg" "a take without a video has no test encode"
tk -- --tier l1 --name nv1 --src src1 --no-video --dry-run -- --render-every 0
expect_rc 0 "take --dry-run --no-video with --render-every 0"
expect_not_in "mkfifo" "--no-video: no FIFO"
expect_not_in "--video" "--no-video: no --video"
expect_in " --res 1280 720 --render-every 0$NL" "--no-video still passes --res"

# ---------------------------------------------------------------- refusals
for args in "--outdir /out/x" "--out=/out/x" "--video /tmp/f" "--res 1 2" "--vid /tmp/f" "--re 1" \
            "--render-every 0" "--world 2d" "--render-every=0"; do
  tk -- --tier l1 --name u1 --src src1 --dry-run -- $args
  expect_rc 2 "TOOL_ARGS $args refused"
done
tk -- --tier f1 --name u1 --src src1 --dry-run -- /in/a.csv --source evidence --contact-sheet
expect_rc 2 "--contact-sheet needs --no-video"
for args in "--tier l2 --name u1 --src src1" "--tier l1 --name 'a b' --src src1" "--tier l1 --name u1" \
            "--tier l1 --name u1 --src .." "--tier l1 --name u1 --src a/b" "--tier f1 --name u1 --src src1 --codec x264" \
            "--tier smoke --name u1 --src src1 --res 1280 720" "--tier l1 --name u1 --src src1 --res 1281 720" \
            "--tier l1 --name u1 --src src1 --res 0720 1280" "--tier l1 --name u1 --src src1 --codec h265" \
            "--tier l1 --name u1 --src src1 --no-video --codec x264" "--tier l1 --name u1 --src src1 --min-free-gb x" \
            "--tier l1 --name u1 --src src1 --bogus" "--tier l1 --name u1 --src src1 extra" "--stop x --tier l1"; do
  eval "tk -- $args --dry-run"
  expect_rc 2 "usage error: $args"
done
tk -- --tier l1 --name u1 --src nosuch --dry-run
expect_rc 9 "a source directory that is not there is refused (exit 9)"
tk FAKE_STATE=exited -- --tier l1 --name u1 --src src1 --dry-run
expect_rc 9 "a container that is not running is refused (exit 9)"
tk FAKE_OUT_SRC=/elsewhere/out -- --tier l1 --name u1 --src src1 --dry-run
expect_rc 9 "a container that mounts another ~/rg/out is refused (exit 9)"
tk FAKE_DF_KB=1000 -- --tier l1 --name u1 --src src1 --dry-run
expect_rc 9 "too little free disk is refused (exit 9)"
expect_in "--min-free-gb 20" "the disk refusal names the limit"
tk FAKE_DF_KB=1000 -- --tier l1 --name u1 --src src1 --min-free-gb 0 --dry-run
expect_rc 0 "--min-free-gb 0 accepts any free space"
tk FAKE_NO_NVENC=1 -- --tier l1 --name u1 --src src1 --dry-run
expect_rc 9 "an nvenc that does not encode here is refused (exit 9)"
expect_in "use --codec x264" "the refusal names the fallback"
expect_in "Unknown encoder 'h264_nvenc'" "the refusal shows ffmpeg's message"
tk FAKE_NO_NVENC=1 -- --tier l1 --name u1 --src src1 --codec x264 --dry-run
expect_rc 0 "--codec x264 needs no nvenc"
tk FAKE_ENC_FAIL=1 -- --tier f1 --name u1 --src src1 --dry-run -- /in/a.csv --source evidence
expect_rc 9 "the offline codec is test-encoded too (exit 9)"
tk FAKE_ENC_FAIL=1 -- --tier l1 --name u1 --src src1 --no-video --dry-run
expect_rc 0 "--no-video has no test encode"
for s in $("$PY_REAL" -c 'import time
for i in range(-1, 40): print(time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(time.time() + i)))'); do
  mkdir -p "$TAKES/${s}_l1_dup"
done
tk -- --tier l1 --name dup --src src1 --dry-run
expect_rc 9 "an existing take directory is refused (exit 9)"
rm -rf "$TAKES"/*_l1_dup
mv "$TAKES" "$TAKES.away"
tk -- --tier l1 --name u1 --src src1 --dry-run
expect_rc 9 "a missing ~/rg/out/takes is refused (exit 9)"
mv "$TAKES.away" "$TAKES"

# ---------------------------------------------------------------- --stop
"$PY_REAL" -c 'import signal, sys, time
signal.signal(signal.SIGINT, lambda *a: sys.exit(0))
time.sleep(30)' "$T/sleeper" &
SLEEPER=$!
echo "$SLEEPER" >> "$T/pids"
SD=20261205T101500Z_l0_mirror1
mkdir -p "$TAKES/$SD" "$T/proc/$SLEEPER"
echo "$SLEEPER" > "$TAKES/$SD/tool.pid"
sleeper_is() { printf 'python3\0%s\0--outdir\0/out/takes/%s\0' "$1" "$SD" > "$T/proc/$SLEEPER/cmdline"; }
sleeper_is /work/src1/sim/isaac/rg_isaac_mirror.py
tk -- --stop "$SD" --dry-run
expect_rc 0 "--stop --dry-run"
expect_in "+ setsid -w docker exec isaac-sim bash -c '" "the forwarding's docker exec, in a session of its own (printed)"
expect_in "' kill-if-tool $SLEEPER rg_isaac_mirror.py$NL" "it names the PID in tool.pid and the take's tool"
OUT=$(cat "$LOG")
expect_not_in "docker" "the dry run runs nothing in the container"
sleeper_is /work/src1/sim/isaac/rg_isaac_run.py
tk -- --stop "$TAKES/$SD/"
expect_rc 9 "--stop refuses a PID whose cmdline is not the take's tool (checked in the container)"
expect_in "is not rg_isaac_mirror.py (cmdline: python3 /work/src1/sim/isaac/rg_isaac_run.py " "the check in the container shows the cmdline it found"
kill -0 "$SLEEPER" 2>/dev/null && ok "that process was not signalled" || bad "the process was signalled"
sleeper_is /work/src1/sim/isaac/rg_isaac_mirror.py
tk -- --stop "$TAKES/$SD/"
expect_rc 0 "--stop sends SIGINT to the tool"
log_has "$(tab docker exec isaac-sim bash -c)" "the SIGINT went through one docker exec"
for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do kill -0 "$SLEEPER" 2>/dev/null || break; sleep 0.1; done
kill -0 "$SLEEPER" 2>/dev/null && bad "the tool did not get SIGINT" || ok "the tool got SIGINT and ended"
wait "$SLEEPER" 2>/dev/null
rm -rf "$T/proc/$SLEEPER"
tk -- --stop "$SD"
expect_rc 9 "--stop of a PID that has ended (no /proc entry): exit 9"
rm "$TAKES/$SD/tool.pid"
tk -- --stop "$SD"
expect_rc 9 "--stop without tool.pid is refused (exit 9)"
tk -- --stop 20261205T101500Z_l0_nosuch
expect_rc 9 "--stop of a missing take directory (exit 9)"
tk -- --stop not_a_take_dir
expect_rc 2 "--stop of a malformed name (exit 2)"
rm -rf "$TAKES/$SD"

# ---------------------------------------------------------------- real runs against the fakes
take_dir() { (cd "$TAKES" && ls -d *_"$1" 2>/dev/null | head -n 1); }
tk FAKE_TOOL_MODE=ok -- --tier l1 --name ok1 --src src1 -- --qnx-ip 127.0.0.1
expect_rc 0 "a take that ends 0 with its outputs"
expect_in "tool exit 0 (meta.json); output checks: ok" "the summary line"
D=$(take_dir l1_ok1); TD=$TAKES/$D
[ -s "$TD/live.mkv" ] && [ -s "$TD/live.mp4" ] && [ -f "$TD/ffmpeg.log" ] && [ -f "$TD/meta.json" ] \
  && ok "live.mkv, live.mp4, ffmpeg.log and meta.json are there" || bad "take files" "$(ls -l "$TD")"
[ ! -e "$TD/live.fifo" ] && ok "the FIFO is removed" || bad "the FIFO is left"
expect_in "video: $TD/live.mp4, 96 frames (ffmpeg exit 0)" "the frame count is reported"
log_has "$(tab setsid -w nice -n 10 ffmpeg -nostdin)" "ffmpeg runs in its own session, niced"
log_has "$(tab docker exec -w /isaac-sim isaac-sim ./python.sh /work/src1/sim/isaac/rg_isaac_run.py --outdir "/out/takes/$D" --video "/out/takes/$D/live.fifo" --res 1280 720 --qnx-ip 127.0.0.1)" "docker exec of the runner"
log_has "$(tab setsid -w ffmpeg -nostdin -hide_banner -loglevel error -i "$TD/live.mkv" -c copy -movflags +faststart "$TD/live.mp4")" "the remux, in its own session"
tk FAKE_TOOL_MODE=ok FAKE_TOOL_EXIT=5 -- --tier l0 --name rc5 --src src1 -- --source l0
expect_rc 5 "the tool's exit code from meta.json"
tk FAKE_TOOL_MODE=null_exit -- --tier l0 --name null0 --src src1 -- --source l0
expect_rc 12 "meta.json with a null exit_code and docker exec 0 gives exit 12, never 0"
expect_in "output checks: meta.json-has-no-exit_code" "the output check names it"
tk FAKE_TOOL_MODE=null_exit FAKE_TOOL_EXIT=7 -- --tier l0 --name null7 --src src1 -- --source l0
expect_rc 7 "meta.json without an exit code: docker exec's status when it is not 0"
tk FAKE_TOOL_MODE=never_open -- --tier l0 --name nofifo --src src1 -- --source l0
expect_rc 12 "a tool that ended 0 without frames gives exit 12"
expect_in "no frames (ffmpeg exit 0)" "ffmpeg ended on end of file, not by a signal"
log_has "$(tab timeout 10 bash -c ': > "$1"' fifo-eof)" "the FIFO was opened for writing once to end ffmpeg's wait"
D=$(take_dir l0_nofifo)
[ -n "$D" ] && [ ! -e "$TAKES/$D/live.fifo" ] && ok "ffmpeg was unblocked and the FIFO removed" || bad "the FIFO" "$(ls -l "$TAKES/$D")"
tk FAKE_TOOL_MODE=no_meta -- --tier l0 --name nometa --src src1 -- --source l0
expect_rc 12 "a tool that ended 0 without meta.json gives exit 12"
expect_in "docker exec; meta.json has none" "the exit code came from docker exec"
tk FAKE_TOOL_MODE=no_meta FAKE_TOOL_EXIT=3 -- --tier l0 --name exec3 --src src1 -- --source l0
expect_rc 3 "without meta.json, docker exec's status"
tk FAKE_TOOL_MODE=bad_summary -- --tier l1 --name badsum --src src1 -- --qnx-ip 127.0.0.1
expect_rc 12 "an unreadable summary.json gives exit 12"
tk FAKE_TOOL_MODE=ok -- --tier smoke --name sm1 --src src1 -- --renderer RaytracedLighting
expect_rc 0 "a smoke take"
log_lacks "$(tab setsid -w nice)" "smoke starts no ffmpeg"
log_has "$(tab ./python.sh /work/src1/sim/isaac/smoke_g1.py --outdir)" "docker exec of smoke_g1.py"
tk FAKE_TOOL_MODE=ok -- --tier f1 --name rep1 --src src1 -- /in/set1/sim5_none.csv --source evidence
expect_rc 0 "an f1 take"
D=$(take_dir f1_rep1)
[ -s "$TAKES/$D/render.mp4" ] && ok "render.mp4 is there" || bad "render.mp4" "$(ls -l "$TAKES/$D")"
tk FAKE_FFMPEG_FAIL=1 -- --tier l1 --name fffail --src src1 -- --qnx-ip 127.0.0.1
expect_rc 9 "an ffmpeg that ends at once stops the take before the tool (exit 9)"
log_lacks "./python.sh" "the tool never started"
D=$(take_dir l1_fffail)
[ -n "$D" ] && [ ! -e "$TAKES/$D/live.fifo" ] && ok "its FIFO is removed" || bad "the FIFO" "$(ls -l "$TAKES/$D")"

# ---------------------------------------------------------------- signals
# a SIGTERM to take.sh reaches the tool as SIGINT, once; the take ends with the tool's code
pg FAKE_TOOL_MODE=wait_int -- "wait:$TAKES/*_l0_sig1/tool.pid" pid:TERM -- \
  /bin/bash "$TAKE" --tier l0 --name sig1 --src src1 -- --source l0
expect_rc 130 "SIGTERM to take.sh: the tool ends on SIGINT and its exit code is take.sh's"
expect_in "SIGTERM: SIGINT to the tool" "take.sh says it forwards the signal"
log_has "$(tab docker exec isaac-sim bash -c)" "the SIGINT went through docker exec"
D=$(take_dir l0_sig1)
[ -s "$TAKES/$D/live.mp4" ] && [ ! -e "$TAKES/$D/live.fifo" ] && ok "the video is finished and the FIFO removed" \
  || bad "after the signal" "$(ls -l "$TAKES/$D")"
# without a video nothing else holds take.sh back: it must wait for the tool past the signal
pg FAKE_TOOL_MODE=wait_int FAKE_LINGER=1 -- "wait:$TAKES/*_l1_nvsig/tool.pid" pid:TERM -- \
  /bin/bash "$TAKE" --tier l1 --name nvsig --src src1 --no-video -- --qnx-ip 127.0.0.1
expect_rc 130 "SIGTERM during a take without a video: take.sh still waits for the tool's own end"
expect_in "tool exit 130 (meta.json); output checks: ok" "the exit code comes from meta.json, written at the tool's end"
# TERM, then HUP while the forwarding's docker exec still runs: still exactly one SIGINT
pg FAKE_TOOL_MODE=wait_int FAKE_LINGER=2 FAKE_EXEC_DELAY=1 -- "wait:$TAKES/*_l0_dbl/tool.pid" pid:TERM sleep:0.3 pid:HUP -- \
  /bin/bash "$TAKE" --tier l0 --name dbl --src src1 -- --source l0
expect_rc 130 "TERM, then HUP during the forwarding: the take ends with the tool's code"
expect_in ": the SIGINT to the tool is sent or under way" "the other signal only gets a note (either may come first under load)"
[ "$(forwardings)" = 1 ] && ok "one forwarding (one docker exec of kill-if-tool)" || bad "forwardings: $(forwardings)" "$(cat "$LOG")"
D=$(take_dir l0_dbl)
[ "$(sigints_of "$D")" = 1 ] && ok "the tool saw exactly one SIGINT" || bad "SIGINTs the tool saw: $(sigints_of "$D")" "$OUT"
# Ctrl-C twice in the terminal (SIGINT to take.sh's whole process group): ffmpeg, the tool and
# the forwarding's docker exec run in sessions of their own, so only take.sh gets them
pg FAKE_TOOL_MODE=wait_int FAKE_LINGER=2 FAKE_EXEC_DELAY=1 -- "wait:$TAKES/*_l0_cc2/tool.pid" pg:INT sleep:0.3 pg:INT -- \
  /bin/bash "$TAKE" --tier l0 --name cc2 --src src1 -- --source l0
expect_rc 130 "Ctrl-C twice: the take ends with the tool's code"
expect_in "SIGINT: SIGINT to the tool" "the first Ctrl-C is forwarded"
expect_in "SIGINT: the SIGINT to the tool is sent or under way" "the second only gets a note"
expect_not_in "was not signalled and goes on" "the forwarding is not cut short"
expect_not_in "docker exec failed" "the forwarding's docker exec is not cut short"
[ "$(forwardings)" = 1 ] && ok "one forwarding for two Ctrl-C" || bad "forwardings: $(forwardings)" "$(cat "$LOG")"
D=$(take_dir l0_cc2)
[ "$(sigints_of "$D")" = 1 ] && ok "the tool saw exactly one SIGINT" || bad "SIGINTs the tool saw: $(sigints_of "$D")" "$OUT"
expect_in "video: $TAKES/$D/live.mp4, 96 frames (ffmpeg exit 0)" "ffmpeg was not hit: the video is whole"
# Ctrl-C while the video is remuxed: the remux runs in its own session and finishes
pg FAKE_TOOL_MODE=ok FAKE_REMUX_DELAY=2 "FAKE_MARK=$T/remux.started" -- "wait:$T/remux.started" pg:INT -- \
  /bin/bash "$TAKE" --tier l1 --name ccr --src src1 -- --qnx-ip 127.0.0.1
expect_rc 0 "Ctrl-C during the remux: the take still ends with the tool's code"
expect_in "signal noted: finishing the take first" "take.sh notes the signal"
D=$(take_dir l1_ccr)
expect_in "video: $TAKES/$D/live.mp4, 96 frames (ffmpeg exit 0)" "the remux finished"

LEFT=""
while read -r p; do ours "$p" && LEFT="$LEFT $p"; done < "$T/pids"
[ -z "$LEFT" ] && ok "no process the test started is left" || bad "processes left:$LEFT"
echo "1..$N"
if [ "$FAILS" -ne 0 ]; then echo "FAILED: $FAILS of $N"; exit 1; fi
echo "PASS: $N checks"
exit 0
