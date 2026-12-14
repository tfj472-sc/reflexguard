#!/bin/bash
# One take on rg-isaac (run ON the VM's host, as the login user, under tmux).
#   1. checks: the tool in ~/rg/src/<src>; the take directory free; the container runs and mounts
#      this ~/rg/out at /out; free disk (df on ~/rg/out; --min-free-gb, default 20); with a video,
#      a five-frame test encode with the take's own codec options (ffmpeg ... -f null -, which
#      writes nothing), so an encoder that does not work here (e.g. NVENC) stops the take now;
#   2. the take directory ~/rg/out/takes/<UTC>_<tier>_<name>/ (rgisaac/wire.py take_dir_name);
#   3. unless --no-video (smoke never has one): the FIFO (mkfifo -m 0666): live.fifo for l1, l0
#      and l1s, render.fifo for f1 (wire.LIVE_VIDEO, wire.OFFLINE_VIDEO);
#   4. ffmpeg on the FIFO, started BEFORE the tool, with nice -n 10, its PID kept:
#        ffmpeg -nostdin -nostats -y -f rawvideo -pix_fmt rgb24 -s <W>x<H> -r 25 -i <fifo>
#          -map 0 <codec> -pix_fmt yuv420p <name>.mkv
#      for l1, l0 and l1s also -map 0 -vf fps=1 -update 1 -q:v 4 ~/rg/out/live/preview.jpg (the
#      directory the near-live view serves; -y lets it replace the last take's still);
#      ffmpeg.log next to the video. -r 25 is right for every tool and every --render-every:
#      each video has 25 frame slots per s of sim time (wire.VIDEO_RATE, wire.FRAME_TICKS);
#   5. the tool inside the container, with the take's own --outdir, --video and --res:
#        docker exec -w /isaac-sim isaac-sim ./python.sh /work/<src>/sim/isaac/<tool>
#          --outdir /out/takes/<dir> [--video /out/takes/<dir>/<fifo>] [--res W H] TOOL_ARGS...
#      (smoke_g1.py takes no --res). TOOL_ARGS may not contain --outdir, --out, --video or --res,
#      nor an abbreviation of them (exit 2: take.sh sets them). Replay inputs are given as
#      /in/<name>/<file> (vm/push_src.sh --inputs). INT, TERM and HUP are trapped while the tool
#      runs and forwarded to it once, as SIGINT (docker exec itself proxies no signal): one
#      docker exec runs, inside the container,
#        bash -c '<KILL_IF_TOOL below>' kill-if-tool <the PID in <dir>/tool.pid> <tool>
#      which sends SIGINT only when /proc/<pid>/cmdline there names /sim/isaac/<tool>, else exits
#      9. A signal that comes while this is under way only prints a note. Then take.sh waits for
#      the tool;
#   6. afterwards (INT, TERM and HUP only print a note now): if ffmpeg still runs, the FIFO is
#      opened for writing once and closed (ffmpeg sees end of file even when the tool never
#      opened it), then ffmpeg is waited for (SIGTERM by its PID after 30 s); the .mkv is remuxed:
#      ffmpeg -i X.mkv -c copy -movflags +faststart X.mp4, and ffprobe counts the mp4's frames;
#      the FIFO is removed (the FIFO this script made in this take directory, nothing else);
#      meta.json (and summary.json for l1, when the runner wrote one) checked with
#        python3 -c 'import json,sys; json.load(open(sys.argv[1]))' FILE
#      and meta.json must hold the tool's exit code ("exit_code": an integer, 0..255).
# ffmpeg, the tool's docker exec, the forwarding's docker exec and the commands of step 6 run in
# sessions of their own (setsid -w), so a Ctrl-C in tmux reaches only take.sh, which handles it as
# above, and never cuts them short.
#
#   sim/isaac/vm/take.sh --tier l1|l0|l1s|f1|smoke --name NAME --src SRC [--res W H]
#                        [--codec nvenc|x264] [--no-video] [--min-free-gb N] [--dry-run]
#                        [-- TOOL_ARGS...]
#   sim/isaac/vm/take.sh --stop TAKE_DIR [--dry-run]
#                        SIGINT to the tool of that take (e.g. the long-lived mirror), as above
#   --tier     l1 rg_isaac_run.py, l0 and l1s rg_isaac_mirror.py (l1s: the runner's --state-udp
#              stream, --source l1-physx or l1-legacy in TOOL_ARGS), f1 rg_isaac_replay.py,
#              smoke smoke_g1.py
#   --name     [A-Za-z0-9_-]{1,40}
#   --src      the source directory under ~/rg/src that vm/push_src.sh printed
#   --res      W H of the video (default 1280 720; f1 1920 1080), passed to the tool as --res
#   --codec    live (l1, l0, l1s): nvenc = h264_nvenc -preset p5 -cq 20 (default), x264 =
#              libx264 -preset veryfast -crf 18; f1 always libx264 -preset slow -crf 18
#   --no-video no FIFO and no ffmpeg; the tool still renders and grabs on its render ticks and
#              discards the frames, so a control-loop take carries the same load (only the
#              runner's --render-every 0 turns the camera off; it needs --no-video, as do
#              --world 2d and the replay's --contact-sheet)
#   --dry-run  the checks of step 1 run (read-only; the test encode writes nothing); every
#              command that would create, start or signal something is printed, none is run
#              (--stop: the docker exec above is printed, nothing runs in the container)
#   TAKE_DIR   the take directory's name (or a path ending in it) under ~/rg/out/takes
#
# Environment: RG_HOME (default ~/rg; the same as vm/container.sh's), RG_CONTAINER (default
# isaac-sim), PY (python3: reads rgisaac/wire.py and checks the JSON files).
# Exit codes: the tool's exit code as recorded in <dir>/meta.json "exit_code". When meta.json has
# none (missing, unreadable, or still null: the tool never finished its exit path), docker exec's
# own status if that is not 0 (python.sh may not pass the tool's code through), else 12. 12 also
# when the tool ended 0 but ffmpeg, the remux, the video's frame count or a JSON check failed;
# 2 usage; 9 setup (disk, the test encode, FIFO, take directory exists, source, container;
# --stop: no such tool process); 1 --stop: docker exec failed; 128 + N when signal N came before
# the tool started.
# The dry run works under macOS /bin/bash 3.2 (tests/test_vm_dry_take.sh), also without TOOL_ARGS
# (an array that may be empty is expanded as ${a[@]+"${a[@]}"} under set -u).
set -u
usage() { sed -n '2,/^set -u/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; }
say() { echo "take: $*"; }
die() { local rc=$1; shift; echo "take: $*" >&2; exit "$rc"; }
fmt() {   # a command line as one would type it (single quotes where needed)
  local a out=""
  for a in "$@"; do
    case "$a" in ''|*[!A-Za-z0-9_./:=@%+,^-]*) a="'$(printf '%s' "$a" | sed "s/'/'\\\\''/g")'" ;; esac
    out="$out${out:+ }$a"
  done
  printf '%s' "$out"
}
show() { echo "+ $(fmt "$@")"; }
act() { show "$@"; [ "$DRY" = 1 ] || "$@"; }   # print; run unless this is a dry run

TIER=""; NAME=""; SRC=""; W=""; H=""; CODEC=""; VIDEO=1; MIN_GB=20; DRY=0; STOP=""
TAKE_OPTS=""; TOOL_ARGS=(); VCODEC=()
need() { [ "$1" -ge 2 ] || die 2 "$2 needs a value (see --help)"; }
while [ $# -gt 0 ]; do
  case "$1" in
    --tier) need $# "$1"; TIER=$2; TAKE_OPTS=1; shift ;;
    --name) need $# "$1"; NAME=$2; TAKE_OPTS=1; shift ;;
    --src) need $# "$1"; SRC=$2; TAKE_OPTS=1; shift ;;
    --res) [ $# -ge 3 ] || die 2 "--res needs W H"; W=$2; H=$3; TAKE_OPTS=1; shift 2 ;;
    --codec) need $# "$1"; CODEC=$2; TAKE_OPTS=1; shift ;;
    --no-video) VIDEO=0; TAKE_OPTS=1 ;;
    --min-free-gb) need $# "$1"; MIN_GB=$2; TAKE_OPTS=1; shift ;;
    --dry-run) DRY=1 ;;
    --stop) need $# "$1"; STOP=$2; shift ;;
    --) shift; TOOL_ARGS=("$@"); TAKE_OPTS=1; break ;;
    -h|--help) usage; exit 0 ;;
    *) die 2 "unknown argument '$1' (the tool's arguments go after --; see --help)" ;;
  esac
  shift
done

case "${HOME:-}" in /*) ;; *) die 2 "HOME must be an absolute path" ;; esac
RGH=${RG_HOME:-$HOME/rg}
for p in "$HOME" "$RGH"; do
  case "$p" in /*) ;; *) die 2 "$p: RG_HOME must be an absolute path" ;; esac
  case "$p" in *[!A-Za-z0-9_./-]*) die 2 "$p: only [A-Za-z0-9_./-] are accepted in paths here" ;; esac
done
if [ -n "$STOP" ]; then
  [ -z "$TAKE_OPTS" ] || die 2 "--stop takes only TAKE_DIR and --dry-run"
  STOP=${STOP%/}; set -- --stop "${STOP##*/}"
else
  [ -n "$TIER" ] && [ -n "$NAME" ] && [ -n "$SRC" ] || die 2 "--tier, --name and --src are needed (see --help)"
  set -- --take "$TIER" "$NAME"
fi

# values from rgisaac/wire.py (shell assignments, quoted by shlex.quote)
ISAAC_DIR=$(cd "$(dirname "$0")/.." && pwd) || exit 2
PY=${PY:-python3}
WIRE=$("$PY" -c 'import shlex, sys; sys.path.insert(0, sys.argv[1]); from rgisaac import wire as w
if sys.argv[2] == "--stop":
    m = w.TAKE_DIR_RE.match(sys.argv[3])
    if not m:
        sys.exit("take: %r is not a take directory name (%s)" % (sys.argv[3], w.TAKE_DIR_RE.pattern))
    tier, d = m.group(1), sys.argv[3]
else:
    tier = sys.argv[3]
    try:
        d = w.take_dir_name(tier, sys.argv[4])
    except ValueError as e:
        sys.exit("take: %s" % e)
video = w.OFFLINE_VIDEO if tier == "f1" else w.LIVE_VIDEO
hw = w.OFFLINE_RES_HW if tier == "f1" else w.LIVE_RES_HW
for k, v in (("TIER", tier), ("DIR", d), ("TAKES", w.VM_TAKES_ROOT), ("OUT", w.VM_OUT_ROOT),
             ("LIVE", w.VM_LIVE_DIR), ("SRCROOT", w.VM_SRC_ROOT), ("CT_TAKES", w.CONTAINER_TAKES_ROOT),
             ("CT_SRC", w.CONTAINER_SRC_ROOT), ("CT_OUT", w.CONTAINER_OUT_ROOT),
             ("WORKDIR", w.CONTAINER_WORKDIR), ("DEF_C", w.CONTAINER_NAME), ("FIFO", video["fifo"]),
             ("MKV", video["mkv"]), ("MP4", video["mp4"]), ("PREVIEW", w.FILE_PREVIEW),
             ("FFLOG", w.FILE_FFMPEG_LOG), ("RATE", w.VIDEO_RATE), ("PIDFILE", w.FILE_TOOL_PID),
             ("META", w.FILE_META), ("SUMMARY", w.FILE_SUMMARY), ("COMMITFILE", w.SOURCE_COMMIT_FILE),
             ("DEF_W", hw[1]), ("DEF_H", hw[0])):
    print("%s=%s" % (k, shlex.quote(str(v))))' "$ISAAC_DIR" "$@") || exit 2
eval "$WIRE"
C=${RG_CONTAINER:-$DEF_C}
case "$C" in ''|-*|*[!A-Za-z0-9_.-]*) die 2 "RG_CONTAINER may use [A-Za-z0-9_.-] only" ;; esac
case "$TIER" in
  l1) TOOL=rg_isaac_run.py ;;
  l0|l1s) TOOL=rg_isaac_mirror.py ;;
  f1) TOOL=rg_isaac_replay.py ;;
  smoke) TOOL=smoke_g1.py ;;
esac
host_path() {   # a wire.py path (~/rg/..., ~/...) on this host
  case "$1" in
    "~/rg"|"~/rg/"*) printf '%s\n' "$RGH${1#"~/rg"}" ;;
    "~/"*) printf '%s\n' "$HOME/${1#"~/"}" ;;
    *) printf '%s\n' "$1" ;;
  esac
}
TAKES_HOST=$(host_path "$TAKES"); OUT_HOST=$(host_path "$OUT"); LIVE_HOST=$(host_path "$LIVE")
TAKE_HOST=$TAKES_HOST/$DIR; CT_TAKE=$CT_TAKES/$DIR

# Runs inside the container as bash -c "$KILL_IF_TOOL" kill-if-tool <pid> <tool>: the check and the
# SIGINT in one process there, so the PID cannot change in between (bash's own kill: the image may
# have no /bin/kill).
# G1 check: the cmdline of the PID in tool.pid names /work/<src>/sim/isaac/<tool>, the image has
# bash and tr, and the SIGINT reaches the tool as KeyboardInterrupt (Kit may replace Python's handlers)
KILL_IF_TOOL='c=$(tr "\0" " " < "/proc/$1/cmdline" 2> /dev/null)
case "$c" in
  *"/sim/isaac/$2"*) kill -INT "$1" ;;
  *) echo "take: PID $1 in the container is not $2 (cmdline: ${c:-none}): not signalled"; exit 9 ;;
esac'
SENT=0; FWD=0
send_int() {   # SIGINT to the tool of take directory $1, waiting up to $2 s for its tool.pid;
               # returns 0 sent (dry run: printed), 9 no such tool process, 1 docker exec failed
  local pid n=0 rc
  while :; do
    pid=""; { read -r pid < "$1/$PIDFILE"; } 2> /dev/null    # a builtin: no child to interrupt
    case "$pid" in ''|*[!0-9]*) ;; *) break ;; esac
    [ "$n" -lt "$2" ] || { say "no PID in $1/$PIDFILE"; return 9; }
    n=$((n + 1)); sleep 1
  done
  act setsid -w docker exec "$C" bash -c "$KILL_IF_TOOL" kill-if-tool "$pid" "$TOOL"; rc=$?
  case "$rc" in
    0) [ "$DRY" = 1 ] || SENT=1; return 0 ;;
    9) return 9 ;;
    *) say "docker exec failed (exit $rc): PID $pid was not signalled"; return 1 ;;
  esac
}

if [ -n "$STOP" ]; then
  [ -d "$TAKE_HOST" ] || die 9 "no take directory $TAKE_HOST"
  send_int "$TAKE_HOST" 0; rc=$?
  if [ "$rc" -eq 0 ] && [ "$DRY" = 1 ]; then say "DRY RUN OK: nothing was signalled"
  elif [ "$rc" -eq 0 ]; then say "SIGINT sent to the $TOOL of $DIR"; fi
  exit "$rc"
fi

# ------------------------------------------------------------------ arguments of a take
case "$SRC" in ''|.|..|*[!A-Za-z0-9_.-]*) die 2 "--src must be a directory name under ~/rg/src (vm/push_src.sh prints it)" ;; esac
case "$MIN_GB" in ''|*[!0-9]*|0?*) die 2 "--min-free-gb takes a whole number of GB" ;; esac
PREVIEW_ON=0
case "$TIER" in
  smoke) [ -z "$W$CODEC" ] || die 2 "smoke takes no --res and no --codec (smoke_g1.py makes no video)"; VIDEO=0 ;;
  f1) [ -z "$CODEC" ] || die 2 "f1 always uses libx264 -preset slow -crf 18 (no --codec)"
      VCODEC=(-c:v libx264 -preset slow -crf 18) ;;
  *) PREVIEW_ON=1
     case "${CODEC:-nvenc}" in   # G1 check: h264_nvenc takes -preset p5 -cq 20 in Ubuntu 24.04's ffmpeg
       nvenc) VCODEC=(-c:v h264_nvenc -preset p5 -cq 20) ;;
       x264) VCODEC=(-c:v libx264 -preset veryfast -crf 18) ;;
       *) die 2 "--codec must be nvenc or x264" ;;
     esac ;;
esac
[ "$VIDEO" = 1 ] || [ -z "$CODEC" ] || die 2 "--codec needs a video (it was given with --no-video)"
W=${W:-$DEF_W}; H=${H:-$DEF_H}
case "$W:$H" in *[!0-9:]*|:*|*:|0*|*:0*) die 2 "--res W H takes two whole numbers" ;; esac
[ $((W % 2)) -eq 0 ] && [ $((H % 2)) -eq 0 ] && [ "$W" -ge 16 ] && [ "$W" -le 7680 ] \
  && [ "$H" -ge 16 ] && [ "$H" -le 4320 ] || die 2 "--res W H: even numbers, 16..7680 by 16..4320"
prev=""
for a in ${TOOL_ARGS[@]+"${TOOL_ARGS[@]}"}; do
  key=${a%%=*}
  case "$key" in
    --?*) for f in --outdir --out --video --res; do   # argparse also takes abbreviations (--vid)
            case "$f" in "$key"*) die 2 "TOOL_ARGS may not contain $a: take.sh sets --outdir, --video and --res" ;; esac
          done ;;
  esac
  if [ "$VIDEO" = 1 ]; then
    case "$prev $a" in
      "--render-every 0"|"--world 2d"|*" --render-every=0"|*" --world=2d"|*" --contact-sheet")
        die 2 "$prev $a makes no video: add --no-video" ;;
    esac
  fi
  prev=$a
done

# ------------------------------------------------------------------ 1. checks (read-only)
SRC_HOST=$(host_path "$SRCROOT")/$SRC
[ -f "$SRC_HOST/sim/isaac/$TOOL" ] || die 9 "no $SRC_HOST/sim/isaac/$TOOL (--src: the name vm/push_src.sh printed)"
[ -d "$TAKES_HOST" ] || die 9 "$TAKES_HOST is missing (run vm/bootstrap.sh)"
[ ! -e "$TAKE_HOST" ] || die 9 "$TAKE_HOST exists"
if [ "$VIDEO" = 1 ] && [ "$PREVIEW_ON" = 1 ] && [ ! -d "$LIVE_HOST" ]; then
  die 9 "$LIVE_HOST is missing (run vm/bootstrap.sh)"
fi
AVAIL=$(df -Pk "$OUT_HOST" 2>/dev/null | awk 'NR == 2 { print $4 }')
case "$AVAIL" in ''|*[!0-9]*) die 9 "df $OUT_HOST failed" ;; esac
[ "$AVAIL" -ge $((MIN_GB * 1048576)) ] || die 9 "only $((AVAIL / 1048576)) GB free on $OUT_HOST (--min-free-gb $MIN_GB)"
INFO=$(docker container inspect --format "{{.State.Running}} {{range .Mounts}}{{if eq .Destination \"$CT_OUT\"}}{{.Source}}{{end}}{{end}}" "$C" 2>/dev/null)
[ "${INFO%% *}" = true ] || die 9 "container $C is not running (vm/container.sh up)"
REAL_OUT=$(cd "$OUT_HOST" && pwd -P) || die 9 "$OUT_HOST is missing (run vm/bootstrap.sh)"
case "${INFO#* }" in
  "$OUT_HOST"|"$REAL_OUT") ;;
  *) die 9 "container $C mounts '${INFO#* }' at $CT_OUT, not $OUT_HOST (use vm/container.sh's RG_HOME)" ;;
esac
if [ "$VIDEO" = 1 ]; then   # the codec, with the take's options, on five black frames
  TEST_ENC=(ffmpeg -nostdin -hide_banner -loglevel error -f rawvideo -pix_fmt rgb24 -s "${W}x${H}"
            -r "$RATE" -i /dev/zero -frames:v 5 "${VCODEC[@]}" -pix_fmt yuv420p -f null -)
  if ! ERR=$("${TEST_ENC[@]}" 2>&1 < /dev/null); then
    case "${VCODEC[1]}" in h264_nvenc) hint="use --codec x264" ;; *) hint="is ffmpeg installed (vm/bootstrap.sh)?" ;; esac
    die 9 "the test encode failed ($hint): $(fmt "${TEST_ENC[@]}"): ${ERR:-no message}"
  fi
fi
COMMIT_LINE=$(head -n 1 "$SRC_HOST/$COMMITFILE" 2>/dev/null)
say "take $DIR: $TOOL from $SRC_HOST (COMMIT ${COMMIT_LINE:-missing})"
case "$COMMIT_LINE" in *-DIRTY) say "NOTE: a --dev push: this take never reaches the video" ;; esac

FF=(); CMD=(docker exec -w "$WORKDIR" "$C" ./python.sh "$CT_SRC/$SRC/sim/isaac/$TOOL" --outdir "$CT_TAKE")
if [ "$VIDEO" = 1 ]; then
  FF=(-nostdin -nostats -y -f rawvideo -pix_fmt rgb24 -s "${W}x${H}" -r "$RATE" -i "$TAKE_HOST/$FIFO"
      -map 0 "${VCODEC[@]}" -pix_fmt yuv420p "$TAKE_HOST/$MKV")
  if [ "$PREVIEW_ON" = 1 ]; then FF+=(-map 0 -vf fps=1 -update 1 -q:v 4 "$LIVE_HOST/$PREVIEW"); fi
  CMD+=(--video "$CT_TAKE/$FIFO")
fi
if [ "$TIER" != smoke ]; then CMD+=(--res "$W" "$H"); fi
CMD+=(${TOOL_ARGS[@]+"${TOOL_ARGS[@]}"})

# ------------------------------------------------------------------ 2-5. directory, ffmpeg, tool
TOOL_BG=""; FF_PID=""; EXEC_RC=""; ABORT=""; GOT_SIG=0; WRC=""
on_signal() {   # INT, TERM or HUP while the take runs
  GOT_SIG=1
  if [ -z "$TOOL_BG" ]; then ABORT=$1; return 0; fi
  if [ "$SENT" = 1 ] || [ "$FWD" = 1 ]; then
    say "SIG$1: the SIGINT to the tool is sent or under way; waiting for the tool to end"; return 0
  fi
  FWD=1                                          # a signal during the forwarding only gets the note
  say "SIG$1: SIGINT to the tool (it ends its take and exits)"
  send_int "$TAKE_HOST" 10 && return 0
  FWD=0
  say "the tool was not signalled and goes on (signal again, or: vm/take.sh --stop $DIR)"
}
wait_child() {   # $1 a child's PID: its exit status in WRC. A trapped signal ends bash's wait early
                 # (with a status above 128), so wait again; 127 then means the status was taken
  local rc
  GOT_SIG=0; wait "$1"; WRC=$?
  while [ "$GOT_SIG" = 1 ]; do
    GOT_SIG=0; wait "$1"; rc=$?
    [ "$rc" -eq 127 ] || WRC=$rc
  done
}
trap 'on_signal INT' INT; trap 'on_signal TERM' TERM; trap 'on_signal HUP' HUP

act mkdir "$TAKE_HOST" || die 9 "cannot create $TAKE_HOST"
if [ "$VIDEO" = 1 ]; then
  act mkfifo -m 0666 "$TAKE_HOST/$FIFO" || die 9 "cannot create the FIFO $TAKE_HOST/$FIFO"
  echo "+ $(fmt setsid -w nice -n 10 ffmpeg "${FF[@]}") 2> $(fmt "$TAKE_HOST/$FFLOG") &"
  if [ "$DRY" = 0 ]; then
    # (setsid does not fork here: a script's background job leads no process group, so $! is
    # ffmpeg's own PID once setsid and nice have exec'd it)
    setsid -w nice -n 10 ffmpeg "${FF[@]}" < /dev/null > /dev/null 2> "$TAKE_HOST/$FFLOG" &
    FF_PID=$!
    sleep 1                                      # ffmpeg now waits for a writer on the FIFO
    if ! kill -0 "$FF_PID" 2>/dev/null; then
      wait_child "$FF_PID"
      if [ -p "$TAKE_HOST/$FIFO" ]; then rm -f "$TAKE_HOST/$FIFO"; fi
      die 9 "ffmpeg ended at once (exit $WRC): see $TAKE_HOST/$FFLOG"
    fi
  fi
fi
if [ -z "$ABORT" ]; then
  echo "+ $(fmt setsid -w "${CMD[@]}")"
  if [ "$DRY" = 0 ]; then
    setsid -w "${CMD[@]}" < /dev/null &
    TOOL_BG=$!
    [ -z "$ABORT" ] || on_signal "$ABORT"        # a signal came while the tool was starting
    wait_child "$TOOL_BG"                        # a trapped signal only ends a wait, not the tool
    EXEC_RC=$WRC
  fi
fi
trap 'GOT_SIG=1; say "signal noted: finishing the take first"' INT TERM HUP

# ------------------------------------------------------------------ 6. afterwards
EOF_CMD=(setsid -w timeout 10 bash -c ': > "$1"' fifo-eof "$TAKE_HOST/$FIFO")
REMUX=(setsid -w ffmpeg -nostdin -hide_banner -loglevel error -i "$TAKE_HOST/$MKV" -c copy -movflags +faststart "$TAKE_HOST/$MP4")
# G1 check: ffprobe prints the mp4's frame count (one packet per frame) with these options
PROBE=(setsid -w ffprobe -v error -select_streams v:0 -count_packets -show_entries stream=nb_read_packets -of csv=p=0 "$TAKE_HOST/$MP4")
JSON_CHECK='import json,sys; json.load(open(sys.argv[1]))'
# meta.json's exit code: printed when it is an integer 0..255; exit 3 when meta.json has none
META_RC_OF='import json,sys; v = json.load(open(sys.argv[1]))["exit_code"]; ok = isinstance(v, int) and not isinstance(v, bool) and 0 <= v <= 255; print(v) if ok else sys.exit(3)'
if [ "$DRY" = 1 ]; then
  say "afterwards:"
  if [ "$VIDEO" = 1 ]; then
    echo "+ $(fmt "${EOF_CMD[@]}")   (only while ffmpeg still runs)"
    echo "+ $(fmt "${REMUX[@]}") >> $(fmt "$TAKE_HOST/$FFLOG") 2>&1"
    show "${PROBE[@]}"
    show rm -f "$TAKE_HOST/$FIFO"
  fi
  show setsid -w "$PY" -c "$META_RC_OF" "$TAKE_HOST/$META"
  if [ "$TIER" = l1 ]; then echo "+ $(fmt setsid -w "$PY" -c "$JSON_CHECK" "$TAKE_HOST/$SUMMARY")   (when it exists)"; fi
  say "DRY RUN OK: nothing was created, started or signalled"
  exit 0
fi

PROBLEMS=""; FF_RC=""; FRAMES=""
if [ -n "$FF_PID" ]; then
  if kill -0 "$FF_PID" 2>/dev/null; then "${EOF_CMD[@]}" 2>/dev/null; fi
  n=0
  while kill -0 "$FF_PID" 2>/dev/null && [ "$n" -lt 30 ]; do sleep 1; n=$((n + 1)); done
  if kill -0 "$FF_PID" 2>/dev/null; then
    say "ffmpeg still runs 30 s after the tool: SIGTERM to its PID $FF_PID"
    kill -TERM "$FF_PID" 2>/dev/null; sleep 5
    if kill -0 "$FF_PID" 2>/dev/null; then kill -KILL "$FF_PID" 2>/dev/null; fi
  fi
  wait_child "$FF_PID"; FF_RC=$WRC
  [ "$FF_RC" -eq 0 ] || PROBLEMS="$PROBLEMS ffmpeg-exit-$FF_RC"
  if "${REMUX[@]}" >> "$TAKE_HOST/$FFLOG" 2>&1; then
    FRAMES=$("${PROBE[@]}" 2>/dev/null)          # one line: the one stream v:0
    case "$FRAMES" in ''|*[!0-9]*|0) PROBLEMS="$PROBLEMS no-frames-in-$MP4" ;; esac
  else
    PROBLEMS="$PROBLEMS remux"
  fi
fi
if [ "$VIDEO" = 1 ] && [ -p "$TAKE_HOST/$FIFO" ]; then
  rm -f "$TAKE_HOST/$FIFO" || say "could not remove $TAKE_HOST/$FIFO"
fi
if [ -n "$ABORT" ] && [ -z "$TOOL_BG" ]; then
  case "$ABORT" in INT) rc=130 ;; TERM) rc=143 ;; *) rc=129 ;; esac
  die "$rc" "SIG$ABORT before the tool started: no take (exit $rc)"
fi
# G1 check: whether ./python.sh passes the tool's exit code through (meta.json is read first anyway)
META_RC=$(setsid -w "$PY" -c "$META_RC_OF" "$TAKE_HOST/$META" 2>/dev/null); rc=$?
case "$rc" in
  0) ;;
  3) PROBLEMS="$PROBLEMS $META-has-no-exit_code" ;;  # the tool never finished its exit path
  *) PROBLEMS="$PROBLEMS $META" ;;                   # missing or not JSON
esac
if [ "$TIER" = l1 ] && [ -e "$TAKE_HOST/$SUMMARY" ]; then
  setsid -w "$PY" -c "$JSON_CHECK" "$TAKE_HOST/$SUMMARY" 2>/dev/null || PROBLEMS="$PROBLEMS $SUMMARY"
fi
if [ -n "$META_RC" ]; then TOOL_RC=$META_RC; FROM="meta.json"; else TOOL_RC=$EXEC_RC; FROM="docker exec; meta.json has none"; fi
[ "$VIDEO" = 0 ] || say "video: $TAKE_HOST/$MP4, ${FRAMES:-no} frames (ffmpeg exit $FF_RC)"
say "take $DIR: tool exit $TOOL_RC ($FROM); output checks:${PROBLEMS:- ok}"
if [ "$TOOL_RC" = 0 ] && [ -n "$PROBLEMS" ]; then exit 12; fi
exit "$TOOL_RC"
