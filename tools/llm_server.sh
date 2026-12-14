#!/bin/bash
# ReflexGuard real-AI helper: run llama-server (llama.cpp, CPU only) with an
# open-weight Qwen model on the cloud VM.  The model is the UNTRUSTED planner:
# its output only ever becomes a proposal that the QNX guard (rg_guardd)
# accepts, clamps, rejects or stops.
#
# Installed on the VM as ~/rg_ai/llm_server.sh.  Usage:
#   llm_server.sh start 9b|27b [threads]          start a configured model (paths below)
#   llm_server.sh start MODEL.gguf [MMPROJ.gguf] [-- extra llama-server args]
#   llm_server.sh wait-ready [timeout_s]          block until /health is ok (default 900 s); 0 = ready
#   llm_server.sh wait [timeout_s]                same as wait-ready
#   llm_server.sh status                          ~/LLM_STATUS, PID liveness, /health (0 = ready)
#   llm_server.sh stop                            stop the server this script started
#
# Etiquette (shared VM; the QNX 8.0 target runs in QEMU next to us):
#   * binds 127.0.0.1:8080 only, runs under nice -n 15
#   * only ONE model loaded at a time (RAM): start refuses while one is running
#   * start/stop hold flock ~/llm.lock (the lock fd is not inherited by the server)
#   * ~/LLM_STATUS always says what is loaded and since when
#   * stop signals only the PID in ~/llm_server.pid, after checking it is a llama-server
#
# Environment overrides: LLAMA_DIR, LLAMA_SERVER (or LLAMA_BIN), MODELS, MODEL_9B, MMPROJ_9B,
# MODEL_27B, MMPROJ_27B, LLM_PORT, LLM_CTX, LLM_THREADS, LLM_PARALLEL,
# LLM_THINKING (off|budget0|auto), LLM_EXTRA_ARGS, FORCE=1 (skip the RAM check).
set -u

# ---- configuration -----------------------------------------------------------
LLAMA_DIR=${LLAMA_DIR:-$HOME/llama.cpp}
LLAMA_SERVER=${LLAMA_SERVER:-${LLAMA_BIN:-$LLAMA_DIR/build/bin/llama-server}}
MODELS=${MODELS:-$HOME/models}
# Qwen/Qwen3.5-9B (Apache-2.0), GGUF from unsloth/Qwen3.5-9B-GGUF @ 3885219b
MODEL_9B=${MODEL_9B:-$MODELS/Qwen3.5-9B-Q4_K_M.gguf}
MMPROJ_9B=${MMPROJ_9B:-$MODELS/Qwen3.5-9B-mmproj-F16.gguf}
# Qwen/Qwen3.8-27B (Apache-2.0), GGUF from ggml-org/Qwen3.8-27B-GGUF @ c1869413
MODEL_27B=${MODEL_27B:-$MODELS/Qwen3.8-27B-Q4_K_M.gguf}
MMPROJ_27B=${MMPROJ_27B:-$MODELS/Qwen3.8-27B-mmproj.gguf}   # used only if present (not downloaded)
HOST=127.0.0.1                      # never change: the server must not be reachable off-box
PORT=${LLM_PORT:-8080}
CTX=${LLM_CTX:-8192}
DEFAULT_THREADS=${LLM_THREADS:-6}
PARALLEL=${LLM_PARALLEL:-1}         # one slot: the whole context goes to the single request
# Thinking: off = --reasoning off (Qwen template gets enable_thinking=false; demo latency);
# budget0 = --reasoning-budget 0; auto = no flag (template default: Qwen thinks first).
# Default: off for 'start 9b|27b'; auto for 'start MODEL.gguf' unless LLM_THINKING is set.
EXTRA_ARGS=${LLM_EXTRA_ARGS:-}
PIDFILE=$HOME/llm_server.pid
LOGFILE=$HOME/llm_server.log
STATUS=$HOME/LLM_STATUS
LOCK=$HOME/llm.lock
# ------------------------------------------------------------------------------

now_utc() { date -u +%Y-%m-%dT%H:%M:%SZ; }
now_eat() { TZ=Africa/Nairobi date +%H:%M:%S; }

write_status() {   # write_status key=value ...  (atomic replace)
    local tmp="$STATUS.tmp.$$"
    { printf '%s\n' "$@"; printf 'updated=%s (EAT %s)\n' "$(now_utc)" "$(now_eat)"; } > "$tmp"
    mv -f "$tmp" "$STATUS"
}

set_status_field() {   # set_status_field key value : update one field, keep the rest
    local k=$1 v=$2 tmp="$STATUS.tmp.$$"
    [ -f "$STATUS" ] || return 0
    { grep -v -E "^($k|updated)=" "$STATUS"; printf '%s=%s\n' "$k" "$v";
      printf 'updated=%s (EAT %s)\n' "$(now_utc)" "$(now_eat)"; } > "$tmp"
    mv -f "$tmp" "$STATUS"
}

take_lock() {
    exec 9>>"$LOCK"
    if ! flock -w 120 9; then echo "ERROR: $LOCK busy for 120 s" >&2; exit 1; fi
}

server_pid() {   # prints the PID if the pidfile names a live llama-server
    [ -f "$PIDFILE" ] || return 1
    local pid; pid=$(cat "$PIDFILE" 2>/dev/null)
    case "$pid" in ''|*[!0-9]*) return 1 ;; esac
    kill -0 "$pid" 2>/dev/null || return 1
    tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | grep -q llama-server || return 1
    echo "$pid"
}

health_code() {
    curl -s -m 3 -o /dev/null -w '%{http_code}' "http://$HOST:$PORT/health" 2>/dev/null || true
}

cmd_start() {
    local which=${1:-} threads=$DEFAULT_THREADS model mmproj alias thinking
    local -a user_args=()
    case "$which" in
        9b)  model=$MODEL_9B;  mmproj=$MMPROJ_9B;  alias=qwen3.5-9b;  threads=${2:-$DEFAULT_THREADS}
             thinking=${LLM_THINKING:-off} ;;
        27b) model=$MODEL_27B; mmproj=$MMPROJ_27B; alias=qwen3.8-27b; threads=${2:-$DEFAULT_THREADS}
             thinking=${LLM_THINKING:-off} ;;
        ''|-*) echo "usage: $0 start 9b|27b [threads] | start MODEL.gguf [MMPROJ.gguf] [-- args]" >&2; exit 2 ;;
        *)   # explicit paths: start MODEL.gguf [MMPROJ.gguf] [-- extra llama-server args]
             model=$1; shift; mmproj=""
             if [ $# -gt 0 ] && [ "$1" != "--" ]; then mmproj=$1; shift; fi
             [ "${1:-}" = "--" ] && shift
             user_args=("$@")
             alias=$(basename "$model" .gguf); which=custom
             thinking=${LLM_THINKING:-auto}
             [ -z "$mmproj" ] || [ -f "$mmproj" ] || { echo "ERROR: mmproj missing: $mmproj" >&2; exit 1; } ;;
    esac
    case "$threads" in ''|*[!0-9]*) echo "ERROR: threads must be a number" >&2; exit 2 ;; esac
    [ -x "$LLAMA_SERVER" ] || { echo "ERROR: $LLAMA_SERVER not built" >&2; exit 1; }
    [ -f "$model" ] || { echo "ERROR: model file missing: $model" >&2; exit 1; }
    take_lock
    local pid
    if pid=$(server_pid); then
        echo "ERROR: llama-server already running (pid $pid); '$0 stop' first (one model at a time)" >&2
        cat "$STATUS" 2>/dev/null >&2; exit 1
    fi
    if ss -ltn 2>/dev/null | awk '{print $4}' | grep -q -E "(^|:)$PORT\$"; then
        echo "ERROR: port $PORT is in use by another program; not starting" >&2; exit 1
    fi
    rm -f "$PIDFILE"
    # RAM check: the weights are mmapped; need roughly the file size plus ~2 GB headroom.
    local need avail
    need=$(( $(stat -c %s "$model") / 1048576 + 2048 ))
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    if [ "$avail" -lt "$need" ] && [ "${FORCE:-0}" != 1 ]; then
        echo "ERROR: MemAvailable ${avail} MiB < ~${need} MiB needed for $alias (FORCE=1 overrides)" >&2; exit 1
    fi
    local args=(-m "$model" -a "$alias" --host "$HOST" --port "$PORT" -c "$CTX"
                -t "$threads" -tb "$threads" -np "$PARALLEL" --jinja --no-ui)
    local mm=none
    if [ -n "$mmproj" ] && [ -f "$mmproj" ]; then args+=(--mmproj "$mmproj"); mm=$mmproj; fi
    case "$thinking" in
        off)     args+=(--reasoning off) ;;
        budget0) args+=(--reasoning-budget 0) ;;
        *)       ;;
    esac
    # shellcheck disable=SC2206
    [ -n "$EXTRA_ARGS" ] && args+=($EXTRA_ARGS)
    [ ${#user_args[@]} -gt 0 ] && args+=("${user_args[@]}")
    {
        echo "===== $(now_utc) start $which threads=$threads"
        echo "nice -n 15 $LLAMA_SERVER ${args[*]}"
    } >> "$LOGFILE"
    # fd 9 (the lock) must not leak into the long-running server
    nohup nice -n 15 "$LLAMA_SERVER" "${args[@]}" >> "$LOGFILE" 2>&1 < /dev/null 9>&- &
    pid=$!
    echo "$pid" > "$PIDFILE"
    write_status "state=loading" "model=$which" "loaded=$(basename "$model")" "alias=$alias" \
        "file=$model" "mmproj=$mm" "threads=$threads" "ctx=$CTX" "parallel=$PARALLEL" \
        "thinking=$thinking" "endpoint=http://$HOST:$PORT/v1/chat/completions" "pid=$pid" \
        "since=$(now_utc) (EAT $(now_eat))" "since_epoch=$(date +%s)" \
        "started_by=rg_ai/llm_server.sh (real-AI workflow)"
    echo "started $alias pid=$pid (log $LOGFILE); run '$0 wait-ready' next"
}

cmd_stop() {
    take_lock
    local pid
    if ! pid=$(server_pid); then
        echo "no llama-server from $PIDFILE is running"
        rm -f "$PIDFILE"
        write_status "state=stopped" "model=none" "loaded=none" "since=$(now_utc) (EAT $(now_eat))"
        return 0
    fi
    kill -TERM "$pid"
    local i
    for i in $(seq 1 30); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
    if kill -0 "$pid" 2>/dev/null; then kill -KILL "$pid"; sleep 1; fi
    rm -f "$PIDFILE"
    echo "===== $(now_utc) stopped pid=$pid" >> "$LOGFILE"
    write_status "state=stopped" "model=none" "loaded=none" "since=$(now_utc) (EAT $(now_eat))"
    echo "stopped pid $pid"
}

cmd_status() {
    local pid code
    if pid=$(server_pid); then echo "pid=$pid alive"; echo "process: running (pid $pid)"
    else pid=""; echo "pid=none"; echo "process: not running"; fi
    code=$(health_code)
    echo "health_http=${code:-none}"
    echo "--- $STATUS"
    cat "$STATUS" 2>/dev/null || echo "(no status file)"
    [ -n "$pid" ] || return 1
    [ "$code" = 200 ]
}

cmd_wait_ready() {
    local timeout=${1:-900} t0 code pid se
    t0=$(date +%s)
    while :; do
        if ! pid=$(server_pid); then
            echo "ERROR: llama-server is not running; last log lines:" >&2
            tail -n 30 "$LOGFILE" >&2
            set_status_field state dead
            return 1
        fi
        code=$(health_code)
        if [ "$code" = 200 ]; then
            se=$(sed -n 's/^since_epoch=//p' "$STATUS" 2>/dev/null)
            set_status_field state ready
            set_status_field ready_at "$(now_utc) (EAT $(now_eat)) load_s=$(( $(date +%s) - ${se:-$t0} ))"
            echo "ready (pid $pid) after $(( $(date +%s) - t0 )) s of waiting"
            return 0
        fi
        if [ $(( $(date +%s) - t0 )) -ge "$timeout" ]; then
            echo "ERROR: not ready after $timeout s (health http=$code)" >&2; return 1
        fi
        sleep 2
    done
}

case "${1:-}" in
    start)           shift; cmd_start "$@" ;;
    stop)            cmd_stop ;;
    status)          cmd_status ;;
    wait-ready|wait) shift; cmd_wait_ready "$@" ;;
    *) sed -n '2,24p' "$0"; exit 2 ;;
esac
