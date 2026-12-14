#!/bin/bash
# Run the resource-manager intake selftest (qnx/tests/resmgr_selftest.c) on the QNX
# Quick Start Target. Runs ON THE BUILD VM, which reaches the QEMU target.
#
#   tools/resmgr_smoke.sh [path/to/resmgr_selftest]        (default: build/resmgr_selftest)
#
# Environment (all optional):
#   QNX_IP       target address (default 192.168.122.146)
#   SUFFIX       unique run id (default <UTC time>_<pid>); names the binary, the logs and
#                the default prefix
#   PREFIX       resmgr prefix (default /dev/rg_selftest_$SUFFIX; /dev/reflexguard is
#                left to rg_guardd)
#   RUN_SECONDS  server lifetime cap, passed as --seconds (default 30; the server's own
#                backstop alarm ends it RUN_SECONDS+10 s after start)
#   CLIENT_SECONDS client hard bound, passed as --seconds (default 20)
#   SERVER_PRIO  base priority of the module's dispatch thread (default 10)
#   CLIENT_PRIO  priority the client gives itself (default 8; must differ from SERVER_PRIO
#                or the priority-inheritance check is inconclusive and fails)
#   RUNMASK      optional CPU mask for the dispatch thread, e.g. 0x2 (CPU 1 only: off CPU 0
#                and off the last CPU, the control loop's; our configuration, see
#                docs/resmgr-intake.md). If the mask cannot be set, the server prints
#                "SERVER start failed" and the run FAILS. The server prints the mask
#                its dispatch thread read back (runmask_readback=), and `pidin -p <server
#                pid> rmasks` (root) shows the OS's view; the run FAILS unless both the
#                read-back and pidin's Runmask of tid 2 (the dispatch thread; the selftest
#                server starts no other thread) equal RUNMASK. The CPU count from
#                `pidin info` is printed, with a warning if RUNMASK includes CPU 0 or the
#                last CPU.
#   LOCK         target lock file (default ~/qnx_target.lock), held for the whole session
#   LOCK_WAIT    seconds to wait for that lock (default 600), then exit 3
#
# Steps: take the target lock (flock); copy the binary to /tmp/rg_resmgr_selftest_$SUFFIX
# (a new, unique name); start the server as root (resmgr_attach needs
# PROCMGR_AID_PATHSPACE) DETACHED with sudo + nohup + --seconds; wait for
# $PREFIX/proposal; run the client unprivileged (qnxuser), also detached and with its
# own --seconds bound, and read its log afterwards; `cat` the status node; print
# `pidin -p <server pid> rmasks`; stop our
# processes with SIGTERM by their unique name (`slay -f -Q`: client and server share the
# name, and without -f slay would ask which one, read EOF and signal neither; never
# pkill -f); if the server log shows no end ("SERVER stopped", "SERVER start failed" or
# "SERVER TIMEOUT") 15 s later, SIGKILL that same unique name (only our two processes can
# match it); print both logs.
# Exit 0 only if the client printed "RESMGR SELFTEST n/n PASS" and, with RUNMASK set, the
# server's runmask_readback= equals RUNMASK.
set -euo pipefail

BIN="${1:-build/resmgr_selftest}"
QNX_IP="${QNX_IP:-192.168.122.146}"
SUFFIX="${SUFFIX:-$(date -u +%Y%m%d%H%M%S)_$$}"
RUN_SECONDS="${RUN_SECONDS:-30}"
CLIENT_SECONDS="${CLIENT_SECONDS:-20}"
SERVER_PRIO="${SERVER_PRIO:-10}"
CLIENT_PRIO="${CLIENT_PRIO:-8}"
RUNMASK="${RUNMASK:-}"
LOCK="${LOCK:-$HOME/qnx_target.lock}"
LOCK_WAIT="${LOCK_WAIT:-600}"

die() { echo "resmgr_smoke: $*" >&2; exit 2; }

# Values below end up inside remote shell commands: accept plain tokens only.
case "$SUFFIX" in ''|*[!A-Za-z0-9_]*) die "SUFFIX must match [A-Za-z0-9_]+";; esac
PREFIX="${PREFIX:-/dev/rg_selftest_${SUFFIX}}"
case "$PREFIX" in /*) ;; *) die "PREFIX must be an absolute path";; esac
case "$PREFIX" in *[!A-Za-z0-9_/.-]*|*/) die "PREFIX may use [A-Za-z0-9_/.-] and must not end in /";; esac
for v in "$RUN_SECONDS" "$CLIENT_SECONDS" "$SERVER_PRIO" "$CLIENT_PRIO" "$LOCK_WAIT"; do
  case "$v" in ''|*[!0-9]*) die "RUN_SECONDS, CLIENT_SECONDS, SERVER_PRIO, CLIENT_PRIO and LOCK_WAIT must be integers";; esac
done
for v in "$RUN_SECONDS" "$CLIENT_SECONDS"; do
  [ "$v" -ge 1 ] && [ "$v" -le 3600 ] || die "RUN_SECONDS and CLIENT_SECONDS must be 1..3600 (selftest limit)"
done
if [ -n "$RUNMASK" ]; then
  case "$RUNMASK" in 0x*) ;; *) die "RUNMASK must be hex like 0x2";; esac
  case "${RUNMASK#0x}" in ''|*[!0-9a-fA-F]*) die "RUNMASK must be hex like 0x2";; esac
  [ "${#RUNMASK}" -le 10 ] || die "RUNMASK must fit in 32 bits"
  [ $((RUNMASK)) -ne 0 ] || die "RUNMASK 0x0 means 'unchanged'; leave RUNMASK unset instead"
fi
[ "$SERVER_PRIO" != "$CLIENT_PRIO" ] || echo "resmgr_smoke: warning: SERVER_PRIO == CLIENT_PRIO, the inheritance check will be inconclusive" >&2
[ -f "$BIN" ] || die "no binary at $BIN (build it first, see docs/resmgr-intake.md)"
for t in sshpass flock timeout; do command -v "$t" >/dev/null || die "needs $t on the build VM"; done

NAME="rg_resmgr_selftest_${SUFFIX}"
RBIN="/tmp/${NAME}"
SLOG="/tmp/${NAME}_server.log"
CLOG="/tmp/${NAME}_client.log"
CATF="/tmp/${NAME}_cat.txt"
SSH_OPTS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR -o ConnectTimeout=10)

# Every target call is time-boxed: ssh output can stall when the VM is loaded.
tssh() { timeout 60 sshpass -p qnxuser ssh "${SSH_OPTS[@]}" "qnxuser@${QNX_IP}" "$@"; }
tscp() { timeout 120 sshpass -p qnxuser scp "${SSH_OPTS[@]}" "$@"; }
# Privileged command on the target (documented QSTI test account). $1 has no single quotes.
tsudo() { tssh "echo qnxuser | sudo -S -p '' sh -c '$1'"; }

# One target session at a time: hold the shared lock until this script exits.
exec 9>>"$LOCK"
echo "resmgr_smoke: waiting for target lock $LOCK"
flock -w "$LOCK_WAIT" 9 || { echo "resmgr_smoke: target lock busy for ${LOCK_WAIT} s, giving up" >&2; exit 3; }
echo "resmgr_smoke: lock held at $(date -u +%FT%TZ) run=${SUFFIX} target=${QNX_IP} prefix=${PREFIX}"

ncpu="$(tssh "pidin info" 2>/dev/null | grep -c '^Processor' || true)"
echo "resmgr_smoke: target CPUs (pidin info): ${ncpu:-unknown}"
if [ -n "$RUNMASK" ] && [ -n "$ncpu" ] && [ "$ncpu" -ge 1 ] 2>/dev/null; then
  last=$((ncpu - 1))
  if [ $(( RUNMASK & 1 )) -ne 0 ] || [ $(( (RUNMASK >> last) & 1 )) -ne 0 ] || [ $(( RUNMASK >> ncpu )) -ne 0 ]; then
    echo "resmgr_smoke: warning: RUNMASK ${RUNMASK} includes CPU 0, the last CPU (${last}) or a CPU >= ${ncpu}" >&2
  else
    echo "resmgr_smoke: RUNMASK ${RUNMASK} excludes CPU 0 and the last CPU (${last})"
  fi
fi

tscp "$BIN" "qnxuser@${QNX_IP}:${RBIN}"
tssh "chmod 755 ${RBIN}"

extra=""
if [ -n "$RUNMASK" ]; then extra="--runmask ${RUNMASK}"; fi
echo "resmgr_smoke: starting server (root, detached, --seconds ${RUN_SECONDS})"
tsudo "nohup ${RBIN} --server --prefix ${PREFIX} --seconds ${RUN_SECONDS} --priority ${SERVER_PRIO} ${extra} > ${SLOG} 2>&1 < /dev/null &"

pidin_out=""
up=0
for _ in $(seq 1 20); do
  if tssh "test -e ${PREFIX}/proposal" 2>/dev/null; then up=1; break; fi
  sleep 1
done

if [ "$up" = 1 ]; then
  echo "resmgr_smoke: ${PREFIX}/proposal is up; starting client (qnxuser, detached, --seconds ${CLIENT_SECONDS})"
  tssh "nohup ${RBIN} --client --prefix ${PREFIX} --client-priority ${CLIENT_PRIO} --seconds ${CLIENT_SECONDS} > ${CLOG} 2>&1 < /dev/null &"
  for _ in $(seq 1 $((CLIENT_SECONDS + 10))); do
    if tssh "grep -q 'RESMGR SELFTEST' ${CLOG}" 2>/dev/null; then break; fi
    sleep 1
  done
  echo "--- cat ${PREFIX}/status (as qnxuser)"
  tssh "cat ${PREFIX}/status > ${CATF} 2>&1; echo cat_rc=\$?; cat ${CATF}" || echo "(cat over ssh failed or timed out)"
  # The OS's own view of the runmasks, while the server still runs (informational; the
  # pass criterion is the read-back below). Root: the server is a root process.
  spid="$(tssh "cat ${SLOG}" 2>/dev/null | sed -n 's/^SERVER up .* pid=\([0-9][0-9]*\).*/\1/p' | head -1 || true)"
  if [ -n "$spid" ]; then
    echo "--- pidin -p ${spid} rmasks (root)"
    pidin_out="$(tsudo "pidin -p ${spid} rmasks" 2>&1 || echo "(pidin rmasks failed or timed out)")"
    printf '%s\n' "$pidin_out"
  fi
else
  echo "resmgr_smoke: ${PREFIX}/proposal did not appear within 20 s"
fi

# Stop only our own processes, by their unique binary name (server and, if it is still
# running, client). -f: do not query when both match; -Q: quiet. Default signal SIGTERM.
tsudo "slay -f -Q ${NAME} < /dev/null" >/dev/null 2>&1 || true
stopped=0
for _ in $(seq 1 15); do
  # any of the server's last lines: normal stop, failed start, or its own backstop alarm
  if tssh "grep -qE 'SERVER (stopped|start failed|TIMEOUT)' ${SLOG}" 2>/dev/null; then stopped=1; break; fi
  sleep 1
done
if [ "$stopped" != 1 ]; then
  # A server stuck in a handler cannot finish rg_resmgr_stop(); killing it destroys its
  # channel, which also releases a client blocked on it. Same unique name: ours only.
  echo "resmgr_smoke: server log ${SLOG} shows no end 15 s after SIGTERM; sending SIGKILL to ${NAME}"
  tsudo "slay -f -Q -s SIGKILL ${NAME} < /dev/null" >/dev/null 2>&1 || true
fi

echo "--- server log ${SLOG}"
tssh "cat ${SLOG}" || echo "(could not read the server log)"
echo "--- client log ${CLOG}"
client_log="$(tssh "cat ${CLOG}" 2>/dev/null || true)"
printf '%s\n' "$client_log"
tssh "rm -f ${RBIN}" || true

server_log="$(tssh "cat ${SLOG}" 2>/dev/null || true)"
rb="$(printf '%s\n' "$server_log" | sed -n 's/^SERVER up .* runmask_readback=\(0x[0-9a-fA-F][0-9a-fA-F]*\).*/\1/p' | head -1)"
# pidin's Runmask line for tid 2, the module's dispatch thread
os_rm="$(printf '%s\n' "$pidin_out" | awk '$1 ~ /^[0-9]+$/ && $2 ~ /^[0-9]+$/ {tid=$2} /Runmask/ && tid == 2 {print $NF; exit}')"
case "$os_rm" in 0x[0-9a-fA-F]*) ;; *) os_rm="";; esac
rm_ok=1
if [ -n "$RUNMASK" ]; then
  # The dispatch thread's own read-back and the OS's view must both equal the requested mask.
  if [ -n "$rb" ] && [ $((rb)) -eq $((RUNMASK)) ]; then
    echo "resmgr_smoke: runmask read-back ${rb} == RUNMASK ${RUNMASK}: ok"
  else
    echo "resmgr_smoke: runmask read-back '${rb:-none}' != RUNMASK ${RUNMASK}: FAIL"
    rm_ok=0
  fi
  if [ -n "$os_rm" ] && [ $((os_rm)) -eq $((RUNMASK)) ]; then
    echo "resmgr_smoke: pidin rmasks tid 2 Runmask ${os_rm} == RUNMASK ${RUNMASK}: ok"
  else
    echo "resmgr_smoke: pidin rmasks tid 2 Runmask '${os_rm:-none}' != RUNMASK ${RUNMASK}: FAIL"
    rm_ok=0
  fi
else
  echo "resmgr_smoke: RUNMASK not set; dispatch thread runmask read-back ${rb:-none}, pidin tid 2 Runmask ${os_rm:-none} (default mask)"
fi

if [ "$rm_ok" = 1 ] && printf '%s\n' "$client_log" | grep -q '^RESMGR SELFTEST [0-9]*/[0-9]* PASS$'; then
  echo "resmgr_smoke: PASS (run ${SUFFIX})"
  exit 0
fi
echo "resmgr_smoke: FAIL (run ${SUFFIX})"
exit 1
