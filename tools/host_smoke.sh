#!/bin/bash
# Host smoke test of rg_guardd (no QNX SDP, no target): start the host build of the guard
# on this machine, drive it with tools/smoke_guardd.py over 127.0.0.1 and require
# 'SMOKE 18/18 passed' (5 warm-up proposals + 13 scripted cases). Before that, startup
# refusals: bad --period-us / --tolerance-us values must exit 2, and keyfiles with a line
# longer than the guard's line buffer must exit 1 (REFUSAL n/n passed). After it, a
# timestamp phase against the same guard (TIMESTAMPS n/n passed): poisoned stamps must be
# REJECT/STALE and must not move the guard's clock offset; a stamp 100 ms ahead is fresh
# and one more than proposal_max_age (150 ms) ahead is REJECT/STALE, and both lower the
# offset: after a sender clock step the next proposal is fresh again, and after one
# proposal far ahead the later ones stay STALE (the documented limit; the offset never
# moves back up) (the age rules of qnx/src/rg_freshness.h).
#
#   tools/host_smoke.sh [path/to/rg_guardd_host]          (default: build/rg_guardd_host)
#
# `make host-smoke` builds the binary and runs this script; the CI job 'host-smoke'
# (.github/workflows/host-tests.yml) runs `make host-smoke`.
#
# - Uses UDP ports 47800-47803 on this host (guard: 47800 proposals, 47802 sensor,
#   47803 perception; smoke_guardd.py, then the timestamp phase: 47801 decisions) and
#   refuses to start (exit 2) if any of them is already bound.
# - The refusal runs bind no port: each also names a sensor key file that does not exist,
#   so a guard that wrongly accepts its options stops there (exit 1), before any thread starts.
# - Starts the guard in the background with --seconds 30 --period-us 10000, waits until
#   it has bound 47800 and 47802, then runs the smoke script.
# - Stops only the guards it started, by their PIDs (never pkill -f).
# - Exit 0 only if the smoke output contains 'SMOKE 18/18 passed', every refusal passed and
#   every timestamp case passed.
# Host runs are a functional check of our own software only: no real-time priorities
# (non-root), so no timing claim is made from them.
set -u

here="$(cd "$(dirname "$0")/.." && pwd)"
BIN="${1:-$here/build/rg_guardd_host}"
PORTS="47800 47801 47802 47803"
EXPECT="SMOKE 18/18 passed"

die() { echo "host_smoke: $*" >&2; exit 2; }

# 0 if some socket on this host is bound to UDP port $1 (ss on Linux, netstat on macOS).
udp_bound() {
    if command -v ss >/dev/null 2>&1; then
        ss -uln 2>/dev/null | grep -Eq "[:.]$1([[:space:]]|\$)"
    elif command -v netstat >/dev/null 2>&1; then
        netstat -an 2>/dev/null | grep -Ei '^udp' | grep -Eq "[:.]$1([[:space:]]|\$)"
    else
        # last resort: try to bind the port ourselves (only used before the guard starts)
        ! python3 -c 'import socket,sys; s=socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("0.0.0.0", int(sys.argv[1])))' "$1" 2>/dev/null
    fi
}

[ -x "$BIN" ] || die "no executable at $BIN (build it with: make host-smoke)"
command -v python3 >/dev/null 2>&1 || die "python3 not found"

busy=""
for p in $PORTS; do
    if udp_bound "$p"; then busy="$busy $p"; fi
done
[ -z "$busy" ] || die "UDP port(s)$busy already in use on this host; not starting (stop the other program first)"

tmp="$(mktemp -d "${TMPDIR:-/tmp}/rg_host_smoke.XXXXXX")" || die "mktemp failed"
GLOG="$tmp/guard.log"
SLOG="$tmp/smoke.txt"
TLOG="$tmp/timestamps.txt"
GPID=""

stop_guard() {
    [ -n "$GPID" ] || return 0
    if kill -0 "$GPID" 2>/dev/null; then
        kill -TERM "$GPID" 2>/dev/null
        for _ in $(seq 1 50); do          # up to 5 s for a clean exit (prints final stats)
            kill -0 "$GPID" 2>/dev/null || break
            sleep 0.1
        done
        if kill -0 "$GPID" 2>/dev/null; then
            echo "host_smoke: guard pid $GPID did not exit on SIGTERM, sending SIGKILL" >&2
            kill -KILL "$GPID" 2>/dev/null
        fi
    fi
    wait "$GPID" 2>/dev/null
    GPID=""
}
RPID=""
cleanup() { [ -z "$RPID" ] || kill -KILL "$RPID" 2>/dev/null; stop_guard; rm -rf "$tmp"; }
trap cleanup EXIT
trap 'exit 130' INT TERM

# ---- startup refusals (bad timer options, overlong keyfile lines): no port is bound, see the header ----
RLOG="$tmp/refusal.log"
ABSENT="$tmp/absent-sensor.key"           # never created: the backstop before any thread starts
rok=0; rn=0
refusal() {  # name, expected exit status, text the output must contain, text it must not contain ('' = none), guard args...
    local name="$1" want="$2" must="$3" mustnot="$4" rc i
    shift 4
    rn=$((rn + 1))
    "$BIN" "$@" --sensor-keyfile "$ABSENT" --seconds 1 >"$RLOG" 2>&1 &
    RPID=$!
    for i in $(seq 1 50); do kill -0 "$RPID" 2>/dev/null || break; sleep 0.1; done   # up to 5 s
    if kill -0 "$RPID" 2>/dev/null; then kill -KILL "$RPID" 2>/dev/null; wait "$RPID" 2>/dev/null; rc="still running after 5 s"
    else wait "$RPID"; rc=$?; fi
    RPID=""
    if [ "$rc" = "$want" ] && grep -qF -- "$must" "$RLOG" && { [ -z "$mustnot" ] || ! grep -qF -- "$mustnot" "$RLOG"; }; then
        rok=$((rok + 1)); echo "PASS refusal: $name (exit $rc)"
    else
        echo "FAIL refusal: $name: exit $rc, expected $want with '$must'${mustnot:+ and without '$mustnot'}; output:"
        sed 's/^/    /' "$RLOG"
    fi
}
pad() { printf "%$1s" "" | tr ' ' "$2"; }   # $1 copies of the character $2
K1=000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f   # test keys, not secrets
K2=a0a1a2a3a4a5a6a7a8a9aaabacadaeafb0b1b2b3b4b5b6b7b8b9babbbcbdbebf
# a 295-byte comment line (its tail used to be parsed as a key line: 'keys.txt:2: bad key line')
{ printf '#%s\n' "$(pad 294 x)"; printf '1 planner %s\n' "$K1"; } >"$tmp/keys_long_comment.txt"
# a commented-out, revoked operator key whose text starts at byte 255 (it used to load: '2 auth key(s)')
h='# REVOKED (leaked) operator key, kept for the record '
{ printf '1 planner %s\n' "$K1"; printf '%s%s0 operator %s\n' "$h" "$(pad $((255 - ${#h})) -)" "$K2"; } >"$tmp/keys_revoked_255.txt"
# control: a comment of exactly 255 characters, a key, and a last line without a newline: 1 key loads
{ printf '# %s\n' "$(pad 253 y)"; printf '1 planner %s\n' "$K1"; printf '# last line, no newline'; } >"$tmp/keys_ok.txt"

refusal "--tolerance-us 1000000" 2 "--tolerance-us must be 0..999999" "" --tolerance-us 1000000
refusal "--tolerance-us -1" 2 "--tolerance-us must be 0..999999" "" --tolerance-us -1
refusal "--tolerance-us 10us" 2 "--tolerance-us must be 0..999999" "" --tolerance-us 10us
refusal "--period-us 0" 2 "--period-us must be 1..1000000" "" --period-us 0
refusal "--period-us 10ms" 2 "--period-us must be 1..1000000" "" --period-us 10ms
refusal "--period-us 1000001 (above 1 s)" 2 "--period-us must be 1..1000000" "" --period-us 1000001
# fits in a long, so parse_us reads it; period_us * 1000 would overflow int64: the bound refuses it
refusal "--period-us 9300000000000000" 2 "--period-us must be 1..1000000" "" --period-us 9300000000000000
refusal "control: --period-us 1000000 --tolerance-us 0 accepted" 1 "absent-sensor.key" "must be" --period-us 1000000 --tolerance-us 0
refusal "control: --period-us 1 --tolerance-us 999999 accepted" 1 "absent-sensor.key" "must be" --period-us 1 --tolerance-us 999999
refusal "keyfile with a 295-byte comment line" 1 "keys_long_comment.txt:1: line longer than 255 characters" "auth key(s) loaded" \
    --keyfile "$tmp/keys_long_comment.txt"
refusal "keyfile with a revoked key at byte 255" 1 "keys_revoked_255.txt:2: line longer than 255 characters" "auth key(s) loaded" \
    --keyfile "$tmp/keys_revoked_255.txt"
refusal "control: keyfile with a 255-character line loads 1 key" 1 "1 auth key(s) loaded from" "line longer" \
    --keyfile "$tmp/keys_ok.txt"
REXPECT="REFUSAL $rn/$rn passed"
echo "REFUSAL $rok/$rn passed"

echo "host_smoke: starting $BIN --seconds 30 --period-us 10000"
"$BIN" --seconds 30 --period-us 10000 >"$GLOG" 2>&1 &
GPID=$!

up=0
for _ in $(seq 1 100); do                 # up to 10 s
    if ! kill -0 "$GPID" 2>/dev/null; then
        echo "host_smoke: guard exited during start-up; its log:" >&2
        cat "$GLOG" >&2
        GPID=""
        echo "HOST-SMOKE FAIL (guard did not start)"
        exit 1
    fi
    if udp_bound 47800 && udp_bound 47802; then up=1; break; fi
    sleep 0.1
done
if [ "$up" != 1 ]; then
    echo "host_smoke: guard pid $GPID did not bind UDP 47800/47802 within 10 s; its log:" >&2
    cat "$GLOG" >&2
    echo "HOST-SMOKE FAIL (guard not up)"
    exit 1
fi
echo "host_smoke: guard pid $GPID is up"

python3 "$here/tools/smoke_guardd.py" 127.0.0.1 >"$SLOG" 2>&1
src=$?
cat "$SLOG"

# ---- timestamp phase (poisoned and future stamps): same guard, after smoke_guardd.py and outside it ----
# The smoke run has taught the guard its clock offset. This phase is another process, so both
# stamp with smoke_guardd.now_ns(): CLOCK_MONOTONIC, the guard's clock, which every process on the
# host shares (Apple's Python 3.9 starts time.monotonic_ns() at 0 in each process). t_sent >= 2^63
# (before a fix, a signed overflow: a UBSan build stops there) must be REJECT/STALE and must not
# move the offset. A stamp more than proposal_max_age (150 ms) ahead is REJECT/STALE (before a fix
# it was ACCEPT/OK) and lowers the offset; a lead of 100 ms is fresh and lowers it too (this pins
# the window rg_guardd passes). A sender clock step of +1 s gives one REJECT/STALE, then ACCEPT on
# the new clock; one proposal 10 s ahead makes the later ones STALE too, every one of them (the
# documented limit: the robot stops; the offset never moves back up).
python3 - "$here" >"$TLOG" 2>&1 <<'PY'
import socket, struct, sys, time
sys.path.insert(0, sys.argv[1] + "/tools")
from smoke_guardd import proposal, now_ns, DEC, REASON   # the smoke test's packet layout and clock
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx.bind(("127.0.0.1", 47801)); rx.settimeout(1.0)
B63, SEC, now = 1 << 63, 1_000_000_000, now_ns
st = {"seq": 1000, "ok": 0, "n": 0, "t_dec": 0}
def case(name, stamp, want):
    st["seq"] += 1; st["n"] += 1; seq = st["seq"]
    tx.sendto(struct.pack("<fff", 3.0, 1.0, 5.0), ("127.0.0.1", 47802)); time.sleep(0.02)
    tx.sendto(proposal(seq, 0.5, t=stamp() % (1 << 64)), ("127.0.0.1", 47800))
    got = "no decision"
    try:
        while True:   # skip a reply to another seq
            _m, rseq, tdec, dec, reason = struct.unpack_from("<IIQBB", rx.recv(256))
            if rseq == seq:
                st["t_dec"] = tdec
                got = f"{DEC[dec & 3]}/{REASON[reason] if reason < len(REASON) else reason}"
                break
    except socket.timeout:
        pass
    st["ok"] += got == want
    print(f"{'PASS' if got == want else 'FAIL'} timestamps: {name}: {got}" + ("" if got == want else f" (expected {want})"))
for _ in range(3):
    case("warm-up", now, "ACCEPT/OK")
case("t_sent = 2^63", lambda: B63, "REJECT/STALE")
case("t_sent = t_decided - 50 ms + 2^63 (the overflow poison)", lambda: st["t_dec"] - 50_000_000 + B63, "REJECT/STALE")
case("600 ms old, after the poison", lambda: now() - 600_000_000, "REJECT/STALE")
case("fresh, after the poison", now, "ACCEPT/OK")
case("100 ms ahead (inside the 150 ms window: fresh, the offset moves 100 ms down)", lambda: now() + 100_000_000, "ACCEPT/OK")
case("300 ms ahead (200 ms past the moved offset: outside the window)", lambda: now() + 300_000_000, "REJECT/STALE")
case("sender clock +1 s, first proposal (ahead of the window)", lambda: now() + SEC, "REJECT/STALE")
case("sender clock +1 s, next proposal (the offset moved down)", lambda: now() + SEC, "ACCEPT/OK")
case("old sender clock (1 s old now)", now, "REJECT/STALE")
case("10 s ahead of the new clock (one proposal)", lambda: now() + 11 * SEC, "REJECT/STALE")
for k in range(20):
    case(f"new clock after it, {k + 1}/20 (10 s old now: the documented limit)", lambda: now() + SEC, "REJECT/STALE")
print(f"TIMESTAMPS {st['ok']}/{st['n']} passed")
sys.exit(0 if st["ok"] == st["n"] else 1)
PY
tsrc=$?
cat "$TLOG"
TEXPECT="TIMESTAMPS 33/33 passed"

stop_guard
echo "host_smoke: guard log (last 20 lines):"
tail -n 20 "$GLOG"

if grep -qF "$EXPECT" "$SLOG" && [ "$rok" = "$rn" ] && grep -qF "$TEXPECT" "$TLOG"; then
    echo "HOST-SMOKE PASS ($EXPECT, $REXPECT, $TEXPECT, smoke_guardd.py exit $src)"
    exit 0
fi
echo "HOST-SMOKE FAIL (expected '$EXPECT', '$REXPECT' and '$TEXPECT', got REFUSAL $rok/$rn, smoke_guardd.py exit $src, timestamp phase exit $tsrc)"
exit 1
