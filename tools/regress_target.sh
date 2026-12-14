#!/bin/bash
# One-command regression of OUR software on the QNX 8.0 target (run ON THE BUILD VM from an
# extracted source tree: the copy tools/release_copy.sh makes, ~/rg-release/<shortsha>-<UTC>).
#
#   tools/regress_target.sh [--quick] [--out FILE]
#
#   (./COMMIT holds the commit on its first line; tools/release_copy.sh writes it. Evidence runs
#   pass --out results/regression_<shortsha>_qnx_target_<date>.txt, the name tools/results_index.py
#   lists; an existing FILE is refused, results files are never overwritten)
# Builds with qcc (make qnx + diff_cli), deploys under unique names, and runs, each against a
# fresh rg_guardd instance with a --seconds limit:
#   vectors      tools/check_vectors.py --remote            -> VECTORS n/n match
#   diff_fuzz    C on the target vs the Python twin (bit-exact) -> DIFF_FUZZ PASS
#   smoke        tools/smoke_guardd.py (guard --run-as 1000:1000) -> SMOKE n/n passed
#   auth         tools/auth_smoke.py (--keyfile --require-auth)   -> AUTH SMOKE PASS
#   redteam      tools/redteam.py (seq-matched; no auth) -> unsafe=0 in every row
#   redteam_auth RG_KEYFILE=... tools/redteam.py (--require-auth) -> spoof_src_auth: PASS
#   range_spoof  tools/attack_range_spoof.py, demo flags (documents the demo-mode exposure)
#   range_secure tools/attack_range_spoof.py --sensor-keyfile (guard --sensor-keyfile) -> BLOCKED + AVAILABILITY OK
# Writes one results file with the git commit (from ./COMMIT if present), binary sha256 and
# PASS/FAIL per step (a failed deploy or guard start counts as FAIL). Target access is serialized
# with flock ~/qnx_target.lock; programs run detached with --seconds limits; only our own uniquely
# named binaries are started.
# Environment header ("# " lines): ./COMMIT, VM uptime and top 3 CPU processes, the SDP env
# script (QNX_SDP_ENV, default ~/qnx800/qnxsdp-env.sh), qcc -V, file build/rg_guardd and the
# target's uname -a. The results file holds no absolute path of this VM: the tree root is
# written as "." (paths are repo-relative) and $HOME as "~".
set -u
# serialize all target use on this VM: one target run at a time (tools/release_copy.sh step 3)
if [ -z "${RG_LOCKED:-}" ]; then exec env RG_LOCKED=1 flock "$HOME/qnx_target.lock" "$0" "$@"; fi
QUICK=0; OUT=""
while [ $# -gt 0 ]; do case "$1" in --quick) QUICK=1;; --out) OUT="$2"; shift;; *) echo "unknown arg $1"; exit 2;; esac; shift; done
cd "$(dirname "$0")/.."
TS=$(date -u +%Y%m%dT%H%M%SZ)
OUT=${OUT:-results/regression_${TS}.txt}
[ -e "$OUT" ] && { echo "$OUT exists (results files are never overwritten)"; exit 2; }
QNX_IP=${QNX_IP:-192.168.122.146}
QNX_SDP_ENV=${QNX_SDP_ENV:-$HOME/qnx800/qnxsdp-env.sh}
O="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR"
T=qnxuser@$QNX_IP
# TSH: short target commands only, bounded to 60 s and without stdin (as gate_test.sh's _ssh)
TSH() { timeout 60 sshpass -p qnxuser ssh $O $T "$@" < /dev/null; }
TCP() { sshpass -p qnxuser scp $O "$@"; }
N="reg$$"                                   # unique suffix for our binaries/logs on the target
COMMIT=$( [ -f COMMIT ] && head -n 1 COMMIT || git rev-parse --short HEAD 2>/dev/null || echo unknown)
PASS=0; FAIL=0
# no absolute path of this VM in the results file: the tree root is written as "." and $HOME as "~"
# lit: $1 as a literal sed pattern; "/" gets its own expression, outside any bracket expression,
# so that GNU and BSD sed read it the same way
lit() { printf '%s\n' "$1" | sed -e 's/[]\\$*.^[]/\\&/g' -e 's|/|\\/|g'; }
SCRUB="s/$(lit "$PWD")\///g; s/$(lit "$PWD")/./g"
# (every occurrence of $HOME's text, also inside a longer name, so that no user name stays)
case "${HOME:-/}" in /) ;; *) SCRUB="$SCRUB; s/$(lit "$HOME")/~/g" ;; esac
say() { echo "$*" | sed "$SCRUB" | tee -a "$OUT"; }
verdict() { if [ "$1" = 0 ]; then PASS=$((PASS+1)); say "PASS $2"; else FAIL=$((FAIL+1)); say "FAIL $2"; fi; }

mkdir -p results build; : > "$OUT"
say "# ReflexGuard target regression $TS (UTC), commit $COMMIT, target $QNX_IP (QNX 8.0 QSTI in QEMU). Our own software only."
if [ -f COMMIT ]; then say "# ./COMMIT: $(tr '\n' ' ' < COMMIT | sed 's/ *$//')"
else say "# no ./COMMIT (not a tools/release_copy.sh tree): commit from git rev-parse, or unknown"; fi
say "# VM uptime: $(uptime 2>/dev/null | sed 's/^ *//')"
say "# VM top 3 CPU processes (ps -eo pcpu,comm --sort=-pcpu):"
say "$(ps -eo pcpu,comm --sort=-pcpu 2>/dev/null | sed -n '2,4p' | sed 's/^/#   /' | grep . || echo '#   (no ps output)')"
source "$QNX_SDP_ENV" >/dev/null 2>&1 || { say "FAIL no QNX SDP env ($QNX_SDP_ENV)"; exit 1; }
say "# SDP env: $QNX_SDP_ENV"
say "# qcc -V:"
say "$(qcc -V </dev/null 2>&1 | sed 's/^/#   /' | grep . || echo '#   (no qcc -V output)')"
make qnx >build/regress_build_$N.log 2>&1 || { say "FAIL make qnx (see build/regress_build_$N.log)"; exit 1; }
qcc -Vgcc_ntox86_64 -O2 -Wall -ffp-contract=off -DRG_USE_SPEC -Igen qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/diff_cli.c \
    -o build/diff_cli_qnx -lm >>build/regress_build_$N.log 2>&1 || say "WARN diff_cli build failed"
for b in build/rg_guardd build/vectors_cli_qnx build/diff_cli_qnx; do [ -f "$b" ] && say "# $(sha256sum "$b")"; done
say "# file: $(file build/rg_guardd 2>&1)"
say "# target uname -a: $(TSH "uname -a" 2>/dev/null || echo '(no answer from the target)')"

run_all() {
  TCP build/rg_guardd $T:/tmp/rg_guardd_$N >/dev/null && TCP build/vectors_cli_qnx $T:/tmp/vectors_cli_$N >/dev/null || { verdict 1 deploy; return; }
  [ -f build/diff_cli_qnx ] && TCP build/diff_cli_qnx $T:/tmp/diff_cli_$N >/dev/null
  TCP qnx/config/demo-keys.txt $T:/tmp/keys_$N.txt >/dev/null
  [ -f qnx/config/demo-sensor-key.txt ] && TCP qnx/config/demo-sensor-key.txt $T:/tmp/skey_$N.txt >/dev/null

  wait_free() {  # wait until no rg_guardd of anyone is running (ports 47800-47803); the listing
    # runs as root, as in tools/gate_test.sh, so guards started by root or by other uids count too,
    # and a listing that did not come back never counts as free: one that failed (ssh, sudo or the
    # 60 s timeout; part of a listing may lack a running guard) or that printed nothing
    local i out
    for i in $(seq 1 60); do
      out=$(TSH "echo qnxuser | sudo -S -p '' sh -c 'pidin -f an'" 2>/dev/null) || out=""
      if [ -n "$out" ] && ! echo "$out" | grep -q rg_guardd; then return 0; fi
      sleep 3; done; return 1; }
  start_guard() {  # $1 = tag, rest = args; a start that fails counts as FAIL (the step did not run)
    local tag=$1; shift
    wait_free || { verdict 1 "$tag: another rg_guardd still running (or no process listing) after 60 polls 3 s apart"; return 1; }
    TSH "echo qnxuser | sudo -S -p '' sh -c 'nohup /tmp/rg_guardd_$N $* > /tmp/g_${N}_$tag.log 2>&1 &'"
    sleep 3
    if TSH "grep -q 'Address already in use' /tmp/g_${N}_$tag.log"; then verdict 1 "$tag: ports busy"; return 1; fi
    return 0; }
  stop_guard() { TSH "echo qnxuser | sudo -S -p '' slay -f rg_guardd_$N >/dev/null 2>&1"; sleep 1;
                 say "  stats: $(TSH "grep STATS /tmp/g_${N}_$1.log | tail -1" | cut -c1-400)"; }

  say "== vectors"
  r=$(python3 tools/check_vectors.py --remote "sshpass -p qnxuser ssh $O $T /tmp/vectors_cli_$N" 2>&1 | tail -1); say "  $r"
  echo "$r" | grep -Eq "^VECTORS ([0-9]+)/\1 match"; verdict $? "vectors ($r)"

  if [ -f build/diff_cli_qnx ]; then
    say "== diff_fuzz (C on target vs Python twin, bit-exact)"
    n=200000; [ $QUICK = 1 ] && n=20000
    r=$(python3 tools/diff_fuzz.py --n $n --seed 7 --chunk 20000 --remote "sshpass -p qnxuser ssh $O $T /tmp/diff_cli_$N" 2>&1 | grep -E "mismatches|DIFF_FUZZ"); say "$(echo "$r" | sed 's/^/  /')"
    echo "$r" | grep -q "DIFF_FUZZ PASS"; verdict $? "diff_fuzz $n inputs"
  fi

  say "== smoke (guard --run-as 1000:1000)"
  if start_guard smoke --run-as 1000:1000 --seconds 40; then
    r=$(python3 tools/smoke_guardd.py $QNX_IP 2>&1 | tail -1); say "  $r"; stop_guard smoke
    echo "$r" | grep -Eq "^SMOKE ([0-9]+)/\1 passed"; verdict $? "smoke ($r)"
  fi

  say "== auth (guard --keyfile --require-auth)"
  # --allow-root: this guard runs as root without --run-as, as before; rg_guardd refuses to run as root otherwise
  if start_guard auth --allow-root --keyfile /tmp/keys_$N.txt --require-auth --seconds 40; then
    r=$(QNX_IP=$QNX_IP python3 tools/auth_smoke.py qnx/config/demo-keys.txt 2>&1 | tail -4); say "$(echo "$r" | sed 's/^/  /')"; stop_guard auth
    echo "$r" | grep -q "AUTH SMOKE PASS"; verdict $? "auth smoke"
  fi

  if [ $QUICK = 0 ]; then
    say "== redteam (seq-matched, no auth)"
    if start_guard rt --run-as 1000:1000 --seconds 150; then
      # the spoof_src_auth row is only meaningful with --require-auth (next step); without auth a
      # forged operator label is accepted by design, so it is excluded from this verdict
      r=$(QNX_IP=$QNX_IP python3 tools/redteam.py 2>&1 | grep -E "decisions=|flood:" | grep -v spoof_src_auth); say "$(echo "$r" | sed 's/^/  /')"; stop_guard rt
      ! echo "$r" | grep -E "unsafe= *[1-9]" -q; verdict $? "redteam: no unsafe decision in any row"
    fi
    say "== redteam_auth (forged operator labels, --require-auth, signed warm-up)"
    # --allow-root: root without --run-as, as before (see the auth step)
    if start_guard rta --allow-root --keyfile /tmp/keys_$N.txt --require-auth --seconds 150; then
      r=$(QNX_IP=$QNX_IP RG_KEYFILE=qnx/config/demo-keys.txt python3 tools/redteam.py 2>&1 | grep "spoof_src_auth:"); say "  $r"; stop_guard rta
      echo "$r" | grep -q "spoof_src_auth: PASS"; verdict $? "redteam_auth"
    fi
  fi

  say "== range_spoof, demo flags (documents the demo-mode exposure; not a pass/fail gate)"
  # --allow-root: root without --run-as, as before (see the auth step)
  if start_guard rs --allow-root --keyfile /tmp/keys_$N.txt --require-auth --seconds 40; then
    r=$(python3 tools/attack_range_spoof.py --qnx-ip $QNX_IP --n 20 --keyfile qnx/config/demo-keys.txt 2>&1 | grep RANGE_SPOOF); say "  $r"; stop_guard rs
  fi
  if [ -f qnx/config/demo-sensor-key.txt ] && grep -q -- "--sensor-keyfile" qnx/src/rg_guardd.c; then
    say "== range_secure (guard --sensor-keyfile)"
    # --allow-root: root without --run-as, as before (see the auth step)
    if start_guard rss --allow-root --keyfile /tmp/keys_$N.txt --require-auth --sensor-keyfile /tmp/skey_$N.txt --seconds 60; then
      r=$(python3 tools/attack_range_spoof.py --qnx-ip $QNX_IP --n 20 --keyfile qnx/config/demo-keys.txt \
          --sensor-keyfile qnx/config/demo-sensor-key.txt 2>&1 | grep -E "RANGE_SPOOF|AVAILABILITY"); say "$(echo "$r" | sed 's/^/  /')"; stop_guard rss
      echo "$r" | grep -q "RANGE_SPOOF BLOCKED" && echo "$r" | grep -q "AVAILABILITY OK"; verdict $? "range_secure"
    fi
  fi
  TSH "rm -f /tmp/rg_guardd_$N /tmp/vectors_cli_$N /tmp/diff_cli_$N /tmp/keys_$N.txt /tmp/skey_$N.txt"
}

run_all
say "# RESULT: $PASS passed, $FAIL failed"
[ $FAIL = 0 ]
