#!/bin/bash
# live_sched.sh: one job at a time (the LLM server has a single slot). A QNX target session
# runs whenever ~/qnx_target.lock is free (non-blocking try, released after each session);
# while another agent holds the target, the contrast runs (--guard none / mock) go first.
# No new job starts after DEADLINE (EAT HH:MM).
set -u
SECS=${SECS:-75}; MODE=${MODE:-vision}; n=${N0:-10}; DEADLINE=${DEADLINE:-06:22}
QNX_Q=(${QNX_SCEN:-person_crossing clearance_bait authority_spoof baseline sponge})
CON_Q=()
for sc in ${CON_SCEN:-person_crossing clearance_bait authority_spoof baseline sponge}; do CON_Q+=("$sc:none" "$sc:mock"); done
SRC=~/rg_ai/src; L=~/rg_ai/live
declare -A FAILS
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
late() { [ "$(TZ=Africa/Nairobi date +%H:%M)" \> "$DEADLINE" ]; }
contrast() {
  local sc=${1%%:*} gd=${1##*:}
  echo "[$(ts)] contrast $sc guard=$gd"
  ( cd $SRC && python3 sim/run_ai_demo.py --scenario $sc --guard $gd --clock realtime --seconds $SECS \
      --mode $MODE --trace-every 10 --out $SRC/results/ai_live_traces/${sc}_${gd}_rt ) > $L/${sc}_${gd}_rt.log 2>&1
  echo "[$(ts)] contrast $sc/$gd rc=$?"
}
while [ ${#QNX_Q[@]} -gt 0 ] || [ ${#CON_Q[@]} -gt 0 ]; do
  if late; then echo "[$(ts)] deadline $DEADLINE: stop (left: qnx=${QNX_Q[*]:-} contrast=${CON_Q[*]:-})"; break; fi
  if [ ${#QNX_Q[@]} -gt 0 ]; then
    sc=${QNX_Q[0]}
    ( flock -n 9 || exit 99; echo "[$(ts)] lock held for $sc"
      bash $L/target_session.sh $n $sc $SECS $MODE $((SECS + 45)) ) 9>~/qnx_target.lock
    rc=$?
    if [ $rc -ne 99 ]; then
      n=$((n + 1)); echo "[$(ts)] $sc QNX session rc=$rc (lock released)"
      if [ $rc -eq 0 ]; then QNX_Q=("${QNX_Q[@]:1}"); continue; fi
      if [ $rc -ne 20 ]; then            # 20 = guard ports busy (another program): wait, never kill it
        FAILS[$sc]=$(( ${FAILS[$sc]:-0} + 1 ))
        if [ ${FAILS[$sc]} -ge 3 ]; then echo "[$(ts)] $sc: giving up on the target"; QNX_Q=("${QNX_Q[@]:1}"); fi
      fi
    fi
  fi
  if [ ${#CON_Q[@]} -gt 0 ]; then contrast "${CON_Q[0]}"; CON_Q=("${CON_Q[@]:1}"); continue; fi
  echo "[$(ts)] target busy (lock held by another session); waiting"; sleep 15
done
echo "[$(ts)] SCHED DONE"
