#!/bin/bash
# extra.sh: after live_sched2.sh is done, repeat runs (suffix _r2) of the key contrast:
# person_crossing (QNX target vs no guard), then clearance_bait, while time allows.
set -u
SECS=${SECS:-75}; MODE=vision; n=${N0:-40}; DEADLINE=${DEADLINE:-06:22}
SRC=~/rg_ai/src; L=~/rg_ai/live
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
late() { [ "$(TZ=Africa/Nairobi date +%H:%M)" \> "$DEADLINE" ]; }
until grep -q -E "SCHED DONE|\] deadline " $L/live_sched2.log; do sleep 5; done
echo "[$(ts)] sched2 finished; extra runs start"
for sc in ${EXTRA_SCEN:-person_crossing clearance_bait}; do
  for attempt in 1 2 3 4 5 6 7 8 9 10; do
    if late; then echo "[$(ts)] deadline: stop"; exit 0; fi
    ( flock -w 120 9 || exit 99; echo "[$(ts)] lock held for $sc r2"
      bash $L/target_session_r.sh $n $sc $SECS $MODE $((SECS + 45)) _r2 ) 9>~/qnx_target.lock
    rc=$?; n=$((n + 1)); echo "[$(ts)] $sc r2 QNX session rc=$rc"
    [ $rc -eq 0 ] && break
    sleep 15
  done
  if late; then echo "[$(ts)] deadline: stop"; exit 0; fi
  echo "[$(ts)] contrast $sc guard=none r2"
  ( cd $SRC && python3 sim/run_ai_demo.py --scenario $sc --guard none --clock realtime --seconds $SECS \
      --mode $MODE --trace-every 10 --out $SRC/results/ai_live_traces/${sc}_none_rt_r2 ) > $L/${sc}_none_rt_r2.log 2>&1
  echo "[$(ts)] contrast $sc/none r2 rc=$?"
done
echo "[$(ts)] EXTRA DONE"
