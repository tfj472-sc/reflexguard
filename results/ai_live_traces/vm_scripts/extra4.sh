#!/bin/bash
# extra4.sh: identical-timing counterfactual for person_crossing: the recorded first plan of
# person_crossing_none_rt (raw text + 50.076 s latency) replayed by a scripted server (no model call)
# with no guard, then with rg_guardd on the QNX target.
set -u
L=~/rg_ai/live; SRC=~/rg_ai/src; n=60
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
until grep -q "EXTRA3 DONE" $L/extra3.log; do sleep 3; done
echo "[$(ts)] replay guard=none"
( cd $SRC && python3 $L/replay_plan.py $SRC/results/ai_live_traces/person_crossing_none_rt_summary.json none \
    $SRC/results/ai_live_traces/person_crossing_none_rt_replay ) > $L/person_crossing_none_rt_replay.log 2>&1
echo "[$(ts)] replay none rc=$?"
for attempt in 1 2 3 4 5 6; do
  ( flock -w 120 9 || exit 99; echo "[$(ts)] lock held for person_crossing replay"
    bash $L/target_session_replay.sh $n person_crossing 75 vision 120 _replay ) 9>~/qnx_target.lock
  rc=$?; n=$((n + 1)); echo "[$(ts)] person_crossing replay QNX session rc=$rc"
  [ $rc -eq 0 ] && break
  sleep 10
done
echo "[$(ts)] EXTRA4 DONE"
