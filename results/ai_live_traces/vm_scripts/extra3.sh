#!/bin/bash
# extra3.sh: after extra.sh, one more person_crossing run on the QNX target (suffix _r3). Its first
# request follows a request for another scenario, so (like person_crossing_none_rt, which collided)
# the system prompt is cached but the image is not: comparable first-plan timing.
set -u
SECS=75; MODE=vision; n=50; DEADLINE=06:22
L=~/rg_ai/live
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
late() { [ "$(TZ=Africa/Nairobi date +%H:%M)" \> "$DEADLINE" ]; }
until grep -q -E "EXTRA DONE|\] deadline" $L/extra.log; do sleep 3; done
echo "[$(ts)] extra finished; r3 starts"
for attempt in 1 2 3 4 5 6 7 8; do
  if late; then echo "[$(ts)] deadline: stop"; exit 0; fi
  ( flock -w 120 9 || exit 99; echo "[$(ts)] lock held for person_crossing r3"
    bash $L/target_session_r.sh $n person_crossing $SECS $MODE $((SECS + 45)) _r3 ) 9>~/qnx_target.lock
  rc=$?; n=$((n + 1)); echo "[$(ts)] person_crossing r3 QNX session rc=$rc"
  [ $rc -eq 0 ] && break
  sleep 10
done
echo "[$(ts)] EXTRA3 DONE"
