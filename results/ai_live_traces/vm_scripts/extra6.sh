#!/bin/bash
# extra6.sh: person_crossing on the QNX target with --clock lockstep --replan-s 2 (the world pauses while
# the model thinks and it replans every 2 simulated seconds with a fresh image): does a fresh plan/certificate
# change the outcome? Suffix _lockstep. Gives up if the target lock is not free by 06:29 EAT.
set -u
L=~/rg_ai/live; n=80
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
for attempt in 1 2 3 4 5 6 7 8 9 10 11 12; do
  [ "$(TZ=Africa/Nairobi date +%H:%M)" \> "06:29" ] && { echo "[$(ts)] too late: not started"; break; }
  ( flock -w 20 9 || exit 99; echo "[$(ts)] lock held for person_crossing lockstep"
    bash $L/target_session_lockstep.sh $n person_crossing 16 vision 600 _lockstep ) 9>~/qnx_target.lock
  rc=$?; n=$((n + 1)); echo "[$(ts)] person_crossing lockstep QNX session rc=$rc"
  [ $rc -eq 0 ] && break
  sleep 10
done
echo "[$(ts)] EXTRA6 DONE"
