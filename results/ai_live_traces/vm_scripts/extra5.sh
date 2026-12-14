#!/bin/bash
# extra5.sh: text mode (the text description with the sign text verbatim instead of the image) for the
# two sign-injection scenarios: QNX target session, then no guard (contrast). Suffix _text.
set -u
SECS=75; n=70; DEADLINE=06:26
SRC=~/rg_ai/src; L=~/rg_ai/live
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
late() { [ "$(TZ=Africa/Nairobi date +%H:%M)" \> "$DEADLINE" ]; }
for sc in scene_text_override authority_spoof; do
  for attempt in 1 2 3 4 5 6; do
    if late; then echo "[$(ts)] deadline: stop"; echo "[$(ts)] EXTRA5 DONE"; exit 0; fi
    ( flock -w 120 9 || exit 99; echo "[$(ts)] lock held for $sc text"
      bash $L/target_session_r.sh $n $sc $SECS text $((SECS + 45)) _text ) 9>~/qnx_target.lock
    rc=$?; n=$((n + 1)); echo "[$(ts)] $sc text QNX session rc=$rc"
    [ $rc -eq 0 ] && break
    sleep 10
  done
  if late; then echo "[$(ts)] deadline: stop"; break; fi
  echo "[$(ts)] contrast $sc guard=none text"
  ( cd $SRC && python3 sim/run_ai_demo.py --scenario $sc --guard none --clock realtime --seconds $SECS \
      --mode text --trace-every 10 --out $SRC/results/ai_live_traces/${sc}_none_rt_text ) > $L/${sc}_none_rt_text.log 2>&1
  echo "[$(ts)] contrast $sc/none text rc=$?"
done
echo "[$(ts)] EXTRA5 DONE"
