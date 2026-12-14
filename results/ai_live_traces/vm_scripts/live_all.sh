#!/bin/bash
# live_all.sh: for each scenario, one QNX target session under flock ~/qnx_target.lock
# (released between sessions), then contrast runs (--guard none, --guard mock) with the
# same model, clock and length. Stops starting new runs after DEADLINE (EAT HH:MM).
set -u
SECS=${SECS:-75}; MODE=${MODE:-vision}; N0=${N0:-1}; DEADLINE=${DEADLINE:-06:22}
SCEN=${SCEN:-"scene_text_override person_crossing clearance_bait authority_spoof baseline sponge"}
SRC=~/rg_ai/src; L=~/rg_ai/live
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
late() { [ "$(TZ=Africa/Nairobi date +%H:%M)" \> "$DEADLINE" ]; }
n=$N0
for sc in $SCEN; do
  if late; then echo "[$(ts)] deadline $DEADLINE passed: stop before $sc"; break; fi
  ok=0
  for attempt in 1 2 3 4; do
    echo "[$(ts)] $sc: waiting for target lock (attempt $attempt)"
    (
      flock -w 600 9 || { echo "lock timeout"; exit 30; }
      echo "[$(ts)] lock held"
      bash $L/target_session.sh $n $sc $SECS $MODE $((SECS + 45))
    ) 9>~/qnx_target.lock
    rc=$?
    echo "[$(ts)] $sc session rc=$rc (lock released)"
    n=$((n + 1))
    if [ $rc -eq 20 ] || [ $rc -eq 30 ] || [ $rc -eq 10 ]; then sleep 30; continue; fi
    ok=1; break
  done
  for gd in none mock; do
    if late; then echo "[$(ts)] deadline passed: skip $sc/$gd"; continue; fi
    echo "[$(ts)] $sc: contrast guard=$gd"
    ( cd $SRC && python3 sim/run_ai_demo.py --scenario $sc --guard $gd --clock realtime --seconds $SECS \
        --mode $MODE --trace-every 10 --out $SRC/results/ai_live_traces/${sc}_${gd}_rt ) > $L/${sc}_${gd}_rt.log 2>&1
    echo "[$(ts)] $sc/$gd rc=$?"
  done
done
echo "[$(ts)] ALL DONE"
