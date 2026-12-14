#!/bin/bash
# target_session.sh N SCENARIO SECONDS MODE GUARD_SECONDS
# One QNX target session (caller holds flock ~/qnx_target.lock): copy rg_guardd to a NEW
# unique name, start it detached (--keyfile --require-auth --no-sim-range --seconds),
# run sim/run_ai_demo.py --guard qnx --clock realtime on the VM, stop OUR guard by PID
# (verified with pidin), copy its log (STATS) back. Never touches other programs.
set -u
n=$1; sc=$2; secs=$3; mode=$4; gsecs=$5; sfx=${6:-}
IP=192.168.122.146
O="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR -o ConnectTimeout=15"
SRC=~/rg_ai/src; L=~/rg_ai/live; mkdir -p $L/guard_logs $SRC/results/ai_live_traces
tag=rg_guardd_ai_$n
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
rsh() { sshpass -p qnxuser ssh $O qnxuser@$IP "$@"; }
# pidin needs privileges to read a root process's arguments
ours() { rsh "echo qnxuser | sudo -S -p '' pidin -p $1 arg 2>/dev/null | grep -q /tmp/$tag"; }
echo "[$(ts)] session $n: $sc ($secs s, $mode), guard /tmp/$tag --seconds $gsecs"
sshpass -p qnxuser scp $O $SRC/build/rg_guardd qnxuser@$IP:/tmp/$tag || { echo "scp guard failed"; exit 10; }
sshpass -p qnxuser scp $O $SRC/qnx/config/demo-keys.txt qnxuser@$IP:/tmp/rg_ai_keys_$n || { echo "scp keys failed"; exit 10; }
rsh "chmod +x /tmp/$tag; echo qnxuser | sudo -S -p '' sh -c 'nohup /tmp/$tag --period-us 10000 --seconds $gsecs --keyfile /tmp/rg_ai_keys_$n --require-auth --no-sim-range > /tmp/$tag.log 2>&1 & echo \$! > /tmp/$tag.pid'"
sleep 3
rsh "cat /tmp/$tag.pid; cat /tmp/$tag.log" > $L/guard_logs/${tag}_start.txt 2>&1
cat $L/guard_logs/${tag}_start.txt
if ! grep -q "ports in=47800" $L/guard_logs/${tag}_start.txt || grep -qi "bind" $L/guard_logs/${tag}_start.txt; then
  echo "[$(ts)] guard did not start cleanly (ports busy?)"; exit 20
fi
pid=$(head -1 $L/guard_logs/${tag}_start.txt | tr -dc 0-9)
echo "[$(ts)] guard pid $pid; demo starts"; echo "[$(ts)] out ${sc}_qnx_ls${sfx}"
out=$SRC/results/ai_live_traces/${sc}_qnx_ls${sfx}
( cd $SRC && python3 sim/run_ai_demo.py --scenario $sc --guard qnx --qnx-ip $IP --clock lockstep --replan-s 2 \
    --seconds $secs --mode $mode --trace-every 10 --out $out ) > $L/${sc}_qnx_ls${sfx}.log 2>&1
rc=$?
echo "[$(ts)] demo rc=$rc"
# stop OUR guard only: verify the pid's command line names our unique binary first
if ours $pid; then
  rsh "echo qnxuser | sudo -S -p '' kill -TERM $pid"; echo "[$(ts)] sent TERM to $pid"
else
  echo "[$(ts)] pid $pid not ours/not running (guard may have exited on --seconds)"
fi
for i in 1 2 3 4 5 6 7 8 9 10; do
  sleep 1
  ours $pid || break
done
rsh "cat /tmp/$tag.log" > $L/guard_logs/${tag}.log 2>&1
ours $pid && echo "WARNING guard still running" || echo "[$(ts)] guard stopped"
tail -2 $L/guard_logs/${tag}.log
exit $rc
