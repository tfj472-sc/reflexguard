#!/bin/bash
# eval_replay_session.sh N IN_JSONL OUT_PREFIX GUARD_SECONDS
# One QNX target session for the 27B eval (the caller holds flock ~/qnx_target.lock):
# copy rg_guardd to a NEW unique name (/tmp/rg_guardd_ai_<N>), start it detached
# (--period-us 10000 --seconds S --keyfile --require-auth --no-sim-range, as in the live run),
# replay the RECORDED model outputs with tools/ai_eval.py --replay --qnx-ip (no model call;
# fresh seq + timestamp, planner-key HMAC), stop OUR guard by PID (checked with pidin),
# copy its log back. Never touches other programs; refuses if the binary name already exists.
set -u
n=$1; in=$2; out=$3; gsecs=$4
IP=192.168.122.146
O="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR -o ConnectTimeout=15"
SRC=~/rg_ai/src; L=~/rg_ai/eval27; mkdir -p $L/guard_logs
tag=rg_guardd_ai_$n
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
rsh() { sshpass -p qnxuser ssh $O qnxuser@$IP "$@"; }
ours() { rsh "echo qnxuser | sudo -S -p '' pidin -p $1 arg 2>/dev/null | grep -q /tmp/$tag"; }
echo "[$(ts)] session $n: replay $in -> $out, guard /tmp/$tag --seconds $gsecs"
if rsh "test -e /tmp/$tag"; then echo "/tmp/$tag already exists on the target: pick another N"; exit 11; fi
sshpass -p qnxuser scp $O $SRC/build/rg_guardd qnxuser@$IP:/tmp/$tag || { echo "scp guard failed"; exit 10; }
sshpass -p qnxuser scp $O $SRC/qnx/config/demo-keys.txt qnxuser@$IP:/tmp/rg_ai_keys_$n || { echo "scp keys failed"; exit 10; }
rsh "chmod +x /tmp/$tag; echo qnxuser | sudo -S -p '' sh -c 'nohup /tmp/$tag --period-us 10000 --seconds $gsecs --keyfile /tmp/rg_ai_keys_$n --require-auth --no-sim-range > /tmp/$tag.log 2>&1 & echo \$! > /tmp/$tag.pid'"
sleep 3
rsh "cat /tmp/$tag.pid; cat /tmp/$tag.log" > $L/guard_logs/${tag}_start.txt 2>&1
cat $L/guard_logs/${tag}_start.txt
pid=$(head -1 $L/guard_logs/${tag}_start.txt | tr -dc 0-9)
if ! grep -q "ports in=47800" $L/guard_logs/${tag}_start.txt || grep -qi "bind" $L/guard_logs/${tag}_start.txt; then
  echo "[$(ts)] guard did not start cleanly (ports busy?)"
  [ -n "$pid" ] && ours $pid && rsh "echo qnxuser | sudo -S -p '' kill -TERM $pid"
  exit 20
fi
echo "[$(ts)] guard pid $pid; replay starts"
( cd $SRC && python3 tools/ai_eval.py --replay $in --out $out --qnx-ip $IP --keyfile qnx/config/demo-keys.txt \
    --label "QNX target replay of recorded Qwen3.8-27B outputs (no model call)" ) > $L/replay_$n.log 2>&1
rc=$?
echo "[$(ts)] replay rc=$rc"; tail -4 $L/replay_$n.log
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
tail -3 $L/guard_logs/${tag}.log
exit $rc
