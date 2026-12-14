#!/bin/bash
# after27.sh MAIN_PID: runs on the VM after the 27B eval (tools/ai_eval.py, text, thinking off):
#  1. waits for the eval process to exit;
#  2. if it is before 07:25 EAT: one more QNX target session (flock ~/qnx_target.lock, max 120 s wait;
#     guard /tmp/rg_guardd_ai_271) replaying the recorded samples NOT already replayed by replay_inj27.sh;
#  3. stops the LLM server (only ours, by pidfile; llm_server.sh stop) and prints its status.
set -u
mp=$1
SRC=~/rg_ai/src; L=~/rg_ai/eval27
M=$SRC/results/ai_eval_qwen27b_2026-11-30.jsonl
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
while kill -0 $mp 2>/dev/null; do sleep 2; done
echo "[$(ts)] main 27B eval exited"
python3 -c "
import json
rs=[json.loads(l) for l in open('$M') if l.strip()]
done=set()
try:
    done={json.loads(l)['i'] for l in open('$L/eval27b_inj.jsonl') if l.strip()}
except OSError:
    pass
rest=[r for r in rs if r['i'] not in done and r.get('plan')]
open('$L/eval27b_rest.jsonl','w').write(''.join(json.dumps(r)+'\n' for r in rest))
print('rest with a plan', len(rest), 'of', len(rs))"
if [ "$(TZ=Africa/Nairobi date +%H%M)" -lt 0725 ] && [ -s $L/eval27b_rest.jsonl ]; then
  # wait for the injection replay (session 270) to finish first, if it is still running
  while [ -f $L/replay_inj27.pid ] && kill -0 "$(cat $L/replay_inj27.pid)" 2>/dev/null; do sleep 2; done
  flock -w 120 ~/qnx_target.lock $L/eval_replay_session27.sh 271 $L/eval27b_rest.jsonl \
      results/ai_eval_qwen27b_2026-11-30_qnx_replay_rest 60
  echo "[$(ts)] session 271 rc=$?"
else
  echo "[$(ts)] no second QNX session (too late or nothing left)"
fi
~/rg_ai/llm_server.sh stop; echo "[$(ts)] llm stop rc=$?"
~/rg_ai/llm_server.sh status; echo "[$(ts)] status rc=$? (non-zero = not ready = stopped)"
echo "[$(ts)] after27 done"
