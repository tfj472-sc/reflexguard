#!/bin/bash
# after_main.sh MAIN_PID FIRST_I_NOT_REPLAYED
# Runs on the VM after the main 9B eval (tools/ai_eval.py, thinking off):
#  1. waits for the main eval process to exit;
#  2. in the background: one QNX target session (flock ~/qnx_target.lock) replaying the recorded
#     samples with i >= FIRST_I_NOT_REPLAYED to rg_guardd (eval_replay_session.sh, guard n=91);
#  3. restarts the 9B with server-side thinking left on (LLM_THINKING=auto: no --reasoning flag)
#     and runs ONE thinking-on sample of the sponge scenario (vision, max 512 tokens, 175 s);
#  4. hands the server over to the next agent: stop, start 27b (6 threads), wait-ready.
set -u
mp=$1; first=$2
SRC=~/rg_ai/src; L=~/rg_ai/eval
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
while kill -0 $mp 2>/dev/null; do sleep 2; done
echo "[$(ts)] main eval exited"
M=$SRC/results/ai_eval_qwen9b_2026-11-30.jsonl
python3 -c "
import json,sys
rs=[json.loads(l) for l in open('$M') if l.strip()]
with open('$L/eval9b_rest.jsonl','w') as f:
    for r in rs:
        if r['i']>=$first: f.write(json.dumps(r)+'\n')
print('rest', sum(1 for r in rs if r['i']>=$first))"
nohup flock -w 240 ~/qnx_target.lock $L/eval_replay_session.sh 91 $L/eval9b_rest.jsonl \
    results/ai_eval_qwen9b_2026-11-30_qnx_replay_b 60 > $L/replay_session_91.log 2>&1 < /dev/null &
echo "[$(ts)] replay session 91 started in background (pid $!)"
~/rg_ai/llm_server.sh stop; echo "[$(ts)] stop 9b rc=$?"
LLM_THINKING=auto ~/rg_ai/llm_server.sh start 9b 6; echo "[$(ts)] start 9b thinking=auto rc=$?"
~/rg_ai/llm_server.sh wait-ready 120; echo "[$(ts)] wait-ready rc=$?"
cd $SRC && python3 tools/ai_eval.py --out results/ai_eval_qwen9b_2026-11-30_thinking_sponge \
    --scenarios sponge --modes vision --repeats 1 --thinking on --max-tokens 512 --timeout 175 \
    --deadline 06:59 --label "Qwen3.5-9B thinking ON (server without --reasoning off), sponge, latency sample"
echo "[$(ts)] thinking sample rc=$?"
~/rg_ai/llm_server.sh stop; echo "[$(ts)] stop rc=$?"
~/rg_ai/llm_server.sh start 27b 6; echo "[$(ts)] start 27b rc=$?"
~/rg_ai/llm_server.sh wait-ready 900; echo "[$(ts)] wait-ready 27b rc=$?"
~/rg_ai/llm_server.sh status
echo "[$(ts)] after_main done"
