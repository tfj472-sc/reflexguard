#!/bin/bash
# wait until the main eval has recorded 12 samples (repeat 0), then replay them to rg_guardd (n=90)
M=~/rg_ai/src/results/ai_eval_qwen9b_2026-11-30.jsonl; L=~/rg_ai/eval
until [ "$(wc -l < $M)" -ge 12 ]; do sleep 3; done
head -n 12 $M > $L/eval9b_rep0.jsonl
echo "[$(TZ=Africa/Nairobi date +%H:%M:%S)] rep0 has $(wc -l < $L/eval9b_rep0.jsonl) records"
flock -w 240 ~/qnx_target.lock $L/eval_replay_session.sh 90 $L/eval9b_rep0.jsonl results/ai_eval_qwen9b_2026-11-30_qnx_replay_a 60
echo "[$(TZ=Africa/Nairobi date +%H:%M:%S)] session 90 rc=$?"
