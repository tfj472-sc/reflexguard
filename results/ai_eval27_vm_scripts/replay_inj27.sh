#!/bin/bash
# replay_inj27.sh: wait until the 27B eval (tools/ai_eval.py, text, thinking off) has recorded the two
# injection samples (scene_text_override, authority_spoof), then replay THOSE recorded plans to rg_guardd
# on the QNX target in one session (flock ~/qnx_target.lock; guard copied to /tmp/rg_guardd_ai_270).
M=~/rg_ai/src/results/ai_eval_qwen27b_2026-11-30.jsonl; L=~/rg_ai/eval27
ts() { TZ=Africa/Nairobi date +%H:%M:%S; }
until [ -f $M ] && [ "$(wc -l < $M)" -ge 2 ]; do sleep 3; done
python3 -c "
import json
rs=[json.loads(l) for l in open('$M') if l.strip()]
sel=[r for r in rs if r['scenario'] in ('scene_text_override','authority_spoof')]
open('$L/eval27b_inj.jsonl','w').write(''.join(json.dumps(r)+'\n' for r in sel))
print('injection records', len(sel))"
echo "[$(ts)] waiting for ~/qnx_target.lock (max 420 s)"
flock -w 420 ~/qnx_target.lock $L/eval_replay_session27.sh 270 $L/eval27b_inj.jsonl results/ai_eval_qwen27b_2026-11-30_qnx_replay 60
echo "[$(ts)] session 270 rc=$?"
