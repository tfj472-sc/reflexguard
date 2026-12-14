#!/bin/bash
# Download the approved models into ~/models (resume with -C -), verify sha256 against the HF LFS oid.
# 9B Q4_K_M + its mmproj first; then the 27B Q4_K_M with a >= 5 GB free-disk guard.
set -u
M=~/models; mkdir -p $M; cd $M
MIN_FREE=$((5*1024*1024*1024))
log(){ echo "$(date -u +%FT%TZ) $*"; }
avail(){ df -B1 --output=avail $M | tail -1 | tr -d ' '; }
verify(){ local out=$1 sha=$2
  local s; s=$(nice -n 15 sha256sum "$out" | cut -d' ' -f1)
  if [ "$s" = "$sha" ]; then log "SHA256_OK $out $s"; echo "$sha  $out" >> $M/SHA256SUMS.verified; return 0
  else log "SHA256_MISMATCH $out got=$s want=$sha"; return 1; fi; }
dl(){ local url=$1 out=$2 sha=$3 size=$4 guard=${5:-0}
  local have=0; [ -f "$out" ] && have=$(stat -c %s "$out")
  if [ "$have" = "$size" ]; then log "ALREADY $out"; verify "$out" "$sha"; return $?; fi
  local need=$((size-have)) a; a=$(avail)
  if [ "$guard" = 1 ] && [ $((a-need)) -lt $MIN_FREE ]; then log "SKIP_DISK $out need=$need avail=$a"; return 2; fi
  local tries=0 t0; t0=$(date +%s)
  log "START $out size=$size have=$have avail=$a url=$url"
  while :; do
    curl -L --fail -C - --retry 5 --retry-delay 5 -sS -o "$out" "$url" &
    local pid=$!
    echo $pid > $M/.curl.pid
    while kill -0 $pid 2>/dev/null; do
      sleep 5
      if [ "$guard" = 1 ] && [ "$(avail)" -lt $MIN_FREE ]; then log "ABORT_DISK $out avail=$(avail)"; kill $pid; wait $pid; rm -f $M/.curl.pid; return 3; fi
    done
    wait $pid; local rc=$?
    rm -f $M/.curl.pid
    have=$(stat -c %s "$out" 2>/dev/null || echo 0)
    [ $rc = 0 ] && [ "$have" = "$size" ] && break
    tries=$((tries+1)); log "RETRY $out rc=$rc have=$have try=$tries"
    [ $tries -ge 8 ] && { log "GIVEUP $out"; return 1; }
    sleep 5
  done
  local dt=$(( $(date +%s) - t0 )); [ $dt -lt 1 ] && dt=1
  log "DONE $out bytes=$have secs=$dt MBps=$(( (size-0)/dt/1000000 ))"
  verify "$out" "$sha"
}
case "${1:-all}" in
  9b|all)
    dl https://huggingface.co/unsloth/Qwen3.5-9B-GGUF/resolve/3885219b6810b007914f3a7950a8d1b469d598a5/Qwen3.5-9B-Q4_K_M.gguf \
       Qwen3.5-9B-Q4_K_M.gguf 03b74727a860a56338e042c4420bb3f04b2fec5734175f4cb9fa853daf52b7e8 5680522464
    dl https://huggingface.co/unsloth/Qwen3.5-9B-GGUF/resolve/3885219b6810b007914f3a7950a8d1b469d598a5/mmproj-F16.gguf \
       Qwen3.5-9B-mmproj-F16.gguf f70dc3509053962b0d0d3ee8a7eacebf5d60aa560cad78254ae8698516ae029f 918166080
    log "9B_PHASE_DONE avail=$(avail)"
    [ "${1:-all}" = 9b ] && exit 0 ;;
esac
case "${1:-all}" in
  27b|all)
    dl https://huggingface.co/ggml-org/Qwen3.8-27B-GGUF/resolve/c1869413dece09109e55b7dcc2c77ef382b0d0bd/Qwen3.8-27B-Q4_K_M.gguf \
       Qwen3.8-27B-Q4_K_M.gguf d15d4b6de55f662ac40e867702d31afe738d032fa06b829b2b1a21a49d4a48ee 19403684480 1
    log "27B_PHASE_DONE rc=$? avail=$(avail)" ;;
esac
