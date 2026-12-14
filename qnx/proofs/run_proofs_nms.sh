#!/usr/bin/env bash
# CBMC proofs for qnx/src/rg_nms.c (work-budgeted NMS). One PASS/FAIL line per property.
#
#   qnx/proofs/run_proofs_nms.sh              # all N* proofs at the default bounds below
#   qnx/proofs/run_proofs_nms.sh --mutants    # also check that seeded bugs are caught
#   qnx/proofs/run_proofs_nms.sh --small-k    # REDUCED MODEL: header copy with RG_NMS_MAX_K = 16
#   NMAX=3 qnx/proofs/run_proofs_nms.sh       # raise every input-size bound n <= NMAX
#
# Env: CBMC (default cbmc), SAT (default cadical), JOBS parallel cbmc runs (default 3),
#      PROOF_TIMEOUT seconds per proof (default 900), NMAX (default: per-proof, see below).
# PASS means the property was established as stated for the stated bound n <= NMAX
# (or, for N2t / N9h / mutants, that cbmc found the expected violation).
# A "timeout" line is NOT a proof. Exit status 0 iff every line is PASS.
#
# Bounds: n is the number of input boxes. Every float field ranges over all 2^32 bit
# patterns, every cfg field over its whole type, and --unwinding-assertions is on,
# so a PASS covers every execution for those n. The defaults are what finished on a
# shared, loaded 8-core laptop (results/proofs_nms_2026-11-30.txt); rg_nms.c's heap
# code indexes 1024-entry workspace arrays with data-dependent indices, which makes
# the SAT queries grow very fast with n.
set -u
cd "$(dirname "$0")"
CBMC=${CBMC:-cbmc}; SAT=${SAT:-cadical}; TO=${PROOF_TIMEOUT:-900}; JOBS=${JOBS:-3}
SRC=../src/rg_nms.c; INC=../src
MUTANTS=0; SMALLK=0
for a in "$@"; do case $a in --mutants) MUTANTS=1;; --small-k) SMALLK=1;;
  *) echo "unknown arg $a"; exit 2;; esac; done
command -v "$CBMC" >/dev/null || { echo "cbmc not found (brew install cbmc)"; exit 2; }
TMP=$(mktemp -d "${TMPDIR:-/tmp}/rgnms.XXXXXX"); trap 'rm -rf "$TMP"' EXIT
echo "# $("$CBMC" --version | head -1), SAT=$SAT, JOBS=$JOBS, timeout ${TO}s, $(date '+%Y-%m-%d %H:%M')"
echo "# target: $SRC ($(shasum -a 256 $SRC | cut -c1-16)), rg_nms.h ($(shasum -a 256 $INC/rg_nms.h | cut -c1-16))"
# --small-k: REDUCED MODEL. rg_nms.c unchanged, but compiled against a temporary copy of
# rg_nms.h with RG_NMS_MAX_K = 16 instead of 1024 (the constant only sizes the workspace and
# clamps K). The real-constant queries do not finish on a loaded machine; see the results file.
if [ $SMALLK = 1 ]; then
  mkdir -p "$TMP/k16"; cp "$SRC" "$TMP/k16/rg_nms.c"
  sed 's/#define RG_NMS_MAX_K 1024u/#define RG_NMS_MAX_K 16u/' "$INC/rg_nms.h" > "$TMP/k16/rg_nms.h"
  grep -q 'RG_NMS_MAX_K 16u' "$TMP/k16/rg_nms.h" || { echo "cannot build the K=16 header copy"; exit 2; }
  SRC="$TMP/k16/rg_nms.c"; INC="$TMP/k16"; echo "# REDUCED MODEL: RG_NMS_MAX_K = 16 (temporary header copy)"
fi

N=0
# job NAME EXPECT(pass|fail) harness.c [cbmc args...]   -- queued, results printed in order
job() {
  local name=$1 expect=$2 h=$3; shift 3
  N=$((N+1)); local id=$(printf '%03d' $N)
  while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do sleep 1; done
  (
    t0=$SECONDS
    perl -e 'alarm shift; exec @ARGV' "$TO" "$CBMC" "$h" "$@" --sat-solver "$SAT" --trace > "$TMP/$id.log" 2>&1
    rc=$?
    if grep -q "VERIFICATION SUCCESSFUL" "$TMP/$id.log"; then res=pass
    elif grep -q "VERIFICATION FAILED" "$TMP/$id.log"; then res=fail
    elif [ $rc -ge 128 ]; then res=timeout; else res="error"; fi
    if [ "$res" = "$expect" ]; then v=PASS; else v=FAIL; fi
    {
      printf '%-4s %-64s cbmc=%-7s %5ss\n' "$v" "$name" "$res" $((SECONDS-t0))
      if [ "$res" = fail ]; then
        grep -E '\] .*: FAILURE' "$TMP/$id.log" | sed 's/^/       /' | head -5
      fi
      case $res in error) tail -3 "$TMP/$id.log" | sed 's/^/       /';; esac
    } > "$TMP/$id.res"
  ) &
}
# Tight unwinding for n <= $1 (CBMC counts loop-head visits, so k iterations need k+1):
# input/copy/outer loops <= n iterations, heap sort and inner suppression loop <= n-1,
# sift_up/sift_down <= floor(log2 n) levels. --unwinding-assertions checks every bound,
# so a too-small bound shows up as a FAIL, never as a silent cut.
uw() { local n=$1 l=0 t=$1; while [ $t -gt 1 ]; do t=$((t/2)); l=$((l+1)); done
       local s=$n; [ $s -lt 1 ] && s=1
       echo "--unwind $((n+1)) --unwindset rg_nms_bounded.2:$s,rg_nms_bounded.4:$s,sift_up.0:$((l+1)),sift_down.0:$((l+1)),rg_floor_log2.0:11 --unwinding-assertions"; }
CK=(--no-standard-checks --bounds-check --pointer-check --signed-overflow-check --unsigned-overflow-check
    --undefined-shift-check --conversion-check)
D=("$SRC" -I"$INC")
n1=${NMAX:-1}; n2=${NMAX:-2}; n3=${NMAX:-2}; n4=${NMAX:-2}; n6=${NMAX:-2}; n7=${NMAX:-3}; n8=${NMAX:-2}; n9=${NMAX:-2}

job "N5  iou/heap bound: no overflow/wrap, ANY uint32 K,M,n; 0 iff M<2" pass n5_bound_formulas.c "${D[@]}" --unwind 12 --unwinding-assertions "${CK[@]}"
job "N1  memsafe+arg contract, any cfg/NULLs, n<=$n1"            pass n1_memsafe.c "${D[@]}" -DN1_NMAX=$n1 $(uw $n1) "${CK[@]}"
job "N1r reference: memsafe, -1 iff bad args/OOM, no leak, n<=${NMAX:-3}" pass n1_memsafe.c "${D[@]}" -DN1_REF -DN1_NMAX=${NMAX:-3} --unwind $((${NMAX:-3}+1)) --unwinding-assertions "${CK[@]}" --malloc-may-fail --malloc-fail-null --memory-leak-check
job "N2  iou_ops<=bound(K,M), <=budget, n_out<=M, heap bound, n<=$n2" pass n2_work_bound.c "${D[@]}" -DN2_NMAX=$n2 $(uw $n2) "${CK[@]}"
job "N2t IoU bound is reached (tight) with K=3<n=4, M=3 (expect fail)" fail n2_work_bound.c "${D[@]}" -DN2_NMAX=4 -DN2_TIGHT $(uw 4)
job "N3  out ⊆ candidates, strict best-first, in top-K, best first, n<=$n3" pass n3_output_order.c "${D[@]}" -DN3_NMAX=$n3 $(uw $n3) "${CK[@]}"
job "N4  bounded == reference if !capped && !truncated, n<=$n4"  pass n4_equiv_reference.c "${D[@]}" -DN4_NMAX=$n4 $(uw $n4) "${CK[@]}"
job "N6  budgeted output is a prefix; truncated iff ops>B, n<=$n6" pass n6_anytime_prefix.c "${D[@]}" -DN6_NMAX=$n6 $(uw $n6) "${CK[@]}"
job "N7  distinct classes: out == exact top-min(M,#cand), n<=$n7" pass n7_topk_exact.c "${D[@]}" -DN7_NMAX=$n7 $(uw $n7) "${CK[@]}"
job "N8  no emitted same-class overlap > thr; maximality, n<=$n8" pass n8_nms_greedy.c "${D[@]}" -DN8_NMAX=$n8 $(uw $n8) "${CK[@]}"
job "N9  stats n_in/n_after_threshold/n_invalid == spec, n<=$n9" pass n9_filter_stats.c "${D[@]}" -DN9_NMAX=$n9 $(uw $n9) "${CK[@]}"
job "N9r same for rg_nms_reference (qsort model), n<=$n9"         pass n9_filter_stats.c "${D[@]}" -DN9_REF -DN9_NMAX=$n9 --unwind $((n9+1)) --unwinding-assertions "${CK[@]}" --memory-leak-check
# rg_box_valid() is shared by both functions; the reference path is the cheap way to ask.
job "N9h header-text validity w/o finite w*h differs (expect fail)" fail n9_filter_stats.c "${D[@]}" -DN9_REF -DSPEC_HEADER_ONLY -DN9_NMAX=1 --unwind 2 --unwinding-assertions --no-standard-checks --property main.assertion.3

if [ $MUTANTS = 1 ]; then
  # Each seeded bug must be detected (cbmc=fail). A mutant whose text is not found is reported FAIL.
  mut() { local name=$1 from=$2 to=$3 h=$4; shift 4
    MFROM=$from MTO=$to perl -pe 's/\Q$ENV{MFROM}\E/$ENV{MTO}/' "$SRC" > "$TMP/m_$name.c"
    if cmp -s "$SRC" "$TMP/m_$name.c"; then printf 'FAIL %-64s (mutation text not found)\n' "M:$name"; return; fi
    job "M:$name" fail "$h" "$TMP/m_$name.c" -I"$INC" "$@"; }
  mut budget_gt   'st.iou_ops >= budget' 'st.iou_ops > budget' n2_work_bound.c -DN2_NMAX=2 $(uw 2)
  mut topk_le     'if (size < K) {' 'if (size <= K) {' n2_work_bound.c -DN2_NMAX=2 $(uw 2)
  mut nan_score   'if (!(in[i].score >= cfg->score_thresh))   /* also rejects NaN */' 'if (in[i].score < cfg->score_thresh)' n9_filter_stats.c -DN9_NMAX=1 $(uw 1)
  mut worse_child 'if (rg_better(in, h[c], h[c + 1u]))' 'if (rg_better(in, h[c + 1u], h[c]))' n7_topk_exact.c -DN7_NMAX=3 $(uw 3)
  mut no_sort     'for (j = size; j > 1u; j--) {' 'for (j = size; j > 2u; j--) {' n7_topk_exact.c -DN7_NMAX=2 $(uw 2)
fi
wait

# N5x: exhaustive native check of the bound identities over the whole clamped domain.
if cc -std=c99 -O2 -DN5_NATIVE -I"$INC" n5_bound_formulas.c "$SRC" -o "$TMP/n5x" 2>"$TMP/n5x.err"; then
  t0=$SECONDS; out=$("$TMP/n5x"); rc=$?
  if [ $rc = 0 ]; then v=PASS; else v=FAIL; fi
  printf '%-4s %-64s native  %5ss  (%s)\n' "$v" "N5x iou bound == (M-1)(2K-M)/2 == sum, <=523776, monotone; heap" $((SECONDS-t0)) "$out" > "$TMP/zzz.res"
else
  printf 'FAIL %-64s (cc failed)\n' "N5x native exhaustive" > "$TMP/zzz.res"
fi
FAILS=0
for r in "$TMP"/*.res; do cat "$r"; grep -q '^FAIL' "$r" && FAILS=$((FAILS+1)); done
echo "# $FAILS line(s) FAIL"
[ $FAILS = 0 ]
