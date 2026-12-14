#!/usr/bin/env bash
# CBMC proofs for the advice table (qnx/src/rg_advice.c): untrusted advice can only tighten.
# See the property list at the top of pa_advice.c.
#
#   qnx/proofs/run_proofs_advice.sh                    # proofs and reachability covers
#   qnx/proofs/run_proofs_advice.sh --mutants          # also check that seeded bugs are caught
#   qnx/proofs/run_proofs_advice.sh --only 'PA8|M:cap' # only the jobs whose name matches (bash regex)
#   qnx/proofs/run_proofs_advice.sh --long             # also PA8 without the uninterpreted cap test
#
# Env: CBMC (default cbmc), SAT (default cadical), JOBS parallel runs (default 4),
#      PROOF_TIMEOUT seconds per proof (default 10800), FAIL_TIMEOUT seconds per cover or
#      mutant (default 1800).
# A proof PASSes when CBMC establishes it. A cover or mutant run stops at the first violated
# assertion (--stop-on-fail): a cover PASSes when that is its COVER assertion (the path it
# names is reachable, so the proofs are not vacuous there); a mutant PASSes when it is caught.
# Exit status 0 iff every line is PASS (a mutant whose text is not found counts as FAIL).
set -u
cd "$(dirname "$0")"
CBMC=${CBMC:-cbmc}; SAT=${SAT:-cadical}; JOBS=${JOBS:-4}
PTO=${PROOF_TIMEOUT:-10800}; FTO=${FAIL_TIMEOUT:-1800}
SRC=../src/rg_advice.c; MON=../src/rg_monitor.c; INC=../src
MUTANTS=0; LONG=0; ONLY=
while [ $# -gt 0 ]; do
  case $1 in
    --mutants) MUTANTS=1;;
    --long) LONG=1;;
    --only) ONLY=${2:?--only needs a pattern}; shift;;
    *) echo "unknown arg $1"; exit 2;;
  esac; shift
done
command -v "$CBMC" >/dev/null || { echo "cbmc not found (brew install cbmc)"; exit 2; }
TMP=$(mktemp -d "${TMPDIR:-/tmp}/rgadv.XXXXXX"); trap 'rm -rf "$TMP"' EXIT
echo "# $("$CBMC" --version | head -1), SAT=$SAT, JOBS=$JOBS, $(date '+%Y-%m-%d %H:%M')${ONLY:+, only /$ONLY/}"
echo "# target: $SRC ($(shasum -a 256 $SRC | cut -c1-16)), harness: pa_advice.c ($(shasum -a 256 pa_advice.c | cut -c1-16))"

N=0
selected() { [ -z "$ONLY" ] || [[ $1 =~ $ONLY ]]; }
# job NAME EXPECT(pass|cover|fail) cbmc-args...   -- queued, results printed in order
job() {
  local name=$1 expect=$2; shift 2
  selected "$name" || return 0
  N=$((N+1)); local id; id=$(printf '%03d' $N)
  local to=$PTO stop=
  [ "$expect" = pass ] || { to=$FTO; stop=--stop-on-fail; }
  while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do sleep 1; done
  (
    t0=$SECONDS
    perl -e 'alarm shift; exec @ARGV' "$to" "$CBMC" "$@" $stop --sat-solver "$SAT" > "$TMP/$id.log" 2>&1
    rc=$?
    if grep -q "VERIFICATION SUCCESSFUL" "$TMP/$id.log"; then res=pass
    elif grep -q "VERIFICATION FAILED" "$TMP/$id.log"; then res=fail
    elif [ $rc -ge 128 ]; then res=timeout; else res=error; fi
    # --stop-on-fail prints "Violated property:", the location, then the assertion text
    viol=$(grep -A2 '^Violated property:' "$TMP/$id.log" | sed -n 3p | sed 's/^ *//')
    v=FAIL
    case $expect in
      pass)  [ $res = pass ] && v=PASS;;
      fail)  [ $res = fail ] && v=PASS;;
      cover) [ $res = fail ] && case $viol in COVER:*) v=PASS;; esac;;
    esac
    {
      printf '%-4s %-76s cbmc=%-7s %5ss\n' "$v" "$name" "$res" $((SECONDS-t0))
      [ -n "$viol" ] && printf '       violated: %s\n' "$viol"
      [ $res = fail ] && [ -z "$viol" ] && grep -E '\] .*: FAILURE' "$TMP/$id.log" | sed 's/^/       /' | head -4
      case $res in error|timeout) tail -3 "$TMP/$id.log" | sed 's/^/       /';; esac
    } > "$TMP/$id.res"
  ) &
}
U=(--unwind 17 --unwinding-assertions --object-bits 12)
MEM=(--bounds-check --pointer-check --signed-overflow-check --undefined-shift-check --conversion-check)
H=(pa_advice.c "$SRC" "$MON" -I"$INC")
T=(-DPA_TIGHTEN -DPA_ANY_SQRT); A=(-DPA_ADD); C=(-DPA_CLEAR); P=(-DPA_COMPOSE -DPA_ANY_SQRT); D=(-DPA_ADVISED -DPA_ANY_SQRT)
UF=-DRG_ADV_PROOF_UF

# proofs, the long ones first; PA_GROUP splits a mode into smaller jobs (see pa_advice.c)
job "PA1 tighten: never looser; seq, range_m, times untouched (ANY sqrt)"          pass "${H[@]}" "${T[@]}" -DPA_GROUP=1 "${U[@]}" "${MEM[@]}"
job "PA8 tighten: the smallest active cap holds (ANY sqrt, ANY cap test)"         pass "${H[@]}" "${T[@]}" -DPA_GROUP=8 $UF "${U[@]}" "${MEM[@]}"
job "PAC1 rg_decide + tighten: PA1 for ANY validated config"                      pass "${H[@]}" "${P[@]}" -DPA_GROUP=1 "${U[@]}" "${MEM[@]}"
job "PA4,6 add: exact outcome, never evicts, stores the request, budgets"         pass "${H[@]}" "${A[@]}" "${U[@]}" "${MEM[@]}"
job "PAC8 rg_decide + tighten: PA8 for ANY validated config (ANY cap test)"       pass "${H[@]}" "${P[@]}" -DPA_GROUP=8 $UF "${U[@]}" "${MEM[@]}"
job "PAC2 rg_decide + tighten: PA2,7 for ANY validated config"                    pass "${H[@]}" "${P[@]}" -DPA_GROUP=2 "${U[@]}" "${MEM[@]}"
job "PAD2 rg_decide_advised: PA2,7 for ANY validated config"                      pass "${H[@]}" "${D[@]}" -DPA_GROUP=2 "${U[@]}" "${MEM[@]}"
job "PAD8 rg_decide_advised: PA8 for ANY validated config (ANY cap test)"         pass "${H[@]}" "${D[@]}" -DPA_GROUP=8 $UF "${U[@]}" "${MEM[@]}"
job "PA2,7 tighten: latch -> STOP; keep-out, tiny cap, bad position -> no motion" pass "${H[@]}" "${T[@]}" -DPA_GROUP=2 "${U[@]}" "${MEM[@]}"
job "PA3 tighten: no active advice -> the base decision bit for bit"              pass "${H[@]}" "${T[@]}" -DPA_GROUP=3 "${U[@]}" "${MEM[@]}"
job "PA5 clear: only the operator clears"                                         pass "${H[@]}" "${C[@]}" "${U[@]}" "${MEM[@]}"
[ $LONG = 1 ] && job "PA8 tighten, real cap test (no uninterpreted function; slow)" pass "${H[@]}" "${T[@]}" -DPA_GROUP=8 "${U[@]}" "${MEM[@]}"
# covers: each must reach its COVER assertion (a cover build checks only that assertion)
job "COVER tighten: a cap clamps a moving command"                                cover "${H[@]}" "${T[@]}" -DPA_COVER=1 "${U[@]}"
job "COVER tighten: an advice keep-out rejects a moving command"                  cover "${H[@]}" "${T[@]}" -DPA_COVER=2 "${U[@]}"
job "COVER tighten: the latch stops a moving command"                             cover "${H[@]}" "${T[@]}" -DPA_COVER=3 "${U[@]}"
job "COVER PAC: a cap clamps a real rg_decide decision"                           cover "${H[@]}" "${P[@]}" -DPA_COVER=1 "${U[@]}"
job "COVER PAD: an advice keep-out rejects a real decision"                       cover "${H[@]}" "${D[@]}" -DPA_COVER=2 "${U[@]}"

if [ $MUTANTS = 1 ]; then
  # Each seeded bug must be caught by the full harness (all groups, real cap test).
  # Up to two text substitutions per mutant.
  mut() { local name=$1 f1=$2 t1=$3 f2=$4 t2=$5; shift 5
    selected "M:$name" || return 0
    if ! grep -qF -- "$f1" "$SRC" || { [ -n "$f2" ] && ! grep -qF -- "$f2" "$SRC"; }; then
      N=$((N+1)); printf 'FAIL %-76s (mutation text not found)\n' "M:$name" > "$TMP/$(printf '%03d' $N).res"; return 0; fi
    MF1=$f1 MT1=$t1 MF2=$f2 MT2=$t2 perl -0pe 's/\Q$ENV{MF1}\E/$ENV{MT1}/; s/\Q$ENV{MF2}\E/$ENV{MT2}/ if length $ENV{MF2}' "$SRC" > "$TMP/m_$name.c"
    job "M:$name" fail pa_advice.c "$TMP/m_$name.c" "$MON" -I"$INC" "$@" "${U[@]}" "${MEM[@]}"; }
  mut latch_ignored 'if (t->latched != RG_ADV_LATCH_NONE) { no_motion(d, RG_STOP, RG_R_ADVICE_LATCH); return; }' '' '' '' "${T[@]}"
  mut reject_keeps_speed 'if (d->vx != 0.0f) d->vx = 0.0f;' '' '' '' "${T[@]}"
  mut nan_passthrough '!isfinite(d->vx) || !isfinite(d->vy) || !isfinite(d->wz)' '0' '' '' "${T[@]}"
  mut cap_raises_speed 'if (within_cap(fx, fy, cap)) return;' '' \
      'd->vx = not_looser((float)(bx * k), fx);' 'd->vx = (float)(bx * k);' "${T[@]}"
  mut keepout_target_only ' || in_box(&e->box, o->robot_x_m, o->robot_y_m)' '' '' '' "${T[@]}"
  mut tiny_cap_allowed 'if (!(cap >= RG_ADV_MIN_CAP_MPS))' 'if (!(cap > 0.0f))' '' '' "${T[@]}"
  mut cap_skip 'if (within_cap(fx, fy, cap)) return;' 'return;' '' '' "${T[@]}"
  mut last_cap_wins 'if (!have_cap || ci < cap) cap = ci;' 'cap = ci;' '' '' "${T[@]}"
  mut backstop_removed 'if (!within_cap(d->vx, d->vy, cap)) no_motion(d, RG_REJECT, RG_R_ADVICE_CAP);' '' '' '' "${T[@]}"
  mut cap_test_ignores_vy 'return x * x + y * y <= c * c;' 'return x * x <= c * c;' '' '' "${T[@]}"
  mut nan_position_skipped 'if (!isfinite(p->target_x_m) || !isfinite(p->target_y_m) || !isfinite(o->robot_x_m) || !isfinite(o->robot_y_m)) {' \
      'if (0) {' '' '' "${T[@]}"
  mut range_inflated 'if (t->latched != RG_ADV_LATCH_NONE) { no_motion(d, RG_STOP, RG_R_ADVICE_LATCH); return; }' \
      'd->range_m = INFINITY; if (t->latched != RG_ADV_LATCH_NONE) { no_motion(d, RG_STOP, RG_R_ADVICE_LATCH); return; }' '' '' "${T[@]}"
  mut evict_when_full 'if (free_slot < 0) { t->n_full++; latch(t, RG_ADV_LATCH_FULL, source); return RG_ADV_FULL; }' \
      'if (free_slot < 0) free_slot = 0;' '' '' "${A[@]}"
  mut full_drop 'if (free_slot < 0) { t->n_full++; latch(t, RG_ADV_LATCH_FULL, source); return RG_ADV_FULL; }' \
      'if (free_slot < 0) { t->n_invalid++; return RG_ADV_INVALID; }' '' '' "${A[@]}"
  mut budget_drop 't->n_budget++; latch(t, RG_ADV_LATCH_BUDGET, source); return RG_ADV_BUDGET;' \
      't->n_invalid++; return RG_ADV_INVALID;' '' '' "${A[@]}"
  mut add_clears_latch 'memset(s, 0, sizeof *s);' 'memset(s, 0, sizeof *s); t->latched = RG_ADV_LATCH_NONE;' '' '' "${A[@]}"
  mut budget_off_by_one 'n + 1u > pol->max_entries[source]' 'n > pol->max_entries[source]' '' '' "${A[@]}"
  mut area_not_counted 'if (e->kind == RG_ADV_KEEPOUT) a += e->area_cm2;' '' '' '' "${A[@]}"
  mut area_one 'return r > 0u ? r : 1u;' 'return 1u;' '' '' "${A[@]}"
  mut ttl_1us '*expires = now_us + ttl_us;' '*expires = now_us + 1u;' '' '' "${A[@]}"
  mut cap_stored_huge 'else s->cap_mps = cap_mps;' 'else s->cap_mps = 3.0e38f;' '' '' "${A[@]}"
  mut box_moved 's->box = *box; s->area_cm2 = area;' 's->box = (rg_box_t){1e30f, 2e30f, 1e30f, 2e30f}; s->area_cm2 = area;' '' '' "${A[@]}"
  mut cap_reads_box 'else s->cap_mps = cap_mps;' 'else { s->cap_mps = cap_mps; s->box = *box; }' '' '' "${A[@]}"
  mut advisor_can_clear 'if (caller != RG_SRC_OPERATOR) return -1;' '(void)caller;' '' '' "${C[@]}"
  mut advised_no_tighten 'rg_adv_tighten(t, now_us, p, o, d);' '(void)t; (void)now_us;' '' '' "${D[@]}"
fi
wait
FAILS=0; LINES=0
for r in "$TMP"/*.res; do [ -e "$r" ] || continue; LINES=$((LINES+1)); cat "$r"; grep -q '^FAIL' "$r" && FAILS=$((FAILS+1)); done
echo "# $LINES job(s), $FAILS FAIL"
[ $LINES -gt 0 ] && [ $FAILS = 0 ]
