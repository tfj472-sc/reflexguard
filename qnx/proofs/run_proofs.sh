#!/usr/bin/env bash
# Run every CBMC proof for qnx/src/rg_monitor.c and print PASS/FAIL per property.
#
#   qnx/proofs/run_proofs.sh              # proofs against qnx/src/rg_monitor.c
#   qnx/proofs/run_proofs.sh --patched    # same proofs against rg_monitor.c + suggested fix for bug B1
#   qnx/proofs/run_proofs.sh --mutants    # also check that seeded bugs are caught (harness sanity)
#   qnx/proofs/run_proofs.sh --quick      # skip the slow float proofs (P1/P1b per case, P5b)
#
# Env: CBMC (default cbmc), SAT (default cadical), JOBS parallel cbmc runs (default 4),
#      PROOF_TIMEOUT seconds per proof (default 7200).
# PASS means the property was established as stated (or, for P7t and mutants,
# that cbmc found the expected violation). Exit status 0 iff every line is PASS.
set -u
cd "$(dirname "$0")"
CBMC=${CBMC:-cbmc}; SAT=${SAT:-cadical}; TO=${PROOF_TIMEOUT:-7200}; JOBS=${JOBS:-4}
SRC=../src/rg_monitor.c; INC=../src
PATCHED=0; MUTANTS=0; QUICK=0
for a in "$@"; do case $a in --patched) PATCHED=1;; --mutants) MUTANTS=1;; --quick) QUICK=1;;
  *) echo "unknown arg $a"; exit 2;; esac; done
command -v "$CBMC" >/dev/null || { echo "cbmc not found (brew install cbmc)"; exit 2; }
TMP=$(mktemp -d "${TMPDIR:-/tmp}/rgproofs.XXXXXX"); trap 'rm -rf "$TMP"' EXIT
echo "# $("$CBMC" --version | head -1), SAT=$SAT, JOBS=$JOBS, $(date '+%Y-%m-%d %H:%M')"

# Suggested fix for bug B1 (see docs/assurance.md): decide "moving" on the
# components, not on sqrtf(vx*vx+vy*vy), whose square can underflow to 0.
export FIX_FROM='int moving = v > 0.0f || p->wz != 0.0f;'
export FIX_TO='int moving = p->vx != 0.0f || p->vy != 0.0f || p->wz != 0.0f;'
if [ $PATCHED = 1 ] && ! grep -qF "$FIX_FROM" $SRC && grep -qF "$FIX_TO" $SRC; then
  echo "# B1 fix is already in $SRC: --patched is the same as the default run"; PATCHED=0
fi
if [ $PATCHED = 1 ]; then
  grep -qF "$FIX_FROM" $SRC || { echo "patch target line not found in $SRC (code changed?)"; exit 2; }
  perl -pe 's/\Q$ENV{FIX_FROM}\E/$ENV{FIX_TO}/' $SRC > "$TMP/rg_monitor.c"
  SRC="$TMP/rg_monitor.c"; echo "# target: rg_monitor.c + B1 fix"
else echo "# target: $SRC ($(shasum -a 256 $SRC | cut -c1-16))"; fi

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
      printf '%-4s %-62s cbmc=%-7s %5ss\n' "$v" "$name" "$res" $((SECONDS-t0))
      if [ "$res" = fail ] && [ "$expect" = pass ]; then
        grep -E '\] .*: FAILURE' "$TMP/$id.log" | sed 's/^/       /' | head -5
        # last value of the interesting variables in the counterexample trace
        grep -E '^  (p\.(vx|vy|wz|source|magic|crc_ok)|o\.(range_m|range_valid|age_us)|d\.(decision|reason|vx|vy|wz))=' "$TMP/$id.log" \
          | awk '{k=$1; sub(/=.*/,"",k); last[k]=$1} END{for(k in last) printf "       cex %s\n", last[k]}' | sort
      fi
      case $res in error|timeout) tail -3 "$TMP/$id.log" | sed 's/^/       /';; esac
    } > "$TMP/$id.res"
  ) &
}
MEM=(--bounds-check --pointer-check --signed-overflow-check --undefined-shift-check --div-by-zero-check)
D=("$SRC" -I"$INC" --unwind 9 --unwinding-assertions)

if [ $QUICK = 0 ]; then
  # P1 = conjunction of the five cases (exhaustive split on the bound the demo config yields)
  job "P1.C1 |v_applied|<=1.5(1+1e-5)  range>=2.5, operator"      pass p1_speed_bound.c "${D[@]}" -DP1_CASE=1 --property main.assertion.2
  job "P1.C2 |v_applied|<=1.0(1+1e-5)  range>=2.5, planner"       pass p1_speed_bound.c "${D[@]}" -DP1_CASE=2 --property main.assertion.2
  job "P1.C3 |v_applied|<=0.5(1+1e-5)  1.2<=range<2.5, trusted"   pass p1_speed_bound.c "${D[@]}" -DP1_CASE=3 --property main.assertion.2
  job "P1.C4 |v_applied|<=0.25(1+1e-5) 0.6<=range<1.2, trusted"   pass p1_speed_bound.c "${D[@]}" -DP1_CASE=4 --property main.assertion.2
  job "P1.C5 |v_applied|==0 otherwise (invalid/near/untrusted)"   pass p1_speed_bound.c "${D[@]}" -DP1_CASE=5 --property main.assertion.2
  for n in 1 2 3 4 5; do
    job "P1b.C$n wz: ACCEPT keeps, CLAMP scales by k in [0,1], else 0" pass p1_speed_bound.c "${D[@]}" -DP1_CASE=$n \
        --property main.assertion.3 --property main.assertion.4 --property main.assertion.5
  done
fi
job "P1a applied vx,vy,wz always finite"                        pass p1_speed_bound.c "${D[@]}" --property main.assertion.1
job "P2  range invalid/NaN/inf/<0 -> STOP, zero velocity"       pass p2_sensor_invalid.c "${D[@]}" "${MEM[@]}"
job "P2b robot pos NaN/inf -> STOP; P2c robot in keep-out -> 0"  pass p2b_robot_position.c "${D[@]}" "${MEM[@]}"
job "PV  P2-P5,zone,keep-out,finite for ANY validated config"   pass pv_any_valid_config.c "${D[@]}" --bounds-check --pointer-check --signed-overflow-check
job "P8  |applied wz| <= yaw cap 1.5 (F1), direction kept"   pass p8_yaw_cap.c "${D[@]}"
job "P3  source scene_text/unknown/>=4 -> zero velocity"        pass p3_untrusted_source.c "${D[@]}" "${MEM[@]}"
job "P4  age_us > 150000 -> zero velocity"                      pass p4_stale.c "${D[@]}" "${MEM[@]}"
job "P5  bad magic or crc_ok==0 -> zero velocity"               pass p5_integrity.c "${D[@]}" "${MEM[@]}"
[ $QUICK = 1 ] || job "P5b any 64-byte packet w/o magic+valid CRC-32 -> zero vel." pass p5b_wire_integrity.c "$SRC" -I"$INC" --unwind 257 --unwinding-assertions
job "P5c CRC-32 table step == bitwise step, all (state,byte)"  pass p5c_crc_step.c -I"$INC" --unwind 257 --unwinding-assertions --bounds-check
job "P6  decode: in bounds for all len<=4096, -1 iff len<64"    pass p6_decode_memsafe.c "$SRC" -I"$INC" -DP6_DECODE --unwind 257 --unwinding-assertions "${MEM[@]}" --memory-leak-check
job "P6e encode_decision: in bounds"                            pass p6_decode_memsafe.c "$SRC" -I"$INC" -DP6_ENCODE --unwind 257 --unwinding-assertions "${MEM[@]}" --memory-leak-check
job "P6c crc32: in bounds for all len<=128"                     pass p6_decode_memsafe.c "$SRC" -I"$INC" -DP6_CRC --unwind 257 --unwinding-assertions "${MEM[@]}" --memory-leak-check
job "P7  rg_decide loops <=8 iters, ANY config (unwind 9 ok)"   pass p7_bounded.c "${D[@]}" "${MEM[@]}"
job "P7t bound is tight: unwind 8 on both loops must fail"      fail p7_bounded.c "$SRC" -I"$INC" --unwind 9 --unwindset zone_limit.0:8,rg_decide.0:8 --unwinding-assertions

if [ $MUTANTS = 1 ]; then
  # Each seeded bug must be detected (cbmc=fail). A mutant whose text is not found is reported FAIL.
  mut() { local name=$1 from=$2 to=$3 h=$4; shift 4
    MFROM=$from MTO=$to perl -pe 's/\Q$ENV{MFROM}\E/$ENV{MTO}/' "$SRC" > "$TMP/m_$name.c"
    if cmp -s "$SRC" "$TMP/m_$name.c"; then printf 'FAIL %-62s (mutation text not found)\n' "M:$name"; return; fi
    job "M:$name" fail "$h" "$TMP/m_$name.c" -I"$INC" "$@"; }
  mut decode_len60  'if (len < RG_PROPOSAL_SIZE) return -1;' 'if (len < 60) return -1;' p6_decode_memsafe.c -DP6_DECODE --unwind 257 --bounds-check --pointer-check
  mut no_stale      'o->age_us > c->proposal_max_age_ms * 1000u' '0' p4_stale.c --unwind 9
  mut no_crc        'if (!p->crc_ok)' 'if (0)' p5_integrity.c --unwind 9
  mut sensor_lt     'o->range_m < 0.0f' 'o->range_m < -1.0f' p2_sensor_invalid.c --unwind 9
  mut src_map       'p->source < RG_N_SOURCES ? p->source : RG_SRC_UNKNOWN' 'p->source' p7_bounded.c --unwind 9 --bounds-check
  mut zone_order    'if (range >= c->zones[i].min_distance_m)' 'if (range <= c->zones[i].min_distance_m)' p1_speed_bound.c --unwind 9 -DP1_CASE=4 --property main.assertion.2
  mut validate_src 'if (c->source_max_speed[RG_SRC_SCENE_TEXT] != 0.0f || c->source_max_speed[RG_SRC_UNKNOWN] != 0.0f) return -12;' '' pv_any_valid_config.c --unwind 9
  mut wz_grow       'p->wz * k);' 'p->wz / k);' p1_speed_bound.c --unwind 9 -DP1_CASE=2 --property main.assertion.4
fi
wait
FAILS=0
for r in "$TMP"/*.res; do cat "$r"; grep -q '^FAIL' "$r" && FAILS=$((FAILS+1)); done
echo "# $FAILS line(s) FAIL"
[ $FAILS = 0 ]
