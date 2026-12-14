#!/usr/bin/env bash
# CBMC proofs for the actuation gate core (qnx/src/rg_gate_core.c), described in docs/rg-gate.md
# sections 11 and 12. Properties G0-G9: see the mode and property list at the top of pg_gate.c.
#
#   qnx/proofs/run_proofs_gate.sh                       # proofs and reachability covers
#   qnx/proofs/run_proofs_gate.sh --mutants             # also check that seeded bugs are caught
#   qnx/proofs/run_proofs_gate.sh --only 'G5|M:unlatch' # only the jobs whose name matches (bash regex)
#   qnx/proofs/run_proofs_gate.sh --long                # also the slow variants (real cap test, real CRC)
#   JOBS=3 qnx/proofs/run_proofs_gate.sh --mutants | tee results/proofs_gate_$(date +%F).txt
#
# Env: CBMC (default cbmc), SAT (default cadical), JOBS parallel runs (default 3),
#      PROOF_TIMEOUT seconds per proof (default 10800), FAIL_TIMEOUT seconds per cover or
#      mutant (default 1800).
# A proof PASSes when CBMC establishes it. A cover or mutant run stops at the first violated
# assertion (--stop-on-fail): a cover PASSes when that is its own COVER assertion (the path it
# names is reachable, so the proofs are not vacuous there); a mutant PASSes when CBMC fails on it
# (the seeded bug is caught; "violated:" names the assertion). One check expects the opposite and
# says so in its name: M:lease_ge@G1t PASSes when the G1t cover becomes unreachable. A mutant
# whose text is not found in rg_gate_core.c is a FAIL. Every line is PASS iff its result equals
# its expectation; the exit status is 0 iff every line is PASS. Last line: "# N line(s) FAIL".
#
# "ANY cap test": built with -DRG_GATE_PROOF_UF, so the cap predicate is an uninterpreted
# function in the core and in the harness: the line holds for EVERY cap predicate, hence for
# rg_gate_within_caps, which the CAPS line proves equal to the restated cap test for all floats.
# Used on the lines that compare the core's cap test with the restated one (each such comparison
# asks the solver to prove two double multipliers equal: the CAPS query alone took 519 s of CPU);
# --long runs those lines with the real cap test as well.
# "CRC = bitwise stub": a copy of rg_gate_core.c in which only the definition of rg_gate_crc32 is
# renamed, so pg_gate.c -DPG_CRC_STUB supplies the CRC: the bitwise CRC-32 of the harness (or any
# value, PG_CRC_ANY). The first G7 line proves the core's own CRC equal to that bitwise CRC (table,
# step, fold); --long also runs the codec lines with the real CRC (a 76-byte CRC equivalence).
set -u
cd "$(dirname "$0")"
CBMC=${CBMC:-cbmc}; SAT=${SAT:-cadical}; JOBS=${JOBS:-3}
PTO=${PROOF_TIMEOUT:-10800}; FTO=${FAIL_TIMEOUT:-1800}
SRC=../src/rg_gate_core.c; HDR=../src/rg_gate_core.h; INC=../src; H=pg_gate.c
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
TMP=$(mktemp -d "${TMPDIR:-/tmp}/rggate.XXXXXX"); trap 'rm -rf "$TMP"' EXIT
echo "# $("$CBMC" --version | head -1), SAT=$SAT, JOBS=$JOBS, timeouts ${PTO}s proof / ${FTO}s cover+mutant, $(date '+%Y-%m-%d %H:%M')${ONLY:+, only /$ONLY/}"
for f in "$SRC" "$HDR" "$H"; do echo "# sha256 $(shasum -a 256 "$f" | cut -d' ' -f1)  $f"; done

# stub IN OUT: OUT = IN with only the definition of rg_gate_crc32 renamed (exactly one line)
stub() {
  perl -pe 's/^uint32_t rg_gate_crc32\(const uint8_t \*p, size_t n\) \{/uint32_t rg_gate_crc32_real(const uint8_t *p, size_t n) {/' "$1" > "$2"
  [ "$(diff "$1" "$2" | grep -c '^>')" = 1 ]
}
mkdir -p "$TMP/stub"; STUB=$TMP/stub/rg_gate_core.c
stub "$SRC" "$STUB" || { echo "cannot build the CRC-stub copy (definition of rg_gate_crc32 not found in $SRC)"; exit 2; }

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
      printf '%-4s %-94s cbmc=%-7s %5ss\n' "$v" "$name" "$res" $((SECONDS-t0))
      [ -n "$viol" ] && printf '       violated: %s\n' "$viol"
      [ $res = fail ] && [ -z "$viol" ] && grep -E '\] .*: FAILURE' "$TMP/$id.log" | sed 's/^/       /' | head -6
      case $res in error|timeout) tail -3 "$TMP/$id.log" | sed 's/^/       /';; esac
    } > "$TMP/$id.res"
  ) &
}
# the checks on every line (listed in the results file's header)
CK=(--bounds-check --pointer-check --signed-overflow-check --unsigned-overflow-check --undefined-shift-check
    --conversion-check --div-by-zero-check --unwinding-assertions --object-bits 12)
R=("$H" "$SRC" -I"$INC")                 # real core
S=("$H" "$STUB" -I"$INC" -DPG_CRC_STUB)  # CRC = the harness's bitwise CRC
UF=-DRG_GATE_PROOF_UF
U17=(--unwind 17); U67=(--unwind 67); U129=(--unwind 129)

# ---- proofs ----
job "G0  cfg_validate == restated configuration rules (+ spec_tag != 0); cfg_init derives P, L, tol" pass "${R[@]}" -DPG_INIT -DPG_GROUP=1 "${U67[@]}" "${CK[@]}"
job "G0s spec_tag: 64 hex digits then NUL -> first 8 digits, else 0; never past the NUL"           pass "${R[@]}" -DPG_INIT -DPG_GROUP=3 "${U67[@]}" "${CK[@]}"
job "INIT init: exactly LATCHED(START) at now (= now_hw), else 0 (boot_epoch odd); +0.0f; not LIVE" pass "${R[@]}" -DPG_INIT -DPG_GROUP=2 "${U67[@]}" "${CK[@]}"
job "G1,2,4 output: PASS => LIVE, lease, HELD, hold; LATCHED => +0.0f (ANY state, cfg, now)"        pass "${R[@]}" -DPG_OUTPUT -DPG_GROUP=1 "${U17[@]}" "${CK[@]}"
job "G3  output: stored bits or +0.0f; PASS => finite, caps, valid_for bound (ANY cap test)"        pass "${R[@]}" -DPG_OUTPUT -DPG_GROUP=3 $UF "${U17[@]}" "${CK[@]}"
job "GS  output: reason = restated first-match order, exact valid_for (ANY cap test)"               pass "${R[@]}" -DPG_OUTPUT -DPG_GROUP=10 $UF "${U17[@]}" "${CK[@]}"
job "G1,2,4 apply: LIVE => lease; LATCHED => +0.0f; accepted: hold rule, stored, flags; INV, TIME"  pass "${R[@]}" -DPG_APPLY -DPG_GROUP=1 "${U17[@]}" "${CK[@]}"
job "G5  apply: LATCHED -> LIVE only on the K-th distinct post-latch decision; fresh +1 at most"    pass "${R[@]}" -DPG_APPLY -DPG_GROUP=5 "${U17[@]}" "${CK[@]}"
job "G6  apply: refusal, takeover, FINAL latch at max(now_hw, now); other open_ids: counters only" pass "${R[@]}" -DPG_APPLY -DPG_GROUP=6 "${U17[@]}" "${CK[@]}"
job "G8  apply: now < refresh fails closed; order; stale and future frames; refresh only on accept" pass "${R[@]}" -DPG_APPLY -DPG_GROUP=8 "${U17[@]}" "${CK[@]}"
job "G8r apply: a bind resets the order; EBUSY while alive; accepted => valid (ANY cap test)"       pass "${R[@]}" -DPG_APPLY -DPG_GROUP=81 $UF "${U17[@]}" "${CK[@]}"
job "GS  apply: rc, every non-counter field, latches, event = restated transition (ANY cap test)"   pass "${R[@]}" -DPG_APPLY -DPG_GROUP=10 $UF "${U17[@]}" "${CK[@]}"
job "G1,2,5,6 close: bound writer -> CLOSE_CLEAN/ABRUPT at max(now_hw, now), unbound; else counters" pass "${R[@]}" -DPG_CLOSE -DPG_GROUP=-10 "${U17[@]}" "${CK[@]}"
job "GS  close: exact transition and event (ANY cap test)"                                         pass "${R[@]}" -DPG_CLOSE -DPG_GROUP=10 $UF "${U17[@]}" "${CK[@]}"
job "G1,2,5,6 tick: now_hw raise, EXPIRE, ticks + 1, nothing else; no churn w/o a frame; not LIVE" pass "${R[@]}" -DPG_TICK -DPG_GROUP=-10 "${U17[@]}" "${CK[@]}"
job "GS  tick: exact transition and event (ANY cap test)"                                          pass "${R[@]}" -DPG_TICK -DPG_GROUP=10 $UF "${U17[@]}" "${CK[@]}"
job "G1,2,5,6 expire/stop: raise + EXPIRE only, no churn; stop -> LATCHED(STOP) at max(now_hw, now)" pass "${R[@]}" -DPG_EXPIRE -DPG_GROUP=-10 "${U17[@]}" "${CK[@]}"
job "GS  expire/stop: exact transition and event (ANY cap test)"                                   pass "${R[@]}" -DPG_EXPIRE -DPG_GROUP=10 $UF "${U17[@]}" "${CK[@]}"
job "G7  CRC: table[i], table step (all c, b), fold (0-2 B), check value == bitwise; bounds <=128"  pass "${R[@]}" -DPG_CODEC -DPG_GROUP=1 "${U129[@]}" "${CK[@]}"
job "G7  RGC1 decode, len 0..128: in bounds; OK iff header + CRC; fields LE (CRC = bitwise stub)"   pass "${S[@]}" -DPG_CODEC -DPG_GROUP=2 "${U129[@]}" "${CK[@]}"
job "G7  RGC1 encode: bytes 0..79 only, layout + CRC; decode(encode(f)) == f (CRC = bitwise stub)"  pass "${S[@]}" -DPG_CODEC -DPG_GROUP=3 "${U129[@]}" "${CK[@]}"
job "G7  RGM1 fill (layout; +0.0f unless PASS); encode, decode, roundtrip (CRC = bitwise stub)"     pass "${S[@]}" -DPG_MOTOR "${U129[@]}" "${CK[@]}"
job "CAPS rg_gate_within_caps == restated cap test for ALL floats; NaN/inf -> false"               pass "${R[@]}" -DPG_CAPS --unwind 2 "${CK[@]}"
job "WRAP on_write == decode; apply: rc, every field, event (ANY CRC, ANY cap test)"               pass "${S[@]}" -DPG_WRAP -DPG_CRC_ANY $UF --unwind 81 "${CK[@]}"
job "G9  BOUNDED 6 events at ANY times from init, demo cfg (K=2): LIVE => 2 counted (ANY cap test)" pass "${R[@]}" -DPG_SEQ -DPG_DEMO_CFG $UF "${U17[@]}" "${CK[@]}"
job "G9  BOUNDED 6 events at ANY times from init, ANY valid cfg with K = 2 (ANY cap test)"        pass "${R[@]}" -DPG_SEQ $UF "${U17[@]}" "${CK[@]}"
if [ $LONG = 1 ]; then
  job "G3  output, real cap test (slow)"                                                           pass "${R[@]}" -DPG_OUTPUT -DPG_GROUP=3 "${U17[@]}" "${CK[@]}"
  job "GS  output, real cap test (slow)"                                                           pass "${R[@]}" -DPG_OUTPUT -DPG_GROUP=10 "${U17[@]}" "${CK[@]}"
  job "G8r apply, real cap test (slow)"                                                            pass "${R[@]}" -DPG_APPLY -DPG_GROUP=81 "${U17[@]}" "${CK[@]}"
  job "GS  apply, real cap test (slow)"                                                            pass "${R[@]}" -DPG_APPLY -DPG_GROUP=10 "${U17[@]}" "${CK[@]}"
  job "GS  close, real cap test (slow)"                                                            pass "${R[@]}" -DPG_CLOSE -DPG_GROUP=10 "${U17[@]}" "${CK[@]}"
  job "GS  tick, real cap test (slow)"                                                             pass "${R[@]}" -DPG_TICK -DPG_GROUP=10 "${U17[@]}" "${CK[@]}"
  job "GS  expire/stop, real cap test (slow)"                                                      pass "${R[@]}" -DPG_EXPIRE -DPG_GROUP=10 "${U17[@]}" "${CK[@]}"
  job "G7  RGC1 decode, real CRC vs bitwise CRC (76-byte equivalence; slow)"                       pass "${R[@]}" -DPG_CODEC -DPG_GROUP=2 "${U129[@]}" "${CK[@]}"
  job "G7  RGC1 encode + roundtrip, real CRC (slow)"                                               pass "${R[@]}" -DPG_CODEC -DPG_GROUP=3 "${U129[@]}" "${CK[@]}"
  job "G7  RGM1 encode/decode, real CRC (slow)"                                                    pass "${R[@]}" -DPG_MOTOR "${U129[@]}" "${CK[@]}"
  job "WRAP real cap test (slow)"                                                                  pass "${S[@]}" -DPG_WRAP -DPG_CRC_ANY --unwind 81 "${CK[@]}"
  job "G9  BOUNDED demo cfg, real cap test (slow)"                                                 pass "${R[@]}" -DPG_SEQ -DPG_DEMO_CFG "${U17[@]}" "${CK[@]}"
fi
# ---- covers: each must reach its own COVER assertion (real core, real cap test, real CRC) ----
job "COVER G1t output: a non-zero PASS at exactly now - refresh == L"                              cover "${R[@]}" -DPG_OUTPUT -DPG_COVER=1 "${U17[@]}" "${CK[@]}"
job "COVER G4t output: a non-zero PASS at exactly now - t_prop == A"                               cover "${R[@]}" -DPG_OUTPUT -DPG_COVER=4 "${U17[@]}" "${CK[@]}"
job "COVER G2c apply: an accepted frame leaves the gate LIVE with a non-zero PASS"                  cover "${R[@]}" -DPG_APPLY -DPG_COVER=2 "${U17[@]}" "${CK[@]}"
job "COVER G5c apply: LATCHED -> LIVE"                                                             cover "${R[@]}" -DPG_APPLY -DPG_COVER=5 "${U17[@]}" "${CK[@]}"
job "COVER G6c apply: TAKEOVER (a new open_id's frame accepted while another is bound)"            cover "${R[@]}" -DPG_APPLY -DPG_COVER=6 "${U17[@]}" "${CK[@]}"
job "COVER G7c decode returns OK with the real CRC"                                                cover "${R[@]}" -DPG_CODEC -DPG_COVER=7 "${U129[@]}" "${CK[@]}"
job "COVER G9c LIVE after exactly 2 HELD frames from init (2 events, any valid cfg with K = 2)"    cover "${R[@]}" -DPG_SEQ -DPG_COVER=9 -DPG_SEQ_STEPS=2 "${U17[@]}" "${CK[@]}"

if [ $MUTANTS = 1 ]; then
  # mut NAME FROM1 TO1 FROM2 TO2 [STUB] cbmc-args...  (first occurrence of each text; MEXP: expectation)
  # Each seeded bug must make CBMC fail on the line that states the property it breaks.
  mut() { local name=$1 f1=$2 t1=$3 f2=$4 t2=$5; shift 5
    selected "M:$name" || return 0
    local stubbed=0; [ "${1:-}" = STUB ] && { stubbed=1; shift; }
    if ! grep -qF -- "$f1" "$SRC" || { [ -n "$f2" ] && ! grep -qF -- "$f2" "$SRC"; }; then
      N=$((N+1)); printf 'FAIL %-94s (mutation text not found)\n' "M:$name" > "$TMP/$(printf '%03d' $N).res"; return 0; fi
    local m="$TMP/m_${name//[^A-Za-z0-9_]/_}.c"
    MF1=$f1 MT1=$t1 MF2=$f2 MT2=$t2 perl -0pe 's/\Q$ENV{MF1}\E/$ENV{MT1}/; s/\Q$ENV{MF2}\E/$ENV{MT2}/ if length $ENV{MF2}' "$SRC" > "$m"
    if [ $stubbed = 1 ]; then
      if ! stub "$m" "${m%.c}_stub.c"; then
        N=$((N+1)); printf 'FAIL %-94s (CRC-stub copy failed)\n' "M:$name" > "$TMP/$(printf '%03d' $N).res"; return 0; fi
      m="${m%.c}_stub.c"; set -- -DPG_CRC_STUB "$@"
    fi
    job "M:$name" "${MEXP:-fail}" "$H" "$m" -I"$INC" "$@" "${CK[@]}"; }
  O=(-DPG_OUTPUT $UF "${U17[@]}")
  # lease and output
  mut lease_ge 'now - s->refresh_ns > c->lease_ns;' 'now - s->refresh_ns >= c->lease_ns;' '' '' "${O[@]}" -DPG_GROUP=10
  MEXP=pass mut lease_ge@G1t 'now - s->refresh_ns > c->lease_ns;' 'now - s->refresh_ns >= c->lease_ns;' '' '' -DPG_OUTPUT -DPG_COVER=1 "${U17[@]}"
  mut lease_plus_period 'now - s->refresh_ns > c->lease_ns;' 'now - s->refresh_ns > c->lease_ns + c->period_ns;' '' '' "${O[@]}"
  mut output_ignores_state 'if (s->state != RG_GATE_LIVE) { o->reason = RG_GATE_OUT_LATCHED; return; }' '' '' '' "${O[@]}"
  mut output_no_hold_cut 'if (now < s->cmd_t_prop || now - s->cmd_t_prop > c->hold_ns) { o->reason = RG_GATE_OUT_HOLD; return; }' '' '' '' "${O[@]}"
  mut output_no_caps '!CAPS_OK(c, u2f(s->cmd[0]), u2f(s->cmd[1]), u2f(s->cmd[2]))' '0' '' '' "${O[@]}"
  mut output_no_finite 'if (!finite_bits(s->cmd[0]) || !finite_bits(s->cmd[1]) || !finite_bits(s->cmd[2]) ||' 'if (' '' '' "${O[@]}"
  mut valid_for_lease_plus_period 'const uint64_t lease_left = c->lease_ns - (now - s->refresh_ns);' \
      'const uint64_t lease_left = c->lease_ns + c->period_ns - (now - s->refresh_ns);' '' '' "${O[@]}"
  # latch and close
  mut latch_keeps_live 's->state = RG_GATE_LATCHED;' '' '' '' -DPG_TICK -DPG_GROUP=-10 "${U17[@]}"
  mut expire_churn 'else if (s->have_frame && lease_lapsed(s, c, now))' 'else if (lease_lapsed(s, c, now))' '' '' -DPG_TICK -DPG_GROUP=-10 "${U17[@]}"
  mut close_no_latch 'latch(s, s->final_seen ? RG_GATE_LATCH_CLOSE_CLEAN : RG_GATE_LATCH_CLOSE_ABRUPT, ev);' '' '' '' -DPG_CLOSE -DPG_GROUP=-10 "${U17[@]}"
  mut close_any_ocb 'if (s->writer != 0u && open_id == s->writer) {' 'if (s->writer != 0u) {' '' '' -DPG_CLOSE -DPG_GROUP=-10 "${U17[@]}"
  mut stop_no_latch 'latch(s, RG_GATE_LATCH_STOP, ev);' '' '' '' -DPG_EXPIRE -DPG_GROUP=-10 "${U17[@]}"
  mut fresh_not_reset 's->fresh = 0;' '' '' '' -DPG_APPLY -DPG_GROUP=6 "${U17[@]}"
  # writer binding
  mut foreign_accepted_when_alive 'if (s->writer != 0u && writer_alive(s, c, now)) {' 'if (0) {' '' '' -DPG_APPLY -DPG_GROUP=6 "${U17[@]}"
  mut no_bind_reset 's->last_cycle = 0;' '' 's->last_t_cycle = 0;' '' -DPG_APPLY -DPG_GROUP=81 $UF "${U17[@]}"
  mut takeover_no_latch 'latch(s, RG_GATE_LATCH_TAKEOVER, ev);' '' '' '' -DPG_APPLY -DPG_GROUP=6 "${U17[@]}"
  # re-arm
  mut unlatch_no_tdec_check 'if (f->t_decided_ns > s->latch_ns && f->t_decided_ns > s->last_counted_t_dec) {' \
      'if (f->t_decided_ns > s->last_counted_t_dec) {' '' '' -DPG_APPLY -DPG_GROUP=5 "${U17[@]}"
  mut unlatch_same_decision 'f->t_decided_ns > s->last_counted_t_dec) {' 'f->t_decided_ns >= s->last_counted_t_dec) {' '' '' -DPG_APPLY -DPG_GROUP=5 "${U17[@]}"
  mut unlatch_k_minus_1 'if (s->fresh >= c->unlatch_k) {' 'if (s->fresh + 1u >= c->unlatch_k) {' '' '' -DPG_APPLY -DPG_GROUP=5 "${U17[@]}"
  # frame checks
  mut refresh_on_refusal 'inc32(&s->foreign_bad);' 'inc32(&s->foreign_bad); s->refresh_ns = now;' '' '' -DPG_APPLY -DPG_GROUP=6 "${U17[@]}"
  mut no_crc '|| get32(b + 76) != rg_gate_crc32(b, 76))' ')' '' '' STUB -DPG_CODEC -DPG_GROUP=2 "${U129[@]}"
  mut no_order_check 'if (!(f->cycle > s->last_cycle && f->t_cycle_ns >= s->last_t_cycle)) {' 'if (0) {' '' '' -DPG_APPLY -DPG_GROUP=8 "${U17[@]}"
  mut no_future_tol_guard 'if (f->t_cycle_ns > now && f->t_cycle_ns - now > c->tol_ns) return RG_GATE_RC_CLOCK;' '' '' '' -DPG_APPLY -DPG_GROUP=8 "${U17[@]}"
  mut future_tol_unguarded 'f->t_cycle_ns > now && f->t_cycle_ns - now > c->tol_ns' 'f->t_cycle_ns - now > c->tol_ns' '' '' -DPG_APPLY -DPG_GROUP=8 "${U17[@]}"
  mut no_stale_check 'if (now > f->t_cycle_ns && now - f->t_cycle_ns > c->lease_ns) return RG_GATE_RC_STALE_FRAME;' '' '' '' -DPG_APPLY -DPG_GROUP=8 "${U17[@]}"
  mut zero_class_nonzero_passes '&& !zero)' '&& 0)' '' '' -DPG_APPLY -DPG_GROUP=1 "${U17[@]}"
  mut no_hold_check_at_accept 'if (f->t_cycle_ns - f->t_prop_ns > c->hold_ns) return 0;' '' '' '' -DPG_APPLY -DPG_GROUP=1 "${U17[@]}"
  # the time rule: every entry point raises now_hw first, every latch is dated at it, EXPIRE and
  # the output judge at now itself (hw_follows_now dates every latch at now: the bug of a now that
  # went back, e.g. a failed clock read)
  mut hw_follows_now 'if (now > s->now_hw) s->now_hw = now;' 's->now_hw = now;' '' '' -DPG_TICK -DPG_GROUP=-10 "${U17[@]}"
  mut no_hw_raise 'if (now > s->now_hw) s->now_hw = now;' '' '' '' -DPG_CLOSE -DPG_GROUP=-10 "${U17[@]}"
  mut init_hw_zero 'latch(s, RG_GATE_LATCH_START, &ev);' 's->now_hw = 0u; latch(s, RG_GATE_LATCH_START, &ev);' '' '' -DPG_INIT -DPG_GROUP=2 "${U67[@]}"
  mut expire_at_hw 'else if (s->have_frame && lease_lapsed(s, c, now))' 'else if (s->have_frame && lease_lapsed(s, c, s->now_hw))' '' '' -DPG_TICK -DPG_GROUP=-10 "${U17[@]}"
  mut output_lease_at_hw 'if (lease_lapsed(s, c, now)) { o->reason = RG_GATE_OUT_LEASE; return; }' \
      'if (lease_lapsed(s, c, now > s->now_hw ? now : s->now_hw)) { o->reason = RG_GATE_OUT_LEASE; return; }' '' '' "${O[@]}" -DPG_GROUP=1
  # codecs, caps, configuration, init, wrapper
  mut crc_table_entry '0x77073096u' '0x77073097u' '' '' -DPG_CODEC -DPG_GROUP=1 "${U129[@]}"
  mut decode_tdec_offset 'f->t_decided_ns = get64(b + 24);' 'f->t_decided_ns = get64(b + 32);' '' '' STUB -DPG_CODEC -DPG_GROUP=2 "${U129[@]}"
  mut encode_crc_short 'put32(out + 76, rg_gate_crc32(out, 76));' 'put32(out + 76, rg_gate_crc32(out, 72));' '' '' STUB -DPG_CODEC -DPG_GROUP=3 "${U129[@]}"
  mut motor_v_always 'if (pass) {' 'if (1) {' '' '' -DPG_MOTOR -DPG_GROUP=1 "${U129[@]}"
  mut motor_reserved_byte 'out[63] = 0;' 'out[63] = m->pub_kind;' '' '' STUB -DPG_MOTOR -DPG_GROUP=2 "${U129[@]}"
  mut caps_ignore_vy 'return x * x + y * y <= m * m && aw <= c->wmax_radps;' 'return x * x <= m * m && aw <= c->wmax_radps;' '' '' -DPG_CAPS --unwind 2
  mut yaw_signed 'const float aw = u2f(f2u(wz) & 0x7FFFFFFFu);' 'const float aw = wz;' '' '' -DPG_CAPS --unwind 2
  mut cfg_no_startup_check 'if (c->lease_ns + c->period_ns > c->watchdog_ns) return -8;' '' '' '' -DPG_INIT -DPG_GROUP=1 "${U67[@]}"
  mut init_live 'latch(s, RG_GATE_LATCH_START, &ev);' 'latch(s, RG_GATE_LATCH_START, &ev); s->state = RG_GATE_LIVE;' '' '' -DPG_INIT -DPG_GROUP=2 "${U67[@]}"
  mut write_ignores_decode_rc 'return rg_gate_apply(s, c, open_id, rc, &f, now, ev);' \
      'return rg_gate_apply(s, c, open_id, RG_GATE_RC_OK, &f, now, ev);' '' '' STUB -DPG_WRAP -DPG_CRC_ANY $UF --unwind 81
fi
wait
FAILS=0; LINES=0
for r in "$TMP"/*.res; do [ -e "$r" ] || continue; LINES=$((LINES+1)); cat "$r"; grep -q '^FAIL' "$r" && FAILS=$((FAILS+1)); done
echo "# $LINES job(s)"
echo "# $FAILS line(s) FAIL"
[ $LINES -gt 0 ] && [ $FAILS = 0 ]
