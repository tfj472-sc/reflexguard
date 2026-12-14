#!/usr/bin/env bash
# Run every CBMC proof for qnx/src/rg_auth.c and print PASS/FAIL per property.
#
#   qnx/proofs/run_proofs_auth.sh            # proofs against qnx/src/rg_auth.c
#   qnx/proofs/run_proofs_auth.sh --patched  # same proofs against a temporary copy of rg_auth.c with
#                                            # a1_slot_usable.diff (auth F1/F2 = AF1/AF2) and a5_parse_wipe.diff (auth F3 = B3, docs/assurance.md)
#   qnx/proofs/run_proofs_auth.sh --full     # also larger bounds (A5L, A7L) and the monolithic real-SHA A1 (slow)
#   qnx/proofs/run_proofs_auth.sh --only 'A4|A6'   # run only lines whose name matches the regex
#
# Env: CBMC (default cbmc), SAT (default cadical), JOBS parallel cbmc runs (default 3),
#      PROOF_TIMEOUT seconds per proof (default 900).
# PASS means the property was established as stated (or, for lines marked "expect cbmc=fail",
# that cbmc found the expected violation). Exit status 0 iff every line is PASS.
#
# Two models of the code are used (see the header of each harness):
#   REAL   ../src/rg_auth.c as is (real SHA-256 / HMAC-SHA256).
#   UF     a temporary copy in which ONLY the definition of rg_hmac_sha256 is renamed to
#          rg_hmac_sha256_real, so the harness supplies rg_hmac_sha256 as an uninterpreted
#          function (A2r, A3, A9). Everything else, including compute_tag, is the real code.
set -u
cd "$(dirname "$0")"
CBMC=${CBMC:-cbmc}; SAT=${SAT:-cadical}; TO=${PROOF_TIMEOUT:-900}; JOBS=${JOBS:-3}
SRC=../src/rg_auth.c; INC=../src
PATCHED=0; QUICK=0; FULL=0; ONLY=''
while [ $# -gt 0 ]; do case $1 in --patched) PATCHED=1;; --quick) QUICK=1;; --full) FULL=1;; --only) shift; ONLY=$1;;
  *) echo "unknown arg $1"; exit 2;; esac; shift; done
command -v "$CBMC" >/dev/null || { echo "cbmc not found (brew install cbmc)"; exit 2; }
TMP=$(mktemp -d "${TMPDIR:-/tmp}/rgauthproofs.XXXXXX"); trap 'rm -rf "$TMP"' EXIT
echo "# $("$CBMC" --version | head -1), SAT=$SAT, JOBS=$JOBS, timeout ${TO}s/proof, $(date '+%Y-%m-%d %H:%M %Z')"

if [ $PATCHED = 1 ]; then
  patch -s -o "$TMP/rg_auth_p1.c" "$SRC" < a1_slot_usable.diff || { echo "a1_slot_usable.diff does not apply (code changed?)"; exit 2; }
  patch -s -o "$TMP/rg_auth.c" "$TMP/rg_auth_p1.c" < a5_parse_wipe.diff || { echo "a5_parse_wipe.diff does not apply (code changed?)"; exit 2; }
  SRC="$TMP/rg_auth.c"; echo "# target: rg_auth.c + a1_slot_usable.diff + a5_parse_wipe.diff ($(shasum -a 256 "$SRC" | cut -c1-16))"
  RAWEXP=pass; A3D=-DA3_PATCHED   # A3's "slot usable" definition follows the patched code
else
  echo "# target: $SRC ($(shasum -a 256 $SRC | cut -c1-16))"
  RAWEXP=fail; A3D=   # F1/F2: expected violations on the unpatched code (see results file)
fi
UF="$TMP/rg_auth_ufmac.c"
perl -pe 's/^void rg_hmac_sha256\(/void rg_hmac_sha256_real(/' "$SRC" > "$UF"
[ "$(diff "$SRC" "$UF" | grep -c '^>')" = 1 ] || { echo "UF copy: expected exactly one renamed line"; exit 2; }

N=0
# job NAME EXPECT(pass|fail) harness.c [cbmc args...]   -- queued, results printed in order
job() {
  local name=$1 expect=$2 h=$3; shift 3
  if [ -n "$ONLY" ] && ! printf '%s' "$name" | grep -Eq "$ONLY"; then return; fi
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
      printf '%-4s %-66s cbmc=%-7s %5ss\n' "$v" "$name" "$res" $((SECONDS-t0))
      if [ "$res" = fail ]; then
        grep -E '\] .*: FAILURE' "$TMP/$id.log" | sed 's/^/       /' | head -6
        # last value of the named counterexample variables (cex_*) and of key inputs
        grep -E '^  (cex_[a-z0-9_]*|n|L|len|kl|ml|s1|s2)=' "$TMP/$id.log" \
          | awk '{k=$1; sub(/=.*/,"",k); last[k]=$1} END{for(k in last) printf "       cex %s\n", last[k]}' | sort
      fi
      case $res in error|timeout) tail -3 "$TMP/$id.log" | sed 's/^/       /';; esac
    } > "$TMP/$id.res"
  ) &
}
# memory-safety flags; --unsigned-overflow-check only where wrap-around is not intended
# (SHA-256, CRC-32 and the ct_equal 0 -> 1 mapping wrap on purpose)
MEM=(--bounds-check --pointer-check --signed-overflow-check --undefined-shift-check)
UNW=(--unwind 65 --unwindset rg_sha256_update.0:5 --unwinding-assertions)

UFA=("$UF" -I"$INC" -DUF_MAC)
job "A1  UF: verify mem-safe, codes, source_out; any pkt, KR_WF keyring"   pass a1_packet_memsafe.c "${UFA[@]}" "${UNW[@]}" "${MEM[@]}"
job "A1s UF: sign mem-safe, header/frame on OK; any pkt, any key_id"       pass a1_packet_memsafe.c "${UFA[@]}" -DA1_SIGN "${UNW[@]}" "${MEM[@]}"
job "A1r UF: verify, RAW keyring bytes (F1: expect cbmc=$RAWEXP)"          $RAWEXP a1_packet_memsafe.c "${UFA[@]}" -DA1_RAW "${UNW[@]}" "${MEM[@]}"
job "A1rs UF: sign, RAW keyring bytes (F1: expect cbmc=$RAWEXP)"           $RAWEXP a1_packet_memsafe.c "${UFA[@]}" -DA1_RAW -DA1_SIGN "${UNW[@]}" "${MEM[@]}"
job "A2  UF: OK -> flag,key_id<8,in use,rsvd 0,src bound, src in {0,1}"   pass a2_verify_binding.c "${UFA[@]}" "${UNW[@]}" "${MEM[@]}"
job "A2w UF: wiped/init keyring: verify never OK, sign -> ERR_KEY_ID"      pass a2_verify_binding.c "${UFA[@]}" -DA2_WIPED --unwind 537 --unwindset rg_sha256_update.0:5 --unwinding-assertions "${MEM[@]}"
job "A2r UF: RAW keyring: OK -> source in {0,1} (F2: expect cbmc=$RAWEXP)" $RAWEXP a2_verify_binding.c "${UFA[@]}" -DA2_RAW "${UNW[@]}"
job "A5  parse_line: mem-safe, frame, KR_API kept, any line L<=40"         pass a5_parse_line.c "$SRC" -I"$INC" -DA5_MAXLEN=40 --unwind 42 --unwindset slot_api_ok.0:65,slot_api_ok.1:65,slot_eq.0:65,rg_keyring_parse_line.6:65 --unwinding-assertions "${MEM[@]}" --unsigned-overflow-check --memory-leak-check
job "A3  UF: MAC iff cheap checks; over (slot key,len,pkt,52); OK<=>tag"   pass a3_tag_compare.c "$UF" -I"$INC" $A3D "${UNW[@]}" "${MEM[@]}"
job "A3r REAL: concrete key+pkt, any tag: OK <=> tag == Python HMAC"      pass a3_tag_compare.c "$SRC" -I"$INC" -DA3_REAL "${UNW[@]}" "${MEM[@]}"
job "A4  ct_equal == (memcmp==0), all a,b, all n<=8, in bounds"            pass a4_ct_equal.c "$SRC" -I"$INC" --unwind 9 --unwinding-assertions "${MEM[@]}" --memory-leak-check
job "A4t n=8: loop really runs 8 times (unwind 8 must fail)"               fail a4_ct_equal.c "$SRC" -I"$INC" -DA4_N=8 --unwind 9 --unwindset rg_auth_ct_equal.0:8 --unwinding-assertions
job "A6  wipe/init zero all 536 bytes, nothing outside, NULL ok"           pass a6_wipe.c "$SRC" -I"$INC" --unwind 537 --unwinding-assertions "${MEM[@]}" --unsigned-overflow-check
# A5, A7 and A8 did not finish on the shared, swapping machine on 2026-11-30 (A5: L<=96/40/12, A7: L<=130/72/24,
# A8: per key_id 0..2); see results/proofs_auth_2026-11-30.txt. Re-run on an idle machine.
job "A7  REAL sha256 update x3 any splits, L<=72: mem-safe + ctx inv."     pass a7_sha_memsafe.c "$SRC" -I"$INC" -DA7_MAXLEN=72 "${UNW[@]}" "${MEM[@]}" --memory-leak-check --slice-formula
job "A7h REAL hmac_sha256 mem-safe, klen<=64, mlen==52 (compute_tag use)" pass a7_sha_memsafe.c "$SRC" -I"$INC" -DA7_HMAC -DA7_KMAX=64 -DA7_M52 "${UNW[@]}" "${MEM[@]}" --memory-leak-check --slice-formula
job "A7H REAL hmac_sha256 mem-safe, klen<=72 (hashed-key path), mlen<=64" pass a7_sha_memsafe.c "$SRC" -I"$INC" -DA7_HMAC -DA7_KMAX=72 -DA7_MMAX=64 "${UNW[@]}" "${MEM[@]}" --memory-leak-check --slice-formula
for k in 0 1 2 3 4 5 6 7 OOR; do
  if [ $k = OOR ]; then kd=-DA8_KID_OOR; kn='>=8'; else kd=-DA8_KID=$k; kn="=$k"; fi
  job "A8  keyring_set key_id$kn: exact contract, frame, KR_API kept, len<=72" pass a8_keyring_set.c "$SRC" -I"$INC" $kd --unwind 73 --unwinding-assertions "${MEM[@]}" --unsigned-overflow-check --memory-leak-check
done
job "A9  UF: verify(sign(P)) == OK, source_out == key's source"            pass a9_sign_verify_uf.c "$UF" -I"$INC" "${UNW[@]}" "${MEM[@]}"
job "A9t UF+injective, Dolev-Yao: any change to bytes 0..51 -> reject"     pass a9_sign_verify_uf.c "$UF" -I"$INC" -DA9_TAMPER "${UNW[@]}" "${MEM[@]}"
if [ $FULL = 1 ]; then
  # larger bounds: did not finish within 600 s on the shared machine (2026-11-30)
  job "A5L parse_line, any line L<=96"                                       pass a5_parse_line.c "$SRC" -I"$INC" --unwind 98 --unwinding-assertions "${MEM[@]}" --unsigned-overflow-check --memory-leak-check
  job "A7L REAL sha256 update x3 any splits, L<=130"                          pass a7_sha_memsafe.c "$SRC" -I"$INC" "${UNW[@]}" "${MEM[@]}" --memory-leak-check --slice-formula
  # monolithic real-SHA-256 versions of A1 (did not finish in 15 min on the shared 16 GB machine)
  job "A1-real verify, REAL HMAC, KR_WF keyring (monolithic)"              pass a1_packet_memsafe.c "$SRC" -I"$INC" "${UNW[@]}" "${MEM[@]}" --slice-formula
  job "A1-real-sign, REAL HMAC, KR_WF keyring (monolithic)"                 pass a1_packet_memsafe.c "$SRC" -I"$INC" -DA1_SIGN "${UNW[@]}" "${MEM[@]}" --slice-formula
fi

# A4s: structural "no early exit" check on the GOTO program of rg_auth_ct_equal (no solver):
# exactly one conditional jump, and it is the loop guard i < n; i is only set to 0 and i + 1.
if [ -z "$ONLY" ] || printf 'A4s' | grep -Eq "$ONLY"; then
  "$CBMC" "$SRC" -I"$INC" --function rg_auth_ct_equal --show-goto-functions 2>/dev/null \
    | awk '/^rg_auth_ct_equal /{f=1;next} f&&/END_FUNCTION/{exit} f' > "$TMP/ct.goto"
  nif=$(grep -c ' IF ' "$TMP/ct.goto"); guard=$(grep ' IF ' "$TMP/ct.goto" | sed 's/^ *[0-9]*: *//')
  iasg=$(grep -E 'ASSIGN rg_auth_ct_equal::1::i :=' "$TMP/ct.goto" | sed 's/^ *//' | sort -u | tr '\n' ';')
  if [ "$nif" = 1 ] && [ "$guard" = 'IF ¬(rg_auth_ct_equal::1::i < rg_auth_ct_equal::n) THEN GOTO 2' ] \
     && [ "$iasg" = 'ASSIGN rg_auth_ct_equal::1::i := cast(0, unsignedbv[64]);ASSIGN rg_auth_ct_equal::1::i := rg_auth_ct_equal::1::i + 1;' ]; then
    printf '%-4s %-66s goto=ok\n' PASS "A4s ct_equal: only branch is i<n, i:=0/i+1 -> exactly n iterations"
  else
    printf '%-4s %-66s goto=? (%s IFs: %s)\n' FAIL "A4s ct_equal: only branch is i<n, i:=0/i+1 -> exactly n iterations" "$nif" "$guard"
  fi > "$TMP/zzz_a4s.res"
fi
wait
FAILS=0
for r in "$TMP"/*.res; do [ -e "$r" ] || continue; cat "$r"; grep -q '^FAIL' "$r" && FAILS=$((FAILS+1)); done
echo "# $FAILS line(s) FAIL"
[ $FAILS = 0 ]
