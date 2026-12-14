#!/bin/bash
# Release copy: send one commit to the build VM as `git archive` plus ./COMMIT, into a NEW
# directory ~/rg-release/<shortsha>-<UTC> there (never ~/reflexguard). Evidence runs start from
# such a copy, not from tools/sync_vm.sh: that one copies the working tree without .git or
# ./COMMIT, so the results files would say commit 'unknown'.
#
#   tools/release_copy.sh --dry-run [REF]   build and check the archive here, print the VM commands
#   tools/release_copy.sh --yes [REF]       the same, then run the VM commands
#
# REF is a tag, branch or commit (default HEAD). Only that commit is sent; uncommitted changes in
# this checkout are not. ./COMMIT holds the full sha on its first line (what regress_target.sh,
# gate_test.sh, reaction_test.py and gate_drive.py read), then "ref:", "tags:" and "utc:" lines.
# Before anything is sent the archive is extracted into a temp dir here and checked: ./COMMIT is
# the one written, the commit id git archive stores in the tar is the commit, and every file
# matches the commit's tree (path, blob id, executable bit). The temp dir is removed on exit.
#
# Transport as in tools/sync_vm.sh: gcloud compute ssh/scp with --configuration, --zone and
# --quiet. sync_vm.sh hard-codes the instance, the gcloud configuration and the zone; this script
# reads them from RG_VM, RG_GCLOUD_CONFIG and RG_VM_ZONE, which have no defaults (--yes refuses
# to run without them; --dry-run prints placeholders). On the VM it only creates ~/rg-release,
# the new directory (refused when it or its .tgz exists), the .tgz next to it and the extracted
# tree; it never deletes or overwrites anything there.
#
# Release checklist (evidence runs):
#   1. Tag: tag the release commit on the Mac (git tag -a <tag> <commit>).
#   2. git archive + ./COMMIT: tools/release_copy.sh --dry-run <tag>, then --yes <tag>; on the VM
#      work in the new ~/rg-release/<shortsha>-<UTC>, never in ~/reflexguard.
#   3. flock ~/qnx_target.lock: regress_target.sh, gate_test.sh and resmgr_smoke.sh each hold it
#      for their own run, and between runs nothing else may take it. Run them one after the other
#      and do not hold it from another shell for the session: regress_target.sh would wait for it,
#      gate_test.sh and resmgr_smoke.sh give up after LOCK_WAIT (exit 3). It is free when
#      `flock -n ~/qnx_target.lock true` succeeds.
#   4. llama-server stopped: llm_server.sh stop (~/rg_ai/llm_server.sh on the VM), then
#      `pgrep -x llama-server` prints nothing.
#   5. uptime and top 3 recorded: the results headers of regress_target.sh and gate_test.sh carry
#      them; note `uptime` and `ps -eo pcpu,comm --sort=-pcpu | sed -n 2,4p` at the session start.
#   6. No --allow-load (gate_test.sh, reaction_test.py): it labels a run NOT TIMING-CLEAN.
#   7. Regression under the name tools/results_index.py lists (gate_test.sh names its own files):
#      tools/regress_target.sh --out results/regression_$(head -c 7 COMMIT)_qnx_target_$(date -u +%F).txt
#      It refuses an existing file: name a re-run that day ..._<date>_r2.txt. On the Mac, add
#      _regression("<shortsha>", "<date>") (or "<date>_r2") to tools/results_index.py.
#   8. Copy the results files back unchanged and commit them; evidence is never rewritten.
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
cd "$here"

usage() { sed -n '2,/^set -euo/p' "$here/tools/${0##*/}" | sed '$d' | sed 's/^# \{0,1\}//'; }
die() { echo "release_copy: $*" >&2; exit 2; }
say() { echo "release_copy: $*"; }
sha() { if command -v sha256sum >/dev/null 2>&1; then sha256sum "$1" | cut -d' ' -f1; else shasum -a 256 "$1" | cut -d' ' -f1; fi; }

MODE=""; REF=""
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) [ -z "$MODE" ] || die "give --dry-run or --yes, not both"; MODE=dry ;;
    --yes) [ -z "$MODE" ] || die "give --dry-run or --yes, not both"; MODE=yes ;;
    -h|--help) usage; exit 0 ;;
    -*) die "unknown option '$1' (see --help)" ;;
    *) [ -z "$REF" ] || die "one REF only"; REF=$1 ;;
  esac
  shift
done
[ -n "$MODE" ] || die "nothing done: choose --dry-run (check here, print the VM commands) or --yes (send)"
REF=${REF:-HEAD}

# --- the VM: from the environment only (no defaults; see the header)
token() { case "$1" in ''|-*|*[!A-Za-z0-9_.-]*) return 1 ;; esac; }
VM=""; CFG=""; ZONE=""
for v in RG_VM RG_GCLOUD_CONFIG RG_VM_ZONE; do
  val=${!v:-}
  if [ -n "$val" ]; then token "$val" || die "$v may use [A-Za-z0-9_.-] only"
  elif [ "$MODE" = yes ]; then die "--yes needs $v (no default: tools/sync_vm.sh hard-codes the VM coordinates, this script takes them from RG_VM, RG_GCLOUD_CONFIG and RG_VM_ZONE)"
  else val="<$v>"; fi
  case "$v" in RG_VM) VM=$val ;; RG_GCLOUD_CONFIG) CFG=$val ;; RG_VM_ZONE) ZONE=$val ;; esac
done

# --- the commit
SHA=$(git rev-parse --verify --quiet "$REF^{commit}") || die "not a commit: $REF"
SHORT=$(git rev-parse --short=7 "$SHA")
FULLREF=$(git rev-parse --symbolic-full-name "$REF" 2>/dev/null || true)
if [ -n "$FULLREF" ] && [ "$FULLREF" != "$REF" ]; then REFNAME="$REF -> $FULLREF"; else REFNAME=$REF; fi
TAGS=$(git tag --points-at "$SHA" | tr '\n' ' ' | sed 's/ *$//')
UTC=$(date -u +%Y-%m-%dT%H:%M:%SZ)
NAME="$SHORT-$(printf '%s' "$UTC" | tr -d ':-')"
case "$NAME" in *[!0-9a-zA-Z-]*) die "internal error: bad directory name $NAME" ;; esac
say "commit $SHA (ref: $REFNAME; tags: ${TAGS:-none})"
[ -n "$TAGS" ] || say "NOTE: no tag points at $SHORT (checklist step 1: evidence runs use a tagged commit)"
if [ -n "$(git status --porcelain --untracked-files=no 2>/dev/null)" ]; then
  say "NOTE: this checkout has uncommitted changes; they are not sent (git archive sends $SHORT as committed)"
fi

# --- the archive, built and checked here
TMP=$(mktemp -d "${TMPDIR:-/tmp}/rg_release.XXXXXX")
trap 'rm -rf "$TMP"' EXIT
mkdir "$TMP/meta" "$TMP/check"
printf '%s\nref: %s\ntags: %s\nutc: %s\n' "$SHA" "$REFNAME" "${TAGS:-none}" "$UTC" > "$TMP/meta/COMMIT"
TGZ="$TMP/$NAME.tgz"
git archive --format=tar --add-file="$TMP/meta/COMMIT" "$SHA" | gzip -n > "$TGZ"

verify() {   # the extracted archive against the commit; prints the problem and fails, or the file count
  local d="$TMP/check" n
  tar -xzf "$TGZ" -C "$d" || { echo "the archive does not extract"; return 1; }
  cmp -s "$TMP/meta/COMMIT" "$d/COMMIT" || { echo "./COMMIT is missing or differs"; return 1; }
  [ "$(head -n 1 "$d/COMMIT")" = "$SHA" ] || { echo "./COMMIT line 1 is not $SHA"; return 1; }
  # (get-tar-commit-id reads only the first 1024 bytes: gzip may see a closed pipe. It is started
  # in /: git 2.39.5 (Apple Git-154) printed nothing and returned 1 when started in a directory
  # whose path is longer than 128 characters, also with -C /)
  [ "$(gzip -dc "$TGZ" 2>/dev/null | (cd / && git get-tar-commit-id))" = "$SHA" ] || { echo "the tar's commit id is not $SHA"; return 1; }
  # "path<TAB>mode<TAB>blob id" for every file, from the commit and from the extracted tree (a
  # symlink in the tree would show up as a difference; there are none)
  git -c core.quotepath=off ls-tree -r "$SHA" > "$TMP/tree" || { echo "git ls-tree failed"; return 1; }
  awk -F'\t' '{ split($1, a, " "); if (a[2] == "blob") print $2 "\t" a[1] "\t" a[3] }' "$TMP/tree" \
    | LC_ALL=C sort > "$TMP/want"
  (cd "$d" && find . -type f ! -path ./COMMIT | sed 's|^\./||' | LC_ALL=C sort) > "$TMP/paths"
  (cd "$d" && find . -type f -perm -0100 ! -path ./COMMIT | sed 's|^\./||') > "$TMP/exec"
  awk 'FILENAME == ARGV[1] { x[$0] = 1; next } { print (($0 in x) ? "100755" : "100644") }' \
    "$TMP/exec" "$TMP/paths" > "$TMP/modes"
  awk -v d="$d/" '{ print d $0 }' "$TMP/paths" | git hash-object --no-filters --stdin-paths > "$TMP/ids" \
    || { echo "git hash-object failed"; return 1; }
  paste "$TMP/paths" "$TMP/modes" "$TMP/ids" | LC_ALL=C sort > "$TMP/have"
  if ! cmp -s "$TMP/want" "$TMP/have"; then
    echo "the files differ from the commit's tree (< commit, > archive):"
    diff "$TMP/want" "$TMP/have" | grep '^[<>]' | head -n 10
    return 1
  fi
  n=$(wc -l < "$TMP/want" | tr -d ' ')
  [ "$n" -gt 0 ] || { echo "no files in the commit's tree"; return 1; }
  echo "$n"
}
if ! out=$(verify); then die "archive check FAILED, nothing sent: $out"; fi
TGZ_SHA=$(sha "$TGZ")
say "archive $NAME.tgz: $out files of the commit + ./COMMIT, $(wc -c < "$TGZ" | tr -d ' ') bytes, sha256 $TGZ_SHA"
say "checked here: ./COMMIT (line 1 = the commit), the tar's commit id, all $out files (path, blob id, executable bit)"
say "./COMMIT:"
sed 's/^/  /' "$TMP/meta/COMMIT"

# --- on the VM (tokens only: NAME, SHA and TGZ_SHA are checked above; ~ is the VM's home)
STEP1="mkdir -p ~/rg-release && cd ~/rg-release && if [ -e $NAME ] || [ -e $NAME.tgz ]; then echo EXISTS; exit 3; fi && mkdir $NAME"
STEP3="cd ~/rg-release/$NAME && [ \"\$(sha256sum < ../$NAME.tgz | cut -c1-64)\" = $TGZ_SHA ] && tar -xzf ../$NAME.tgz && [ \"\$(head -n 1 COMMIT)\" = $SHA ] && cat COMMIT && echo READY ~/rg-release/$NAME"
GC=(--configuration="$CFG" --zone="$ZONE" --quiet)
gc_show() { printf '  gcloud compute %s --configuration=%s --zone=%s --quiet%s\n' "$1" "$CFG" "$ZONE" "$2"; }
if [ "$MODE" = dry ]; then
  say "VM commands (dry run: none of them is run; a real run needs --yes):"
  gc_show "ssh $VM" " --command='$STEP1'"
  gc_show "scp $TGZ $VM:~/rg-release/$NAME.tgz" ""
  gc_show "ssh $VM" " --command='$STEP3'"
  say "DRY RUN OK: nothing was sent (the local archive is removed on exit)"
  exit 0
fi

say "VM step 1/3: create ~/rg-release/$NAME (refused if it or $NAME.tgz exists)"
rc=0; out=$(gcloud compute ssh "$VM" "${GC[@]}" --command="$STEP1" 2>&1) || rc=$?
[ -z "$out" ] || printf '%s\n' "$out" | sed 's/^/  vm: /'
if [ "$rc" -ne 0 ]; then
  case "$out" in *EXISTS*) say "REFUSED: ~/rg-release/$NAME or $NAME.tgz exists on the VM; nothing sent"; exit 3 ;; esac
  say "FAILED: VM step 1 (exit $rc); nothing sent"; exit 1
fi
say "VM step 2/3: copy $NAME.tgz"
gcloud compute scp "$TGZ" "$VM:~/rg-release/$NAME.tgz" "${GC[@]}" >/dev/null \
  || { say "FAILED: the copy; ~/rg-release/$NAME stays empty on the VM (nothing deleted); run again for a new name"; exit 1; }
say "VM step 3/3: check the copy's sha256, extract, check ./COMMIT"
gcloud compute ssh "$VM" "${GC[@]}" --command="$STEP3" \
  || { say "FAILED: check or extract on the VM; see ~/rg-release/$NAME there (nothing deleted)"; exit 1; }
say "RELEASE COPY OK: commit $SHA in ~/rg-release/$NAME on the VM; next, checklist steps 3-8"
