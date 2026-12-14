#!/bin/bash
# Send source to rg-isaac's ~/rg/src/<name>/, or input logs to ~/rg/in/<name>/, over IAP (run on
# the Mac, with bash).
#
#   sim/isaac/vm/push_src.sh --dry-run (--sha REF | --dev)   build and check here, print the VM commands
#   sim/isaac/vm/push_src.sh --yes (--sha REF | --dev)       the same, then run them
#   sim/isaac/vm/push_src.sh --dry-run|--yes --inputs DIR --name NAME
#
#   --sha REF  one commit as `git archive` plus ./COMMIT (line 1 = the full sha, then "ref:",
#              "tags:", "utc:" lines), checked before sending as tools/release_copy.sh does:
#              ./COMMIT is the one written, the tar's commit id is the commit, and every file
#              matches the commit's tree (path, blob id, executable bit). The only kind of source
#              a take that may reach the video is made from.
#   --dev      this checkout's working tree including uncommitted changes (tracked files, plus
#              untracked files under sim/isaac that git does not ignore), packed with tar;
#              ./COMMIT line 1 is "<full sha of HEAD>-DIRTY". Checked before sending: the archive
#              holds exactly those files, with the working tree's contents and executable bits.
#              For debugging only: meta.json records dirty: true and such takes never reach the
#              video.
#   --inputs DIR --name NAME
#              every regular file directly in DIR (names of [A-Za-z0-9_.-]) into a new
#              ~/rg/in/NAME/, so DIR holds the inputs only: e.g. the six CSVs (sim5_*.csv,
#              kill9.csv) copied out of a gate_test.sh run directory, never the run directory
#              itself, whose logs would all go too (NAME [A-Za-z0-9_.-]{1,64}, not . or ..;
#              DIR without a ':', which gcloud compute scp would read as <vm>:<path>); the
#              sha256 of every file is printed here
#              and checked on the VM (sha256sum -c). The container sees them read-only as
#              /in/NAME/<file>; the replay records each input's path and sha256 in its meta.json.
#              Inputs never travel with a --dev push, so a sha-pinned source stays clean.
# <name> of a source push: <shortsha>-<UTC> (--dev: <shortsha>-dirty-<UTC>). On the VM the script
# only creates ~/rg/src or ~/rg/in, the new directory (refused when it, or for a source push its
# .tgz, exists: exit 9), the .tgz next to it and the extracted tree, or the input files; it never
# deletes or overwrites anything there. It prints the name (take.sh --src takes it). The local
# temporary directory is removed on exit.
# Transport: gcloud compute ssh / scp --tunnel-through-iap --zone --configuration --quiet.
# Environment (no defaults: --yes refuses without them, --dry-run prints placeholders):
#   RG_ISAAC_VM, RG_ISAAC_ZONE, RG_GCLOUD_CONFIG (the gcloud configuration; never the active or
#   default one: a CLOUDSDK_* variable, which gcloud would let override it, is refused, except
#   CLOUDSDK_PYTHON*); PY (python3) reads rgisaac/wire.py.
# SSH: --yes needs ~/.ssh/google_compute_engine and its .pub, the key that the first manual
# gcloud compute ssh made (README). gcloud adds that public key to the project's metadata (or the
# OS Login profile) when it is not there yet; this script never makes a key.
# Exit codes: 0, 1 a check or the transfer failed, 2 usage, 9 the name exists on the VM.
# The dry run works under macOS /bin/bash 3.2 with a fake gcloud (tests/test_vm_dry.sh).
set -u
set -o pipefail
usage() { sed -n '2,/^set -u/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; }
say() { echo "push_src: $*"; }
die() { echo "push_src: $*" >&2; exit 2; }
fail() { echo "push_src: FAILED: $*" >&2; exit 1; }
fmt() {   # a command line as one would type it (single quotes where needed)
  local a out=""
  for a in "$@"; do
    case "$a" in ''|*[!A-Za-z0-9_./:=@%+,^-]*) a="'$(printf '%s' "$a" | sed "s/'/'\\\\''/g")'" ;; esac
    out="$out${out:+ }$a"
  done
  printf '%s' "$out"
}
sha() { if command -v sha256sum >/dev/null 2>&1; then sha256sum "$1" | cut -d' ' -f1; else shasum -a 256 "$1" | cut -d' ' -f1; fi; }

MODE=""; KIND=""; REF=""; IN_DIR=""; IN_NAME=""
one_kind() { [ -z "$KIND" ] || die "give one of --sha REF, --dev, --inputs DIR"; }
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) [ -z "$MODE" ] || die "give --dry-run or --yes, not both"; MODE=dry ;;
    --yes) [ -z "$MODE" ] || die "give --dry-run or --yes, not both"; MODE=yes ;;
    --sha) one_kind; [ $# -ge 2 ] || die "--sha needs a REF"; KIND=sha; REF=$2; shift ;;
    --dev) one_kind; KIND=dev ;;
    --inputs) one_kind; [ $# -ge 2 ] || die "--inputs needs a directory"; KIND=inputs; IN_DIR=$2; shift ;;
    --name) [ $# -ge 2 ] || die "--name needs a name"; IN_NAME=$2; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown argument '$1' (see --help)" ;;
  esac
  shift
done
[ -n "$MODE" ] || die "nothing done: choose --dry-run (check here, print the VM commands) or --yes (send)"
[ -n "$KIND" ] || die "choose --sha REF, --dev or --inputs DIR --name NAME"
if [ "$KIND" = inputs ]; then [ -n "$IN_NAME" ] || die "--inputs needs --name NAME"
else [ -z "$IN_NAME" ] || die "--name goes with --inputs"; fi
case "$IN_DIR" in ''|/*) ;; *) IN_DIR=$PWD/$IN_DIR ;; esac    # before the cd below
case "$IN_DIR" in *:*) die "--inputs $IN_DIR: gcloud compute scp would read a path with ':' as <vm>:<path>" ;; esac

ROOT=$(cd "$(dirname "$0")/../../.." && pwd) || exit 2
cd "$ROOT" || exit 2
PY=${PY:-python3}
WIRE=$("$PY" -c 'import sys; sys.path.insert(0, sys.argv[1]); from rgisaac import wire as w
print(w.VM_SRC_ROOT); print(w.VM_IN_ROOT); print(w.DIRTY_SUFFIX)
name = sys.argv[2]
print("ok" if w.INPUT_NAME_RE.match(name) and name not in (".", "..") else "bad")' \
  "$ROOT/sim/isaac" "$IN_NAME") || die "cannot read sim/isaac/rgisaac/wire.py with $PY"
SRC_ROOT=$(printf '%s\n' "$WIRE" | sed -n 1p)
IN_ROOT=$(printf '%s\n' "$WIRE" | sed -n 2p)
DIRTY=$(printf '%s\n' "$WIRE" | sed -n 3p)
NAME_OK=$(printf '%s\n' "$WIRE" | sed -n 4p)

# --- the VM: from the environment only (no defaults; never the active gcloud configuration)
for v in $(compgen -e); do
  case "$v" in
    CLOUDSDK_PYTHON*) ;;
    CLOUDSDK_*) die "$v is set: gcloud would let it override the configuration RG_GCLOUD_CONFIG names (unset it for this command)" ;;
  esac
done
token() { case "$1" in ''|-*|*[!A-Za-z0-9_.-]*) return 1 ;; esac; }
VM=""; ZONE=""; CFG=""
for v in RG_ISAAC_VM RG_ISAAC_ZONE RG_GCLOUD_CONFIG; do
  val=${!v:-}
  if [ -n "$val" ]; then token "$val" || die "$v may use [A-Za-z0-9_.-] only"
  elif [ "$MODE" = yes ]; then die "--yes needs $v (no default; the gcloud configuration is never the active one)"
  else val="<$v>"; fi
  case "$v" in RG_ISAAC_VM) VM=$val ;; RG_ISAAC_ZONE) ZONE=$val ;; RG_GCLOUD_CONFIG) CFG=$val ;; esac
done
case "${HOME:-}" in /*) ;; *) die "HOME must be an absolute path" ;; esac
KEY=$HOME/.ssh/google_compute_engine
if [ ! -f "$KEY" ] || [ ! -f "$KEY.pub" ]; then
  [ "$MODE" = dry ] || die "--yes needs the SSH key $KEY and $KEY.pub: run the README's manual gcloud compute ssh once (this script never makes a key)"
  say "NOTE: $KEY or $KEY.pub is missing: --yes refuses until the README's manual gcloud compute ssh made them"
fi
# G1 check: gcloud compute scp over IAP expands ~ in the VM's paths (as for ssh --command)
GC=(--tunnel-through-iap --zone="$ZONE" --configuration="$CFG" --quiet)

TMP=$(mktemp -d "${TMPDIR:-/tmp}/rg_push_src.XXXXXX") || fail "mktemp failed"
trap 'rm -rf "$TMP"' EXIT
UTC=$(date -u +%Y-%m-%dT%H:%M:%SZ)
STAMP=$(printf '%s' "$UTC" | tr -d ':-')

vm_ssh() {   # $1 the step's label, $2 the remote command: run it (exit 9 on EXISTS, 1 on failure)
  local rc=0 out
  say "VM: $1"
  out=$(gcloud compute ssh "$VM" "${GC[@]}" --command="$2" 2>&1) || rc=$?
  [ -z "$out" ] || printf '%s\n' "$out" | sed 's/^/  vm: /'
  if [ "$rc" -ne 0 ]; then
    case "$out" in *EXISTS*) say "REFUSED: the name exists on the VM; nothing sent"; exit 9 ;; esac
    fail "$1 (exit $rc)"
  fi
}
print_vm() {   # the dry run's view of the VM commands
  say "VM commands (dry run: none of them is run; a real run needs --yes):"
  local line
  for line in "$@"; do echo "  $line"; done
  say "DRY RUN OK: nothing was sent (the local temporary directory is removed on exit)"
  exit 0
}

# ------------------------------------------------------------------ --inputs DIR --name NAME
if [ "$KIND" = inputs ]; then
  [ "$NAME_OK" = ok ] || die "--name must match [A-Za-z0-9_.-]{1,64} and not be . or .."
  [ -d "$IN_DIR" ] || die "--inputs: $IN_DIR is not a directory"
  FILES=(); SUMS=(); QSUMS=""
  for f in "$IN_DIR"/*; do
    [ -f "$f" ] && [ ! -L "$f" ] || continue          # regular files directly in DIR only
    b=${f##*/}
    case "$b" in *[!A-Za-z0-9_.-]*) die "--inputs: $b: file names may use [A-Za-z0-9_.-] only" ;; esac
    s=$(sha "$f") || fail "sha256 of $f"
    FILES+=("$f"); SUMS+=("$s  $b"); QSUMS="$QSUMS \"$s  $b\""
  done
  [ ${#FILES[@]} -gt 0 ] || die "--inputs: no regular file in $IN_DIR"
  say "inputs for $IN_ROOT/$IN_NAME (sha256, file):"
  printf '  %s\n' "${SUMS[@]}"
  STEP1="mkdir -p $IN_ROOT && cd $IN_ROOT && if [ -e $IN_NAME ]; then echo EXISTS; exit 3; fi && mkdir $IN_NAME"
  STEP3="cd $IN_ROOT/$IN_NAME && printf \"%s\\n\"$QSUMS | sha256sum -c --strict - && echo READY $IN_ROOT/$IN_NAME"
  SCP=(gcloud compute scp "${FILES[@]}" "$VM:$IN_ROOT/$IN_NAME/" "${GC[@]}")
  if [ "$MODE" = dry ]; then
    print_vm "$(fmt gcloud compute ssh "$VM" "${GC[@]}" --command="$STEP1")" "$(fmt "${SCP[@]}")" \
      "$(fmt gcloud compute ssh "$VM" "${GC[@]}" --command="$STEP3")"
  fi
  vm_ssh "step 1/3: create $IN_ROOT/$IN_NAME (refused if it exists)" "$STEP1"
  say "VM: step 2/3: copy ${#FILES[@]} files"
  "${SCP[@]}" > /dev/null || fail "the copy; $IN_ROOT/$IN_NAME may hold part of it on the VM (nothing deleted)"
  vm_ssh "step 3/3: check every file's sha256 there" "$STEP3"
  say "INPUTS OK: the replay reads them as /in/$IN_NAME/<file>"
  exit 0
fi

# ------------------------------------------------------------------ --sha REF | --dev
mkdir "$TMP/meta" "$TMP/check" || fail "mkdir in $TMP"
if [ "$KIND" = sha ]; then
  SHA=$(git rev-parse --verify --quiet "$REF^{commit}") || die "not a commit: $REF"
  FULLREF=$(git rev-parse --symbolic-full-name "$REF" 2>/dev/null || true)
  if [ -n "$FULLREF" ] && [ "$FULLREF" != "$REF" ]; then REFNAME="$REF -> $FULLREF"; else REFNAME=$REF; fi
  LINE1=$SHA
else
  SHA=$(git rev-parse --verify --quiet HEAD) || die "no HEAD commit here"
  REFNAME="working tree of $(git rev-parse --symbolic-full-name HEAD 2>/dev/null || echo HEAD), uncommitted changes included"
  LINE1=$SHA$DIRTY
fi
SHORT=$(git rev-parse --short=7 "$SHA") || fail "git rev-parse"
TAGS=$(git tag --points-at "$SHA" | tr '\n' ' ' | sed 's/ *$//')
if [ "$KIND" = sha ]; then NAME="$SHORT-$STAMP"; else NAME="$SHORT-dirty-$STAMP"; fi
case "$NAME" in *[!0-9a-zA-Z-]*) fail "internal error: bad directory name $NAME" ;; esac
printf '%s\nref: %s\ntags: %s\nutc: %s\n' "$LINE1" "$REFNAME" "${TAGS:-none}" "$UTC" > "$TMP/meta/COMMIT"
TGZ="$TMP/$NAME.tgz"

describe_files() {   # "path<TAB>mode<TAB>blob id" of the files listed in $2 (relative to dir $1), sorted
  local p
  awk -v d="$1/" '{ print d $0 }' "$2" | git hash-object --no-filters --stdin-paths > "$TMP/ids" || return 1
  while IFS= read -r p; do
    if [ -x "$1/$p" ]; then echo 100755; else echo 100644; fi
  done < "$2" > "$TMP/modes"
  paste "$2" "$TMP/modes" "$TMP/ids" | LC_ALL=C sort
}
if [ "$KIND" = sha ]; then
  git archive --format=tar --add-file="$TMP/meta/COMMIT" "$SHA" | gzip -n > "$TGZ" || fail "git archive"
  git -c core.quotepath=off ls-tree -r "$SHA" > "$TMP/tree" || fail "git ls-tree"
  awk -F'\t' '{ split($1, a, " "); if (a[2] == "blob") print $2 "\t" a[1] "\t" a[3] }' "$TMP/tree" \
    | LC_ALL=C sort > "$TMP/want"
else
  # the working tree: tracked files that exist, plus untracked, not ignored files under sim/isaac
  { git ls-files -z && git ls-files -z --others --exclude-standard -- sim/isaac; } > "$TMP/z" \
    || fail "git ls-files"
  : > "$TMP/list"
  while IFS= read -r -d '' p; do
    case "$p" in *$'\t'*|*$'\n'*) fail "a path with a tab or newline is not sent: $p" ;; esac
    if [ -L "$p" ]; then fail "--dev does not send symlinks: $p"; fi
    if [ -f "$p" ]; then printf '%s\n' "$p" >> "$TMP/list"; fi   # a deleted tracked file is left out
  done < "$TMP/z"
  LC_ALL=C sort -u -o "$TMP/list" "$TMP/list"
  [ -s "$TMP/list" ] || fail "no files to send"
  COPYFILE_DISABLE=1 tar -cf "$TMP/$NAME.tar" --no-xattrs --no-acls -C "$ROOT" -T "$TMP/list" \
    && COPYFILE_DISABLE=1 tar -rf "$TMP/$NAME.tar" --no-xattrs --no-acls -C "$TMP/meta" COMMIT \
    && gzip -n -c "$TMP/$NAME.tar" > "$TGZ" || fail "tar of the working tree"
  describe_files "$ROOT" "$TMP/list" > "$TMP/want" || fail "git hash-object"
  say "NOTE: --dev sends the working tree's $(wc -l < "$TMP/list" | tr -d ' ') files ($(git --no-optional-locks status --porcelain | wc -l | tr -d ' ') entries in git status); such takes never reach the video"
fi

check() {   # the extracted archive against the commit or the working tree; prints the problem or the file count
  local d="$TMP/check" n
  tar -xzf "$TGZ" -C "$d" || { echo "the archive does not extract"; return 1; }
  cmp -s "$TMP/meta/COMMIT" "$d/COMMIT" || { echo "./COMMIT is missing or differs"; return 1; }
  [ "$(head -n 1 "$d/COMMIT")" = "$LINE1" ] || { echo "./COMMIT line 1 is not $LINE1"; return 1; }
  if [ "$KIND" = sha ]; then
    # (git get-tar-commit-id is started in / and reads only the first 1024 bytes: see release_copy.sh)
    [ "$(gzip -dc "$TGZ" 2>/dev/null | (cd / && git get-tar-commit-id))" = "$SHA" ] \
      || { echo "the tar's commit id is not $SHA"; return 1; }
  fi
  (cd "$d" && find . -type f ! -path ./COMMIT | sed 's|^\./||' | LC_ALL=C sort) > "$TMP/paths"
  describe_files "$d" "$TMP/paths" > "$TMP/have" || { echo "git hash-object failed"; return 1; }
  if ! cmp -s "$TMP/want" "$TMP/have"; then
    echo "the archive differs from the $KIND source (< source, > archive):"
    diff "$TMP/want" "$TMP/have" | grep '^[<>]' | head -n 10
    return 1
  fi
  n=$(wc -l < "$TMP/want" | tr -d ' ')
  [ "$n" -gt 0 ] || { echo "no files"; return 1; }
  echo "$n"
}
OUT=$(check) || fail "archive check, nothing sent: $OUT"
TGZ_SHA=$(sha "$TGZ") || fail "sha256 of the archive"
say "source $LINE1 (ref: $REFNAME; tags: ${TAGS:-none})"
say "archive $NAME.tgz: $OUT files + ./COMMIT, $(wc -c < "$TGZ" | tr -d ' ') bytes, sha256 $TGZ_SHA, checked here"
sed 's/^/  /' "$TMP/meta/COMMIT"

# --- on the VM (tokens only: NAME, LINE1 and TGZ_SHA are checked above; ~ is the VM's home)
STEP1="mkdir -p $SRC_ROOT && cd $SRC_ROOT && if [ -e $NAME ] || [ -e $NAME.tgz ]; then echo EXISTS; exit 3; fi && mkdir $NAME"
STEP3="cd $SRC_ROOT/$NAME && [ \"\$(sha256sum < ../$NAME.tgz | cut -c1-64)\" = $TGZ_SHA ] && tar -xzf ../$NAME.tgz && [ \"\$(head -n 1 COMMIT)\" = $LINE1 ] && echo READY $SRC_ROOT/$NAME"
SCP=(gcloud compute scp "$TGZ" "$VM:$SRC_ROOT/$NAME.tgz" "${GC[@]}")
if [ "$MODE" = dry ]; then
  print_vm "$(fmt gcloud compute ssh "$VM" "${GC[@]}" --command="$STEP1")" "$(fmt "${SCP[@]}")" \
    "$(fmt gcloud compute ssh "$VM" "${GC[@]}" --command="$STEP3")"
fi
vm_ssh "step 1/3: create $SRC_ROOT/$NAME (refused if it or $NAME.tgz exists)" "$STEP1"
say "VM: step 2/3: copy $NAME.tgz"
"${SCP[@]}" > /dev/null \
  || fail "the copy; $SRC_ROOT/$NAME stays empty on the VM (nothing deleted); run again for a new name"
vm_ssh "step 3/3: check the copy's sha256, extract, check ./COMMIT" "$STEP3"
say "PUSH OK: take.sh --src $NAME"
