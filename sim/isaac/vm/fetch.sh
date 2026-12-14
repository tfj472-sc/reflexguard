#!/bin/bash
# Copy take directories back from rg-isaac to the Mac over IAP (run on the Mac, with bash):
#   gcloud compute scp --recurse --tunnel-through-iap --zone=... --configuration=... --quiet
#     <vm>:~/rg/out/takes/<id> <dest>/
#
#   sim/isaac/vm/fetch.sh --dry-run|--yes [--dest DIR] TAKE_ID...
#   sim/isaac/vm/fetch.sh --dry-run|--yes --list
#   --dest  default ~/rg_demo/isaac; never inside this repository (take directories hold timing
#           data, which stays out of the tree; results/ included), never a path with a ':'
#   --list  the take directories on the VM (ls -1 ~/rg/out/takes)
#   TAKE_ID a take directory name (rgisaac/wire.py TAKE_DIR_RE)
# Before the copy, one ssh runs vm_check (below) on the VM: every take must exist and be
# finished, that is hold no FIFO of vm/take.sh any more (take.sh removes it when the take ends)
# and have no process whose command line names its directory (take.sh's ffmpeg, the tool's
# docker exec and the tool itself all do; pgrep -af only lists them, nothing is signalled).
# Otherwise nothing is copied (exit 1). The takes are then copied one by one; a failed copy stops
# the script and leaves what arrived. Never deletes anything on either side; refuses a destination
# that already exists.
# Environment (no defaults: --yes refuses without them, --dry-run prints placeholders):
#   RG_ISAAC_VM, RG_ISAAC_ZONE, RG_GCLOUD_CONFIG (the gcloud configuration; never the active or
#   default one: a CLOUDSDK_* variable, which gcloud would let override it, is refused, except
#   CLOUDSDK_PYTHON*); PY (python3) reads rgisaac/wire.py.
# SSH: --yes needs ~/.ssh/google_compute_engine and its .pub, the key that the first manual
# gcloud compute ssh made (README). gcloud adds that public key to the project's metadata (or the
# OS Login profile) when it is not there yet; this script never makes a key.
# Exit codes: 0, 1 the check or the copy failed, 2 usage, 9 a destination exists.
# The dry run works under macOS /bin/bash 3.2 with a fake gcloud (tests/test_vm_dry.sh).
set -u
usage() { sed -n '2,/^set -u/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; }
say() { echo "fetch: $*"; }
die() { local rc=$1; shift; echo "fetch: $*" >&2; exit "$rc"; }
fmt() {   # a command line as one would type it (single quotes where needed)
  local a out=""
  for a in "$@"; do
    case "$a" in ''|*[!A-Za-z0-9_./:=@%+,^-]*) a="'$(printf '%s' "$a" | sed "s/'/'\\\\''/g")'" ;; esac
    out="$out${out:+ }$a"
  done
  printf '%s' "$out"
}

MODE=""; DEST=""; LIST=0; IDS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) [ -z "$MODE" ] || die 2 "give --dry-run or --yes, not both"; MODE=dry ;;
    --yes) [ -z "$MODE" ] || die 2 "give --dry-run or --yes, not both"; MODE=yes ;;
    --dest) [ $# -ge 2 ] || die 2 "--dest needs a directory"; DEST=$2; shift ;;
    --list) LIST=1 ;;
    -h|--help) usage; exit 0 ;;
    -*) die 2 "unknown option '$1' (see --help)" ;;
    *) IDS+=("$1") ;;
  esac
  shift
done
[ -n "$MODE" ] || die 2 "nothing done: choose --dry-run (print the commands) or --yes (copy)"
if [ "$LIST" = 1 ]; then
  [ ${#IDS[@]} -eq 0 ] && [ -z "$DEST" ] || die 2 "--list takes no TAKE_ID and no --dest"
else
  [ ${#IDS[@]} -gt 0 ] || die 2 "name at least one TAKE_ID (--list shows them)"
fi

ROOT=$(cd "$(dirname "$0")/../../.." && pwd) || exit 2
PY=${PY:-python3}
case "${HOME:-}" in /*) ;; *) die 2 "HOME must be an absolute path" ;; esac
# values from rgisaac/wire.py: the VM's take root, the default destination; every TAKE_ID checked
WIRE=$("$PY" -c 'import sys; sys.path.insert(0, sys.argv[1]); from rgisaac import wire as w
print(w.VM_TAKES_ROOT); print(w.MAC_DEST)
bad = [t for t in sys.argv[2:] if not w.TAKE_DIR_RE.match(t)]
if bad or len(set(sys.argv[2:])) != len(sys.argv[2:]):
    sys.exit("fetch: not take directory names, or repeated: %s (%s)" % (" ".join(bad), w.TAKE_DIR_RE.pattern))' \
  "$ROOT/sim/isaac" ${IDS[@]+"${IDS[@]}"}) || exit 2
TAKES_ROOT=$(printf '%s\n' "$WIRE" | sed -n 1p)
MAC_DEST=$(printf '%s\n' "$WIRE" | sed -n 2p)

# --- the VM: from the environment only (no defaults; never the active gcloud configuration)
for v in $(compgen -e); do
  case "$v" in
    CLOUDSDK_PYTHON*) ;;
    CLOUDSDK_*) die 2 "$v is set: gcloud would let it override the configuration RG_GCLOUD_CONFIG names (unset it for this command)" ;;
  esac
done
token() { case "$1" in ''|-*|*[!A-Za-z0-9_.-]*) return 1 ;; esac; }
VM=""; ZONE=""; CFG=""
for v in RG_ISAAC_VM RG_ISAAC_ZONE RG_GCLOUD_CONFIG; do
  val=${!v:-}
  if [ -n "$val" ]; then token "$val" || die 2 "$v may use [A-Za-z0-9_.-] only"
  elif [ "$MODE" = yes ]; then die 2 "--yes needs $v (no default; the gcloud configuration is never the active one)"
  else val="<$v>"; fi
  case "$v" in RG_ISAAC_VM) VM=$val ;; RG_ISAAC_ZONE) ZONE=$val ;; RG_GCLOUD_CONFIG) CFG=$val ;; esac
done
KEY=$HOME/.ssh/google_compute_engine
if [ ! -f "$KEY" ] || [ ! -f "$KEY.pub" ]; then
  [ "$MODE" = dry ] || die 2 "--yes needs the SSH key $KEY and $KEY.pub: run the README's manual gcloud compute ssh once (this script never makes a key)"
  say "NOTE: $KEY or $KEY.pub is missing: --yes refuses until the README's manual gcloud compute ssh made them"
fi
GC=(--tunnel-through-iap --zone="$ZONE" --configuration="$CFG" --quiet)

if [ "$LIST" = 1 ]; then
  LS=(gcloud compute ssh "$VM" "${GC[@]}" --command="ls -1 $TAKES_ROOT")
  if [ "$MODE" = dry ]; then say "dry run, nothing is run:"; echo "  $(fmt "${LS[@]}")"; exit 0; fi
  "${LS[@]}" || die 1 "the listing failed"
  exit 0
fi

# --- the destination: outside this repository (so never under results/), never an existing take
DEST=${DEST:-$MAC_DEST}
case "$DEST" in
  "~/"*) DEST=$HOME/${DEST#"~/"} ;;
  /*) ;;
  *) DEST=$PWD/$DEST ;;
esac
case "$DEST" in *:*) die 2 "--dest $DEST: gcloud compute scp would read a path with ':' as <vm>:<path>" ;; esac
REFUSED=$("$PY" -c 'import os, sys; sys.path.insert(0, sys.argv[1]); from rgisaac import wire as w
dest, root = os.path.realpath(sys.argv[2]), os.path.realpath(sys.argv[3])
if w.outdir_refused(sys.argv[2], sys.argv[3]):
    print(w.outdir_refused(sys.argv[2], sys.argv[3]))
elif dest == root or dest.startswith(root + os.sep):
    print("%s is inside this repository (%s): take directories hold timing data, which stays outside the tree" % (sys.argv[2], root))' \
  "$ROOT/sim/isaac" "$DEST" "$ROOT") || exit 2
[ -z "$REFUSED" ] || die 2 "--dest: $REFUSED"
for id in "${IDS[@]}"; do
  [ ! -e "$DEST/$id" ] || die 9 "$DEST/$id exists (never overwritten): fetch it elsewhere with --dest, or move it away"
done

vm_check() {   # runs ON the VM (sent with declare -f): $1 the take root, then the take ids. Prints
               # MISSING <id>, or RUNNING <id> (after the processes that name it), then CHECKED
  local t fifo
  cd "$1" || exit 3
  shift
  command -v pgrep > /dev/null || exit 4
  for t in "$@"; do
    if [ ! -d "$t" ]; then echo "MISSING $t"; continue; fi
    fifo=$(find "$t" -type p) || exit 5
    if [ -n "$fifo" ]; then echo "RUNNING $t: the FIFO of take.sh is still there"; continue; fi
    # G1 check: procps pgrep -af on the host lists the take's ffmpeg and docker exec (the login
    # user's own) and the tool inside the container (/proc without hidepid), full command lines
    pgrep -af -- "/out/takes/$t(/| |\$)"    # (this shell's own command line holds "$t" itself)
    case $? in
      0) echo "RUNNING $t: the processes above name its directory" ;;
      1) ;;
      *) exit 5 ;;
    esac
  done
  echo CHECKED
}
CHECK="$(declare -f vm_check); vm_check $TAKES_ROOT ${IDS[*]}"
SSH_CHECK=(gcloud compute ssh "$VM" "${GC[@]}" --command="$CHECK")
scp_of() { SCP=(gcloud compute scp --recurse "$VM:$TAKES_ROOT/$1" "$DEST/" "${GC[@]}"); }
if [ "$MODE" = dry ]; then
  say "dry run, nothing is run or created; --yes runs:"
  echo "  $(fmt "${SSH_CHECK[@]}")"
  echo "  mkdir -p $(fmt "$DEST")"
  for id in "${IDS[@]}"; do scp_of "$id"; echo "  $(fmt "${SCP[@]}")"; done
  say "DRY RUN OK"
  exit 0
fi

rc=0; out=$("${SSH_CHECK[@]}" 2>&1) || rc=$?
[ -z "$out" ] || printf '%s\n' "$out" | sed 's/^/  vm: /'
[ "$rc" -eq 0 ] && printf '%s\n' "$out" | grep -qx CHECKED \
  || die 1 "the check on the VM failed (exit $rc; 3 no take root, 4 no pgrep, 5 find or pgrep failed); nothing copied"
if printf '%s\n' "$out" | grep -Eq '^(MISSING|RUNNING) '; then
  die 1 "nothing copied: MISSING takes are not on the VM; RUNNING takes are still written (see above)"
fi
mkdir -p "$DEST" || die 1 "cannot create $DEST"
for id in "${IDS[@]}"; do
  scp_of "$id"
  say "copy $id"
  "${SCP[@]}" > /dev/null || die 1 "the copy of $id failed; $DEST/$id holds what arrived (nothing deleted)"
  [ -d "$DEST/$id" ] || die 1 "the copy of $id left no $DEST/$id"
  say "$DEST/$id: $(find "$DEST/$id" -type f | wc -l | tr -d ' ') files, $(du -sh "$DEST/$id" | cut -f1)"
done
say "FETCH OK: ${#IDS[@]} take(s) in $DEST"
