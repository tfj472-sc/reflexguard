#!/bin/bash
# Start the stopped rg-isaac in its own zone, retrying every 2 min for at most 30 min while the
# zone has no capacity (a stopped GPU VM starts only when its zone has capacity). Run on the Mac
# with bash (not zsh). Each VM start needs the owner's OK; this script only repeats the start the
# owner asked for. It never creates, deletes, resizes or moves anything, and never changes the
# gcloud configuration.
#
#   sim/isaac/vm/start_retry.sh --dry-run           print the gcloud commands, run nothing
#   sim/isaac/vm/start_retry.sh --yes [--every-s 120] [--max-s 1800]
#
# Each try: gcloud compute instances start "$RG_ISAAC_VM" --zone="$RG_ISAAC_ZONE"
#   --configuration="$RG_GCLOUD_CONFIG" --quiet; after a successful start, a describe of its
#   status (--format='value(status)') until it reads RUNNING (at most 60 s).
# Only a capacity error is retried: gcloud's message names ZONE_RESOURCE_POOL_EXHAUSTED or
# REGION_RESOURCE_POOL_EXHAUSTED, or says the zone does not have enough resources available, or
# that the machine is currently unavailable in the zone. Any other error (permission, quota, a
# wrong zone or name) ends the script at once with exit 1. The next try starts --every-s after
# the last one ended (at least 10); no try starts later than --max-s after the first (at most
# 1800: a longer wait or a zone move is the owner's call).
# Environment (no defaults: --yes refuses without them, --dry-run prints placeholders):
#   RG_ISAAC_VM, RG_ISAAC_ZONE, RG_GCLOUD_CONFIG (the gcloud configuration, passed as
#   --configuration on every call; never the active or default configuration: a CLOUDSDK_*
#   variable, which gcloud would let override it, is refused, except CLOUDSDK_PYTHON*).
# The status is read from the describe's standard output only; its standard error (gcloud's
# notices and warnings) goes to the terminal as it is.
# Exit codes: 0 the VM is RUNNING, 1 a non-capacity error (or no RUNNING status after a start),
# 2 usage, 11 gave up after --max-s without capacity (a zone move is the owner's call).
# The dry run works under macOS /bin/bash 3.2 with a fake gcloud (tests/test_vm_dry.sh).
set -u
usage() { sed -n '2,/^set -u/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; }
say() { echo "start_retry: $*"; }
die() { echo "start_retry: $*" >&2; exit 2; }
fmt() {   # a command line as one would type it (single quotes where needed)
  local a out=""
  for a in "$@"; do
    case "$a" in ''|*[!A-Za-z0-9_./:=@%+,^-]*) a="'$(printf '%s' "$a" | sed "s/'/'\\\\''/g")'" ;; esac
    out="$out${out:+ }$a"
  done
  printf '%s' "$out"
}

MODE=""; EVERY=120; MAXS=1800
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) [ -z "$MODE" ] || die "give --dry-run or --yes, not both"; MODE=dry ;;
    --yes) [ -z "$MODE" ] || die "give --dry-run or --yes, not both"; MODE=yes ;;
    --every-s) [ $# -ge 2 ] || die "--every-s needs seconds"; EVERY=$2; shift ;;
    --max-s) [ $# -ge 2 ] || die "--max-s needs seconds"; MAXS=$2; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown argument '$1' (see --help)" ;;
  esac
  shift
done
[ -n "$MODE" ] || die "nothing done: choose --dry-run (print the commands) or --yes (start the VM)"
case "$EVERY:$MAXS" in *[!0-9:]*|:*|*:|0?*|*:0?*) die "--every-s and --max-s take whole seconds" ;; esac
[ "$EVERY" -ge 10 ] || die "--every-s must be at least 10"
[ "$MAXS" -le 1800 ] || die "--max-s must be at most 1800 (30 min); a longer wait or a zone move is the owner's call"

# the VM: from the environment only (no defaults; never the active gcloud configuration)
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
START=(gcloud compute instances start "$VM" --zone="$ZONE" --configuration="$CFG" --quiet)
DESCRIBE=(gcloud compute instances describe "$VM" --zone="$ZONE" --configuration="$CFG" --quiet
          --format='value(status)')
if [ "$MODE" = dry ]; then
  say "dry run, nothing is run; --yes runs, every $EVERY s for at most $MAXS s while the zone has no capacity:"
  echo "  $(fmt "${START[@]}")"
  echo "  $(fmt "${DESCRIBE[@]}")   (after a successful start)"
  exit 0
fi

capacity() {   # gcloud's output names a capacity error
  # G1 check: the wording gcloud prints when a stopped G2 VM cannot start for lack of capacity
  case "$1" in
    *ZONE_RESOURCE_POOL_EXHAUSTED*|*REGION_RESOURCE_POOL_EXHAUSTED*) return 0 ;;
    *"does not have enough resources available"*|*"currently unavailable in the"*) return 0 ;;
  esac
  return 1
}
T0=$SECONDS; n=0
while :; do
  n=$((n + 1))
  say "try $n: $(fmt "${START[@]}")"
  rc=0; out=$("${START[@]}" 2>&1) || rc=$?
  [ -z "$out" ] || printf '%s\n' "$out" | sed 's/^/  gcloud: /'
  if [ "$rc" -eq 0 ]; then
    for i in 1 2 3 4 5 6 7 8 9 10 11 12; do
      rc=0; status=$("${DESCRIBE[@]}") || rc=$?           # stdout only: a warning is no status
      [ "$rc" -eq 0 ] || { say "FAILED: the describe after the start (gcloud exit $rc; its message is above)"; exit 1; }
      if [ "$status" = RUNNING ]; then say "$VM is RUNNING (try $n, $((SECONDS - T0)) s)"; exit 0; fi
      say "status $status; again in 5 s"
      sleep 5
    done
    say "FAILED: $VM was started but its status is $status after 60 s"
    exit 1
  fi
  capacity "$out" || { say "FAILED: not a capacity error (gcloud exit $rc); nothing is retried"; exit 1; }
  if [ $((SECONDS - T0 + EVERY)) -gt "$MAXS" ]; then
    say "GAVE UP: no capacity in $ZONE after $n tries in $((SECONDS - T0)) s (a zone move is the owner's call)"
    exit 11
  fi
  say "no capacity in $ZONE; next try in $EVERY s"
  sleep "$EVERY"
done
