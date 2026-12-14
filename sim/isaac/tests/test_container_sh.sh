#!/bin/bash
# Shell test of sim/isaac/vm/container.sh (build group F6), run with /bin/bash (3.2 on macOS) by
# tests/test_contract.py or directly. No real docker, getfacl, nvidia-smi, sudo or id is reached:
# fakes come first on PATH, the environment starts empty (env -i), HOME is a temporary directory.
# The licence variable's value is built per case in a subprocess environment from its name in
# $LIC; no real `up` runs (a real `up` without a terminal must refuse before any docker run).
# Checks: the licence gate (exit 2, links printed), the docker run line (-u 1234:1234, every
# wire.CONTAINER_MOUNTS entry, -e ACCEPT_EULA in passthrough form, exactly the listed -e
# variables, --pull=never), the privacy variable never in docker's argv, the setup refusals
# (exit 9), the asset cache container (its image must be on the host), down/status/exec, usage
# errors, and that no file sets the licence variable to Y. The fake docker answers only the
# subcommands container.sh documents; anything else (login, pull, ...) is logged as UNEXPECTED,
# fails, and fails the test. Exit 0 pass, 1 fail, 77 skipped (no python3).
set -u
HERE=$(cd "$(dirname "$0")" && pwd) || exit 1
ISAAC=$(dirname "$HERE")
ROOT=$(cd "$ISAAC/../.." && pwd) || exit 1
SCRIPT=$ISAAC/vm/container.sh
PY_REAL=$(command -v python3) || { echo "skip: no python3"; exit 77; }
[ "$(id -u)" != 0 ] || { echo "skip: container.sh refuses root"; exit 77; }
T=$(mktemp -d "${TMPDIR:-/tmp}/rg_test_container_sh.XXXXXX") || exit 1
trap 'rm -rf "$T"' EXIT
T=$(cd "$T" && pwd -P) || exit 1
LIC=ACCEPT_EULA        # the licence variable's name (its value is set only per case, below)
PRIV=PRIVACY_CONSENT   # the privacy variable's name: container.sh never sets or passes it

N=0; FAILS=0
ok() { N=$((N + 1)); echo "ok $N - $1"; }
bad() { N=$((N + 1)); FAILS=$((FAILS + 1)); echo "not ok $N - $1"; printf '%s\n' "${2:-}" | sed 's/^/#   /' | head -n 40; }
expect_rc() { if [ "$RC" -eq "$1" ]; then ok "$2"; else bad "$2 (exit $RC, wanted $1)" "$OUT"; fi; }
expect_in() { case "$OUT" in *"$1"*) ok "$2" ;; *) bad "$2: '$1' missing" "$OUT" ;; esac; }
expect_not_in() { case "$OUT" in *"$1"*) bad "$2: '$1' present" "$OUT" ;; *) ok "$2" ;; esac; }
calls() { grep -c "^$1" "$LOG" 2>/dev/null || true; }   # logged calls whose line starts with $1

# ---------------------------------------------------------------- fakes, first on PATH
BIN=$T/bin; mkdir -p "$BIN" "$T/home"
TH=$(cd "$T/home" && pwd -P)
LOG=$T/calls.log; ALL=$T/all_calls.log
ln -s "$PY_REAL" "$BIN/python3"
cat > "$BIN/docker" <<'EOF'
#!/bin/bash
line=docker; for a in "$@"; do line="$line	$a"; done
printf '%s\n' "$line" >> "$FAKE_LOG"
last=""; for a in "$@"; do last=$a; done
case "$1" in
  login|pull|push|rmi|tag|system|volume|network|plugin|swarm|kill|commit|cp|build|buildx|compose)
    printf 'UNEXPECTED\t%s\n' "$line" >> "$FAKE_LOG"; echo "fake docker: unexpected call: $*" >&2; exit 99 ;;
  info)
    if [ "${FAKE_DOCKER_INFO:-ok}" = denied ]; then
      echo "permission denied while trying to connect to the Docker daemon socket" >&2; exit 1
    fi
    echo 28.0.0 ;;
  container)
    case "$last" in hub-cache) st=${FAKE_HUB_STATE:-} ;; *) st=${FAKE_STATE:-} ;; esac
    [ -n "$st" ] || { echo "Error: No such container: $last" >&2; exit 1; }
    echo "$st" ;;
  image)
    [ "$2" = inspect ] || { printf 'UNEXPECTED\t%s\n' "$line" >> "$FAKE_LOG"; exit 99; }
    case "$last" in *hub_workstation_cache*) img=${FAKE_NO_HUB_IMAGE:-} ;; *) img=${FAKE_NO_IMAGE:-} ;; esac
    [ "$img" != 1 ] || { echo "Error: No such image: $last" >&2; exit 1; }
    case "$*" in *RepoDigests*) echo "${FAKE_REPO_DIGEST:-}" ;; *) echo '[{}]' ;; esac ;;
  ps) echo "isaac-sim  Exited (0) 2 hours ago  nvcr.io/nvidia/isaac-sim:6.2.0" ;;
  exec) exit "${FAKE_EXEC_RC:-0}" ;;
  run) echo 0123456789ab ;;
esac
exit 0
EOF
cat > "$BIN/getfacl" <<'EOF'
#!/bin/bash
last=""; for a in "$@"; do last=$a; done
printf 'user::rwx\n'
case " ${FAKE_NOACL:-} " in *" $last "*) ;; *) printf 'user:1234:rwx\ndefault:user:1234:rwx\n' ;; esac
printf 'group::r-x\nmask::rwx\nother::r-x\n'
EOF
cat > "$BIN/nvidia-smi" <<'EOF'
#!/bin/bash
[ "${FAKE_DRIVER:-595.58.03}" != none ] || { echo "NVIDIA-SMI has failed" >&2; exit 9; }
echo "${FAKE_DRIVER:-595.58.03}"
EOF
cat > "$BIN/id" <<'EOF'
#!/bin/bash
if [ "$#" -eq 1 ] && [ "$1" = -nG ]; then echo "${FAKE_GROUPS:-staff adm}"; exit 0; fi
for d in /usr/bin /bin; do [ -x "$d/id" ] && exec "$d/id" "$@"; done
exit 1
EOF
for t in sudo ssh scp gcloud; do   # never to be called by container.sh
  printf '#!/bin/bash\necho "%s $*" >> "$FAKE_LOG"\nexit 99\n' "$t" > "$BIN/$t"
done
chmod +x "$BIN"/*
TPATH=$BIN:/usr/bin:/bin:/usr/sbin:/sbin

# ---------------------------------------------------------------- the host layout of wire.py
MOUNTS=$("$PY_REAL" -c 'import sys; sys.path.insert(0, sys.argv[1]); from rgisaac import wire
for h, c, m in wire.CONTAINER_MOUNTS: print(h, c, m)' "$ISAAC") || { echo "cannot read wire.py"; exit 1; }
host_of() { case "$1" in "~/"*) printf '%s\n' "$TH/${1#"~/"}" ;; *) printf '%s\n' "$1" ;; esac; }
while read -r h c m; do mkdir -p "$(host_of "$h")"; done <<EOF
$MOUNTS
EOF
DIGEST="nvcr.io/nvidia/isaac-sim@sha256:$(printf 'ab%.0s' 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31 32)"

cs() {   # container.sh in an empty environment plus NAME=VALUE pairs given before --
  local envs=()
  while [ $# -gt 0 ] && [ "$1" != -- ]; do envs+=("$1"); shift; done
  shift
  : > "$LOG"
  RC=0
  OUT=$(env -i HOME="$TH" USER=tester PATH="$TPATH" TMPDIR="$T" LC_ALL=C FAKE_LOG="$LOG" \
        FAKE_REPO_DIGEST="$DIGEST" ${envs[@]+"${envs[@]}"} /bin/bash "$SCRIPT" "$@" 2>&1 < /dev/null) || RC=$?
  cat "$LOG" >> "$ALL"
}
run_line() { printf '%s\n' "$OUT" | grep '^+ docker run -d --pull=never --name isaac-sim ' || true; }

# ---------------------------------------------------------------- the licence gate
cs -- up --dry-run
expect_rc 2 "up without the caller's licence variable is refused (exit 2)"
expect_in "NVIDIA_Omniverse_License_Agreement.html" "the licence links are printed when refused"
expect_in "license-isaac-sim-additional.html" "the additional licence link is printed"
expect_in "licence gate" "the refusal names the licence gate"
[ "$(calls 'docker	run')" = 0 ] && ok "no docker run when refused" || bad "docker run was called" "$(cat "$LOG")"
for v in y yes YES "Y " 1; do
  cs "$LIC=$v" -- up --dry-run
  expect_rc 2 "the licence variable set to '$v' is refused"
done
cs "$PRIV=Y" -- up --dry-run
expect_rc 2 "the privacy variable alone opens nothing"

# ---------------------------------------------------------------- the docker run line
cs "$LIC=Y" "$PRIV=Y" -- up --dry-run
expect_rc 0 "up --dry-run with the caller's licence variable"
expect_in "NVIDIA_Omniverse_License_Agreement.html" "the licence links are printed when accepted"
LINE=$(run_line)
OUT=$LINE
expect_in "+ docker run -d --pull=never --name isaac-sim --network=host --gpus all -u 1234:1234 --entrypoint bash " "docker run starts with the documented flags, and never pulls"
expect_in " -u 1234:1234 " "-u 1234:1234"
expect_in " -e $LIC -e RG_IMAGE_DIGEST=nvcr.io/nvidia/isaac-sim@sha256:" "-e of the licence variable in passthrough form, then the digest"
expect_in " -e RG_DRIVER_VERSION=595.58.03 " "-e RG_DRIVER_VERSION from nvidia-smi"
expect_not_in "$LIC=" "the licence variable's value is never on the command line"
expect_not_in "$PRIV" "the privacy variable is not on the docker run line"
expect_in " nvcr.io/nvidia/isaac-sim:6.2.0 -c 'sleep infinity'" "the unpinned image, then bash -c 'sleep infinity'"
NE=$(printf '%s\n' "$LINE" | tr ' ' '\n' | grep -c '^-e$')
[ "$NE" = 3 ] && ok "exactly three -e variables" || bad "-e count $NE, wanted 3" "$LINE"
while read -r h c m; do
  expect_in " -v $(host_of "$h"):$c:$m " "mount $c ($m)"
done <<EOF
$MOUNTS
EOF
NV=$(printf '%s\n' "$LINE" | tr ' ' '\n' | grep -c '^-v$')
NM=$(printf '%s\n' "$MOUNTS" | grep -c .)
[ "$NV" = "$NM" ] && ok "one -v per wire.CONTAINER_MOUNTS entry ($NM)" || bad "-v count $NV, wanted $NM" "$LINE"
OUT=$(cat "$LOG")
expect_not_in "$PRIV" "the fake docker's argv never holds the privacy variable"
expect_not_in "	run	" "the dry run never runs docker run"
expect_not_in "sudo" "container.sh never calls sudo"

cs "$LIC=Y" ISAACSIM_ASSET_ROOT=https://example.invalid/Assets/Isaac/6.2 -- up --dry-run
expect_rc 0 "up --dry-run with ISAACSIM_ASSET_ROOT"
OUT=$(run_line)
expect_in " -e ISAACSIM_ASSET_ROOT=https://example.invalid/Assets/Isaac/6.2 " "ISAACSIM_ASSET_ROOT passed when set"
cs "$LIC=Y" ISAACSIM_ASSET_ROOT=https://example.invalid/Assets/Isaac/6.2 -- up --dry-run
expect_in "persistent asset root" "up notes that Isaac Sim keeps the asset root"
cs "$LIC=Y" "ISAACSIM_ASSET_ROOT=a b" -- up --dry-run
expect_rc 2 "an ISAACSIM_ASSET_ROOT with a space is refused"
cs "$LIC=Y" ISAACSIM_ASSET_REGION_PROFILE=us -- up --dry-run
expect_rc 0 "up --dry-run with ISAACSIM_ASSET_REGION_PROFILE=us (the way back to the primary service)"
OUT=$(run_line)
expect_in " -e ISAACSIM_ASSET_REGION_PROFILE=us " "ISAACSIM_ASSET_REGION_PROFILE passed when set"
NE=$(printf '%s\n' "$OUT" | tr ' ' '\n' | grep -c '^-e$')
[ "$NE" = 4 ] && ok "then exactly four -e variables" || bad "-e count $NE, wanted 4" "$OUT"
cs "$LIC=Y" ISAACSIM_ASSET_REGION_PROFILE=eu -- up --dry-run
expect_rc 2 "an ISAACSIM_ASSET_REGION_PROFILE other than us or china is refused"
grep -q 'ISAACSIM_ASSET_REGION_PROFILE=us and' "$SCRIPT" && ok "--help documents the way back to the primary asset service" \
  || bad "container.sh's header lacks the way back"

# ---------------------------------------------------------------- RG_CPUSET (CPU 7 kept for fake_gate.py)
cs "$LIC=Y" RG_CPUSET=0-6 -- up --dry-run
expect_rc 0 "up --dry-run with RG_CPUSET=0-6"
expect_in "run on CPUs 0-6 only" "up notes the CPU limit"
OUT=$(run_line)
expect_in " --entrypoint bash --cpuset-cpus 0-6 -e $LIC " "docker run gets --cpuset-cpus 0-6"
for v in 0-3,5 7 0-6,7; do
  cs "$LIC=Y" "RG_CPUSET=$v" -- up --dry-run
  expect_rc 0 "RG_CPUSET=$v is accepted"
done
for v in "0-6 " "all" "0-6;rm" "-1" "0,,1" "1-"; do
  cs "$LIC=Y" "RG_CPUSET=$v" -- up --dry-run
  expect_rc 2 "RG_CPUSET='$v' is a usage error"
done
cs "$LIC=Y" -- up --dry-run
OUT=$(run_line)
expect_not_in "--cpuset-cpus" "without RG_CPUSET, no CPU limit"

# ---------------------------------------------------------------- the pinned image
mkdir -p "$TH/rg"
printf '%s\n' "$DIGEST" > "$TH/rg/isaac_image_digest.txt"
cs "$LIC=Y" -- up --dry-run
expect_rc 0 "up --dry-run with the digest file"
OUT=$(run_line)
expect_in " -e RG_IMAGE_DIGEST=$DIGEST " "RG_IMAGE_DIGEST is the digest file's line"
expect_in " $DIGEST -c 'sleep infinity'" "the image is started by its digest"
printf 'nvcr.io/nvidia/other@sha256:%s\n' "${DIGEST##*:}" > "$TH/rg/isaac_image_digest.txt"
cs "$LIC=Y" -- up --dry-run
expect_rc 9 "a digest file of another image is refused (exit 9)"
printf 'not a digest\n' > "$TH/rg/isaac_image_digest.txt"
cs "$LIC=Y" -- up --dry-run
expect_rc 9 "a malformed digest file is refused (exit 9)"
rm -f "$TH/rg/isaac_image_digest.txt"
cs "$LIC=Y" FAKE_NO_IMAGE=1 -- up --dry-run
expect_rc 9 "an image that is not on the host is refused (exit 9)"
expect_in "docker pull" "the refusal says to pull first"

# ---------------------------------------------------------------- setup refusals (exit 9)
FIRST=$(printf '%s\n' "$MOUNTS" | sed -n 1p | cut -d' ' -f1)
SRC=$(host_of "~/rg/src")
mv "$SRC" "$SRC.away"
cs "$LIC=Y" -- up --dry-run
expect_rc 9 "a missing mount source is refused (exit 9)"
expect_in "$SRC is missing" "the refusal names the missing mount source"
mv "$SRC.away" "$SRC"
cs "$LIC=Y" "FAKE_NOACL=$(host_of "$FIRST")" -- up --dry-run
expect_rc 9 "a mount source without an ACL entry for uid 1234 is refused (exit 9)"
expect_in "no ACL entry for uid 1234" "the refusal names the ACL"
cs "$LIC=Y" FAKE_DOCKER_INFO=denied -- up --dry-run
expect_rc 9 "docker only through sudo is refused (exit 9)"
expect_in "log out and in again" "the refusal says to log in again"
expect_in "start a new tmux from that login" "and to start a new tmux (an older tmux server keeps the old groups)"
cs "$LIC=Y" FAKE_DOCKER_INFO=denied "FAKE_GROUPS=adm docker" -- up --dry-run
expect_rc 1 "a docker daemon error with the docker group is a docker error (exit 1)"
cs "$LIC=Y" FAKE_DRIVER=none -- up --dry-run
expect_rc 9 "no driver version from nvidia-smi is refused (exit 9)"
cs "$LIC=Y" FAKE_STATE=running -- up --dry-run
expect_rc 9 "a running container of that name is refused (exit 9)"
cs "$LIC=Y" FAKE_STATE=exited -- up --dry-run
expect_rc 0 "an exited container of that name is replaced"
expect_in "+ docker rm isaac-sim" "the exited container is removed first (printed)"
OUT=$(cat "$LOG")
expect_not_in "	rm	" "the dry run removes nothing"

# ---------------------------------------------------------------- the asset cache container
cs "$LIC=Y" RG_HUB=1 -- up --dry-run
expect_rc 0 "up --dry-run with RG_HUB=1"
expect_in "hub_workstation_cache?version=2.2.0" "the asset cache image's terms link is printed"
expect_in "+ docker run --pull=never --name hub-cache --rm -d --network=host -u 1234:1234 -v $TH/.cache/ov/hub:/var/cache/hub:rw nvcr.io/nvidia/omniverse/hub_workstation_cache:2.2.0" "the asset cache container as NVIDIA documents it, and never pulled implicitly"
HUB_AT=$(printf '%s\n' "$OUT" | grep -n '^+ docker run --pull=never --name hub-cache' | cut -d: -f1)
RUN_AT=$(printf '%s\n' "$OUT" | grep -n '^+ docker run -d --pull=never --name isaac-sim' | cut -d: -f1)
[ -n "$HUB_AT" ] && [ -n "$RUN_AT" ] && [ "$HUB_AT" -lt "$RUN_AT" ] && ok "the asset cache starts first" || bad "order of the two docker runs" "$OUT"
cs "$LIC=Y" RG_HUB=1 FAKE_HUB_STATE=running -- up --dry-run
expect_rc 0 "up --dry-run with the asset cache already running"
expect_not_in "+ docker run --pull=never --name hub-cache" "a running asset cache is not started again"
cs "$LIC=Y" RG_HUB=1 FAKE_NO_HUB_IMAGE=1 -- up --dry-run
expect_rc 9 "RG_HUB=1 without the asset cache image on this host is refused (exit 9)"
expect_in "docker pull it first" "the refusal says to pull it first"
OUT=$(cat "$LOG")
expect_not_in "	run	" "no docker run then"
cs "$LIC=Y" RG_HUB=2 -- up --dry-run
expect_rc 2 "RG_HUB other than 1 is a usage error"

# ---------------------------------------------------------------- a real up never starts without a terminal
cs "$LIC=Y" -- up
expect_rc 2 "a real up without a terminal is refused (exit 2)"
expect_in "needs a terminal" "the refusal says why"
OUT=$(cat "$LOG")
expect_not_in "	run	" "no docker run without the owner's yes"

# ---------------------------------------------------------------- down, status, exec
cs FAKE_STATE=running FAKE_HUB_STATE=running -- down --dry-run
expect_rc 0 "down --dry-run"
expect_in "+ docker stop isaac-sim" "down stops the container (printed)"
expect_in "+ docker rm isaac-sim" "down removes the container (printed)"
expect_in "+ docker stop hub-cache" "down stops the asset cache (printed)"
OUT=$(cat "$LOG")
expect_not_in "	stop	" "the dry run stops nothing"
cs -- down --dry-run
expect_rc 0 "down without a container"
expect_in "no container named isaac-sim" "down reports a missing container"
cs FAKE_STATE=running -- down
expect_rc 0 "down with the fake docker"
OUT=$(cat "$LOG")
expect_in "docker	stop	isaac-sim" "down runs docker stop"
expect_in "docker	rm	isaac-sim" "down runs docker rm"
cs FAKE_STATE=running -- status
expect_rc 0 "status"
cs -- exec --dry-run ls -l /isaac-sim
expect_rc 0 "exec --dry-run"
expect_in "+ docker exec -w /isaac-sim isaac-sim ls -l /isaac-sim" "exec prints docker exec -w /isaac-sim"
cs FAKE_EXEC_RC=3 -- exec ./python.sh -c pass
expect_rc 3 "exec passes the command's exit code through"
OUT=$(cat "$LOG")
expect_in "docker	exec	-w	/isaac-sim	isaac-sim	./python.sh	-c	pass" "exec runs docker exec in the container's workdir"

# ---------------------------------------------------------------- usage errors
for args in "" "start" "up --bogus" "exec" "status extra"; do
  cs -- $args
  expect_rc 2 "usage error: container.sh $args"
done
cs "RG_CONTAINER=bad name" "$LIC=Y" -- up --dry-run
expect_rc 2 "RG_CONTAINER with a space is a usage error"
cs -- --help
expect_rc 0 "--help"
expect_in "Exit codes" "--help documents the exit codes"

# ---------------------------------------------------------------- files: the gate, no assignment anywhere
grep -qF "[ \"\${$LIC:-}\" = \"Y\" ]" "$SCRIPT" && ok "container.sh tests the caller's own value" \
  || bad "container.sh lacks the documented licence test"
PAT="$LIC[\"']?[[:space:]]*=[[:space:]]*[\"']?Y([^A-Za-z0-9_]|\$)"
HITS=$(grep -rlE "$PAT" "$ISAAC" 2>/dev/null | grep -v '/__pycache__/' || true)
[ -z "$HITS" ] && ok "no file under sim/isaac sets the licence variable to Y" || bad "files set it" "$HITS"
if command -v git >/dev/null 2>&1 && git -C "$ROOT" rev-parse --git-dir >/dev/null 2>&1; then
  HITS=$(git -C "$ROOT" grep -lE "$PAT" 2>/dev/null || true)
  [ -z "$HITS" ] && ok "no tracked file sets the licence variable to Y" || bad "tracked files set it" "$HITS"
else
  ok "no git work tree: the tracked-file check is covered by the sim/isaac scan # skip"
fi
HITS=$(grep -rlE "$PRIV[\"']?[[:space:]]*=|-e[[:space:]]+$PRIV" "$ISAAC" 2>/dev/null | grep -v '/__pycache__/' || true)
[ -z "$HITS" ] && ok "no file under sim/isaac sets or passes the privacy variable" || bad "files set or pass it" "$HITS"
OUT=$(cat "$ALL")
expect_not_in "$PRIV" "over all cases, the fake docker's argv never held the privacy variable"
expect_not_in "sudo " "over all cases, sudo was never called"
expect_not_in "UNEXPECTED" "over all cases, no docker call outside the documented ones (no login, no pull)"

echo "1..$N"
if [ "$FAILS" -ne 0 ]; then echo "FAILED: $FAILS of $N"; exit 1; fi
echo "PASS: $N checks"
exit 0
