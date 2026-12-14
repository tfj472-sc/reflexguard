#!/bin/bash
# The Isaac Sim container on rg-isaac (run ON the VM, as the login user, never through sudo).
#
#   sim/isaac/vm/container.sh up [--dry-run]       start the container "isaac-sim", detached
#   sim/isaac/vm/container.sh down [--dry-run]     stop and remove it (and the asset cache container)
#   sim/isaac/vm/container.sh status [--dry-run]   its docker ps line, image, digest and mounts
#   sim/isaac/vm/container.sh exec [--dry-run] CMD...
#                                docker exec -w /isaac-sim isaac-sim CMD... (-it on a terminal)
# --dry-run prints every command that would start, stop, remove or run something, and runs none;
# the read-only checks (docker info, inspect and ps, id, getfacl, nvidia-smi) still run.
#
# up: docker run -d --pull=never --name isaac-sim --network=host --gpus all -u 1234:1234
#     --entrypoint bash -e ... -v ... <image> -c 'sleep infinity'
#     <image>: line 1 of ~/rg/isaac_image_digest.txt (repo@sha256:..., the pinned image) once that
#     file exists, else RG_IMAGE; either way it must already be on this host (docker pull, then
#     record the digest: sim/isaac/README.md), and --pull=never keeps docker from pulling
#     anything itself. One -v per entry of rgisaac/wire.py CONTAINER_MOUNTS (NVIDIA's documented
#     cache, log, config, data, pkg and hub directories of the 6.2 container, plus
#     ~/rg/src:/work:ro, ~/rg/out:/out:rw and ~/rg/in:/in:ro); -e for exactly these variables:
#     ACCEPT_EULA (passthrough form, -e ACCEPT_EULA), RG_IMAGE_DIGEST (the pinned image, else the
#     local image's repo digest), RG_DRIVER_VERSION (nvidia-smi on the host), and when set
#     ISAACSIM_ASSET_ROOT and ISAACSIM_ASSET_REGION_PROFILE (us or china). With RG_CPUSET (a
#     docker CPU list such as 0-6) also --cpuset-cpus "$RG_CPUSET": every process of the
#     container, Kit's threads included, stays on those CPUs, so a loopback bring-up keeps the
#     CPU left out (7) for fake_gate.py (taskset -c 7). It holds for the container's whole life:
#     for takes against the QNX target, `down` and `up` again without it. docker passes nothing
#     else from the caller's environment, so PRIVACY_CONSENT is never passed: data collection
#     stays off. NVIDIA's asset page: either variable writes Isaac Sim's persistent asset-root
#     setting, so a root chosen once stays in force for later containers without the variable;
#     back to NVIDIA's primary asset service: up once with ISAACSIM_ASSET_REGION_PROFILE=us and
#     ISAACSIM_ASSET_ROOT unset. meta.json records the asset root each tool used.
#     With RG_HUB=1 the asset cache container starts first (the owner accepts its terms by
#     setting RG_HUB=1), as NVIDIA documents it, unless it already runs; its image must be on
#     this host too:
#       docker run --pull=never --name hub-cache --rm -d --network=host -u 1234:1234
#         -v ~/.cache/ov/hub:/var/cache/hub:rw "$RG_HUB_IMAGE"
#
# Before the run, up refuses:
#   - exit 2, the licence gate: unless the CALLER's own environment has ACCEPT_EULA set to the
#     single letter Y (the owner types it in their own shell after reading NVIDIA's licence
#     terms; the test is written [ "${ACCEPT_EULA:-}" = "Y" ]). This file never sets it and
#     contains no such assignment. The licence links are printed in either case;
#   - exit 9: when a mount source is missing or has no ACL entry for uid 1234 (getfacl; run
#     vm/bootstrap.sh), when docker works only through sudo (log in again after bootstrap and
#     start a new tmux from that login), when the image (or with RG_HUB=1 the asset cache image)
#     is not on this host or the digest file names another image, when nvidia-smi gives no driver
#     version, or when a container of that name runs. An exited container of exactly that name is
#     shown and then removed (docker rm);
#   - exit 2: a real up (not --dry-run) unless stdin is a terminal and the owner then types
#     "yes" at the prompt below the links (no automation accepts the licence).
# After the start: docker exec isaac-sim printenv ACCEPT_EULA must print Y, else the container is
# removed again (docker rm -f) and up exits 1. No NGC key is stored on the VM.
# down: docker stop and docker rm of that container, and docker stop of hub-cache when it runs
# (started with --rm, so docker removes it). A missing container is reported (exit 0).
#
# Environment: ACCEPT_EULA (the caller's own), RG_IMAGE (default nvcr.io/nvidia/isaac-sim:6.2.0),
# RG_DIGEST_FILE (default ~/rg/isaac_image_digest.txt), RG_CPUSET (a CPU list: N, N-M or a
# comma list of them, e.g. 0-6; docker run --cpuset-cpus; unset: every CPU), RG_HUB (1: start
# the cache first), RG_HUB_IMAGE (default nvcr.io/nvidia/omniverse/hub_workstation_cache:2.2.0),
# ISAACSIM_ASSET_ROOT, ISAACSIM_ASSET_REGION_PROFILE, RG_HOME (default ~/rg), RG_CONTAINER
# (default isaac-sim), PY (python3, reads rgisaac/wire.py).
# Exit codes: 0, 1 docker error, 2 usage (also a malformed RG_CPUSET) or the licence gate
# refused, 9 setup (mounts, ACLs, docker group, image, driver, name in use); exec: the
# command's own exit code.
# The dry run works under macOS /bin/bash 3.2 (tests/test_container_sh.sh, with a fake docker,
# getfacl and nvidia-smi first on PATH).
set -u
usage() { sed -n '2,/^set -u/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; }
say() { echo "container: $*"; }
refuse() { local rc=$1; shift; echo "container: $*" >&2; exit "$rc"; }
fmt() {   # a command line as one would type it (single quotes where needed)
  local a out=""
  for a in "$@"; do
    case "$a" in ''|*[!A-Za-z0-9_./:=@%+,^-]*) a="'$(printf '%s' "$a" | sed "s/'/'\\\\''/g")'" ;; esac
    out="$out${out:+ }$a"
  done
  printf '%s' "$out"
}
show() { echo "+ $(fmt "$@")"; }
act() { show "$@"; [ "$DRY" = 1 ] || "$@"; }   # print; run unless this is a dry run

CMD=${1:-}
[ $# -gt 0 ] && shift
case "$CMD" in
  -h|--help) usage; exit 0 ;;
  up|down|status|exec) ;;
  "") refuse 2 "give up, down, status or exec (see --help)" ;;
  *) refuse 2 "unknown command '$CMD' (see --help)" ;;
esac
DRY=0
if [ "$CMD" = exec ]; then
  if [ "${1:-}" = --dry-run ]; then DRY=1; shift; fi
  [ $# -gt 0 ] || refuse 2 "exec needs a command"
else
  while [ $# -gt 0 ]; do
    case "$1" in
      --dry-run) DRY=1 ;;
      -h|--help) usage; exit 0 ;;
      *) refuse 2 "unknown argument '$1' for $CMD (see --help)" ;;
    esac
    shift
  done
fi

[ "$(id -u)" != 0 ] || refuse 2 "run as the login user, not as root (sudo would also drop the caller's ACCEPT_EULA)"
case "${HOME:-}" in /*) ;; *) refuse 2 "HOME must be an absolute path" ;; esac
RGH=${RG_HOME:-$HOME/rg}
for p in "$HOME" "$RGH"; do
  case "$p" in /*) ;; *) refuse 2 "$p: RG_HOME must be an absolute path" ;; esac
  case "$p" in *[!A-Za-z0-9_./-]*) refuse 2 "$p: only [A-Za-z0-9_./-] are accepted in paths here" ;; esac
done
ISAAC_DIR=$(cd "$(dirname "$0")/.." && pwd) || exit 2
PY=${PY:-python3}
WIRE=$("$PY" -c 'import shlex, sys; sys.path.insert(0, sys.argv[1]); from rgisaac import wire as w
hub = [c for h, c, m in w.CONTAINER_MOUNTS if h == w.VM_HUB_CACHE][0]
for k, v in (("CUID", w.CONTAINER_UID), ("DEF_NAME", w.CONTAINER_NAME),
             ("DEF_IMAGE", w.CONTAINER_IMAGE), ("WORKDIR", w.CONTAINER_WORKDIR),
             ("DEF_DIGEST_FILE", w.VM_DIGEST_FILE), ("HUB_NAME", w.HUB_CONTAINER_NAME),
             ("DEF_HUB_IMAGE", w.HUB_IMAGE), ("HUB_CACHE", w.VM_HUB_CACHE), ("HUB_MOUNT", hub),
             ("MOUNTS", "\n".join(" ".join(m) for m in w.CONTAINER_MOUNTS))):
    print("%s=%s" % (k, shlex.quote(str(v))))' "$ISAAC_DIR") \
  || refuse 2 "cannot read $ISAAC_DIR/rgisaac/wire.py with $PY"
eval "$WIRE"    # shell assignments, quoted by shlex.quote
NAME=${RG_CONTAINER:-$DEF_NAME}
case "$NAME" in ''|-*|*[!A-Za-z0-9_.-]*) refuse 2 "RG_CONTAINER may use [A-Za-z0-9_.-] only" ;; esac
host_path() {   # a wire.py path (~/rg/..., ~/...) on this host
  case "$1" in
    "~/rg"|"~/rg/"*) printf '%s\n' "$RGH${1#"~/rg"}" ;;
    "~/"*) printf '%s\n' "$HOME/${1#"~/"}" ;;
    *) printf '%s\n' "$1" ;;
  esac
}
state_of() { docker container inspect --format '{{.State.Status}}' "$1" 2>/dev/null; }

links() {
  cat <<'EOF'
container: Isaac Sim's container accepts NVIDIA's licence terms through ACCEPT_EULA. Read them first:
  https://docs.isaacsim.omniverse.nvidia.com/6.2.0/common/NVIDIA_Omniverse_License_Agreement.html
  https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/
  https://www.nvidia.com/en-us/agreements/enterprise-software/product-specific-terms-for-omniverse/
  https://docs.isaacsim.omniverse.nvidia.com/6.2.0/common/license-isaac-sim-additional.html
  (the container page: https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/install_container.html)
EOF
  if [ "$1" = 1 ]; then
    echo "  the asset cache image (RG_HUB=1): https://catalog.ngc.nvidia.com/orgs/nvidia/teams/omniverse/containers/hub_workstation_cache?version=2.2.0"
  fi
  echo "container: PRIVACY_CONSENT is never passed to the container: data collection stays off."
}

up() {
  local hub=0 hub_start=0 hub_image="" hub_state out vols=() envs=() h c m hp acl image dfile
  local pinned digest="" driver state rm_old=0 answer got cpuset=()
  local re='^[a-z0-9][a-z0-9._/-]*@sha256:[0-9a-f]{64}$'
  local cpus_re='^[0-9]{1,3}(-[0-9]{1,3})?(,[0-9]{1,3}(-[0-9]{1,3})?)*$'
  case "${RG_HUB:-}" in 1) hub=1 ;; ""|0) ;; *) refuse 2 "RG_HUB must be 1 or unset" ;; esac
  if [ -n "${RG_CPUSET:-}" ]; then
    [[ $RG_CPUSET =~ $cpus_re ]] || refuse 2 "RG_CPUSET must be a CPU list such as 0-6 or 0-3,5 (docker run --cpuset-cpus), got '$RG_CPUSET'"
    cpuset=(--cpuset-cpus "$RG_CPUSET")
  fi
  links "$hub"
  if [ "${ACCEPT_EULA:-}" = "Y" ]; then
    say "ACCEPT_EULA is Y in your own environment: passed through as -e ACCEPT_EULA"
  else
    refuse 2 "REFUSED by the licence gate: ACCEPT_EULA is not the single letter Y in your own environment. Read the terms above; then set ACCEPT_EULA to Y in your own shell for this command and run up again."
  fi

  command -v docker >/dev/null 2>&1 || refuse 9 "docker is not installed (vm/bootstrap.sh)"
  if ! out=$(docker info --format '{{.ServerVersion}}' 2>&1); then
    if id -nG 2>/dev/null | tr ' ' '\n' | grep -qx docker; then refuse 1 "docker info failed: $out"; fi
    refuse 9 "docker does not work without sudo in this shell: log out and in again after vm/bootstrap.sh (docker group) and start a new tmux from that login (panes of an older tmux server keep the old groups; id -nG must list docker; newgrp docker serves one shell); never run it through sudo"
  fi

  while read -r h c m <&3; do              # the list on fd 3: no command in the loop can eat it
    [ -n "$h" ] || continue
    hp=$(host_path "$h")
    [ -d "$hp" ] || refuse 9 "mount source $hp is missing (run vm/bootstrap.sh)"
    acl=$(getfacl -cnp "$hp" 2>/dev/null < /dev/null) || refuse 9 "getfacl $hp failed (vm/bootstrap.sh installs acl)"
    printf '%s\n' "$acl" | grep -q "^user:$CUID:" \
      || refuse 9 "$hp has no ACL entry for uid $CUID (run vm/bootstrap.sh)"
    vols+=(-v "$hp:$c:$m")
  done 3<<EOF
$MOUNTS
EOF

  image=${RG_IMAGE:-$DEF_IMAGE}
  dfile=${RG_DIGEST_FILE:-$(host_path "$DEF_DIGEST_FILE")}
  if [ -f "$dfile" ]; then
    pinned=$(head -n 1 "$dfile")
    [[ $pinned =~ $re ]] || refuse 9 "$dfile must hold repo@sha256:<64 hex> on line 1"
    [ "${pinned%@*}" = "${image%:*}" ] || refuse 9 "$dfile pins ${pinned%@*}, not ${image%:*}"
    image=$pinned; digest=$pinned
    say "image pinned by $dfile: $image"
  else
    say "NOTE: $dfile is missing, so the image is not pinned yet; record it once with:"
    echo "  docker inspect --format '{{index .RepoDigests 0}}' $image > $dfile"
  fi
  docker image inspect "$image" >/dev/null 2>&1 \
    || refuse 9 "image $image is not on this host: docker pull it first, then record its digest (README)"
  if [ -z "$digest" ]; then    # G1 check: RepoDigests[0] reads nvcr.io/nvidia/isaac-sim@sha256:<64 hex>
    digest=$(docker image inspect --format '{{index .RepoDigests 0}}' "$image" 2>/dev/null)
    [[ $digest =~ $re ]] || refuse 9 "image $image has no repo digest (pull it from its registry)"
  fi

  driver=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader 2>/dev/null | head -n 1)
  case "$driver" in ''|*[!0-9.]*) refuse 9 "nvidia-smi gave no driver version: is the NVIDIA driver installed?" ;; esac
  envs=(-e ACCEPT_EULA -e "RG_IMAGE_DIGEST=$digest" -e "RG_DRIVER_VERSION=$driver")
  if [ -n "${ISAACSIM_ASSET_ROOT:-}" ]; then
    case "$ISAACSIM_ASSET_ROOT" in
      *[!A-Za-z0-9_./:@%+=~-]*) refuse 2 "ISAACSIM_ASSET_ROOT may use [A-Za-z0-9_./:@%+=~-] only" ;;
    esac
    envs+=(-e "ISAACSIM_ASSET_ROOT=$ISAACSIM_ASSET_ROOT")
    # G1 check: Isaac Sim stores that setting under a mounted directory, so it outlasts the container
    say "NOTE: Isaac Sim keeps ISAACSIM_ASSET_ROOT as its persistent asset root (see --help for the way back)"
  fi
  if [ -n "${ISAACSIM_ASSET_REGION_PROFILE:-}" ]; then
    case "$ISAACSIM_ASSET_REGION_PROFILE" in us|china) ;; *) refuse 2 "ISAACSIM_ASSET_REGION_PROFILE must be us or china (NVIDIA's asset region profiles)" ;; esac
    envs+=(-e "ISAACSIM_ASSET_REGION_PROFILE=$ISAACSIM_ASSET_REGION_PROFILE")
  fi

  state=$(state_of "$NAME")
  case "$state" in
    "") ;;
    exited|created|dead)
      say "an old container named $NAME ($state) is removed first:"
      docker ps -a --filter "name=^$NAME\$"
      rm_old=1 ;;
    *) refuse 9 "a container named $NAME is $state: use it as it is, or vm/container.sh down first" ;;
  esac
  if [ "$hub" = 1 ]; then
    hub_image=${RG_HUB_IMAGE:-$DEF_HUB_IMAGE}
    case "$hub_image" in ''|-*|*[!A-Za-z0-9_./:@-]*) refuse 2 "RG_HUB_IMAGE is not an image name" ;; esac
    hub_state=$(state_of "$HUB_NAME")
    case "$hub_state" in
      running) say "$HUB_NAME already runs" ;;
      "") docker image inspect "$hub_image" >/dev/null 2>&1 \
            || refuse 9 "the asset cache image $hub_image is not on this host: docker pull it first (README)"
          hub_start=1 ;;
      *) refuse 9 "a container named $HUB_NAME is $hub_state: remove it by hand first (docker rm $HUB_NAME)" ;;
    esac
  fi

  if [ "$DRY" = 0 ]; then
    [ -t 0 ] || refuse 2 "REFUSED: a real up needs a terminal; the owner reads the terms above and types yes (no automation accepts the licence)"
    printf 'container: type yes to start %s, accepting the licence terms above yourself: ' "$NAME"
    read -r answer || answer=""
    [ "$answer" = yes ] || refuse 2 "not started (the answer was not yes)"
  fi
  if [ "$rm_old" = 1 ]; then act docker rm "$NAME" || refuse 1 "docker rm $NAME failed"; fi
  if [ "$hub_start" = 1 ]; then
    act docker run --pull=never --name "$HUB_NAME" --rm -d --network=host -u "$CUID:$CUID" \
      -v "$(host_path "$HUB_CACHE"):$HUB_MOUNT:rw" "$hub_image" \
      || refuse 1 "the asset cache container did not start"
  fi
  # G1 check: uid 1234 writes the ACL'd mounts (no chown), and the image runs with --gpus all
  # under toolkit 1.20.2-1 with bash as the entrypoint
  if [ ${#cpuset[@]} -gt 0 ]; then
    say "NOTE: the container's processes, Kit's threads included, run on CPUs $RG_CPUSET only (RG_CPUSET); for takes against the QNX target, down and up again without it"
  fi
  act docker run -d --pull=never --name "$NAME" --network=host --gpus all -u "$CUID:$CUID" --entrypoint bash \
    ${cpuset[@]+"${cpuset[@]}"} "${envs[@]}" "${vols[@]}" "$image" -c 'sleep infinity' || refuse 1 "docker run failed"
  if [ "$DRY" = 1 ]; then
    show docker exec "$NAME" printenv ACCEPT_EULA
    say "DRY RUN OK: nothing was started (a real up also asks for yes on a terminal)"
    return 0
  fi
  got=$(docker exec "$NAME" printenv ACCEPT_EULA 2>/dev/null)
  if [ "$got" != Y ]; then
    docker rm -f "$NAME" >/dev/null 2>&1
    refuse 1 "ACCEPT_EULA did not reach the container (printenv gave '$got'): container removed again"
  fi
  say "$NAME runs: image $image, driver $driver, ACCEPT_EULA passed through"
}

down() {
  if [ -z "$(state_of "$NAME")" ]; then
    say "no container named $NAME"
  else
    act docker stop "$NAME" || refuse 1 "docker stop $NAME failed"
    act docker rm "$NAME" || refuse 1 "docker rm $NAME failed"
  fi
  if [ "$(state_of "$HUB_NAME")" = running ]; then
    act docker stop "$HUB_NAME" || refuse 1 "docker stop $HUB_NAME failed"
  fi
  [ "$DRY" = 0 ] || say "DRY RUN OK: nothing was stopped or removed"
}

status() {
  local dfile hub mounts='{{range .Mounts}}mount {{.Source}} -> {{.Destination}} {{if .RW}}rw{{else}}ro{{end}}{{println}}{{end}}'
  dfile=${RG_DIGEST_FILE:-$(host_path "$DEF_DIGEST_FILE")}
  if [ "$DRY" = 1 ]; then
    show docker ps -a --filter "name=^$NAME\$" --format '{{.Names}}  {{.Status}}  {{.Image}}'
    show docker container inspect --format "$mounts" "$NAME"
    return 0
  fi
  if [ -z "$(state_of "$NAME")" ]; then
    say "no container named $NAME"
  else
    docker ps -a --filter "name=^$NAME\$" --format '{{.Names}}  {{.Status}}  {{.Image}}' || exit 1
    docker container inspect --format 'image {{.Config.Image}} (id {{.Image}})' "$NAME" || exit 1
    docker container inspect --format '{{range .Config.Env}}{{println .}}{{end}}' "$NAME" | grep '^RG_'
    docker container inspect --format "$mounts" "$NAME" | grep -v '^$'
  fi
  if [ -f "$dfile" ]; then say "digest file $dfile: $(head -n 1 "$dfile")"; else say "digest file $dfile: missing"; fi
  hub=$(state_of "$HUB_NAME")
  say "$HUB_NAME: ${hub:-no container}"
}

case "$CMD" in
  up) up ;;
  down) down ;;
  status) status ;;
  exec)
    TTY=()
    if [ -t 0 ] && [ -t 1 ]; then TTY=(-it); fi
    if [ "$DRY" = 1 ]; then show docker exec ${TTY[@]+"${TTY[@]}"} -w "$WORKDIR" "$NAME" "$@"; exit 0; fi
    exec docker exec ${TTY[@]+"${TTY[@]}"} -w "$WORKDIR" "$NAME" "$@" ;;
esac
