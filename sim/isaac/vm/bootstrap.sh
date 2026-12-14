#!/bin/bash
# Host preparation of rg-isaac (Ubuntu 24.04), run ON the VM as the login user (it uses sudo),
# after the NVIDIA driver is installed and its reboot (sim/isaac/README.md gives that step), from
# a source tree that vm/push_src.sh sent (it creates ~/rg/src/<name>; this script reads
# rgisaac/wire.py from that tree). Steps:
#   1. Docker Engine from Docker's apt repository (docs.docker.com/engine/install/ubuntu);
#   2. the NVIDIA Container Toolkit pinned to 1.20.2-1 (its four packages, NVIDIA's install
#      guide), then nvidia-ctk runtime configure --runtime=docker and a docker restart;
#   3. a GPU container test (NVIDIA's sample): sudo docker run --rm --runtime=nvidia --gpus all
#      ubuntu nvidia-smi;
#   4. the login user added to the docker group (sudo usermod -aG docker "$USER"); it takes effect
#      at the next login, in a tmux started from that login (panes of an older tmux server keep
#      the old groups): vm/container.sh refuses to run docker through sudo, which would drop the
#      caller's ACCEPT_EULA;
#   5. apt packages ffmpeg tmux acl jq;
#   6. net.core.rmem_max=4194304 in /etc/sysctl.d/90-rg.conf (RG_SYSCTL_CONF), applied
#      (plant.RxBuffer asks for a 1 MiB SO_RCVBUF, which an unprivileged socket gets only below
#      rmem_max);
#   7. every host directory of rgisaac/wire.py VM_HOST_DIRS: the container's mount sources
#      (wire.CONTAINER_MOUNTS: ~/docker/isaac-sim/{cache/main,cache/computecache,cache/kit,logs,
#      config,data,pkg}, ~/.cache/ov/hub, ~/rg/src, ~/rg/out, ~/rg/in) and ~/rg/out/takes,
#      ~/rg/out/live, each created by the login user and given POSIX ACLs for the container's
#      uid 1234 and the login user instead of a chown:
#        sudo setfacl -R -m u:1234:rwX,d:u:1234:rwX,u:$USER:rwX,d:u:$USER:rwX DIR
#      (sudo, because files the container wrote belong to uid 1234).
# Every step is idempotent: a step already done is reported and skipped. Its checks (dpkg-query,
# dpkg --print-architecture, id, sysctl -n, getfacl, nvidia-smi, reading /etc files) are read-only
# and also run in a dry run, so the dry run prints what --yes would do now. A toolkit of another version, or a 90-rg.conf with other content,
# fails its step: nothing is changed silently. --yes refuses to start while nvidia-smi fails.
#
#   sim/isaac/vm/bootstrap.sh --dry-run          print every command, change nothing
#   sim/isaac/vm/bootstrap.sh --yes              run them
#   options: --toolkit-version V (default 1.20.2-1), --rg-home DIR (default ~/rg),
#            --skip-gpu-test
#
# Environment: none required (RG_HOME may replace --rg-home; PY, default python3, reads
# rgisaac/wire.py; RG_SYSCTL_CONF, default /etc/sysctl.d/90-rg.conf, an absolute *.conf path:
# the tests point it elsewhere).
# Exit codes: 0 done, 1 a step failed (the rest is not attempted), 2 usage.
# The dry run works under macOS /bin/bash 3.2 (tests/test_vm_dry.sh).
set -u
usage() { sed -n '2,/^set -u/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; }
say() { echo "bootstrap: $*"; }
die() { echo "bootstrap: $*" >&2; exit 2; }
fail() { echo "bootstrap: FAILED: $*" >&2; exit 1; }
fmt() {   # a command line as one would type it (single quotes where needed)
  local a out=""
  for a in "$@"; do
    case "$a" in ''|*[!A-Za-z0-9_./:=@%+,^-]*) a="'$(printf '%s' "$a" | sed "s/'/'\\\\''/g")'" ;; esac
    out="$out${out:+ }$a"
  done
  printf '%s' "$out"
}
run() {   # print a command; run it unless this is a dry run; a failure ends the script (exit 1)
  local rc
  echo "+ $(fmt "$@")"
  [ "$DRY" = 1 ] && return 0
  "$@"; rc=$?
  [ "$rc" -eq 0 ] || fail "$STEP: $(fmt "$@") exited $rc"
}
run_sh() {   # the same for a pipeline, run by bash -o pipefail
  local rc
  echo "+ $1"
  [ "$DRY" = 1 ] && return 0
  bash -o pipefail -c "$1"; rc=$?
  [ "$rc" -eq 0 ] || fail "$STEP: exited $rc"
}
# G1 check: no needrestart dialog stops apt-get under DEBIAN_FRONTEND=noninteractive
apt_get() { run sudo env DEBIAN_FRONTEND=noninteractive apt-get "$@"; }
installed() { dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q 'install ok installed'; }

DRY=""; TOOLKIT=1.20.2-1; RGH=${RG_HOME:-}; SKIP_GPU=0
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) [ -z "$DRY" ] || die "give --dry-run or --yes, not both"; DRY=1 ;;
    --yes) [ -z "$DRY" ] || die "give --dry-run or --yes, not both"; DRY=0 ;;
    --toolkit-version) [ $# -ge 2 ] || die "--toolkit-version needs a version"; TOOLKIT=$2; shift ;;
    --rg-home) [ $# -ge 2 ] || die "--rg-home needs a directory"; RGH=$2; shift ;;
    --skip-gpu-test) SKIP_GPU=1 ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown argument '$1' (see --help)" ;;
  esac
  shift
done
[ -n "$DRY" ] || die "nothing done: choose --dry-run (print the commands) or --yes (run them)"
re='^[0-9]+(\.[0-9]+)*-[0-9]+$'
[[ $TOOLKIT =~ $re ]] || die "--toolkit-version takes a Debian version such as 1.20.2-1"
case "${USER:-}" in ''|*[!A-Za-z0-9_.-]*) die "USER must name the login user" ;; esac
[ "$(id -u)" != 0 ] || die "run as the login user, not as root (the script uses sudo itself)"
case "${HOME:-}" in /*) ;; *) die "HOME must be an absolute path" ;; esac
RGH=${RGH:-$HOME/rg}
case "$RGH" in /*) ;; *) die "--rg-home must be an absolute path" ;; esac
CONF=${RG_SYSCTL_CONF:-/etc/sysctl.d/90-rg.conf}
case "$CONF" in /*.conf) ;; *) die "RG_SYSCTL_CONF must be an absolute path ending in .conf" ;; esac
for p in "$HOME" "$RGH" "$CONF"; do
  case "$p" in *[!A-Za-z0-9_./-]*) die "$p: only [A-Za-z0-9_./-] are accepted in paths here" ;; esac
done

# values from rgisaac/wire.py: the container's uid, net.core.rmem_max, the host directories
ISAAC_DIR=$(cd "$(dirname "$0")/.." && pwd) || exit 2
PY=${PY:-python3}
WIRE=$("$PY" -c 'import sys; sys.path.insert(0, sys.argv[1]); from rgisaac import wire
print(wire.CONTAINER_UID); print(wire.RMEM_MAX_HOST); print("\n".join(wire.VM_HOST_DIRS))' "$ISAAC_DIR") \
  || die "cannot read $ISAAC_DIR/rgisaac/wire.py with $PY"
CUID=$(printf '%s\n' "$WIRE" | sed -n 1p)
RMEM=$(printf '%s\n' "$WIRE" | sed -n 2p)
DIRS=$(printf '%s\n' "$WIRE" | sed -n '3,$p')
MYUID=$(id -u "$USER") || die "no uid for $USER"
host_path() {   # a wire.py path (~/rg/..., ~/...) on this host
  case "$1" in
    "~/rg"|"~/rg/"*) printf '%s\n' "$RGH${1#"~/rg"}" ;;
    "~/"*) printf '%s\n' "$HOME/${1#"~/"}" ;;
    *) printf '%s\n' "$1" ;;
  esac
}

if [ "$DRY" = 1 ]; then say "DRY RUN: the checks run, the commands are only printed"; fi
if DRIVER=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader 2>/dev/null | head -n 1) \
    && [ -n "$DRIVER" ]; then
  say "NVIDIA driver $DRIVER"
elif [ "$DRY" = 1 ]; then
  say "NOTE: nvidia-smi fails here: --yes refuses until the driver is installed (README)"
else
  fail "nvidia-smi fails: install the NVIDIA driver and reboot first (sim/isaac/README.md)"
fi

STEP="1/7 Docker Engine"
if installed docker-ce; then
  say "$STEP: already installed ($(dpkg-query -W -f='${Version}' docker-ce 2>/dev/null))"
else
  say "$STEP: Docker's apt repository, then docker-ce"
  CODENAME=$(. /etc/os-release 2>/dev/null && echo "${UBUNTU_CODENAME:-${VERSION_CODENAME:-}}")
  ARCH=$(dpkg --print-architecture 2>/dev/null)
  case "$CODENAME" in ''|*[!a-z0-9]*) CODENAME="" ;; esac
  case "$ARCH" in ''|*[!a-z0-9]*) ARCH="" ;; esac
  if [ -z "$CODENAME" ] || [ -z "$ARCH" ]; then
    [ "$DRY" = 1 ] || fail "$STEP: cannot read the Ubuntu codename (/etc/os-release) or the architecture"
    CODENAME="<codename>"; ARCH="<arch>"
  fi
  apt_get update
  apt_get install -y ca-certificates curl
  run sudo install -m 0755 -d /etc/apt/keyrings
  run sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
  run sudo chmod a+r /etc/apt/keyrings/docker.asc
  run_sh "printf '%s\n' 'Types: deb' 'URIs: https://download.docker.com/linux/ubuntu' 'Suites: $CODENAME' 'Components: stable' 'Architectures: $ARCH' 'Signed-By: /etc/apt/keyrings/docker.asc' | sudo tee /etc/apt/sources.list.d/docker.sources > /dev/null"
  apt_get update
  apt_get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
fi

STEP="2/7 NVIDIA Container Toolkit $TOOLKIT"
if installed nvidia-container-toolkit; then
  HAVE=$(dpkg-query -W -f='${Version}' nvidia-container-toolkit 2>/dev/null)
  [ "$HAVE" = "$TOOLKIT" ] || fail "$STEP: version $HAVE is installed, not $TOOLKIT (change it by hand if that is intended)"
  say "$STEP: already installed"
else
  say "$STEP: NVIDIA's apt repository, then the four packages pinned"
  KEYRING=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
  apt_get install -y --no-install-recommends ca-certificates curl gnupg2
  run_sh "curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor --batch --yes -o $KEYRING"
  run_sh "curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | sed 's#deb https://#deb [signed-by=$KEYRING] https://#g' | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list > /dev/null"
  apt_get update
  apt_get install -y "nvidia-container-toolkit=$TOOLKIT" "nvidia-container-toolkit-base=$TOOLKIT" \
    "libnvidia-container-tools=$TOOLKIT" "libnvidia-container1=$TOOLKIT"
fi
if grep -q '"nvidia"' /etc/docker/daemon.json 2>/dev/null; then   # G1 check: nvidia-ctk writes it there
  say "$STEP: docker already has the nvidia runtime (/etc/docker/daemon.json)"
else
  say "$STEP: the nvidia runtime for docker"
  run sudo nvidia-ctk runtime configure --runtime=docker
  run sudo systemctl restart docker
fi

STEP="3/7 GPU container test"
if [ "$SKIP_GPU" = 1 ]; then
  say "$STEP: skipped (--skip-gpu-test)"
else
  say "$STEP: nvidia-smi in a container (NVIDIA's sample)"
  run sudo docker run --rm --runtime=nvidia --gpus all ubuntu nvidia-smi
fi

STEP="4/7 docker group"
if id -nG "$USER" 2>/dev/null | tr ' ' '\n' | grep -qx docker; then
  say "$STEP: $USER is already in the docker group"
else
  say "$STEP: $USER joins it"
  run sudo usermod -aG docker "$USER"
fi
if ! id -nG 2>/dev/null | tr ' ' '\n' | grep -qx docker; then
  say "$STEP: log out and in again, then start a new tmux from that login, before vm/container.sh (this shell does not have the group yet: id -nG must list docker; newgrp docker serves one shell; never use sudo for docker)"
fi

STEP="5/7 apt packages"
MISSING=""
for p in ffmpeg tmux acl jq; do installed "$p" || MISSING="$MISSING $p"; done
if [ -z "$MISSING" ]; then
  say "$STEP: ffmpeg tmux acl jq already installed"
else
  say "$STEP:$MISSING"
  apt_get update
  apt_get install -y $MISSING
fi

STEP="6/7 net.core.rmem_max"
LINE="net.core.rmem_max=$RMEM"
if [ -f "$CONF" ] && [ "$(cat "$CONF")" != "$LINE" ]; then
  fail "$STEP: $CONF exists with other content; check it by hand (wanted the one line $LINE)"
elif [ -f "$CONF" ] && [ "$(sysctl -n net.core.rmem_max 2>/dev/null)" = "$RMEM" ]; then
  say "$STEP: $CONF written and applied ($RMEM)"
else
  say "$STEP: $LINE in $CONF, applied"
  run_sh "printf '%s\n' '$LINE' | sudo tee $CONF > /dev/null"
  run sudo sysctl -p "$CONF"
fi

STEP="7/7 host directories"
acl_ok() {   # the access and default ACL entries of bootstrap for uid $CUID and the login user
  local acl e
  acl=$(getfacl -cnp "$1" 2>/dev/null) || return 1
  for e in "user:$CUID:rwx" "default:user:$CUID:rwx" "user:$MYUID:rwx" "default:user:$MYUID:rwx"; do
    printf '%s\n' "$acl" | grep -q "^$e" || return 1
  done
}
while IFS= read -r d <&3; do            # the list on fd 3: no command in the loop can eat it
  [ -n "$d" ] || continue
  h=$(host_path "$d")
  if [ -d "$h" ] && acl_ok "$h"; then
    say "$STEP: $h exists with the ACLs"
  else
    say "$STEP: $h with ACLs for uid $CUID and $USER"
    run mkdir -p "$h"
    # G1 check: setfacl -R gives the d: (default) entries to directories and skips files quietly
    run sudo setfacl -R -m "u:$CUID:rwX,d:u:$CUID:rwX,u:$USER:rwX,d:u:$USER:rwX" "$h"
  fi
done 3<<EOF
$DIRS
EOF

if [ "$DRY" = 1 ]; then
  say "DRY RUN OK: nothing was changed; --yes runs the commands above"
else
  say "done; next: log out and in (docker group) and start a new tmux, pull the image and record its digest (README), then vm/container.sh up"
fi
