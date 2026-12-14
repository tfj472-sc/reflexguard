#!/bin/bash
# Shell test of the VM scripts sim/isaac/vm/bootstrap.sh, start_retry.sh, push_src.sh and fetch.sh
# (build group F6; take.sh: tests/test_vm_dry_take.sh, container.sh: tests/test_container_sh.sh),
# run with /bin/bash (3.2 on macOS) by tests/test_contract.py or directly.
# Nothing reaches a VM, the cloud, apt or the system: fake gcloud, sudo, curl, dpkg, dpkg-query,
# sysctl, getfacl, nvidia-smi, id and sleep come first on PATH (ssh, scp, setfacl, apt-get,
# systemctl, usermod and docker too, which the scripts may reach only through sudo or gcloud),
# the environment starts empty (env -i), HOME is a temporary directory, and push_src.sh runs from
# a temporary git repository. The fake gcloud accepts only compute instances start and describe,
# compute ssh and compute scp (anything else is logged as UNEXPECTED and fails); its ssh runs the
# --command for real with bash in a fake VM home ($T/vm, with a fake sha256sum and pgrep), and its
# scp copies to and from there, so the commands push_src.sh and fetch.sh send to the VM are
# tested too. After all cases: no unexpected call, every gcloud call carries the configuration,
# the zone and --quiet (ssh and scp also IAP), every sudo command is one bootstrap documents.
# Each script runs once without any optional argument.
# Exit 0 pass, 1 fail, 77 skipped (no python3 or git, or run as root).
set -u
HERE=$(cd "$(dirname "$0")" && pwd) || exit 1
ISAAC=$(dirname "$HERE")
ROOT=$(cd "$ISAAC/../.." && pwd) || exit 1
VM=$ISAAC/vm
PY_REAL=$(command -v python3) || { echo "skip: no python3"; exit 77; }
GIT=$(command -v git) || { echo "skip: no git"; exit 77; }
[ "$(id -u)" != 0 ] || { echo "skip: the scripts refuse root"; exit 77; }
T=$(mktemp -d "${TMPDIR:-/tmp}/rg_test_vm_dry.XXXXXX") || exit 1
trap 'rm -rf "$T"' EXIT
T=$(cd "$T" && pwd -P) || exit 1
ME=$(id -un)

N=0; FAILS=0
ok() { N=$((N + 1)); echo "ok $N - $1"; }
bad() { N=$((N + 1)); FAILS=$((FAILS + 1)); echo "not ok $N - $1"; printf '%s\n' "${2:-}" | sed 's/^/#   /' | head -n 40; }
expect_rc() { if [ "$RC" -eq "$1" ]; then ok "$2"; else bad "$2 (exit $RC, wanted $1)" "$OUT"; fi; }
expect_in() { case "$OUT" in *"$1"*) ok "$2" ;; *) bad "$2: '$1' missing" "$OUT" ;; esac; }
expect_not_in() { case "$OUT" in *"$1"*) bad "$2: '$1' present" "$OUT" ;; *) ok "$2" ;; esac; }
log_has() { grep -qF -- "$1" "$LOG" && ok "$2" || bad "$2: '$1' not called" "$(cat "$LOG")"; }
log_lacks() { grep -qF -- "$1" "$LOG" && bad "$2: '$1' was called" "$(cat "$LOG")" || ok "$2"; }
tab() { local IFS='	'; printf '%s' "$*"; }   # the arguments joined by tabs, as the fakes log them

# ---------------------------------------------------------------- fakes, first on PATH
BIN=$T/bin; VMBIN=$T/vmbin; mkdir -p "$BIN" "$VMBIN" "$T/home" "$T/vm"
TH=$(cd "$T/home" && pwd -P)
VMH=$(cd "$T/vm" && pwd -P)       # the fake VM's home: gcloud ssh --command and scp act here
LOG=$T/calls.log; ALL=$T/all_calls.log; PROCS=$T/vm_procs
: > "$ALL"; : > "$PROCS"
ln -s "$PY_REAL" "$BIN/python3"
ln -s "$GIT" "$BIN/git"
cat > "$BIN/fake" <<'EOF'
#!/bin/bash
# one fake for many tools ($0's name): logs "name args..." (tab-separated, one write), then answers
n=${0##*/}
line=$n; for a in "$@"; do line="$line	$a"; done
printf '%s\n' "$line" >> "$FAKE_LOG"
unexpected() { printf 'UNEXPECTED\t%s\n' "$line" >> "$FAKE_LOG"; echo "fake $n: unexpected call: $*" >&2; exit 99; }
vm_path() {   # <vm>:~/X is $FAKE_VM/X; a local path stays
  local p
  case "$1" in
    *:*) p=${1#*:}; case "$p" in "~/"*) printf '%s\n' "$FAKE_VM/${p#"~/"}" ;; *) echo "fake gcloud: a VM path without ~/: $1" >&2; return 1 ;; esac ;;
    *) printf '%s\n' "$1" ;;
  esac
}
case "$n" in
  sudo)
    [ -t 0 ] || cat > /dev/null                      # pipelines end cleanly (stdin is never a tty here)
    case "$*" in *${FAKE_SUDO_FAIL:-@none@}*) echo "fake sudo: failing $*" >&2; exit 1 ;; esac ;;
  curl) echo "fake download" ;;
  dpkg) [ "${FAKE_NO_ARCH:-}" != 1 ] || exit 2; echo amd64 ;;
  dpkg-query)
    for p in ${FAKE_INSTALLED:-}; do
      for a in "$@"; do
        if [ "$a" = "${p%%=*}" ]; then
          case "$*" in *'${Version}'*) v=${p#*=}; [ "$v" != "$p" ] || v=1.0; printf '%s' "$v" ;;
                       *) printf 'install ok installed' ;; esac
          exit 0
        fi
      done
    done
    echo "dpkg-query: no packages found" >&2; exit 1 ;;
  sysctl) [ "$1" = -n ] || unexpected "$@"; echo "${FAKE_RMEM:-212992}" ;;
  getfacl)
    printf 'user::rwx\n'
    if [ "${FAKE_ACL:-}" = full ]; then
      u=$(/usr/bin/id -u)
      printf 'user:1234:rwx\nuser:%s:rwx\ndefault:user:1234:rwx\ndefault:user:%s:rwx\n' "$u" "$u"
    fi
    printf 'group::r-x\nmask::rwx\nother::r-x\n' ;;
  nvidia-smi) [ "${FAKE_DRIVER:-595.58.03}" != none ] || exit 9; echo "${FAKE_DRIVER:-595.58.03}" ;;
  id)
    case "$1" in -nG) echo "${FAKE_GROUPS:-staff}"; exit 0 ;; esac
    exec /usr/bin/id "$@" ;;
  sleep)                                             # start_retry's waits take no time here;
    k=$(grep -c '^sleep' "$FAKE_LOG")                # a caller that loops on fails, never hangs
    [ "$k" -le 30 ] || { echo "fake sleep: more than 30 waits, ending the caller" >&2; kill -TERM "$PPID"; } ;;
  gcloud)
    [ "$(grep -c '^gcloud' "$FAKE_LOG")" -le 40 ] || { echo "fake gcloud: too many calls" >&2; exit 98; }
    case "$1 $2 $3" in
      "compute instances start")
        k=$(grep -c "$(printf '^gcloud\tcompute\tinstances\tstart')" "$FAKE_LOG")
        what=$(printf '%s\n' "${FAKE_START:-ok}" | tr ',' '\n' | sed -n "${k}p")
        [ -n "$what" ] || what=$(printf '%s\n' "${FAKE_START:-ok}" | tr ',' '\n' | tail -n 1)
        case "$what" in
          ok) exit 0 ;;
          cap) echo "ERROR: (gcloud.compute.instances.start) Could not fetch resource:" >&2
               echo " - The zone 'projects/p/zones/z' does not have enough resources available to fulfill the request.  Try a different zone, or try again later." >&2; exit 1 ;;
          pool) echo "ERROR: (gcloud.compute.instances.start) ZONE_RESOURCE_POOL_EXHAUSTED_WITH_DETAILS" >&2; exit 1 ;;
          gpu) echo " - A g2-standard-8 VM instance with 1 nvidia-l4 accelerator(s) is currently unavailable in the z zone." >&2; exit 1 ;;
          *) echo "ERROR: (gcloud.compute.instances.start) Required 'compute.instances.start' permission" >&2; exit 1 ;;
        esac ;;
      "compute instances describe")
        [ -z "${FAKE_DESCRIBE_WARN:-}" ] || echo "WARNING: $FAKE_DESCRIBE_WARN" >&2
        echo "${FAKE_STATUS:-RUNNING}" ;;
      "compute ssh "*)                               # the --command, run for real on the fake VM
        [ "${FAKE_MODE:-}" != sshfail ] || { echo "ssh: connect to host: Connection timed out" >&2; exit 255; }
        cmd=""; for a in "$@"; do case "$a" in --command=*) cmd=${a#--command=} ;; esac; done
        [ -n "$cmd" ] || unexpected "$@"
        cd "$FAKE_VM" || exit 1
        exec env -i HOME="$FAKE_VM" PATH="$FAKE_VMBIN:/usr/bin:/bin:/usr/sbin:/sbin" LC_ALL=C \
          FAKE_PY="$FAKE_PY" FAKE_PROCS="$FAKE_PROCS" /bin/bash -c "$cmd" ;;
      "compute scp "*)                               # copies to or from the fake VM
        [ "${FAKE_MODE:-}" != scpfail ] || { echo "fake gcloud: lost connection" >&2; exit 1; }
        rec=""; args=()
        for a in "${@:3}"; do case "$a" in --recurse) rec=-R ;; -*) ;; *) args+=("$a") ;; esac; done
        last=$((${#args[@]} - 1))
        [ "$last" -ge 1 ] || unexpected "$@"
        dest=$(vm_path "${args[$last]}") || exit 1
        i=0
        while [ "$i" -lt "$last" ]; do
          src=$(vm_path "${args[$i]}") || exit 1
          cp $rec "$src" "$dest" || exit 1
          if [ "${FAKE_MODE:-}" = corrupt ]; then          # a copy changed on its way to the VM
            if [ -d "$dest" ]; then printf junk >> "$dest/${src##*/}"; else printf junk >> "$dest"; fi
          fi
          i=$((i + 1))
        done ;;
      *) unexpected "$@" ;;
    esac ;;
  *) unexpected "$@" ;;                              # ssh, scp, setfacl, apt-get, systemctl, usermod, docker
esac
exit 0
EOF
chmod +x "$BIN/fake"
for t in sudo curl dpkg dpkg-query sysctl getfacl nvidia-smi id sleep gcloud \
         ssh scp setfacl apt-get systemctl usermod docker; do
  ln -s fake "$BIN/$t"
done
cat > "$VMBIN/sha256sum" <<'EOF'
#!/bin/bash
# GNU sha256sum on the fake VM: FILE... or - (stdin); -c [--strict] - checks "<sum>  <name>" lines
exec "$FAKE_PY" -c 'import hashlib, sys
args = [a for a in sys.argv[1:] if a != "--strict"]
def digest(name):
    data = sys.stdin.buffer.read() if name == "-" else open(name, "rb").read()
    return hashlib.sha256(data).hexdigest()
if args[:1] == ["-c"]:
    lines = (sys.stdin if args[1:] in ([], ["-"]) else open(args[1])).read().splitlines()
    bad = 0
    for line in lines:
        want, name = line.split("  ", 1)
        good = digest(name) == want
        bad += not good
        print("%s: %s" % (name, "OK" if good else "FAILED"))
    sys.exit(1 if bad or not lines else 0)
for name in args or ["-"]:
    print("%s  %s" % (digest(name), name))' "$@"
EOF
cat > "$VMBIN/pgrep" <<'EOF'
#!/bin/bash
# procps pgrep -af -- PATTERN on the fake VM: the "PID command line" lines of $FAKE_PROCS that match
[ "$#" -eq 3 ] && [ "$1 $2" = "-af --" ] || { echo "fake pgrep: unexpected arguments: $*" >&2; exit 2; }
grep -E -- "$3" "$FAKE_PROCS"
EOF
chmod +x "$VMBIN/sha256sum" "$VMBIN/pgrep"
TPATH=$BIN:/usr/bin:/bin:/usr/sbin:/sbin

ev() {   # a script in an empty environment plus NAME=VALUE pairs given before --; sets RC and OUT
  # (PYTHONDONTWRITEBYTECODE: Apple's python3 3.9 would cache bytecode under $HOME/Library)
  local envs=()
  while [ $# -gt 0 ] && [ "$1" != -- ]; do envs+=("$1"); shift; done
  shift
  : > "$LOG"
  RC=0
  OUT=$(env -i HOME="$TH" USER="$ME" PATH="$TPATH" TMPDIR="$T/tmp" LC_ALL=C FAKE_LOG="$LOG" \
        FAKE_VM="$VMH" FAKE_VMBIN="$VMBIN" FAKE_PROCS="$PROCS" FAKE_PY="$PY_REAL" GIT_CONFIG_NOSYSTEM=1 \
        PYTHONDONTWRITEBYTECODE=1 ${envs[@]+"${envs[@]}"} /bin/bash "$@" 2>&1 < /dev/null) || RC=$?
  cat "$LOG" >> "$ALL"
}
mkdir -p "$T/tmp"
VMENV="RG_ISAAC_VM=fake-vm RG_ISAAC_ZONE=fake-zone RG_GCLOUD_CONFIG=fake-config"

# ================================================================ bootstrap.sh
DIRS=$("$PY_REAL" -c 'import sys; sys.path.insert(0, sys.argv[1]); from rgisaac import wire
print("\n".join(wire.VM_HOST_DIRS))' "$ISAAC") || { echo "cannot read wire.py"; exit 1; }
hp() { case "$1" in "~/rg"|"~/rg/"*) printf '%s\n' "${2:-$TH/rg}${1#"~/rg"}" ;; "~/"*) printf '%s\n' "$TH/${1#"~/"}" ;; esac; }

ev FAKE_NO_ARCH=1 -- "$VM/bootstrap.sh" --dry-run
expect_rc 0 "bootstrap --dry-run, no optional argument, nothing installed"
expect_in "+ sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin" "Docker Engine from Docker's repository"
expect_in "Suites: <codename>" "the Docker sources file (placeholders where unknown)"
expect_in "+ sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y nvidia-container-toolkit=1.20.2-1 nvidia-container-toolkit-base=1.20.2-1 libnvidia-container-tools=1.20.2-1 libnvidia-container1=1.20.2-1" "the toolkit's four packages pinned to 1.20.2-1"
expect_in "sudo gpg --dearmor --batch --yes -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg" "the toolkit's apt key"
expect_in "+ sudo nvidia-ctk runtime configure --runtime=docker" "the nvidia runtime for docker"
expect_in "+ sudo systemctl restart docker" "docker restarted"
expect_in "+ sudo docker run --rm --runtime=nvidia --gpus all ubuntu nvidia-smi" "the GPU container test"
expect_in "+ sudo usermod -aG docker $ME" "the login user joins the docker group"
expect_in "start a new tmux from that login" "the group advice covers tmux"
expect_in "+ sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y ffmpeg tmux acl jq" "ffmpeg tmux acl jq"
expect_in "+ printf '%s\n' 'net.core.rmem_max=4194304' | sudo tee /etc/sysctl.d/90-rg.conf > /dev/null" "net.core.rmem_max in 90-rg.conf"
expect_in "+ sudo sysctl -p /etc/sysctl.d/90-rg.conf" "the sysctl applied"
while IFS= read -r d; do
  h=$(hp "$d")
  expect_in "+ mkdir -p $h" "mkdir $d"
  expect_in "+ sudo setfacl -R -m u:1234:rwX,d:u:1234:rwX,u:$ME:rwX,d:u:$ME:rwX $h" "ACLs on $d"
done <<EOF
$DIRS
EOF
expect_in "DRY RUN OK" "the dry run says so"
log_lacks "sudo" "the dry run calls no sudo"
log_lacks "curl" "the dry run downloads nothing"
[ -z "$(ls -A "$TH")" ] && ok "the dry run creates no directory" || bad "the dry run created" "$(ls -A "$TH")"

INST="docker-ce=28.0.0 nvidia-container-toolkit=1.20.2-1 ffmpeg tmux acl jq"
while IFS= read -r d; do mkdir -p "$(hp "$d")"; done <<EOF
$DIRS
EOF
printf 'net.core.rmem_max=4194304\n' > "$T/90-rg.conf"
ev "FAKE_INSTALLED=$INST" "FAKE_GROUPS=staff docker" FAKE_ACL=full FAKE_RMEM=4194304 "RG_SYSCTL_CONF=$T/90-rg.conf" -- "$VM/bootstrap.sh" --dry-run
expect_rc 0 "bootstrap --dry-run when everything is done"
expect_in "1/7 Docker Engine: already installed" "a done Docker step is skipped"
expect_in "2/7 NVIDIA Container Toolkit 1.20.2-1: already installed" "a done toolkit step is skipped"
expect_in "4/7 docker group: $ME is already in the docker group" "a done group step is skipped"
expect_in "5/7 apt packages: ffmpeg tmux acl jq already installed" "done packages are skipped"
expect_in "6/7 net.core.rmem_max: $T/90-rg.conf written and applied (4194304)" "a done sysctl step is skipped"
expect_in "exists with the ACLs" "done directories are skipped"
expect_not_in "apt-get install" "nothing to install"
expect_not_in "+ mkdir" "no directory to create"
expect_not_in "+ sudo usermod" "no group to join"
expect_not_in "sudo tee" "no sysctl file to write"
ev FAKE_RMEM=212992 "RG_SYSCTL_CONF=$T/90-rg.conf" -- "$VM/bootstrap.sh" --dry-run
expect_rc 0 "90-rg.conf in place, but the live value differs"
expect_in "+ sudo sysctl -p $T/90-rg.conf" "the file is applied again"
printf 'net.core.rmem_max=212992\n' > "$T/90-rg.conf"
ev "FAKE_INSTALLED=$INST" "RG_SYSCTL_CONF=$T/90-rg.conf" -- "$VM/bootstrap.sh" --dry-run
expect_rc 1 "a 90-rg.conf with other content fails its step"
expect_in "FAILED: 6/7 net.core.rmem_max: $T/90-rg.conf exists with other content" "the conflict is named"
rm -f "$T/90-rg.conf"
ev "RG_SYSCTL_CONF=etc/90-rg.conf" -- "$VM/bootstrap.sh" --dry-run
expect_rc 2 "a relative RG_SYSCTL_CONF is refused"
ev "RG_SYSCTL_CONF=/etc/sysctl.d/90-rg" -- "$VM/bootstrap.sh" --dry-run
expect_rc 2 "an RG_SYSCTL_CONF that is not a .conf is refused"
ev "FAKE_INSTALLED=docker-ce nvidia-container-toolkit=1.17.8-1" -- "$VM/bootstrap.sh" --dry-run
expect_rc 1 "a toolkit of another version fails its step"
expect_in "version 1.17.8-1 is installed, not 1.20.2-1" "the mismatch is named"
ev FAKE_NO_ARCH=1 -- "$VM/bootstrap.sh" --dry-run --skip-gpu-test --rg-home "$T/elsewhere"
expect_rc 0 "bootstrap --dry-run --skip-gpu-test --rg-home"
expect_in "3/7 GPU container test: skipped" "--skip-gpu-test"
expect_in "+ mkdir -p $T/elsewhere/src" "--rg-home moves ~/rg"
ev FAKE_NO_ARCH=1 "RG_HOME=$T/viaenv" -- "$VM/bootstrap.sh" --dry-run
expect_in "+ mkdir -p $T/viaenv/out/takes" "RG_HOME moves ~/rg"

# --yes, with every privileged command going to the fake sudo
rm -rf "$TH/rg" "$TH/docker" "$TH/.cache"
ev "FAKE_INSTALLED=docker-ce=28.0.0" -- "$VM/bootstrap.sh" --yes
expect_rc 0 "bootstrap --yes (fake sudo)"
log_has "$(tab sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y nvidia-container-toolkit=1.20.2-1)" "--yes installs the pinned toolkit"
log_has "$(tab curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey)" "--yes fetches the toolkit key"
log_has "$(tab sudo docker run --rm --runtime=nvidia --gpus all ubuntu nvidia-smi)" "--yes runs the GPU test"
log_has "$(tab sudo usermod -aG docker "$ME")" "--yes adds the docker group"
log_has "$(tab sudo sysctl -p /etc/sysctl.d/90-rg.conf)" "--yes applies the sysctl"
log_has "$(tab sudo setfacl -R -m "u:1234:rwX,d:u:1234:rwX,u:$ME:rwX,d:u:$ME:rwX" "$TH/rg/out/takes")" "--yes sets the ACLs"
MISSING=""
while IFS= read -r d; do [ -d "$(hp "$d")" ] || MISSING="$MISSING $d"; done <<EOF
$DIRS
EOF
[ -z "$MISSING" ] && ok "--yes creates every VM_HOST_DIRS directory" || bad "missing:$MISSING"
log_lacks "$(tab apt-get install -y docker-ce)" "an installed Docker is not installed again"
ev FAKE_INSTALLED= FAKE_NO_ARCH=1 -- "$VM/bootstrap.sh" --yes
expect_rc 1 "bootstrap --yes stops at the failing step"
expect_in "FAILED: 1/7 Docker Engine" "the failed step is named"
log_lacks "sudo" "nothing after the failed step is attempted"
ev "FAKE_INSTALLED=docker-ce" FAKE_SUDO_FAIL=usermod -- "$VM/bootstrap.sh" --yes
expect_rc 1 "a failing command fails its step"
log_lacks "$(tab apt-get install -y ffmpeg)" "the steps after it are not attempted"
ev FAKE_DRIVER=none -- "$VM/bootstrap.sh" --yes
expect_rc 1 "--yes refuses while nvidia-smi fails"
log_lacks "sudo" "nothing runs without the driver"
for args in "" "--dry-run --yes" "--yes --toolkit-version 1.20" "--dry-run --rg-home rel/dir" "--dry-run --bogus"; do
  ev -- "$VM/bootstrap.sh" $args
  expect_rc 2 "bootstrap usage error: $args"
done

# ================================================================ the Mac scripts: the SSH key that gcloud made before
mkdir -p "$TH/.ssh"; : > "$TH/.ssh/google_compute_engine"; : > "$TH/.ssh/google_compute_engine.pub"

# ================================================================ start_retry.sh
ev -- "$VM/start_retry.sh" --dry-run
expect_rc 0 "start_retry --dry-run, no optional argument, no environment"
expect_in "gcloud compute instances start '<RG_ISAAC_VM>' '--zone=<RG_ISAAC_ZONE>' '--configuration=<RG_GCLOUD_CONFIG>' --quiet" "placeholders, with --configuration"
log_lacks "gcloud" "the dry run calls no gcloud"
ev $VMENV -- "$VM/start_retry.sh" --dry-run
expect_in "gcloud compute instances start fake-vm --zone=fake-zone --configuration=fake-config --quiet" "the dry run shows the values"
expect_in "'--format=value(status)'" "the describe of the status"
ev -- "$VM/start_retry.sh" --yes
expect_rc 2 "--yes refuses without RG_ISAAC_VM, RG_ISAAC_ZONE and RG_GCLOUD_CONFIG"
log_lacks "gcloud" "nothing is called then"
ev $VMENV FAKE_START=cap,pool,gpu,ok -- "$VM/start_retry.sh" --yes --every-s 10
expect_rc 0 "capacity errors are retried until the start succeeds"
expect_in "is RUNNING (try 4" "four tries"
[ "$(grep -c "^$(tab gcloud compute instances start fake-vm --zone=fake-zone --configuration=fake-config --quiet)" "$LOG")" = 4 ] \
  && ok "every try names the configuration, the zone and --quiet" || bad "start calls" "$(cat "$LOG")"
[ "$(grep -c "^$(tab sleep 10)$" "$LOG")" = 3 ] && ok "three waits of --every-s" || bad "sleep calls" "$(cat "$LOG")"
log_has "$(tab gcloud compute instances describe fake-vm --zone=fake-zone --configuration=fake-config --quiet)" "the status is read after the start, with the configuration"
ev $VMENV FAKE_START=perm -- "$VM/start_retry.sh" --yes
expect_rc 1 "a non-capacity error ends at once"
[ "$(grep -c '^sleep' "$LOG")" = 0 ] && ok "no retry after a non-capacity error" || bad "it waited" "$(cat "$LOG")"
ev $VMENV FAKE_START=cap -- "$VM/start_retry.sh" --yes --every-s 10 --max-s 5
EXIT_NO_CAPACITY=$("$PY_REAL" -c 'import sys; sys.path.insert(0, sys.argv[1]); from rgisaac import wire; print(wire.EXIT_NO_CAPACITY)' "$ISAAC")
expect_rc "$EXIT_NO_CAPACITY" "no capacity until --max-s gives wire.EXIT_NO_CAPACITY"
expect_in "GAVE UP" "it says it gave up"
ev $VMENV FAKE_STATUS=STAGING -- "$VM/start_retry.sh" --yes
expect_rc 1 "a start that never reads RUNNING fails"
ev $VMENV "FAKE_DESCRIBE_WARN=Python 3.9 will be deprecated" -- "$VM/start_retry.sh" --yes
expect_rc 0 "a warning on the describe's stderr is not read as the status"
expect_in "fake-vm is RUNNING" "RUNNING is read from stdout"
ev $VMENV CLOUDSDK_CORE_PROJECT=other-project -- "$VM/start_retry.sh" --yes
expect_rc 2 "an exported CLOUDSDK_CORE_PROJECT is refused (it would override the configuration)"
expect_in "CLOUDSDK_CORE_PROJECT is set" "the refusal names the variable"
log_lacks "gcloud" "nothing is called then"
ev CLOUDSDK_CONFIG=/tmp/other -- "$VM/start_retry.sh" --dry-run
expect_rc 2 "CLOUDSDK_CONFIG is refused in a dry run too"
ev $VMENV CLOUDSDK_PYTHON=python3 -- "$VM/start_retry.sh" --yes
expect_rc 0 "CLOUDSDK_PYTHON (the interpreter only) is accepted"
for args in "" "--dry-run --yes" "--yes --max-s 3600" "--yes --every-s 5" "--yes --every-s x" "--dry-run --bogus"; do
  ev $VMENV -- "$VM/start_retry.sh" $args
  expect_rc 2 "start_retry usage error: $args"
done

# ================================================================ push_src.sh (in a temporary git repository)
R=$T/repo
mkdir -p "$R/sim/isaac/vm" "$R/sim/isaac/rgisaac" "$R/tools"
cp "$VM/push_src.sh" "$R/sim/isaac/vm/"
cp "$ISAAC/rgisaac/__init__.py" "$ISAAC/rgisaac/wire.py" "$R/sim/isaac/rgisaac/"
printf 'one\n' > "$R/README.md"
printf '#!/bin/sh\necho run\n' > "$R/tools/run.sh"; chmod +x "$R/tools/run.sh"
printf 'gone\n' > "$R/tools/gone.txt"
printf 'sim/isaac/**/bench*\n__pycache__/\n' > "$R/.gitignore"
g() { env -i HOME="$TH" PATH="$TPATH" GIT_CONFIG_NOSYSTEM=1 LC_ALL=C "$GIT" -C "$R" -c user.name=t \
      -c user.email=t@example.invalid -c commit.gpgsign=false -c tag.gpgsign=false \
      -c core.hooksPath=/dev/null "$@"; }
g init -q && g add -A && g commit -q -m one && g tag v-test && printf 'two\n' > "$R/README.md" \
  && g commit -q -am two || { echo "cannot make the test repository"; exit 1; }
SHA=$(g rev-parse HEAD); SHA1=$(g rev-parse v-test); NF=$(g ls-files | wc -l | tr -d ' ')
PS=$R/sim/isaac/vm/push_src.sh
SRCS=$VMH/rg/src
name_of() { printf '%s\n' "$OUT" | sed -n 's/.*PUSH OK: take.sh --src //p'; }
stamps() { "$PY_REAL" -c 'import time
for i in range(-1, 40): print(time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(time.time() + i)))'; }

ev -- "$PS" --dry-run --sha HEAD
expect_rc 0 "push_src --dry-run --sha HEAD, no environment"
expect_in "archive ${SHA:0:7}-" "the name is <shortsha>-<UTC>"
expect_in ": $NF files + ./COMMIT" "every file of the commit is in the archive"
expect_in "  $SHA" "./COMMIT line 1 is the full sha"
expect_in "ref: HEAD -> refs/heads/" "./COMMIT names the ref"
expect_in "--tunnel-through-iap '--zone=<RG_ISAAC_ZONE>' '--configuration=<RG_GCLOUD_CONFIG>' --quiet" "IAP, the zone and the configuration"
expect_in "mkdir -p ~/rg/src && cd ~/rg/src && if [ -e ${SHA:0:7}-" "the VM step refuses an existing name"
expect_in "DRY RUN OK" "the dry run says so"
expect_not_in " rm " "no deletion on the VM"
log_lacks "gcloud" "the dry run sends nothing"
[ -z "$(ls -A "$T/tmp")" ] && ok "the local temporary directory is removed" || bad "left behind" "$(ls -A "$T/tmp")"
ev -- "$PS" --dry-run --sha v-test
expect_rc 0 "push_src --dry-run --sha of a tag"
expect_in "  $SHA1" "the tag's commit"
expect_in "tags: v-test" "./COMMIT lists the tag"

ev $VMENV -- "$PS" --yes --sha HEAD
expect_rc 0 "push_src --yes --sha HEAD (the VM side runs for real on the fake VM)"
NAME=$(name_of)
[ -n "$NAME" ] && ok "it prints the name for take.sh --src ($NAME)" || bad "no name printed" "$OUT"
log_has "$(tab gcloud compute ssh fake-vm --tunnel-through-iap --zone=fake-zone --configuration=fake-config --quiet "--command=mkdir -p ~/rg/src")" "step 1 over IAP"
log_has "$(tab "fake-vm:~/rg/src/$NAME.tgz" --tunnel-through-iap --zone=fake-zone --configuration=fake-config --quiet)" "step 2: the scp to ~/rg/src/<name>.tgz"
expect_in "vm: READY $SRCS/$NAME" "step 3 checked the sha256 on the VM and extracted the archive"
[ -f "$SRCS/$NAME.tgz" ] && [ "$(head -n 1 "$SRCS/$NAME/COMMIT" 2>/dev/null)" = "$SHA" ] \
  && [ "$(cat "$SRCS/$NAME/README.md")" = two ] && [ -x "$SRCS/$NAME/tools/run.sh" ] \
  && ok "the VM holds the commit's tree, ./COMMIT and the executable bit" || bad "the tree on the VM" "$(ls -lR "$SRCS")"
for s in $(stamps); do mkdir -p "$SRCS/${SHA:0:7}-$s"; done
ev $VMENV -- "$PS" --yes --sha HEAD
expect_rc 9 "a name that exists on the VM is refused (exit 9)"
log_lacks "$(tab compute scp)" "nothing copied then"
for s in $(stamps); do rmdir "$SRCS/${SHA:0:7}-$s" 2>/dev/null; done
sleep 1                                              # a name of its own (the UTC second)
ev $VMENV FAKE_MODE=corrupt -- "$PS" --yes --sha HEAD
expect_rc 1 "an archive changed on its way to the VM fails step 3 (exit 1)"
expect_in "FAILED: step 3/3" "step 3 names it"
BADNAME=$(printf '%s\n' "$OUT" | sed -n 's/.*VM: step 2\/3: copy \(.*\)\.tgz$/\1/p')
[ -n "$BADNAME" ] && [ -d "$SRCS/$BADNAME" ] && [ -z "$(ls -A "$SRCS/$BADNAME")" ] \
  && ok "nothing was extracted from it" || bad "the directory of the changed archive" "$(ls -lR "$SRCS")"
ev $VMENV FAKE_MODE=sshfail -- "$PS" --yes --sha HEAD
expect_rc 1 "a failing ssh fails the push (exit 1)"
ev -- "$PS" --yes --sha HEAD
expect_rc 2 "--yes refuses without the VM environment"
log_lacks "gcloud" "nothing is called then"
ev $VMENV CLOUDSDK_AUTH_IMPERSONATE_SERVICE_ACCOUNT=sa@example.invalid -- "$PS" --yes --sha HEAD
expect_rc 2 "an exported CLOUDSDK_AUTH_IMPERSONATE_SERVICE_ACCOUNT is refused"
log_lacks "gcloud" "nothing is called then"
mv "$TH/.ssh" "$TH/.ssh.away"
ev $VMENV -- "$PS" --yes --sha HEAD
expect_rc 2 "--yes refuses without the SSH key (gcloud would make one with an empty passphrase)"
expect_in "google_compute_engine" "the refusal names the key"
log_lacks "gcloud" "nothing is called then"
ev -- "$PS" --dry-run --sha HEAD
expect_rc 0 "the dry run works without the key"
expect_in "NOTE: " "and notes that --yes needs it"
mv "$TH/.ssh.away" "$TH/.ssh"

# --dev: tracked files as in the working tree, untracked ones only under sim/isaac, ignored ones never
printf 'three\n' > "$R/README.md"
rm "$R/tools/gone.txt"
printf 'print(1)\n' > "$R/sim/isaac/new_tool.py"
printf '{}\n' > "$R/sim/isaac/bench_x.json"
mkdir -p "$R/other"; printf 'x\n' > "$R/other/untracked.txt"
ev -- "$PS" --dry-run --dev
expect_rc 0 "push_src --dry-run --dev"
expect_in "  $SHA-DIRTY" "./COMMIT line 1 is <sha>-DIRTY"
expect_in "archive ${SHA:0:7}-dirty-" "the name is <shortsha>-dirty-<UTC>"
expect_in ": $NF files + ./COMMIT" "tracked files that exist plus the untracked sim/isaac file"
ev $VMENV -- "$PS" --yes --dev
expect_rc 0 "push_src --yes --dev (the VM side runs for real)"
X2=$SRCS/$(name_of)
[ "$(cat "$X2/README.md" 2>/dev/null)" = three ] && ok "--dev sends the uncommitted change" || bad "README.md in the --dev tree" "$(ls -R "$X2")"
[ -f "$X2/sim/isaac/new_tool.py" ] && ok "--dev sends untracked files under sim/isaac" || bad "new_tool.py missing"
[ ! -e "$X2/sim/isaac/bench_x.json" ] && ok "--dev never sends ignored files" || bad "bench_x.json was sent"
[ ! -e "$X2/other/untracked.txt" ] && ok "--dev sends no untracked file outside sim/isaac" || bad "other/untracked.txt was sent"
[ ! -e "$X2/tools/gone.txt" ] && ok "--dev leaves out a deleted tracked file" || bad "tools/gone.txt was sent"
[ "$(head -n 1 "$X2/COMMIT" 2>/dev/null)" = "$SHA-DIRTY" ] && ok "the --dev tree's ./COMMIT" || bad "COMMIT of --dev"
ln -s README.md "$R/sim/isaac/link.md"
ev -- "$PS" --dry-run --dev
expect_rc 1 "--dev refuses a symlink"
rm "$R/sim/isaac/link.md"

# --inputs
mkdir -p "$T/in/sub"
printf 'a\n' > "$T/in/sim5_none.csv"; printf 'b\n' > "$T/in/kill9.csv"; printf 'c\n' > "$T/in/sub/skip.csv"
SA=$( (sha256sum "$T/in/sim5_none.csv" 2>/dev/null || shasum -a 256 "$T/in/sim5_none.csv") | cut -d' ' -f1)
ev -- "$PS" --dry-run --inputs "$T/in" --name set1
expect_rc 0 "push_src --dry-run --inputs"
expect_in "  $SA  sim5_none.csv" "the sha256 of every input is printed"
expect_in "sha256sum -c --strict -" "the VM checks every sha256"
expect_in "mkdir -p ~/rg/in && cd ~/rg/in && if [ -e set1 ]" "the VM step refuses an existing name"
expect_not_in "skip.csv" "files in subdirectories are not sent"
ev $VMENV -- "$PS" --yes --inputs "$T/in" --name set1
expect_rc 0 "push_src --yes --inputs (the VM side runs for real)"
[ "$(cat "$VMH/rg/in/set1/sim5_none.csv" 2>/dev/null)" = a ] && [ -f "$VMH/rg/in/set1/kill9.csv" ] \
  && [ ! -e "$VMH/rg/in/set1/skip.csv" ] && ok "both inputs, and nothing else, are in ~/rg/in/set1" || bad "inputs on the VM" "$(ls -lR "$VMH/rg/in")"
expect_in "sim5_none.csv: OK" "sha256sum -c ran on the VM"
log_has "$(tab "fake-vm:~/rg/in/set1/" --tunnel-through-iap)" "the inputs go to ~/rg/in/set1/"
ev $VMENV -- "$PS" --yes --inputs "$T/in" --name set1
expect_rc 9 "an input set name that exists on the VM is refused (exit 9)"
log_lacks "$(tab compute scp)" "nothing copied then"
ev $VMENV FAKE_MODE=corrupt -- "$PS" --yes --inputs "$T/in" --name set2
expect_rc 1 "inputs changed on their way to the VM fail the sha256 check (exit 1)"
expect_in "FAILED" "it says so"
printf 'd\n' > "$T/in/bad name.csv"
ev -- "$PS" --dry-run --inputs "$T/in" --name set1
expect_rc 2 "an input file name with a space is refused"
rm "$T/in/bad name.csv"
mkdir -p "$T/empty" "$T/in:colon"; printf 'e\n' > "$T/in:colon/e.csv"
for args in "--dry-run --inputs $T/in --name .." "--dry-run --inputs $T/in --name a/b" "--dry-run --inputs $T/empty --name e" \
            "--dry-run --inputs $T/in" "--dry-run --sha HEAD --name x" "--dry-run --sha HEAD --dev" "--sha HEAD" \
            "--dry-run --sha no-such-ref" "--dry-run --bogus" "--dry-run --inputs $T/in:colon --name c"; do
  ev -- "$PS" $args
  expect_rc 2 "push_src usage error: $args"
done

# ================================================================ fetch.sh (the real tree's copy; nothing is written there)
F=$VM/fetch.sh
TK=$VMH/rg/out/takes
ID=20261205T101500Z_l1_done; ID_FIFO=20261205T101600Z_l0_live; ID_PROC=20261205T101700Z_smoke_g1
ID_NONE=20261205T101800Z_l1_nosuch
mkdir -p "$TK/$ID" "$TK/$ID_FIFO" "$TK/$ID_PROC/batch01"
printf 'video\n' > "$TK/$ID/live.mp4"; printf '{"exit_code": 0}\n' > "$TK/$ID/meta.json"
mkfifo "$TK/$ID_FIFO/live.fifo"
printf '{"exit_code": null}\n' > "$TK/$ID_PROC/meta.json"; echo 77 > "$TK/$ID_PROC/tool.pid"
cat > "$PROCS" <<EOF
4242 docker exec -w /isaac-sim isaac-sim ./python.sh /work/s1/sim/isaac/smoke_g1.py --outdir /out/takes/$ID_PROC --renderer RaytracedLighting
4343 tail -f /home/u/rg/out/takes/${ID}_other/status.log
EOF
ev -- "$F" --dry-run "$ID"
expect_rc 0 "fetch --dry-run, no optional argument, no environment"
expect_in "mkdir -p $TH/rg_demo/isaac" "the default destination ~/rg_demo/isaac"
expect_in "gcloud compute scp --recurse '<RG_ISAAC_VM>:~/rg/out/takes/$ID' $TH/rg_demo/isaac/ --tunnel-through-iap '--zone=<RG_ISAAC_ZONE>' '--configuration=<RG_GCLOUD_CONFIG>' --quiet" "the scp of the take directory over IAP"
expect_in 'find "$t" -type p' "the check on the VM looks for take.sh's FIFO"
expect_in 'pgrep -af -- "/out/takes/$t' "and for a process that names the take directory"
log_lacks "gcloud" "the dry run calls no gcloud"
[ ! -e "$TH/rg_demo" ] && ok "the dry run creates nothing" || bad "the dry run created $TH/rg_demo"
ev -- "$F" --dry-run --list
expect_rc 0 "fetch --dry-run --list"
expect_in "'--command=ls -1 ~/rg/out/takes'" "the listing command"
ev $VMENV -- "$F" --yes --dest "$T/dest" "$ID"
expect_rc 0 "fetch --yes of a finished take (the check runs for real on the fake VM)"
[ "$(cat "$T/dest/$ID/live.mp4" 2>/dev/null)" = video ] && [ -f "$T/dest/$ID/meta.json" ] && ok "the take directory arrived" || bad "nothing arrived" "$(cat "$LOG")"
expect_not_in "RUNNING" "a process that names another take (same prefix) does not count"
log_has "$(tab gcloud compute scp --recurse "fake-vm:~/rg/out/takes/$ID" "$T/dest/" --tunnel-through-iap --zone=fake-zone --configuration=fake-config --quiet)" "scp --recurse over IAP with the configuration"
ev $VMENV -- "$F" --yes --dest "$T/dest" "$ID"
expect_rc 9 "an existing destination is refused (exit 9)"
log_lacks "gcloud" "nothing is called then"
ev $VMENV -- "$F" --yes --dest "$T/dest2" "$ID_FIFO"
expect_rc 1 "a take that still holds take.sh's FIFO is refused"
expect_in "RUNNING $ID_FIFO" "the VM names it"
log_lacks "$(tab compute scp)" "nothing copied then"
[ ! -e "$T/dest2" ] && ok "and no destination was made" || bad "$T/dest2 was made"
ev $VMENV -- "$F" --yes --dest "$T/dest3" "$ID_PROC"
expect_rc 1 "a take without a FIFO whose tool still runs (smoke, --no-video) is refused"
expect_in "vm: 4242 docker exec" "the process that names it is shown"
expect_in "RUNNING $ID_PROC" "the VM names the take"
log_lacks "$(tab compute scp)" "nothing copied then"
ev $VMENV -- "$F" --yes --dest "$T/dest4" "$ID_NONE"
expect_rc 1 "a take missing on the VM is refused"
expect_in "MISSING $ID_NONE" "the VM names it"
ev $VMENV -- "$F" --yes --dest "$T/dest5" "$ID_PROC" "$ID"
expect_rc 1 "one running take stops the whole fetch"
log_lacks "$(tab compute scp)" "nothing copied then"
mv "$TK" "$TK.away"
ev $VMENV -- "$F" --yes --dest "$T/dest6" "$ID"
expect_rc 1 "a VM without ~/rg/out/takes fails the check"
expect_in "the check on the VM failed (exit 3" "the check's exit code is shown"
mv "$TK.away" "$TK"
ev $VMENV FAKE_MODE=scpfail -- "$F" --yes --dest "$T/dest7" "$ID"
expect_rc 1 "a failed copy fails"
ev $VMENV FAKE_MODE=sshfail -- "$F" --yes --dest "$T/dest8" "$ID"
expect_rc 1 "a failed check (ssh) fails, nothing copied"
ev $VMENV -- "$F" --yes --list
expect_rc 0 "fetch --yes --list"
expect_in "$ID_PROC" "the listing is shown (ls on the VM)"
ev $VMENV CLOUDSDK_CORE_ACCOUNT=other@example.invalid -- "$F" --yes --dest "$T/dest9" "$ID"
expect_rc 2 "an exported CLOUDSDK_CORE_ACCOUNT is refused"
log_lacks "gcloud" "nothing is called then"
mv "$TH/.ssh" "$TH/.ssh.away"
ev $VMENV -- "$F" --yes --dest "$T/dest9" "$ID"
expect_rc 2 "fetch --yes refuses without the SSH key"
log_lacks "gcloud" "nothing is called then"
mv "$TH/.ssh.away" "$TH/.ssh"
for dest in "$ROOT/results/isaac" "$ROOT/sim/isaac/takes" "$ROOT" "$T/a:b"; do
  ev -- "$F" --dry-run --dest "$dest" "$ID"
  expect_rc 2 "--dest $dest is refused (inside this repository, or a ':')"
done
for args in "" "--dry-run" "--dry-run bad_id" "--dry-run $ID $ID" "--dry-run --list $ID" "--yes $ID" "--dry-run --bogus $ID"; do
  ev -- "$F" $args
  expect_rc 2 "fetch usage error: $args"
done

# ================================================================ over every case above: the boundaries
OUT=$(cat "$ALL")
expect_not_in "UNEXPECTED" "no script made a call the fakes do not expect (no config, create, delete, resize, stop ...)"
NG=$(grep -c '^gcloud' "$ALL")
[ "$NG" -ge 20 ] && ok "the cases made $NG gcloud calls" || bad "only $NG gcloud calls"
BAD=$(awk -F'\t' '$1 == "gcloud" {
    kind = ($2 == "compute" && ($3 == "ssh" || $3 == "scp" || ($3 == "instances" && ($4 == "start" || $4 == "describe"))))
    c = 0; z = 0; q = 0; iap = 0
    for (i = 2; i <= NF; i++) {
      if ($i == "--configuration=fake-config") c = 1
      if ($i == "--zone=fake-zone") z = 1
      if ($i == "--quiet") q = 1
      if ($i == "--tunnel-through-iap") iap = 1
    }
    if (!kind || !c || !z || !q || ($3 != "instances" && !iap)) print
  }' "$ALL")
[ -z "$BAD" ] && ok "every gcloud call is an allowed one and carries --configuration, --zone and --quiet (ssh, scp: IAP)" \
  || bad "gcloud calls outside the boundary" "$BAD"
BAD=$(awk -F'\t' '$1 == "sudo" && !(($2 == "env" && $3 == "DEBIAN_FRONTEND=noninteractive" && $4 == "apt-get") ||
    $2 ~ /^(install|curl|chmod|tee|gpg|nvidia-ctk|systemctl|usermod|sysctl|setfacl)$/ || ($2 == "docker" && $3 == "run"))' "$ALL")
[ -z "$BAD" ] && ok "every sudo command is one bootstrap documents (no rm, nothing else)" || bad "other sudo commands" "$BAD"

echo "1..$N"
if [ "$FAILS" -ne 0 ]; then echo "FAILED: $FAILS of $N"; exit 1; fi
echo "PASS: $N checks"
exit 0
