#!/bin/bash
# Runs ON THE BUILD VM. Copy a binary to the QNX QEMU target and run it.
# Usage: qnx_target.sh <local-binary> [args...]
# Target credentials: the Quick Start Target Image's documented default test
# account (see QNX docs "Additional QEMU specifications"). Override via env.
set -euo pipefail
QNX_IP="${QNX_IP:-192.168.122.146}"
QNX_USER="${QNX_USER:-qnxuser}"
QNX_PASS="${QNX_PASS:-qnxuser}"
QNX_SUDO="${QNX_SUDO:-1}"   # real-time priorities need privileges on the target
bin="$1"; shift
opts=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR)
sshpass -p "$QNX_PASS" scp "${opts[@]}" "$bin" "$QNX_USER@$QNX_IP:/tmp/$(basename "$bin")"
run="/tmp/$(basename "$bin") $*"
[ "$QNX_SUDO" = 1 ] && run="echo '$QNX_PASS' | sudo -S -p '' $run"
sshpass -p "$QNX_PASS" ssh "${opts[@]}" "$QNX_USER@$QNX_IP" "chmod +x /tmp/$(basename "$bin") && $run"
