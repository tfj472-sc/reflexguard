#!/bin/bash
# Runs ON THE BUILD VM. Boots the QNX 8.0 Quick Start Target Image in QEMU with a GUI on display
# :1 (6 vCPUs, 8 GB): output/ifs.bin and output/disk-qemu.vmdk of the image's qemu folder, which
# is QSTI_DIR (default ~/qnx800/images/qemu/qemu). Display, network bridge and MAC address are our
# build VM's: adapt them before you use it. QEMU's output goes to /tmp/qemu-gui.log.
# Usage: [QSTI_DIR=<the image's qemu folder>] tools/run-qnx-gui.sh
cd "${QSTI_DIR:-$HOME/qnx800/images/qemu/qemu}" || exit 1
DISPLAY=:1 nohup setsid qemu-system-x86_64 --enable-kvm \
  -drive file=output/disk-qemu.vmdk,if=ide,id=drv0 \
  -netdev bridge,br=virbr0,id=net0 -device virtio-net-pci,netdev=net0,mac=52:54:00:cf:bf:ed \
  -pidfile output/qemu.pid -kernel output/ifs.bin -serial file:output/qemu.out \
  -object rng-random,filename=/dev/urandom,id=rng0 -device virtio-rng-pci,rng=rng0 \
  -vga none -display sdl,gl=on -smp 6 -m 8G --cpu host,host-phys-bits-limit=39 \
  -device virtio-vga-gl > /tmp/qemu-gui.log 2>&1 < /dev/null &
