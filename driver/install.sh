#!/usr/bin/env bash
# sudo ./install.sh          install and load pl2303 (loads by itself after a reboot)
# sudo ./install.sh remove   uninstall
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
[ "$(id -u)" = 0 ] || { echo "run with sudo" >&2; exit 1; }
dst="/lib/modules/$(uname -r)/updates/pl2303.ko"
if [ "${1:-}" = remove ]; then
  modprobe -r pl2303 || true
  rm -f "$dst"; depmod; echo "removed"; exit 0
fi
[ "$(modinfo -F vermagic ./pl2303.ko | cut -d' ' -f1)" = "$(uname -r)" ] || { echo "pl2303.ko does not match this kernel, run ./build.sh first" >&2; exit 1; }
install -D -m 644 pl2303.ko "$dst"
depmod
modprobe pl2303
sleep 1
ls -l /dev/ttyUSB*
