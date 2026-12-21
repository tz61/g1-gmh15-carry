#!/usr/bin/env bash
# Build pl2303.ko for the USB-RS485 adapter; the G1 kernel (5.15.148-tegra) comes without it. No sudo.
# pl2303.c and pl2303.h are unmodified from Linux 5.15.148 (GPL-2.0).
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
[ -f pl2303.c ] && [ -f pl2303.h ] || { echo "pl2303.c / pl2303.h missing" >&2; exit 1; }
rm -rf build && mkdir build && cp Makefile pl2303.c pl2303.h build/
make -C "/lib/modules/$(uname -r)/build" M="$PWD/build" modules
cp build/pl2303.ko . && modinfo ./pl2303.ko | grep -E "^(vermagic|depends)"
