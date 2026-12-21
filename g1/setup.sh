#!/usr/bin/env bash
# Run on the G1: ./setup.sh ["SDK for Ubuntu22.04 aarch64.zip"]
# Unpacks the PaXini SDK into ~/gmh15 (no system install), builds the arm controller and the recorder with ~/unitree_sdk2,
# and installs the driver for the RS485 adapter.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
sdk="${GMH15_HOME:-$HOME/gmh15}"

if [ ! -d "$sdk/pylib/pxdex" ]; then
  [ -f "${1:-}" ] || { echo "SDK not found in $sdk. Give the path of \"SDK for Ubuntu22.04 aarch64.zip\"" >&2; exit 1; }
  tmp="$(mktemp -d)"; trap 'rm -rf "$tmp"' EXIT
  python3 -m zipfile -e "$1" "$tmp"
  mkdir -p "$sdk/sdk_root" "$sdk/deps"
  dpkg-deb -x "$tmp"/DexHandSDK/DexHandSDK-*.deb "$sdk/sdk_root"
  cp -P deps/*.so* "$sdk/deps/"
  python3 -m pip install -q --no-deps --no-index --target "$sdk/pylib" "$tmp"/DexHandSDK/pxdex-*.whl
fi
LD_LIBRARY_PATH="$sdk/sdk_root/usr/lib:$sdk/deps" PYTHONPATH="$sdk/pylib" python3 -c "from pxdex.dh15 import DexH15Control"
echo "SDK ok: $sdk"

u="${UNITREE_SDK2:-$HOME/unitree_sdk2}"
mkdir -p build
for p in armd robot_log; do
  g++ -std=c++17 -O2 $p.cpp -o build/$p.new -I"$u/include" -I"$u/thirdparty/include" -I"$u/thirdparty/include/ddscxx" \
    -L"$u/lib/aarch64" -L"$u/thirdparty/lib/aarch64" -lunitree_sdk2 -lddsc -lddscxx -lpthread -lrt -Wl,-rpath,"$u/thirdparty/lib/aarch64"
  mv build/$p.new build/$p           # a running one is not disturbed
done
echo "arm controller and robot recorder built"

if modinfo pl2303 >/dev/null 2>&1; then
  echo "pl2303 driver ok"
else
  driver/build.sh
  sudo driver/install.sh
fi
