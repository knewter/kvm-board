#!/bin/bash
#
# Install KVMD and dependencies into a Milk-V Duo S Buildroot SDK.
#
# Usage: ./install.sh /path/to/duo-buildroot-sdk-v2
#
set -euo pipefail

SDK_DIR="${1:?Usage: $0 /path/to/duo-buildroot-sdk-v2}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
KVM_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

echo "Installing KVM Board files into SDK: $SDK_DIR"

# ── Overlay files (init scripts, config) ──
echo "Copying overlay..."
cp -rv "$SCRIPT_DIR/overlay/"* "$SDK_DIR/buildroot-overlay/"

# ── KVMD daemon ──
KVMD_DEST="$SDK_DIR/buildroot-overlay/opt/kvmd"
mkdir -p "$KVMD_DEST/lib" "$KVMD_DEST/web/static"

echo "Copying KVMD..."
cp "$KVM_ROOT/software/kvmd/run.py"           "$KVMD_DEST/"
cp "$KVM_ROOT/software/kvmd/kvmd/"*.py         "$KVMD_DEST/lib/"
cp "$KVM_ROOT/software/sim/protocol.py"        "$KVMD_DEST/lib/"
cp -r "$KVM_ROOT/software/kvmd/web/"*          "$KVMD_DEST/web/"

# ── Device tree overlay ──
echo "Copying device tree..."
cp "$SCRIPT_DIR/dts/"*.dtsi "$SDK_DIR/device/milkv-duos/" 2>/dev/null || true

# ── Make init scripts executable ──
chmod +x "$SDK_DIR/buildroot-overlay/etc/init.d/"*

echo ""
echo "Done. Now build the image:"
echo "  cd $SDK_DIR"
echo "  ./build.sh milkv-duos-sd"
