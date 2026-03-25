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

# ── Overlay files (init scripts, config, pinmux) ──
echo "Copying overlay..."
cp -rv "$SCRIPT_DIR/overlay/"* "$SDK_DIR/buildroot-overlay/"

# ── KVMD daemon ──
KVMD_DEST="$SDK_DIR/buildroot-overlay/opt/kvmd"
mkdir -p "$KVMD_DEST/lib" "$KVMD_DEST/web"

echo "Copying KVMD..."
cp "$KVM_ROOT/software/kvmd/run.py"           "$KVMD_DEST/"
cp "$KVM_ROOT/software/kvmd/kvmd/"*.py         "$KVMD_DEST/lib/"
cp "$KVM_ROOT/software/sim/protocol.py"        "$KVMD_DEST/lib/"

# Copy Astro-built web UI if available, otherwise legacy
if [ -d "$KVM_ROOT/software/kvmd/web/dist" ]; then
    echo "Copying Astro web UI (dist/)..."
    cp -r "$KVM_ROOT/software/kvmd/web/dist/"* "$KVMD_DEST/web/"
else
    echo "No Astro dist/ found, copying raw web files..."
    cp -r "$KVM_ROOT/software/kvmd/web/"* "$KVMD_DEST/web/"
fi

# ── Device tree overlay ──
echo "Copying device tree..."
cp "$SCRIPT_DIR/dts/"*.dtsi "$SDK_DIR/device/milkv-duos/" 2>/dev/null || true

# ── Make init scripts executable ──
chmod +x "$SDK_DIR/buildroot-overlay/etc/init.d/"*

# ── Apply Buildroot config fragment ──
echo ""
echo "Config fragment available at:"
echo "  $SCRIPT_DIR/configs/kvmd_defconfig_fragment"
echo ""
echo "To apply: after running './build.sh milkv-duos-musl-riscv64-sd' once,"
echo "then merge the fragment into the defconfig and rebuild."
echo ""
echo "Done. Now build the image:"
echo "  cd $SDK_DIR"
echo "  ./build.sh milkv-duos-musl-riscv64-sd"
echo ""
echo "Or with Docker:"
echo "  docker run --privileged -itd --name duodocker \\"
echo "    -v \"\$(pwd)\":/home/work milkvtech/milkv-duo:latest /bin/bash"
echo "  docker exec -it duodocker /bin/bash -c \\"
echo "    \"cd /home/work && export FORCE_UNSAFE_CONFIGURE=1 && ./build.sh milkv-duos-musl-riscv64-sd\""
