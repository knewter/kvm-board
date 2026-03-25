#!/usr/bin/env bash
set -euo pipefail
TOOLS_DIR="$(dirname "$0")/../../.tools/KiCadRoutingTools"
if [[ -d "$TOOLS_DIR" ]]; then
    echo "KiCadRoutingTools already installed at $TOOLS_DIR"
    exit 0
fi
echo "Cloning KiCadRoutingTools..."
git clone https://github.com/drandyhaas/KiCadRoutingTools.git "$TOOLS_DIR"
echo "Building Rust accelerator..."
cd "$TOOLS_DIR" && cargo build --release 2>/dev/null || echo "Rust build optional — Python fallback available"
echo "Installed to $TOOLS_DIR"
