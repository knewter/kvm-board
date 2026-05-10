#!/usr/bin/env bash
# Single-shot pcb-engine kvm Phase 4 smoke benchmark with nix-hosted kicad-cli.
#
# The system kicad-cli on Manjaro is built against protobuf 33 but the distro
# ships protobuf 34, so it can't load its own libs and Phase 4's DRC-driven
# hint loop (Layer B) silently degrades to internal-state hints only (Layer A).
# This wrapper resolves the nix flake's kicad-cli (self-contained, patchelf'd)
# and runs the bench with KICAD_CLI_CMD pointed at it.
#
# Usage:
#   scripts/bench/pcb-engine-bench.sh                    # default knobs
#   PCB_ENGINE_VIA_COST=12 scripts/bench/pcb-engine-bench.sh
#
# Honors the same PCB_ENGINE_* knob env vars the sweep harness uses.

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
TS="$(date +%Y%m%d-%H%M%S)"
LOG="${1:-/tmp/kvm-bench/bench-${TS}.log}"
mkdir -p "$(dirname "$LOG")"

echo "Resolving nix kicad-cli..."
NIX_KICAD_CLI="$(nix develop "$ROOT#kicad" --command which kicad-cli 2>/dev/null || true)"
if [[ -z "$NIX_KICAD_CLI" || ! -x "$NIX_KICAD_CLI" ]]; then
    echo "ERROR: nix kicad-cli not available. Phase 4 Layer B needs working DRC."
    echo "       Try: nix develop $ROOT#kicad --command which kicad-cli"
    exit 1
fi
echo "  kicad-cli: $NIX_KICAD_CLI"

cd "$ROOT"
echo "Building kvm_smoke_test (release)..."
cargo build --release --tests -p pcb-detailed-router 2>&1 | tail -3
echo

echo "Running Phase 4 kvm smoke (log: $LOG)"
echo "Knob overrides:"
env | grep -E '^PCB_ENGINE_' | sed 's/^/  /' || echo "  (none)"
echo

KICAD_CLI_CMD="$NIX_KICAD_CLI" \
    cargo test -p pcb-detailed-router --test kvm_smoke_test --release \
    -- --ignored --nocapture phase4_kvm_smoke \
    2>&1 | tee "$LOG"
