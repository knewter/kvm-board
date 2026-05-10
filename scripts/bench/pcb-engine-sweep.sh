#!/usr/bin/env bash
# Multi-seed parallel sweep harness for the pcb-engine kvm Phase 4 smoke test.
#
# Forks N independent test runs in parallel, each pinned to a subset of CPU
# cores and given a different `Knobs` configuration via `PCB_ENGINE_*` env
# vars. Outputs the final coverage / route counts for each variant.
#
# Why: a single bench run keeps one core busy for ~3h and leaves the other
# 31 idle. With the sweep, you get N tuning data points per ~3h wall.
#
# Usage:
#   scripts/bench/pcb-engine-sweep.sh                 # default sweep (4 variants × 8 cores each)
#   scripts/bench/pcb-engine-sweep.sh kvm_padstack    # custom run-tag prefix
#
# Edit the `VARIANTS` array below to change the swept knob space.

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
TAG="${1:-sweep}"
TS="$(date +%Y%m%d-%H%M%S)"
OUT_DIR="/tmp/kvm-bench/${TAG}-${TS}"
mkdir -p "$OUT_DIR"

# Resolve a working kicad-cli for Phase 4 DRC. The system kicad-cli on Manjaro
# is built against protobuf 33 but the repo ships protobuf 34, so it can't load
# its own libs. The nix flake's #kicad shell provides a self-contained 10.0.1
# kicad-cli with all libs patchelf'd to nix-store paths — works standalone.
echo "Resolving nix kicad-cli (for Phase 4 DRC)..."
NIX_KICAD_CLI="$(nix develop "$ROOT#kicad" --command which kicad-cli 2>/dev/null || true)"
if [[ -n "$NIX_KICAD_CLI" && -x "$NIX_KICAD_CLI" ]]; then
    echo "  kicad-cli: $NIX_KICAD_CLI"
    export KICAD_CLI_CMD="$NIX_KICAD_CLI"
else
    echo "  WARNING: nix kicad-cli not available — Phase 4 will fall back to internal-state hints (Layer A)"
fi

# Total cores; rayon's per-process pool is sized so N variants don't exceed it.
TOTAL_CORES="$(nproc)"
NUM_VARIANTS=4
PER_VARIANT_CORES=$(( TOTAL_CORES / NUM_VARIANTS ))
if [[ "$PER_VARIANT_CORES" -lt 1 ]]; then PER_VARIANT_CORES=1; fi

# Variant matrix: label / env-var assignments. Each entry runs as one bench.
# Format: "label|VAR1=val1 VAR2=val2 ..."
VARIANTS=(
    "via5_r4|PCB_ENGINE_VIA_COST=5 PCB_ENGINE_MAX_ROUTER_ROUNDS=4"
    "via8_r4|PCB_ENGINE_VIA_COST=8 PCB_ENGINE_MAX_ROUTER_ROUNDS=4"
    "via12_r4|PCB_ENGINE_VIA_COST=12 PCB_ENGINE_MAX_ROUTER_ROUNDS=4"
    "via20_r4|PCB_ENGINE_VIA_COST=20 PCB_ENGINE_MAX_ROUTER_ROUNDS=4"
)

echo "=== pcb-engine multi-variant sweep ==="
echo "  cores total   : $TOTAL_CORES"
echo "  variants      : $NUM_VARIANTS"
echo "  cores/variant : $PER_VARIANT_CORES"
echo "  output dir    : $OUT_DIR"
echo

cd "$ROOT"
echo "Building kvm_smoke_test (release)..."
cargo build --release --tests -p pcb-detailed-router 2>&1 | tail -3

# Pre-resolve the test binary so the parallel jobs don't all racy-rebuild it.
TEST_BIN="$(find "$ROOT/target/release/deps" -name 'kvm_smoke_test-*' -executable -type f -printf '%T@ %p\n' \
    | sort -nr | head -1 | awk '{print $2}')"
if [[ ! -x "$TEST_BIN" ]]; then
    echo "ERROR: could not locate kvm_smoke_test binary under target/release/deps"
    exit 1
fi
echo "test binary: $TEST_BIN"
echo

PIDS=()
LABELS=()
for i in "${!VARIANTS[@]}"; do
    entry="${VARIANTS[$i]}"
    label="${entry%%|*}"
    env_assigns="${entry#*|}"

    # Pin to a contiguous core block. variant i gets cores [i*PER, (i+1)*PER).
    start=$(( i * PER_VARIANT_CORES ))
    end=$(( start + PER_VARIANT_CORES - 1 ))
    cpu_list="${start}-${end}"

    log_file="$OUT_DIR/${label}.log"
    LABELS+=("$label")
    echo "[$label] cores=$cpu_list  env=$env_assigns  log=$log_file"

    # Each variant gets RAYON_NUM_THREADS bounded so the round-0 parallel
    # variant search inside Phase 4 doesn't oversubscribe.
    # KICAD_CLI_CMD inherits from outer env (resolved nix kicad-cli above).
    (
        # shellcheck disable=SC2086
        env $env_assigns RAYON_NUM_THREADS="$PER_VARIANT_CORES" \
            ${KICAD_CLI_CMD:+KICAD_CLI_CMD="$KICAD_CLI_CMD"} \
            taskset -c "$cpu_list" \
            "$TEST_BIN" --ignored --nocapture phase4_kvm_smoke \
            > "$log_file" 2>&1
    ) &
    PIDS+=("$!")
done

echo
echo "All variants launched (PIDs: ${PIDS[*]}). Waiting..."

# Wait for all and capture exit codes.
EXIT_CODES=()
for pid in "${PIDS[@]}"; do
    if wait "$pid"; then EXIT_CODES+=("0"); else EXIT_CODES+=("$?"); fi
done

echo
echo "=== Sweep summary ==="
printf "%-12s %-6s %-10s %-8s %-8s %-8s\n" "VARIANT" "EXIT" "COVERAGE" "ROUTES" "VIAS" "FAILED"
for i in "${!LABELS[@]}"; do
    label="${LABELS[$i]}"
    exit_code="${EXIT_CODES[$i]}"
    log="$OUT_DIR/${label}.log"

    coverage="$(grep -oE 'coverage [0-9]+\.[0-9]+%' "$log" 2>/dev/null | tail -1 | awk '{print $2}')"
    coverage="${coverage:--}"
    last_round="$(grep -E 'phase4: round.*->' "$log" 2>/dev/null | tail -1)"
    routes="$(echo "$last_round"  | grep -oE '[0-9]+ routes' | awk '{print $1}')"
    vias="$(echo "$last_round"    | grep -oE '[0-9]+ vias'   | awk '{print $1}')"
    failed="$(echo "$last_round"  | grep -oE '[0-9]+ failed' | awk '{print $1}')"

    printf "%-12s %-6s %-10s %-8s %-8s %-8s\n" \
        "$label" "$exit_code" "${coverage:--}" "${routes:--}" "${vias:--}" "${failed:--}"
done
echo
echo "Logs: $OUT_DIR/*.log"
