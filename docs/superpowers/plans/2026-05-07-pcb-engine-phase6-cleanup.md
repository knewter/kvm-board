# PCB Engine — Phase 6 (Cleanup) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development. **High-blast-radius phase** — must be executed only with the user's explicit go-ahead and a verified Phase 4.5/Phase 5 win on kvm. Do not start without confirmation.

**Goal:** Make `pcb-engine` the default engine for `mise run pipeline:zero` and `mise run kicad:pipeline`. Delete the legacy `crates/placer` and `crates/pipeline` crates. Update `CLAUDE.md` to reflect the new architecture. Preserve `crates/router` (its algorithms power Phase 4 via the adapter; only the legacy entry-point binary may be deleted).

**Phase 5 baseline:** tag `pcb-engine-phase5` (commit `51a2cbc6`).

---

## Pre-flight gates (must all pass BEFORE starting Phase 6)

These are existence checks, not new work. Verify before deleting anything:

1. `mise run pcb-engine:phase4 42` produces a valid `.kicad_pcb` with kvm coverage ≥80% (Phase 4.5 baseline).
2. `mise run pcb-engine:phase5 42` shrinks the kvm board on at least one axis (Phase 5 gate passes).
3. `cargo test --workspace` is fully green.
4. `mise run pipeline:zero 42 1 2000` (legacy) succeeded recently and produced a kvm baseline JSON in `bench-results/`. This is the comparison baseline — record the legacy's `routes_failed`/`routes_ok`/`vias` for the commit message.
5. `pcb-engine` is at least feature-equivalent to legacy:
   - Routing achieves ≥ legacy's `routes_ok` count (i.e., not regressing on routability).
   - Output `.kicad_pcb` opens cleanly in KiCad.
   - DRC count is ≤ legacy's DRC count.

If any gate fails: do not proceed with Phase 6. Report and wait for guidance.

---

## Phase 6 Acceptance (exit gate)

- `crates/placer/` deleted from disk and from workspace `Cargo.toml`.
- `crates/pipeline/` deleted from disk and from workspace `Cargo.toml`.
- `mise.toml`:
  - `pipeline:zero` task points to `pcb-engine` (currently runs the legacy `pcb-pipeline` binary).
  - `kicad:pipeline` task points to `pcb-engine`.
  - Old `pcb-engine:phase{1,2,3,4,5}` tasks renamed or kept as aliases (preserve workflows).
- `CLAUDE.md` updated:
  - "Canonical pipeline" section points to `pcb-engine` instead of `crates/pipeline/src/bin/pipeline.rs`.
  - "Rust crates" list reflects the new layout.
  - "Anti-patterns" updated if any legacy-pipeline-specific anti-pattern is no longer relevant.
- Existing scripts under `scripts/kicad/` that depend on the legacy pipeline binary are either:
  - Updated to call the new pcb-engine binary, OR
  - Marked deprecated with a `# DEPRECATED: see pcb-engine` comment, OR
  - Deleted if redundant.
- `cargo build --workspace` clean.
- `cargo test --workspace` green.
- `mise run pipeline:zero 42 1 200` (now powered by pcb-engine) produces a valid `.kicad_pcb`.
- Legacy bench-results in `bench-results/` directory are NOT deleted (historical data).
- Tag: `pcb-engine-phase6`.

---

## Task 1: Audit dependencies on legacy crates

**Files:** read-only audit; no changes.

Before deleting, find every reference. Run these greps and record findings:

```bash
# Find every crate-level dep on legacy crates.
grep -rn "pcb-placer\|pcb-pipeline" Cargo.toml crates/*/Cargo.toml

# Find every script call.
grep -rn "pipeline:zero\|kicad:pipeline\|pcb-pipeline\|pcb-placer" mise.toml scripts/ docs/superpowers/

# Find tests that import legacy crates.
grep -rn "use pcb_pipeline\|use pcb_placer" crates/*/src crates/*/tests
```

Expected: legacy crate references should be confined to:
- workspace `Cargo.toml`'s `members` list
- `mise.toml` task definitions for `pipeline:zero`, `kicad:pipeline`
- `scripts/kicad/*.py` that invoke the legacy binary
- `CLAUDE.md` documentation

Document the audit results in a temp file (`/tmp/phase6-audit.md`) for reference. Do NOT modify anything yet.

Commit: none (read-only).

---

## Task 2: Reroute mise tasks to pcb-engine

**Files:**
- Modify: `mise.toml`

For each existing legacy mise task, replace the underlying binary call:

```toml
# Before:
[tasks."pipeline:zero"]
run = "cargo run --release -p pcb-pipeline --bin pipeline -- ..."

# After:
[tasks."pipeline:zero"]
description = "Run pcb-engine end-to-end on the kvm board (replaces legacy pcb-pipeline)"
run = """
SEED="${1:-42}"
RUN_ID="zero-$(date +%s)"
OUT_DIR="/tmp/kvm-bench/$RUN_ID"
mkdir -p "$OUT_DIR"
cargo run --release -p pcb-engine --bin pcb-engine -- \\
  --phase 5 \\
  --seed "$SEED" \\
  --design hardware/design/kehvm.toml \\
  --out "$OUT_DIR/board.kicad_pcb"
echo "Output: $OUT_DIR/board.kicad_pcb"
"""
```

The semantic change: `pipeline:zero` now runs the unified engine all the way through Phase 5 (placement → escape → global → detailed → shrink). If the user wants the equivalent of legacy's "place + route" without shrink, they use `mise run pcb-engine:phase4`.

Same for `kicad:pipeline` — point it to phase=5 (the canonical clean-output mode).

`pcb-engine:phase{1,2,3,4,5}` tasks are kept as-is for direct phase-by-phase invocation.

### Verification

- `mise run pipeline:zero 42 1 200` runs and produces a `.kicad_pcb`. (Note: the `1 200` args from legacy don't apply to pcb-engine; the new task ignores positional args after the seed.)
- `cargo test --workspace` green (no crate references the rerouted task).

Commit: "Reroute mise pipeline:zero and kicad:pipeline to pcb-engine".

---

## Task 3: Update scripts/kicad/* references

**Files:**
- Modify: any `scripts/kicad/*.py` that calls the legacy pipeline binary directly
- Modify: any docs/READMEs that reference the legacy pipeline path

Find references:

```bash
grep -rn "cargo run.*pcb-pipeline\|target.*pcb-pipeline\|pipeline.rs" scripts/ docs/
```

For each reference:
- If the script is essential and just needs an updated binary path → update.
- If the script is now obsolete → mark with `# DEPRECATED: replaced by pcb-engine` comment at top.
- If unsure → mark deprecated and let the user decide later.

Commit: "Update scripts and docs to reference pcb-engine".

---

## Task 4: Remove legacy crates from workspace

**Files:**
- Modify: workspace `Cargo.toml` (remove `crates/placer`, `crates/pipeline` from `members`)
- Verify: `cargo build --workspace` still passes (no other crate has these as path deps)

If any crate path-deps `pcb-placer` or `pcb-pipeline` (besides the legacy binary itself), this fails. Phase 6 doesn't proceed with deletion until those deps are dropped.

Commit: "Remove pcb-placer and pcb-pipeline from workspace".

---

## Task 5: Delete the legacy crate directories

**Files:**
- Delete: `crates/placer/`
- Delete: `crates/pipeline/`

```bash
rm -rf crates/placer crates/pipeline
```

Verify `cargo build --workspace` still passes (it should — no references after Task 4).

Verify `cargo test --workspace` still green.

Commit: "Delete legacy pcb-placer and pcb-pipeline crates".

---

## Task 6: Update CLAUDE.md

**Files:**
- Modify: `CLAUDE.md`

Replace the "Canonical pipeline (canonical: pure Rust, deterministic)" ASCII diagram and surrounding text with one that reflects the new architecture:

```
TOML → DesignGraph → SpatialWorld → Phase 1 (place) → Phase 2 (escape) →
                     Phase 3 (global) → Phase 4 (detailed) → Phase 5 (shrink) →
                     kicad-cli DRC → board.kicad_pcb
```

Update "Rust crates" section:
- Remove `crates/placer/`, `crates/pipeline/` entries.
- Add `crates/pcb-world/`, `crates/pcb-placer-v2/`, `crates/pcb-escape/`, `crates/pcb-global-router/`, `crates/pcb-detailed-router/`, `crates/pcb-engine/` entries with one-line descriptions each.
- Keep `crates/router/` — it's the detailed-router algorithms used by Phase 4.

Update "mise" task references:
- `mise run pipeline:zero` now invokes pcb-engine.
- New tasks: `pcb-engine:phase{1..5}` for direct phase invocation.

Add a paragraph noting:
> The unified engine (`crates/pcb-engine/`) replaced the prior multi-binary
> pipeline as of phase 6. Tags `pcb-engine-phase{0..6}` mark each milestone in
> the conversion. The legacy binaries (`pcb-pipeline`, `pcb-placer`) were
> removed; their algorithms live on as crates under `pcb-world`,
> `pcb-placer-v2`, `pcb-escape`, `pcb-global-router`, and `pcb-detailed-router`,
> with the SOTA detailed router still inside `crates/router/` (consumed via
> the Phase 4 adapter).

Commit: "Update CLAUDE.md to reflect pcb-engine canonical pipeline".

---

## Task 7: Phase 6 exit gate + tag

- [ ] All workspace tests green.
- [ ] `mise run pipeline:zero 42` runs and produces a `.kicad_pcb`.
- [ ] `mise run pcb-engine:phase{1..5}` all still work (phase tasks preserved).
- [ ] `crates/placer` and `crates/pipeline` directories don't exist.

```bash
git tag pcb-engine-phase6
git commit --allow-empty -m "Phase 6 (cleanup) complete

Legacy crates/placer and crates/pipeline removed. pcb-engine is now
the default for mise run pipeline:zero and mise run kicad:pipeline.
CLAUDE.md updated with the new canonical pipeline.

The detailed-router algorithms remain in crates/router/ — consumed
via crates/pcb-detailed-router's adapter. The full unified engine
is now Phase 0–5 living in crates/pcb-{world,placer-v2,escape,
global-router,detailed-router,engine}.

Verification:
- cargo test --workspace: green.
- mise run pipeline:zero (now pcb-engine): produces .kicad_pcb.
- All tag chains intact: pcb-engine-phase{0..6}.

Spec milestone reached: single-engine end-to-end with integrated
shrink. Routability-driven board minimization is the standard path."
```

---

## Self-Review Notes

- **Scope:** Phase 6 is purely the cutover — no new features, no algorithm changes. The risk is in the deletion blast radius (mise tasks, scripts, docs).
- **Risk mitigation:** the audit (Task 1) is deliberately separate from the deletion (Tasks 4-5). After audit, if the dep graph is more tangled than expected, Phase 6 can pause and address dependencies first.
- **Pre-flight gates:** the user explicitly verifies kvm Phase 4.5/Phase 5 wins before Phase 6 starts. This protects against pulling out the safety net while the new engine is still proving itself.
- **Reversibility:** every commit is a single logical change; if Phase 6 needs to pause partway, the workspace is still in a coherent state at every commit boundary.
- **Bench-results preserved:** `bench-results/*.json` is NOT deleted. Historical legacy data stays for reference.
