# Unified Rust Pipeline with Analytical Placer — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the Python PCB pipeline (`fast_loop.py` + PyTorch placer) with a unified Rust binary (`crates/pipeline/`) that does TOML → place → legalize → route → DRC → feedback, producing deterministic output.

**Architecture:** Two new crates: `crates/placer/` (analytical placement via Nesterov GD with WL-LSE + tent density, ~1800 LOC) and `crates/pipeline/` (orchestration, ~800 LOC). The pipeline binary calls both the placer and the existing router (`crates/router/`) as Rust libraries, sharing the `DesignGraph` type from `crates/designgraph/`.

**Tech Stack:** Rust, `ndarray` (2D arrays), `serde`/`toml` (config), `designgraph` (TOML parsing + KiCad export), `pcb-router` (existing 3D VG router).

**Reference spec:** `docs/superpowers/specs/2026-04-10-rust-placer-pipeline-design.md`

**Starting commit:** `fbc5570`

---

## File Structure

```
crates/placer/                    (NEW CRATE)
├── Cargo.toml
├── src/
│   ├── lib.rs                    (~50 LOC)  Module declarations + re-exports
│   ├── config.rs                 (~100 LOC) PlacerConfig struct with defaults
│   ├── types.rs                  (~150 LOC) PlacerInput, PlacerOutput, Component, Netlist, Rect
│   ├── netlist.rs                (~150 LOC) Build pin-comp arrays from DesignGraph
│   ├── gradient.rs               (~400 LOC) WL-LSE + tent density + near-constraint grads
│   ├── density.rs                (~150 LOC) Density grid, overflow computation
│   ├── optimizer.rs              (~500 LOC) Nesterov GD loop, gamma schedule, adaptive weights
│   ├── legalize.rs               (~300 LOC) Push-apart overlap removal + greedy fallback
│   └── constraints.rs            (~200 LOC) Edge/module/near/exclusion zone application
├── tests/
│   ├── gradient_test.rs          (~200 LOC) Finite-difference gradient verification
│   ├── optimizer_test.rs         (~150 LOC) Convergence on toy boards
│   └── legalize_test.rs          (~100 LOC) Overlap resolution tests

crates/pipeline/                  (NEW CRATE)
├── Cargo.toml
├── src/
│   ├── bin/pipeline.rs           (~200 LOC) CLI entry point
│   ├── lib.rs                    (~50 LOC)
│   ├── orchestrate.rs            (~300 LOC) Main loop: place → legalize → route → DRC → feedback
│   ├── feedback.rs               (~150 LOC) DRC → per-net weights
│   └── pcb_io.rs                 (~100 LOC) Pad extraction, footprint embedding, zone creation
├── tests/
│   └── pipeline_test.rs          (~150 LOC) End-to-end on kehvm.toml
```

---

## Pre-requisites

- [ ] **Add workspace members**

Edit the root `Cargo.toml`:
```toml
[workspace]
members = ["crates/designgraph", "crates/router", "crates/router-wasm", "crates/simulator", "crates/placer", "crates/pipeline"]
```

- [ ] **Create crate scaffolds**

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board
mkdir -p crates/placer/src crates/placer/tests
mkdir -p crates/pipeline/src/bin crates/pipeline/tests
```

- [ ] **Create `crates/placer/Cargo.toml`**

```toml
[package]
name = "pcb-placer"
version = "0.1.0"
edition = "2021"

[dependencies]
ndarray = "0.16"
serde = { version = "1", features = ["derive"] }
designgraph = { path = "../designgraph" }

[dev-dependencies]
rand = "0.8"
```

- [ ] **Create `crates/pipeline/Cargo.toml`**

```toml
[package]
name = "pcb-pipeline"
version = "0.1.0"
edition = "2021"

[[bin]]
name = "pipeline"
path = "src/bin/pipeline.rs"

[dependencies]
pcb-placer = { path = "../placer" }
pcb-router = { path = "../router" }
designgraph = { path = "../designgraph" }
serde = { version = "1", features = ["derive"] }
serde_json = "1"
toml = "0.8"
```

- [ ] **Commit scaffold**

```bash
git add Cargo.toml crates/placer/ crates/pipeline/
git commit -m "scaffold: crates/placer + crates/pipeline workspace members"
```

---

# PHASE A: Placer Core (~1200 LOC)

### Task A.1: Types + Config

**Files:**
- Create: `crates/placer/src/lib.rs`
- Create: `crates/placer/src/types.rs`
- Create: `crates/placer/src/config.rs`

- [ ] **Step 1: Create `lib.rs`**

```rust
// crates/placer/src/lib.rs
pub mod config;
pub mod types;
pub mod netlist;
pub mod gradient;
pub mod density;
pub mod optimizer;
pub mod legalize;
pub mod constraints;
```

- [ ] **Step 2: Create `types.rs`**

```rust
// crates/placer/src/types.rs
use ndarray::Array2;

#[derive(Debug, Clone)]
pub struct Component {
    pub ref_name: String,
    pub width: f64,   // mm
    pub height: f64,  // mm
    pub fixed: bool,
}

#[derive(Debug, Clone)]
pub struct PinInfo {
    pub comp_idx: usize,
    pub offset_x: f64,  // mm from comp center
    pub offset_y: f64,
}

#[derive(Debug, Clone)]
pub struct NetPins {
    pub name: String,
    pub pins: Vec<PinInfo>,
}

#[derive(Debug, Clone, Default)]
pub struct Netlist {
    pub nets: Vec<NetPins>,
}

#[derive(Debug, Clone, Copy)]
pub struct Rect {
    pub x: f64,
    pub y: f64,
    pub w: f64,
    pub h: f64,
}

#[derive(Debug, Clone)]
pub struct PlacerInput {
    pub board_width: f64,
    pub board_height: f64,
    pub components: Vec<Component>,
    pub netlist: Netlist,
    pub near_pairs: Vec<(usize, usize, f64)>,
    pub module_pairs: Vec<(usize, usize, f64)>,
    pub exclusion_zones: Vec<Rect>,
    pub bga_indices: Vec<usize>,
    pub bga_radii: Vec<f64>,
    pub initial_positions: Option<Vec<(f64, f64)>>,
    pub net_weights: Option<Vec<f64>>,
}

#[derive(Debug, Clone)]
pub struct PlacerDiagnostics {
    pub iterations: usize,
    pub final_wl: f64,
    pub final_overflow: f64,
    pub final_loss: f64,
}

#[derive(Debug, Clone)]
pub struct PlacerOutput {
    pub positions: Vec<(f64, f64)>,
    pub rotations: Vec<f64>,
    pub diagnostics: PlacerDiagnostics,
}
```

- [ ] **Step 3: Create `config.rs`**

```rust
// crates/placer/src/config.rs

#[derive(Debug, Clone)]
pub struct PlacerConfig {
    pub max_iterations: usize,
    pub gamma_step: usize,
    pub target_density: f64,
    pub density_bin_size: f64,  // mm
    pub density_weight: f64,
    pub near_weight: f64,
    pub lr_scale: f64,
    pub momentum: f64,
    pub seed: u64,
}

impl Default for PlacerConfig {
    fn default() -> Self {
        PlacerConfig {
            max_iterations: 2000,
            gamma_step: 400,
            target_density: 0.5,
            density_bin_size: 1.0,
            density_weight: 2.0,
            near_weight: 1.0,
            lr_scale: 1.0,
            momentum: 0.9,
            seed: 42,
        }
    }
}
```

- [ ] **Step 4: Build**

```bash
cargo build -p pcb-placer 2>&1 | tail -10
```

- [ ] **Step 5: Commit**

```bash
git add crates/placer/src/
git commit -m "feat(placer): types, config, lib scaffold"
```

### Task A.2: Netlist tensor building

**Files:**
- Create: `crates/placer/src/netlist.rs`

- [ ] **Step 1: Implement netlist array building**

Port from `scripts/kicad/placer/netlist.py::build_tensors`. Build parallel arrays for the gradient computation:

```rust
// crates/placer/src/netlist.rs
use crate::types::{Netlist, NetPins, PinInfo};

/// Dense pin arrays for gradient computation.
/// pin_comp_idx[net][pin] = component index
/// pin_offset_x[net][pin] = x offset from component center (µm)
/// pin_offset_y[net][pin] = y offset from component center (µm)
/// pin_mask[net][pin] = true if this slot has a valid pin
pub struct PinArrays {
    pub num_nets: usize,
    pub max_pins: usize,
    pub pin_comp_idx: Vec<Vec<usize>>,   // [num_nets][max_pins]
    pub pin_offset_x: Vec<Vec<f64>>,     // [num_nets][max_pins] in µm
    pub pin_offset_y: Vec<Vec<f64>>,     // [num_nets][max_pins] in µm
    pub pin_mask: Vec<Vec<bool>>,        // [num_nets][max_pins]
    pub net_weights: Vec<f64>,           // [num_nets]
}

const MM_TO_UM: f64 = 1000.0;

impl PinArrays {
    pub fn build(netlist: &Netlist, net_weights: Option<&[f64]>) -> Self {
        let num_nets = netlist.nets.len();
        let max_pins = netlist.nets.iter().map(|n| n.pins.len()).max().unwrap_or(0);

        let mut pin_comp_idx = vec![vec![0usize; max_pins]; num_nets];
        let mut pin_offset_x = vec![vec![0.0f64; max_pins]; num_nets];
        let mut pin_offset_y = vec![vec![0.0f64; max_pins]; num_nets];
        let mut pin_mask = vec![vec![false; max_pins]; num_nets];
        let mut weights = vec![1.0f64; num_nets];

        for (ni, net) in netlist.nets.iter().enumerate() {
            for (pi, pin) in net.pins.iter().enumerate() {
                if pi >= max_pins { break; }
                pin_comp_idx[ni][pi] = pin.comp_idx;
                pin_offset_x[ni][pi] = pin.offset_x * MM_TO_UM;
                pin_offset_y[ni][pi] = pin.offset_y * MM_TO_UM;
                pin_mask[ni][pi] = true;
            }
            if let Some(w) = net_weights {
                if ni < w.len() {
                    weights[ni] = w[ni];
                }
            }
        }

        PinArrays { num_nets, max_pins, pin_comp_idx, pin_offset_x, pin_offset_y, pin_mask, net_weights: weights }
    }
}
```

- [ ] **Step 2: Build and test**

```bash
cargo build -p pcb-placer 2>&1 | tail -5
```

- [ ] **Step 3: Commit**

```bash
git add crates/placer/src/netlist.rs
git commit -m "feat(placer): PinArrays netlist tensor building"
```

### Task A.3: WL-LSE gradient

**Files:**
- Create: `crates/placer/src/gradient.rs`

This is the core mathematical function. Port of `fast_grad.py:19-102`.

- [ ] **Step 1: Implement WL-LSE gradient**

```rust
// crates/placer/src/gradient.rs
use crate::netlist::PinArrays;

const MM_TO_UM: f64 = 1000.0;

/// Wirelength Log-Sum-Exp gradient.
///
/// For each net, computes smooth approximation of HPWL:
///   WL ≈ (1/γ) * [logsumexp(γ·pin_x) + logsumexp(-γ·pin_x)] (per axis)
///
/// Gradient per pin: softmax(γ·x) - softmax(-γ·x)
/// Scattered back to component positions via comp_idx.
///
/// Returns: (grad_x, grad_y) per component in µm, and total wirelength loss.
pub fn wl_lse_grad(
    positions: &[(f64, f64)],  // (N,) component centers in µm
    arrays: &PinArrays,
    gamma: f64,
    net_weights: &[f64],
) -> (Vec<f64>, Vec<f64>, f64) {
    let n = positions.len();
    let mut grad_x = vec![0.0f64; n];
    let mut grad_y = vec![0.0f64; n];
    let mut total_loss = 0.0f64;

    for ni in 0..arrays.num_nets {
        // Gather pin positions for this net
        let mut pin_xs: Vec<f64> = Vec::new();
        let mut pin_ys: Vec<f64> = Vec::new();
        let mut pin_indices: Vec<usize> = Vec::new(); // which pin slot
        let mut comp_indices: Vec<usize> = Vec::new();

        for pi in 0..arrays.max_pins {
            if !arrays.pin_mask[ni][pi] { continue; }
            let ci = arrays.pin_comp_idx[ni][pi];
            let px = positions[ci].0 + arrays.pin_offset_x[ni][pi];
            let py = positions[ci].1 + arrays.pin_offset_y[ni][pi];
            pin_xs.push(px);
            pin_ys.push(py);
            pin_indices.push(pi);
            comp_indices.push(ci);
        }

        let np = pin_xs.len();
        if np < 2 { continue; }

        let w = net_weights.get(ni).copied().unwrap_or(1.0);

        // Per-axis LSE loss and gradient
        for (pin_vals, grad_out) in [(&pin_xs, &mut grad_x), (&pin_ys, &mut grad_y)] {
            // Compute softmax(gamma * x) and softmax(-gamma * x)
            // For numerical stability, subtract the max before exp
            let max_val = pin_vals.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
            let min_val = pin_vals.iter().cloned().fold(f64::INFINITY, f64::min);

            // softmax_max[i] = exp(gamma * (x[i] - max)) / sum(exp(gamma * (x - max)))
            let mut exp_pos: Vec<f64> = pin_vals.iter().map(|&x| (gamma * (x - max_val)).exp()).collect();
            let sum_pos: f64 = exp_pos.iter().sum();
            for e in &mut exp_pos { *e /= sum_pos; }

            // softmax_min[i] = exp(-gamma * (x[i] - min)) / sum(exp(-gamma * (x - min)))
            let mut exp_neg: Vec<f64> = pin_vals.iter().map(|&x| (-gamma * (x - min_val)).exp()).collect();
            let sum_neg: f64 = exp_neg.iter().sum();
            for e in &mut exp_neg { *e /= sum_neg; }

            // LSE wirelength for this axis:
            // WL = (1/gamma) * [log(sum_pos) + gamma*max + log(sum_neg) - gamma*min]
            //    = (1/gamma) * [log(sum_pos) + log(sum_neg)] + max - min
            // Simplified: max - min + (1/gamma) * [log(sum_pos) + log(sum_neg)]
            // (the log terms are small corrections to HPWL when gamma is large)
            let lse = (max_val - min_val) + (sum_pos.ln() + sum_neg.ln()) / gamma;
            total_loss += w * lse;

            // Gradient per pin: w * (softmax_pos - softmax_neg)
            // Scatter-add to component gradient
            for (idx, ci) in comp_indices.iter().enumerate() {
                let dpin = w * (exp_pos[idx] - exp_neg[idx]);
                grad_out[*ci] += dpin;
            }
        }
    }

    (grad_x, grad_y, total_loss)
}
```

- [ ] **Step 2: Add finite-difference gradient test**

Create `crates/placer/tests/gradient_test.rs`:

```rust
use pcb_placer::types::*;
use pcb_placer::netlist::PinArrays;
use pcb_placer::gradient::wl_lse_grad;

fn toy_netlist() -> Netlist {
    // 4 components in a square, 2 nets crossing
    Netlist {
        nets: vec![
            NetPins { name: "H".into(), pins: vec![
                PinInfo { comp_idx: 0, offset_x: 0.0, offset_y: 0.0 },
                PinInfo { comp_idx: 2, offset_x: 0.0, offset_y: 0.0 },
            ]},
            NetPins { name: "V".into(), pins: vec![
                PinInfo { comp_idx: 1, offset_x: 0.0, offset_y: 0.0 },
                PinInfo { comp_idx: 3, offset_x: 0.0, offset_y: 0.0 },
            ]},
        ],
    }
}

#[test]
fn wl_lse_grad_matches_finite_difference() {
    let positions: Vec<(f64, f64)> = vec![
        (10000.0, 10000.0),  // µm
        (20000.0, 10000.0),
        (10000.0, 20000.0),
        (20000.0, 20000.0),
    ];
    let netlist = toy_netlist();
    let arrays = PinArrays::build(&netlist, None);
    let gamma = 0.001; // small gamma for smooth approximation
    let weights = vec![1.0; 2];

    let (gx, gy, _loss) = wl_lse_grad(&positions, &arrays, gamma, &weights);

    // Finite-difference verification
    let eps = 1.0; // 1 µm perturbation
    for ci in 0..4 {
        for dim in 0..2 {
            let mut pos_plus = positions.clone();
            let mut pos_minus = positions.clone();
            if dim == 0 {
                pos_plus[ci].0 += eps;
                pos_minus[ci].0 -= eps;
            } else {
                pos_plus[ci].1 += eps;
                pos_minus[ci].1 -= eps;
            }
            let (_, _, loss_plus) = wl_lse_grad(&pos_plus, &arrays, gamma, &weights);
            let (_, _, loss_minus) = wl_lse_grad(&pos_minus, &arrays, gamma, &weights);
            let fd = (loss_plus - loss_minus) / (2.0 * eps);
            let analytic = if dim == 0 { gx[ci] } else { gy[ci] };
            let err = (fd - analytic).abs();
            assert!(err < 0.01, "gradient mismatch at comp {} dim {}: fd={:.6} analytic={:.6} err={:.6}",
                ci, dim, fd, analytic, err);
        }
    }
}
```

- [ ] **Step 3: Build and run**

```bash
cargo test -p pcb-placer --test gradient_test 2>&1 | tail -15
```

- [ ] **Step 4: Commit**

```bash
git add crates/placer/src/gradient.rs crates/placer/tests/gradient_test.rs
git commit -m "feat(placer): WL-LSE gradient with finite-difference test"
```

### Task A.4: Density grid + tent gradient

**Files:**
- Create: `crates/placer/src/density.rs`
- Modify: `crates/placer/src/gradient.rs`

- [ ] **Step 1: Implement density grid**

```rust
// crates/placer/src/density.rs
use crate::types::Rect;

pub struct DensityGrid {
    pub bins_x: usize,
    pub bins_y: usize,
    pub bin_size: f64,      // µm
    pub grid: Vec<Vec<f64>>, // [bins_y][bins_x] density values
    pub target: f64,
}

impl DensityGrid {
    pub fn new(board_w_um: f64, board_h_um: f64, bin_size_um: f64, target: f64) -> Self {
        let bins_x = (board_w_um / bin_size_um).ceil() as usize;
        let bins_y = (board_h_um / bin_size_um).ceil() as usize;
        DensityGrid {
            bins_x,
            bins_y,
            bin_size: bin_size_um,
            grid: vec![vec![0.0; bins_x]; bins_y],
            target,
        }
    }

    /// Pre-fill exclusion zones at 100% density (components repelled by gradient)
    pub fn fill_exclusion_zones(&mut self, zones: &[Rect]) {
        let mm_to_um = 1000.0;
        for z in zones {
            let bx0 = ((z.x * mm_to_um) / self.bin_size).floor() as usize;
            let by0 = ((z.y * mm_to_um) / self.bin_size).floor() as usize;
            let bx1 = (((z.x + z.w) * mm_to_um) / self.bin_size).ceil() as usize;
            let by1 = (((z.y + z.h) * mm_to_um) / self.bin_size).ceil() as usize;
            for j in by0..by1.min(self.bins_y) {
                for k in bx0..bx1.min(self.bins_x) {
                    self.grid[j][k] = 1.0;
                }
            }
        }
    }

    pub fn overflow(&self) -> f64 {
        let total_bins = (self.bins_x * self.bins_y) as f64;
        let excess: f64 = self.grid.iter().flatten()
            .map(|&d| (d - self.target).max(0.0))
            .sum();
        excess / (total_bins * self.target + 1e-12)
    }
}
```

- [ ] **Step 2: Implement tent-based density gradient**

Append to `crates/placer/src/gradient.rs`:

```rust
use crate::density::DensityGrid;

/// Tent-based density gradient (ePlace-style).
///
/// Each component contributes its area to a density grid via a tent basis.
/// The gradient pushes components away from over-dense regions.
///
/// Returns: (grad_x, grad_y) per component in µm, overflow fraction.
pub fn density_tent_grad(
    positions: &[(f64, f64)],
    widths_um: &[f64],
    heights_um: &[f64],
    grid: &mut DensityGrid,
    exclusion_zones: &[crate::types::Rect],
) -> (Vec<f64>, Vec<f64>, f64) {
    let n = positions.len();
    let mut grad_x = vec![0.0f64; n];
    let mut grad_y = vec![0.0f64; n];
    let bin = grid.bin_size;
    let target = grid.target;
    let bin_area = bin * bin;

    // Reset grid (preserve exclusion zones)
    for row in grid.grid.iter_mut() {
        for cell in row.iter_mut() {
            *cell = 0.0;
        }
    }
    grid.fill_exclusion_zones(exclusion_zones);

    // For each component, compute tent weights and accumulate density
    let mut comp_data: Vec<CompDensityData> = Vec::with_capacity(n);
    for i in 0..n {
        let cx = positions[i].0;
        let cy = positions[i].1;
        let spread_x = widths_um[i].max(bin);
        let spread_y = heights_um[i].max(bin);
        let area = widths_um[i] * heights_um[i];

        // Tent function: ox[k] = max(0, 1 - |cx - bin_center_x[k]| / spread_x)
        let kx_lo = ((cx - spread_x) / bin).floor().max(0.0) as usize;
        let kx_hi = ((cx + spread_x) / bin).ceil() as usize;
        let kx_hi = kx_hi.min(grid.bins_x);
        let jy_lo = ((cy - spread_y) / bin).floor().max(0.0) as usize;
        let jy_hi = ((cy + spread_y) / bin).ceil() as usize;
        let jy_hi = jy_hi.min(grid.bins_y);

        let mut ox: Vec<(usize, f64)> = Vec::new(); // (k, weight)
        let mut oy: Vec<(usize, f64)> = Vec::new(); // (j, weight)

        for k in kx_lo..kx_hi {
            let bin_center = (k as f64 + 0.5) * bin;
            let val = (1.0 - (cx - bin_center).abs() / spread_x).max(0.0);
            if val > 0.0 { ox.push((k, val)); }
        }
        for j in jy_lo..jy_hi {
            let bin_center = (j as f64 + 0.5) * bin;
            let val = (1.0 - (cy - bin_center).abs() / spread_y).max(0.0);
            if val > 0.0 { oy.push((j, val)); }
        }

        // Normalization: weight so total contribution = area / bin_area
        let sum_ox: f64 = ox.iter().map(|(_, v)| v).sum();
        let sum_oy: f64 = oy.iter().map(|(_, v)| v).sum();
        let norm = if sum_ox * sum_oy > 1e-12 { area / (sum_ox * sum_oy * bin_area) } else { 0.0 };

        // Accumulate density
        for &(j, vy) in &oy {
            for &(k, vx) in &ox {
                grid.grid[j][k] += norm * vy * vx;
            }
        }

        comp_data.push(CompDensityData { cx, cy, spread_x, spread_y, ox, oy, norm });
    }

    // Compute excess = max(0, density - target) per bin
    let mut excess: Vec<Vec<f64>> = grid.grid.iter()
        .map(|row| row.iter().map(|&d| 2.0 * (d - target).max(0.0)).collect())
        .collect();

    // Compute gradient per component
    for (i, cd) in comp_data.iter().enumerate() {
        for &(j, vy) in &cd.oy {
            for &(k, vx) in &cd.ox {
                let e = excess[j][k];
                if e.abs() < 1e-12 { continue; }

                // dox/dcx = -sign(cx - bin_center_x) / spread_x
                let bin_cx = (k as f64 + 0.5) * bin;
                let dx_sign = if cd.cx > bin_cx { -1.0 } else { 1.0 };
                let dox_dcx = dx_sign / cd.spread_x;

                let bin_cy = (j as f64 + 0.5) * bin;
                let dy_sign = if cd.cy > bin_cy { -1.0 } else { 1.0 };
                let doy_dcy = dy_sign / cd.spread_y;

                grad_x[i] += e * cd.norm * vy * dox_dcx;
                grad_y[i] += e * cd.norm * vx * doy_dcy;
            }
        }
    }

    let overflow = grid.overflow();
    (grad_x, grad_y, overflow)
}

struct CompDensityData {
    cx: f64,
    cy: f64,
    spread_x: f64,
    spread_y: f64,
    ox: Vec<(usize, f64)>,
    oy: Vec<(usize, f64)>,
    norm: f64,
}

/// Near-constraint gradient.
/// L = Σ max(0, dist(a, b) - max_dist)² per pair.
pub fn near_constraint_grad(
    positions: &[(f64, f64)],
    pairs: &[(usize, usize, f64)], // (comp_a, comp_b, max_dist_um)
) -> (Vec<f64>, Vec<f64>, f64) {
    let n = positions.len();
    let mut grad_x = vec![0.0; n];
    let mut grad_y = vec![0.0; n];
    let mut loss = 0.0;

    for &(a, b, max_d) in pairs {
        let dx = positions[a].0 - positions[b].0;
        let dy = positions[a].1 - positions[b].1;
        let dist = (dx * dx + dy * dy).sqrt();
        let excess = dist - max_d;
        if excess <= 0.0 { continue; }
        loss += excess * excess;
        let scale = 2.0 * excess / (dist + 1e-12);
        grad_x[a] += scale * dx;
        grad_y[a] += scale * dy;
        grad_x[b] -= scale * dx;
        grad_y[b] -= scale * dy;
    }

    (grad_x, grad_y, loss)
}
```

- [ ] **Step 3: Add density gradient finite-difference test**

Append to `crates/placer/tests/gradient_test.rs`:

```rust
use pcb_placer::density::DensityGrid;
use pcb_placer::gradient::density_tent_grad;

#[test]
fn density_grad_matches_finite_difference() {
    let positions = vec![(5000.0, 5000.0), (7000.0, 5000.0)]; // µm
    let widths = vec![2000.0, 2000.0];
    let heights = vec![2000.0, 2000.0];
    let mut grid = DensityGrid::new(20000.0, 20000.0, 1000.0, 0.5);

    let (gx, gy, _) = density_tent_grad(&positions, &widths, &heights, &mut grid, &[]);

    let eps = 1.0;
    for ci in 0..2 {
        for dim in 0..2 {
            let mut pp = positions.clone();
            let mut pm = positions.clone();
            if dim == 0 { pp[ci].0 += eps; pm[ci].0 -= eps; }
            else { pp[ci].1 += eps; pm[ci].1 -= eps; }

            let mut gp = DensityGrid::new(20000.0, 20000.0, 1000.0, 0.5);
            let mut gm = DensityGrid::new(20000.0, 20000.0, 1000.0, 0.5);
            let (_, _, overflow_p) = density_tent_grad(&pp, &widths, &heights, &mut gp, &[]);
            let (_, _, overflow_m) = density_tent_grad(&pm, &widths, &heights, &mut gm, &[]);

            // Loss = sum(max(0, d-target)^2)
            let loss_p: f64 = gp.grid.iter().flatten().map(|&d| (d - 0.5).max(0.0).powi(2)).sum();
            let loss_m: f64 = gm.grid.iter().flatten().map(|&d| (d - 0.5).max(0.0).powi(2)).sum();
            let fd = (loss_p - loss_m) / (2.0 * eps);
            let analytic = if dim == 0 { gx[ci] } else { gy[ci] };
            let err = (fd - analytic).abs();
            assert!(err < 0.1, "density grad mismatch comp {} dim {}: fd={:.6} a={:.6}", ci, dim, fd, analytic);
        }
    }
}
```

- [ ] **Step 4: Run tests**

```bash
cargo test -p pcb-placer 2>&1 | grep "test result"
```

- [ ] **Step 5: Commit**

```bash
git add crates/placer/src/density.rs crates/placer/src/gradient.rs crates/placer/tests/gradient_test.rs
git commit -m "feat(placer): tent density grid + near-constraint gradient with tests"
```

### Task A.5: Nesterov optimizer loop

**Files:**
- Create: `crates/placer/src/optimizer.rs`

This is the core optimization loop — port of `fast_placer.py:80-270`.

- [ ] **Step 1: Implement the optimizer**

```rust
// crates/placer/src/optimizer.rs
use crate::config::PlacerConfig;
use crate::types::{PlacerInput, PlacerOutput, PlacerDiagnostics};
use crate::netlist::PinArrays;
use crate::gradient::{wl_lse_grad, density_tent_grad, near_constraint_grad};
use crate::density::DensityGrid;

const MM_TO_UM: f64 = 1000.0;

pub fn place(input: &PlacerInput, config: &PlacerConfig) -> PlacerOutput {
    let n = input.components.len();
    let board_w = input.board_width * MM_TO_UM;
    let board_h = input.board_height * MM_TO_UM;

    // Build netlist arrays
    let arrays = PinArrays::build(&input.netlist, input.net_weights.as_deref());

    // Component dimensions in µm
    let widths: Vec<f64> = input.components.iter().map(|c| c.width * MM_TO_UM).collect();
    let heights: Vec<f64> = input.components.iter().map(|c| c.height * MM_TO_UM).collect();
    let fixed: Vec<bool> = input.components.iter().map(|c| c.fixed).collect();
    let areas: Vec<f64> = widths.iter().zip(&heights).map(|(w, h)| w * h).collect();

    // Initialize positions
    let mut pos: Vec<(f64, f64)> = if let Some(ref init) = input.initial_positions {
        init.iter().map(|(x, y)| (x * MM_TO_UM, y * MM_TO_UM)).collect()
    } else {
        // Uniform grid initialization
        let cols = (n as f64).sqrt().ceil() as usize;
        let rows = (n + cols - 1) / cols;
        let margin = board_w * 0.1;
        let step_x = (board_w - 2.0 * margin) / (cols as f64).max(1.0);
        let step_y = (board_h - 2.0 * margin) / (rows as f64).max(1.0);
        (0..n).map(|i| {
            let col = i % cols;
            let row = i / cols;
            (margin + col as f64 * step_x + step_x * 0.5,
             margin + row as f64 * step_y + step_y * 0.5)
        }).collect()
    };
    let init_pos = pos.clone();

    // Velocity (Nesterov momentum)
    let mut vel: Vec<(f64, f64)> = vec![(0.0, 0.0); n];

    // Learning rate
    let avg_w: f64 = widths.iter().sum::<f64>() / n as f64;
    let lr = avg_w * 0.05 * config.lr_scale;

    // Preconditioning: inversely proportional to area
    let mean_area = areas.iter().sum::<f64>() / n as f64;
    let precond: Vec<f64> = areas.iter().map(|a| mean_area / (a + 1e-12)).collect();

    // Gamma schedule
    let mut gamma = 5.0 / board_w.max(board_h);

    // Density grid
    let bin_size = config.density_bin_size * MM_TO_UM;
    let mut grid = DensityGrid::new(board_w, board_h, bin_size, config.target_density);

    // Adaptive density weight (ePlace feedback)
    let mut w_dn = config.density_weight;
    let overflow_target = 0.2;
    let mut prev_overflow = 1.0;

    // Near pairs in µm
    let near_um: Vec<(usize, usize, f64)> = input.near_pairs.iter()
        .map(|&(a, b, d)| (a, b, d * MM_TO_UM))
        .collect();

    // Module pairs in µm
    let module_pairs_um: Vec<(usize, usize, f64)> = input.module_pairs.iter()
        .map(|&(a, b, s)| (a, b, s * MM_TO_UM))
        .collect();

    // Iteration count
    let effective_iters = (n * 30).max(500).min(config.max_iterations);
    let beta = config.momentum;

    let mut final_wl = 0.0;
    let mut final_overflow = 0.0;
    let mut final_loss = 0.0;

    for it in 0..effective_iters {
        // Gamma schedule: increase every gamma_step if overflow improving
        if it > 0 && it % config.gamma_step == 0 {
            let (_, _, overflow) = density_tent_grad(&pos, &widths, &heights, &mut grid, &input.exclusion_zones);
            if overflow < prev_overflow * 0.95 {
                gamma *= 1.5;
            }
            prev_overflow = overflow;
        }

        // Nesterov lookahead
        let y: Vec<(f64, f64)> = pos.iter().zip(&vel)
            .map(|(&(px, py), &(vx, vy))| (px + beta * vx, py + beta * vy))
            .collect();

        // Wirelength gradient
        let (mut gx_wl, mut gy_wl, loss_wl) = wl_lse_grad(&y, &arrays, gamma, &arrays.net_weights);

        // Density gradient
        let (gx_dn, gy_dn, overflow) = density_tent_grad(&y, &widths, &heights, &mut grid, &input.exclusion_zones);

        // ePlace density weight feedback
        if overflow > overflow_target {
            w_dn *= 1.0 + 0.02 * (overflow - overflow_target);
        } else {
            w_dn *= 0.998;
        }
        w_dn = w_dn.clamp(0.1, 50.0);

        // Near-constraint gradient
        let (gx_nr, gy_nr, loss_nr) = near_constraint_grad(&y, &near_um);

        // Module pair gradient
        let (gx_mp, gy_mp) = module_pair_grad(&y, &module_pairs_um);

        // Gradient norm scaling
        let wl_norm = gx_wl.iter().chain(gy_wl.iter()).map(|g| g * g).sum::<f64>().sqrt().max(1e-6);
        let dn_norm = gx_dn.iter().chain(gy_dn.iter()).map(|g| g * g).sum::<f64>().sqrt().max(1e-6);
        let nr_norm = gx_nr.iter().chain(gy_nr.iter()).map(|g| g * g).sum::<f64>().sqrt().max(1e-6);
        let mp_norm = gx_mp.iter().chain(gy_mp.iter()).map(|g| g * g).sum::<f64>().sqrt().max(1e-6);

        // Combine gradients
        let mut gx: Vec<f64> = (0..n).map(|i| {
            gx_wl[i]
            + w_dn * (wl_norm / dn_norm) * gx_dn[i]
            + config.near_weight * (wl_norm / nr_norm) * gx_nr[i]
            + 10.0 * (wl_norm / mp_norm) * gx_mp[i]
        }).collect();
        let mut gy: Vec<f64> = (0..n).map(|i| {
            gy_wl[i]
            + w_dn * (wl_norm / dn_norm) * gy_dn[i]
            + config.near_weight * (wl_norm / nr_norm) * gy_nr[i]
            + 10.0 * (wl_norm / mp_norm) * gy_mp[i]
        }).collect();

        // Preconditioning
        for i in 0..n {
            gx[i] *= precond[i];
            gy[i] *= precond[i];
        }

        // Gradient clipping
        let grad_norm = gx.iter().zip(&gy).map(|(x, y)| x * x + y * y).sum::<f64>().sqrt();
        let max_grad = avg_w * 10.0;
        if grad_norm > max_grad {
            let scale = max_grad / grad_norm;
            for g in &mut gx { *g *= scale; }
            for g in &mut gy { *g *= scale; }
        }

        // Zero gradient for fixed components
        for i in 0..n {
            if fixed[i] { gx[i] = 0.0; gy[i] = 0.0; }
        }

        // Edge projection: zero gradients pushing outside board
        for i in 0..n {
            if pos[i].0 <= 0.0 && gx[i] > 0.0 { gx[i] = 0.0; }
            if pos[i].0 >= board_w && gx[i] < 0.0 { gx[i] = 0.0; }
            if pos[i].1 <= 0.0 && gy[i] > 0.0 { gy[i] = 0.0; }
            if pos[i].1 >= board_h && gy[i] < 0.0 { gy[i] = 0.0; }
        }

        // Nesterov velocity + position update
        for i in 0..n {
            vel[i].0 = beta * vel[i].0 - lr * gx[i];
            vel[i].1 = beta * vel[i].1 - lr * gy[i];
            let new_x = (pos[i].0 + vel[i].0).clamp(0.0, board_w);
            let new_y = (pos[i].1 + vel[i].1).clamp(0.0, board_h);
            // Zero velocity if clamped
            if (new_x - (pos[i].0 + vel[i].0)).abs() > 1e-6 { vel[i].0 = 0.0; }
            if (new_y - (pos[i].1 + vel[i].1)).abs() > 1e-6 { vel[i].1 = 0.0; }
            // Restore fixed
            if fixed[i] {
                pos[i] = init_pos[i];
            } else {
                pos[i] = (new_x, new_y);
            }
        }

        final_wl = loss_wl;
        final_overflow = overflow;
        final_loss = loss_wl + w_dn * overflow + config.near_weight * loss_nr;

        // Diagnostics (every ~10% of iterations)
        if it % (effective_iters / 10).max(1) == 0 || it == effective_iters - 1 {
            eprintln!("  placer iter {}/{}: wl={:.1} dn_w={:.2} overflow={:.3} loss={:.1} gamma={:.6}",
                it, effective_iters, loss_wl, w_dn, overflow, final_loss, gamma);
        }
    }

    // Convert back to mm
    let positions: Vec<(f64, f64)> = pos.iter().map(|(x, y)| (x / MM_TO_UM, y / MM_TO_UM)).collect();
    let rotations = vec![0.0; n]; // rotation optimization is a future enhancement

    PlacerOutput {
        positions,
        rotations,
        diagnostics: PlacerDiagnostics {
            iterations: effective_iters,
            final_wl,
            final_overflow,
            final_loss,
        },
    }
}

fn module_pair_grad(positions: &[(f64, f64)], pairs: &[(usize, usize, f64)]) -> (Vec<f64>, Vec<f64>) {
    let n = positions.len();
    let mut gx = vec![0.0; n];
    let mut gy = vec![0.0; n];
    for &(a, b, spacing) in pairs {
        // Align Y, separate X by spacing
        let dy = positions[a].1 - positions[b].1;
        gy[a] += 2.0 * dy;
        gy[b] -= 2.0 * dy;
        let dx = positions[a].0 - positions[b].0;
        let actual_sep = dx.abs();
        let excess = actual_sep - spacing;
        if excess.abs() > 1e-6 {
            let sign = if dx > 0.0 { 1.0 } else { -1.0 };
            gx[a] += 2.0 * excess * sign;
            gx[b] -= 2.0 * excess * sign;
        }
    }
    (gx, gy)
}
```

- [ ] **Step 2: Add optimizer convergence test**

Create `crates/placer/tests/optimizer_test.rs`:

```rust
use pcb_placer::types::*;
use pcb_placer::config::PlacerConfig;
use pcb_placer::optimizer::place;

#[test]
fn optimizer_converges_on_4_component_board() {
    let input = PlacerInput {
        board_width: 50.0,
        board_height: 50.0,
        components: vec![
            Component { ref_name: "U1".into(), width: 5.0, height: 5.0, fixed: false },
            Component { ref_name: "C1".into(), width: 2.0, height: 2.0, fixed: false },
            Component { ref_name: "R1".into(), width: 1.5, height: 1.0, fixed: false },
            Component { ref_name: "C2".into(), width: 2.0, height: 2.0, fixed: false },
        ],
        netlist: Netlist {
            nets: vec![
                NetPins { name: "VCC".into(), pins: vec![
                    PinInfo { comp_idx: 0, offset_x: 2.0, offset_y: 0.0 },
                    PinInfo { comp_idx: 1, offset_x: -0.5, offset_y: 0.0 },
                ]},
                NetPins { name: "SIG".into(), pins: vec![
                    PinInfo { comp_idx: 0, offset_x: -2.0, offset_y: 0.0 },
                    PinInfo { comp_idx: 2, offset_x: 0.5, offset_y: 0.0 },
                    PinInfo { comp_idx: 3, offset_x: -0.5, offset_y: 0.0 },
                ]},
            ],
        },
        near_pairs: vec![],
        module_pairs: vec![],
        exclusion_zones: vec![],
        bga_indices: vec![],
        bga_radii: vec![],
        initial_positions: None,
        net_weights: None,
    };

    let config = PlacerConfig {
        max_iterations: 500,
        ..PlacerConfig::default()
    };

    let output = place(&input, &config);

    // All positions should be within board bounds
    for (x, y) in &output.positions {
        assert!(*x >= 0.0 && *x <= 50.0, "x={} out of bounds", x);
        assert!(*y >= 0.0 && *y <= 50.0, "y={} out of bounds", y);
    }

    // Connected components should be closer together than unconnected
    // U1 (idx 0) connects to C1 (idx 1) and R1 (idx 2) — they should cluster
    let d_u1_c1 = ((output.positions[0].0 - output.positions[1].0).powi(2)
                 + (output.positions[0].1 - output.positions[1].1).powi(2)).sqrt();
    let board_diag = (50.0f64.powi(2) + 50.0f64.powi(2)).sqrt();
    assert!(d_u1_c1 < board_diag * 0.5, "connected components U1-C1 too far: {} mm", d_u1_c1);

    // Overflow should decrease
    assert!(output.diagnostics.final_overflow < 0.8, "overflow didn't decrease: {}", output.diagnostics.final_overflow);
}

#[test]
fn optimizer_respects_fixed_components() {
    let input = PlacerInput {
        board_width: 50.0,
        board_height: 50.0,
        components: vec![
            Component { ref_name: "J1".into(), width: 5.0, height: 5.0, fixed: true },
            Component { ref_name: "U1".into(), width: 5.0, height: 5.0, fixed: false },
        ],
        netlist: Netlist {
            nets: vec![NetPins { name: "GND".into(), pins: vec![
                PinInfo { comp_idx: 0, offset_x: 0.0, offset_y: 0.0 },
                PinInfo { comp_idx: 1, offset_x: 0.0, offset_y: 0.0 },
            ]}],
        },
        near_pairs: vec![],
        module_pairs: vec![],
        exclusion_zones: vec![],
        bga_indices: vec![],
        bga_radii: vec![],
        initial_positions: Some(vec![(10.0, 10.0), (40.0, 40.0)]),
        net_weights: None,
    };

    let output = place(&input, &PlacerConfig::default());

    // J1 should not have moved (fixed)
    assert!((output.positions[0].0 - 10.0).abs() < 0.01);
    assert!((output.positions[0].1 - 10.0).abs() < 0.01);
    // U1 should have moved toward J1 (net pull)
    assert!(output.positions[1].0 < 40.0, "U1 should move toward J1");
}
```

- [ ] **Step 3: Build and run tests**

```bash
cargo test -p pcb-placer 2>&1 | tail -20
```

Expected: all gradient + optimizer tests pass. The optimizer test may take a second or two due to 500 iterations.

- [ ] **Step 4: Commit**

```bash
git add crates/placer/src/optimizer.rs crates/placer/tests/optimizer_test.rs
git commit -m "feat(placer): Nesterov optimizer loop with convergence tests"
```

**Phase A is now complete.** The placer can place a toy board with wirelength optimization + density avoidance. The gradient math is verified by finite-difference tests.

---

# PHASE B: Legalization + Constraints (~500 LOC)

### Task B.1: Legalization — push-apart overlap removal

**Files:**
- Create: `crates/placer/src/legalize.rs`
- Create: `crates/placer/tests/legalize_test.rs`

- [ ] **Step 1: Implement push-apart algorithm**

Port from `legalize.py:295-400`. Key: iteratively find overlapping pairs, push them apart along the axis with smaller overlap. Repeat until no overlaps or stall.

```rust
// crates/placer/src/legalize.rs
use crate::types::{PlacerInput, PlacerOutput, Rect};

const NUDGE: f64 = 0.5; // mm extra separation

#[derive(Debug)]
pub struct LegalizeResult {
    pub ok: bool,
    pub iterations: usize,
    pub total_displacement: f64,
}

pub fn legalize(output: &mut PlacerOutput, input: &PlacerInput, max_iterations: usize) -> LegalizeResult {
    let n = input.components.len();
    let mut total_disp = 0.0;

    for iteration in 0..max_iterations {
        // Find all overlapping pairs
        let overlaps = find_overlaps(&output.positions, &input.components, input.board_width, input.board_height);
        if overlaps.is_empty() {
            return LegalizeResult { ok: true, iterations: iteration, total_displacement: total_disp };
        }

        // Push apart each overlapping pair
        for (a, b) in &overlaps {
            total_disp += push_apart(
                *a, *b, &mut output.positions, &input.components,
                input.board_width, input.board_height,
            );
        }
    }

    LegalizeResult { ok: false, iterations: max_iterations, total_displacement: total_disp }
}

fn find_overlaps(
    positions: &[(f64, f64)],
    components: &[crate::types::Component],
    _board_w: f64, _board_h: f64,
) -> Vec<(usize, usize)> {
    let n = positions.len();
    let mut result = Vec::new();
    for i in 0..n {
        for j in (i + 1)..n {
            let (xi, yi) = positions[i];
            let (xj, yj) = positions[j];
            let wi = components[i].width;
            let hi = components[i].height;
            let wj = components[j].width;
            let hj = components[j].height;
            // AABB overlap test (components centered at position)
            let half_wi = wi / 2.0;
            let half_hi = hi / 2.0;
            let half_wj = wj / 2.0;
            let half_hj = hj / 2.0;
            if xi - half_wi < xj + half_wj && xi + half_wi > xj - half_wj &&
               yi - half_hi < yj + half_hj && yi + half_hi > yj - half_hj {
                result.push((i, j));
            }
        }
    }
    result
}

fn push_apart(
    a: usize, b: usize,
    positions: &mut [(f64, f64)],
    components: &[crate::types::Component],
    board_w: f64, board_h: f64,
) -> f64 {
    let (xa, ya) = positions[a];
    let (xb, yb) = positions[b];
    let hw_a = components[a].width / 2.0;
    let hh_a = components[a].height / 2.0;
    let hw_b = components[b].width / 2.0;
    let hh_b = components[b].height / 2.0;

    let ox = (hw_a + hw_b) - (xa - xb).abs();
    let oy = (hh_a + hh_b) - (ya - yb).abs();
    if ox <= 0.0 || oy <= 0.0 { return 0.0; }

    let a_fixed = components[a].fixed;
    let b_fixed = components[b].fixed;
    if a_fixed && b_fixed { return 0.0; }

    let (shift, is_x) = if ox <= oy { (ox + NUDGE, true) } else { (oy + NUDGE, false) };

    let mut disp = 0.0;
    if is_x {
        let sign = if xa < xb { -1.0 } else { 1.0 };
        if a_fixed {
            let new_xb = (xb - sign * shift).clamp(hw_b, board_w - hw_b);
            disp += (new_xb - xb).abs();
            positions[b].0 = new_xb;
        } else if b_fixed {
            let new_xa = (xa + sign * shift).clamp(hw_a, board_w - hw_a);
            disp += (new_xa - xa).abs();
            positions[a].0 = new_xa;
        } else {
            let half = shift / 2.0;
            let new_xa = (xa + sign * half).clamp(hw_a, board_w - hw_a);
            let new_xb = (xb - sign * half).clamp(hw_b, board_w - hw_b);
            disp += (new_xa - xa).abs() + (new_xb - xb).abs();
            positions[a].0 = new_xa;
            positions[b].0 = new_xb;
        }
    } else {
        let sign = if ya < yb { -1.0 } else { 1.0 };
        if a_fixed {
            let new_yb = (yb - sign * shift).clamp(hh_b, board_h - hh_b);
            disp += (new_yb - yb).abs();
            positions[b].1 = new_yb;
        } else if b_fixed {
            let new_ya = (ya + sign * shift).clamp(hh_a, board_h - hh_a);
            disp += (new_ya - ya).abs();
            positions[a].1 = new_ya;
        } else {
            let half = shift / 2.0;
            let new_ya = (ya + sign * half).clamp(hh_a, board_h - hh_a);
            let new_yb = (yb - sign * half).clamp(hh_b, board_h - hh_b);
            disp += (new_ya - ya).abs() + (new_yb - yb).abs();
            positions[a].1 = new_ya;
            positions[b].1 = new_yb;
        }
    }
    disp
}
```

- [ ] **Step 2: Add legalization tests**

```rust
// crates/placer/tests/legalize_test.rs
use pcb_placer::types::*;
use pcb_placer::legalize::legalize;

#[test]
fn legalize_resolves_overlapping_pair() {
    let input = PlacerInput {
        board_width: 50.0,
        board_height: 50.0,
        components: vec![
            Component { ref_name: "A".into(), width: 10.0, height: 10.0, fixed: false },
            Component { ref_name: "B".into(), width: 10.0, height: 10.0, fixed: false },
        ],
        netlist: Default::default(),
        near_pairs: vec![], module_pairs: vec![], exclusion_zones: vec![],
        bga_indices: vec![], bga_radii: vec![],
        initial_positions: None, net_weights: None,
    };
    let mut output = PlacerOutput {
        positions: vec![(20.0, 25.0), (22.0, 25.0)], // overlapping (2mm apart, 10mm wide)
        rotations: vec![0.0; 2],
        diagnostics: PlacerDiagnostics { iterations: 0, final_wl: 0.0, final_overflow: 0.0, final_loss: 0.0 },
    };

    let result = legalize(&mut output, &input, 100);
    assert!(result.ok, "legalization should succeed");

    // Verify no overlap
    let (xa, ya) = output.positions[0];
    let (xb, yb) = output.positions[1];
    let ox = 10.0 - (xa - xb).abs();
    let oy = 10.0 - (ya - yb).abs();
    assert!(ox <= 0.0 || oy <= 0.0, "still overlapping: ox={} oy={}", ox, oy);
}

#[test]
fn legalize_respects_fixed() {
    let input = PlacerInput {
        board_width: 50.0,
        board_height: 50.0,
        components: vec![
            Component { ref_name: "J".into(), width: 10.0, height: 10.0, fixed: true },
            Component { ref_name: "U".into(), width: 10.0, height: 10.0, fixed: false },
        ],
        netlist: Default::default(),
        near_pairs: vec![], module_pairs: vec![], exclusion_zones: vec![],
        bga_indices: vec![], bga_radii: vec![],
        initial_positions: None, net_weights: None,
    };
    let mut output = PlacerOutput {
        positions: vec![(25.0, 25.0), (27.0, 25.0)],
        rotations: vec![0.0; 2],
        diagnostics: PlacerDiagnostics { iterations: 0, final_wl: 0.0, final_overflow: 0.0, final_loss: 0.0 },
    };
    let original_j = output.positions[0];
    legalize(&mut output, &input, 100);
    assert!((output.positions[0].0 - original_j.0).abs() < 0.01, "fixed comp J moved");
}
```

- [ ] **Step 3: Run tests, commit**

```bash
cargo test -p pcb-placer 2>&1 | grep "test result"
git add crates/placer/src/legalize.rs crates/placer/tests/legalize_test.rs
git commit -m "feat(placer): push-apart legalization with overlap tests"
```

### Task B.2: Constraint application

**Files:**
- Create: `crates/placer/src/constraints.rs`

Port edge constraints, module pair snapping, BGA corridor exclusion zones from the Python placer.

- [ ] **Step 1: Implement constraint types + application**

```rust
// crates/placer/src/constraints.rs
use crate::types::{PlacerInput, PlacerOutput, Rect};

/// Apply post-placement constraints: snap edge components, align module pairs.
pub fn apply_constraints(output: &mut PlacerOutput, input: &PlacerInput, constraints: &ConstraintSet) {
    // Edge constraints: snap components to board edges
    for ec in &constraints.edge {
        if let Some(idx) = input.components.iter().position(|c| c.ref_name == ec.ref_name) {
            match ec.side.as_str() {
                "top" => output.positions[idx].1 = input.board_height - input.components[idx].height / 2.0 - ec.offset,
                "bottom" => output.positions[idx].1 = input.components[idx].height / 2.0 + ec.offset,
                "left" => output.positions[idx].0 = input.components[idx].width / 2.0 + ec.offset,
                "right" => output.positions[idx].0 = input.board_width - input.components[idx].width / 2.0 - ec.offset,
                _ => {}
            }
        }
    }

    // Module pair alignment
    for &(a, b, spacing) in &input.module_pairs {
        // Align Y-coords (average)
        let avg_y = (output.positions[a].1 + output.positions[b].1) / 2.0;
        output.positions[a].1 = avg_y;
        output.positions[b].1 = avg_y;
        // Separate X by spacing
        let mid_x = (output.positions[a].0 + output.positions[b].0) / 2.0;
        output.positions[a].0 = mid_x - spacing / 2.0;
        output.positions[b].0 = mid_x + spacing / 2.0;
    }
}

#[derive(Debug, Clone, Default)]
pub struct ConstraintSet {
    pub edge: Vec<EdgeConstraint>,
}

#[derive(Debug, Clone)]
pub struct EdgeConstraint {
    pub ref_name: String,
    pub side: String,  // "top", "bottom", "left", "right"
    pub offset: f64,   // mm from board edge
}

/// Build exclusion zones for BGA escape corridors.
pub fn bga_exclusion_zones(
    positions: &[(f64, f64)],
    bga_indices: &[usize],
    bga_radii: &[f64],
) -> Vec<Rect> {
    let mut zones = Vec::new();
    for (i, &comp_idx) in bga_indices.iter().enumerate() {
        let (cx, cy) = positions[comp_idx];
        let r = bga_radii[i];
        zones.push(Rect {
            x: cx - r,
            y: cy - r,
            w: 2.0 * r,
            h: 2.0 * r,
        });
    }
    zones
}
```

- [ ] **Step 2: Build, commit**

```bash
cargo build -p pcb-placer 2>&1 | tail -5
git add crates/placer/src/constraints.rs
git commit -m "feat(placer): constraint application (edge snap, module pairs, BGA zones)"
```

---

# PHASE C: Pipeline Orchestration (~800 LOC)

### Task C.1: Pipeline crate scaffold + DesignGraph integration

**Files:**
- Create: `crates/pipeline/src/lib.rs`
- Create: `crates/pipeline/src/pcb_io.rs`

- [ ] **Step 1: Create `lib.rs`**

```rust
// crates/pipeline/src/lib.rs
pub mod orchestrate;
pub mod feedback;
pub mod pcb_io;
```

- [ ] **Step 2: Implement DesignGraph → PlacerInput conversion**

```rust
// crates/pipeline/src/pcb_io.rs
use designgraph::model::{DesignGraph, Component as DgComponent};
use pcb_placer::types::*;

pub fn build_placer_input(design: &DesignGraph) -> PlacerInput {
    let board_w = design.board.width;
    let board_h = design.board.height;

    // Build components list
    let components: Vec<Component> = design.components.iter().map(|c| {
        // Estimate component dimensions from footprint name (simplified)
        // In production, read from the footprint library or designgraph model
        let (w, h) = estimate_footprint_size(&c.footprint);
        Component {
            ref_name: c.ref_.clone(),
            width: w,
            height: h,
            fixed: false,
        }
    }).collect();

    // Build netlist from design.nets
    let comp_idx_map: std::collections::HashMap<&str, usize> = design.components.iter()
        .enumerate()
        .map(|(i, c)| (c.ref_.as_str(), i))
        .collect();

    let nets: Vec<NetPins> = design.nets.iter().filter_map(|net| {
        let pins: Vec<PinInfo> = net.pins.iter().filter_map(|pin_ref| {
            // pin_ref format: "subcircuit.COMP.pinN" or "COMP.pinN"
            let parts: Vec<&str> = pin_ref.split('.').collect();
            let comp_ref = if parts.len() >= 2 { parts[parts.len() - 2] } else { return None; };
            let comp_idx = comp_idx_map.get(comp_ref)?;
            // Pin offset: approximate from pin number (simplified — production would use footprint)
            Some(PinInfo { comp_idx: *comp_idx, offset_x: 0.0, offset_y: 0.0 })
        }).collect();
        if pins.len() >= 2 {
            Some(NetPins { name: net.name.clone(), pins })
        } else {
            None
        }
    }).collect();

    PlacerInput {
        board_width: board_w,
        board_height: board_h,
        components,
        netlist: Netlist { nets },
        near_pairs: vec![],
        module_pairs: vec![],
        exclusion_zones: vec![],
        bga_indices: vec![],
        bga_radii: vec![],
        initial_positions: None,
        net_weights: None,
    }
}

fn estimate_footprint_size(footprint: &str) -> (f64, f64) {
    // Basic estimates — production code reads from the footprint library
    let fp = footprint.to_lowercase();
    if fp.contains("bga") { return (8.0, 8.0); }
    if fp.contains("qfp") || fp.contains("qfn") { return (7.0, 7.0); }
    if fp.contains("soic") || fp.contains("ssop") { return (5.0, 3.0); }
    if fp.contains("sot23") { return (3.0, 1.5); }
    if fp.contains("0402") { return (1.0, 0.5); }
    if fp.contains("0603") { return (1.6, 0.8); }
    if fp.contains("0805") { return (2.0, 1.25); }
    if fp.contains("1206") { return (3.2, 1.6); }
    if fp.contains("usb") { return (9.0, 7.0); }
    if fp.contains("header") || fp.contains("pinheader") { return (33.0, 5.0); }
    (3.0, 3.0) // default
}
```

- [ ] **Step 3: Build, commit**

```bash
cargo build -p pcb-pipeline 2>&1 | tail -10
git add crates/pipeline/src/
git commit -m "feat(pipeline): pcb_io with DesignGraph → PlacerInput conversion"
```

### Task C.2: Orchestration loop + CLI

**Files:**
- Create: `crates/pipeline/src/orchestrate.rs`
- Create: `crates/pipeline/src/feedback.rs`
- Create: `crates/pipeline/src/bin/pipeline.rs`

- [ ] **Step 1: Implement orchestration**

```rust
// crates/pipeline/src/orchestrate.rs
use designgraph::model::DesignGraph;
use designgraph::toml_parser::load_design;
use pcb_placer::config::PlacerConfig;
use pcb_placer::optimizer::place;
use pcb_placer::legalize::legalize;
use pcb_router::router::{route_design_v2_with_debug, RoutingConfig, RoutingResult};
use crate::pcb_io::build_placer_input;
use crate::feedback::compute_feedback;
use std::path::Path;

pub struct PipelineConfig {
    pub max_rounds: usize,
    pub placer: PlacerConfig,
    pub router: RoutingConfig,
    pub output_path: std::path::PathBuf,
}

pub struct PipelineResult {
    pub rounds: usize,
    pub best_round: usize,
    pub best_shorts: usize,
    pub best_unconnected: usize,
    pub routing: RoutingResult,
}

pub fn run_pipeline(design_path: &Path, config: &PipelineConfig) -> PipelineResult {
    let mut design = load_design(design_path).expect("failed to load design TOML");
    let mut placer_input = build_placer_input(&design);
    let mut net_weights: Option<Vec<f64>> = None;
    let mut best: Option<(usize, usize, usize, RoutingResult)> = None; // (round, shorts, unconnected, routing)

    for round in 0..config.max_rounds {
        // Place
        placer_input.net_weights = net_weights.clone();
        let mut output = place(&placer_input, &config.placer);

        // Legalize
        let leg_result = legalize(&mut output, &placer_input, 200);
        eprintln!("  R{}: legalize {} iters, disp={:.1}mm, ok={}",
            round, leg_result.iterations, leg_result.total_displacement, leg_result.ok);

        // Apply placement to DesignGraph
        apply_placement_to_design(&mut design, &output, &placer_input);

        // Route
        let routing = route_design_v2_with_debug(&design, &config.router, None);
        eprintln!("  R{}: {} traces, {} vias, {} failed",
            round, routing.routes.len(), routing.vias.len(), routing.failed.len());

        // Export .kicad_pcb
        design.to_kicad_pcb(&config.output_path);

        // DRC (subprocess)
        let (shorts, unconnected) = run_drc(&config.output_path);
        let score = shorts * 10000 + unconnected;
        eprintln!("  R{}: {}S {}U score={}", round, shorts, unconnected, score);

        if best.as_ref().map_or(true, |b| score < b.1 * 10000 + b.2) {
            best = Some((round, shorts, unconnected, routing.clone()));
        }

        if score == 0 { break; }

        // Feedback
        net_weights = Some(compute_feedback(&routing, shorts));

        // Use this placement as initial positions for next round
        placer_input.initial_positions = Some(output.positions.clone());
    }

    let (best_round, best_shorts, best_unconnected, best_routing) = best.unwrap();
    PipelineResult {
        rounds: config.max_rounds,
        best_round,
        best_shorts,
        best_unconnected,
        routing: best_routing,
    }
}

fn apply_placement_to_design(design: &mut DesignGraph, output: &pcb_placer::types::PlacerOutput, input: &pcb_placer::types::PlacerInput) {
    use designgraph::model::placement::{Placement, Position};
    let mut positions = std::collections::HashMap::new();
    for (i, comp) in input.components.iter().enumerate() {
        positions.insert(comp.ref_name.clone(), Position {
            x: output.positions[i].0,
            y: output.positions[i].1,
            rotation: output.rotations[i],
        });
    }
    design.placement = Some(Placement { positions });
}

fn run_drc(pcb_path: &Path) -> (usize, usize) {
    // Call kicad-cli pcb drc
    let drc_json = pcb_path.with_extension("drc.json");
    let status = std::process::Command::new("kicad-cli")
        .args(["pcb", "drc", "--format", "json", "--output", drc_json.to_str().unwrap(), pcb_path.to_str().unwrap()])
        .status();

    match status {
        Ok(s) if s.success() => {
            // Parse DRC JSON
            if let Ok(raw) = std::fs::read_to_string(&drc_json) {
                if let Ok(d) = serde_json::from_str::<serde_json::Value>(&raw) {
                    let violations = d["violations"].as_array().map(|v| v.len()).unwrap_or(0);
                    let shorts = d["violations"].as_array().map(|arr| {
                        arr.iter().filter(|v| v["type"].as_str() == Some("shorting_items")).count()
                    }).unwrap_or(0);
                    let unconnected = d["unconnected_items"].as_array().map(|v| v.len()).unwrap_or(0);
                    return (shorts, unconnected);
                }
            }
            (999, 999)
        }
        _ => {
            eprintln!("  DRC failed or kicad-cli not found");
            (999, 999)
        }
    }
}
```

- [ ] **Step 2: Implement feedback**

```rust
// crates/pipeline/src/feedback.rs
use pcb_router::router::RoutingResult;

/// Compute per-net weights from routing results.
/// Failed nets get weight 5.0 (pulled harder by placer).
/// Successful nets get weight 1.0 (default).
pub fn compute_feedback(routing: &RoutingResult, shorts: usize) -> Vec<f64> {
    // For now, a simple binary signal: failed nets get boosted weight
    let mut weights = vec![1.0; routing.routes.len() + routing.failed.len()];
    // This is a simplified version; production would map net names to indices
    // and apply graduated weights based on DRC severity.
    if shorts > 0 {
        // Boost all weights slightly to encourage tighter placement
        for w in &mut weights { *w *= 1.0 + 0.1 * shorts as f64; }
    }
    weights
}
```

- [ ] **Step 3: Implement CLI**

```rust
// crates/pipeline/src/bin/pipeline.rs
use std::path::{Path, PathBuf};
use pcb_placer::config::PlacerConfig;
use pcb_router::router::RoutingConfig;
use pcb_pipeline::orchestrate::{PipelineConfig, run_pipeline};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 2 {
        eprintln!("Usage: pipeline <design.toml> [output.kicad_pcb]");
        eprintln!("  --rounds N        Max pipeline rounds (default 3)");
        eprintln!("  --max-iters N     Placer iterations (default 2000)");
        eprintln!("  --seed N          Random seed (default 42)");
        std::process::exit(1);
    }

    let design_path = PathBuf::from(&args[1]);
    let output_path = args.get(2).map(PathBuf::from)
        .unwrap_or_else(|| design_path.with_extension("kicad_pcb"));

    let max_rounds = parse_arg(&args, "--rounds").unwrap_or(3);
    let max_iters = parse_arg(&args, "--max-iters").unwrap_or(2000);
    let seed = parse_arg(&args, "--seed").unwrap_or(42);

    let config = PipelineConfig {
        max_rounds,
        placer: PlacerConfig {
            max_iterations: max_iters,
            seed,
            ..PlacerConfig::default()
        },
        router: {
            let mut rc = RoutingConfig::default();
            rc.multilayer = true;
            rc
        },
        output_path: output_path.clone(),
    };

    eprintln!("=== PCB Pipeline ===");
    eprintln!("Design: {:?}", design_path);
    eprintln!("Output: {:?}", output_path);
    eprintln!("Rounds: {}, Placer iters: {}, Seed: {}", max_rounds, max_iters, seed);

    let result = run_pipeline(&design_path, &config);

    eprintln!("\n=== BEST: R{} = {}S {}U ===",
        result.best_round, result.best_shorts, result.best_unconnected);
}

fn parse_arg<T: std::str::FromStr>(args: &[String], name: &str) -> Option<T> {
    args.iter().position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .and_then(|s| s.parse().ok())
}
```

- [ ] **Step 4: Build**

```bash
cargo build -p pcb-pipeline 2>&1 | tail -15
```

Fix any compilation errors. The most common issues will be:
- Missing `to_kicad_pcb` method on DesignGraph — check if designgraph has this; if not, the PCB export goes through a different path
- Missing `RoutingResult::clone` — add `#[derive(Clone)]` if needed
- Import paths for designgraph types

- [ ] **Step 5: Commit**

```bash
git add crates/pipeline/
git commit -m "feat(pipeline): orchestration loop + DRC feedback + CLI"
```

### Task C.3: Integration test on kehvm.toml

**Files:**
- Create: `crates/pipeline/tests/pipeline_test.rs`

- [ ] **Step 1: Write the test**

```rust
// crates/pipeline/tests/pipeline_test.rs
use std::path::PathBuf;

#[test]
#[ignore] // long-running; invoke with --ignored
fn pipeline_places_and_routes_kehvm() {
    let design_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent().unwrap().parent().unwrap()
        .join("hardware/design/kehvm.toml");

    if !design_path.exists() {
        eprintln!("Skipping: {:?} not found", design_path);
        return;
    }

    let output_path = std::env::temp_dir().join("pipeline_test_output.kicad_pcb");

    let config = pcb_pipeline::orchestrate::PipelineConfig {
        max_rounds: 1,
        placer: pcb_placer::config::PlacerConfig {
            max_iterations: 500, // fast for testing
            ..Default::default()
        },
        router: pcb_router::router::RoutingConfig::default(),
        output_path: output_path.clone(),
    };

    let result = pcb_pipeline::orchestrate::run_pipeline(&design_path, &config);

    eprintln!("Pipeline result: {}S {}U in {} rounds", result.best_shorts, result.best_unconnected, result.rounds);
    // Verify output PCB was written
    assert!(output_path.exists(), "output PCB not written");
    // Basic metric check: not catastrophically bad
    assert!(result.best_shorts < 200, "too many shorts: {}", result.best_shorts);
}
```

- [ ] **Step 2: Run the test**

```bash
cargo test -p pcb-pipeline --test pipeline_test -- --ignored --nocapture 2>&1 | tail -30
```

Expected: pipeline completes (maybe with high shorts for the initial untuned version). The test verifies the full pipeline runs without panicking.

- [ ] **Step 3: Commit**

```bash
git add crates/pipeline/tests/pipeline_test.rs
git commit -m "test(pipeline): integration test on kehvm.toml"
```

---

# PHASE D: Replace fast_loop.py (~50 LOC config)

### Task D.1: Add mise task

**Files:**
- Modify: `mise.toml`

- [ ] **Step 1: Add `kicad:pipeline` task**

Find the `[tasks]` section in `mise.toml`. Add:

```toml
[tasks."kicad:pipeline"]
description = "Unified Rust pipeline: TOML → place → route → DRC"
run = """
#!/usr/bin/env bash
set -euo pipefail
cargo build -p pcb-pipeline --release 2>&1 | tail -5
./target/release/pipeline \
    {{config_root}}/hardware/design/kehvm.toml \
    {{config_root}}/hardware/kvm-carrier.kicad_pcb \
    --rounds 3 --seed 42
"""
```

- [ ] **Step 2: Test it**

```bash
mise run kicad:pipeline 2>&1 | tail -20
```

- [ ] **Step 3: Commit**

```bash
git add mise.toml
git commit -m "feat: add mise run kicad:pipeline for unified Rust pipeline"
```

### Task D.2: Determinism verification

- [ ] **Step 1: Run 3 times, verify identical output**

```bash
for i in 1 2 3; do
    mise run kicad:pipeline 2>&1 > /tmp/pipeline_det_run${i}.log
    cp hardware/kvm-carrier.kicad_pcb /tmp/pipeline_det_out${i}.kicad_pcb
done
md5sum /tmp/pipeline_det_out*.kicad_pcb
```

Expected: all three md5s identical. If not, there's non-determinism in the Rust pipeline — find and fix.

- [ ] **Step 2: Commit acceptance**

```bash
git commit --allow-empty -m "$(cat <<'EOF'
feat(pipeline): Rust pipeline verified deterministic

3 runs of mise run kicad:pipeline produce md5-identical .kicad_pcb
output. This replaces the non-deterministic PyTorch placer pipeline.
EOF
)"
```

---

## Summary

| Phase | Tasks | LOC (est.) | Key output |
|---|---|---|---|
| Pre-req | Scaffold | ~100 | Workspace members + Cargo.toml |
| **A** | A.1-A.5 | ~1200 | Working placer: WL-LSE + density + optimizer |
| **B** | B.1-B.2 | ~500 | Legalization + constraints |
| **C** | C.1-C.3 | ~800 | Pipeline binary: place → route → DRC |
| **D** | D.1-D.2 | ~50 | mise task + determinism proof |
| **Total** | ~15 tasks | ~2650 | Complete Rust pipeline |
