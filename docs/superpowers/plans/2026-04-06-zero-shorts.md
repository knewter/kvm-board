# Zero DRC Shorts Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Eliminate all 199 DRC shorts: PTH all-layer blocking, BGA fanout as hard obstacles, diff pair layer assignment, BGA escape corridor exclusion, and routing congestion feedback to the placer.

**Architecture:** Six tasks in dependency order. Each produces measurable short reduction. Tasks 1-2 are the highest impact (BGA + PTH = ~147 shorts). Tasks 3-6 handle remaining routing rules and placement feedback.

**Tech Stack:** Rust (pcb-router crate), Python (fast_loop.py pipeline, placer)

---

## File Structure

| File | Responsibility | Tasks |
|------|---------------|-------|
| `scripts/kicad/fast_loop.py` | PTH pad detection in extract_pad_positions | 1 |
| `crates/router/src/router.rs` | Paint fanout traces as hard obstacles before grid routing | 2 |
| `crates/router/src/grid_router.rs` | Skip net_excluded for BGA-escaped pins, layer penalty, congestion export | 3, 4, 6 |
| `scripts/kicad/placer/fast_grad.py` | BGA escape corridor exclusion, congestion heatmap | 5, 6 |
| `scripts/kicad/fast_loop.py` | Pass BGA corridors + congestion heatmap to placer | 5, 6 |

---

### Task 1: PTH Pad All-Layer Blocking (~39 shorts)

Through-hole pads are plated copper on ALL layers but we only block the pad's declared layer. Traces on B.Cu pass through J4/J8/J10 PTH pins.

**Files:**
- Modify: `scripts/kicad/fast_loop.py:62-77` (extract_pad_positions)

- [ ] **Step 1: Modify extract_pad_positions to detect PTH pads**

In `scripts/kicad/fast_loop.py`, the regex at line 64 matches `(pad "1" smd rect` or `(pad "1" thru_hole circle`. The second word is the pad type. Add PTH detection to mark pads that should block all layers.

Find the regex line:
```python
        for pm in _re.finditer(r'\(pad\s+"([^"]+)"\s+\w+\s+\w+', block):
```

Change it to capture the pad type:
```python
        for pm in _re.finditer(r'\(pad\s+"([^"]+)"\s+(\w+)\s+\w+', block):
            pad_type = pm.group(2)  # "smd" or "thru_hole"
```

Then when building the pad position, add a `__pth_obstacle__` entry for thru_hole pads so the router blocks them on ALL layers:

```python
            if at_m and net_m:
                lx, ly = float(at_m.group(1)), float(at_m.group(2))
                net = net_m.group(1)
                rot_r = _math.radians(fp_rot)
                gx = fp_x + lx * _math.cos(rot_r) - ly * _math.sin(rot_r)
                gy = fp_y + lx * _math.sin(rot_r) + ly * _math.cos(rot_r)
                existing = net_pads[net]
                if not any(abs(p[0]-gx) < 0.01 and abs(p[1]-gy) < 0.01 for p in existing):
                    net_pads[net].append([round(gx, 4), round(gy, 4)])
                # PTH pads block ALL layers — add as obstacle regardless of net
                if pad_type == "thru_hole":
                    pth_key = f"__pth_obstacle__{ref}_{pm.group(1)}"
                    if pth_key not in net_pads:
                        net_pads[pth_key] = []
                    net_pads[pth_key].append([round(gx, 4), round(gy, 4)])
```

The `__pth_obstacle__` entries are already handled by the router as pad_blocked obstacles (like `__pad_obstacle__` for power nets).

- [ ] **Step 2: Run pipeline and check PTH-area shorts**

```bash
cargo build -p pcb-router --bin route --release && \
scripts/kicad/.venv/bin/python3 scripts/kicad/fast_loop.py --rounds 1 2>&1 | grep -E "(DRC:|shorting)"
```

Compare PTH-area shorts (J4, J8) against baseline.

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/fast_loop.py
git commit -m "feat: PTH pads block all layers — prevents trace-through-connector shorts"
```

---

### Task 2: BGA Fanout Traces as Hard Obstacles (~108 shorts)

BGA fanout escape traces exist in the output but the general router doesn't see them as obstacles. The grid router routes right through them inside `net_excluded` zones.

**Files:**
- Modify: `crates/router/src/router.rs:183-192` (after fanout, before grid routing)
- Modify: `crates/router/src/grid_router.rs` (route_design_grid signature or pre-painting)

- [ ] **Step 1: Pass fanout traces to grid_router for painting as hard obstacles**

In `crates/router/src/router.rs`, after `let fanout = detect_and_fanout_bgas(design);` (line 183), the fanout traces need to be passed to `route_design_grid()`. Modify the call at line 241:

Change `route_design_grid(design, config, &net_pins)` to also pass the fanout traces. The simplest approach: paint the fanout traces onto the grid inside `route_design_grid()` by accepting the fanout result.

Add to `route_design_grid` signature:
```rust
pub fn route_design_grid(
    design: &DesignGraph,
    config: &RoutingConfig,
    net_pins: &[(String, Vec<Point>)],
    fanout_traces: &[RouteResult],  // NEW: BGA escape traces to paint as hard obstacles
) -> RoutingResult {
```

Update all call sites (lines 241, 248, etc.) to pass `&fanout.traces`.

- [ ] **Step 2: Paint fanout traces as blocked (not trace_blocked) in route_design_grid**

In `crates/router/src/grid_router.rs`, in `route_design_grid()`, after painting component obstacles and before the iteration loop, add:

```rust
    // Paint BGA fanout escape traces as HARD component obstacles.
    // The general router cannot cross these — they're fixed infrastructure.
    for ft in fanout_traces {
        let layer = match ft.layer.as_str() {
            "B.Cu" => 1usize,
            _ => 0usize,
        };
        let half_w = ft.width / 2.0 + config.clearance;
        grid.paint_trace_path(&ft.points, half_w, layer);
    }
```

Note: `paint_trace_path` uses `block_cell` (component blocking), not `block_trace_cell` — so these traces are hard obstacles that `net_excluded` cannot override.

Also paint them onto each `iter_grid` at the start of each iteration (after `iter_grid.paint_obstacles()`):
```rust
        for ft in fanout_traces {
            let layer = match ft.layer.as_str() { "B.Cu" => 1, _ => 0 };
            let half_w = ft.width / 2.0 + config.clearance;
            iter_grid.paint_trace_path(&ft.points, half_w, layer);
        }
```

- [ ] **Step 3: Run tests**

```bash
cargo test -p pcb-router --lib -- --nocapture
```

- [ ] **Step 4: Run pipeline**

```bash
cargo build -p pcb-router --bin route --release && \
scripts/kicad/.venv/bin/python3 scripts/kicad/fast_loop.py --rounds 2 2>&1 | grep -E "(Failed|DRC:|shorting|tracks_crossing)"
```

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/router.rs crates/router/src/grid_router.rs
git commit -m "feat: BGA fanout traces painted as hard obstacles — general router can't cross"
```

---

### Task 3: Shrink net_excluded for BGA-Escaped Nets

For nets that have BGA escape points, the routing starts from the escape via — not the pad inside the body. The 2mm `net_excluded` zone around BGA pads is unnecessary and creates crossings.

**Files:**
- Modify: `crates/router/src/grid_router.rs` (per-net escape setup, around line 1557-1572)
- Modify: `crates/router/src/grid_router.rs` (route_design_grid to accept escape_points)

- [ ] **Step 1: Pass escape_points to route_design_grid**

Add `escape_points: &HashMap<String, Vec<Point>>` parameter to `route_design_grid()`. Pass `&fanout.escape_points` from `router.rs`.

- [ ] **Step 2: Skip net_excluded for pins with escape points**

In the per-net escape setup (around line 1557), where we iterate over pins and call `exclude_for_net()` + the 20-cell radius:

```rust
            for pin in pins {
                // If this net has BGA escape points, skip escape zone setup
                // for pins INSIDE the BGA body (they route from the escape via).
                let has_escape = escape_points.get(net_name)
                    .map_or(false, |pts| !pts.is_empty());
                if has_escape {
                    // Only set up escape zones for pins NOT in the BGA body
                    // (the escape vias at the body boundary).
                    let is_escape_via = escape_points.get(net_name)
                        .map_or(false, |pts| pts.iter().any(|ep| ep.distance_to(pin) < 1.0));
                    if !is_escape_via {
                        continue; // Skip BGA internal pads
                    }
                }
                // ... existing obstacle + exclude_for_net code ...
```

- [ ] **Step 3: Run tests + pipeline**

```bash
cargo test -p pcb-router --lib -- --nocapture
cargo build -p pcb-router --bin route --release && \
scripts/kicad/.venv/bin/python3 scripts/kicad/fast_loop.py --rounds 2 2>&1 | grep -E "(Failed|DRC:|shorting)"
```

- [ ] **Step 4: Commit**

```bash
git add crates/router/src/grid_router.rs crates/router/src/router.rs
git commit -m "feat: skip net_excluded inside BGA body for escaped nets"
```

---

### Task 4: Ethernet Diff Pair Layer Assignment (~20 shorts)

ETH_TXP/TXN cross ETH_RXP/RXN on B.Cu. Fix: assign preferred layers per net.

**Files:**
- Modify: `crates/router/src/grid_router.rs` (per-net routing, direction penalty)

- [ ] **Step 1: Add per-net preferred layer**

In the per-net routing loop, before the RMST edge loop, detect ethernet nets and set a preferred layer:

```rust
            // Diff pair layer assignment: ETH_TX on F.Cu, ETH_RX on B.Cu.
            let preferred_layer: Option<u8> = if net_name.starts_with("ETH_TX") {
                Some(0) // F.Cu
            } else if net_name.starts_with("ETH_RX") {
                Some(1) // B.Cu
            } else {
                None
            };
            iter_grid.set_preferred_layer(preferred_layer);
```

Add `preferred_layer: Option<u8>` field to `GridMap` and a setter. In the A* direction penalty calculation, when `preferred_layer` is set and the current layer doesn't match, add a heavy penalty:

```rust
            // Preferred layer penalty: if this net should be on a specific layer,
            // penalize ALL moves on the wrong layer (not just direction).
            let layer_penalty = match grid.preferred_layer {
                Some(pref) if state.layer != pref => ORTHO_COST * 3, // 3x per cell
                _ => 0,
            };
```

Add `layer_penalty` to `new_g`.

- [ ] **Step 2: Run pipeline and check ETH shorts**

```bash
cargo build -p pcb-router --bin route --release && \
scripts/kicad/.venv/bin/python3 scripts/kicad/fast_loop.py --rounds 1 2>&1 | grep -E "(DRC:|shorting)"
```

- [ ] **Step 3: Commit**

```bash
git add crates/router/src/grid_router.rs
git commit -m "feat: diff pair layer assignment — ETH_TX on F.Cu, ETH_RX on B.Cu"
```

---

### Task 5: BGA Escape Corridor Exclusion (~11 shorts)

pwr.C12 sits in the BGA escape path. Add BGA escape corridors as exclusion zones for the placer.

**Files:**
- Modify: `scripts/kicad/fast_loop.py` (compute BGA escape corridors, pass to placer)
- Modify: `scripts/kicad/placer/fast_grad.py` (already has exclusion_zones support)

- [ ] **Step 1: Compute BGA escape corridors in fast_loop.py**

In `fast_loop.py`, after computing `cart_excl` (cartouche exclusion), add BGA escape corridors. For each BGA component in constraints, create a rectangular corridor extending from the body outward:

```python
        # BGA escape corridor exclusion zones: prevent placing components
        # in the path where BGA traces need to escape.
        bga_corridors = []
        for mc in pi.module_constraints:
            # Skip — modules aren't BGAs
            pass
        # For BGA ICs (detected from footprint name containing "BGA"):
        for i, ref in enumerate(pi.comp_refs):
            if "BGA" in pi.comp_footprints[i].upper():
                w, h = pi.comp_widths[i], pi.comp_heights[i]
                # Add 4 corridors: one per escape direction
                corridor_w = 5.0  # 5mm corridor width
                corridor_len = 15.0  # 15mm corridor length
                cx, cy = positions.get(ref, (cfg.width/2, cfg.height/2))
                # Up corridor
                bga_corridors.append((cx - corridor_w/2, cy - h/2 - corridor_len, corridor_w, corridor_len))
                # Down corridor
                bga_corridors.append((cx - corridor_w/2, cy + h/2, corridor_w, corridor_len))
                # Left corridor
                bga_corridors.append((cx - w/2 - corridor_len, cy - corridor_w/2, corridor_len, corridor_w))
                # Right corridor
                bga_corridors.append((cx + w/2, cy - corridor_w/2, corridor_len, corridor_w))

        all_excl = cart_excl + bga_corridors
        placed = place(pi, cfg, net_weights=net_weights, exclusion_zones_mm=all_excl)
```

- [ ] **Step 2: Run pipeline**

```bash
scripts/kicad/.venv/bin/python3 scripts/kicad/fast_loop.py --rounds 2 2>&1 | grep -E "(DRC:|shorting)"
```

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/fast_loop.py
git commit -m "feat: BGA escape corridor exclusion zones in placer"
```

---

### Task 6: Routing Congestion Heatmap Feedback (~50 shorts)

After routing, export congestion data and feed it back to the placer so it avoids placing components in routing corridors.

**Files:**
- Modify: `crates/router/src/grid_router.rs` (export congestion to stderr as JSON)
- Modify: `scripts/kicad/fast_loop.py` (parse congestion, pass to placer)
- Modify: `scripts/kicad/placer/fast_grad.py` (add congestion as density)

- [ ] **Step 1: Export congestion heatmap from router**

In `crates/router/src/grid_router.rs`, after the best result is found, output the congestion data as a JSON line to stderr. To keep it simple, output the board bounds + a downsampled grid (1mm resolution):

```rust
    // Export congestion heatmap for placer feedback (1mm resolution)
    if let Some(ref best) = best_result {
        let bin_size = 10; // 10 grid cells = 1mm at 0.1mm step
        let nx = ((grid.max_gx - grid.min_gx) as usize + bin_size) / bin_size;
        let ny = ((grid.max_gy - grid.min_gy) as usize + bin_size) / bin_size;
        let mut heatmap = vec![0u32; nx * ny];
        // Sum trace_blocked from the best iteration's final grid
        // (approximation: use current iter_grid as it represents the last iteration)
        for y in 0..ny {
            for x in 0..nx {
                let gx = grid.min_gx + (x * bin_size) as i32;
                let gy = grid.min_gy + (y * bin_size) as i32;
                let mut sum = 0u32;
                for l in 0..num_layers {
                    if let Some(idx) = grid.cell_index(gx, gy, l) {
                        sum += grid.blocked[idx] as u32;
                    }
                }
                heatmap[y * nx + x] = sum;
            }
        }
        let max_val = heatmap.iter().copied().max().unwrap_or(1).max(1);
        let normalized: Vec<f32> = heatmap.iter().map(|&v| v as f32 / max_val as f32).collect();
        eprintln!("CONGESTION_HEATMAP:{}:{}:{}:{}:{}",
            grid.min_gx as f64 * grid_step, grid.min_gy as f64 * grid_step,
            nx, ny,
            normalized.iter().map(|v| format!("{:.2}", v)).collect::<Vec<_>>().join(","));
    }
```

- [ ] **Step 2: Parse heatmap in fast_loop.py**

In `scripts/kicad/fast_loop.py`, after running the router, parse the `CONGESTION_HEATMAP:` line from stderr:

```python
        # Extract routing congestion heatmap for placer feedback
        congestion_heatmap = None
        for line in (result.stderr or "").splitlines():
            if line.startswith("CONGESTION_HEATMAP:"):
                parts = line.split(":")
                if len(parts) >= 6:
                    origin_x, origin_y = float(parts[1]), float(parts[2])
                    nx, ny = int(parts[3]), int(parts[4])
                    values = [float(v) for v in parts[5].split(",")]
                    congestion_heatmap = {
                        "origin_x": origin_x, "origin_y": origin_y,
                        "nx": nx, "ny": ny, "values": values,
                    }
```

Pass it to the placer in the next round:
```python
        placed = place(pi, cfg, net_weights=net_weights, exclusion_zones_mm=all_excl,
                       congestion_heatmap=congestion_heatmap)
```

- [ ] **Step 3: Use heatmap in placer density**

In `scripts/kicad/placer/fast_grad.py`, in `density_bell_grad()`, after computing `density` and before the exclusion zone fill, add the congestion heatmap as additional density:

```python
    # Add routing congestion as virtual density (from previous round)
    if congestion_heatmap is not None:
        ch = congestion_heatmap
        for cy in range(ch["ny"]):
            for cx in range(ch["nx"]):
                val = ch["values"][cy * ch["nx"] + cx]
                if val > 0.3:  # Only penalize significantly congested areas
                    # Map congestion grid coords to density bin coords
                    wx = (ch["origin_x"] + cx * 1.0) * MM_TO_UM  # 1mm congestion bins
                    wy = (ch["origin_y"] + cy * 1.0) * MM_TO_UM
                    bx = int(wx / bin_size_um)
                    by = int(wy / bin_size_um)
                    if 0 <= bx < Mx and 0 <= by < My:
                        density[by, bx] = max(density[by, bx], val)
```

Thread the `congestion_heatmap` parameter through `place_fast()` and `place()`.

- [ ] **Step 4: Run full pipeline (3 rounds)**

```bash
scripts/kicad/.venv/bin/python3 scripts/kicad/fast_loop.py --rounds 3 2>&1 | grep -E "(Round|Failed|DRC:|shorting|tracks_crossing)"
```

Verify: shorts decrease across rounds as placer learns from congestion.

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/grid_router.rs scripts/kicad/fast_loop.py scripts/kicad/placer/fast_grad.py scripts/kicad/placer/fast_placer.py scripts/kicad/place_from_designgraph.py
git commit -m "feat: routing congestion heatmap feedback to placer"
```

---

### Task 7: Integration Test

- [ ] **Step 1: Verify baseline (0 shorts without routing)**

```bash
scripts/kicad/.venv/bin/python3 scripts/kicad/fast_loop.py --rounds 1 --skip-route 2>&1 | grep "DRC:"
```
Expected: `0S`

- [ ] **Step 2: Full pipeline — 3 rounds**

```bash
scripts/kicad/.venv/bin/python3 scripts/kicad/fast_loop.py --rounds 3 2>&1 | tee /tmp/zero-shorts-results.txt | grep -E "(Round|Failed|DRC:|violations|BEST|shorting|tracks_crossing)"
```

Document the final numbers.

- [ ] **Step 3: Commit + push**

```bash
git add -A && git commit -m "test: zero shorts pipeline verification" && git push
```
