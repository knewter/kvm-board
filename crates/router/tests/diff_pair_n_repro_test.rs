//! Repro of the kehVM 0S/3U diff-pair-N escape failure as a router-level
//! unit test.
//!
//! Loads `tests/fixtures/kehvm_diff_pair_n_input.json` (extracted from a
//! real bench run), invokes `bga_fanout_pass` followed by
//! `route_all_nets_3d_with_overrides_and_suppression` (mirroring the
//! routing-only portion of `route_design_v2`), and reports which nets
//! failed to route.
//!
//! Goal: a fast iteration loop for fixes targeting the 3-N-fail plateau
//! (HDMID0N / HDMID1N / HDMICN), without paying the 13-minute
//! `pipeline:zero` placer + DRC + finalize cost on every attempt.
//!
//! Run with:
//!     cargo test -p pcb-router --test diff_pair_n_repro_test -- --ignored --nocapture
//!
//! Marked `#[ignore]` because the routing pass on a real fixture is
//! slower than typical unit tests (expect 30-300s).

mod common;
use pcb_router::bga_fanout::bga_fanout_pass;
use pcb_router::geometry::Point;
use pcb_router::obstacles::{LayeredObstacles, Obstacle};
use pcb_router::router::{
    route_all_nets_3d_with_overrides_and_suppression, EscapeOverride, RoutingConfig,
};
use serde_json::Value;
use std::collections::{HashMap, HashSet};
use std::path::PathBuf;
use std::time::Instant;

fn fixture_path() -> PathBuf {
    let mut p = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    p.push("tests");
    p.push("fixtures");
    p.push("kehvm_diff_pair_n_input.json");
    p
}

#[test]
#[ignore]
fn diff_pair_n_kehvm_fixture_routes_all_nets() {
    let raw = std::fs::read_to_string(fixture_path()).expect("read fixture");
    let v: Value = serde_json::from_str(&raw).expect("parse fixture JSON");
    let pads_obj = v.as_object().expect("top-level object");

    // ── Build RoutingConfig ─────────────────────────────────────
    let mut config = RoutingConfig::default();
    config.multilayer = true;
    config.signal_layers = vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()];
    config.stackup = common::synthetic_4layer_stackup();
    config.num_signal_layers = config.stackup.num_layers;
    config.cost_model = common::synthetic_4layer_cost_model();
    config.trace_width = 0.10;
    config.clearance = 0.09;
    config.bga_vip_diameter = 0.25;
    config.bga_vip_drill = 0.15;

    // BGA escape clearance from fixture
    if let Some(arr) = pads_obj
        .get("__bga_escape_clearance__")
        .and_then(|v| v.as_array())
    {
        if let Some(inner) = arr.first().and_then(|v| v.as_array()) {
            if let Some(c) = inner.first().and_then(|v| v.as_f64()) {
                config.bga_escape_clearance = Some(c);
            }
        }
    }

    // Diff pairs from fixture (4-element form: [p, n, gap, allow_swap])
    let mut diff_pairs: Vec<(String, String, f64)> = Vec::new();
    if let Some(arr) = pads_obj.get("__diff_pairs__").and_then(|v| v.as_array()) {
        for entry in arr {
            if let Some(t) = entry.as_array() {
                if t.len() >= 3 {
                    let p = t[0].as_str().map(String::from);
                    let n = t[1].as_str().map(String::from);
                    let gap = t[2].as_f64();
                    if let (Some(p), Some(n), Some(gap)) = (p, n, gap) {
                        diff_pairs.push((p, n, gap));
                    }
                }
            }
        }
    }
    config.diff_pairs = diff_pairs.clone();

    // Pad-positions table (signal nets) + obstacles (pad_obstacles)
    let mut pad_positions: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    let mut all_obstacles: Vec<Obstacle> = Vec::new();
    let inflate = config.clearance + config.trace_width / 2.0;

    for (key, value) in pads_obj.iter() {
        if key.starts_with("__bga_escape_clearance__")
            || key == "__diff_pairs__"
            || key == "__sibling_nets__"
            || key == "__layer_prefs__"
            || key == "__pad_refs__"
        {
            continue;
        }
        let arr = match value.as_array() {
            Some(a) => a,
            None => continue,
        };
        let pts: Vec<(f64, f64, f64, f64, u8, u8, f64)> = arr
            .iter()
            .filter_map(|p| p.as_array())
            .filter(|p| p.len() >= 5)
            .map(|p| {
                (
                    p[0].as_f64().unwrap_or(0.0),
                    p[1].as_f64().unwrap_or(0.0),
                    p[2].as_f64().unwrap_or(0.15),
                    p[3].as_f64().unwrap_or(0.15),
                    p[4].as_u64().unwrap_or(255) as u8,
                    p.get(5).and_then(|x| x.as_u64()).unwrap_or(0) as u8,
                    p.get(6).and_then(|x| x.as_f64()).unwrap_or(0.0),
                )
            })
            .collect();
        if pts.is_empty() {
            continue;
        }

        if key.starts_with("__pad_obstacle__") {
            // Static obstacle for this net (already-routed e.g. plane drop).
            let net = key.trim_start_matches("__pad_obstacle__").to_string();
            for &(cx, cy, hw, hh, layer, _shape, _rratio) in &pts {
                all_obstacles.push(Obstacle {
                    x_min: cx - hw - inflate,
                    y_min: cy - hh - inflate,
                    x_max: cx + hw + inflate,
                    y_max: cy + hh + inflate,
                    net: net.clone(),
                    layer,
                });
            }
        } else {
            pad_positions.insert(key.clone(), pts);
        }
    }
    config.pad_positions = Some(pad_positions.clone());

    // BGA-source nets: any signal net whose first pad touches U5's BGA pad
    // grid. Heuristic: nets named HDMI* or CSI* are TC358743 BGA pads in this
    // fixture. Future work: derive from component->net mapping.
    let mut bga_pad_nets: HashSet<String> = HashSet::new();
    for name in pad_positions.keys() {
        if name.starts_with("HDMID") || name.starts_with("HDMIC") || name.starts_with("CSI_") {
            bga_pad_nets.insert(name.clone());
        }
    }
    config.bga_pad_nets = bga_pad_nets.clone();

    // Build net_pins: 2-pin nets (BGA pad + connector pad). For multi-pin
    // nets (>2), keep all points; route_all builds the MST.
    let mut net_pins: Vec<(String, Vec<Point>)> = Vec::new();
    let mut pad_pos_sorted: Vec<(&String, &Vec<(f64, f64, f64, f64, u8, u8, f64)>)> =
        pad_positions.iter().collect();
    pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));
    for (name, pts) in pad_pos_sorted {
        let points: Vec<Point> = pts
            .iter()
            .map(|&(x, y, _hw, _hh, layer, _, _)| Point::with_layer(x, y, layer))
            .collect();
        net_pins.push((name.clone(), points));
    }

    // Plane map: in this fixture GND/+3V3/+1V2/+2V5 are plane-backed
    // (the pad_obstacle prefix marks them as already-handled).
    let plane_map: HashMap<String, String> =
        [("GND", "In2.Cu"), ("+3V3", "In3.Cu"), ("+1V2", "In4.Cu")]
            .iter()
            .map(|(n, l)| (n.to_string(), l.to_string()))
            .collect();

    // ── 1. BGA fanout pass ─────────────────────────────────────
    let bga_escape_clearance = config.bga_escape_clearance.unwrap_or(0.09);
    let mut fanout_obs = LayeredObstacles::new(all_obstacles.clone());
    let t0 = Instant::now();
    let fanout_result = bga_fanout_pass(
        &pad_positions,
        &bga_pad_nets,
        &mut fanout_obs,
        &config.stackup,
        &plane_map,
        &diff_pairs,
        config.trace_width,
        bga_escape_clearance,
    );
    eprintln!(
        "  bga_fanout: {} escapes in {:.1}s",
        fanout_result.escapes.len(),
        t0.elapsed().as_secs_f64()
    );

    // Build escape_overrides from the fanout escapes.
    let mut escape_overrides: HashMap<String, EscapeOverride> = HashMap::new();
    for escape in &fanout_result.escapes {
        escape_overrides
            .entry(escape.net_name.clone())
            .or_insert(EscapeOverride {
                x: escape.escape_position.0,
                y: escape.escape_position.1,
                inner_layer: escape.inner_layer,
                stacked_to_layer: escape.stacked_to_layer,
            });
    }

    // ── 2. Main routing pass ───────────────────────────────────
    let t1 = Instant::now();
    let result = route_all_nets_3d_with_overrides_and_suppression(
        &net_pins,
        &all_obstacles,
        &config,
        None,
        &escape_overrides,
        None,
    );
    let route_secs = t1.elapsed().as_secs_f64();

    // ── 3. Report ───────────────────────────────────────────────
    let total = net_pins.len();
    let succeeded = total - result.failed.len();
    eprintln!("\n=== kehVM diff-pair-N repro ===");
    eprintln!(
        "  total nets {}, succeeded {}, failed {} in {:.1}s",
        total,
        succeeded,
        result.failed.len(),
        route_secs
    );
    eprintln!(
        "  routes {}, vias {}",
        result.routes.len(),
        result.vias.len()
    );

    let target_n_nets: HashSet<&str> = ["HDMID0N", "HDMID1N", "HDMID2N", "HDMICN"]
        .iter()
        .copied()
        .collect();
    eprintln!("\n  HDMI N-side outcomes:");
    let failed_set: HashSet<&String> = result.failed.iter().collect();
    for n in &target_n_nets {
        let s = if failed_set.contains(&n.to_string()) {
            "FAIL"
        } else {
            "ok  "
        };
        eprintln!("    {} {}", s, n);
    }

    eprintln!("\n  All failures ({}):", result.failed.len());
    let mut failed_sorted: Vec<&String> = result.failed.iter().collect();
    failed_sorted.sort();
    for n in &failed_sorted {
        eprintln!("    - {}", n);
    }

    let kehvm_repro = ["HDMID0N", "HDMID1N", "HDMICN"]
        .iter()
        .all(|n| failed_set.contains(&n.to_string()));
    if kehvm_repro {
        eprintln!("\n  REPRO CONFIRMED: HDMID0N/D1N/HDMICN all failed (matches 0S/3U pattern)");
    } else {
        eprintln!("\n  REPRO NOT MATCHED — failures don't match 3-N-fail kehVM pattern");
    }
}
