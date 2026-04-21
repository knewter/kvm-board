//! Real board regression test for the 3D VG router.
//!
//! Loads the fixture dumped by `fast_loop.py --DUMP_ROUTER_INPUT=1` and
//! routes every signal net pair through the new `route_one_net_3d` entry
//! point. Asserts that at least 50% of nets route successfully — this is
//! the gate before Phase 6.2 (the cliff commit) flips production over.
//!
//! This test is `#[ignore]` because the fixture is large and the test takes
//! several seconds. Run explicitly with:
//!     cargo test -p pcb-router --test real_board_test -- --ignored --nocapture

use pcb_router::geometry::{CostModel, Stackup};
use pcb_router::obstacles::{LayeredObstacles, Obstacle};
use pcb_router::router::route_one_net_3d;
use serde_json::Value;
use std::collections::HashSet;
use std::path::PathBuf;

fn fixture_path() -> PathBuf {
    let mut p = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    p.push("tests");
    p.push("fixtures");
    p.push("real_board_route_input.json");
    p
}

#[test]
#[ignore]
fn real_board_routes_at_least_half_of_nets() {
    let path = fixture_path();
    let raw = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("could not read fixture {:?}: {}", path, e));
    let v: Value = serde_json::from_str(&raw).expect("parse fixture JSON");

    let pads_obj = v["pad_positions"].as_object().expect("pad_positions");

    let routing_defaults = v["routing_defaults"].as_object().cloned().unwrap_or_default();
    let clearance = routing_defaults
        .get("clearance")
        .and_then(|x| x.as_f64())
        .unwrap_or(0.15);
    let trace_width = routing_defaults
        .get("trace_width")
        .and_then(|x| x.as_f64())
        .unwrap_or(0.20);
    let inflate = clearance + trace_width / 2.0;

    // Build obstacles from EVERY pad in the fixture (signal + power + PTH).
    // Skip non-pad metadata keys like __sibling_nets__ and __layer_prefs__.
    let metadata_keys: HashSet<&str> = [
        "__sibling_nets__",
        "__layer_prefs__",
        "__diff_pairs__",
    ]
        .iter()
        .copied()
        .collect();

    let mut all_obstacles: Vec<Obstacle> = Vec::new();
    for (net_name, value) in pads_obj.iter() {
        if metadata_keys.contains(net_name.as_str()) {
            continue;
        }
        let arr = match value.as_array() {
            Some(a) => a,
            None => continue,
        };
        for pad in arr {
            let p = match pad.as_array() {
                Some(a) => a,
                None => continue,
            };
            if p.len() < 5 {
                continue;
            }
            let cx = p[0].as_f64().unwrap_or(0.0);
            let cy = p[1].as_f64().unwrap_or(0.0);
            let hw = p[2].as_f64().unwrap_or(0.15);
            let hh = p[3].as_f64().unwrap_or(0.15);
            let layer = p[4].as_u64().unwrap_or(255) as u8;
            all_obstacles.push(Obstacle {
                x_min: cx - hw - inflate,
                y_min: cy - hh - inflate,
                x_max: cx + hw + inflate,
                y_max: cy + hh + inflate,
                net: net_name.clone(),
                layer,
            });
        }
    }

    let lo = LayeredObstacles::new(all_obstacles);
    let stackup = Stackup::synthetic_4layer();
    let cm = CostModel::from_stackup(&stackup);

    // Route each signal net (≥2 pads, no __ prefix)
    let mut routable_nets: Vec<String> = pads_obj
        .iter()
        .filter(|(name, value)| {
            if name.starts_with("__") {
                return false;
            }
            if let Some(arr) = value.as_array() {
                arr.len() >= 2
            } else {
                false
            }
        })
        .map(|(name, _)| name.clone())
        .collect();
    routable_nets.sort();

    let mut succeeded = 0usize;
    let mut failed_nets: Vec<String> = Vec::new();

    for net_name in &routable_nets {
        let arr = pads_obj[net_name].as_array().unwrap();
        let p0 = arr[0].as_array().unwrap();
        let p1 = arr[1].as_array().unwrap();

        let src = (
            p0[0].as_f64().unwrap_or(0.0),
            p0[1].as_f64().unwrap_or(0.0),
            p0.get(4).and_then(|x| x.as_u64()).unwrap_or(255) as u8,
        );
        let tgt = (
            p1[0].as_f64().unwrap_or(0.0),
            p1[1].as_f64().unwrap_or(0.0),
            p1.get(4).and_then(|x| x.as_u64()).unwrap_or(255) as u8,
        );

        match route_one_net_3d(net_name, src, tgt, &lo, &stackup, &cm, trace_width, 0.05) {
            Some(_) => succeeded += 1,
            None => failed_nets.push(net_name.clone()),
        }
    }

    let total = routable_nets.len();
    let success_rate = if total == 0 {
        0.0
    } else {
        100.0 * succeeded as f64 / total as f64
    };
    println!(
        "real_board: total={total} succeeded={succeeded} failed={} success={:.1}%",
        failed_nets.len(),
        success_rate
    );
    if !failed_nets.is_empty() {
        let preview: Vec<&String> = failed_nets.iter().take(20).collect();
        println!("first failures: {:?}", preview);
    }

    assert!(total > 0, "fixture should have at least one routable net");
    // Gate bumped to 90% after the endpoint pad-escape fix (commit 4bff0b2)
    // achieved 40/40 = 100% on this fixture. 90% leaves ~4-net headroom for
    // variance, future obstacle changes, and incremental refactoring.
    assert!(
        success_rate >= 90.0,
        "success rate {:.1}% below 90% gate (succeeded={}, total={})",
        success_rate,
        succeeded,
        total
    );
}
