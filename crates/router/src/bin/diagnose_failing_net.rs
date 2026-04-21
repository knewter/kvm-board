//! Diagnostic binary: trace why a specific net fails to route.
//!
//! Usage: `cargo run -p pcb-router --bin diagnose_failing_net -- <NET_NAME>`

use std::collections::{HashMap, HashSet, VecDeque};
use std::path::PathBuf;

use serde_json::Value;

use pcb_router::astar_3d::{pack, search, state_layer, unpack};
use pcb_router::geometry::{CostModel, Point, Stackup};
use pcb_router::obstacles::{LayeredObstacles, Obstacle};
use pcb_router::vg_3d::ProductGraph;

// This binary assumes a 4-layer stackup (F.Cu/In1.Cu/In2.Cu/B.Cu).
// Uses Stackup::synthetic_4layer() for the standard fixture.
const NUM_LAYERS: usize = 4;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let target_net = args.get(1).cloned().unwrap_or_else(|| "CSI_CKN".into());

    let fixture_path: PathBuf = [
        "crates",
        "router",
        "tests",
        "fixtures",
        "real_board_route_input.json",
    ]
    .iter()
    .collect();
    let raw = std::fs::read_to_string(&fixture_path)
        .unwrap_or_else(|e| panic!("read fixture {:?}: {}", fixture_path, e));
    let v: Value = serde_json::from_str(&raw).expect("parse fixture JSON");
    let pads_obj = v["pad_positions"].as_object().expect("pad_positions");

    let routing_defaults = v["routing_defaults"]
        .as_object()
        .cloned()
        .unwrap_or_default();
    let clearance = routing_defaults
        .get("clearance")
        .and_then(|x| x.as_f64())
        .unwrap_or(0.15);
    let trace_width = routing_defaults
        .get("trace_width")
        .and_then(|x| x.as_f64())
        .unwrap_or(0.20);
    let inflate = clearance + trace_width / 2.0;

    let metadata_keys: HashSet<&str> = ["__sibling_nets__", "__layer_prefs__"]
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
    let global_lo = LayeredObstacles::new(all_obstacles);

    let arr = pads_obj
        .get(&target_net)
        .and_then(|v| v.as_array())
        .unwrap_or_else(|| panic!("net {} not found in fixture", target_net));
    if arr.len() < 2 {
        panic!("net {} has fewer than 2 pads", target_net);
    }
    let p0 = arr[0].as_array().expect("pad[0]");
    let p1 = arr[1].as_array().expect("pad[1]");
    let src = Point::new(p0[0].as_f64().unwrap(), p0[1].as_f64().unwrap());
    let tgt = Point::new(p1[0].as_f64().unwrap(), p1[1].as_f64().unwrap());
    let src_pad_layer = p0.get(4).and_then(|x| x.as_u64()).unwrap_or(255) as u8;
    let tgt_pad_layer = p1.get(4).and_then(|x| x.as_u64()).unwrap_or(255) as u8;

    eprintln!("=== diagnose {} ===", target_net);
    eprintln!("src: ({:.3}, {:.3}) layer={}", src.x, src.y, src_pad_layer);
    eprintln!("tgt: ({:.3}, {:.3}) layer={}", tgt.x, tgt.y, tgt_pad_layer);
    let distance = ((tgt.x - src.x).powi(2) + (tgt.y - src.y).powi(2)).sqrt();
    eprintln!("distance: {:.3} mm", distance);

    // Spatial filter (matches route_one_net_3d).
    let bbox_x_min = src.x.min(tgt.x);
    let bbox_y_min = src.y.min(tgt.y);
    let bbox_x_max = src.x.max(tgt.x);
    let bbox_y_max = src.y.max(tgt.y);
    let bbox_diag =
        ((bbox_x_max - bbox_x_min).powi(2) + (bbox_y_max - bbox_y_min).powi(2)).sqrt();
    let margin = (bbox_diag * 0.5).max(5.0);
    eprintln!(
        "bbox: ({:.3}, {:.3})..({:.3}, {:.3})",
        bbox_x_min, bbox_y_min, bbox_x_max, bbox_y_max
    );
    eprintln!("margin: {:.3} mm (diag={:.3})", margin, bbox_diag);

    let local =
        global_lo.filtered_to_bbox(bbox_x_min, bbox_y_min, bbox_x_max, bbox_y_max, margin);
    eprintln!("obstacles after filter: {}", local.all_obstacles().len());
    let mut per_layer_counts = [0usize; NUM_LAYERS];
    let mut all_layer_count = 0usize;
    for o in local.all_obstacles() {
        if (o.layer as usize) < NUM_LAYERS {
            per_layer_counts[o.layer as usize] += 1;
        } else {
            all_layer_count += 1;
        }
    }
    eprintln!(
        "  per layer: F={}, In1={}, In2={}, B={}, ALL={}",
        per_layer_counts[0],
        per_layer_counts[1],
        per_layer_counts[2],
        per_layer_counts[3],
        all_layer_count
    );
    let own_net_count = local
        .all_obstacles()
        .iter()
        .filter(|o| o.net == target_net)
        .count();
    eprintln!("  own-net obstacles in filter: {}", own_net_count);

    // Build product graph (same call as route_one_net_3d).
    let stackup = Stackup::synthetic_4layer();
    let cm = CostModel::from_stackup(&Stackup::synthetic_4layer());
    let graph = ProductGraph::build(src, tgt, &local, &stackup, Some(&target_net), &cm, 0.05);
    eprintln!("VG nodes: {}", graph.nodes.len());
    eprintln!(
        "  node[0] = ({:.3}, {:.3})  (expected src)",
        graph.nodes[0].x, graph.nodes[0].y
    );
    eprintln!(
        "  node[1] = ({:.3}, {:.3})  (expected tgt)",
        graph.nodes[1].x, graph.nodes[1].y
    );

    // Per-layer edge counts for src (node 0) and tgt (node 1).
    for layer in 0..NUM_LAYERS as u8 {
        let src_edges = graph.layer_adj[layer as usize][0].len();
        let tgt_edges = graph.layer_adj[layer as usize][1].len();
        eprintln!(
            "layer {}: src_edges={}, tgt_edges={}",
            layer, src_edges, tgt_edges
        );
    }
    // Via edges at src and tgt
    for layer in 0..NUM_LAYERS as u8 {
        let src_vias = graph
            .via_edges
            .get(&(0u32, layer))
            .map(|v| v.len())
            .unwrap_or(0);
        let tgt_vias = graph
            .via_edges
            .get(&(1u32, layer))
            .map(|v| v.len())
            .unwrap_or(0);
        eprintln!(
            "  via edges at src layer {}: {}, at tgt layer {}: {}",
            layer, src_vias, layer, tgt_vias
        );
    }

    // Candidate entry/exit layers
    let pad_layers = |pad_layer: u8| -> Vec<u8> {
        if (pad_layer as usize) < NUM_LAYERS {
            vec![pad_layer]
        } else {
            (0..NUM_LAYERS as u8).collect()
        }
    };
    let src_layers = pad_layers(src_pad_layer);
    let tgt_layers = pad_layers(tgt_pad_layer);
    eprintln!("src candidate layers: {:?}", src_layers);
    eprintln!("tgt candidate layers: {:?}", tgt_layers);

    // BFS reachability + A* per (src_layer, tgt_layer).
    let mut any_path_found = false;
    let mut tgt_reachable_any = false;
    let mut min_g_to_tgt: Option<f64> = None;

    for &sl in &src_layers {
        let start = pack(0, sl);
        let mut visited: HashSet<u32> = HashSet::new();
        let mut queue: VecDeque<u32> = VecDeque::new();
        visited.insert(start);
        queue.push_back(start);
        let mut tgt_reached_layers: HashMap<u8, bool> = HashMap::new();
        while let Some(cur) = queue.pop_front() {
            let (cur_node, cur_layer) = unpack(cur);
            if cur_node == 1 {
                tgt_reached_layers.entry(cur_layer).or_insert(true);
            }
            for edge in &graph.layer_adj[cur_layer as usize][cur_node as usize] {
                let nb = pack(edge.to, cur_layer);
                if visited.insert(nb) {
                    queue.push_back(nb);
                }
            }
            if let Some(ves) = graph.via_edges.get(&(cur_node, cur_layer)) {
                for ve in ves {
                    let nb = pack(cur_node, ve.to_layer);
                    if visited.insert(nb) {
                        queue.push_back(nb);
                    }
                }
            }
        }
        eprintln!(
            "from (src, layer={}): reached {} states total",
            sl,
            visited.len()
        );
        let reached_layers: HashSet<u8> = visited.iter().map(|&s| state_layer(s)).collect();
        let mut reached_sorted: Vec<u8> = reached_layers.into_iter().collect();
        reached_sorted.sort();
        eprintln!("  reached layers: {:?}", reached_sorted);
        let mut tgt_layers_sorted: Vec<u8> = tgt_reached_layers.keys().copied().collect();
        tgt_layers_sorted.sort();
        eprintln!("  tgt reached at layers: {:?}", tgt_layers_sorted);
        if !tgt_layers_sorted.is_empty() {
            tgt_reachable_any = true;
        }

        // Also: how many edges does node 0 (src) have on this layer?
        let sl_edges = graph.layer_adj[sl as usize][0].len();
        eprintln!("  src entry-layer {} on-layer edges: {}", sl, sl_edges);

        // A* per tgt layer combination.
        for &tl in &tgt_layers {
            match search(&graph, 0, sl, 1, tl, &cm, None, 0.0) {
                Some(path) => {
                    any_path_found = true;
                    min_g_to_tgt = Some(
                        min_g_to_tgt
                            .map(|c| c.min(path.g_cost))
                            .unwrap_or(path.g_cost),
                    );
                    eprintln!(
                        "  A*({},{}) -> cost={:.3} states={}",
                        sl,
                        tl,
                        path.g_cost,
                        path.states.len()
                    );
                }
                None => {
                    eprintln!("  A*({},{}) -> None", sl, tl);
                }
            }
        }
    }

    // Summary
    eprintln!();
    eprintln!("=== summary for {} ===", target_net);
    if any_path_found {
        eprintln!(
            "RESULT: at least one (sl,tl) combination produced a path. min_cost={:?}",
            min_g_to_tgt
        );
    } else if tgt_reachable_any {
        eprintln!(
            "RESULT: FAIL — tgt is BFS-reachable from src, but A* returned None for every (sl,tl) combination."
        );
        eprintln!(
            "        Suggests cost/heuristic bug (heuristic inadmissible? bend-cost negative? etc.)"
        );
    } else {
        eprintln!(
            "RESULT: FAIL — tgt is NOT reachable in the product graph from any src entry layer."
        );
        // Try to explain why.
        let mut src_total_on = 0usize;
        let mut src_total_via = 0usize;
        for layer in 0..NUM_LAYERS as u8 {
            src_total_on += graph.layer_adj[layer as usize][0].len();
            src_total_via += graph
                .via_edges
                .get(&(0u32, layer))
                .map(|v| v.len())
                .unwrap_or(0);
        }
        let mut tgt_total_on = 0usize;
        let mut tgt_total_via = 0usize;
        for layer in 0..NUM_LAYERS as u8 {
            tgt_total_on += graph.layer_adj[layer as usize][1].len();
            tgt_total_via += graph
                .via_edges
                .get(&(1u32, layer))
                .map(|v| v.len())
                .unwrap_or(0);
        }
        eprintln!(
            "        src total on-layer edges (all layers): {}, src total via edges: {}",
            src_total_on, src_total_via
        );
        eprintln!(
            "        tgt total on-layer edges (all layers): {}, tgt total via edges: {}",
            tgt_total_on, tgt_total_via
        );
        if src_total_on == 0 && src_total_via == 0 {
            eprintln!("        => src node is fully isolated (stuck inside obstacles?)");
        }
        if tgt_total_on == 0 && tgt_total_via == 0 {
            eprintln!("        => tgt node is fully isolated (stuck inside obstacles?)");
        }
    }
}
