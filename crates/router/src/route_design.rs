use designgraph::DesignGraph;

use crate::bga_fanout::{bga_fanout_pass, substitute_multiball_escape_pins, BgaEscape};
use crate::collision_sweeps::*;
use crate::geometry::Point;
use crate::net_component_patch::*;
use crate::patch_hints::*;
use crate::rescue::*;
use crate::route_all::route_all_nets_3d_with_overrides_and_suppression;
use crate::route_one_net::*;
use crate::router::{
    add_missing_layer_transition_vias, board_edge_obstacles,
    build_rescue_obstacles_with_physical_layers, clear_plane_net_failures,
    committed_routes_from_result, drop_failed_net_geometry, drop_one_sided_dangling_vias,
    effective_trace_width_for_net, escape_site_avoid_obstacles, extend_route_results_from_route3d,
    final_geometry_sanitizer_enabled, final_trace_pad_sweep_enabled, final_via_track_sweep_enabled,
    guided_dist_2d, plane_access_history_seed, post_rescue_trace_via_sweep_enabled,
    rescue_geometry_validation_enabled, rescue_proxy_score_guard_enabled, signal_layer_index,
    via_span_signal_layer_indices,
};
use crate::routing_types::*;

/// Parse a pin reference string to extract the component ref.
///
/// Pin refs from the TOML parser are formatted as "alias.COMP.pinN".
/// The component ref is everything before the last dot.
///
/// Examples:
///   "pwr.U1.pin2" -> component_ref="pwr.U1", pin="pin2"
///   "R1.1" -> component_ref="R1", pin="1"
pub(crate) fn parse_pin_ref(pin_ref: &str) -> Option<(&str, &str)> {
    let last_dot = pin_ref.rfind('.')?;
    if last_dot == 0 || last_dot == pin_ref.len() - 1 {
        return None;
    }
    Some((&pin_ref[..last_dot], &pin_ref[last_dot + 1..]))
}

fn required_signal_bga_pad_count(
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    bga_pad_nets: &std::collections::HashSet<String>,
    plane_map: &std::collections::HashMap<String, String>,
) -> usize {
    let mut count = 0usize;
    for net_name in bga_pad_nets {
        if plane_map.contains_key(net_name.as_str()) {
            continue;
        }
        if let Some(pads) = pad_pos.get(net_name.as_str()) {
            count += pads
                .iter()
                .filter(|&&(_, _, hw, hh, layer, _, _)| layer == 0 && hw <= 0.20 && hh <= 0.20)
                .count();
        }
    }
    count
}

pub(crate) fn sync_failed_nets_with_fragmented_components(
    result: &mut RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    plane_map: &std::collections::HashMap<String, String>,
    label: &str,
) -> (usize, usize) {
    let fragmented = fragmented_routable_nets(result, pad_pos, config, plane_map);

    let before = result.failed.clone();
    result.failed.retain(|net| {
        if plane_map.contains_key(net) {
            return false;
        }
        fragmented.contains(net)
    });

    let mut added = 0usize;
    for net_name in fragmented {
        if !result.failed.contains(&net_name) {
            result.failed.push(net_name.clone());
            result.push_failure_record(
                net_name,
                RoutingEventKind::PartialRouteFailed,
                label,
                "net has multiple disconnected routed/pad components",
                None,
                Vec::new(),
            );
            added += 1;
        }
    }
    result.failed.sort();
    result.failed.dedup();

    let after: std::collections::HashSet<&str> =
        result.failed.iter().map(|net| net.as_str()).collect();
    let removed = before
        .iter()
        .filter(|net| !after.contains(net.as_str()))
        .count();
    if added > 0 || removed > 0 {
        eprintln!(
            "  {}: synced failed nets from component graph (+{}, -{})",
            label, added, removed
        );
    }
    (added, removed)
}

pub(crate) fn clear_resolved_failed_nets_with_fragmented_components(
    result: &mut RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    plane_map: &std::collections::HashMap<String, String>,
    label: &str,
) -> usize {
    let fragmented = fragmented_routable_nets(result, pad_pos, config, plane_map);
    let before_failed = result.failed.len();
    result.failed.retain(|net| {
        if plane_map.contains_key(net) {
            return false;
        }
        fragmented.contains(net)
    });
    let removed = before_failed - result.failed.len();
    if removed > 0 {
        eprintln!(
            "  {}: cleared {} resolved failed net marker(s) from component graph",
            label, removed
        );
    }
    removed
}

fn fragmented_routable_nets(
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    plane_map: &std::collections::HashMap<String, String>,
) -> std::collections::HashSet<String> {
    let mut fragmented = std::collections::HashSet::<String>::new();
    for net_name in pad_pos.keys() {
        if plane_map.contains_key(net_name) || !fragment_sync_routable_net(net_name) {
            continue;
        }
        let component_count = build_net_patch_components(net_name, result, pad_pos, config).len();
        if component_count > 1 {
            fragmented.insert(net_name.clone());
        }
    }
    fragmented
}

fn fragment_sync_routable_net(net_name: &str) -> bool {
    !net_name.starts_with("__pad_obstacle__") && !net_name.starts_with("__pth_obstacle__")
}

/// Route all nets in a design using visibility-graph A* with negotiation-based
/// congestion feedback.
///
/// Algorithm:
/// 1. Extract obstacles from the design
/// 2. Collect pin positions for each net
/// 3. For each negotiation iteration:
///    a. Build visibility graph with all pins + obstacle corners
/// Legacy entry point — delegates to V2 router engine.
pub fn route_design(design: &DesignGraph, config: &RoutingConfig) -> RoutingResult {
    route_design_v2(design, config)
}

/// Collect net pins using component-center positions from the placement.
/// Used when the caller didn't supply `config.pad_positions` (pure designgraph
/// path). BGA pads are not handled specially any more — the 3D router gets
/// the BGA discount via `config.bga_pad_nets`.
fn collect_net_pins(design: &DesignGraph) -> Vec<(String, Vec<Point>)> {
    let placement = match &design.placement {
        Some(p) => p,
        None => return Vec::new(),
    };

    let mut result = Vec::new();

    for net in &design.nets {
        let mut pins = Vec::new();
        for pin_ref in &net.pins {
            if let Some((comp_ref, _pin_name)) = parse_pin_ref(pin_ref) {
                if let Some(pos) = placement.positions.get(comp_ref) {
                    // Fallback path (no extracted pad positions): assume the
                    // component is on F.Cu, which matches the placeholder
                    // exporter (`(layer "F.Cu")` for every footprint). Without
                    // a layer hint pad_layer() returns 255 (LAYER_ALL) and the
                    // router treats the pin as PTH — overly permissive and
                    // a contributor to orphan via emission.
                    let point = Point::with_layer(pos.x, pos.y, 0);
                    if !pins.iter().any(|p: &Point| p.distance_to(&point) < 0.01) {
                        pins.push(point);
                    }
                }
            }
        }

        if pins.len() >= 2 {
            result.push((net.name.clone(), pins));
        }
    }

    result
}

/// V2 routing: continuous 3D product-graph router.
///
/// Uses `route_all_nets_3d` for general routing, plus
/// `power_vias::place_power_vias` for GND/power via drops.
pub fn route_design_v2(design: &DesignGraph, config: &RoutingConfig) -> RoutingResult {
    route_design_v2_with_debug(design, config, None)
}

/// V2 routing with optional debug SVG output directory.
pub fn route_design_v2_with_debug(
    design: &DesignGraph,
    config: &RoutingConfig,
    debug_dir: Option<&std::path::Path>,
) -> RoutingResult {
    // Plane-backed nets (e.g. GND on In2.Cu, +3V3 on In3.Cu) are connected
    // by copper planes plus the post-pass `power_vias::place_power_vias`,
    // not by the signal router. Non-plane power rails (+5V, +1V2, +1V8,
    // +2V5 on this board) ARE routed as signals by the 3D router with the
    // wider `config.power_trace_width`.
    let explicit_plane_map: std::collections::HashMap<String, String> = design
        .board
        .stackup
        .as_ref()
        .map(|stackup| {
            stackup
                .iter()
                .filter_map(|s| {
                    s.split_once(':')
                        .map(|(layer, net)| (net.to_string(), layer.to_string()))
                })
                .collect()
        })
        .unwrap_or_default();
    let mut plane_map = explicit_plane_map;
    if config.constraints.power_plane.infer_outer_ground_pour {
        if let Some(stackup) = design.board.stackup.as_ref() {
            let has_outer_ground_pours = stackup.iter().any(|entry| entry == "F.Cu")
                && stackup.iter().any(|entry| entry == "B.Cu");
            if has_outer_ground_pours {
                for net in &design.nets {
                    if is_ground_net(&net.name) {
                        plane_map
                            .entry(net.name.clone())
                            .or_insert_with(|| "F.Cu".to_string());
                    }
                }
            }
        }
    }
    let via_plane_map = plane_map.clone();

    // Full physical stack (signal + plane layers) in top→bottom order.
    // Used by shared access-site planning and by post-route validation.
    let all_layers: Vec<String> = design
        .board
        .stackup
        .as_ref()
        .map(|su| {
            su.iter()
                .map(|s| s.split(':').next().unwrap_or(s).to_string())
                .collect()
        })
        .unwrap_or_else(|| config.stackup.layer_names.clone());

    // 1. Build net_pins from pad positions when provided, otherwise fall back
    // to placement centers. BGA escape is now handled natively by the 3D
    // router via config.bga_pad_nets + bga_via_discount (Phase 7.2).
    let mut net_pins = if let Some(ref pad_pos) = config.pad_positions {
        // Determinism: HashMap::iter() order is non-deterministic across runs,
        // which leaks into routing order through the stable sort below and
        // produces different trace counts for identical inputs. Sort by net
        // name so net_pins is reproducible.
        let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
        pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));
        let mut pins: Vec<(String, Vec<Point>)> = pad_pos_sorted
            .iter()
            .filter_map(|(net, pts)| {
                if net.starts_with("__pad_obstacle__") || net.starts_with("__pth_obstacle__") {
                    return None;
                }
                if plane_map.contains_key((*net).as_str()) {
                    return None;
                }
                let points: Vec<Point> = pts
                    .iter()
                    .map(|&(x, y, _, _, layer, _, _)| Point::with_layer(x, y, layer))
                    .collect();
                if points.len() >= 2 {
                    Some(((*net).clone(), points))
                } else {
                    None
                }
            })
            .collect();
        let pad_nets: std::collections::HashSet<String> =
            pins.iter().map(|(n, _)| n.clone()).collect();
        let center_pins = collect_net_pins(design);
        for (net, pts) in center_pins {
            // Skip nets that already came from pad_positions, and skip
            // plane-backed nets (their connectivity is provided by the plane
            // and `power_vias::place_power_vias` post-pass — routing them as
            // signals would create dangling stubs).
            if !pad_nets.contains(&net) && !plane_map.contains_key(&net) {
                pins.push((net, pts));
            }
        }
        eprintln!(
            "  {} nets from pad positions, {} plane-backed nets skipped",
            pad_pos.len(),
            plane_map.len()
        );
        pins
    } else {
        collect_net_pins(design)
    };

    // 2. Build initial obstacles from pads.
    // Inflate pad obstacles by MAX trace-width clearance (power_trace_width
    // when wider than signal trace_width). A single initial obstacle set
    // is used for routing ALL nets — if we inflate by signal width, wide
    // power traces (+5V at 0.25mm) route too close to pads because their
    // obstacle AABB only guarantees signal clearance. Using the wider
    // clearance gives signals a tiny bit of extra margin (harmless) and
    // prevents power-trace-on-pad shorts (+5V ↔ R2 GND pad etc).
    let max_trace_width = config.trace_width.max(config.power_trace_width);
    let inflate = max_trace_width / 2.0 + config.clearance;
    #[allow(unused_mut)]
    let mut initial_obs: Vec<crate::obstacles::Obstacle> = Vec::new();
    let board_w = if config.board_width > 0.0 {
        config.board_width
    } else {
        design.board.width
    };
    let board_h = if config.board_height > 0.0 {
        config.board_height
    } else {
        design.board.height
    };
    let edge_keepout = config.board_edge_clearance + max_trace_width * 0.5;
    let edge_obstacles = board_edge_obstacles(board_w, board_h, edge_keepout);
    if !edge_obstacles.is_empty() {
        eprintln!(
            "  board-edge keepout: {:.3}mm copper clearance ({:.3}mm centerline wall)",
            config.board_edge_clearance, edge_keepout
        );
        initial_obs.extend(edge_obstacles);
    }
    if let Some(ref pad_pos) = config.pad_positions {
        // Determinism: sort pad iteration by net name so initial obstacle
        // ordering is reproducible across runs (A* tiebreaking is sensitive
        // to obstacle order when costs are equal).
        let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
        pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));
        // BGA balls need their pad XY reserved on inner signal layers
        // too, not just F.Cu — otherwise foreign nets routing on In1.Cu
        // can land traces on the BGA pad XY (which is exactly where this
        // net's fanout microvia lives), blocking later v3 / rescue from
        // dropping a stacked microvia at the pad. This was the root cause
        // of the TC358743 5-net escape failure (DDC_SDA's In1.Cu trace
        // ran through HDMID2P's pad column at y=46.87).
        //
        // The reservation must be tighter than the full pad on inner
        // layers, though — at 0.5mm BGA pitch, full-pad keepout on every
        // signal layer leaves no room between adjacent balls' escape
        // channels. Use the BGA microvia footprint (0.115mm hw + 0.07mm
        // clearance) for the inner reservation; F.Cu still gets full-pad
        // because the actual copper is there.
        let bga_microvia_hw = 0.115_f64;
        let bga_microvia_clearance = 0.07_f64;
        for (net, pads) in pad_pos_sorted {
            let net_is_bga = config
                .bga_pad_nets
                .contains(net.strip_prefix("__pad_obstacle__").unwrap_or(net.as_str()));
            for &(px, py, hw, hh, layer, _shape, _rratio) in pads {
                if hw < 0.05 && hh < 0.05 && !net.starts_with("__") {
                    continue;
                }
                let pad_inflate = if net.starts_with("__pth_obstacle__") {
                    inflate + crate::obstacles::pth_hole_clearance_extra(config.clearance)
                } else {
                    inflate
                };
                initial_obs.push(crate::obstacles::Obstacle::from_pad(
                    px,
                    py,
                    hw,
                    hh,
                    pad_inflate,
                    net,
                    layer,
                ));

                // BGA-ball pad: also register a tighter via-footprint
                // obstacle on every signal layer so foreign traces can't
                // sit on the pad XY at any depth.
                let pad_is_bga_ball =
                    net_is_bga && hw <= 0.20 && hh <= 0.20 && (hw - hh).abs() < 0.05;
                if pad_is_bga_ball {
                    initial_obs.push(crate::obstacles::Obstacle::from_pad(
                        px,
                        py,
                        bga_microvia_hw,
                        bga_microvia_hw,
                        bga_microvia_clearance,
                        net,
                        crate::obstacles::LAYER_ALL,
                    ));
                }
            }
        }
    }
    let avoid_site_obstacles = escape_site_avoid_obstacles(config);
    if !avoid_site_obstacles.is_empty() {
        eprintln!(
            "  escape-site avoid reservations: {}",
            avoid_site_obstacles.len()
        );
        initial_obs.extend(avoid_site_obstacles.iter().cloned());
    }

    // 2a. Shared access-site planning for plane-backed pads. The router
    // reserves the same microvia sites that `power_vias` will later try,
    // instead of guessing a narrower special-case keepout.
    let power_access_plan = if let Some(ref pad_pos) = config.pad_positions {
        crate::power_vias::plan_power_access_sites(
            pad_pos,
            &via_plane_map,
            &config.stackup,
            Some(&all_layers),
        )
    } else {
        crate::power_vias::PowerAccessPlan::default()
    };
    let plane_access_reservations_enabled = std::env::var("KVM_PLANE_ACCESS_RESERVATIONS")
        .map(|value| value != "0")
        .unwrap_or(true);
    let full_span_access_reservations = std::env::var("KVM_PLANE_ACCESS_RESERVATION_SPAN")
        .map(|value| value == "full")
        .unwrap_or(false);
    let reserve_all_access_sites = std::env::var("KVM_PLANE_ACCESS_RESERVE_ALL_SITES")
        .map(|value| value != "0")
        .unwrap_or(false);
    let project_access_physical_span = std::env::var("KVM_PLANE_ACCESS_PROJECT_PHYSICAL_SPAN")
        .map(|value| value != "0")
        .unwrap_or(false);
    let endpoint_access_reserve_full_envelope = std::env::var("KVM_PLANE_ACCESS_ENDPOINT_RESERVE")
        .map(|value| value != "drill")
        .unwrap_or(true);
    if plane_access_reservations_enabled {
        let outer_top = config
            .stackup
            .layer_names
            .first()
            .cloned()
            .unwrap_or_else(|| "F.Cu".to_string());
        let outer_bot = config
            .stackup
            .layer_names
            .last()
            .cloned()
            .unwrap_or_else(|| "B.Cu".to_string());
        let mut seen = std::collections::HashSet::new();
        let mut reserved = 0usize;
        for (pad_key, sites) in &power_access_plan.by_pad {
            let Some(net_name) = pad_key.split(':').next() else {
                continue;
            };
            let site_limit = if reserve_all_access_sites {
                sites.len()
            } else {
                sites.len().min(1)
            };
            for site in sites.iter().take(site_limit) {
                for (top, bot) in &site.via_layers {
                    let reserved_layers = if full_span_access_reservations {
                        via_span_signal_layer_indices(&config.stackup, &all_layers, top, bot)
                    } else {
                        let direct_layers: Vec<u8> = [top, bot]
                            .into_iter()
                            .filter_map(|layer_name| {
                                signal_layer_index(&config.stackup, layer_name)
                            })
                            .collect();
                        if project_access_physical_span {
                            let has_inner_signal = direct_layers.iter().any(|layer_idx| {
                                config
                                    .stackup
                                    .layer_names
                                    .get(*layer_idx as usize)
                                    .map(|layer_name| {
                                        layer_name != &outer_top && layer_name != &outer_bot
                                    })
                                    .unwrap_or(false)
                            });
                            if !has_inner_signal {
                                via_span_signal_layer_indices(
                                    &config.stackup,
                                    &all_layers,
                                    top,
                                    bot,
                                )
                            } else {
                                direct_layers
                            }
                        } else {
                            direct_layers
                        }
                    };
                    for layer_idx in reserved_layers {
                        let Some(layer_name) = config.stackup.layer_names.get(layer_idx as usize)
                        else {
                            continue;
                        };
                        if layer_name == &outer_top || layer_name == &outer_bot {
                            continue;
                        }
                        let key = (
                            net_name.to_string(),
                            (site.x * 10_000.0).round() as i64,
                            (site.y * 10_000.0).round() as i64,
                            layer_idx,
                        );
                        if !seen.insert(key) {
                            continue;
                        }
                        let reserve_r = if full_span_access_reservations {
                            site.pad_diameter * 0.5 + max_trace_width * 0.5 + site.clearance
                        } else if endpoint_access_reserve_full_envelope {
                            site.pad_diameter * 0.5 + max_trace_width * 0.5 + site.clearance
                        } else {
                            site.drill * 0.5 + 0.02
                        };
                        initial_obs.push(crate::obstacles::Obstacle::from_pad(
                            site.x, site.y, reserve_r, reserve_r, 0.0, net_name, layer_idx,
                        ));
                        reserved += 1;
                    }
                }
            }
        }
        eprintln!(
            "  access-site reservations: {} on signal layers ({}, {}{})",
            reserved,
            if full_span_access_reservations {
                "full-span"
            } else if endpoint_access_reserve_full_envelope {
                "endpoint-envelope"
            } else {
                "endpoint-drill"
            },
            if reserve_all_access_sites {
                "all-sites"
            } else {
                "selected-site"
            },
            if project_access_physical_span {
                ", physical-span-projection"
            } else {
                ", direct-layer-only"
            },
        );
    } else {
        eprintln!("  access-site reservations: disabled");
    }
    let mut routing_config = config.clone();
    if std::env::var("KVM_PLANE_ACCESS_SOFT_HISTORY")
        .map(|value| value != "0")
        .unwrap_or(false)
    {
        let strength = std::env::var("KVM_PLANE_ACCESS_SOFT_HISTORY_STRENGTH")
            .ok()
            .and_then(|value| value.parse::<f64>().ok())
            .unwrap_or(0.35);
        let radius = max_trace_width * 0.5 + config.clearance + config.via_diameter * 0.5;
        routing_config.initial_layer_history = plane_access_history_seed(
            &power_access_plan,
            &config.stackup,
            Some(&all_layers),
            0.2,
            radius,
            strength,
        );
        eprintln!(
            "  access-site soft history: {} cells (strength {:.2})",
            routing_config.initial_layer_history.len(),
            strength
        );
    }

    eprintln!(
        "  V2 router: {} nets, {} initial obstacles",
        net_pins.len(),
        initial_obs.len()
    );

    // 2b. Phase 1 Task 1.5: BGA fanout pre-pass. For every BGA-sourced
    // signal net, emit a microvia + stub that escapes the BGA pad onto
    // In1.Cu, and register an endpoint override so the downstream router
    // treats the escape point (not the BGA pad) as the starting pin.
    let mut escape_overrides: std::collections::HashMap<String, EscapeOverride> =
        std::collections::HashMap::new();
    let mut fanout_route_results: Vec<RouteResult> = Vec::new();
    let mut fanout_via_results: Vec<ViaResult> = Vec::new();
    let mut fanout_escapes: Vec<BgaEscape> = Vec::new();
    if let Some(ref pad_pos) = config.pad_positions {
        if !config.bga_pad_nets.is_empty() {
            let bga_escape_clearance = config.bga_escape_clearance.unwrap_or(0.09);
            // Build a working LayeredObstacles seeded with pad obstacles
            // that use the tighter BGA escape clearance so the microvia
            // via_fits check matches the physical geometry at 0.5mm
            // pitch. The main routing pass uses the wider default
            // clearance via the already-built `initial_obs`.
            // Use ONLY the microvia clearance (0.09mm) for BGA pad inflation,
            // NOT trace_width/2 + clearance (0.14mm). At 0.5mm BGA pitch:
            //   pad hw=0.15 + inflate=0.09 = 0.24mm keepout
            //   microvia keepout = 0.215mm
            //   gap = 0.5 - 0.24 - 0.215 = +0.045mm (fits!)
            // With trace inflate (0.14): gap = -0.005mm (collision — blocks all POFV!)
            let bga_inflate = bga_escape_clearance;
            let mut bga_obs_vec: Vec<crate::obstacles::Obstacle> = Vec::new();
            let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
            pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));
            for (net, pads) in &pad_pos_sorted {
                for &(px, py, hw, hh, layer, _shape, _rratio) in *pads {
                    if hw < 0.05 && hh < 0.05 && !net.starts_with("__") {
                        continue;
                    }
                    bga_obs_vec.push(crate::obstacles::Obstacle::from_pad(
                        px,
                        py,
                        hw,
                        hh,
                        bga_inflate,
                        net,
                        layer,
                    ));
                }
            }
            bga_obs_vec.extend(avoid_site_obstacles.iter().cloned());
            let mut fanout_obs = crate::obstacles::LayeredObstacles::new(bga_obs_vec);
            let fanout_result = bga_fanout_pass(
                pad_pos,
                &config.bga_pad_nets,
                &mut fanout_obs,
                &config.stackup,
                &plane_map,
                &config.diff_pairs,
                config.trace_width,
                bga_escape_clearance,
            );
            fanout_escapes = fanout_result.escapes.clone();
            routing_config.bga_escape_terminals = fanout_result
                .escapes
                .iter()
                .map(|escape| BgaEscapeTerminal {
                    net_name: escape.net_name.clone(),
                    pad_position: escape.pad_position,
                    escape_position: escape.escape_position,
                    fanout_layer: escape.fanout_layer,
                    inner_layer: escape.inner_layer,
                    via_padstack_idx: escape.via_padstack_idx,
                    mid_point: escape.mid_point,
                    stacked_to_layer: escape.stacked_to_layer,
                    stacked_via_padstack_idx: escape.stacked_via_padstack_idx,
                })
                .collect();
            let mut escape_counts_by_net = std::collections::HashMap::<String, usize>::new();
            for escape in &fanout_result.escapes {
                *escape_counts_by_net
                    .entry(escape.net_name.clone())
                    .or_default() += 1;
            }
            let multiball_escape_nets: std::collections::HashSet<String> = escape_counts_by_net
                .iter()
                .filter_map(
                    |(net, count)| {
                        if *count > 1 {
                            Some(net.clone())
                        } else {
                            None
                        }
                    },
                )
                .collect();
            let substituted =
                substitute_multiball_escape_pins(&mut net_pins, &fanout_result.escapes);
            if substituted > 0 {
                eprintln!(
                    "  BGA fanout: substituted {} multi-ball escape terminal(s) before global routing",
                    substituted
                );
            }
            // Stacked microvias are no longer physically emitted during
            // fanout. This counts candidate deeper exits; physical stacked
            // vias are emitted later only when a route actually starts on the
            // deeper layer.
            let stacked_count = fanout_result
                .escapes
                .iter()
                .filter(|e| e.stacked_to_layer.is_some())
                .count();
            let required_signal_bga_pads =
                required_signal_bga_pad_count(pad_pos, &config.bga_pad_nets, &plane_map);
            eprintln!(
                "  BGA fanout pre-pass: {} escapes emitted (of {} required signal BGA pad(s)), {} stacked escape candidate(s)",
                fanout_result.escapes.len(),
                required_signal_bga_pads,
                stacked_count,
            );

            let fanout_stitch_enabled = std::env::var("KVM_BGA_FANOUT_STITCH")
                .map(|value| value != "0")
                .unwrap_or(false);
            if fanout_stitch_enabled {
                // Multi-ball nets need their escaped balls stitched together
                // before the net-level escape override hands main routing a
                // single source. This is gated while we tune congestion costs:
                // naive stitches can consume scarce dense-package channels.
                let mut escapes_by_net =
                    std::collections::BTreeMap::<String, Vec<&BgaEscape>>::new();
                for escape in &fanout_result.escapes {
                    escapes_by_net
                        .entry(escape.net_name.clone())
                        .or_default()
                        .push(escape);
                }
                let mut fanout_stitches = 0usize;
                for (net_name, mut escapes) in escapes_by_net {
                    if escapes.len() < 2 {
                        continue;
                    }
                    escapes.sort_by(|a, b| {
                        a.escape_position
                            .0
                            .total_cmp(&b.escape_position.0)
                            .then_with(|| a.escape_position.1.total_cmp(&b.escape_position.1))
                            .then(a.inner_layer.cmp(&b.inner_layer))
                    });
                    for pair in escapes.windows(2) {
                        let a = pair[0];
                        let b = pair[1];
                        let src = (a.escape_position.0, a.escape_position.1, a.inner_layer);
                        let dst = (b.escape_position.0, b.escape_position.1, b.inner_layer);
                        if guided_dist_2d((src.0, src.1), (dst.0, dst.1)) < 1e-6 && src.2 == dst.2 {
                            continue;
                        }
                        let Some((route3d, vias)) = route_one_net_3d(
                            &net_name,
                            src,
                            dst,
                            &fanout_obs,
                            &config.stackup,
                            &config.cost_model,
                            config.trace_width,
                            bga_escape_clearance,
                        ) else {
                            eprintln!(
                                "  BGA fanout stitch failed for {} between ({:.3},{:.3}) and ({:.3},{:.3})",
                                net_name, src.0, src.1, dst.0, dst.1
                            );
                            continue;
                        };
                        extend_route_results_from_route3d(
                            &net_name,
                            &route3d,
                            &vias,
                            config,
                            &mut fanout_route_results,
                            &mut fanout_via_results,
                        );
                        push_same_net_route_obstacles(
                            &mut fanout_obs,
                            &net_name,
                            &route3d,
                            &vias,
                            config.trace_width,
                            bga_escape_clearance,
                            config.via_diameter,
                            config.stackup.num_layers,
                        );
                        let route_inflate = config.trace_width * 0.5 + bga_escape_clearance;
                        for seg in &route3d.segments {
                            initial_obs.push(crate::obstacles::Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                route_inflate,
                                &net_name,
                                seg.layer,
                            ));
                        }
                        let via_r = config.via_diameter * 0.5 + bga_escape_clearance;
                        for via in &vias {
                            initial_obs.push(crate::obstacles::Obstacle {
                                x_min: via.x - via_r,
                                y_min: via.y - via_r,
                                x_max: via.x + via_r,
                                y_max: via.y + via_r,
                                net: net_name.clone(),
                                layer: crate::obstacles::LAYER_ALL,
                            });
                        }
                        fanout_stitches += 1;
                    }
                }
                if fanout_stitches > 0 {
                    eprintln!(
                        "  BGA fanout: {} intra-net stitch(es) emitted",
                        fanout_stitches
                    );
                }
            }
            // Promote fanout escapes into pipeline artefacts + obstacle set.
            for escape in &fanout_result.escapes {
                if !multiball_escape_nets.contains(&escape.net_name) {
                    escape_overrides.insert(
                        escape.net_name.clone(),
                        EscapeOverride {
                            x: escape.escape_position.0,
                            y: escape.escape_position.1,
                            inner_layer: escape.inner_layer,
                            stacked_to_layer: escape.stacked_to_layer,
                        },
                    );
                }
                // Stub trace on F.Cu from pad to escape point.
                // Skip zero-length stubs (POFV case where pad == escape).
                let dx = escape.escape_position.0 - escape.pad_position.0;
                let dy = escape.escape_position.1 - escape.pad_position.1;
                let stub_length = (dx * dx + dy * dy).sqrt();
                if stub_length > 1e-6 {
                    // Layer name comes from the stackup — no hardcoded
                    // "F.Cu" fallback. If the index is out of range
                    // (shouldn't happen post-config-validation), use a
                    // generic "Layer{idx}" placeholder so the bug is
                    // visible rather than silently miscoded.
                    let layer_name = config
                        .stackup
                        .layer_names
                        .get(escape.fanout_layer as usize)
                        .cloned()
                        .unwrap_or_else(|| format!("Layer{}", escape.fanout_layer));
                    if let Some(mid) = escape.mid_point {
                        // L-shaped escape: two segments via the turn point.
                        fanout_route_results.push(RouteResult {
                            net_name: escape.net_name.clone(),
                            points: vec![escape.pad_position, mid],
                            layer: layer_name.clone(),
                            width: config.trace_width,
                        });
                        fanout_route_results.push(RouteResult {
                            net_name: escape.net_name.clone(),
                            points: vec![mid, escape.escape_position],
                            layer: layer_name,
                            width: config.trace_width,
                        });
                    } else {
                        fanout_route_results.push(RouteResult {
                            net_name: escape.net_name.clone(),
                            points: vec![escape.pad_position, escape.escape_position],
                            layer: layer_name,
                            width: config.trace_width,
                        });
                    }
                }
                // Microvia at the escape point.
                let microvia = &config.stackup.padstacks[escape.via_padstack_idx as usize];
                fanout_via_results.push(ViaResult {
                    net_name: escape.net_name.clone(),
                    x: escape.escape_position.0,
                    y: escape.escape_position.1,
                    diameter: microvia.pad_diameter,
                    drill: microvia.drill,
                    layers: (
                        config
                            .stackup
                            .layer_names
                            .get(escape.fanout_layer as usize)
                            .cloned()
                            .unwrap_or_else(|| format!("Layer{}", escape.fanout_layer)),
                        config
                            .stackup
                            .layer_names
                            .get(escape.inner_layer as usize)
                            .cloned()
                            .unwrap_or_else(|| format!("Layer{}", escape.inner_layer)),
                    ),
                });
            }
            // Add ONLY the fanout stub/via obstacles to initial_obs
            // (not the rebuilt pad obstacles with tighter clearance).
            // The stubs and microvias need to appear in the main
            // routing obstacle set so subsequent nets avoid them.
            for escape in &fanout_result.escapes {
                // Skip zero-length stub segment for POFV escapes.
                let dx = escape.escape_position.0 - escape.pad_position.0;
                let dy = escape.escape_position.1 - escape.pad_position.1;
                let stub_length = (dx * dx + dy * dy).sqrt();
                if stub_length > 1e-6 {
                    let stub_half = config.trace_width / 2.0 + config.clearance;
                    if let Some(mid) = escape.mid_point {
                        // L-shaped escape: two obstacle segments.
                        initial_obs.push(crate::obstacles::Obstacle::from_segment(
                            escape.pad_position.0,
                            escape.pad_position.1,
                            mid.0,
                            mid.1,
                            stub_half,
                            &escape.net_name,
                            escape.fanout_layer,
                        ));
                        initial_obs.push(crate::obstacles::Obstacle::from_segment(
                            mid.0,
                            mid.1,
                            escape.escape_position.0,
                            escape.escape_position.1,
                            stub_half,
                            &escape.net_name,
                            escape.fanout_layer,
                        ));
                    } else {
                        initial_obs.push(crate::obstacles::Obstacle::from_segment(
                            escape.pad_position.0,
                            escape.pad_position.1,
                            escape.escape_position.0,
                            escape.escape_position.1,
                            stub_half,
                            &escape.net_name,
                            escape.fanout_layer,
                        ));
                    }
                }
                let microvia = &config.stackup.padstacks[escape.via_padstack_idx as usize];
                let via_half = microvia.pad_diameter / 2.0;
                for l in [escape.fanout_layer, escape.inner_layer] {
                    initial_obs.push(crate::obstacles::Obstacle::from_pad(
                        escape.escape_position.0,
                        escape.escape_position.1,
                        via_half,
                        via_half,
                        config.clearance,
                        &escape.net_name,
                        l,
                    ));
                }
            }
            let escape_site_reservations = crate::bga_fanout::bga_escape_site_reservation_obstacles(
                &fanout_result.escapes,
                &config.stackup,
                config.trace_width * 0.5,
            );
            let offset_reservation_limit = std::env::var("KVM_BGA_OFFSET_SITE_RESERVATIONS")
                .ok()
                .and_then(|value| value.parse::<usize>().ok())
                .unwrap_or(0);
            let offset_site_reservations = if offset_reservation_limit > 0 {
                crate::bga_fanout::bga_escape_offset_site_reservation_obstacles(
                    &fanout_result.escapes,
                    &config.stackup,
                    &fanout_obs,
                    offset_reservation_limit,
                )
            } else {
                Vec::new()
            };
            let reservation_count = escape_site_reservations.len();
            let offset_reservation_count = offset_site_reservations.len();
            let mut bga_reservations = escape_site_reservations;
            bga_reservations.extend(offset_site_reservations);
            routing_config.bga_escape_site_reservations = bga_reservations.clone();
            initial_obs.extend(bga_reservations);
            if reservation_count > 0 {
                eprintln!(
                    "  BGA fanout: reserved {} escape-site and {} offset-site layer obstacle(s)",
                    reservation_count, offset_reservation_count
                );
            }
        }
    }

    // 3. Route ALL nets through the 3D product-graph router.
    let mut suppressed_fanout_nets: std::collections::HashSet<String> =
        std::collections::HashSet::new();
    let mut result = route_all_nets_3d_with_overrides_and_suppression(
        &net_pins,
        &initial_obs,
        &routing_config,
        debug_dir,
        &escape_overrides,
        Some(&mut suppressed_fanout_nets),
    );

    // 3a. Deprecated TMDS-style pad-swap retry. Recent zero-state runs
    // showed this retry perturbing dense BGA escapes before the exact DRC
    // patch phases could repair them, making canonical runs slower and
    // worse. Keep it disabled by default; re-enable only with
    // KVM_PAD_SWAP_RETRY=1 for experiments. Before this becomes canonical
    // again, rebuild it around exact DRC gating and current escape
    // reservations.
    let pad_swap_retry_enabled = std::env::var("KVM_PAD_SWAP_RETRY")
        .map(|value| value != "0")
        .unwrap_or(false);
    if pad_swap_retry_enabled && !routing_config.pad_swap_allowed_pairs.is_empty() {
        let mut already_swapped: std::collections::HashSet<String> =
            std::collections::HashSet::new();
        let mut accepted_swaps: Vec<(String, String)> = Vec::new();
        loop {
            let eligible = crate::pad_swap::eligible_pairs_for_swap_retry(
                &result.failed,
                &routing_config.diff_pairs,
                &routing_config.pad_swap_allowed_pairs,
                &already_swapped,
            );
            if eligible.is_empty() {
                break;
            }
            // One swap per retry pass. Snapshot rollback state then apply
            // every eligible swap together (multiple pairs can fail in
            // the same pass; we swap them all and re-route once to amortise).
            let snap_net_pins = net_pins.clone();
            let snap_escape_overrides = escape_overrides.clone();
            let snap_bga_terminals = routing_config.bga_escape_terminals.clone();
            let snap_bga_reservations = routing_config.bga_escape_site_reservations.clone();
            let snap_fanout_routes = fanout_route_results.clone();
            let snap_fanout_vias = fanout_via_results.clone();
            let snap_fanout_escapes = fanout_escapes.clone();
            let snap_initial_obs = initial_obs.clone();
            let snap_suppressed = suppressed_fanout_nets.clone();
            let snap_failures = result.failed.len();

            let mut applied_now: Vec<(String, String)> = Vec::new();
            for (p, n) in &eligible {
                let did = crate::pad_swap::apply_pad_swap(
                    crate::pad_swap::SwapState {
                        net_pins: &mut net_pins,
                        escape_overrides: &mut escape_overrides,
                        bga_escape_terminals: &mut routing_config.bga_escape_terminals,
                        bga_escape_site_reservations: &mut routing_config
                            .bga_escape_site_reservations,
                        fanout_route_results: &mut fanout_route_results,
                        fanout_via_results: &mut fanout_via_results,
                        fanout_escapes: &mut fanout_escapes,
                        initial_obs: &mut initial_obs,
                    },
                    p,
                    n,
                );
                if did {
                    already_swapped.insert(p.clone());
                    applied_now.push((p.clone(), n.clone()));
                }
            }
            if applied_now.is_empty() {
                break;
            }
            eprintln!(
                "  pad-swap: retrying with {} pair(s) swapped: {:?}",
                applied_now.len(),
                applied_now
            );

            let mut retry_suppressed: std::collections::HashSet<String> =
                std::collections::HashSet::new();
            let retry_result = route_all_nets_3d_with_overrides_and_suppression(
                &net_pins,
                &initial_obs,
                &routing_config,
                debug_dir,
                &escape_overrides,
                Some(&mut retry_suppressed),
            );
            if retry_result.failed.len() < snap_failures {
                eprintln!(
                    "  pad-swap: accepted ({} → {} failed)",
                    snap_failures,
                    retry_result.failed.len()
                );
                accepted_swaps.extend(applied_now);
                result = retry_result;
                suppressed_fanout_nets = retry_suppressed;
                // Loop again: maybe another swap-allowed pair still fails
                // and is now eligible after the first batch settled.
                // `already_swapped` prevents revisiting the same pair.
            } else {
                eprintln!(
                    "  pad-swap: rejected (still {} failed; reverting)",
                    retry_result.failed.len()
                );
                // Restore state for downstream stages that read these
                // variables (fanout_*, escape_overrides via routing_config,
                // bga_escape_*, suppressed_fanout_nets). `net_pins` and
                // `initial_obs` are no longer read after this loop so we
                // skip restoring them; reassigning would just churn.
                let _ = (snap_net_pins, snap_initial_obs);
                escape_overrides = snap_escape_overrides;
                routing_config.bga_escape_terminals = snap_bga_terminals;
                routing_config.bga_escape_site_reservations = snap_bga_reservations;
                fanout_route_results = snap_fanout_routes;
                fanout_via_results = snap_fanout_vias;
                fanout_escapes = snap_fanout_escapes;
                suppressed_fanout_nets = snap_suppressed;
                break;
            }
        }
        if !accepted_swaps.is_empty() {
            result.swapped_pairs = accepted_swaps;
        }
    }
    // Strip fanout artefacts for nets where the locked route failed and
    // the router fell back to routing the original BGA pad on F.Cu —
    // the fanout microvia + stub are orphaned in that case.
    if !suppressed_fanout_nets.is_empty() {
        eprintln!(
            "  BGA fanout: suppressed {} orphaned fanout escape(s) ({})",
            suppressed_fanout_nets.len(),
            {
                let mut names: Vec<&str> =
                    suppressed_fanout_nets.iter().map(|s| s.as_str()).collect();
                names.sort();
                names.join(", ")
            }
        );
        fanout_route_results.retain(|r| !suppressed_fanout_nets.contains(&r.net_name));
        fanout_via_results.retain(|v| !suppressed_fanout_nets.contains(&v.net_name));
    }
    let mut deferred_stacked_fanout_vias = 0usize;
    for escape in fanout_escapes
        .iter()
        .filter(|escape| !suppressed_fanout_nets.contains(&escape.net_name))
    {
        let (Some(stacked_to), Some(stacked_idx)) =
            (escape.stacked_to_layer, escape.stacked_via_padstack_idx)
        else {
            continue;
        };
        let Some(stacked_layer_name) = config.stackup.layer_names.get(stacked_to as usize) else {
            continue;
        };
        let route_uses_stacked_escape = result.routes.iter().any(|route| {
            route.net_name == escape.net_name
                && route.layer == *stacked_layer_name
                && route.points.iter().any(|&(x, y)| {
                    (x - escape.escape_position.0).abs() < 1e-4
                        && (y - escape.escape_position.1).abs() < 1e-4
                })
        });
        if !route_uses_stacked_escape {
            continue;
        }
        let Some(sps) = config.stackup.padstacks.get(stacked_idx as usize) else {
            continue;
        };
        fanout_via_results.push(ViaResult {
            net_name: escape.net_name.clone(),
            x: escape.escape_position.0,
            y: escape.escape_position.1,
            diameter: sps.pad_diameter,
            drill: sps.drill,
            layers: (
                config
                    .stackup
                    .layer_names
                    .get(escape.inner_layer as usize)
                    .cloned()
                    .unwrap_or_else(|| format!("Layer{}", escape.inner_layer)),
                stacked_layer_name.clone(),
            ),
        });
        deferred_stacked_fanout_vias += 1;
    }
    if deferred_stacked_fanout_vias > 0 {
        eprintln!(
            "  BGA fanout: emitted {} on-demand stacked escape via(s)",
            deferred_stacked_fanout_vias
        );
    }
    // Prepend fanout artefacts so they appear in the output alongside the
    // main routes and vias.
    result.routes.splice(0..0, fanout_route_results);
    result.vias.splice(0..0, fanout_via_results);
    let config = &routing_config;
    result.canonicalize_vias(config);
    result.dedup_vias_against_pth_and_clusters(config);
    result.refresh_fragment_index(config);

    // 3b. Pre-power_vias sweep: clean the obstacle view before power_vias
    // runs. Without this, foreign routes that are about to be dropped as
    // shorts still act as obstacles for power_vias::fits(), causing
    // plane-drop vias to give up and leaving power pads orphaned.
    if let Some(ref pad_pos) = config.pad_positions {
        sweep_via_track_collisions_with_physical_layers_and_bga_reservations(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "pre-pv",
            &config.bga_escape_site_reservations,
        );
        sweep_via_via_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "pre-pv",
        );
        sweep_via_pad_collisions(&mut result, &config.stackup, pad_pos, "pre-pv");
        sweep_trace_pad_collisions(&mut result, &config.stackup, pad_pos, "pre-pv");
    }
    result.refresh_fragment_index(config);
    if let Some(ref pad_pos) = config.pad_positions {
        clear_resolved_failed_nets_with_fragmented_components(
            &mut result,
            pad_pos,
            config,
            &plane_map,
            "fragment-sync[pre-pv]",
        );
    }
    drop_failed_net_geometry(&mut result, "failed-net rollback[pre-pv]");
    result.refresh_fragment_index(config);

    // 4. Power vias — drop plane-drop vias for any net whose name appears as
    // a suffix of a stackup entry like "In2.Cu:GND". Nets without a plane
    // entry (e.g. +5V, +1V2, +1V8, +2V5 on this board) get no power via.
    if let Some(ref pad_pos) = config.pad_positions {
        eprintln!("  Power plane map: {:?}", plane_map);
        if via_plane_map != plane_map {
            eprintln!("  Via-access plane map: {:?}", via_plane_map);
        }
        let before = result.vias.len();
        let bb = crate::power_vias::BoardBounds {
            x_min: 0.0,
            y_min: 0.0,
            x_max: design.board.width,
            y_max: design.board.height,
        };
        // Defensive filter: failed-net geometry is rolled back before plane
        // vias, but keep this guard so future failure-producing stages cannot
        // silently turn stale partial routes into plane-via blockers.
        let failed_set: std::collections::HashSet<&str> =
            result.failed.iter().map(|s| s.as_str()).collect();
        let clean_routes: Vec<RouteResult> = result
            .routes
            .iter()
            .filter(|r| !failed_set.contains(r.net_name.as_str()))
            .cloned()
            .collect();
        let clean_vias: Vec<ViaResult> = result
            .vias
            .iter()
            .filter(|v| !failed_set.contains(v.net_name.as_str()))
            .cloned()
            .collect();
        if clean_routes.len() < result.routes.len() || clean_vias.len() < result.vias.len() {
            eprintln!(
                "  power_vias: filtered out {} routes + {} vias from failed nets",
                result.routes.len() - clean_routes.len(),
                result.vias.len() - clean_vias.len(),
            );
        }
        let pv = crate::power_vias::place_power_vias_bounded_with_access_plan(
            &clean_routes,
            &clean_vias,
            pad_pos,
            &via_plane_map,
            &config.stackup,
            Some(&bb),
            Some(&all_layers),
            Some(&power_access_plan),
        );
        result.vias.extend(pv.vias);
        result.routes.extend(pv.stubs);
        result.canonicalize_vias(config);
        result.dedup_vias_against_pth_and_clusters(config);
        eprintln!(
            "  Power vias: {} added ({} total)",
            result.vias.len() - before,
            result.vias.len()
        );
        result.refresh_fragment_index(config);
    }

    // ----- 5. Post-routing global via-vs-track collision sweep -----
    // The per-net primary-phase check catches via-on-track shorts at the
    // moment the via is placed, but it only sees routes committed at
    // that moment. Later nets can route tracks close enough to an
    // existing via to short it. Power-via fits() has the same blind
    // spot when signal routing continues to evolve after a plane-drop
    // via is committed.
    //
    // As a safety net: scan every via and trace against every foreign
    // obstacle on the layers they span. Catches issues introduced by
    // power_vias post-pass (plane-drop vias landing on foreign traces,
    // anchor stubs crossing foreign pads) and any routing collisions
    // that slipped past the per-net checks.
    sweep_via_track_collisions_with_physical_layers_and_bga_reservations(
        &mut result,
        &config.stackup,
        Some(&all_layers),
        "post-pv",
        &config.bga_escape_site_reservations,
    );
    sweep_via_via_collisions_with_physical_layers(
        &mut result,
        &config.stackup,
        Some(&all_layers),
        "post-pv",
    );
    if let Some(ref pad_pos) = config.pad_positions {
        sweep_via_pad_collisions(&mut result, &config.stackup, pad_pos, "post-pv");
        sweep_trace_pad_collisions(&mut result, &config.stackup, pad_pos, "post-pv");
    }
    result.refresh_fragment_index(config);
    clear_plane_net_failures(&mut result, &plane_map, "plane-net access[post-pv]");

    // ----- 7. Rescue pass for dropped nets -----
    // Sweeps have removed any trace/via that physically shorted a foreign
    // pad or track. The nets they served are now in result.failed. Try a
    // single-net A* on each, with the final committed routes + vias + all
    // pads as obstacles — this gives the router a chance to find a
    // non-shorting path it missed during the main negotiation phase.
    //
    // If the rescue introduces new collisions that drop more existing
    // routes/vias than it recovers, revert to the pre-rescue state.
    let pre_rescue = result.clone();
    let use_rescue_proxy_score_guard = rescue_proxy_score_guard_enabled();
    let pre_rescue_score =
        use_rescue_proxy_score_guard.then(|| routing_proxy_score(&pre_rescue, config));
    if let Some(ref pad_pos) = config.pad_positions {
        // Snapshot failed nets (result.failed will be mutated during rescue).
        let mut to_rescue: Vec<String> = result
            .failed
            .iter()
            .filter(|n| pad_pos.contains_key(n.as_str()))
            .cloned()
            .collect();
        to_rescue.sort();
        to_rescue.dedup();

        let mut rescued_count = 0usize;
        let mut rescued_nets: std::collections::HashSet<String> = std::collections::HashSet::new();
        eprintln!(
            "  rescue: attempting {} nets: {:?}",
            to_rescue.len(),
            to_rescue
        );
        // Two passes: first at full netclass clearance (0.15mm), then any
        // still-failing nets get a second attempt at DRU-floor clearance
        // (0.05mm). Post-rescue sweep catches any shorts the looser pass
        // creates, so downside is bounded.
        let clearance_passes: [f64; 2] = [0.15, 0.05];
        for pass_idx in 0..2 {
            let rescue_clearance = clearance_passes[pass_idx];
            if pass_idx > 0 {
                eprintln!("  rescue: retry pass with clearance={}", rescue_clearance);
            }
            let remaining: Vec<String> = if pass_idx == 0 {
                to_rescue.clone()
            } else {
                result
                    .failed
                    .iter()
                    .filter(|n| pad_pos.contains_key(n.as_str()) && to_rescue.contains(n))
                    .cloned()
                    .collect()
            };
            for net_name in &remaining {
                result.refresh_fragment_index(config);
                // Need at least 2 pins (pad positions).
                let pins = match pad_pos.get(net_name.as_str()) {
                    Some(p) if p.len() >= 2 => p,
                    _ => continue,
                };
                let obstacles = build_rescue_obstacles_with_physical_layers(
                    net_name.as_str(),
                    &result,
                    pad_pos,
                    config,
                    rescue_clearance,
                    Some(&all_layers),
                );

                let guided_hints: Vec<GuidedRescueHint> = config
                    .guided_rescue_hints
                    .iter()
                    .filter(|hint| {
                        hint.net_name == *net_name && guided_hint_eligible_for_rescue(hint)
                    })
                    .cloned()
                    .collect();
                if let Some((net_routes, net_vias)) = attempt_guided_rescue(
                    net_name.as_str(),
                    &guided_hints,
                    &result,
                    &obstacles,
                    config,
                ) {
                    result.push_failure_record(
                        net_name.clone(),
                        RoutingEventKind::RecoveredByRescue,
                        format!("rescue.pass.{:02}", pass_idx),
                        format!("guided: {} segs, {} vias", net_routes.len(), net_vias.len()),
                        None,
                        Vec::new(),
                    );
                    eprintln!(
                        "  rescue: {} re-routed ({} segs, {} vias)",
                        net_name,
                        net_routes.len(),
                        net_vias.len()
                    );
                    result.routes.extend(net_routes);
                    result.vias.extend(net_vias);
                    result.failed.retain(|n| n != net_name);
                    result.refresh_fragment_index(config);
                    rescued_count += 1;
                    rescued_nets.insert(net_name.clone());
                    continue;
                }
                // Try to route consecutive pin pairs (simple chain). A real MST
                // would be better, but consecutive works for 2-pin nets (the
                // common case for dropped signals like +5V P1->C2).
                let mut net_routes: Vec<RouteResult> = Vec::new();
                let mut net_vias: Vec<ViaResult> = Vec::new();
                let mut all_ok = true;
                let committed_routes =
                    committed_routes_from_result(&result, config, net_name.as_str());
                let via_keepout = config.via_diameter * 0.5 + config.clearance;
                let trace_width = effective_trace_width_for_net(config, net_name.as_str());
                for w in pins.windows(2) {
                    let (sx, sy, _, _, sl, _, _) = w[0];
                    let (tx, ty, _, _, tl, _, _) = w[1];
                    let r = route_one_net_3d_with_locks(
                        net_name.as_str(),
                        (sx, sy, sl),
                        (tx, ty, tl),
                        &obstacles,
                        &config.stackup,
                        &config.cost_model,
                        trace_width,
                        0.05,
                        false,
                        false,
                        None,
                        0.0,
                        &committed_routes,
                        via_keepout,
                    );
                    match r {
                        Some((route3d, vias)) => extend_route_results_from_route3d(
                            net_name.as_str(),
                            &route3d,
                            &vias,
                            config,
                            &mut net_routes,
                            &mut net_vias,
                        ),
                        None => {
                            all_ok = false;
                            break;
                        }
                    }
                }
                let geometry_rejection =
                    if rescue_geometry_validation_enabled() && all_ok && !net_routes.is_empty() {
                        candidate_geometry_collision(&net_routes, &net_vias, &result, config)
                    } else {
                        None
                    };
                if all_ok && !net_routes.is_empty() && geometry_rejection.is_none() {
                    result.push_failure_record(
                        net_name.clone(),
                        RoutingEventKind::RecoveredByRescue,
                        format!("rescue.pass.{:02}", pass_idx),
                        format!("{} segs, {} vias", net_routes.len(), net_vias.len()),
                        None,
                        Vec::new(),
                    );
                    eprintln!(
                        "  rescue: {} re-routed ({} segs, {} vias)",
                        net_name,
                        net_routes.len(),
                        net_vias.len()
                    );
                    result.routes.extend(net_routes);
                    result.vias.extend(net_vias);
                    result.failed.retain(|n| n != net_name);
                    result.refresh_fragment_index(config);
                    rescued_count += 1;
                    rescued_nets.insert(net_name.clone());
                } else {
                    eprintln!(
                        "  rescue[pass{}]: {} FAILED (all_ok={}, routes={})",
                        pass_idx,
                        net_name,
                        all_ok,
                        net_routes.len()
                    );
                    if let Some(reason) = geometry_rejection.as_ref() {
                        eprintln!(
                            "  rescue[pass{}]: {} rejected by geometry validation: {}",
                            pass_idx, net_name, reason
                        );
                    }
                    result.push_failure_record(
                        net_name.clone(),
                        RoutingEventKind::RescueFailed,
                        format!("rescue.pass.{:02}", pass_idx),
                        if let Some(reason) = geometry_rejection {
                            format!("pair reroute rejected by geometry validation: {reason}")
                        } else {
                            format!(
                                "pair reroute failed (all_ok={}, routes={})",
                                all_ok,
                                net_routes.len()
                            )
                        },
                        pins.first().map(|point| (point.0, point.1, point.4)),
                        Vec::new(),
                    );
                }
            }
        }
        if rescued_count > 0 {
            eprintln!(
                "  rescue: {} nets recovered (before validation)",
                rescued_count
            );
            if post_rescue_trace_via_sweep_enabled() {
                sweep_trace_via_collisions_for_nets(
                    &mut result,
                    &config.stackup,
                    "post-rescue",
                    &rescued_nets,
                );
            }
            sweep_via_track_collisions_with_physical_layers(
                &mut result,
                &config.stackup,
                Some(&all_layers),
                "post-rescue",
            );
            sweep_via_via_collisions_with_physical_layers(
                &mut result,
                &config.stackup,
                Some(&all_layers),
                "post-rescue",
            );
            sweep_via_pad_collisions(&mut result, &config.stackup, pad_pos, "post-rescue");
            sweep_trace_pad_collisions(&mut result, &config.stackup, pad_pos, "post-rescue");
            sweep_trace_trace_collisions(&mut result, &config.stackup, "post-rescue");
            clear_plane_net_failures(&mut result, &plane_map, "plane-net access[post-rescue]");
            // Compare: did rescue help? pre_rescue has full failed list;
            // post-rescue+sweep has rescued nets removed + any new shorts.
            if let Some(pre_rescue_score) = pre_rescue_score {
                let post_rescue_score = routing_proxy_score(&result, config);
                if post_rescue_score >= pre_rescue_score {
                    eprintln!(
                        "  rescue: post-sweep score {} >= pre-rescue {} — reverting",
                        post_rescue_score, pre_rescue_score,
                    );
                    result = pre_rescue;
                }
            } else if result.failed.len() >= pre_rescue.failed.len() {
                eprintln!(
                    "  rescue: post-sweep failed {} >= pre-rescue {} — reverting",
                    result.failed.len(),
                    pre_rescue.failed.len(),
                );
                result = pre_rescue;
            }
            result.refresh_fragment_index(config);
        }

        // ----- 7a. Pin-Access Oracle v3: stacked-via rescue -----
        // For BGA-stuck nets where fanout dropped a microvia to In1.Cu but
        // main routing on In1.Cu hit "0 layer_edges", attempt a F.Cu↔B.Cu
        // through-via at the escape position so A* can route on B.Cu where
        // the inner-layer congestion can't reach. Conservative: snapshot
        // before each net, only commit if the route succeeds.
        run_pin_access_v3_rescue(
            &mut result,
            &escape_overrides,
            pad_pos,
            &plane_map,
            config,
            &all_layers,
        );

        // Re-run sweeps so v3-emitted vias get the same legality checks
        // as the standard rescue.
        sweep_via_track_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "post-v3",
        );
        sweep_via_via_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "post-v3",
        );
        sweep_via_pad_collisions(&mut result, &config.stackup, pad_pos, "post-v3");
        sweep_trace_pad_collisions(&mut result, &config.stackup, pad_pos, "post-v3");
        result.refresh_fragment_index(config);
    }

    // ----- 7b. Structured-failure transactional repair -----
    // The sweeps and rescue pass now emit exact blocker/location records.
    // Use those records to attempt a narrow transaction: temporarily remove
    // the failed net plus one or two blocker nets, reroute that tiny set,
    // and only keep it if the board's failed-net count strictly improves.
    if failure_record_repair_enabled() {
        if let Some(ref pad_pos) = config.pad_positions {
            run_failure_record_repair_pass(&mut result, &all_layers, pad_pos, config);
        }
        result.refresh_fragment_index(config);
    }

    // ----- 8. DRC-guided local patch pass -----
    // Search-and-repair flows fix short local topology gaps after the main
    // route has stabilized. Use previous-round DRC hints against the CURRENT
    // round's routed fragments so nets that never landed in `result.failed`
    // still get a chance to close their last pad↔via or via↔track gap.
    if let Some(ref pad_pos) = config.pad_positions {
        if !config.direct_patch_hints.is_empty() {
            let direct_hints: Vec<_> = config
                .direct_patch_hints
                .iter()
                .filter(|hint| !plane_map.contains_key(hint.net_name.as_str()))
                .cloned()
                .collect();
            eprintln!(
                "  direct-patch: applying {} DRC endpoint hint(s)",
                direct_hints.len()
            );
            if !direct_hints.is_empty() {
                let ignored_failures: std::collections::HashSet<String> =
                    plane_map.keys().cloned().collect();
                apply_direct_patch_hints_with_physical_layers_and_ignored_failures(
                    &mut result,
                    &direct_hints,
                    pad_pos,
                    config,
                    Some(&all_layers),
                    &ignored_failures,
                );
            }
        }
        run_guided_patch_pass(&mut result, &all_layers, pad_pos, config);
        if !config.net_component_patch_hints.is_empty() {
            let component_hints: Vec<_> = config
                .net_component_patch_hints
                .iter()
                .filter(|hint| !plane_map.contains_key(hint.net_name.as_str()))
                .cloned()
                .collect();
            eprintln!(
                "  component-patch: applying {} DRC split-net hint(s)",
                component_hints.len()
            );
            if !component_hints.is_empty() {
                let rejected = std::collections::HashSet::<NetComponentPatchCandidateKey>::new();
                apply_net_component_patch_hints_excluding_with_physical_layers(
                    &mut result,
                    &component_hints,
                    pad_pos,
                    config,
                    &rejected,
                    Some(&all_layers),
                );
            }
        }
        if auto_component_patch_enabled() {
            let auto_hints: Vec<_> = build_auto_net_component_patch_hints(&result, pad_pos, config)
                .into_iter()
                .filter(|hint| !plane_map.contains_key(hint.net_name.as_str()))
                .collect();
            if !auto_hints.is_empty() {
                eprintln!(
                    "  component-patch: auto-discovered {} split-net hint(s)",
                    auto_hints.len()
                );
                let rejected = std::collections::HashSet::<NetComponentPatchCandidateKey>::new();
                apply_net_component_patch_hints_excluding_with_physical_layers(
                    &mut result,
                    &auto_hints,
                    pad_pos,
                    config,
                    &rejected,
                    Some(&all_layers),
                );
            }
        }
    }
    result.refresh_fragment_index(config);

    // ----- 9. DRC short-site repair -----
    // Previous-round shorting_items give exact collision sites. Use them as a
    // late transactional reroute target for the via-owning net, keeping the
    // change only if proxy DRC improves without introducing new opens.
    if let Some(ref pad_pos) = config.pad_positions {
        run_short_repair_pass(&mut result, &all_layers, pad_pos, config);
    }
    result.refresh_fragment_index(config);
    clear_plane_net_failures(&mut result, &plane_map, "plane-net access[final]");
    if let Some(ref pad_pos) = config.pad_positions {
        clear_resolved_failed_nets_with_fragmented_components(
            &mut result,
            pad_pos,
            config,
            &plane_map,
            "fragment-sync[pre-final-rollback]",
        );
    }
    drop_failed_net_geometry(&mut result, "failed-net rollback[final]");
    result.refresh_fragment_index(config);

    // Narrow final detailed-DRC guard. Earlier stages should reject invalid
    // candidates before commit, but connector pad geometry is easy to
    // under-model. Keep the broad-margin sweep opt-in: it is useful for
    // experiments, but too destructive to run by default.
    if final_trace_pad_sweep_enabled() {
        if let Some(ref pad_pos) = config.pad_positions {
            sweep_trace_pad_collisions_with_pad_margin(
                &mut result,
                &config.stackup,
                pad_pos,
                "final-trace-pad",
                0.20,
            );
            result.refresh_fragment_index(config);
        }
    }

    // A narrow final safety pass for vias introduced by guided/short repair.
    // This drops only conflicting vias, not traces or whole routes, so it avoids
    // the connectivity regressions of the broader final sanitizer while still
    // preventing late via-track DRC escapes.
    if final_via_track_sweep_enabled() {
        sweep_via_track_collisions_with_physical_layers_and_bga_reservations(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "final-via-track",
            &config.bga_escape_site_reservations,
        );
        sweep_via_via_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "final-via-track",
        );
        result.refresh_fragment_index(config);
    }

    // ----- 10. Optional final geometry sanitization -----
    // Useful as a diagnostic, but not a default router strategy: blind
    // destructive cleanup can trade shorts for too many opens. The default path
    // rejects invalid rescue/patch candidates before commit instead.
    if final_geometry_sanitizer_enabled() {
        sweep_trace_via_collisions(&mut result, &config.stackup, "final");
        sweep_via_track_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "final",
        );
        sweep_via_via_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "final",
        );
        if let Some(ref pad_pos) = config.pad_positions {
            sweep_via_pad_collisions(&mut result, &config.stackup, pad_pos, "final");
            sweep_trace_pad_collisions(&mut result, &config.stackup, pad_pos, "final");
        }
        sweep_trace_trace_collisions(&mut result, &config.stackup, "final");
        result.refresh_fragment_index(config);
    }

    if let Some(ref pad_pos) = config.pad_positions {
        sync_failed_nets_with_fragmented_components(
            &mut result,
            pad_pos,
            config,
            &plane_map,
            "fragment-sync[pre-final-shove]",
        );
    }

    // Final-pass recursive shove on still-failed nets. The component-patch
    // detailed-eco path only invokes recursive_shove when it has a
    // candidate to commit + identified blockers. Nets like DDC_SDA whose
    // simple A* found no path at all never enter that flow, so they
    // never get a chance to displace blockers like REXT_PIN that own the
    // single corridor between their pads. Try recursive shove on each
    // remaining failed net here as a last resort.
    //
    // Legality maintenance is now inside repair_net_with_recursive_shove
    // itself (PNS-style — a shove that would introduce new pairwise
    // conflicts is rolled back at the function level), so this caller
    // doesn't need its own validation wrapper.
    if recursive_shove_enabled() {
        if let Some(ref pad_pos) = config.pad_positions {
            let still_failed: Vec<String> = result.failed.clone();
            let mut shove_recovered = 0usize;
            for net_name in &still_failed {
                let mut protected: std::collections::HashSet<String> =
                    std::collections::HashSet::new();
                if repair_net_with_recursive_shove(
                    net_name,
                    &mut result,
                    pad_pos,
                    config,
                    0.05,
                    None,
                    recursive_shove_depth(),
                    &mut protected,
                ) {
                    shove_recovered += 1;
                    result.push_failure_record(
                        net_name.clone(),
                        RoutingEventKind::RecoveredByFinalShove,
                        "final-shove".to_string(),
                        "recovered by displacing blockers".to_string(),
                        None,
                        Vec::new(),
                    );
                    eprintln!(
                        "  final-shove: {} recovered by displacing blockers",
                        net_name
                    );
                }
            }
            if shove_recovered > 0 {
                eprintln!(
                    "  final-shove: {} of {} failed net(s) recovered",
                    shove_recovered,
                    still_failed.len()
                );
                result.refresh_fragment_index(config);
            }
        }
    }

    // Late rescue and patch stages can add vias after the main power-via
    // canonicalization point. Canonicalize once at the end so exact duplicate
    // same-net padstacks become a single layer-spanning via instead of a
    // co-located-hole DRC violation.
    result.canonicalize_vias(config);
    result.dedup_vias_against_pth_and_clusters(config);
    result.refresh_fragment_index(config);

    // Defense-in-depth: scan every net's emitted segments and ensure each
    // layer-transition (two segments of the same net touching at coincident
    // XY on different signal layers) has a corresponding via. The per-net
    // A* and rescue paths are SUPPOSED to emit vias whenever the path
    // crosses layers, but specific rescue/shove edge cases occasionally
    // emit segments without the matching via — KiCad DRC then reports the
    // two stubs as unconnected even though the router considered the net
    // routed. Closing the gap here turns those near-misses into clean
    // connections.
    let added = add_missing_layer_transition_vias(&result.routes, &mut result.vias, config);
    if added > 0 {
        eprintln!(
            "  post-route: added {} missing layer-transition via(s)",
            added
        );
        // Re-canonicalize in case the new vias span the same physical
        // layer pair as an existing one (different padstack idx).
        result.canonicalize_vias(config);
        result.dedup_vias_against_pth_and_clusters(config);
        result.refresh_fragment_index(config);
    }

    let dropped = drop_one_sided_dangling_vias(&mut result, config.pad_positions.as_ref(), config);
    if dropped > 0 {
        eprintln!(
            "  post-route: dropped {} one-sided dangling via(s)",
            dropped
        );
    }

    if let Some(ref pad_pos) = config.pad_positions {
        sync_failed_nets_with_fragmented_components(
            &mut result,
            pad_pos,
            config,
            &plane_map,
            "fragment-sync[final]",
        );
    }

    result
}
