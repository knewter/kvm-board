use crate::geometry::Stackup;
use crate::router::signal_layer_index;
use crate::routing_types::{RouteResult, RoutingConfig, RoutingResult, ViaResult};

/// Defense-in-depth post-route pass: for every net, find pairs of segment
/// endpoints that sit at coincident XY on different signal layers and confirm
/// a via exists at that XY for that net. Emit a via if not.
pub(crate) fn add_missing_layer_transition_vias(
    routes: &[RouteResult],
    vias: &mut Vec<ViaResult>,
    config: &RoutingConfig,
) -> usize {
    /// XY coordinates round to 1/10000 mm so floats from different
    /// segments at "the same point" hash the same. KiCad coordinates are
    /// emitted with 4 decimals, so this matches the format precision.
    const QUANT: f64 = 10_000.0;
    fn key(x: f64, y: f64) -> (i64, i64) {
        ((x * QUANT).round() as i64, (y * QUANT).round() as i64)
    }

    // Existing via XY → set of net names that already have a via at that XY.
    let mut existing: std::collections::HashSet<(String, (i64, i64))> =
        std::collections::HashSet::new();
    for via in vias.iter() {
        existing.insert((via.net_name.clone(), key(via.x, via.y)));
    }

    // Per-net (XY → set of signal-layer indices touched by segment endpoints).
    let mut endpoints_by_net_xy: std::collections::HashMap<
        String,
        std::collections::HashMap<(i64, i64), std::collections::BTreeSet<u8>>,
    > = std::collections::HashMap::new();

    for route in routes {
        let Some(layer_idx) = signal_layer_index(&config.stackup, &route.layer) else {
            continue;
        };
        for &(x, y) in &route.points {
            endpoints_by_net_xy
                .entry(route.net_name.clone())
                .or_default()
                .entry(key(x, y))
                .or_default()
                .insert(layer_idx);
        }
    }

    let mut added = 0usize;
    for (net_name, by_xy) in endpoints_by_net_xy.iter() {
        for (xy, layers) in by_xy.iter() {
            if layers.len() < 2 {
                continue;
            }
            if existing.contains(&(net_name.clone(), *xy)) {
                continue;
            }
            let lo = *layers.iter().next().unwrap();
            let hi = *layers.iter().next_back().unwrap();
            let Some((diameter, drill, l1_name, l2_name)) = pick_padstack_for_span(
                &config.stackup,
                lo,
                hi,
                config.via_diameter,
                config.via_drill,
            ) else {
                eprintln!(
                    "  post-route: cannot span layers {}..{} for net {} at ({:.4}, {:.4}) — \
                     no padstack covers the range",
                    lo,
                    hi,
                    net_name,
                    xy.0 as f64 / QUANT,
                    xy.1 as f64 / QUANT,
                );
                continue;
            };
            let x = xy.0 as f64 / QUANT;
            let y = xy.1 as f64 / QUANT;
            vias.push(ViaResult {
                net_name: net_name.clone(),
                x,
                y,
                diameter,
                drill,
                layers: (l1_name, l2_name),
            });
            existing.insert((net_name.clone(), *xy));
            added += 1;
        }
    }
    added
}

/// Drop vias that KiCad will report as dangling because same-net copper only
/// touches one side of the via span.
///
/// The router can create this when a BGA escape is emitted speculatively and
/// the later route stays on F.Cu, or when cleanup leaves a transition via on a
/// through segment after the paired layer segment has been removed. Keeping the
/// one-sided via makes DRC worse without adding connectivity.
pub(crate) fn drop_one_sided_dangling_vias(
    result: &mut RoutingResult,
    pad_positions: Option<
        &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    >,
    config: &RoutingConfig,
) -> usize {
    const TOL_MM: f64 = 1e-4;

    fn point_on_segment(point: (f64, f64), a: (f64, f64), b: (f64, f64), tol: f64) -> bool {
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len_sq = dx * dx + dy * dy;
        if len_sq < 1e-20 {
            return ((point.0 - a.0).powi(2) + (point.1 - a.1).powi(2)).sqrt() <= tol;
        }
        let t = (((point.0 - a.0) * dx + (point.1 - a.1) * dy) / len_sq).clamp(0.0, 1.0);
        let qx = a.0 + t * dx;
        let qy = a.1 + t * dy;
        ((point.0 - qx).powi(2) + (point.1 - qy).powi(2)).sqrt() <= tol
    }

    fn via_span_layers(via: &ViaResult, config: &RoutingConfig) -> Vec<u8> {
        let Some(from) = signal_layer_index(&config.stackup, &via.layers.0) else {
            return Vec::new();
        };
        let Some(to) = signal_layer_index(&config.stackup, &via.layers.1) else {
            return Vec::new();
        };
        let lo = from.min(to);
        let hi = from.max(to);
        (lo..=hi).collect()
    }

    fn route_touches(
        route: &RouteResult,
        point: (f64, f64),
        layer: u8,
        config: &RoutingConfig,
    ) -> bool {
        if signal_layer_index(&config.stackup, &route.layer) != Some(layer) {
            return false;
        }
        route
            .points
            .windows(2)
            .any(|window| point_on_segment(point, window[0], window[1], TOL_MM))
            || route
                .points
                .iter()
                .any(|p| ((p.0 - point.0).powi(2) + (p.1 - point.1).powi(2)).sqrt() <= TOL_MM)
    }

    fn pad_touches(
        pads: &[(f64, f64, f64, f64, u8, u8, f64)],
        point: (f64, f64),
        layer: u8,
    ) -> bool {
        pads.iter().any(|&(px, py, hw, hh, pad_layer, _, _)| {
            (pad_layer == crate::obstacles::LAYER_ALL || pad_layer == layer)
                && (point.0 - px).abs() <= hw + TOL_MM
                && (point.1 - py).abs() <= hh + TOL_MM
        })
    }

    fn pad_touches_for_net(
        pad_positions: Option<
            &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
        >,
        net_name: &str,
        point: (f64, f64),
        layer: u8,
    ) -> bool {
        let Some(positions) = pad_positions else {
            return false;
        };
        positions
            .get(net_name)
            .is_some_and(|pads| pad_touches(pads, point, layer))
            || positions
                .get(format!("__pad_obstacle__{net_name}").as_str())
                .is_some_and(|pads| pad_touches(pads, point, layer))
    }

    let mut drop_indices = Vec::new();
    for (idx, via) in result.vias.iter().enumerate() {
        let span = via_span_layers(via, config);
        if span.len() < 2 {
            continue;
        }
        let point = (via.x, via.y);
        let mut attached_layers = std::collections::BTreeSet::new();
        for &layer in &span {
            let route_attached = result
                .routes
                .iter()
                .filter(|route| route.net_name == via.net_name)
                .any(|route| route_touches(route, point, layer, config));
            let pad_attached = pad_touches_for_net(pad_positions, &via.net_name, point, layer);
            if route_attached || pad_attached {
                attached_layers.insert(layer);
            }
        }
        if attached_layers.len() <= 1 {
            drop_indices.push(idx);
        }
    }

    if drop_indices.is_empty() {
        return 0;
    }

    let dropped = drop_indices.len();
    for idx in drop_indices.into_iter().rev() {
        let via = result.vias.remove(idx);
        eprintln!(
            "  dangling-via-cleanup: drop one-sided {} via ({:.4},{:.4}) {}↔{}",
            via.net_name, via.x, via.y, via.layers.0, via.layers.1
        );
    }
    result.refresh_fragment_index(config);
    dropped
}

/// Pick the cheapest (smallest pad diameter) padstack from the stackup
/// that fully spans `lo..=hi` signal-layer indices. Returns
/// `(pad_diameter, drill, from_layer_name, to_layer_name)`. Falls back
/// to `default_diameter` / `default_drill` with explicit signal-layer
/// names when no padstack matches (e.g. minimal stackups in tests).
pub(crate) fn pick_padstack_for_span(
    stackup: &Stackup,
    lo: u8,
    hi: u8,
    default_diameter: f64,
    default_drill: f64,
) -> Option<(f64, f64, String, String)> {
    let lo_name = stackup.layer_names.get(lo as usize).cloned()?;
    let hi_name = stackup.layer_names.get(hi as usize).cloned()?;
    let mut best: Option<(usize, &crate::obstacles::ViaPadstack)> = None;
    for (idx, ps) in stackup.padstacks.iter().enumerate() {
        let p_lo = ps.from_layer.min(ps.to_layer);
        let p_hi = ps.from_layer.max(ps.to_layer);
        if p_lo <= lo && p_hi >= hi {
            match best {
                None => best = Some((idx, ps)),
                Some((_, b)) if ps.pad_diameter < b.pad_diameter => best = Some((idx, ps)),
                _ => {}
            }
        }
    }
    if let Some((_, ps)) = best {
        Some((ps.pad_diameter, ps.drill, lo_name, hi_name))
    } else {
        Some((default_diameter, default_drill, lo_name, hi_name))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config_with_stackup() -> RoutingConfig {
        RoutingConfig {
            via_diameter: 0.45,
            via_drill: 0.20,
            stackup: Stackup {
                layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
                num_layers: 3,
                padstacks: vec![
                    crate::geometry::ViaPadstack {
                        from_layer: 0,
                        to_layer: 2,
                        pad_diameter: 0.45,
                        drill: 0.20,
                        clearance: 0.15,
                    },
                    crate::geometry::ViaPadstack {
                        from_layer: 0,
                        to_layer: 2,
                        pad_diameter: 0.30,
                        drill: 0.12,
                        clearance: 0.09,
                    },
                    crate::geometry::ViaPadstack {
                        from_layer: 0,
                        to_layer: 1,
                        pad_diameter: 0.24,
                        drill: 0.10,
                        clearance: 0.07,
                    },
                ],
            },
            ..RoutingConfig::default()
        }
    }

    fn route(net_name: &str, layer: &str, points: Vec<(f64, f64)>) -> RouteResult {
        RouteResult {
            net_name: net_name.to_string(),
            points,
            layer: layer.to_string(),
            width: 0.1,
        }
    }

    fn routing_result(routes: Vec<RouteResult>, vias: Vec<ViaResult>) -> RoutingResult {
        RoutingResult {
            routes,
            vias,
            failed: Vec::new(),
            iterations: 0,
            fragment_index: crate::routing_types::NetFragmentIndex::default(),
            event_records: Vec::new(),
            blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
            swapped_pairs: Vec::new(),
            rescue_budget_hits: Vec::new(),
        }
    }

    fn via(net_name: &str, x: f64, y: f64, layers: (&str, &str)) -> ViaResult {
        ViaResult {
            net_name: net_name.to_string(),
            x,
            y,
            diameter: 0.30,
            drill: 0.12,
            layers: (layers.0.to_string(), layers.1.to_string()),
        }
    }

    #[test]
    fn adds_missing_via_between_same_net_layer_endpoints() {
        let config = config_with_stackup();
        let routes = vec![
            route("N1", "F.Cu", vec![(0.0, 0.0), (1.0, 1.0)]),
            route("N1", "B.Cu", vec![(1.0, 1.0), (2.0, 2.0)]),
        ];
        let mut vias = Vec::new();

        let added = add_missing_layer_transition_vias(&routes, &mut vias, &config);

        assert_eq!(added, 1);
        assert_eq!(vias.len(), 1);
        assert_eq!(vias[0].net_name, "N1");
        assert_eq!((vias[0].x, vias[0].y), (1.0, 1.0));
        assert_eq!(vias[0].layers, ("F.Cu".to_string(), "B.Cu".to_string()));
    }

    #[test]
    fn does_not_add_when_existing_same_net_via_is_present() {
        let config = config_with_stackup();
        let routes = vec![
            route("N1", "F.Cu", vec![(1.0, 1.0)]),
            route("N1", "B.Cu", vec![(1.0, 1.0)]),
        ];
        let mut vias = vec![ViaResult {
            net_name: "N1".to_string(),
            x: 1.0,
            y: 1.0,
            diameter: 0.45,
            drill: 0.20,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }];

        let added = add_missing_layer_transition_vias(&routes, &mut vias, &config);

        assert_eq!(added, 0);
        assert_eq!(vias.len(), 1);
    }

    #[test]
    fn chooses_smallest_padstack_that_spans_layers() {
        let config = config_with_stackup();
        let routes = vec![
            route("N1", "F.Cu", vec![(1.0, 1.0)]),
            route("N1", "B.Cu", vec![(1.0, 1.0)]),
        ];
        let mut vias = Vec::new();

        let added = add_missing_layer_transition_vias(&routes, &mut vias, &config);

        assert_eq!(added, 1);
        assert_eq!(vias[0].diameter, 0.30);
        assert_eq!(vias[0].drill, 0.12);
    }

    #[test]
    fn skips_unknown_route_layers() {
        let config = config_with_stackup();
        let routes = vec![
            route("N1", "F.Cu", vec![(1.0, 1.0)]),
            route("N1", "Bogus.Cu", vec![(1.0, 1.0)]),
        ];
        let mut vias = Vec::new();

        let added = add_missing_layer_transition_vias(&routes, &mut vias, &config);

        assert_eq!(added, 0);
        assert!(vias.is_empty());
    }

    #[test]
    fn drops_bga_escape_via_when_route_stays_on_pad_layer() {
        let config = config_with_stackup();
        let mut result = routing_result(
            vec![route("BGA_SIG", "F.Cu", vec![(1.0, 1.0), (2.0, 1.0)])],
            vec![via("BGA_SIG", 1.0, 1.0, ("F.Cu", "In1.Cu"))],
        );
        let pad_positions = std::collections::HashMap::from([(
            "BGA_SIG".to_string(),
            vec![(1.0, 1.0, 0.175, 0.175, 0, 0, 0.0)],
        )]);

        let dropped = drop_one_sided_dangling_vias(&mut result, Some(&pad_positions), &config);

        assert_eq!(dropped, 1);
        assert!(result.vias.is_empty());
    }

    #[test]
    fn keeps_via_that_connects_pad_layer_to_inner_route() {
        let config = config_with_stackup();
        let mut result = routing_result(
            vec![route("BGA_SIG", "In1.Cu", vec![(1.0, 1.0), (2.0, 1.0)])],
            vec![via("BGA_SIG", 1.0, 1.0, ("F.Cu", "In1.Cu"))],
        );
        let pad_positions = std::collections::HashMap::from([(
            "BGA_SIG".to_string(),
            vec![(1.0, 1.0, 0.175, 0.175, 0, 0, 0.0)],
        )]);

        let dropped = drop_one_sided_dangling_vias(&mut result, Some(&pad_positions), &config);

        assert_eq!(dropped, 0);
        assert_eq!(result.vias.len(), 1);
    }

    #[test]
    fn keeps_power_pad_via_when_pad_is_stored_as_obstacle_key() {
        let config = config_with_stackup();
        let mut result = routing_result(
            vec![route("+1V2", "In1.Cu", vec![(1.0, 1.0), (2.0, 1.0)])],
            vec![via("+1V2", 1.0, 1.0, ("F.Cu", "In1.Cu"))],
        );
        let pad_positions = std::collections::HashMap::from([(
            "__pad_obstacle__+1V2".to_string(),
            vec![(1.0, 1.0, 0.175, 0.175, 0, 0, 0.0)],
        )]);

        let dropped = drop_one_sided_dangling_vias(&mut result, Some(&pad_positions), &config);

        assert_eq!(dropped, 0);
        assert_eq!(result.vias.len(), 1);
    }

    #[test]
    fn drops_mid_segment_transition_via_with_no_copper_on_other_side() {
        let config = config_with_stackup();
        let mut result = routing_result(
            vec![route("RAIL", "In1.Cu", vec![(0.0, 0.0), (4.0, 0.0)])],
            vec![via("RAIL", 2.0, 0.0, ("In1.Cu", "B.Cu"))],
        );

        let dropped = drop_one_sided_dangling_vias(&mut result, None, &config);

        assert_eq!(dropped, 1);
        assert!(result.vias.is_empty());
    }

    #[test]
    fn pick_padstack_for_span_prefers_hdi_variant_when_present() {
        // Stackup: F.Cu (0), In1.Cu (1), B.Cu (2). Two F→In1 padstacks:
        // the legacy 0.23 BGA microvia and the new 0.175 HDI variant.
        // pick_padstack_for_span("F.Cu", "In1.Cu") should return 0.175.
        let stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: vec![
                crate::geometry::ViaPadstack {
                    from_layer: 0,
                    to_layer: 1,
                    pad_diameter: 0.23,
                    drill: 0.10,
                    clearance: 0.07,
                },
                crate::geometry::ViaPadstack {
                    from_layer: 0,
                    to_layer: 1,
                    pad_diameter: 0.175,
                    drill: 0.075,
                    clearance: 0.05,
                },
            ],
        };
        let pick = pick_padstack_for_span(&stackup, 0, 1, 0.45, 0.20)
            .expect("padstack pick should succeed");
        let (pad_diameter, drill, lo_name, hi_name) = pick;
        assert!((pad_diameter - 0.175).abs() < 1e-9, "got {}", pad_diameter);
        assert!((drill - 0.075).abs() < 1e-9, "got {}", drill);
        assert_eq!(lo_name, "F.Cu");
        assert_eq!(hi_name, "In1.Cu");
    }

    #[test]
    fn pick_padstack_for_span_full_layer_span_uses_thru_when_no_stack_path_exists() {
        // Edge case: pick_padstack_for_span is span-based — for F.Cu(0) → B.Cu(2)
        // it looks for any padstack covering the span, not a 2-hop stack. So
        // it should still return the 0.45 through-via even when only HDI
        // microvias are present. (The 2-hop stacked path is constructed by
        // A* via_edges, not by pick_padstack_for_span — verified separately.)
        let stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: vec![
                crate::geometry::ViaPadstack {
                    from_layer: 0,
                    to_layer: 1,
                    pad_diameter: 0.175,
                    drill: 0.075,
                    clearance: 0.05,
                },
                crate::geometry::ViaPadstack {
                    from_layer: 1,
                    to_layer: 2,
                    pad_diameter: 0.175,
                    drill: 0.075,
                    clearance: 0.05,
                },
                crate::geometry::ViaPadstack {
                    from_layer: 0,
                    to_layer: 2,
                    pad_diameter: 0.45,
                    drill: 0.20,
                    clearance: 0.15,
                },
            ],
        };
        let pick = pick_padstack_for_span(&stackup, 0, 2, 0.45, 0.20)
            .expect("padstack pick should succeed");
        // Full F→B span: the 0.45 through-via is the only single-padstack
        // that covers it; HDI microvias only cover a sub-span.
        assert!(
            (pick.0 - 0.45).abs() < 1e-9,
            "expected 0.45 thru-via, got {}",
            pick.0
        );
    }
}
