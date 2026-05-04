use crate::routing_types::*;

impl RoutingResult {
    pub(crate) fn refresh_fragment_index(&mut self, config: &RoutingConfig) {
        self.fragment_index = NetFragmentIndex::from_routing_result(self, config);
    }

    pub(crate) fn rebuild_blocker_oracle_from_failures(&mut self) {
        self.blocker_oracle =
            crate::blocker_oracle::BlockerOracle::from_event_records(&self.event_records);
    }

    pub(crate) fn canonicalize_vias(&mut self, config: &RoutingConfig) {
        self.vias = canonicalize_via_results(std::mem::take(&mut self.vias), config);
    }

    /// Drop emitted vias that conflict with same-net structures already on
    /// the board, namely:
    ///
    ///   1. **PTH pads of the same net**: a through-hole pin already drills
    ///      the entire stackup, so any blind/through via stacked on top
    ///      duplicates the hole and trips DRC `holes_co_located`. The
    ///      net's connectivity is preserved by the PTH itself.
    ///   2. **Same-net vias too close to drill** (Phase 2): two same-net
    ///      vias whose hole edges are within 0.25 mm trigger DRC
    ///      `hole_to_hole`. We retain the first one seen and drop later
    ///      duplicates — the surviving via still provides the layer
    ///      transition for either site (they're on the same net).
    ///
    /// Mirror of the dedup that `power_vias.rs` already does inline before
    /// emitting power vias; this pass catches the OTHER emission paths
    /// (signal A* path, BGA fanout, rescue, ripup, etc.) by filtering at
    /// the result chokepoint. See `via_dedup` module for primitives.
    pub(crate) fn dedup_vias_against_pth_and_clusters(&mut self, config: &RoutingConfig) {
        self.vias = crate::via_dedup::filter_vias(std::mem::take(&mut self.vias), config);
    }

    pub(crate) fn push_failure_record(
        &mut self,
        net_name: impl Into<String>,
        kind: RoutingEventKind,
        stage: impl Into<String>,
        detail: impl Into<String>,
        location: Option<(f64, f64, u8)>,
        blockers: Vec<String>,
    ) {
        let record = RoutingEventRecord {
            net_name: net_name.into(),
            kind,
            stage: stage.into(),
            detail: detail.into(),
            location,
            blockers,
        };
        self.blocker_oracle.record_event(&record);
        self.event_records.push(record);
    }

    pub(crate) fn extend_failure_records(
        &mut self,
        records: impl IntoIterator<Item = RoutingEventRecord>,
    ) {
        for record in records {
            self.blocker_oracle.record_event(&record);
            self.event_records.push(record);
        }
    }
}

pub(crate) fn drop_failed_net_geometry(result: &mut RoutingResult, label: &str) -> (usize, usize) {
    if result.failed.is_empty() {
        return (0, 0);
    }
    let failed: std::collections::HashSet<&str> =
        result.failed.iter().map(|n| n.as_str()).collect();
    let before_routes = result.routes.len();
    let before_vias = result.vias.len();
    result
        .routes
        .retain(|route| !failed.contains(route.net_name.as_str()));
    result
        .vias
        .retain(|via| !failed.contains(via.net_name.as_str()));
    let dropped_routes = before_routes - result.routes.len();
    let dropped_vias = before_vias - result.vias.len();
    if dropped_routes > 0 || dropped_vias > 0 {
        eprintln!(
            "  {}: dropped {} routes + {} vias from {} failed nets",
            label,
            dropped_routes,
            dropped_vias,
            failed.len()
        );
    }
    (dropped_routes, dropped_vias)
}

pub(crate) fn clear_plane_net_failures(
    result: &mut RoutingResult,
    plane_map: &std::collections::HashMap<String, String>,
    label: &str,
) -> usize {
    if plane_map.is_empty() || result.failed.is_empty() {
        return 0;
    }
    let before_failed = result.failed.len();
    result.failed.retain(|net| !plane_map.contains_key(net));
    let removed_failed = before_failed - result.failed.len();
    if removed_failed == 0 {
        return 0;
    }

    let before_records = result.event_records.len();
    result
        .event_records
        .retain(|record| !plane_map.contains_key(&record.net_name));
    result.rebuild_blocker_oracle_from_failures();
    eprintln!(
        "  {}: cleared {} plane-net failure marker(s), {} failure record(s)",
        label,
        removed_failed,
        before_records - result.event_records.len()
    );
    removed_failed
}

fn canonicalize_via_results(vias: Vec<ViaResult>, config: &RoutingConfig) -> Vec<ViaResult> {
    use std::collections::HashMap;

    let layer_index = |name: &str| -> Option<usize> {
        config
            .stackup
            .layer_names
            .iter()
            .position(|layer| layer == name)
    };

    let mut out: Vec<ViaResult> = Vec::with_capacity(vias.len());
    let mut by_site: HashMap<(i64, i64, String), usize> = HashMap::new();

    for via in vias {
        let key = (
            (via.x * 10_000.0).round() as i64,
            (via.y * 10_000.0).round() as i64,
            via.net_name.clone(),
        );

        if let Some(&idx) = by_site.get(&key) {
            let existing = &mut out[idx];
            let Some(a0) = layer_index(&existing.layers.0) else {
                continue;
            };
            let Some(a1) = layer_index(&existing.layers.1) else {
                continue;
            };
            let Some(b0) = layer_index(&via.layers.0) else {
                continue;
            };
            let Some(b1) = layer_index(&via.layers.1) else {
                continue;
            };
            let lo = a0.min(a1).min(b0.min(b1));
            let hi = a0.max(a1).max(b0.max(b1));
            existing.layers = (
                config.stackup.layer_names[lo].clone(),
                config.stackup.layer_names[hi].clone(),
            );
            existing.diameter = existing.diameter.max(via.diameter);
            existing.drill = existing.drill.max(via.drill);
        } else {
            by_site.insert(key, out.len());
            out.push(via);
        }
    }

    out
}
