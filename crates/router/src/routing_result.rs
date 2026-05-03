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
    // Keyed by (x_quant, y_quant, net_name, lo_layer, hi_layer) so that vias
    // with the SAME layer span dedupe but vias with DIFFERENT spans (e.g.
    // a stacked microvia pair F→In1 + In1→B) remain as separate via
    // elements. Merging stacked microvias into one big through-via was
    // bloating the output pad to the larger padstack's diameter (0.45mm
    // through-via instead of 0.23mm BGA microvia + 0.25mm In1-B microvia),
    // which broke neighbor clearance at 0.5mm BGA pitch and prevented
    // adjacent N-side pairs from placing their own escape vias (kvm-board
    // HDMICN/HDMID0N/HDMID2N failure pattern, 2026-05-03).
    let mut by_site: HashMap<(i64, i64, String, usize, usize), usize> = HashMap::new();

    for via in vias {
        let Some(a0) = layer_index(&via.layers.0) else {
            // Unknown layer name — preserve the via as-is, no dedupe.
            out.push(via);
            continue;
        };
        let Some(a1) = layer_index(&via.layers.1) else {
            out.push(via);
            continue;
        };
        let lo = a0.min(a1);
        let hi = a0.max(a1);
        let key = (
            (via.x * 10_000.0).round() as i64,
            (via.y * 10_000.0).round() as i64,
            via.net_name.clone(),
            lo,
            hi,
        );

        if let Some(&idx) = by_site.get(&key) {
            // Identical-span duplicate: merge geometry conservatively (max
            // pad/drill) since the spans match. This is the classic
            // dedupe case.
            let existing = &mut out[idx];
            existing.diameter = existing.diameter.max(via.diameter);
            existing.drill = existing.drill.max(via.drill);
        } else {
            by_site.insert(key, out.len());
            out.push(via);
        }
    }

    out
}
