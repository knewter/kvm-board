//! Hint builders for multi-round routing feedback.
//!
//! Adapted from crates/pipeline/src/orchestrate.rs to work with pcb-detailed-router.

use std::collections::{HashMap, HashSet};
use pcb_router::routing_types::{RoutingEventRecord, RoutingEventKind, EscapeSiteAvoidHint};
use pcb_router::geometry::Stackup;

/// Build escape site avoid hints from routing event records.
///
/// Mirrors the legacy pipeline's multi-round feedback: when the router reports
/// via-track or via-pad collisions, we quantize the locations and create hints
/// for the next round to avoid those sites.
pub fn build_escape_site_avoid_hints(
    failure_records: &[RoutingEventRecord],
    stackup: &Stackup,
) -> Vec<EscapeSiteAvoidHint> {
    const MAX_HINTS_TOTAL: usize = 64;
    const MAX_HINTS_PER_NET: usize = 4;
    const SITE_QUANT: f64 = 10_000.0;
    const DEFAULT_ESCAPE_SITE_RADIUS_MM: f64 = 0.07;

    let mut hints = Vec::new();
    let mut seen = HashSet::<(String, i64, i64, u8)>::new();
    let mut per_net = HashMap::<String, usize>::new();

    for record in failure_records.iter().rev() {
        if !matches!(
            record.kind,
            RoutingEventKind::ViaTrackCollisionDrop | RoutingEventKind::ViaPadCollisionDrop
        ) {
            continue;
        }
        let Some((x, y, layer)) = record.location else {
            continue;
        };
        if (layer as usize) >= stackup.num_layers {
            continue;
        }
        let key = (
            record.net_name.clone(),
            (x * SITE_QUANT).round() as i64,
            (y * SITE_QUANT).round() as i64,
            layer,
        );
        if !seen.insert(key) {
            continue;
        }
        let count = per_net.entry(record.net_name.clone()).or_insert(0);
        if *count >= MAX_HINTS_PER_NET {
            continue;
        }
        *count += 1;
        hints.push(EscapeSiteAvoidHint {
            net_name: record.net_name.clone(),
            location: (x, y, layer),
            radius_mm: DEFAULT_ESCAPE_SITE_RADIUS_MM,
            blockers: record.blockers.clone(),
        });
        if hints.len() >= MAX_HINTS_TOTAL {
            break;
        }
    }

    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then_with(|| a.location.2.cmp(&b.location.2))
            .then_with(|| a.location.0.total_cmp(&b.location.0))
            .then_with(|| a.location.1.total_cmp(&b.location.1))
    });
    hints
}
