//! Shared via / padstack helpers used by multiple router submodules.
//!
//! Centralises the "narrowest spanning padstack" lookup that
//! `offset_twin` and `coupled_pair::mirror_p_vias_to_n` previously
//! duplicated as inline closures — one operating on `ViaResult` (string
//! layer names) and one on `Via` (numeric layer indices). Each caller
//! produces the (from_layer, to_layer) pair in its own way, then this
//! module picks the matching padstack.

use crate::geometry::Stackup;
use crate::obstacles::ViaPadstack;

/// Pick the narrowest padstack in `stackup.padstacks` whose layer span
/// covers `[from_layer.min(to_layer), from_layer.max(to_layer)]`.
///
/// Tie-break by smaller pad diameter, matching the cost preference in
/// `vg_3d::build_via_edges`. Returns `None` if no padstack fits the
/// requested span (caller treats this as "twin via cannot be placed").
pub(crate) fn padstack_spanning_layers(
    from_layer: u8,
    to_layer: u8,
    stackup: &Stackup,
) -> Option<(usize, &ViaPadstack)> {
    let (lo, hi) = (from_layer.min(to_layer), from_layer.max(to_layer));
    stackup
        .padstacks
        .iter()
        .enumerate()
        .filter(|(_, ps)| {
            let p_lo = ps.from_layer.min(ps.to_layer);
            let p_hi = ps.from_layer.max(ps.to_layer);
            p_lo <= lo && p_hi >= hi
        })
        .min_by(|a, b| {
            let span_a = a.1.from_layer.abs_diff(a.1.to_layer);
            let span_b = b.1.from_layer.abs_diff(b.1.to_layer);
            span_a
                .cmp(&span_b)
                .then_with(|| a.1.pad_diameter.partial_cmp(&b.1.pad_diameter).unwrap())
        })
}
