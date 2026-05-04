//! GND/power via placement after routing.
//!
//! For each pad on a net that has an associated plane layer, drop a via from
//! the pad's outer copper layer (F.Cu or B.Cu) to the plane layer, avoiding
//! collisions with existing pads, vias, and traces.
//!
//! Phase 5 (dense-BGA fallback): try the microvia padstack *in-pad* first
//! before falling back to an expanded radial search. This fixes the failure
//! mode where the standard via padstack (0.45 mm pad) has no legal landing
//! position around a 0.5 mm-pitch BGA pad because every slot in the fan
//! collides with a neighbouring pad.
//!
//! NOTE: this module works in 2D only. The real board has a 6-layer stackup
//! whose plane layer names (e.g. "In2.Cu", "In3.Cu") are NOT mirrored into
//! the reduced signal-layer `Stackup::layer_names` seen by the router, so
//! layer-aware collision checks via `LayeredObstacles` would be unreliable.
//! Physical-layer clearance is handled separately by the router, and the
//! power vias only need to steer clear of other copper in 2D.

use crate::dense_package::extract_dense_packages;
use crate::geometry::Stackup;
use crate::router::{RouteResult, ViaResult};
use std::collections::HashMap;

/// A circular keepout for 2D via placement:
/// `(x, y, radius, own_net)` where `own_net` is the net the keepout belongs
/// to (so we can ignore same-net collisions).
#[derive(Clone)]
struct Keepout {
    x: f64,
    y: f64,
    r: f64,
    net: String,
}

/// A rectangular pad obstacle for 2D keepout check.
#[derive(Clone)]
struct Obs {
    x_min: f64,
    y_min: f64,
    x_max: f64,
    y_max: f64,
    net: String,
}

/// A trace segment with half-width and layer name, for layer-aware
/// capsule-vs-circle clearance. A F.Cu→In1.Cu microvia power via only
/// spans F.Cu and In1.Cu, so a segment on In4.Cu or B.Cu cannot block it.
#[derive(Clone)]
struct Seg {
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    half_w: f64,
    net: String,
    layer: String,
}

/// Small in-pad candidate offsets for microvia placement. This lets the
/// placer recover pads whose center is clipped by a foreign trace while still
/// keeping the via wholly inside the pad copper.
const IN_PAD_OFFSETS: &[(f64, f64)] = &[
    (0.0, 0.0),
    (0.05, 0.0),
    (-0.05, 0.0),
    (0.0, 0.05),
    (0.0, -0.05),
    (0.04, 0.04),
    (-0.04, 0.04),
    (0.04, -0.04),
    (-0.04, -0.04),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowerAccessSiteMode {
    FullPlaneDrop,
    EscapeStage1,
}

#[derive(Debug, Clone)]
pub struct PowerAccessSite {
    pub x: f64,
    pub y: f64,
    pub pad_diameter: f64,
    pub drill: f64,
    pub clearance: f64,
    pub via_layers: Vec<(String, String)>,
    pub mode: PowerAccessSiteMode,
}

#[derive(Debug, Clone, Default)]
pub struct PowerAccessPlan {
    pub by_pad: HashMap<String, Vec<PowerAccessSite>>,
}

pub fn power_access_pad_key(net_name: &str, px: f64, py: f64) -> String {
    format!("{net_name}:{px:.4}:{py:.4}")
}

fn offset_fits_inside_pad(dx: f64, dy: f64, hw: f64, hh: f64, pad_diameter: f64) -> bool {
    let pad_r = pad_diameter * 0.5;
    dx.abs() + pad_r <= hw + 1e-6 && dy.abs() + pad_r <= hh + 1e-6
}

fn expanded_bga_power_exit_enabled() -> bool {
    std::env::var("KVM_POWER_VIA_EXPANDED_EXITS")
        .map(|value| matches!(value.to_ascii_lowercase().as_str(), "1" | "true" | "yes"))
        .unwrap_or(false)
}

fn bga_power_exit_margins(expanded: bool) -> &'static [f64] {
    if expanded {
        &[2.0, 3.0, 4.0]
    } else {
        &[2.0]
    }
}

fn emit_vias_for_layers(
    result_vias: &mut Vec<ViaResult>,
    net_name: &str,
    x: f64,
    y: f64,
    diameter: f64,
    drill: f64,
    layers: &[(String, String)],
) {
    for (top, bot) in layers {
        result_vias.push(ViaResult {
            net_name: net_name.to_string(),
            x,
            y,
            diameter,
            drill,
            layers: (top.clone(), bot.clone()),
        });
    }
}

fn emit_stub_and_obstacle(
    result_stubs: &mut Vec<RouteResult>,
    seg_obs: &mut Vec<Seg>,
    net_name: &str,
    points: Vec<(f64, f64)>,
    layer: &str,
    width: f64,
) {
    for w in points.windows(2) {
        let (x1, y1) = w[0];
        let (x2, y2) = w[1];
        seg_obs.push(Seg {
            x1,
            y1,
            x2,
            y2,
            half_w: width / 2.0,
            net: net_name.to_string(),
            layer: layer.to_string(),
        });
    }
    result_stubs.push(RouteResult {
        net_name: net_name.to_string(),
        points,
        layer: layer.to_string(),
        width,
    });
}

fn stacked_or_single_via_layers(
    top: &str,
    bot: &str,
    all_layers: &[String],
) -> Vec<(String, String)> {
    let top_idx = all_layers.iter().position(|layer| layer == top);
    let bot_idx = all_layers.iter().position(|layer| layer == bot);
    match (top_idx, bot_idx) {
        (Some(a), Some(b)) if a > b => vec![(bot.to_string(), top.to_string())],
        _ => vec![(top.to_string(), bot.to_string())],
    }
}

/// True iff the circle `(cx, cy, r)` overlaps the rectangle.
fn circle_vs_rect(cx: f64, cy: f64, r: f64, o: &Obs) -> bool {
    let nx = cx.clamp(o.x_min, o.x_max);
    let ny = cy.clamp(o.y_min, o.y_max);
    let dx = cx - nx;
    let dy = cy - ny;
    dx * dx + dy * dy < r * r
}

/// Check if a segment (capsule with half-width `hw`) overlaps a rectangle.
/// Uses Minkowski sum: expand the rect by `hw` on each side, then check if
/// the segment intersects the expanded rect.
fn segment_vs_rect(x1: f64, y1: f64, x2: f64, y2: f64, hw: f64, o: &Obs) -> bool {
    // Expand rect by half-width
    let ex_min = o.x_min - hw;
    let ey_min = o.y_min - hw;
    let ex_max = o.x_max + hw;
    let ey_max = o.y_max + hw;

    // Check if either endpoint is inside expanded rect
    if x1 >= ex_min && x1 <= ex_max && y1 >= ey_min && y1 <= ey_max {
        return true;
    }
    if x2 >= ex_min && x2 <= ex_max && y2 >= ey_min && y2 <= ey_max {
        return true;
    }

    // Check segment vs each edge of expanded rect using parametric intersection
    let dx = x2 - x1;
    let dy = y2 - y1;

    // Helper: does segment cross a horizontal line y=yv between x=xa..xb?
    let crosses_h = |yv: f64, xa: f64, xb: f64| -> bool {
        if dy.abs() < 1e-12 {
            return false;
        }
        let t = (yv - y1) / dy;
        if t < 0.0 || t > 1.0 {
            return false;
        }
        let xi = x1 + t * dx;
        xi >= xa && xi <= xb
    };
    // Helper: does segment cross a vertical line x=xv between y=ya..yb?
    let crosses_v = |xv: f64, ya: f64, yb: f64| -> bool {
        if dx.abs() < 1e-12 {
            return false;
        }
        let t = (xv - x1) / dx;
        if t < 0.0 || t > 1.0 {
            return false;
        }
        let yi = y1 + t * dy;
        yi >= ya && yi <= yb
    };

    crosses_h(ey_min, ex_min, ex_max)
        || crosses_h(ey_max, ex_min, ex_max)
        || crosses_v(ex_min, ey_min, ey_max)
        || crosses_v(ex_max, ey_min, ey_max)
}

/// Check if a stub trace (capsule) from (sx,sy) to (ex,ey) with half-width `hw`
/// crosses any foreign obstacle (rect, segment, or circular via).
/// Layer-aware stub check. Pass `stub_layer` (e.g. "In1.Cu") to filter
/// out trace segments on other layers — they don't physically interact
/// with a stub on a different copper layer.
fn stub_crosses_foreign_on_layer(
    sx: f64,
    sy: f64,
    ex: f64,
    ey: f64,
    hw: f64,
    own_net: &str,
    stub_layer: &str,
    rect_obs: &[Obs],
    seg_obs: &[Seg],
    circle_obs: &[Keepout],
) -> bool {
    // Check vs rectangular pad obstacles
    for o in rect_obs {
        if o.net == own_net {
            continue;
        }
        if segment_vs_rect(sx, sy, ex, ey, hw, o) {
            return true;
        }
    }
    // Check vs trace segments: minimum distance between two same-layer segments
    // must exceed the sum of half-widths. A stub on layer X is not blocked by a
    // trace on a different copper layer.
    for s in seg_obs {
        if s.net == own_net {
            continue;
        }
        if !stub_layer.is_empty() && !s.layer.is_empty() && s.layer != stub_layer {
            continue;
        }
        let min_d = hw + s.half_w;
        if segments_min_dist2(sx, sy, ex, ey, s.x1, s.y1, s.x2, s.y2) < min_d * min_d {
            return true;
        }
    }
    // Check vs circular via keepouts
    let stub_seg = Seg {
        x1: sx,
        y1: sy,
        x2: ex,
        y2: ey,
        half_w: hw,
        net: String::new(),
        layer: String::new(),
    };
    for v in circle_obs {
        if v.net == own_net {
            continue;
        }
        let min_d = hw + v.r;
        if point_seg_dist2(v.x, v.y, &stub_seg) < min_d * min_d {
            return true;
        }
    }
    false
}

/// Squared minimum distance between two line segments.
fn segments_min_dist2(
    ax1: f64,
    ay1: f64,
    ax2: f64,
    ay2: f64,
    bx1: f64,
    by1: f64,
    bx2: f64,
    by2: f64,
) -> f64 {
    // Check if segments intersect (distance = 0)
    if segments_intersect(ax1, ay1, ax2, ay2, bx1, by1, bx2, by2) {
        return 0.0;
    }
    // Min of point-to-segment distances for all 4 endpoint combinations
    let sa = Seg {
        x1: ax1,
        y1: ay1,
        x2: ax2,
        y2: ay2,
        half_w: 0.0,
        net: String::new(),
        layer: String::new(),
    };
    let sb = Seg {
        x1: bx1,
        y1: by1,
        x2: bx2,
        y2: by2,
        half_w: 0.0,
        net: String::new(),
        layer: String::new(),
    };
    let d1 = point_seg_dist2(ax1, ay1, &sb);
    let d2 = point_seg_dist2(ax2, ay2, &sb);
    let d3 = point_seg_dist2(bx1, by1, &sa);
    let d4 = point_seg_dist2(bx2, by2, &sa);
    d1.min(d2).min(d3).min(d4)
}

/// Do two line segments intersect?
fn segments_intersect(
    ax1: f64,
    ay1: f64,
    ax2: f64,
    ay2: f64,
    bx1: f64,
    by1: f64,
    bx2: f64,
    by2: f64,
) -> bool {
    let cross = |ox: f64, oy: f64, dx: f64, dy: f64, px: f64, py: f64| -> f64 {
        dx * (py - oy) - dy * (px - ox)
    };
    let dx_a = ax2 - ax1;
    let dy_a = ay2 - ay1;
    let dx_b = bx2 - bx1;
    let dy_b = by2 - by1;
    let d1 = cross(ax1, ay1, dx_a, dy_a, bx1, by1);
    let d2 = cross(ax1, ay1, dx_a, dy_a, bx2, by2);
    let d3 = cross(bx1, by1, dx_b, dy_b, ax1, ay1);
    let d4 = cross(bx1, by1, dx_b, dy_b, ax2, ay2);
    if d1 * d2 < 0.0 && d3 * d4 < 0.0 {
        return true;
    }
    false
}

/// Squared distance from a point to a line segment.
fn point_seg_dist2(px: f64, py: f64, s: &Seg) -> f64 {
    let dx = s.x2 - s.x1;
    let dy = s.y2 - s.y1;
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-20 {
        let ex = px - s.x1;
        let ey = py - s.y1;
        return ex * ex + ey * ey;
    }
    let t = ((px - s.x1) * dx + (py - s.y1) * dy) / l2;
    let t = t.clamp(0.0, 1.0);
    let qx = s.x1 + t * dx;
    let qy = s.y1 + t * dy;
    let ex = px - qx;
    let ey = py - qy;
    ex * ex + ey * ey
}

/// Place power-plane drop vias for any net that has a plane layer entry in
/// `plane_map`.
///
/// `plane_map` maps net name → plane layer name (e.g.
/// `{"GND": "In2.Cu", "+3V3": "In3.Cu"}`). Nets not in the map are skipped;
/// they are assumed to be routed as ordinary signals.
///
/// Pads with `layer == 255` are through-hole and already connect all layers,
/// so no extra via is needed. SMD pads with `layer == 3` are on B.Cu, all
/// other SMD pads are treated as F.Cu.
///
/// `stackup` is consulted only for padstack geometry — `padstacks[0]` is the
/// BGA microvia added in Phase 1 (0.25 mm pad, 0.15 mm drill, 0.09 mm
/// clearance). Phase 5 tries this microvia IN-PAD first, then falls back to
/// an expanded radial search with a larger through-via padstack.
/// Result of power via placement: vias + stub traces connecting radial vias
/// back to their source pads on the outer copper layer.
pub struct PowerViaResult {
    pub vias: Vec<ViaResult>,
    /// Short trace stubs from pad center to radial via position (same net,
    /// same outer layer, microvia width).  Without these, radial power vias
    /// are "dangling" on the outer layer.
    pub stubs: Vec<RouteResult>,
    /// Plane-backed pads that could not receive an access via/stub.
    pub failed_pads: Vec<PowerAccessFailure>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PowerAccessFailure {
    pub net_name: String,
    pub pad_key: String,
    pub x: f64,
    pub y: f64,
    pub reason: String,
}

/// Optional board boundary for filtering out off-board pads.
pub struct BoardBounds {
    pub x_min: f64,
    pub y_min: f64,
    pub x_max: f64,
    pub y_max: f64,
}

pub fn place_power_vias(
    routes: &[RouteResult],
    existing_vias: &[ViaResult],
    pad_positions: &HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &HashMap<String, String>,
    stackup: &Stackup,
) -> PowerViaResult {
    place_power_vias_bounded_with_access_plan(
        routes,
        existing_vias,
        pad_positions,
        plane_map,
        stackup,
        None,
        None,
        None,
    )
}

pub fn plan_power_access_sites(
    pad_positions: &HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &HashMap<String, String>,
    stackup: &Stackup,
    all_layers: Option<&[String]>,
) -> PowerAccessPlan {
    let dense_packages = extract_dense_packages(pad_positions);
    let micro_pad_d = stackup
        .padstacks
        .first()
        .map(|p| p.pad_diameter)
        .unwrap_or(0.25);
    let micro_drill = stackup.padstacks.first().map(|p| p.drill).unwrap_or(0.15);
    let micro_clear = stackup
        .padstacks
        .first()
        .map(|p| p.clearance)
        .unwrap_or(0.09);

    let signal_layers = &stackup.layer_names;
    let outer_top = signal_layers
        .first()
        .cloned()
        .unwrap_or_else(|| "F.Cu".into());
    let outer_bot = signal_layers
        .last()
        .cloned()
        .unwrap_or_else(|| "B.Cu".into());
    let inner_top = signal_layers
        .get(1)
        .cloned()
        .unwrap_or_else(|| outer_bot.clone());
    let layer_order: Vec<String> = match all_layers {
        Some(layers) => layers.to_vec(),
        None => signal_layers.clone(),
    };

    let mut pad_positions_sorted: Vec<_> = pad_positions.iter().collect();
    pad_positions_sorted.sort_by(|a, b| a.0.cmp(b.0));

    let mut plan = PowerAccessPlan::default();
    for (net_name, pads) in pad_positions_sorted {
        let real_net: String = if let Some(stripped) = net_name.strip_prefix("__pad_obstacle__") {
            stripped.to_string()
        } else {
            net_name.clone()
        };
        let Some(plane_layer) = plane_map.get(&real_net) else {
            continue;
        };

        for &(px, py, hw, hh, layer, _, _) in pads {
            if layer == 255 {
                continue;
            }
            let copper_layer: &str = if (layer as usize) == signal_layers.len().saturating_sub(1) {
                &outer_bot
            } else {
                &outer_top
            };
            let pad_inside_dense_package = dense_packages
                .iter()
                .any(|package| package.contains(px, py, 0.1));

            let (via_layers, mode) = if pad_inside_dense_package && copper_layer == outer_top {
                (
                    stacked_or_single_via_layers(&outer_top, &inner_top, &layer_order),
                    PowerAccessSiteMode::EscapeStage1,
                )
            } else {
                (
                    stacked_or_single_via_layers(copper_layer, plane_layer, &layer_order),
                    PowerAccessSiteMode::FullPlaneDrop,
                )
            };
            if via_layers.is_empty() {
                continue;
            }

            let key = power_access_pad_key(&real_net, px, py);
            let entry = plan.by_pad.entry(key).or_default();
            for &(dx, dy) in IN_PAD_OFFSETS {
                if !offset_fits_inside_pad(dx, dy, hw, hh, micro_pad_d) {
                    continue;
                }
                entry.push(PowerAccessSite {
                    x: px + dx,
                    y: py + dy,
                    pad_diameter: micro_pad_d,
                    drill: micro_drill,
                    clearance: micro_clear,
                    via_layers: via_layers.clone(),
                    mode,
                });
            }
        }
    }

    plan
}

pub fn place_power_vias_bounded(
    routes: &[RouteResult],
    existing_vias: &[ViaResult],
    pad_positions: &HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &HashMap<String, String>,
    stackup: &Stackup,
    board_bounds: Option<&BoardBounds>,
    // Full copper layer order top→bottom, e.g.
    // ["F.Cu", "In1.Cu", "In2.Cu", "In3.Cu", "In4.Cu", "B.Cu"].
    // Required for layer-aware via-vs-trace collision checks. When None,
    // falls back to the signal-only stackup.layer_names (approximate —
    // plane layers won't be recognised).
    all_layers: Option<&[String]>,
) -> PowerViaResult {
    place_power_vias_bounded_with_access_plan(
        routes,
        existing_vias,
        pad_positions,
        plane_map,
        stackup,
        board_bounds,
        all_layers,
        None,
    )
}

pub fn place_power_vias_bounded_with_access_plan(
    routes: &[RouteResult],
    existing_vias: &[ViaResult],
    pad_positions: &HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &HashMap<String, String>,
    stackup: &Stackup,
    board_bounds: Option<&BoardBounds>,
    all_layers: Option<&[String]>,
    access_plan: Option<&PowerAccessPlan>,
) -> PowerViaResult {
    let reserve_planned_access_sites = std::env::var("KVM_POWER_VIA_PLANNED_SITE_RESERVATIONS")
        .map(|value| value != "0")
        .unwrap_or(false);
    place_power_vias_bounded_with_access_plan_options(
        routes,
        existing_vias,
        pad_positions,
        plane_map,
        stackup,
        board_bounds,
        all_layers,
        access_plan,
        reserve_planned_access_sites,
    )
}

fn place_power_vias_bounded_with_access_plan_options(
    routes: &[RouteResult],
    existing_vias: &[ViaResult],
    pad_positions: &HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &HashMap<String, String>,
    stackup: &Stackup,
    board_bounds: Option<&BoardBounds>,
    all_layers: Option<&[String]>,
    access_plan: Option<&PowerAccessPlan>,
    reserve_planned_access_sites: bool,
) -> PowerViaResult {
    // Dense package regions. When a plane-backed pad falls inside one of
    // these regions we use escape-then-plane instead of a single via so the
    // through-via doesn't land in fine-pitch pad fields.
    let dense_packages = extract_dense_packages(pad_positions);
    // ------------------------------------------------------------------
    // Padstack catalog
    // ------------------------------------------------------------------
    // Phase 1 puts the BGA microvia at index 0 of the default stackup.
    // For robustness we still fall back to hard-coded defaults if the
    // caller passed a stackup without any padstacks.
    let micro_pad_d = stackup
        .padstacks
        .get(0)
        .map(|p| p.pad_diameter)
        .unwrap_or(0.25);
    let micro_drill = stackup.padstacks.get(0).map(|p| p.drill).unwrap_or(0.15);
    let micro_clear = stackup
        .padstacks
        .get(0)
        .map(|p| p.clearance)
        .unwrap_or(0.09);

    // Standard (through) via — index 1 in the default catalog.
    let std_pad_d = stackup
        .padstacks
        .get(1)
        .map(|p| p.pad_diameter)
        .unwrap_or(0.45);
    let std_drill = stackup.padstacks.get(1).map(|p| p.drill).unwrap_or(0.20);
    let std_clear = stackup
        .padstacks
        .get(1)
        .map(|p| p.clearance)
        .unwrap_or(0.15);

    // Resolve layer names from the stackup so we don't hardcode "F.Cu",
    // "In1.Cu", etc. The router's `stackup.layer_names` holds the signal
    // layers in order top→bottom (e.g. for our 6-layer board with planes
    // on In2/In3, this is ["F.Cu", "In1.Cu", "In4.Cu", "B.Cu"]).
    // `all_layers` (when provided) holds the full physical layer order
    // including plane layers — used for accurate via-span calculations.
    let signal_layers = &stackup.layer_names;
    let outer_top = signal_layers
        .first()
        .cloned()
        .unwrap_or_else(|| "F.Cu".into());
    let outer_bot = signal_layers
        .last()
        .cloned()
        .unwrap_or_else(|| "B.Cu".into());
    // First inner signal layer adjacent to F.Cu — the "shallowest" target
    // for a true blind microvia from the top side.
    let inner_top = signal_layers
        .get(1)
        .cloned()
        .unwrap_or_else(|| outer_bot.clone());

    // Determinism: HashMap iteration order is unstable. Sort by net name so
    // obstacle placement (and thus subsequent via positions) is reproducible.
    let mut pad_positions_sorted: Vec<_> = pad_positions.iter().collect();
    pad_positions_sorted.sort_by(|a, b| a.0.cmp(b.0));

    // ------------------------------------------------------------------
    // Build initial 2D obstacle set
    // ------------------------------------------------------------------
    let mut rect_obs: Vec<Obs> = Vec::new();
    for (net, pads) in &pad_positions_sorted {
        // Net name used for "ignore own net" matching. The Python pipeline
        // rekeys plane-backed nets to `__pad_obstacle__<real>` so the signal
        // router treats them as avoid-only. We strip that prefix here so a
        // power via on the same real net (e.g. GND) does NOT trip over its
        // own pad obstacles.
        //
        // `__pth_obstacle__...` and `__pad_obstacle__nonet_...` /
        // `__pad_obstacle__unconnected-(...)` / `__pad_obstacle__Net-(...)`
        // stand-ins remain distinct — they're not same-net with anything.
        let obs_net = if let Some(rest) = net.strip_prefix("__pad_obstacle__") {
            if rest.starts_with("nonet_")
                || rest.starts_with("unconnected-(")
                || rest.starts_with("Net-(")
            {
                (*net).clone()
            } else {
                rest.to_string()
            }
        } else if net.starts_with("__pth_obstacle__") {
            (*net).clone()
        } else {
            (*net).clone()
        };
        for &(x, y, hw, hh, _layer, _, _) in *pads {
            rect_obs.push(Obs {
                x_min: x - hw,
                y_min: y - hh,
                x_max: x + hw,
                y_max: y + hh,
                net: obs_net.clone(),
            });
        }
    }
    // Trace segments as real segments so we can do capsule-vs-circle
    // clearance. AABB-based checks over-approximate diagonal traces and
    // block the whole BGA area.
    let mut seg_obs: Vec<Seg> = Vec::new();
    for r in routes {
        let hw = r.width / 2.0;
        for w in r.points.windows(2) {
            let (x1, y1) = w[0];
            let (x2, y2) = w[1];
            seg_obs.push(Seg {
                x1,
                y1,
                x2,
                y2,
                half_w: hw,
                net: r.net_name.clone(),
                layer: r.layer.clone(),
            });
        }
    }
    // Pre-existing vias as circular keepouts
    let mut circle_obs: Vec<Keepout> = Vec::new();
    for v in existing_vias {
        circle_obs.push(Keepout {
            x: v.x,
            y: v.y,
            r: v.diameter / 2.0,
            net: v.net_name.clone(),
        });
    }
    // Reserve the primary planned access site for every plane pad before the
    // greedy pass emits any stubs. Otherwise an early plane-net escape can run
    // across a later pad's future microvia landing and make the later access
    // impossible. Same-net reservations are ignored by the fit/stub checks, so
    // this only prevents cross-net power-access starvation.
    if reserve_planned_access_sites {
        if let Some(plan) = access_plan {
            let mut seen_sites = std::collections::HashSet::new();
            let mut planned = 0usize;
            for (pad_key, sites) in &plan.by_pad {
                let Some(net_name) = pad_key.split(':').next() else {
                    continue;
                };
                let Some(site) = sites.first() else {
                    continue;
                };
                let key = (
                    net_name.to_string(),
                    (site.x * 10_000.0).round() as i64,
                    (site.y * 10_000.0).round() as i64,
                );
                if !seen_sites.insert(key) {
                    continue;
                }
                circle_obs.push(Keepout {
                    x: site.x,
                    y: site.y,
                    r: site.pad_diameter * 0.5 + site.clearance,
                    net: net_name.to_string(),
                });
                planned += 1;
            }
            if planned > 0 {
                eprintln!("  power_vias: reserved {} planned access site(s)", planned);
            }
        }
    }

    // Clearance check: circle at (cx, cy) with padstack clearance `clear`.
    // Its keep-out radius is `pad_radius + clear`; a foreign obstacle must
    // stay at least `clear` away from the pad edge.
    //
    // Returns Ok(()) on success or Err(reason_string) identifying which
    // obstacle blocked — the error string is used for diagnostic logging
    // when all attempts fail.
    // Layer-aware fits check. A via spans from `via_top` layer to
    // `via_bot` layer (inclusive) in the copper-stack order defined by
    // the caller's `all_layers` sequence (top→bottom). A trace on a
    // layer outside this span cannot physically block the via.
    //
    // `all_layers` comes from the design TOML stackup, so the layer
    // names are not hardcoded — any set of KiCad copper layer names
    // (F.Cu, In{n}.Cu, B.Cu, or custom) is supported.
    let signal_layer_names = stackup.layer_names.clone();
    let layer_order: Vec<String> = match all_layers {
        Some(layers) => layers.to_vec(),
        None => signal_layer_names,
    };
    let layer_idx = |name: &str| -> Option<usize> { layer_order.iter().position(|l| l == name) };
    let via_pair_spans_layer = |top: &str, bot: &str, seg_layer: &str| -> bool {
        let (t, b) = match (layer_idx(top), layer_idx(bot)) {
            (Some(a), Some(b)) => (a.min(b), a.max(b)),
            _ => return true, // unknown layer — be conservative
        };
        // KiCad export emits only F.Cu↔B.Cu as through-vias. Partial
        // non-adjacent spans are blind/buried and only block the layers
        // physically between their endpoints.
        let is_through_export = t == 0 && b == layer_order.len().saturating_sub(1);
        if is_through_export {
            return true; // physical via touches every layer
        }
        match layer_idx(seg_layer) {
            Some(l) => l >= t && l <= b,
            None => true,
        }
    };
    let via_layers_span = |layers: &[(String, String)], seg_layer: &str| -> bool {
        layers
            .iter()
            .any(|(top, bot)| via_pair_spans_layer(top, bot, seg_layer))
    };
    let fits_layers_debug = |cx: f64,
                             cy: f64,
                             pad_r: f64,
                             clear: f64,
                             own_net: &str,
                             via_layers: &[(String, String)],
                             rect_obs: &[Obs],
                             seg_obs: &[Seg],
                             circle_obs: &[Keepout]|
     -> Result<(), String> {
        let keep_r = pad_r + clear;
        // Rectangular pad obstacles
        for o in rect_obs {
            if o.net == own_net {
                continue;
            }
            if circle_vs_rect(cx, cy, keep_r, o) {
                return Err(format!(
                    "rect {} @ ({:.3}..{:.3}, {:.3}..{:.3})",
                    o.net, o.x_min, o.x_max, o.y_min, o.y_max
                ));
            }
        }
        // Trace segment obstacles — capsule-vs-circle, layer-aware.
        for s in seg_obs {
            if s.net == own_net {
                continue;
            }
            // Skip traces on layers that don't intersect the via's span.
            if !via_layers_span(via_layers, &s.layer) {
                continue;
            }
            let min_d = keep_r + s.half_w;
            if point_seg_dist2(cx, cy, s) < min_d * min_d {
                return Err(format!(
                    "seg {} on {} ({:.3},{:.3})→({:.3},{:.3}) hw={:.3}",
                    s.net, s.layer, s.x1, s.y1, s.x2, s.y2, s.half_w
                ));
            }
        }
        // Circular via keepouts. Same-net copper may overlap electrically, but
        // drilled holes still need mechanical spacing. Allow exact same-net
        // site reuse (later canonicalization merges the padstack); reject
        // nearby distinct same-net holes just like foreign holes.
        for v in circle_obs {
            let d2 = (cx - v.x).powi(2) + (cy - v.y).powi(2);
            if v.net == own_net && d2 < 1e-12 {
                continue;
            }
            let min_d = pad_r + v.r + clear;
            if d2 < min_d * min_d {
                return Err(format!(
                    "via {} @ ({:.3}, {:.3}) r={:.3}",
                    v.net, v.x, v.y, v.r
                ));
            }
        }
        Ok(())
    };
    let fits_debug = |cx: f64,
                      cy: f64,
                      pad_r: f64,
                      clear: f64,
                      own_net: &str,
                      via_top: &str,
                      via_bot: &str,
                      rect_obs: &[Obs],
                      seg_obs: &[Seg],
                      circle_obs: &[Keepout]|
     -> Result<(), String> {
        let single = vec![(via_top.to_string(), via_bot.to_string())];
        fits_layers_debug(
            cx, cy, pad_r, clear, own_net, &single, rect_obs, seg_obs, circle_obs,
        )
    };
    let fits_layers = |cx: f64,
                       cy: f64,
                       pad_r: f64,
                       clear: f64,
                       own_net: &str,
                       via_layers: &[(String, String)],
                       rect_obs: &[Obs],
                       seg_obs: &[Seg],
                       circle_obs: &[Keepout]|
     -> bool {
        fits_layers_debug(
            cx, cy, pad_r, clear, own_net, via_layers, rect_obs, seg_obs, circle_obs,
        )
        .is_ok()
    };
    let fits = |cx: f64,
                cy: f64,
                pad_r: f64,
                clear: f64,
                own_net: &str,
                via_top: &str,
                via_bot: &str,
                rect_obs: &[Obs],
                seg_obs: &[Seg],
                circle_obs: &[Keepout]|
     -> bool {
        fits_debug(
            cx, cy, pad_r, clear, own_net, via_top, via_bot, rect_obs, seg_obs, circle_obs,
        )
        .is_ok()
    };

    // Expanded radial fallback: 8 radii × 8 octilinear angles (0°/45°/90°/etc).
    // Must use only octilinear angles so stub traces are at 45° increments.
    let radii: [f64; 8] = [0.3, 0.4, 0.5, 0.6, 0.7, 0.85, 1.0, 1.25];
    let angle_count: usize = 8;

    let mut result_vias: Vec<ViaResult> = Vec::new();
    let mut result_stubs: Vec<RouteResult> = Vec::new();
    let mut result_failed_pads: Vec<PowerAccessFailure> = Vec::new();
    let mut failed_pads: usize = 0;
    let mut microvia_in_pad_hits: usize = 0;
    let mut radial_hits: usize = 0;
    let mut escape_then_plane_hits: usize = 0;

    // Dedup state. Two checks before emitting any power via:
    //   (a) same-net PTH pad already at this XY (within 0.05mm) — the PTH
    //       pin already provides through-board connectivity, so a blind
    //       via stacked on top would just trigger holes_co_located DRC.
    //   (b) same-net power via already emitted at this XY (within 0.05mm)
    //       — duplicates trigger hole_to_hole DRC at 0mm spacing.
    // Rounding to 0.05mm via `(x * 20).round() as i64` keys.
    fn xy_key(x: f64, y: f64) -> (i64, i64) {
        ((x * 20.0).round() as i64, (y * 20.0).round() as i64)
    }
    let mut pth_xys_by_net: HashMap<String, std::collections::HashSet<(i64, i64)>> =
        HashMap::new();
    for (net, pads) in &pad_positions_sorted {
        let real_net: String = if let Some(stripped) = net.strip_prefix("__pad_obstacle__") {
            stripped.to_string()
        } else {
            (*net).clone()
        };
        for &(px, py, _hw, _hh, layer, _, _) in *pads {
            if layer == 255 {
                pth_xys_by_net
                    .entry(real_net.clone())
                    .or_default()
                    .insert(xy_key(px, py));
            }
        }
    }
    // Seed emitted-via XYs with any pre-existing vias on the same real
    // net so a power via doesn't drop on top of a routing via.
    let mut emitted_xys_by_net: HashMap<String, std::collections::HashSet<(i64, i64)>> =
        HashMap::new();
    for v in existing_vias {
        emitted_xys_by_net
            .entry(v.net_name.clone())
            .or_default()
            .insert(xy_key(v.x, v.y));
    }

    for (net_name, pads) in &pad_positions_sorted {
        // The Python pipeline rekeys plane-backed nets (GND, +3V3) from their
        // real net name to `__pad_obstacle__<net>` so the signal router
        // treats those pads as obstacles rather than routing them. Strip the
        // prefix before consulting plane_map, and emit the resulting via on
        // the ORIGINAL net name so it shows up in the correct KiCad net.
        let real_net: String = if let Some(stripped) = net_name.strip_prefix("__pad_obstacle__") {
            stripped.to_string()
        } else {
            (*net_name).clone()
        };
        let plane_layer = match plane_map.get(&real_net) {
            Some(p) => p,
            None => continue, // not a plane-connected net
        };

        for &(px, py, hw, hh, layer, _, _) in *pads {
            // PTH pads already connect F.Cu ↔ B.Cu through the plane layers.
            if layer == 255 {
                continue;
            }
            // Skip pads outside the board boundary — their power vias would
            // be dangling because the zone fill can't reach them.
            if let Some(bb) = board_bounds {
                if px < bb.x_min || px > bb.x_max || py < bb.y_min || py > bb.y_max {
                    continue;
                }
            }
            // Pad's outer copper layer comes from the stackup's first/last
            // signal layer — no hardcoded "F.Cu"/"B.Cu" string literals.
            // The pad tuple's `layer` field is the index into
            // `stackup.layer_names`; index `len-1` is the bottom signal
            // layer (typically B.Cu), anything else is treated as top.
            let copper_layer: &str = if (layer as usize) == signal_layers.len().saturating_sub(1) {
                &outer_bot
            } else {
                &outer_top
            };
            let access_sites = access_plan
                .and_then(|plan| plan.by_pad.get(&power_access_pad_key(&real_net, px, py)));
            let micro_layers =
                stacked_or_single_via_layers(copper_layer, plane_layer, &layer_order);

            // --- 0. Escape-then-plane for BGA-interior pads --------------
            // If this pad is inside the BGA footprint, use a two-stage
            // placement: microvia outer→first-inner-signal AT the pad, a
            // short trace on that inner signal layer to an escape point
            // outside the BGA, then a standard via at the escape point to
            // reach the plane layer. This sidesteps the 0.5mm-pitch
            // through-via clearance problem. All layer names come from
            // the stackup.
            let dense_package = dense_packages
                .iter()
                .find(|package| package.contains(px, py, 0.1));

            // Only run escape-then-plane for top-side pads (we only have
            // a top-side stub layer derived above). Bottom-side pads are
            // outside this fast path; legacy logic still handles them.
            if dense_package.is_some() && copper_layer == outer_top {
                // Stage 1: microvia outer_top→inner_top at (or near) the pad.
                // Try pad center first, then small radial offsets within the
                // pad copper. BGA pads at 0.5mm pitch are ~0.35mm across; a
                // 0.23mm microvia has 0.06mm of slop to shift within the pad
                // before the pad edge is exposed. This recovers pads where a
                // foreign trace on inner_top clips the pad center but leaves
                // the perimeter clear.
                let stage1_layers =
                    stacked_or_single_via_layers(&outer_top, &inner_top, &layer_order);
                let mut stage1_via_pos: Option<(f64, f64)> = None;
                let mut stage1_candidates: Vec<(f64, f64)> = access_sites
                    .into_iter()
                    .flatten()
                    .filter(|site| site.mode == PowerAccessSiteMode::EscapeStage1)
                    .map(|site| (site.x, site.y))
                    .collect();
                if stage1_candidates.is_empty() {
                    stage1_candidates = IN_PAD_OFFSETS
                        .iter()
                        .filter(|&&(dx, dy)| offset_fits_inside_pad(dx, dy, hw, hh, micro_pad_d))
                        .map(|&(dx, dy)| (px + dx, py + dy))
                        .collect();
                }
                for (sx, sy) in stage1_candidates {
                    if fits_layers(
                        sx,
                        sy,
                        micro_pad_d / 2.0,
                        micro_clear,
                        &real_net,
                        &stage1_layers,
                        &rect_obs,
                        &seg_obs,
                        &circle_obs,
                    ) {
                        stage1_via_pos = Some((sx, sy));
                        break;
                    }
                }
                let ok1 = stage1_via_pos.is_some();
                if ok1 {
                    let (vpx, vpy) = stage1_via_pos.unwrap();
                    // Find an escape point outside the BGA bbox in the
                    // shortest cardinal direction. Prefer exits that keep
                    // the trace octilinear.
                    let (xmin, ymin, xmax, ymax) = dense_package.unwrap().bbox();
                    // Exit margin must place the through-via well clear of
                    // BGA-pitch microvias. At 0.8mm the through-via still
                    // conflicts with edge microvias (0.375mm + 0.215mm =
                    // 0.59mm required). 2.0mm gives clean separation even
                    // if a signal escape landed right at the BGA edge.
                    let mut escape: Option<(f64, f64, f64, f64, Vec<(String, String)>)> = None;
                    let exit_margins = bga_power_exit_margins(expanded_bga_power_exit_enabled());
                    // Try each exit in order of distance. Real escape
                    // routers search several legal landing sites per side;
                    // a single fixed-margin point is too brittle when an
                    // already-routed trace or via clips that exact landing.
                    let mut candidates_sorted: Vec<(f64, (f64, f64))> = exit_margins
                        .iter()
                        .flat_map(|&margin| {
                            [
                                (xmax + margin, py), // east
                                (xmin - margin, py), // west
                                (px, ymax + margin), // south
                                (px, ymin - margin), // north
                            ]
                        })
                        .map(|(ex, ey)| {
                            let d = ((ex - px).powi(2) + (ey - py).powi(2)).sqrt();
                            (d, (ex, ey))
                        })
                        .collect();
                    candidates_sorted.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());

                    for (_, (ex, ey)) in candidates_sorted {
                        // Stub trace runs on `inner_top` (first inner
                        // signal layer) — it passes UNDER outer_top pads
                        // without colliding, and is unaffected by traces
                        // on deeper signal layers. Pass empty rect_obs
                        // (top-side pads don't touch the inner signal
                        // layer) and stub_layer=inner_top so seg_obs is
                        // filtered to same-layer traces.
                        let stub_hw = micro_pad_d / 2.0;
                        let empty_rect: Vec<Obs> = Vec::new();
                        if stub_crosses_foreign_on_layer(
                            vpx,
                            vpy,
                            ex,
                            ey,
                            stub_hw,
                            &real_net,
                            &inner_top,
                            &empty_rect,
                            &seg_obs,
                            &circle_obs,
                        ) {
                            continue;
                        }
                        // Try a stacked microvia to the plane first; if that
                        // doesn't fit, fall back to the larger standard via.
                        let escape_via_candidates = [
                            (micro_pad_d, micro_drill, micro_clear, micro_layers.clone()),
                            (
                                std_pad_d,
                                std_drill,
                                std_clear,
                                vec![(outer_top.clone(), plane_layer.clone())],
                            ),
                        ];
                        let mut placed_here = None;
                        for (pad_d, drill, clear, layers) in escape_via_candidates {
                            let ok = if layers.len() == 1 {
                                fits(
                                    ex,
                                    ey,
                                    pad_d / 2.0,
                                    clear,
                                    &real_net,
                                    &layers[0].0,
                                    &layers[0].1,
                                    &rect_obs,
                                    &seg_obs,
                                    &circle_obs,
                                )
                            } else {
                                fits_layers(
                                    ex,
                                    ey,
                                    pad_d / 2.0,
                                    clear,
                                    &real_net,
                                    &layers,
                                    &rect_obs,
                                    &seg_obs,
                                    &circle_obs,
                                )
                            };
                            if ok {
                                placed_here = Some((pad_d, drill, layers));
                                break;
                            }
                        }
                        if let Some((pad_d, drill, layers)) = placed_here {
                            escape = Some((ex, ey, pad_d, drill, layers));
                            break;
                        }
                    }

                    if let Some((ex, ey, plane_pad_d, plane_drill, plane_layers)) = escape {
                        // Dedup: if a same-net PTH pad already sits at the
                        // microvia XY, the PTH already provides outer→plane
                        // connectivity — skip the entire escape-then-plane
                        // emission. Likewise if a prior power via on this net
                        // already drilled this XY, don't stack another.
                        let stage1_key = xy_key(vpx, vpy);
                        let stage1_dup = pth_xys_by_net
                            .get(&real_net)
                            .map(|s| s.contains(&stage1_key))
                            .unwrap_or(false)
                            || emitted_xys_by_net
                                .get(&real_net)
                                .map(|s| s.contains(&stage1_key))
                                .unwrap_or(false);
                        if stage1_dup {
                            escape_then_plane_hits += 1;
                            continue;
                        }
                        // Emit microvia at (vpx, vpy) — pad center if possible,
                        // or a small offset within the pad if the center was
                        // blocked by a trace clipping the pad area.
                        emit_vias_for_layers(
                            &mut result_vias,
                            &real_net,
                            vpx,
                            vpy,
                            micro_pad_d,
                            micro_drill,
                            &stage1_layers,
                        );
                        emitted_xys_by_net
                            .entry(real_net.clone())
                            .or_default()
                            .insert(stage1_key);
                        circle_obs.push(Keepout {
                            x: vpx,
                            y: vpy,
                            r: micro_pad_d / 2.0,
                            net: real_net.clone(),
                        });
                        // Stub on outer_top anchors the microvia to the pad
                        // copper (vpx,vpy might not be exactly pad center).
                        // Both endpoints stay inside the pad since vpx,vpy
                        // offset is ≤ 0.05mm and pad_r ≥ 0.15mm.
                        if (vpx - px).abs() > 1e-6 || (vpy - py).abs() > 1e-6 {
                            emit_stub_and_obstacle(
                                &mut result_stubs,
                                &mut seg_obs,
                                &real_net,
                                vec![(px, py), (vpx, vpy)],
                                &outer_top,
                                micro_pad_d,
                            );
                        }
                        // Emit stub on inner_top from microvia to escape point
                        emit_stub_and_obstacle(
                            &mut result_stubs,
                            &mut seg_obs,
                            &real_net,
                            vec![(vpx, vpy), (ex, ey)],
                            &inner_top,
                            micro_pad_d,
                        );
                        // Emit plane via stack at the escape point — unless
                        // a same-net PTH pad or prior emitted via already
                        // drilled there.
                        let escape_key = xy_key(ex, ey);
                        let escape_dup = pth_xys_by_net
                            .get(&real_net)
                            .map(|s| s.contains(&escape_key))
                            .unwrap_or(false)
                            || emitted_xys_by_net
                                .get(&real_net)
                                .map(|s| s.contains(&escape_key))
                                .unwrap_or(false);
                        if !escape_dup {
                            emit_vias_for_layers(
                                &mut result_vias,
                                &real_net,
                                ex,
                                ey,
                                plane_pad_d,
                                plane_drill,
                                &plane_layers,
                            );
                            emitted_xys_by_net
                                .entry(real_net.clone())
                                .or_default()
                                .insert(escape_key);
                            circle_obs.push(Keepout {
                                x: ex,
                                y: ey,
                                r: plane_pad_d / 2.0,
                                net: real_net.clone(),
                            });
                        }
                        escape_then_plane_hits += 1;
                        continue;
                    }
                    // No escape found — fall through to legacy single-via
                    // logic below so we at least try to place SOMETHING.
                }
            }

            // --- 1. Microvia IN-PAD first ---------------------------------
            // At 0.5 mm BGA pitch the microvia (0.25 mm pad + 0.09 mm
            // clearance) fits where the standard via cannot.
            // The legacy in-pad via spans copper_layer → plane_layer
            // (e.g. F.Cu→In2.Cu) — pass those for layer-aware checks.
            let mut in_pad_microvia_pos: Option<(f64, f64)> = None;
            let mut full_drop_candidates: Vec<(f64, f64)> = access_sites
                .into_iter()
                .flatten()
                .filter(|site| site.mode == PowerAccessSiteMode::FullPlaneDrop)
                .map(|site| (site.x, site.y))
                .collect();
            if full_drop_candidates.is_empty() {
                full_drop_candidates = IN_PAD_OFFSETS
                    .iter()
                    .filter(|&&(dx, dy)| offset_fits_inside_pad(dx, dy, hw, hh, micro_pad_d))
                    .map(|&(dx, dy)| (px + dx, py + dy))
                    .collect();
            }
            for (vx, vy) in full_drop_candidates {
                if fits_layers(
                    vx,
                    vy,
                    micro_pad_d / 2.0,
                    micro_clear,
                    &real_net,
                    &micro_layers,
                    &rect_obs,
                    &seg_obs,
                    &circle_obs,
                ) {
                    in_pad_microvia_pos = Some((vx, vy));
                    break;
                }
            }
            if let Some((vpx, vpy)) = in_pad_microvia_pos {
                // Dedup: if a same-net PTH pad already provides through-board
                // connectivity at this XY, or a prior power via on this net
                // already drilled here, skip emission. Pad is still "placed"
                // — counted as in-pad — because connectivity is satisfied.
                let key = xy_key(vpx, vpy);
                let dup = pth_xys_by_net
                    .get(&real_net)
                    .map(|s| s.contains(&key))
                    .unwrap_or(false)
                    || emitted_xys_by_net
                        .get(&real_net)
                        .map(|s| s.contains(&key))
                        .unwrap_or(false);
                if dup {
                    microvia_in_pad_hits += 1;
                    continue;
                }
                emit_vias_for_layers(
                    &mut result_vias,
                    &real_net,
                    vpx,
                    vpy,
                    micro_pad_d,
                    micro_drill,
                    &micro_layers,
                );
                emitted_xys_by_net
                    .entry(real_net.clone())
                    .or_default()
                    .insert(key);
                // Anchor stub on outer copper so KiCad DRC sees the
                // via stack as connected on the outer copper layer.
                // The stub must be long enough that KiCad's connectivity
                // engine doesn't flag it as a near-zero dangling segment,
                // but short enough to stay entirely within the BGA pad's
                // copper shape — BGA pads at 0.5mm pitch can be as small
                // as 0.20mm (radius 0.10mm). Emit it as a short diagonal
                // crossing the pad center so both endpoints are clearly
                // inside the pad regardless of the pad's exact radius.
                if (vpx - px).abs() > 1e-6 || (vpy - py).abs() > 1e-6 {
                    emit_stub_and_obstacle(
                        &mut result_stubs,
                        &mut seg_obs,
                        &real_net,
                        vec![(px, py), (vpx, vpy)],
                        copper_layer,
                        micro_pad_d,
                    );
                } else {
                    let anchor_half = micro_pad_d * 0.15;
                    emit_stub_and_obstacle(
                        &mut result_stubs,
                        &mut seg_obs,
                        &real_net,
                        vec![
                            (px - anchor_half, py - anchor_half),
                            (px + anchor_half, py + anchor_half),
                        ],
                        copper_layer,
                        micro_pad_d,
                    );
                }
                circle_obs.push(Keepout {
                    x: vpx,
                    y: vpy,
                    r: micro_pad_d / 2.0,
                    net: real_net.clone(),
                });
                microvia_in_pad_hits += 1;
                continue;
            }

            // --- 2. Expanded radial search, smallest padstack first -------
            // At each (radius, angle) try microvia, then standard via.
            let candidates: [(f64, f64, f64); 2] = [
                (micro_pad_d, micro_drill, micro_clear),
                (std_pad_d, std_drill, std_clear),
            ];
            let mut placed = false;
            'outer: for &radius in &radii {
                for i in 0..angle_count {
                    let angle = (i as f64) * (360.0 / angle_count as f64);
                    let rad = angle.to_radians();
                    let vx = px + radius * rad.cos();
                    let vy = py + radius * rad.sin();
                    for &(pad_d, drill, clear) in &candidates {
                        let use_micro_stack =
                            (pad_d - micro_pad_d).abs() < 1e-9 && micro_layers.len() > 1;
                        let fits_here = if use_micro_stack {
                            fits_layers(
                                vx,
                                vy,
                                pad_d / 2.0,
                                clear,
                                &real_net,
                                &micro_layers,
                                &rect_obs,
                                &seg_obs,
                                &circle_obs,
                            )
                        } else {
                            fits(
                                vx,
                                vy,
                                pad_d / 2.0,
                                clear,
                                &real_net,
                                copper_layer,
                                plane_layer,
                                &rect_obs,
                                &seg_obs,
                                &circle_obs,
                            )
                        };
                        if fits_here {
                            // Check the stub trace from pad to via doesn't cross
                            // any foreign obstacle — this prevents power via stubs
                            // from shorting across BGA pads of a different net.
                            let stub_hw = micro_pad_d / 2.0;
                            if stub_crosses_foreign_on_layer(
                                px,
                                py,
                                vx,
                                vy,
                                stub_hw,
                                &real_net,
                                copper_layer,
                                &rect_obs,
                                &seg_obs,
                                &circle_obs,
                            ) {
                                continue; // try next candidate padstack or angle
                            }
                            // Dedup: if a same-net PTH pad or a prior emitted
                            // via on this net already drilled this XY, skip
                            // and try a different angle/radius. Stacking a
                            // blind via on a PTH pin or another via produces
                            // holes_co_located / hole_to_hole DRC failures.
                            let key = xy_key(vx, vy);
                            let dup = pth_xys_by_net
                                .get(&real_net)
                                .map(|s| s.contains(&key))
                                .unwrap_or(false)
                                || emitted_xys_by_net
                                    .get(&real_net)
                                    .map(|s| s.contains(&key))
                                    .unwrap_or(false);
                            if dup {
                                continue;
                            }
                            if use_micro_stack {
                                emit_vias_for_layers(
                                    &mut result_vias,
                                    &real_net,
                                    vx,
                                    vy,
                                    pad_d,
                                    drill,
                                    &micro_layers,
                                );
                            } else {
                                result_vias.push(ViaResult {
                                    net_name: real_net.clone(),
                                    x: vx,
                                    y: vy,
                                    diameter: pad_d,
                                    drill,
                                    layers: (copper_layer.to_string(), plane_layer.clone()),
                                });
                            }
                            emitted_xys_by_net
                                .entry(real_net.clone())
                                .or_default()
                                .insert(key);
                            // Stub trace from pad center to radial via on the
                            // outer copper layer so the via isn't "dangling".
                            emit_stub_and_obstacle(
                                &mut result_stubs,
                                &mut seg_obs,
                                &real_net,
                                vec![(px, py), (vx, vy)],
                                copper_layer,
                                micro_pad_d, // match microvia pad diameter
                            );
                            circle_obs.push(Keepout {
                                x: vx,
                                y: vy,
                                r: pad_d / 2.0,
                                net: real_net.clone(),
                            });
                            placed = true;
                            radial_hits += 1;
                            break 'outer;
                        }
                    }
                }
            }

            if !placed {
                failed_pads += 1;
                let in_pad_reason = fits_layers_debug(
                    px,
                    py,
                    micro_pad_d / 2.0,
                    micro_clear,
                    &real_net,
                    &micro_layers,
                    &rect_obs,
                    &seg_obs,
                    &circle_obs,
                )
                .err()
                .unwrap_or_else(|| "<ok>".into());
                result_failed_pads.push(PowerAccessFailure {
                    net_name: real_net.clone(),
                    pad_key: power_access_pad_key(&real_net, px, py),
                    x: px,
                    y: py,
                    reason: in_pad_reason.clone(),
                });
                // Diagnostic: first few failures include what blocked the
                // in-pad attempt so we can see whether it was a neighbour
                // pad, a trace, or a previously placed via.
                if failed_pads <= 5 {
                    eprintln!(
                        "  power_vias: failed to place via for {} pad at ({:.3}, {:.3}) — in-pad blocked by {}",
                        real_net, px, py, in_pad_reason
                    );
                } else {
                    eprintln!(
                        "  power_vias: failed to place via for {} pad at ({:.3}, {:.3})",
                        real_net, px, py
                    );
                }
            }
        }
    }

    eprintln!(
        "  power_vias: {} in-pad, {} escape-then-plane, {} radial ({} stubs), {} failed",
        microvia_in_pad_hits,
        escape_then_plane_hits,
        radial_hits,
        result_stubs.len(),
        failed_pads
    );

    PowerViaResult {
        vias: result_vias,
        stubs: result_stubs,
        failed_pads: result_failed_pads,
    }
}

/// Decompose a via spanning two non-adjacent layers into a STACK of
/// adjacent-layer microvias at the same (x, y). Each adjacent pair
/// becomes a separate `via blind` in the KiCad export, which is the
/// HDI fab convention for stacked microvias.
///
/// Examples (with all_layers = ["F.Cu", "In1.Cu", "In2.Cu", "In3.Cu", "In4.Cu", "B.Cu"]):
///   F.Cu → In1.Cu  → returns vec![("F.Cu","In1.Cu")]                                  (1 via)
///   F.Cu → In2.Cu  → returns vec![("F.Cu","In1.Cu"), ("In1.Cu","In2.Cu")]              (2 vias)
///   F.Cu → In3.Cu  → returns vec![("F.Cu","In1.Cu"), ("In1.Cu","In2.Cu"),
///                                  ("In2.Cu","In3.Cu")]                                (3 vias)
///   F.Cu → B.Cu    → returns vec![] (caller should emit a single
///                                   through-via instead)
///
/// Returns empty Vec when either layer name is unknown OR the span
/// equals the full stack (= through-via, caller handles separately).
#[cfg(test)]
fn stacked_via_layers(top: &str, bot: &str, all_layers: &[String]) -> Vec<(String, String)> {
    let top_idx = all_layers.iter().position(|l| l == top);
    let bot_idx = all_layers.iter().position(|l| l == bot);
    let (i0, i1) = match (top_idx, bot_idx) {
        (Some(a), Some(b)) => (a.min(b), a.max(b)),
        _ => return Vec::new(),
    };
    if i0 == i1 {
        return Vec::new();
    }
    // Full-stack span = through-via: caller emits a single physical
    // through-via, no decomposition needed.
    if i0 == 0 && i1 == all_layers.len() - 1 {
        return Vec::new();
    }
    (i0..i1)
        .map(|k| (all_layers[k].clone(), all_layers[k + 1].clone()))
        .collect()
}

/// Distance from point (px, py) to line segment (sx,sy)→(ex,ey).
#[cfg(test)]
pub(crate) fn point_to_seg_dist(px: f64, py: f64, sx: f64, sy: f64, ex: f64, ey: f64) -> f64 {
    let dx = ex - sx;
    let dy = ey - sy;
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-12 {
        return ((px - sx).powi(2) + (py - sy).powi(2)).sqrt();
    }
    let t = ((px - sx) * dx + (py - sy) * dy) / l2;
    let t = t.clamp(0.0, 1.0);
    ((px - sx - t * dx).powi(2) + (py - sy - t * dy).powi(2)).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gnd_plane_map() -> HashMap<String, String> {
        let mut m = HashMap::new();
        m.insert("GND".to_string(), "In2.Cu".to_string());
        m.insert("+3V3".to_string(), "In3.Cu".to_string());
        m
    }

    #[test]
    fn emitted_power_stub_becomes_same_pass_obstacle() {
        let mut stubs = Vec::new();
        let mut segs = Vec::new();

        emit_stub_and_obstacle(
            &mut stubs,
            &mut segs,
            "+1V2",
            vec![(1.0, 2.0), (3.0, 4.0)],
            "In1.Cu",
            0.25,
        );

        assert_eq!(stubs.len(), 1);
        assert_eq!(segs.len(), 1);
        assert_eq!(segs[0].net, "+1V2");
        assert_eq!(segs[0].layer, "In1.Cu");
        assert!((segs[0].half_w - 0.125).abs() < 1e-9);
    }

    #[test]
    fn outer_power_stub_ignores_inner_layer_trace() {
        let inner_trace = vec![Seg {
            x1: 1.5,
            y1: 0.0,
            x2: 1.5,
            y2: 2.0,
            half_w: 0.05,
            net: "SIG".to_string(),
            layer: "In1.Cu".to_string(),
        }];

        assert!(
            !stub_crosses_foreign_on_layer(
                1.0,
                1.0,
                2.0,
                1.0,
                0.05,
                "GND",
                "F.Cu",
                &[],
                &inner_trace,
                &[],
            ),
            "F.Cu power stub should not be blocked by an In1.Cu trace"
        );

        assert!(
            stub_crosses_foreign_on_layer(
                1.0,
                1.0,
                2.0,
                1.0,
                0.05,
                "GND",
                "In1.Cu",
                &[],
                &inner_trace,
                &[],
            ),
            "same-layer power stub should still see the In1.Cu trace"
        );
    }

    #[test]
    fn access_plan_includes_non_bga_plane_pad_sites() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "GND".to_string(),
            vec![(10.0, 10.0, 0.175, 0.175, 0u8, 0u8, 0.0)],
        );
        let stackup = Stackup::synthetic_4layer();
        let all_layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "In3.Cu".to_string(),
            "In4.Cu".to_string(),
            "B.Cu".to_string(),
        ];

        let plan = plan_power_access_sites(
            &pad_positions,
            &gnd_plane_map(),
            &stackup,
            Some(&all_layers),
        );
        let key = power_access_pad_key("GND", 10.0, 10.0);
        let sites = plan
            .by_pad
            .get(&key)
            .expect("expected planned access sites");

        assert!(
            sites
                .iter()
                .any(|site| site.mode == PowerAccessSiteMode::FullPlaneDrop),
            "expected a full plane-drop access site for a non-BGA pad"
        );
    }

    #[test]
    fn places_gnd_via_near_smd_pad() {
        // GND plane on In2.Cu, 4-layer stack F.Cu/In1.Cu/In2.Cu/B.Cu.
        // Emit one layer-span blind/buried via instead of a stacked
        // same-coordinate microvia pair; the exporter is responsible for
        // preserving the non-through layer span.
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "GND".to_string(),
            vec![(10.0, 10.0, 0.3, 0.3, 0u8, 0u8, 0.0)],
        );
        let stackup = Stackup::synthetic_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        assert_eq!(
            pv.vias.len(),
            1,
            "GND F.Cu→In2.Cu should emit one layer-span via"
        );
        // All vias share the same (x, y)
        for v in &pv.vias {
            let dist = ((v.x - 10.0).powi(2) + (v.y - 10.0).powi(2)).sqrt();
            assert!(dist < 2.0, "via should be near the GND pad");
        }
        // Verify the span: F.Cu→In2.Cu
        assert_eq!(
            pv.vias[0].layers,
            ("F.Cu".to_string(), "In2.Cu".to_string())
        );
    }

    #[test]
    fn places_3v3_via_near_smd_pad() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "+3V3".to_string(),
            vec![(5.0, 5.0, 0.3, 0.3, 0u8, 0u8, 0.0)],
        );
        let stackup = Stackup::synthetic_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        assert!(!pv.vias.is_empty(), "should place at least one +3V3 via");
        let via = &pv.vias[0];
        assert_eq!(via.net_name, "+3V3");
        assert_eq!(via.layers, ("F.Cu".to_string(), "In3.Cu".to_string()));
    }

    #[test]
    fn bcu_pad_emits_bcu_to_plane_via() {
        // B.Cu pad → In2.Cu plane. In the 4-layer stack
        // (F.Cu/In1.Cu/In2.Cu/B.Cu) this spans In2.Cu→B.Cu (one step).
        // Stacked decomposition emits one microvia.
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "GND".to_string(),
            vec![(10.0, 10.0, 0.3, 0.3, 3u8, 0u8, 0.0)],
        );
        let stackup = Stackup::synthetic_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        assert_eq!(pv.vias.len(), 1, "B.Cu→In2.Cu is one step");
        assert_eq!(
            pv.vias[0].layers,
            ("In2.Cu".to_string(), "B.Cu".to_string())
        );
    }

    #[test]
    fn adjacent_blind_via_not_blocked_by_trace_on_non_spanned_layer() {
        // A truly adjacent F.Cu→In1.Cu blind microvia should NOT be
        // blocked by a trace on In4.Cu or B.Cu. KiCad emits adjacent
        // blind vias as `via blind` (stops at In1.Cu); non-adjacent
        // pairs export as through-vias (span every layer), so the test
        // uses a plane-map placing GND on In1.Cu to keep the via
        // adjacent.
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "GND".to_string(),
            vec![(10.0, 10.0, 0.175, 0.175, 0u8, 0u8, 0.0)],
        );
        let routes = vec![crate::router::RouteResult {
            net_name: "HDMICN".to_string(),
            points: vec![(10.0, 9.0), (10.0, 11.0)],
            layer: "In4.Cu".to_string(),
            width: 0.1,
        }];
        let stackup = Stackup::synthetic_4layer();
        let all_layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "In3.Cu".to_string(),
            "In4.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        let mut plane_map = HashMap::new();
        plane_map.insert("GND".to_string(), "In1.Cu".to_string()); // adjacent
        let pv = place_power_vias_bounded(
            &routes,
            &[],
            &pad_positions,
            &plane_map,
            &stackup,
            None,
            Some(&all_layers),
        );
        let gnd_via = pv.vias.iter().find(|v| v.net_name == "GND");
        assert!(
            gnd_via.is_some(),
            "F.Cu→In1.Cu blind microvia must not be falsely blocked by an In4.Cu trace"
        );
    }

    #[test]
    fn stacked_microvia_ignores_non_spanned_outer_layers() {
        // A F.Cu→In2.Cu plane drop is emitted as a stack of adjacent
        // microvias. A trace on In4.Cu therefore must NOT block the
        // in-pad stack at (10, 10).
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "GND".to_string(),
            vec![(10.0, 10.0, 0.175, 0.175, 0u8, 0u8, 0.0)],
        );
        let routes = vec![crate::router::RouteResult {
            net_name: "HDMICN".to_string(),
            points: vec![(10.0, 9.0), (10.0, 11.0)],
            layer: "In4.Cu".to_string(),
            width: 0.1,
        }];
        let stackup = Stackup::synthetic_4layer();
        let all_layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "In3.Cu".to_string(),
            "In4.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        let pv = place_power_vias_bounded(
            &routes,
            &[],
            &pad_positions,
            &gnd_plane_map(),
            &stackup,
            None,
            Some(&all_layers),
        );
        let gnd_vias: Vec<_> = pv.vias.iter().filter(|v| v.net_name == "GND").collect();
        assert!(
            !gnd_vias.is_empty(),
            "stacked microvia should still be placed despite an In4.Cu trace"
        );
        assert!(
            gnd_vias
                .iter()
                .any(|v| (v.x - 10.0).abs() < 1e-6 && (v.y - 10.0).abs() < 1e-6),
            "expected at least one stacked-via member at the pad center"
        );
    }

    #[test]
    fn through_via_blocked_by_trace_on_any_layer() {
        // A through-via (F.Cu→B.Cu) spans every layer. A trace on any
        // copper layer CAN block it. Only through-via is forced here by
        // using a plane_map entry to B.Cu plus crowded rectangle obstacles.
        //
        // Setup: a crowded F.Cu around the pad so microvia can't fit
        // in-pad, forcing radial/through-via, then a trace on In4.Cu
        // should block the radial attempt AT the trace line.
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "GND".to_string(),
            vec![(10.0, 10.0, 0.05, 0.05, 0u8, 0u8, 0.0)],
        );
        // Through-via needs clear space in a full-layer sense.
        let routes = vec![crate::router::RouteResult {
            net_name: "FOREIGN".to_string(),
            points: vec![(10.5, 9.0), (10.5, 11.0)],
            layer: "In4.Cu".to_string(),
            width: 0.2,
        }];
        let stackup = Stackup::synthetic_4layer();
        let all_layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "In3.Cu".to_string(),
            "In4.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        // Use a plane_map that forces GND→B.Cu so any via spans all
        // layers (through-via), and the In4.Cu trace does block it.
        let mut plane_map = HashMap::new();
        plane_map.insert("GND".to_string(), "B.Cu".to_string());
        let pv = place_power_vias_bounded(
            &routes,
            &[],
            &pad_positions,
            &plane_map,
            &stackup,
            None,
            Some(&all_layers),
        );
        // The via SPANS In4.Cu so the trace at x=10.5 means the via
        // cannot land at x=10.5. It may still place elsewhere, but it
        // must NOT land within 0.1mm of x=10.5.
        for v in &pv.vias {
            assert!(
                (v.x - 10.5).abs() > 0.1,
                "through-via placed too close to In4.Cu trace: x={}",
                v.x
            );
        }
    }

    #[test]
    fn skips_pth_pads() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "GND".to_string(),
            vec![(10.0, 10.0, 0.3, 0.3, 255u8, 0u8, 0.0)],
        );
        let stackup = Stackup::synthetic_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        assert!(pv.vias.is_empty(), "PTH pads already connect all layers");
    }

    #[test]
    fn skips_nets_without_plane() {
        // +5V has no plane entry → should get no power vias.
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "+5V".to_string(),
            vec![(10.0, 10.0, 0.3, 0.3, 0u8, 0u8, 0.0)],
        );
        let stackup = Stackup::synthetic_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        assert!(pv.vias.is_empty(), "+5V has no plane, should not place via");
    }

    #[test]
    fn respects_clearance_from_traces() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "GND".to_string(),
            vec![(10.0, 10.0, 0.3, 0.3, 0u8, 0u8, 0.0)],
        );
        let routes = vec![crate::router::RouteResult {
            net_name: "SIG".to_string(),
            points: vec![(10.3, 8.0), (10.3, 12.0)],
            layer: "F.Cu".to_string(),
            width: 0.1,
        }];
        let stackup = Stackup::synthetic_4layer();
        let pv = place_power_vias(&routes, &[], &pad_positions, &gnd_plane_map(), &stackup);
        if !pv.vias.is_empty() {
            let via = &pv.vias[0];
            let trace_dist = point_to_seg_dist(via.x, via.y, 10.3, 8.0, 10.3, 12.0);
            assert!(trace_dist > 0.05, "via too close to trace: {}", trace_dist);
        }
    }

    #[test]
    fn gnd_pad_inside_bga_uses_escape_then_plane() {
        // A GND pad on the east edge of a BGA footprint. Neighbours block
        // west, north, and south, but the pad can escape east onto open
        // In1.Cu past the BGA bounding box. The power via strategy should:
        //   1. Place a microvia F.Cu→In1.Cu AT the pad (small footprint,
        //      fits at 0.5mm pitch)
        //   2. Emit a trace on In1.Cu from the pad to an escape point
        //      outside the BGA region
        //   3. Place a second via at the escape point that reaches the
        //      plane layer
        //
        // This avoids placing through-vias inside the BGA (where 0.5mm
        // pitch physically prevents 0.45mm pads from meeting 0.1mm
        // clearance to adjacent vias).
        let mut pad_positions = HashMap::new();
        // Build a 4x4 BGA grid centred at (10, 10). GND is placed at the
        // east edge (position (11.5, 10.0)) so it has an open eastern exit.
        for row in 0..4 {
            for col in 0..4 {
                let x = 10.0 + (col as f64 - 1.5) * 0.5;
                let y = 10.0 + (row as f64 - 1.5) * 0.5;
                // The east-edge slot is GND; all others are foreign signals
                let name = if row == 2 && col == 3 {
                    "GND".to_string()
                } else {
                    format!("N{}_{}", row, col)
                };
                pad_positions
                    .entry(name.clone())
                    .or_insert_with(Vec::new)
                    .push((x, y, 0.125, 0.125, 0u8, 0u8, 0.0));
            }
        }

        let stackup = Stackup::synthetic_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        let gnd_vias: Vec<_> = pv.vias.iter().filter(|v| v.net_name == "GND").collect();
        let gnd_stubs: Vec<_> = pv.stubs.iter().filter(|s| s.net_name == "GND").collect();

        assert_eq!(
            gnd_vias.len(),
            2,
            "BGA-interior GND pad should emit 2 vias (escape + plane drop), got {}",
            gnd_vias.len()
        );

        // One via should be at the pad position (in-pad microvia).
        // GND pad is at row=2, col=3 → x=10 + (3-1.5)*0.5 = 10.75,
        // y=10 + (2-1.5)*0.5 = 10.25.
        let in_pad_via = gnd_vias
            .iter()
            .find(|v| (v.x - 10.75).abs() < 1e-6 && (v.y - 10.25).abs() < 1e-6);
        assert!(
            in_pad_via.is_some(),
            "one via should be at the pad position (in-pad escape)"
        );

        // The other via should land on the plane layer (In2.Cu) or a deeper layer.
        let plane_via = gnd_vias.iter().find(|v| v.layers.1 == "In2.Cu");
        assert!(
            plane_via.is_some(),
            "one via should reach the plane layer, got layers: {:?}",
            gnd_vias.iter().map(|v| &v.layers).collect::<Vec<_>>()
        );

        // There should be an In1.Cu stub connecting the two vias
        let in1_stub = gnd_stubs.iter().find(|s| s.layer == "In1.Cu");
        assert!(
            in1_stub.is_some(),
            "should have an In1.Cu stub between the two vias"
        );
    }

    #[test]
    fn planned_access_sites_block_foreign_bga_power_stubs() {
        let mut pad_positions = HashMap::new();
        let pwr_x = 9.25;
        let pwr_y = 10.25;
        for row in 0..4 {
            for col in 0..4 {
                let x = 10.0 + (col as f64 - 1.5) * 0.5;
                let y = 10.0 + (row as f64 - 1.5) * 0.5;
                let name = if row == 2 && col == 0 {
                    "+3V3".to_string()
                } else {
                    format!("N{}_{}", row, col)
                };
                pad_positions
                    .entry(name)
                    .or_insert_with(Vec::new)
                    .push((x, y, 0.125, 0.125, 0u8, 0u8, 0.0));
            }
        }

        let mut plan = PowerAccessPlan::default();
        plan.by_pad.insert(
            power_access_pad_key("+3V3", pwr_x, pwr_y),
            vec![PowerAccessSite {
                x: pwr_x,
                y: pwr_y,
                pad_diameter: 0.25,
                drill: 0.15,
                clearance: 0.09,
                via_layers: vec![("F.Cu".to_string(), "In1.Cu".to_string())],
                mode: PowerAccessSiteMode::EscapeStage1,
            }],
        );
        // This planned GND site is not a current pad in the fixture; it models
        // a later plane pad's reserved access landing on the same inner layer.
        // The +3V3 west escape would pass through it unless planned sites are
        // registered before greedy power stubs are emitted.
        plan.by_pad.insert(
            power_access_pad_key("GND", 8.5, pwr_y),
            vec![PowerAccessSite {
                x: 8.5,
                y: pwr_y,
                pad_diameter: 0.25,
                drill: 0.15,
                clearance: 0.09,
                via_layers: vec![("F.Cu".to_string(), "In1.Cu".to_string())],
                mode: PowerAccessSiteMode::EscapeStage1,
            }],
        );

        let stackup = Stackup::synthetic_4layer();
        let pv = place_power_vias_bounded_with_access_plan_options(
            &[],
            &[],
            &pad_positions,
            &gnd_plane_map(),
            &stackup,
            None,
            Some(&[
                "F.Cu".to_string(),
                "In1.Cu".to_string(),
                "In2.Cu".to_string(),
                "B.Cu".to_string(),
            ]),
            Some(&plan),
            true,
        );
        let in1_stub = pv
            .stubs
            .iter()
            .find(|stub| stub.net_name == "+3V3" && stub.layer == "In1.Cu")
            .expect("+3V3 should still find a BGA escape stub");

        assert!(
            in1_stub.points.iter().all(|(x, _)| *x >= pwr_x),
            "stub should avoid westward path through reserved GND site: {:?}",
            in1_stub.points
        );
    }

    #[test]
    fn expanded_bga_power_exit_margins_are_opt_in() {
        assert_eq!(bga_power_exit_margins(false), &[2.0]);
        assert_eq!(bga_power_exit_margins(true), &[2.0, 3.0, 4.0]);
    }

    #[test]
    fn offset_in_pad_microvia_can_avoid_center_blocker() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "GND".to_string(),
            vec![(10.0, 10.0, 0.175, 0.175, 0u8, 0u8, 0.0)],
        );
        let routes = vec![crate::router::RouteResult {
            net_name: "SIG".to_string(),
            points: vec![(10.22, 9.0), (10.22, 11.0)],
            layer: "In1.Cu".to_string(),
            width: 0.1,
        }];
        let stackup = Stackup::synthetic_4layer();
        let all_layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "In3.Cu".to_string(),
            "In4.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        let pv = place_power_vias_bounded(
            &routes,
            &[],
            &pad_positions,
            &gnd_plane_map(),
            &stackup,
            None,
            Some(&all_layers),
        );
        let gnd_vias: Vec<_> = pv.vias.iter().filter(|v| v.net_name == "GND").collect();
        assert!(
            !gnd_vias.is_empty(),
            "expected a shifted in-pad microvia stack"
        );
        assert!(
            gnd_vias.iter().any(|v| (v.x - 10.0).abs() > 1e-6),
            "expected at least one stacked-via member to shift off center"
        );
        assert!(
            pv.stubs.iter().any(|s| {
                s.net_name == "GND"
                    && s.points.len() == 2
                    && ((s.points[0].0 - s.points[1].0).abs() > 1e-6
                        || (s.points[0].1 - s.points[1].1).abs() > 1e-6)
            }),
            "shifted in-pad stack should add a center-to-offset anchor stub"
        );
    }

    #[test]
    fn stacked_via_layers_adjacent_returns_one() {
        let layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        let stack = stacked_via_layers("F.Cu", "In1.Cu", &layers);
        assert_eq!(stack, vec![("F.Cu".to_string(), "In1.Cu".to_string())]);
    }

    #[test]
    fn stacked_via_layers_two_steps_emits_two_microvias() {
        let layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        let stack = stacked_via_layers("F.Cu", "In2.Cu", &layers);
        assert_eq!(
            stack,
            vec![
                ("F.Cu".to_string(), "In1.Cu".to_string()),
                ("In1.Cu".to_string(), "In2.Cu".to_string()),
            ]
        );
    }

    #[test]
    fn stacked_via_layers_three_steps_for_plus3v3() {
        // Realistic 6-layer board: F.Cu → In3.Cu (the +3V3 plane) needs
        // 3 stacked microvias.
        let layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "In3.Cu".to_string(),
            "In4.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        let stack = stacked_via_layers("F.Cu", "In3.Cu", &layers);
        assert_eq!(stack.len(), 3);
        assert_eq!(stack[0], ("F.Cu".to_string(), "In1.Cu".to_string()));
        assert_eq!(stack[1], ("In1.Cu".to_string(), "In2.Cu".to_string()));
        assert_eq!(stack[2], ("In2.Cu".to_string(), "In3.Cu".to_string()));
    }

    #[test]
    fn stacked_via_layers_full_stack_returns_empty() {
        // F.Cu → B.Cu spans the full stack — caller should emit a
        // single physical through-via, not a microvia stack.
        let layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        let stack = stacked_via_layers("F.Cu", "B.Cu", &layers);
        assert!(stack.is_empty());
    }

    #[test]
    fn stacked_via_layers_unknown_layer_returns_empty() {
        let layers = vec!["F.Cu".to_string(), "B.Cu".to_string()];
        let stack = stacked_via_layers("F.Cu", "Mystery.Cu", &layers);
        assert!(stack.is_empty());
    }

    #[test]
    fn stacked_via_layers_bottom_side_works() {
        // B.Cu pad → In2.Cu plane (going UP through the stack from
        // bottom). Should still return adjacent-pair stack.
        let layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "In3.Cu".to_string(),
            "In4.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        let stack = stacked_via_layers("B.Cu", "In2.Cu", &layers);
        assert_eq!(stack.len(), 3);
        // Order is index-low → index-high regardless of input direction.
        assert_eq!(stack[0], ("In2.Cu".to_string(), "In3.Cu".to_string()));
    }

    #[test]
    fn microvia_in_pad_for_dense_bga() {
        // Simulate a dense BGA: the target GND pad surrounded by four
        // foreign-net neighbour pads at 0.5 mm pitch. The standard via
        // (0.45 mm + 0.15 mm clearance) cannot fit anywhere in a radial
        // fan without colliding, but the microvia (0.25 mm + 0.09 mm)
        // fits IN-PAD.
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "GND".to_string(),
            vec![(10.0, 10.0, 0.125, 0.125, 0u8, 0u8, 0.0)],
        );
        pad_positions.insert(
            "NEI1".to_string(),
            vec![(10.5, 10.0, 0.125, 0.125, 0u8, 0u8, 0.0)],
        );
        pad_positions.insert(
            "NEI2".to_string(),
            vec![(9.5, 10.0, 0.125, 0.125, 0u8, 0u8, 0.0)],
        );
        pad_positions.insert(
            "NEI3".to_string(),
            vec![(10.0, 10.5, 0.125, 0.125, 0u8, 0u8, 0.0)],
        );
        pad_positions.insert(
            "NEI4".to_string(),
            vec![(10.0, 9.5, 0.125, 0.125, 0u8, 0u8, 0.0)],
        );

        let stackup = Stackup::synthetic_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        let gnd_via = pv.vias.iter().find(|v| v.net_name == "GND");
        assert!(gnd_via.is_some(), "should place GND via in dense BGA pad");
        let v = gnd_via.unwrap();
        // Must be the microvia, placed IN-PAD.
        assert!((v.x - 10.0).abs() < 1e-9);
        assert!((v.y - 10.0).abs() < 1e-9);
        assert!((v.diameter - 0.25).abs() < 1e-9, "diameter={}", v.diameter);
        // In-pad via generates an anchor stub so KiCad DRC sees it as connected
        assert_eq!(pv.stubs.len(), 1, "in-pad via should have anchor stub");
    }
}
