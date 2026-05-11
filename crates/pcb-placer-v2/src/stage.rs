use std::path::PathBuf;

use designgraph::DesignGraph;
use pcb_world::{StageTrait, StageOutcome, SpatialWorld};

use crate::constraints::{apply_near_hints, apply_pinned, build_pinned_components, clamp_pads_to_board};
use crate::cost::density::DensityCost;
use crate::cost::edge_sdf::EdgeSdfCost;
use crate::cost::failure_heatmap::FailureHeatmapCost;
use crate::cost::global_route::GlobalRouteOverflowCost;
use crate::cost::hpwl::HpwlCost;
use crate::cost::pin_access::PinAccessCost;
use crate::cost::rotation::RotationCost;
use crate::cost::rudy::RudyCost;
use crate::cost::CostFn;
use crate::footprint::FootprintDatabase;
use crate::ingest::ingest_designgraph;
use crate::knobs::Knobs;
use crate::legalize::legalize;
use crate::optimizer::NesterovOptimizer;
use crate::PlaceState;

pub struct Phase1PlaceStage {
    designgraph: DesignGraph,
    footprint_db: Box<dyn FootprintDatabase>,
    knobs: Knobs,
    /// Optional path to a constraints TOML file.  When set, the stage loads
    /// and applies it before running the optimizer.  This fills the gap when
    /// callers use `load_design()` without a subsequent `load_constraints()`.
    pub constraints_path: Option<PathBuf>,
    pub last_hpwl: f64,
}

impl Phase1PlaceStage {
    pub fn new(
        designgraph: DesignGraph,
        footprint_db: Box<dyn FootprintDatabase>,
        knobs: Knobs,
    ) -> Self {
        Self {
            designgraph,
            footprint_db,
            knobs,
            constraints_path: None,
            last_hpwl: f64::NAN,
        }
    }

    /// Attach an explicit constraints TOML path.  The file is loaded on the
    /// first call to `run()` and merged into the internal DesignGraph.
    pub fn with_constraints_path(mut self, path: PathBuf) -> Self {
        self.constraints_path = Some(path);
        self
    }
}

impl StageTrait for Phase1PlaceStage {
    fn name(&self) -> &'static str {
        "phase1-place"
    }

    fn run(&mut self, world: &mut SpatialWorld) -> StageOutcome {
        // Load constraints from TOML if a path was provided and the DesignGraph
        // doesn't already have constraints loaded (e.g. from load_design() only).
        if self.designgraph.constraints.is_none() {
            if let Some(ref cp) = self.constraints_path.clone() {
                match designgraph::toml_parser::load_constraints(&mut self.designgraph, cp) {
                    Ok(()) => eprintln!("  [phase1] loaded constraints from {}", cp.display()),
                    Err(e) => eprintln!("  [phase1] WARNING: failed to load constraints from {}: {}", cp.display(), e),
                }
            }
        }

        // Set board edge from DesignGraph dimensions before any cost-evaluation code.
        use geo_types::{Coord, LineString, Polygon};
        let w = self.designgraph.board.width;
        let h = self.designgraph.board.height;
        let outline = Polygon::new(
            LineString(vec![
                Coord { x: 0.0, y: 0.0 },
                Coord { x: w, y: 0.0 },
                Coord { x: w, y: h },
                Coord { x: 0.0, y: h },
                Coord { x: 0.0, y: 0.0 },
            ]),
            vec![],
        );
        world.set_board_edge(outline);

        let mut state = match ingest_designgraph(&self.designgraph, &*self.footprint_db) {
            Ok(s) => s,
            Err(e) => return StageOutcome::HardFailure(format!("ingest failed: {e}")),
        };

        // Determine board envelope from world.board_edge() if set, else default 100x80.
        let bbox = world
            .board_edge()
            .polygon
            .as_ref()
            .map(|p| {
                let xs: Vec<f64> = p.exterior().points().map(|q| q.x()).collect();
                let ys: Vec<f64> = p.exterior().points().map(|q| q.y()).collect();
                let min = (
                    xs.iter().cloned().fold(f64::INFINITY, f64::min),
                    ys.iter().cloned().fold(f64::INFINITY, f64::min),
                );
                let max = (
                    xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
                    ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
                );
                (min, (max.0 - min.0, max.1 - min.1))
            })
            .unwrap_or(((0.0, 0.0), (100.0, 80.0)));

        // Initialize positions to interior centroid jitter.
        let cx = bbox.0 .0 + bbox.1 .0 * 0.5;
        let cy = bbox.0 .1 + bbox.1 .1 * 0.5;
        let n = state.components.len() as f64;
        for (i, c) in state.components.iter_mut().enumerate() {
            let r = ((i as f64 + 1.0) / n).sqrt() * (bbox.1 .0.min(bbox.1 .1) * 0.4);
            let angle = i as f64 * 2.39996; // golden-angle spread
            c.x = cx + r * angle.cos();
            c.y = cy + r * angle.sin();
        }

        // Build pinned positions from DesignGraph constraints (edge + fixed).
        // These are applied before the optimizer (initial positions) and again
        // after optimisation + legalize (hard re-snap) so momentum drift cannot
        // displace edge connectors off the board.
        let pins = build_pinned_components(&self.designgraph, &state, w, h);
        if !pins.is_empty() {
            eprintln!("  [phase1] {} pinned components (edge/fixed constraints)", pins.len());
            apply_pinned(&mut state, &pins);
        }

        // Apply near/group hints: nudge BGA and other key components toward
        // their constrained neighbors' pinned positions so the HPWL cost
        // starts from a favorable initial configuration.
        apply_near_hints(&mut state, &self.designgraph, &pins, w, h);

        // Run optimizer in a scoped block so immutable borrows of `world` end before commit.
        let final_state = {
            // Combined cost: HPWL + Density + EdgeSDF + Rotation + RUDY + PinAccess + GlobalRoute + FailureHeatmap
            let hpwl = HpwlCost::new(4.0);
            let density = DensityCost::new(bbox.0, bbox.1, self.knobs.gcell_pitch_mm, self.knobs.target_overflow);
            let edge = EdgeSdfCost::new(world);
            let rotation = RotationCost::new();
            let rudy = RudyCost::new(bbox.0, bbox.1, self.knobs.gcell_pitch_mm, 1.0);
            let pin_access = PinAccessCost::new(world, self.knobs.pin_access_min_required);
            let global_route = GlobalRouteOverflowCost::new(world);
            let failure_heatmap = FailureHeatmapCost::new(world);

            let combined = WeightedSumScoped {
                hpwl,
                density,
                edge,
                rotation,
                rudy,
                pin_access,
                global_route,
                failure_heatmap,
                weights: (
                    self.knobs.weight_hpwl,
                    self.knobs.weight_density,
                    self.knobs.weight_edge,
                    self.knobs.weight_rotation,
                    self.knobs.weight_rudy,
                    self.knobs.weight_pin_access,
                    self.knobs.weight_gr,
                    self.knobs.weight_heat,
                ),
            };

            // Pick optimizer per Knobs.use_bb. Default (false) keeps the
            // pre-Phase-4.10 fixed-LR Nesterov behavior, which produced
            // higher peak coverage on kvm (76.6% best in the 2026-05-10
            // bench vs 74.5% with BB-by-default the next night). BB has
            // theoretical advantages (cross-stage stability) but trades
            // peak for robustness — make it opt-in until that trade is
            // validated on more benches.
            let report = if self.knobs.use_bb {
                let probe_density = DensityCost::new(
                    bbox.0,
                    bbox.1,
                    self.knobs.gcell_pitch_mm,
                    self.knobs.target_overflow,
                );
                let opt = NesterovOptimizer::adaptive_bb(
                    self.knobs.initial_lr,
                    self.knobs.nesterov_momentum,
                    self.knobs.max_iters,
                )
                .with_overflow_probe(move |s: &PlaceState| probe_density.energy(s));
                let r = opt.run(&mut state, &combined);
                if r.early_stopped {
                    eprintln!(
                        "  [phase1] BB-Nesterov early-stopped at iter {} / {} (final_energy={:.4})",
                        r.iters, self.knobs.max_iters, r.final_energy
                    );
                }
                r
            } else {
                NesterovOptimizer::new(
                    self.knobs.initial_lr,
                    self.knobs.nesterov_momentum,
                    self.knobs.max_iters,
                )
                .run(&mut state, &combined)
            };
            let _ = report;

            // Re-snap pinned components after optimization (momentum drift correction).
            if !pins.is_empty() {
                apply_pinned(&mut state, &pins);
            }

            legalize(&mut state, 0.0, 200);

            // Re-snap pinned components again after legalize (legalize may push them).
            if !pins.is_empty() {
                apply_pinned(&mut state, &pins);
            }

            // Final hard clamp: ensure every component centroid stays inside the board outline.
            // The optimizer's edge-SDF cost is soft and momentum can push components past the
            // boundary; this projection guarantees the smoke gate's outline check passes.
            let margin = 0.5;  // mm: keep components at least 0.5mm inside the boundary
            // Only apply clamping if the board is large enough; otherwise use the boundary as-is.
            if w > 2.0 * margin && h > 2.0 * margin {
                for c in state.components.iter_mut() {
                    c.x = c.x.clamp(margin, w - margin);
                    c.y = c.y.clamp(margin, h - margin);
                }
                // Run a second legalize pass to resolve overlaps, but keep components clamped to bounds.
                crate::legalize::legalize_with_bounds(&mut state, 0.0, 5000, Some((w, h)));

                // Re-snap pinned components one final time after the second legalize.
                if !pins.is_empty() {
                    apply_pinned(&mut state, &pins);
                }
            }

            // Hard pad-world-position clamp: ensure no pad goes outside the board boundary.
            // This is the correctness backstop for edge connectors with large pad overhangs
            // (e.g. HDMI TX pads at negative x coordinates).  Moves the component centroid
            // inward by the minimum amount needed to bring all its pads inside the board.
            // Guard: only meaningful when the board is larger than 2×margin.
            if w > 2.0 * margin && h > 2.0 * margin {
                clamp_pads_to_board(&mut state, w, h, margin);

                // Re-snap pinned components after pad clamping (pad clamping may shift them).
                if !pins.is_empty() {
                    apply_pinned(&mut state, &pins);
                }
            }

            state
        };
        // immutable borrows of world are now dropped

        // Compute and store final HPWL for the smoke gate.
        let hpwl_cost = HpwlCost::new(4.0);
        self.last_hpwl = hpwl_cost.energy(&final_state);

        crate::commit::commit_to_world(&final_state, world);
        StageOutcome::Committed
    }
}

pub struct WeightedSum {
    pub terms: Vec<(Box<dyn CostFn>, f64)>,
}

impl CostFn for WeightedSum {
    fn energy(&self, state: &PlaceState) -> f64 {
        self.terms
            .iter()
            .map(|(t, w)| t.energy(state) * w)
            .sum()
    }

    fn gradient(&self, state: &PlaceState) -> crate::cost::GradientVec {
        let n = state.components.len();
        let mut acc = crate::cost::GradientVec::zeros(n);
        for (t, w) in &self.terms {
            let g = t.gradient(state);
            acc.add_assign_scaled(&g, *w);
        }
        acc
    }
}

/// WeightedSum with scoped lifetime, allowing immutable borrows of SpatialWorld.
/// This avoids the 'static constraint that prevents mixing borrowed references
/// with dyn trait objects.
pub struct WeightedSumScoped<'w> {
    hpwl: HpwlCost,
    density: DensityCost,
    edge: EdgeSdfCost<'w>,
    rotation: RotationCost,
    rudy: RudyCost,
    pin_access: PinAccessCost<'w>,
    global_route: GlobalRouteOverflowCost<'w>,
    failure_heatmap: FailureHeatmapCost<'w>,
    weights: (f64, f64, f64, f64, f64, f64, f64, f64),
}

impl<'w> CostFn for WeightedSumScoped<'w> {
    fn energy(&self, state: &PlaceState) -> f64 {
        self.hpwl.energy(state) * self.weights.0
            + self.density.energy(state) * self.weights.1
            + self.edge.energy(state) * self.weights.2
            + self.rotation.energy(state) * self.weights.3
            + self.rudy.energy(state) * self.weights.4
            + self.pin_access.energy(state) * self.weights.5
            + self.global_route.energy(state) * self.weights.6
            + self.failure_heatmap.energy(state) * self.weights.7
    }

    fn gradient(&self, state: &PlaceState) -> crate::cost::GradientVec {
        let n = state.components.len();
        let mut acc = crate::cost::GradientVec::zeros(n);

        let g1 = self.hpwl.gradient(state);
        acc.add_assign_scaled(&g1, self.weights.0);

        let g2 = self.density.gradient(state);
        acc.add_assign_scaled(&g2, self.weights.1);

        let g3 = self.edge.gradient(state);
        acc.add_assign_scaled(&g3, self.weights.2);

        let g4 = self.rotation.gradient(state);
        acc.add_assign_scaled(&g4, self.weights.3);

        let g5 = self.rudy.gradient(state);
        acc.add_assign_scaled(&g5, self.weights.4);

        let g6 = self.pin_access.gradient(state);
        acc.add_assign_scaled(&g6, self.weights.5);

        let g7 = self.global_route.gradient(state);
        acc.add_assign_scaled(&g7, self.weights.6);

        let g8 = self.failure_heatmap.gradient(state);
        acc.add_assign_scaled(&g8, self.weights.7);

        acc
    }
}
