use designgraph::DesignGraph;
use pcb_world::{StageTrait, StageOutcome, SpatialWorld};

use crate::cost::density::DensityCost;
use crate::cost::hpwl::HpwlCost;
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
}

impl Phase1PlaceStage {
    pub fn new(
        designgraph: DesignGraph,
        footprint_db: Box<dyn FootprintDatabase>,
        knobs: Knobs,
    ) -> Self {
        Self { designgraph, footprint_db, knobs }
    }
}

impl StageTrait for Phase1PlaceStage {
    fn name(&self) -> &'static str {
        "phase1-place"
    }

    fn run(&mut self, world: &mut SpatialWorld) -> StageOutcome {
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

        // Combined cost: HPWL + Density + Rotation + RUDY
        // EdgeSDF and PinAccess require world references which conflict with final commit,
        // deferred to Phase 2 integration.
        let hpwl = HpwlCost::new(4.0);
        let density = DensityCost::new(bbox.0, bbox.1, self.knobs.gcell_pitch_mm, self.knobs.target_overflow);
        let rotation = RotationCost::new();
        let rudy = RudyCost::new(bbox.0, bbox.1, self.knobs.gcell_pitch_mm, 1.0);

        let combined: Box<dyn CostFn> = Box::new(WeightedSum {
            terms: vec![
                (Box::new(hpwl), self.knobs.weight_hpwl),
                (Box::new(density), self.knobs.weight_density),
                (Box::new(rotation), self.knobs.weight_rotation),
                (Box::new(rudy), self.knobs.weight_rudy),
            ],
        });

        let opt = NesterovOptimizer::new(
            self.knobs.initial_lr,
            self.knobs.nesterov_momentum,
            self.knobs.max_iters,
        );
        opt.run(&mut state, &*combined);
        legalize(&mut state, 0.0, 200);

        crate::commit::commit_to_world(&state, world);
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
