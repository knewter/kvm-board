//! Phase3GlobalRouteStage: full global routing stage that pulls everything together.

use designgraph::DesignGraph;
use pcb_world::{SpatialWorld, StageOutcome, StageTrait};
use rustc_hash::FxHashMap;
use std::collections::BTreeMap;

use crate::commit::{commit_global_routes, CommitConfig};
use crate::edge_grid::GCellEdgeGrid;
use crate::layer_assign::assign_layers;
use crate::pathfinder::{pathfinder_route, PathFinderConfig};
use crate::topology::build_topology;
use pcb_world::NetId;

/// Phase 3 global routing stage: reads pin positions, builds g-cell edge grid,
/// runs PathFinder to route all nets, assigns layers, and commits routes to world.
pub struct Phase3GlobalRouteStage {
    designgraph: DesignGraph,
    pub pathfinder_config: PathFinderConfig,
    pub gcell_pitch_mm: f64,
    /// Stackup signal layer indices to use (typically [0, 1, 2] for F.Cu/In1.Cu/B.Cu).
    pub signal_layers: Vec<u8>,
    pub layer_names: Vec<String>,
    pub track_width: f64,
}

impl Phase3GlobalRouteStage {
    pub fn new(designgraph: DesignGraph) -> Self {
        let stackup = designgraph
            .board
            .stackup
            .clone()
            .unwrap_or_default();
        // Treat any layer without a `:net` plane annotation as a signal layer.
        // Layer indices are positions within the stackup, so they remain valid
        // for any board topology (4-layer, 6-layer, blind/buried, etc.).
        let signal_layers = designgraph::model::board::signal_layer_indices(&stackup);
        let layer_names = designgraph::model::board::signal_layer_names(&stackup);
        // Fall back to a 2-layer F/B board if the design didn't declare a
        // stackup; matches the synthetic-test default and avoids a panic.
        let (signal_layers, layer_names) = if signal_layers.is_empty() {
            (vec![0u8, 1], vec!["F.Cu".to_string(), "B.Cu".to_string()])
        } else {
            (signal_layers, layer_names)
        };

        Self {
            designgraph,
            pathfinder_config: PathFinderConfig::default(),
            gcell_pitch_mm: 1.0,
            signal_layers,
            layer_names,
            track_width: 0.15,
        }
    }
}

impl StageTrait for Phase3GlobalRouteStage {
    fn name(&self) -> &'static str {
        "phase3-global-route"
    }

    fn run(&mut self, world: &mut SpatialWorld) -> StageOutcome {
        // 1. Determine board bbox from board edge polygon (Phase 1 sets it).
        let polygon = match world.board_edge().polygon.as_ref() {
            Some(p) => p,
            None => {
                return StageOutcome::HardFailure("no board polygon set".to_string());
            }
        };

        let exterior_pts: Vec<(f64, f64)> = polygon
            .exterior()
            .points()
            .map(|p| (p.x(), p.y()))
            .collect();

        let (mut min_x, mut min_y, mut max_x, mut max_y) =
            (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for &(x, y) in &exterior_pts {
            if x < min_x {
                min_x = x;
            }
            if y < min_y {
                min_y = y;
            }
            if x > max_x {
                max_x = x;
            }
            if y > max_y {
                max_y = y;
            }
        }

        let grid_w = ((max_x - min_x) / self.gcell_pitch_mm).ceil() as u16 + 1;
        let grid_h = ((max_y - min_y) / self.gcell_pitch_mm).ceil() as u16 + 1;
        let n_layers = self.signal_layers.len() as u8;
        let mut edge_grid = GCellEdgeGrid::new(grid_w, grid_h, n_layers, 4);

        // 2. Collect pad world positions per net by walking the world's Components and Pads.
        // Use BTreeMap<NetId, Vec<(x, y, layer_idx)>> for deterministic iteration order.
        let mut nets: BTreeMap<NetId, Vec<(f64, f64, u8)>> = BTreeMap::new();

        // Build a Component pos lookup for offset application.
        let mut comp_pos: FxHashMap<pcb_world::RefDes, (f64, f64)> = Default::default();
        for (_, e) in world.iter() {
            if let pcb_world::WorldObject::Component {
                ref_des, pos, ..
            } = &e.object
            {
                comp_pos.insert(ref_des.clone(), *pos);
            }
        }

        // Walk pads and collect by net.
        for (_, e) in world.iter() {
            if let pcb_world::WorldObject::Pad {
                component,
                net,
                offset,
                ..
            } = &e.object
            {
                let Some(net_id) = net.clone() else { continue };
                let cp = comp_pos.get(component).copied().unwrap_or((0.0, 0.0));
                let world_pos = (cp.0 + offset.0, cp.1 + offset.1);
                // Use layer 0 (F.Cu) for SMD pads. Phase 4 can refine layer assignment.
                let layer_idx = 0u8;
                nets.entry(net_id)
                    .or_default()
                    .push((world_pos.0, world_pos.1, layer_idx));
            }
        }

        // 3. Build NetTopology per net (skip <2 pin nets).
        let topologies: Vec<_> = nets
            .into_iter()
            .filter(|(_, pins)| pins.len() >= 2)
            .map(|(net, pins)| build_topology(net, pins, (min_x, min_y), self.gcell_pitch_mm))
            .collect();

        // 4. Run PathFinder.
        let result = pathfinder_route(&mut edge_grid, &topologies, &self.pathfinder_config);

        // 5. Layer assignment.
        let mut paths = result.paths;
        if self.signal_layers.len() > 1 {
            assign_layers(&mut edge_grid, &mut paths, &self.signal_layers);
        }

        // 6. Initialize world's gcell grid if needed.
        if world.gcell_grid().width != grid_w || world.gcell_grid().height != grid_h {
            world.init_gcell_grid(grid_w, grid_h, n_layers, self.gcell_pitch_mm, (min_x, min_y));
        }

        // 7. Commit.
        let cfg = CommitConfig {
            grid_origin: (min_x, min_y),
            pitch_mm: self.gcell_pitch_mm,
            layer_names: self.layer_names.clone(),
            track_width: self.track_width,
        };
        commit_global_routes(world, &paths, &edge_grid, &cfg);

        StageOutcome::Committed
    }
}
