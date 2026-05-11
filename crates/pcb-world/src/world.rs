use serde::{Deserialize, Serialize};

use crate::arena::{Arena, ArenaEntry};
use crate::dense_package::DensePackage;
use crate::gcell::GCellGrid;
use crate::heatmap::FailureHeatmap;
use crate::ids::{GCellCoord, ObjectId};
use crate::meta::{CommitState, Owner, Stage};
use crate::object::WorldObject;
use crate::polygon::BoardEdgePolygon;
use crate::snapshot::{Snapshot, SnapshotError};
use geo_types::Polygon;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SpatialWorld {
    arena: Arena,
    next_snapshot: u64,
    /// LIFO stack of (snapshot_id, deep-cloned world state) for Phase 0.
    /// Phase 0 uses deep-clone; later phases switch to structural sharing.
    ///
    /// The snapshot now covers every mutable field on `SpatialWorld`
    /// (arena + gcell_grid + heatmap + dense_packages + board_edge), so a
    /// later stage that mutates the heatmap or g-cell grid (e.g.
    /// re-running Phase 2 inside `apply_pinswap_with_revert`) can be
    /// rolled back atomically.
    snapshots: Vec<(Snapshot, SnapshotState)>,
    pub(crate) board_edge: BoardEdgePolygon,
    pub(crate) gcell_grid: GCellGrid,
    pub(crate) dense_packages: Vec<DensePackage>,
    pub(crate) heatmap: FailureHeatmap,
}

/// Captures every mutable field on `SpatialWorld` that a stage might
/// touch. Deep-cloned at snapshot time and restored verbatim on rollback.
#[derive(Debug, Clone, Serialize, Deserialize)]
struct SnapshotState {
    arena: Arena,
    board_edge: BoardEdgePolygon,
    gcell_grid: GCellGrid,
    dense_packages: Vec<DensePackage>,
    heatmap: FailureHeatmap,
}

impl SpatialWorld {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn insert(
        &mut self,
        object: WorldObject,
        owner: Owner,
        source: Stage,
        commit: CommitState,
    ) -> ObjectId {
        self.arena.insert(ArenaEntry {
            object,
            owner,
            source,
            commit,
        })
    }

    pub fn get(&self, id: ObjectId) -> Option<&ArenaEntry> {
        self.arena.get(id)
    }

    pub fn get_mut(&mut self, id: ObjectId) -> Option<&mut ArenaEntry> {
        self.arena.get_mut(id)
    }

    pub fn remove(&mut self, id: ObjectId) -> Option<ArenaEntry> {
        self.arena.remove(id)
    }

    pub fn remove_where<F>(&mut self, predicate: F) -> usize
    where
        F: FnMut(ObjectId, &ArenaEntry) -> bool,
    {
        self.arena.remove_where(predicate)
    }

    pub fn iter(&self) -> impl Iterator<Item = (ObjectId, &ArenaEntry)> {
        self.arena.iter()
    }

    pub fn len(&self) -> usize {
        self.arena.len()
    }

    pub fn snapshot(&mut self) -> Snapshot {
        let id = Snapshot(self.next_snapshot);
        self.next_snapshot += 1;
        let state = SnapshotState {
            arena: self.arena.clone(),
            board_edge: self.board_edge.clone(),
            gcell_grid: self.gcell_grid.clone(),
            dense_packages: self.dense_packages.clone(),
            heatmap: self.heatmap.clone(),
        };
        self.snapshots.push((id, state));
        id
    }

    pub fn rollback(&mut self, snap: Snapshot) -> Result<(), SnapshotError> {
        let pos = self
            .snapshots
            .iter()
            .rposition(|(s, _)| *s == snap)
            .ok_or(SnapshotError::Stale(snap))?;
        // Restore every mutable field from the matched snapshot and drop
        // everything taken later.
        let (_, restored) = self.snapshots.remove(pos);
        self.snapshots.truncate(pos);
        self.arena = restored.arena;
        self.board_edge = restored.board_edge;
        self.gcell_grid = restored.gcell_grid;
        self.dense_packages = restored.dense_packages;
        self.heatmap = restored.heatmap;
        Ok(())
    }

    pub fn set_board_edge(&mut self, polygon: Polygon<f64>) {
        self.board_edge.set(polygon);
    }

    pub fn board_edge(&self) -> &BoardEdgePolygon {
        &self.board_edge
    }

    pub fn init_gcell_grid(
        &mut self,
        w: u16,
        h: u16,
        layers: u8,
        pitch_mm: f64,
        origin: (f64, f64),
    ) {
        self.gcell_grid = GCellGrid::with_origin(w, h, layers, pitch_mm, origin);
    }

    pub fn gcell_grid(&self) -> &GCellGrid {
        &self.gcell_grid
    }

    pub fn gcell_bump_demand(&mut self, c: GCellCoord, amount: i32) {
        self.gcell_grid.bump_demand(c, amount);
    }

    pub fn gcell_bump_history(&mut self, c: GCellCoord, amount: f64) {
        self.gcell_grid.bump_history(c, amount);
    }

    pub fn detect_dense_packages(&mut self, min_pads: usize, max_pitch_mm: f64) {
        use std::collections::BTreeMap;
        let mut pads_by_comp: BTreeMap<crate::RefDes, Vec<crate::object::Point>> = BTreeMap::new();
        for (_id, entry) in self.iter() {
            if let crate::WorldObject::Pad { component, .. } = &entry.object {
                // Phase 0 stub: pad world position approximated by component origin.
                // Phase 1 placer will commit real pad coordinates.
                pads_by_comp.entry(component.clone()).or_default().push((0.0, 0.0));
            }
        }
        let mut next = 0u32;
        let mut out = Vec::new();
        for (component, pads) in pads_by_comp {
            if pads.len() < min_pads {
                continue;
            }
            let pitch = estimate_pitch(&pads);
            if pitch > max_pitch_mm {
                continue;
            }
            let bbox = bbox_of(&pads);
            out.push(DensePackage {
                id: crate::ids::PkgId(next),
                component,
                pad_count: pads.len(),
                min_pitch_mm: pitch,
                bbox,
            });
            next += 1;
        }
        self.dense_packages = out;
    }

    pub fn dense_packages(&self) -> impl Iterator<Item = &DensePackage> {
        self.dense_packages.iter()
    }

    pub fn dense_package(&self, id: crate::ids::PkgId) -> Option<&DensePackage> {
        self.dense_packages.iter().find(|p| p.id == id)
    }

    pub fn init_heatmap(&mut self, width: u16, height: u16, origin: (f64, f64), pitch_mm: f64) {
        self.heatmap = FailureHeatmap::new(width, height, origin, pitch_mm);
    }

    pub fn heatmap(&self) -> &FailureHeatmap {
        &self.heatmap
    }

    pub fn heatmap_mut(&mut self) -> &mut FailureHeatmap {
        &mut self.heatmap
    }
}

fn estimate_pitch(pads: &[crate::object::Point]) -> f64 {
    let mut min = f64::INFINITY;
    for i in 0..pads.len() {
        for j in (i + 1)..pads.len() {
            let d = ((pads[i].0 - pads[j].0).powi(2) + (pads[i].1 - pads[j].1).powi(2)).sqrt();
            if d > 0.0 && d < min {
                min = d;
            }
        }
    }
    if min.is_finite() {
        min
    } else {
        0.5
    }
}

fn bbox_of(pads: &[crate::object::Point]) -> ((f64, f64), (f64, f64)) {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &(x, y) in pads {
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
    if !min_x.is_finite() {
        return ((0.0, 0.0), (0.0, 0.0));
    }
    ((min_x, min_y), (max_x, max_y))
}
