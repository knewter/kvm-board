use serde::{Deserialize, Serialize};

use crate::arena::{Arena, ArenaEntry};
use crate::gcell::GCellGrid;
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
    /// LIFO stack of (snapshot_id, full arena clone) for Phase 0.
    /// Phase 0 uses deep-clone; later phases switch to structural sharing.
    snapshots: Vec<(Snapshot, Arena)>,
    pub(crate) board_edge: BoardEdgePolygon,
    pub(crate) gcell_grid: GCellGrid,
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

    pub fn iter(&self) -> impl Iterator<Item = (ObjectId, &ArenaEntry)> {
        self.arena.iter()
    }

    pub fn len(&self) -> usize {
        self.arena.len()
    }

    pub fn snapshot(&mut self) -> Snapshot {
        let id = Snapshot(self.next_snapshot);
        self.next_snapshot += 1;
        self.snapshots.push((id, self.arena.clone()));
        id
    }

    pub fn rollback(&mut self, snap: Snapshot) -> Result<(), SnapshotError> {
        let pos = self
            .snapshots
            .iter()
            .rposition(|(s, _)| *s == snap)
            .ok_or(SnapshotError::Stale(snap))?;
        // Restore the arena from the matched snapshot, drop everything taken later.
        let (_, restored) = self.snapshots.remove(pos);
        self.snapshots.truncate(pos);
        self.arena = restored;
        Ok(())
    }

    pub fn set_board_edge(&mut self, polygon: Polygon<f64>) {
        self.board_edge.set(polygon);
    }

    pub fn board_edge(&self) -> &BoardEdgePolygon {
        &self.board_edge
    }

    pub fn init_gcell_grid(&mut self, w: u16, h: u16, layers: u8, pitch_mm: f64) {
        self.gcell_grid = GCellGrid::new(w, h, layers, pitch_mm);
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
}
