use serde::{Deserialize, Serialize};

use crate::arena::{Arena, ArenaEntry};
use crate::ids::ObjectId;
use crate::meta::{CommitState, Owner, Stage};
use crate::object::WorldObject;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SpatialWorld {
    arena: Arena,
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
}
