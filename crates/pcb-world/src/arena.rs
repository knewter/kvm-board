use serde::{Deserialize, Serialize};

use crate::ids::ObjectId;
use crate::meta::{CommitState, Owner, Stage};
use crate::object::WorldObject;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ArenaEntry {
    pub object: WorldObject,
    pub owner: Owner,
    pub source: Stage,
    pub commit: CommitState,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Arena {
    next_id: u32,
    /// Stored as Vec<(ObjectId, Entry)>, kept sorted by ObjectId for deterministic iteration.
    entries: Vec<(ObjectId, ArenaEntry)>,
}

impl Arena {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn insert(&mut self, entry: ArenaEntry) -> ObjectId {
        let id = ObjectId::from_raw(self.next_id);
        self.next_id += 1;
        // Vec is push-back; ObjectIds are monotonically increasing, so order stays sorted.
        self.entries.push((id, entry));
        id
    }

    pub fn get(&self, id: ObjectId) -> Option<&ArenaEntry> {
        self.entries
            .binary_search_by_key(&id, |(k, _)| *k)
            .ok()
            .map(|i| &self.entries[i].1)
    }

    pub fn get_mut(&mut self, id: ObjectId) -> Option<&mut ArenaEntry> {
        self.entries
            .binary_search_by_key(&id, |(k, _)| *k)
            .ok()
            .map(move |i| &mut self.entries[i].1)
    }

    pub fn remove(&mut self, id: ObjectId) -> Option<ArenaEntry> {
        let pos = self
            .entries
            .binary_search_by_key(&id, |(k, _)| *k)
            .ok()?;
        Some(self.entries.remove(pos).1)
    }

    pub fn iter(&self) -> impl Iterator<Item = (ObjectId, &ArenaEntry)> {
        self.entries.iter().map(|(id, e)| (*id, e))
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Remove all entries for which `predicate(id, entry)` returns true.
    /// Single-pass O(arena_size); preferable to repeated `remove(id)` for batch operations.
    pub fn remove_where<F>(&mut self, mut predicate: F) -> usize
    where
        F: FnMut(ObjectId, &ArenaEntry) -> bool,
    {
        let mut removed = 0;
        self.entries.retain(|(id, entry)| {
            let drop_it = predicate(*id, entry);
            if drop_it {
                removed += 1;
            }
            !drop_it
        });
        removed
    }
}
