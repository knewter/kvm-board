use crate::routing_types::RoutingEventRecord;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

const LOC_QUANT: f64 = 10_000.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum BlockerKind {
    FailureRecord,
    ValidationCollision,
    RecursiveShove,
    RebuildPrecedence,
}

impl BlockerKind {
    pub fn as_str(self) -> &'static str {
        match self {
            BlockerKind::FailureRecord => "failure_record",
            BlockerKind::ValidationCollision => "validation_collision",
            BlockerKind::RecursiveShove => "recursive_shove",
            BlockerKind::RebuildPrecedence => "rebuild_precedence",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
struct BlockerKey {
    blocked_net: String,
    blocker_net: String,
    kind: BlockerKind,
    location: Option<(i64, i64, u8)>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BlockerFact {
    pub blocked_net: String,
    pub blocker_net: String,
    pub kind: BlockerKind,
    pub location: Option<(i64, i64, u8)>,
    pub count: usize,
    pub stages: BTreeSet<String>,
    pub last_detail: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RebuildPrecedence {
    pub must_rebuild_first: String,
    pub must_rebuild_after: String,
    pub count: usize,
    pub stages: BTreeSet<String>,
    pub last_detail: Option<String>,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct BlockerOracle {
    facts: BTreeMap<BlockerKey, BlockerFact>,
    by_blocked: BTreeMap<String, BTreeSet<BlockerKey>>,
    precedence: BTreeMap<(String, String), RebuildPrecedence>,
}

impl BlockerOracle {
    pub fn is_empty(&self) -> bool {
        self.facts.is_empty() && self.precedence.is_empty()
    }

    pub fn fact_count(&self) -> usize {
        self.facts.len()
    }

    pub fn precedence_count(&self) -> usize {
        self.precedence.len()
    }

    /// Record a routing event into the oracle. Recovery events are
    /// silently ignored (they aren't blockers).
    pub fn record_event(&mut self, record: &RoutingEventRecord) {
        if !record.kind.is_failure() {
            return;
        }
        self.record_many(
            &record.net_name,
            record.blockers.iter().map(String::as_str),
            BlockerKind::FailureRecord,
            &record.stage,
            Some(&record.detail),
            record.location,
        );
    }

    pub fn from_event_records(records: &[RoutingEventRecord]) -> Self {
        let mut oracle = Self::default();
        for record in records {
            oracle.record_event(record);
        }
        oracle
    }

    pub fn record_many<'a>(
        &mut self,
        blocked_net: &str,
        blocker_nets: impl IntoIterator<Item = &'a str>,
        kind: BlockerKind,
        stage: &str,
        detail: Option<&str>,
        location: Option<(f64, f64, u8)>,
    ) {
        for blocker_net in blocker_nets {
            self.record(blocked_net, blocker_net, kind, stage, detail, location);
        }
    }

    pub fn record(
        &mut self,
        blocked_net: &str,
        blocker_net: &str,
        kind: BlockerKind,
        stage: &str,
        detail: Option<&str>,
        location: Option<(f64, f64, u8)>,
    ) -> bool {
        if blocked_net.is_empty() || blocker_net.is_empty() || blocked_net == blocker_net {
            return false;
        }
        let key = BlockerKey {
            blocked_net: blocked_net.to_string(),
            blocker_net: blocker_net.to_string(),
            kind,
            location: quantized_location(location),
        };
        let is_new = !self.facts.contains_key(&key);
        let fact = self
            .facts
            .entry(key.clone())
            .or_insert_with(|| BlockerFact {
                blocked_net: blocked_net.to_string(),
                blocker_net: blocker_net.to_string(),
                kind,
                location: key.location,
                count: 0,
                stages: BTreeSet::new(),
                last_detail: None,
            });
        fact.count += 1;
        if !stage.is_empty() {
            fact.stages.insert(stage.to_string());
        }
        if let Some(detail) = detail.filter(|detail| !detail.is_empty()) {
            fact.last_detail = Some(detail.to_string());
        }
        self.by_blocked
            .entry(blocked_net.to_string())
            .or_default()
            .insert(key);
        is_new
    }

    pub fn record_precedence(
        &mut self,
        must_rebuild_first: &str,
        must_rebuild_after: &str,
        stage: &str,
        detail: Option<&str>,
    ) -> bool {
        if must_rebuild_first.is_empty()
            || must_rebuild_after.is_empty()
            || must_rebuild_first == must_rebuild_after
        {
            return false;
        }
        let key = (
            must_rebuild_first.to_string(),
            must_rebuild_after.to_string(),
        );
        let is_new = !self.precedence.contains_key(&key);
        let edge = self
            .precedence
            .entry(key)
            .or_insert_with(|| RebuildPrecedence {
                must_rebuild_first: must_rebuild_first.to_string(),
                must_rebuild_after: must_rebuild_after.to_string(),
                count: 0,
                stages: BTreeSet::new(),
                last_detail: None,
            });
        edge.count += 1;
        if !stage.is_empty() {
            edge.stages.insert(stage.to_string());
        }
        if let Some(detail) = detail.filter(|detail| !detail.is_empty()) {
            edge.last_detail = Some(detail.to_string());
        }
        is_new
    }

    pub fn ranked_blockers(&self, blocked_net: &str) -> Vec<String> {
        let mut counts = BTreeMap::<String, usize>::new();
        if let Some(keys) = self.by_blocked.get(blocked_net) {
            for key in keys {
                if let Some(fact) = self.facts.get(key) {
                    *counts.entry(fact.blocker_net.clone()).or_insert(0) += fact.count;
                }
            }
        }
        let mut ranked: Vec<(String, usize)> = counts.into_iter().collect();
        ranked.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
        ranked.into_iter().map(|(net, _)| net).collect()
    }

    pub fn ranked_blockers_of_kind(&self, blocked_net: &str, kind: BlockerKind) -> Vec<String> {
        let mut counts = BTreeMap::<String, usize>::new();
        if let Some(keys) = self.by_blocked.get(blocked_net) {
            for key in keys {
                if let Some(fact) = self.facts.get(key).filter(|fact| fact.kind == kind) {
                    *counts.entry(fact.blocker_net.clone()).or_insert(0) += fact.count;
                }
            }
        }
        let mut ranked: Vec<(String, usize)> = counts.into_iter().collect();
        ranked.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
        ranked.into_iter().map(|(net, _)| net).collect()
    }

    pub fn blocker_closure(&self, blocked_net: &str, budget: usize) -> Vec<String> {
        if budget == 0 {
            return Vec::new();
        }
        let mut out = Vec::<String>::new();
        let mut seen = BTreeSet::<String>::from([blocked_net.to_string()]);
        let mut queue = VecDeque::<String>::from([blocked_net.to_string()]);
        while let Some(net) = queue.pop_front() {
            for blocker in self.ranked_blockers(&net) {
                if seen.insert(blocker.clone()) {
                    out.push(blocker.clone());
                    if out.len() >= budget {
                        return out;
                    }
                    queue.push_back(blocker);
                }
            }
        }
        out
    }

    pub fn apply_rebuild_precedence(&self, order: &[String]) -> Vec<String> {
        let mut reordered = order.to_vec();
        let mut seen_orders = BTreeSet::<Vec<String>>::new();
        loop {
            if !seen_orders.insert(reordered.clone()) {
                return reordered;
            }
            let mut changed = false;
            for edge in self.precedence.values() {
                let Some(first_pos) = reordered
                    .iter()
                    .position(|net| net == &edge.must_rebuild_first)
                else {
                    continue;
                };
                let Some(after_pos) = reordered
                    .iter()
                    .position(|net| net == &edge.must_rebuild_after)
                else {
                    continue;
                };
                if first_pos > after_pos {
                    let moved = reordered.remove(first_pos);
                    let insert_at = reordered
                        .iter()
                        .position(|net| net == &edge.must_rebuild_after)
                        .unwrap_or(reordered.len());
                    reordered.insert(insert_at, moved);
                    changed = true;
                }
            }
            if !changed {
                return reordered;
            }
        }
    }

    pub fn to_json(&self) -> serde_json::Value {
        serde_json::json!({
            "fact_count": self.facts.len(),
            "precedence_count": self.precedence.len(),
            "facts": self.facts.values().map(|fact| {
                serde_json::json!({
                    "blocked_net": fact.blocked_net,
                    "blocker_net": fact.blocker_net,
                    "kind": fact.kind.as_str(),
                    "location": fact.location.map(|(x, y, layer)| serde_json::json!({
                        "x": x as f64 / LOC_QUANT,
                        "y": y as f64 / LOC_QUANT,
                        "layer": layer,
                    })),
                    "count": fact.count,
                    "stages": fact.stages,
                    "last_detail": fact.last_detail,
                })
            }).collect::<Vec<_>>(),
            "precedence": self.precedence.values().map(|edge| {
                serde_json::json!({
                    "must_rebuild_first": edge.must_rebuild_first,
                    "must_rebuild_after": edge.must_rebuild_after,
                    "count": edge.count,
                    "stages": edge.stages,
                    "last_detail": edge.last_detail,
                })
            }).collect::<Vec<_>>(),
        })
    }
}

fn quantized_location(location: Option<(f64, f64, u8)>) -> Option<(i64, i64, u8)> {
    location.map(|(x, y, layer)| {
        (
            (x * LOC_QUANT).round() as i64,
            (y * LOC_QUANT).round() as i64,
            layer,
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::routing_types::{RoutingEventKind, RoutingEventRecord};

    #[test]
    fn blocker_closure_expands_chained_blockers_by_rank() {
        let mut oracle = BlockerOracle::default();
        oracle.record(
            "A",
            "B",
            BlockerKind::ValidationCollision,
            "unit",
            None,
            None,
        );
        oracle.record(
            "A",
            "C",
            BlockerKind::ValidationCollision,
            "unit",
            None,
            None,
        );
        oracle.record(
            "A",
            "B",
            BlockerKind::ValidationCollision,
            "unit",
            None,
            None,
        );
        oracle.record("B", "D", BlockerKind::RecursiveShove, "unit", None, None);

        assert_eq!(oracle.ranked_blockers("A"), vec!["B", "C"]);
        assert_eq!(oracle.blocker_closure("A", 8), vec!["B", "C", "D"]);
    }

    #[test]
    fn failure_records_seed_facts_and_ignore_self_blockers() {
        let records = vec![RoutingEventRecord {
            net_name: "N1".to_string(),
            kind: RoutingEventKind::ViaTrackCollisionDrop,
            stage: "sweep".to_string(),
            detail: "via hit track".to_string(),
            location: Some((1.23456, 2.0, 1)),
            blockers: vec!["B1".to_string(), "N1".to_string()],
        }];

        let oracle = BlockerOracle::from_event_records(&records);

        assert_eq!(oracle.fact_count(), 1);
        assert_eq!(oracle.ranked_blockers("N1"), vec!["B1"]);
        assert_eq!(
            oracle.to_json()["facts"][0]["location"],
            serde_json::json!({"x": 1.2346, "y": 2.0, "layer": 1})
        );
    }

    #[test]
    fn rebuild_precedence_reorders_known_edges() {
        let mut oracle = BlockerOracle::default();
        assert!(oracle.record_precedence("C", "B", "unit", None));
        assert!(!oracle.record_precedence("C", "B", "unit", None));

        let order = vec!["A".to_string(), "B".to_string(), "C".to_string()];

        assert_eq!(
            oracle.apply_rebuild_precedence(&order),
            vec!["A".to_string(), "C".to_string(), "B".to_string()]
        );
        assert_eq!(oracle.precedence_count(), 1);
    }

    #[test]
    fn rebuild_precedence_handles_cycles_without_looping() {
        let mut oracle = BlockerOracle::default();
        oracle.record_precedence("A", "B", "unit", None);
        oracle.record_precedence("B", "A", "unit", None);

        let reordered = oracle.apply_rebuild_precedence(&["A".to_string(), "B".to_string()]);

        assert_eq!(reordered.len(), 2);
        assert!(reordered.contains(&"A".to_string()));
        assert!(reordered.contains(&"B".to_string()));
    }
}
