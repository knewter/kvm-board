use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};

use crate::state::PadOffset;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FootprintInfo {
    pub pad_offsets: Vec<PadOffset>,
    pub courtyard: Vec<(f64, f64)>,
}

pub trait FootprintDatabase {
    fn lookup(&self, footprint_id: &str) -> Option<&FootprintInfo>;
}

#[derive(Debug, Clone, Default)]
pub struct SyntheticFootprintDb {
    map: FxHashMap<String, FootprintInfo>,
}

impl SyntheticFootprintDb {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_fixtures() -> Self {
        let mut db = Self::new();
        db.register(
            "test:QFN-4".to_string(),
            FootprintInfo {
                pad_offsets: vec![
                    PadOffset { name: "1".to_string(), dx: -1.0, dy: -1.0 },
                    PadOffset { name: "2".to_string(), dx: 1.0, dy: -1.0 },
                    PadOffset { name: "3".to_string(), dx: 1.0, dy: 1.0 },
                    PadOffset { name: "4".to_string(), dx: -1.0, dy: 1.0 },
                ],
                courtyard: vec![(-1.5, -1.5), (1.5, -1.5), (1.5, 1.5), (-1.5, 1.5)],
            },
        );
        db.register(
            "test:R0402".to_string(),
            FootprintInfo {
                pad_offsets: vec![
                    PadOffset { name: "1".to_string(), dx: -0.5, dy: 0.0 },
                    PadOffset { name: "2".to_string(), dx: 0.5, dy: 0.0 },
                ],
                courtyard: vec![(-0.6, -0.3), (0.6, -0.3), (0.6, 0.3), (-0.6, 0.3)],
            },
        );
        db
    }

    pub fn register(&mut self, id: String, info: FootprintInfo) {
        self.map.insert(id, info);
    }
}

impl FootprintDatabase for SyntheticFootprintDb {
    fn lookup(&self, footprint_id: &str) -> Option<&FootprintInfo> {
        self.map.get(footprint_id)
    }
}
