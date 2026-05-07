use pcb_world::ids::GCellCoord;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum EdgeDir {
    East,
    North,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct GCellEdgeId {
    pub from: GCellCoord,
    pub dir: EdgeDir,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EdgeState {
    pub capacity: u32,
    pub demand: u32,
    pub history: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct GCellEdgeGrid {
    pub width: u16,
    pub height: u16,
    pub layers: u8,
    /// East edges [layer][y][x]: edge from (x,y) to (x+1,y) — width-1 east edges per row.
    pub east: Vec<EdgeState>,
    /// North edges [layer][y][x]: edge from (x,y) to (x,y+1) — height-1 north edges per col.
    pub north: Vec<EdgeState>,
}

impl GCellEdgeGrid {
    pub fn new(width: u16, height: u16, layers: u8, capacity: u32) -> Self {
        let east_count = layers as usize * height as usize * (width as usize - 1).max(0);
        let north_count = layers as usize * (height as usize - 1).max(0) * width as usize;
        let init = EdgeState {
            capacity,
            demand: 0,
            history: 0.0,
        };
        Self {
            width,
            height,
            layers,
            east: vec![init; east_count],
            north: vec![init; north_count],
        }
    }

    fn east_index(&self, layer: u8, x: u16, y: u16) -> Option<usize> {
        if layer >= self.layers || x + 1 >= self.width || y >= self.height {
            return None;
        }
        let row_w = self.width as usize - 1;
        Some(
            (layer as usize) * (self.height as usize * row_w)
                + (y as usize) * row_w
                + x as usize,
        )
    }

    fn north_index(&self, layer: u8, x: u16, y: u16) -> Option<usize> {
        if layer >= self.layers || x >= self.width || y + 1 >= self.height {
            return None;
        }
        Some(
            (layer as usize) * ((self.height as usize - 1) * self.width as usize)
                + (y as usize) * self.width as usize
                + x as usize,
        )
    }

    pub fn get(&self, edge: GCellEdgeId, layer: u8) -> Option<&EdgeState> {
        match edge.dir {
            EdgeDir::East => self
                .east_index(layer, edge.from.x, edge.from.y)
                .map(|i| &self.east[i]),
            EdgeDir::North => self
                .north_index(layer, edge.from.x, edge.from.y)
                .map(|i| &self.north[i]),
        }
    }

    pub fn get_mut(&mut self, edge: GCellEdgeId, layer: u8) -> Option<&mut EdgeState> {
        match edge.dir {
            EdgeDir::East => {
                let i = self.east_index(layer, edge.from.x, edge.from.y)?;
                Some(&mut self.east[i])
            }
            EdgeDir::North => {
                let i = self.north_index(layer, edge.from.x, edge.from.y)?;
                Some(&mut self.north[i])
            }
        }
    }

    pub fn bump_demand(&mut self, edge: GCellEdgeId, layer: u8, delta: i32) {
        if let Some(s) = self.get_mut(edge, layer) {
            let cur = s.demand as i64 + delta as i64;
            s.demand = cur.max(0) as u32;
        }
    }

    pub fn bump_history(&mut self, edge: GCellEdgeId, layer: u8, delta: f64) {
        if let Some(s) = self.get_mut(edge, layer) {
            s.history += delta;
        }
    }

    pub fn iter_overflowed(&self) -> impl Iterator<Item = (GCellEdgeId, u8, &EdgeState)> {
        // For determinism: iterate by layer, then y, then x.
        let mut out: Vec<(GCellEdgeId, u8, &EdgeState)> = Vec::new();
        for layer in 0..self.layers {
            // East edges
            for y in 0..self.height {
                for x in 0..self.width.saturating_sub(1) {
                    let edge = GCellEdgeId {
                        from: GCellCoord { layer, x, y },
                        dir: EdgeDir::East,
                    };
                    if let Some(i) = self.east_index(layer, x, y) {
                        let s = &self.east[i];
                        if s.demand > s.capacity {
                            out.push((edge, layer, s));
                        }
                    }
                }
            }
            // North edges
            for y in 0..self.height.saturating_sub(1) {
                for x in 0..self.width {
                    let edge = GCellEdgeId {
                        from: GCellCoord { layer, x, y },
                        dir: EdgeDir::North,
                    };
                    if let Some(i) = self.north_index(layer, x, y) {
                        let s = &self.north[i];
                        if s.demand > s.capacity {
                            out.push((edge, layer, s));
                        }
                    }
                }
            }
        }
        out.into_iter()
    }
}
