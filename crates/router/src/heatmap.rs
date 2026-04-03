/// A 2D grid-based congestion heatmap for PCB routing feedback.
///
/// Each cell accumulates congestion weight from traces that pass through it.
/// The router uses this to compute per-edge congestion penalties during
/// negotiation-based rip-up and re-route.
pub struct Heatmap {
    /// Board width in mm.
    width: f64,
    /// Board height in mm.
    height: f64,
    /// Grid cell size in mm.
    resolution: f64,
    /// Number of columns.
    cols: usize,
    /// Number of rows.
    rows: usize,
    /// Flat grid of congestion values, row-major: cells[row * cols + col].
    cells: Vec<f64>,
}

impl Heatmap {
    /// Create a new heatmap covering `width` x `height` mm with the given
    /// cell resolution (mm per cell).
    pub fn new(width: f64, height: f64, resolution: f64) -> Self {
        let cols = (width / resolution).ceil() as usize;
        let rows = (height / resolution).ceil() as usize;
        Heatmap {
            width,
            height,
            resolution,
            cols,
            rows,
            cells: vec![0.0; cols * rows],
        }
    }

    /// Rasterize a trace (sequence of connected points) onto the grid,
    /// adding `weight` to each cell the trace passes through.
    pub fn add_trace(&mut self, points: &[(f64, f64)], weight: f64) {
        for window in points.windows(2) {
            let (x0, y0) = window[0];
            let (x1, y1) = window[1];
            self.rasterize_segment(x0, y0, x1, y1, weight);
        }
    }

    /// Look up the congestion cost at a board coordinate.
    /// Returns 0.0 for locations outside the grid.
    pub fn cost_at(&self, x: f64, y: f64) -> f64 {
        if x < 0.0 || y < 0.0 || x >= self.width || y >= self.height {
            return 0.0;
        }
        let col = (x / self.resolution) as usize;
        let row = (y / self.resolution) as usize;
        if col >= self.cols || row >= self.rows {
            return 0.0;
        }
        self.cells[row * self.cols + col]
    }

    /// Return the maximum congestion value across all cells.
    pub fn max_congestion(&self) -> f64 {
        self.cells.iter().cloned().fold(0.0_f64, f64::max)
    }

    /// Compute the average congestion along a line segment between two points.
    /// Samples at the midpoint of the segment for efficiency.
    pub fn cost_along(&self, x0: f64, y0: f64, x1: f64, y1: f64) -> f64 {
        let mx = (x0 + x1) / 2.0;
        let my = (y0 + y1) / 2.0;
        self.cost_at(mx, my)
    }

    /// Rasterize a single line segment using Bresenham-like stepping.
    fn rasterize_segment(&mut self, x0: f64, y0: f64, x1: f64, y1: f64, weight: f64) {
        let dx = x1 - x0;
        let dy = y1 - y0;
        let length = (dx * dx + dy * dy).sqrt();
        if length < 1e-12 {
            // Degenerate segment: just mark the single cell
            self.mark_cell(x0, y0, weight);
            return;
        }

        // Step along the segment in increments of half the resolution
        let step = self.resolution * 0.5;
        let steps = (length / step).ceil() as usize;
        let sx = dx / length * step;
        let sy = dy / length * step;

        let mut x = x0;
        let mut y = y0;
        let mut last_col: Option<usize> = None;
        let mut last_row: Option<usize> = None;

        for _ in 0..=steps {
            let col = (x / self.resolution) as usize;
            let row = (y / self.resolution) as usize;

            // Only mark each cell once per segment
            if last_col != Some(col) || last_row != Some(row) {
                if col < self.cols && row < self.rows && x >= 0.0 && y >= 0.0 {
                    self.cells[row * self.cols + col] += weight;
                }
                last_col = Some(col);
                last_row = Some(row);
            }

            x += sx;
            y += sy;
        }
    }

    fn mark_cell(&mut self, x: f64, y: f64, weight: f64) {
        if x < 0.0 || y < 0.0 {
            return;
        }
        let col = (x / self.resolution) as usize;
        let row = (y / self.resolution) as usize;
        if col < self.cols && row < self.rows {
            self.cells[row * self.cols + col] += weight;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn add_trace_increases_cost() {
        let mut hm = Heatmap::new(100.0, 80.0, 1.0);
        // Horizontal trace from (10,10) to (20,10)
        hm.add_trace(&[(10.0, 10.0), (20.0, 10.0)], 1.0);

        // Cost along the trace should be > 0
        let cost = hm.cost_at(15.0, 10.0);
        assert!(cost > 0.0, "expected cost > 0 at trace location, got {cost}");
    }

    #[test]
    fn empty_location_zero_cost() {
        let mut hm = Heatmap::new(100.0, 80.0, 1.0);
        hm.add_trace(&[(10.0, 10.0), (20.0, 10.0)], 1.0);

        // Far from the trace
        let cost = hm.cost_at(50.0, 50.0);
        assert!((cost - 0.0).abs() < 1e-10, "expected 0 cost at empty location, got {cost}");
    }

    #[test]
    fn max_congestion_reflects_traces() {
        let mut hm = Heatmap::new(50.0, 50.0, 1.0);
        assert!((hm.max_congestion() - 0.0).abs() < 1e-10);

        hm.add_trace(&[(5.0, 5.0), (10.0, 5.0)], 3.0);
        assert!(hm.max_congestion() >= 3.0);
    }

    #[test]
    fn multiple_traces_accumulate() {
        let mut hm = Heatmap::new(100.0, 80.0, 1.0);
        // Two traces through the same area
        hm.add_trace(&[(10.0, 10.0), (20.0, 10.0)], 1.0);
        hm.add_trace(&[(15.0, 9.5), (15.0, 10.5)], 1.0);

        // The overlapping cell should have accumulated cost
        let cost = hm.cost_at(15.0, 10.0);
        assert!(cost >= 2.0, "expected accumulated cost >= 2, got {cost}");
    }
}
