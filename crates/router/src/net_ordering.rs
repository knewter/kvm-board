//! Net ordering for crossing minimization.

use crate::geometry::Point;

/// Check if two nets' shortest paths would cross (bounding box X-pattern test).
pub fn nets_would_cross(a_pins: &[Point], b_pins: &[Point]) -> bool {
    if a_pins.len() < 2 || b_pins.len() < 2 { return false; }
    let (a_min_x, a_max_x) = minmax_x(a_pins);
    let (a_min_y, a_max_y) = minmax_y(a_pins);
    let (b_min_x, b_max_x) = minmax_x(b_pins);
    let (b_min_y, b_max_y) = minmax_y(b_pins);
    // Bounding boxes must overlap
    if a_max_x < b_min_x || b_max_x < a_min_x || a_max_y < b_min_y || b_max_y < a_min_y {
        return false;
    }
    // X-pattern: one primarily horizontal, other primarily vertical
    let a_horiz = (a_max_x - a_min_x) > (a_max_y - a_min_y);
    let b_horiz = (b_max_x - b_min_x) > (b_max_y - b_min_y);
    a_horiz != b_horiz
}

fn minmax_x(pins: &[Point]) -> (f64, f64) {
    let min = pins.iter().map(|p| p.x).fold(f64::MAX, f64::min);
    let max = pins.iter().map(|p| p.x).fold(f64::MIN, f64::max);
    (min, max)
}

fn minmax_y(pins: &[Point]) -> (f64, f64) {
    let min = pins.iter().map(|p| p.y).fold(f64::MAX, f64::min);
    let max = pins.iter().map(|p| p.y).fold(f64::MIN, f64::max);
    (min, max)
}

/// Order nets to minimize crossings: non-crossing nets first (shortest first),
/// then crossing nets (fewest crossings first, shortest first).
pub fn crossing_minimizing_order(net_pins: &[(String, Vec<Point>)]) -> Vec<usize> {
    let n = net_pins.len();
    let mut crossing_count = vec![0u32; n];
    for i in 0..n {
        for j in (i+1)..n {
            if nets_would_cross(&net_pins[i].1, &net_pins[j].1) {
                crossing_count[i] += 1;
                crossing_count[j] += 1;
            }
        }
    }
    let manhattan: Vec<f64> = net_pins.iter().map(|(_, pins)| {
        if pins.len() >= 2 {
            (pins[0].x - pins.last().unwrap().x).abs() + (pins[0].y - pins.last().unwrap().y).abs()
        } else { 0.0 }
    }).collect();

    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| {
        let a_crosses = crossing_count[a] > 0;
        let b_crosses = crossing_count[b] > 0;
        a_crosses.cmp(&b_crosses)
            .then(crossing_count[a].cmp(&crossing_count[b]))
            .then(manhattan[a].partial_cmp(&manhattan[b]).unwrap_or(std::cmp::Ordering::Equal))
    });
    order
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn perpendicular_nets_cross() {
        let a = vec![Point::new(0.0, 5.0), Point::new(10.0, 5.0)];
        let b = vec![Point::new(5.0, 0.0), Point::new(5.0, 10.0)];
        assert!(nets_would_cross(&a, &b));
    }

    #[test]
    fn parallel_nets_dont_cross() {
        let a = vec![Point::new(0.0, 5.0), Point::new(10.0, 5.0)];
        let b = vec![Point::new(0.0, 7.0), Point::new(10.0, 7.0)];
        assert!(!nets_would_cross(&a, &b));
    }

    #[test]
    fn non_overlapping_dont_cross() {
        let a = vec![Point::new(0.0, 0.0), Point::new(10.0, 0.0)];
        let b = vec![Point::new(20.0, 0.0), Point::new(20.0, 10.0)];
        assert!(!nets_would_cross(&a, &b));
    }

    #[test]
    fn noncrossing_nets_ordered_first() {
        let nets = vec![
            ("h1".to_string(), vec![Point::new(0.0, 5.0), Point::new(10.0, 5.0)]),
            ("v1".to_string(), vec![Point::new(5.0, 0.0), Point::new(5.0, 10.0)]),
            ("far".to_string(), vec![Point::new(50.0, 50.0), Point::new(60.0, 50.0)]),
        ];
        let order = crossing_minimizing_order(&nets);
        assert_eq!(order[0], 2, "non-crossing net should be first");
    }
}
