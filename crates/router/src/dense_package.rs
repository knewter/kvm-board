use std::collections::HashMap;

pub type PadTuple = (f64, f64, f64, f64, u8, u8, f64);

#[derive(Debug, Clone, PartialEq)]
pub struct DensePad {
    pub net_name: String,
    pub x: f64,
    pub y: f64,
    pub half_w: f64,
    pub half_h: f64,
    pub layer: u8,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DensePackage {
    pub pads: Vec<DensePad>,
    pub x_min: f64,
    pub y_min: f64,
    pub x_max: f64,
    pub y_max: f64,
    pub median_pitch: f64,
}

impl DensePackage {
    pub fn contains(&self, x: f64, y: f64, margin: f64) -> bool {
        x >= self.x_min - margin
            && x <= self.x_max + margin
            && y >= self.y_min - margin
            && y <= self.y_max + margin
    }

    pub fn bbox(&self) -> (f64, f64, f64, f64) {
        (self.x_min, self.y_min, self.x_max, self.y_max)
    }
}

#[derive(Debug, Clone)]
struct CandidatePad {
    pad: DensePad,
    visited: bool,
}

pub fn extract_dense_packages(pad_positions: &HashMap<String, Vec<PadTuple>>) -> Vec<DensePackage> {
    extract_dense_packages_with_params(pad_positions, 10, 0.85, 0.22)
}

pub fn extract_dense_packages_with_params(
    pad_positions: &HashMap<String, Vec<PadTuple>>,
    min_pads: usize,
    cluster_pitch_mm: f64,
    max_half_extent_mm: f64,
) -> Vec<DensePackage> {
    let mut candidates = Vec::new();
    for (net_name, pads) in pad_positions {
        for &(x, y, hw, hh, layer, _, _) in pads {
            if layer != 0 || !x.is_finite() || !y.is_finite() {
                continue;
            }
            if hw > max_half_extent_mm || hh > max_half_extent_mm || (hw - hh).abs() > 0.06 {
                continue;
            }
            candidates.push(CandidatePad {
                pad: DensePad {
                    net_name: net_name.clone(),
                    x,
                    y,
                    half_w: hw,
                    half_h: hh,
                    layer,
                },
                visited: false,
            });
        }
    }

    let mut packages = Vec::new();
    for i in 0..candidates.len() {
        if candidates[i].visited {
            continue;
        }
        let mut stack = vec![i];
        candidates[i].visited = true;
        let mut cluster = Vec::new();

        while let Some(idx) = stack.pop() {
            let pad = candidates[idx].pad.clone();
            cluster.push(pad.clone());
            for j in 0..candidates.len() {
                if candidates[j].visited {
                    continue;
                }
                let dx = candidates[j].pad.x - pad.x;
                let dy = candidates[j].pad.y - pad.y;
                let dist = (dx * dx + dy * dy).sqrt();
                if dist <= cluster_pitch_mm {
                    candidates[j].visited = true;
                    stack.push(j);
                }
            }
        }

        if cluster.len() < min_pads {
            continue;
        }
        if let Some(package) = build_dense_package(cluster, cluster_pitch_mm) {
            packages.push(package);
        }
    }

    packages.sort_by(|a, b| {
        a.x_min
            .partial_cmp(&b.x_min)
            .unwrap()
            .then_with(|| a.y_min.partial_cmp(&b.y_min).unwrap())
    });
    packages
}

fn build_dense_package(mut pads: Vec<DensePad>, max_median_pitch: f64) -> Option<DensePackage> {
    pads.sort_by(|a, b| {
        a.x.partial_cmp(&b.x)
            .unwrap()
            .then_with(|| a.y.partial_cmp(&b.y).unwrap())
    });
    let mut nearest = Vec::new();
    for (i, pad) in pads.iter().enumerate() {
        let mut best = f64::INFINITY;
        for (j, other) in pads.iter().enumerate() {
            if i == j {
                continue;
            }
            let dx = other.x - pad.x;
            let dy = other.y - pad.y;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 1e-6 {
                best = best.min(dist);
            }
        }
        if best.is_finite() {
            nearest.push(best);
        }
    }
    if nearest.is_empty() {
        return None;
    }
    nearest.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let median_pitch = nearest[nearest.len() / 2];
    if median_pitch > max_median_pitch {
        return None;
    }

    let (mut x_min, mut y_min) = (f64::INFINITY, f64::INFINITY);
    let (mut x_max, mut y_max) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for pad in &pads {
        x_min = x_min.min(pad.x);
        y_min = y_min.min(pad.y);
        x_max = x_max.max(pad.x);
        y_max = y_max.max(pad.y);
    }

    Some(DensePackage {
        pads,
        x_min,
        y_min,
        x_max,
        y_max,
        median_pitch,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn insert_pad(pads: &mut HashMap<String, Vec<PadTuple>>, net: &str, x: f64, y: f64, hw: f64) {
        pads.entry(net.to_string())
            .or_default()
            .push((x, y, hw, hw, 0, 0, 0.0));
    }

    #[test]
    fn detects_dense_bga_like_cluster_without_board_names() {
        let mut pads = HashMap::new();
        for row in 0..4 {
            for col in 0..4 {
                insert_pad(
                    &mut pads,
                    &format!("N{row}_{col}"),
                    10.0 + col as f64 * 0.5,
                    20.0 + row as f64 * 0.5,
                    0.125,
                );
            }
        }
        insert_pad(&mut pads, "FAR_SMALL_PAD", 50.0, 50.0, 0.125);
        insert_pad(&mut pads, "LARGE_PAD", 11.0, 21.0, 0.5);

        let packages = extract_dense_packages(&pads);

        assert_eq!(packages.len(), 1);
        assert_eq!(packages[0].pads.len(), 16);
        assert!(packages[0].contains(10.5, 20.5, 0.1));
        assert!((packages[0].median_pitch - 0.5).abs() < 1e-6);
    }

    #[test]
    fn ignores_sparse_small_pads() {
        let mut pads = HashMap::new();
        for idx in 0..12 {
            insert_pad(&mut pads, &format!("N{idx}"), idx as f64 * 2.0, 0.0, 0.125);
        }

        let packages = extract_dense_packages(&pads);

        assert!(packages.is_empty());
    }

    #[test]
    fn detects_multiple_dense_clusters() {
        let mut pads = HashMap::new();
        for origin in [0.0, 20.0] {
            for row in 0..4 {
                for col in 0..4 {
                    insert_pad(
                        &mut pads,
                        &format!("N{origin}_{row}_{col}"),
                        origin + col as f64 * 0.5,
                        row as f64 * 0.5,
                        0.125,
                    );
                }
            }
        }

        let packages = extract_dense_packages(&pads);

        assert_eq!(packages.len(), 2);
        assert!(packages[0].contains(0.5, 0.5, 0.1));
        assert!(packages[1].contains(20.5, 0.5, 0.1));
    }
}
