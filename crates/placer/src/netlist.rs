use crate::types::Netlist;

/// Dense arrays for gradient computation, built from the sparse Netlist.
/// All offsets are in µm (converted from mm in the Netlist).
#[derive(Debug, Clone)]
pub struct PinArrays {
    pub num_nets: usize,
    pub max_pins: usize,
    /// pin_comp_idx[net][pin] — component index for each pin slot
    pub pin_comp_idx: Vec<Vec<usize>>,
    /// pin_offset_x[net][pin] — x offset from component center in µm
    pub pin_offset_x: Vec<Vec<f64>>,
    /// pin_offset_y[net][pin] — y offset from component center in µm
    pub pin_offset_y: Vec<Vec<f64>>,
    /// pin_mask[net][pin] — true if this slot contains a real pin
    pub pin_mask: Vec<Vec<bool>>,
    /// net_weights[net] — importance weight for each net
    pub net_weights: Vec<f64>,
}

impl PinArrays {
    /// Build dense pin arrays from a sparse Netlist.
    ///
    /// `net_weights`: optional per-net weights. If None, all nets get weight 1.0.
    /// `rotation_hints`: optional comp_idx → degrees rotation. When given,
    /// each pin's offset is rotated by the owning component's rotation
    /// before storage so the placer's HPWL gradient sees pin world
    /// positions consistent with the rotation that will be applied
    /// post-placement. Closes the placement↔routing feedback loop.
    /// Offsets are converted from mm (Netlist) to µm (optimizer) by
    /// multiplying by 1000.
    pub fn build(netlist: &Netlist, net_weights: Option<&[f64]>) -> Self {
        Self::build_with_rotations(netlist, net_weights, None)
    }

    pub fn build_with_rotations(
        netlist: &Netlist,
        net_weights: Option<&[f64]>,
        rotation_hints: Option<&std::collections::HashMap<usize, f64>>,
    ) -> Self {
        let num_nets = netlist.nets.len();
        let max_pins = netlist.nets.iter().map(|n| n.pins.len()).max().unwrap_or(0);

        let mut pin_comp_idx = Vec::with_capacity(num_nets);
        let mut pin_offset_x = Vec::with_capacity(num_nets);
        let mut pin_offset_y = Vec::with_capacity(num_nets);
        let mut pin_mask = Vec::with_capacity(num_nets);

        for net in &netlist.nets {
            let mut comp_row = vec![0usize; max_pins];
            let mut ox_row = vec![0.0f64; max_pins];
            let mut oy_row = vec![0.0f64; max_pins];
            let mut mask_row = vec![false; max_pins];

            for (j, pin) in net.pins.iter().enumerate() {
                comp_row[j] = pin.comp_idx;
                let rot_deg = rotation_hints
                    .and_then(|m| m.get(&pin.comp_idx).copied())
                    .unwrap_or(0.0);
                let (rx, ry) = rotate_offset_mm(pin.offset_x, pin.offset_y, rot_deg);
                ox_row[j] = rx * 1000.0; // mm → µm
                oy_row[j] = ry * 1000.0;
                mask_row[j] = true;
            }

            pin_comp_idx.push(comp_row);
            pin_offset_x.push(ox_row);
            pin_offset_y.push(oy_row);
            pin_mask.push(mask_row);
        }

        let weights = match net_weights {
            Some(w) => w.to_vec(),
            None => vec![1.0; num_nets],
        };

        PinArrays {
            num_nets,
            max_pins,
            pin_comp_idx,
            pin_offset_x,
            pin_offset_y,
            pin_mask,
            net_weights: weights,
        }
    }
}

/// Rotate an (x, y) offset by `degrees` around (0, 0).
fn rotate_offset_mm(x: f64, y: f64, degrees: f64) -> (f64, f64) {
    if degrees.abs() < 1e-9 {
        return (x, y);
    }
    let r = degrees.to_radians();
    let c = r.cos();
    let s = r.sin();
    (x * c - y * s, x * s + y * c)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{NetPins, Netlist, PinInfo};

    #[test]
    fn test_pin_arrays_basic() {
        let netlist = Netlist {
            nets: vec![
                NetPins {
                    name: "N1".into(),
                    pins: vec![
                        PinInfo {
                            comp_idx: 0,
                            offset_x: 1.0,
                            offset_y: 2.0,
                        },
                        PinInfo {
                            comp_idx: 1,
                            offset_x: -0.5,
                            offset_y: 0.3,
                        },
                    ],
                },
                NetPins {
                    name: "N2".into(),
                    pins: vec![PinInfo {
                        comp_idx: 2,
                        offset_x: 0.0,
                        offset_y: 0.0,
                    }],
                },
            ],
        };

        let arrays = PinArrays::build(&netlist, None);
        assert_eq!(arrays.num_nets, 2);
        assert_eq!(arrays.max_pins, 2);

        // Net 0, pin 0: offset_x = 1.0 mm → 1000 µm
        assert!((arrays.pin_offset_x[0][0] - 1000.0).abs() < 1e-9);
        assert!((arrays.pin_offset_y[0][0] - 2000.0).abs() < 1e-9);
        assert_eq!(arrays.pin_comp_idx[0][0], 0);
        assert!(arrays.pin_mask[0][0]);

        // Net 1 only has 1 pin; slot 1 should be masked out
        assert!(arrays.pin_mask[1][0]);
        assert!(!arrays.pin_mask[1][1]);

        // Default weights
        assert!((arrays.net_weights[0] - 1.0).abs() < 1e-9);
    }

    #[test]
    fn test_pin_arrays_custom_weights() {
        let netlist = Netlist {
            nets: vec![
                NetPins {
                    name: "A".into(),
                    pins: vec![],
                },
                NetPins {
                    name: "B".into(),
                    pins: vec![],
                },
            ],
        };
        let w = [2.0, 0.5];
        let arrays = PinArrays::build(&netlist, Some(&w));
        assert!((arrays.net_weights[0] - 2.0).abs() < 1e-9);
        assert!((arrays.net_weights[1] - 0.5).abs() < 1e-9);
    }
}
