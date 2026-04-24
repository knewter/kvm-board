use std::path::Path;

use pyo3::exceptions::{PyIOError, PyValueError};
use pyo3::prelude::*;

use crate::model::placement::{Placement, Position};
use crate::toml_parser;

/// Python wrapper around the Rust `DesignGraph`.
#[pyclass(name = "DesignGraph")]
pub struct PyDesignGraph {
    inner: crate::model::DesignGraph,
}

#[pymethods]
impl PyDesignGraph {
    /// Load a board design from a TOML file.
    #[staticmethod]
    fn from_toml(path: &str) -> PyResult<Self> {
        let dg = toml_parser::load_design(Path::new(path))
            .map_err(|e| PyIOError::new_err(format!("{e}")))?;
        Ok(PyDesignGraph { inner: dg })
    }

    /// Load constraints from a TOML file and attach them to this design.
    fn load_constraints(&mut self, path: &str) -> PyResult<()> {
        toml_parser::load_constraints(&mut self.inner, Path::new(path))
            .map_err(|e| PyIOError::new_err(format!("{e}")))
    }

    /// Validate the design graph. Raises `ValueError` on validation failures.
    fn validate(&self) -> PyResult<()> {
        self.inner.validate().map_err(|errors| {
            let msgs: Vec<String> = errors.iter().map(|e| e.to_string()).collect();
            PyValueError::new_err(msgs.join("\n"))
        })
    }

    /// Return the number of components.
    fn component_count(&self) -> usize {
        self.inner.components.len()
    }

    /// Return the number of nets.
    fn net_count(&self) -> usize {
        self.inner.nets.len()
    }

    /// Return a list of all component reference designators.
    fn component_refs(&self) -> Vec<String> {
        self.inner
            .components
            .iter()
            .map(|c| c.ref_.clone())
            .collect()
    }

    /// Return a list of all net names.
    fn net_names(&self) -> Vec<String> {
        self.inner.nets.iter().map(|n| n.name.clone()).collect()
    }

    /// Set the position (x, y, rotation) for a component by reference.
    fn set_position(&mut self, ref_: &str, x: f64, y: f64, rotation: f64) -> PyResult<()> {
        // Verify the ref exists
        if !self.inner.components.iter().any(|c| c.ref_ == ref_) {
            return Err(PyValueError::new_err(format!(
                "unknown component ref: {ref_}"
            )));
        }

        if self.inner.placement.is_none() {
            self.inner.placement = Some(Placement {
                positions: std::collections::HashMap::new(),
            });
        }

        self.inner
            .placement
            .as_mut()
            .unwrap()
            .positions
            .insert(ref_.to_string(), Position { x, y, rotation });

        Ok(())
    }

    /// Get the position (x, y, rotation) of a component, or None if not placed.
    fn get_position(&self, ref_: &str) -> Option<(f64, f64, f64)> {
        self.inner
            .placement
            .as_ref()
            .and_then(|pl| pl.positions.get(ref_))
            .map(|pos| (pos.x, pos.y, pos.rotation))
    }

    /// Export the design to a KiCad PCB file.
    fn to_kicad_pcb(&self, path: &str) -> PyResult<()> {
        let pcb = self.inner.to_kicad_pcb();
        std::fs::write(path, pcb).map_err(|e| PyIOError::new_err(format!("{e}")))
    }

    /// Load component positions from an existing `.kicad_pcb` file.
    /// Returns the number of positions read back.
    fn load_kicad_pcb_positions(&mut self, path: &str) -> PyResult<usize> {
        self.inner
            .load_kicad_pcb_positions(Path::new(path))
            .map_err(|e| PyIOError::new_err(format!("{e}")))
    }

    /// Return the board name.
    fn board_name(&self) -> String {
        self.inner.board.name.clone()
    }

    /// Return board dimensions as (width, height).
    fn board_dimensions(&self) -> (f64, f64) {
        (self.inner.board.width, self.inner.board.height)
    }
}

/// The designgraph Python module.
#[pymodule]
fn designgraph(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<PyDesignGraph>()?;
    Ok(())
}
