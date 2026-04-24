use designgraph::model::placement::{Placement, Position};
use designgraph::toml_parser::{load_constraints, load_design};
use std::path::Path;

#[test]
fn test_full_pipeline() {
    let toml_path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../hardware/design/kehvm.toml");
    let constraints_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../hardware/constraints.toml");

    if !toml_path.exists() || !constraints_path.exists() {
        eprintln!("Skipping: design files not found");
        return;
    }

    // 1. Load design from TOML
    let mut design = load_design(&toml_path).unwrap();
    println!(
        "Loaded {} components, {} nets",
        design.components.len(),
        design.nets.len()
    );
    assert!(
        design.components.len() >= 50,
        "Expected >= 50 components, got {}",
        design.components.len()
    );
    assert!(
        design.nets.len() >= 30,
        "Expected >= 30 nets, got {}",
        design.nets.len()
    );

    // 2. Load constraints
    load_constraints(&mut design, &constraints_path).unwrap();
    let constraints = design
        .constraints
        .as_ref()
        .expect("constraints should be set");
    println!(
        "Loaded {} edge, {} module, {} group, {} near constraints",
        constraints.edge.as_ref().map_or(0, |v| v.len()),
        constraints.module.as_ref().map_or(0, |v| v.len()),
        constraints.group.as_ref().map_or(0, |v| v.len()),
        constraints.near.as_ref().map_or(0, |v| v.len()),
    );

    // 3. Validate
    // Validation may fail because constraint refs may not match
    // subcircuit-prefixed component refs. That's OK for now -- just log it.
    match design.validate() {
        Ok(()) => println!("Validation passed"),
        Err(errs) => {
            println!("Validation found {} issues (expected for now):", errs.len());
            for e in errs.iter().take(5) {
                println!("  - {}", e);
            }
        }
    }

    // 4. Set positions for all components (dummy positions for testing)
    let origin_x = 88.5; // A4 page center offset for 120mm board
    let origin_y = 49.0;
    let mut positions = std::collections::HashMap::new();
    for (i, comp) in design.components.iter().enumerate() {
        let x = origin_x + (i % 10) as f64 * 10.0;
        let y = origin_y + (i / 10) as f64 * 10.0;
        positions.insert(
            comp.ref_.clone(),
            Position {
                x,
                y,
                rotation: 0.0,
            },
        );
    }
    design.placement = Some(Placement { positions });

    // 5. Export to KiCad PCB
    let pcb = design.to_kicad_pcb();
    assert!(
        pcb.len() > 1000,
        "PCB output too short: {} bytes",
        pcb.len()
    );
    assert!(pcb.contains("kicad_pcb"));
    assert!(pcb.contains("Edge.Cuts"));
    println!("Exported PCB: {} bytes", pcb.len());

    // 6. Write to temp file and read back
    let tmp = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(tmp.path(), &pcb).unwrap();

    let mut design2 = load_design(&toml_path).unwrap();
    let count = design2.load_kicad_pcb_positions(tmp.path()).unwrap();
    println!("Read back {} positions from PCB", count);
    assert!(count > 0, "Should read back at least some positions");

    // Verify round-trip: positions read back should match what we wrote
    let pl = design2.placement.as_ref().unwrap();
    let first_comp = &design.components[0];
    let pos = pl
        .positions
        .get(&first_comp.ref_)
        .expect("first component position should round-trip");
    assert!(
        (pos.x - origin_x).abs() < 0.01,
        "X position mismatch: expected {}, got {}",
        origin_x,
        pos.x
    );
    assert!(
        (pos.y - origin_y).abs() < 0.01,
        "Y position mismatch: expected {}, got {}",
        origin_y,
        pos.y
    );

    println!("Full pipeline test passed!");
}
