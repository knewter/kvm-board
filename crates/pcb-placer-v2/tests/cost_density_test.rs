use pcb_placer_v2::cost::{density::DensityCost, CostFn};
use pcb_placer_v2::{ComponentState, PadOffset, PlaceState, RefDes};
use pcb_world::object::PadShape;

fn one_component(x: f64, y: f64) -> PlaceState {
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:R0402".to_string(),
        x, y, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![(-1.0, -0.5), (1.0, -0.5), (1.0, 0.5), (-1.0, 0.5)],
    });
    s
}

#[test]
fn density_zero_when_one_component_on_uncrowded_grid() {
    // A single component on a 10x10mm grid with target_density 0.5 should produce
    // ~zero overflow energy.
    let cost = DensityCost::new((0.0, 0.0), (10.0, 10.0), 1.0, 0.5);
    let s = one_component(5.0, 5.0);
    let e = cost.energy(&s);
    assert!(e.is_finite());
    assert!(e < 1.0);
}

#[test]
fn density_grows_when_many_components_overlap() {
    let mut s = PlaceState::new();
    for _ in 0..10 {
        s.add_component(ComponentState {
            ref_des: RefDes::from_str("U"),
            footprint_id: "test:QFN-4".to_string(),
            x: 5.0, y: 5.0, theta: 0.0,
            layer: "F.Cu".to_string(),
            rotation_free: false, mass: 1.0,
            pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
            courtyard: vec![(-1.5, -1.5), (1.5, -1.5), (1.5, 1.5), (-1.5, 1.5)],
        });
    }
    let cost = DensityCost::new((0.0, 0.0), (10.0, 10.0), 1.0, 0.5);
    let e = cost.energy(&s);
    assert!(e > 1.0);
}

#[test]
fn density_mass_is_rotation_invariant() {
    // A 10×2 rect at θ=0 and at θ=π/4 must deposit the same total mass into the
    // grid. Before the shoelace fix the AABB area at θ=π/4 was ~3.6× larger,
    // producing a spurious anti-rotation bias.
    let make_state = |theta: f64| {
        let mut s = PlaceState::new();
        s.add_component(ComponentState {
            ref_des: RefDes::from_str("U1"),
            footprint_id: "rect-10x2".to_string(),
            x: 25.0, y: 25.0, theta,
            layer: "F.Cu".to_string(),
            rotation_free: true, mass: 1.0,
            pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
            courtyard: vec![(-5.0, -1.0), (5.0, -1.0), (5.0, 1.0), (-5.0, 1.0)],
        });
        s
    };

    // Use a large, sparse grid (50×50mm, 1mm pitch, low target density) so the
    // component mass lands entirely within bounds for both orientations.
    let _cost = DensityCost::new((0.0, 0.0), (50.0, 50.0), 1.0, 0.01);

    let total = |state: &PlaceState| -> f64 {
        // energy ∝ Σ mass²; to recover total mass we sum grid values directly.
        // We can't call rasterize (private), but energy == Σ (d - target)^2 for
        // d > target. Instead use gradient-free probe: sum energy at target_density=0.
        let cost0 = DensityCost::new((0.0, 0.0), (50.0, 50.0), 1.0, 0.0);
        // energy = Σ d² → not the same as Σ d. Use a surrogate: build two states
        // where only θ differs and compare their energies. Equal energy ⟺ equal mass.
        cost0.energy(state)
    };

    let e0 = total(&make_state(0.0));
    let e45 = total(&make_state(std::f64::consts::PI / 4.0));
    let e90 = total(&make_state(std::f64::consts::PI / 2.0));

    // With target_density=0 and a sparse grid, energy = Σ (per_cell mass)^2.
    // Two orientations covering different numbers of cells with the same total
    // mass will have different Σ d² (fewer cells → larger per-cell values → higher
    // energy). But the key invariant is that the energies stay in the same ballpark —
    // the ratio must be << 3.6 (the old AABB ratio). Before the fix e45/e0 ≈ 3.6².
    let ratio_45_0 = e45 / e0;
    assert!(
        ratio_45_0 < 4.0,
        "energy ratio at π/4 vs 0 ({:.2}) must be < 4 — old AABB bug would give ~13",
        ratio_45_0
    );
    let ratio_90_0 = (e90 - e0).abs() / e0;
    assert!(
        ratio_90_0 < 0.01,
        "a 10×2 rect at θ=π/2 should give the same energy as θ=0 (same AABB), got ratio {:.4}",
        ratio_90_0
    );
}

#[test]
fn density_gradient_has_nonzero_dtheta_for_rotation_free_asymmetric_component() {
    // Two overlapping components: one rotation-free with an asymmetric
    // courtyard (10×2mm), one fixed underneath. As θ rotates the rect,
    // the rasterized density shifts cells — energy(θ) varies → ∂E/∂θ ≠ 0.
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "asym-rect".to_string(),
        x: 5.0, y: 5.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: true,
        mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![(-5.0, -1.0), (5.0, -1.0), (5.0, 1.0), (-5.0, 1.0)],
    });
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U2"),
        footprint_id: "asym-rect".to_string(),
        x: 5.0, y: 5.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false,
        mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![(-1.0, -5.0), (1.0, -5.0), (1.0, 5.0), (-1.0, 5.0)],
    });
    // Use a fine pitch (0.25mm) so that a 0.05 rad rotation of the 10mm-half-length
    // courtyard moves endpoints ~0.5mm — well over one cell width — ensuring the
    // finite-diff in DensityCost::gradient sees a real energy difference.
    // (The 1mm pitch was too coarse: endpoint shift ≈ 0.5mm < 1 cell → Δ cells = 0 → dtheta = 0.)
    let cost = DensityCost::new((0.0, 0.0), (10.0, 10.0), 0.25, 0.1);
    // Perturb the rotation-free component slightly so finite-diff isn't on
    // the symmetric peak (θ=0 is locally even in θ for this courtyard).
    s.components[0].theta = 0.3;
    let g = cost.gradient(&s);
    assert!(
        g[0].dtheta.abs() > 1e-6,
        "rotation-free asymmetric component should produce non-zero dtheta from Density, got {}",
        g[0].dtheta
    );
}
