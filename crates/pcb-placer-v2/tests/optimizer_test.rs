use pcb_placer_v2::cost::hpwl::HpwlCost;
use pcb_placer_v2::{
    ComponentState, NesterovOptimizer, NetId, OptimizerReport, PadOffset, PinRef, PlaceState,
    RefDes,
};
use pcb_world::object::PadShape;

#[test]
fn optimizer_pulls_two_connected_components_together() {
    let mut s = PlaceState::new();
    let mk = |refdes: &str, x: f64, rotation_free: bool| ComponentState {
        ref_des: RefDes::from_str(refdes),
        footprint_id: "test:R0402".to_string(),
        x, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    };
    s.add_component(mk("R1", -5.0, false));
    s.add_component(mk("R2", 5.0, false));
    s.add_net(
        NetId::from_str("/N"),
        vec![
            PinRef { component_idx: 0, pad_idx: 0 },
            PinRef { component_idx: 1, pad_idx: 0 },
        ],
    );

    let opt = NesterovOptimizer::new(0.05, 0.9, 200);
    let cost = HpwlCost::new(4.0);
    let _report = opt.run(&mut s, &cost);

    let separation = (s.components[0].x - s.components[1].x).abs();
    assert!(separation < 1.0, "expected components to converge, got separation {}", separation);
}

#[test]
fn optimizer_is_deterministic_for_same_initial_state() {
    let make_state = || {
        let mut s = PlaceState::new();
        s.add_component(ComponentState {
            ref_des: RefDes::from_str("R1"),
            footprint_id: "test:R0402".to_string(),
            x: -5.0, y: 0.0, theta: 0.0,
            layer: "F.Cu".to_string(),
            rotation_free: false, mass: 1.0,
            pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
            courtyard: vec![],
        });
        s.add_component(ComponentState {
            ref_des: RefDes::from_str("R2"),
            footprint_id: "test:R0402".to_string(),
            x: 5.0, y: 0.0, theta: 0.0,
            layer: "F.Cu".to_string(),
            rotation_free: false, mass: 1.0,
            pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
            courtyard: vec![],
        });
        s.add_net(
            NetId::from_str("/N"),
            vec![
                PinRef { component_idx: 0, pad_idx: 0 },
                PinRef { component_idx: 1, pad_idx: 0 },
            ],
        );
        s
    };
    let mut s_a = make_state();
    let mut s_b = make_state();
    let cost = HpwlCost::new(4.0);
    NesterovOptimizer::new(0.05, 0.9, 50).run(&mut s_a, &cost);
    NesterovOptimizer::new(0.05, 0.9, 50).run(&mut s_b, &cost);
    assert_eq!(s_a, s_b);
}

#[test]
fn report_includes_actual_iters_run() {
    // Existing optimizer always sets `iters = max_iters`. After Task 1,
    // it should report the actual loop count — which equals max_iters
    // when no early-exit triggers but is queryable separately.
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("R1"),
        footprint_id: "test:R0402".to_string(),
        x: 0.0, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    });
    // 1-component, no nets → gradient is zero, optimizer just spins.
    let cost = HpwlCost::new(4.0);
    let report: OptimizerReport = NesterovOptimizer::new(0.05, 0.9, 17).run(&mut s, &cost);
    assert_eq!(report.iters, 17, "expected exact iter count; got {}", report.iters);
}

#[test]
fn bb_step_diverges_from_fixed_lr_after_warmup() {
    // Two identical initial states. One runs fixed-LR, one runs BB.
    // After 10 iters (5 warmup + 5 BB), the BB run's final position
    // should differ from the fixed-LR position (BB picked a different α).
    let make = || {
        let mut s = PlaceState::new();
        s.add_component(ComponentState {
            ref_des: RefDes::from_str("R1"),
            footprint_id: "test:R0402".to_string(),
            x: -5.0, y: 0.0, theta: 0.0,
            layer: "F.Cu".to_string(),
            rotation_free: false, mass: 1.0,
            pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
            courtyard: vec![],
        });
        s.add_component(ComponentState {
            ref_des: RefDes::from_str("R2"),
            footprint_id: "test:R0402".to_string(),
            x: 5.0, y: 0.0, theta: 0.0,
            layer: "F.Cu".to_string(),
            rotation_free: false, mass: 1.0,
            pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
            courtyard: vec![],
        });
        s.add_net(
            NetId::from_str("/N"),
            vec![
                PinRef { component_idx: 0, pad_idx: 0 },
                PinRef { component_idx: 1, pad_idx: 0 },
            ],
        );
        s
    };
    let cost = HpwlCost::new(4.0);
    let mut s_fixed = make();
    let mut s_bb = make();
    NesterovOptimizer::new(0.05, 0.9, 10).run(&mut s_fixed, &cost);
    NesterovOptimizer::adaptive_bb(0.05, 0.9, 10).run(&mut s_bb, &cost);
    let dx = (s_fixed.components[0].x - s_bb.components[0].x).abs();
    assert!(
        dx > 1e-6,
        "BB and fixed-LR should produce different trajectories after warmup; dx={}",
        dx
    );
}

use std::sync::Mutex;

#[test]
fn overflow_early_stop_terminates_when_probe_drops_below_threshold() {
    // Probe returns a sequence that drops below `overflow_terminate=0.10`
    // at iteration 4. Optimizer should exit at iter 4 (report.iters == 4,
    // early_stopped == true) instead of completing all 100.
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("R1"),
        footprint_id: "test".to_string(),
        x: 0.0, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    });
    let cost = HpwlCost::new(4.0);
    let counter = std::sync::Arc::new(Mutex::new(0u32));
    let counter_ref = counter.clone();
    let opt = NesterovOptimizer::new(0.05, 0.9, 100).with_overflow_probe(
        move |_s: &PlaceState| {
            let mut c = counter_ref.lock().unwrap();
            *c += 1;
            // Sequence: 1.0, 0.5, 0.2, 0.05 — drops below 0.10 at call #4.
            match *c {
                1 => 1.0,
                2 => 0.5,
                3 => 0.2,
                _ => 0.05,
            }
        },
    );
    let report = opt.run(&mut s, &cost);
    assert!(report.early_stopped, "expected early_stopped=true; got false");
    assert!(report.iters <= 4, "expected early exit at ≤4 iters; got {}", report.iters);
}

#[test]
fn overflow_plateau_stop_triggers_after_window() {
    // Probe returns a flat value (no improvement). After
    // plateau_window=10 consecutive non-improvements (override the
    // default 50 via the struct), optimizer should stop.
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("R1"),
        footprint_id: "test".to_string(),
        x: 0.0, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    });
    let cost = HpwlCost::new(4.0);
    let mut opt = NesterovOptimizer::new(0.05, 0.9, 200).with_overflow_probe(
        |_s: &PlaceState| 0.5_f64,  // constant — never improves
    );
    opt.plateau_window = 10;
    opt.overflow_terminate = 0.0;  // disable threshold path
    let report = opt.run(&mut s, &cost);
    assert!(report.early_stopped);
    assert!(report.iters <= 12, "expected plateau exit at ≤12 iters; got {}", report.iters);
}
