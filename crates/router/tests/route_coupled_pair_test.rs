//! Tests for the coupled diff-pair router: `route_coupled_pair_3d`.
//!
//! The coupled router routes a P/N pair as a single coupled-A* state, with
//! P-leader search using a per-edge twin-legality predicate. Where today's
//! offset_twin can fail because P picked a path the twin can't follow,
//! coupled routing rejects those P-paths during A* and either detours P or
//! returns None for the pair.

mod common;
use pcb_router::obstacles::{LayeredObstacles, Obstacle};
use pcb_router::router::{route_coupled_pair_3d, route_one_net_3d, Route3D, Segment3D};

const F_CU: u8 = 0;

fn rect(x_min: f64, y_min: f64, x_max: f64, y_max: f64, net: &str, layer: u8) -> Obstacle {
    Obstacle {
        x_min,
        y_min,
        x_max,
        y_max,
        net: net.to_string(),
        layer,
    }
}

#[test]
fn coupled_pair_unblocked_routes_both_halves() {
    let obstacles = LayeredObstacles::new(vec![]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();

    // P at y=0, N at y=+0.25, gap=0.25.
    let coupled = route_coupled_pair_3d(
        "P",
        "N",
        0.25,
        (0.0, 0.0, F_CU),
        (10.0, 0.0, F_CU),
        (0.0, 0.25, F_CU),
        (10.0, 0.25, F_CU),
        &obstacles,
        &stackup,
        &cm,
        0.20,
        0.05,
    )
    .expect("unblocked pair should route");
    assert_eq!(coupled.p_route.net_name, "P");
    assert_eq!(coupled.n_route.net_name, "N");
    assert!(!coupled.p_route.segments.is_empty());
    assert!(!coupled.n_route.segments.is_empty());
    // N's pads are on +Y side, so the chosen sign should be +1 (CCW perpendicular).
    assert!(
        coupled.twin_sign > 0.0,
        "expected +Y twin sign (N pads on +Y), got {}",
        coupled.twin_sign
    );
}

#[test]
fn coupled_pair_single_side_blocker_picks_other_side() {
    // Block the +Y twin lane along the entire P traversal. P's path on Y=0
    // is itself unobstructed; only the +Y offset is blocked. With a coupled
    // legality predicate, the +Y twin would be rejected, forcing the router
    // to select the -Y twin direction.
    //
    // Expect: N pads are also on -Y so endpoint distance allows -Y selection.
    let obstacles = LayeredObstacles::new(vec![rect(
        0.0, 0.10, 10.0, 0.50, "BLOCK_PLUS_Y", F_CU,
    )]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();

    let coupled = route_coupled_pair_3d(
        "P",
        "N",
        0.25,
        (0.0, 0.0, F_CU),
        (10.0, 0.0, F_CU),
        (0.0, -0.25, F_CU),
        (10.0, -0.25, F_CU),
        &obstacles,
        &stackup,
        &cm,
        0.20,
        0.05,
    )
    .expect("pair should route on the -Y side");
    assert!(
        coupled.twin_sign < 0.0,
        "expected -Y twin sign (only -Y is legal here), got {}",
        coupled.twin_sign
    );
    // Sanity: every N segment must be on -Y side of every P segment.
    for n_seg in &coupled.n_route.segments {
        let n_y = (n_seg.a.1 + n_seg.b.1) * 0.5;
        assert!(
            n_y < 0.0,
            "N segment unexpectedly on +Y: a={:?} b={:?}",
            n_seg.a,
            n_seg.b
        );
    }
}

#[test]
fn coupled_pair_both_sides_blocked_returns_none() {
    // Block BOTH +Y and -Y twin lanes. Neither sign yields a legal twin so
    // coupled routing must return None.
    let obstacles = LayeredObstacles::new(vec![
        rect(0.0, 0.10, 10.0, 0.50, "BLOCK_PLUS_Y", F_CU),
        rect(0.0, -0.50, 10.0, -0.10, "BLOCK_MINUS_Y", F_CU),
    ]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();

    let result = route_coupled_pair_3d(
        "P",
        "N",
        0.25,
        (0.0, 0.0, F_CU),
        (10.0, 0.0, F_CU),
        (0.0, 0.25, F_CU),
        (10.0, 0.25, F_CU),
        &obstacles,
        &stackup,
        &cm,
        0.20,
        0.05,
    );
    assert!(
        result.is_none(),
        "both-sides blocked should fail; got Some(_)"
    );
}

#[test]
fn coupled_pair_gap_zone_blocker_routes_around_or_fails() {
    // An obstacle that occupies the +Y twin zone over the middle of the
    // span. P alone (route_one_net_3d) on Y=0 is unobstructed, but a coupled
    // search must either:
    //   (a) detour P up and over the obstacle so the +Y twin clears it, OR
    //   (b) refuse the pair (None) when no detour is available.
    //
    // Today's offset_twin would fall back to the -Y twin (wrong side; N's
    // pads are at +0.25). Coupled A* must NOT silently produce a wrong-side
    // pair: either we get a +Y route (detour around the blocker) or we
    // return None.
    let obstacles = LayeredObstacles::new(vec![rect(
        4.0, 0.20, 6.0, 0.45, "GAP_ZONE_BLOCKER", F_CU,
    )]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();

    // First confirm P alone routes through the unblocked Y=0 corridor.
    let p_alone = route_one_net_3d(
        "P",
        (0.0, 0.0, F_CU),
        (10.0, 0.0, F_CU),
        &obstacles,
        &stackup,
        &cm,
        0.20,
        0.05,
    );
    assert!(p_alone.is_some(), "P alone should route on Y=0");

    let coupled = route_coupled_pair_3d(
        "P",
        "N",
        0.25,
        (0.0, 0.0, F_CU),
        (10.0, 0.0, F_CU),
        (0.0, 0.25, F_CU),
        (10.0, 0.25, F_CU),
        &obstacles,
        &stackup,
        &cm,
        0.20,
        0.05,
    );

    if let Some(c) = coupled {
        // If the coupled router returned a pair, the chosen sign must put
        // N on the +Y side (matching N's pads) and the N route must NOT
        // intersect the gap-zone blocker.
        assert!(
            c.twin_sign > 0.0,
            "coupled solution exists but twin is on wrong side (sign={})",
            c.twin_sign
        );
        // Verify N's segments don't pass through the blocker box.
        for seg in &c.n_route.segments {
            let mid_x = (seg.a.0 + seg.b.0) * 0.5;
            let mid_y = (seg.a.1 + seg.b.1) * 0.5;
            let in_blocker = mid_x >= 4.0 && mid_x <= 6.0 && mid_y >= 0.20 && mid_y <= 0.45;
            assert!(
                !in_blocker,
                "N segment midpoint ({:.3},{:.3}) lies inside gap-zone blocker",
                mid_x, mid_y
            );
        }
    }
    // A None result is also acceptable: it means the router correctly
    // refused a wrong-side fallback. The current offset_twin code would
    // produce a wrong-side pair here; the new coupled router must not.
}

/// Compile-time guard: a Route3D whose segments live entirely on one layer
/// at a single Y coordinate is what the test fixtures use. If the type
/// shape changes, these tests need updating.
#[test]
fn route3d_compile_smoke() {
    let _ = Route3D {
        net_name: "x".into(),
        segments: vec![Segment3D {
            a: (0.0, 0.0),
            b: (1.0, 0.0),
            layer: F_CU,
        }],
        width: 0.2,
    };
}
