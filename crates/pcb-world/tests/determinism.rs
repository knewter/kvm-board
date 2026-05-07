use pcb_world::{
    CommitState, NetId, Owner, SpatialWorld, Stage, WorldObject, WorldRng,
};

#[test]
fn rng_is_deterministic_for_same_seed() {
    let mut a = WorldRng::seeded(42);
    let mut b = WorldRng::seeded(42);
    let av: Vec<u64> = (0..32).map(|_| a.next_u64()).collect();
    let bv: Vec<u64> = (0..32).map(|_| b.next_u64()).collect();
    assert_eq!(av, bv);
}

#[test]
fn rng_diverges_for_different_seeds() {
    let mut a = WorldRng::seeded(42);
    let mut b = WorldRng::seeded(43);
    let av: Vec<u64> = (0..32).map(|_| a.next_u64()).collect();
    let bv: Vec<u64> = (0..32).map(|_| b.next_u64()).collect();
    assert_ne!(av, bv);
}

#[test]
fn rng_log_replays() {
    let mut a = WorldRng::seeded(42);
    for _ in 0..10 {
        let _ = a.next_u64();
    }
    let log = a.draws_so_far();
    assert_eq!(log.len(), 10);

    let replay = WorldRng::seeded(42);
    let replayed: Vec<u64> = (0..10).map(|i| replay.draw_at(i)).collect();
    assert_eq!(log, replayed);
}

fn build_world(seed: u64) -> SpatialWorld {
    let mut world = SpatialWorld::new();
    let mut rng = WorldRng::seeded(seed);
    for i in 0..50 {
        let r = rng.next_u64();
        world.insert(
            WorldObject::Via {
                net: NetId::from_str(&format!("N{i}")),
                span: ("F.Cu".to_string(), "B.Cu".to_string()),
                pos: ((r % 100) as f64, ((r >> 8) % 100) as f64),
                padstack_id: "v0.45".to_string(),
                drilled_pad: None,
            },
            Owner::Stage(Stage::DetailedRoute),
            Stage::DetailedRoute,
            CommitState::Committed,
        );
    }
    world.init_gcell_grid(10, 10, 1, 1.0, (0.0, 0.0));
    world
}

#[test]
fn world_is_byte_identical_across_runs() {
    let a = serde_json::to_vec(&build_world(42)).unwrap();
    let b = serde_json::to_vec(&build_world(42)).unwrap();
    assert_eq!(a, b);
}

#[test]
fn world_diverges_for_different_seed() {
    let a = serde_json::to_vec(&build_world(42)).unwrap();
    let b = serde_json::to_vec(&build_world(43)).unwrap();
    assert_ne!(a, b);
}
