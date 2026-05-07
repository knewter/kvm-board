use pcb_world::WorldRng;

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
