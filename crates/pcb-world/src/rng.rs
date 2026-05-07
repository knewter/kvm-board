use rand::{RngCore, SeedableRng};
use rand_chacha::ChaCha8Rng;

pub struct WorldRng {
    inner: ChaCha8Rng,
    seed: u64,
    log: Vec<u64>,
}

impl WorldRng {
    pub fn seeded(seed: u64) -> Self {
        Self {
            inner: ChaCha8Rng::seed_from_u64(seed),
            seed,
            log: Vec::new(),
        }
    }

    pub fn next_u64(&mut self) -> u64 {
        let v = self.inner.next_u64();
        self.log.push(v);
        v
    }

    pub fn draws_so_far(&self) -> &[u64] {
        &self.log
    }

    pub fn seed(&self) -> u64 {
        self.seed
    }

    /// Replay-only helper: advances a fresh seeded RNG to position `index`
    /// and returns that draw. Used by tests + determinism CI.
    pub fn draw_at(&self, index: usize) -> u64 {
        let mut tmp = ChaCha8Rng::seed_from_u64(self.seed);
        let mut out = 0u64;
        for _ in 0..=index {
            out = tmp.next_u64();
        }
        out
    }
}
