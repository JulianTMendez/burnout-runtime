//! CgsNumeric::Random scalar LCG and eight-entry float pipeline.
//! Source: GameShared/GameClasses/Numeric/CgsRandom.{h,cpp}.
#[derive(Debug, Clone)]
pub struct Random {
    seed: u64,
    ring: [u32; 8],
    oldest: usize,
}
impl Random {
    fn bits(draw: u32) -> u32 {
        0x3f800000 | (draw >> 9)
    }
    pub fn new(seed: u64) -> Self {
        let mut r = Self {
            seed,
            ring: [0; 8],
            oldest: 0,
        };
        r.ring[0] = Self::bits(r.uint());
        for i in 1..8 {
            r.ring[i] = Self::bits(r.uint());
        }
        // SetSeed primes slots 0..7, then advances the index once to slot zero.
        r
    }
    pub fn uint(&mut self) -> u32 {
        let draw = (self.seed >> 32) as u32;
        self.seed = self.seed.wrapping_mul(0x5851f42d4c957f2d).wrapping_add(1);
        draw
    }
    pub fn fraction(&mut self) -> f32 {
        let value = f32::from_bits(self.ring[self.oldest]) - 1.;
        self.ring[self.oldest] = Self::bits(self.uint());
        self.oldest = (self.oldest + 1) & 7;
        value
    }
    pub fn float(&mut self, min: f32, max: f32) -> f32 {
        (max - min).mul_add(self.fraction(), min)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn integer_draw_returns_the_old_high_word_and_wraps() {
        let mut r = Random {
            seed: 0xfedcba9876543210,
            ring: [0; 8],
            oldest: 0,
        };
        assert_eq!(r.uint(), 0xfedcba98);
        assert_eq!(
            r.seed,
            0xfedcba9876543210u64
                .wrapping_mul(0x5851f42d4c957f2d)
                .wrapping_add(1)
        );
    }
    #[test]
    fn float_draw_has_eight_slot_delay_and_integer_draws_do_not_move_the_ring() {
        let mut a = Random::new(12345);
        let mut b = a.clone();
        b.uint();
        for _ in 0..8 {
            assert_eq!(a.fraction(), b.fraction());
        }
        assert_ne!(a.fraction(), b.fraction());
    }
}
