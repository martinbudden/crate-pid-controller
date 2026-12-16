use crate::GainOne;

/// `PGains` using `f32` values.
pub type PGainsf32 = PGains<f32>;
/// `PGains` using `f64` values.
pub type PGainsf64 = PGains<f64>;

/// Gains for a pure P-controller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PGains<T> {
    /// proportional gain.
    pub kp: T,
}

impl<T> Default for PGains<T>
where
    T: GainOne,
{
    fn default() -> Self {
        Self::new()
    }
}

impl<T> PGains<T> {
    /// Constructor.
    #[must_use]
    pub fn new() -> Self
    where
        T: GainOne,
    {
        Self { kp: T::gain_one() }
    }

    /// Set the `kp` of a newly constructed `PGains`.
    #[must_use]
    pub fn with_kp(mut self, kp: T) -> Self {
        self.kp = kp;
        self
    }
}

#[cfg(test)]
mod test_traits {
    use super::*;

    fn is_full<T: Sized + Send + Sync + Unpin + Copy + Clone + Default + PartialEq>() {}

    #[test]
    fn normal_types() {
        is_full::<PGainsf32>();
    }
}
