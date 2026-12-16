use num_traits::Zero;

/// `PidErrors` using `f32` values.
pub type PidErrorsf32 = PidErrors<f32>;
/// `PidErrors` using `f64` values.
pub type PidErrorsf64 = PidErrors<f64>;

/// P, I, and D errors as calculated by PID controller.<br><br>
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PidErrors<T> {
    /// P-term error.
    pub p: T,
    /// I-term error.
    pub i: T,
    /// D-term error.
    pub d: T,
}

impl<T: Zero> Default for PidErrors<T> {
    fn default() -> Self {
        Self::new(T::zero(), T::zero(), T::zero())
    }
}

impl<T: Zero> PidErrors<T> {
    /// Constructor.
    #[allow(clippy::many_single_char_names)]
    pub const fn new(p: T, i: T, d: T) -> Self {
        Self { p, i, d }
    }
}

#[cfg(test)]
mod test_traits {
    use super::*;

    fn is_full<T: Sized + Send + Sync + Unpin + Copy + Clone + Default + PartialEq>() {}

    #[test]
    fn normal_types() {
        is_full::<PidErrorsf32>();
    }
}
