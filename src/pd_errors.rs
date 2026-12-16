use num_traits::Zero;

/// `PdErrors` using `f32` values.
pub type PdErrorsf32 = PdErrors<f32>;
/// `PdErrors` using `f64` values.
pub type PdErrorsf64 = PdErrors<f64>;

/// P and D errors as calculated by PD-controller.<br><br>
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PdErrors<T> {
    /// P-term error.
    pub p: T,
    /// D-term error.
    pub d: T,
}

impl<T: Zero> Default for PdErrors<T> {
    fn default() -> Self {
        Self::new(T::zero(), T::zero())
    }
}

impl<T: Zero> PdErrors<T> {
    /// Constructor.
    #[allow(clippy::many_single_char_names)]
    pub const fn new(p: T, d: T) -> Self {
        Self { p, d }
    }
}

#[cfg(test)]
mod test_traits {
    use super::*;

    fn is_full<T: Sized + Send + Sync + Unpin + Copy + Clone + Default + PartialEq>() {}

    #[test]
    fn normal_types() {
        is_full::<PdErrorsf32>();
    }
}
