use num_traits::Zero;

/// `PidError` using `f32` values.
pub type PErrorsf32 = PErrors<f32>;
/// `PidError` using `f64` values.
pub type PErrorsf64 = PErrors<f64>;

/// P error as calculated by P-controller.<br><br>
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PErrors<T> {
    /// P-term error.
    pub p: T,
}

impl<T: Zero> Default for PErrors<T> {
    fn default() -> Self {
        Self::new(T::zero())
    }
}

impl<T: Zero> PErrors<T> {
    /// Constructor.
    #[allow(clippy::many_single_char_names)]
    pub const fn new(p: T) -> Self {
        Self { p }
    }
}

#[cfg(test)]
mod test_traits {
    use super::*;

    fn is_full<T: Sized + Send + Sync + Unpin + Copy + Clone + Default + PartialEq>() {}

    #[test]
    fn normal_types() {
        is_full::<PErrorsf32>();
    }
}
