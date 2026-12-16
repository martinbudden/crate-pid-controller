use crate::GainOne;
use num_traits::Zero;

/// `PidskGains` using `f32` values.
pub type PidGainsf32 = PidGains<f32>;
/// `PidskGains` using `f64` values.
pub type PidGainsf64 = PidGains<f64>;

/// Gains for PID controller.
///
/// Uses "independent PID" notation, where the gains are denoted as kp, ki, kd etc.<br>
/// (In the "dependent PID" notation `kc`, `tau_i`, and `tau_d` parameters are used, where `kp = kc`, `ki = kc/tau_i`, `kd = kc*tau_d`).
///
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PidGains<T> {
    /// proportional gain.
    pub kp: T,
    /// integral gain.
    pub ki: T,
    /// derivative gain.
    pub kd: T,
}

impl<T> Default for PidGains<T>
where
    T: Zero + GainOne,
{
    fn default() -> Self {
        Self::new()
    }
}

impl<T> PidGains<T> {
    /// Constructor.
    #[must_use]
    pub fn new() -> Self
    where
        T: Zero + GainOne,
    {
        Self {
            kp: T::gain_one(),
            ki: T::zero(),
            kd: T::zero(),
        }
    }

    /// Set the `kp` of a newly constructed `PidskGains`.
    #[must_use]
    pub fn with_kp(mut self, kp: T) -> Self {
        self.kp = kp;
        self
    }

    /// Set the `ki` of a newly constructed `PidskGains`.
    #[must_use]
    pub fn with_ki(mut self, ki: T) -> Self {
        self.ki = ki;
        self
    }

    /// Set the `kd` of a newly constructed `PidskGains`.
    #[must_use]
    pub fn with_kd(mut self, kd: T) -> Self {
        self.kd = kd;
        self
    }
}

#[cfg(test)]
mod test_traits {
    use super::*;

    fn is_full<T: Sized + Send + Sync + Unpin + Copy + Clone + Default + PartialEq>() {}

    #[test]
    fn normal_types() {
        is_full::<PidGainsf32>();
    }
}
