use num_traits::Zero;

use crate::GainOne;

/// `PidskGains` using `f32` values.
pub type PidskGainsf32 = PidskGains<f32>;
/// `PidskGains` using `f64` values.
pub type PidskGainsf64 = PidskGains<f64>;

/// Gains for PIDSK controller.
/// Includes classical PID (`kp`, `ki`, and `kd`) gains and also<br>
/// setpoint gain (`ks` - classical feed forward) and<br>
/// setpoint derivative gain (`kk`. kick - called feedforward by Betaflight).<br>
///
/// Uses "independent PID" notation, where the gains are denoted as kp, ki, kd etc.<br>
/// (In the "dependent PID" notation `kc`, `tau_i`, and `tau_d` parameters are used, where `kp = kc`, `ki = kc/tau_i`, `kd = kc*tau_d`).
///
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PidskGains<T> {
    /// proportional gain.
    pub kp: T,
    /// integral gain.
    pub ki: T,
    /// derivative gain.
    pub kd: T,
    /// setpoint gain.
    pub ks: T,
    /// setpoint derivative gain ('kick').
    pub kk: T,
}

impl<T> Default for PidskGains<T>
where
    T: Zero + GainOne,
{
    fn default() -> Self {
        Self::new()
    }
}

impl<T> PidskGains<T> {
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
            ks: T::zero(),
            kk: T::zero(),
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

    /// Set the `ks` of a newly constructed `PidskGains`.
    #[must_use]
    pub fn with_ks(mut self, ks: T) -> Self {
        self.ks = ks;
        self
    }

    /// Set the `kk` of a newly constructed `PidskGains`.
    #[must_use]
    pub fn with_kk(mut self, kk: T) -> Self {
        self.kk = kk;
        self
    }
}

#[cfg(test)]
mod test_traits {
    use super::*;

    fn is_full<T: Sized + Send + Sync + Unpin + Copy + Clone + Default + PartialEq>() {}

    #[test]
    fn normal_types() {
        is_full::<PidskGainsf32>();
    }
}
