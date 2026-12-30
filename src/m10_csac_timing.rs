//! M10: CSAC (Chip-Scale Atomic Clock) + Quartz Hybrid Holdover Timing Model
//! Specs: CSAC (<150 mW, sigma_y(1s) ~ 3e-10, 2-4 h holdover to 1 us) vs OCXO vs TCXO.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OscillatorClass {
    Tcxo,
    Ocxo,
    CsacHybrid,
}

#[derive(Clone, Debug)]
pub struct HoldoverClock {
    pub class: OscillatorClass,
    pub holdover_elapsed_s: f64,
    pub disciplined: bool,
}

impl HoldoverClock {
    pub fn new(class: OscillatorClass) -> Self {
        Self {
            class,
            holdover_elapsed_s: 0.0,
            disciplined: true,
        }
    }

    pub fn enter_holdover(&mut self) {
        self.disciplined = false;
    }

    pub fn discipline_1pps(&mut self) {
        self.disciplined = true;
        self.holdover_elapsed_s = 0.0;
    }

    pub fn advance(&mut self, dt_s: f64) {
        if !self.disciplined {
            self.holdover_elapsed_s += dt_s.max(0.0);
        }
    }

    /// Expected 1-sigma timing drift (seconds) after holdover_elapsed_s without GNSS 1PPS.
    pub fn timing_drift_s(&self) -> f64 {
        if self.disciplined {
            return 25e-9; // ~25 ns 1PPS lock
        }
        let t = self.holdover_elapsed_s;
        match self.class {
            // TCXO: ~5e-7 fractional frequency offset -> exceeds 1 us in ~2 s
            OscillatorClass::Tcxo => 5e-7 * t + 1e-10 * t * t,
            // OCXO: ~5e-10 fractional frequency offset -> ~1 us in ~30-45 min
            OscillatorClass::Ocxo => 5e-10 * t + 5e-14 * t * t,
            // CSAC + low-noise quartz hybrid: ~1e-10 effective drift -> ~1 us over ~2.8 h
            OscillatorClass::CsacHybrid => 9e-11 * t + 1e-16 * t * t,
        }
    }

    /// Equivalent RF pseudorange error (c * dt) in meters.
    pub fn rf_range_error_m(&self) -> f64 {
        self.timing_drift_s() * 299_792_458.0
    }

    /// Equivalent acoustic TDOA range error (343 m/s * dt) in meters.
    pub fn acoustic_range_error_m(&self) -> f64 {
        self.timing_drift_s() * 343.0
    }
}
