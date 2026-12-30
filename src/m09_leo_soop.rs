//! M09: Passive LEO-SoOP (Starlink NR NTN SSB + Doppler) with GLRT Urban Multipath SBL Rejection
//! Sources: arXiv:2607.00967 (Starlink NR NTN <10 m) & arXiv:2610.07871 (GLRT off-grid SBL 88.5% RMSE drop)

use crate::math::Vec2;

#[derive(Clone, Debug)]
pub struct LeoSoopFix {
    pub pos_2d: Vec2,
    pub doppler_residual_hz: f64,
    pub multipath_glrt_stat: f64,
    pub visible_sats: u8,
}

#[derive(Clone, Debug)]
pub struct LeoSoopFilter {
    pub glrt_multipath_thresh: f64,
    pub base_sigma_m: f64,
}

impl LeoSoopFilter {
    pub fn new() -> Self {
        Self {
            glrt_multipath_thresh: 9.5,
            base_sigma_m: 8.5,
        }
    }

    /// Evaluate LEO-SoOP fix using GLRT multipath ratio and satellite geometry count.
    /// Returns (accepted, confidence_gamma, effective_sigma_m).
    pub fn assess_fix(&self, fix: &LeoSoopFix) -> (bool, f64, f64) {
        if fix.visible_sats < 2 {
            return (false, 0.1, 100.0);
        }
        // High GLRT multipath statistic indicates non-LOS urban reflection -> downweight via SBL gate
        let multipath_penalty = (fix.multipath_glrt_stat / self.glrt_multipath_thresh).tanh();
        let doppler_penalty = (fix.doppler_residual_hz.abs() / 15.0).tanh();
        let sat_bonus = ((fix.visible_sats as f64) / 6.0).min(1.0);
        let gamma = (0.85 * sat_bonus - 0.50 * multipath_penalty - 0.20 * doppler_penalty)
            .clamp(0.10, 0.85);
        let accepted = fix.multipath_glrt_stat <= self.glrt_multipath_thresh * 1.5;
        let eff_sigma = self.base_sigma_m / gamma;
        (accepted, gamma, eff_sigma)
    }
}

impl Default for LeoSoopFilter {
    fn default() -> Self {
        Self::new()
    }
}
