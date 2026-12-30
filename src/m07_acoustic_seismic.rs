//! M07: Acoustic MEMS TDOA Multilateration + Onboard AOA Bearing + Seismic Geophone Classifier
//! Sources: Acta Acustica (Jan 2026) & IJFMR (Sep 2025)

use crate::math::{mat2_inv, Mat2, Vec2};

const SPEED_OF_SOUND_MPS: f64 = 343.0;

/// 4-node distributed perimeter acoustic array (default 40 m radius diamond).
#[derive(Clone, Debug)]
pub struct AcousticPerimeterArray {
    pub nodes: [Vec2; 4],
    pub sigma_tau_s: f64,
}

impl AcousticPerimeterArray {
    pub fn default_40m_diamond() -> Self {
        Self {
            nodes: [[40.0, 0.0], [0.0, 40.0], [-40.0, 0.0], [0.0, -40.0]],
            sigma_tau_s: 50e-6,
        }
    }

    /// Gauss-Newton TDOA 2D position solver from 3 time-difference measurements [t1-t0, t2-t0, t3-t0].
    pub fn solve_tdoa(&self, tdoa_s: [f64; 3], init_guess: Vec2) -> (Vec2, f64) {
        let mut p = init_guess;
        let d_meas = [
            tdoa_s[0] * SPEED_OF_SOUND_MPS,
            tdoa_s[1] * SPEED_OF_SOUND_MPS,
            tdoa_s[2] * SPEED_OF_SOUND_MPS,
        ];

        for _ in 0..20 {
            let d0 = (p[0] - self.nodes[0][0]).hypot(p[1] - self.nodes[0][1]).max(1e-3);
            let u0 = [(p[0] - self.nodes[0][0]) / d0, (p[1] - self.nodes[0][1]) / d0];

            let mut jtj: Mat2 = [[1e-6, 0.0], [0.0, 1e-6]];
            let mut jtr: Vec2 = [0.0, 0.0];

            for i in 1..4 {
                let di = (p[0] - self.nodes[i][0]).hypot(p[1] - self.nodes[i][1]).max(1e-3);
                let ui = [(p[0] - self.nodes[i][0]) / di, (p[1] - self.nodes[i][1]) / di];
                let jx = ui[0] - u0[0];
                let jy = ui[1] - u0[1];
                let res = d_meas[i - 1] - (di - d0);

                jtj[0][0] += jx * jx;
                jtj[0][1] += jx * jy;
                jtj[1][0] += jy * jx;
                jtj[1][1] += jy * jy;
                jtr[0] += jx * res;
                jtr[1] += jy * res;
            }
            if let Some(inv) = mat2_inv(&jtj) {
                let dp0 = inv[0][0] * jtr[0] + inv[0][1] * jtr[1];
                let dp1 = inv[1][0] * jtr[0] + inv[1][1] * jtr[1];
                p[0] += dp0;
                p[1] += dp1;
                if dp0.hypot(dp1) < 1e-5 {
                    break;
                }
            } else {
                break;
            }
        }
        let crlb = self.crlb_2d_rmse(p);
        (p, crlb)
    }

    /// Exact 2D TDOA CRLB accounting for reference-microphone noise correlation.
    pub fn crlb_2d_rmse(&self, target: Vec2) -> f64 {
        let sigma_d = SPEED_OF_SOUND_MPS * self.sigma_tau_s;
        // R = sigma_d^2 * (I + 1*1^T) => R^-1 = (1/sigma_d^2) * (I - 0.25 * 1*1^T)
        let inv_s2 = 1.0 / (sigma_d * sigma_d);
        let d0 = (target[0] - self.nodes[0][0])
            .hypot(target[1] - self.nodes[0][1])
            .max(1e-3);
        let u0 = [
            (target[0] - self.nodes[0][0]) / d0,
            (target[1] - self.nodes[0][1]) / d0,
        ];
        let mut j_rows = [[0.0; 2]; 3];
        for i in 1..4 {
            let di = (target[0] - self.nodes[i][0])
                .hypot(target[1] - self.nodes[i][1])
                .max(1e-3);
            let ui = [
                (target[0] - self.nodes[i][0]) / di,
                (target[1] - self.nodes[i][1]) / di,
            ];
            j_rows[i - 1] = [ui[0] - u0[0], ui[1] - u0[1]];
        }
        let mut fim: Mat2 = [[0.0; 2]; 2];
        for a in 0..3 {
            for b in 0..3 {
                let r_ab = inv_s2 * ((if a == b { 1.0 } else { 0.0 }) - 0.25);
                fim[0][0] += j_rows[a][0] * r_ab * j_rows[b][0];
                fim[0][1] += j_rows[a][0] * r_ab * j_rows[b][1];
                fim[1][0] += j_rows[a][1] * r_ab * j_rows[b][0];
                fim[1][1] += j_rows[a][1] * r_ab * j_rows[b][1];
            }
        }
        match mat2_inv(&fim) {
            Some(cov) => (cov[0][0] + cov[1][1]).max(0.0).sqrt(),
            None => f64::INFINITY,
        }
    }
}

/// Compact 0.5 m onboard drone 4-mic array: estimates Angle-of-Arrival (bearing in radians).
pub fn estimate_onboard_aoa_bearing(dt_x_s: f64, dt_y_s: f64, baseline_m: f64) -> f64 {
    let cos_th = (dt_x_s * SPEED_OF_SOUND_MPS / baseline_m).clamp(-1.0, 1.0);
    let sin_th = (dt_y_s * SPEED_OF_SOUND_MPS / baseline_m).clamp(-1.0, 1.0);
    sin_th.atan2(cos_th)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SeismicTargetClass {
    BackgroundNoise,
    Footsteps,
    HeavyVehicleOrTank,
    LowFlyingRotorcraft,
}

/// 14 Hz / 100 Hz ground geophone + acoustic energy classifier.
pub fn classify_seismic_acoustic(
    geophone_low_hz_rms: f64,   // 5-35 Hz ground vibration
    geophone_high_hz_rms: f64,  // 35-100 Hz ground vibration
    acoustic_rotor_band_db: f64, // 100-800 Hz acoustic band
) -> SeismicTargetClass {
    if acoustic_rotor_band_db > 14.0 && geophone_low_hz_rms < 0.08 {
        SeismicTargetClass::LowFlyingRotorcraft
    } else if geophone_low_hz_rms >= 0.25 && geophone_high_hz_rms >= 0.12 {
        SeismicTargetClass::HeavyVehicleOrTank
    } else if geophone_low_hz_rms >= 0.04 {
        SeismicTargetClass::Footsteps
    } else {
        SeismicTargetClass::BackgroundNoise
    }
}
