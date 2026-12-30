//! M16: SKU-C Heavy / Naval Long-Horizon Tier
//! - eLoran (90-110 kHz, >1,000 km ground-wave TOA with Additional Secondary Factor ASF correction)
//! - Chip-Scale Diamond Vector MagNav (3-axis vector Jacobian vs scalar magnitude)
//! - Gravity Anomaly Navigation (GravNav, ~1 nmi maritime resolution)
//! - Tactical FOG/HRG IMU noise profile

use crate::math::{mat2_inv, Mat2, Vec2, Vec3};

const C_LIGHT: f64 = 299_792_458.0;

#[derive(Clone, Copy, Debug)]
pub struct ELoranStation {
    pub pos_m: Vec2,
    pub asf_delay_s: f64, // Additional Secondary Factor land-path propagation delay
}

/// eLoran 3-station TOA multilateration (90-110 kHz ground wave, <100 ns timing, ~10 m positioning).
pub fn solve_eloran_toa(stations: &[ELoranStation; 3], toa_s: [f64; 3], init: Vec2) -> Vec2 {
    let mut p = init;
    let r_meas = [
        (toa_s[0] - stations[0].asf_delay_s) * C_LIGHT,
        (toa_s[1] - stations[1].asf_delay_s) * C_LIGHT,
        (toa_s[2] - stations[2].asf_delay_s) * C_LIGHT,
    ];
    for _ in 0..15 {
        let mut hth: Mat2 = [[1e-9, 0.0], [0.0, 1e-9]];
        let mut htr: Vec2 = [0.0, 0.0];
        for i in 0..3 {
            let dx = p[0] - stations[i].pos_m[0];
            let dy = p[1] - stations[i].pos_m[1];
            let d = dx.hypot(dy).max(1.0);
            let ux = dx / d;
            let uy = dy / d;
            let res = r_meas[i] - d;
            hth[0][0] += ux * ux;
            hth[0][1] += ux * uy;
            hth[1][0] += uy * ux;
            hth[1][1] += uy * uy;
            htr[0] += ux * res;
            htr[1] += uy * res;
        }
        if let Some(inv) = mat2_inv(&hth) {
            let dp0 = inv[0][0] * htr[0] + inv[0][1] * htr[1];
            let dp1 = inv[1][0] * htr[0] + inv[1][1] * htr[1];
            p[0] += dp0;
            p[1] += dp1;
            if dp0.hypot(dp1) < 1e-3 {
                break;
            }
        }
    }
    p
}

/// Chip-Scale Diamond Vector MagNav information gain: 3-component vector Jacobian H (3x2)
/// provides full 2D observability even when scalar field magnitude ||B|| is flat.
pub fn diamond_vector_magnav_fim(grad_bx: Vec2, grad_by: Vec2, grad_bz: Vec2, sigma_nt: f64) -> Mat2 {
    let r_inv = 1.0 / (sigma_nt * sigma_nt);
    let rows = [grad_bx, grad_by, grad_bz];
    let mut fim: Mat2 = [[0.0; 2]; 2];
    for r in rows {
        fim[0][0] += r[0] * r[0] * r_inv;
        fim[0][1] += r[0] * r[1] * r_inv;
        fim[1][0] += r[1] * r[0] * r_inv;
        fim[1][1] += r[1] * r[1] * r_inv;
    }
    fim
}

/// Maritime Gravity Anomaly Navigation (GravNav) update in milliGals (1 mGal = 1e-5 m/s^2).
/// Suitable for ships/submarines/heavy UAVs (~1 nmi / 1,852 m map resolution).
pub fn gravnav_update(
    prior_pos: Vec2,
    meas_mgal: f64,
    pred_mgal: f64,
    grad_mgal_per_km: Vec2,
    sigma_mgal: f64,
) -> (Vec2, f64) {
    let g_mag = grad_mgal_per_km[0].hypot(grad_mgal_per_km[1]);
    if g_mag < 0.05 {
        return (prior_pos, 1852.0);
    }
    let innov = meas_mgal - pred_mgal;
    let step_km = (innov / (g_mag * g_mag + 0.5)).clamp(-2.0, 2.0);
    let corr = [
        prior_pos[0] + step_km * grad_mgal_per_km[0] * 1000.0,
        prior_pos[1] + step_km * grad_mgal_per_km[1] * 1000.0,
    ];
    let eff_sigma_m = ((sigma_mgal / g_mag) * 1000.0).clamp(150.0, 1852.0);
    (corr, eff_sigma_m)
}

/// Tactical FOG / HRG IMU noise profile for SKU-C maritime/heavy platforms.
#[derive(Clone, Copy, Debug)]
pub struct TacticalImuProfile {
    pub gyro_bias_instab_deg_per_hr: f64,
    pub accel_bias_instab_ug: f64,
    pub arw_deg_per_sqrt_hr: f64,
}

impl TacticalImuProfile {
    pub fn fog_tactical() -> Self {
        Self {
            gyro_bias_instab_deg_per_hr: 0.01,
            accel_bias_instab_ug: 50.0,
            arw_deg_per_sqrt_hr: 0.005,
        }
    }

    pub fn hrg_navigation() -> Self {
        Self {
            gyro_bias_instab_deg_per_hr: 0.001,
            accel_bias_instab_ug: 10.0,
            arw_deg_per_sqrt_hr: 0.001,
        }
    }

    pub fn apply_bias(&self, raw_gyro: Vec3) -> Vec3 {
        let b_radps = self.gyro_bias_instab_deg_per_hr.to_radians() / 3600.0;
        [raw_gyro[0] - b_radps, raw_gyro[1] - b_radps, raw_gyro[2] - b_radps]
    }
}
