//! M11: Terrain-Referenced Navigation (TRN / TERCOM) + Adaptive FMCW Radar Altimeter
//! Source: Kim et al., Int. J. Aeronaut. Space Sci. 26(4):1954-1974 (Jan 2025)
//! Computes adaptive radar-altimeter noise sigma under roll/pitch beam-footprint & steep-slope clutter.

use crate::math::Vec2;

/// Analytic synthetic DEM (replaceable with SRTM tile loader) for deterministic TRN matching.
pub fn dem_elevation_and_slope(pos: Vec2) -> (f64, Vec2) {
    let h = 120.0
        + 45.0 * (pos[0] / 600.0).sin() * (pos[1] / 500.0).cos()
        + 25.0 * (pos[0] / 250.0 + pos[1] / 300.0).cos();
    let dh_dx = (45.0 / 600.0) * (pos[0] / 600.0).cos() * (pos[1] / 500.0).cos()
        - (25.0 / 250.0) * (pos[0] / 250.0 + pos[1] / 300.0).sin();
    let dh_dy = -(45.0 / 500.0) * (pos[0] / 600.0).sin() * (pos[1] / 500.0).sin()
        - (25.0 / 300.0) * (pos[0] / 250.0 + pos[1] / 300.0).sin();
    (h, [dh_dx, dh_dy])
}

/// Adaptive FMCW radar altimeter noise estimator accounting for roll/pitch tilt, altitude footprint,
/// and local terrain slope (beamshape effect).
pub fn adaptive_radar_alt_sigma(
    agl_m: f64,
    roll_rad: f64,
    pitch_rad: f64,
    terrain_slope_mag: f64,
    beamwidth_rad: f64,
) -> f64 {
    let tilt = roll_rad.hypot(pitch_rad);
    let footprint_radius = agl_m * (0.5 * beamwidth_rad + tilt).tan().abs();
    let base_sigma = 0.5 + 0.005 * agl_m;
    let slope_spread = footprint_radius * terrain_slope_mag;
    (base_sigma * base_sigma + slope_spread * slope_spread).sqrt()
}

/// Single-step Gauss-Newton TERCOM horizontal correction from (baro_msl - radar_agl) vs DEM.
pub fn trn_position_correction(
    prior_pos: Vec2,
    baro_msl_m: f64,
    radar_agl_m: f64,
    roll_rad: f64,
    pitch_rad: f64,
) -> (Vec2, f64) {
    let meas_terrain_h = baro_msl_m - radar_agl_m;
    let (pred_h, slope) = dem_elevation_and_slope(prior_pos);
    let slope_mag = slope[0].hypot(slope[1]);
    let sigma_ra = adaptive_radar_alt_sigma(radar_agl_m, roll_rad, pitch_rad, slope_mag, 0.20);

    // If terrain is flat (low slope), horizontal TRN is unobservable -> return large variance
    if slope_mag < 0.02 {
        return (prior_pos, 150.0);
    }
    let innov = meas_terrain_h - pred_h;
    let step_scale = (innov / (slope_mag * slope_mag + 0.05)).clamp(-35.0, 35.0);
    let corr_pos = [
        prior_pos[0] + step_scale * slope[0],
        prior_pos[1] + step_scale * slope[1],
    ];
    let eff_horiz_sigma = (sigma_ra / slope_mag).clamp(5.0, 120.0);
    (corr_pos, eff_horiz_sigma)
}
