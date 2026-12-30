//! M13: Model-Aided INS (6-DOF Aerodynamic Drag & Wind Estimator)
//! Source: US10648814B2 pattern — bounds velocity drift during total external-sensor blackouts
//! by coupling airframe drag/thrust dynamics with estimated wind vector.

use crate::math::Vec2;

#[derive(Clone, Debug)]
pub struct ModelAidedIns {
    pub drag_coeff_per_s: f64, // linear rotor/airframe drag damping (s^-1)
    pub max_tilt_accel_mps2: f64,
    pub est_wind_w: Vec2,
}

impl ModelAidedIns {
    pub fn new(drag_coeff_per_s: f64) -> Self {
        Self {
            drag_coeff_per_s: drag_coeff_per_s.max(0.05),
            max_tilt_accel_mps2: 9.80665,
            est_wind_w: [0.0, 0.0],
        }
    }

    /// Predict steady-state airspeed from horizontal pitch/roll thrust vector & drag balance:
    /// v_air = (g * tan(tilt)) / k_drag, then ground speed = v_air + wind.
    pub fn pseudo_velocity_measurement(
        &self,
        pitch_rad: f64,
        roll_rad: f64,
        yaw_rad: f64,
    ) -> (Vec2, f64) {
        let a_fwd = -self.max_tilt_accel_mps2 * pitch_rad.tan();
        let a_lat = self.max_tilt_accel_mps2 * roll_rad.tan();
        let v_fwd = a_fwd / self.drag_coeff_per_s;
        let v_lat = a_lat / self.drag_coeff_per_s;

        let cy = yaw_rad.cos();
        let sy = yaw_rad.sin();
        let v_air_x = cy * v_fwd - sy * v_lat;
        let v_air_y = sy * v_fwd + cy * v_lat;

        let v_gnd = [v_air_x + self.est_wind_w[0], v_air_y + self.est_wind_w[1]];
        let sigma_v = 1.8; // m/s pseudo-velocity std during blackout
        (v_gnd, sigma_v)
    }

    /// Slowly update wind estimate when an external trusted velocity fix is available.
    pub fn update_wind(&mut self, trusted_gnd_vel: Vec2, air_vel_est: Vec2, alpha: f64) {
        let a = alpha.clamp(0.01, 0.3);
        let w_obs_x = trusted_gnd_vel[0] - air_vel_est[0];
        let w_obs_y = trusted_gnd_vel[1] - air_vel_est[1];
        self.est_wind_w[0] = (1.0 - a) * self.est_wind_w[0] + a * w_obs_x;
        self.est_wind_w[1] = (1.0 - a) * self.est_wind_w[1] + a * w_obs_y;
    }
}
