//! M14: NOAA HDGM-RT Space-Weather & Diurnal Ionospheric Prior (DIFI-7 + Dst Storm Index)
//! Corrects daily ionospheric magnetic shift and automatically inflates MagNav covariance during solar storms.

#[derive(Clone, Debug)]
pub struct HdgmSpaceWeatherPrior {
    pub local_solar_hour: f64, // 0.0..24.0
    pub dst_index_nt: f64,     // quiet ~ 0 to -20 nT, moderate storm -50 to -100 nT, severe < -100 nT
    pub latitude_deg: f64,
}

impl HdgmSpaceWeatherPrior {
    pub fn new(local_solar_hour: f64, dst_index_nt: f64, latitude_deg: f64) -> Self {
        Self {
            local_solar_hour,
            dst_index_nt,
            latitude_deg,
        }
    }

    /// Approximate DIFI-7 quiet-day diurnal ionospheric shift (nT) peaking near local noon.
    pub fn diurnal_shift_nt(&self) -> f64 {
        let phase = 2.0 * std::f64::consts::PI * (self.local_solar_hour - 11.5) / 24.0;
        let lat_factor = self.latitude_deg.to_radians().cos().abs().max(0.25);
        25.0 * lat_factor * phase.cos()
    }

    /// Combined external disturbance offset (diurnal + ring-current Dst projection).
    pub fn total_external_offset_nt(&self) -> f64 {
        let lat_cos = self.latitude_deg.to_radians().cos();
        self.diurnal_shift_nt() + self.dst_index_nt * lat_cos
    }

    /// Recommended MagNav measurement noise multiplier during geomagnetic storms.
    pub fn storm_covariance_scale(&self) -> f64 {
        if self.dst_index_nt >= -30.0 {
            1.0
        } else if self.dst_index_nt >= -80.0 {
            1.8
        } else {
            3.5
        }
    }
}
