//! M08: Passive Bistatic LTE Downlink Doppler Tracker (arXiv:2509.25732v1)
//! + Acoustic-Radar Late-Fusion Attention Classifier (arXiv:2507.19785)

use crate::math::{mat2_inv, Mat2, Vec2};

const C_LIGHT: f64 = 299_792_458.0;

#[derive(Clone, Debug)]
pub struct PassiveLteGeometry {
    pub bs_positions: [Vec2; 3], // illuminating BS for each receiver (BS1, BS1, BS2)
    pub rx_positions: [Vec2; 3],
    pub carrier_hz: [f64; 3],
}

impl PassiveLteGeometry {
    pub fn default_stadium_scale() -> Self {
        Self {
            bs_positions: [[-180.0, -90.0], [-180.0, -90.0], [200.0, -110.0]],
            rx_positions: [[0.0, 0.0], [45.0, 5.0], [-30.0, 40.0]],
            carrier_hz: [1.85e9, 1.85e9, 1.87e9],
        }
    }

    /// Eq. (7) of arXiv:2509.25732v1: 3x2 bistatic Doppler geometry matrix D_k.
    pub fn doppler_matrix(&self, drone_pos: Vec2) -> [[f64; 2]; 3] {
        let mut d_mat = [[0.0; 2]; 3];
        for j in 0..3 {
            let lam = C_LIGHT / self.carrier_hz[j];
            let tx_dx = drone_pos[0] - self.bs_positions[j][0];
            let tx_dy = drone_pos[1] - self.bs_positions[j][1];
            let tx_n = tx_dx.hypot(tx_dy).max(1e-3);

            let rx_dx = drone_pos[0] - self.rx_positions[j][0];
            let rx_dy = drone_pos[1] - self.rx_positions[j][1];
            let rx_n = rx_dx.hypot(rx_dy).max(1e-3);

            d_mat[j][0] = -(tx_dx / tx_n + rx_dx / rx_n) / lam;
            d_mat[j][1] = -(tx_dy / tx_n + rx_dy / rx_n) / lam;
        }
        d_mat
    }

    /// Estimate 2D target velocity from 3 passive bistatic Doppler frequencies [f1, f2, f3] (Hz)
    /// using linear least-squares v = (D^T D)^-1 D^T f, plus velocity CRLB RMSE.
    pub fn estimate_velocity(&self, drone_pos: Vec2, doppler_hz: [f64; 3], sigma_f_hz: f64) -> Option<(Vec2, f64)> {
        let d = self.doppler_matrix(drone_pos);
        let mut dtd: Mat2 = [[0.0; 2]; 2];
        let mut dtf: Vec2 = [0.0; 2];
        for j in 0..3 {
            dtd[0][0] += d[j][0] * d[j][0];
            dtd[0][1] += d[j][0] * d[j][1];
            dtd[1][0] += d[j][1] * d[j][0];
            dtd[1][1] += d[j][1] * d[j][1];
            dtf[0] += d[j][0] * doppler_hz[j];
            dtf[1] += d[j][1] * doppler_hz[j];
        }
        let inv = mat2_inv(&dtd)?;
        let vel = [
            inv[0][0] * dtf[0] + inv[0][1] * dtf[1],
            inv[1][0] * dtf[0] + inv[1][1] * dtf[1],
        ];
        let vel_crlb = sigma_f_hz * (inv[0][0] + inv[1][1]).max(0.0).sqrt();
        Some((vel, vel_crlb))
    }

    /// Adaptive CFAR detection threshold Eq. (4) of arXiv:2509.25732v1.
    pub fn cfar_detect(caf_spectrum: &[f64], bin_idx: usize, half_win: usize, gamma: f64) -> bool {
        if bin_idx >= caf_spectrum.len() || caf_spectrum.is_empty() {
            return false;
        }
        let start = bin_idx.saturating_sub(half_win);
        let end = (bin_idx + half_win + 1).min(caf_spectrum.len());
        let mean: f64 = caf_spectrum[start..end].iter().sum::<f64>() / ((end - start) as f64);
        caf_spectrum[bin_idx] >= gamma * mean
    }
}

/// Low-parameter Late-Fusion Attention Classifier combining Passive Radar Doppler & Acoustic features
/// (arXiv:2507.19785 pattern). Suppresses wind/urban false alarms when one modality is noisy.
pub fn late_fusion_drone_prob(
    acoustic_logit: f64,
    acoustic_snr_db: f64,
    radar_logit: f64,
    radar_snr_db: f64,
) -> f64 {
    // Softmax attention weights driven by modality SNR quality
    let s_ac = (acoustic_snr_db / 10.0).clamp(-3.0, 5.0).exp();
    let s_rd = (radar_snr_db / 10.0).clamp(-3.0, 5.0).exp();
    let w_ac = s_ac / (s_ac + s_rd);
    let w_rd = s_rd / (s_ac + s_rd);
    let fused_logit = w_ac * acoustic_logit + w_rd * radar_logit;
    1.0 / (1.0 + (-fused_logit).exp())
}
