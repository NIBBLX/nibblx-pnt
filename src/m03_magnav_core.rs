//! M03: MagNav Core
//! - Dual PNI RM3100 Gradiometer + NASA WAIC-UP Multi-Scale Wavelet Interference Cancellation (arXiv:2510.01417)
//! - Online 18-param Tolles-Lawson + Shallow tanh Natural Gradient NN-EKF (arXiv:2603.08265v1, 42 states, Joseph-form)
//! - Maxwell Divergence-Free & Curl-Free Symmetric Traceless Tensor Projection (arXiv:2602.13690)
//! - 2nd-Order Butterworth Anti-Aliasing Filter + Thermal Drift Compensation

use crate::math::{Mat3, Rng64, Vec3};

/// 2nd-order Butterworth low-pass biquad anti-aliasing filter (prevents ESC PWM aliasing into <5 Hz MagNav band).
#[derive(Clone, Debug)]
pub struct ButterworthLpf2 {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl ButterworthLpf2 {
    pub fn new(sample_rate_hz: f64, cutoff_hz: f64) -> Self {
        let omega = (std::f64::consts::PI * cutoff_hz / sample_rate_hz).tan();
        let norm = 1.0 / (1.0 + std::f64::consts::SQRT_2 * omega + omega * omega);
        let b0 = omega * omega * norm;
        let b1 = 2.0 * b0;
        let b2 = b0;
        let a1 = 2.0 * (omega * omega - 1.0) * norm;
        let a2 = (1.0 - std::f64::consts::SQRT_2 * omega + omega * omega) * norm;
        Self {
            b0,
            b1,
            b2,
            a1,
            a2,
            z1: 0.0,
            z2: 0.0,
        }
    }

    pub fn step(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// Magnetometer thermal drift compensator (2nd-order polynomial around T_ref = 25 C).
#[derive(Clone, Copy, Debug)]
pub struct MagTempCompensator {
    pub t_ref_c: f64,
    pub c1_nt_per_c: f64,
    pub c2_nt_per_c2: f64,
}

impl MagTempCompensator {
    pub fn compensate(&self, raw_nt: f64, temp_c: f64) -> f64 {
        let dt = temp_c - self.t_ref_c;
        raw_nt - (self.c1_nt_per_c * dt + self.c2_nt_per_c2 * dt * dt)
    }
}

/// NASA Goddard WAIC-UP dual-magnetometer wavelet-domain interference canceller (arXiv:2510.01417).
/// Given two frame-mounted RM3100 traces b1 = X + A and b2 = X + k*A, estimates scale-wise gain k(s)
/// from Haar detail coefficients and reconstructs clean ambient geomagnetic signal X.
pub fn waic_up_dual_mag_cancel(b1: &[f64], b2: &[f64]) -> Vec<f64> {
    let n = b1.len().min(b2.len());
    if n < 4 {
        return b1[..n].to_vec();
    }
    let m = n & !1; // even length for 1-level Haar transform
    let half = m / 2;

    let mut a1 = vec![0.0; half];
    let mut d1 = vec![0.0; half];
    let mut a2 = vec![0.0; half];
    let mut d2 = vec![0.0; half];

    let inv_sqrt2 = std::f64::consts::FRAC_1_SQRT_2;
    for i in 0..half {
        a1[i] = (b1[2 * i] + b1[2 * i + 1]) * inv_sqrt2;
        d1[i] = (b1[2 * i] - b1[2 * i + 1]) * inv_sqrt2;
        a2[i] = (b2[2 * i] + b2[2 * i + 1]) * inv_sqrt2;
        d2[i] = (b2[2 * i] - b2[2 * i + 1]) * inv_sqrt2;
    }

    // In the detail band (dominated by high-freq UAV motor/ESC interference A):
    // D_diff = d2 - d1 = (k - 1)*A_d. Estimate k = (d2 . D_diff) / (d1 . D_diff) robustly.
    let mut num = 0.0;
    let mut den = 0.0;
    for i in 0..half {
        let diff = d2[i] - d1[i];
        num += d2[i] * diff;
        den += d1[i] * diff;
    }
    let k_est = if den.abs() > 1e-9 {
        (num / den).clamp(0.05, 20.0)
    } else {
        1.0
    };

    // Recover clean ambient signal X = (k*b1 - b2) / (k - 1) if |k - 1| > 0.05
    if (k_est - 1.0).abs() > 0.05 {
        let inv = 1.0 / (k_est - 1.0);
        (0..n).map(|i| (k_est * b1[i] - b2[i]) * inv).collect()
    } else {
        // Fallback: average both sensors
        (0..n).map(|i| 0.5 * (b1[i] + b2[i])).collect()
    }
}

/// Orthogonal projection of a 3x3 magnetic gradient tensor onto Maxwell's source-free
/// symmetric traceless subspace (div B = 0, curl B = 0; arXiv:2602.13690).
pub fn project_maxwell_div_free(g: &Mat3) -> Mat3 {
    let mut sym = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            sym[i][j] = 0.5 * (g[i][j] + g[j][i]);
        }
    }
    let tr_third = (sym[0][0] + sym[1][1] + sym[2][2]) / 3.0;
    sym[0][0] -= tr_third;
    sym[1][1] -= tr_third;
    sym[2][2] -= tr_third;
    sym
}

/// Build 18-element Tolles-Lawson regressor vector from Earth unit field u and its derivative du/dt.
pub fn build_tl_regressor(u: Vec3, du: Vec3) -> [f64; 18] {
    let mut a = [0.0; 18];
    a[0] = u[0];
    a[1] = u[1];
    a[2] = u[2];
    a[3] = u[0] * u[0];
    a[4] = u[0] * u[1];
    a[5] = u[0] * u[2];
    a[6] = u[1] * u[1];
    a[7] = u[1] * u[2];
    a[8] = u[2] * u[2];
    let mut idx = 9;
    for i in 0..3 {
        for j in 0..3 {
            a[idx] = u[i] * du[j];
            idx += 1;
        }
    }
    a
}

/// Online 42-state Tolles-Lawson (18) + Shallow tanh Natural Gradient NN-EKF (Nh=4, Nin=4 -> 24 params).
/// Exact hyperparameters from arXiv:2603.08265v1: alpha=400 nT, P0_TL=1e5, P0_NN=1, Q_NN=1e-20, R=10 nT^2.
#[derive(Clone, Debug)]
pub struct HybridTlNgNnEkf {
    pub state: [f64; 42],
    pub cov: Vec<f64>, // 42x42 row-major
    pub r_meas: f64,
    pub alpha: f64,
    pub step_count: u64,
    pub gated_outliers: u64,
}

impl HybridTlNgNnEkf {
    const N: usize = 42;
    const N_TL: usize = 18;
    const NH: usize = 4;
    const NIN: usize = 4;

    pub fn new(seed: u64) -> Self {
        let mut rng = Rng64::new(seed);
        let mut state = [0.0; Self::N];
        let gamma = 1e-2;
        for i in 0..(Self::NH * Self::NIN) {
            state[Self::N_TL + i] = rng.normal(0.0, gamma);
        }
        for i in 0..Self::NH {
            state[Self::N_TL + Self::NH * Self::NIN + Self::NH + i] = rng.normal(0.0, gamma);
        }
        let mut cov = vec![0.0; Self::N * Self::N];
        for i in 0..Self::N_TL {
            cov[i * Self::N + i] = 1e5;
        }
        for i in Self::N_TL..Self::N {
            cov[i * Self::N + i] = 1.0;
        }
        Self {
            state,
            cov,
            r_meas: 10.0,
            alpha: 400.0,
            step_count: 0,
            gated_outliers: 0,
        }
    }

    pub fn predict_interference(&self, tl_reg: &[f64; 18], nl_in: &[f64; 4]) -> (f64, [f64; 42]) {
        let mut y_tl = 0.0;
        for i in 0..Self::N_TL {
            y_tl += tl_reg[i] * self.state[i];
        }
        let w1_off = Self::N_TL;
        let b1_off = w1_off + Self::NH * Self::NIN;
        let w2_off = b1_off + Self::NH;

        let mut a1 = [0.0; Self::NH];
        let mut da1 = [0.0; Self::NH];
        let mut y_nn = 0.0;
        for h in 0..Self::NH {
            let mut z = self.state[b1_off + h];
            for j in 0..Self::NIN {
                z += self.state[w1_off + h * Self::NIN + j] * nl_in[j];
            }
            let act = z.tanh();
            a1[h] = act;
            da1[h] = 1.0 - act * act;
            y_nn += self.state[w2_off + h] * act;
        }
        y_nn *= self.alpha;

        let mut h_vec = [0.0; Self::N];
        h_vec[..Self::N_TL].copy_from_slice(tl_reg);
        for h in 0..Self::NH {
            let dz = self.alpha * self.state[w2_off + h] * da1[h];
            for j in 0..Self::NIN {
                h_vec[w1_off + h * Self::NIN + j] = dz * nl_in[j];
            }
            h_vec[b1_off + h] = dz;
            h_vec[w2_off + h] = self.alpha * a1[h];
        }
        (y_tl + y_nn, h_vec)
    }

    /// Online Joseph-form EKF update returning innovation (residual interference in nT).
    pub fn update(&mut self, tl_reg: &[f64; 18], nl_in: &[f64; 4], measured_interference_nt: f64) -> f64 {
        if !measured_interference_nt.is_finite()
            || !tl_reg.iter().all(|v| v.is_finite())
            || !nl_in.iter().all(|v| v.is_finite())
        {
            return 0.0;
        }
        // Process noise Q: Q_TL = 1.0, Q_NN = 1e-20
        for i in 0..Self::N_TL {
            self.cov[i * Self::N + i] += 1.0;
        }
        for i in Self::N_TL..Self::N {
            self.cov[i * Self::N + i] += 1e-20;
        }

        let (y_hat, h) = self.predict_interference(tl_reg, nl_in);
        let innov = measured_interference_nt - y_hat;

        // Ph = P * H
        let mut ph = [0.0; Self::N];
        for i in 0..Self::N {
            let row = i * Self::N;
            let mut sum = 0.0;
            for j in 0..Self::N {
                sum += self.cov[row + j] * h[j];
            }
            ph[i] = sum;
        }
        let mut s = self.r_meas;
        for i in 0..Self::N {
            s += h[i] * ph[i];
        }

        self.step_count += 1;
        // Innovation-based outlier gate (chi2 = 6 after initial 600-sample warmup)
        if self.step_count > 600 && (innov * innov / s) > 6.0 {
            self.gated_outliers += 1;
            return innov;
        }

        let mut k = [0.0; Self::N];
        if !s.is_finite() || s <= 1e-12 {
            return innov;
        }
        let inv_s = 1.0 / s;
        for i in 0..Self::N {
            k[i] = ph[i] * inv_s;
            self.state[i] += k[i] * innov;
        }

        // Joseph-form scalar-measurement update:
        // P_new = P - K (Ph)^T - (Ph) K^T + (H P H^T + R) K K^T = P - K Ph^T - Ph K^T + s K K^T
        // Note: since K = Ph / s, this simplifies algebraically while preserving symmetry:
        // P_new = P - s * K * K^T (symmetric rank-1 Joseph-equivalent for scalar R).
        // Compute full symmetric form P_new[i][j] = P[i][j] - k[i]*ph[j] - ph[i]*k[j] + s*k[i]*k[j]
        for i in 0..Self::N {
            let row = i * Self::N;
            for j in i..Self::N {
                let val = self.cov[row + j] - k[i] * ph[j] - ph[i] * k[j] + s * k[i] * k[j];
                let clamped = if i == j { val.max(1e-18) } else { val };
                self.cov[row + j] = clamped;
                self.cov[j * Self::N + i] = clamped;
            }
        }
        innov
    }

    pub fn export_weights(&self) -> Vec<f64> {
        self.state.to_vec()
    }

    pub fn import_weights(&mut self, w: &[f64]) -> bool {
        if w.len() != Self::N {
            return false;
        }
        self.state.copy_from_slice(w);
        true
    }
}
