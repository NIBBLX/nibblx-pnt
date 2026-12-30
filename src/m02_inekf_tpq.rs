//! M02: Left-Invariant EKF (InEKF) on Matrix Lie Group SE2(3) + Asynchronous Temporal Priority Queue (TPQ)
//! - State X = (R, v, p) in SE2(3) with IMU biases (b_w, b_a) in R^6 (arXiv:2507.02198v1)
//! - Strict chronological Temporal Priority Queue (BinaryHeap) + Adaptive Confidence-Weighted Covariance
//!   R_i = (sigma_base^2 / gamma_i^2) * I (arXiv:2607.18936v1 pattern, zero optical dependencies)
//! - Gram-Schmidt SO(3) re-orthonormalization + symmetric Joseph-form covariance + velocity update support

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::math::{
    exp_so3, left_jacobian_so3, mat3_eye, mat3_inv, mat3_mul, mat3_mul_vec, skew3, vec3_add,
    vec3_dot, vec3_norm, vec3_scale, vec3_sub, Mat3, Vec3,
};

const GRAVITY: Vec3 = [0.0, 0.0, -9.80665];

/// Gram-Schmidt re-orthonormalization preserving det(R) = +1 on SO(3).
fn reorthonormalize_so3(r: &mut Mat3) {
    let c0 = [r[0][0], r[1][0], r[2][0]];
    let c1 = [r[0][1], r[1][1], r[2][1]];
    let n0 = vec3_norm(c0).max(1e-12);
    let u0 = vec3_scale(c0, 1.0 / n0);
    let proj = vec3_dot(c1, u0);
    let c1_orth = vec3_sub(c1, vec3_scale(u0, proj));
    let n1 = vec3_norm(c1_orth).max(1e-12);
    let u1 = vec3_scale(c1_orth, 1.0 / n1);
    // Right-handed cross product u2 = u0 x u1 guarantees det(R) = +1
    let u2 = [
        u0[1] * u1[2] - u0[2] * u1[1],
        u0[2] * u1[0] - u0[0] * u1[2],
        u0[0] * u1[1] - u0[1] * u1[0],
    ];
    for i in 0..3 {
        r[i][0] = u0[i];
        r[i][1] = u1[i];
        r[i][2] = u2[i];
    }
}

/// Left-Invariant EKF on SE2(3) x R^6 (15-DOF error state: [d_phi, d_v, d_p, d_bw, d_ba]).
#[derive(Clone, Debug)]
pub struct InvariantEkfSe23 {
    pub r_wb: Mat3,
    pub vel_w: Vec3,
    pub pos_w: Vec3,
    pub bias_gyro: Vec3,
    pub bias_accel: Vec3,
    pub cov: [[f64; 15]; 15],
    prop_steps: u64,
}

impl InvariantEkfSe23 {
    pub fn new(pos_w: Vec3, vel_w: Vec3) -> Self {
        let mut cov = [[0.0; 15]; 15];
        for i in 0..3 {
            cov[i][i] = 0.05_f64.powi(2);
            cov[3 + i][3 + i] = 0.5_f64.powi(2);
            cov[6 + i][6 + i] = 5.0_f64.powi(2);
            cov[9 + i][9 + i] = 1e-4;
            cov[12 + i][12 + i] = 1e-2;
        }
        Self {
            r_wb: mat3_eye(),
            vel_w,
            pos_w,
            bias_gyro: [0.0; 3],
            bias_accel: [0.0; 3],
            cov,
            prop_steps: 0,
        }
    }

    fn symmetrize_cov(&mut self) {
        for i in 0..15 {
            self.cov[i][i] = self.cov[i][i].max(1e-12);
            for j in (i + 1)..15 {
                let avg = 0.5 * (self.cov[i][j] + self.cov[j][i]);
                self.cov[i][j] = avg;
                self.cov[j][i] = avg;
            }
        }
    }

    /// Propagate state on SE2(3) using body-frame IMU specific force & angular rate.
    pub fn propagate(&mut self, accel_b: Vec3, gyro_b: Vec3, dt: f64) {
        if !dt.is_finite()
            || dt <= 0.0
            || !accel_b.iter().all(|v| v.is_finite())
            || !gyro_b.iter().all(|v| v.is_finite())
        {
            return;
        }
        let w = vec3_sub(gyro_b, self.bias_gyro);
        let a = vec3_sub(accel_b, self.bias_accel);
        let dr = exp_so3(vec3_scale(w, dt));
        let a_world = vec3_add(mat3_mul_vec(&self.r_wb, a), GRAVITY);

        self.pos_w = vec3_add(
            vec3_add(self.pos_w, vec3_scale(self.vel_w, dt)),
            vec3_scale(a_world, 0.5 * dt * dt),
        );
        self.vel_w = vec3_add(self.vel_w, vec3_scale(a_world, dt));
        self.r_wb = mat3_mul(&self.r_wb, &dr);
        self.prop_steps += 1;
        if self.prop_steps % 64 == 0 {
            reorthonormalize_so3(&mut self.r_wb);
        }

        let mut phi = [[0.0; 15]; 15];
        for i in 0..15 {
            phi[i][i] = 1.0;
        }
        let g_skew = skew3(GRAVITY);
        for i in 0..3 {
            for j in 0..3 {
                phi[3 + i][j] = g_skew[i][j] * dt;
                phi[6 + i][3 + j] = if i == j { dt } else { 0.0 };
                phi[i][9 + j] = -self.r_wb[i][j] * dt;
                phi[3 + i][12 + j] = -self.r_wb[i][j] * dt;
            }
        }

        let mut tmp = [[0.0; 15]; 15];
        for i in 0..15 {
            for k in 0..15 {
                let p_ik = phi[i][k];
                if p_ik != 0.0 {
                    for j in 0..15 {
                        tmp[i][j] += p_ik * self.cov[k][j];
                    }
                }
            }
        }
        let mut p_next = [[0.0; 15]; 15];
        for i in 0..15 {
            for j in 0..15 {
                let mut sum = 0.0;
                for k in 0..15 {
                    sum += tmp[i][k] * phi[j][k];
                }
                p_next[i][j] = sum;
            }
        }
        let q_diag = [
            1e-4, 1e-4, 1e-4,
            2e-2, 2e-2, 2e-2,
            1e-4, 1e-4, 1e-4,
            1e-7, 1e-7, 1e-7,
            1e-5, 1e-5, 1e-5,
        ];
        for i in 0..15 {
            p_next[i][i] += q_diag[i] * dt;
        }
        self.cov = p_next;
        self.symmetrize_cov();
    }

    fn update_3d_block(&mut self, block_offset: usize, innov: Vec3, sigma_base: f64, confidence_gamma: f64) -> f64 {
        if !innov.iter().all(|v| v.is_finite()) || !sigma_base.is_finite() || sigma_base <= 0.0 {
            return f64::INFINITY;
        }
        let gamma = confidence_gamma.clamp(0.1, 0.95);
        let r_var = (sigma_base / gamma).powi(2);

        let mut s_mat = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                s_mat[i][j] = self.cov[block_offset + i][block_offset + j] + if i == j { r_var } else { 0.0 };
            }
        }
        let s_inv = match mat3_inv(&s_mat) {
            Some(m) => m,
            None => return f64::INFINITY,
        };

        let s_inv_innov = mat3_mul_vec(&s_inv, innov);
        let nis = innov[0] * s_inv_innov[0] + innov[1] * s_inv_innov[1] + innov[2] * s_inv_innov[2];
        if !nis.is_finite() {
            return f64::INFINITY;
        }

        let mut k_gain = [[0.0; 3]; 15];
        for i in 0..15 {
            for j in 0..3 {
                k_gain[i][j] = self.cov[i][block_offset] * s_inv[0][j]
                    + self.cov[i][block_offset + 1] * s_inv[1][j]
                    + self.cov[i][block_offset + 2] * s_inv[2][j];
            }
        }

        let mut dx = [0.0; 15];
        for i in 0..15 {
            dx[i] = k_gain[i][0] * innov[0] + k_gain[i][1] * innov[1] + k_gain[i][2] * innov[2];
        }

        let dphi = [dx[0], dx[1], dx[2]];
        let jl = left_jacobian_so3(dphi);
        let dv = mat3_mul_vec(&jl, [dx[3], dx[4], dx[5]]);
        let dp = mat3_mul_vec(&jl, [dx[6], dx[7], dx[8]]);

        self.r_wb = mat3_mul(&self.r_wb, &exp_so3(dphi));
        reorthonormalize_so3(&mut self.r_wb);
        self.vel_w = vec3_add(self.vel_w, dv);
        self.pos_w = vec3_add(self.pos_w, dp);
        for i in 0..3 {
            self.bias_gyro[i] += dx[9 + i];
            self.bias_accel[i] += dx[12 + i];
        }

        let mut ikh = [[0.0; 15]; 15];
        for i in 0..15 {
            ikh[i][i] = 1.0;
            for j in 0..3 {
                ikh[i][block_offset + j] -= k_gain[i][j];
            }
        }
        let mut tmp = [[0.0; 15]; 15];
        for i in 0..15 {
            for k in 0..15 {
                let v = ikh[i][k];
                if v != 0.0 {
                    for j in 0..15 {
                        tmp[i][j] += v * self.cov[k][j];
                    }
                }
            }
        }
        let mut p_new = [[0.0; 15]; 15];
        for i in 0..15 {
            for j in 0..15 {
                let mut sum = 0.0;
                for k in 0..15 {
                    sum += tmp[i][k] * ikh[j][k];
                }
                sum += r_var
                    * (k_gain[i][0] * k_gain[j][0]
                        + k_gain[i][1] * k_gain[j][1]
                        + k_gain[i][2] * k_gain[j][2]);
                p_new[i][j] = sum;
            }
        }
        self.cov = p_new;
        self.symmetrize_cov();
        nis
    }

    /// Adaptive confidence-weighted 3D position update with left-invariant SE2(3) retraction.
    pub fn update_position(&mut self, z_pos: Vec3, sigma_base: f64, confidence_gamma: f64) -> f64 {
        self.update_3d_block(6, vec3_sub(z_pos, self.pos_w), sigma_base, confidence_gamma)
    }

    /// Adaptive confidence-weighted 3D velocity update (for Passive LTE Doppler & Model-Aided INS).
    pub fn update_velocity(&mut self, z_vel: Vec3, sigma_base: f64, confidence_gamma: f64) -> f64 {
        self.update_3d_block(3, vec3_sub(z_vel, self.vel_w), sigma_base, confidence_gamma)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorKind {
    Imu,
    MagNav,
    TrnRadarAlt,
    AcousticTdoa,
    PassiveLteDoppler,
    LeoSoop,
    SwarmUwb,
    ModelAidedIns,
    ELoran,
    GravNav,
}

#[derive(Clone, Debug)]
pub struct TimestampedMeasurement {
    pub timestamp_us: u64,
    pub kind: SensorKind,
    pub payload: [f64; 6],
    pub sigma_base: f64,
    pub confidence_gamma: f64,
}

impl PartialEq for TimestampedMeasurement {
    fn eq(&self, other: &Self) -> bool {
        self.timestamp_us == other.timestamp_us
    }
}
impl Eq for TimestampedMeasurement {}

impl Ord for TimestampedMeasurement {
    fn cmp(&self, other: &Self) -> Ordering {
        other.timestamp_us.cmp(&self.timestamp_us)
    }
}
impl PartialOrd for TimestampedMeasurement {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Default)]
pub struct TemporalPriorityQueue {
    heap: BinaryHeap<TimestampedMeasurement>,
}

impl TemporalPriorityQueue {
    pub fn new() -> Self {
        Self {
            heap: BinaryHeap::new(),
        }
    }

    pub fn push(&mut self, meas: TimestampedMeasurement) {
        self.heap.push(meas);
    }

    pub fn pop_up_to(&mut self, now_us: u64) -> Vec<TimestampedMeasurement> {
        let mut ready = Vec::new();
        while let Some(top) = self.heap.peek() {
            if top.timestamp_us <= now_us {
                if let Some(m) = self.heap.pop() {
                    ready.push(m);
                }
            } else {
                break;
            }
        }
        ready
    }

    pub fn len(&self) -> usize {
        self.heap.len()
    }

    pub fn is_empty(&self) -> bool {
        self.heap.is_empty()
    }
}
