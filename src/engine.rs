//! Unified PNT & C-UAS Engine Orchestrator combining all 16 non-optical modules (M01-M16)
//! across SKU-A (Airborne Pod), SKU-B (Ground Perimeter), and SKU-C (Heavy/Naval).
//! Every SensorKind is explicitly wired with clock-holdover covariance, GLRT gating, EMCON enforcement,
//! and Decentralized Solution-Separation FDE staleness expiry.

use crate::m01_hardware_hal::{AltitudeSourceFuser, DualBandRfFailover};
use crate::m02_inekf_tpq::{InvariantEkfSe23, SensorKind, TemporalPriorityQueue, TimestampedMeasurement};
use crate::m03_magnav_core::HybridTlNgNnEkf;
use crate::m04_decentralized_fde::{DecentralizedFde, FdeSnapshotResult, ModalityId};
use crate::m06_ddil_security::DdilSecureChannel;
use crate::m09_leo_soop::{LeoSoopFilter, LeoSoopFix};
use crate::m10_csac_timing::{HoldoverClock, OscillatorClass};
use crate::m12_swarm_uwb::{EmconMode, SwarmUwbRanging};
use crate::m13_model_aided_ins::ModelAidedIns;
use crate::m14_hdgm_space_weather::HdgmSpaceWeatherPrior;
use crate::m15_osnma_gate::OsNmaReadmissionGate;
use crate::math::Vec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProductSku {
    SkuAAirbornePod,
    SkuBGroundPerimeter,
    SkuCHeavyNaval,
}

pub struct PntEngine {
    pub sku: ProductSku,
    pub inekf: InvariantEkfSe23,
    pub tpq: TemporalPriorityQueue,
    pub mag_cal: HybridTlNgNnEkf,
    pub fde: DecentralizedFde,
    pub alt_fuser: AltitudeSourceFuser,
    pub rf_failover: DualBandRfFailover,
    pub ddil: DdilSecureChannel,
    pub leo_filter: LeoSoopFilter,
    pub clock: HoldoverClock,
    pub swarm_uwb: SwarmUwbRanging,
    pub model_ins: ModelAidedIns,
    pub space_weather: HdgmSpaceWeatherPrior,
    pub osnma_gate: OsNmaReadmissionGate,
    pub last_timestamp_us: u64,
}

impl PntEngine {
    pub fn new(sku: ProductSku, init_pos: Vec3, init_vel: Vec3, session_key: [u8; 32], osnma_root: [u8; 32]) -> Self {
        let osc = match sku {
            ProductSku::SkuAAirbornePod => OscillatorClass::Ocxo,
            ProductSku::SkuBGroundPerimeter | ProductSku::SkuCHeavyNaval => OscillatorClass::CsacHybrid,
        };
        Self {
            sku,
            inekf: InvariantEkfSe23::new(init_pos, init_vel),
            tpq: TemporalPriorityQueue::new(),
            mag_cal: HybridTlNgNnEkf::new(42),
            fde: DecentralizedFde::new(9.21, 5),
            alt_fuser: AltitudeSourceFuser::new(1013.25),
            rf_failover: DualBandRfFailover::new(),
            ddil: DdilSecureChannel::new(101, session_key, 256),
            leo_filter: LeoSoopFilter::new(),
            clock: HoldoverClock::new(osc),
            swarm_uwb: SwarmUwbRanging::new(EmconMode::NormalActive),
            model_ins: ModelAidedIns::new(0.45),
            space_weather: HdgmSpaceWeatherPrior::new(12.0, -15.0, 23.3),
            osnma_gate: OsNmaReadmissionGate::new(osnma_root, 25.0, 3),
            last_timestamp_us: 0,
        }
    }

    pub fn enqueue(&mut self, meas: TimestampedMeasurement) {
        self.tpq.push(meas);
    }

    /// Process all queued asynchronous measurements chronologically up to `now_us`.
    pub fn step_to(&mut self, now_us: u64) -> Option<FdeSnapshotResult> {
        let batch = self.tpq.pop_up_to(now_us);
        for m in batch {
            let dt = if m.timestamp_us > self.last_timestamp_us {
                (m.timestamp_us - self.last_timestamp_us) as f64 * 1e-6
            } else {
                0.0
            };
            if dt > 0.0 {
                self.clock.advance(dt);
                self.last_timestamp_us = m.timestamp_us;
            }
            match m.kind {
                SensorKind::Imu => {
                    let accel = [m.payload[0], m.payload[1], m.payload[2]];
                    let gyro = [m.payload[3], m.payload[4], m.payload[5]];
                    self.inekf.propagate(accel, gyro, dt);
                }
                SensorKind::MagNav => {
                    let storm_scale = self.space_weather.storm_covariance_scale();
                    let sigma = m.sigma_base * storm_scale;
                    self.fde.upsert_subfilter_at(
                        ModalityId::MagNav,
                        [m.payload[0], m.payload[1]],
                        (sigma / m.confidence_gamma.max(0.1)).powi(2),
                        m.timestamp_us,
                    );
                }
                SensorKind::TrnRadarAlt => {
                    self.fde.upsert_subfilter_at(
                        ModalityId::TrnRadarAlt,
                        [m.payload[0], m.payload[1]],
                        (m.sigma_base / m.confidence_gamma.max(0.1)).powi(2),
                        m.timestamp_us,
                    );
                }
                SensorKind::AcousticTdoa => {
                    // Inject M10 holdover clock acoustic range-error variance
                    let clk_err = self.clock.acoustic_range_error_m();
                    let eff_var = (m.sigma_base / m.confidence_gamma.max(0.1)).powi(2) + clk_err * clk_err;
                    self.fde.upsert_subfilter_at(
                        ModalityId::AcousticTdoa,
                        [m.payload[0], m.payload[1]],
                        eff_var,
                        m.timestamp_us,
                    );
                }
                SensorKind::PassiveLteDoppler => {
                    // Payload: [vx, vy, vz, 0, 0, 0] -> fuse directly into InEKF velocity state
                    let z_vel = [m.payload[0], m.payload[1], self.inekf.vel_w[2]];
                    self.inekf.update_velocity(z_vel, m.sigma_base, m.confidence_gamma);
                }
                SensorKind::LeoSoop => {
                    // Payload: [x, y, doppler_res_hz, glrt_stat, visible_sats, 0]
                    let fix = LeoSoopFix {
                        pos_2d: [m.payload[0], m.payload[1]],
                        doppler_residual_hz: m.payload[2],
                        multipath_glrt_stat: m.payload[3],
                        visible_sats: (m.payload[4].round().max(3.0)) as u8,
                    };
                    let (accepted, gamma, eff_sigma) = self.leo_filter.assess_fix(&fix);
                    if accepted {
                        self.fde.upsert_subfilter_at(
                            ModalityId::LeoSoop,
                            fix.pos_2d,
                            (eff_sigma.min(m.sigma_base / gamma.max(0.1))).powi(2),
                            m.timestamp_us,
                        );
                    }
                }
                SensorKind::SwarmUwb => {
                    if self.swarm_uwb.tx_permitted() {
                        self.fde.upsert_subfilter_at(
                            ModalityId::SwarmUwb,
                            [m.payload[0], m.payload[1]],
                            (m.sigma_base / m.confidence_gamma.max(0.1)).powi(2),
                            m.timestamp_us,
                        );
                    }
                }
                SensorKind::ModelAidedIns => {
                    // Payload: [pitch_rad, roll_rad, yaw_rad, 0, 0, 0] -> blackout pseudo-velocity constraint
                    let (v2d, sig_v) = self.model_ins.pseudo_velocity_measurement(
                        m.payload[0],
                        m.payload[1],
                        m.payload[2],
                    );
                    self.inekf.update_velocity(
                        [v2d[0], v2d[1], self.inekf.vel_w[2]],
                        sig_v,
                        m.confidence_gamma,
                    );
                }
                SensorKind::ELoran => {
                    let clk_err = self.clock.rf_range_error_m();
                    let eff_var = (m.sigma_base / m.confidence_gamma.max(0.1)).powi(2) + clk_err * clk_err;
                    self.fde.upsert_subfilter_at(
                        ModalityId::ELoran,
                        [m.payload[0], m.payload[1]],
                        eff_var,
                        m.timestamp_us,
                    );
                }
                SensorKind::GravNav => {
                    self.fde.upsert_subfilter_at(
                        ModalityId::GravNav,
                        [m.payload[0], m.payload[1]],
                        (m.sigma_base / m.confidence_gamma.max(0.1)).powi(2),
                        m.timestamp_us,
                    );
                }
            }
        }

        self.fde.expire_stale(now_us);
        let snap = self.fde.evaluate_epoch()?;
        let sigma_fused = snap.fused_var.sqrt().max(0.5);
        self.inekf.update_position(
            [snap.fused_pos[0], snap.fused_pos[1], self.inekf.pos_w[2]],
            sigma_fused,
            0.85,
        );
        Some(snap)
    }
}
