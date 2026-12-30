//! M01: STM32H753VIT6 Hardware Abstraction & Sensor Driver Contracts
//! - Triple-Redundant IMU voting & fault isolation (2x TDK ICM-42688-P + 1x Bosch BMI088) with NaN/Inf guard
//! - Dual Bosch BMP390 barometers + SRTM terrain HAG fallback
//! - Infineon FM25V02A SPI FRAM CRC32-verified warm-start weight persistence
//! - Dual TI TCAN1044 CAN-FD frame encoder/decoder (0-64B payload + CRC32)
//! - Dual-band RF (865 MHz LoRa + 2.4 GHz FHSS) failover with EMCON lock

use crate::math::{crc32_ieee, vec3_norm, vec3_sub, Vec3};

#[derive(Clone, Copy, Debug)]
pub struct ImuSample {
    pub accel_mps2: Vec3,
    pub gyro_radps: Vec3,
    pub temp_c: f64,
    pub healthy: bool,
}

impl ImuSample {
    #[inline]
    pub fn is_valid(&self) -> bool {
        self.healthy
            && self.temp_c.is_finite()
            && self.accel_mps2.iter().all(|v| v.is_finite())
            && self.gyro_radps.iter().all(|v| v.is_finite())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImuVoteStatus {
    NominalTriple,
    IsolatedSingleFault(usize),
    DegradedDual,
    AllFaulted,
}

/// Median/consensus voter for 2x ICM-42688-P + 1x BMI088 with strict NaN/Inf sanitization.
pub fn vote_triple_imu(
    samples: &[ImuSample; 3],
    accel_disagree_thresh: f64,
    gyro_disagree_thresh: f64,
) -> (ImuSample, ImuVoteStatus) {
    let healthy_idxs: Vec<usize> = (0..3).filter(|&i| samples[i].is_valid()).collect();
    if healthy_idxs.is_empty() {
        return (
            ImuSample {
                accel_mps2: [0.0; 3],
                gyro_radps: [0.0; 3],
                temp_c: 25.0,
                healthy: false,
            },
            ImuVoteStatus::AllFaulted,
        );
    }
    if healthy_idxs.len() < 3 {
        let mut acc = [0.0; 3];
        let mut gyr = [0.0; 3];
        let mut temp = 0.0;
        let n = healthy_idxs.len() as f64;
        for &i in &healthy_idxs {
            for k in 0..3 {
                acc[k] += samples[i].accel_mps2[k] / n;
                gyr[k] += samples[i].gyro_radps[k] / n;
            }
            temp += samples[i].temp_c / n;
        }
        return (
            ImuSample {
                accel_mps2: acc,
                gyro_radps: gyr,
                temp_c: temp,
                healthy: true,
            },
            ImuVoteStatus::DegradedDual,
        );
    }

    let a_th = accel_disagree_thresh.max(1e-6);
    let g_th = gyro_disagree_thresh.max(1e-6);

    let d01 = vec3_norm(vec3_sub(samples[0].accel_mps2, samples[1].accel_mps2)) / a_th
        + vec3_norm(vec3_sub(samples[0].gyro_radps, samples[1].gyro_radps)) / g_th;
    let d02 = vec3_norm(vec3_sub(samples[0].accel_mps2, samples[2].accel_mps2)) / a_th
        + vec3_norm(vec3_sub(samples[0].gyro_radps, samples[2].gyro_radps)) / g_th;
    let d12 = vec3_norm(vec3_sub(samples[1].accel_mps2, samples[2].accel_mps2)) / a_th
        + vec3_norm(vec3_sub(samples[1].gyro_radps, samples[2].gyro_radps)) / g_th;

    let outlier = if d12 < 1.0 && d01 > 1.5 && d02 > 1.5 {
        Some(0)
    } else if d02 < 1.0 && d01 > 1.5 && d12 > 1.5 {
        Some(1)
    } else if d01 < 1.0 && d02 > 1.5 && d12 > 1.5 {
        Some(2)
    } else {
        None
    };

    let (use_idxs, status) = match outlier {
        Some(bad) => (
            (0..3).filter(|&i| i != bad).collect::<Vec<_>>(),
            ImuVoteStatus::IsolatedSingleFault(bad),
        ),
        None => (vec![0, 1, 2], ImuVoteStatus::NominalTriple),
    };

    let mut acc = [0.0; 3];
    let mut gyr = [0.0; 3];
    let mut temp = 0.0;
    let n = use_idxs.len() as f64;
    for &i in &use_idxs {
        for k in 0..3 {
            acc[k] += samples[i].accel_mps2[k] / n;
            gyr[k] += samples[i].gyro_radps[k] / n;
        }
        temp += samples[i].temp_c / n;
    }

    (
        ImuSample {
            accel_mps2: acc,
            gyro_radps: gyr,
            temp_c: temp,
            healthy: true,
        },
        status,
    )
}

/// Dual Bosch BMP390 + Rangefinder (<40 m) + SRTM terrain HAG estimator.
#[derive(Clone, Debug)]
pub struct AltitudeSourceFuser {
    pub qnh_hpa: f64,
    pub rangefinder_max_m: f64,
}

impl AltitudeSourceFuser {
    pub fn new(qnh_hpa: f64) -> Self {
        Self {
            qnh_hpa: qnh_hpa.max(800.0),
            rangefinder_max_m: 40.0,
        }
    }

    /// Hypsometric formula from dual BMP390 pressures (hPa) to MSL altitude (m).
    pub fn dual_baro_msl(&self, p1_hpa: f64, p2_hpa: f64) -> f64 {
        let p_avg = match (p1_hpa.is_finite() && p1_hpa > 100.0, p2_hpa.is_finite() && p2_hpa > 100.0) {
            (true, true) => 0.5 * (p1_hpa + p2_hpa),
            (true, false) => p1_hpa,
            (false, true) => p2_hpa,
            (false, false) => self.qnh_hpa,
        };
        44330.0 * (1.0 - (p_avg / self.qnh_hpa).powf(0.1903))
    }

    pub fn height_above_ground(
        &self,
        baro_msl_m: f64,
        rangefinder_m: Option<f64>,
        srtm_ground_msl_m: f64,
    ) -> f64 {
        if let Some(rf) = rangefinder_m {
            if rf.is_finite() && rf >= 0.1 && rf <= self.rangefinder_max_m {
                return rf;
            }
        }
        (baro_msl_m - srtm_ground_msl_m).max(0.0)
    }
}

/// Infineon FM25V02A SPI FRAM (32 KB) CRC32-protected warm-start weight record.
#[derive(Clone, Debug)]
pub struct FramWarmStartBlob {
    pub magic: u32,
    pub version: u16,
    pub weights: Vec<f64>,
}

impl FramWarmStartBlob {
    pub const MAGIC: u32 = 0x4E42_5054; // "NBPT"

    pub fn serialize(&self) -> Vec<u8> {
        let mut buf = Vec::with_capacity(12 + self.weights.len() * 8 + 4);
        buf.extend_from_slice(&Self::MAGIC.to_le_bytes());
        buf.extend_from_slice(&self.version.to_le_bytes());
        buf.extend_from_slice(&(self.weights.len() as u16).to_le_bytes());
        for &w in &self.weights {
            buf.extend_from_slice(&w.to_le_bytes());
        }
        let crc = crc32_ieee(&buf);
        buf.extend_from_slice(&crc.to_le_bytes());
        buf
    }

    pub fn deserialize(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < 12 {
            return None;
        }
        let payload = &bytes[..bytes.len() - 4];
        let stored_crc = u32::from_le_bytes(bytes[bytes.len() - 4..].try_into().ok()?);
        if crc32_ieee(payload) != stored_crc {
            return None;
        }
        let magic = u32::from_le_bytes(payload[0..4].try_into().ok()?);
        if magic != Self::MAGIC {
            return None;
        }
        let version = u16::from_le_bytes(payload[4..6].try_into().ok()?);
        let count = u16::from_le_bytes(payload[6..8].try_into().ok()?) as usize;
        if payload.len() != 8 + count * 8 {
            return None;
        }
        let mut weights = Vec::with_capacity(count);
        for i in 0..count {
            let off = 8 + i * 8;
            let val = f64::from_le_bytes(payload[off..off + 8].try_into().ok()?);
            if !val.is_finite() {
                return None;
            }
            weights.push(val);
        }
        Some(Self {
            magic,
            version,
            weights,
        })
    }
}

/// TI TCAN1044 CAN-FD frame (29-bit extended ID, BRS flag, up to 64-byte payload, CRC32).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CanFdFrame {
    pub arb_id: u32,
    pub brs: bool,
    pub payload: Vec<u8>,
}

impl CanFdFrame {
    pub const MAX_DLC: usize = 64;

    pub fn encode(&self) -> Option<Vec<u8>> {
        if self.arb_id > 0x1FFF_FFFF || self.payload.len() > Self::MAX_DLC {
            return None;
        }
        let mut buf = Vec::with_capacity(6 + self.payload.len() + 4);
        buf.extend_from_slice(&self.arb_id.to_le_bytes());
        buf.push(if self.brs { 1 } else { 0 });
        buf.push(self.payload.len() as u8);
        buf.extend_from_slice(&self.payload);
        let crc = crc32_ieee(&buf);
        buf.extend_from_slice(&crc.to_le_bytes());
        Some(buf)
    }

    pub fn decode(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < 10 {
            return None;
        }
        let body = &bytes[..bytes.len() - 4];
        let stored_crc = u32::from_le_bytes(bytes[bytes.len() - 4..].try_into().ok()?);
        if crc32_ieee(body) != stored_crc {
            return None;
        }
        let arb_id = u32::from_le_bytes(body[0..4].try_into().ok()?);
        if arb_id > 0x1FFF_FFFF {
            return None;
        }
        let brs = body[4] != 0;
        let len = body[5] as usize;
        if len > Self::MAX_DLC || body.len() != 6 + len {
            return None;
        }
        Some(Self {
            arb_id,
            brs,
            payload: body[6..].to_vec(),
        })
    }
}

/// Dual-band RF failover controller (2.4 GHz FHSS primary + 865 MHz LoRa FEC backup).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RfBand {
    Fhss2400Mhz,
    Lora865MhzFec,
    SilentEmcon,
}

#[derive(Clone, Debug)]
pub struct DualBandRfFailover {
    pub active: RfBand,
    pub fhss_loss_streak: u32,
    pub emcon_locked: bool,
}

impl DualBandRfFailover {
    pub fn new() -> Self {
        Self {
            active: RfBand::Fhss2400Mhz,
            fhss_loss_streak: 0,
            emcon_locked: false,
        }
    }

    pub fn update_link(&mut self, fhss_rssi_dbm: f64, fhss_ok: bool) -> RfBand {
        if self.emcon_locked {
            self.active = RfBand::SilentEmcon;
            return self.active;
        }
        if fhss_ok && fhss_rssi_dbm.is_finite() && fhss_rssi_dbm > -92.0 {
            self.fhss_loss_streak = 0;
            self.active = RfBand::Fhss2400Mhz;
        } else {
            self.fhss_loss_streak += 1;
            if self.fhss_loss_streak >= 3 {
                self.active = RfBand::Lora865MhzFec;
            }
        }
        self.active
    }
}

impl Default for DualBandRfFailover {
    fn default() -> Self {
        Self::new()
    }
}
