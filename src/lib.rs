#![forbid(unsafe_code)]
//! nibblx-pnt v2.0.0 — Non-optical, jamming-resilient unified PNT, passive C-UAS, and DDIL core.
//! Zero external dependencies (`std`-only Rust). Covers all 16 locked modules (M01-M16).

pub mod engine;
pub mod m01_hardware_hal;
pub mod m02_inekf_tpq;
pub mod m03_magnav_core;
pub mod m04_decentralized_fde;
pub mod m05_pcrlb_planner;
pub mod m06_ddil_security;
pub mod m07_acoustic_seismic;
pub mod m08_passive_lte_radar;
pub mod m09_leo_soop;
pub mod m10_csac_timing;
pub mod m11_trn_radar_alt;
pub mod m12_swarm_uwb;
pub mod m13_model_aided_ins;
pub mod m14_hdgm_space_weather;
pub mod m15_osnma_gate;
pub mod m16_long_horizon_tier;
pub mod math;
