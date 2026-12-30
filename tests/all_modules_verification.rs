//! Deep bit-by-bit adversarial verification suite covering all 16 modules (M01-M16)
//! plus NaN/Inf sanitization, single-bit flip CRC/AEAD tamper, SO(3) orthogonality drift,
//! FDE staleness expiry, EMCON auto-mute, and full PntEngine wiring.

use nibblx_pnt::engine::{PntEngine, ProductSku};
use nibblx_pnt::m01_hardware_hal::{
    vote_triple_imu, AltitudeSourceFuser, CanFdFrame, DualBandRfFailover, FramWarmStartBlob,
    ImuSample, ImuVoteStatus, RfBand,
};
use nibblx_pnt::m02_inekf_tpq::{
    InvariantEkfSe23, SensorKind, TemporalPriorityQueue, TimestampedMeasurement,
};
use nibblx_pnt::m03_magnav_core::{
    build_tl_regressor, project_maxwell_div_free, waic_up_dual_mag_cancel, ButterworthLpf2,
    HybridTlNgNnEkf, MagTempCompensator,
};
use nibblx_pnt::m04_decentralized_fde::{DecentralizedFde, ModalityId};
use nibblx_pnt::m05_pcrlb_planner::{plan_gradient_weighted_path, CrustalAnomalyMap};
use nibblx_pnt::m06_ddil_security::{sha256, DdilSecureChannel};
use nibblx_pnt::m07_acoustic_seismic::{
    classify_seismic_acoustic, estimate_onboard_aoa_bearing, AcousticPerimeterArray,
    SeismicTargetClass,
};
use nibblx_pnt::m08_passive_lte_radar::{late_fusion_drone_prob, PassiveLteGeometry};
use nibblx_pnt::m09_leo_soop::{LeoSoopFilter, LeoSoopFix};
use nibblx_pnt::m10_csac_timing::{HoldoverClock, OscillatorClass};
use nibblx_pnt::m11_trn_radar_alt::{
    adaptive_radar_alt_sigma, dem_elevation_and_slope, trn_position_correction,
};
use nibblx_pnt::m12_swarm_uwb::{EmconMode, SwarmPeerRange, SwarmUwbRanging};
use nibblx_pnt::m13_model_aided_ins::ModelAidedIns;
use nibblx_pnt::m14_hdgm_space_weather::HdgmSpaceWeatherPrior;
use nibblx_pnt::m15_osnma_gate::OsNmaReadmissionGate;
use nibblx_pnt::m16_long_horizon_tier::{
    diamond_vector_magnav_fim, gravnav_update, solve_eloran_toa, ELoranStation, TacticalImuProfile,
};
use nibblx_pnt::math::{mat3_mul, mat3_transpose, Rng64};

#[test]
fn test_m01_triple_imu_nan_fram_canfd_baro_rf() {
    let s0 = ImuSample { accel_mps2: [0.0, 0.0, 9.81], gyro_radps: [0.01, 0.0, 0.0], temp_c: 30.0, healthy: true };
    let s1 = ImuSample { accel_mps2: [0.02, -0.01, 9.80], gyro_radps: [0.01, 0.0, 0.0], temp_c: 31.0, healthy: true };
    let s2_bad = ImuSample { accel_mps2: [12.0, -9.0, 2.0], gyro_radps: [1.5, 0.0, 0.0], temp_c: 35.0, healthy: true };
    let (voted, status) = vote_triple_imu(&[s0, s1, s2_bad], 0.5, 0.1);
    assert_eq!(status, ImuVoteStatus::IsolatedSingleFault(2));
    assert!((voted.accel_mps2[2] - 9.805).abs() < 0.05);

    // NaN corruption on SPI bus must be rejected cleanly
    let s2_nan = ImuSample { accel_mps2: [f64::NAN, 0.0, 9.81], gyro_radps: [0.0; 3], temp_c: 30.0, healthy: true };
    let (voted_nan, status_nan) = vote_triple_imu(&[s0, s1, s2_nan], 0.5, 0.1);
    assert_eq!(status_nan, ImuVoteStatus::DegradedDual);
    assert!(voted_nan.accel_mps2.iter().all(|v| v.is_finite()));

    // Dual BMP390 + SRTM fallback (including 1 failed baro NaN)
    let alt = AltitudeSourceFuser::new(1013.25);
    let msl = alt.dual_baro_msl(1001.25, f64::NAN);
    assert!(msl.is_finite() && msl > 90.0 && msl < 110.0);
    assert_eq!(alt.height_above_ground(msl, Some(15.0), 50.0), 15.0);
    assert!((alt.height_above_ground(msl, Some(85.0), 50.0) - (msl - 50.0)).abs() < 1e-6);

    // FM25V02A FRAM CRC32 round-trip + 1-bit flip detection across EVERY byte
    let blob = FramWarmStartBlob { magic: FramWarmStartBlob::MAGIC, version: 2, weights: vec![1.25, -3.5, 42.0] };
    let raw = blob.serialize();
    let decoded = FramWarmStartBlob::deserialize(&raw).expect("valid FRAM blob");
    assert_eq!(decoded.weights, blob.weights);
    for byte_idx in 0..raw.len() {
        let mut flipped = raw.clone();
        flipped[byte_idx] ^= 0x01;
        assert!(FramWarmStartBlob::deserialize(&flipped).is_none(), "Missed bit-flip at byte {}", byte_idx);
    }

    // TI TCAN1044 CAN-FD frame encode/decode + single-bit flip + >64B reject
    let frame = CanFdFrame { arb_id: 0x1ABC_0123, brs: true, payload: vec![0xDE, 0xAD, 0xBE, 0xEF] };
    let encoded = frame.encode().expect("canfd encode");
    assert_eq!(CanFdFrame::decode(&encoded).expect("canfd decode"), frame);
    let mut bad_can = encoded.clone();
    bad_can[7] ^= 0x80;
    assert!(CanFdFrame::decode(&bad_can).is_none());
    let oversized = CanFdFrame { arb_id: 0x100, brs: true, payload: vec![0u8; 65] };
    assert!(oversized.encode().is_none());

    // Dual-band RF failover + EMCON lock
    let mut rf = DualBandRfFailover::new();
    assert_eq!(rf.update_link(-70.0, true), RfBand::Fhss2400Mhz);
    rf.update_link(-110.0, false);
    rf.update_link(-112.0, false);
    assert_eq!(rf.update_link(-115.0, false), RfBand::Lora865MhzFec);
    rf.emcon_locked = true;
    assert_eq!(rf.update_link(-60.0, true), RfBand::SilentEmcon);
}

#[test]
fn test_m02_inekf_se23_so3_orthogonality_velocity_and_tpq() {
    let mut ekf = InvariantEkfSe23::new([0.0, 0.0, 50.0], [10.0, 0.0, 0.0]);
    // 10,000 steps of aggressive 3-axis rotation -> verify SO(3) R^T R == I within 1e-12
    for _ in 0..10_000 {
        ekf.propagate([0.1, -0.05, 9.80665], [0.35, -0.22, 0.41], 0.005);
    }
    let rtr = mat3_mul(&mat3_transpose(&ekf.r_wb), &ekf.r_wb);
    for i in 0..3 {
        for j in 0..3 {
            let target = if i == j { 1.0 } else { 0.0 };
            assert!((rtr[i][j] - target).abs() < 1e-12, "SO(3) drift at ({},{}): {}", i, j, rtr[i][j]);
        }
    }
    // NaN measurement must not poison state or covariance
    let bad_nis = ekf.update_position([f64::NAN, 0.0, 50.0], 2.0, 0.8);
    assert!(bad_nis.is_infinite());
    assert!(ekf.pos_w.iter().all(|v| v.is_finite()));

    // Velocity update (for Passive LTE Doppler / Model-Aided INS)
    let v_nis = ekf.update_velocity([12.0, 1.0, 0.0], 0.5, 0.9);
    assert!(v_nis.is_finite());

    // TPQ strict chronological ordering
    let mut tpq = TemporalPriorityQueue::new();
    tpq.push(TimestampedMeasurement { timestamp_us: 300, kind: SensorKind::MagNav, payload: [0.0; 6], sigma_base: 10.0, confidence_gamma: 0.8 });
    tpq.push(TimestampedMeasurement { timestamp_us: 100, kind: SensorKind::Imu, payload: [0.0; 6], sigma_base: 0.1, confidence_gamma: 0.9 });
    tpq.push(TimestampedMeasurement { timestamp_us: 200, kind: SensorKind::AcousticTdoa, payload: [0.0; 6], sigma_base: 2.0, confidence_gamma: 0.9 });
    let popped = tpq.pop_up_to(250);
    assert_eq!(popped.len(), 2);
    assert_eq!(popped[0].timestamp_us, 100);
    assert_eq!(popped[1].timestamp_us, 200);
}

#[test]
fn test_m03_waic_up_maxwell_and_tl_nn_ekf() {
    let n = 256;
    let mut true_sig = vec![0.0; n];
    let mut b1 = vec![0.0; n];
    let mut b2 = vec![0.0; n];
    for i in 0..n {
        let t = i as f64 * 0.05;
        let ambient = 120.0 * (0.05 * t).sin();
        let esc_noise = 350.0 * (3.7 * t).sin() + 90.0 * (7.3 * t).cos();
        true_sig[i] = ambient;
        b1[i] = ambient + esc_noise;
        b2[i] = ambient + 0.35 * esc_noise;
    }
    let cleaned = waic_up_dual_mag_cancel(&b1, &b2);
    let clean_rmse = (cleaned.iter().zip(&true_sig).map(|(a, b)| (a - b).powi(2)).sum::<f64>() / n as f64).sqrt();
    assert!(clean_rmse < 1.0);

    let noisy_g = [[1.25, -0.40, 0.31], [-0.50, -0.80, 0.52], [0.29, 0.58, -0.30]];
    let proj = project_maxwell_div_free(&noisy_g);
    assert!((proj[0][0] + proj[1][1] + proj[2][2]).abs() < 1e-12);
    assert!((proj[0][1] - proj[1][0]).abs() < 1e-12);

    let mut lpf = ButterworthLpf2::new(100.0, 4.0);
    let mut last = 0.0;
    for _ in 0..100 {
        last = lpf.step(1.0);
    }
    assert!((last - 1.0).abs() < 1e-3);
    let tc = MagTempCompensator { t_ref_c: 25.0, c1_nt_per_c: 2.0, c2_nt_per_c2: 0.01 };
    assert!((tc.compensate(50021.0, 35.0) - 50000.0).abs() < 1e-9);

    let mut ekf = HybridTlNgNnEkf::new(42);
    // NaN measurement must be safely ignored
    assert_eq!(ekf.update(&[0.0; 18], &[0.0; 4], f64::NAN), 0.0);
    let mut rng = Rng64::new(7);
    let beta_true = [
        400.0, -300.0, 200.0, 100.0, -60.0, 80.0, -90.0, 50.0, 70.0,
        20.0, -10.0, 10.0, 15.0, -12.0, 14.0, -8.0, 18.0, -15.0,
    ];
    let mut post_sq = 0.0;
    let mut post_cnt = 0;
    for k in 0..3000 {
        let t = k as f64 * 0.1;
        let roll = 0.25 * (0.31 * t).sin();
        let pitch = 0.20 * (0.27 * t).cos();
        let yaw = 0.50 * (0.11 * t).sin() + 0.02 * t;
        let u = [
            pitch.cos() * yaw.cos(),
            roll.sin() * pitch.sin() * yaw.cos() - roll.cos() * yaw.sin(),
            roll.cos() * pitch.sin() * yaw.cos() + roll.sin() * yaw.sin(),
        ];
        let du = [0.05 * (0.3 * t).cos(), -0.04 * (0.2 * t).sin(), 0.03 * (0.4 * t).sin()];
        let reg = build_tl_regressor(u, du);
        let curr = (0.17 * t).sin() + 0.5 * (0.41 * t).cos();
        let nl_in = [u[0], u[1], u[2], curr];
        let mut y_true = 400.0 * (0.5 * (1.2 * u[0] - 0.8 * curr).tanh());
        for i in 0..18 {
            y_true += reg[i] * beta_true[i];
        }
        let innov = ekf.update(&reg, &nl_in, y_true + rng.normal(0.0, 1.5));
        if k >= 1500 {
            post_sq += innov * innov;
            post_cnt += 1;
        }
    }
    let rmse = (post_sq / post_cnt as f64).sqrt();
    assert!(rmse < 10.0, "TL+NN EKF RMSE = {}", rmse);
}

#[test]
fn test_m04_decentralized_fde_spoofing_readmission_and_staleness() {
    let mut fde = DecentralizedFde::new(9.21, 3);
    fde.upsert_subfilter_at(ModalityId::MagNav, [102.0, 198.0], 225.0, 1_000_000);
    fde.upsert_subfilter_at(ModalityId::TrnRadarAlt, [99.0, 201.0], 144.0, 1_000_000);
    fde.upsert_subfilter_at(ModalityId::AcousticTdoa, [100.2, 199.8], 4.0, 1_000_000);
    fde.upsert_subfilter_at(ModalityId::LeoSoop, [900.0, -400.0], 64.0, 1_000_000);

    let snap = fde.evaluate_epoch().expect("snapshot");
    assert!(snap.excluded_modalities.contains(&ModalityId::LeoSoop));
    assert!((snap.fused_pos[0] - 100.0).hypot(snap.fused_pos[1] - 200.0) < 3.0);

    // Readmission after 3 clean epochs
    for i in 1..=3 {
        fde.upsert_subfilter_at(ModalityId::LeoSoop, [101.0, 199.5], 64.0, 1_000_000 + i * 100_000);
        let _ = fde.evaluate_epoch();
    }
    let readmitted = fde.evaluate_epoch().expect("readmitted");
    assert!(readmitted.excluded_modalities.is_empty());

    // Staleness expiry: advance clock by 10 seconds while only MagNav keeps updating
    fde.upsert_subfilter_at(ModalityId::MagNav, [300.0, 200.0], 225.0, 12_000_000);
    fde.expire_stale(12_000_000);
    let after_stale = fde.evaluate_epoch().expect("stale");
    assert_eq!(after_stale.active_count, 1);
    assert!((after_stale.fused_pos[0] - 300.0).abs() < 1e-6);
}

#[test]
fn test_m05_pcrlb_gradient_weighted_planner() {
    let map = CrustalAnomalyMap::default_ridge_map();
    let straight: Vec<[f64; 2]> = (0..60).map(|i| [i as f64 * 200.0, 0.0]).collect();
    let opt = plan_gradient_weighted_path(&map, [0.0, 0.0], [11800.0, 0.0], 200.0, 0.8);
    assert!(map.evaluate_pcrlb(&opt, 1.0, 0.35) < map.evaluate_pcrlb(&straight, 1.0, 0.35) * 0.7);
}

#[test]
fn test_m06_ddil_aead_confidentiality_replay_and_bitflip() {
    let key = [0x42u8; 32];
    let mut tx = DdilSecureChannel::new(7, key, 16);
    let mut rx = DdilSecureChannel::new(7, key, 16);

    assert!(tx.enqueue_or_send(b"classified-pos-1", false).is_none());
    assert!(tx.enqueue_or_send(b"classified-pos-2", false).is_none());
    let burst = tx.flush_on_reconnect(10);
    assert_eq!(burst.len(), 2);

    // Confidentiality: ciphertext must NOT equal plaintext
    assert_ne!(burst[0].ciphertext.as_slice(), b"classified-pos-1");

    let pt0 = rx.open_frame(&burst[0]).expect("decrypt frame 0");
    assert_eq!(pt0.as_slice(), b"classified-pos-1");

    // Replay attack must fail
    assert!(rx.open_frame(&burst[0]).is_none());

    // Single-bit flip in ciphertext OR MAC tag must fail
    let mut flip_ct = burst[1].clone();
    flip_ct.ciphertext[3] ^= 0x01;
    assert!(rx.open_frame(&flip_ct).is_none());

    let mut flip_tag = burst[1].clone();
    flip_tag.mac_tag[15] ^= 0x80;
    assert!(rx.open_frame(&flip_tag).is_none());

    // Genuine frame 1 still opens cleanly
    assert_eq!(rx.open_frame(&burst[1]).expect("decrypt frame 1").as_slice(), b"classified-pos-2");
}

#[test]
fn test_m07_m08_m09_to_m16_all_verified() {
    // M07
    let arr = AcousticPerimeterArray::default_40m_diamond();
    let truth = [18.0, 24.0];
    let d0 = (truth[0] - arr.nodes[0][0]).hypot(truth[1] - arr.nodes[0][1]);
    let tdoa = [
        ((truth[0] - arr.nodes[1][0]).hypot(truth[1] - arr.nodes[1][1]) - d0) / 343.0,
        ((truth[0] - arr.nodes[2][0]).hypot(truth[1] - arr.nodes[2][1]) - d0) / 343.0,
        ((truth[0] - arr.nodes[3][0]).hypot(truth[1] - arr.nodes[3][1]) - d0) / 343.0,
    ];
    let (est, crlb) = arr.solve_tdoa(tdoa, [0.0, 0.0]);
    assert!((est[0] - truth[0]).hypot(est[1] - truth[1]) < 1e-2 && crlb < 0.05);
    assert!((estimate_onboard_aoa_bearing(0.0, 0.5 / 343.0, 0.5) - std::f64::consts::FRAC_PI_2).abs() < 1e-3);
    assert_eq!(classify_seismic_acoustic(0.35, 0.18, 5.0), SeismicTargetClass::HeavyVehicleOrTank);

    // M08
    let geom = PassiveLteGeometry::default_stadium_scale();
    let pos = [18.0, 22.0];
    let v_true = [6.5, -4.2];
    let d = geom.doppler_matrix(pos);
    let f = [
        d[0][0] * v_true[0] + d[0][1] * v_true[1],
        d[1][0] * v_true[0] + d[1][1] * v_true[1],
        d[2][0] * v_true[0] + d[2][1] * v_true[1],
    ];
    let (v_est, crlb_v) = geom.estimate_velocity(pos, f, 1.0).expect("vel");
    assert!((v_est[0] - v_true[0]).hypot(v_est[1] - v_true[1]) < 1e-6 && crlb_v < 0.30);
    assert!(late_fusion_drone_prob(-1.0, -5.0, 3.5, 18.0) > 0.90);

    // M09-M16
    let leo = LeoSoopFilter::new();
    assert!(leo.assess_fix(&LeoSoopFix { pos_2d: [0.0, 0.0], doppler_residual_hz: 1.0, multipath_glrt_stat: 2.0, visible_sats: 5 }).0);
    let mut csac = HoldoverClock::new(OscillatorClass::CsacHybrid);
    csac.enter_holdover();
    csac.advance(7200.0);
    assert!(csac.timing_drift_s() < 1e-6);

    let (h_true, slope) = dem_elevation_and_slope([200.0, 150.0]);
    assert!(adaptive_radar_alt_sigma(80.0, 0.35, 0.1, slope[0].hypot(slope[1]), 0.2) > adaptive_radar_alt_sigma(80.0, 0.0, 0.0, slope[0].hypot(slope[1]), 0.2));
    let (corr, _) = trn_position_correction([190.0, 145.0], h_true + 80.0, 80.0, 0.0, 0.0);
    assert!((corr[0] - 200.0).hypot(corr[1] - 150.0) < (190.0_f64 - 200.0).hypot(145.0 - 150.0));

    let silent = SwarmUwbRanging::new(EmconMode::SilentPassive);
    let peers = [SwarmPeerRange { peer_id: 2, peer_pos: [100.0, 0.0], peer_var_m2: 1.0, measured_range_m: 100.0, range_sigma_m: 0.2 }];
    assert_eq!(silent.fuse_peer_ranges([10.0, 0.0], 25.0, &peers).0, [10.0, 0.0]);

    let mut mai = ModelAidedIns::new(0.5);
    mai.update_wind([12.0, 2.0], [10.0, 0.0], 0.2);
    assert!(mai.pseudo_velocity_measurement(-0.15, 0.0, 0.0).0[0] > 2.5);

    assert!(HdgmSpaceWeatherPrior::new(12.0, -120.0, 23.0).storm_covariance_scale() > 3.0);

    let leaf = [0x11u8; 32];
    let root = sha256(&sha256(&leaf));
    let mut gate = OsNmaReadmissionGate::new(root, 20.0, 2);
    assert!(!gate.evaluate_gnss_fix([0x99u8; 32], 2, [0.0, 0.0], [0.0, 0.0]));
    assert!(!gate.evaluate_gnss_fix(leaf, 2, [0.0, 0.0], [0.0, 0.0]));
    assert!(gate.evaluate_gnss_fix(leaf, 2, [1.0, 1.0], [0.0, 0.0]));

    let stations = [
        ELoranStation { pos_m: [0.0, 0.0], asf_delay_s: 1e-6 },
        ELoranStation { pos_m: [500_000.0, 0.0], asf_delay_s: 1.2e-6 },
        ELoranStation { pos_m: [250_000.0, 400_000.0], asf_delay_s: 0.8e-6 },
    ];
    let tgt = [200_000.0, 150_000.0];
    let toa = [
        (tgt[0] - stations[0].pos_m[0]).hypot(tgt[1] - stations[0].pos_m[1]) / 299_792_458.0 + stations[0].asf_delay_s,
        (tgt[0] - stations[1].pos_m[0]).hypot(tgt[1] - stations[1].pos_m[1]) / 299_792_458.0 + stations[1].asf_delay_s,
        (tgt[0] - stations[2].pos_m[0]).hypot(tgt[1] - stations[2].pos_m[1]) / 299_792_458.0 + stations[2].asf_delay_s,
    ];
    let ep = solve_eloran_toa(&stations, toa, [180_000.0, 120_000.0]);
    assert!((ep[0] - tgt[0]).hypot(ep[1] - tgt[1]) < 1.0);
    assert!(diamond_vector_magnav_fim([0.05, 0.0], [0.0, 0.04], [0.02, 0.02], 0.5)[0][0] > 0.0);
    assert!(gravnav_update([0.0, 0.0], 12.0, 10.0, [1.5, 0.5], 0.5).1 < 1852.0);
    assert!(TacticalImuProfile::hrg_navigation().gyro_bias_instab_deg_per_hr < 0.01);
}

#[test]
fn test_full_engine_all_sensor_kinds_wired() {
    let mut eng = PntEngine::new(
        ProductSku::SkuCHeavyNaval,
        [0.0, 0.0, 100.0],
        [20.0, 0.0, 0.0],
        [0x55; 32],
        [0xAA; 32],
    );
    eng.enqueue(TimestampedMeasurement { timestamp_us: 50_000, kind: SensorKind::Imu, payload: [0.0, 0.0, 9.80665, 0.0, 0.0, 0.0], sigma_base: 0.1, confidence_gamma: 0.9 });
    eng.enqueue(TimestampedMeasurement { timestamp_us: 50_000, kind: SensorKind::MagNav, payload: [1.1, 0.0, 0.0, 0.0, 0.0, 0.0], sigma_base: 15.0, confidence_gamma: 0.8 });
    eng.enqueue(TimestampedMeasurement { timestamp_us: 50_000, kind: SensorKind::TrnRadarAlt, payload: [0.9, 0.1, 0.0, 0.0, 0.0, 0.0], sigma_base: 12.0, confidence_gamma: 0.8 });
    eng.enqueue(TimestampedMeasurement { timestamp_us: 50_000, kind: SensorKind::AcousticTdoa, payload: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0], sigma_base: 2.0, confidence_gamma: 0.9 });
    eng.enqueue(TimestampedMeasurement { timestamp_us: 50_000, kind: SensorKind::PassiveLteDoppler, payload: [20.1, 0.0, 0.0, 0.0, 0.0, 0.0], sigma_base: 0.25, confidence_gamma: 0.9 });
    eng.enqueue(TimestampedMeasurement { timestamp_us: 50_000, kind: SensorKind::ModelAidedIns, payload: [-0.2, 0.0, 0.0, 0.0, 0.0, 0.0], sigma_base: 1.8, confidence_gamma: 0.7 });
    eng.enqueue(TimestampedMeasurement { timestamp_us: 50_000, kind: SensorKind::GravNav, payload: [1.5, -0.5, 0.0, 0.0, 0.0, 0.0], sigma_base: 250.0, confidence_gamma: 0.7 });
    // High-multipath LEO-SoOP fix should be rejected by M09 GLRT before even entering FDE
    eng.enqueue(TimestampedMeasurement { timestamp_us: 50_000, kind: SensorKind::LeoSoop, payload: [999.0, 999.0, 25.0, 20.0, 4.0, 0.0], sigma_base: 8.5, confidence_gamma: 0.8 });

    let snap = eng.step_to(50_000).expect("engine snapshot");
    assert!(snap.excluded_modalities.is_empty());
    assert_eq!(snap.active_count, 4); // MagNav + TRN + Acoustic + GravNav (bad LEO rejected by GLRT)
    assert!((eng.inekf.pos_w[0] - 1.0).abs() < 1.0);
}
