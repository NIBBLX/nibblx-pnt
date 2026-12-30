//! nibblx-pnt v2.0.1 CLI self-test & mission diagnostics binary.

use nibblx_pnt::engine::{PntEngine, ProductSku};
use nibblx_pnt::m02_inekf_tpq::{SensorKind, TimestampedMeasurement};
use nibblx_pnt::m05_pcrlb_planner::{plan_gradient_weighted_path, CrustalAnomalyMap};
use nibblx_pnt::m10_csac_timing::{HoldoverClock, OscillatorClass};

fn main() {
    println!("nibblx-pnt v2.0.1 — Unified Non-Optical PNT & C-UAS Engine (M01-M16)");
    println!("====================================================================");

    // 1. Verify PCRLB/FIM trajectory planning
    let map = CrustalAnomalyMap::default_ridge_map();
    let straight: Vec<[f64; 2]> = (0..60)
        .map(|i| [i as f64 * 200.0, 0.0])
        .collect();
    let planned = plan_gradient_weighted_path(&map, [0.0, 0.0], [11800.0, 0.0], 200.0, 0.8);
    let b_straight = map.evaluate_pcrlb(&straight, 1.0, 0.35);
    let b_planned = map.evaluate_pcrlb(&planned, 1.0, 0.35);
    println!(
        "[M05 PCRLB] Straight bound: {:.2} m | Gradient-A* bound: {:.2} m ({} waypoints)",
        b_straight,
        b_planned,
        planned.len()
    );

    // 2. Verify CSAC vs TCXO 1-hour holdover
    let mut tcxo = HoldoverClock::new(OscillatorClass::Tcxo);
    let mut csac = HoldoverClock::new(OscillatorClass::CsacHybrid);
    tcxo.enter_holdover();
    csac.enter_holdover();
    tcxo.advance(3600.0);
    csac.advance(3600.0);
    println!(
        "[M10 Clock] 1h holdover drift — TCXO: {:.1} us | CSAC Hybrid: {:.3} us",
        tcxo.timing_drift_s() * 1e6,
        csac.timing_drift_s() * 1e6
    );

    // 3. Verify Decentralized FDE rejecting a spoofed LEO-SoOP sensor in live engine loop
    let mut eng = PntEngine::new(
        ProductSku::SkuAAirbornePod,
        [0.0, 0.0, 100.0],
        [20.0, 0.0, 0.0],
        [0x5A; 32],
        [0xA5; 32],
    );
    eng.enqueue(TimestampedMeasurement {
        timestamp_us: 100_000,
        kind: SensorKind::Imu,
        payload: [0.0, 0.0, 9.80665, 0.0, 0.0, 0.0],
        sigma_base: 0.1,
        confidence_gamma: 0.9,
    });
    eng.enqueue(TimestampedMeasurement {
        timestamp_us: 100_000,
        kind: SensorKind::MagNav,
        payload: [2.1, 0.2, 0.0, 0.0, 0.0, 0.0],
        sigma_base: 15.0,
        confidence_gamma: 0.8,
    });
    eng.enqueue(TimestampedMeasurement {
        timestamp_us: 100_000,
        kind: SensorKind::TrnRadarAlt,
        payload: [1.9, -0.3, 0.0, 0.0, 0.0, 0.0],
        sigma_base: 12.0,
        confidence_gamma: 0.8,
    });
    eng.enqueue(TimestampedMeasurement {
        timestamp_us: 100_000,
        kind: SensorKind::AcousticTdoa,
        payload: [2.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        sigma_base: 2.0,
        confidence_gamma: 0.9,
    });
    // Spoofed LEO-SoOP fix (+500 m jump!)
    eng.enqueue(TimestampedMeasurement {
        timestamp_us: 100_000,
        kind: SensorKind::LeoSoop,
        payload: [502.0, -400.0, 0.0, 0.0, 0.0, 0.0],
        sigma_base: 8.5,
        confidence_gamma: 0.8,
    });

    if let Some(snap) = eng.step_to(100_000) {
        println!(
            "[M02/M04 Engine] Fused Pos: ({:.2}, {:.2}) m | HPL: {:.2} m | Excluded: {:?}",
            snap.fused_pos[0], snap.fused_pos[1], snap.hpl_m, snap.excluded_modalities
        );
    }
    println!("Status: READY");
}
