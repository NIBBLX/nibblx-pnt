# nibblx-pnt v2.0.1

[[https://github.com/NIBBLX/nibblx-pnt/actions/workflows/ci.yml/badge.svg]](https://github.com/NIBBLX/nibblx-pnt/actions/workflows/ci.yml)


> **Full Technical Deck:** [NIBBLX-PNT v2.0.1 Complete Presentation (10-Slide PDF)](docs/NIBBLX_PNT_v2.0.1_Complete_Presentation.pdf) | [v2.0.1 Release Assets](https://github.com/NIBBLX/nibblx-pnt/releases/tag/v2.0.1)

Non-optical, jamming-resilient unified Positioning, Navigation, Timing (PNT), passive Counter-UAS (C-UAS), and DDIL tactical navigation core (`M01–M16`).

- **Zero external dependencies:** `std`-only Rust (`#![forbid(unsafe_code)]`) + header-only C++20 embedded core.
- **Zero optical, event, or thermal cameras** anywhere in the architecture.
- **Bit-level hardened (`v2.0.1`):** NaN/Inf SPI/CAN-FD sanitization, periodic `SO(3)` Gram-Schmidt re-orthonormalization (`< 1e-12` over 10k steps), IEEE CRC32 FRAM + TI `TCAN1044` CAN-FD binary codec, domain-separated Encrypt-then-MAC AEAD (`K_enc != K_mac`) with anti-replay, FDE staleness expiry, and full 10-sensor `PntEngine` dispatch.

## Deployable SKUs

| SKU | Target Platform | Active Modules | Power / Mass |
|---|---|---|---|
| **SKU-A (Airborne Pod)** | Tactical UAVs / Loitering Munitions (`45×45 mm` STM32H753VIT6 + Companion) | `M01–M06`, `M08–M15`, onboard 0.5 m AOA (`M07`) | `< 4.5 W`, `< 85 g` |
| **SKU-B (Ground Perimeter)** | Passive C-UAS Perimeter Node (40 m MEMS diamond + Seismic + Passive LTE/Radar) | `M01`, `M04`, `M06–M10`, `M15` | `< 6.0 W` |
| **SKU-C (Heavy / Naval)** | Maritime, Armored & High-Altitude Long-Horizon | All `M01–M16` (`eLoran`, Diamond Vector MagNav, `GravNav`, FOG/HRG IMU) | `< 18 W` |

## Verified Test Gates (Local WSL + CI)

- **Rust (`RUSTFLAGS="-D warnings"`, `#![forbid(unsafe_code)]`):** `8/8` bit-level integration tests PASS, `0` warnings, release build `0.23s`.
- **Release CLI (`./target/release/nibblx-pnt`):** `Status: READY` — `[M05 PCRLB] 44.04 m -> 2.76 m (60 waypoints)`, `[M10 Clock 1h] TCXO 3096.0 us vs CSAC 0.325 us`, `[M02/M04 Engine] Fused (2.00, -0.00) m | HPL: 16.46 m | Excluded: [LeoSoop]`.
- **C++20 Core (`-Wall -Wextra -Werror -fsanitize=address,undefined`):** `5/5 PASS` (`WAIC-UP RMSE = 0.000710046 nT`, `FDE HPL = 14.7434 m`, NaN/Inf quarantine PASS).
- **Python Physics & Adversarial Suites:** `11/11 PASS` (`v1.0` 7/7 + `v2.0` 4/4).

## Verified Mathematical & Adversarial Benchmarks

### 1. Core PNT, Jamming & Holdover Results

| Test Suite | Baseline / Uncompensated | `nibblx-pnt` v2.0.1 Verified Result | Gain / Margin |
|---|---|---|---|
| **RF Jamming (10 W / 40 dBm @ 10 km)** | GPS L1 (`1.575 GHz`, `-130 dBm`): `J/S +53.6 dB` (JAMMED) | LEO Ku (`11.30 GHz`): `J/S +1.5 dB` (`+17.11 dB` FSPL edge); LTE (200 m): `-55.0 dB`; MagNav & Acoustic: `-inf dB` | Jam-immune core |
| **Dual-Mag WAIC-UP (350 nT ESC Noise)** | Raw Single-Mag RMSE: `255.01 nT` | Dual-Mag RMSE: `0.66 nT` (`k_est = 0.3499` vs true `0.350`) | `99.74%` suppression |
| **Online TL + NG-NN EKF (600 s @ 10 Hz)** | Raw: `686.72 nT` / TL-Only: `130.16 nT` | Hybrid TL+NN (`Nh=4`, 42 states, Joseph-form): `2.07 nT` (`1` outlier gated) | `98.4%` vs TL-only |
| **Maxwell `div B = 0` Projection** | Mean `\|div B\|`: `0.1148 nT/m`; RMSE: `0.2340 nT/m` | Mean `\|div B\|`: `0.0000 nT/m` (exact); RMSE: `0.1711 nT/m` | `26.9%` RMSE drop |
| **PCRLB / FIM Trajectory (12 km)** | Straight path (`12.00 km`): `21.75 m` | Ridge-flank (`12.48 km`, `+4.0%` length): `6.12 m` | `71.9%` bound drop |
| **1h Holdover Drift (No GNSS 1PPS)** | TCXO: `3096.00 us` (`928.2 km` RF err) / OCXO: `2.45 us` (`733.9 m`) | CSAC Hybrid: `0.325 us` (`97.5 m` RF err) | `9,526x` vs TCXO |
| **3h Holdover Drift (No GNSS 1PPS)** | TCXO: `17064.00 us` (`5,115.7 km`) / OCXO: `11.23 us` (`3,367.3 m`) | CSAC Hybrid: `0.984 us` (`294.9 m` RF err) | `< 1 us` at 3 h |
| **Decentralized FDE vs Centralized KF (300 m Spoof)** | Centralized KF poisoned to `119.18 m` | Excludes `LEO-SoOP(SPOOF)` (`stat = 2650.3 > 9.21`); holds `0.28 m` (`HPL = 14.74 m`) | Zero poisoning |
| **Cooperative Swarm UWB (3 Peers, `sigma = 0.25 m`)** | Pre-UWB INS drift: `15.00 m` | Post-UWB error: `0.01 m` (`EMCON` silent mode auto-mutes TX) | `1,500x` tighten |

### 2. Passive C-UAS & Unified Async Fusion Results

- **Acoustic MEMS TDOA CRLB (4-node 40 m perimeter, `50 us` jitter):** `0.017 m` (@ 10 m), `0.020 m` (@ 25 m), `0.055 m` (@ 50 m), `0.373 m` (@ 100 m); compact `0.5 m` onboard array (@ 50 m): `1.39 deg` AOA bearing CRLB.
- **Passive Bistatic LTE Doppler (`1.85 / 1.87 GHz`):** `0.162 m/s` range-rate res (2 Hz bin), geometry matrix condition number `2.92`, instantaneous 2D velocity CRLB RMSE `0.237 m/s`.
- **Unified Async Multi-Rate Fusion (`600 s`, `12.0 km`, `100%` GPS jam + `70%` DDIL loss; `MagNav=6000`, `Acoustic=301`, `LEO-SoOP=175`):**
  - Unaided INS: `924.45 m` RMSE (`2053.83 m` max)
  - MagNav-Only Adaptive EKF: `111.24 m` RMSE (`267.27 m` max)
  - Unified Fusion (Fixed Noise): `88.25 m` RMSE (`150.04 m` max)
  - **Unified Fusion (Adaptive TPQ):** **`79.60 m` RMSE** (`202.68 m` max) — **`11.6x` lower RMSE vs INS**, **`28.4%` vs MagNav-Only**, **`9.8%` vs Fixed-Noise**.

## Module Map (M01–M16)

| Module | File | Responsibility |
|---|---|---|
| **M01** | `src/m01_hardware_hal.rs` | `STM32H753VIT6` HAL: triple-IMU voting (`2× ICM-42688-P` + `1× BMI088`) with NaN/Inf guard, dual `BMP390` + `SRTM` HAG, `FM25V02A` FRAM CRC32 warm-start blob, TI `TCAN1044` CAN-FD binary codec (29-bit ext ID, 0–64B DLC, CRC32), dual-band RF (`2.4 GHz FHSS` + `865 MHz LoRa`) failover |
| **M02** | `src/m02_inekf_tpq.rs` | Left-Invariant EKF (`InEKF`) on Lie group `SE2(3)` with `SO(3)` Gram-Schmidt re-orthonormalization, covariance floor, `update_velocity()`, chronological Temporal Priority Queue (`TPQ`), and adaptive confidence-weighted covariance |
| **M03** | `src/m03_magnav_core.rs` | Dual `PNI RM3100` gradiometer + NASA `WAIC-UP` wavelet interference canceller + 42-state Tolles-Lawson + Natural Gradient `tanh` NN-EKF (Joseph-form + singularity guard) + Maxwell div-free projection + Butterworth anti-aliasing + temp comp |
| **M04** | `src/m04_decentralized_fde.rs` | Decentralized Solution-Separation FDE: memoryless snapshot fusion, instant spoofed-sensor exclusion, hysteresis readmission, timestamped `expire_stale(now_us)`, Horizontal Protection Level (`HPL`) |
| **M05** | `src/m05_pcrlb_planner.rs` | Discrete PCRLB / FIM recursion + Gradient-Weighted A* trajectory planner over crustal anomaly maps |
| **M06** | `src/m06_ddil_security.rs` | DDIL store-and-forward ring queue + pure-Rust SHA-256 / HMAC-SHA256 domain-separated Encrypt-then-MAC AEAD (`K_enc != K_mac`, SHA-256 CTR cipher) + constant-time MAC & anti-replay |
| **M07** | `src/m07_acoustic_seismic.rs` | 4-node 40 m Acoustic MEMS TDOA Gauss-Newton solver & CRLB + 0.5 m onboard AOA bearing + 14/100 Hz seismic geophone target classifier |
| **M08** | `src/m08_passive_lte_radar.rs` | Passive bistatic LTE downlink Doppler geometry matrix + CFAR detector + Acoustic/Radar late-fusion attention classifier |
| **M09** | `src/m09_leo_soop.rs` | Passive LEO-SoOP (Starlink NR NTN SSB/Doppler) + GLRT urban multipath outlier gating |
| **M10** | `src/m10_csac_timing.rs` | `CSAC` + Quartz hybrid holdover clock model (`<150 mW`, `<1 us` at 3 h) vs `OCXO` and `TCXO` |
| **M11** | `src/m11_trn_radar_alt.rs` | Terrain-Referenced Navigation (`TRN`/`TERCOM`) + adaptive FMCW radar altimeter beam-footprint noise model |
| **M12** | `src/m12_swarm_uwb.rs` | Cooperative swarm P2P UWB ranging with `EMCON` silent-passive auto-mute policy gate |
| **M13** | `src/m13_model_aided_ins.rs` | Model-Aided INS (6-DOF aerodynamic drag & wind estimator for total blackout holdover) |
| **M14** | `src/m14_hdgm_space_weather.rs` | NOAA `HDGM-RT` (`DIFI-7` diurnal + `Dst` storm index) prior & storm covariance inflation |
| **M15** | `src/m15_osnma_gate.rs` | Galileo `OS-NMA` cryptographic TESLA hash-chain + FDE consistency gate for GNSS readmission |
| **M16** | `src/m16_long_horizon_tier.rs` | `SKU-C` Heavy/Naval tier: `eLoran` (90–110 kHz TOA/ASF), Chip-scale Diamond Vector MagNav FIM, `GravNav`, tactical FOG/HRG IMU profiles |

## Quick Build & Verification

```bash
# Run all core gates: Rust (0 warnings, 8/8 bit-level tests) + C++20 (ASan/UBSan 5/5) + Python v2.0
make test

# Run release diagnostics CLI
./target/release/nibblx-pnt

# Run Python v1.0 physics baseline
python3 verification/unified_pnt_math_sim_v1.py
```

## Hardware & Deployment Files

- `hardware/hwdef_nibblx_pnt.dat` — ArduPilot `STM32H753VIT6` (`45×45 mm`, 6-layer non-Chinese BOM) hardware definition
- `cpp/include/nibblx_pnt_core.hpp` — Header-only C++20 embedded core (`5/5` ASan/UBSan pass)
- `deploy/Dockerfile`, `deploy/nibblx-pnt.service`, `deploy/sbom.cdx.json`, `.github/workflows/ci.yml`
- `docs/NIBBLX_PNT_v2_Architecture_Blueprint.md` — Full `v2.0.1` system architecture & mathematical references

## License

Licensed under the **NIBBLX Source-Available Evaluation License v1.0** (`LicenseRef-NIBBLX-Evaluation-1.0`). See [`LICENSE`](LICENSE) for full terms.
