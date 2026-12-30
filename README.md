# nibblx-pnt v2.0.1

Non-optical, jamming-resilient unified Positioning, Navigation, Timing (PNT), passive Counter-UAS (C-UAS), and DDIL tactical navigation core (`M01–M16`).

- **Zero external dependencies** (`std`-only Rust with `#![forbid(unsafe_code)]` + header-only C++20 embedded core).
- **Zero optical, event, or thermal cameras** anywhere in the architecture.
- **3 deployable SKUs** built on one unified core: `SKU-A` (Airborne Pod), `SKU-B` (Ground Perimeter Node), and `SKU-C` (Heavy/Naval Long-Horizon).
- **Bit-level hardened (`v2.0.1`)**: NaN/Inf SPI/CAN-FD sanitization, `SO(3)` Gram-Schmidt re-orthonormalization, IEEE CRC32 FRAM + TI TCAN1044 CAN-FD binary codec, domain-separated Encrypt-then-MAC AEAD (`K_enc != K_mac`) with anti-replay, FDE staleness expiry, and full 10-sensor `PntEngine` dispatch.

## Module Map (M01–M16)

| Module | File | Responsibility |
|---|---|---|
| **M01** | `src/m01_hardware_hal.rs` | `STM32H753VIT6` HAL: triple-IMU voting (`2× ICM-42688-P` + `1× BMI088`) with NaN/Inf guard, dual `BMP390` + `SRTM` HAG, `FM25V02A` FRAM CRC32 warm-start blob, TI `TCAN1044` CAN-FD binary codec (29-bit ext ID, 0–64B DLC, CRC32), dual-band RF (`2.4 GHz FHSS` + `865 MHz LoRa`) failover |
| **M02** | `src/m02_inekf_tpq.rs` | Left-Invariant EKF (`InEKF`) on Lie group `SE2(3)` with `SO(3)` Gram-Schmidt re-orthonormalization, covariance floor, `update_velocity()`, chronological Temporal Priority Queue (`TPQ`), and adaptive confidence-weighted covariance |
| **M03** | `src/m03_magnav_core.rs` | Dual `PNI RM3100` gradiometer + NASA `WAIC-UP` wavelet interference canceller + 42-state Tolles-Lawson + Natural Gradient `tanh` NN-EKF (Joseph-form + singularity guard) + Maxwell $\nabla \cdot \mathbf{B} = 0$ projection + Butterworth anti-aliasing + temp comp |
| **M04** | `src/m04_decentralized_fde.rs` | Decentralized Solution-Separation FDE: memoryless snapshot fusion, instant spoofed-sensor exclusion, hysteresis readmission, timestamped `expire_stale(now_us)`, Horizontal Protection Level (`HPL`) |
| **M05** | `src/m05_pcrlb_planner.rs` | Discrete PCRLB / FIM recursion + Gradient-Weighted A* trajectory planner over crustal anomaly maps |
| **M06** | `src/m06_ddil_security.rs` | DDIL store-and-forward ring queue + pure-Rust SHA-256 / HMAC-SHA256 domain-separated Encrypt-then-MAC AEAD (`K_enc != K_mac`, SHA-256 CTR cipher) + constant-time MAC & anti-replay |
| **M07** | `src/m07_acoustic_seismic.rs` | 4-node 40 m Acoustic MEMS TDOA Gauss-Newton solver & CRLB + 0.5 m onboard AOA bearing + 14/100 Hz seismic geophone target classifier |
| **M08** | `src/m08_passive_lte_radar.rs` | Passive bistatic LTE downlink Doppler geometry matrix $\mathbf{D}_k$ + CFAR detector + Acoustic/Radar late-fusion attention classifier |
| **M09** | `src/m09_leo_soop.rs` | Passive LEO-SoOP (Starlink NR NTN SSB/Doppler) + GLRT urban multipath outlier gating |
| **M10** | `src/m10_csac_timing.rs` | `CSAC` + Quartz hybrid holdover clock model (`<150 mW`, `<1 μs` at 3 h) vs `OCXO` and `TCXO` (wired into `AcousticTdoa` & `ELoran` variance in `PntEngine`) |
| **M11** | `src/m11_trn_radar_alt.rs` | Terrain-Referenced Navigation (`TRN`/`TERCOM`) + adaptive FMCW radar altimeter beam-footprint noise model |
| **M12** | `src/m12_swarm_uwb.rs` | Cooperative swarm P2P UWB ranging with `EMCON` silent-passive auto-mute policy gate |
| **M13** | `src/m13_model_aided_ins.rs` | Model-Aided INS (6-DOF aerodynamic drag & wind estimator for total blackout holdover) |
| **M14** | `src/m14_hdgm_space_weather.rs` | NOAA `HDGM-RT` (`DIFI-7` diurnal + `Dst` storm index) prior & storm covariance inflation |
| **M15** | `src/m15_osnma_gate.rs` | Galileo `OS-NMA` cryptographic TESLA hash-chain + FDE consistency gate for GNSS readmission |
| **M16** | `src/m16_long_horizon_tier.rs` | `SKU-C` Heavy/Naval tier: `eLoran` (90–110 kHz TOA/ASF), Chip-scale Diamond Vector MagNav FIM, `GravNav`, tactical FOG/HRG IMU profiles |

## Quick Build & Verification

```bash
# Run all gates: Rust (0 warnings, 8/8 deep bit-level tests) + C++20 (ASan/UBSan 5/5) + Python v2.0 physics suite
make test

# Run release diagnostics CLI
./target/release/nibblx-pnt
```

## Hardware & Deployment Files
- `hardware/hwdef_nibblx_pnt.dat` — ArduPilot `STM32H753VIT6` (`45×45 mm`, 6-layer non-Chinese BOM) hardware definition
- `cpp/include/nibblx_pnt_core.hpp` — Header-only C++20 embedded core for flight controller / companion integration
- `deploy/Dockerfile`, `deploy/nibblx-pnt.service`, `deploy/sbom.cdx.json`, `.github/workflows/ci.yml`
- `docs/NIBBLX_PNT_v2_Architecture_Blueprint.md` — Full v2.0.1 system architecture & verified mathematical benchmarks
