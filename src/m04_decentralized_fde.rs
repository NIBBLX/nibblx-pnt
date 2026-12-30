//! M04: Decentralized Solution-Separation Fault Detection, Exclusion & Readmission (FDE)
//! - Independent per-modality sub-filters with timestamped staleness expiry
//! - Memoryless snapshot fusion (zero filter memory poisoning under spoofing)
//! - Horizontal Protection Level (HPL) and hysteresis-gated readmission

use crate::math::Vec2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModalityId {
    MagNav,
    TrnRadarAlt,
    AcousticTdoa,
    PassiveLte,
    LeoSoop,
    SwarmUwb,
    ELoran,
    GravNav,
    GnssAuth,
}

#[derive(Clone, Debug)]
pub struct SubFilterSolution {
    pub id: ModalityId,
    pub pos_2d: Vec2,
    pub var_2d: f64,
    pub last_update_us: u64,
    pub active: bool,
    pub excluded: bool,
    pub healthy_streak: u32,
}

#[derive(Clone, Debug)]
pub struct FdeSnapshotResult {
    pub fused_pos: Vec2,
    pub fused_var: f64,
    pub hpl_m: f64,
    pub excluded_modalities: Vec<ModalityId>,
    pub active_count: usize,
}

#[derive(Clone, Debug)]
pub struct DecentralizedFde {
    pub subfilters: Vec<SubFilterSolution>,
    pub separation_chi2_thresh: f64,
    pub readmit_clean_epochs: u32,
    pub max_stale_us: u64,
}

impl DecentralizedFde {
    pub fn new(separation_chi2_thresh: f64, readmit_clean_epochs: u32) -> Self {
        Self {
            subfilters: Vec::new(),
            separation_chi2_thresh,
            readmit_clean_epochs,
            max_stale_us: 5_000_000, // 5 s default staleness expiry
        }
    }

    pub fn upsert_subfilter(&mut self, id: ModalityId, pos_2d: Vec2, var_2d: f64) {
        self.upsert_subfilter_at(id, pos_2d, var_2d, 0);
    }

    pub fn upsert_subfilter_at(&mut self, id: ModalityId, pos_2d: Vec2, var_2d: f64, now_us: u64) {
        if !pos_2d[0].is_finite() || !pos_2d[1].is_finite() || !var_2d.is_finite() || var_2d <= 0.0 {
            return;
        }
        if let Some(sf) = self.subfilters.iter_mut().find(|s| s.id == id) {
            sf.pos_2d = pos_2d;
            sf.var_2d = var_2d.max(1e-4);
            sf.last_update_us = now_us;
            sf.active = true;
        } else {
            self.subfilters.push(SubFilterSolution {
                id,
                pos_2d,
                var_2d: var_2d.max(1e-4),
                last_update_us: now_us,
                active: true,
                excluded: false,
                healthy_streak: 0,
            });
        }
    }

    /// Expire modalities that have gone silent beyond `max_stale_us` (e.g., exiting acoustic perimeter).
    pub fn expire_stale(&mut self, now_us: u64) {
        for sf in &mut self.subfilters {
            if sf.active && sf.last_update_us > 0 && now_us.saturating_sub(sf.last_update_us) > self.max_stale_us {
                sf.active = false;
            }
        }
    }

    fn fuse_subset(&self, skip_idx: Option<usize>) -> Option<(Vec2, f64)> {
        let mut w_sum = 0.0;
        let mut x_sum = 0.0;
        let mut y_sum = 0.0;
        for (idx, sf) in self.subfilters.iter().enumerate() {
            if Some(idx) == skip_idx || !sf.active || sf.excluded {
                continue;
            }
            let w = 1.0 / sf.var_2d;
            w_sum += w;
            x_sum += w * sf.pos_2d[0];
            y_sum += w * sf.pos_2d[1];
        }
        if w_sum <= 0.0 {
            return None;
        }
        Some(([x_sum / w_sum, y_sum / w_sum], 1.0 / w_sum))
    }

    pub fn evaluate_epoch(&mut self) -> Option<FdeSnapshotResult> {
        if let Some((trusted_pos, trusted_var)) = self.fuse_subset(None) {
            for sf in &mut self.subfilters {
                if sf.active && sf.excluded {
                    let dx = sf.pos_2d[0] - trusted_pos[0];
                    let dy = sf.pos_2d[1] - trusted_pos[1];
                    let d2 = (dx * dx + dy * dy) / (sf.var_2d + trusted_var);
                    if d2 <= self.separation_chi2_thresh * 0.6 {
                        sf.healthy_streak += 1;
                        if sf.healthy_streak >= self.readmit_clean_epochs {
                            sf.excluded = false;
                            sf.healthy_streak = 0;
                        }
                    } else {
                        sf.healthy_streak = 0;
                    }
                }
            }
        }

        loop {
            let active_indices: Vec<usize> = self
                .subfilters
                .iter()
                .enumerate()
                .filter(|(_, s)| s.active && !s.excluded)
                .map(|(i, _)| i)
                .collect();
            if active_indices.len() < 3 {
                break;
            }

            let mut worst_idx = None;
            let mut worst_stat = self.separation_chi2_thresh;

            for &i in &active_indices {
                if let Some((sub_pos, sub_var)) = self.fuse_subset(Some(i)) {
                    let sf = &self.subfilters[i];
                    let dx = sf.pos_2d[0] - sub_pos[0];
                    let dy = sf.pos_2d[1] - sub_pos[1];
                    let stat = (dx * dx + dy * dy) / (sf.var_2d + sub_var);
                    if stat > worst_stat {
                        worst_stat = stat;
                        worst_idx = Some(i);
                    }
                }
            }

            if let Some(bad) = worst_idx {
                self.subfilters[bad].excluded = true;
                self.subfilters[bad].healthy_streak = 0;
            } else {
                break;
            }
        }

        let (fused_pos, fused_var) = self.fuse_subset(None)?;
        let hpl_m = 5.33 * (2.0 * fused_var).sqrt();
        let excluded_modalities = self
            .subfilters
            .iter()
            .filter(|s| s.active && s.excluded)
            .map(|s| s.id)
            .collect();
        let active_count = self
            .subfilters
            .iter()
            .filter(|s| s.active && !s.excluded)
            .count();

        Some(FdeSnapshotResult {
            fused_pos,
            fused_var,
            hpl_m,
            excluded_modalities,
            active_count,
        })
    }
}
