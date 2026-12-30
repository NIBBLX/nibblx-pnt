//! M12: Cooperative Swarm P2P UWB Ranging with EMCON Auto-Mute Policy Gate
//! Source: Wang et al., Drones 10(5):355 (2026) — Distributed UWB cooperative localization (<0.85 m RMSE)

use crate::math::Vec2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EmconMode {
    NormalActive,
    SilentPassive, // Zero RF emission: UWB ranging TX automatically muted
}

#[derive(Clone, Copy, Debug)]
pub struct SwarmPeerRange {
    pub peer_id: u16,
    pub peer_pos: Vec2,
    pub peer_var_m2: f64,
    pub measured_range_m: f64,
    pub range_sigma_m: f64,
}

#[derive(Clone, Debug)]
pub struct SwarmUwbRanging {
    pub emcon_mode: EmconMode,
    pub max_range_m: f64,
}

impl SwarmUwbRanging {
    pub fn new(emcon_mode: EmconMode) -> Self {
        Self {
            emcon_mode,
            max_range_m: 250.0,
        }
    }

    pub fn tx_permitted(&self) -> bool {
        self.emcon_mode == EmconMode::NormalActive
    }

    /// Distributed EKF scalar range update from peer drones (silently skipped if EMCON silent).
    pub fn fuse_peer_ranges(&self, prior_pos: Vec2, prior_var_m2: f64, peers: &[SwarmPeerRange]) -> (Vec2, f64) {
        if !self.tx_permitted() || peers.is_empty() {
            return (prior_pos, prior_var_m2);
        }
        let mut pos = prior_pos;
        let mut var = prior_var_m2;
        for peer in peers {
            if peer.measured_range_m <= 0.1 || peer.measured_range_m > self.max_range_m {
                continue;
            }
            let dx = pos[0] - peer.peer_pos[0];
            let dy = pos[1] - peer.peer_pos[1];
            let pred_r = dx.hypot(dy).max(1e-3);
            let ux = dx / pred_r;
            let uy = dy / pred_r;

            let innov = peer.measured_range_m - pred_r;
            let r_eff = peer.range_sigma_m * peer.range_sigma_m + peer.peer_var_m2;
            let s = var + r_eff;
            // Innovation gate (3-sigma)
            if innov * innov > 9.0 * s {
                continue;
            }
            let k = var / s;
            pos[0] += k * innov * ux;
            pos[1] += k * innov * uy;
            var *= 1.0 - 0.5 * k; // conservative isotropic variance contraction
        }
        (pos, var.max(0.05))
    }
}
