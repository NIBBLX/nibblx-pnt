//! M15: Galileo OS-NMA Cryptographic GNSS Readmission Gate
//! Prevents post-jamming spoofing by requiring TESLA hash-chain authentication + FDE consistency
//! before readmitting GNSS into the navigation solution.

use crate::m06_ddil_security::{ct_eq_32, sha256};
use crate::math::Vec2;

#[derive(Clone, Debug)]
pub struct OsNmaReadmissionGate {
    pub root_key: [u8; 32],
    pub max_fde_discrepancy_m: f64,
    pub consecutive_auth_required: u32,
    pub auth_streak: u32,
    pub gnss_admitted: bool,
}

impl OsNmaReadmissionGate {
    pub fn new(root_key: [u8; 32], max_fde_discrepancy_m: f64, consecutive_auth_required: u32) -> Self {
        Self {
            root_key,
            max_fde_discrepancy_m,
            consecutive_auth_required: consecutive_auth_required.max(2),
            auth_streak: 0,
            gnss_admitted: false,
        }
    }

    /// Verify that `sha256^steps(candidate_key) == root_key` (TESLA one-way chain)
    /// and that GNSS position agrees with the independent unjammable FDE solution.
    pub fn evaluate_gnss_fix(
        &mut self,
        candidate_key: [u8; 32],
        chain_steps: u32,
        gnss_pos: Vec2,
        fde_pos: Vec2,
    ) -> bool {
        if chain_steps == 0 || chain_steps > 64 {
            self.auth_streak = 0;
            self.gnss_admitted = false;
            return false;
        }
        let mut cur = candidate_key;
        for _ in 0..chain_steps {
            cur = sha256(&cur);
        }
        let crypto_ok = ct_eq_32(&cur, &self.root_key);
        let dist = (gnss_pos[0] - fde_pos[0]).hypot(gnss_pos[1] - fde_pos[1]);
        let geom_ok = dist <= self.max_fde_discrepancy_m;

        if crypto_ok && geom_ok {
            self.auth_streak += 1;
            if self.auth_streak >= self.consecutive_auth_required {
                self.gnss_admitted = true;
            }
        } else {
            self.auth_streak = 0;
            self.gnss_admitted = false;
        }
        self.gnss_admitted
    }
}
