//! M05: Discrete PCRLB / FIM Trajectory Optimization & Gradient-Weighted A* Planner
//! Source: arXiv:2609.27553v1 (Optimal Trajectory Generation for Improved Magnetic Navigation)

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use crate::math::{mat2_inv, Mat2, Vec2};

#[derive(Clone, Copy, Debug)]
pub struct MagneticDipole {
    pub x_m: f64,
    pub y_m: f64,
    pub amp_nt: f64,
    pub sigma_m: f64,
}

#[derive(Clone, Debug)]
pub struct CrustalAnomalyMap {
    pub dipoles: Vec<MagneticDipole>,
    pub bg_grad_nt_per_m: f64,
}

impl CrustalAnomalyMap {
    pub fn default_ridge_map() -> Self {
        Self {
            dipoles: vec![
                MagneticDipole {
                    x_m: 3500.0,
                    y_m: 2200.0,
                    amp_nt: 240.0,
                    sigma_m: 700.0,
                },
                MagneticDipole {
                    x_m: 6500.0,
                    y_m: 1900.0,
                    amp_nt: -260.0,
                    sigma_m: 650.0,
                },
                MagneticDipole {
                    x_m: 9200.0,
                    y_m: 2100.0,
                    amp_nt: 220.0,
                    sigma_m: 700.0,
                },
            ],
            bg_grad_nt_per_m: 0.001,
        }
    }

    pub fn field_and_grad(&self, x: f64, y: f64) -> (f64, Vec2) {
        let mut val = 0.0;
        let mut gx = self.bg_grad_nt_per_m;
        let mut gy = self.bg_grad_nt_per_m;
        for d in &self.dipoles {
            let dx = x - d.x_m;
            let dy = y - d.y_m;
            let s2 = d.sigma_m * d.sigma_m;
            let env = d.amp_nt * (-(dx * dx + dy * dy) / (2.0 * s2)).exp();
            val += env;
            gx += env * (-dx / s2);
            gy += env * (-dy / s2);
        }
        (val, [gx, gy])
    }

    /// Evaluate discrete PCRLB position bound sqrt(tr(J_N^-1)) along a 2D waypoint path.
    pub fn evaluate_pcrlb(&self, path: &[Vec2], sigma_b_nt: f64, q_pos_m: f64) -> f64 {
        let mut j_mat: Mat2 = [[1.0 / 2500.0, 0.0], [0.0, 1.0 / 2500.0]]; // 50 m initial std
        let r_inv = 1.0 / (sigma_b_nt * sigma_b_nt);
        let q2 = q_pos_m * q_pos_m;

        for &[x, y] in path {
            let (_, [gx, gy]) = self.field_and_grad(x, y);
            let p_prev = mat2_inv(&j_mat).unwrap_or([[2500.0, 0.0], [0.0, 2500.0]]);
            let p_pred: Mat2 = [[p_prev[0][0] + q2, p_prev[0][1]], [p_prev[1][0], p_prev[1][1] + q2]];
            let j_pred = mat2_inv(&p_pred).unwrap_or([[1e-6, 0.0], [0.0, 1e-6]]);
            j_mat = [
                [j_pred[0][0] + gx * gx * r_inv, j_pred[0][1] + gx * gy * r_inv],
                [j_pred[1][0] + gy * gx * r_inv, j_pred[1][1] + gy * gy * r_inv],
            ];
        }
        let p_final = mat2_inv(&j_mat).unwrap_or([[1e6, 0.0], [0.0, 1e6]]);
        (p_final[0][0] + p_final[1][1]).max(0.0).sqrt()
    }
}

#[derive(Clone, Copy)]
struct AStarNode {
    cell: (i32, i32),
    f_cost: f64,
}
impl PartialEq for AStarNode {
    fn eq(&self, other: &Self) -> bool {
        self.cell == other.cell
    }
}
impl Eq for AStarNode {}
impl Ord for AStarNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_cost
            .partial_cmp(&self.f_cost)
            .unwrap_or(Ordering::Equal)
    }
}
impl PartialOrd for AStarNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Stage-1 Gradient-Weighted A* planner (arXiv:2609.27553v1):
/// Edge cost = step_len * (1.0 - reward_weight * min(||grad B|| / grad_scale, 0.65)).
pub fn plan_gradient_weighted_path(
    map: &CrustalAnomalyMap,
    start: Vec2,
    goal: Vec2,
    grid_res_m: f64,
    reward_weight: f64,
) -> Vec<Vec2> {
    let to_cell = |p: Vec2| ((p[0] / grid_res_m).round() as i32, (p[1] / grid_res_m).round() as i32);
    let to_pos = |c: (i32, i32)| [c.0 as f64 * grid_res_m, c.1 as f64 * grid_res_m];

    let s_cell = to_cell(start);
    let g_cell = to_cell(goal);
    let min_x = s_cell.0.min(g_cell.0) - 5;
    let max_x = s_cell.0.max(g_cell.0) + 5;
    let min_y = s_cell.1.min(g_cell.1) - 12;
    let max_y = s_cell.1.max(g_cell.1) + 12;

    let mut open = BinaryHeap::new();
    let mut g_score: HashMap<(i32, i32), f64> = HashMap::new();
    let mut came_from: HashMap<(i32, i32), (i32, i32)> = HashMap::new();

    g_score.insert(s_cell, 0.0);
    open.push(AStarNode {
        cell: s_cell,
        f_cost: 0.0,
    });

    let dirs = [
        (1, 0),
        (-1, 0),
        (0, 1),
        (0, -1),
        (1, 1),
        (1, -1),
        (-1, 1),
        (-1, -1),
    ];

    while let Some(cur) = open.pop() {
        if cur.cell == g_cell {
            let mut path = Vec::new();
            let mut c = g_cell;
            path.push(to_pos(c));
            while let Some(&prev) = came_from.get(&c) {
                c = prev;
                path.push(to_pos(c));
            }
            path.reverse();
            return path;
        }
        let cur_g = *g_score.get(&cur.cell).unwrap_or(&f64::INFINITY);
        for (dx, dy) in dirs {
            let nb = (cur.cell.0 + dx, cur.cell.1 + dy);
            if nb.0 < min_x || nb.0 > max_x || nb.1 < min_y || nb.1 > max_y {
                continue;
            }
            let step = ((dx * dx + dy * dy) as f64).sqrt() * grid_res_m;
            let nb_pos = to_pos(nb);
            let (_, [gx, gy]) = map.field_and_grad(nb_pos[0], nb_pos[1]);
            let grad_mag = (gx * gx + gy * gy).sqrt();
            let bonus = (grad_mag / 0.25).min(0.65) * reward_weight.clamp(0.0, 0.85);
            let edge_cost = step * (1.0 - bonus);
            let tent_g = cur_g + edge_cost;
            if tent_g < *g_score.get(&nb).unwrap_or(&f64::INFINITY) {
                came_from.insert(nb, cur.cell);
                g_score.insert(nb, tent_g);
                let h = ((g_cell.0 - nb.0) as f64).hypot((g_cell.1 - nb.1) as f64)
                    * grid_res_m
                    * (1.0 - 0.65 * reward_weight.clamp(0.0, 0.85));
                open.push(AStarNode {
                    cell: nb,
                    f_cost: tent_g + h,
                });
            }
        }
    }
    vec![start, goal]
}
