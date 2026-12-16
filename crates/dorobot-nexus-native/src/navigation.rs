//! Pure-Rust 2D obstacle map, A* path planner, line-of-sight smoother, and chassis velocity
//! controller for mobile Adora Nano navigation inside arbitrary AISLE scenes.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};
use std::io;

use crate::{is_floor_support_object, NexusEnvObject};

/// An oriented 2D obstacle footprint in the floor plane.
#[derive(Clone, Debug)]
pub struct ObstacleBox2 {
    pub name: String,
    pub center: [f64; 2],
    pub half: [f64; 2],
    pub yaw_rad: f64,
    pub clearance: Option<f64>,
}

impl ObstacleBox2 {
    pub fn contains_inflated(&self, p: [f64; 2], default_clearance: f64) -> bool {
        let c = self.clearance.unwrap_or(default_clearance);
        let dx = p[0] - self.center[0];
        let dy = p[1] - self.center[1];
        let (sy, cy) = (-self.yaw_rad).sin_cos();
        let lx = dx * cy - dy * sy;
        let ly = dx * sy + dy * cy;
        lx.abs() <= self.half[0] + c && ly.abs() <= self.half[1] + c
    }
}

#[derive(Clone, Debug)]
pub struct NavMap {
    /// `[min_x, max_x, min_y, max_y]`
    pub bounds: [f64; 4],
    pub clearance: f64,
    pub obstacles: Vec<ObstacleBox2>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct HeapNode {
    f_score: i64,
    cell: (i32, i32),
}

impl Ord for HeapNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other.f_score.cmp(&self.f_score)
    }
}

impl PartialOrd for HeapNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[inline]
pub fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

#[inline]
pub fn wrap_angle(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

impl NavMap {
    /// Builds a 2D navigation map from live scene objects, skipping floor slabs, overhead
    /// fixtures above Nano's height (`z0 >= 0.65 m`), and movable target cubes.
    pub fn from_scene(
        objects: &[NexusEnvObject],
        floor_z: f32,
        ignored_names: &[&str],
        clearance: f64,
    ) -> Self {
        let mut min_x = -2.5f64;
        let mut max_x = 2.5f64;
        let mut min_y = -2.5f64;
        let mut max_y = 2.5f64;
        let mut obstacles = Vec::new();

        for obj in objects {
            let hx = obj.dimensions_m[0] * 0.5;
            let hy = obj.dimensions_m[1] * 0.5;
            min_x = min_x.min(obj.position_m[0] - hx - 0.5);
            max_x = max_x.max(obj.position_m[0] + hx + 0.5);
            min_y = min_y.min(obj.position_m[1] - hy - 0.5);
            max_y = max_y.max(obj.position_m[1] + hy + 0.5);

            if is_floor_support_object(obj, floor_z) {
                continue;
            }
            // High overhanging wall cabinets / ceiling monitors do not obstruct floor navigation.
            if obj.position_m[2] >= 0.65 {
                continue;
            }
            if ignored_names.iter().any(|n| n.eq_ignore_ascii_case(&obj.name)) {
                continue;
            }
            obstacles.push(ObstacleBox2 {
                name: obj.name.clone(),
                center: [obj.position_m[0], obj.position_m[1]],
                half: [hx, hy],
                yaw_rad: obj.yaw_deg.to_radians(),
                clearance: None,
            });
        }

        Self {
            bounds: [min_x, max_x, min_y, max_y],
            clearance,
            obstacles,
        }
    }

    pub fn clear(&self, p: [f64; 2]) -> bool {
        p[0].is_finite()
            && p[1].is_finite()
            && p[0] >= self.bounds[0] + self.clearance
            && p[0] <= self.bounds[1] - self.clearance
            && p[1] >= self.bounds[2] + self.clearance
            && p[1] <= self.bounds[3] - self.clearance
            && !self
                .obstacles
                .iter()
                .any(|b| b.contains_inflated(p, self.clearance))
    }

    pub fn clear_segment(&self, a: [f64; 2], b: [f64; 2]) -> bool {
        if !self.clear(a) || !self.clear(b) {
            return false;
        }
        let n = (dist2(a, b) / 0.03).ceil().max(1.0) as usize;
        (0..=n).all(|i| {
            let t = i as f64 / n as f64;
            self.clear([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t])
        })
    }

    /// Finds a smoothed collision-free 2D path from `start` to `goal` using 8-connected A*.
    pub fn plan(&self, start: [f64; 2], goal: [f64; 2]) -> io::Result<Vec<[f64; 2]>> {
        if self.clear_segment(start, goal) {
            return Ok(vec![goal]);
        }
        if !self.clear(goal) {
            return Err(io::Error::other(format!(
                "Navigation goal [{:.2}, {:.2}] is inside an inflated obstacle",
                goal[0], goal[1]
            )));
        }

        let step = 0.12f64;
        let to_cell = |p: [f64; 2]| -> (i32, i32) {
            (
                ((p[0] - self.bounds[0]) / step).round() as i32,
                ((p[1] - self.bounds[2]) / step).round() as i32,
            )
        };
        let to_pt = |c: (i32, i32)| -> [f64; 2] {
            [self.bounds[0] + c.0 as f64 * step, self.bounds[2] + c.1 as f64 * step]
        };

        let begin = to_cell(start);
        let end = to_cell(goal);
        let max_ix = ((self.bounds[1] - self.bounds[0]) / step).ceil() as i32;
        let max_iy = ((self.bounds[3] - self.bounds[2]) / step).ceil() as i32;

        let mut heap = BinaryHeap::new();
        heap.push(HeapNode {
            f_score: (dist2(start, goal) * 1e6) as i64,
            cell: begin,
        });
        let mut g_cost: HashMap<(i32, i32), f64> = HashMap::from([(begin, 0.0)]);
        let mut prev: HashMap<(i32, i32), (i32, i32)> = HashMap::new();

        while let Some(HeapNode { cell, .. }) = heap.pop() {
            if cell == end {
                break;
            }
            let cur_pt = to_pt(cell);
            let cur_g = g_cost[&cell];
            for (dx, dy) in [
                (1, 0), (-1, 0), (0, 1), (0, -1),
                (1, 1), (1, -1), (-1, 1), (-1, -1),
            ] {
                let nxt = (cell.0 + dx, cell.1 + dy);
                if nxt.0 < 0 || nxt.1 < 0 || nxt.0 > max_ix || nxt.1 > max_iy {
                    continue;
                }
                let nxt_pt = to_pt(nxt);
                // Allow escaping `begin` even if start grazed clearance
                if cell != begin && !self.clear_segment(cur_pt, nxt_pt) {
                    continue;
                }
                if cell == begin && !self.clear(nxt_pt) {
                    continue;
                }
                let ng = cur_g + dist2(cur_pt, nxt_pt);
                if ng >= *g_cost.get(&nxt).unwrap_or(&f64::INFINITY) {
                    continue;
                }
                g_cost.insert(nxt, ng);
                prev.insert(nxt, cell);
                let f = ng + dist2(nxt_pt, goal);
                heap.push(HeapNode {
                    f_score: (f * 1e6) as i64,
                    cell: nxt,
                });
            }
        }

        if !g_cost.contains_key(&end) {
            return Err(io::Error::other(format!(
                "No collision-free floor path from [{:.2}, {:.2}] to [{:.2}, {:.2}]",
                start[0], start[1], goal[0], goal[1]
            )));
        }

        let mut rev = vec![goal];
        let mut cur = end;
        while cur != begin {
            rev.push(to_pt(cur));
            cur = prev[&cur];
        }
        rev.push(start);
        rev.reverse();

        // Line-of-sight shortcutting
        let mut smooth = Vec::new();
        let mut i = 0;
        while i + 1 < rev.len() {
            let j = ((i + 1)..rev.len())
                .rev()
                .find(|&j| self.clear_segment(rev[i], rev[j]))
                .unwrap_or(i + 1);
            smooth.push(rev[j]);
            i = j;
        }
        Ok(smooth)
    }

    /// Finds the closest clear standoff point around `target` at distance `standoff` from `target`,
    /// preferring approaches near `from`.
    pub fn find_standoff(&self, from: [f64; 2], target: [f64; 2], standoff: f64) -> Option<[f64; 2]> {
        let base_ang = (from[1] - target[1]).atan2(from[0] - target[0]);
        let mut best: Option<([f64; 2], f64)> = None;
        for step in 0..24 {
            let ang = base_ang + (step as f64) * (std::f64::consts::TAU / 24.0);
            let cand = [target[0] + standoff * ang.cos(), target[1] + standoff * ang.sin()];
            if self.clear(cand) {
                let d = dist2(from, cand);
                if best.is_none_or(|(_, bd)| d < bd) {
                    best = Some((cand, d));
                }
            }
        }
        best.map(|(p, _)| p)
    }
}

/// Computes `(forward_speed_m_s, turn_rate_rad_s)` to drive toward `goal` from `(x, y, yaw)`.
/// Solid-wheel omni bases tip or scrub laterally if driven fast while turning sharply, so this
/// uses AISLE's turn-first policy: rotate cleanly in place until aligned within `0.18 rad`, then
/// roll smoothly forward with gentle proportional heading trim.
pub fn drive_toward(goal: [f64; 2], pose: [f64; 3], final_goal: bool) -> (f64, f64) {
    let d = dist2([pose[0], pose[1]], goal);
    let stop_tol = if final_goal { 0.025 } else { 0.07 };
    if d < stop_tol {
        return (0.0, 0.0);
    }
    let heading = (goal[1] - pose[1]).atan2(goal[0] - pose[0]);
    let err = wrap_angle(heading - pose[2]);
    // Match AISLE `nano_living.py`: turn cleanly in place before driving forward for large heading
    // errors (> 0.24 rad), then roll forward with gentle proportional heading trim.
    if err.abs() > 0.24 {
        let turn = err.signum() * (err.abs() * 1.8).clamp(0.24, 0.50);
        return (0.0, turn);
    }
    let turn = if err.abs() < 0.02 {
        0.0
    } else {
        (err * 1.20).clamp(-0.22, 0.22)
    };
    let speed = (d * 0.85).clamp(0.055, 0.13) * err.cos().max(0.0).powi(3);
    (speed, turn)
}

/// Computes `(0.0, turn_rate_rad_s)` to rotate in place toward `desired_yaw`.
pub fn turn_toward(desired_yaw: f64, current_yaw: f64) -> (f64, f64) {
    let err = wrap_angle(desired_yaw - current_yaw);
    if err.abs() < 0.03 {
        (0.0, 0.0)
    } else {
        (0.0, err.signum() * (err.abs() * 1.8).clamp(0.24, 0.50))
    }
}
