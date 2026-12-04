//! Gemini Tank AI — "Aegis-Oracle" Hybrid Game-Theoretic Tactical Controller (v3).
//!
//! Core architecture:
//! 1. Zero-allocation bit-exact physics core (`FastArena` + `FastState` + `FastHitBox`)
//!    matching Killfield's 5-substep tank contact solver, 10-degree lattice snap,
//!    edge-triggered firing, and 7-substep asymmetric bullet bounce mechanics.
//! 2. Sub-cell clearance-aware navigation (`FineNavField`, 4x4 sub-grid per maze cell)
//!    with multi-step steepest-descent lookahead headings for stall-free cornering.
//! 3. Exact 1-step inverse kinematics opponent tracker (`OpponentTracker`) recovering
//!    executed `(throttle, turn, fire)` controls, action persistence, camping streak,
//!    and exact disarmament windows.
//! 4. 10-degree lattice tactical field (`TacticalField`) exploiting axis-aligned reflection
//!    invariance of discrete tank rotations (`0°, 10°, ..., 350°`).
//! 5. Minimax ballistics & checkmate fire controller (`FireOracle`) testing all 9
//!    same-frame `(throttle, turn, fire=true)` muzzle poses against all 9 enemy escape
//!    maneuvers in the presence of in-flight bullets.
//! 6. Bi-phase trajectory search (`MPC-2P`) over 53 structured two-stage maneuvers
//!    against in-flight bullets and pre-traced adversarial enemy counter-shot cones,
//!    plus dedicated 75-frame post-kill settlement survival search.

use crate::{Action, Bot, BulletView, Observation, TankView};
use std::collections::{HashMap, VecDeque};

const DEG: f64 = std::f64::consts::PI / 180.0;

const BULLET_SPEED_BASE: f64 = 4.5;
const BULLET_LIFETIME: i32 = 250;
const BULLET_SUBSTEPS: i32 = 7;
const TANK_MOVE_STEPS: i32 = 5;
const TANK_WALL_SLIDE_MIN_RETENTION: f64 = 0.70;
const TANK_WALL_SLIDE_MAX_RETENTION: f64 = 0.96;
const TANK_WALL_SLIDE_INCIDENCE_DRAG: f64 = 0.30;
const TANK_WALL_ALIGN_SPEED: f64 = 2.0;
const TANK_WALL_SEPARATION_BASE: f64 = 1.0;
const TANK_WALL_SEPARATION_STEPS: i32 = 5;

const BW: f64 = 61.0;
const BH: f64 = 81.0;
const TW: f64 = 45.0;
const TH: f64 = 77.5;
const SHAPE_BARREL_HALF_W: f64 = 8.5;
const SHAPE_BARREL_TIP_Y: f64 = -55.0;
const SHAPE_BOUND_R_LOCAL_SQ: f64 = 56.5 * 56.5;

const HIT_POINTS_FRONT: [[f64; 2]; 6] = [
    [-BW / 2.0, -BH / 2.0],
    [-BW / 4.0, -BH / 2.0],
    [BW / 4.0, -BH / 2.0],
    [BW / 2.0, -BH / 2.0],
    [-TW / 6.0, (-TH / 16.0) * 11.0],
    [TW / 6.0, (-TH / 16.0) * 11.0],
];
const HIT_POINTS_REAR: [[f64; 2]; 5] = [
    [-BW / 2.0, BH / 2.0],
    [-BW / 4.0, BH / 2.0],
    [0.0, BH / 2.0],
    [BW / 4.0, BH / 2.0],
    [BW / 2.0, BH / 2.0],
];
const HIT_POINTS_RIGHT: [[f64; 2]; 5] = [
    [BW / 2.0, (-BH / 6.0) * 2.0],
    [BW / 2.0, -BH / 6.0],
    [BW / 2.0, 0.0],
    [BW / 2.0, BH / 6.0],
    [BW / 2.0, (BH / 6.0) * 2.0],
];
const HIT_POINTS_LEFT: [[f64; 2]; 5] = [
    [-BW / 2.0, (-BH / 6.0) * 2.0],
    [-BW / 2.0, -BH / 6.0],
    [-BW / 2.0, 0.0],
    [-BW / 2.0, BH / 6.0],
    [-BW / 2.0, (BH / 6.0) * 2.0],
];

const MOVE_PAIRS: [(i8, i8); 9] = [
    (-1, -1),
    (-1, 0),
    (-1, 1),
    (0, -1),
    (0, 0),
    (0, 1),
    (1, -1),
    (1, 0),
    (1, 1),
];

#[inline(always)]
fn move_pair_idx(throttle: i8, turn: i8) -> usize {
    ((throttle + 1) * 3 + (turn + 1)) as usize
}

#[inline(always)]
fn norm_rot(deg: f64) -> f64 {
    let mut d = deg % 360.0;
    if d > 180.0 {
        d -= 360.0;
    } else if d <= -180.0 {
        d += 360.0;
    }
    d
}

#[inline(always)]
fn shortest_deg_diff(target_deg: f64, current_deg: f64) -> f64 {
    norm_rot(target_deg - current_deg)
}

// ============================================================================
// 1. Exact Zero-Allocation Physics Core & Trig-Free Hit Boxes
// ============================================================================

#[derive(Clone, Debug)]
struct FastWallGrid {
    cell: f64,
    rects: Vec<[f64; 4]>,
    min_bx: i64,
    min_by: i64,
    nbx: i64,
    nby: i64,
    offsets: Vec<u32>,
    indices: Vec<u32>,
}

impl FastWallGrid {
    fn new(walls: &[[f64; 4]], half_t: f64, bucket_size: f64) -> Self {
        let mut rects: Vec<[f64; 4]> = Vec::with_capacity(walls.len());
        for &[x1, y1, x2, y2] in walls {
            rects.push([
                x1.min(x2) - half_t,
                y1.min(y2) - half_t,
                x1.max(x2) + half_t,
                y1.max(y2) + half_t,
            ]);
        }
        if rects.is_empty() {
            return Self {
                cell: bucket_size,
                rects,
                min_bx: 0,
                min_by: 0,
                nbx: 0,
                nby: 0,
                offsets: vec![0],
                indices: Vec::new(),
            };
        }
        let bucket_of = |v: f64| (v / bucket_size).floor() as i64;
        let mut min_bx = i64::MAX;
        let mut min_by = i64::MAX;
        let mut max_bx = i64::MIN;
        let mut max_by = i64::MIN;
        for r in &rects {
            min_bx = min_bx.min(bucket_of(r[0]));
            max_bx = max_bx.max(bucket_of(r[2]));
            min_by = min_by.min(bucket_of(r[1]));
            max_by = max_by.max(bucket_of(r[3]));
        }
        let nbx = max_bx - min_bx + 1;
        let nby = max_by - min_by + 1;
        let ncells = (nbx * nby) as usize;

        let mut counts = vec![0u32; ncells];
        for r in &rects {
            for bx in bucket_of(r[0])..=bucket_of(r[2]) {
                for by in bucket_of(r[1])..=bucket_of(r[3]) {
                    let c = ((bx - min_bx) * nby + (by - min_by)) as usize;
                    counts[c] += 1;
                }
            }
        }
        let mut offsets = vec![0u32; ncells + 1];
        for i in 0..ncells {
            offsets[i + 1] = offsets[i] + counts[i];
        }
        let mut cursor = offsets.clone();
        let mut indices = vec![0u32; offsets[ncells] as usize];
        for (i, r) in rects.iter().enumerate() {
            for bx in bucket_of(r[0])..=bucket_of(r[2]) {
                for by in bucket_of(r[1])..=bucket_of(r[3]) {
                    let c = ((bx - min_bx) * nby + (by - min_by)) as usize;
                    indices[cursor[c] as usize] = i as u32;
                    cursor[c] += 1;
                }
            }
        }
        Self {
            cell: bucket_size,
            rects,
            min_bx,
            min_by,
            nbx,
            nby,
            offsets,
            indices,
        }
    }

    #[inline(always)]
    fn hit(&self, px: f64, py: f64) -> bool {
        let bx = (px / self.cell).floor() as i64 - self.min_bx;
        let by = (py / self.cell).floor() as i64 - self.min_by;
        if bx < 0 || bx >= self.nbx || by < 0 || by >= self.nby {
            return false;
        }
        let c = (bx * self.nby + by) as usize;
        let lo = unsafe { *self.offsets.get_unchecked(c) as usize };
        let hi = unsafe { *self.offsets.get_unchecked(c + 1) as usize };
        for &idx in unsafe { self.indices.get_unchecked(lo..hi) } {
            let r = unsafe { *self.rects.get_unchecked(idx as usize) };
            if r[0] <= px && px <= r[2] && r[1] <= py && py <= r[3] {
                return true;
            }
        }
        false
    }
}

const SUB_RES: usize = 4;

#[derive(Clone, Debug)]
struct FastArena {
    w: usize,
    h: usize,
    scale: f64,
    wall_half_t: f64,
    max_bullets: i32,
    grid: FastWallGrid,
    open_edges: Vec<[bool; 4]>,
    dead_end_depth: Vec<f64>,
    all_dist: Vec<f64>,
    reachable: Vec<bool>,
    fine_w: usize,
    fine_h: usize,
    fine_passable: Vec<bool>,
    fine_step_penalty: Vec<f64>,
    /// Precomputed safe-interior flag on an 8x8 sub-grid per cell: when `true`, no rotation of
    /// the tank at that position can touch any wall (`any_side_hit` is guaranteed `false` in O(1)!).
    hull_clear_w: usize,
    hull_clear_h: usize,
    hull_clear_sub: f64,
    hull_all_rot_clear: Vec<bool>,
}

impl FastArena {
    fn from_obs(obs: &Observation<'_>) -> Self {
        let w = obs.map_width;
        let h = obs.map_height;
        let scale = obs.scale;
        let wall_half_t = obs.wall_half_t;
        let grid = FastWallGrid::new(obs.walls, wall_half_t, scale);
        let n = w * h;

        let mut open_edges = vec![[false; 4]; n];
        let mut degree = vec![0u8; n];
        for x in 0..w {
            for y in 0..h {
                let idx = x * h + y;
                let left = x > 0 && !grid.hit((x as f64 * scale).floor(), (y as f64 + 0.5) * scale);
                let right = x + 1 < w
                    && !grid.hit(((x + 1) as f64 * scale).floor(), (y as f64 + 0.5) * scale);
                let up = y > 0 && !grid.hit((x as f64 + 0.5) * scale, (y as f64 * scale).floor());
                let down = y + 1 < h
                    && !grid.hit((x as f64 + 0.5) * scale, ((y + 1) as f64 * scale).floor());
                open_edges[idx] = [left, right, up, down];
                degree[idx] = left as u8 + right as u8 + up as u8 + down as u8;
            }
        }

        let mut reachable = vec![false; n];
        if !obs.tanks.is_empty() {
            let sx = ((obs.tanks[0].x / scale).floor() as isize).clamp(0, w as isize - 1) as usize;
            let sy = ((obs.tanks[0].y / scale).floor() as isize).clamp(0, h as isize - 1) as usize;
            let mut stack = vec![(sx, sy)];
            reachable[sx * h + sy] = true;
            while let Some((cx, cy)) = stack.pop() {
                let [l, r, u, d] = open_edges[cx * h + cy];
                if l && !reachable[(cx - 1) * h + cy] {
                    reachable[(cx - 1) * h + cy] = true;
                    stack.push((cx - 1, cy));
                }
                if r && !reachable[(cx + 1) * h + cy] {
                    reachable[(cx + 1) * h + cy] = true;
                    stack.push((cx + 1, cy));
                }
                if u && !reachable[cx * h + (cy - 1)] {
                    reachable[cx * h + (cy - 1)] = true;
                    stack.push((cx, cy - 1));
                }
                if d && !reachable[cx * h + (cy + 1)] {
                    reachable[cx * h + (cy + 1)] = true;
                    stack.push((cx, cy + 1));
                }
            }
        }

        let mut rem_deg = vec![0u8; n];
        let mut in_tree = vec![false; n];
        let mut queue = Vec::with_capacity(n);
        for i in 0..n {
            if reachable[i] {
                rem_deg[i] = degree[i];
                if rem_deg[i] <= 1 {
                    queue.push(i);
                }
            }
        }
        let mut head = 0;
        while head < queue.len() {
            let u = queue[head];
            head += 1;
            in_tree[u] = true;
            let ux = u / h;
            let uy = u % h;
            let [l, r, up, dn] = open_edges[u];
            for v in [
                if l { Some((ux - 1) * h + uy) } else { None },
                if r { Some((ux + 1) * h + uy) } else { None },
                if up { Some(ux * h + (uy - 1)) } else { None },
                if dn { Some(ux * h + (uy + 1)) } else { None },
            ]
            .into_iter()
            .flatten()
            {
                if !in_tree[v] {
                    rem_deg[v] = rem_deg[v].saturating_sub(1);
                    if rem_deg[v] == 1 {
                        queue.push(v);
                    }
                }
            }
        }
        let mut dead_end_depth = vec![0.0f64; n];
        let mut bfs = Vec::with_capacity(n);
        let has_core = (0..n).any(|i| reachable[i] && !in_tree[i]);
        if has_core {
            for i in 0..n {
                if reachable[i] && !in_tree[i] {
                    bfs.push(i);
                }
            }
            let mut bhead = 0;
            while bhead < bfs.len() {
                let u = bfs[bhead];
                bhead += 1;
                let base_d = dead_end_depth[u];
                let ux = u / h;
                let uy = u % h;
                let [l, r, up, dn] = open_edges[u];
                for v in [
                    if l { Some((ux - 1) * h + uy) } else { None },
                    if r { Some((ux + 1) * h + uy) } else { None },
                    if up { Some(ux * h + (uy - 1)) } else { None },
                    if dn { Some(ux * h + (uy + 1)) } else { None },
                ]
                .into_iter()
                .flatten()
                {
                    if in_tree[v] && dead_end_depth[v] == 0.0 {
                        dead_end_depth[v] = (base_d + 1.0).min(6.0);
                        bfs.push(v);
                    }
                }
            }
        } else {
            for i in 0..n {
                if reachable[i] && degree[i] <= 1 {
                    dead_end_depth[i] = 1.5;
                }
            }
        }

        let mut all_dist = vec![f64::INFINITY; n * n];
        let diag_open = |cx: usize, cy: usize, dx: isize, dy: isize| -> bool {
            let nx = cx as isize + dx;
            let ny = cy as isize + dy;
            if nx < 0 || nx >= w as isize || ny < 0 || ny >= h as isize {
                return false;
            }
            let (nxu, nyu) = (nx as usize, ny as usize);
            let step_x_from_c = if dx < 0 {
                open_edges[cx * h + cy][0]
            } else {
                open_edges[cx * h + cy][1]
            };
            let step_y_from_c = if dy < 0 {
                open_edges[cx * h + cy][2]
            } else {
                open_edges[cx * h + cy][3]
            };
            let step_x_from_cy = if dx < 0 {
                open_edges[cx * h + nyu][0]
            } else {
                open_edges[cx * h + nyu][1]
            };
            let step_y_from_nx = if dy < 0 {
                open_edges[nxu * h + cy][2]
            } else {
                open_edges[nxu * h + cy][3]
            };
            step_x_from_c && step_y_from_c && step_x_from_cy && step_y_from_nx
        };

        let mut visited = vec![false; n];
        for src in 0..n {
            if !reachable[src] {
                continue;
            }
            visited.fill(false);
            let row = &mut all_dist[src * n..(src + 1) * n];
            row[src] = 0.0;
            for _ in 0..n {
                let mut best_u = usize::MAX;
                let mut best_d = f64::INFINITY;
                for u in 0..n {
                    if !visited[u] && row[u] < best_d {
                        best_d = row[u];
                        best_u = u;
                    }
                }
                if best_u == usize::MAX {
                    break;
                }
                visited[best_u] = true;
                let ux = best_u / h;
                let uy = best_u % h;
                let [l, r, up, dn] = open_edges[best_u];
                if l && best_d + 1.0 < row[(ux - 1) * h + uy] {
                    row[(ux - 1) * h + uy] = best_d + 1.0;
                }
                if r && best_d + 1.0 < row[(ux + 1) * h + uy] {
                    row[(ux + 1) * h + uy] = best_d + 1.0;
                }
                if up && best_d + 1.0 < row[ux * h + (uy - 1)] {
                    row[ux * h + (uy - 1)] = best_d + 1.0;
                }
                if dn && best_d + 1.0 < row[ux * h + (uy + 1)] {
                    row[ux * h + (uy + 1)] = best_d + 1.0;
                }
                for (dx, dy) in [(-1, -1), (-1, 1), (1, -1), (1, 1)] {
                    if diag_open(ux, uy, dx, dy) {
                        let v = (ux as isize + dx) as usize * h + (uy as isize + dy) as usize;
                        let nd = best_d + std::f64::consts::SQRT_2;
                        if nd < row[v] {
                            row[v] = nd;
                        }
                    }
                }
            }
        }

        let fine_w = w * SUB_RES;
        let fine_h = h * SUB_RES;
        let fine_n = fine_w * fine_h;
        let sub_scale = scale / SUB_RES as f64;
        let mut fine_passable = vec![false; fine_n];
        let mut fine_step_penalty = vec![0.0f64; fine_n];
        let r_hard = 0.08 * scale;
        let r_soft = 0.19 * scale;

        for fx in 0..fine_w {
            for fy in 0..fine_h {
                let cx = fx / SUB_RES;
                let cy = fy / SUB_RES;
                if !reachable[cx * h + cy] {
                    continue;
                }
                let px = (fx as f64 + 0.5) * sub_scale;
                let py = (fy as f64 + 0.5) * sub_scale;
                let hard_blocked = grid.hit(px, py)
                    || grid.hit(px - r_hard, py)
                    || grid.hit(px + r_hard, py)
                    || grid.hit(px, py - r_hard)
                    || grid.hit(px, py + r_hard);
                if hard_blocked {
                    continue;
                }
                let fi = fx * fine_h + fy;
                fine_passable[fi] = true;
                let mut near_hits = 0;
                for &(ox, oy) in &[
                    (-r_soft, 0.0),
                    (r_soft, 0.0),
                    (0.0, -r_soft),
                    (0.0, r_soft),
                    (-r_soft * 0.7, -r_soft * 0.7),
                    (r_soft * 0.7, -r_soft * 0.7),
                    (-r_soft * 0.7, r_soft * 0.7),
                    (r_soft * 0.7, r_soft * 0.7),
                ] {
                    if grid.hit(px + ox, py + oy) {
                        near_hits += 1;
                    }
                }
                fine_step_penalty[fi] = 0.06 * near_hits as f64;
            }
        }

        // Precompute conservative O(1) rotation-independent clear-space table (`16x16` per cell):
        // Max probe distance from tank center across all `HIT_POINTS_*`:
        // - Front hull corner: `hypot(30.5, 40.5) = 50.7001`
        // - Barrel tip probe:  `hypot(7.5, 53.28125) = 53.8065`
        // Multiplied by `display_scale = 0.0055 * scale` -> `0.29594 * scale`.
        // Plus `16x16` sub-box half-diagonal `hypot(0.5, 0.5) * (scale / 16) = 0.04420 * scale`
        // -> `0.34014 * scale`. Using `0.342 * scale` is 100% mathematically conservative!
        let hc_res = 16usize;
        let hull_clear_w = w * hc_res;
        let hull_clear_h = h * hc_res;
        let hull_clear_sub = scale / hc_res as f64;
        let safe_r = 0.342 * scale;
        let mut hull_all_rot_clear = vec![true; hull_clear_w * hull_clear_h];
        for r in &grid.rects {
            let x0 = ((r[0] - safe_r) / hull_clear_sub).floor().max(0.0) as usize;
            let x1 = (((r[2] + safe_r) / hull_clear_sub).ceil() as usize).min(hull_clear_w);
            let y0 = ((r[1] - safe_r) / hull_clear_sub).floor().max(0.0) as usize;
            let y1 = (((r[3] + safe_r) / hull_clear_sub).ceil() as usize).min(hull_clear_h);
            for gx in x0..x1 {
                let cx = (gx as f64 + 0.5) * hull_clear_sub;
                let dx = if cx < r[0] {
                    r[0] - cx
                } else if cx > r[2] {
                    cx - r[2]
                } else {
                    0.0
                };
                for gy in y0..y1 {
                    let cy = (gy as f64 + 0.5) * hull_clear_sub;
                    let dy = if cy < r[1] {
                        r[1] - cy
                    } else if cy > r[3] {
                        cy - r[3]
                    } else {
                        0.0
                    };
                    if dx * dx + dy * dy <= safe_r * safe_r {
                        hull_all_rot_clear[gx * hull_clear_h + gy] = false;
                    }
                }
            }
        }

        Self {
            w,
            h,
            scale,
            wall_half_t,
            max_bullets: obs.max_bullets,
            grid,
            open_edges,
            dead_end_depth,
            all_dist,
            reachable,
            fine_w,
            fine_h,
            fine_passable,
            fine_step_penalty,
            hull_clear_w,
            hull_clear_h,
            hull_clear_sub,
            hull_all_rot_clear,
        }
    }

    #[inline(always)]
    fn is_guaranteed_clear(&self, x: f64, y: f64) -> bool {
        let gx = (x / self.hull_clear_sub).floor() as isize;
        let gy = (y / self.hull_clear_sub).floor() as isize;
        if gx < 0 || gx >= self.hull_clear_w as isize || gy < 0 || gy >= self.hull_clear_h as isize
        {
            return false;
        }
        unsafe {
            *self
                .hull_all_rot_clear
                .get_unchecked(gx as usize * self.hull_clear_h + gy as usize)
        }
    }

    #[inline(always)]
    fn cell_of_point(&self, x: f64, y: f64) -> (usize, usize) {
        let cx = ((x / self.scale).floor() as isize).clamp(0, self.w as isize - 1) as usize;
        let cy = ((y / self.scale).floor() as isize).clamp(0, self.h as isize - 1) as usize;
        (cx, cy)
    }

    #[inline(always)]
    fn cell_idx(&self, cx: usize, cy: usize) -> usize {
        cx * self.h + cy
    }

    #[inline(always)]
    fn geodesic(&self, c1: (usize, usize), c2: (usize, usize)) -> f64 {
        let n = self.w * self.h;
        self.all_dist[self.cell_idx(c1.0, c1.1) * n + self.cell_idx(c2.0, c2.1)]
    }

    #[inline]
    fn fine_coord(&self, x: f64, y: f64) -> (usize, usize) {
        let sub = self.scale / SUB_RES as f64;
        let fx = ((x / sub).floor() as isize).clamp(0, self.fine_w as isize - 1) as usize;
        let fy = ((y / sub).floor() as isize).clamp(0, self.fine_h as isize - 1) as usize;
        if self.fine_passable[fx * self.fine_h + fy] {
            return (fx, fy);
        }
        for rad in 1..=2isize {
            for dx in -rad..=rad {
                for dy in -rad..=rad {
                    let nx = fx as isize + dx;
                    let ny = fy as isize + dy;
                    if nx >= 0 && nx < self.fine_w as isize && ny >= 0 && ny < self.fine_h as isize
                    {
                        let (nxu, nyu) = (nx as usize, ny as usize);
                        if self.fine_passable[nxu * self.fine_h + nyu] {
                            return (nxu, nyu);
                        }
                    }
                }
            }
        }
        (fx, fy)
    }

    fn build_fine_dist_map(&self, target_fx: usize, target_fy: usize) -> Vec<f32> {
        let fnodes = self.fine_w * self.fine_h;
        let mut dist = vec![f32::INFINITY; fnodes];
        let start = target_fx * self.fine_h + target_fy;
        dist[start] = 0.0;
        let step_ortho = 1.0f32 / SUB_RES as f32;
        let step_diag = std::f32::consts::SQRT_2 / SUB_RES as f32;

        let mut in_q = vec![false; fnodes];
        let mut q = VecDeque::with_capacity(fnodes);
        q.push_back(start);
        in_q[start] = true;

        let sub_scale = self.scale / SUB_RES as f64;

        while let Some(u) = q.pop_front() {
            in_q[u] = false;
            let ux = u / self.fine_h;
            let uy = u % self.fine_h;
            let du = dist[u];
            let upx = (ux as f64 + 0.5) * sub_scale;
            let upy = (uy as f64 + 0.5) * sub_scale;

            for &(dx, dy, base_w) in &[
                (-1isize, 0isize, step_ortho),
                (1, 0, step_ortho),
                (0, -1, step_ortho),
                (0, 1, step_ortho),
                (-1, -1, step_diag),
                (-1, 1, step_diag),
                (1, -1, step_diag),
                (1, 1, step_diag),
            ] {
                let nx = ux as isize + dx;
                let ny = uy as isize + dy;
                if nx < 0 || nx >= self.fine_w as isize || ny < 0 || ny >= self.fine_h as isize {
                    continue;
                }
                let (nxu, nyu) = (nx as usize, ny as usize);
                let v = nxu * self.fine_h + nyu;
                if !self.fine_passable[v] {
                    continue;
                }
                let vpx = (nxu as f64 + 0.5) * sub_scale;
                let vpy = (nyu as f64 + 0.5) * sub_scale;
                if self.grid.hit(0.5 * (upx + vpx), 0.5 * (upy + vpy)) {
                    continue;
                }
                if dx != 0 && dy != 0
                    && (!self.fine_passable[ux * self.fine_h + nyu]
                        || !self.fine_passable[nxu * self.fine_h + uy])
                {
                    continue;
                }
                let nd = du + base_w + self.fine_step_penalty[v] as f32 * step_ortho;
                if nd + 1e-5 < dist[v] {
                    dist[v] = nd;
                    if !in_q[v] {
                        in_q[v] = true;
                        if let Some(&front) = q.front() {
                            if nd < dist[front] {
                                q.push_front(v);
                            } else {
                                q.push_back(v);
                            }
                        } else {
                            q.push_back(v);
                        }
                    }
                }
            }
        }
        dist
    }

    fn sample_fine_dist(&self, fine_map: &[f32], px: f64, py: f64) -> f64 {
        let sub = self.scale / SUB_RES as f64;
        let gx = (px / sub - 0.5).clamp(0.0, (self.fine_w.saturating_sub(1)) as f64);
        let gy = (py / sub - 0.5).clamp(0.0, (self.fine_h.saturating_sub(1)) as f64);
        let x0 = gx.floor() as usize;
        let y0 = gy.floor() as usize;
        let x1 = (x0 + 1).min(self.fine_w - 1);
        let y1 = (y0 + 1).min(self.fine_h - 1);
        let tx = gx - x0 as f64;
        let ty = gy - y0 as f64;

        let (snapped_fx, snapped_fy) = self.fine_coord(px, py);
        let fallback = fine_map[snapped_fx * self.fine_h + snapped_fy];
        if !fallback.is_finite() {
            return 30.0;
        }
        let get = |x: usize, y: usize| -> f64 {
            let v = fine_map[x * self.fine_h + y];
            if v.is_finite() {
                v as f64
            } else {
                fallback as f64 + 0.25
            }
        };
        let d00 = get(x0, y0);
        let d10 = get(x1, y0);
        let d01 = get(x0, y1);
        let d11 = get(x1, y1);
        let d0 = d00 * (1.0 - tx) + d10 * tx;
        let d1 = d01 * (1.0 - tx) + d11 * tx;
        d0 * (1.0 - ty) + d1 * ty
    }

    /// Walk 3 steps downhill on `fine_map` from `(px, py)` and return the desired tank `rotation`
    /// in degrees (`rot = world_rad / DEG + 90.0`) so turning in place faces straight down the open path!
    fn fine_nav_target_rot_deg(&self, fine_map: &[f32], px: f64, py: f64, ex: f64, ey: f64) -> f64 {
        let (mut cx, mut cy) = self.fine_coord(px, py);
        let sub = self.scale / SUB_RES as f64;
        for _ in 0..4 {
            let mut best = fine_map[cx * self.fine_h + cy];
            let mut next = (cx, cy);
            for dx in -1..=1isize {
                for dy in -1..=1isize {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let nx = cx as isize + dx;
                    let ny = cy as isize + dy;
                    if nx < 0 || nx >= self.fine_w as isize || ny < 0 || ny >= self.fine_h as isize
                    {
                        continue;
                    }
                    let (nxu, nyu) = (nx as usize, ny as usize);
                    let upx = (cx as f64 + 0.5) * sub;
                    let upy = (cy as f64 + 0.5) * sub;
                    let vpx = (nxu as f64 + 0.5) * sub;
                    let vpy = (nyu as f64 + 0.5) * sub;
                    if self.grid.hit(0.5 * (upx + vpx), 0.5 * (upy + vpy)) {
                        continue;
                    }
                    let v = fine_map[nxu * self.fine_h + nyu];
                    if v < best - 1e-5 {
                        best = v;
                        next = (nxu, nyu);
                    }
                }
            }
            if next == (cx, cy) {
                break;
            }
            cx = next.0;
            cy = next.1;
        }
        let wx = (cx as f64 + 0.5) * sub;
        let wy = (cy as f64 + 0.5) * sub;
        if (wx - px).hypot(wy - py) < 2.0 {
            norm_rot((ey - py).atan2(ex - px) / DEG + 90.0)
        } else {
            norm_rot((wy - py).atan2(wx - px) / DEG + 90.0)
        }
    }

    fn has_clear_los(&self, x1: f64, y1: f64, x2: f64, y2: f64) -> bool {
        let dx = x2 - x1;
        let dy = y2 - y1;
        let dist = dx.hypot(dy);
        let step = (self.wall_half_t * 0.85).max(2.0);
        let n = (dist / step).ceil() as usize;
        if n == 0 {
            return !self.grid.hit(x1, y1);
        }
        for i in 1..n {
            let t = i as f64 / n as f64;
            if self.grid.hit(x1 + dx * t, y1 + dy * t) {
                return false;
            }
        }
        true
    }
}

#[derive(Clone, Copy, Debug)]
struct FastHitBox {
    x: f64,
    y: f64,
    ic: f64,
    isn: f64,
    s: f64,
    bound_r_sq: f64,
    alive: bool,
}

impl Default for FastHitBox {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            ic: 1.0,
            isn: 0.0,
            s: 0.275,
            bound_r_sq: 400.0,
            alive: false,
        }
    }
}

impl FastHitBox {
    #[inline(always)]
    fn from_tank(t: &FastTank) -> Self {
        let (sn, c) = (t.rotation * DEG).sin_cos();
        let inv_s = 1.0 / t.display_scale;
        Self {
            x: t.x,
            y: t.y,
            ic: c * inv_s,
            isn: sn * inv_s,
            s: t.display_scale,
            bound_r_sq: SHAPE_BOUND_R_LOCAL_SQ * t.display_scale * t.display_scale,
            alive: t.alive,
        }
    }

    #[inline(always)]
    fn point_in_shape(&self, px: f64, py: f64) -> bool {
        if !self.alive {
            return false;
        }
        let dx = px - self.x;
        let dy = py - self.y;
        if dx * dx + dy * dy > self.bound_r_sq {
            return false;
        }
        let lx = dx * self.ic + dy * self.isn;
        let ly = -dx * self.isn + dy * self.ic;
        const BW2: f64 = BW / 2.0;
        const BH2: f64 = BH / 2.0;
        if (-BW2..=BW2).contains(&lx) && (-BH2..=BH2).contains(&ly) {
            return true;
        }
        lx.abs() <= SHAPE_BARREL_HALF_W && (SHAPE_BARREL_TIP_Y..=0.0).contains(&ly)
    }

    #[inline(always)]
    fn dist_to_shape_px(&self, px: f64, py: f64) -> f64 {
        let dx = px - self.x;
        let dy = py - self.y;
        let d2 = dx * dx + dy * dy;
        if d2 > 6.25 * self.bound_r_sq {
            return d2.sqrt() - 55.5 * self.s;
        }
        let lx = dx * self.ic + dy * self.isn;
        let ly = -dx * self.isn + dy * self.ic;

        const BW2: f64 = BW / 2.0;
        const BH2: f64 = BH / 2.0;
        let hx = (lx.abs() - BW2).max(0.0);
        let hy = (ly.abs() - BH2).max(0.0);
        let d_hull = hx.hypot(hy);

        let bx = (lx.abs() - SHAPE_BARREL_HALF_W).max(0.0);
        let by = if ly < SHAPE_BARREL_TIP_Y {
            SHAPE_BARREL_TIP_Y - ly
        } else if ly > 0.0 {
            ly
        } else {
            0.0
        };
        let d_barrel = bx.hypot(by);
        d_hull.min(d_barrel) * self.s
    }
}

#[derive(Clone, Copy, Debug)]
struct FastTank {
    x: f64,
    y: f64,
    rotation: f64,
    alive: bool,
    forward_speed: f64,
    backup_speed: f64,
    turn_speed: f64,
    display_scale: f64,
    bullets_fired: i32,
    trigger_released: bool,
    hit_something: bool,
    wall_sliding: bool,
}

impl FastTank {
    #[inline]
    fn from_view(v: &TankView) -> Self {
        Self {
            x: v.x,
            y: v.y,
            rotation: v.rotation,
            alive: v.alive,
            forward_speed: v.forward_speed,
            backup_speed: v.backup_speed,
            turn_speed: v.turn_speed,
            display_scale: v.display_scale,
            bullets_fired: v.bullets_fired,
            trigger_released: v.trigger_released,
            hit_something: false,
            wall_sliding: false,
        }
    }

    #[inline]
    fn point_in_shape(&self, px: f64, py: f64) -> bool {
        let s = self.display_scale;
        let (sn, c) = (self.rotation * DEG).sin_cos();
        let dx = px - self.x;
        let dy = py - self.y;
        let lx = (dx * c + dy * sn) / s;
        let ly = (-dx * sn + dy * c) / s;
        let bw2 = BW / 2.0;
        let bh2 = BH / 2.0;
        if (-bw2..=bw2).contains(&lx) && (-bh2..=bh2).contains(&ly) {
            return true;
        }
        lx.abs() <= SHAPE_BARREL_HALF_W && (SHAPE_BARREL_TIP_Y..=0.0).contains(&ly)
    }
}

#[inline(always)]
fn hit_check_sc(grid: &FastWallGrid, x: f64, y: f64, sc: f64, ssn: f64, points: &[[f64; 2]]) -> bool {
    for p in points {
        if grid.hit(x + p[0] * sc - p[1] * ssn, y + p[0] * ssn + p[1] * sc) {
            return true;
        }
    }
    false
}

#[inline(always)]
fn hit_check(arena: &FastArena, t: &FastTank, points: &[[f64; 2]]) -> bool {
    if arena.is_guaranteed_clear(t.x, t.y) {
        return false;
    }
    let th = t.rotation * DEG;
    let sc = t.display_scale * th.cos();
    let ssn = t.display_scale * th.sin();
    hit_check_sc(&arena.grid, t.x, t.y, sc, ssn, points)
}

#[inline(always)]
fn any_side_hit(arena: &FastArena, t: &FastTank) -> bool {
    if arena.is_guaranteed_clear(t.x, t.y) {
        return false;
    }
    // Preserve exact expression `(t.display_scale * (lx * c - ly * sn))` for bit-identical parity!
    let s = t.display_scale;
    let th = t.rotation * DEG;
    let c = th.cos();
    let sn = th.sin();
    for group in [
        &HIT_POINTS_FRONT[..],
        &HIT_POINTS_REAR[..],
        &HIT_POINTS_LEFT[..],
        &HIT_POINTS_RIGHT[..],
    ] {
        for p in group {
            if arena
                .grid
                .hit(t.x + s * (p[0] * c - p[1] * sn), t.y + s * (p[0] * sn + p[1] * c))
            {
                return true;
            }
        }
    }
    false
}

#[inline(always)]
fn precompute_probe_offsets(t: &FastTank) -> [(f64, f64); 21] {
    let s = t.display_scale;
    let th = t.rotation * DEG;
    let c = th.cos();
    let sn = th.sin();
    let mut offs = [(0.0f64, 0.0f64); 21];
    let mut k = 0usize;
    for group in [
        &HIT_POINTS_FRONT[..],
        &HIT_POINTS_REAR[..],
        &HIT_POINTS_LEFT[..],
        &HIT_POINTS_RIGHT[..],
    ] {
        for p in group {
            offs[k] = (s * (p[0] * c - p[1] * sn), s * (p[0] * sn + p[1] * c));
            k += 1;
        }
    }
    offs
}

#[inline(always)]
fn offsets_hit_at(grid: &FastWallGrid, x: f64, y: f64, offs: &[(f64, f64); 21], witness: &mut usize) -> bool {
    let (ox0, oy0) = unsafe { *offs.get_unchecked(*witness) };
    if grid.hit(x + ox0, y + oy0) {
        return true;
    }
    for (i, &(ox, oy)) in offs.iter().enumerate() {
        if i != *witness && grid.hit(x + ox, y + oy) {
            *witness = i;
            return true;
        }
    }
    false
}

fn separate_from_wall(arena: &FastArena, t: &mut FastTank, max_distance: f64) -> bool {
    if arena.is_guaranteed_clear(t.x, t.y) {
        return true;
    }
    let offs = precompute_probe_offsets(t);
    let mut witness = 0usize;
    if !offsets_hit_at(&arena.grid, t.x, t.y, &offs, &mut witness) {
        return true;
    }
    let start_x = t.x;
    let start_y = t.y;
    let d = std::f64::consts::FRAC_1_SQRT_2;
    let directions: [[f64; 2]; 8] = [
        [1.0, 0.0],
        [-1.0, 0.0],
        [0.0, 1.0],
        [0.0, -1.0],
        [d, d],
        [d, -d],
        [-d, d],
        [-d, -d],
    ];
    for ring in 1..=TANK_WALL_SEPARATION_STEPS {
        let distance = max_distance * ring as f64 / TANK_WALL_SEPARATION_STEPS as f64;
        for dir in &directions {
            let nx = start_x + dir[0] * distance;
            let ny = start_y + dir[1] * distance;
            if arena.is_guaranteed_clear(nx, ny)
                || !offsets_hit_at(&arena.grid, nx, ny, &offs, &mut witness)
            {
                t.x = nx;
                t.y = ny;
                return true;
            }
        }
    }
    t.x = start_x;
    t.y = start_y;
    false
}

fn align_to_wall_tangent(arena: &FastArena, t: &mut FastTank, tangent_axis: i32) {
    let tangent_heading = if tangent_axis == 1 { 90.0 } else { 0.0 };
    let opposite_heading = norm_rot(tangent_heading + 180.0);
    let first_delta = norm_rot(tangent_heading - t.rotation);
    let second_delta = norm_rot(opposite_heading - t.rotation);
    let delta = if first_delta.abs() <= second_delta.abs() {
        first_delta
    } else {
        second_delta
    };
    let turn = delta.clamp(-TANK_WALL_ALIGN_SPEED, TANK_WALL_ALIGN_SPEED);
    if turn.abs() < 1e-9 {
        return;
    }
    let old_rotation = t.rotation;
    t.rotation = norm_rot(t.rotation + turn);
    if any_side_hit(arena, t) {
        t.rotation = old_rotation;
    }
}

fn resolve_wall_contact(arena: &FastArena, t: &mut FastTank, scale: f64, dx: f64, dy: f64) -> i32 {
    let start_x = t.x;
    let start_y = t.y;
    let epsilon = (scale * 1e-9).max(1e-9);
    let offs = precompute_probe_offsets(t);
    let mut witness = 0usize;

    let x_blocked = dx.abs() > epsilon
        && !arena.is_guaranteed_clear(start_x + dx, start_y)
        && offsets_hit_at(&arena.grid, start_x + dx, start_y, &offs, &mut witness);
    let y_blocked = dy.abs() > epsilon
        && !arena.is_guaranteed_clear(start_x, start_y + dy)
        && offsets_hit_at(&arena.grid, start_x, start_y + dy, &offs, &mut witness);

    if x_blocked == y_blocked {
        return 0;
    }

    let mut tangent_x = if x_blocked { 0.0 } else { dx };
    let mut tangent_y = if y_blocked { 0.0 } else { dy };
    let normal_magnitude = if x_blocked { dx.abs() } else { dy.abs() };
    let remaining_magnitude = dx.hypot(dy);
    if tangent_x.hypot(tangent_y) <= epsilon || remaining_magnitude <= epsilon {
        return 0;
    }

    let incidence = normal_magnitude / remaining_magnitude;
    let raw_retention = 1.0 - TANK_WALL_SLIDE_INCIDENCE_DRAG * incidence;
    let retention = raw_retention.clamp(TANK_WALL_SLIDE_MIN_RETENTION, TANK_WALL_SLIDE_MAX_RETENTION);
    tangent_x *= retention;
    tangent_y *= retention;

    t.x += tangent_x;
    t.y += tangent_y;
    if tangent_x.hypot(tangent_y) > epsilon {
        if x_blocked {
            2
        } else {
            1
        }
    } else {
        0
    }
}

fn step_tank_kinematics(arena: &FastArena, t: &mut FastTank, throttle: i8, turn: i8) {
    if !t.alive {
        return;
    }
    if throttle == 0 && turn == 0 && !any_side_hit(arena, t) {
        t.hit_something = false;
        t.wall_sliding = false;
        return;
    }

    let scale = arena.scale;
    let sep_base = TANK_WALL_SEPARATION_BASE * (scale / 50.0);

    if (throttle != 0 || turn != 0) && any_side_hit(arena, t) {
        separate_from_wall(arena, t, sep_base);
    }

    let old_x = t.x;
    let old_y = t.y;
    let old_rot = t.rotation;

    let steps = TANK_MOVE_STEPS;
    let forward_strength = if throttle > 0 { 1.0 } else { 0.0 };
    let backup_strength = if throttle < 0 { 1.0 } else { 0.0 };
    let left_strength = if turn < 0 { 1.0 } else { 0.0 };
    let right_strength = if turn > 0 { 1.0 } else { 0.0 };
    let move_size =
        (t.forward_speed * forward_strength - t.backup_speed * backup_strength) / steps as f64;
    let turn_size = t.turn_speed * (right_strength - left_strength) / steps as f64;

    t.hit_something = false;
    t.wall_sliding = false;
    let mut wall_tangent_axis = 0i32;

    for _ in 0..steps {
        t.rotation = norm_rot(t.rotation + turn_size);
        let rad = (t.rotation - 90.0) * DEG;
        t.x += rad.cos() * move_size;
        t.y += rad.sin() * move_size;
    }

    if any_side_hit(arena, t) {
        t.x = old_x;
        t.y = old_y;
        t.rotation = old_rot;
        for _ in 0..steps {
            let step_old_x = t.x;
            let step_old_y = t.y;
            let step_old_rot = t.rotation;
            t.rotation = norm_rot(t.rotation + turn_size);
            if any_side_hit(arena, t) {
                if separate_from_wall(arena, t, sep_base) {
                    t.wall_sliding = true;
                } else {
                    t.x = step_old_x;
                    t.y = step_old_y;
                    t.rotation = step_old_rot;
                    t.hit_something = true;
                }
            }
            let move_old_x = t.x;
            let move_old_y = t.y;
            let rad = (t.rotation - 90.0) * DEG;
            let dx = rad.cos() * move_size;
            let dy = rad.sin() * move_size;
            t.x += dx;
            t.y += dy;
            if move_size != 0.0 {
                let pts: &[[f64; 2]] = if move_size > 0.0 {
                    &HIT_POINTS_FRONT
                } else {
                    &HIT_POINTS_REAR
                };
                if !arena.is_guaranteed_clear(t.x, t.y) {
                    let s = t.display_scale;
                    let th = t.rotation * DEG;
                    let c = th.cos();
                    let sn = th.sin();
                    let mut hit_lead = false;
                    for p in pts {
                        if arena
                            .grid
                            .hit(t.x + s * (p[0] * c - p[1] * sn), t.y + s * (p[0] * sn + p[1] * c))
                        {
                            hit_lead = true;
                            break;
                        }
                    }
                    if hit_lead {
                        t.x = move_old_x;
                        t.y = move_old_y;
                        let tangent_axis = resolve_wall_contact(arena, t, scale, dx, dy);
                        if tangent_axis != 0 {
                            t.wall_sliding = true;
                            wall_tangent_axis = tangent_axis;
                        } else {
                            t.hit_something = true;
                        }
                    }
                }
                let _ = hit_check;
            }
        }
        if wall_tangent_axis != 0 {
            align_to_wall_tangent(arena, t, wall_tangent_axis);
        }
    }

    let offset = (360.0 + t.rotation) % t.turn_speed;
    if !t.hit_something && turn_size != 0.0 && offset != 0.0 {
        if offset < t.turn_speed / 2.0 {
            t.rotation = norm_rot(t.rotation - offset);
        } else {
            t.rotation = norm_rot(t.rotation + (t.turn_speed - offset));
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct FastBullet {
    owner: u8,
    x: f64,
    y: f64,
    x_speed: f64,
    y_speed: f64,
    lifetime: i32,
    deadly: i32,
    has_bounced: bool,
    just_created: bool,
    removed: bool,
}

impl Default for FastBullet {
    fn default() -> Self {
        Self {
            owner: 0,
            x: 0.0,
            y: 0.0,
            x_speed: 0.0,
            y_speed: 0.0,
            lifetime: 0,
            deadly: 0,
            has_bounced: false,
            just_created: false,
            removed: true,
        }
    }
}

impl FastBullet {
    #[inline]
    fn from_view(v: &BulletView) -> Self {
        Self {
            owner: v.owner as u8,
            x: v.x,
            y: v.y,
            x_speed: v.x_speed,
            y_speed: v.y_speed,
            lifetime: v.lifetime,
            deadly: v.deadly,
            has_bounced: v.has_bounced,
            just_created: false,
            removed: false,
        }
    }

    #[inline]
    fn spawn_from_tank(owner: u8, t: &FastTank, scale: f64) -> Self {
        let rad = (t.rotation - 90.0) * DEG;
        Self {
            owner,
            x: t.x + rad.cos() * scale * 4.5 / 16.0,
            y: t.y + rad.sin() * scale * 4.5 / 16.0,
            x_speed: rad.cos() * BULLET_SPEED_BASE / BULLET_SUBSTEPS as f64 * (scale / 50.0),
            y_speed: rad.sin() * BULLET_SPEED_BASE / BULLET_SUBSTEPS as f64 * (scale / 50.0),
            lifetime: BULLET_LIFETIME,
            deadly: 0,
            has_bounced: false,
            just_created: true,
            removed: false,
        }
    }

    #[inline(always)]
    fn step_substeps(&mut self, grid: &FastWallGrid) {
        for _ in 0..BULLET_SUBSTEPS {
            let prev_x = self.x;
            let prev_y = self.y;
            self.x += self.x_speed;
            self.y += self.y_speed;
            if grid.hit(self.x, self.y) {
                self.has_bounced = true;
                let hit_on_x_invert = grid.hit(prev_x - self.x_speed, prev_y + self.y_speed);
                let hit_on_y_invert = grid.hit(prev_x + self.x_speed, prev_y - self.y_speed);
                if hit_on_x_invert && !hit_on_y_invert {
                    self.y_speed = -self.y_speed;
                } else if hit_on_y_invert && !hit_on_x_invert {
                    self.x_speed = -self.x_speed;
                } else {
                    self.x_speed = -self.x_speed;
                    self.y_speed = -self.y_speed;
                }
                self.x = prev_x + self.x_speed;
                self.y = prev_y + self.y_speed;
            }
        }
    }
}

const MAX_SIM_BULLETS: usize = 16;
const MAX_PRE_FRAMES: usize = 76;

#[derive(Clone, Copy, Default)]
struct PreBulletPos {
    x: f64,
    y: f64,
    bounced: bool,
    active: bool,
}

struct PreSteppedBullets {
    count: usize,
    owners: [u8; MAX_SIM_BULLETS],
    deadly: [i32; MAX_SIM_BULLETS],
    frames: [[PreBulletPos; MAX_PRE_FRAMES]; MAX_SIM_BULLETS],
}

impl PreSteppedBullets {
    fn build(arena: &FastArena, obs: &Observation<'_>, max_h: usize) -> Self {
        let count = obs.bullets.len().min(MAX_SIM_BULLETS);
        let mut owners = [0u8; MAX_SIM_BULLETS];
        let mut deadly = [0i32; MAX_SIM_BULLETS];
        let mut frames = [[PreBulletPos::default(); MAX_PRE_FRAMES]; MAX_SIM_BULLETS];
        let h = max_h.min(MAX_PRE_FRAMES);

        for (i, bv) in obs.bullets.iter().take(count).enumerate() {
            let mut b = FastBullet::from_view(bv);
            owners[i] = b.owner;
            deadly[i] = b.deadly;
            for slot in frames[i].iter_mut().take(h) {
                if b.removed || b.lifetime <= 0 {
                    break;
                }
                b.step_substeps(&arena.grid);
                *slot = PreBulletPos {
                    x: b.x,
                    y: b.y,
                    bounced: b.has_bounced,
                    active: true,
                };
                b.lifetime -= 1;
            }
        }
        Self {
            count,
            owners,
            deadly,
            frames,
        }
    }
}

#[cfg(test)]
#[derive(Clone, Copy, Debug)]
struct FastState {
    tanks: [FastTank; 2],
    bullets: [FastBullet; MAX_SIM_BULLETS],
    nbullets: usize,
}

#[cfg(test)]
impl FastState {
    fn from_obs(obs: &Observation<'_>) -> Self {
        let mut bullets = [FastBullet::default(); MAX_SIM_BULLETS];
        let n = obs.bullets.len().min(MAX_SIM_BULLETS);
        for (i, b) in obs.bullets.iter().take(n).enumerate() {
            bullets[i] = FastBullet::from_view(b);
        }
        Self {
            tanks: [
                FastTank::from_view(&obs.tanks[0]),
                FastTank::from_view(&obs.tanks[1]),
            ],
            bullets,
            nbullets: n,
        }
    }

    fn step(&mut self, arena: &FastArena, a0: (i8, i8, bool), a1: (i8, i8, bool)) {
        let actions = [a0, a1];
        for idx in 0..2 {
            if !self.tanks[idx].alive {
                continue;
            }
            let (thr, trn, wants_fire) = actions[idx];
            let trig_was_released = self.tanks[idx].trigger_released;
            step_tank_kinematics(arena, &mut self.tanks[idx], thr, trn);
            if wants_fire && trig_was_released && self.tanks[idx].bullets_fired < arena.max_bullets {
                self.tanks[idx].trigger_released = false;
                self.tanks[idx].bullets_fired += 1;
                if self.nbullets < MAX_SIM_BULLETS {
                    self.bullets[self.nbullets] =
                        FastBullet::spawn_from_tank(idx as u8, &self.tanks[idx], arena.scale);
                    self.nbullets += 1;
                }
            } else if !wants_fire {
                self.tanks[idx].trigger_released = true;
            }
        }

        let n = self.nbullets;
        for i in 0..n {
            if self.bullets[i].just_created {
                self.bullets[i].just_created = false;
                continue;
            }
            if self.bullets[i].removed {
                continue;
            }
            let mut b = self.bullets[i];
            b.step_substeps(&arena.grid);
            if b.deadly == 0 {
                for victim in 0..2usize {
                    if victim == b.owner as usize && !b.has_bounced {
                        continue;
                    }
                    if self.tanks[victim].alive && self.tanks[victim].point_in_shape(b.x, b.y) {
                        self.tanks[b.owner as usize].bullets_fired -= 1;
                        self.tanks[victim].alive = false;
                        b.removed = true;
                    }
                }
            }
            b.lifetime -= 1;
            if b.lifetime <= 0 && !b.removed {
                self.tanks[b.owner as usize].bullets_fired -= 1;
                b.removed = true;
            }
            self.bullets[i] = b;
        }
        let mut write = 0usize;
        for read in 0..self.nbullets {
            if !self.bullets[read].removed {
                if write != read {
                    self.bullets[write] = self.bullets[read];
                }
                write += 1;
            }
        }
        self.nbullets = write;
    }
}

// ============================================================================
// 2. Exact Opponent Action & Style Tracker (`OpponentTracker`)
// ============================================================================

#[derive(Clone, Debug)]
struct OpponentTracker {
    initialized: bool,
    prev_tank: FastTank,
    max_bullet_id: u32,
    last_move: (i8, i8),
    stationary_streak: u32,
    persistence_ema: f64,
    camp_cell: (usize, usize),
    camp_frames: u32,
}

impl OpponentTracker {
    fn new() -> Self {
        Self {
            initialized: false,
            prev_tank: FastTank {
                x: 0.0,
                y: 0.0,
                rotation: 0.0,
                alive: true,
                forward_speed: 4.0,
                backup_speed: 2.5,
                turn_speed: 10.0,
                display_scale: 0.275,
                bullets_fired: 0,
                trigger_released: true,
                hit_something: false,
                wall_sliding: false,
            },
            max_bullet_id: 0,
            last_move: (0, 0),
            stationary_streak: 0,
            persistence_ema: 0.80,
            camp_cell: (0, 0),
            camp_frames: 0,
        }
    }

    fn reset(&mut self) {
        *self = Self::new();
    }

    fn update(&mut self, arena: &FastArena, obs: &Observation<'_>, enemy_seat: usize) {
        let curr = FastTank::from_view(&obs.tanks[enemy_seat]);
        let curr_max_id = obs
            .bullets
            .iter()
            .map(|b| b.id)
            .max()
            .unwrap_or(self.max_bullet_id);
        let cell = arena.cell_of_point(curr.x, curr.y);

        if !self.initialized || obs.tick == 0 {
            self.initialized = true;
            self.prev_tank = curr;
            self.max_bullet_id = curr_max_id;
            self.camp_cell = cell;
            self.camp_frames = 1;
            return;
        }

        if !curr.alive {
            self.prev_tank = curr;
            self.max_bullet_id = curr_max_id;
            return;
        }

        let moved_dist = (curr.x - self.prev_tank.x).hypot(curr.y - self.prev_tank.y);
        let turned_deg = shortest_deg_diff(curr.rotation, self.prev_tank.rotation).abs();
        if moved_dist < 1e-4 && turned_deg < 1e-3 {
            self.stationary_streak += 1;
            self.last_move = (0, 0);
            self.persistence_ema = (0.94 * self.persistence_ema + 0.06).clamp(0.30, 0.96);
        } else {
            self.stationary_streak = 0;
            let order = [
                self.last_move,
                (1, 0),
                (-1, 0),
                (0, -1),
                (0, 1),
                (1, -1),
                (1, 1),
                (-1, -1),
                (-1, 1),
                (0, 0),
            ];
            let mut best_pair = (0i8, 0i8);
            let mut best_err = f64::INFINITY;
            for &(thr, trn) in &order {
                let mut probe = self.prev_tank;
                step_tank_kinematics(arena, &mut probe, thr, trn);
                let dx = probe.x - curr.x;
                let dy = probe.y - curr.y;
                let drot = shortest_deg_diff(probe.rotation, curr.rotation) * 0.05;
                let err = dx * dx + dy * dy + drot * drot;
                if err < best_err - 1e-11 {
                    best_err = err;
                    best_pair = (thr, trn);
                }
            }
            let same = best_pair == self.last_move;
            self.persistence_ema =
                (0.94 * self.persistence_ema + if same { 0.06 } else { 0.0 }).clamp(0.30, 0.96);
            self.last_move = best_pair;
        }

        if cell == self.camp_cell {
            self.camp_frames += 1;
        } else {
            self.camp_cell = cell;
            self.camp_frames = 1;
        }

        self.prev_tank = curr;
        self.max_bullet_id = curr_max_id;
    }

    fn action_weights(&self) -> [f64; 9] {
        let mut w = [0.05f64; 9];
        let curr_i = move_pair_idx(self.last_move.0, self.last_move.1);
        let idle_i = move_pair_idx(0, 0);

        if self.stationary_streak >= 5 {
            let stay_boost = (0.45 + 0.04 * (self.stationary_streak.min(12) as f64)).min(0.86);
            for v in &mut w {
                *v = (1.0 - stay_boost) / 8.0;
            }
            w[idle_i] = stay_boost;
            return w;
        }

        let p_hold = (0.28 + 0.35 * self.persistence_ema).clamp(0.25, 0.62);
        w[curr_i] += p_hold;
        let straight_i = move_pair_idx(self.last_move.0, 0);
        w[straight_i] += 0.14;
        w[idle_i] += 0.06;
        if self.last_move.0 != 0 {
            w[move_pair_idx(self.last_move.0, -1)] += 0.06;
            w[move_pair_idx(self.last_move.0, 1)] += 0.06;
            w[move_pair_idx(-self.last_move.0, 0)] += 0.07;
        } else {
            w[move_pair_idx(1, 0)] += 0.09;
            w[move_pair_idx(-1, 0)] += 0.09;
        }
        let sum: f64 = w.iter().sum();
        for v in &mut w {
            *v /= sum;
        }
        w
    }

    fn disarmed_window(&self, obs: &Observation<'_>, enemy_seat: usize) -> i32 {
        let et = &obs.tanks[enemy_seat];
        if et.bullets_fired < obs.max_bullets {
            return 0;
        }
        obs.bullets
            .iter()
            .filter(|b| b.owner == enemy_seat)
            .map(|b| b.lifetime)
            .min()
            .unwrap_or(0)
    }
}

// ============================================================================
// 3. 10-Degree Lattice Tactical Field (`TacticalField`)
// ============================================================================

const FIELD_AIM_BINS: usize = 36;
const FIELD_MAX_FRAMES: usize = 74;

#[derive(Clone, Debug)]
struct TacticalField {
    indirect_score: Vec<f64>,
    direct_score: Vec<f64>,
    enemy_threat: Vec<f64>,
    guidance: Vec<f64>,
    aim_hist: Vec<u16>,
}

impl TacticalField {
    fn build(arena: &FastArena, enemy_cell: (usize, usize)) -> Self {
        let w = arena.w;
        let h = arena.h;
        let n = w * h;
        let scale = arena.scale;

        let mut indirect_hits = vec![0u32; n];
        let mut direct_hits = vec![0u32; n];
        let mut min_frames = vec![FIELD_MAX_FRAMES as f64; n];
        let mut aim_hist = vec![0u16; n * FIELD_AIM_BINS];

        let cx_px = (enemy_cell.0 as f64 + 0.5) * scale;
        let cy_px = (enemy_cell.1 as f64 + 0.5) * scale;
        let off = 0.14 * scale;
        let origins = [
            (cx_px, cy_px),
            (cx_px - off, cy_px - off),
            (cx_px + off, cy_px - off),
            (cx_px - off, cy_px + off),
            (cx_px + off, cy_px + off),
        ];

        let sub_speed = BULLET_SPEED_BASE / BULLET_SUBSTEPS as f64 * (scale / 50.0);
        let muzzle_offset = scale * 4.5 / 16.0;
        let min_dist_sq = (0.55 * scale).powi(2);

        let mut cell_direct_stamp = vec![0u32; n];
        let mut cell_indirect_stamp = vec![0u32; n];
        let mut bin_stamp = vec![0u32; n * FIELD_AIM_BINS];
        let mut gen = 0u32;

        for &(ox, oy) in &origins {
            if arena.grid.hit(ox, oy) {
                continue;
            }
            for bin in 0..FIELD_AIM_BINS {
                gen += 1;
                let rot_deg = bin as f64 * 10.0;
                let rad = (rot_deg - 90.0) * DEG;
                let mut b = FastBullet {
                    owner: 0,
                    x: ox,
                    y: oy,
                    x_speed: rad.cos() * sub_speed,
                    y_speed: rad.sin() * sub_speed,
                    lifetime: FIELD_MAX_FRAMES as i32,
                    deadly: 0,
                    has_bounced: false,
                    just_created: false,
                    removed: false,
                };
                let mut bounces = 0u8;

                for frame in 1..=FIELD_MAX_FRAMES {
                    let was_bounced = b.has_bounced;
                    let pvx = b.x_speed;
                    let pvy = b.y_speed;
                    b.step_substeps(&arena.grid);
                    if b.has_bounced && (!was_bounced || b.x_speed != pvx || b.y_speed != pvy) {
                        bounces = bounces.saturating_add(1);
                        if bounces > 2 {
                            break;
                        }
                    }

                    let spd = b.x_speed.hypot(b.y_speed).max(1e-12);
                    let sx = b.x + muzzle_offset * (b.x_speed / spd);
                    let sy = b.y + muzzle_offset * (b.y_speed / spd);
                    if arena.grid.hit(sx, sy) {
                        continue;
                    }
                    if bounces == 0 && (sx - ox).powi(2) + (sy - oy).powi(2) < min_dist_sq {
                        continue;
                    }
                    let cxi = (sx / scale).floor() as isize;
                    let cyi = (sy / scale).floor() as isize;
                    if cxi < 0 || cxi >= w as isize || cyi < 0 || cyi >= h as isize {
                        continue;
                    }
                    let ci = cxi as usize * h + cyi as usize;
                    if !arena.reachable[ci] {
                        continue;
                    }

                    let fwd_rad = (-b.y_speed).atan2(-b.x_speed);
                    let fwd_deg = (fwd_rad / DEG + 90.0).rem_euclid(360.0);
                    let fwd_bin = ((fwd_deg / 10.0).round() as usize) % FIELD_AIM_BINS;

                    if bounces == 0 {
                        if cell_direct_stamp[ci] != gen {
                            cell_direct_stamp[ci] = gen;
                            direct_hits[ci] += 1;
                        }
                    } else if cell_indirect_stamp[ci] != gen {
                        cell_indirect_stamp[ci] = gen;
                        indirect_hits[ci] += if bounces == 1 { 2 } else { 1 };
                    }

                    let bi = ci * FIELD_AIM_BINS + fwd_bin;
                    if bin_stamp[bi] != gen {
                        bin_stamp[bi] = gen;
                        aim_hist[bi] = aim_hist[bi].saturating_add(if bounces <= 1 { 3 } else { 1 });
                    }
                    if (frame as f64) < min_frames[ci] {
                        min_frames[ci] = frame as f64;
                    }
                }
            }
        }

        let max_ind = (*indirect_hits.iter().max().unwrap_or(&1)).max(1) as f64;
        let max_dir = (*direct_hits.iter().max().unwrap_or(&1)).max(1) as f64;

        let mut indirect_score = vec![0.0f64; n];
        let mut direct_score = vec![0.0f64; n];
        let mut enemy_threat = vec![0.0f64; n];

        for i in 0..n {
            if !arena.reachable[i] {
                continue;
            }
            indirect_score[i] = (indirect_hits[i] as f64 + 1.0).ln() / (max_ind + 1.0).ln();
            direct_score[i] = (direct_hits[i] as f64 + 1.0).ln() / (max_dir + 1.0).ln();
            let fast_factor = (-min_frames[i] / 26.0).exp();
            enemy_threat[i] = direct_score[i] * (0.35 + 0.65 * fast_factor);
        }

        let mut source_quality = vec![0.0f64; n];
        let mut max_sq = 0.0f64;
        for cx in 0..w {
            for cy in 0..h {
                let i = cx * h + cy;
                if !arena.reachable[i] || (cx, cy) == enemy_cell {
                    continue;
                }
                let dead_pen = if arena.dead_end_depth[i] > 0.0 {
                    0.35 / (1.0 + arena.dead_end_depth[i])
                } else {
                    1.0
                };
                let gdist = arena.geodesic((cx, cy), enemy_cell);
                let range_pref = if (1.2..=3.8).contains(&gdist) {
                    1.0
                } else if gdist < 1.2 {
                    0.75
                } else {
                    (-0.20 * (gdist - 3.8)).exp()
                };
                let raw =
                    (0.68 * indirect_score[i] + 0.45 * direct_score[i] * (1.0 - 0.30 * enemy_threat[i]))
                        * dead_pen
                        * range_pref;
                source_quality[i] = raw;
                if raw > max_sq {
                    max_sq = raw;
                }
            }
        }

        let mut guidance = vec![0.0f64; n];
        if max_sq > 1e-6 {
            let cutoff = 0.60 * max_sq;
            for sx in 0..w {
                for sy in 0..h {
                    let si = sx * h + sy;
                    let sq = source_quality[si];
                    if sq < cutoff {
                        continue;
                    }
                    for cx in 0..w {
                        for cy in 0..h {
                            let ci = cx * h + cy;
                            if !arena.reachable[ci] {
                                continue;
                            }
                            let d = arena.geodesic((sx, sy), (cx, cy));
                            if d.is_finite() {
                                let val = (sq / max_sq) * (-0.22 * d).exp();
                                if val > guidance[ci] {
                                    guidance[ci] = val;
                                }
                            }
                        }
                    }
                }
            }
        }

        Self {
            indirect_score,
            direct_score,
            enemy_threat,
            guidance,
            aim_hist,
        }
    }

    fn best_rot_deg(&self, h: usize, cx: usize, cy: usize, curr_rot_deg: f64) -> Option<(f64, f64)> {
        let base = (cx * h + cy) * FIELD_AIM_BINS;
        let mut peak = 0u16;
        let mut sum = 0u32;
        for b in 0..FIELD_AIM_BINS {
            let v = self.aim_hist[base + b];
            if v > peak {
                peak = v;
            }
            sum += v as u32;
        }
        if peak == 0 || sum == 0 {
            return None;
        }
        let thresh = ((peak as f64) * 0.82).ceil() as u16;
        let mut best_bin = 0usize;
        let mut best_err = f64::INFINITY;
        for b in 0..FIELD_AIM_BINS {
            if self.aim_hist[base + b] >= thresh {
                let deg = norm_rot(b as f64 * 10.0);
                let err = shortest_deg_diff(deg, curr_rot_deg).abs();
                if err < best_err {
                    best_err = err;
                    best_bin = b;
                }
            }
        }
        Some((norm_rot(best_bin as f64 * 10.0), peak as f64 / sum as f64))
    }
}

// ============================================================================
// 4. Exact Forward Ballistics, Ghost Cones & Fast Minimax FireOracle
// ============================================================================

const TRACE_FRAMES: usize = 110;
const EVASION_EVAL_FRAMES: usize = 36;

#[derive(Clone, Copy, Default)]
struct BulletSample {
    x: f64,
    y: f64,
    bounced: bool,
}

#[inline]
fn trace_exact_bullet(
    arena: &FastArena,
    shooter: &FastTank,
    rot_deg: f64,
    out: &mut [BulletSample; TRACE_FRAMES],
    max_frames: usize,
) -> usize {
    let mut dummy = *shooter;
    dummy.rotation = rot_deg;
    let mut b = FastBullet::spawn_from_tank(0, &dummy, arena.scale);
    let limit = max_frames.min(TRACE_FRAMES).min(BULLET_LIFETIME as usize);
    for (t, slot) in out.iter_mut().take(limit).enumerate() {
        b.step_substeps(&arena.grid);
        *slot = BulletSample {
            x: b.x,
            y: b.y,
            bounced: b.has_bounced,
        };
        if t + 1 >= BULLET_LIFETIME as usize {
            return t + 1;
        }
    }
    limit
}

#[derive(Clone, Copy)]
struct AdversarialCone {
    paths: [(usize, f64, [BulletSample; 32], usize); 5],
    count: usize,
}

impl AdversarialCone {
    fn build(
        arena: &FastArena,
        obs: &Observation<'_>,
        enemy_seat: usize,
        tracker: &OpponentTracker,
    ) -> Self {
        let mut cone = Self {
            paths: [(0, 0.0, [BulletSample::default(); 32], 0); 5],
            count: 0,
        };
        let et_view = &obs.tanks[enemy_seat];
        if !et_view.alive || et_view.bullets_fired >= obs.max_bullets {
            return cone;
        }
        let base_enemy = FastTank::from_view(et_view);
        let mut scratch = [BulletSample::default(); TRACE_FRAMES];
        let thr = tracker.last_move.0;

        if et_view.trigger_released {
            for &(t_thr, t_trn, w) in &[(thr, 0i8, 1.0), (thr, -1i8, 0.62), (thr, 1i8, 0.62)] {
                let mut e_after = base_enemy;
                step_tank_kinematics(arena, &mut e_after, t_thr, t_trn);
                let n = trace_exact_bullet(arena, &e_after, e_after.rotation, &mut scratch, 32);
                let idx = cone.count;
                cone.paths[idx].0 = 0;
                cone.paths[idx].1 = w;
                cone.paths[idx].2[..n].copy_from_slice(&scratch[..n]);
                cone.paths[idx].3 = n;
                cone.count += 1;
            }
            for &(t_trn, w) in &[(-1i8, 0.35), (1i8, 0.35)] {
                let mut e_after = base_enemy;
                step_tank_kinematics(arena, &mut e_after, thr, t_trn);
                step_tank_kinematics(arena, &mut e_after, thr, t_trn);
                let n = trace_exact_bullet(arena, &e_after, e_after.rotation, &mut scratch, 30);
                let idx = cone.count;
                cone.paths[idx].0 = 1;
                cone.paths[idx].1 = w;
                cone.paths[idx].2[..n].copy_from_slice(&scratch[..n]);
                cone.paths[idx].3 = n;
                cone.count += 1;
            }
        } else {
            for &(t_trn, w) in &[(0i8, 0.75), (-1i8, 0.50), (1i8, 0.50)] {
                let mut e_after = base_enemy;
                step_tank_kinematics(arena, &mut e_after, thr, t_trn);
                step_tank_kinematics(arena, &mut e_after, thr, t_trn);
                let n = trace_exact_bullet(arena, &e_after, e_after.rotation, &mut scratch, 30);
                let idx = cone.count;
                cone.paths[idx].0 = 1;
                cone.paths[idx].1 = w;
                cone.paths[idx].2[..n].copy_from_slice(&scratch[..n]);
                cone.paths[idx].3 = n;
                cone.count += 1;
            }
        }
        cone
    }

    #[inline(always)]
    fn danger_at(&self, my_hb: &FastHitBox, frame: usize, scale: f64) -> (bool, f64) {
        if self.count == 0 || !my_hb.alive {
            return (false, 0.0);
        }
        let mut direct_frame0_hit = false;
        let mut worst = 0.0f64;
        for i in 0..self.count {
            let (delay, w, ref samples, len) = self.paths[i];
            if frame <= delay {
                continue;
            }
            let sample_idx = frame - delay - 1;
            if sample_idx >= len {
                continue;
            }
            let s = samples[sample_idx];
            if my_hb.point_in_shape(s.x, s.y) {
                let flight = (sample_idx + 1) as f64;
                let urgency = w * (-flight / 13.0).exp();
                if delay == 0 && i == 0 && flight <= 14.0 {
                    direct_frame0_hit = true;
                }
                if urgency > worst {
                    worst = urgency;
                }
            } else if sample_idx < 12 {
                let d_cells = my_hb.dist_to_shape_px(s.x, s.y) / scale;
                if d_cells < 0.13 {
                    let graze =
                        0.22 * w * (1.0 - d_cells / 0.13) * (-(sample_idx as f64) / 10.0).exp();
                    if graze > worst {
                        worst = graze;
                    }
                }
            }
        }
        (direct_frame0_hit, worst)
    }
}

#[derive(Clone, Copy, Debug)]
struct ShotEval {
    worth_firing: bool,
    checkmate: bool,
    bonus_score: f64,
}

impl ShotEval {
    const NONE: Self = Self {
        worth_firing: false,
        checkmate: false,
        bonus_score: -1e9,
    };
}

struct EnemyEscapeBaseline {
    hitboxes: [[FastHitBox; TRACE_FRAMES]; 9],
    alive_until: [usize; 9],
    safe_count: usize,
    safe_mass: f64,
    weights: [f64; 9],
}

impl EnemyEscapeBaseline {
    fn compute(
        arena: &FastArena,
        obs: &Observation<'_>,
        enemy_seat: usize,
        pre_bullets: &PreSteppedBullets,
        tracker: &OpponentTracker,
    ) -> Self {
        let base_enemy = FastTank::from_view(&obs.tanks[enemy_seat]);
        let mut hitboxes = [[FastHitBox::default(); TRACE_FRAMES]; 9];
        let mut alive_until = [usize::MAX; 9];
        let weights = tracker.action_weights();
        let curr_m = move_pair_idx(tracker.last_move.0, tracker.last_move.1);
        let idle_m = move_pair_idx(0, 0);

        for (m, &(thr, trn)) in MOVE_PAIRS.iter().enumerate() {
            let mut et = base_enemy;
            let mut stalled = false;
            let mut cached_hb = FastHitBox::from_tank(&et);
            let max_f = if m == curr_m || m == idle_m {
                TRACE_FRAMES
            } else {
                EVASION_EVAL_FRAMES
            };

            for f in 0..TRACE_FRAMES {
                if !et.alive {
                    hitboxes[m][f] = FastHitBox::default();
                    continue;
                }
                if f < max_f && !stalled {
                    let (px, py, prot) = (et.x, et.y, et.rotation);
                    let cur_trn = if f < EVASION_EVAL_FRAMES { trn } else { 0 };
                    let cur_thr = if f < 75 { thr } else { 0 };
                    step_tank_kinematics(arena, &mut et, cur_thr, cur_trn);
                    if cur_trn == trn
                        && (et.x - px).abs() < 1e-12
                        && (et.y - py).abs() < 1e-12
                        && (et.rotation - prot).abs() < 1e-12
                    {
                        // Fixed-point reached (stationary or corner-stopped): skip redundant physics!
                        stalled = true;
                    }
                    cached_hb = FastHitBox::from_tank(&et);
                }

                if f < MAX_PRE_FRAMES {
                    for bi in 0..pre_bullets.count {
                        if pre_bullets.deadly[bi] != 0 {
                            continue;
                        }
                        let pb = pre_bullets.frames[bi][f];
                        if !pb.active {
                            continue;
                        }
                        if pre_bullets.owners[bi] as usize == enemy_seat && !pb.bounced {
                            continue;
                        }
                        if cached_hb.point_in_shape(pb.x, pb.y) {
                            et.alive = false;
                            alive_until[m] = f + 1;
                            cached_hb = FastHitBox::default();
                            break;
                        }
                    }
                }
                hitboxes[m][f] = cached_hb;
            }
        }

        let mut safe_count = 0usize;
        let mut safe_mass = 0.0f64;
        for m in 0..9 {
            if alive_until[m] > EVASION_EVAL_FRAMES {
                safe_count += 1;
                safe_mass += weights[m];
            }
        }

        Self {
            hitboxes,
            alive_until,
            safe_count,
            safe_mass,
            weights,
        }
    }

    fn evaluate_shot(
        &self,
        arena: &FastArena,
        me_after_frame0: &FastTank,
        free_slots_before_shot: i32,
        max_bullets: i32,
        curr_tick: u32,
        ticks_without_shot: u32,
        tracker: &OpponentTracker,
        out_samples: &mut [BulletSample; TRACE_FRAMES],
    ) -> (ShotEval, usize) {
        let len = trace_exact_bullet(
            arena,
            me_after_frame0,
            me_after_frame0.rotation,
            out_samples,
            TRACE_FRAMES,
        );

        let curr_m = move_pair_idx(tracker.last_move.0, tracker.last_move.1);
        let idle_m = move_pair_idx(0, 0);
        let mut hit_frame_by_m = [usize::MAX; 9];
        let mut new_hit_any = false;

        for m in 0..9 {
            let max_m_frames = if m == curr_m || m == idle_m {
                len
            } else {
                len.min(EVASION_EVAL_FRAMES)
            };
            let check_limit = max_m_frames.min(self.alive_until[m].saturating_sub(1));
            for (t, s) in out_samples.iter().enumerate().take(check_limit) {
                if self.hitboxes[m][t].point_in_shape(s.x, s.y) {
                    hit_frame_by_m[m] = t + 1;
                    new_hit_any = true;
                    break;
                }
            }
        }

        if !new_hit_any {
            return (ShotEval::NONE, len);
        }

        let mut safe_after_count = 0usize;
        let mut safe_after_mass = 0.0f64;
        let mut weighted_kill = 0.0f64;
        let mut fastest_hit = usize::MAX;

        for m in 0..9 {
            let death_t = self.alive_until[m].min(hit_frame_by_m[m]);
            if death_t > EVASION_EVAL_FRAMES {
                safe_after_count += 1;
                safe_after_mass += self.weights[m];
            }
            if hit_frame_by_m[m] < usize::MAX {
                let tf = hit_frame_by_m[m];
                if tf < fastest_hit {
                    fastest_hit = tf;
                }
                let time_trust = if tracker.stationary_streak >= 8 {
                    (-((tf as f64 - 8.0).max(0.0)) / 95.0).exp()
                } else {
                    (-((tf as f64 - 6.0).max(0.0)) / 40.0).exp()
                };
                weighted_kill += self.weights[m] * time_trust;
            }
        }

        let checkmate = self.safe_count > 0 && safe_after_count == 0;
        let squeeze_routes = self.safe_count.saturating_sub(safe_after_count);
        let mass_squeezed = (self.safe_mass - safe_after_mass).max(0.0);
        let predicted_hit_frame = if hit_frame_by_m[curr_m] < usize::MAX {
            Some(hit_frame_by_m[curr_m])
        } else {
            None
        };

        let urgency_discount = if curr_tick > 480 || ticks_without_shot > 85 {
            0.70
        } else {
            1.0
        };
        let min_req_prob = match free_slots_before_shot {
            5 | 4 => 0.13 * urgency_discount,
            3 => 0.21 * urgency_discount,
            2 => 0.30 * urgency_discount,
            1 => 0.54,
            _ => 1.0,
        };

        let fast_snipe = fastest_hit <= 16 && weighted_kill >= 0.18;
        let strong_squeeze =
            free_slots_before_shot >= 2 && squeeze_routes >= 3 && mass_squeezed >= 0.23;
        let stationary_pick = tracker.stationary_streak >= 8
            && predicted_hit_frame.is_some()
            && (free_slots_before_shot >= 2 || fastest_hit <= 45);

        let worth_firing = checkmate
            || stationary_pick
            || (free_slots_before_shot >= 2 && fast_snipe)
            || (free_slots_before_shot == 1 && fastest_hit <= 22 && weighted_kill >= 0.30)
            || strong_squeeze
            || weighted_kill >= min_req_prob;

        if !worth_firing {
            return (
                ShotEval {
                    worth_firing: false,
                    checkmate,
                    bonus_score: -350.0,
                },
                len,
            );
        }

        let scarcity = 1.0 - (free_slots_before_shot as f64 / max_bullets.max(1) as f64);
        let ammo_cost = 180.0 + 340.0 * scarcity * scarcity;
        let mut bonus = if checkmate {
            13_500.0 - 18.0 * fastest_hit as f64
        } else {
            2_750.0 * weighted_kill
                + 950.0 * mass_squeezed
                + 135.0 * squeeze_routes as f64
                - 10.5 * fastest_hit.min(95) as f64
                - ammo_cost
        };
        if let Some(pt) = predicted_hit_frame {
            if pt <= 24 {
                bonus += 500.0 * (1.0 - pt as f64 / 26.0);
            }
        }

        (
            ShotEval {
                worth_firing: true,
                checkmate,
                bonus_score: bonus,
            },
            len,
        )
    }
}

fn scan_pre_aim_headings(
    arena: &FastArena,
    me: &FastTank,
    baseline: &EnemyEscapeBaseline,
    tracker: &OpponentTracker,
) -> Option<(f64, f64)> {
    let curr_m = move_pair_idx(tracker.last_move.0, tracker.last_move.1);
    let idle_m = move_pair_idx(0, 0);
    let me_hb = FastHitBox::from_tank(me);
    let mut samples = [BulletSample::default(); TRACE_FRAMES];

    let mut best_deg = 0.0f64;
    let mut best_val = 0.0f64;

    for bin in 0..36 {
        let deg = norm_rot(bin as f64 * 10.0);
        let turn_frames = (shortest_deg_diff(deg, me.rotation).abs() / 10.0).ceil() as usize;
        let len = trace_exact_bullet(arena, me, deg, &mut samples, 90);
        let mut hit_val = 0.0f64;
        for &(m, w) in &[(curr_m, 0.65), (idle_m, 0.35)] {
            for (t, s) in samples.iter().enumerate().take(len) {
                let enemy_t = turn_frames + t;
                if enemy_t >= TRACE_FRAMES || enemy_t + 1 >= baseline.alive_until[m] {
                    break;
                }
                if baseline.hitboxes[m][enemy_t].point_in_shape(s.x, s.y) {
                    if !(s.bounced && me_hb.point_in_shape(s.x, s.y)) {
                        hit_val += w * (-(enemy_t as f64 / 42.0)).exp();
                    }
                    break;
                }
            }
        }
        let val = hit_val / (1.0 + 0.10 * turn_frames as f64);
        if val > best_val + 0.025 {
            best_val = val;
            best_deg = deg;
        }
    }

    if best_val > 0.09 {
        Some((best_deg, best_val))
    } else {
        None
    }
}

// ============================================================================
// 5. Bi-Phase Trajectory Search (`MPC-2P`) & Post-Kill Survival Planner
// ============================================================================

#[derive(Clone, Copy, Debug)]
struct BiPhasePlan {
    first: (i8, i8, bool),
    split_frame: usize,
    second: (i8, i8, bool),
}

const MAX_MOVE_PLANS: usize = 43;
const COMBAT_HORIZON: usize = 24;

struct PurePrefixes {
    tanks: [[FastTank; COMBAT_HORIZON]; 9],
    hbs: [[FastHitBox; COMBAT_HORIZON]; 9],
}

impl PurePrefixes {
    fn compute(arena: &FastArena, start: &FastTank) -> Self {
        let hb0 = FastHitBox::from_tank(start);
        let mut tanks = [[*start; COMBAT_HORIZON]; 9];
        let mut hbs = [[hb0; COMBAT_HORIZON]; 9];
        for (m, &(thr, trn)) in MOVE_PAIRS.iter().enumerate() {
            let mut t = *start;
            let mut stalled = false;
            let mut cur_hb = hb0;
            for f in 0..COMBAT_HORIZON {
                if !stalled {
                    let (px, py, prot) = (t.x, t.y, t.rotation);
                    step_tank_kinematics(arena, &mut t, thr, trn);
                    if (t.x - px).abs() < 1e-12
                        && (t.y - py).abs() < 1e-12
                        && (t.rotation - prot).abs() < 1e-12
                    {
                        stalled = true;
                    }
                    cur_hb = FastHitBox::from_tank(&t);
                }
                tanks[m][f] = t;
                hbs[m][f] = cur_hb;
            }
        }
        Self { tanks, hbs }
    }
}

fn generate_movement_plans(has_bullets: bool) -> ([BiPhasePlan; MAX_MOVE_PLANS], usize) {
    let mut plans = [BiPhasePlan {
        first: (0, 0, false),
        split_frame: 32,
        second: (0, 0, false),
    }; MAX_MOVE_PLANS];
    let mut k = 0usize;

    // 1) 9 pure persistent actions
    for &(thr, trn) in &MOVE_PAIRS {
        plans[k] = BiPhasePlan {
            first: (thr, trn, false),
            split_frame: 99,
            second: (thr, trn, false),
        };
        k += 1;
    }

    // 2) 12 Turn-then-Straight plans (`20°, 50°, 80°`)
    for &thr in &[-1i8, 1i8] {
        for &trn in &[-1i8, 1i8] {
            for &split in &[2usize, 5, 8] {
                plans[k] = BiPhasePlan {
                    first: (thr, trn, false),
                    split_frame: split,
                    second: (thr, 0, false),
                };
                k += 1;
            }
        }
    }

    // 3) 8 Full-Circle Pivot-in-Place then Forward plans (`40°, 80°, 120°, 150°`)
    for &trn in &[-1i8, 1i8] {
        for &(split, thr2) in &[(4usize, 1i8), (8, 1), (12, 1), (15, 1)] {
            plans[k] = BiPhasePlan {
                first: (0, trn, false),
                split_frame: split,
                second: (thr2, 0, false),
            };
            k += 1;
        }
    }

    // 4) 6 K-turn / Reverse-Unwedge-then-Forward-Steer plans
    for &(trn1, split, trn2) in &[
        (-1i8, 5usize, 1i8),
        (-1, 6, 0),
        (1, 5, -1),
        (1, 6, 0),
        (0, 6, -1),
        (0, 6, 1),
    ] {
        plans[k] = BiPhasePlan {
            first: (-1, trn1, false),
            split_frame: split,
            second: (1, trn2, false),
        };
        k += 1;
    }

    // 5) 6 Sidestep / Peek-and-Brake / Juke plans (`first != (0, 0)` avoids procrastination paradox!)
    for &(thr1, split, thr2) in &[
        (1i8, 4usize, 0i8),
        (1, 5, -1),
        (1, 9, 0),
        (-1, 4, 0),
        (-1, 5, 1),
        (-1, 9, 0),
    ] {
        plans[k] = BiPhasePlan {
            first: (thr1, 0, false),
            split_frame: split,
            second: (thr2, 0, false),
        };
        k += 1;
    }

    // 6) Wait-for-Bullet-then-Dash plans ONLY when active bullets are flying!
    if has_bullets {
        for &thr2 in &[1i8, -1i8] {
            plans[k] = BiPhasePlan {
                first: (0, 0, false),
                split_frame: 4,
                second: (thr2, 0, false),
            };
            k += 1;
        }
    }

    (plans, k)
}

pub struct Gemini {
    arena: Option<FastArena>,
    arena_sig: (usize, usize, u64, usize),
    tracker: OpponentTracker,
    field_cache: HashMap<(usize, usize), TacticalField>,
    fine_dist_cache: Option<((usize, usize), Vec<f32>)>,
    visit_ticks: Vec<u16>,
    last_enemy_cell: Option<(usize, usize)>,
    active_plan: Option<(BiPhasePlan, usize, usize)>,
    prev_my_pose: Option<(f64, f64, f64)>,
    prev_action: (i8, i8, bool),
    no_effect_streak: u32,
    anchor_pos: Option<(f64, f64)>,
    anchor_stall_ticks: u32,
    ticks_without_shot: u32,
    post_kill_frames_left: i32,
    enemy_was_alive: bool,
}

pub type GeminiBot = Gemini;

impl Default for Gemini {
    fn default() -> Self {
        Self::new()
    }
}

impl Gemini {
    pub fn new() -> Self {
        Self {
            arena: None,
            arena_sig: (0, 0, 0, 0),
            tracker: OpponentTracker::new(),
            field_cache: HashMap::with_capacity(64),
            fine_dist_cache: None,
            visit_ticks: Vec::new(),
            last_enemy_cell: None,
            active_plan: None,
            prev_my_pose: None,
            prev_action: (0, 0, false),
            no_effect_streak: 0,
            anchor_pos: None,
            anchor_stall_ticks: 0,
            ticks_without_shot: 0,
            post_kill_frames_left: 75,
            enemy_was_alive: true,
        }
    }

    fn ensure_arena(&mut self, obs: &Observation<'_>) {
        let sig = (
            obs.map_width,
            obs.map_height,
            obs.scale.to_bits(),
            obs.walls.len(),
        );
        if obs.tick == 0 || self.arena.is_none() || self.arena_sig != sig {
            self.arena = Some(FastArena::from_obs(obs));
            self.arena_sig = sig;
            self.tracker.reset();
            self.field_cache.clear();
            self.fine_dist_cache = None;
            self.visit_ticks = vec![0u16; obs.map_width * obs.map_height];
            self.last_enemy_cell = None;
            self.active_plan = None;
            self.prev_my_pose = None;
            self.prev_action = (0, 0, false);
            self.no_effect_streak = 0;
            self.anchor_pos = None;
            self.anchor_stall_ticks = 0;
            self.ticks_without_shot = 0;
            self.post_kill_frames_left = 75;
            self.enemy_was_alive = true;
        }
    }

    fn observe_own_effect(&mut self, obs: &Observation<'_>, me_seat: usize) {
        let me = &obs.tanks[me_seat];
        if let Some((px, py, prot)) = self.prev_my_pose {
            let disp = (me.x - px).hypot(me.y - py);
            let drot = shortest_deg_diff(me.rotation, prot).abs();
            let asked_move = self.prev_action.0 != 0 || self.prev_action.1 != 0;
            if asked_move && disp < 1e-4 * obs.scale.max(1.0) && drot < 1e-3 {
                self.no_effect_streak += 1;
            } else {
                self.no_effect_streak = 0;
            }
        }
        if let Some(ref ar) = self.arena {
            let (cx, cy) = ar.cell_of_point(me.x, me.y);
            let ci = ar.cell_idx(cx, cy);
            if ci < self.visit_ticks.len() {
                self.visit_ticks[ci] = self.visit_ticks[ci].saturating_add(1);
            }
        }
        match self.anchor_pos {
            None => {
                self.anchor_pos = Some((me.x, me.y));
                self.anchor_stall_ticks = 0;
            }
            Some((ax, ay)) => {
                if (me.x - ax).hypot(me.y - ay) > 0.35 * obs.scale {
                    self.anchor_pos = Some((me.x, me.y));
                    self.anchor_stall_ticks = 0;
                } else {
                    self.anchor_stall_ticks = self.anchor_stall_ticks.saturating_add(1);
                }
            }
        }
    }

    fn record_decision(&mut self, obs: &Observation<'_>, me_seat: usize, act: (i8, i8, bool)) {
        let me = &obs.tanks[me_seat];
        if act.2 && me.trigger_released && me.bullets_fired < obs.max_bullets {
            self.ticks_without_shot = 0;
            self.visit_ticks.fill(0);
            self.active_plan = None;
        } else {
            self.ticks_without_shot = self.ticks_without_shot.saturating_add(1);
        }
        self.prev_my_pose = Some((me.x, me.y, me.rotation));
        self.prev_action = act;
    }

    fn decide_post_kill(&mut self, obs: &Observation<'_>, me_seat: usize) -> Action {
        if self.enemy_was_alive {
            self.enemy_was_alive = false;
            self.post_kill_frames_left = 75;
        } else {
            self.post_kill_frames_left = (self.post_kill_frames_left - 1).max(1);
        }

        if obs.bullets.is_empty() {
            let act = (0, 0, false);
            self.record_decision(obs, me_seat, act);
            return Action::IDLE;
        }

        let arena = self.arena.as_ref().unwrap();
        let max_bullet_life = obs.bullets.iter().map(|b| b.lifetime).max().unwrap_or(1);
        let horizon = (self.post_kill_frames_left.min(max_bullet_life).clamp(1, 75)) as usize;
        let pre_bullets = PreSteppedBullets::build(arena, obs, horizon);
        let (plans, n_plans) = generate_movement_plans(true);

        let mut best_first = (0i8, 0i8);
        let mut best_score = f64::NEG_INFINITY;

        for plan in &plans[..n_plans] {
            let mut me_t = FastTank::from_view(&obs.tanks[me_seat]);
            let mut survived = true;
            let mut death_frame = 0usize;
            let mut min_clear_cells = 10.0f64;
            let mut sum_clear_cells = 0.0f64;

            let mut phase_stalled = false;
            let mut hb = FastHitBox::from_tank(&me_t);

            for f in 0..horizon {
                if f == plan.split_frame {
                    phase_stalled = false;
                }
                let my_act = if f < plan.split_frame {
                    plan.first
                } else {
                    plan.second
                };
                if !phase_stalled {
                    let (px, py, prot) = (me_t.x, me_t.y, me_t.rotation);
                    step_tank_kinematics(arena, &mut me_t, my_act.0, my_act.1);
                    if (me_t.x - px).abs() < 1e-12
                        && (me_t.y - py).abs() < 1e-12
                        && (me_t.rotation - prot).abs() < 1e-12
                    {
                        phase_stalled = true;
                    }
                    hb = FastHitBox::from_tank(&me_t);
                }

                let mut frame_min = 10.0f64;
                let mut any_active = false;
                for bi in 0..pre_bullets.count {
                    let pb = pre_bullets.frames[bi][f];
                    if !pb.active {
                        continue;
                    }
                    any_active = true;
                    let own_unbounced = pre_bullets.owners[bi] as usize == me_seat && !pb.bounced;
                    if !own_unbounced && pre_bullets.deadly[bi] == 0 && hb.point_in_shape(pb.x, pb.y)
                    {
                        survived = false;
                        death_frame = f + 1;
                        break;
                    }
                    let d = hb.dist_to_shape_px(pb.x, pb.y) / arena.scale;
                    frame_min = frame_min.min(if own_unbounced { d + 0.35 } else { d });
                }
                if !survived {
                    break;
                }
                min_clear_cells = min_clear_cells.min(frame_min);
                sum_clear_cells += frame_min.min(4.0);
                if !any_active {
                    break;
                }
            }

            let mut score = if survived {
                100_000.0
                    + 800.0 * min_clear_cells.min(5.0)
                    + 8.0 * sum_clear_cells
                    - if plan.first.0 != 0 { 0.4 } else { 0.0 }
                    - if plan.first.1 != 0 { 0.2 } else { 0.0 }
            } else {
                -100_000.0 + 400.0 * death_frame as f64
            };

            if self.no_effect_streak > 0
                && plan.first.0 == self.prev_action.0
                && plan.first.1 == self.prev_action.1
            {
                score -= 500.0;
            }
            if plan.first != (0, 0, false)
                && (plan.first.0, plan.first.1) == (self.prev_action.0, self.prev_action.1)
            {
                score += 2.0;
            }

            if score > best_score {
                best_score = score;
                best_first = (plan.first.0, plan.first.1);
            }
        }

        let chosen = (best_first.0, best_first.1, false);
        self.record_decision(obs, me_seat, chosen);
        Action::new(chosen.0, chosen.1, false)
    }

    #[allow(clippy::too_many_arguments)]
    fn score_rollout_plan(
        arena: &FastArena,
        obs: &Observation<'_>,
        me_seat: usize,
        plan: &BiPhasePlan,
        prefixes: &PurePrefixes,
        shot_eval_and_trace: Option<(&ShotEval, &[BulletSample])>,
        pre_bullets: &PreSteppedBullets,
        enemy_rollout_hbs: &[FastHitBox; COMBAT_HORIZON],
        enemy_rollout_death: Option<(usize, bool)>,
        field: &TacticalField,
        fine_dist_map: &[f32],
        visit_ticks: &[u16],
        fine_d_start: f64,
        nav_rot_deg: f64,
        cone: &AdversarialCone,
        tracker: &OpponentTracker,
        disarmed_window: i32,
        ticks_without_shot: u32,
        anchor_stall_ticks: u32,
        pre_aim_target: Option<(f64, f64)>,
    ) -> f64 {
        let start_me = FastTank::from_view(&obs.tanks[me_seat]);
        let start_enemy = &obs.tanks[1 - me_seat];
        let mut me_t = start_me;
        let mut me_hb = FastHitBox::from_tank(&me_t);

        let mut survived_existing = true;
        let mut death_frame = 0usize;
        let mut active_kill_frame: Option<usize> = None;
        let mut enemy_self_kill_frame: Option<usize> = None;
        let mut min_bullet_clear = 8.0f64;
        let mut wall_contact_frames = 0usize;
        let mut peak_adv_danger = 0.0f64;
        let mut hit_by_enemy_frame0 = false;

        let mut enemy_dead_at = enemy_rollout_death.map(|(f, _)| f).unwrap_or(usize::MAX);
        if let Some((f, by_me)) = enemy_rollout_death {
            if by_me {
                active_kill_frame = Some(f);
            } else {
                enemy_self_kill_frame = Some(f);
            }
        }

        let new_bullet_trace = shot_eval_and_trace.map(|(_, tr)| tr);
        let mut new_bullet_absorbed = false;

        let p1_idx = move_pair_idx(plan.first.0, plan.first.1);
        let mut phase2_stalled = false;

        for f in 0..COMBAT_HORIZON {
            if f < plan.split_frame {
                // O(1) lookup from precomputed `PurePrefixes` — ZERO redundant tank physics!
                me_t = prefixes.tanks[p1_idx][f];
                me_hb = prefixes.hbs[p1_idx][f];
            } else if !phase2_stalled {
                let (px, py, prot) = (me_t.x, me_t.y, me_t.rotation);
                step_tank_kinematics(arena, &mut me_t, plan.second.0, plan.second.1);
                if (me_t.x - px).abs() < 1e-12
                    && (me_t.y - py).abs() < 1e-12
                    && (me_t.rotation - prot).abs() < 1e-12
                {
                    phase2_stalled = true;
                }
                me_hb = FastHitBox::from_tank(&me_t);
            }

            if me_t.hit_something || me_t.wall_sliding {
                wall_contact_frames += 1;
            }

            for bi in 0..pre_bullets.count {
                let pb = pre_bullets.frames[bi][f];
                if !pb.active {
                    continue;
                }
                let own_unbounced = pre_bullets.owners[bi] as usize == me_seat && !pb.bounced;
                if own_unbounced {
                    continue;
                }
                if pre_bullets.deadly[bi] == 0 && me_hb.point_in_shape(pb.x, pb.y) {
                    survived_existing = false;
                    death_frame = f + 1;
                    break;
                }
                let d_cells = me_hb.dist_to_shape_px(pb.x, pb.y) / arena.scale;
                let effective = d_cells + 0.025 * f as f64;
                if effective < min_bullet_clear {
                    min_bullet_clear = effective;
                }
            }
            if !survived_existing {
                break;
            }

            if let Some(tr) = new_bullet_trace {
                if f >= 1 && !new_bullet_absorbed && f - 1 < tr.len() {
                    let s = tr[f - 1];
                    if s.bounced && me_hb.point_in_shape(s.x, s.y) {
                        survived_existing = false;
                        death_frame = f + 1;
                        break;
                    }
                    if s.bounced {
                        let d_cells = me_hb.dist_to_shape_px(s.x, s.y) / arena.scale;
                        let effective = d_cells + 0.025 * f as f64;
                        if effective < min_bullet_clear {
                            min_bullet_clear = effective;
                        }
                    }
                    if f + 1 < enemy_dead_at && enemy_rollout_hbs[f].point_in_shape(s.x, s.y) {
                        enemy_dead_at = f + 1;
                        active_kill_frame = Some(f + 1);
                        enemy_self_kill_frame = None;
                        new_bullet_absorbed = true;
                    }
                }
            }

            if f + 1 < enemy_dead_at && f < 22 {
                let (frame0_hit, adv_d) = cone.danger_at(&me_hb, f + 1, arena.scale);
                if frame0_hit {
                    hit_by_enemy_frame0 = true;
                }
                if adv_d > peak_adv_danger {
                    peak_adv_danger = adv_d;
                }
            }
        }

        if !survived_existing {
            return -1_000_000.0 + 600.0 * death_frame as f64;
        }

        let mut score = 0.0f64;

        if min_bullet_clear < 0.40 {
            let pen = (0.40 - min_bullet_clear) / 0.40;
            score -= 1_950.0 * pen * pen;
        } else {
            score += 42.0 * min_bullet_clear.min(2.4);
        }

        if hit_by_enemy_frame0 {
            score -= 3_400.0;
        }
        score -= 1_450.0 * peak_adv_danger;

        if let Some((se, _)) = shot_eval_and_trace {
            score += se.bonus_score;
        }
        if let Some(kf) = active_kill_frame {
            let base_kill = if shot_eval_and_trace.is_some_and(|(s, _)| s.checkmate) {
                2_600.0
            } else {
                8_200.0
            };
            score += base_kill - 22.0 * kf as f64;
        } else if let Some(sf) = enemy_self_kill_frame {
            score += 1_400.0 - 5.0 * sf as f64;
        }

        let (end_cx, end_cy) = arena.cell_of_point(me_t.x, me_t.y);
        let end_ci = arena.cell_idx(end_cx, end_cy);
        let (start_cx, start_cy) = arena.cell_of_point(start_me.x, start_me.y);
        let start_ci = arena.cell_idx(start_cx, start_cy);

        let my_free_slots = (obs.max_bullets - start_me.bullets_fired).max(0);
        let fine_d_end = arena.sample_fine_dist(fine_dist_map, me_t.x, me_t.y);
        let fine_progress = fine_d_start - fine_d_end;
        let net_disp = (me_t.x - start_me.x).hypot(me_t.y - start_me.y) / arena.scale;

        let unwedge = anchor_stall_ticks >= 16 && fine_d_start > 1.25 && shot_eval_and_trace.is_none();

        let stagnation = ((ticks_without_shot as f64 - 20.0) / 45.0).clamp(0.0, 1.0);
        let late_pressure = if obs.tick > 380 {
            1.0 + ((obs.tick - 380) as f64 / 190.0).min(1.8)
        } else {
            1.0
        };

        if disarmed_window >= 20 && my_free_slots >= 1 {
            score += 520.0 * if unwedge { fine_progress.max(-0.08) } else { fine_progress };
            score += 240.0 * field.direct_score[end_ci] + 160.0 * field.indirect_score[end_ci];
        } else if my_free_slots == 0 {
            let dist_err = (fine_d_end - 3.8).abs();
            score -= 130.0 * dist_err;
            score -= 390.0 * field.enemy_threat[end_ci];
            if !arena.has_clear_los(me_t.x, me_t.y, start_enemy.x, start_enemy.y) {
                score += 220.0;
            }
        } else {
            let field_blend = (1.0 - 1.15 * stagnation).max(0.0);
            let guidance_gain = field.guidance[end_ci] - field.guidance[start_ci];
            score += 220.0 * field_blend * guidance_gain;
            score += 165.0 * field_blend * field.indirect_score[end_ci];
            score += (75.0 + 160.0 * stagnation) * late_pressure * field.direct_score[end_ci];
            score -= 125.0 * field_blend * field.enemy_threat[end_ci] / late_pressure;

            let ideal_dist = if stagnation >= 0.85 {
                0.25
            } else if tracker.camp_frames > 55 || obs.tick > 460 {
                (1.05 - 0.80 * stagnation).max(0.25)
            } else {
                (2.15 - 1.90 * stagnation).max(0.25)
            };

            if fine_d_end > ideal_dist {
                let drive_w = (250.0 + 300.0 * stagnation) * late_pressure;
                let eff_prog = if unwedge {
                    fine_progress.max(-0.05)
                } else {
                    fine_progress
                };
                score += drive_w * eff_prog;
                if shot_eval_and_trace.is_none() && net_disp < 0.04 {
                    let drot_total = shortest_deg_diff(me_t.rotation, start_me.rotation).abs();
                    if drot_total < 5.0 {
                        score -= 480.0;
                    }
                }
            } else if fine_d_end < 0.90
                && stagnation < 0.45
                && my_free_slots <= (obs.max_bullets - start_enemy.bullets_fired)
            {
                score -= 180.0 * (0.90 - fine_d_end);
            }
        }

        if unwedge {
            score += 280.0 * net_disp.min(1.4);
        }

        // Anti-ping-pong cell visit repulsion: breaks 2-cell limit cycles where tactical field
        // and geodesic pull in opposite directions when no shot has materialized.
        if ticks_without_shot > 25 && end_ci < visit_ticks.len() && shot_eval_and_trace.is_none() {
            score -= 4.5 * (visit_ticks[end_ci].min(140) as f64);
        }

        let dead_depth = arena.dead_end_depth[end_ci];
        if dead_depth > 0.0 && fine_d_end < 4.5 && disarmed_window < 25 {
            score -= 155.0 * dead_depth * (1.0 - 0.85 * stagnation).max(0.0);
        }

        if let Some((target_rot_deg, quality)) = pre_aim_target {
            let err_deg = shortest_deg_diff(target_rot_deg, me_t.rotation).abs();
            score += 360.0 * quality * (1.0 - err_deg / 180.0);
        } else if fine_d_end > 2.6 || stagnation > 0.55 {
            let err_deg = shortest_deg_diff(nav_rot_deg, me_t.rotation).abs();
            score += 125.0 * (1.0 - err_deg / 180.0);
        } else if let Some((field_rot_deg, conc)) =
            field.best_rot_deg(arena.h, end_cx, end_cy, me_t.rotation)
        {
            let opp = (field.indirect_score[end_ci] + 0.7 * field.direct_score[end_ci]).max(0.20);
            let err_deg = shortest_deg_diff(field_rot_deg, me_t.rotation).abs();
            score += 150.0 * opp * conc.max(0.20) * (1.0 - err_deg / 180.0);
        } else {
            let err_deg = shortest_deg_diff(nav_rot_deg, me_t.rotation).abs();
            score += 95.0 * (1.0 - err_deg / 180.0);
        }

        score -= 190.0 * (wall_contact_frames as f64 / COMBAT_HORIZON as f64);

        score
    }
}

impl Bot for Gemini {
    fn decide(&mut self, obs: &Observation<'_>) -> Action {
        let me_seat = obs.seat;
        let enemy_seat = 1 - me_seat;

        if me_seat >= obs.tanks.len() || !obs.tanks[me_seat].alive {
            return Action::IDLE;
        }

        self.ensure_arena(obs);
        self.observe_own_effect(obs, me_seat);
        {
            let arena_ref = self.arena.as_ref().unwrap();
            self.tracker.update(arena_ref, obs, enemy_seat);
        }

        if enemy_seat >= obs.tanks.len() || !obs.tanks[enemy_seat].alive {
            return self.decide_post_kill(obs, me_seat);
        }
        self.enemy_was_alive = true;

        let me_view = &obs.tanks[me_seat];
        let enemy_view = &obs.tanks[enemy_seat];
        let (enemy_cell, enemy_fine) = {
            let arena_ref = self.arena.as_ref().unwrap();
            (
                arena_ref.cell_of_point(enemy_view.x, enemy_view.y),
                arena_ref.fine_coord(enemy_view.x, enemy_view.y),
            )
        };

        if self.last_enemy_cell != Some(enemy_cell) {
            self.visit_ticks.fill(0);
            self.last_enemy_cell = Some(enemy_cell);
        }

        if !self.field_cache.contains_key(&enemy_cell) {
            let arena_ref = self.arena.as_ref().unwrap();
            let tf = TacticalField::build(arena_ref, enemy_cell);
            self.field_cache.insert(enemy_cell, tf);
        }
        let rebuild_fine = match &self.fine_dist_cache {
            None => true,
            Some((cached_fc, _)) => *cached_fc != enemy_fine,
        };
        if rebuild_fine {
            let arena_ref = self.arena.as_ref().unwrap();
            let fmap = arena_ref.build_fine_dist_map(enemy_fine.0, enemy_fine.1);
            self.fine_dist_cache = Some((enemy_fine, fmap));
        }

        let fine_d_start = {
            let arena = self.arena.as_ref().unwrap();
            let fine_dist_map = &self.fine_dist_cache.as_ref().unwrap().1;
            arena.sample_fine_dist(fine_dist_map, me_view.x, me_view.y)
        };

        // Multi-step bi-phase maneuver continuation when zero bullets are flying:
        // Completes multi-frame pivots / K-turns without 1-frame symmetry oscillation,
        // while immediately aborting if any bullet enters the arena or wall stall occurs.
        if !obs.bullets.is_empty() || self.no_effect_streak > 0 {
            self.active_plan = None;
        } else if fine_d_start > 3.5 || self.anchor_stall_ticks >= 12 {
            if let Some((plan, step, end_step)) = self.active_plan {
                if step < end_step {
                    let act = if step < plan.split_frame {
                        plan.first
                    } else {
                        plan.second
                    };
                    self.active_plan = if step + 1 < end_step {
                        Some((plan, step + 1, end_step))
                    } else {
                        None
                    };
                    let chosen = (act.0, act.1, false);
                    self.record_decision(obs, me_seat, chosen);
                    return Action::new(chosen.0, chosen.1, false);
                }
            }
            self.active_plan = None;
        } else {
            self.active_plan = None;
        }

        let arena = self.arena.as_ref().unwrap();
        let field = self.field_cache.get(&enemy_cell).unwrap();
        let fine_dist_map = &self.fine_dist_cache.as_ref().unwrap().1;

        let pre_bullets =
            PreSteppedBullets::build(arena, obs, EVASION_EVAL_FRAMES.max(COMBAT_HORIZON));
        let cone = if fine_d_start <= 6.5 {
            AdversarialCone::build(arena, obs, enemy_seat, &self.tracker)
        } else {
            AdversarialCone {
                paths: [(0, 0.0, [BulletSample::default(); 32], 0); 5],
                count: 0,
            }
        };
        let disarmed_window = self.tracker.disarmed_window(obs, enemy_seat);

        let mut enemy_rollout_hbs = [FastHitBox::default(); COMBAT_HORIZON];
        let mut enemy_rollout_death: Option<(usize, bool)> = None;
        {
            let mut et = FastTank::from_view(enemy_view);
            let init_mv = self.tracker.last_move;
            let mut stalled = false;
            let mut cached_hb = FastHitBox::from_tank(&et);
            for f in 0..COMBAT_HORIZON {
                if et.alive {
                    let (ethr, etrn) = if f < 6 {
                        init_mv
                    } else if f < 14 {
                        (init_mv.0, 0)
                    } else {
                        (0, 0)
                    };
                    if f == 6 || f == 14 {
                        stalled = false;
                    }
                    if !stalled {
                        let (px, py, prot) = (et.x, et.y, et.rotation);
                        step_tank_kinematics(arena, &mut et, ethr, etrn);
                        if (et.x - px).abs() < 1e-12
                            && (et.y - py).abs() < 1e-12
                            && (et.rotation - prot).abs() < 1e-12
                        {
                            stalled = true;
                        }
                        cached_hb = FastHitBox::from_tank(&et);
                    }
                    for bi in 0..pre_bullets.count {
                        if pre_bullets.deadly[bi] != 0 {
                            continue;
                        }
                        let pb = pre_bullets.frames[bi][f];
                        if !pb.active {
                            continue;
                        }
                        if pre_bullets.owners[bi] as usize == enemy_seat && !pb.bounced {
                            continue;
                        }
                        if cached_hb.point_in_shape(pb.x, pb.y) {
                            et.alive = false;
                            enemy_rollout_death =
                                Some((f + 1, pre_bullets.owners[bi] as usize == me_seat));
                            cached_hb = FastHitBox::default();
                            break;
                        }
                    }
                    enemy_rollout_hbs[f] = cached_hb;
                }
            }
        }

        let free_slots = obs.max_bullets - me_view.bullets_fired;
        let can_fire_now = me_view.trigger_released && free_slots > 0;

        let me_fast = FastTank::from_view(me_view);
        let prefixes = PurePrefixes::compute(arena, &me_fast);
        let nav_rot_deg =
            arena.fine_nav_target_rot_deg(fine_dist_map, me_view.x, me_view.y, enemy_view.x, enemy_view.y);

        let baseline_opt = if free_slots > 0 && fine_d_start <= 7.5 {
            Some(EnemyEscapeBaseline::compute(
                arena,
                obs,
                enemy_seat,
                &pre_bullets,
                &self.tracker,
            ))
        } else {
            None
        };

        let pre_aim_target = if let Some(ref bl) = baseline_opt {
            if fine_d_start <= 6.5 {
                scan_pre_aim_headings(arena, &me_fast, bl, &self.tracker)
            } else {
                None
            }
        } else {
            None
        };

        let (move_plans, n_move_plans) = generate_movement_plans(pre_bullets.count > 0);
        let mut best_action = (0i8, 0i8, false);
        let mut best_plan: Option<BiPhasePlan> = None;
        let mut best_score = f64::NEG_INFINITY;
        let mut best_move_score_per_pair = [f64::NEG_INFINITY; 9];

        for plan in &move_plans[..n_move_plans] {
            let pidx = move_pair_idx(plan.first.0, plan.first.1);
            let mut sc = Self::score_rollout_plan(
                arena,
                obs,
                me_seat,
                plan,
                &prefixes,
                None,
                &pre_bullets,
                &enemy_rollout_hbs,
                enemy_rollout_death,
                field,
                fine_dist_map,
                &self.visit_ticks,
                fine_d_start,
                nav_rot_deg,
                &cone,
                &self.tracker,
                disarmed_window,
                self.ticks_without_shot,
                self.anchor_stall_ticks,
                pre_aim_target,
            );

            // Immediate 3-frame progress tie-breaker ensures time-consistency (acting now > acting later)
            let early_t = &prefixes.tanks[pidx][2];
            let early_prog = fine_d_start - arena.sample_fine_dist(fine_dist_map, early_t.x, early_t.y);
            if fine_d_start > 2.2 {
                sc += 45.0 * early_prog;
            }

            if self.no_effect_streak > 0
                && plan.first.0 == self.prev_action.0
                && plan.first.1 == self.prev_action.1
            {
                sc -= 680.0 * (self.no_effect_streak.min(4) as f64);
            }
            if plan.first != (0, 0, false)
                && (plan.first.0, plan.first.1) == (self.prev_action.0, self.prev_action.1)
            {
                sc += 8.0;
            }

            if sc > best_move_score_per_pair[pidx] {
                best_move_score_per_pair[pidx] = sc;
            }
            if sc > best_score {
                best_score = sc;
                best_action = plan.first;
                best_plan = Some(*plan);
            }
        }

        if can_fire_now {
            if let Some(ref baseline) = baseline_opt {
                let mut cont_order: [usize; 9] = [0, 1, 2, 3, 4, 5, 6, 7, 8];
                cont_order.sort_by(|&a, &b| {
                    best_move_score_per_pair[b]
                        .partial_cmp(&best_move_score_per_pair[a])
                        .unwrap_or(std::cmp::Ordering::Equal)
                });

                let mut shot_samples = [BulletSample::default(); TRACE_FRAMES];
                for &(f_thr, f_trn) in &MOVE_PAIRS {
                    let pidx = move_pair_idx(f_thr, f_trn);
                    let after0 = prefixes.tanks[pidx][0];
                    let (shot_eval, len) = baseline.evaluate_shot(
                        arena,
                        &after0,
                        free_slots,
                        obs.max_bullets,
                        obs.tick,
                        self.ticks_without_shot,
                        &self.tracker,
                        &mut shot_samples,
                    );
                    if !shot_eval.worth_firing {
                        continue;
                    }

                    let mut tested = [false; 9];
                    let mut candidates_to_try = [0usize; 6];
                    let mut n_try = 0usize;
                    for &ci in cont_order
                        .iter()
                        .take(3)
                        .chain([
                            &move_pair_idx(f_thr, 0),
                            &move_pair_idx(-1, 0),
                            &move_pair_idx(1, 0),
                        ])
                    {
                        if !tested[ci] && n_try < 6 {
                            tested[ci] = true;
                            candidates_to_try[n_try] = ci;
                            n_try += 1;
                        }
                    }

                    let trace_slice = &shot_samples[..len.min(COMBAT_HORIZON)];
                    for &ci in &candidates_to_try[..n_try] {
                        let (c_thr, c_trn) = MOVE_PAIRS[ci];
                        let fire_plan = BiPhasePlan {
                            first: (f_thr, f_trn, true),
                            split_frame: 1,
                            second: (c_thr, c_trn, false),
                        };
                        let mut sc = Self::score_rollout_plan(
                            arena,
                            obs,
                            me_seat,
                            &fire_plan,
                            &prefixes,
                            Some((&shot_eval, trace_slice)),
                            &pre_bullets,
                            &enemy_rollout_hbs,
                            enemy_rollout_death,
                            field,
                            fine_dist_map,
                            &self.visit_ticks,
                            fine_d_start,
                            nav_rot_deg,
                            &cone,
                            &self.tracker,
                            disarmed_window,
                            self.ticks_without_shot,
                            self.anchor_stall_ticks,
                            pre_aim_target,
                        );

                        if self.no_effect_streak > 0
                            && c_thr == self.prev_action.0
                            && c_trn == self.prev_action.1
                        {
                            sc -= 400.0;
                        }

                        if sc > best_score {
                            best_score = sc;
                            best_action = (f_thr, f_trn, true);
                            best_plan = None;
                        }
                    }
                }
            }
        }

        if best_action.2 || best_action == (0, 0, false) || !obs.bullets.is_empty() {
            self.active_plan = None;
        } else if let Some(bp) = best_plan {
            if self.anchor_stall_ticks >= 12 {
                let hold = if bp.split_frame < COMBAT_HORIZON {
                    (bp.split_frame + 5).min(18)
                } else {
                    6
                };
                self.active_plan = Some((bp, 1, hold));
            } else if fine_d_start > 3.5 {
                let hold = if bp.split_frame < COMBAT_HORIZON {
                    (bp.split_frame + 3).min(10)
                } else {
                    3
                };
                self.active_plan = Some((bp, 1, hold));
            } else {
                self.active_plan = None;
            }
        }

        self.record_decision(obs, me_seat, best_action);
        Action::new(best_action.0, best_action.1, best_action.2)
    }
}

// ============================================================================
// Reproducible Differential Physics & Match Verification Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{bots::Idle, play, tournament, ResultKind};
    use kf_engine::duel::{
        apply_duel_action, duel_game, duel_settle, DuelState, Opponent, Outcome,
    };

    fn make_obs<'a>(
        tick: u32,
        seat: usize,
        g: &'a kf_engine::game::Game,
        tanks: &'a [TankView],
        bullets: &'a [BulletView],
    ) -> Observation<'a> {
        Observation {
            tick,
            seat,
            map_width: g.maze.w,
            map_height: g.maze.h,
            scale: g.scale,
            wall_half_t: g.wall_half_t,
            walls: g.walls.as_slice(),
            tanks,
            bullets,
            max_bullets: g.settings_max_bullets,
        }
    }

    fn snap_views(g: &kf_engine::game::Game) -> (Vec<TankView>, Vec<BulletView>) {
        let tanks = g
            .tanks
            .iter()
            .map(|t| TankView {
                x: t.x,
                y: t.y,
                rotation: t.rotation,
                alive: t.alive,
                forward_speed: t.forward_speed,
                backup_speed: t.backup_speed,
                turn_speed: t.turn_speed,
                display_scale: t.display_scale,
                bullets_fired: t.bullets_fired,
                trigger_released: t.trigger_released,
            })
            .collect();
        let bullets = g
            .bullets
            .iter()
            .filter(|b| !b.removed)
            .map(|b| BulletView {
                id: b.id,
                owner: b.owner,
                x: b.x,
                y: b.y,
                x_speed: b.x_speed,
                y_speed: b.y_speed,
                lifetime: b.lifetime,
                deadly: b.deadly,
                has_bounced: b.has_bounced,
            })
            .collect();
        (tanks, bullets)
    }

    #[test]
    fn fast_sim_is_bit_exact_with_killfield_engine() {
        let mut lcg: u64 = 0x9E37_79B9_7F4A_7C15;
        let mut next_u32 = || -> u32 {
            lcg = lcg.wrapping_mul(6364136223846793005).wrapping_add(1);
            (lcg >> 32) as u32
        };

        for seed in 100..130u32 {
            let mut g = duel_game(seed, Opponent::Frozen);
            let mut s = DuelState::new(seed, Opponent::Frozen, &g);
            let (t0, b0) = snap_views(&g);
            let obs0 = make_obs(0, 0, &g, &t0, &b0);
            let arena = FastArena::from_obs(&obs0);

            for x in 0..g.maze.w {
                for y in 0..g.maze.h {
                    let [l, _, u, d] = arena.open_edges[x * g.maze.h + y];
                    assert_eq!(l, x > 0 && g.maze.v_open(x as i64, y as i64));
                    assert_eq!(u, y > 0 && g.maze.h_open(x as i64, y as i64 - 1));
                    assert_eq!(d, y + 1 < g.maze.h && g.maze.h_open(x as i64, y as i64));
                }
            }

            for frame in 0..120u32 {
                if g.frozen || g.alive_count <= 1 {
                    break;
                }
                let (tv, bv) = snap_views(&g);
                let obs = make_obs(frame, 0, &g, &tv, &bv);
                let mut fast = FastState::from_obs(&obs);

                let r0 = (next_u32() % 18) as usize;
                let r1 = (next_u32() % 18) as usize;
                let c0 = kf_engine::score::CANDIDATES[r0];
                let c1 = kf_engine::score::CANDIDATES[r1];
                let t_a0 = (c0[0] as i8 - 1, c0[1] as i8 - 1, c0[2] == 1);
                let t_a1 = (c1[0] as i8 - 1, c1[1] as i8 - 1, c1[2] == 1);

                fast.step(&arena, t_a0, t_a1);

                for idx in 0..2 {
                    if !fast.tanks[idx].alive {
                        continue;
                    }
                    let hb = FastHitBox::from_tank(&fast.tanks[idx]);
                    for bi in 0..fast.nbullets {
                        let b = &fast.bullets[bi];
                        assert_eq!(
                            hb.point_in_shape(b.x, b.y),
                            fast.tanks[idx].point_in_shape(b.x, b.y)
                        );
                    }
                }

                apply_duel_action(&mut g, 0, r0 as u16);
                s.record_action(r0 as u16);
                s.before_step_with(&mut g, Some(r1 as u16));
                let events = g.step();
                let step_res = duel_settle(&g, &mut s, &events);

                for idx in 0..2 {
                    assert_eq!(fast.tanks[idx].x, g.tanks[idx].x);
                    assert_eq!(fast.tanks[idx].y, g.tanks[idx].y);
                    assert_eq!(fast.tanks[idx].rotation, g.tanks[idx].rotation);
                    assert_eq!(fast.tanks[idx].alive, g.tanks[idx].alive);
                    assert_eq!(fast.tanks[idx].bullets_fired, g.tanks[idx].bullets_fired);
                    assert_eq!(
                        fast.tanks[idx].trigger_released,
                        g.tanks[idx].trigger_released
                    );
                }

                let live_g: Vec<_> = g.bullets.iter().filter(|b| !b.removed).collect();
                assert_eq!(fast.nbullets, live_g.len());
                for (bi, gb) in live_g.iter().enumerate() {
                    let fb = &fast.bullets[bi];
                    assert_eq!(fb.x, gb.x);
                    assert_eq!(fb.y, gb.y);
                    assert_eq!(fb.x_speed, gb.x_speed);
                    assert_eq!(fb.y_speed, gb.y_speed);
                    assert_eq!(fb.has_bounced, gb.has_bounced);
                    assert_eq!(fb.lifetime, gb.lifetime);
                }

                if step_res.outcome != Outcome::Running {
                    break;
                }
            }
        }
    }

    fn encode_duel_action(act: Action) -> u16 {
        for thr in -1..=1i8 {
            for trn in -1..=1i8 {
                for f in [false, true] {
                    if Action::new(thr, trn, f) == act {
                        return ((thr + 1) as u16 * 3 + (trn + 1) as u16) * 2 + f as u16;
                    }
                }
            }
        }
        8
    }

    fn run_vs_engine_opponent(seeds: std::ops::Range<u32>, opp: Opponent) -> (u32, u32, u32) {
        let (mut wins, mut losses, mut draws) = (0u32, 0u32, 0u32);
        for seed in seeds {
            let mut g = duel_game(seed, opp);
            let mut s = DuelState::new(seed, opp, &g);
            let mut bot = Gemini::new();
            loop {
                let (tv, bv) = snap_views(&g);
                let act = if tv[0].alive {
                    bot.decide(&make_obs(s.frames, 0, &g, &tv, &bv))
                } else {
                    Action::IDLE
                };
                let raw = encode_duel_action(act);
                apply_duel_action(&mut g, 0, raw);
                s.record_action(raw);
                s.before_step(&mut g);
                let ev = g.step();
                let out = duel_settle(&g, &mut s, &ev).outcome;
                match out {
                    Outcome::Running => {}
                    Outcome::Win => {
                        wins += 1;
                        break;
                    }
                    Outcome::Loss => {
                        losses += 1;
                        break;
                    }
                    Outcome::Draw | Outcome::DoubleDeath => {
                        draws += 1;
                        break;
                    }
                }
            }
        }
        (wins, losses, draws)
    }

    #[test]
    fn gemini_sweeps_idle_reproducibly() {
        let seeds = if cfg!(debug_assertions) { 2 } else { 15 };
        let score = tournament(seeds, 12345, || Box::new(Gemini::new()), || Box::new(Idle));
        println!("Gemini vs Idle ({} games, start_seed=12345): {score:?}", seeds * 2);
        assert_eq!(score.b_wins, 0);
        assert_eq!(
            score.a_wins,
            (seeds * 2) as u64,
            "expected 100% sweep against Idle, got {score:?}"
        );
    }

    #[test]
    fn gemini_post_kill_settlement_never_fires_and_evades() {
        let g = duel_game(12345, Opponent::Frozen);
        let (mut tv, _) = snap_views(&g);
        tv[1].alive = false;
        // Aim an incoming lethal bullet straight down onto tank 0's center
        let lethal = vec![BulletView {
            id: 1,
            owner: 1,
            x: tv[0].x,
            y: tv[0].y - 0.55 * g.scale,
            x_speed: 0.0,
            y_speed: g.scale * (kf_engine::constants::BULLETSPEED / 50.0) / 7.0,
            lifetime: 120,
            deadly: 0,
            has_bounced: false,
        }];
        let mut bot = Gemini::new();
        let obs = make_obs(40, 0, &g, &tv, &lethal);
        let act = bot.decide(&obs);
        let raw = encode_duel_action(act);
        assert_eq!(raw % 2, 0, "must never fire during post-kill settlement");
        assert_ne!(act, Action::IDLE, "must actively evade incoming lethal bullet");
    }

    #[test]
    fn gemini_beats_upstream_killfield_baselines() {
        let n_laika = if cfg!(debug_assertions) { 3 } else { 20 };
        let (lw, ll, ld) = run_vs_engine_opponent(2000..(2000 + n_laika), Opponent::Laika);
        println!("Gemini vs upstream Opponent::Laika ({n_laika} games): W={lw} L={ll} D={ld}");
        assert!(
            lw > ll,
            "expected winning record against upstream Laika, got W={lw} L={ll} D={ld}"
        );

        let n_mpc = if cfg!(debug_assertions) { 2 } else { 20 };
        let (mw, ml, md) = run_vs_engine_opponent(3000..(3000 + n_mpc), Opponent::Mpc);
        println!("Gemini vs upstream Opponent::Mpc ({n_mpc} games): W={mw} L={ml} D={md}");
        assert!(
            mw >= ml,
            "expected non-losing record against upstream Mpc, got W={mw} L={ml} D={md}"
        );
        if !cfg!(debug_assertions) {
            assert!(mw > ml, "expected strictly winning record against upstream Mpc in release");
        }
    }

    #[test]
    fn gemini_is_deterministic_on_fixed_seed() {
        let r1 = play(20261204, &mut Gemini::new(), &mut Gemini::new());
        let r2 = play(20261204, &mut Gemini::new(), &mut Gemini::new());
        assert_eq!(r1, r2);
        let _ = ResultKind::Draw;
    }
}
