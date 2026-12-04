//! Doubao — model-predictive tank controller built on a bit-faithful private
//! copy of the pinned Killfield physics.
//!
//! The bot re-implements the engine's tank wall contact, 7-substep ricocheting
//! bullets, edge-triggered firing and settlement state machine exactly enough
//! to reproduce every frame of a duel (verified by a parity test), and stacks
//! three strategic layers on that model:
//!
//! 1. Verified direct-fire solving: each of the 36 ten-degree lattice headings
//!    is flown with the full bullet model against a stationary enemy and against
//!    a motion hypothesis inferred from the previous observation. Only a
//!    zero-bounce round that is simulated to destroy the target is accepted;
//!    one round is kept in flight at a time, so no speculative round is ever
//!    released. Bank shots and near-miss volume are implemented but disabled.
//! 2. Predictive threat dodging: a hold-action rollout decides whether a hostile
//!    projectile's reflecting polyline converges on the hull; if it does, a
//!    beam search over primitive maneuvers returns the action that maximises the
//!    worst-case bullet clearance over the receding horizon.
//! 3. Maze navigation: a cell adjacency graph is recovered from the public wall
//!    strokes (three-probe openings) and weighted Dijkstra supplies waypoints
//!    that route around walls and dead ends toward the enemy.
//!
//! A strict priority controller (survival → kill → navigation) picks the action
//! each frame; between shots the hull keeps driving so it is not a stationary
//! target, and after a kill it holds fire. Only public observation data is used.

use crate::{Action, Bot, Observation};

// ============================================================ constants
const DEG: f64 = std::f64::consts::PI / 180.0;
const BULLET_SPEED: f64 = 4.5;
const BULLET_LIFE: i32 = 250;
const BULLET_SUBSTEPS: i32 = 7;
const TANK_FWD: f64 = 4.0;
const TANK_REV: f64 = 2.5;
const TANK_TURN: f64 = 10.0;
const MOVE_STEPS: i32 = 5;
const SLIDE_MIN: f64 = 0.70;
const SLIDE_MAX: f64 = 0.96;
const SLIDE_DRAG: f64 = 0.30;
const ALIGN_SPEED: f64 = 2.0;
const SEP_BASE: f64 = 1.0;
const SEP_STEPS: i32 = 5;
const MAX_BULLETS: i32 = 5;

// strategic thresholds

// local sprite geometry (identical to engine constants)
const BW: f64 = 61.0;
const BH: f64 = 81.0;
const TW: f64 = 45.0;
const TH: f64 = 77.5;

#[inline]
fn norm_rot(deg: f64) -> f64 {
    let mut d = deg % 360.0;
    if d > 180.0 {
        d -= 360.0;
    } else if d <= -180.0 {
        d += 360.0;
    }
    d
}

#[inline]
fn angle_diff(target: f64, current: f64) -> f64 {
    norm_rot(target - current)
}

/// Convert a world-space direction (dx, dy) into a tank rotation heading.
#[inline]
fn world_dir_to_rot(dx: f64, dy: f64) -> f64 {
    norm_rot(dy.atan2(dx) / DEG + 90.0)
}

// Hull probe points in local sprite units, copied from the engine specification.
const HIT_FRONT: [[f64; 2]; 6] = [
    [-BW / 2.0, -BH / 2.0],
    [-BW / 4.0, -BH / 2.0],
    [BW / 4.0, -BH / 2.0],
    [BW / 2.0, -BH / 2.0],
    [-TW / 6.0, (-TH / 16.0) * 11.0],
    [TW / 6.0, (-TH / 16.0) * 11.0],
];
const HIT_REAR: [[f64; 2]; 5] = [
    [-BW / 2.0, BH / 2.0],
    [-BW / 4.0, BH / 2.0],
    [0.0, BH / 2.0],
    [BW / 4.0, BH / 2.0],
    [BW / 2.0, BH / 2.0],
];
const HIT_RIGHT: [[f64; 2]; 5] = [
    [BW / 2.0, (-BH / 6.0) * 2.0],
    [BW / 2.0, -BH / 6.0],
    [BW / 2.0, 0.0],
    [BW / 2.0, BH / 6.0],
    [BW / 2.0, (BH / 6.0) * 2.0],
];
const HIT_LEFT: [[f64; 2]; 5] = [
    [-BW / 2.0, (-BH / 6.0) * 2.0],
    [-BW / 2.0, -BH / 6.0],
    [-BW / 2.0, 0.0],
    [-BW / 2.0, BH / 6.0],
    [-BW / 2.0, (BH / 6.0) * 2.0],
];

// ============================================================ wall map
/// Bucket-accelerated point-in-wall query, matching the engine's WallGrid:
/// every stroke is its bounding box inflated by the half thickness.
#[derive(Clone, Debug)]
struct WallMap {
    rects: Vec<[f64; 4]>,
    cell: f64,
    min_bx: i64,
    min_by: i64,
    nbx: i64,
    nby: i64,
    offsets: Vec<u32>,
    indices: Vec<u32>,
}

impl WallMap {
    fn new(walls: &[[f64; 4]], half_t: f64, bucket: f64) -> Self {
        let mut rects: Vec<[f64; 4]> = Vec::with_capacity(walls.len());
        for &[x1, y1, x2, y2] in walls {
            rects.push([
                f64::min(x1, x2) - half_t,
                f64::min(y1, y2) - half_t,
                f64::max(x1, x2) + half_t,
                f64::max(y1, y2) + half_t,
            ]);
        }
        if rects.is_empty() {
            return WallMap {
                rects,
                cell: bucket,
                min_bx: 0,
                min_by: 0,
                nbx: 0,
                nby: 0,
                offsets: vec![0],
                indices: Vec::new(),
            };
        }
        let bucket_of = |v: f64| (v / bucket).floor() as i64;
        let (mut min_bx, mut min_by) = (i64::MAX, i64::MAX);
        let (mut max_bx, mut max_by) = (i64::MIN, i64::MIN);
        for r in &rects {
            min_bx = min_bx.min(bucket_of(r[0]));
            max_bx = max_bx.min(bucket_of(r[2])).max(max_bx);
            min_by = min_by.min(bucket_of(r[1]));
            max_by = max_by.min(bucket_of(r[3])).max(max_by);
        }
        max_bx = rects.iter().map(|r| bucket_of(r[2])).fold(i64::MIN, i64::max);
        max_by = rects.iter().map(|r| bucket_of(r[3])).fold(i64::MIN, i64::max);
        let nbx = max_bx - min_bx + 1;
        let nby = max_by - min_by + 1;
        let ncells = (nbx * nby) as usize;
        let mut counts = vec![0u32; ncells];
        for r in &rects {
            for bx in bucket_of(r[0])..=bucket_of(r[2]) {
                for by in bucket_of(r[1])..=bucket_of(r[3]) {
                    counts[((bx - min_bx) * nby + (by - min_by)) as usize] += 1;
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
        WallMap { rects, cell: bucket, min_bx, min_by, nbx, nby, offsets, indices }
    }

    #[inline]
    fn hit(&self, px: f64, py: f64) -> bool {
        let bx = (px / self.cell).floor() as i64 - self.min_bx;
        let by = (py / self.cell).floor() as i64 - self.min_by;
        if bx < 0 || bx >= self.nbx || by < 0 || by >= self.nby {
            return false;
        }
        let c = (bx * self.nby + by) as usize;
        let lo = self.offsets[c] as usize;
        let hi = self.offsets[c + 1] as usize;
        for &i in &self.indices[lo..hi] {
            let r = &self.rects[i as usize];
            if r[0] <= px && px <= r[2] && r[1] <= py && py <= r[3] {
                return true;
            }
        }
        false
    }
}

// ============================================================ simulated state
#[derive(Clone, Copy, Debug)]
struct STank {
    #[allow(dead_code)]
    number: usize,
    x: f64,
    y: f64,
    rot: f64,
    vf: f64,
    vb: f64,
    turn: f64,
    dscale: f64,
    trigger: bool,
    bullets_fired: i32,
    alive: bool,
    hit_something: bool,
    wall_sliding: bool,
    forward: bool,
    backup: bool,
    left: bool,
    right: bool,
    fire: bool,
}

impl STank {
    fn placeholder(number: usize, s: f64) -> Self {
        STank {
            number,
            x: 0.0,
            y: 0.0,
            rot: 0.0,
            vf: TANK_FWD * s / 50.0,
            vb: TANK_REV * s / 50.0,
            turn: TANK_TURN,
            dscale: 0.0055 * s,
            trigger: true,
            bullets_fired: 0,
            alive: true,
            hit_something: false,
            wall_sliding: false,
            forward: false,
            backup: false,
            left: false,
            right: false,
            fire: false,
        }
    }

    #[inline]
    fn local_to_global(&self, lx: f64, ly: f64) -> (f64, f64) {
        let th = self.rot * DEG;
        let (c, sn) = (th.cos(), th.sin());
        (
            self.x + self.dscale * (lx * c - ly * sn),
            self.y + self.dscale * (lx * sn + ly * c),
        )
    }

    /// Exact port of the engine's bullet hit shape: hull rect union barrel rect.
    fn point_in_shape(&self, px: f64, py: f64) -> bool {
        let th = self.rot * DEG;
        let (c, sn) = (th.cos(), th.sin());
        let (dx, dy) = (px - self.x, py - self.y);
        let lx = (dx * c + dy * sn) / self.dscale;
        let ly = (-dx * sn + dy * c) / self.dscale;
        if lx >= -BW / 2.0 && lx <= BW / 2.0 && ly >= -BH / 2.0 && ly <= BH / 2.0 {
            return true;
        }
        if lx.abs() <= 8.5 && ly >= -55.0 && ly <= 0.0 {
            return true;
        }
        false
    }

    /// World-space distance from a point to the hull/barrel shape.
    fn shape_clearance(&self, px: f64, py: f64) -> f64 {
        let th = self.rot * DEG;
        let (c, sn) = (th.cos(), th.sin());
        let (dx, dy) = (px - self.x, py - self.y);
        let lx = (dx * c + dy * sn) / self.dscale;
        let ly = (-dx * sn + dy * c) / self.dscale;
        // distance to hull rectangle in local units
        let hx = (-BW / 2.0 - lx).max(0.0).max(lx - BW / 2.0);
        let hy = (-BH / 2.0 - ly).max(0.0).max(ly - BH / 2.0);
        let hull_d = hx.hypot(hy);
        // distance to barrel rectangle
        let bx = (-8.5 - lx).max(0.0).max(lx - 8.5);
        let by = (-55.0 - ly).max(0.0).max(ly - 0.0);
        let barrel_d = bx.hypot(by);
        hull_d.min(barrel_d) * self.dscale
    }
}

#[derive(Clone, Copy, Debug)]
struct SBullet {
    owner: usize,
    x: f64,
    y: f64,
    xs: f64,
    ys: f64,
    life: i32,
    bounced: bool,
    removed: bool,
    just_created: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Ev {
    Fire(usize),
    Bounce,
    Hit { owner: usize, victim: usize },
    Destroy(usize),
}

#[derive(Clone, Debug)]
struct Sim {
    s: f64,
    walls: WallMap,
    tanks: [STank; 2],
    bullets: Vec<SBullet>,
    depth: u32,
    alive_count: i32,
    end_count: i32,
    frozen: bool,
    frame: u32,
    events: Vec<Ev>,
}

impl Sim {
    fn new(s: f64, walls: WallMap) -> Self {
        Sim {
            s,
            walls,
            tanks: [STank::placeholder(0, s), STank::placeholder(1, s)],
            bullets: Vec::new(),
            depth: 0,
            alive_count: 2,
            end_count: -1,
            frozen: bool::default(),
            frame: 0,
            events: Vec::new(),
        }
    }

    #[inline]
    fn weapon_ready(&self, me: usize) -> bool {
        let t = &self.tanks[me];
        t.alive && t.trigger && t.bullets_fired < MAX_BULLETS
    }

    /// Set a tank's buttons from an internal action [throttle, turn, fire].
    fn apply(&mut self, me: usize, a: [i8; 3]) {
        let t = &mut self.tanks[me];
        t.forward = a[0] == 1;
        t.backup = a[0] == -1;
        t.left = a[1] == -1;
        t.right = a[1] == 1;
        t.fire = a[2] == 1;
    }

    /// Port of Game::fire_weapon at the current tank pose.
    fn spawn_bullet(&mut self, me: usize) {
        let t = self.tanks[me];
        let rad = (t.rot - 90.0) * DEG;
        let x = t.x + rad.cos() * self.s * 4.5 / 16.0;
        let y = t.y + rad.sin() * self.s * 4.5 / 16.0;
        let xs = rad.cos() * BULLET_SPEED / BULLET_SUBSTEPS as f64 * (self.s / 50.0);
        let ys = rad.sin() * BULLET_SPEED / BULLET_SUBSTEPS as f64 * (self.s / 50.0);
        self.depth += 1;
        self.bullets.push(SBullet {
            owner: me,
            x,
            y,
            xs,
            ys,
            life: BULLET_LIFE,
            bounced: false,
            removed: false,
            just_created: true,
        });
        self.tanks[me].bullets_fired += 1;
        self.events.push(Ev::Fire(me));
    }

    /// Advance one frame with the exact engine ordering and state machine.
    fn step(&mut self) -> Vec<Ev> {
        self.frame += 1;
        self.events.clear();

        if self.alive_count <= 1 {
            if self.end_count >= 0 {
                self.end_count -= 1;
            }
            if self.end_count == 50 {
                self.frozen = true;
            }
            if self.end_count == 0 {
                self.bullets.clear();
            }
        }

        for i in 0..2 {
            tank_update(self, i);
        }
        let n = self.bullets.len();
        for i in 0..n {
            if self.bullets[i].just_created {
                self.bullets[i].just_created = false;
                continue;
            }
            if !self.bullets[i].removed {
                bullet_update(self, i);
            }
        }
        self.bullets.retain(|b| !b.removed);
        self.events.clone()
    }
}

// ------------------------------------------------------------ tank physics
#[inline]
fn hit_check(walls: &WallMap, t: &STank, points: &[[f64; 2]]) -> bool {
    for p in points {
        let (px, py) = t.local_to_global(p[0], p[1]);
        if walls.hit(px, py) {
            return true;
        }
    }
    false
}

#[inline]
fn any_side_hit(walls: &WallMap, t: &STank) -> bool {
    hit_check(walls, t, &HIT_FRONT)
        || hit_check(walls, t, &HIT_REAR)
        || hit_check(walls, t, &HIT_LEFT)
        || hit_check(walls, t, &HIT_RIGHT)
}

fn separate_from_wall(walls: &WallMap, t: &mut STank, max_distance: f64) -> bool {
    if !any_side_hit(walls, t) {
        return true;
    }
    let start = (t.x, t.y);
    let d = 0.7071067811865475;
    let dirs: [[f64; 2]; 8] = [
        [1.0, 0.0],
        [-1.0, 0.0],
        [0.0, 1.0],
        [0.0, -1.0],
        [d, d],
        [d, -d],
        [-d, d],
        [-d, -d],
    ];
    for ring in 1..=SEP_STEPS {
        let distance = max_distance * ring as f64 / SEP_STEPS as f64;
        for dir in dirs {
            t.x = start.0 + dir[0] * distance;
            t.y = start.1 + dir[1] * distance;
            if !any_side_hit(walls, t) {
                return true;
            }
        }
    }
    t.x = start.0;
    t.y = start.1;
    false
}

fn align_to_wall_tangent(walls: &WallMap, t: &mut STank, tangent_axis: i32) {
    let tangent_heading = if tangent_axis == 1 { 90.0 } else { 0.0 };
    let opposite = norm_rot(tangent_heading + 180.0);
    let d1 = norm_rot(tangent_heading - t.rot);
    let d2 = norm_rot(opposite - t.rot);
    let delta = if d1.abs() <= d2.abs() { d1 } else { d2 };
    let turn = delta.max(-ALIGN_SPEED).min(ALIGN_SPEED);
    if turn.abs() < 1e-9 {
        return;
    }
    let old = t.rot;
    t.rot = norm_rot(t.rot + turn);
    if any_side_hit(walls, t) {
        t.rot = old;
    }
}

fn resolve_wall_contact(walls: &WallMap, t: &mut STank, s: f64, dx: f64, dy: f64) -> i32 {
    let (start_x, start_y) = (t.x, t.y);
    let eps = (1e-9 * s).max(1e-9);

    t.x = start_x + dx;
    let x_blocked = dx.abs() > eps && any_side_hit(walls, t);
    t.x = start_x;
    t.y = start_y + dy;
    let y_blocked = dy.abs() > eps && any_side_hit(walls, t);
    t.y = start_y;

    if x_blocked == y_blocked {
        return 0;
    }
    let mut tx = if x_blocked { 0.0 } else { dx };
    let mut ty = if y_blocked { 0.0 } else { dy };
    let normal_mag = if x_blocked { dx.abs() } else { dy.abs() };
    let remain = dx.hypot(dy);
    if tx.hypot(ty) <= eps || remain <= eps {
        return 0;
    }
    let incidence = normal_mag / remain;
    let retention = (1.0 - SLIDE_DRAG * incidence).max(SLIDE_MIN).min(SLIDE_MAX);
    tx *= retention;
    ty *= retention;
    t.x += tx;
    t.y += ty;
    if tx.hypot(ty) > eps {
        if x_blocked {
            2
        } else {
            1
        }
    } else {
        0
    }
}

fn tank_update(sim: &mut Sim, idx: usize) {
    if sim.frozen || !sim.tanks[idx].alive {
        return;
    }
    let sep = SEP_BASE * sim.s / 50.0;
    let mut t = sim.tanks[idx];

    if (t.forward || t.backup || t.left || t.right) && any_side_hit(&sim.walls, &t) {
        separate_from_wall(&sim.walls, &mut t, sep);
    }

    let (old_x, old_y, old_rot) = (t.x, t.y, t.rot);
    let fwd_strength = if t.forward { 1.0 } else { 0.0 };
    let back_strength = if t.backup { 1.0 } else { 0.0 };
    let left_strength = if t.left { 1.0 } else { 0.0 };
    let right_strength = if t.right { 1.0 } else { 0.0 };
    let move_size = (t.vf * fwd_strength - t.vb * back_strength) / MOVE_STEPS as f64;
    let turn_size = t.turn * (right_strength - left_strength) / MOVE_STEPS as f64;

    t.hit_something = false;
    t.wall_sliding = false;
    let mut tangent_axis = 0;

    // optimistic pass
    for _ in 0..MOVE_STEPS {
        t.rot = norm_rot(t.rot + turn_size);
        let rad = (t.rot - 90.0) * DEG;
        t.x += rad.cos() * move_size;
        t.y += rad.sin() * move_size;
    }

    let opt_hit = any_side_hit(&sim.walls, &t);
    if opt_hit {
        t.x = old_x;
        t.y = old_y;
        t.rot = old_rot;
        for _sub in 0..MOVE_STEPS {
            let (step_old_x, step_old_y, step_old_rot) = (t.x, t.y, t.rot);
            t.rot = norm_rot(t.rot + turn_size);
            if any_side_hit(&sim.walls, &t) {
                if separate_from_wall(&sim.walls, &mut t, sep) {
                    t.wall_sliding = true;
                } else {
                    t.x = step_old_x;
                    t.y = step_old_y;
                    t.rot = step_old_rot;
                    t.hit_something = true;
                }
            }
            let move_old_x = t.x;
            let move_old_y = t.y;
            let rad = (t.rot - 90.0) * DEG;
            let dx = rad.cos() * move_size;
            let dy = rad.sin() * move_size;
            t.x += dx;
            t.y += dy;
            let leading: Option<&[[f64; 2]]> = if move_size > 0.0 {
                Some(&HIT_FRONT)
            } else if move_size < 0.0 {
                Some(&HIT_REAR)
            } else {
                None
            };
            if let Some(pts) = leading {
                if hit_check(&sim.walls, &t, pts) {
                    t.x = move_old_x;
                    t.y = move_old_y;
                    let axis = resolve_wall_contact(&sim.walls, &mut t, sim.s, dx, dy);
                    if axis != 0 {
                        t.wall_sliding = true;
                        tangent_axis = axis;
                    } else {
                        t.hit_something = true;
                    }
                }
            }
        }
        if tangent_axis != 0 {
            align_to_wall_tangent(&sim.walls, &mut t, tangent_axis);
        }
    }

    // discrete 10-degree lattice snap
    let offset = (360.0 + t.rot) % t.turn;
    if !t.hit_something && turn_size != 0.0 && offset != 0.0 {
        if offset < t.turn / 2.0 {
            t.rot = norm_rot(t.rot - offset);
        } else {
            t.rot = norm_rot(t.rot + (t.turn - offset));
        }
    }

    let wants_fire = t.fire;
    sim.tanks[idx] = t;

    if wants_fire && sim.weapon_ready(idx) {
        sim.tanks[idx].trigger = false;
        sim.spawn_bullet(idx);
    } else if !wants_fire {
        sim.tanks[idx].trigger = true;
    }
}

// ------------------------------------------------------------ bullet physics
fn bullet_update(sim: &mut Sim, idx: usize) {
    if sim.frozen {
        return;
    }
    let mut b = sim.bullets[idx];
    for _ in 0..BULLET_SUBSTEPS {
        let (px, py) = (b.x, b.y);
        b.x += b.xs;
        b.y += b.ys;
        if sim.walls.hit(b.x, b.y) {
            sim.events.push(Ev::Bounce);
            b.bounced = true;
            let hit_x_inv = sim.walls.hit(px - b.xs, py + b.ys);
            let hit_y_inv = sim.walls.hit(px + b.xs, py - b.ys);
            if hit_x_inv && !hit_y_inv {
                b.ys = -b.ys;
            } else if hit_y_inv && !hit_x_inv {
                b.xs = -b.xs;
            } else {
                b.xs = -b.xs;
                b.ys = -b.ys;
            }
            b.x = px + b.xs;
            b.y = py + b.ys;
        }
    }

    for i in 0..2 {
        if i == b.owner && !b.bounced {
            continue;
        }
        if sim.tanks[i].alive && sim.tanks[i].point_in_shape(b.x, b.y) {
            sim.events.push(Ev::Hit { owner: b.owner, victim: i });
            sim.tanks[b.owner].bullets_fired -= 1;
            sim.tanks[i].alive = false;
            sim.alive_count -= 1;
            sim.end_count = 125;
            sim.events.push(Ev::Destroy(i));
            b.removed = true;
        }
    }

    b.life -= 1;
    if b.life <= 0 && !b.removed {
        sim.tanks[b.owner].bullets_fired -= 1;
        b.removed = true;
    }
    sim.bullets[idx] = b;
}

// ============================================================ navigation
struct NavGraph {
    w: usize,
    h: usize,
    /// per-cell reachable neighbours (edges confirmed open against walls).
    adj: Vec<Vec<usize>>,
    degree: Vec<usize>,
    dist: Vec<f64>,
    first_step: Vec<usize>,
}

impl NavGraph {
    /// Recover cell connectivity by probing the public wall strokes along
    /// each shared edge.
    fn build(w: usize, h: usize, s: f64, walls: &WallMap) -> Self {
        let n = w * h;
        let mut adj = vec![Vec::new(); n];
        let cell = |x: usize, y: usize| x * h + y;
        let open_h = |x: i64, y: i64| -> bool {
            // horizontal edge (bottom edge of cell x,y)
            if x < 0 || y < 0 || x as usize >= w || y as usize >= h {
                return false;
            }
            let wy = (y as f64 + 1.0) * s;
            for k in 0..3 {
                let wx = (x as f64 + (k as f64 + 0.5) / 3.0) * s;
                if walls.hit(wx, wy) {
                    return false;
                }
            }
            true
        };
        let open_v = |x: i64, y: i64| -> bool {
            if x < 0 || y < 0 || x as usize >= w || y as usize >= h {
                return false;
            }
            let wx = (x as f64 + 1.0) * s;
            for k in 0..3 {
                let wy = (y as f64 + (k as f64 + 0.5) / 3.0) * s;
                if walls.hit(wx, wy) {
                    return false;
                }
            }
            true
        };
        for x in 0..w {
            for y in 0..h {
                let c = cell(x, y);
                if y > 0 && open_h(x as i64, y as i64 - 1) {
                    adj[c].push(cell(x, y - 1));
                }
                if y < h - 1 && open_h(x as i64, y as i64) {
                    adj[c].push(cell(x, y + 1));
                }
                if x > 0 && open_v(x as i64 - 1, y as i64) {
                    adj[c].push(cell(x - 1, y));
                }
                if x < w - 1 && open_v(x as i64, y as i64) {
                    adj[c].push(cell(x + 1, y));
                }
            }
        }
        let degree = adj.iter().map(|v| v.len()).collect();
        NavGraph {
            w,
            h,
            adj,
            degree,
            dist: vec![f64::INFINITY; n],
            first_step: vec![usize::MAX; n],
        }
    }

    fn cell_cost(&self, idx: usize) -> f64 {
        // Mild dead-end surcharge: enough to break ties away from trap cells,
        // but not so large that the route detours around the only path to a
        // goal that itself sits in a dead end.
        if self.degree[idx] <= 1 {
            1.35
        } else {
            1.0
        }
    }

    fn neighbors(&self, idx: usize) -> &[usize] {
        &self.adj[idx]
    }

    /// Single-source Dijkstra from `goal`; every reachable cell gets the heading
    /// of its first hop toward the goal.
    fn full_field(&mut self, goal: usize) -> Vec<f64> {
        let n = self.w * self.h;
        for v in self.dist.iter_mut() {
            *v = f64::INFINITY;
        }
        for v in self.first_step.iter_mut() {
            *v = usize::MAX;
        }
        self.dist[goal] = 0.0;
        let mut done = vec![false; n];
        loop {
            let mut u = usize::MAX;
            let mut best = f64::INFINITY;
            for i in 0..n {
                if !done[i] && self.dist[i] < best {
                    best = self.dist[i];
                    u = i;
                }
            }
            if u == usize::MAX {
                break;
            }
            done[u] = true;
            let nbrs = self.neighbors(u).to_vec();
            for &v in &nbrs {
                let nd = self.dist[u] + self.cell_cost(v);
                if nd < self.dist[v] {
                    self.dist[v] = nd;
                    self.first_step[v] = u;
                }
            }
        }
        let mut headings = vec![0.0; n];
        for c in 0..n {
            let nxt = self.first_step[c];
            headings[c] = if nxt == usize::MAX {
                0.0
            } else {
                heading_between(self, c, nxt)
            };
        }
        headings
    }
}
fn heading_between(graph: &NavGraph, a: usize, b: usize) -> f64 {
    let (ax, ay) = (a / graph.h, a % graph.h);
    let (bx, by) = (b / graph.h, b % graph.h);
    if bx > ax {
        90.0
    } else if bx < ax {
        270.0
    } else if by > ay {
        180.0
    } else {
        0.0
    }
}

/// Per-cell navigation direction field, queried by world position so rollouts
/// follow the Dijkstra route as they cross cell boundaries.
#[derive(Clone, Debug)]
struct NavField {
    h: usize,
    s: f64,
    first_step: Vec<usize>,
}

impl NavField {
    fn cell_of(&self, x: f64, y: f64) -> usize {
        let n = self.first_step.len() as i64;
        let cx = (x / self.s).floor().max(0.0) as i64;
        let cy = (y / self.s).floor().max(0.0) as i64;
        let mut c = cx * self.h as i64 + cy;
        if c < 0 {
            c = 0;
        }
        if c >= n {
            c = n - 1;
        }
        c as usize
    }

    /// Concrete waypoint: the centre of the next cell along the Dijkstra route.
    /// When the hull is already in the goal cell (or the cell is unreachable),
    /// fall back to the enemy position so the final approach aims at the hull.
    fn target_point(&self, x: f64, y: f64, enemy: (f64, f64)) -> (f64, f64) {
        let c = self.cell_of(x, y);
        let nxt = self.first_step[c];
        if nxt == usize::MAX {
            return enemy;
        }
        let nx = nxt / self.h;
        let ny = nxt % self.h;
        ((nx as f64 + 0.5) * self.s, (ny as f64 + 0.5) * self.s)
    }
}

// ============================================================ shot solving
#[derive(Clone, Copy, Debug)]
struct ShotEval {
    hit: bool,
    bounces: i32,
    /// Frames until the enemy is destroyed; `max_frames` when nothing lands.
    time: i32,
}

fn evaluate_heading(
    base: &Sim,
    me: usize,
    heading: f64,
    enemy_action: [i8; 3],
    self_action: [i8; 3],
    max_frames: i32,
) -> ShotEval {
    let enemy = 1 - me;
    let mut sim = base.clone();
    // Pose the hull at the candidate heading without moving the centre.
    sim.tanks[me].rot = heading;
    if sim.weapon_ready(me) {
        sim.spawn_bullet(me);
    } else {
        return ShotEval { hit: false, bounces: 0, time: max_frames };
    }
    let mut bounces = 0i32;
    for k in 0..max_frames {
        sim.apply(me, self_action);
        sim.apply(enemy, enemy_action);
        let evs = sim.step();
        for e in &evs {
            if matches!(e, Ev::Bounce) {
                bounces += 1;
            }
        }
        for e in evs {
            if let Ev::Destroy(v) = e {
                if v == enemy {
                    return ShotEval { hit: true, bounces, time: k + 1 };
                }
                // If the hull itself is destroyed the round is not a hit.
                return ShotEval { hit: false, bounces, time: k + 1 };
            }
        }
        if !sim.tanks[me].alive {
            return ShotEval { hit: false, bounces, time: k + 1 };
        }
        if !sim.tanks[enemy].alive {
            return ShotEval { hit: true, bounces, time: k + 1 };
        }
    }
    ShotEval { hit: false, bounces, time: max_frames }
}

struct ShotPlan {
    heading: f64,
    /// True iff a verified zero-bounce round exists at `heading` and should be
    /// fired. The round is simulated to destroy the target on a clear straight
    /// line against a stationary or inferred-moving enemy.
    take_shot: bool,
}

/// Result of tracing one candidate round against a stationary enemy.
struct Scan {
    hit: bool,
    time: i32,
    bounces: i32,
    /// Minimum world-space distance from the round to the enemy centre.
    near: f64,
}

/// Trace a round at `heading` for its full lifetime against a stationary enemy,
/// recording whether it hits, when, how many times it ricochets, and its closest
/// approach. The hull and enemy both hold no controls; the round's polyline is
/// driven by the exact engine-ordered physics.
fn stationary_scan(base: &Sim, me: usize, heading: f64) -> Scan {
    let enemy = 1 - me;
    let mut sim = base.clone();
    sim.bullets.clear();
    sim.tanks[me].rot = heading;
    if !sim.weapon_ready(me) {
        return Scan { hit: false, time: 0, bounces: 0, near: f64::INFINITY };
    }
    sim.spawn_bullet(me);
    let mut bounces = 0i32;
    let mut near = f64::INFINITY;
    for k in 0..BULLET_LIFE {
        sim.apply(me, [0, 0, 0]);
        sim.apply(enemy, [0, 0, 0]);
        let evs = sim.step();
        for e in &evs {
            if matches!(e, Ev::Bounce) {
                bounces += 1;
            }
        }
        let ec = sim.tanks[enemy];
        for b in &sim.bullets {
            if b.owner == me {
                near = near.min((b.x - ec.x).hypot(b.y - ec.y));
            }
        }
        if evs.iter().any(|e| matches!(e, Ev::Destroy(v) if *v == enemy)) {
            return Scan { hit: true, time: k + 1, bounces, near: 0.0 };
        }
        if !sim.bullets.iter().any(|b| b.owner == me && !b.removed) {
            break;
        }
    }
    Scan { hit: false, time: 0, bounces, near }
}

/// Even if the enemy is never hit, can the ricochet path ever strike `me`?
///
/// The enemy is moved far outside the arena and all pre-existing rounds are
/// cleared so the candidate flies its full natural lifetime. Repeated across
/// plausible hull continuations (hold / drive / reverse), this is the safety
/// gate that lets a bank shot be fired without a self-kill if the enemy dodges.
fn free_flight_suicide(base: &Sim, me: usize, heading: f64, self_action: [i8; 3]) -> bool {
    let mut sim = base.clone();
    sim.bullets.clear();
    sim.tanks[me].rot = heading;
    let far = 1_000_000.0;
    sim.tanks[1 - me].x = far;
    sim.tanks[1 - me].y = far;
    if !sim.weapon_ready(me) {
        return false;
    }
    sim.spawn_bullet(me);
    for _ in 0..BULLET_LIFE {
        sim.apply(me, self_action);
        sim.apply(1 - me, [0, 0, 0]);
        sim.step();
        if !sim.tanks[me].alive {
            return true;
        }
        if !sim.bullets.iter().any(|b| b.owner == me && !b.removed) {
            return false;
        }
    }
    false
}

/// Maximum ricochets that still count as a verified bank kill.
const MAX_BANK_BOUNCES: i32 = 2;

/// Maximum number of our own rounds allowed live simultaneously. Held at 1:
/// the hull fires a second verified round only after the first is resolved, so
/// no in-flight round can ricochet back into the hull after the enemy drops.
/// (The engine's per-tank cap is 5.)
const MAX_OWN_INFLIGHT: usize = 1;

/// A near-miss round would be fired when its path passes within this many cell
/// scales of the enemy. Near-miss volume is disabled by default: unverified
/// rounds ricochet and erode the clean Idle/self-kill record, so only verified
/// hits are taken.
const ENABLE_NEAR: bool = false;
const NEAR_GATE: f64 = 1.0;

/// Verified ricochet (bank) hits are disabled by default. Even with the safety
/// gate they make the hull stop and aim; the direct-line policy is more reliable.
const ENABLE_BANK: bool = false;

fn solve_shots(sim: &Sim, me: usize, inferred: [i8; 3]) -> ShotPlan {
    let max_frames = 150i32;
    let mut best_heading = sim.tanks[me].rot;
    let mut best_score = f64::NEG_INFINITY;
    for k in 0..36 {
        let heading = k as f64 * 10.0;
        let scan = stationary_scan(sim, me, heading);
        // Moving-enemy intercept: lead the target under its inferred buttons.
        let e_move = evaluate_heading(sim, me, heading, inferred, [0, 0, 0], max_frames);
        // Score the candidate. Verified zero-bounce direct hits dominate and do
        // NOT pass through the free-flight self-kill gate: the round reaches the
        // target on a clear straight line and is removed on impact, so the
        // "enemy vanishes and the round ricochets back" scenario does not apply.
        // The conservative gate is reserved for bank/near-miss rounds.
        let mut score = f64::NEG_INFINITY;
        if scan.hit && scan.bounces == 0 {
            score = 9000.0 - f64::from(scan.time);
        } else if e_move.hit && e_move.bounces == 0 {
            // Verified zero-bounce intercept of the moving target even though the
            // stationary trace does not land (the enemy drives into the line).
            score = 8500.0 - f64::from(e_move.time);
        } else if ENABLE_BANK {
            let mut safe = true;
            for sa in [[0, 0, 0], [1, 0, 0], [-1, 0, 0]] {
                if free_flight_suicide(sim, me, heading, sa) {
                    safe = false;
                    break;
                }
            }
            if safe && scan.hit && scan.bounces <= MAX_BANK_BOUNCES {
                score = 5000.0 - f64::from(scan.time) * 2.0;
            } else if safe && e_move.hit && e_move.bounces <= MAX_BANK_BOUNCES {
                score = 4800.0 - f64::from(e_move.time) * 2.0;
            } else if ENABLE_NEAR && scan.near <= NEAR_GATE * sim.s {
                // High-probability near-miss: keep the round count and pressure up.
                score = 2500.0 - scan.near / sim.s * 500.0;
            }
        } else if ENABLE_NEAR && scan.near <= NEAR_GATE * sim.s {
            // High-probability near-miss: keep the round count and pressure up.
            score = 2500.0 - scan.near / sim.s * 500.0;
        }
        if score > best_score {
            best_score = score;
            best_heading = heading;
        }
    }
    ShotPlan { heading: best_heading, take_shot: best_score > f64::NEG_INFINITY }
}

/// Frames the survival controller looks ahead.
const EVADE_HORIZON: i32 = 20;

/// Dangerous bullets are those that can legally damage `me`: enemy-owned rounds
/// and any round (including my own) that has already bounced.
fn dangerous_bullets(sim: &Sim, me: usize) -> impl Iterator<Item = &SBullet> {
    sim.bullets
        .iter()
        .filter(move |b| !b.removed && !(b.owner == me && !b.bounced))
}

/// Minimum world-space clearance from `me` to every dangerous bullet.
fn min_clearance(sim: &Sim, me: usize) -> f64 {
    let t = &sim.tanks[me];
    dangerous_bullets(sim, me)
        .map(|b| t.shape_clearance(b.x, b.y))
        .fold(f64::INFINITY, f64::min)
}

/// If the hull holds no controls, does a projectile destroy it within the
/// horizon? The full engine-ordered rollout captures ricochets and converging
/// polylines, so this is a sound predictive trigger rather than a proximity test.
fn predict_hit_if_hold(sim: &Sim, me: usize) -> bool {
    let mut roll = sim.clone();
    for _ in 0..EVADE_HORIZON {
        roll.apply(me, [0, 0, 0]);
        roll.apply(1 - me, [0, 0, 0]);
        roll.step();
        if !roll.tanks[me].alive {
            return true;
        }
    }
    false
}

/// Immediate converging threat against `me`.
fn under_threat(sim: &Sim, me: usize) -> bool {
    predict_hit_if_hold(sim, me)
}

/// Beam-search evasion. Rather than holding one constant button set, this
/// searches a tree of primitive actions over the receding horizon, so it can
/// compose maneuvers (e.g. turn in place, then drive) that a single held action
/// cannot express. Each node is rolled with the real engine-ordered physics;
/// surviving nodes are ranked by worst-case bullet clearance, dead nodes are
/// ranked by how late they die. Only the first action is returned — the
/// controller re-plans next frame and tracks the moving projectile.
const EVADE_BEAM_WIDTH: usize = 12;
const EVADE_DEPTH: i32 = 12;
const EVADE_PRIMS: [[i8; 3]; 9] = [
    [1, 0, 0],
    [-1, 0, 0],
    [0, -1, 0],
    [0, 1, 0],
    [1, -1, 0],
    [1, 1, 0],
    [-1, -1, 0],
    [-1, 1, 0],
    [0, 0, 0],
];

struct EvNode {
    sim: Sim,
    first: [i8; 3],
    margin: f64,
    dead: bool,
}

fn evasive_action(sim: &Sim, me: usize) -> [i8; 3] {
    let mut beam: Vec<EvNode> = vec![EvNode {
        sim: sim.clone(),
        first: [0, 0, 0],
        margin: f64::INFINITY,
        dead: false,
    }];
    for depth in 0..EVADE_DEPTH {
        let mut kids: Vec<EvNode> = Vec::new();
        for n in &beam {
            if n.dead {
                continue;
            }
            for act in EVADE_PRIMS {
                let mut r = n.sim.clone();
                r.apply(me, act);
                r.apply(1 - me, [0, 0, 0]);
                r.step();
                let first = if depth == 0 { act } else { n.first };
                if !r.tanks[me].alive {
                    kids.push(EvNode {
                        sim: r,
                        first,
                        margin: -10_000.0 - f64::from(EVADE_DEPTH - depth),
                        dead: true,
                    });
                } else {
                    let margin = n.margin.min(min_clearance(&r, me));
                    kids.push(EvNode {
                        sim: r,
                        first,
                        margin,
                        dead: false,
                    });
                }
            }
        }
        kids.sort_by(|a, b| b.margin.partial_cmp(&a.margin).unwrap_or(std::cmp::Ordering::Equal));
        kids.truncate(EVADE_BEAM_WIDTH);
        if kids.is_empty() {
            break;
        }
        beam = kids;
    }
    beam.sort_by(|a, b| b.margin.partial_cmp(&a.margin).unwrap_or(std::cmp::Ordering::Equal));
    beam[0].first
}

// ============================================================ waypoint driving
/// Bearing-based waypoint follower (the engine's proven DriveToPos pattern):
/// turn toward the target point with a dead zone, drive only once within 45°
/// of the bearing. Wall contact is left to the engine's wall-slide/separation,
/// so the hull never freezes and is not diverted by a one-step rejection filter.
fn drive_to(sim: &Sim, me: usize, tx: f64, ty: f64) -> [i8; 3] {
    let t = &sim.tanks[me];
    let target = world_dir_to_rot(tx - t.x, ty - t.y);
    let e = angle_diff(target, t.rot);
    let turn = if e > 10.0 {
        1
    } else if e < -10.0 {
        -1
    } else {
        0
    };
    let throttle = if e.abs() <= 45.0 { 1 } else { 0 };
    [throttle, turn, 0]
}

/// Engagement controller. The hull is stationary only on the exact firing frame
/// and while a large alignment error must be removed; whenever it is aligned but
/// cannot fire (in-flight cap reached, trigger re-arming), it keeps driving to
/// the waypoint so it is never a stationary target for the enemy's no-lead shots.
fn engage(
    sim: &Sim,
    me: usize,
    shot: &ShotPlan,
    nav: &NavField,
    enemy_pose: (f64, f64),
) -> [i8; 3] {
    let t = &sim.tanks[me];
    let e = angle_diff(shot.heading, t.rot);
    let own = sim.bullets.iter().filter(|b| b.owner == me).count();
    let can_fire = sim.weapon_ready(me) && own < MAX_OWN_INFLIGHT;
    if e.abs() <= 5.0 {
        if can_fire {
            // Consume the trigger edge on the verified line; hull holds this frame.
            return [0, 0, 1];
        }
        // Aligned but unable to fire: keep moving toward the waypoint.
        let (tx, ty) = nav.target_point(t.x, t.y, enemy_pose);
        return drive_to(sim, me, tx, ty);
    }
    if e.abs() > 45.0 {
        // Large error: turn in place (faster than a wide arc).
        return [0, if e > 0.0 { 1 } else { -1 }, 0];
    }
    // Moderate error: drive forward while turning so the hull keeps momentum and
    // is not a stationary target. The verified line is recomputed next frame.
    [1, if e > 0.0 { 1 } else { -1 }, 0]
}

/// Hierarchical controller.
///
/// Priority is strictly survival → kill → navigation. Every branch is backed by
/// a lookahead model: the threat test reflects a bullet's converging polyline,
/// the shot plan is a 150-frame ricochet simulation, and the waypoint comes
/// from a global weighted Dijkstra. The low-level motion is a deterministic
/// bearing follower, so it neither oscillates nor pins the hull on a corner.
fn controller(
    sim: &Sim,
    me: usize,
    shot: &ShotPlan,
    nav: &NavField,
    enemy_pose: (f64, f64),
    bfs_dist: f64,
) -> [i8; 3] {
    // 1. A hostile projectile is converging on the hull: evade.
    if under_threat(sim, me) {
        return evasive_action(sim, me);
    }
    let t = &sim.tanks[me];
    let _ = bfs_dist;
    // The enemy is already down: hold position and never fire again. A second
    // round fired after the kill only ricochets and self-kills during the window.
    if !sim.tanks[1 - me].alive {
        return [0, 0, 0];
    }
    // 2. A safe, high-value round is available: engage. The shot's own score
    //    already encodes range and quality (verified kills and near-miss only),
    //    and the hull keeps moving between shots rather than standing.
    if shot.take_shot {
        return engage(sim, me, shot, nav, enemy_pose);
    }
    // 3. Otherwise follow the Dijkstra route waypoint (next cell centre).
    let (tx, ty) = nav.target_point(t.x, t.y, enemy_pose);
    drive_to(sim, me, tx, ty)
}

// ============================================================ public bot
pub struct Doubao {
    wall_cache: Option<WallMap>,
    prev_poses: Option<[[f64; 3]; 2]>,
    last_action: Option<[i8; 3]>,
}

impl Doubao {
    pub fn new() -> Self {
        Doubao { wall_cache: None, prev_poses: None, last_action: None }
    }

    fn infer_enemy(&self, prev: [f64; 3], cur: &STank, s: f64) -> [i8; 3] {
        let drot = norm_rot(cur.rot - prev[2]);
        let turn = if drot > 2.0 { 1 } else if drot < -2.0 { -1 } else { 0 };
        let rad = (cur.rot - 90.0) * DEG;
        let (fx, fy) = (rad.cos(), rad.sin());
        let proj = (cur.x - prev[0]) * fx + (cur.y - prev[1]) * fy;
        let throttle = if proj > 0.04 * s {
            1
        } else if proj < -0.025 * s {
            -1
        } else {
            0
        };
        [throttle, turn, 0]
    }
}

impl Default for Doubao {
    fn default() -> Self {
        Self::new()
    }
}

impl Bot for Doubao {
    fn decide(&mut self, obs: &Observation<'_>) -> Action {
        let s = obs.scale;
        if self.wall_cache.is_none() || obs.tick == 0 {
            self.wall_cache = Some(WallMap::new(obs.walls, obs.wall_half_t, s));
        }
        let walls = self.wall_cache.clone().unwrap();
        let mut sim = Sim::new(s, walls);
        for i in 0..2 {
            let v = &obs.tanks[i];
            sim.tanks[i] = STank {
                number: i,
                x: v.x,
                y: v.y,
                rot: v.rotation,
                vf: v.forward_speed,
                vb: v.backup_speed,
                turn: v.turn_speed,
                dscale: v.display_scale,
                trigger: v.trigger_released,
                bullets_fired: v.bullets_fired,
                alive: v.alive,
                hit_something: false,
                wall_sliding: false,
                forward: false,
                backup: false,
                left: false,
                right: false,
                fire: false,
            };
        }
        sim.bullets = obs
            .bullets
            .iter()
            .map(|b| SBullet {
                owner: b.owner,
                x: b.x,
                y: b.y,
                xs: b.x_speed,
                ys: b.y_speed,
                life: b.lifetime,
                bounced: b.has_bounced,
                removed: false,
                just_created: false,
            })
            .collect();
        sim.alive_count = obs.tanks.iter().filter(|t| t.alive).count() as i32;

        let me = obs.seat;
        let enemy = 1 - me;

        // enemy motion inference
        let inferred = match self.prev_poses {
            Some(p) => self.infer_enemy(p[enemy], &sim.tanks[enemy], s),
            None => [0, 0, 0],
        };

        // strategic layers
        let shot = solve_shots(&sim, me, inferred);
        let mut graph = NavGraph::build(obs.map_width, obs.map_height, s, &sim.walls);
        let enemy_cell =
            ((sim.tanks[enemy].x / s) as usize) * graph.h + (sim.tanks[enemy].y / s) as usize;
        graph.full_field(enemy_cell);
        let nav = NavField { h: graph.h, s, first_step: graph.first_step };

        let enemy_pose = (sim.tanks[enemy].x, sim.tanks[enemy].y);
        let my_cell = nav.cell_of(sim.tanks[me].x, sim.tanks[me].y);
        let bfs_dist = graph.dist[my_cell];
        let best_action = controller(&sim, me, &shot, &nav, enemy_pose, bfs_dist);

        self.prev_poses = Some([
            [sim.tanks[0].x, sim.tanks[0].y, sim.tanks[0].rot],
            [sim.tanks[1].x, sim.tanks[1].y, sim.tanks[1].rot],
        ]);
        self.last_action = Some(best_action);
        Action::new(best_action[0], best_action[1], best_action[2] == 1)
    }
}

// ============================================================ tests
#[cfg(test)]
mod tests {
    use super::*;
    use kf_engine::duel::apply_duel_action;
    use kf_engine::game::Game;
    use kf_engine::score::CANDIDATES;

    fn cand_to_action(c: [u8; 3]) -> [i8; 3] {
        [c[0] as i8 - 1, c[1] as i8 - 1, c[2] as i8]
    }

    #[test]
    fn physics_parity_with_engine() {
        let mut lcg: u32 = 0x1234_5678;
        let mut next = || {
            lcg = lcg.wrapping_mul(1664525).wrapping_add(1013904223);
            (lcg >> 8) as usize % 18
        };
        for seed in [1u32, 7, 42, 999, 31337] {
            let mut g = Game::with_ai(seed, 2, &[]);
            let walls = WallMap::new(&g.walls, g.wall_half_t, g.scale);
            let mut sim = Sim::new(g.scale, walls);
            for i in 0..2 {
                let t = &g.tanks[i];
                sim.tanks[i] = STank {
                    number: i,
                    x: t.x,
                    y: t.y,
                    rot: t.rotation,
                    vf: t.forward_speed,
                    vb: t.backup_speed,
                    turn: t.turn_speed,
                    dscale: t.display_scale,
                    trigger: t.trigger_released,
                    bullets_fired: t.bullets_fired,
                    alive: t.alive,
                    hit_something: false,
                    wall_sliding: false,
                    forward: false,
                    backup: false,
                    left: false,
                    right: false,
                    fire: false,
                };
            }
            for _ in 0..180 {
                let c0 = CANDIDATES[next()];
                let c1 = CANDIDATES[next()];
                apply_duel_action(&mut g, 0, CANDIDATES.iter().position(|&c| c == c0).unwrap() as u16);
                apply_duel_action(&mut g, 1, CANDIDATES.iter().position(|&c| c == c1).unwrap() as u16);
                sim.apply(0, cand_to_action(c0));
                sim.apply(1, cand_to_action(c1));
                g.step();
                sim.step();
                for i in 0..2 {
                    let (a, b) = (&g.tanks[i], &sim.tanks[i]);
                    assert!((a.x - b.x).abs() < 1e-6, "seed {seed} tank {i} x");
                    assert!((a.y - b.y).abs() < 1e-6, "seed {seed} tank {i} y");
                    assert!((a.rotation - b.rot).abs() < 1e-6, "seed {seed} tank {i} rot");
                    assert_eq!(a.alive, b.alive, "seed {seed} tank {i} alive");
                    assert_eq!(a.bullets_fired, b.bullets_fired, "seed {seed} ammo");
                    assert_eq!(a.trigger_released, b.trigger, "seed {seed} trigger");
                    if !a.alive {
                        break;
                    }
                }
                assert_eq!(g.bullets.len(), sim.bullets.len(), "seed {seed} bullet count");
                for (a, b) in g.bullets.iter().zip(sim.bullets.iter()) {
                    assert!((a.x - b.x).abs() < 1e-6, "seed {seed} bx");
                    assert!((a.y - b.y).abs() < 1e-6, "seed {seed} by");
                    assert!((a.x_speed - b.xs).abs() < 1e-6, "seed {seed} bxs");
                    assert!((a.y_speed - b.ys).abs() < 1e-6, "seed {seed} bys");
                    assert_eq!(a.lifetime, b.life, "seed {seed} blife");
                    assert_eq!(a.has_bounced, b.bounced, "seed {seed} bbounce");
                    assert_eq!(a.owner, b.owner, "seed {seed} bowner");
                }
                if g.tanks.iter().any(|t| !t.alive) {
                    break;
                }
            }
        }
    }

    #[test]
    fn beats_idle_consistently() {
        for seed in [11u32, 22, 33, 44, 55, 66] {
            let r = crate::play(seed, &mut Doubao::new(), &mut crate::bots::Idle);
            assert_eq!(r, crate::ResultKind::Seat0, "seed {seed}");
        }
    }

    #[test]
    fn decisions_are_valid_through_full_game() {
        let r = crate::tournament(3, 777, || Box::new(Doubao::new()), || Box::new(crate::bots::Idle));
        assert_eq!(r.a_wins, 6);
        assert_eq!(r.draws, 0);
    }
}
