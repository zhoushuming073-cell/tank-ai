//! Kimi: full-field target selection, swept ricochets and predictive control.
//!
//! The controller supports both the original two-tank API and Arena protocol
//! v2 observations with 2-10 tanks. It uses only public, round-local state.

use crate::{Action, Bot, Observation, TankView};
use kf_engine::constants as C;
use kf_engine::game::{HIT_POINTS_FRONT, HIT_POINTS_REAR};
use kf_engine::maze::WallGrid;
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::ops::{Add, Mul, Sub};

const INF: i32 = 30_000;
const SEARCH_FRAMES: usize = 110;
const SKIN: f64 = 1e-6;
const BULLET_RADIUS: f64 = 3.5;
const BODY_SCALE: f64 = 26.0 / C::TANK_BASE_WIDTH;
const BODY_HALF_W: f64 = 13.0;
const BODY_HALF_L: f64 = BODY_SCALE * C::TANK_BASE_HEIGHT / 2.0;
const MUZZLE: f64 = 24.0;

#[derive(Clone, Copy, Debug, Default)]
struct Vec2 {
    x: f64,
    y: f64,
}

impl Vec2 {
    #[inline]
    fn norm(self) -> f64 {
        self.x.hypot(self.y)
    }

    #[inline]
    fn squared(self) -> f64 {
        self.x * self.x + self.y * self.y
    }

    #[inline]
    fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y
    }

    #[inline]
    fn scale(self, k: f64) -> Self {
        Self {
            x: self.x * k,
            y: self.y * k,
        }
    }
}

impl Add for Vec2 {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self {
            x: self.x + rhs.x,
            y: self.y + rhs.y,
        }
    }
}

impl Sub for Vec2 {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        Self {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
        }
    }
}

impl Mul<f64> for Vec2 {
    type Output = Self;

    fn mul(self, rhs: f64) -> Self {
        self.scale(rhs)
    }
}

#[derive(Clone, Copy, Debug)]
struct Pose {
    p: Vec2,
    rotation: f64,
    forward_speed: f64,
    backup_speed: f64,
    turn_speed: f64,
    display_scale: f64,
    alive: bool,
}

impl Pose {
    fn from_view(t: &TankView) -> Self {
        Self {
            p: Vec2 { x: t.x, y: t.y },
            rotation: t.rotation,
            forward_speed: t.forward_speed,
            backup_speed: t.backup_speed,
            turn_speed: t.turn_speed,
            display_scale: t.display_scale,
            alive: t.alive,
        }
    }

    #[inline]
    fn forward(self) -> Vec2 {
        let a = (self.rotation - 90.0) * C::DEG;
        Vec2 {
            x: a.cos(),
            y: a.sin(),
        }
    }

    #[inline]
    fn axes(self) -> [Vec2; 2] {
        let forward = self.forward();
        [
            Vec2 {
                x: -forward.y,
                y: forward.x,
            },
            forward,
        ]
    }

    #[inline]
    fn local(self, lx: f64, ly: f64) -> Vec2 {
        let a = self.rotation * C::DEG;
        let (s, c) = a.sin_cos();
        Vec2 {
            x: self.p.x + self.display_scale * (lx * c - ly * s),
            y: self.p.y + self.display_scale * (lx * s + ly * c),
        }
    }

    fn contains_legacy(self, p: Vec2) -> bool {
        let a = self.rotation * C::DEG;
        let (s, c) = a.sin_cos();
        let dx = p.x - self.p.x;
        let dy = p.y - self.p.y;
        let lx = (dx * c + dy * s) / self.display_scale;
        let ly = (-dx * s + dy * c) / self.display_scale;
        (lx.abs() <= C::TANK_BASE_WIDTH / 2.0 && ly.abs() <= C::TANK_BASE_HEIGHT / 2.0)
            || (lx.abs() <= C::TANK_SHAPE_BARREL_HALF_WIDTH
                && (C::TANK_SHAPE_BARREL_TIP_Y..=0.0).contains(&ly))
    }
}

#[derive(Clone, Copy)]
struct Rect {
    min: Vec2,
    max: Vec2,
}

impl Rect {
    fn wall(wall: [f64; 4], half_t: f64) -> Self {
        Self {
            min: Vec2 {
                x: wall[0].min(wall[2]),
                y: wall[1].min(wall[3]),
            },
            max: Vec2 {
                x: wall[0].max(wall[2]),
                y: wall[1].max(wall[3]),
            },
        }
        .inflate(half_t)
    }

    fn inflate(self, size: f64) -> Self {
        Self {
            min: self.min - Vec2 { x: size, y: size },
            max: self.max + Vec2 { x: size, y: size },
        }
    }
}

#[derive(Clone, Copy)]
struct Impact {
    time: f64,
    x: bool,
    y: bool,
}

fn trace(rect: Rect, p: Vec2, delta: Vec2) -> Option<Impact> {
    let slab = |lo: f64, hi: f64, p: f64, v: f64| {
        if v.abs() < SKIN {
            return (p >= lo && p <= hi).then_some((f64::NEG_INFINITY, f64::INFINITY));
        }
        let (a, b) = ((lo - p) / v, (hi - p) / v);
        Some((a.min(b), a.max(b)))
    };
    let (enter_x, exit_x) = slab(rect.min.x, rect.max.x, p.x, delta.x)?;
    let (enter_y, exit_y) = slab(rect.min.y, rect.max.y, p.y, delta.y)?;
    let enter = enter_x.max(enter_y);
    let exit = exit_x.min(exit_y);
    if exit <= SKIN || enter > 1.0 || exit < enter {
        return None;
    }
    Some(Impact {
        time: enter.max(0.0),
        x: enter >= -SKIN && (enter - enter_x).abs() <= SKIN,
        y: enter >= -SKIN && (enter - enter_y).abs() <= SKIN,
    })
}

struct Grid {
    w: usize,
    h: usize,
    scale: f64,
    compatible: bool,
    walls: WallGrid,
    rects: Vec<Rect>,
    // Bits: left, right, up, down. A set bit means the edge is open.
    open: Vec<u8>,
}

impl Grid {
    fn new(obs: &Observation<'_>) -> Self {
        let (w, h) = (obs.map_width, obs.map_height);
        let walls = WallGrid::new(obs.walls, obs.wall_half_t, obs.scale);
        let compatible = w == 12
            && h == 9
            && (obs.scale - 80.0).abs() < SKIN
            && (obs.wall_half_t - 2.5).abs() < SKIN;
        let rects = obs
            .walls
            .iter()
            .map(|&wall| Rect::wall(wall, obs.wall_half_t))
            .collect();
        let mut open = vec![0; w * h];
        for x in 0..w {
            for y in 0..h {
                let cx = (x as f64 + 0.5) * obs.scale;
                let cy = (y as f64 + 0.5) * obs.scale;
                let mut bits = 0;
                if x > 0 && !walls.hit(x as f64 * obs.scale, cy) {
                    bits |= 1;
                }
                if x + 1 < w && !walls.hit((x + 1) as f64 * obs.scale, cy) {
                    bits |= 2;
                }
                if y > 0 && !walls.hit(cx, y as f64 * obs.scale) {
                    bits |= 4;
                }
                if y + 1 < h && !walls.hit(cx, (y + 1) as f64 * obs.scale) {
                    bits |= 8;
                }
                open[x * h + y] = bits;
            }
        }
        Self {
            w,
            h,
            scale: obs.scale,
            compatible,
            walls,
            rects,
            open,
        }
    }

    #[inline]
    fn index(&self, p: Vec2) -> usize {
        let x = ((p.x / self.scale).floor() as isize).clamp(0, self.w as isize - 1) as usize;
        let y = ((p.y / self.scale).floor() as isize).clamp(0, self.h as isize - 1) as usize;
        x * self.h + y
    }

    #[inline]
    fn center(&self, index: usize) -> Vec2 {
        let x = index / self.h;
        let y = index % self.h;
        Vec2 {
            x: (x as f64 + 0.5) * self.scale,
            y: (y as f64 + 0.5) * self.scale,
        }
    }

    fn distances(&self, goal: usize) -> Vec<i32> {
        let mut dist = vec![INF; self.w * self.h];
        let mut queue = VecDeque::new();
        dist[goal] = 0;
        queue.push_back(goal);
        while let Some(cur) = queue.pop_front() {
            let bits = self.open[cur];
            for (bit, dx, dy) in [(1, -1, 0), (2, 1, 0), (4, 0, -1), (8, 0, 1)] {
                if bits & bit == 0 {
                    continue;
                }
                let x = cur / self.h;
                let y = cur % self.h;
                let next = (x as isize + dx) as usize * self.h + (y as isize + dy) as usize;
                if dist[next] == INF {
                    dist[next] = dist[cur] + 1;
                    queue.push_back(next);
                }
            }
        }
        dist
    }

    fn waypoint(&self, from: usize, dist: &[i32]) -> Vec2 {
        let mut best = from;
        let bits = self.open[from];
        for (bit, dx, dy) in [(1, -1, 0), (2, 1, 0), (4, 0, -1), (8, 0, 1)] {
            if bits & bit == 0 {
                continue;
            }
            let x = from / self.h;
            let y = from % self.h;
            let next = (x as isize + dx) as usize * self.h + (y as isize + dy) as usize;
            if dist[next] < dist[best] {
                best = next;
            }
        }
        self.center(best)
    }

    fn degree(&self, index: usize) -> u32 {
        self.open[index].count_ones()
    }

    fn first_wall(&self, p: Vec2, delta: Vec2, radius: f64) -> Option<Impact> {
        self.rects
            .iter()
            .filter_map(|wall| trace(wall.inflate(radius), p, delta))
            .filter(|hit| hit.x || hit.y)
            .reduce(|a, b| {
                if (a.time - b.time).abs() <= SKIN {
                    Impact {
                        time: a.time.min(b.time),
                        x: a.x || b.x,
                        y: a.y || b.y,
                    }
                } else if a.time < b.time {
                    a
                } else {
                    b
                }
            })
    }
}

#[inline]
fn norm_angle(mut angle: f64) -> f64 {
    angle %= 360.0;
    if angle > 180.0 {
        angle -= 360.0;
    } else if angle <= -180.0 {
        angle += 360.0;
    }
    angle
}

#[inline]
fn angle_delta(target: f64, current: f64) -> f64 {
    norm_angle(target - current)
}

#[inline]
fn bearing_rotation(from: Vec2, to: Vec2) -> f64 {
    norm_angle((to.y - from.y).atan2(to.x - from.x) * 180.0 / PI + 90.0)
}

fn probes_hit(grid: &WallGrid, pose: Pose, points: &[[f64; 2]]) -> bool {
    points.iter().any(|&[x, y]| {
        let p = pose.local(x, y);
        grid.hit(p.x, p.y)
    })
}

fn any_hit(grid: &WallGrid, pose: Pose) -> bool {
    probes_hit(grid, pose, &HIT_POINTS_FRONT)
        || probes_hit(grid, pose, &HIT_POINTS_REAR)
        || probes_hit(grid, pose, &kf_engine::game::HIT_POINTS_LEFT)
        || probes_hit(grid, pose, &kf_engine::game::HIT_POINTS_RIGHT)
}

fn separate_from_wall(grid: &WallGrid, start: &mut Pose, max_distance: f64) -> bool {
    if !any_hit(grid, *start) {
        return true;
    }
    let origin = start.p;
    let d = std::f64::consts::FRAC_1_SQRT_2;
    let directions = [
        [1.0, 0.0],
        [-1.0, 0.0],
        [0.0, 1.0],
        [0.0, -1.0],
        [d, d],
        [d, -d],
        [-d, d],
        [-d, -d],
    ];
    for ring in 1..=C::TANK_WALL_SEPARATION_STEPS {
        let distance = max_distance * ring as f64 / C::TANK_WALL_SEPARATION_STEPS as f64;
        for dir in directions {
            start.p = Vec2 {
                x: origin.x + dir[0] * distance,
                y: origin.y + dir[1] * distance,
            };
            if !any_hit(grid, *start) {
                return true;
            }
        }
    }
    start.p = origin;
    false
}

fn align_to_wall(grid: &WallGrid, pose: &mut Pose, tangent_axis: i32) {
    let heading = if tangent_axis == 1 { 90.0 } else { 0.0 };
    let first = angle_delta(heading, pose.rotation);
    let second = angle_delta(norm_angle(heading + 180.0), pose.rotation);
    let delta = if first.abs() <= second.abs() {
        first
    } else {
        second
    };
    let rotation = pose.rotation;
    pose.rotation = norm_angle(
        pose.rotation + delta.clamp(-C::TANK_WALL_ALIGN_SPEED, C::TANK_WALL_ALIGN_SPEED),
    );
    if any_hit(grid, *pose) {
        pose.rotation = rotation;
    }
}

/// Reproduce Killfield's five-substep drive, which Arena Compatible also uses
/// before applying its separate oriented tank-contact pass.
fn drive(grid: &Grid, start: Pose, throttle: i8, turn: i8) -> (Pose, bool) {
    let mut pose = start;
    let active = throttle != 0 || turn != 0;
    if active && any_hit(&grid.walls, pose) {
        separate_from_wall(
            &grid.walls,
            &mut pose,
            grid.scale / 50.0 * C::TANK_WALL_SEPARATION_BASE,
        );
    }
    let old = pose;
    let move_size = (if throttle > 0 {
        pose.forward_speed
    } else if throttle < 0 {
        -pose.backup_speed
    } else {
        0.0
    }) / C::TANK_MOVE_STEPS as f64;
    let turn_size = turn as f64 * pose.turn_speed / C::TANK_MOVE_STEPS as f64;
    let optimistic = |pose: &mut Pose| {
        for _ in 0..C::TANK_MOVE_STEPS {
            pose.rotation = norm_angle(pose.rotation + turn_size);
            let a = (pose.rotation - 90.0) * C::DEG;
            pose.p.x += a.cos() * move_size;
            pose.p.y += a.sin() * move_size;
        }
    };
    optimistic(&mut pose);
    let mut contact = false;
    let mut hard_contact = false;
    let mut tangent_axis = 0;

    if any_hit(&grid.walls, pose) {
        pose = old;
        for _ in 0..C::TANK_MOVE_STEPS {
            let substep_old = pose;
            pose.rotation = norm_angle(pose.rotation + turn_size);
            if any_hit(&grid.walls, pose) {
                if separate_from_wall(
                    &grid.walls,
                    &mut pose,
                    grid.scale / 50.0 * C::TANK_WALL_SEPARATION_BASE,
                ) {
                    contact = true;
                } else {
                    pose = substep_old;
                    hard_contact = true;
                }
            }
            let move_old = pose;
            let a = (pose.rotation - 90.0) * C::DEG;
            let d = Vec2 {
                x: a.cos() * move_size,
                y: a.sin() * move_size,
            };
            pose.p.x += d.x;
            pose.p.y += d.y;
            let leading = if move_size > 0.0 {
                &HIT_POINTS_FRONT
            } else if move_size < 0.0 {
                &HIT_POINTS_REAR
            } else {
                &[] as &[[f64; 2]]
            };
            if !leading.is_empty() && probes_hit(&grid.walls, pose, leading) {
                pose = move_old;
                let mut x_test = pose;
                x_test.p.x += d.x;
                let x_blocked = d.x.abs() > grid.scale * 1e-9 && any_hit(&grid.walls, x_test);
                let mut y_test = pose;
                y_test.p.y += d.y;
                let y_blocked = d.y.abs() > grid.scale * 1e-9 && any_hit(&grid.walls, y_test);
                if x_blocked == y_blocked {
                    hard_contact = true;
                    continue;
                }
                let normal = if x_blocked { d.x.abs() } else { d.y.abs() };
                let retention = (1.0 - C::TANK_WALL_SLIDE_INCIDENCE_DRAG * normal / d.norm())
                    .clamp(
                        C::TANK_WALL_SLIDE_MIN_RETENTION,
                        C::TANK_WALL_SLIDE_MAX_RETENTION,
                    );
                if x_blocked {
                    pose.p.y += d.y * retention;
                    tangent_axis = 2;
                } else {
                    pose.p.x += d.x * retention;
                    tangent_axis = 1;
                }
                contact = true;
            }
        }
        if tangent_axis != 0 {
            align_to_wall(&grid.walls, &mut pose, tangent_axis);
        }
    }
    contact |= hard_contact;
    if turn != 0 && !hard_contact {
        let offset = (360.0 + pose.rotation) % pose.turn_speed;
        if offset != 0.0 {
            pose.rotation = if offset < pose.turn_speed / 2.0 {
                norm_angle(pose.rotation - offset)
            } else {
                norm_angle(pose.rotation + pose.turn_speed - offset)
            };
        }
    }
    (pose, contact)
}

fn hull_contact(a: Pose, b: Pose) -> bool {
    let delta = a.p - b.p;
    if delta.squared() > 44.0 * 44.0 {
        return false;
    }
    let aa = a.axes();
    let bb = b.axes();
    let extent = |basis: [Vec2; 2], axis: Vec2| {
        axis.dot(basis[0]).abs() * BODY_HALF_W + axis.dot(basis[1]).abs() * BODY_HALF_L
    };
    for axis in aa.into_iter().chain(bb) {
        let side = delta.dot(axis);
        if extent(aa, axis) + extent(bb, axis) - side.abs() <= SKIN {
            return false;
        }
    }
    true
}

#[derive(Clone, Copy)]
struct SimBullet {
    owner: usize,
    p: Vec2,
    v: Vec2,
    lifetime: i32,
    bounced: bool,
    bounces: u32,
    wait: u8,
    alive: bool,
}

impl SimBullet {
    fn from_view(b: &crate::BulletView) -> Self {
        Self {
            owner: b.owner,
            p: Vec2 { x: b.x, y: b.y },
            v: Vec2 {
                x: b.x_speed,
                y: b.y_speed,
            },
            lifetime: b.lifetime,
            bounced: b.has_bounced,
            bounces: b.has_bounced as u32,
            wait: 0,
            alive: true,
        }
    }

    fn armed_for_owner(&self) -> bool {
        self.bounced && C::BULLETLIFETIME - self.lifetime >= 3
    }

    fn advance_legacy(&mut self, grid: &Grid) {
        for _ in 0..C::BULLETHITCHECKINTERVALS {
            let previous = self.p;
            self.p = self.p + self.v;
            if grid.walls.hit(self.p.x, self.p.y) {
                self.bounced = true;
                self.bounces += 1;
                let hit_x = grid.walls.hit(previous.x - self.v.x, previous.y + self.v.y);
                let hit_y = grid.walls.hit(previous.x + self.v.x, previous.y - self.v.y);
                if hit_x && !hit_y {
                    self.v.y = -self.v.y;
                } else if hit_y && !hit_x {
                    self.v.x = -self.v.x;
                } else {
                    self.v.x = -self.v.x;
                    self.v.y = -self.v.y;
                }
                self.p = previous + self.v;
            }
        }
        self.lifetime -= 1;
        if self.lifetime <= 0 {
            self.alive = false;
        }
    }

    fn advance_arena(&mut self, grid: &Grid, poses: &[Pose], alive: &[bool]) -> Option<usize> {
        self.lifetime -= 1;
        let mut remaining = C::BULLETHITCHECKINTERVALS as f64;
        for _ in 0..12 {
            let travel = self.v * remaining;
            let wall = grid.first_wall(self.p, travel, BULLET_RADIUS);
            let armed = self.armed_for_owner();
            let target = poses
                .iter()
                .enumerate()
                .filter(|(seat, _)| alive[*seat] && (*seat != self.owner || armed))
                .filter_map(|(seat, tank)| Some((seat, target_time(*tank, self.p, travel)?)))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((victim, _)) =
                target.filter(|(_, t)| wall.is_none_or(|hit| *t + SKIN < hit.time))
            {
                self.alive = false;
                return Some(victim);
            }
            let Some(hit) = wall else {
                self.p = self.p + travel;
                break;
            };
            self.p = self.p + travel * hit.time;
            if hit.x {
                self.v.x = -self.v.x;
                self.p.x += self.v.x.signum() * SKIN;
            }
            if hit.y {
                self.v.y = -self.v.y;
                self.p.y += self.v.y.signum() * SKIN;
            }
            remaining *= 1.0 - hit.time;
            self.bounced = true;
            self.bounces += 1;
            if remaining <= SKIN {
                break;
            }
        }
        self.alive = self.lifetime > 0;
        None
    }
}

fn target_time(tank: Pose, origin: Vec2, travel: Vec2) -> Option<f64> {
    let [right, forward] = tank.axes();
    let place = origin - tank.p;
    let local = Vec2 {
        x: place.dot(right),
        y: place.dot(forward),
    };
    let delta = Vec2 {
        x: travel.dot(right),
        y: travel.dot(forward),
    };
    let hull = Rect {
        min: Vec2 {
            x: -BODY_HALF_W,
            y: -BODY_HALF_L,
        },
        max: Vec2 {
            x: BODY_HALF_W,
            y: BODY_HALF_L,
        },
    };
    let barrel_w = BODY_SCALE * C::TANK_SHAPE_BARREL_HALF_WIDTH;
    let barrel = Rect {
        min: Vec2 {
            x: -barrel_w,
            y: BODY_HALF_L,
        },
        max: Vec2 {
            x: barrel_w,
            y: MUZZLE,
        },
    };
    [hull, barrel]
        .into_iter()
        .filter_map(|rect| trace(rect.inflate(BULLET_RADIUS), local, delta).map(|hit| hit.time))
        .min_by(f64::total_cmp)
}

fn make_bullet(
    grid: &Grid,
    shooter: Pose,
    seat: usize,
    angle: f64,
    poses: &[Pose],
) -> Option<SimBullet> {
    let a = (angle - 90.0) * C::DEG;
    let direction = Vec2 {
        x: a.cos(),
        y: a.sin(),
    };
    let (offset, speed) = if grid.compatible {
        let offset = direction * MUZZLE;
        if grid.first_wall(shooter.p, offset, BULLET_RADIUS).is_some() {
            return None;
        }
        (
            offset,
            shooter.forward_speed * 2.0 / C::BULLETHITCHECKINTERVALS as f64,
        )
    } else {
        (
            direction * (grid.scale * 4.5 / 16.0),
            C::BULLETSPEED / C::BULLETHITCHECKINTERVALS as f64 * grid.scale / 50.0,
        )
    };
    let mut start = shooter.p + offset;
    if grid.compatible
        && poses.iter().enumerate().any(|(i, other)| {
            i != seat && other.alive && target_time(*other, shooter.p, offset).is_some()
        })
    {
        start = shooter.p + direction * BODY_HALF_L;
    }
    Some(SimBullet {
        owner: seat,
        p: start,
        v: direction * speed,
        lifetime: C::BULLETLIFETIME,
        bounced: false,
        bounces: 0,
        wait: 0,
        alive: true,
    })
}

/// Advance one projectile and return the first victim, if any.
fn advance_bullet(
    grid: &Grid,
    bullet: &mut SimBullet,
    poses: &[Pose],
    alive: &[bool],
) -> Option<usize> {
    if !bullet.alive {
        return None;
    }
    if bullet.wait > 0 {
        bullet.wait -= 1;
        return None;
    }
    if grid.compatible {
        return bullet.advance_arena(grid, poses, alive);
    }
    bullet.advance_legacy(grid);
    if !bullet.alive {
        return None;
    }
    let victim = poses.iter().enumerate().position(|(seat, pose)| {
        alive[seat]
            && (seat != bullet.owner || bullet.armed_for_owner())
            && pose.contains_legacy(bullet.p)
    });
    if victim.is_some() {
        bullet.alive = false;
    }
    victim
}

#[derive(Clone, Copy, Default)]
struct Shot {
    hit: bool,
    victim: Option<usize>,
    suicide: bool,
    cancelled: bool,
    time: usize,
    bounces: u32,
}

fn shot_from(
    grid: &Grid,
    shooter: Pose,
    seat: usize,
    angle: f64,
    poses: &[Pose],
    velocities: &[Vec2],
    max_frames: usize,
) -> Shot {
    let mut result = Shot {
        time: max_frames,
        ..Shot::default()
    };
    let Some(mut bullet) = make_bullet(grid, shooter, seat, angle, poses) else {
        result.cancelled = true;
        return result;
    };
    let mut targets = poses.to_vec();
    targets[seat] = shooter;
    let mut alive: Vec<bool> = targets.iter().map(|pose| pose.alive).collect();
    alive[seat] = true;
    for t in 0..max_frames.min(C::BULLETLIFETIME as usize) {
        if t > 0 {
            for (i, target) in targets.iter_mut().enumerate() {
                if i == seat || !alive[i] {
                    continue;
                }
                let mut moved = *target;
                moved.p = target.p + velocities[i];
                if !any_hit(&grid.walls, moved) {
                    *target = moved;
                }
            }
            if let Some(victim) = advance_bullet(grid, &mut bullet, &targets, &alive) {
                alive[victim] = false;
                result.bounces = bullet.bounces;
                result.time = t;
                if victim == seat {
                    result.suicide = true;
                } else {
                    result.hit = true;
                    result.victim = Some(victim);
                }
                return result;
            }
            result.bounces = bullet.bounces;
            if !bullet.alive {
                break;
            }
        }
    }
    result
}

#[allow(clippy::too_many_arguments)]
fn rollout(
    grid: &Grid,
    poses: &[Pose],
    seat: usize,
    original: &[SimBullet],
    throttle: i8,
    turn: i8,
    horizon: usize,
    dist: &[i32],
    desired_aim: f64,
    continuation: Option<(usize, i8, i8)>,
) -> f64 {
    let mut sim_poses = poses.to_vec();
    let mut alive: Vec<bool> = poses.iter().map(|pose| pose.alive).collect();
    let mut bullets = original.to_vec();
    let start_dist = dist[grid.index(sim_poses[seat].p)].min(100) as f64;
    let mut clearance = 4.0f64;
    let mut contacts = 0;
    let mut kills = 0;

    for frame in 0..horizon {
        let (step_throttle, step_turn) = match continuation {
            Some((switch, next_throttle, next_turn)) if frame >= switch => {
                (next_throttle, next_turn)
            }
            _ => (throttle, turn),
        };
        let (next, mut contact) = drive(grid, sim_poses[seat], step_throttle, step_turn);
        sim_poses[seat] = next;
        if grid.compatible
            && sim_poses
                .iter()
                .enumerate()
                .any(|(i, other)| i != seat && alive[i] && hull_contact(sim_poses[seat], *other))
        {
            contact = true;
            contacts += 3;
        }
        contacts += contact as i32;
        for bullet in &mut bullets {
            if bullet.owner >= sim_poses.len() {
                bullet.alive = false;
                continue;
            }
            if let Some(victim) = advance_bullet(grid, bullet, &sim_poses, &alive) {
                alive[victim] = false;
                sim_poses[victim].alive = false;
                if victim == seat {
                    return -1_000_000.0 + frame as f64 * 100.0 + kills as f64 * 1_000.0;
                }
                kills += 1;
            }
            if bullet.alive && (bullet.owner != seat || bullet.armed_for_owner()) {
                clearance = clearance.min((bullet.p - sim_poses[seat].p).norm() / grid.scale);
            }
        }
        bullets.retain(|bullet| bullet.alive);
    }

    let remaining_enemies = alive
        .iter()
        .enumerate()
        .filter(|(i, a)| **a && *i != seat)
        .count();
    if remaining_enemies == 0 {
        return kills as f64 * 8_000.0 + 20.0 * clearance.min(4.0) - contacts as f64 * 2.0;
    }
    let end_dist = dist[grid.index(sim_poses[seat].p)].min(100) as f64;
    let aim_error = angle_delta(desired_aim, sim_poses[seat].rotation).abs() / 180.0;
    let degree = grid.degree(grid.index(sim_poses[seat].p)) as f64;
    kills as f64 * 8_000.0 + (start_dist - end_dist) * 95.0
        - end_dist * 3.0
        - aim_error * 22.0
        - contacts as f64 * 4.0
        + clearance.min(2.0) * 9.0
        + degree * 0.3
}

/// Round-local state only; no seed, network, file or opponent-controller access.
#[derive(Default)]
pub struct Kimi {
    grid: Option<Grid>,
    velocities: Vec<Vec2>,
    previous_positions: Vec<Option<Vec2>>,
    previous_self: Option<Vec2>,
    last_move: (i8, i8),
    stuck: u32,
    bank_aim: Option<f64>,
    target_lock: Option<usize>,
}

impl Kimi {
    pub fn new() -> Self {
        Self::default()
    }

    fn update_perception(&mut self, me: &TankView, poses: &[Pose]) {
        self.velocities.resize(poses.len(), Vec2::default());
        self.previous_positions.resize(poses.len(), None);
        for (i, pose) in poses.iter().enumerate() {
            if !pose.alive {
                self.velocities[i] = Vec2::default();
                self.previous_positions[i] = None;
                continue;
            }
            if let Some(previous) = self.previous_positions[i] {
                let measured = pose.p - previous;
                self.velocities[i] = Vec2 {
                    x: self.velocities[i].x * 0.55 + measured.x * 0.45,
                    y: self.velocities[i].y * 0.55 + measured.y * 0.45,
                };
            }
            self.previous_positions[i] = Some(pose.p);
        }
        let own = Vec2 { x: me.x, y: me.y };
        if let Some(previous) = self.previous_self {
            if (own - previous).norm() < me.forward_speed * 0.12 && self.last_move.0 != 0 {
                self.stuck = self.stuck.saturating_add(1);
            } else {
                self.stuck = 0;
            }
        }
        self.previous_self = Some(own);
    }

    fn primary_target(
        &mut self,
        grid: &Grid,
        obs: &Observation<'_>,
        poses: &[Pose],
    ) -> Option<(usize, Vec<i32>)> {
        let mut best: Option<(f64, usize, Vec<i32>)> = None;
        for (i, enemy) in poses.iter().enumerate() {
            if i == obs.seat || !enemy.alive {
                continue;
            }
            let dist = grid.distances(grid.index(enemy.p));
            let path = dist[grid.index(poses[obs.seat].p)].min(100) as f64;
            let euclidean = (enemy.p - poses[obs.seat].p).norm() / grid.scale;
            let threat = angle_delta(bearing_rotation(enemy.p, poses[obs.seat].p), enemy.rotation)
                .abs()
                < 15.0;
            let score = path * 100.0 + euclidean * 4.0
                - if self.target_lock == Some(i) {
                    22.0
                } else {
                    0.0
                }
                - if threat { 18.0 } else { 0.0 };
            if best.as_ref().is_none_or(|(old, _, _)| score < *old) {
                best = Some((score, i, dist));
            }
        }
        if let Some((_, target, dist)) = best {
            self.target_lock = Some(target);
            Some((target, dist))
        } else {
            self.target_lock = None;
            None
        }
    }

    fn direct_angle(&self, me: Pose, enemy: Pose, target: usize, scale: f64) -> f64 {
        let bullet_speed = if scale >= 80.0 {
            me.forward_speed * 2.0
        } else {
            C::BULLETSPEED * scale / 50.0
        };
        let velocity = self.velocities.get(target).copied().unwrap_or_default();
        let mut aim_point = enemy.p;
        for _ in 0..3 {
            let time = (aim_point - me.p).norm() / bullet_speed;
            aim_point = enemy.p + velocity * time;
        }
        bearing_rotation(me.p, aim_point)
    }

    fn choose_aim(
        &mut self,
        grid: &Grid,
        obs: &Observation<'_>,
        me: Pose,
        poses: &[Pose],
        primary: usize,
    ) -> (f64, bool) {
        let direct = self.direct_angle(me, poses[primary], primary, grid.scale);
        let full_search = obs.tick.is_multiple_of(4) || self.bank_aim.is_none();
        let mut best_angle = direct;
        let mut best_score = f64::NEG_INFINITY;
        let candidates = if full_search { 74 } else { 2 };
        for i in 0..candidates {
            let angle = if full_search && i < 72 {
                i as f64 * 5.0
            } else if i == 72 || (!full_search && i == 0) {
                direct
            } else {
                self.bank_aim.unwrap_or(direct)
            };
            let shot = shot_from(
                grid,
                me,
                obs.seat,
                angle,
                poses,
                &self.velocities,
                SEARCH_FRAMES,
            );
            if shot.suicide || shot.cancelled || !shot.hit {
                continue;
            }
            let mut score = 1200.0 - shot.time as f64 * 5.0;
            if shot.victim == Some(primary) {
                score += 100.0;
            }
            if shot.bounces == 0 {
                score += 250.0;
            }
            score -= angle_delta(angle, direct).abs() * 0.15;
            if score > best_score {
                best_score = score;
                best_angle = angle;
            }
        }
        if full_search {
            self.bank_aim = best_score.is_finite().then_some(best_angle);
        }
        (best_angle, best_score >= 1050.0)
    }

    fn fire_decision(
        &self,
        grid: &Grid,
        obs: &Observation<'_>,
        me_view: &TankView,
        me: Pose,
        poses: &[Pose],
    ) -> bool {
        if !me_view.trigger_released || me_view.bullets_fired >= obs.max_bullets {
            return false;
        }
        let moving = shot_from(grid, me, obs.seat, me.rotation, poses, &self.velocities, 90);
        if moving.suicide || moving.cancelled {
            return false;
        }
        if moving.hit {
            return true;
        }
        let stationary_velocities = vec![Vec2::default(); poses.len()];
        let stationary = shot_from(
            grid,
            me,
            obs.seat,
            me.rotation,
            poses,
            &stationary_velocities,
            90,
        );
        if stationary.suicide || stationary.cancelled || !stationary.hit {
            return false;
        }
        let victim = stationary.victim.unwrap();
        let close = poses.iter().enumerate().any(|(i, enemy)| {
            i != obs.seat && enemy.alive && (enemy.p - me.p).norm() < grid.scale * 1.15
        });
        (stationary.bounces == 0 && stationary.time < 45)
            || (self.velocities[victim].norm() < poses[victim].forward_speed * 0.15
                && stationary.time < 80)
            || (close && stationary.bounces == 0 && stationary.time < 15)
    }

    #[allow(clippy::too_many_arguments)]
    fn normal_move(
        &self,
        grid: &Grid,
        me: Pose,
        enemy: Pose,
        dist: &[i32],
        aim: f64,
        shot: bool,
        tick: u32,
    ) -> (i8, i8) {
        if self.stuck > 12 {
            return match (tick / 10) % 4 {
                0 => (-1, -1),
                1 => (-1, 1),
                2 => (1, 1),
                _ => (1, -1),
            };
        }
        if shot {
            let delta = angle_delta(aim, me.rotation);
            return (
                0,
                if delta > 2.0 {
                    1
                } else if delta < -2.0 {
                    -1
                } else {
                    0
                },
            );
        }
        let own_cell = grid.index(me.p);
        let waypoint = grid.waypoint(own_cell, dist);
        let delta = angle_delta(bearing_rotation(me.p, waypoint), me.rotation);
        let turn = if delta > 3.0 {
            1
        } else if delta < -3.0 {
            -1
        } else {
            0
        };
        if (enemy.p - me.p).norm() < grid.scale * 2.3 && dist[own_cell] <= 2 {
            let aim_delta = angle_delta(aim, me.rotation);
            return (
                0,
                if aim_delta > 2.0 {
                    1
                } else if aim_delta < -2.0 {
                    -1
                } else {
                    0
                },
            );
        }
        (if delta.abs() < 95.0 { 1 } else { 0 }, turn)
    }

    #[allow(clippy::too_many_arguments)]
    fn danger_move(
        &self,
        grid: &Grid,
        obs: &Observation<'_>,
        poses: &[Pose],
        bullets: &[SimBullet],
        dist: &[i32],
        aim: f64,
    ) -> (i8, i8) {
        let alive_enemies = poses
            .iter()
            .enumerate()
            .filter(|(i, p)| *i != obs.seat && p.alive)
            .count();
        let horizon = if alive_enemies <= 1 { 75 } else { 20 };
        let mut best = (0, 0);
        let mut best_score = f64::NEG_INFINITY;
        for throttle in -1..=1 {
            for turn in -1..=1 {
                let mut score = rollout(
                    grid, poses, obs.seat, bullets, throttle, turn, horizon, dist, aim, None,
                );
                if (throttle, turn) == self.last_move {
                    score += 1.5;
                }
                if score > best_score {
                    best_score = score;
                    best = (throttle, turn);
                }
            }
        }
        // Bound the worst case in crowded fields; a dense bullet cloud already
        // makes the nine first-stage rollouts substantially more expensive.
        if best_score < -100_000.0 && bullets.len() <= 12 {
            for first_throttle in -1..=1 {
                for first_turn in -1..=1 {
                    for next_throttle in -1..=1 {
                        for next_turn in -1..=1 {
                            let mut score = rollout(
                                grid,
                                poses,
                                obs.seat,
                                bullets,
                                first_throttle,
                                first_turn,
                                horizon,
                                dist,
                                aim,
                                Some((4, next_throttle, next_turn)),
                            );
                            if (first_throttle, first_turn) == self.last_move {
                                score += 1.5;
                            }
                            if score > best_score {
                                best_score = score;
                                best = (first_throttle, first_turn);
                            }
                        }
                    }
                }
            }
        }
        best
    }
}

impl Bot for Kimi {
    fn decide(&mut self, obs: &Observation<'_>) -> Action {
        if obs.seat >= obs.tanks.len() || !obs.tanks[obs.seat].alive {
            return Action::IDLE;
        }
        let me_view = obs.tanks[obs.seat];
        if self.grid.is_none() {
            self.grid = Some(Grid::new(obs));
        }
        let poses: Vec<Pose> = obs.tanks.iter().map(Pose::from_view).collect();
        self.update_perception(&me_view, &poses);
        let grid_owned = self.grid.take().unwrap();
        let grid = &grid_owned;
        let me = poses[obs.seat];
        let target = self.primary_target(grid, obs, &poses);
        let (primary, dist) = target.unwrap_or((obs.seat, vec![0; grid.w * grid.h]));
        let (aim, shot_available) = if primary == obs.seat {
            self.bank_aim = None;
            (me.rotation, false)
        } else {
            self.choose_aim(grid, obs, me, &poses, primary)
        };
        let mut bullets: Vec<SimBullet> = obs.bullets.iter().map(SimBullet::from_view).collect();
        let stationary = vec![Vec2::default(); poses.len()];
        for (enemy_seat, enemy) in obs.tanks.iter().enumerate() {
            if enemy_seat == obs.seat
                || !enemy.alive
                || !enemy.trigger_released
                || enemy.bullets_fired >= obs.max_bullets
            {
                continue;
            }
            let threat = shot_from(
                grid,
                poses[enemy_seat],
                enemy_seat,
                enemy.rotation,
                &poses,
                &stationary,
                12,
            );
            if threat.hit && threat.victim == Some(obs.seat) {
                if let Some(mut bullet) =
                    make_bullet(grid, poses[enemy_seat], enemy_seat, enemy.rotation, &poses)
                {
                    bullet.wait = 1;
                    bullets.push(bullet);
                }
            }
        }
        let (throttle, mut turn) = if bullets.is_empty() && primary != obs.seat {
            self.normal_move(
                grid,
                me,
                poses[primary],
                &dist,
                aim,
                shot_available,
                obs.tick,
            )
        } else if bullets.is_empty() {
            (0, 0)
        } else {
            self.danger_move(grid, obs, &poses, &bullets, &dist, aim)
        };
        if primary != obs.seat && bullets.is_empty() && shot_available {
            let delta = angle_delta(aim, me.rotation);
            turn = if delta > 2.0 {
                1
            } else if delta < -2.0 {
                -1
            } else {
                0
            };
        }
        let (after, _) = drive(grid, me, throttle, turn);
        let fire = primary != obs.seat && self.fire_decision(grid, obs, &me_view, after, &poses);
        self.last_move = (throttle, turn);
        self.grid = Some(grid_owned);
        Action::new(throttle, turn, fire)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{melee, BulletView, Physics, ResultKind, Rules, Score};
    use kf_engine::duel::apply_duel_action;
    use kf_engine::game::Game;

    fn observation<'a>(
        game: &'a Game,
        walls: &'a [[f64; 4]],
        tanks: &'a [TankView],
        bullets: &'a [BulletView],
    ) -> Observation<'a> {
        Observation {
            tick: 0,
            seat: 0,
            map_width: game.maze.w,
            map_height: game.maze.h,
            scale: game.scale,
            wall_half_t: game.wall_half_t,
            walls,
            tanks,
            bullets,
            max_bullets: game.settings_max_bullets,
        }
    }

    fn reseat<'a>(frame: &Observation<'a>, seat: usize) -> Observation<'a> {
        Observation {
            tick: frame.tick,
            seat,
            map_width: frame.map_width,
            map_height: frame.map_height,
            scale: frame.scale,
            wall_half_t: frame.wall_half_t,
            walls: frame.walls,
            tanks: frame.tanks,
            bullets: frame.bullets,
            max_bullets: frame.max_bullets,
        }
    }

    #[test]
    fn angle_control_uses_shortest_arc() {
        assert_eq!(angle_delta(1.0, 359.0), 2.0);
        assert_eq!(angle_delta(359.0, 1.0), -2.0);
        assert_eq!(
            bearing_rotation(Vec2::default(), Vec2 { x: 1.0, y: 0.0 }),
            90.0
        );
    }

    #[test]
    fn legacy_tank_motion_matches_engine_for_all_controls() {
        let game = Game::with_ai(777, 2, &[]);
        let tanks = Vec::new();
        let bullets = Vec::new();
        let grid = Grid::new(&observation(&game, &game.walls, &tanks, &bullets));
        let start = Pose {
            p: Vec2 {
                x: game.tanks[0].x,
                y: game.tanks[0].y,
            },
            rotation: game.tanks[0].rotation,
            forward_speed: game.tanks[0].forward_speed,
            backup_speed: game.tanks[0].backup_speed,
            turn_speed: game.tanks[0].turn_speed,
            display_scale: game.tanks[0].display_scale,
            alive: true,
        };
        for throttle in -1..=1 {
            for turn in -1..=1 {
                let (predicted, _) = drive(&grid, start, throttle, turn);
                let mut expected = game.clone();
                apply_duel_action(&mut expected, 0, Action::new(throttle, turn, false).0);
                expected.step();
                let actual = &expected.tanks[0];
                assert!((predicted.p.x - actual.x).abs() < 1e-7);
                assert!((predicted.p.y - actual.y).abs() < 1e-7);
                assert!(angle_delta(predicted.rotation, actual.rotation).abs() < 1e-7);
            }
        }
    }

    fn test_pose(x: f64, y: f64, compatible: bool) -> Pose {
        Pose {
            p: Vec2 { x, y },
            rotation: 90.0,
            forward_speed: if compatible { 6.4 } else { 4.0 },
            backup_speed: if compatible { 4.0 } else { 2.5 },
            turn_speed: 10.0,
            display_scale: if compatible { BODY_SCALE } else { 0.275 },
            alive: true,
        }
    }

    #[test]
    fn legacy_and_swept_ballistics_hit_and_arm_ricochet_suicide() {
        for compatible in [false, true] {
            let (scale, half_t, width, height, extent) = if compatible {
                (80.0, 2.5, 12, 9, (960.0, 720.0))
            } else {
                (50.0, 3.0, 1, 1, (50.0, 50.0))
            };
            let walls = vec![
                [0.0, 0.0, extent.0, 0.0],
                [0.0, extent.1, extent.0, extent.1],
                [0.0, 0.0, 0.0, extent.1],
                [extent.0, 0.0, extent.0, extent.1],
            ];
            let tanks = Vec::new();
            let bullets = Vec::new();
            let obs = Observation {
                tick: 0,
                seat: 0,
                map_width: width,
                map_height: height,
                scale,
                wall_half_t: half_t,
                walls: &walls,
                tanks: &tanks,
                bullets: &bullets,
                max_bullets: 5,
            };
            let grid = Grid::new(&obs);
            let y = extent.1 / 2.0;
            let mut poses = [
                test_pose(extent.0 * 0.2, y, compatible),
                test_pose(extent.0 * 0.8, y, compatible),
            ];
            let velocities = [Vec2::default(); 2];
            let direct = shot_from(&grid, poses[0], 0, 90.0, &poses, &velocities, 100);
            assert!(direct.hit && direct.victim == Some(1) && !direct.suicide);
            poses[1].alive = false;
            poses[0].p = Vec2 {
                x: extent.0 / 2.0,
                y,
            };
            let returning = shot_from(&grid, poses[0], 0, 90.0, &poses, &velocities, 140);
            assert!(returning.suicide && returning.bounces > 0 && returning.time >= 3);
        }
    }

    #[test]
    fn spawn_cells_are_connected_in_rebuilt_graph() {
        for physics in [Physics::Legacy, Physics::Compatible] {
            let mut game = Game::new(778, 2);
            if physics.fixed_board() {
                crate::arena_physics::setup(&mut game, physics);
            }
            let tanks = Vec::new();
            let bullets = Vec::new();
            let grid = Grid::new(&observation(&game, &game.walls, &tanks, &bullets));
            let own = grid.index(Vec2 {
                x: game.tanks[0].x,
                y: game.tanks[0].y,
            });
            let enemy = grid.index(Vec2 {
                x: game.tanks[1].x,
                y: game.tanks[1].y,
            });
            let dist = grid.distances(enemy);
            assert!(dist[own] < INF);
            if own != enemy {
                let next = grid.waypoint(own, &dist);
                assert!(dist[grid.index(next)] < dist[own]);
            }
        }
    }

    #[test]
    fn defeats_idle_from_both_seats() {
        let score = crate::tournament(
            2,
            9100,
            || Box::new(Kimi::new()),
            || Box::new(crate::bots::Idle),
        );
        assert!(score.a_wins > 0, "bot must finish attacks: {score:?}");
        assert_eq!(score.b_wins, 0);
    }

    #[test]
    fn mirrored_idle_matches_have_no_kimi_losses() {
        let score: Score = crate::tournament(
            3,
            12345,
            || Box::new(crate::bots::Idle),
            || Box::new(Kimi::new()),
        );
        assert_eq!(score.a_wins, 0);
        assert!(score.b_wins > 0);
    }

    #[test]
    fn full_field_ten_seats_execute_without_panicking() {
        let mut bots: Vec<Kimi> = (0..10).map(|_| Kimi::new()).collect();
        let result = melee::play_controlled(
            4242,
            &[true; 10],
            Rules {
                timed: true,
                physics: Physics::Compatible,
            },
            |frame, actions| {
                for seat in 0..10 {
                    if frame.tanks[seat].alive {
                        actions[seat] = Some(bots[seat].decide(&reseat(frame, seat)));
                    }
                }
            },
            |update| {
                if let crate::MatchUpdate::Frame(frame) = update {
                    if frame.tick == 4 {
                        return Err(4);
                    }
                }
                Ok(())
            },
        );
        assert_eq!(result.err(), Some(4));
    }

    #[derive(Debug)]
    struct EvalRound {
        result: ResultKind,
        frames: u32,
        shots: i32,
        opponent_shots: i32,
        double_death: bool,
        self_hit: bool,
    }

    fn play_laika(seed: u32, seat: usize) -> EvalRound {
        let mut game = Game::with_ai(seed, 2, &[1 - seat]);
        let mut bot = Kimi::new();
        let start_round = game.round_number;
        let mut self_hit = false;
        for frame in 0..875 {
            let tanks: Vec<TankView> = game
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
            let bullets: Vec<BulletView> = game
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
            let obs = Observation {
                tick: frame,
                seat,
                map_width: game.maze.w,
                map_height: game.maze.h,
                scale: game.scale,
                wall_half_t: game.wall_half_t,
                walls: &game.walls,
                tanks: &tanks,
                bullets: &bullets,
                max_bullets: game.settings_max_bullets,
            };
            let action = bot.decide(&obs);
            apply_duel_action(&mut game, seat, action.0);
            let events = game.step();
            self_hit |= events.iter().any(|e| matches!(e, kf_engine::game::Event::Hit { owner, victim } if *owner == seat && *victim == seat));
            if let Some(winner) = events.iter().find_map(|e| match e {
                kf_engine::game::Event::RoundEnd(winner) => Some(*winner),
                _ => None,
            }) {
                let result = match winner {
                    Some(w) if w == seat => ResultKind::Seat0,
                    Some(_) => ResultKind::Seat1,
                    None => ResultKind::Draw,
                };
                return EvalRound {
                    result,
                    frames: frame + 1,
                    shots: game.round_shots_fired[seat],
                    opponent_shots: game.round_shots_fired[1 - seat],
                    double_death: winner.is_none(),
                    self_hit,
                };
            }
            if game.round_number != start_round
                || (frame + 1 >= 750 && game.end_count < 0)
                || frame + 1 >= 875
            {
                return EvalRound {
                    result: ResultKind::Draw,
                    frames: frame + 1,
                    shots: game.round_shots_fired[seat],
                    opponent_shots: game.round_shots_fired[1 - seat],
                    double_death: false,
                    self_hit,
                };
            }
        }
        EvalRound {
            result: ResultKind::Draw,
            frames: 875,
            shots: game.round_shots_fired[seat],
            opponent_shots: game.round_shots_fired[1 - seat],
            double_death: false,
            self_hit,
        }
    }

    #[test]
    #[ignore = "development scorecard; run explicitly in release mode"]
    fn laika_scorecard() {
        let games = std::env::var("KIMI_EVAL_GAMES")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(20);
        let start = std::env::var("KIMI_EVAL_START")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(20_000);
        let (mut wins, mut losses, mut draws, mut trades, mut self_hits) = (0, 0, 0, 0, 0);
        for i in 0..games {
            let round = play_laika(start + i / 2, i as usize % 2);
            println!("seed={} seat={} result={:?} frames={} shots={} opponent_shots={} double_death={} self_hit={}", start + i / 2, i as usize % 2, round.result, round.frames, round.shots, round.opponent_shots, round.double_death, round.self_hit);
            trades += round.double_death as i32;
            self_hits += round.self_hit as i32;
            match round.result {
                ResultKind::Seat0 => wins += 1,
                ResultKind::Seat1 => losses += 1,
                ResultKind::Draw => draws += 1,
            }
        }
        println!("Kimi vs engine opponent: wins={wins}, losses={losses}, draws={draws} (double_deaths={trades}), self_hits={self_hits}, games={games}, start={start}");
        assert_eq!(wins + losses + draws, games);
    }

    struct Rusher;
    impl Bot for Rusher {
        fn decide(&mut self, obs: &Observation<'_>) -> Action {
            let me = &obs.tanks[obs.seat];
            let Some((_, enemy)) = obs
                .tanks
                .iter()
                .enumerate()
                .filter(|(i, t)| *i != obs.seat && t.alive)
                .min_by(|a, b| {
                    let da = (a.1.x - me.x).hypot(a.1.y - me.y);
                    let db = (b.1.x - me.x).hypot(b.1.y - me.y);
                    da.total_cmp(&db)
                })
            else {
                return Action::IDLE;
            };
            let delta = angle_delta(
                bearing_rotation(
                    Vec2 { x: me.x, y: me.y },
                    Vec2 {
                        x: enemy.x,
                        y: enemy.y,
                    },
                ),
                me.rotation,
            );
            let turn = if delta > 3.0 {
                1
            } else if delta < -3.0 {
                -1
            } else {
                0
            };
            let fire =
                delta.abs() < 9.0 && me.trigger_released && me.bullets_fired < obs.max_bullets;
            Action::new(if delta.abs() < 85.0 { 1 } else { 0 }, turn, fire)
        }
    }

    #[derive(Debug)]
    struct CompatibleRound {
        result: ResultKind,
        ticks: u32,
        alive: [bool; 2],
        positions: [(f64, f64); 2],
        hits: Vec<(u32, usize, usize)>,
    }

    fn compatible_duel(seed: u32, kimi_seat: usize) -> CompatibleRound {
        let mut kimi = Kimi::new();
        let mut rusher = Rusher;
        let mut ticks = 0;
        let mut alive_state = [true; 2];
        let mut positions = [(0.0, 0.0); 2];
        let mut hits = Vec::new();
        let result = crate::play_controlled(
            seed,
            Rules {
                timed: true,
                physics: Physics::Compatible,
            },
            |observations, alive| {
                Ok([
                    if alive[0] {
                        if kimi_seat == 0 {
                            kimi.decide(&observations[0])
                        } else {
                            rusher.decide(&observations[0])
                        }
                    } else {
                        Action::IDLE
                    },
                    if alive[1] {
                        if kimi_seat == 1 {
                            kimi.decide(&observations[1])
                        } else {
                            rusher.decide(&observations[1])
                        }
                    } else {
                        Action::IDLE
                    },
                ])
            },
            |update| {
                if let crate::MatchUpdate::Frame(frame) = &update {
                    ticks = frame.tick;
                    alive_state = [frame.tanks[0].alive, frame.tanks[1].alive];
                    positions = [
                        (frame.tanks[0].x, frame.tanks[0].y),
                        (frame.tanks[1].x, frame.tanks[1].y),
                    ];
                }
                if let crate::MatchUpdate::Hit(hit) = &update {
                    hits.push((hit.tick, hit.owner, hit.victim));
                }
                Ok::<_, std::convert::Infallible>(())
            },
        )
        .unwrap();
        CompatibleRound {
            result,
            ticks,
            alive: alive_state,
            positions,
            hits,
        }
    }

    #[test]
    #[ignore = "development scorecard; run explicitly in release mode"]
    fn compatible_rusher_scorecard() {
        let games = std::env::var("KIMI_EVAL_GAMES")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(40);
        let start = std::env::var("KIMI_EVAL_START")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(60_000);
        let mut score = Score::default();
        for i in 0..games {
            let kimi_seat = i as usize % 2;
            let round = compatible_duel(start + i / 2, kimi_seat);
            println!(
                "seed={} kimi_seat={} result={:?} ticks={} alive={:?} positions={:?} hits={:?}",
                start + i / 2,
                kimi_seat,
                round.result,
                round.ticks,
                round.alive,
                round.positions,
                round.hits
            );
            match (round.result, kimi_seat) {
                (ResultKind::Seat0, 0) | (ResultKind::Seat1, 1) => score.a_wins += 1,
                (ResultKind::Draw, _) => score.draws += 1,
                _ => score.b_wins += 1,
            }
        }
        println!("Kimi compatible vs direct rusher: {score:?}, games={games}");
    }

    #[test]
    #[ignore = "development latency probe; run explicitly in release mode"]
    fn decision_latency_probe() {
        let mut bots: Vec<Kimi> = (0..10).map(|_| Kimi::new()).collect();
        let mut durations = Vec::new();
        let result = melee::play_controlled(
            8800,
            &[true; 10],
            Rules {
                timed: true,
                physics: Physics::Compatible,
            },
            |frame, actions| {
                for seat in 0..10 {
                    if frame.tanks[seat].alive {
                        let started = std::time::Instant::now();
                        let action = bots[seat].decide(&reseat(frame, seat));
                        durations.push(started.elapsed());
                        actions[seat] = Some(action);
                    }
                }
            },
            |update| {
                if let crate::MatchUpdate::Frame(frame) = update {
                    if frame.tick == 30 {
                        return Err(30);
                    }
                }
                Ok(())
            },
        );
        assert_eq!(result.err(), Some(30));
        durations.sort_unstable();
        let total: std::time::Duration = durations.iter().sum();
        let over_budget = durations
            .iter()
            .filter(|d| **d > std::time::Duration::from_millis(100))
            .count();
        println!(
            "Kimi 10-tank latency: samples={} avg={:?} p95={:?} max={:?} over_100ms={}",
            durations.len(),
            total / durations.len() as u32,
            durations[durations.len() * 95 / 100],
            durations.last().unwrap(),
            over_budget
        );
    }

    #[test]
    #[ignore = "development scorecard; run explicitly in release mode"]
    fn compatible_mirror_scorecard() {
        let games = std::env::var("KIMI_EVAL_GAMES")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(20);
        let start = std::env::var("KIMI_EVAL_START")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(62_000);
        let mut score = Score::default();
        let mut double_deaths = 0;
        for i in 0..games {
            let mut first = Kimi::new();
            let mut second = Kimi::new();
            let mut final_alive = [true; 2];
            let mut final_ticks = 0;
            let mut final_positions = [(0.0, 0.0); 2];
            let mut fire_requests = [0; 2];
            let result = crate::play_controlled(
                start + i,
                Rules {
                    timed: true,
                    physics: Physics::Compatible,
                },
                |observations, alive| {
                    let aa = if alive[0] {
                        first.decide(&observations[0])
                    } else {
                        Action::IDLE
                    };
                    let bb = if alive[1] {
                        second.decide(&observations[1])
                    } else {
                        Action::IDLE
                    };
                    fire_requests[0] += aa.components().2 as usize;
                    fire_requests[1] += bb.components().2 as usize;
                    Ok([aa, bb])
                },
                |update| {
                    if let crate::MatchUpdate::Frame(frame) = update {
                        final_alive = [frame.tanks[0].alive, frame.tanks[1].alive];
                        final_ticks = frame.tick;
                        final_positions = [
                            (frame.tanks[0].x, frame.tanks[0].y),
                            (frame.tanks[1].x, frame.tanks[1].y),
                        ];
                    }
                    Ok::<_, std::convert::Infallible>(())
                },
            )
            .unwrap();
            double_deaths += (!final_alive[0] && !final_alive[1]) as u64;
            match result {
                ResultKind::Seat0 => score.a_wins += 1,
                ResultKind::Seat1 => score.b_wins += 1,
                ResultKind::Draw => score.draws += 1,
            }
            println!(
                "seed={} result={:?} ticks={} fire_requests={:?} alive={:?} positions={:?}",
                start + i,
                result,
                final_ticks,
                fire_requests,
                final_alive,
                final_positions
            );
        }
        println!("Kimi compatible mirror: {score:?}, double_deaths={double_deaths}, games={games}");
    }

    #[test]
    #[ignore = "development scorecard; run explicitly in release mode"]
    fn compatible_melee_scorecard() {
        let games = std::env::var("KIMI_EVAL_GAMES")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(12);
        let start = std::env::var("KIMI_EVAL_START")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(70_000);
        let tanks = std::env::var("KIMI_EVAL_TANKS")
            .ok()
            .and_then(|v| v.parse::<usize>().ok())
            .unwrap_or(6);
        let mut wins = 0;
        let mut total_survival = 0;
        for game_index in 0..games {
            let mut kimi = Kimi::new();
            let mut rusher = Rusher;
            let result = melee::play_controlled(
                start + game_index,
                &vec![true; tanks],
                Rules {
                    timed: true,
                    physics: Physics::Compatible,
                },
                |frame, actions| {
                    for seat in 0..tanks {
                        if frame.tanks[seat].alive {
                            let obs = reseat(frame, seat);
                            actions[seat] = Some(if seat == 0 {
                                kimi.decide(&obs)
                            } else {
                                rusher.decide(&obs)
                            });
                        }
                    }
                },
                |_| Ok::<_, std::convert::Infallible>(()),
            )
            .unwrap();
            wins += (result.outcome == melee::Outcome::Winner(0)) as usize;
            total_survival += result.eliminated_at[0].unwrap_or(result.ticks) as usize;
            println!(
                "seed={} tanks={} outcome={:?} ticks={} eliminated={:?}",
                start + game_index,
                tanks,
                result.outcome,
                result.ticks,
                result.eliminated_at[0]
            );
        }
        println!(
            "Kimi compatible melee: wins={wins}/{games}, tanks={tanks}, average_survival={:.1}",
            total_survival as f64 / games as f64
        );
    }
}
