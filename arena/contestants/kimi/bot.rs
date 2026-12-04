//! Kimi: deterministic geometry, ballistic search and short-horizon control.
//!
//! The bot uses only the public observation.  It rebuilds the cell graph from
//! wall rectangles, predicts the seven-substep ricochet physics, and evaluates
//! every movement command against the bullets actually visible in the round.

use crate::{Action, Bot, Observation, TankView};
use kf_engine::constants as C;
use kf_engine::game::{HIT_POINTS_FRONT, HIT_POINTS_REAR};
use kf_engine::maze::WallGrid;
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::ops::Sub;

impl Sub for Vec2 {
    type Output = Self;

    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
        }
    }
}

const INF: i32 = 30_000;
const SEARCH_FRAMES: usize = 110;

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
    fn scale(self, k: f64) -> Self {
        Self {
            x: self.x * k,
            y: self.y * k,
        }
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
        }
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

    fn contains(self, p: Vec2) -> bool {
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

struct Grid {
    w: usize,
    h: usize,
    scale: f64,
    walls: WallGrid,
    // Bits: left, right, up, down.  A set bit means the edge is open.
    open: Vec<u8>,
}

impl Grid {
    fn new(obs: &Observation<'_>) -> Self {
        let (w, h) = (obs.map_width, obs.map_height);
        let walls = WallGrid::new(obs.walls, obs.wall_half_t, obs.scale);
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
            walls,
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

/// Reproduce the authoritative five-substep tank solver, including wall
/// separation, tangent retention and the discrete heading snap.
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

    fn advance(&mut self, grid: &Grid) -> bool {
        if self.wait > 0 {
            self.wait -= 1;
            return false;
        }
        for _ in 0..C::BULLETHITCHECKINTERVALS {
            let previous = self.p;
            self.p.x += self.v.x;
            self.p.y += self.v.y;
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
                self.p.x = previous.x + self.v.x;
                self.p.y = previous.y + self.v.y;
            }
        }
        self.lifetime -= 1;
        if self.lifetime <= 0 {
            self.alive = false;
        }
        true
    }
}

#[derive(Clone, Copy, Default)]
struct Shot {
    hit: bool,
    suicide: bool,
    time: usize,
    bounces: u32,
}

fn shot_from(
    grid: &Grid,
    shooter: Pose,
    seat: usize,
    angle: f64,
    enemy: Pose,
    enemy_velocity: Vec2,
    max_frames: usize,
) -> Shot {
    let a = (angle - 90.0) * C::DEG;
    let direction = Vec2 {
        x: a.cos(),
        y: a.sin(),
    };
    let mut bullet = SimBullet {
        owner: seat,
        p: Vec2 {
            x: shooter.p.x + direction.x * grid.scale * 4.5 / 16.0,
            y: shooter.p.y + direction.y * grid.scale * 4.5 / 16.0,
        },
        v: direction.scale(C::BULLETSPEED / C::BULLETHITCHECKINTERVALS as f64 * grid.scale / 50.0),
        lifetime: C::BULLETLIFETIME,
        bounced: false,
        bounces: 0,
        wait: 0,
        alive: true,
    };
    let mut target = enemy;
    let mut result = Shot {
        time: max_frames,
        ..Shot::default()
    };
    let max_speed = enemy.forward_speed.max(enemy.backup_speed) * 1.15;
    let velocity = if enemy_velocity.norm() > max_speed {
        enemy_velocity.scale(max_speed / enemy_velocity.norm())
    } else {
        enemy_velocity
    };

    // The newly created shell waits one tick.  The target model translates at
    // its observed velocity but stops at walls instead of tunnelling through.
    for t in 0..max_frames.min(C::BULLETLIFETIME as usize) {
        if t > 0 {
            bullet.advance(grid);
            let next = Vec2 {
                x: target.p.x + velocity.x,
                y: target.p.y + velocity.y,
            };
            let mut moved = target;
            moved.p = next;
            if !any_hit(&grid.walls, moved) {
                target = moved;
            }
        }
        result.bounces = bullet.bounces;
        if target.contains(bullet.p) {
            result.hit = true;
            result.time = t;
            return result;
        }
        if bullet.bounced && shooter.contains(bullet.p) {
            result.suicide = true;
            result.time = t;
            return result;
        }
        if !bullet.alive {
            break;
        }
    }
    result
}

#[allow(clippy::too_many_arguments)]
fn rollout(
    grid: &Grid,
    start: Pose,
    enemy: Pose,
    enemy_alive: bool,
    seat: usize,
    original: &[SimBullet],
    throttle: i8,
    turn: i8,
    horizon: usize,
    dist: &[i32],
    desired_aim: f64,
    continuation: Option<(usize, i8, i8)>,
) -> f64 {
    let mut me = start;
    let mut bullets = original.to_vec();
    let start_cell = grid.index(me.p);
    let start_dist = dist[start_cell].min(100) as f64;
    let mut clearance = 4.0f64;
    let mut contacts = 0;
    let mut enemy_dead = false;

    for frame in 0..horizon {
        let (step_throttle, step_turn) = match continuation {
            Some((switch, next_throttle, next_turn)) if frame >= switch => {
                (next_throttle, next_turn)
            }
            _ => (throttle, turn),
        };
        let (next, contact) = drive(grid, me, step_throttle, step_turn);
        me = next;
        contacts += contact as i32;
        for b in &mut bullets {
            if !b.alive {
                continue;
            }
            if !b.advance(grid) {
                continue;
            }
            for victim in 0..2 {
                let pose = if victim == seat { me } else { enemy };
                if (victim == seat && !enemy_alive && !me.contains(b.p))
                    || (victim != seat && !enemy_alive)
                {
                    continue;
                }
                if b.owner == victim && !b.bounced {
                    continue;
                }
                if pose.contains(b.p) {
                    b.alive = false;
                    if victim == seat {
                        return -1_000_000.0 + frame as f64 * 100.0;
                    }
                    enemy_dead = true;
                }
            }
            if b.alive && (b.owner != seat || b.bounced) {
                clearance = clearance.min((b.p - me.p).norm() / grid.scale);
            }
        }
        bullets.retain(|b| b.alive);
        if enemy_dead {
            return 500_000.0 - frame as f64 * 100.0;
        }
    }

    if !enemy_alive {
        return 20.0 * clearance.min(4.0)
            - contacts as f64 * 2.0
            - ((throttle != 0) as i32 + (turn != 0) as i32) as f64 * 0.2;
    }
    let end_dist = dist[grid.index(me.p)].min(100) as f64;
    let aim_error = angle_delta(desired_aim, me.rotation).abs() / 180.0;
    let degree = grid.degree(grid.index(me.p)) as f64;
    (start_dist - end_dist) * 95.0 - end_dist * 3.0 - aim_error * 22.0 - contacts as f64 * 4.0
        + clearance.min(2.0) * 9.0
        + degree * 0.3
}

/// Kimi keeps only round-local perception and controller state.
#[derive(Default)]
pub struct Kimi {
    grid: Option<Grid>,
    enemy_velocity: Vec2,
    previous_enemy: Option<Vec2>,
    previous_self: Option<Vec2>,
    last_fire: bool,
    last_move: (i8, i8),
    stuck: u32,
    bank_aim: Option<f64>,
}

impl Kimi {
    pub fn new() -> Self {
        Self::default()
    }

    fn update_perception(&mut self, me: &TankView, enemy: &TankView) {
        let current = Vec2 {
            x: enemy.x,
            y: enemy.y,
        };
        if let Some(previous) = self.previous_enemy {
            let measured = Vec2 {
                x: current.x - previous.x,
                y: current.y - previous.y,
            };
            self.enemy_velocity = Vec2 {
                x: self.enemy_velocity.x * 0.55 + measured.x * 0.45,
                y: self.enemy_velocity.y * 0.55 + measured.y * 0.45,
            };
        }
        self.previous_enemy = Some(current);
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

    fn direct_angle(&self, me: Pose, enemy: Pose, scale: f64) -> f64 {
        let bullet_speed = C::BULLETSPEED * scale / 50.0;
        let mut target = enemy.p;
        for _ in 0..3 {
            let time = (target - me.p).norm() / bullet_speed;
            target = Vec2 {
                x: enemy.p.x + self.enemy_velocity.x * time,
                y: enemy.p.y + self.enemy_velocity.y * time,
            };
        }
        bearing_rotation(me.p, target)
    }

    fn choose_aim(
        &mut self,
        grid: &Grid,
        obs: &Observation<'_>,
        me: Pose,
        enemy: Pose,
    ) -> (f64, bool) {
        let direct = self.direct_angle(me, enemy, grid.scale);
        let full_search = obs.tick.is_multiple_of(4) || self.bank_aim.is_none();
        let mut best_angle = direct;
        let mut best_score = f64::NEG_INFINITY;
        let candidates = if full_search { 72 } else { 1 };
        for i in 0..candidates {
            let angle = if full_search { i as f64 * 5.0 } else { direct };
            let moving = shot_from(
                grid,
                me,
                obs.seat,
                angle,
                enemy,
                self.enemy_velocity,
                SEARCH_FRAMES,
            );
            if moving.suicide {
                continue;
            }
            let stationary = if moving.hit {
                moving
            } else {
                shot_from(
                    grid,
                    me,
                    obs.seat,
                    angle,
                    enemy,
                    Vec2::default(),
                    SEARCH_FRAMES,
                )
            };
            if stationary.suicide || (!moving.hit && !stationary.hit) {
                continue;
            }
            let mut score = if moving.hit {
                1200.0 - moving.time as f64 * 5.0
            } else {
                0.0
            };
            if stationary.hit {
                score += 500.0 - stationary.time as f64 * 2.5;
            }
            let bounces = if moving.hit {
                moving.bounces
            } else {
                stationary.bounces
            };
            score += if bounces == 0 { 250.0 } else { 0.0 };
            score -= angle_delta(angle, direct).abs() * 0.15;
            if score > best_score {
                best_score = score;
                best_angle = angle;
            }
        }
        let found = best_score.is_finite();
        if full_search {
            self.bank_aim = found.then_some(best_angle);
        }
        (best_angle, found)
    }

    fn fire_decision(
        &self,
        grid: &Grid,
        obs: &Observation<'_>,
        me_view: &TankView,
        me: Pose,
        enemy: Pose,
    ) -> bool {
        if self.last_fire || !me_view.trigger_released || me_view.bullets_fired >= obs.max_bullets {
            return false;
        }
        let moving = shot_from(
            grid,
            me,
            obs.seat,
            me.rotation,
            enemy,
            self.enemy_velocity,
            90,
        );
        if moving.suicide {
            return false;
        }
        if moving.hit {
            return true;
        }
        let stationary = shot_from(grid, me, obs.seat, me.rotation, enemy, Vec2::default(), 90);
        if stationary.suicide {
            return false;
        }
        let distance = (enemy.p - me.p).norm();
        stationary.hit
            && ((stationary.bounces == 0 && stationary.time < 45)
                || (self.enemy_velocity.norm() < enemy.forward_speed * 0.15
                    && stationary.time < 80))
            || (distance < grid.scale * 1.15 && stationary.bounces == 0 && stationary.time < 15)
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
            let phase = (tick / 10) % 4;
            return match phase {
                0 => (-1, -1),
                1 => (-1, 1),
                2 => (1, 1),
                _ => (1, -1),
            };
        }
        if shot {
            return (
                0,
                if angle_delta(aim, me.rotation) > 2.0 {
                    1
                } else if angle_delta(aim, me.rotation) < -2.0 {
                    -1
                } else {
                    0
                },
            );
        }
        let own_cell = grid.index(me.p);
        let waypoint = grid.waypoint(own_cell, dist);
        let move_angle = bearing_rotation(me.p, waypoint);
        let delta = angle_delta(move_angle, me.rotation);
        let turn = if delta > 3.0 {
            1
        } else if delta < -3.0 {
            -1
        } else {
            0
        };
        let close = (enemy.p - me.p).norm() < grid.scale * 2.3;
        if close && dist[own_cell] <= 2 {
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
        let throttle = if delta.abs() < 95.0 { 1 } else { 0 };
        (throttle, turn)
    }

    #[allow(clippy::too_many_arguments)]
    fn danger_move(
        &self,
        grid: &Grid,
        obs: &Observation<'_>,
        me: Pose,
        enemy: Pose,
        enemy_alive: bool,
        bullets: &[SimBullet],
        dist: &[i32],
        aim: f64,
    ) -> (i8, i8) {
        let horizon = if enemy_alive { 20 } else { 75 };
        let mut best = (0, 0);
        let mut best_score = f64::NEG_INFINITY;
        for throttle in -1..=1 {
            for turn in -1..=1 {
                let mut score = rollout(
                    grid,
                    me,
                    enemy,
                    enemy_alive,
                    obs.seat,
                    bullets,
                    throttle,
                    turn,
                    horizon,
                    dist,
                    aim,
                    None,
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
        // A constant twenty-frame command is too coarse when a dodge needs to
        // turn first and translate afterwards.  Pay for the 9x9 second stage
        // only when every one-stage candidate dies; ordinary ticks stay cheap.
        if best_score < -100_000.0 {
            for first_throttle in -1..=1 {
                for first_turn in -1..=1 {
                    for next_throttle in -1..=1 {
                        for next_turn in -1..=1 {
                            let mut score = rollout(
                                grid,
                                me,
                                enemy,
                                enemy_alive,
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
        let me_view = obs.tanks[obs.seat];
        let enemy_view = obs.tanks[1 - obs.seat];
        if self.grid.is_none() {
            self.grid = Some(Grid::new(obs));
        }
        let me = Pose::from_view(&me_view);
        let enemy = Pose::from_view(&enemy_view);
        self.update_perception(&me_view, &enemy_view);
        // Own the grid briefly so aim planning can update round-local history
        // without aliasing the immutable geometry borrow.
        let grid_owned = self.grid.take().unwrap();
        let grid = &grid_owned;
        let dist = grid.distances(grid.index(enemy.p));
        let (aim, shot_available) = if enemy_view.alive {
            self.choose_aim(grid, obs, me, enemy)
        } else {
            (me.rotation, false)
        };
        let mut bullets: Vec<SimBullet> = obs.bullets.iter().map(SimBullet::from_view).collect();
        // Counterfactual danger: an aligned, loaded enemy can create a shell
        // this tick.  It is inserted with the real one-frame muzzle delay, so
        // the controller can leave the gun line before the shell is observable.
        if enemy_view.alive
            && enemy_view.trigger_released
            && enemy_view.bullets_fired < obs.max_bullets
        {
            let threat = shot_from(
                grid,
                enemy,
                1 - obs.seat,
                enemy.rotation,
                me,
                Vec2::default(),
                35,
            );
            if threat.hit {
                let a = (enemy.rotation - 90.0) * C::DEG;
                let direction = Vec2 {
                    x: a.cos(),
                    y: a.sin(),
                };
                bullets.push(SimBullet {
                    owner: 1 - obs.seat,
                    p: Vec2 {
                        x: enemy.p.x + direction.x * grid.scale * 4.5 / 16.0,
                        y: enemy.p.y + direction.y * grid.scale * 4.5 / 16.0,
                    },
                    v: direction.scale(
                        C::BULLETSPEED / C::BULLETHITCHECKINTERVALS as f64 * grid.scale / 50.0,
                    ),
                    lifetime: C::BULLETLIFETIME,
                    bounced: false,
                    bounces: 0,
                    wait: 1,
                    alive: true,
                });
            }
        }
        let (mut throttle, mut turn) = if bullets.is_empty() && enemy_view.alive {
            self.normal_move(grid, me, enemy, &dist, aim, shot_available, obs.tick)
        } else if bullets.is_empty() {
            (0, 0)
        } else {
            self.danger_move(grid, obs, me, enemy, enemy_view.alive, &bullets, &dist, aim)
        };

        // In a quiet firing window, rotate exactly onto the selected ray.  If
        // danger control had to override the aim, its survival score wins.
        if enemy_view.alive && bullets.is_empty() && shot_available {
            let delta = angle_delta(aim, me.rotation);
            turn = if delta > 2.0 {
                1
            } else if delta < -2.0 {
                -1
            } else {
                0
            };
            throttle = 0;
        }
        let (after, _) = drive(grid, me, throttle, turn);
        let fire = enemy_view.alive && self.fire_decision(grid, obs, &me_view, after, enemy);
        self.last_fire = fire;
        self.last_move = (throttle, turn);
        self.grid = Some(grid_owned);
        Action::new(throttle, turn, fire)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{tournament, BulletView, ResultKind, Score};
    use kf_engine::duel::apply_duel_action;
    use kf_engine::game::{Event, Game};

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
    fn tank_motion_matches_engine_for_all_controls() {
        let game = Game::with_ai(777, 2, &[]);
        let tanks = Vec::new();
        let bullets = Vec::new();
        let obs = Observation {
            tick: 0,
            seat: 0,
            map_width: game.maze.w,
            map_height: game.maze.h,
            scale: game.scale,
            wall_half_t: game.wall_half_t,
            walls: &game.walls,
            tanks: &tanks,
            bullets: &bullets,
            max_bullets: game.settings_max_bullets,
        };
        let grid = Grid::new(&obs);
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
        };
        for throttle in -1..=1 {
            for turn in -1..=1 {
                let (predicted, _) = drive(&grid, start, throttle, turn);
                let mut expected = game.clone();
                apply_duel_action(&mut expected, 0, Action::new(throttle, turn, false).0);
                expected.step();
                let actual = &expected.tanks[0];
                assert!(
                    (predicted.p.x - actual.x).abs() < 1e-7,
                    "x mismatch for {throttle},{turn}"
                );
                assert!(
                    (predicted.p.y - actual.y).abs() < 1e-7,
                    "y mismatch for {throttle},{turn}"
                );
                assert!(
                    angle_delta(predicted.rotation, actual.rotation).abs() < 1e-7,
                    "rotation mismatch for {throttle},{turn}"
                );
            }
        }
    }

    #[test]
    fn ballistic_model_hits_and_detects_ricochet_suicide() {
        let walls = vec![
            [0.0, 0.0, 50.0, 0.0],
            [0.0, 50.0, 50.0, 50.0],
            [0.0, 0.0, 0.0, 50.0],
            [50.0, 0.0, 50.0, 50.0],
        ];
        let tanks = Vec::new();
        let bullets = Vec::new();
        let obs = Observation {
            tick: 0,
            seat: 0,
            map_width: 1,
            map_height: 1,
            scale: 50.0,
            wall_half_t: 3.0,
            walls: &walls,
            tanks: &tanks,
            bullets: &bullets,
            max_bullets: 5,
        };
        let grid = Grid::new(&obs);
        let pose = |x, y| Pose {
            p: Vec2 { x, y },
            rotation: 90.0,
            forward_speed: 4.0,
            backup_speed: 2.5,
            turn_speed: 10.0,
            display_scale: 0.275,
        };
        let direct = shot_from(
            &grid,
            pose(10.0, 25.0),
            0,
            90.0,
            pose(40.0, 25.0),
            Vec2::default(),
            40,
        );
        assert!(direct.hit && !direct.suicide);
        let returning = shot_from(
            &grid,
            pose(25.0, 25.0),
            0,
            90.0,
            pose(100.0, 100.0),
            Vec2::default(),
            60,
        );
        assert!(
            returning.suicide,
            "a returned shell must not be treated as harmless"
        );
        assert!(returning.bounces > 0);
    }

    #[test]
    fn spawn_cells_are_connected_in_rebuilt_graph() {
        let game = Game::with_ai(778, 2, &[]);
        let tanks = Vec::new();
        let bullets = Vec::new();
        let obs = Observation {
            tick: 0,
            seat: 0,
            map_width: game.maze.w,
            map_height: game.maze.h,
            scale: game.scale,
            wall_half_t: game.wall_half_t,
            walls: &game.walls,
            tanks: &tanks,
            bullets: &bullets,
            max_bullets: game.settings_max_bullets,
        };
        let grid = Grid::new(&obs);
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

    #[test]
    fn defeats_idle_from_both_seats() {
        let score = tournament(
            2,
            9100,
            || Box::new(Kimi::new()),
            || Box::new(crate::bots::Idle),
        );
        assert!(
            score.a_wins > 0,
            "bot must create and finish attacks: {score:?}"
        );
        assert_eq!(
            score.b_wins, 0,
            "idle opponent cannot threaten us: {score:?}"
        );
    }

    #[test]
    fn mirrored_idle_matches_have_no_kimi_losses() {
        let score: Score = tournament(
            3,
            12345,
            || Box::new(crate::bots::Idle),
            || Box::new(Kimi::new()),
        );
        assert_eq!(score.a_wins, 0);
        assert!(score.b_wins > 0);
    }

    /// Run against the engine's built-in opponent without sharing its code or
    /// controller state.  This is deliberately a development scorecard, not a
    /// registration or physics change.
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
            self_hit |= events.iter().any(
                |e| matches!(e, Event::Hit { owner, victim } if *owner == seat && *victim == seat),
            );
            if let Some(winner) = events.iter().find_map(|e| match e {
                Event::RoundEnd(winner) => Some(*winner),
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
        let mut wins = 0;
        let mut losses = 0;
        let mut draws = 0;
        let mut trades = 0;
        let mut self_hits = 0;
        for i in 0..games {
            let round = play_laika(start + i / 2, i as usize % 2);
            println!(
                "seed={} seat={} result={:?} frames={} shots={} opponent_shots={} double_death={} self_hit={}",
                start + i / 2, i as usize % 2, round.result, round.frames, round.shots,
                round.opponent_shots, round.double_death, round.self_hit,
            );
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
            let enemy = &obs.tanks[1 - obs.seat];
            let target = bearing_rotation(
                Vec2 { x: me.x, y: me.y },
                Vec2 {
                    x: enemy.x,
                    y: enemy.y,
                },
            );
            let delta = angle_delta(target, me.rotation);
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

    #[test]
    #[ignore = "development scorecard; run explicitly in release mode"]
    fn rusher_scorecard() {
        let games = std::env::var("KIMI_EVAL_GAMES")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(40);
        let start = std::env::var("KIMI_EVAL_START")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(40_000);
        let score = tournament(
            games.div_ceil(2),
            start,
            || Box::new(Kimi::new()),
            || Box::new(Rusher),
        );
        println!(
            "Kimi vs direct rusher: {score:?}, games={}",
            (games.div_ceil(2)) * 2
        );
        assert_eq!(score.b_wins, 0, "a direct rusher should not win a game");
    }

    #[test]
    #[ignore = "development scorecard; run explicitly in release mode"]
    fn mirror_scorecard() {
        let games = std::env::var("KIMI_EVAL_GAMES")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(40);
        let start = std::env::var("KIMI_EVAL_START")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(50_000);
        let score = tournament(
            games.div_ceil(2),
            start,
            || Box::new(Kimi::new()),
            || Box::new(Kimi::new()),
        );
        println!("Kimi mirror: {score:?}, games={}", (games.div_ceil(2)) * 2);
    }
}
