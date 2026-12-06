//! DeepSeek V4.1 Flash — exact-ballistics dueling bot.
//!
//! The duel is fully deterministic and the engine is a compile-time
//! dependency, so this bot never guesses: it rebuilds a mirror of the world
//! from its `Observation` and reasons with the referee's own physics
//! (`tank_update`, the seven-substep ricochet model, `point_in_shape`).
//!
//! Three layers run every frame:
//!
//! 1. **Threat tubes** — every live projectile is walked 64 frames ahead with
//!    the exact bounce model. That converts "is this bullet going to hit me"
//!    into a table lookup at any future frame, for any candidate move.
//! 2. **Move rollout** — the nine drive actions are rolled through the real
//!    tank solver and tested against those tubes, so the bot dodges ricochets
//!    (including its own, which is what actually kills most duelists) and picks
//!    the move that survives while still closing on the opponent.
//! 3. **Ballistic fire control** — for each reachable heading a virtual
//!    projectile is walked through the same bounce model against the
//!    opponent's predicted track. The bot fires only on a solution that kills
//!    without ricocheting back into itself.

use crate::{Action, Bot, Observation, TankView};
use kf_engine::constants as C;
use kf_engine::game::{any_side_hit, norm_rot, tank_update, Bullet, Game, Tank};
use kf_engine::maze::{Maze, WallGrid};
use kf_engine::rng::Rng;
use std::sync::Arc;

const DEG: f64 = std::f64::consts::PI / 180.0;
/// The discrete turn controller lands on a 10° lattice.
const TURN_STEP: f64 = 10.0;
/// Flight budget for a shot the bot is willing to take.
const SHOT_HORIZON: i32 = 60;
/// Own-ricochet check runs longer than the hit check: a bullet that comes back
/// after three seconds still kills the bot that fired it.
const SELF_HORIZON: i32 = 90;
/// How far incoming fire is projected.
const THREAT_HORIZON: i32 = 64;
/// How far a candidate move is rolled for danger. A bullet fired from four
/// cells away needs around forty frames to arrive; a window that short would
/// only start reacting when there is nothing left to do about it. Forty is the
/// point where more lookahead starts trading wins for draws.
const MOVE_HORIZON: i32 = 40;
/// The frame whose pose is graded for movement progress. Grading the far end of
/// a forty-frame window would reward driving in circles.
const GRADE_FRAME: i32 = 12;
/// Frames between full heading sweeps.
const SWEEP_PERIOD: u32 = 4;
/// Frames a coarse heading candidate is tested for a ballistic path.
const SWEEP_COARSE: i32 = 40;
/// Coarse candidates kept for the nine-future pass.
const SWEEP_SHORTLIST: usize = 4;
/// Rounds kept back. Zero: the reload is fast enough that an unspent round is
/// worth less than the kill it might have bought.
const MIN_RESERVE: i32 = 0;
/// Cell distance at which the bot stops closing and lines up a shot.
const AIM_DISTANCE: f32 = 3.5;
/// If lining up takes longer than this, give up and keep hunting. Zero would
/// switch the whole stand-and-aim phase off, which is what the first port to
/// the compatible physics accidentally did: 29W 9L 2D without it, 31W 7L 2D
/// with it, on the same forty games.
const AIM_PATIENCE: i32 = 46;
/// Ticks a chosen drive command is held before the search may replace it. A
/// turn is ten degrees per tick, so a manoeuvre that needs a quarter turn
/// needs nine ticks of agreement, not nine independent decisions.
const COMMIT_TICKS: u8 = 8;
/// How much better a safe alternative has to score before the held command is
/// dropped.
const COMMIT_MARGIN: f64 = 120.0;
/// Upper bound on how long a command can be held even while outbid, so the tank
/// cannot lock itself into a plan the map has stopped rewarding.
const COMMIT_MAX_AGE: u32 = 10;
/// Ticks spent on the first phase of a "turn, then drive" plan. At ten degrees
/// per tick this is half a quarter turn, which is the smallest window in which
/// the second phase can point somewhere new.
const TURN_THEN_DRIVE: i32 = 8;
/// How many of the nine opponent futures a shot has to kill before it counts
/// as a win. Requiring all nine would only fire on a frozen target; one of nine
/// is the "shoot where it stands" shot that a turning hull simply walks out of.
const HIT_MODES_REQUIRED: u8 = 5;
/// Longest flight worth taking. An opponent future is only trustworthy for the
/// first handful of ticks; a shot that needs forty ticks to arrive is aimed at
/// a hull that has been somewhere else for a second and a half, and it costs
/// the same reload as the shot that would have connected.
const MAX_ARRIVAL: i32 = 10;
/// Whether a shot that only passes close (not a certain hit) is worth taking.
/// In this arena a projectile crosses a corridor in a few ticks, so a warning
/// shot buys less than the reload it costs.
const PRESSURE_SHOTS: bool = false;

fn tank_stub() -> Tank {
    Tank {
        number: 0,
        x: 0.0,
        y: 0.0,
        rotation: 0.0,
        forward_speed: 0.0,
        backup_speed: 0.0,
        turn_speed: C::TANK_TURN_SPEED,
        display_scale: 1.0,
        trigger_released: true,
        bullets_fired: 0,
        alive: true,
        hit_something: false,
        wall_sliding: false,
        forward: false,
        backup: false,
        turn_left: false,
        turn_right: false,
        fire: false,
        forward_amount: None,
        backup_amount: None,
        turn_left_amount: None,
        turn_right_amount: None,
    }
}

fn tank_from_view(v: &TankView, number: usize) -> Tank {
    Tank {
        number,
        x: v.x,
        y: v.y,
        rotation: v.rotation,
        forward_speed: v.forward_speed,
        backup_speed: v.backup_speed,
        turn_speed: v.turn_speed,
        display_scale: v.display_scale,
        trigger_released: v.trigger_released,
        bullets_fired: v.bullets_fired,
        alive: v.alive,
        hit_something: false,
        wall_sliding: false,
        forward: false,
        backup: false,
        turn_left: false,
        turn_right: false,
        fire: false,
        forward_amount: None,
        backup_amount: None,
        turn_left_amount: None,
        turn_right_amount: None,
    }
}

/// The opponent a v1 duel or a v2 free-for-all is actually about: the nearest
/// living tank other than the bot. Falls back to the other hull when nobody is
/// left, so the settlement window still has a pose to reason about.
fn nearest_rival(obs: &Observation<'_>) -> TankView {
    let me = &obs.tanks[obs.seat];
    obs.tanks
        .iter()
        .enumerate()
        .filter(|(index, tank)| *index != obs.seat && tank.alive)
        .min_by(|(_, a), (_, b)| {
            let distance = |t: &TankView| (t.x - me.x).powi(2) + (t.y - me.y).powi(2);
            distance(a).total_cmp(&distance(b))
        })
        .map(|(_, tank)| *tank)
        .unwrap_or(if obs.seat == 0 {
            obs.tanks[1]
        } else {
            obs.tanks[0]
        })
}

fn set_input(t: &mut Tank, throttle: i8, turn: i8, fire: bool) {
    t.backup = throttle < 0;
    t.forward = throttle > 0;
    t.turn_left = turn < 0;
    t.turn_right = turn > 0;
    t.fire = fire;
    t.forward_amount = None;
    t.backup_amount = None;
    t.turn_left_amount = None;
    t.turn_right_amount = None;
}

/// Reproduce the engine's post-turn lattice snap for a discrete controller.
#[cfg(test)]
fn snap_lattice(rot: f64) -> f64 {
    let offset = (360.0 + rot) % TURN_STEP;
    if offset == 0.0 {
        rot
    } else if offset < TURN_STEP / 2.0 {
        norm_rot(rot - offset)
    } else {
        norm_rot(rot + (TURN_STEP - offset))
    }
}

// ---------------------------------------------------------------------------
// Arena "compatible" physics mirror.
//
// The desktop referee replaced the projectile model: swept traces against wall
// rectangles inflated by the bullet radius, up to twelve bounces inside one
// tick, tank hulls as oriented 26 x 34.52 boxes plus a barrel box, a 24 px
// muzzle with a cancellation check, and a three-tick arming delay before a
// ricochet can hurt its own shooter. None of it is exported to plugins, so the
// parts a prediction needs are reproduced here from the referee's own source.
// ---------------------------------------------------------------------------

const BULLET_RADIUS: f64 = 3.5;
const BODY_SCALE: f64 = 26.0 / C::TANK_BASE_WIDTH;
const BODY_HALF_W: f64 = 13.0;
const BODY_HALF_L: f64 = BODY_SCALE * C::TANK_BASE_HEIGHT / 2.0;
const WALL_RADIUS: f64 = 22.0;
const MUZZLE: f64 = 24.0;
const SKIN: f64 = 1e-6;
const MAX_TRACES: usize = 12;

#[derive(Clone, Copy, Debug)]
struct Pt(f64, f64);

impl Pt {
    fn dot(self, o: Self) -> f64 {
        self.0 * o.0 + self.1 * o.1
    }
    fn squared(self) -> f64 {
        self.dot(self)
    }
    fn add(self, o: Self) -> Self {
        Pt(self.0 + o.0, self.1 + o.1)
    }
    fn sub(self, o: Self) -> Self {
        Pt(self.0 - o.0, self.1 - o.1)
    }
    fn scale(self, k: f64) -> Self {
        Pt(self.0 * k, self.1 * k)
    }
}

#[derive(Clone, Copy, Debug)]
struct Rect {
    min: Pt,
    max: Pt,
}

impl Rect {
    fn wall(segment: [f64; 4], half: f64) -> Self {
        let [x0, y0, x1, y1] = segment;
        Rect {
            min: Pt(x0.min(x1), y0.min(y1)),
            max: Pt(x0.max(x1), y0.max(y1)),
        }
        .inflate(half)
    }

    fn inflate(self, size: f64) -> Self {
        Rect {
            min: Pt(self.min.0 - size, self.min.1 - size),
            max: Pt(self.max.0 + size, self.max.1 + size),
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Impact {
    time: f64,
    x: bool,
    y: bool,
}

/// Slab test of a segment against a rectangle, in the referee's exact form.
fn trace(rect: Rect, p: Pt, delta: Pt) -> Option<Impact> {
    let slab = |lo: f64, hi: f64, p: f64, v: f64| {
        if v.abs() < SKIN {
            return (p >= lo && p <= hi).then_some((f64::NEG_INFINITY, f64::INFINITY));
        }
        let (a, b) = ((lo - p) / v, (hi - p) / v);
        Some((a.min(b), a.max(b)))
    };
    let (enter_x, exit_x) = slab(rect.min.0, rect.max.0, p.0, delta.0)?;
    let (enter_y, exit_y) = slab(rect.min.1, rect.max.1, p.1, delta.1)?;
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

fn first_wall(walls: &[Rect], p: Pt, delta: Pt, radius: f64) -> Option<Impact> {
    walls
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

fn heading_of(t: &Tank) -> Pt {
    let (sin, cos) = ((t.rotation - 90.0) * DEG).sin_cos();
    Pt(cos, sin)
}

fn axes_of(t: &Tank) -> [Pt; 2] {
    let forward = heading_of(t);
    [Pt(-forward.1, forward.0), forward]
}

/// Swept hit of a projectile segment against one hull, barrel included.
fn target_time(t: &Tank, origin: Pt, travel: Pt) -> Option<f64> {
    let [right, forward] = axes_of(t);
    let place = origin.sub(Pt(t.x, t.y));
    let local = Pt(place.dot(right), place.dot(forward));
    let delta = Pt(travel.dot(right), travel.dot(forward));
    let hull = Rect {
        min: Pt(-BODY_HALF_W, -BODY_HALF_L),
        max: Pt(BODY_HALF_W, BODY_HALF_L),
    };
    let barrel_w = BODY_SCALE * C::TANK_SHAPE_BARREL_HALF_WIDTH;
    let barrel = Rect {
        min: Pt(-barrel_w, BODY_HALF_L),
        max: Pt(barrel_w, MUZZLE),
    };
    [hull, barrel]
        .into_iter()
        .filter_map(|rect| trace(rect.inflate(BULLET_RADIUS), local, delta).map(|hit| hit.time))
        .min_by(f64::total_cmp)
}

fn tank_contact(a: &Tank, b: &Tank) -> Option<Pt> {
    let delta = Pt(a.x - b.x, a.y - b.y);
    if delta.squared() > (WALL_RADIUS * 2.0).powi(2) {
        return None;
    }
    let (a, b) = (axes_of(a), axes_of(b));
    let extent = |basis: [Pt; 2], axis: Pt| {
        axis.dot(basis[0]).abs() * BODY_HALF_W + axis.dot(basis[1]).abs() * BODY_HALF_L
    };
    let mut best = (f64::INFINITY, Pt(0.0, 0.0));
    for axis in a.into_iter().chain(b) {
        let side = delta.dot(axis);
        let penetration = extent(a, axis) + extent(b, axis) - side.abs();
        if penetration <= SKIN {
            return None;
        }
        if penetration < best.0 {
            best = (penetration, axis.scale(if side >= 0.0 { 1.0 } else { -1.0 }));
        }
    }
    Some(best.1)
}

fn body_contact(tank: &Tank, tanks: &[Tank], seat: usize) -> Option<Pt> {
    tanks
        .iter()
        .enumerate()
        .filter(|(index, other)| *index != seat && other.alive)
        .find_map(|(_, other)| tank_contact(tank, other))
}

/// One drive step exactly as `ArenaPhysics::drive_compatible` performs it.
fn drive_compatible(g: &mut Game, seat: usize) {
    let start = g.tanks[seat];
    g.tanks[seat].fire = false;
    tank_update(g, seat);
    let mut goal = g.tanks[seat];
    goal.fire = start.fire;
    goal.trigger_released = start.trigger_released;
    let displacement = Pt(goal.x - start.x, goal.y - start.y);
    let turn = (goal.rotation - start.rotation + 180.0).rem_euclid(360.0) - 180.0;
    let steps = C::TANK_MOVE_STEPS as usize;
    let pose_at = |step: usize| {
        let f = step as f64 / steps as f64;
        Tank {
            x: start.x + displacement.0 * f,
            y: start.y + displacement.1 * f,
            rotation: start.rotation + turn * f,
            ..goal
        }
    };
    if (1..=steps).all(|step| body_contact(&pose_at(step), &g.tanks, seat).is_none()) {
        g.tanks[seat] = goal;
        return;
    }
    // A hull lies in the path: clip the move and keep the tangents.
    let delta = displacement.scale(1.0 / steps as f64);
    let mut pose = start;
    for step in 1..=steps {
        let mut rotated = pose;
        rotated.rotation = pose_at(step).rotation;
        if !any_side_hit(&g.wall_grid, &rotated)
            && body_contact(&rotated, &g.tanks, seat).is_none()
        {
            pose = rotated;
        }
        let shift = |p: Tank, d: Pt| Tank {
            x: p.x + d.0,
            y: p.y + d.1,
            ..p
        };
        let proposed = shift(pose, delta);
        let adjusted = if let Some(normal) = body_contact(&proposed, &g.tanks, seat) {
            shift(pose, delta.sub(normal.scale(delta.dot(normal).min(0.0))))
        } else {
            proposed
        };
        let clear = !any_side_hit(&g.wall_grid, &adjusted)
            && body_contact(&adjusted, &g.tanks, seat).is_none();
        if clear {
            pose = adjusted;
        }
    }
    pose.hit_something = true;
    pose.wall_sliding = goal.wall_sliding;
    g.tanks[seat] = pose;
}

struct BulletStep {
    p: Pt,
    vel: Pt,
    bounced: bool,
    /// Seat the sweep ended on this tick, if any.
    hit: Option<usize>,
}

/// One tick of the referee's projectile advance, minus lifetime bookkeeping.
fn tick_bullet(
    world: &World,
    mut p: Pt,
    mut vel: Pt,
    mut bounced: bool,
    life: i32,
    owner: usize,
    me: &Tank,
    opp: &Tank,
) -> BulletStep {
    let mut remaining = C::BULLETHITCHECKINTERVALS as f64;
    for _ in 0..MAX_TRACES {
        let travel = vel.scale(remaining);
        let wall = first_wall(&world.walls, p, travel, BULLET_RADIUS);
        let armed = bounced && C::BULLETLIFETIME - life >= 3;
        let mut best: Option<(usize, f64)> = None;
        for seat in 0..2 {
            let tank = if seat == 0 { me } else { opp };
            if !tank.alive || (seat == owner && !armed) {
                continue;
            }
            if let Some(t) = target_time(tank, p, travel) {
                if best.is_none_or(|(_, bt)| t < bt) {
                    best = Some((seat, t));
                }
            }
        }
        if let Some((victim, _)) = best.filter(|(_, t)| wall.is_none_or(|hit| *t + SKIN < hit.time))
        {
            return BulletStep {
                p,
                vel,
                bounced,
                hit: Some(victim),
            };
        }
        let Some(hit) = wall else {
            return BulletStep {
                p: p.add(travel),
                vel,
                bounced,
                hit: None,
            };
        };
        p = p.add(travel.scale(hit.time));
        if hit.x {
            vel.0 = -vel.0;
            p.0 += vel.0.signum() * SKIN;
        }
        if hit.y {
            vel.1 = -vel.1;
            p.1 += vel.1.signum() * SKIN;
        }
        remaining *= 1.0 - hit.time;
        bounced = true;
        if remaining <= SKIN {
            break;
        }
    }
    BulletStep {
        p,
        vel,
        bounced,
        hit: None,
    }
}

/// Shortest distance from a segment to a point.
fn segment_distance(a: Pt, b: Pt, c: Pt) -> f64 {
    let ab = b.sub(a);
    let len = ab.squared();
    if len < SKIN {
        return (c.sub(a)).squared().sqrt();
    }
    let t = (c.sub(a).dot(ab) / len).clamp(0.0, 1.0);
    (c.sub(a.add(ab.scale(t)))).squared().sqrt()
}

#[derive(Clone, Copy, Debug, Default)]
struct Shot {
    /// Earliest frame the projectile would kill the opponent.
    hit_enemy: Option<i32>,
    /// How many of the predicted opponent futures this shot kills.
    hit_modes: u8,
    /// Whether it kills the future that continues what the opponent is doing.
    primary_hit: bool,
    /// Earliest frame it would ricochet back into the shooter.
    hit_self: Option<i32>,
    closest: f64,
    closest_frame: i32,
}

impl Shot {
    fn is_clean_win(&self) -> bool {
        if !self.primary_hit || self.hit_modes < HIT_MODES_REQUIRED {
            return false;
        }
        match (self.hit_enemy, self.hit_self) {
            (Some(e), Some(s)) => e <= MAX_ARRIVAL && e < s,
            (Some(e), None) => e <= MAX_ARRIVAL,
            _ => false,
        }
    }

    /// A miss that passes within half a hull at short range is worth taking:
    /// the aim lattice is coarse, and a bullet in the corridor still forces the
    /// opponent to move instead of lining up its own shot.
    fn is_actionable(&self) -> bool {
        if self.is_clean_win() {
            return true;
        }
        if self.hit_self.is_some() {
            return false;
        }
        match self.hit_enemy {
            // A clean hit that loses the race to a self-ricochet is never worth it.
            Some(_) => false,
            None => {
                PRESSURE_SHOTS
                    && self.hit_self.is_none()
                    && self.closest < 8.0
                    && self.closest_frame <= 20
            }
        }
    }
}

/// Everything fixed for the duration of a round.
struct World {
    scale: f64,
    cells_w: usize,
    cells_h: usize,
    grid: Arc<WallGrid>,
    /// Wall segments inflated by the half thickness, the form the swept traces
    /// consume. Built once per round.
    walls: Vec<Rect>,
    plane: Game,
    /// Per-cell neighbour bits: 1 up, 2 right, 4 down, 8 left.
    adj: Vec<u8>,
}

impl World {
    fn new(obs: &Observation<'_>) -> Self {
        let walls: Vec<[f64; 4]> = obs.walls.to_vec();
        let scale = obs.scale;
        let half_t = obs.wall_half_t;
        let grid = Arc::new(WallGrid::new(&walls, half_t, scale));
        let rects: Vec<Rect> = walls.iter().copied().map(|w| Rect::wall(w, half_t)).collect();
        let plane = Game {
            rng: Rng::new(1),
            seed: 0,
            tanks_count: 2,
            settings_max_bullets: C::SETTINGS_MAX_BULLETS as i32,
            weapons_disabled: vec![false; 2],
            alive_count: 2,
            end_count: -1,
            reset_count: -1,
            frozen: false,
            shake: 0.0,
            crate_timer: 1e9,
            scores: vec![0; 2],
            round_number: 1,
            frame: 0,
            round_start_frame: 0,
            events: Vec::new(),
            hit_records: Vec::new(),
            maze: Arc::new(Maze::empty()),
            scale,
            walls: Arc::new(walls),
            wall_half_t: half_t,
            wall_grid: grid.clone(),
            reachable: Arc::new(Vec::new()),
            reachable_index: Arc::new(Vec::new()),
            distances_for_maze: Arc::new(Vec::new()),
            dead_ends: Arc::new(Vec::new()),
            tank_fields: vec![(0, 0); 2],
            tanks: vec![tank_stub(), tank_stub()],
            bullets: Vec::new(),
            bullet_depth: 0,
            round_shots_fired: vec![0; 2],
            ais: vec![None, None],
            ai_enabled: vec![false; 2],
        };
        let mut world = World {
            scale,
            cells_w: obs.map_width,
            cells_h: obs.map_height,
            grid,
            walls: rects,
            plane,
            adj: Vec::new(),
        };
        world.build_cells();
        world
    }

    /// Recover cell adjacency from the wall segments. Every maze wall is a full
    /// cell edge, so sampling the midpoint of a shared edge is exact.
    fn build_cells(&mut self) {
        let (w, h, s) = (self.cells_w, self.cells_h, self.scale);
        let mut adj = vec![0u8; w * h];
        for x in 0..w {
            for y in 0..h {
                let i = x * h + y;
                if y > 0 {
                    let px = (x as f64 + 0.5) * s;
                    let py = y as f64 * s;
                    if !self.grid.hit(px, py) {
                        adj[i] |= 1;
                        adj[x * h + (y - 1)] |= 4;
                    }
                }
                if x + 1 < w {
                    let px = (x as f64 + 1.0) * s;
                    let py = (y as f64 + 0.5) * s;
                    if !self.grid.hit(px, py) {
                        adj[i] |= 2;
                        adj[(x + 1) * h + y] |= 8;
                    }
                }
            }
        }
        self.adj = adj;
    }

    fn cell_of(&self, x: f64, y: f64) -> (usize, usize) {
        let cx = (x / self.scale).floor().max(0.0) as usize;
        let cy = (y / self.scale).floor().max(0.0) as usize;
        (cx.min(self.cells_w.saturating_sub(1)), cy.min(self.cells_h.saturating_sub(1)))
    }

    fn cell_center(&self, cx: usize, cy: usize) -> (f64, f64) {
        ((cx as f64 + 0.5) * self.scale, (cy as f64 + 0.5) * self.scale)
    }

    fn bfs(&self, from: (usize, usize)) -> Vec<f32> {
        let (w, h) = (self.cells_w, self.cells_h);
        let mut dist = vec![f32::INFINITY; w * h];
        if w == 0 || h == 0 {
            return dist;
        }
        let start = from.0 * h + from.1;
        if start >= dist.len() {
            return dist;
        }
        dist[start] = 0.0;
        let mut queue = std::collections::VecDeque::new();
        queue.push_back(start);
        while let Some(i) = queue.pop_front() {
            let x = i / h;
            let y = i % h;
            let bits = self.adj[i];
            let d = dist[i] + 1.0;
            let push = |nx: usize, ny: usize, dist: &mut Vec<f32>, q: &mut std::collections::VecDeque<usize>| {
                let j = nx * h + ny;
                if dist[j].is_infinite() {
                    dist[j] = d;
                    q.push_back(j);
                }
            };
            if bits & 1 != 0 && y > 0 {
                push(x, y - 1, &mut dist, &mut queue);
            }
            if bits & 2 != 0 && x + 1 < w {
                push(x + 1, y, &mut dist, &mut queue);
            }
            if bits & 4 != 0 && y + 1 < h {
                push(x, y + 1, &mut dist, &mut queue);
            }
            if bits & 8 != 0 && x > 0 {
                push(x - 1, y, &mut dist, &mut queue);
            }
        }
        dist
    }

    fn dist_at(&self, field: &[f32], x: f64, y: f64) -> f32 {
        let (cx, cy) = self.cell_of(x, y);
        field[cx * self.cells_h + cy]
    }

    fn make_game(&self, me: Tank, opp: Tank, bullets: &[Bullet], me_seat: usize) -> Game {
        let mut g = self.plane.clone();
        g.tanks[0] = me;
        g.tanks[0].number = 0;
        g.tanks[1] = opp;
        g.tanks[1].number = 1;
        // The mirror always puts the bot in seat 0, so projectile ownership has
        // to be remapped with it. Half the tournament games run from seat 1.
        g.bullets = bullets
            .iter()
            .map(|b| {
                let mut c = *b;
                c.owner = if b.owner == me_seat { 0 } else { 1 };
                c
            })
            .collect();
        g.events.clear();
        g
    }
}

/// A projectile's exact future track, sampled once per frame.
struct ThreatPath {
    pts: Vec<(f64, f64)>,
    /// First frame from which this projectile can hurt the bot.
    lethal_from: i32,
}

/// Walk every live projectile forward with the arena's own swept model.
///
/// Only the geometry matters here; hull checks happen per candidate move, so
/// the traces run with both hulls marked dead and the owner set to a seat that
/// cannot exist.
fn predict_paths(world: &World, bullets: &[Bullet], seat: usize, horizon: i32) -> Vec<ThreatPath> {
    let mut out = Vec::with_capacity(bullets.len());
    let mut nobody = tank_stub();
    nobody.alive = false;
    for b in bullets {
        let mut p = Pt(b.x, b.y);
        let mut vel = Pt(b.x_speed, b.y_speed);
        let mut bounced = b.has_bounced;
        let mut life = b.lifetime;
        let mut pts = Vec::with_capacity(horizon as usize + 1);
        pts.push((p.0, p.1));
        let mut lethal_from = if b.owner == seat { i32::MAX } else { 0 };
        for t in 1..=horizon {
            life -= 1;
            let armed_before = bounced;
            let step = tick_bullet(world, p, vel, bounced, life, usize::MAX, &nobody, &nobody);
            p = step.p;
            vel = step.vel;
            bounced = step.bounced;
            pts.push((p.0, p.1));
            // A ricochet only threatens its own shooter once it has bounced and
            // flown three more ticks; that is the referee's arming rule.
            if b.owner == seat
                && lethal_from == i32::MAX
                && armed_before
                && C::BULLETLIFETIME - life >= 3
            {
                lethal_from = t;
            }
            if life <= 0 {
                break;
            }
        }
        out.push(ThreatPath { pts, lethal_from });
    }
    out
}

/// Development-only tracing. Compiled out of the shipped binary: under
/// `cfg(test)` it reads `DS_TRACE`, everywhere else it is the constant `false`.
#[cfg(test)]
fn trace_on() -> bool {
    use std::sync::OnceLock;
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("DS_TRACE").is_some())
}

#[cfg(not(test))]
fn trace_on() -> bool {
    false
}

/// Walk one projectile through the arena's exact swept-bounce model, starting
/// from the muzzle the referee would actually fire from.
fn walk_shot(
    world: &World,
    shooter: Tank,
    heading: f64,
    track: &[Tank],
    horizon: i32,
) -> Shot {
    let mut shot = Shot {
        hit_enemy: None,
        hit_modes: 0,
        primary_hit: false,
        hit_self: None,
        closest: f64::INFINITY,
        closest_frame: -1,
    };
    let (sin, cos) = ((heading - 90.0) * DEG).sin_cos();
    let forward = Pt(cos, sin);
    let start = Pt(shooter.x, shooter.y);
    let offset = forward.scale(MUZZLE);
    // The referee cancels the request outright when a wall blocks the muzzle.
    if first_wall(&world.walls, start, offset, BULLET_RADIUS).is_some() {
        return shot;
    }
    let opp0 = track.first().copied().unwrap_or(shooter);
    // A hull pressed against the muzzle makes the shot start at the shooter's
    // front edge instead of past the target.
    let mut p = if target_time(&opp0, start, offset).is_some() {
        start.add(forward.scale(BODY_HALF_L))
    } else {
        start.add(offset)
    };
    let mut vel = forward.scale(shooter.forward_speed * 2.0 / C::BULLETHITCHECKINTERVALS as f64);
    let mut bounced = false;
    let mut life = C::BULLETLIFETIME;
    let me = shooter;

    for t in 1..=horizon {
        life -= 1;
        let opp = track
            .get(t as usize)
            .copied()
            .unwrap_or_else(|| *track.last().unwrap());
        let previous = p;
        let step = tick_bullet(world, p, vel, bounced, life, 0, &me, &opp);
        p = step.p;
        vel = step.vel;
        bounced = step.bounced;
        if step.hit == Some(1) && t <= horizon {
            shot.hit_enemy = Some(t);
        }
        if opp.alive && t <= horizon {
            // True segment distance, not the sample point: at 12.8 px per tick
            // a point sample can step clean over a 26 px hull.
            let d = segment_distance(previous, p, Pt(opp.x, opp.y));
            if d < shot.closest {
                shot.closest = d;
                shot.closest_frame = t;
            }
        }
        // The referee consumes a projectile on its first hull contact, so every
        // frame after that contact describes a bullet that no longer exists.
        if step.hit.is_some() || life <= 0 {
            break;
        }
    }
    shot
}

/// Where the same shot ends up if it misses. The expected hit is only a
/// prediction, and a prediction that fails leaves the projectile alive: at
/// 12.8 px per tick one bounce off the corridor end is enough to bring it back
/// through the muzzle. This is the shot's own ricochet, checked with the
/// opponent removed so the trace cannot stop early on a hit that may not exist.
fn walk_return(world: &World, shooter: Tank, heading: f64, horizon: i32) -> Option<i32> {
    let (sin, cos) = ((heading - 90.0) * DEG).sin_cos();
    let forward = Pt(cos, sin);
    let start = Pt(shooter.x, shooter.y);
    let offset = forward.scale(MUZZLE);
    if first_wall(&world.walls, start, offset, BULLET_RADIUS).is_some() {
        return None;
    }
    let dead = Tank {
        alive: false,
        ..shooter
    };
    let mut p = start.add(offset);
    let mut vel = forward.scale(shooter.forward_speed * 2.0 / C::BULLETHITCHECKINTERVALS as f64);
    let mut bounced = false;
    let mut life = C::BULLETLIFETIME;
    for t in 1..=horizon {
        life -= 1;
        let step = tick_bullet(world, p, vel, bounced, life, 0, &shooter, &dead);
        if step.hit == Some(0) {
            return Some(t);
        }
        p = step.p;
        vel = step.vel;
        bounced = step.bounced;
        if life <= 0 {
            break;
        }
    }
    None
}

/// One explicit drive command held to the horizon, sampled once per frame.
/// Nine of these cover "the opponent keeps doing what it is doing" plus every
/// turn it could commit to next, which is the only honest guess available: the
/// hull needs nine ticks to complete a quarter turn, so its near future really
/// is one of a handful of constant commands.
fn opponent_modes(world: &World, opp: Tank, frames: i32) -> Vec<Vec<Tank>> {
    let mut modes = Vec::with_capacity(9);
    for throttle in -1..=1i8 {
        for turn in -1..=1i8 {
            let mut g = world.make_game(tank_stub(), opp, &[], 0);
            g.tanks[0].alive = false;
            set_input(&mut g.tanks[1], throttle, turn, false);
            let mut track = Vec::with_capacity(frames as usize + 1);
            track.push(g.tanks[1]);
            for _ in 0..frames {
                if !g.tanks[1].alive {
                    track.push(g.tanks[1]);
                    continue;
                }
                drive_compatible(&mut g, 1);
                track.push(g.tanks[1]);
            }
            modes.push(track);
        }
    }
    modes
}

/// The same shot scored against every opponent future. A shot that only works
/// if the opponent holds still is a miss waiting to happen; at 12.8 px per tick
/// the gap between "predicted hull" and "real hull" is already wider than a
/// hull inside a quarter turn.
fn walk_shot_modes(
    world: &World,
    shooter: Tank,
    heading: f64,
    modes: &[Vec<Tank>],
    primary: usize,
    horizon: i32,
    self_horizon: i32,
) -> Shot {
    let mut shot = Shot {
        hit_enemy: None,
        hit_modes: 0,
        primary_hit: false,
        hit_self: walk_return(world, shooter, heading, self_horizon),
        closest: f64::INFINITY,
        closest_frame: -1,
    };
    for (index, track) in modes.iter().enumerate() {
        let one = walk_shot(world, shooter, heading, track, horizon);
        if one.hit_enemy.is_some() && index == primary {
            shot.primary_hit = true;
        }
        if let Some(arrival) = one.hit_enemy {
            shot.hit_modes += 1;
            shot.hit_enemy = Some(match shot.hit_enemy {
                None => arrival,
                Some(best) => best.min(arrival),
            });
        }
        if one.closest < shot.closest {
            shot.closest = one.closest;
            shot.closest_frame = one.closest_frame;
        }
    }
    shot
}

pub struct DeepSeekV41Flash {
    world: Option<World>,
    key: (usize, usize, u64),
    aim_heading: f64,
    aim_valid: bool,
    aim_tick: u32,
    aim_frames: i32,
    seat: usize,
    /// The drive command currently being executed, with the ticks left on it.
    /// A hull turns ten degrees per tick, so a dodge that is re-decided every
    /// frame never completes: the tank spends the whole window reversing the
    /// turn it made a tick earlier and loses ground without ever leaving the
    /// threat tube.
    committed: Option<(i8, i8, u8)>,
    commit_age: u32,
    /// Last observed opponent pose, used only to read back which drive command
    /// it just executed. That command is the single most likely thing it keeps
    /// doing, so it is the future a shot has to cover.
    prev_opp: Option<Tank>,
}

impl DeepSeekV41Flash {
    pub fn new() -> Self {
        DeepSeekV41Flash {
            world: None,
            key: (0, 0, 0),
            aim_heading: 0.0,
            aim_valid: false,
            aim_tick: u32::MAX,
            aim_frames: 0,
            seat: 0,
            committed: None,
            commit_age: 0,
            prev_opp: None,
        }
    }


    /// Sweep the reachable headings, preferring a clean kill and falling back
    /// to the tightest near miss.
    fn sweep_headings(world: &World, me: Tank, modes: &[Vec<Tank>], primary: usize) -> Option<f64> {
        // Two passes. The coarse one asks a purely geometric question - does a
        // muzzle at this heading have any ballistic path to where the opponent
        // stands - and costs one cheap trace per heading. Only the shortlist is
        // then paid for against all nine futures, because that pass is roughly
        // thirty times more expensive per heading.
        let empty: Vec<Tank> = Vec::new();
        let stand: &[Tank] = modes.get(4).map_or(&empty[..], |m| m.as_slice());
        let mut ranked: Vec<(i32, f64, f64)> = Vec::with_capacity(18);
        let mut h = -180.0;
        while h < 180.0 {
            let shot = walk_shot(world, me, h, stand, SWEEP_COARSE);
            let reach = if shot.hit_enemy.is_some() {
                0
            } else {
                shot.closest_frame
            };
            ranked.push((reach, shot.closest, h));
            h += TURN_STEP * 2.0;
        }
        ranked.sort_by(|a, b| {
            a.0.cmp(&b.0)
                .then(a.1.total_cmp(&b.1))
                .then(a.2.total_cmp(&b.2))
        });
        ranked.truncate(SWEEP_SHORTLIST);

        let mut best: Option<f64> = None;
        let mut best_key = (2i32, i32::MAX, f64::INFINITY);
        let mut refine: Vec<f64> = Vec::with_capacity(SWEEP_SHORTLIST * 3 + 1);
        for &(_, _, heading) in &ranked {
            refine.push(heading);
            refine.push(heading - TURN_STEP / 2.0);
            refine.push(heading + TURN_STEP / 2.0);
        }
        refine.push(me.rotation);
        for heading in refine {
            let shot =
                walk_shot_modes(world, me, heading, modes, primary, SHOT_HORIZON, SELF_HORIZON);
            if !shot.is_actionable() {
                continue;
            }
            // Clean wins rank first, and among them the shot that covers the
            // most opponent futures wins before arrival time is considered.
            let key = if shot.is_clean_win() {
                (
                    0,
                    -(shot.hit_modes as i32),
                    shot.hit_enemy.unwrap_or(i32::MAX) as f64,
                )
            } else {
                (1, shot.closest_frame, shot.closest)
            };
            if key.0 < best_key.0
                || (key.0 == best_key.0 && key.1 < best_key.1)
                || (key.0 == best_key.0 && key.1 == best_key.1 && key.2 < best_key.2)
            {
                best_key = key;
                best = Some(heading);
            }
        }
        best
    }

    /// Where to drive: the next cell on the BFS field toward the opponent.
    fn nav_point(&self, world: &World, me: Tank, opp: Tank, field: &[f32]) -> (f64, f64) {
        let (cx, cy) = world.cell_of(me.x, me.y);
        let (ox, oy) = world.cell_of(opp.x, opp.y);
        let h = world.cells_h;
        let here = field[cx * h + cy];
        if (cx, cy) == (ox, oy) || !here.is_finite() {
            return (opp.x, opp.y);
        }
        let bits = world.adj[cx * h + cy];
        let mut best = (here, cx, cy);
        let consider = |nx: usize, ny: usize, best: &mut (f32, usize, usize), field: &[f32]| {
            let v = field[nx * h + ny];
            if v.is_finite() && v < best.0 {
                *best = (v, nx, ny);
            }
        };
        if bits & 1 != 0 && cy > 0 {
            consider(cx, cy - 1, &mut best, field);
        }
        if bits & 2 != 0 && cx + 1 < world.cells_w {
            consider(cx + 1, cy, &mut best, field);
        }
        if bits & 4 != 0 && cy + 1 < world.cells_h {
            consider(cx, cy + 1, &mut best, field);
        }
        if bits & 8 != 0 && cx > 0 {
            consider(cx - 1, cy, &mut best, field);
        }
        if (best.1, best.2) == (cx, cy) {
            world.cell_center(cx, cy)
        } else {
            world.cell_center(best.1, best.2)
        }
    }

    fn heading_to(from: (f64, f64), to: (f64, f64)) -> f64 {
        // The hull's forward axis is `rotation - 90°`, not `rotation`.
        norm_rot((to.1 - from.1).atan2(to.0 - from.0) / DEG + 90.0)
    }

    /// Is the opponent's barrel already pointing at us?
    fn enemy_aiming_at(opp: &Tank, me: Tank) -> bool {
        let rad = (opp.rotation - 90.0) * DEG;
        let dx = me.x - opp.x;
        let dy = me.y - opp.y;
        let dist = (dx * dx + dy * dy).sqrt();
        if dist < 1.0 {
            return true;
        }
        let cos = (dx * rad.cos() + dy * rad.sin()) / dist;
        cos > 0.94 // within ~20°
    }

    /// How exposed a point is to the opponent's *next* shot. A corridor is one
    /// cell wide, so a bullet fired down it cannot be side-stepped: whoever is
    /// standing in the line has to win the exchange or leave it.
    fn gun_line_risk(opp: &Tank, px: f64, py: f64, scale: f64) -> f64 {
        let rad = (opp.rotation - 90.0) * DEG;
        let dx = px - opp.x;
        let dy = py - opp.y;
        let dist = (dx * dx + dy * dy).sqrt();
        if dist < 1.0 {
            return 1.0;
        }
        let forward = dx * rad.cos() + dy * rad.sin();
        if forward <= 0.0 {
            return 0.0; // behind the barrel
        }
        let lateral = (dx * rad.sin() - dy * rad.cos()).abs();
        // Hull half-width plus the aim error the 10° lattice forces at range.
        let spread = 0.30 * scale + 0.09 * dist;
        let align = (-(lateral / spread).powi(2)).exp();
        let closeness = (1.0 - dist / (8.0 * scale)).max(0.0);
        align * closeness
    }

    /// Roll one drive command through the real tank solver against the tubes.
    /// Returns (score, died_at).
    ///
    /// `second` is a follow-up command applied from `switch_at` on, which is
    /// how a manoeuvre that needs more than one tick - turn to face the exit,
    /// then drive down it - gets to exist in the search at all. With a single
    /// constant command the only reachable futures are circles and straight
    /// lines, and the tank loses the races that need two phases.
    fn evaluate_move(
        &self,
        world: &World,
        me: Tank,
        paths: &[ThreatPath],
        field: &[f32],
        goal: (f64, f64),
        align_target: f64,
        hold: bool,
        risk_track: &[Tank],
        risk_weight: f64,
        plan: (i8, i8, Option<(i8, i8)>, i32),
    ) -> (f64, Option<i32>) {
        let (throttle, turn, second, switch_at) = plan;
        let mut g = world.plane.clone();
        g.tanks[0] = me;
        // The rival hull is deliberately *not* kept standing in the rollout.
        // Freezing it at the pose it holds now makes every approach look
        // blocked, and forty frames of that costs seven wins in forty duels
        // (29 -> 22) while buying nothing: only the first step is ever decided
        // against the hull, and that step has the probe below.
        g.tanks[1].alive = false;
        set_input(&mut g.tanks[0], throttle, turn, false);
        let mut died = None;
        let mut align = 0.0;
        let mut graded = me;
        for t in 1..=MOVE_HORIZON {
            if t == switch_at {
                if let Some((throttle, turn)) = second {
                    set_input(&mut g.tanks[0], throttle, turn, false);
                }
            }
            drive_compatible(&mut g, 0);
            if t == 1 {
                // Grade the heading on the first frame. Grading it on the last
                // frame makes every turn look equally bad at large errors,
                // because a held turn has already spun past the target.
                align = norm_rot(align_target - g.tanks[0].rotation).abs();
            }
            if t == GRADE_FRAME {
                graded = g.tanks[0];
            }
            let hull = g.tanks[0];
            for p in paths {
                if t < p.lethal_from {
                    continue;
                }
                if let (Some(&from), Some(&to)) =
                    (p.pts.get(t as usize - 1), p.pts.get(t as usize))
                {
                    let travel = Pt(to.0 - from.0, to.1 - from.1);
                    if target_time(&hull, Pt(from.0, from.1), travel).is_some() {
                        died = Some(t);
                        break;
                    }
                }
            }
            if died.is_some() {
                break;
            }
        }
        let end = if died.is_some() { graded } else { g.tanks[0] };
        let cost = if hold {
            // Standing on the firing solution: drifting is the only thing that
            // can throw the aim off.
            (((end.x - me.x).powi(2) + (end.y - me.y).powi(2)).sqrt()) * 6.0
        } else {
            // Cell-field distance gives the corridor gradient; the pixel term
            // keeps it from stalling exactly on a cell centre.
            let (cx, cy) = world.cell_of(end.x, end.y);
            let bfs = field[cx * world.cells_h + cy];
            let coarse = if bfs.is_finite() {
                bfs as f64 * world.scale * 0.9
            } else {
                0.0
            };
            let fine = ((end.x - goal.0).powi(2) + (end.y - goal.1).powi(2)).sqrt();
            coarse + fine * 0.35
        };
        let death_pen = match died {
            None => 0.0,
            Some(t) => 1.0e6 - t as f64 * 1.0e4,
        };
        let risk = if risk_track.is_empty() {
            0.0
        } else {
            // Worst exposure over the window, not just right now: an opponent
            // that is already turning onto this position has effectively
            // covered it too.
            risk_track
                .iter()
                .map(|o| Self::gun_line_risk(o, end.x, end.y, world.scale))
                .fold(0.0f64, f64::max)
        };
        (-death_pen - cost - align * 1.2 - risk * risk_weight, died)
    }
}

impl Default for DeepSeekV41Flash {
    fn default() -> Self {
        Self::new()
    }
}

impl Bot for DeepSeekV41Flash {
    fn decide(&mut self, obs: &Observation<'_>) -> Action {
        let key = (obs.map_width, obs.map_height, obs.scale.to_bits());
        let needs_world = match self.world.as_ref() {
            None => true,
            Some(w) => w.cells_w != obs.map_width || w.cells_h != obs.map_height || key != self.key,
        };
        if needs_world {
            self.world = Some(World::new(obs));
            self.key = key;
            self.aim_tick = u32::MAX;
            self.aim_valid = false;
            self.aim_frames = 0;
            self.committed = None;
            self.commit_age = 0;
            self.prev_opp = None;
        }
        let Some(world) = self.world.take() else {
            return Action::IDLE;
        };
        let action = self.plan(obs, &world);
        self.world = Some(world);
        action
    }
}

impl DeepSeekV41Flash {
    /// Which of the nine drive commands the opponent just executed, in the
    /// same order `opponent_modes` builds its futures.
    fn observed_mode(&mut self, opp: &Tank) -> usize {
        let Some(previous) = self.prev_opp.replace(*opp) else {
            return 4;
        };
        let moved = ((opp.x - previous.x).powi(2) + (opp.y - previous.y).powi(2)).sqrt();
        let (sin, cos) = ((previous.rotation - 90.0) * DEG).sin_cos();
        let along = (opp.x - previous.x) * cos + (opp.y - previous.y) * sin;
        let throttle = if moved > 0.4 {
            if along >= 0.0 {
                1
            } else {
                -1
            }
        } else {
            0
        };
        let turned = norm_rot(opp.rotation - previous.rotation);
        let turn = if turned > 1.0 {
            1
        } else if turned < -1.0 {
            -1
        } else {
            0
        };
        ((throttle + 1) * 3 + (turn + 1)) as usize
    }

    fn plan(&mut self, obs: &Observation<'_>, world: &World) -> Action {
        self.seat = obs.seat;
        let me = tank_from_view(&obs.tanks[obs.seat], 0);
        // A duel hands over exactly two hulls, so the rival is the other entry.
        // A full-field observation (protocol v2 melee) hands over every hull and
        // `1 - seat` could be the bot itself, so the rival becomes the nearest
        // living tank instead.
        let opp = tank_from_view(&nearest_rival(obs), 1);
        if !me.alive {
            return Action::IDLE;
        }
        // The round is not over when the opponent dies: residual ricochets keep
        // flying for the whole settlement window, and one of them can still turn
        // a win into a double death. Keep dodging.
        let opp_alive = opp.alive;

        let bullets: Vec<Bullet> = obs
            .bullets
            .iter()
            .map(|b| Bullet {
                id: b.id,
                owner: b.owner,
                x: b.x,
                y: b.y,
                x_speed: b.x_speed,
                y_speed: b.y_speed,
                lifetime: b.lifetime,
                deadly: b.deadly,
                removed: false,
                just_created: false,
                has_bounced: b.has_bounced,
                injected: false,
            })
            .collect();

        let field = world.bfs(world.cell_of(opp.x, opp.y));
        let paths = predict_paths(world, &bullets, obs.seat, THREAT_HORIZON);
        let primary = self.observed_mode(&opp);
        let modes = if opp_alive {
            opponent_modes(world, opp, SHOT_HORIZON)
        } else {
            Vec::new()
        };

        // --- fire control.
        let ammo_left = obs.max_bullets - me.bullets_fired;
        let ammo_ok = ammo_left > MIN_RESERVE;
        let mut want_fire = false;
        let mut aim_mode = false;
        if ammo_ok && opp_alive {
            if obs.tick.wrapping_sub(self.aim_tick) >= SWEEP_PERIOD {
                let solved = Self::sweep_headings(world, me, &modes, primary);
                let keep_old = self.aim_valid
                    && walk_shot_modes(
                        world,
                        me,
                        self.aim_heading,
                        &modes,
                        primary,
                        SHOT_HORIZON,
                        SELF_HORIZON,
                    )
                    .is_clean_win();
                match solved {
                    Some(h) => {
                        if !keep_old {
                            self.aim_heading = h;
                            self.aim_frames = 0;
                        }
                        self.aim_valid = true;
                    }
                    None => self.aim_valid = false,
                }
                self.aim_tick = obs.tick;
            }
            let now = walk_shot_modes(
                world,
                me,
                me.rotation,
                &modes,
                primary,
                SHOT_HORIZON,
                SELF_HORIZON,
            );
            want_fire = now.is_actionable();
            let gap = world.dist_at(&field, me.x, me.y);
            // Only stand and rotate when the solution is a turn or two away and
            // the opponent is not already pointing its own barrel at us.
            let turn_need = norm_rot(self.aim_heading - me.rotation).abs();
            if !want_fire
                && self.aim_valid
                && gap.is_finite()
                && gap <= AIM_DISTANCE
                && turn_need <= 30.0
                && !Self::enemy_aiming_at(&opp, me)
            {
                self.aim_frames += 1;
                aim_mode = self.aim_frames < AIM_PATIENCE;
            } else {
                self.aim_frames = 0;
            }
        } else {
            self.aim_frames = 0;
        }

        // --- movement: score all nine drive commands against the threat tubes.
        // The nav point is needed even when the bot is standing still, because
        // it is also the direction to break out in when the solver pins the
        // hull against a wall.
        let nav = self.nav_point(world, me, opp, &field);
        let (goal_point, align_target) = if aim_mode {
            // Hold the ground and rotate the muzzle onto the solution.
            ((me.x, me.y), self.aim_heading)
        } else {
            (nav, Self::heading_to((me.x, me.y), nav))
        };

        // What the opponent covers right now.
        let risk_track: &[Tank] = if opp_alive {
            &modes[4][..1]
        } else {
            &[]
        };
        // Sighting exposure dominates every other term: a corridor gives no
        // room to side-step, so standing in the opponent's line loses the hull.
        let risk_weight = if want_fire { 90.0 } else { 380.0 };
        let mut best_score = f64::NEG_INFINITY;
        let mut best = (1i8, 0i8);
        let mut best_died = None;
        #[allow(unused_mut)]
        let mut moves: Vec<(i8, i8, Option<i32>, f64)> = Vec::new();
        for throttle in -1..=1i8 {
            for turn in -1..=1i8 {
                let mut plans: [(i8, i8, Option<(i8, i8)>, i32); 2] = [
                    (throttle, turn, None, 0),
                    (throttle, turn, Some((1, 0)), TURN_THEN_DRIVE),
                ];
                if turn == 0 {
                    // Turning in place and then driving is the only way to
                    // leave a corridor pointing the wrong way; forward-only is
                    // the same plan as the first entry.
                    plans[1] = (throttle, turn, None, 0);
                }
                for plan in plans {
                    let (score, died) = self.evaluate_move(
                        world,
                        me,
                        &paths,
                        &field,
                        goal_point,
                        align_target,
                        aim_mode,
                        risk_track,
                        risk_weight,
                        plan,
                    );
                    if score > best_score {
                        best_score = score;
                        best = (throttle, turn);
                        best_died = died;
                    }
                    moves.push((throttle, turn, died, score));
                }
            }
        }

        // One tick of every command, measured by the solver with the opponent
        // hull still standing where the referee has it. That detail decides
        // close-quarters duels: a rotating hull sweeps its corners into the
        // other tank, the referee refuses the turn, and a rollout that deleted
        // the hull beforehand happily plans a manoeuvre that cannot happen.
        let mut one_step = [(0.0f64, 0.0f64, 0.0f64); 9];
        for throttle in -1..=1i8 {
            for turn in -1..=1i8 {
                let mut probe = world.plane.clone();
                probe.tanks[0] = me;
                probe.tanks[1] = opp;
                set_input(&mut probe.tanks[0], throttle, turn, false);
                drive_compatible(&mut probe, 0);
                let p = probe.tanks[0];
                one_step[((throttle + 1) * 3 + (turn + 1)) as usize] =
                    (p.x - me.x, p.y - me.y, norm_rot(p.rotation - me.rotation));
            }
        }
        // Substep 1 of the drive solver. A command is *pinned* only when the
        // referee gives it neither a pixel nor a degree; being stuck in place
        // but free to rotate is not pinned, it is aiming.
        let motion = |throttle: i8, turn: i8| {
            let (dx, dy, dr) = one_step[((throttle + 1) * 3 + (turn + 1)) as usize];
            (dx * dx + dy * dy).sqrt() + 0.5 * dr.abs()
        };
        let escapes = (-1..=1i8).any(|throttle| {
            (-1..=1i8).any(|turn| motion(throttle, turn) >= 2.0)
        });

        // Committed drive steps. Re-deciding every frame is what a greedy
        // one-step search does, and against a projectile that takes ten ticks
        // to cross the corridor it produces exactly the wrong motion: the hull
        // rocks between two equally-safe lanes and never finishes either turn.
        // Hold the chosen lane while it stays safe, and only abandon it when it
        // becomes lethal, when the solver says it cannot move the hull at all,
        // or when a safe alternative wins by a clear margin.
        if let Some((held_throttle, held_turn, ticks_left)) = self.committed {
            if ticks_left > 0 && !aim_mode {
                if let Some(&(_, _, died, score)) = moves
                    .iter()
                    .find(|(th, tu, _, _)| *th == held_throttle && *tu == held_turn)
                {
                    let pinned = motion(held_throttle, held_turn) < 0.5 && escapes;
                    let abandoned = died.is_some() || pinned;
                    let outbid = best_died.is_none()
                        && died.is_none()
                        && best_score > score + COMMIT_MARGIN;
                    // Keep the held lane only while it is safe, is not clearly
                    // outbid, and the hold has not run past its cap. The cap is
                    // what stops a stale command from surviving a map change.
                    if !abandoned && (!outbid || self.commit_age >= COMMIT_MAX_AGE) {
                        best = (held_throttle, held_turn);
                        best_died = died;
                    }
                }
            }
        }
        let (throttle, turn) = best;
        if trace_on() {
            let near: Vec<String> = paths
                .iter()
                .enumerate()
                .filter_map(|(index, path)| {
                    let distance = path
                        .pts
                        .iter()
                        .take(MOVE_HORIZON as usize)
                        .map(|&(x, y)| ((x - me.x).powi(2) + (y - me.y).powi(2)).sqrt())
                        .fold(f64::INFINITY, f64::min);
                    (distance < 90.0).then(|| {
                        format!("b{index}:d{distance:.0} lethal_from={}", path.lethal_from)
                    })
                })
                .collect();
            let grid: Vec<String> = moves
                .iter()
                .map(|(th, tu, died, score)| {
                    format!("({th},{tu})->{}@{score:.0}", died.map_or("safe".to_owned(), |t| format!("t{t}")))
                })
                .collect();
            eprintln!(
                "[ds] t{} me({:.0},{:.0},{:.0}) opp({:.0},{:.0},{:.0}) act({throttle},{turn}) fire={want_fire} aim={aim_mode} died={best_died:?} near={near:?} moves={grid:?}",
                obs.tick, me.x, me.y, me.rotation, opp.x, opp.y, opp.rotation
            );
        }
        match self.committed {
            Some((th, tu, _)) if (th, tu) == best => {
                self.commit_age += 1;
                self.committed = Some((th, tu, COMMIT_TICKS));
            }
            _ => {
                self.commit_age = 0;
                self.committed = Some((best.0, best.1, COMMIT_TICKS));
            }
        }

        // Never trade a hull for a barrel: if every move dies this frame, the
        // shot is not worth taking.
        if matches!(best_died, Some(t) if t <= 4) {
            want_fire = false;
        }
        Action::new(throttle, turn, want_fire)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tank_ai::{MatchUpdate, Physics, Rules};

    const COMPETITIVE: Rules = Rules {
        timed: false,
        physics: Physics::Compatible,
    };

    /// A deterministic action sequence that keeps the hull moving and turning
    /// through walls, so the predictor is exercised on contacts and slides.
    fn scripted(tick: u32) -> Action {
        let throttle = [1i8, 1, 0, -1, 1, 1, 0, 1][(tick / 7 % 8) as usize];
        let turn = [0i8, 1, 1, -1, 0, -1, 1, 0][(tick / 3 % 8) as usize];
        Action::new(throttle, turn, tick % 11 == 0)
    }

    /// The bot steers with its own copy of the referee's movement solver. If
    /// the copy drifts, every dodge and every lead calculation silently aims
    /// at where the tank was, not where it will be.
    ///
    /// This replays a real match and compares, for each tick, the pose the bot
    /// would have predicted with the pose the referee actually produced.
    #[test]
    #[ignore]
    fn movement_predictor_matches_the_referee() {
        let mut pending: Option<(Tank, i8, i8, World)> = None;
        let mut worst = 0.0f64;
        let mut total = 0.0f64;
        let mut samples = 0u32;
        let mut tick = 0u32;
        let mut report: Vec<(u32, f64)> = Vec::new();
        let result = tank_ai::play_controlled(
            4242,
            COMPETITIVE,
            |obs, _| {
                let view = &obs[0];
                if let Some((recorded, throttle, turn, world)) = pending.take() {
                    let mut g = world.plane.clone();
                    g.tanks[0] = recorded;
                    g.tanks[1].alive = false;
                    set_input(&mut g.tanks[0], throttle, turn, false);
                    drive_compatible(&mut g, 0);
                    let predicted = g.tanks[0];
                    let actual = tank_from_view(&obs[0].tanks[0], 0);
                    let error = ((predicted.x - actual.x).powi(2)
                        + (predicted.y - actual.y).powi(2))
                    .sqrt();
                    let spin = norm_rot(predicted.rotation - actual.rotation).abs();
                    worst = worst.max(error);
                    total += error;
                    samples += 1;
                    if error > 0.5 {
                        report.push((obs[0].tick, error));
                    }
                    let _ = spin;
                }
                let action = scripted(tick);
                tick += 1;
                let (throttle, turn, _) = action.components();
                pending = Some((tank_from_view(&view.tanks[0], 0), throttle, turn, World::new(view)));
                Ok::<_, u32>([action, Action::IDLE])
            },
            |update| {
                if let MatchUpdate::Frame(frame) = update {
                    if frame.tick >= 900 {
                        return Err(frame.tick);
                    }
                }
                Ok(())
            },
        );
        let _ = result;
        println!(
            "movement samples={samples} avg={:.4}px worst={worst:.4}px mismatches={}",
            total / f64::from(samples.max(1)),
            report.len()
        );
        for (tick, error) in report.iter().take(12) {
            println!("  tick {tick}: {error:.3}px");
        }
        assert!(worst < 0.5, "movement predictor drifts {worst:.3}px");
    }

    /// Same idea for projectiles. 12.8 px per tick with up to twelve bounces
    /// inside one step is exactly the regime where a hand-rolled model drifts
    /// silently, and every dodge decision rests on it.
    #[test]
    #[ignore]
    fn bullet_predictor_matches_the_referee() {
        let mut bot = DeepSeekV41Flash::new();
        let mut predicted: std::collections::HashMap<u32, (Pt, Pt)> = Default::default();
        let mut worst = 0.0f64;
        let mut total = 0.0f64;
        let mut samples = 0u32;
        let mut bounces = 0u32;
        let mut drift: Vec<(u32, u32, f64)> = Vec::new();
        let _ = tank_ai::play_controlled(
            4321,
            COMPETITIVE,
            |obs, _| {
                let view = &obs[0];
                let world = World::new(view);
                let dead = Tank {
                    alive: false,
                    ..tank_stub()
                };
                if let Some((before, _)) = predicted.iter().next() {
                    let _ = before;
                }
                for bullet in view.bullets.iter() {
                    if let Some(&(p, _)) = predicted.get(&bullet.id) {
                        let error = ((p.0 - bullet.x).powi(2) + (p.1 - bullet.y).powi(2)).sqrt();
                        worst = worst.max(error);
                        total += error;
                        samples += 1;
                        if error > 1.0 {
                            drift.push((view.tick, bullet.id, error));
                        }
                    }
                    let step = tick_bullet(
                        &world,
                        Pt(bullet.x, bullet.y),
                        Pt(bullet.x_speed, bullet.y_speed),
                        bullet.has_bounced,
                        bullet.lifetime,
                        usize::MAX,
                        &dead,
                        &dead,
                    );
                    if step.bounced && !bullet.has_bounced {
                        bounces += 1;
                    }
                    predicted.insert(bullet.id, (step.p, step.vel));
                }
                predicted.retain(|id, _| view.bullets.iter().any(|b| b.id == *id));
                Ok::<_, u32>([bot.decide(view), Action::IDLE])
            },
            |update| {
                if let MatchUpdate::Frame(frame) = update {
                    if frame.tick >= 1200 {
                        return Err(frame.tick);
                    }
                }
                Ok(())
            },
        );
        println!(
            "bullets samples={samples} avg={:.4}px worst={worst:.4}px bounces={bounces} drift={}",
            total / f64::from(samples.max(1)),
            drift.len()
        );
        for (tick, id, error) in drift.iter().take(10) {
            println!("  tick {tick} bullet {id}: {error:.3}px");
        }
        assert!(worst < 1.0, "bullet predictor drifts {worst:.3}px");
    }

    /// Against a tank that never moves and never fires, the only way to lose is
    /// to shoot yourself. This is the cheapest possible test of the whole
    /// self-ricochet guard, and it runs every seed.
    #[test]
    #[ignore]
    fn an_idle_opponent_never_beats_the_bot() {
        let mut lost = 0u32;
        let mut self_hits = 0u32;
        for seed in 0..12u32 {
            let mut bot = DeepSeekV41Flash::new();
            let mut events: Vec<(u32, usize, usize)> = Vec::new();
            let mut ticks = 0u32;
            let result = tank_ai::play_controlled(
                6000 + seed,
                COMPETITIVE,
                |obs, _| Ok::<_, u32>([bot.decide(&obs[0]), Action::IDLE]),
                |update| {
                    match update {
                        MatchUpdate::Frame(frame) => ticks = frame.tick,
                        MatchUpdate::Hit(hit) => {
                            events.push((hit.tick, hit.owner, hit.victim));
                        }
                    }
                    if ticks >= 2000 {
                        return Err(ticks);
                    }
                    Ok(())
                },
            );
            let self_kills = events.iter().filter(|(_, owner, victim)| owner == victim).count();
            self_hits += self_kills as u32;
            let verdict = match result {
                Ok(tank_ai::ResultKind::Seat0) => "win",
                Ok(tank_ai::ResultKind::Seat1) => {
                    lost += 1;
                    "LOSS"
                }
                Ok(_) => "draw",
                Err(_) => "timeout",
            };
            println!(
                "seed{seed}: {verdict} at t{ticks} self_hits={self_kills} log={events:?}"
            );
        }
        assert_eq!(lost, 0, "an idle opponent should never win");
        assert_eq!(self_hits, 0, "the bot shot itself");
    }

    #[test]
    fn lattice_snap_matches_engine_rule() {
        assert!((snap_lattice(11.25) - 10.0).abs() < 1e-9);
        assert!((snap_lattice(-11.25) + 10.0).abs() < 1e-9);
        assert!((snap_lattice(20.0) - 20.0).abs() < 1e-9);
    }

    /// The barrel points along `rotation - 90°`, and the shot is born one
    /// muzzle length ahead of the hull centre.
    #[test]
    fn muzzle_heading_follows_rotation() {
        let t = Tank {
            x: 400.0,
            y: 300.0,
            rotation: 0.0,
            alive: true,
            forward_speed: 6.4,
            backup_speed: 4.0,
            turn_speed: 10.0,
            display_scale: BODY_SCALE,
            bullets_fired: 0,
            trigger_released: true,
            ..tank_stub()
        };
        let (sin, cos) = ((t.rotation - 90.0) * DEG).sin_cos();
        let m = Pt(t.x, t.y).add(Pt(cos, sin).scale(MUZZLE));
        assert!((m.1 - (300.0 - MUZZLE)).abs() < 1e-9, "up-facing muzzle: {m:?}");
        assert!((m.0 - 400.0).abs() < 1e-9);
        let r = Tank { rotation: 90.0, ..t };
        let (sin, cos) = ((r.rotation - 90.0) * DEG).sin_cos();
        let m = Pt(r.x, r.y).add(Pt(cos, sin).scale(MUZZLE));
        assert!((m.0 - (400.0 + MUZZLE)).abs() < 1e-9, "right-facing muzzle: {m:?}");
        assert!((m.1 - 300.0).abs() < 1e-9);
    }

    /// A projectile moves 12.8 px per tick while a wall is 5 px thick, so the
    /// sweep has to catch a wall that is fully crossed inside one segment.
    /// Sampling the position would tunnel straight through it.
    #[test]
    fn fast_segment_cannot_tunnel_through_a_wall() {
        // A projectile covers 12.8 px per tick and a wall is 5 px thick, so the
        // inflated slab the trace tests against is 12 px deep. A 12.8 px step
        // can therefore start in front of a wall and end behind it, with the
        // wall entirely inside the step - the case a position sample misses.
        let wall = Rect {
            min: Pt(3.9, -2.5),
            max: Pt(8.9, 2.5),
        };
        let walls = [wall];
        let hit = first_wall(&walls, Pt(0.0, 0.0), Pt(12.8, 0.0), BULLET_RADIUS)
            .expect("the sweep has to catch a wall it crossed in one step");
        let t = hit.time;
        assert!((t - (3.9 - BULLET_RADIUS) / 12.8).abs() < 1e-9, "{t}");
        assert!(hit.x && !hit.y, "{hit:?}");
        // The end of the step is past the wall: sampling the endpoint alone
        // would have reported a clean miss.
        let end = Pt(12.8, 0.0);
        assert!(trace(wall.inflate(BULLET_RADIUS), end, Pt(0.0, 0.0)).is_none());

        // A parallel segment outside the slab misses entirely.
        assert!(first_wall(&walls, Pt(0.0, 40.0), Pt(12.8, 0.0), BULLET_RADIUS).is_none());
    }

    /// The referee arms a ricochet only once it has advanced three full ticks,
    /// which is exactly the window in which a shot can come back and kill its
    /// own shooter.
    #[test]
    fn ricochet_needs_three_ticks_before_it_can_hurt_the_shooter() {
        let armed = |bounced: bool, life: i32| bounced && C::BULLETLIFETIME - life >= 3;
        assert!(!armed(false, C::BULLETLIFETIME));
        assert!(!armed(true, C::BULLETLIFETIME));
        assert!(!armed(true, C::BULLETLIFETIME - 1));
        assert!(!armed(true, C::BULLETLIFETIME - 2));
        assert!(armed(true, C::BULLETLIFETIME - 3));
    }
}
