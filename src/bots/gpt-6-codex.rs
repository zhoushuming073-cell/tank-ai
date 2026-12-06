use crate::{Action, Bot, Observation, TankView};
use kf_engine::{
    constants as c,
    game::{tank_update, Game, Tank},
    maze::WallGrid,
};
use std::collections::VecDeque;
use std::sync::Arc;

type Point = (f64, f64);
fn distance(a: Point, b: Point) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}
fn heading(a: Point, b: Point) -> f64 {
    (b.1 - a.1).atan2(b.0 - a.0).to_degrees()
}
fn delta(a: f64, b: f64) -> f64 {
    (a - b + 180.).rem_euclid(360.) - 180.
}
fn direction(a: f64) -> Point {
    let (y, x) = a.to_radians().sin_cos();
    (x, y)
}
fn advance(p: Point, v: Point, t: f64) -> Point {
    (p.0 + v.0 * t, p.1 + v.1 * t)
}

// Direct-mapped caches are per map. Check full keys before every reuse.
fn pose_hash(x: f64, y: f64, r: f64) -> usize {
    let bits = x.to_bits().wrapping_mul(0x9e3779b97f4a7c15)
        ^ y.to_bits().rotate_left(27)
        ^ r.to_bits().rotate_left(11);
    (bits ^ (bits >> 32) ^ (bits >> 16)) as usize
}
#[derive(Clone, Copy)]
struct Motion {
    key: [u64; 8],
    x: f64,
    y: f64,
    rotation: f64,
    blocked: bool,
    sliding: bool,
}

const FLIGHT: usize = 58;
#[derive(Clone)]
struct Trace {
    key: [u64; 4],
    endpoints: [Point; FLIGHT],
    len: usize,
}

struct Board {
    grid: Arc<WallGrid>,
    scratch: Game,
    motion: Vec<Option<Motion>>,
    traces: Vec<Option<Trace>>,
    edges: Vec<Vec<usize>>,
    width: usize,
    scale: f64,
}
impl Board {
    fn new(o: &Observation) -> Self {
        let grid = Arc::new(WallGrid::new(o.walls, o.wall_half_t, o.scale));
        // Only tank_update is called. Its motion inputs are this observed grid,
        // scale and tank. The constructor seed is fixed and unrelated to play.
        let mut scratch = Game::new(1, 1);
        scratch.scale = o.scale;
        scratch.wall_grid = Arc::clone(&grid);
        scratch.weapons_disabled[0] = true;
        let mut edges = vec![vec![]; o.map_width * o.map_height];
        for (i, row) in edges.iter_mut().enumerate() {
            let (x, y) = ((i % o.map_width) as i32, (i / o.map_width) as i32);
            for (dx, dy) in [(0, 1), (1, 0), (-1, 0), (0, -1)] {
                let (nx, ny) = (x + dx, y + dy);
                if nx >= 0
                    && ny >= 0
                    && nx < o.map_width as i32
                    && ny < o.map_height as i32
                    && !grid.hit(
                        (x as f64 + 0.5 + dx as f64 * 0.5) * o.scale,
                        (y as f64 + 0.5 + dy as f64 * 0.5) * o.scale,
                    )
                {
                    row.push(ny as usize * o.map_width + nx as usize);
                }
            }
        }
        Self {
            grid,
            scratch,
            motion: vec![None; 4096],
            traces: vec![None; 256],
            edges,
            width: o.map_width,
            scale: o.scale,
        }
    }
    fn cell(&self, p: Point) -> usize {
        ((p.1 / self.scale) as usize).min(self.edges.len() / self.width - 1) * self.width
            + ((p.0 / self.scale) as usize).min(self.width - 1)
    }
    fn center(&self, i: usize) -> Point {
        (
            (i % self.width) as f64 * self.scale + self.scale / 2.,
            (i / self.width) as f64 * self.scale + self.scale / 2.,
        )
    }
    fn waypoint(&self, p: Point, target: Point) -> Point {
        let (start, end) = (self.cell(p), self.cell(target));
        if start == end {
            return target;
        }
        let mut queue = VecDeque::from([start]);
        let mut first = vec![usize::MAX; self.edges.len()];
        first[start] = start;
        while let Some(i) = queue.pop_front() {
            for &j in &self.edges[i] {
                if first[j] != usize::MAX {
                    continue;
                }
                first[j] = if i == start { j } else { first[i] };
                if j == end {
                    return self.center(first[j]);
                }
                queue.push_back(j);
            }
        }
        self.center(start)
    }
}

#[derive(Clone, Copy)]
struct Ray {
    p: Point,
    v: Point,
    bounced: bool,
}
impl Ray {
    fn shot(p: Point, a: f64, s: f64) -> Self {
        let rad = a * c::DEG;
        let (x, y) = (rad.cos(), rad.sin());
        Self {
            p: (p.0 + x * s * 4.5 / 16., p.1 + y * s * 4.5 / 16.),
            v: (
                x * c::BULLETSPEED / c::BULLETHITCHECKINTERVALS as f64 * (s / 50.),
                y * c::BULLETSPEED / c::BULLETHITCHECKINTERVALS as f64 * (s / 50.),
            ),
            bounced: false,
        }
    }
    fn step(&mut self, g: &WallGrid) {
        for _ in 0..c::BULLETHITCHECKINTERVALS {
            let (x, y) = self.p;
            let (vx, vy) = self.v;
            if g.hit(x + vx, y + vy) {
                let a = g.hit(x - vx, y + vy);
                let b = g.hit(x + vx, y - vy);
                if !a || b {
                    self.v.0 = -vx
                }
                if !b || a {
                    self.v.1 = -vy
                }
                self.bounced = true;
            }
            self.p = advance(self.p, self.v, 1.);
        }
    }
}

// tank_update replaces contact flags each tick. All discrete controls start released.
fn observed(t: &TankView) -> Tank {
    Tank {
        number: 0,
        x: t.x,
        y: t.y,
        rotation: t.rotation,
        forward_speed: t.forward_speed,
        backup_speed: t.backup_speed,
        turn_speed: t.turn_speed,
        display_scale: t.display_scale,
        alive: t.alive,
        trigger_released: t.trigger_released,
        bullets_fired: t.bullets_fired,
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

fn next_pose(b: &mut Board, mut tank: Tank, throttle: i8, turn: i8) -> Tank {
    tank.forward = throttle > 0;
    tank.backup = throttle < 0;
    tank.turn_left = turn < 0;
    tank.turn_right = turn > 0;
    let action = ((throttle + 1) * 3 + turn + 1) as u64;
    let key = [
        tank.x.to_bits(),
        tank.y.to_bits(),
        tank.rotation.to_bits(),
        tank.forward_speed.to_bits(),
        tank.backup_speed.to_bits(),
        tank.turn_speed.to_bits(),
        tank.display_scale.to_bits(),
        action,
    ];
    if !tank.alive {
        return tank;
    }
    let slot = (pose_hash(tank.x, tank.y, tank.rotation)
        .wrapping_mul(17)
        .wrapping_add(action as usize))
        % b.motion.len();
    if let Some(m) = b.motion[slot].filter(|m| m.key == key) {
        tank.x = m.x;
        tank.y = m.y;
        tank.rotation = m.rotation;
        tank.hit_something = m.blocked;
        tank.wall_sliding = m.sliding;
        tank.trigger_released = true;
        return tank;
    }
    b.scratch.tanks[0] = tank;
    tank_update(&mut b.scratch, 0);
    let next = b.scratch.tanks[0];
    b.motion[slot] = Some(Motion {
        key,
        x: next.x,
        y: next.y,
        rotation: next.rotation,
        blocked: next.hit_something,
        sliding: next.wall_sliding,
    });
    next
}

const LEAD: usize = 14;
struct Targets {
    stationary: Tank,
    continuing: [Tank; LEAD],
}
impl Targets {
    fn predict(b: &mut Board, t: Tank, previous: Option<TankView>) -> Self {
        let mut continuing = [t; LEAD];
        if let Some(last) = previous {
            let speed = direction(t.rotation - 90.);
            let forward = (t.x - last.x) * speed.0 + (t.y - last.y) * speed.1;
            let drive = if forward > t.forward_speed * 0.25 {
                1
            } else if forward < -t.backup_speed * 0.25 {
                -1
            } else {
                0
            };
            let change = delta(t.rotation, last.rotation);
            let turn = if change.abs() > t.turn_speed * 0.55 {
                change.signum() as i8
            } else {
                0
            };
            if drive != 0 || turn != 0 {
                let mut state = t;
                for next in &mut continuing {
                    state = next_pose(b, state, drive, turn);
                    *next = state;
                }
            }
        }
        Self {
            stationary: t,
            continuing,
        }
    }
}

fn hits(t: &Tank, p: Point) -> bool {
    // 56 local units encloses every corner of both rectangles.
    let bound = 56. * t.display_scale;
    (p.0 - t.x).abs() <= bound && (p.1 - t.y).abs() <= bound && t.point_in_shape(p.0, p.1)
}
fn self_hit(ray: &Ray, t: &Tank) -> bool {
    ray.bounced && hits(t, ray.p)
}

fn quality(board: &mut Board, shooter: Tank, targets: &Targets) -> f64 {
    let key = [
        shooter.x.to_bits(),
        shooter.y.to_bits(),
        shooter.rotation.to_bits(),
        shooter.display_scale.to_bits(),
    ];
    let slot = pose_hash(shooter.x, shooter.y, shooter.rotation) % board.traces.len();
    let cached = &mut board.traces[slot];
    if !matches!(cached,Some(trace) if trace.key==key) {
        let mut ray = Ray::shot((shooter.x, shooter.y), shooter.rotation - 90., board.scale);
        let mut trace = Trace {
            key,
            endpoints: [(0., 0.); FLIGHT],
            len: 0,
        };
        for endpoint in &mut trace.endpoints {
            ray.step(&board.grid);
            if self_hit(&ray, &shooter) {
                break;
            }
            *endpoint = ray.p;
            trace.len += 1;
        }
        *cached = Some(trace);
    }
    let trace = cached.as_ref().unwrap();
    // Firing tick has no motion. Endpoint zero encounters target update two.
    for (idx, &point) in trace.endpoints[..trace.len].iter().enumerate() {
        let flight = idx + 1;
        let moving = &targets.continuing[flight.min(LEAD - 1)];
        let fixed = hits(&targets.stationary, point);
        let leads = hits(moving, point);
        if fixed || leads {
            let confidence = if fixed && leads {
                1.
            } else if leads {
                0.83
            } else {
                0.68
            };
            return confidence / (1. + flight as f64 * 0.048);
        }
    }
    0.
}

const HORIZON: usize = 24;
type Threats = [Vec<Point>; HORIZON];
fn threats(o: &Observation, b: &Board) -> Threats {
    let mut out: Threats = Default::default();
    for shot in o.bullets {
        let mut r = Ray {
            p: (shot.x, shot.y),
            v: (shot.x_speed, shot.y_speed),
            bounced: shot.has_bounced,
        };
        for row in out.iter_mut().take(shot.lifetime.max(0) as usize) {
            r.step(&b.grid);
            if (r.bounced || shot.owner != o.seat) && shot.deadly == 0 {
                row.push(r.p)
            }
        }
    }
    out
}
#[derive(Default)]
pub struct Gpt6Codex {
    board: Option<Board>,
    previous: Option<TankView>,
    aim: Option<f64>,
    anchor: Option<Point>,
    last_progress: u32,
}
impl Bot for Gpt6Codex {
    fn decide(&mut self, o: &Observation) -> Action {
        let b = self.board.get_or_insert_with(|| Board::new(o));
        let s = b.scale;
        let t = &o.tanks[o.seat];
        let e = &o.tanks[1 - o.seat];
        let p = (t.x, t.y);
        let enemy = (e.x, e.y);
        let angle = t.rotation - 90.;
        let tank = observed(t);
        let previous = self.previous.replace(*e);
        let targets = (e.alive && distance(p, enemy) < 5.5 * s)
            .then(|| Targets::predict(b, observed(e), previous));
        if o.tick % 3 == 0 {
            self.aim = None;
            if let Some(targets) = targets.as_ref() {
                let mut value = 0.11;
                for i in 0..36 {
                    let a = i as f64 * 10.;
                    let shot = quality(
                        b,
                        Tank {
                            rotation: a + 90.,
                            ..tank
                        },
                        targets,
                    );
                    let q = shot / (1. + delta(a, angle).abs() * 0.007);
                    if q > value && shot > 0.22 {
                        value = q;
                        self.aim = Some(a)
                    }
                }
            }
        }
        if self
            .anchor
            .map_or(true, |anchor| distance(p, anchor) > 0.36 * s)
        {
            self.anchor = Some(p);
            self.last_progress = o.tick;
        }
        // Regain turning clearance at a blocked corridor entrance.
        let stalled = o.tick - self.last_progress;
        let recenter = stalled % 80 >= 32;
        if recenter && stalled >= 80 {
            self.aim = None;
        }
        let waypoint = if recenter && distance(p, b.center(b.cell(p))) > 0.12 * s {
            b.center(b.cell(p))
        } else {
            b.waypoint(p, enemy)
        };
        let desired = self.aim.unwrap_or_else(|| heading(p, waypoint));
        let mut danger = threats(o, b);
        // A loaded enemy already pointing at us may fire on this tick.
        if e.alive
            && e.trigger_released
            && e.bullets_fired < o.max_bullets
            && distance(enemy, p) < 2.4 * s
            && delta(heading(enemy, p), e.rotation - 90.).abs() < 24.
        {
            let mut r = Ray::shot(enemy, e.rotation - 90., s);
            for row in danger.iter_mut().take(16).skip(1) {
                r.step(&b.grid);
                row.push(r.p);
            }
        }
        // Skip long motion rollouts when no projected endpoint is within reach.
        for (i, row) in danger.iter_mut().enumerate() {
            let radius =
                s * 0.5 + (i + 1) as f64 * (t.forward_speed.max(t.backup_speed) + s * 0.04);
            row.retain(|&q| distance(p, q) <= radius);
        }
        let horizon = danger
            .iter()
            .rposition(|row| !row.is_empty())
            .map_or(0, |i| i + 1);
        let mut best = f64::NEG_INFINITY;
        let mut action = Action::IDLE;
        for turn in [-1, 0, 1] {
            for throttle in [0, 1, -1] {
                let candidate = next_pose(b, tank, throttle, turn);
                let next = (candidate.x, candidate.y);
                let face = candidate.rotation - 90.;
                let q = if t.trigger_released && t.bullets_fired < o.max_bullets {
                    targets
                        .as_ref()
                        .map_or(0., |targets| quality(b, candidate, targets))
                } else {
                    0.
                };
                let mut score = if e.alive {
                    -delta(desired, face).abs() * 0.025 + q * 3.5
                } else {
                    0.
                };
                if self.aim.is_none() && e.alive {
                    score += (distance(p, waypoint) - distance(next, waypoint)) / s * 23.;
                } else {
                    score -= throttle.abs() as f64 * 0.12;
                    if e.alive && distance(p, enemy) < 2.0 * s {
                        // Prefer closing while the enemy must still turn to face us.
                        let exposure = delta(heading(enemy, p), e.rotation - 90.).abs();
                        score += (distance(p, enemy) - distance(next, enemy)) / s
                            * (exposure / 18.).min(5.);
                    }
                }
                // Evaluate straight escape and sustained turning. Replan after one tick.
                let mut risk = 0f64;
                let mut state = candidate;
                for (i, row) in danger[..horizon].iter().enumerate() {
                    if i > 0 {
                        state = next_pose(b, state, throttle, if i < 5 { turn } else { 0 });
                    }
                    for &bullet in row {
                        let offset = ((bullet.0 - state.x) / s, (bullet.1 - state.y) / s);
                        if offset.0.abs() > 0.42 || offset.1.abs() > 0.42 {
                            continue;
                        }
                        let axis = direction(state.rotation - 90.);
                        let along = offset.0 * axis.0 + offset.1 * axis.1;
                        let across = (offset.1 * axis.0 - offset.0 * axis.1).abs();
                        let hull = (along.abs() - 0.223).max(across - 0.168);
                        let barrel = (along - 0.303).max(-along).max(across - 0.047);
                        let gap = hull.min(barrel);
                        let penalty = if gap < 0.025 {
                            23. + (-gap) * 42.
                        } else {
                            (0.15 - gap).max(0.) * 85.
                        };
                        risk = risk.max(penalty / (1. + i as f64 * 0.085));
                    }
                }
                score -= risk;
                if score > best {
                    best = score;
                    action = Action::new(throttle, turn, q > 0.21);
                }
            }
        }
        action
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::{bots::Idle, tournament};
    pub(crate) struct Pursuer;
    impl Bot for Pursuer {
        fn decide(&mut self, o: &Observation) -> Action {
            let t = o.tanks[o.seat];
            let e = o.tanks[1 - o.seat];
            let error = delta(heading((t.x, t.y), (e.x, e.y)), t.rotation - 90.);
            let turn = if error.abs() < 5. {
                0
            } else {
                error.signum() as i8
            };
            Action::new(
                (error.abs() < 65.) as i8,
                turn,
                error.abs() < 18. && t.trigger_released,
            )
        }
    }
    pub(crate) struct Sweeper;
    impl Bot for Sweeper {
        fn decide(&mut self, o: &Observation) -> Action {
            Action::new(1, if o.tick % 39 < 11 { 1 } else { 0 }, o.tick % 8 == 0)
        }
    }
    #[test]
    fn square_wall_reflects() {
        let grid = WallGrid::new(&[[50., 0., 50., 100.]], 1., 50.);
        let mut ray = Ray {
            p: (47., 25.),
            v: (0.5, 0.),
            bounced: false,
        };
        ray.step(&grid);
        assert!(ray.bounced && ray.v.0 < 0. && ray.p.0 < 49.);
    }
    #[test]
    fn paired_matches() {
        let start = std::env::var("BOT_START")
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(12345);
        let n = std::env::var("BOT_MAPS")
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(4);
        let rivals: [(&str, fn() -> Box<dyn Bot>); 3] = [
            ("idle", || Box::new(Idle)),
            ("pursuer", || Box::new(Pursuer)),
            ("sweeper", || Box::new(Sweeper)),
        ];
        for (name, rival) in rivals {
            let score = tournament(n, start, || Box::new(Gpt6Codex::default()), rival);
            println!("{name} {score:?}");
            assert_eq!(score.a_wins + score.b_wins + score.draws, 2 * n as u64);
            assert!(score.a_wins > score.b_wins);
        }
    }
}

#[cfg(test)]
mod physics_tests {
    include!("../../tests/support/gpt_6_codex_physics.rs");
}
