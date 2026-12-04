use crate::{Action, Bot, Observation, TankView};
use kf_engine::maze::WallGrid;
use std::collections::VecDeque;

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

struct Board {
    grid: WallGrid,
    edges: Vec<Vec<usize>>,
    width: usize,
    scale: f64,
}
impl Board {
    fn new(o: &Observation) -> Self {
        let grid = WallGrid::new(o.walls, o.wall_half_t, o.scale);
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
    fn clear(&self, p: Point, margin: f64) -> bool {
        [-margin, margin].iter().all(|dx| {
            [-margin, margin]
                .iter()
                .all(|dy| !self.grid.hit(p.0 + dx, p.1 + dy))
        })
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
        let v = direction(a);
        Self {
            p: advance(p, v, s * 4.5 / 16.),
            v: advance((0., 0.), v, s * 0.09 / 7.),
            bounced: false,
        }
    }
    fn step(&mut self, g: &WallGrid) {
        for _ in 0..7 {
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

fn quality(board: &Board, p: Point, a: f64, target: Point, velocity: Point) -> f64 {
    let s = board.scale;
    let mut ray = Ray::shot(p, a, s);
    let mut best = 0f64;
    for t in 1..=58 {
        ray.step(&board.grid);
        if ray.bounced && distance(ray.p, p) < 0.26 * s && t < 14 {
            return 0.;
        }
        let t = t as f64;
        let lead = advance(target, velocity, (t + 1.).min(14.));
        let miss = (distance(ray.p, target) / s).min(distance(ray.p, lead) / s + 0.025);
        best = best.max((1. - miss / 0.23).clamp(0., 1.) / (1. + t * 0.048));
    }
    best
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
        for (i, row) in out
            .iter_mut()
            .enumerate()
            .take(shot.lifetime.max(0) as usize)
        {
            r.step(&b.grid);
            if (r.bounced || shot.owner != o.seat) && i as i32 >= shot.deadly {
                row.push(r.p)
            }
        }
    }
    out
}
fn next_pose(
    board: &Board,
    t: &TankView,
    p: Point,
    a: f64,
    throttle: i8,
    turn: i8,
) -> (Point, f64) {
    let speed = match throttle {
        1 => t.forward_speed,
        -1 => -t.backup_speed,
        _ => 0.,
    };
    let change = turn as f64 * t.turn_speed;
    let proposed = advance(p, direction(a + change * 0.6), speed);
    let p = if board.clear(proposed, board.scale * 0.16) || !board.clear(p, board.scale * 0.16) {
        proposed
    } else {
        p
    };
    let angle = if turn != 0 {
        ((a + change) / t.turn_speed).round() * t.turn_speed
    } else {
        a
    };
    (p, angle)
}

#[derive(Default)]
pub struct Gpt6Codex {
    board: Option<Board>,
    previous: Option<Point>,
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
        let old = self.previous.replace(enemy).unwrap_or(enemy);
        let v = (enemy.0 - old.0, enemy.1 - old.1);
        if o.tick % 3 == 0 {
            self.aim = None;
            if e.alive && distance(p, enemy) < 5.5 * s {
                let mut value = 0.11;
                for i in 0..36 {
                    let a = i as f64 * 10.;
                    let shot = quality(b, p, a, enemy, v);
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
        let mut best = f64::NEG_INFINITY;
        let mut action = Action::IDLE;
        for turn in [-1, 0, 1] {
            for throttle in [0, 1, -1] {
                let (next, face) = next_pose(b, t, p, angle, throttle, turn);
                let q = if e.alive
                    && t.trigger_released
                    && t.bullets_fired < o.max_bullets
                    && distance(p, enemy) < 5.5 * s
                {
                    quality(b, next, face, enemy, v)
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
                let (mut pos, mut a) = (next, face);
                for (i, row) in danger.iter().enumerate() {
                    if i > 0 {
                        (pos, a) = next_pose(b, t, pos, a, throttle, if i < 5 { turn } else { 0 });
                    }
                    for &bullet in row {
                        let offset = ((bullet.0 - pos.0) / s, (bullet.1 - pos.1) / s);
                        if offset.0.abs() > 0.42 || offset.1.abs() > 0.42 {
                            continue;
                        }
                        let axis = direction(a);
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
mod tests {
    use super::*;
    use crate::{bots::Idle, tournament};
    struct Pursuer;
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
    struct Sweeper;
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
