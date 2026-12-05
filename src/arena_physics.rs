use std::ops::{Add, Mul, Sub};
use std::sync::Arc;

use kf_engine::{
    constants::{self as C, DEG, FPS},
    game::{any_side_hit, tank_update, Bullet, Event, Game, HitRecord, Tank},
    maze::{build_wall_segments, calc_distances, calc_reachable, find_dead_ends, Maze, WallGrid},
    rng::Rng,
};

const CELL: f64 = 80.0;
const WIDTH: usize = 12;
const HEIGHT: usize = 9;
const HALF_WALL: f64 = 2.5;
const BULLET_RADIUS: f64 = 3.5;
const BODY_SCALE: f64 = 26.0 / C::TANK_BASE_WIDTH;
const BODY_HALF_W: f64 = 13.0;
const BODY_HALF_L: f64 = BODY_SCALE * C::TANK_BASE_HEIGHT / 2.0;
const WALL_RADIUS: f64 = 22.0;
const MUZZLE: f64 = 24.0;
const FORWARD: f64 = 6.4;
const TURN: f64 = 8.0;
const STEPS: usize = 5;
const SKIN: f64 = 1e-6;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "snake_case")
)]
pub enum Physics {
    #[default]
    Legacy,
    Refined,
    Compatible,
}

impl Physics {
    pub fn fixed_board(self) -> bool {
        self != Self::Legacy
    }
}

#[derive(Clone, Copy)]
pub struct Rules {
    pub timed: bool,
    pub physics: Physics,
}

impl Rules {
    pub const LEGACY: Self = Self {
        timed: true,
        physics: Physics::Legacy,
    };
}

#[derive(Clone, Copy, Debug)]
struct Point(f64, f64);

impl Point {
    fn dot(self, other: Self) -> f64 {
        self.0 * other.0 + self.1 * other.1
    }
    fn squared(self) -> f64 {
        self.dot(self)
    }
    fn center(tank: &Tank) -> Self {
        Self(tank.x, tank.y)
    }
}

impl Add for Point {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self(self.0 + other.0, self.1 + other.1)
    }
}
impl Sub for Point {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self(self.0 - other.0, self.1 - other.1)
    }
}
impl Mul<f64> for Point {
    type Output = Self;
    fn mul(self, k: f64) -> Self {
        Self(self.0 * k, self.1 * k)
    }
}

#[derive(Clone, Copy)]
struct Rect {
    min: Point,
    max: Point,
}

impl Rect {
    fn wall([x0, y0, x1, y1]: [f64; 4]) -> Self {
        Self {
            min: Point(x0.min(x1), y0.min(y1)),
            max: Point(x0.max(x1), y0.max(y1)),
        }
        .inflate(HALF_WALL)
    }

    fn inflate(self, size: f64) -> Self {
        let margin = Point(size, size);
        Self {
            min: self.min - margin,
            max: self.max + margin,
        }
    }

    fn circle_contact(self, p: Point) -> Option<Point> {
        let closest = Point(
            p.0.clamp(self.min.0, self.max.0),
            p.1.clamp(self.min.1, self.max.1),
        );
        let delta = p - closest;
        let distance = delta.squared();
        if distance >= WALL_RADIUS * WALL_RADIUS {
            return None;
        }
        debug_assert!(distance > 0.0, "movement started inside a wall");
        (distance > 0.0).then(|| delta * distance.sqrt().recip())
    }
}

type Cell = (usize, usize);

fn neighbors(maze: &Maze, (x, y): Cell) -> [(Option<Cell>, bool); 4] {
    let ix = x as i64;
    let iy = y as i64;
    [
        (x.checked_sub(1).map(|xx| (xx, y)), maze.v_open(ix, iy)),
        (
            (x + 1 < maze.w).then_some((x + 1, y)),
            maze.v_open(ix + 1, iy),
        ),
        (y.checked_sub(1).map(|yy| (x, yy)), maze.h_open(ix, iy - 1)),
        ((y + 1 < maze.h).then_some((x, y + 1)), maze.h_open(ix, iy)),
    ]
}

fn remove_wall(maze: &mut Maze, a: Cell, b: Cell) {
    if a.0 == b.0 {
        maze.cells[a.0 * maze.h + a.1.min(b.1)][1] = 0;
    } else {
        maze.cells[a.0.max(b.0) * maze.h + a.1][2] = 0;
    }
}

fn shuffle<T>(items: &mut [T], rng: &mut Rng) {
    for end in (1..items.len()).rev() {
        items.swap(end, rng.randrange((end + 1) as i32) as usize);
    }
}

fn maze(width: usize, height: usize, rng: &mut Rng) -> Maze {
    let mut maze = Maze {
        w: width,
        h: height,
        cells: vec![[1, 1, 1]; width * height],
    };
    let mut marked = vec![false; width * height];
    let mut stack = vec![(
        rng.randrange(width as i32) as usize,
        rng.randrange(height as i32) as usize,
    )];
    marked[stack[0].0 * height + stack[0].1] = true;
    while let Some(&from) = stack.last() {
        let mut next = neighbors(&maze, from);
        shuffle(&mut next, rng);
        if let Some(to) = next
            .into_iter()
            .filter_map(|(cell, _)| cell)
            .find(|&(x, y)| !marked[x * height + y])
        {
            remove_wall(&mut maze, from, to);
            marked[to.0 * height + to.1] = true;
            stack.push(to);
        } else {
            stack.pop();
        }
    }
    let mut closed = Vec::new();
    for x in 0..width {
        for y in 0..height {
            let cell = (x, y);
            for (to, open) in neighbors(&maze, cell)
                .into_iter()
                .filter_map(|(to, open)| Some((to?, open)))
            {
                if to > cell && !open {
                    closed.push((cell, to));
                }
            }
        }
    }
    shuffle(&mut closed, rng);
    let count = (closed.len() + 2) / 5;
    for (a, b) in closed.into_iter().take(count) {
        remove_wall(&mut maze, a, b);
    }
    maze
}

fn cell_center((x, y): Cell) -> Point {
    Point((x as f64 + 0.5) * CELL, (y as f64 + 0.5) * CELL)
}

fn topological_distances(maze: &Maze, cells: &[Cell]) -> Vec<Vec<u8>> {
    let cell_index = |(x, y): Cell| x * maze.h + y;
    cells
        .iter()
        .map(|&from| {
            let mut distance = vec![u8::MAX; cells.len()];
            let mut queue = std::collections::VecDeque::from([from]);
            distance[cell_index(from)] = 0;
            while let Some(cell) = queue.pop_front() {
                let next = distance[cell_index(cell)] + 1;
                for to in neighbors(maze, cell)
                    .into_iter()
                    .filter_map(|(to, open)| to.filter(|_| open))
                {
                    let j = cell_index(to);
                    if distance[j] == u8::MAX {
                        distance[j] = next;
                        queue.push_back(to);
                    }
                }
            }
            distance
        })
        .collect()
}

fn spawn(maze: &Maze, walls: &[Rect], count: usize, rng: &mut Rng) -> Option<Vec<Cell>> {
    let cells: Vec<_> = (0..maze.w)
        .flat_map(|x| (0..maze.h).map(move |y| (x, y)))
        .collect();
    let cell_index = |(x, y): Cell| x * maze.h + y;
    let distances = topological_distances(maze, &cells);
    let mut visible = vec![vec![None; cells.len()]; cells.len()];
    let mut best: Option<(i32, Vec<Cell>)> = None;
    let mut candidates = cells;
    for _ in 0..48 {
        shuffle(&mut candidates, rng);
        let mut seats = vec![candidates[0]];
        let mut total_excess = 0;
        while seats.len() < count {
            let mut choice: Option<((i32, i32), Cell)> = None;
            for &cell in &candidates {
                let i = cell_index(cell);
                let distance_to = |seat| i32::from(distances[i][cell_index(seat)]);
                let nearest = seats.iter().copied().map(distance_to).min().unwrap();
                if nearest < 3 {
                    continue;
                }
                let exposed = seats.iter().any(|&seat| {
                    let j = cell_index(seat);
                    let (a, b) = (i.min(j), i.max(j));
                    *visible[a][b].get_or_insert_with(|| {
                        let p = cell_center(cell);
                        first_wall(walls, p, cell_center(seat) - p, 0.0).is_none()
                    })
                });
                if exposed {
                    continue;
                }
                let sum: i32 = seats.iter().copied().map(distance_to).sum();
                let key = if count <= 4 {
                    let excess: i32 = seats
                        .iter()
                        .copied()
                        .map(distance_to)
                        .map(|d| (d - 6).max(0))
                        .sum();
                    (excess, sum)
                } else {
                    let nearest_in_space = seats
                        .iter()
                        .map(|&(x, y)| {
                            (x.abs_diff(cell.0).pow(2) + y.abs_diff(cell.1).pow(2)) as i32
                        })
                        .min()
                        .unwrap();
                    (-nearest_in_space, -nearest)
                };
                if choice.is_none_or(|(old, _)| key < old) {
                    choice = Some((key, cell));
                }
            }
            let Some((key, cell)) = choice else {
                break;
            };
            seats.push(cell);
            total_excess += key.0;
        }
        if seats.len() != count {
            continue;
        }
        if count > 4 || total_excess == 0 {
            return Some(seats);
        }
        if best
            .as_ref()
            .is_none_or(|(excess, _)| total_excess < *excess)
        {
            best = Some((total_excess, seats));
        }
    }
    best.map(|(_, seats)| seats)
}

pub fn setup(game: &mut Game, physics: Physics) {
    let mut rng = Rng::new(game.seed ^ 0x8621_0f23);
    // If a seeded maze cannot accommodate the whole field without initial
    // sightlines, generate another of the same fixed dimensions.
    let (maze, walls, seats) = loop {
        let maze = maze(WIDTH, HEIGHT, &mut rng);
        let walls = build_wall_segments(&maze, CELL);
        let rects: Vec<_> = walls.iter().copied().map(Rect::wall).collect();
        if let Some(seats) = spawn(&maze, &rects, game.tanks_count, &mut rng) {
            break (maze, walls, seats);
        }
    };
    let reachable = calc_reachable(&maze, seats[0].0, seats[0].1);
    let mut distances = vec![None; WIDTH * HEIGHT];
    for &(x, y) in &reachable.cells {
        distances[x * HEIGHT + y] = Some(calc_distances(&maze, x, y));
    }
    for (tank, &(x, y)) in game.tanks.iter_mut().zip(&seats) {
        let p = cell_center((x, y));
        tank.x = p.0;
        tank.y = p.1;
        let heading = rng.randrange(45) as f64 * TURN;
        tank.forward_speed = FORWARD;
        if physics == Physics::Compatible {
            tank.turn_speed = C::TANK_TURN_SPEED;
            tank.rotation = (heading / tank.turn_speed).round() * tank.turn_speed;
            tank.backup_speed = C::TANK_BACKUP_SPEED_BASE * CELL / 50.0;
        } else {
            tank.rotation = heading;
            tank.turn_speed = TURN;
            tank.backup_speed = FORWARD * 0.7;
        }
        tank.display_scale = BODY_SCALE;
    }
    game.scale = CELL;
    game.wall_half_t = HALF_WALL;
    game.wall_grid = Arc::new(WallGrid::new(&walls, HALF_WALL, CELL));
    game.walls = Arc::new(walls);
    game.dead_ends = Arc::new(find_dead_ends(
        &maze,
        &reachable.cells,
        C::MAXDEADENDPENALTY,
    ));
    game.maze = Arc::new(maze);
    game.reachable = Arc::new(reachable.cells);
    game.reachable_index = Arc::new(reachable.index);
    game.distances_for_maze = Arc::new(distances);
    game.tank_fields = seats
        .into_iter()
        .map(|(x, y)| (x as i64, y as i64))
        .collect();
    game.rng = rng;
}

pub struct ArenaPhysics {
    walls: Vec<Rect>,
    physics: Physics,
}

impl ArenaPhysics {
    pub fn new(game: &Game, physics: Physics) -> Self {
        Self {
            walls: game.walls.iter().copied().map(Rect::wall).collect(),
            physics,
        }
    }

    pub fn prepare(game: &mut Game, tick: u32) {
        game.settings_max_bullets = if tick >= 45 * FPS as u32 { 8 } else { 5 };
    }

    pub fn step(&self, game: &mut Game, tick: u32) {
        // Keep Killfield's clock, score and residual-bullet settlement. Supply
        // the arena-specific movement and swept contacts after that clock step.
        let mut bullets = std::mem::take(&mut game.bullets);
        let tanks = game.tanks.clone();
        for tank in &mut game.tanks {
            tank.forward = false;
            tank.backup = false;
            tank.turn_left = false;
            tank.turn_right = false;
            tank.fire = false;
        }
        let round = game.round_number;
        game.step();
        if game.round_number != round {
            return;
        }
        game.tanks = tanks;
        if game.frozen {
            game.bullets = bullets;
            return;
        }
        for tank in &mut game.tanks {
            tank.wall_sliding = false;
            tank.hit_something = false;
        }
        if self.physics == Physics::Compatible {
            for offset in 0..game.tanks_count {
                let seat = (tick as usize + offset) % game.tanks_count;
                if game.tanks[seat].alive {
                    Self::drive_compatible(game, seat);
                }
            }
        } else {
            for step in 0..STEPS {
                for offset in 0..game.tanks_count {
                    let seat = (tick as usize + step + offset) % game.tanks_count;
                    if game.tanks[seat].alive {
                        self.move_tank(&mut game.tanks, seat);
                    }
                }
            }
        }
        for seat in 0..game.tanks_count {
            self.fire(game, seat);
        }
        for bullet in &mut bullets {
            self.advance(game, bullet);
        }
        bullets.retain(|bullet| !bullet.removed);
        bullets.append(&mut game.bullets);
        game.bullets = bullets;
        for tank in &mut game.tanks {
            tank.bullets_fired = 0;
        }
        for bullet in &game.bullets {
            game.tanks[bullet.owner].bullets_fired += 1;
        }
    }

    fn drive_compatible(game: &mut Game, seat: usize) {
        let start = game.tanks[seat];
        // The published Killfield planner predicts this exact drive step.
        // Leave firing to the arena's muzzle and continuous-collision checks.
        game.tanks[seat].fire = false;
        tank_update(game, seat);
        let mut goal = game.tanks[seat];
        goal.fire = start.fire;
        goal.trigger_released = start.trigger_released;
        let displacement = Point::center(&goal) - Point::center(&start);
        let turn = (goal.rotation - start.rotation + 180.0).rem_euclid(360.0) - 180.0;
        let pose_at = |step: usize| {
            let f = step as f64 / STEPS as f64;
            Tank {
                x: start.x + displacement.0 * f,
                y: start.y + displacement.1 * f,
                rotation: start.rotation + turn * f,
                ..goal
            }
        };
        if (1..=STEPS).all(|step| body_contact(&pose_at(step), &game.tanks, seat).is_none()) {
            game.tanks[seat] = goal;
            return;
        }

        // Only when another hull lies in the path, clip the move and retain
        // safe rotation and tangent motion. Never push the opponent.
        let delta = displacement * (1.0 / STEPS as f64);
        let allowed = |pose: &Tank| {
            !any_side_hit(&game.wall_grid, pose) && body_contact(pose, &game.tanks, seat).is_none()
        };
        let mut pose = start;
        for step in 1..=STEPS {
            let mut rotated = pose;
            rotated.rotation = pose_at(step).rotation;
            if allowed(&rotated) {
                pose = rotated;
            }
            let shift = |pose: Tank, delta: Point| Tank {
                x: pose.x + delta.0,
                y: pose.y + delta.1,
                ..pose
            };
            let proposed = shift(pose, delta);
            let adjusted = if let Some(normal) = body_contact(&proposed, &game.tanks, seat) {
                shift(pose, delta - normal * delta.dot(normal).min(0.0))
            } else {
                proposed
            };
            if allowed(&adjusted) {
                pose = adjusted;
            }
        }
        pose.hit_something = true;
        pose.wall_sliding = goal.wall_sliding;
        game.tanks[seat] = pose;
    }

    fn move_tank(&self, tanks: &mut [Tank], seat: usize) {
        let mut tank = tanks[seat];
        let strength = |pressed, amount: Option<f64>| {
            if pressed {
                amount.unwrap_or(1.0).clamp(0.0, 1.0)
            } else {
                0.0
            }
        };
        let turn = strength(tank.turn_right, tank.turn_right_amount)
            - strength(tank.turn_left, tank.turn_left_amount);
        let velocity = tank.forward_speed * strength(tank.forward, tank.forward_amount)
            - tank.backup_speed * strength(tank.backup, tank.backup_amount);
        let old = tank.rotation;
        if turn != 0.0 {
            tank.rotation = (old + tank.turn_speed * turn / STEPS as f64).rem_euclid(360.0);
            if self.contact(&tank, tanks, seat).is_some() {
                tank.rotation = old;
            }
        }
        if velocity != 0.0 {
            let delta = heading(&tank) * (velocity / STEPS as f64);
            let start = tank;
            let trial = |v: Point| Tank {
                x: start.x + v.0,
                y: start.y + v.1,
                ..start
            };
            let proposed = trial(delta);
            if let Some(normal) = self.contact(&proposed, tanks, seat) {
                tank.hit_something = true;
                let tangent = delta - normal * delta.dot(normal).min(0.0);
                let mut sliding = trial(tangent);
                if tangent.squared() > SKIN && self.contact(&sliding, tanks, seat).is_none() {
                    sliding.wall_sliding = true;
                    sliding.hit_something = true;
                    tank = sliding;
                }
            } else {
                tank = proposed;
            }
        }
        tanks[seat] = tank;
    }

    fn contact(&self, tank: &Tank, tanks: &[Tank], seat: usize) -> Option<Point> {
        self.walls
            .iter()
            .find_map(|wall| wall.circle_contact(Point::center(tank)))
            .or_else(|| body_contact(tank, tanks, seat))
    }

    fn fire(&self, game: &mut Game, seat: usize) {
        let tank = game.tanks[seat];
        if !tank.alive || !tank.fire || !tank.trigger_released || !game.weapon_ready(seat) {
            return;
        }
        let start = Point::center(&tank);
        let forward = heading(&tank);
        let offset = forward * MUZZLE;
        if first_wall(&self.walls, start, offset, BULLET_RADIUS).is_some() {
            return;
        }
        game.tanks[seat].trigger_released = false;
        game.fire_weapon(seat);
        let shot = game.bullets.last_mut().unwrap();
        let muzzle = start + offset;
        let velocity = forward * (tank.forward_speed * 2.0 / C::BULLETHITCHECKINTERVALS as f64);
        (shot.x, shot.y) = (muzzle.0, muzzle.1);
        (shot.x_speed, shot.y_speed) = (velocity.0, velocity.1);
        // When the muzzle is already touching an opponent at body contact,
        // start the sweep in front of the shooter's hull, not beyond the target.
        if game.tanks.iter().enumerate().any(|(i, other)| {
            i != seat && other.alive && target_time(other, start, offset).is_some()
        }) {
            let lead = start + forward * BODY_HALF_L;
            (shot.x, shot.y) = (lead.0, lead.1);
        }
        shot.just_created = false;
    }

    fn advance(&self, game: &mut Game, shot: &mut Bullet) {
        shot.lifetime -= 1;
        let mut p = Point(shot.x, shot.y);
        let mut velocity = Point(shot.x_speed, shot.y_speed);
        let mut remaining = C::BULLETHITCHECKINTERVALS as f64;
        for _ in 0..12 {
            let travel = velocity * remaining;
            let wall = first_wall(&self.walls, p, travel, BULLET_RADIUS);
            let armed = shot.has_bounced && C::BULLETLIFETIME - shot.lifetime >= 3;
            let target = game
                .tanks
                .iter()
                .enumerate()
                .filter(|(seat, tank)| tank.alive && (*seat != shot.owner || armed))
                .filter_map(|(seat, tank)| Some((seat, target_time(tank, p, travel)?)))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((victim, _)) =
                target.filter(|(_, t)| wall.is_none_or(|hit| *t + SKIN < hit.time))
            {
                shot.removed = true;
                game.events.push(Event::Hit {
                    owner: shot.owner,
                    victim,
                });
                game.hit_records.push(HitRecord {
                    bullet_id: shot.id,
                    owner: shot.owner,
                    victim,
                    has_bounced: shot.has_bounced,
                });
                game.destroy_tank(victim);
                return;
            }
            let Some(hit) = wall else {
                p = p + travel;
                break;
            };
            p = p + travel * hit.time;
            if hit.x {
                velocity.0 = -velocity.0;
                p.0 += velocity.0.signum() * SKIN;
            }
            if hit.y {
                velocity.1 = -velocity.1;
                p.1 += velocity.1.signum() * SKIN;
            }
            remaining *= 1.0 - hit.time;
            shot.has_bounced = true;
            game.events.push(Event::Bounce(shot.id));
            if remaining <= SKIN {
                break;
            }
        }
        (shot.x, shot.y) = (p.0, p.1);
        (shot.x_speed, shot.y_speed) = (velocity.0, velocity.1);
        shot.removed = shot.lifetime <= 0;
    }
}

fn heading(tank: &Tank) -> Point {
    let (sin, cos) = ((tank.rotation - 90.0) * DEG).sin_cos();
    Point(cos, sin)
}

fn axes(tank: &Tank) -> [Point; 2] {
    let forward = heading(tank);
    [Point(-forward.1, forward.0), forward]
}

fn tank_contact(a: &Tank, b: &Tank) -> Option<Point> {
    let delta = Point::center(a) - Point::center(b);
    if delta.squared() > (WALL_RADIUS * 2.0).powi(2) {
        return None;
    }
    let (a, b) = (axes(a), axes(b));
    let extent = |basis: [Point; 2], axis: Point| {
        axis.dot(basis[0]).abs() * BODY_HALF_W + axis.dot(basis[1]).abs() * BODY_HALF_L
    };
    let mut best = (f64::INFINITY, Point(0.0, 0.0));
    for axis in a.into_iter().chain(b) {
        let side = delta.dot(axis);
        let penetration = extent(a, axis) + extent(b, axis) - side.abs();
        if penetration <= SKIN {
            return None;
        }
        if penetration < best.0 {
            best = (penetration, axis * if side >= 0.0 { 1.0 } else { -1.0 });
        }
    }
    Some(best.1)
}

fn body_contact(tank: &Tank, tanks: &[Tank], seat: usize) -> Option<Point> {
    tanks
        .iter()
        .enumerate()
        .filter(|(index, other)| *index != seat && other.alive)
        .find_map(|(_, other)| tank_contact(tank, other))
}

fn target_time(tank: &Tank, origin: Point, travel: Point) -> Option<f64> {
    let [right, forward] = axes(tank);
    let place = origin - Point::center(tank);
    let local = Point(place.dot(right), place.dot(forward));
    let delta = Point(travel.dot(right), travel.dot(forward));
    let hull = Rect {
        min: Point(-BODY_HALF_W, -BODY_HALF_L),
        max: Point(BODY_HALF_W, BODY_HALF_L),
    };
    let barrel_w = BODY_SCALE * C::TANK_SHAPE_BARREL_HALF_WIDTH;
    let barrel = Rect {
        min: Point(-barrel_w, BODY_HALF_L),
        max: Point(barrel_w, MUZZLE),
    };
    [hull, barrel]
        .into_iter()
        .filter_map(|rect| trace(rect.inflate(BULLET_RADIUS), local, delta).map(|hit| hit.time))
        .min_by(f64::total_cmp)
}

#[derive(Clone, Copy)]
struct Impact {
    time: f64,
    x: bool,
    y: bool,
}

fn first_wall(walls: &[Rect], p: Point, delta: Point, radius: f64) -> Option<Impact> {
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

fn trace(rect: Rect, p: Point, delta: Point) -> Option<Impact> {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed_mazes_are_seeded_connected_and_spawn_without_sightlines() {
        for count in 2..=10 {
            for seed in (0..16).chain([12_345, u32::MAX]) {
                let mut first = Game::new(seed, count);
                let mut second = first.clone();
                setup(&mut first, Physics::Refined);
                setup(&mut second, Physics::Compatible);
                let maze = &first.maze;
                assert_eq!((maze.w, maze.h, first.scale), (12, 9, 80.0));
                assert_eq!(first.reachable.len(), maze.w * maze.h);
                assert_eq!(first.walls, second.walls);
                assert_eq!(first.tank_fields, second.tank_fields);
                let spawns: Vec<_> = first
                    .tank_fields
                    .iter()
                    .map(|&(x, y)| (x as usize, y as usize))
                    .collect();
                let walls: Vec<_> = first.walls.iter().copied().map(Rect::wall).collect();
                let cells: Vec<_> = (0..maze.w)
                    .flat_map(|x| (0..maze.h).map(move |y| (x, y)))
                    .collect();
                let distances = topological_distances(maze, &cells);
                for (index, &(x, y)) in spawns.iter().enumerate() {
                    for &(other_x, other_y) in &spawns[index + 1..] {
                        let distance = distances[x * maze.h + y][other_x * maze.h + other_y];
                        assert!(distance >= 3);
                        if count == 2 {
                            assert!(distance <= 6);
                        }
                        let start = cell_center((x, y));
                        assert!(first_wall(
                            &walls,
                            start,
                            cell_center((other_x, other_y)) - start,
                            0.0
                        )
                        .is_some());
                    }
                }
            }
        }
    }

    #[test]
    fn head_on_tanks_block_and_walls_allow_a_tangential_slide() {
        let mut game = Game::new(923, 2);
        setup(&mut game, Physics::Compatible);
        game.wall_grid = Arc::new(WallGrid::new(&[], HALF_WALL, CELL));
        let physics = ArenaPhysics {
            walls: Vec::new(),
            physics: Physics::Compatible,
        };
        for (i, tank) in game.tanks.iter_mut().enumerate() {
            tank.x = 180.0 + 40.0 * i as f64;
            tank.y = 210.0;
            tank.rotation = if i == 0 { 90.0 } else { 270.0 };
            tank.forward = true;
        }
        for tick in 0..12 {
            physics.step(&mut game, tick);
            assert!(game.tanks[1].x - game.tanks[0].x >= BODY_HALF_L * 2.0 - SKIN);
            assert!(tank_contact(&game.tanks[0], &game.tanks[1]).is_none());
        }
        let physics = ArenaPhysics {
            walls: vec![Rect::wall([230.0, 120.0, 230.0, 300.0])],
            physics: Physics::Refined,
        };
        game.tanks[0].x = 230.0 - HALF_WALL - WALL_RADIUS - 0.1;
        game.tanks[0].y = 170.0;
        game.tanks[0].rotation = 135.0;
        game.tanks[1].y = 400.0;
        physics.step(&mut game, 12);
        assert!(game.tanks[0].x <= 230.0 - HALF_WALL - WALL_RADIUS);
        assert!(game.tanks[0].y > 174.0);
    }

    #[test]
    fn planner_compatible_drive_recovers_the_recorded_wall_tip_stall() {
        let wall = [80.0, 80.0, 160.0, 80.0];
        let mut game = Game::new(1_465_190_912, 2);
        setup(&mut game, Physics::Compatible);
        game.wall_grid = Arc::new(WallGrid::new(&[wall], HALF_WALL, CELL));
        let orig = Point(55.94505817400933, 73.05033440488141);
        game.tanks[0].x = orig.0;
        game.tanks[0].y = orig.1;
        game.tanks[0].rotation = 328.0;
        game.tanks[0].backup = true;
        game.tanks[1].x = 550.0;
        game.tanks[1].y = 500.0;
        let old = ArenaPhysics {
            walls: vec![Rect::wall(wall)],
            physics: Physics::Refined,
        };
        let mut before = game.tanks.clone();
        before[0].backup_speed = FORWARD * 0.7;
        for _ in 0..STEPS {
            old.move_tank(&mut before, 0);
        }
        assert!((Point::center(&before[0]) - orig).squared() < 0.25);
        ArenaPhysics::drive_compatible(&mut game, 0);
        assert!((Point::center(&game.tanks[0]) - orig).squared() > 1.0);
        assert!(!any_side_hit(&game.wall_grid, &game.tanks[0]));
    }

    #[test]
    fn muzzle_clips_near_walls_and_swept_bullets_reflect_multiple_times() {
        let mut game = Game::new(2, 2);
        setup(&mut game, Physics::Compatible);
        game.tanks[0].x = 125.0;
        game.tanks[0].y = 110.0;
        game.tanks[0].rotation = 90.0;
        game.tanks[0].fire = true;
        game.tanks[1].x = 190.0;
        game.tanks[1].y = 110.0;
        let physics = ArenaPhysics {
            walls: vec![Rect::wall([150.0, 20.0, 150.0, 200.0])],
            physics: Physics::Compatible,
        };
        physics.fire(&mut game, 0);
        assert!(game.bullets.is_empty());

        game.tanks[0].x = 50.0;
        physics.fire(&mut game, 0);
        let mut bullet = game.bullets.pop().unwrap();
        assert!((bullet.x_speed * C::BULLETHITCHECKINTERVALS as f64 - 2.0 * FORWARD).abs() < SKIN);
        bullet.x = 118.0;
        bullet.x_speed = 20.0;
        physics.advance(&mut game, &mut bullet);
        assert!(bullet.has_bounced && bullet.x < 144.0);
        assert!(game.tanks[1].alive);

        let physics = ArenaPhysics {
            walls: vec![
                Rect::wall([60.0, 20.0, 60.0, 200.0]),
                Rect::wall([150.0, 20.0, 150.0, 200.0]),
            ],
            physics: Physics::Compatible,
        };
        game.events.clear();
        bullet.x = 100.0;
        bullet.x_speed = 45.0;
        physics.advance(&mut game, &mut bullet);
        assert!(
            game.events
                .iter()
                .filter(|e| matches!(e, Event::Bounce(_)))
                .count()
                >= 2
        );
        assert!((66.0..144.0).contains(&bullet.x));
        ArenaPhysics::prepare(&mut game, 45 * FPS as u32 - 1);
        assert_eq!(game.settings_max_bullets, 5);
        ArenaPhysics::prepare(&mut game, 45 * FPS as u32);
        assert_eq!(game.settings_max_bullets, 8);
    }
}
