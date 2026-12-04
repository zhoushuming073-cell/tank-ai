use super::*;
use kf_engine::duel::apply_duel_action;
use kf_engine::game::{bullet_update, Bullet, Event};

fn fixture(walls: &[[f64; 4]]) -> Game {
    let mut g = Game::new(432, 2);
    g.scale = 50.;
    g.wall_half_t = 1.;
    g.walls = Arc::new(walls.to_vec());
    g.wall_grid = Arc::new(WallGrid::new(&g.walls, g.wall_half_t, g.scale));
    let t = &mut g.tanks[0];
    t.x = 50.;
    t.y = 50.;
    t.rotation = 0.;
    t.display_scale = 0.275;
    t.forward_speed = 4.;
    t.backup_speed = 2.5;
    t.turn_speed = 10.;
    g.tanks[1].alive = false;
    g
}

fn view(t: Tank) -> TankView {
    TankView {
        x: t.x,
        y: t.y,
        rotation: t.rotation,
        alive: t.alive,
        display_scale: t.display_scale,
        forward_speed: t.forward_speed,
        backup_speed: t.backup_speed,
        turn_speed: t.turn_speed,
        trigger_released: t.trigger_released,
        bullets_fired: t.bullets_fired,
    }
}
fn board(g: &Game) -> Board {
    Board::new(&Observation {
        tick: 0,
        seat: 0,
        map_width: 4,
        map_height: 4,
        scale: g.scale,
        wall_half_t: g.wall_half_t,
        walls: &g.walls,
        tanks: &[view(g.tanks[0]), view(g.tanks[1])],
        bullets: &[],
        max_bullets: 5,
    })
}
fn compare_step(g: &mut Game, b: &mut Board, start: Tank, drive: i8, turn: i8) -> Tank {
    // The oracle receives the public action through the referee's action decoder.
    apply_duel_action(g, 0, (((drive + 1) * 3 + turn + 1) * 2) as u16);
    tank_update(g, 0);
    let expected = g.tanks[0];
    for _ in 0..2 {
        // cold path and identical cached query
        let predicted = next_pose(b, start, drive, turn);
        assert_eq!(
            (predicted.x, predicted.y, predicted.rotation),
            (expected.x, expected.y, expected.rotation)
        );
        assert_eq!(
            (predicted.wall_sliding, predicted.hit_something),
            (expected.wall_sliding, expected.hit_something)
        );
    }
    expected
}
#[test]
fn snapping_matches_engine() {
    let mut g = fixture(&[]);
    let mut b = board(&g);
    for angle in [
        -185., -180., -175., -5.000001, -5., -4.999999, 0., 4.999999, 5., 5.000001, 11.25, 175.,
        180., 355., 359., 360.,
    ] {
        for turn in [-1, 0, 1] {
            g.tanks[0].rotation = angle;
            let initial = observed(&view(g.tanks[0]));
            let end = compare_step(&mut g, &mut b, initial, 0, turn);
            if angle == 5. && turn == -1 {
                assert_eq!(end.rotation, 0.);
            }
        }
    }
}

#[test]
fn nine_actions_across_open_floor_wall_and_corner() {
    let horizontal = [0., 100., 100., 100.];
    let vertical = [100., 0., 100., 100.];
    for (walls, origin) in [
        (vec![], (50., 50.)),
        (vec![vertical], (84., 55.)),
        (vec![horizontal, vertical], (84., 84.)),
    ] {
        let mut g = fixture(&walls);
        let mut b = board(&g);
        let mut slid = false;
        let mut blocked = false;
        for angle in [0., 5., 44., 80., 90., 125., 135., 180., 270., 355.] {
            for drive in -1..=1 {
                for turn in -1..=1 {
                    g.tanks[0].x = origin.0;
                    g.tanks[0].y = origin.1;
                    g.tanks[0].rotation = angle;
                    let mut state = observed(&view(g.tanks[0]));
                    for _ in 0..12 {
                        let end = compare_step(&mut g, &mut b, state, drive, turn);
                        state = next_pose(&mut b, state, drive, turn);
                        slid |= end.wall_sliding;
                        blocked |= end.hit_something;
                    }
                }
            }
        }
        if walls.is_empty() {
            assert!(!slid && !blocked);
        } else {
            assert!(slid && blocked);
        }
    }
}

#[test]
fn barrel_hull_and_rotated_empty_space() {
    let g = fixture(&[]);
    for angle in [0., 5., 90., 135., -37., 180.] {
        for scale in [0.14, 0.275, 0.62] {
            let t = Tank {
                rotation: angle,
                display_scale: scale,
                ..g.tanks[0]
            };
            for (x, y, inside) in [
                (0., -53., true),
                (8., -54., true),
                (9., -52., false),
                (29., 39., true),
                (-29., -39., true),
                (31., 0., false),
                (0., 41., false),
                (0., -56., false),
            ] {
                let point = t.local_to_global(x, y);
                assert_eq!(hits(&t, point), inside);
                assert_eq!(hits(&t, point), t.point_in_shape(point.0, point.1));
            }
        }
    }
}

#[test]
fn muzzle_creation_then_straight_single_and_multiple_bounces() {
    for rotation in [90., 45., -10.] {
        let mut g = fixture(&[
            [0., 0., 100., 0.],
            [0., 100., 100., 100.],
            [0., 0., 0., 100.],
            [100., 0., 100., 100.],
        ]);
        g.tanks[0].rotation = rotation;
        let mut r = Ray::shot((50., 50.), rotation - 90., g.scale);
        apply_duel_action(&mut g, 0, 9); // stationary, fire pressed
        g.step();
        let fresh = g.bullets[0];
        assert_eq!(r.p, (fresh.x, fresh.y));
        assert_eq!(r.v, (fresh.x_speed, fresh.y_speed));
        // Keep the projectile in flight to compare the entire trajectory.
        g.tanks[0].alive = false;
        let mut bounces = 0;
        for tick in 0..180 {
            g.events.clear();
            bullet_update(&mut g, 0);
            r.step(&g.wall_grid);
            let real = g.bullets[0];
            assert_eq!(
                (r.p, r.v, r.bounced),
                (
                    (real.x, real.y),
                    (real.x_speed, real.y_speed),
                    real.has_bounced
                )
            );
            if tick == 0 {
                assert!(!r.bounced);
            }
            bounces += g
                .events
                .iter()
                .filter(|e| matches!(e, Event::Bounce(_)))
                .count();
        }
        assert!(bounces >= 2);
    }
}

fn endpoint_case(
    walls: &[[f64; 4]],
    start: Point,
    vel: Point,
    angle: f64,
    local: Point,
    victim: usize,
    already_bounced: bool,
    expected: bool,
) {
    let mut g = fixture(walls);
    let mut ray = Ray {
        p: start,
        v: vel,
        bounced: already_bounced,
    };
    ray.step(&g.wall_grid);
    let t = &mut g.tanks[victim];
    t.alive = true;
    t.rotation = angle;
    t.x = 0.;
    t.y = 0.;
    let offset = t.local_to_global(local.0, local.1);
    t.x = ray.p.0 - offset.0;
    t.y = ray.p.1 - offset.1;
    let forecast = if victim == 0 {
        self_hit(&ray, t)
    } else {
        hits(t, ray.p)
    };
    g.bullets.push(Bullet {
        id: 1,
        owner: 0,
        x: start.0,
        y: start.1,
        x_speed: vel.0,
        y_speed: vel.1,
        lifetime: 250,
        deadly: 0,
        removed: false,
        just_created: false,
        has_bounced: already_bounced,
        injected: false,
    });
    bullet_update(&mut g, 0);
    assert_eq!(forecast, expected);
    assert_eq!(!g.tanks[victim].alive, forecast);
    assert_eq!(ray.bounced, g.bullets[0].has_bounced);
    assert_eq!(ray.p, (g.bullets[0].x, g.bullets[0].y));
}
#[test]
fn ricochet_owner_immunity_and_frame_endpoint() {
    let corner = [[100., 0., 100., 100.], [0., 100., 100., 100.]];
    for angle in [0., 90., -45., 135.] {
        for local in [(20., 18.), (0., -53.)] {
            endpoint_case(&corner, (97., 97.), (1., 1.), angle, local, 0, false, true);
            endpoint_case(&[], (30., 30.), (0.6, 0.), angle, local, 0, false, false);
            endpoint_case(&[], (30., 30.), (0.6, 0.), angle, local, 1, false, true);
        }
        endpoint_case(
            &corner,
            (97., 97.),
            (1., 1.),
            angle,
            (14., -51.),
            0,
            false,
            false,
        );
    }
    // The endpoint is just beyond the hull; earlier substeps passed inside.
    endpoint_case(&[], (30., 30.), (0.6, 0.), 0., (32., 0.), 0, true, false);
}

#[test]
fn shallow_overlap_separates_before_turning() {
    let mut g = fixture(&[[100., 0., 100., 100.]]);
    g.tanks[0].x = 90.8;
    let initial = observed(&view(g.tanks[0]));
    assert!(kf_engine::game::any_side_hit(&g.wall_grid, &initial));
    let mut b = board(&g);
    let end = compare_step(&mut g, &mut b, initial, 0, -1);
    assert_ne!(end.x, initial.x);
    assert!(!kf_engine::game::any_side_hit(&g.wall_grid, &end));
}

#[test]
fn cached_shot_stops_at_first_owner_hit() {
    for angle in [0., 45., 90., 135., 180.] {
        let mut g = fixture(&[
            [0., 0., 100., 0.],
            [0., 100., 100., 100.],
            [0., 0., 0., 100.],
            [100., 0., 100., 100.],
        ]);
        g.tanks[0].rotation = angle;
        let shooter = observed(&view(g.tanks[0]));
        let mut b = board(&g);
        let target = Tank {
            x: 160.,
            y: 160.,
            ..shooter
        };
        let targets = Targets::predict(&mut b, target, None);
        assert_eq!(quality(&mut b, shooter, &targets), 0.);
        let slot = pose_hash(shooter.x, shooter.y, shooter.rotation) % b.traces.len();
        let trace = b.traces[slot].as_ref().unwrap();
        g.fire_weapon(0);
        g.step(); // consume creation frame
        let mut count = 0;
        for _ in 0..FLIGHT {
            bullet_update(&mut g, 0);
            if !g.tanks[0].alive {
                break;
            }
            assert_eq!(trace.endpoints[count], (g.bullets[0].x, g.bullets[0].y));
            count += 1;
        }
        assert!(!g.tanks[0].alive);
        assert_eq!(count, trace.len);
    }
}
