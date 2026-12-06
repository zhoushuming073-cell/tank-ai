//! Free-for-all harness for the DeepSeek-V4.1-Flash contestant.
//!
//! The ladder that matters is the melee one: 3–10 tanks on one map, scored by
//! elimination order. The plugin declares protocol v1, so `arena/src/melee.rs`
//! hands it a *projection*: `tanks = [me, locked_target]`, every foreign bullet
//! folded onto owner `1`, and `seat = 0`. This test rebuilds that projection
//! byte for byte (see `locked_target` and the `VERSION` branch in
//! `arena/src/melee.rs`) so the contestant is scored on exactly the view it
//! will get on the night, not on a rosier one.
//!
//! ```text
//! SEATS=10 SEEDS=4 cargo test --release --test deepseek_melee -- --ignored --nocapture
//! ```

pub use tank_ai::{Action, Bot, BulletView, Observation, TankView};

use tank_ai::{MatchUpdate, Physics, Rules};

#[path = "../contestants/deepseek-v4.1-flash/bot.rs"]
mod mine;
#[path = "../contestants/gpt-6.2/bot.rs"]
mod rival;

const RULES: Rules = Rules {
    timed: false,
    physics: Physics::Compatible,
};

fn env_u32(name: &str, fallback: u32) -> u32 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(fallback)
}

/// The host's target lock: keep the current target while it lives, otherwise
/// take the nearest survivor.
fn locked_target(view: &Observation<'_>, seat: usize, current: &mut Option<usize>) -> usize {
    if let Some(target) = *current {
        if view.tanks[target].alive {
            return target;
        }
    }
    let me = view.tanks[seat];
    let nearest = view
        .tanks
        .iter()
        .enumerate()
        .filter(|(index, other)| *index != seat && other.alive)
        .min_by(|(_, a), (_, b)| {
            let d = |x: f64, y: f64| (x - me.x).powi(2) + (y - me.y).powi(2);
            d(a.x, a.y).total_cmp(&d(b.x, b.y))
        })
        .map(|(index, _)| index);
    let target = nearest.unwrap_or(if seat == 0 { 1 } else { 0 });
    *current = Some(target);
    target
}

struct Game {
    seat: usize,
    points: f64,
    kills: u32,
    self_kills: u32,
    my_death: u32,
    survivor: bool,
    deaths: Vec<(u32, usize, usize)>,
    /// Frames with a non-zero throttle where the hull still did not move.
    stalled: u32,
    /// Frames with a non-zero throttle, moving or not.
    driving: u32,
}

/// One 10-tank round under the competitive rules, with every contestant on the
/// v1 projection the host actually sends.
fn run(seed: u32, seats: usize, my_seat: usize) -> Game {
    let cap = env_u32("CAP", 6000);
    let mut bots: Vec<Box<dyn Bot>> = (0..seats)
        .map(|seat| {
            if seat == my_seat {
                Box::new(mine::DeepSeekV41Flash::new()) as Box<dyn Bot>
            } else {
                Box::new(rival::Gpt62::new()) as Box<dyn Bot>
            }
        })
        .collect();
    let ready = vec![true; seats];
    let mut targets: Vec<Option<usize>> = vec![None; seats];
    let mut deaths: Vec<(u32, usize, usize)> = Vec::new();
    let mut points = 0.0f64;
    let mut kills = 0u32;
    let mut self_kills = 0u32;
    // "Throttle non-zero, hull did not move": the diagnostic `GAME_RULES.md`
    // asks for, because it separates a navigation bug from a blocked lane.
    let mut stalled = 0u32;
    let mut driving = 0u32;
    let mut previous: Option<(f64, f64)> = None;
    let outcome = tank_ai::melee::play_controlled(
        seed,
        &ready,
        RULES,
        |view, actions| {
            for seat in 0..seats {
                if !view.tanks[seat].alive {
                    continue;
                }
                let target = locked_target(view, seat, &mut targets[seat]);
                let tanks = [view.tanks[seat], view.tanks[target]];
                let bullets: Vec<BulletView> = view
                    .bullets
                    .iter()
                    .map(|bullet| BulletView {
                        owner: usize::from(bullet.owner != seat),
                        ..*bullet
                    })
                    .collect();
                let projected = Observation {
                    seat: 0,
                    tanks: &tanks,
                    bullets: &bullets,
                    ..*view
                };
                by_seat(&mut bots, seat, &projected, &mut actions[seat]);
                if seat == my_seat {
                    let me = view.tanks[seat];
                    let (throttle, _, _) = actions[seat].unwrap_or(Action::IDLE).components();
                    if let Some((px, py)) = previous {
                        if throttle != 0 {
                            driving += 1;
                            let moved = ((me.x - px).powi(2) + (me.y - py).powi(2)).sqrt();
                            if moved < 1.0 {
                                stalled += 1;
                            }
                        }
                    }
                    previous = Some((me.x, me.y));
                }
            }
        },
        |update| {
            match update {
                MatchUpdate::Frame(frame) => {
                    if frame.tick >= cap {
                        return Err(frame.tick);
                    }
                }
                MatchUpdate::Hit(hit) => {
                    deaths.push((hit.tick, hit.owner, hit.victim));
                    if hit.owner == my_seat {
                        if hit.victim == my_seat {
                            self_kills += 1;
                        } else {
                            kills += 1;
                            points += 0.5;
                        }
                    }
                }
            }
            Ok(())
        },
    );
    let (eliminated, capped) = match outcome {
        Ok(result) => (result.eliminated_at, false),
        Err(_) => (vec![None; seats], true),
    };
    // `eliminated_at` only learns about engines that report `Event::Destroy`;
    // the hit trail is the ground truth for who left when, so prefer it and
    // fall back to the engine's bookkeeping only for seats with no hit.
    let mut death_tick: Vec<Option<u32>> = vec![None; seats];
    for &(tick, _, victim) in &deaths {
        let slot = &mut death_tick[victim];
        if slot.is_none_or(|seen: u32| tick < seen) {
            *slot = Some(tick);
        }
    }
    for seat in 0..seats {
        if death_tick[seat].is_none() {
            death_tick[seat] = eliminated.get(seat).copied().flatten();
        }
    }
    let eliminated = death_tick;
    let my_death = eliminated.get(my_seat).copied().flatten();
    let survivor = my_death.is_none();
    for seat in 0..seats {
        if seat == my_seat {
            continue;
        }
        let theirs = eliminated.get(seat).copied().flatten();
        points += match (my_death, theirs) {
            (None, _) => 1.0,
            // "Each opponent you outlast is worth 1": they died first.
            (Some(mine), Some(theirs)) if theirs < mine => 1.0,
            (Some(mine), Some(theirs)) if theirs == mine => 0.5,
            _ => 0.0,
        };
    }
    points -= 0.5 * self_kills as f64;
    let _ = capped;
    Game {
        seat: my_seat,
        points,
        kills,
        self_kills,
        my_death: my_death.unwrap_or(u32::MAX),
        survivor,
        deaths,
        stalled,
        driving,
    }
}

/// `Box<dyn Bot>` cannot be indexed mutably while borrowed twice, so the seat
/// lookup is a take/put dance with a placeholder.
fn by_seat(
    bots: &mut Vec<Box<dyn Bot>>,
    seat: usize,
    view: &Observation<'_>,
    slot: &mut Option<Action>,
) {
    struct Idle;
    impl Bot for Idle {
        fn decide(&mut self, _: &Observation<'_>) -> Action {
            Action::IDLE
        }
    }
    let bot = std::mem::replace(&mut bots[seat], Box::new(Idle));
    let mut bot = bot;
    *slot = Some(bot.decide(view));
    bots[seat] = bot;
}

/// The headline: average melee points and survival rate over `SEEDS` maps with
/// the contestant in every seat position.
#[test]
#[ignore]
fn melee_ladder_points() {
    let seats = env_u32("SEATS", 10) as usize;
    let seeds = env_u32("SEEDS", 4);
    let mut total = 0.0;
    let mut games = 0;
    let mut survived = 0;
    let mut kills = 0;
    let mut self_kills = 0;
    let mut stalled = 0;
    let mut driving = 0;
    for round in 0..seeds {
        for seat in 0..seats {
            let seed = 21_000 + round * 100 + seat as u32;
            let game = run(seed, seats, seat);
            let points = game.points;
            let survived_here = game.survivor;
            println!(
                "seed{seed} seat{seat}: {:+.1} pts, died t{}, kills {}, self {}, stalled {}/{}",
                points, game.my_death, game.kills, game.self_kills, game.stalled, game.driving
            );
            total += points;
            games += 1;
            survived += u32::from(survived_here);
            kills += game.kills;
            self_kills += game.self_kills;
            stalled += game.stalled;
            driving += game.driving;
        }
    }
    let per = total / games as f64;
    println!(
        "{seats}-tank melee: {games} games, {:.2} pts/game (max {}), survived {}/{} ({:.0}%), kills {}, self-kills {}, stalled {}/{} driving frames",
        per,
        seats - 1,
        survived,
        games,
        survived as f64 * 100.0 / games as f64,
        kills,
        self_kills,
        stalled,
        driving.max(1)
    );
}

/// Who ends these games, and whose bullets do it?
#[test]
#[ignore]
fn melee_death_causes() {
    let seats = env_u32("SEATS", 10) as usize;
    let seeds = env_u32("SEEDS", 2);
    for round in 0..seeds {
        let seed = 31_000 + round;
        let game = run(seed, seats, 0);
        let trail = game
            .deaths
            .iter()
            .map(|&(tick, owner, victim)| {
                if owner == victim {
                    format!("t{tick} s{victim} self")
                } else {
                    format!("t{tick} s{victim}<-s{owner}")
                }
            })
            .collect::<Vec<_>>()
            .join(", ");
        println!(
            "seed{seed}: {:.1} pts, died t{}, kills {}, self {}, trail {trail}",
            game.points, game.my_death, game.kills, game.self_kills
        );
    }
}

/// Tick-by-tick trace of one melee round for the contested seat. `SEED`,
/// `SEAT`, `SEATS` and `FROM` select the game and the tail of the log.
#[test]
#[ignore]
fn melee_trace() {
    let seats = env_u32("SEATS", 10) as usize;
    let seed = env_u32("SEED", 21_002);
    let my_seat = env_u32("SEAT", 2) as usize;
    let from = env_u32("FROM", 0);
    let cap = env_u32("CAP", 3000);
    let mut bots: Vec<Box<dyn Bot>> = (0..seats)
        .map(|seat| {
            if seat == my_seat {
                Box::new(mine::DeepSeekV41Flash::new()) as Box<dyn Bot>
            } else {
                Box::new(rival::Gpt62::new()) as Box<dyn Bot>
            }
        })
        .collect();
    let ready = vec![true; seats];
    let mut targets: Vec<Option<usize>> = vec![None; seats];
    let _ = tank_ai::melee::play_controlled(
        seed,
        &ready,
        RULES,
        |view, actions| {
            for seat in 0..seats {
                if !view.tanks[seat].alive {
                    continue;
                }
                let target = locked_target(view, seat, &mut targets[seat]);
                let tanks = [view.tanks[seat], view.tanks[target]];
                let bullets: Vec<BulletView> = view
                    .bullets
                    .iter()
                    .map(|bullet| BulletView {
                        owner: usize::from(bullet.owner != seat),
                        ..*bullet
                    })
                    .collect();
                let projected = Observation {
                    seat: 0,
                    tanks: &tanks,
                    bullets: &bullets,
                    ..*view
                };
                by_seat(&mut bots, seat, &projected, &mut actions[seat]);
                if seat == my_seat && view.tick >= from {
                    let me = view.tanks[seat];
                    let them = view.tanks[target];
                    let (throttle, turn, fire) =
                        actions[seat].unwrap_or(Action::IDLE).components();
                    let in_flight = view.bullets.len();
                    let incoming = view.bullets.iter().filter(|b| b.owner != seat).count();
                    println!(
                        "t{:>4} me({:6.1},{:6.1},{:5.1}) tgt{:2}({:6.1},{:6.1}) act({throttle},{turn},{fire}) bullets {in_flight}/{incoming} alive {}",
                        view.tick,
                        me.x,
                        me.y,
                        me.rotation,
                        target,
                        them.x,
                        them.y,
                        view.tanks.iter().filter(|t| t.alive).count()
                    );
                }
            }
        },
        |update| {
            match update {
                MatchUpdate::Frame(frame) => {
                    if frame.tick >= cap {
                        return Err(frame.tick);
                    }
                }
                MatchUpdate::Hit(hit) => println!(
                    "  >>> HIT t{} owner{} -> victim{}",
                    hit.tick, hit.owner, hit.victim
                ),
            }
            Ok(())
        },
    );
}
