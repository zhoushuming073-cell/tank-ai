//! Strength harness for the DeepSeek-V4.1-Flash contestant under the *current*
//! competitive rules (`timed: false`, `physics: Compatible`).
//!
//! `--smoke` and `--smoke-ffa` only exercise the legacy ruleset, so the only
//! honest way to score the plugin before shipping is to drive
//! `tank_ai::play_controlled` the way `series.rs` does, with the same
//! `Rules { timed: false, physics: Physics::Compatible }`.
//!
//! Run with:
//!
//! ```text
//! cargo test --test deepseek_sparring -- --ignored --nocapture
//! ```
//!
//! `SEEDS` overrides the map count, `CAP` the stalemate tick budget.

use std::time::Instant;

// Both contestant sources import `Action`, `Bot`, `Observation` and `TankView`
// from their crate root, so the test crate root has to export the same names
// that `src/bin/*.rs` does.
pub use tank_ai::{Action, Bot, BulletView, Observation, TankView};

use tank_ai::{MatchUpdate, Physics, ResultKind, Rules};

#[path = "../contestants/deepseek-v4.1-flash/bot.rs"]
mod mine;

/// A rival that never does anything, to measure offence in isolation.
struct Frozen;

impl Bot for Frozen {
    fn decide(&mut self, _: &Observation<'_>) -> Action {
        Action::IDLE
    }
}
#[path = "../contestants/gpt-6.2/bot.rs"]
mod rival;

const RULES: Rules = Rules {
    timed: false,
    physics: Physics::Compatible,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Verdict {
    Win,
    Loss,
    Draw,
}

#[derive(Default)]
struct Tally {
    win: u32,
    loss: u32,
    draw: u32,
    ticks: u64,
    capped: u32,
    my_fires: u32,
    their_fires: u32,
    my_hits: u32,
    their_hits: u32,
    self_kills: u32,
}

impl Tally {
    fn record(&mut self, verdict: Verdict, ticks: u32, capped: bool) {
        match verdict {
            Verdict::Win => self.win += 1,
            Verdict::Loss => self.loss += 1,
            Verdict::Draw => self.draw += 1,
        }
        self.ticks += u64::from(ticks);
        self.capped += u32::from(capped);
    }

    fn games(&self) -> u32 {
        self.win + self.loss + self.draw
    }

    fn summary(&self, label: &str) -> String {
        let games = self.games().max(1);
        format!(
            "{label}: {}W {}L {}D  ({:.1}% win, {:.1}% loss)  avg {} ticks, {} stalled at cap, fires {}:{} hits {}:{} self-kills {}",
            self.win,
            self.loss,
            self.draw,
            self.win as f64 * 100.0 / games as f64,
            self.loss as f64 * 100.0 / games as f64,
            self.ticks / u64::from(games),
            self.capped,
            self.my_fires,
            self.their_fires,
            self.my_hits,
            self.their_hits,
            self.self_kills,
        )
    }
}

fn cap() -> u32 {
    std::env::var("CAP")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(7500)
}

/// Plays `my` as one seat against `them` on the other, on the rules the ladder
/// uses. Seat is not fixed: the real series swaps seats on every map seed, and
/// a bot that only wins as seat 0 is broken.
fn duel(
    seed: u32,
    my_seat: usize,
    my: &mut mine::DeepSeekV41Flash,
    them: &mut dyn Bot,
) -> (Verdict, u32, bool) {
    let mut ticks = 0u32;
    let limit = cap();
    let mut my_fires = 0u32;
    let mut their_fires = 0u32;
    let mut my_hits = 0u32;
    let mut their_hits = 0u32;
    let mut self_kills = 0u32;
    let outcome = tank_ai::play_controlled(
        seed,
        RULES,
        |observations, alive| {
            let mut actions = [Action::IDLE; 2];
            for (seat, slot) in actions.iter_mut().enumerate() {
                if !alive[seat] {
                    continue;
                }
                *slot = if seat == my_seat {
                    my.decide(&observations[seat])
                } else {
                    them.decide(&observations[seat])
                };
                if slot.components().2 {
                    if seat == my_seat {
                        my_fires += 1;
                    } else {
                        their_fires += 1;
                    }
                }
            }
            Ok::<_, u32>(actions)
        },
        |update| {
            match update {
                MatchUpdate::Frame(frame) => {
                    ticks = frame.tick;
                    if frame.tick >= limit {
                        return Err(frame.tick);
                    }
                }
                MatchUpdate::Hit(hit) => {
                    if hit.owner == hit.victim {
                        self_kills += 1;
                    } else if hit.owner == my_seat {
                        my_hits += 1;
                    } else {
                        their_hits += 1;
                    }
                }
            }
            Ok(())
        },
    );
    let result = match outcome {
        Ok(kind) => {
            let verdict = match (kind, my_seat) {
                (ResultKind::Seat0, 0) | (ResultKind::Seat1, 1) => Verdict::Win,
                (ResultKind::Draw, _) => Verdict::Draw,
                _ => Verdict::Loss,
            };
            (verdict, ticks, false)
        }
        Err(stopped) => (Verdict::Draw, stopped, true),
    };
    my_fires_seen(my_fires, their_fires, my_hits, their_hits, self_kills);
    result
}

thread_local! {
    /// Fire counts of the game that just finished, lifted out of `duel`.
    static FIRES: std::cell::Cell<(u32, u32, u32, u32, u32)> =
        const { std::cell::Cell::new((0, 0, 0, 0, 0)) };
}

fn my_fires_seen(my: u32, theirs: u32, my_hits: u32, their_hits: u32, self_kills: u32) {
    FIRES.with(|slot| slot.set((my, theirs, my_hits, their_hits, self_kills)));
}

fn take_fires() -> (u32, u32, u32, u32, u32) {
    FIRES.with(|slot| slot.replace((0, 0, 0, 0, 0)))
}

fn seeds() -> u32 {
    std::env::var("SEEDS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(12)
}

/// Everything a single game tells us, including who killed whom. A loss on
/// tick 30 and a loss on tick 900 are different bugs.
struct Log {
    verdict: Verdict,
    ticks: u32,
    capped: bool,
    hits: Vec<tank_ai::Hit>,
    deaths: Vec<(u32, usize, usize)>,
}

fn duel_logged(
    seed: u32,
    my_seat: usize,
    my: &mut mine::DeepSeekV41Flash,
    them: &mut dyn Bot,
) -> Log {
    let mut ticks = 0u32;
    let limit = cap();
    let mut hits = Vec::new();
    let outcome = tank_ai::play_controlled(
        seed,
        RULES,
        |observations, alive| {
            let mut actions = [Action::IDLE; 2];
            for (seat, slot) in actions.iter_mut().enumerate() {
                if !alive[seat] {
                    continue;
                }
                *slot = if seat == my_seat {
                    my.decide(&observations[seat])
                } else {
                    them.decide(&observations[seat])
                };
            }
            Ok::<_, u32>(actions)
        },
        |update| {
            match update {
                MatchUpdate::Frame(frame) => {
                    ticks = frame.tick;
                    if frame.tick >= limit {
                        return Err(frame.tick);
                    }
                }
                MatchUpdate::Hit(hit) => hits.push(hit),
            }
            Ok(())
        },
    );
    let (verdict, capped) = match outcome {
        Ok(kind) => {
            let verdict = match (kind, my_seat) {
                (ResultKind::Seat0, 0) | (ResultKind::Seat1, 1) => Verdict::Win,
                (ResultKind::Draw, _) => Verdict::Draw,
                _ => Verdict::Loss,
            };
            (verdict, false)
        }
        Err(stopped) => {
            ticks = stopped;
            (Verdict::Draw, true)
        }
    };
    let deaths = hits
        .iter()
        .map(|hit| (hit.tick, hit.owner, hit.victim))
        .collect();
    Log { verdict, ticks, capped, hits, deaths }
}

fn describe_deaths(log: &Log, my_seat: usize) -> String {
    if log.deaths.is_empty() {
        return "no hits".to_owned();
    }
    log.deaths
        .iter()
        .map(|&(tick, owner, victim)| {
            let who = if victim == my_seat { "me" } else { "them" };
            let by = if owner == my_seat { "me" } else { "them" };
            if owner == victim {
                format!("t{tick} {who} self-destruct")
            } else {
                format!("t{tick} {who}<-{by}")
            }
        })
        .collect::<Vec<_>>()
        .join(", ")
}

/// Tick-by-tick trace of one game, to see what the bot was looking at when it
/// died. Set `SEED` and `SEAT`; `FROM` trims the head of the log.
#[test]
#[ignore]
fn trace_one_game() {
    let seed: u32 = std::env::var("SEED")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(5001);
    let my_seat: usize = std::env::var("SEAT")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    let from: u32 = std::env::var("FROM")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    let mut my = mine::DeepSeekV41Flash::new();
    let mut them_gpt = rival::Gpt62::new();
    let mut them_idle = Frozen;
    let idle = std::env::var("OPP").map(|v| v == "idle").unwrap_or(false);
    let limit = cap();
    let mut tick = 0u32;
    let outcome = tank_ai::play_controlled(
        seed,
        RULES,
        |observations, alive| {
            let mut actions = [Action::IDLE; 2];
            let mut chosen = [Action::IDLE; 2];
            for (seat, slot) in actions.iter_mut().enumerate() {
                if !alive[seat] {
                    continue;
                }
                *slot = if seat == my_seat {
                    my.decide(&observations[seat])
                } else if idle {
                    them_idle.decide(&observations[seat])
                } else {
                    them_gpt.decide(&observations[seat])
                };
                chosen[seat] = *slot;
            }
            let obs = &observations[my_seat];
            if obs.tick >= from {
                let me = &obs.tanks[my_seat];
                let other = &obs.tanks[1 - my_seat];
                let (throttle, turn, fire) = chosen[my_seat].components();
                println!(
                    "t{:>4} me({:6.1},{:6.1},{:5.1}) opp({:6.1},{:6.1},{:5.1}) act({throttle},{turn},{fire}) bullets={:?}",
                    obs.tick,
                    me.x,
                    me.y,
                    me.rotation,
                    other.x,
                    other.y,
                    other.rotation,
                    obs.bullets
                        .iter()
                        .map(|b| format!(
                            "{}@({:.0},{:.0})v({:.1},{:.1})L{}b{}",
                            b.owner, b.x, b.y, b.x_speed, b.y_speed, b.lifetime, b.has_bounced as u8
                        ))
                        .collect::<Vec<_>>(),
                );
            }
            Ok::<_, u32>(actions)
        },
        |update| {
            match update {
                MatchUpdate::Frame(frame) => {
                    tick = frame.tick;
                    if frame.tick >= limit {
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
    println!("outcome {outcome:?} at t{tick}");
}

/// Whose bullets are ending these games? If most losses are `me self-destruct`
/// then the threat model is missing its own ricochets under the new ballistics.
#[test]
#[ignore]
fn diagnose_deaths() {
    for seat in 0..2usize {
        for seed in 0..seeds() {
            let mut my = mine::DeepSeekV41Flash::new();
            let mut them = rival::Gpt62::new();
            let log = duel_logged(seq(seat, seed), seat, &mut my, &mut them);
            println!(
                "seat{seat} seed{seed}: {:?} t{} {}",
                log.verdict,
                log.ticks,
                describe_deaths(&log, seat)
            );
        }
    }
}

/// The shipped bot against the repo's reference contestant, both seats.
#[test]
#[ignore]
fn spar_reference_contestant() {
    let mut tally = Tally::default();
    for seat in 0..2usize {
        for seed in 0..seeds() {
            let mut my = mine::DeepSeekV41Flash::new();
            let mut them = rival::Gpt62::new();
            let (verdict, ticks, capped) = duel(seq(seat, seed), seat, &mut my, &mut them);
            let (mine, theirs, hits_mine, hits_theirs, boom) = take_fires();
            tally.record(verdict, ticks, capped);
            tally.my_fires += mine;
            tally.their_fires += theirs;
            tally.my_hits += hits_mine;
            tally.their_hits += hits_theirs;
            tally.self_kills += boom;
            println!("seat{seat} seed{seed}: {verdict:?} {ticks} ticks fires {mine}:{theirs} hits {hits_mine}:{hits_theirs} self {boom}{capped_suffix}", capped_suffix = if capped { " (cap)" } else { "" });
        }
    }
    println!("{}", tally.summary("vs gpt-6.2 reference"));
}

/// Mirror match. Two identical deterministic bots on an asymmetric map give a
/// split that should sit near 50 %; a lopsided result means the seat handling
/// in the observation is wrong.
#[test]
#[ignore]
fn mirror_self_play() {
    let mut tally = Tally::default();
    for seat in 0..2usize {
        for seed in 0..seeds() {
            let mut my = mine::DeepSeekV41Flash::new();
            let mut them = mine::DeepSeekV41Flash::new();
            let (verdict, ticks, capped) = duel(9000 + seq(seat, seed), seat, &mut my, &mut them);
            let (mine, theirs, hits_mine, hits_theirs, boom) = take_fires();
            tally.record(verdict, ticks, capped);
            tally.my_fires += mine;
            tally.their_fires += theirs;
            tally.my_hits += hits_mine;
            tally.their_hits += hits_theirs;
            tally.self_kills += boom;
        }
    }
    println!("{}", tally.summary("self-play mirror"));
}

fn seq(seat: usize, seed: u32) -> u32 {
    5000 + seed * 2 + seat as u32
}

/// Worst-case decision cost. The host gives 100 ms per tick and the plugin
/// process also pays JSON ser/de, so the budget for `decide` is well under that.
#[test]
#[ignore]
fn decision_latency() {
    let mut worst = 0.0f64;
    let mut total = 0.0f64;
    let mut calls = 0u32;
    for seed in 0..4u32 {
        let mut my = mine::DeepSeekV41Flash::new();
        let mut them = mine::DeepSeekV41Flash::new();
        let mut ticks = 0u32;
        let limit = cap();
        let start = Instant::now();
        let _ = tank_ai::play_controlled(
            7000 + seed,
            RULES,
            |observations, alive| {
                let mut actions = [Action::IDLE; 2];
                for (seat, slot) in actions.iter_mut().enumerate() {
                    if !alive[seat] {
                        continue;
                    }
                    let t0 = Instant::now();
                    let action = if seat == 0 {
                        my.decide(&observations[seat])
                    } else {
                        them.decide(&observations[seat])
                    };
                    let dt = t0.elapsed().as_secs_f64();
                    total += dt;
                    calls += 1;
                    if dt > worst {
                        worst = dt;
                    }
                    *slot = action;
                }
                Ok::<_, u32>(actions)
            },
            |update| {
                if let MatchUpdate::Frame(frame) = update {
                    ticks = frame.tick;
                    if frame.tick >= limit {
                        return Err(frame.tick);
                    }
                }
                Ok(())
            },
        );
        println!(
            "seed {seed}: {} ticks in {:.0} ms wall",
            ticks,
            start.elapsed().as_secs_f64() * 1000.0
        );
    }
    println!(
        "decisions={calls} avg={:.3}ms worst={:.3}ms",
        total / calls.max(1) as f64 * 1000.0,
        worst * 1000.0
    );
}

/// Keep the unused re-exports meaningful: the included contestant sources
/// require `Action`, `Bot`, `Observation` and `TankView` at the crate root.
#[allow(dead_code)]
fn _root_contract(o: &Observation<'_>, t: &[TankView], b: &[BulletView]) {
    let _ = (o, t, b);
}
