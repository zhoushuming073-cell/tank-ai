use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use anyhow::{ensure, Context, Result};
use serde::Serialize;
use tank_ai::{play_controlled, Action, Hit, MatchUpdate, Observation, Physics, ResultKind, Rules};

use crate::package::{Plugin, Store};
use crate::protocol::{Reply, Request, TICK_HZ, VERSION};
use crate::spectator::{Observer, Update};
use crate::worker::Worker;
use crate::{ARENA_VERSION, ENGINE_COMMIT};

const HANDSHAKE_MS: u64 = 5000;
const MAX_SEEDS: u32 = 100;

pub type Spectator<'a> = dyn FnMut(u32, bool, &Observation<'_>) + 'a;
pub const DEFAULT_BUDGET_MS: u64 = 100;

#[derive(Clone, Copy, Serialize)]
pub struct Settings {
    pub start_seed: u32,
    pub seed_count: u32,
    pub decision_ms: u64,
}

#[derive(Debug, Default, Serialize)]
pub struct Score {
    pub a_wins: u32,
    pub b_wins: u32,
    pub draws: u32,
    pub invalid: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Outcome {
    Seat0,
    Seat1,
    Draw,
    Invalid,
}

#[derive(Debug, Serialize)]
pub struct GameResult {
    pub seed: u32,
    pub swapped: bool,
    pub seats: [Plugin; 2],
    pub outcome: Outcome,
    pub applied_ticks: u32,
    pub faults: [Option<String>; 2],
    pub stderr_logs: [String; 2],
    pub hits: Vec<Hit>,
}

#[derive(Serialize)]
pub struct SeriesResult {
    pub arena_version: &'static str,
    pub engine_commit: &'static str,
    pub protocol_version: u32,
    pub tick_hz: u32,
    pub handshake_ms: u64,
    pub settings: Settings,
    pub a: Plugin,
    pub b: Plugin,
    pub score: Score,
    pub games: Vec<GameResult>,
    #[serde(skip)]
    pub directory: PathBuf,
}

pub fn run(
    store: &Store,
    data: &Path,
    settings: Settings,
    a: Plugin,
    b: Plugin,
    mut progress: impl FnMut(u32, u32),
) -> Result<SeriesResult> {
    run_observed(store, data, settings, a, b, |done, total, _| progress(done, total), None)
}

pub fn run_observed(
    store: &Store,
    data: &Path,
    settings: Settings,
    a: Plugin,
    b: Plugin,
    mut progress: impl FnMut(u32, u32, &Score),
    mut spectator: Option<&mut Spectator<'_>>,
) -> Result<SeriesResult> {
    ensure!(
        a.manifest.protocol_version == VERSION && b.manifest.protocol_version == VERSION,
        "seat-swapped duel requires protocol v1; use free-for-all for v2 plugins"
    );
    ensure!(
        (1..=MAX_SEEDS).contains(&settings.seed_count),
        "seed count must be 1–{MAX_SEEDS}"
    );
    ensure!(
        (10..=10_000).contains(&settings.decision_ms),
        "decision budget must be 10–10000 ms"
    );
    let reports = data.join("matches");
    fs::create_dir_all(&reports)?;
    let directory = tempfile::Builder::new()
        .prefix("series-")
        .tempdir_in(fs::canonicalize(reports)?)?;

    // Verify and materialize both locked archives before recording any match.
    // Materialize again for each actual seat so a process cannot carry state via its working files.
    drop(store.prepare(&a, directory.path())?);
    drop(store.prepare(&b, directory.path())?);

    let mut report = SeriesResult {
        arena_version: ARENA_VERSION,
        engine_commit: ENGINE_COMMIT,
        protocol_version: VERSION,
        tick_hz: TICK_HZ,
        handshake_ms: HANDSHAKE_MS,
        settings,
        a,
        b,
        score: Score::default(),
        games: Vec::new(),
        directory: directory.path().to_owned(),
    };

    for offset in 0..settings.seed_count {
        for swapped in [false, true] {
            let seats = if swapped {
                [&report.b, &report.a]
            } else {
                [&report.a, &report.b]
            };
            let number = report.games.len() + 1;
            let mut observe = spectator.as_deref_mut().map(|spectator| {
                move |obs: &Observation<'_>| spectator(number as u32, swapped, obs)
            });
            let result = game(
                store,
                directory.path(),
                settings.start_seed.wrapping_add(offset),
                swapped,
                seats,
                number,
                settings.decision_ms,
                Rules::LEGACY,
                &mut |update| {
                    if let (Some(observe), Update::Match(MatchUpdate::Frame(frame))) =
                        (observe.as_mut(), update)
                    {
                        observe(frame);
                    }
                    Ok(())
                },
            )
            .with_context(|| format!("prepare match {number}"))?;
            match (result.outcome, swapped) {
                (Outcome::Seat0, false) | (Outcome::Seat1, true) => report.score.a_wins += 1,
                (Outcome::Seat1, false) | (Outcome::Seat0, true) => report.score.b_wins += 1,
                (Outcome::Draw, _) => report.score.draws += 1,
                (Outcome::Invalid, _) => report.score.invalid += 1,
            }
            report.games.push(result);
            progress(report.games.len() as u32, settings.seed_count * 2, &report.score);
        }
    }

    let mut output = BufWriter::new(File::create(directory.path().join("result.json"))?);
    serde_json::to_writer_pretty(&mut output, &report)?;
    output.write_all(b"\n")?;
    output.flush()?;
    report.directory = directory.keep();
    Ok(report)
}

#[derive(Serialize)]
pub struct DuelReport {
    pub mode: &'static str,
    pub arena_version: &'static str,
    pub engine_commit: &'static str,
    pub decision_ms: u64,
    pub timed: bool,
    pub physics: Physics,
    pub game: GameResult,
    #[serde(skip)]
    pub directory: PathBuf,
}

pub fn run_round(
    store: &Store,
    data: &Path,
    seed: u32,
    decision_ms: u64,
    seats: [&Plugin; 2],
    rules: Rules,
    observe: &mut Observer<'_>,
) -> Result<DuelReport> {
    ensure!(seats.iter().all(|entry| entry.manifest.protocol_version == VERSION),
        "经典 1v1 仅支持协议 v1 的选手");
    ensure!((10..=10_000).contains(&decision_ms), "decision budget must be 10–10000 ms");
    let reports = data.join("matches");
    fs::create_dir_all(&reports)?;
    let directory = tempfile::Builder::new().prefix("duel-").tempdir_in(fs::canonicalize(reports)?)?;
    let game = game(store, directory.path(), seed, false, seats, 1, decision_ms, rules, observe)?;
    let mut report = DuelReport {
        mode: "duel",
        arena_version: ARENA_VERSION,
        engine_commit: ENGINE_COMMIT,
        decision_ms,
        timed: rules.timed,
        physics: rules.physics,
        game,
        directory: directory.path().to_owned(),
    };
    let mut output = BufWriter::new(File::create(directory.path().join("result.json"))?);
    serde_json::to_writer_pretty(&mut output, &report)?;
    output.write_all(b"\n")?;
    output.flush()?;
    report.directory = directory.keep();
    Ok(report)
}

enum GameError {
    Protocol,
    Observer(anyhow::Error),
}

#[allow(clippy::too_many_arguments)]
fn game(
    store: &Store,
    directory: &Path,
    seed: u32,
    swapped: bool,
    seats: [&Plugin; 2],
    number: usize,
    decision_ms: u64,
    rules: Rules,
    observe: &mut Observer<'_>,
) -> Result<GameResult> {
    let working = [
        store.prepare(seats[0], directory)?,
        store.prepare(seats[1], directory)?,
    ];
    let stderr_logs = [
        format!("game-{number:03}-seat0.log"),
        format!("game-{number:03}-seat1.log"),
    ];
    let mut faults = [None, None];
    let mut workers: [_; 2] = std::array::from_fn(|i| {
        match Worker::start(working[i].path(), &directory.join(&stderr_logs[i])) {
            Ok(worker) => Some(worker),
            Err(error) => {
                faults[i] = Some(format!("start: {error:#}"));
                None
            }
        }
    });
    let handshake = Instant::now() + Duration::from_millis(HANDSHAKE_MS);
    for (seat, worker) in workers.iter().enumerate() {
        if let Some(worker) = worker {
            let request = Request::Init {
                protocol_version: VERSION,
                seat,
                tick_hz: TICK_HZ,
            };
            faults[seat] = worker
                .submit(&request)
                .err()
                .map(|e| format!("init: {e:#}"));
        }
    }
    for (seat, worker) in workers.iter().enumerate() {
        if let Some(worker) = worker.as_ref().filter(|_| faults[seat].is_none()) {
            faults[seat] = match worker.receive(handshake) {
                Ok(Reply::Ready {
                    protocol_version: VERSION,
                }) => None,
                Ok(_) => Some("init: expected ready with protocol 1".to_owned()),
                Err(error) => Some(format!("init: {error:#}")),
            };
        }
    }
    let mut applied_ticks = 0;
    let mut normal = None;
    let mut hits = Vec::new();
    if faults.iter().all(Option::is_none) {
        let result = play_controlled(seed, rules, |observations, alive| {
            let tick = observations[0].tick;
            let deadline = Instant::now() + Duration::from_millis(decision_ms);
            for seat in 0..2 {
                if alive[seat] {
                    let request = Request::Observe {
                        tick,
                        observation: &observations[seat],
                    };
                    if let Err(error) = workers[seat]
                        .as_ref()
                        .expect("successful handshake")
                        .submit(&request)
                    {
                        faults[seat] = Some(format!("tick {tick}: {error:#}"));
                    }
                }
            }
            let mut actions = [Action::IDLE; 2];
            for seat in 0..2 {
                if alive[seat] && faults[seat].is_none() {
                    match workers[seat]
                        .as_ref()
                        .expect("successful handshake")
                        .receive(deadline)
                    {
                        Ok(Reply::Action {
                            tick: replied,
                            throttle,
                            turn,
                            fire,
                        }) if replied == tick
                            && (-1..=1).contains(&throttle)
                            && (-1..=1).contains(&turn) =>
                        {
                            actions[seat] = Action::new(throttle, turn, fire);
                        }
                        Ok(_) => {
                            faults[seat] = Some(format!("tick {tick}: invalid action or tick"))
                        }
                        Err(error) => faults[seat] = Some(format!("tick {tick}: {error:#}")),
                    }
                }
            }
            if faults.iter().any(Option::is_some) {
                return Err(GameError::Protocol);
            }
            applied_ticks += 1;
            Ok(actions)
        }, |update| {
            if let MatchUpdate::Hit(hit) = &update {
                hits.push(*hit);
            }
            observe(Update::Match(update)).map_err(GameError::Observer)
        });
        match result {
            Ok(result) => normal = Some(result),
            Err(GameError::Protocol) => {}
            Err(GameError::Observer(error)) => return Err(error),
        }
    }
    for (seat, fault) in faults.iter().enumerate() {
        if let Some(message) = fault {
            observe(Update::Fault { tick: applied_ticks, seat, message })?;
        }
    }

    // Faulted workers are terminated immediately. Only normal engine conclusions
    // can be changed by a protocol violation detected while stopping.
    for seat in 0..2 {
        if faults[seat].is_some() {
            drop(workers[seat].take());
        }
    }
    for (seat, worker) in workers.iter_mut().enumerate() {
        if let Some(worker) = worker {
            if let Err(error) = worker.finish() {
                if normal.is_some() {
                    faults[seat] = Some(format!("stop: {error:#}"));
                }
            }
        }
    }
    drop(workers);

    let outcome = match (&faults[0], &faults[1], normal) {
        (Some(_), Some(_), _) => Outcome::Invalid,
        (Some(_), None, _) => Outcome::Seat1,
        (None, Some(_), _) => Outcome::Seat0,
        (None, None, Some(ResultKind::Seat0)) => Outcome::Seat0,
        (None, None, Some(ResultKind::Seat1)) => Outcome::Seat1,
        (None, None, Some(ResultKind::Draw)) => Outcome::Draw,
        (None, None, None) => unreachable!("a suspended game includes a seat fault"),
    };
    Ok(GameResult {
        seed,
        swapped,
        seats: seats.map(Clone::clone),
        outcome,
        applied_ticks,
        faults,
        stderr_logs,
        hits,
    })
}
