use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use anyhow::{ensure, Result};
use serde::Serialize;
use tank_ai::{melee, Action, BulletView, Hit, MatchUpdate, Observation, Physics, Rules};

use crate::package::{Plugin, Store};
use crate::protocol::{Reply, Request, TICK_HZ, VERSION};
use crate::spectator::{Observer, Update};
use crate::worker::Worker;
use crate::{ARENA_VERSION, ENGINE_COMMIT};

pub use tank_ai::melee::{MAX_TANKS, MIN_TANKS};

#[derive(Serialize)]
pub struct Entrant {
    pub number: usize,
    pub plugin: Plugin,
    pub eliminated_at: Option<u32>,
    pub fault: Option<String>,
    pub stderr_log: String,
}

#[derive(Clone, Copy, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum End {
    LastTank,
    AllEliminated,
    TimeLimit,
    NoContest,
}

#[derive(Serialize)]
pub struct Report {
    pub mode: &'static str,
    pub arena_version: &'static str,
    pub engine_commit: &'static str,
    pub seed: u32,
    pub tick_hz: u32,
    pub decision_ms: u64,
    pub applied_ticks: u32,
    pub winner: Option<usize>,
    pub end: End,
    pub timed: bool,
    pub physics: Physics,
    pub hits: Vec<Hit>,
    pub entrants: Vec<Entrant>,
    #[serde(skip)]
    pub directory: PathBuf,
}

pub fn run(
    store: &Store,
    data: &Path,
    seed: u32,
    decision_ms: u64,
    plugins: Vec<Plugin>,
    mut observe: impl FnMut(&Observation<'_>),
) -> Result<Report> {
    run_observed(store, data, seed, decision_ms, plugins, Rules::LEGACY, &mut |update| {
        if let Update::Match(MatchUpdate::Frame(frame)) = update {
            observe(frame);
        }
        Ok(())
    })
}

pub fn run_observed(
    store: &Store,
    data: &Path,
    seed: u32,
    decision_ms: u64,
    plugins: Vec<Plugin>,
    rules: Rules,
    observe: &mut Observer<'_>,
) -> Result<Report> {
    ensure!((MIN_TANKS..=MAX_TANKS).contains(&plugins.len()), "choose 2–10 contestants");
    ensure!((10..=10_000).contains(&decision_ms), "decision budget must be 10–10000 ms");

    let reports = data.join("matches");
    fs::create_dir_all(&reports)?;
    let directory = tempfile::Builder::new()
        .prefix("free-for-all-")
        .tempdir_in(fs::canonicalize(reports)?)?;
    let mut entrants: Vec<_> = plugins.into_iter().enumerate().map(|(seat, plugin)| Entrant {
        number: seat + 1,
        plugin,
        eliminated_at: None,
        fault: None,
        stderr_log: format!("tank-{:02}.log", seat + 1),
    }).collect();

    // Verify each locked package before starting any contestant.
    let work_dirs = entrants.iter().map(|entry| store.prepare(&entry.plugin, directory.path()))
        .collect::<Result<Vec<_>>>()?;
    let mut workers: Vec<_> = entrants.iter_mut().zip(&work_dirs).map(|(entry, work)| {
        match Worker::start(work.path(), &directory.path().join(&entry.stderr_log)) {
            Ok(worker) => Some(worker),
            Err(error) => {
                entry.fault = Some(format!("start: {error:#}"));
                None
            }
        }
    }).collect();

    let handshake = Instant::now() + Duration::from_secs(5);
    for (seat, (worker, entry)) in workers.iter_mut().zip(&mut entrants).enumerate() {
        if let Some(active) = worker {
            let version = entry.plugin.manifest.protocol_version;
            let request = Request::Init {
                protocol_version: version,
                seat: if version == VERSION { 0 } else { seat },
                tick_hz: TICK_HZ,
            };
            if let Err(error) = active.submit(&request) {
                fault(worker, entry, format!("init: {error:#}"));
            }
        }
    }
    for (worker, entry) in workers.iter_mut().zip(&mut entrants) {
        if let Some(active) = worker {
            match active.receive(handshake) {
                Ok(Reply::Ready { protocol_version }) if protocol_version == entry.plugin.manifest.protocol_version => {}
                Ok(_) => fault(worker, entry, "init: incorrect ready reply".to_owned()),
                Err(error) => fault(worker, entry, format!("init: {error:#}")),
            }
        }
    }

    let ready: Vec<_> = workers.iter().map(Option::is_some).collect();
    let mut targets = vec![None; workers.len()];
    let pending = std::cell::RefCell::new(Vec::new());
    for (seat, entrant) in entrants.iter().enumerate() {
        if let Some(message) = &entrant.fault {
            observe(Update::Fault { tick: 0, seat, message })?;
        }
    }
    let mut hits = Vec::new();
    let result = melee::play_controlled(seed, &ready, rules, |view, actions| {
        let deadline = Instant::now() + Duration::from_millis(decision_ms);
        // Send the same pre-step frame to every living contestant before
        // receiving any decision. No contestant observes an earlier action.
        for (seat, entry) in entrants.iter_mut().enumerate() {
            let Some(worker) = workers[seat].as_ref().filter(|_| view.tanks[seat].alive) else { continue; };
            let sent = if entry.plugin.manifest.protocol_version == VERSION {
                let target = locked_target(view, seat, &mut targets[seat]);
                let tanks = [view.tanks[seat], view.tanks[target]];
                let bullets: Vec<_> = view.bullets.iter().map(|bullet| BulletView {
                    owner: usize::from(bullet.owner != seat),
                    ..*bullet
                }).collect();
                let projected = Observation { seat: 0, tanks: &tanks, bullets: &bullets, ..*view };
                worker.submit(&Request::Observe { tick: view.tick, observation: &projected })
            } else {
                let observed = Observation { seat, ..*view };
                worker.submit(&Request::Observe { tick: view.tick, observation: &observed })
            };
            if let Err(error) = sent {
                actions[seat] = None;
                let message = format!("tick {}: {error:#}", view.tick);
                pending.borrow_mut().push((view.tick, seat, message.clone()));
                fault(&mut workers[seat], entry, message);
            }
        }
        for (seat, (worker, entry)) in workers.iter_mut().zip(&mut entrants).enumerate() {
            if let Some(active) = worker.as_ref().filter(|_| view.tanks[seat].alive) {
                let error = match active.receive(deadline) {
                    Ok(Reply::Action { tick, throttle, turn, fire })
                        if tick == view.tick && (-1..=1).contains(&throttle) && (-1..=1).contains(&turn) => {
                        actions[seat] = Some(Action::new(throttle, turn, fire));
                        continue;
                    }
                    Ok(_) => "invalid action or tick".to_owned(),
                    Err(error) => format!("{error:#}"),
                };
                actions[seat] = None;
                let message = format!("tick {}: {error}", view.tick);
                pending.borrow_mut().push((view.tick, seat, message.clone()));
                fault(worker, entry, message);
            }
        }
    }, |update| {
        for (tick, seat, message) in pending.borrow_mut().drain(..) {
            observe(Update::Fault { tick, seat, message: &message })?;
        }
        if let MatchUpdate::Hit(hit) = update {
            hits.push(hit);
            observe(Update::Match(MatchUpdate::Hit(hit)))
        } else {
            observe(Update::Match(update))
        }
    })?;

    for ((worker, entry), eliminated_at) in workers.iter_mut().zip(&mut entrants).zip(result.eliminated_at) {
        entry.eliminated_at = eliminated_at;
        if let Some(worker) = worker {
            if let Err(error) = worker.finish() {
                entry.fault = Some(format!("stop: {error:#}"));
            }
        }
    }
    drop(workers);
    let (winner, end) = match result.outcome {
        melee::Outcome::Winner(seat) if entrants[seat].fault.is_none() => (Some(seat + 1), End::LastTank),
        melee::Outcome::Winner(_) | melee::Outcome::NoContest => (None, End::NoContest),
        melee::Outcome::AllEliminated => (None, End::AllEliminated),
        melee::Outcome::TimeLimit => (None, End::TimeLimit),
    };

    let mut report = Report {
        mode: "free_for_all",
        arena_version: ARENA_VERSION,
        engine_commit: ENGINE_COMMIT,
        seed,
        tick_hz: TICK_HZ,
        decision_ms,
        applied_ticks: result.ticks,
        winner,
        end,
        timed: rules.timed,
        physics: rules.physics,
        hits,
        entrants,
        directory: directory.path().to_owned(),
    };
    let mut output = BufWriter::new(File::create(report.directory.join("result.json"))?);
    serde_json::to_writer_pretty(&mut output, &report)?;
    output.write_all(b"\n")?;
    output.flush()?;
    report.directory = directory.keep();
    Ok(report)
}

fn fault(worker: &mut Option<Worker>, entry: &mut Entrant, message: String) {
    entry.fault = Some(message);
    drop(worker.take());
}

fn locked_target(view: &Observation<'_>, seat: usize, current: &mut Option<usize>) -> usize {
    if let Some(target) = *current {
        if view.tanks[target].alive {
            return target;
        }
    }
    let me = view.tanks[seat];
    let target = view.tanks.iter().enumerate().filter(|(index, other)| *index != seat && other.alive)
        .min_by(|(_, a), (_, b)| {
            let distance = |x: f64, y: f64| (x - me.x).powi(2) + (y - me.y).powi(2);
            distance(a.x, a.y).total_cmp(&distance(b.x, b.y))
        })
        .map(|(index, _)| index)
        // The last survivor can still dodge bullets during engine settlement.
        .unwrap_or_else(|| if seat == 0 { 1 } else { 0 });
    *current = Some(target);
    target
}
