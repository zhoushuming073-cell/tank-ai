use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::{Condvar, Mutex};
use std::time::{Duration, Instant, SystemTime};

use anyhow::{bail, ensure, Context, Result};
use serde::{Deserialize, Serialize};
use tank_ai::{Hit, MatchUpdate, Physics, Rules};
use tank_ai_arena::melee;
use tank_ai_arena::package::{Plugin, Store};
use tank_ai_arena::protocol::TICK_HZ;
use tank_ai_arena::series::{self, DEFAULT_BUDGET_MS};
use tank_ai_arena::spectator::{Frame, Observer, Update};
use windows_sys::Win32::Security::Cryptography::{
    BCryptGenRandom, BCRYPT_USE_SYSTEM_PREFERRED_RNG,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Mode {
    #[default]
    Watch,
    Ranked,
    Cycle,
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct Defaults {
    pub mode: Mode,
    pub decision_ms: u64,
    pub rounds: u32,
    pub roster: Vec<String>,
}

impl Default for Defaults {
    fn default() -> Self {
        Self {
            mode: Mode::Watch,
            decision_ms: DEFAULT_BUDGET_MS,
            rounds: 10,
            roster: Vec::new(),
        }
    }
}

#[derive(Clone)]
pub struct Recipe {
    pub seed: u32,
    pub decision_ms: u64,
    pub duel: bool,
    pub timed: bool,
    pub physics: Physics,
    pub entries: Vec<Plugin>,
}

impl Recipe {
    pub fn name_at(&self, seat: usize) -> String {
        let Some(plugin) = self.entries.get(seat) else {
            return format!("选手 {}", seat + 1);
        };
        let name = plugin.display_name();
        if self
            .entries
            .iter()
            .filter(|other| other.display_name() == name)
            .take(2)
            .count()
            > 1
        {
            format!("{name} #{}", seat + 1)
        } else {
            name.to_owned()
        }
    }

    pub fn frame(&self, number: u32, view: &tank_ai::Observation<'_>) -> Frame {
        let mut frame = Frame::capture(number, false, view);
        frame.free_for_all = !self.duel;
        frame.physics = self.physics;
        frame
    }

    pub fn run(&self, store: &Store, data: &Path, observe: &mut Observer<'_>) -> Result<Round> {
        let rules = Rules {
            timed: self.timed,
            physics: self.physics,
        };
        let directory = if self.duel {
            let [a, b] = self.entries.as_slice() else {
                bail!("无效的 1v1 阵容")
            };
            series::run_round(
                store,
                data,
                self.seed,
                self.decision_ms,
                [a, b],
                rules,
                observe,
            )?
            .directory
        } else {
            melee::run_observed(
                store,
                data,
                self.seed,
                self.decision_ms,
                self.entries.clone(),
                rules,
                observe,
            )?
            .directory
        };
        Round::load(&directory)?.pop().context("赛果缺少对局")
    }
}

pub struct Session {
    pub defaults: Defaults,
    pub entries: Vec<Plugin>,
    pub replay: Option<Recipe>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum State {
    Running,
    Paused,
    Stopped,
}

pub struct Control {
    state: Mutex<State>,
    changed: Condvar,
}

#[derive(Debug)]
pub struct Stopped;

impl std::fmt::Display for Stopped {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("比赛已停止")
    }
}

impl std::error::Error for Stopped {}

impl Control {
    pub fn new() -> Self {
        Self {
            state: Mutex::new(State::Running),
            changed: Condvar::new(),
        }
    }

    pub fn set(&self, state: State) {
        *self.state.lock().unwrap() = state;
        self.changed.notify_all();
    }

    pub fn wait(&self, mut delay: Duration) -> Result<()> {
        let mut state = self.state.lock().unwrap();
        loop {
            match *state {
                State::Stopped => return Err(Stopped.into()),
                State::Paused => state = self.changed.wait(state).unwrap(),
                State::Running if delay.is_zero() => return Ok(()),
                State::Running => {
                    let started = Instant::now();
                    state = self.changed.wait_timeout(state, delay).unwrap().0;
                    delay = delay.saturating_sub(started.elapsed());
                }
            }
        }
    }
}

pub enum Event {
    Started {
        recipe: Recipe,
        replay: bool,
    },
    Frame(Frame),
    Hit(Hit),
    Fault {
        tick: u32,
        seat: usize,
        message: String,
    },
    Completed {
        round: Round,
        replay: bool,
    },
}

impl Session {
    pub fn run(
        self,
        store: &Store,
        data: &Path,
        control: &Control,
        mut send: impl FnMut(Event) -> Result<()>,
    ) -> Result<()> {
        let mode = self.defaults.mode;
        let duel = mode == Mode::Cycle;
        let replay = self.replay.is_some();
        let temporary = replay.then(tempfile::tempdir).transpose()?;
        let output = temporary
            .as_ref()
            .map_or(data, |directory| directory.path());
        let pairs: Vec<_> = if duel && self.entries.len() > 1 {
            (0..self.entries.len())
                .flat_map(|a| (a + 1..self.entries.len()).map(move |b| [a, b]))
                .chain(
                    (0..self.entries.len())
                        .flat_map(|a| (a + 1..self.entries.len()).map(move |b| [b, a])),
                )
                .collect()
        } else {
            vec![[0, 0]]
        };
        let count = if replay || mode == Mode::Watch {
            1
        } else {
            self.defaults.rounds
        };
        let mut used_seeds = BTreeSet::new();
        let interval = Duration::from_secs_f64(1.0 / TICK_HZ as f64);
        for number in 1.. {
            control.wait(Duration::ZERO)?;
            let recipe = if let Some(recipe) = &self.replay {
                recipe.clone()
            } else {
                let entries = if duel {
                    pairs[(number as usize - 1) % pairs.len()]
                        .map(|seat| self.entries[seat].clone())
                        .into()
                } else {
                    self.entries.clone()
                };
                Recipe {
                    seed: fresh_seed(&mut used_seeds)?,
                    decision_ms: self.defaults.decision_ms,
                    duel,
                    timed: false,
                    physics: Physics::Compatible,
                    entries,
                }
            };
            send(Event::Started {
                recipe: recipe.clone(),
                replay,
            })?;
            let mut presented_at = Instant::now();
            let mut observe = |update: Update<'_>| {
                let event = match update {
                    Update::Match(MatchUpdate::Frame(view)) => {
                        let delay = if view.tick == 0 {
                            Duration::ZERO
                        } else {
                            interval.saturating_sub(presented_at.elapsed())
                        };
                        control.wait(delay)?;
                        presented_at = Instant::now();
                        Event::Frame(recipe.frame(number, view))
                    }
                    Update::Match(MatchUpdate::Hit(hit)) => Event::Hit(hit),
                    Update::Fault {
                        tick,
                        seat,
                        message,
                    } => Event::Fault {
                        tick,
                        seat,
                        message: message.to_owned(),
                    },
                };
                send(event)
            };
            let round = recipe.run(store, output, &mut observe)?;
            send(Event::Completed { round, replay })?;
            if (mode != Mode::Cycle || replay) && number == count {
                return Ok(());
            }
            control.wait(Duration::from_millis(650))?;
        }
        unreachable!()
    }
}

fn fresh_seed(used: &mut BTreeSet<u32>) -> Result<u32> {
    loop {
        let mut value = [0; 4];
        let status = unsafe {
            BCryptGenRandom(
                std::ptr::null_mut(),
                value.as_mut_ptr(),
                4,
                BCRYPT_USE_SYSTEM_PREFERRED_RNG,
            )
        };
        ensure!(status == 0, "无法生成随机种子（{status:#x}）");
        let seed = u32::from_le_bytes(value);
        if used.insert(seed) {
            return Ok(seed);
        }
    }
}

#[derive(Clone)]
pub struct Round {
    pub id: String,
    pub recipe: Recipe,
    pub tick: u32,
    pub winner: Option<usize>,
    pub valid: bool,
    pub time_limit: bool,
    pub hits: Option<Vec<Hit>>,
    pub eliminations: Option<Vec<Option<u32>>>,
}

impl Round {
    fn load(directory: &Path) -> Result<Vec<Self>> {
        #[derive(Deserialize)]
        struct Entry {
            plugin: Plugin,
            eliminated_at: Option<u32>,
        }

        #[derive(Deserialize)]
        struct Duel {
            seed: u32,
            seats: Vec<Plugin>,
            applied_ticks: u32,
            outcome: String,
            hits: Option<Vec<Hit>>,
        }

        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Saved {
            Melee {
                seed: u32,
                decision_ms: u64,
                applied_ticks: u32,
                winner: Option<usize>,
                end: String,
                entrants: Vec<Entry>,
                hits: Option<Vec<Hit>>,
                #[serde(default = "legacy_clock")]
                timed: bool,
                #[serde(default)]
                physics: Physics,
            },
            Classic {
                decision_ms: u64,
                timed: bool,
                #[serde(default)]
                physics: Physics,
                game: Duel,
            },
            Series {
                settings: OldSettings,
                games: Vec<Duel>,
            },
        }

        #[derive(Deserialize)]
        struct OldSettings {
            decision_ms: u64,
        }

        fn legacy_clock() -> bool {
            true
        }

        let folder = directory
            .file_name()
            .context("赛果目录缺少名称")?
            .to_string_lossy();
        let saved: Saved = serde_json::from_reader(File::open(directory.join("result.json"))?)?;
        let duel = |game: Duel, decision_ms, timed, physics, number| Self {
            id: format!("{folder}/{number}"),
            recipe: Recipe {
                seed: game.seed,
                decision_ms,
                duel: true,
                timed,
                physics,
                entries: game.seats,
            },
            tick: game.applied_ticks,
            winner: match game.outcome.as_str() {
                "seat0" => Some(0),
                "seat1" => Some(1),
                _ => None,
            },
            valid: game.outcome != "invalid",
            time_limit: timed && game.outcome == "draw" && game.applied_ticks >= 30 * TICK_HZ,
            hits: game.hits,
            eliminations: None,
        };
        Ok(match saved {
            Saved::Melee {
                seed,
                decision_ms,
                applied_ticks,
                winner,
                end,
                entrants,
                hits,
                timed,
                physics,
            } => {
                let eliminations = Some(entrants.iter().map(|entry| entry.eliminated_at).collect());
                vec![Self {
                    id: format!("{folder}/1"),
                    recipe: Recipe {
                        seed,
                        decision_ms,
                        duel: false,
                        timed,
                        physics,
                        entries: entrants.into_iter().map(|e| e.plugin).collect(),
                    },
                    tick: applied_ticks,
                    winner: winner.and_then(|number| number.checked_sub(1)),
                    valid: end != "no_contest",
                    time_limit: end == "time_limit",
                    hits,
                    eliminations,
                }]
            }
            Saved::Classic {
                decision_ms,
                timed,
                physics,
                game,
            } => vec![duel(game, decision_ms, timed, physics, 1)],
            Saved::Series { settings, games } => games
                .into_iter()
                .enumerate()
                .map(|(index, game)| {
                    duel(game, settings.decision_ms, true, Physics::Legacy, index + 1)
                })
                .collect(),
        })
    }

    pub fn history(directory: &Path) -> Result<(Vec<Self>, usize)> {
        let mut rounds = Vec::new();
        let mut skipped = 0;
        for entry in fs::read_dir(directory)? {
            let path = entry?.path();
            let result = path.join("result.json");
            if !result.is_file() {
                continue;
            }
            match Self::load(&path) {
                Ok(games) => {
                    let date = fs::metadata(result)
                        .and_then(|file| file.modified())
                        .unwrap_or(SystemTime::UNIX_EPOCH);
                    rounds.extend(
                        games
                            .into_iter()
                            .enumerate()
                            .map(|(index, game)| (date, index, game)),
                    );
                }
                Err(_) => skipped += 1,
            }
        }
        rounds.sort_by(|a, b| {
            (a.0, &a.2.id.split('/').next(), a.1).cmp(&(b.0, &b.2.id.split('/').next(), b.1))
        });
        Ok((
            rounds.into_iter().map(|(_, _, round)| round).collect(),
            skipped,
        ))
    }
}

#[derive(Clone, Default, Serialize, Deserialize)]
pub struct Ledger {
    seen: BTreeSet<String>,
    rows: BTreeMap<String, Standing>,
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Standing {
    pub digest: String,
    pub name: String,
    pub color_slot: usize,
    pub wins: u64,
    pub draws: u64,
    pub losses: u64,
    measured: u64,
    kills: u64,
    suicides: u64,
    #[serde(default)]
    pub multiplayer: Multiplayer,
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Multiplayer {
    pub elo: f64,
    pub points: f64,
    pub rounds: u64,
}

impl Default for Multiplayer {
    fn default() -> Self {
        Self {
            elo: 1500.0,
            points: 0.0,
            rounds: 0,
        }
    }
}

impl Standing {
    pub fn rate(&self) -> f64 {
        self.wins as f64 / (self.wins + self.draws + self.losses) as f64
    }

    pub fn combat(&self) -> Option<(f64, f64)> {
        (self.measured > 0).then(|| {
            (
                self.kills as f64 / self.measured as f64,
                self.suicides as f64 / self.measured as f64,
            )
        })
    }
}

impl Ledger {
    pub fn refresh_names(&mut self, plugins: &[Plugin]) -> bool {
        let mut changed = false;
        for plugin in plugins {
            if let Some(row) = self.rows.get_mut(&plugin.sha256) {
                let latest = plugin.label();
                if row.name != latest {
                    row.name = latest;
                    changed = true;
                }
            }
        }
        changed
    }

    pub fn record(&mut self, round: &Round) -> bool {
        if !self.seen.insert(round.id.clone()) {
            return false;
        }
        if !round.valid {
            return true;
        }
        for (seat, plugin) in round.recipe.entries.iter().enumerate() {
            let stats = self
                .rows
                .entry(plugin.sha256.clone())
                .or_insert_with(|| Standing {
                    digest: plugin.sha256.clone(),
                    name: plugin.label(),
                    color_slot: seat,
                    wins: 0,
                    draws: 0,
                    losses: 0,
                    measured: 0,
                    kills: 0,
                    suicides: 0,
                    multiplayer: Multiplayer::default(),
                });
            stats.color_slot = seat;
            match round.winner {
                Some(winner) if winner == seat => stats.wins += 1,
                Some(_) => stats.losses += 1,
                None => stats.draws += 1,
            }
            if let Some(hits) = &round.hits {
                stats.measured += 1;
                for hit in hits.iter().filter(|hit| hit.owner == seat) {
                    if hit.owner == hit.victim {
                        stats.suicides += 1;
                    } else {
                        stats.kills += 1;
                    }
                }
            }
        }
        if let Some(ticks) = &round.eliminations {
            if round.recipe.physics.fixed_board() && ticks.len() >= 3 {
                self.record_multiplayer(round, ticks);
            }
        }
        true
    }

    fn record_multiplayer(&mut self, round: &Round, eliminations: &[Option<u32>]) {
        let entries = &round.recipe.entries;
        let ids: BTreeSet<_> = entries.iter().map(|p| &p.sha256).collect();
        if ids.len() != entries.len() || eliminations.len() != entries.len() {
            return;
        }
        let count = entries.len();
        let ratings: Vec<_> = entries
            .iter()
            .map(|p| self.rows[&p.sha256].multiplayer.elo)
            .collect();
        let mut points = vec![0.0; count];
        let mut changes = vec![0.0; count];
        let survived = |seat: usize| eliminations[seat].map(u64::from).unwrap_or(u64::MAX);
        let weight = 32.0 / (count - 1) as f64;
        for a in 0..count {
            for b in a + 1..count {
                let result = match survived(a).cmp(&survived(b)) {
                    std::cmp::Ordering::Greater => 1.0,
                    std::cmp::Ordering::Equal => 0.5,
                    std::cmp::Ordering::Less => 0.0,
                };
                let expected = 1.0 / (1.0 + 10.0_f64.powf((ratings[b] - ratings[a]) / 400.0));
                let change = weight * (result - expected);
                changes[a] += change;
                changes[b] -= change;
                points[a] += result;
                points[b] += 1.0 - result;
            }
        }
        for hit in round.hits.iter().flatten() {
            if let Some(points) = points.get_mut(hit.owner) {
                *points += if hit.owner == hit.victim { -0.5 } else { 0.5 };
            }
        }
        for (seat, plugin) in entries.iter().enumerate() {
            let ranking = &mut self.rows.get_mut(&plugin.sha256).unwrap().multiplayer;
            ranking.elo += changes[seat];
            ranking.points += points[seat];
            ranking.rounds += 1;
        }
    }

    pub fn clear(&mut self, rounds: &[Round]) {
        self.seen
            .extend(rounds.iter().map(|round| round.id.clone()));
        self.rows.clear();
    }

    pub fn ranked(&self) -> Vec<&Standing> {
        let mut rows: Vec<_> = self.rows.values().collect();
        rows.sort_by(|a, b| {
            b.rate()
                .total_cmp(&a.rate())
                .then_with(|| b.wins.cmp(&a.wins))
                .then_with(|| a.name.cmp(&b.name))
                .then_with(|| a.digest.cmp(&b.digest))
        });
        rows
    }

    pub fn multiplayer_ranked(&self) -> Vec<&Standing> {
        let mut rows: Vec<_> = self
            .rows
            .values()
            .filter(|row| row.multiplayer.rounds > 0)
            .collect();
        rows.sort_by(|a, b| {
            b.multiplayer
                .elo
                .total_cmp(&a.multiplayer.elo)
                .then_with(|| b.multiplayer.points.total_cmp(&a.multiplayer.points))
                .then_with(|| a.name.cmp(&b.name))
                .then_with(|| a.digest.cmp(&b.digest))
        });
        rows
    }

    pub fn export(&self, path: &Path) -> Result<()> {
        persist(path, |file| {
            file.write_all(
                "\u{feff}排名,选手,胜率,胜,平,负,场均击杀,自爆率,混战Elo,混战积分,混战场次\r\n"
                    .as_bytes(),
            )?;
            for (rank, row) in self.ranked().into_iter().enumerate() {
                let (kills, suicides) = row
                    .combat()
                    .map_or((String::new(), String::new()), |(kills, suicides)| {
                        (format!("{kills:.2}"), percent(suicides))
                    });
                let name = row.name.replace('"', "\"\"");
                let prefix = if name.trim_start().starts_with(['=', '+', '-', '@']) {
                    "'"
                } else {
                    ""
                };
                let multiplayer = &row.multiplayer;
                let (elo, points, rounds) = if multiplayer.rounds == 0 {
                    (String::new(), String::new(), String::new())
                } else {
                    (
                        format!("{:.2}", multiplayer.elo),
                        format!("{:.1}", multiplayer.points),
                        multiplayer.rounds.to_string(),
                    )
                };
                writeln!(
                    file,
                    "{},\"{prefix}{name}\",{},{},{},{},{},{},{elo},{points},{rounds}\r",
                    rank + 1,
                    percent(row.rate()),
                    row.wins,
                    row.draws,
                    row.losses,
                    kills,
                    suicides
                )?;
            }
            Ok(())
        })
    }
}

pub fn percent(value: f64) -> String {
    format!("{:.1}%", value * 100.0)
}

pub fn load_json<T: serde::de::DeserializeOwned + Default>(path: &Path) -> Result<T> {
    match File::open(path) {
        Ok(file) => Ok(serde_json::from_reader(file)?),
        Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(T::default()),
        Err(error) => Err(error.into()),
    }
}

pub fn save_json(path: &Path, value: &impl Serialize) -> Result<()> {
    persist(path, |file| {
        serde_json::to_writer_pretty(&mut *file, value)?;
        file.write_all(b"\n")?;
        Ok(())
    })
}

fn persist(path: &Path, write: impl FnOnce(&mut File) -> Result<()>) -> Result<()> {
    let mut temporary = tempfile::NamedTempFile::new_in(path.parent().context("缺少保存目录")?)?;
    write(temporary.as_file_mut())?;
    temporary.as_file().sync_all()?;
    temporary.persist(path)?;
    Ok(())
}

pub fn match_folder(data: &Path) -> PathBuf {
    data.join("matches")
}

#[cfg(test)]
mod tests {
    use super::*;
    use tank_ai_arena::package::Manifest;

    fn entrant(name: &str) -> Plugin {
        Plugin {
            sha256: name.to_owned(),
            archive_name: None,
            manifest: Manifest {
                id: name.to_owned(),
                name: name.to_owned(),
                version: "1.0.0".to_owned(),
                protocol_version: 1,
                platform: "windows-x86_64".to_owned(),
                entrypoint: "bot.exe".to_owned(),
                assets: Vec::new(),
            },
        }
    }

    #[test]
    fn ladder_restores_and_clears_without_recounting_history() -> Result<()> {
        let directory = tempfile::tempdir()?;
        let path = directory.path().join("ladder.json");
        let recipe = Recipe {
            seed: u32::MAX,
            decision_ms: 100,
            duel: false,
            timed: false,
            physics: Physics::Refined,
            entries: vec![entrant("A"), entrant("B"), entrant("C")],
        };
        let mut game = Round {
            id: "first/1".into(),
            recipe,
            tick: 200,
            winner: Some(0),
            valid: true,
            time_limit: false,
            hits: Some(vec![
                Hit {
                    tick: 90,
                    owner: 1,
                    victim: 1,
                },
                Hit {
                    tick: 125,
                    owner: 0,
                    victim: 2,
                },
            ]),
            eliminations: None,
        };
        let mut ledger = Ledger::default();
        assert!(ledger.record(&game));
        assert!(!ledger.record(&game));
        save_json(&path, &ledger)?;
        let mut restored: Ledger = load_json(&path)?;
        assert_eq!(restored.ranked()[0].combat(), Some((1.0, 0.0)));
        assert_eq!(restored.ranked()[1].combat(), Some((0.0, 1.0)));
        let csv = directory.path().join("ladder.csv");
        restored.export(&csv)?;
        assert!(fs::read_to_string(csv)?.contains("1,\"A  ·  v1.0.0\",100.0%,1,0,0,1.00,0.0%"));
        restored.clear(std::slice::from_ref(&game));
        save_json(&path, &restored)?;
        let mut restored: Ledger = load_json(&path)?;
        assert!(!restored.record(&game));
        assert!(restored.ranked().is_empty());
        game.id = "legacy/1".into();
        game.hits = None;
        assert!(restored.record(&game));
        assert_eq!(restored.ranked()[0].combat(), None);
        Ok(())
    }

    #[test]
    fn multiplayer_uses_survival_ties_kills_suicides_and_zero_sum_elo() {
        let round = Round {
            id: "ffa/1".into(),
            recipe: Recipe {
                seed: 29,
                decision_ms: 100,
                duel: false,
                timed: false,
                physics: Physics::Refined,
                entries: ["A", "B", "C", "D"].into_iter().map(entrant).collect(),
            },
            tick: 190,
            winner: Some(0),
            valid: true,
            time_limit: false,
            hits: Some(vec![
                Hit {
                    tick: 20,
                    owner: 2,
                    victim: 2,
                },
                Hit {
                    tick: 20,
                    owner: 1,
                    victim: 3,
                },
            ]),
            eliminations: Some(vec![None, Some(100), Some(20), Some(20)]),
        };
        let mut ladder = Ledger::default();
        assert!(ladder.record(&round));
        assert!(!ladder.record(&round));
        let rows = ladder.multiplayer_ranked();
        assert_eq!(
            rows.iter()
                .map(|row| row.digest.as_str())
                .collect::<Vec<_>>(),
            ["A", "B", "D", "C"]
        );
        assert_eq!(
            rows.iter()
                .map(|row| row.multiplayer.points)
                .collect::<Vec<_>>(),
            [3.0, 2.5, 0.5, 0.0]
        );
        assert_eq!(rows[0].multiplayer.elo, 1516.0);
        assert_eq!(rows[2].multiplayer.elo, rows[3].multiplayer.elo);
        assert!((rows.iter().map(|row| row.multiplayer.elo).sum::<f64>() - 6000.0).abs() < 1e-9);
    }
}
