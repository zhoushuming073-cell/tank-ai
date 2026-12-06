//! End-to-end check for the shipped DeepSeek-V4.1-Flash plugin.
//!
//! Everything else in this repository tests the algorithm in-process. This file
//! tests the artefact: it builds the same ZIP a contestant uploads, hands it to
//! `series::run_round`, and lets the host spawn `bot.exe` and drive it over the
//! JSON-lines protocol under the *competitive* rules
//! (`timed: false`, `physics: Compatible`). A fault here is a disqualification,
//! not a loss, so the assertions are about the wire and the process, not the
//! scoreboard.
//!
//! ```text
//! cargo test --test deepseek_plugin -- --nocapture
//! ```

use std::fs::{self, File};
use std::io::Write;
use std::path::Path;

use anyhow::Result;
use tank_ai::{Physics, Rules};
use tank_ai_arena::package::{Manifest, Store};
use tank_ai_arena::series::{self, Outcome};
use tempfile::tempdir;
use zip::write::SimpleFileOptions;
use zip::ZipWriter;

const PLUGIN_EXE: &str = env!("CARGO_BIN_EXE_deepseek-v41-flash");

fn manifest() -> Manifest {
    Manifest {
        id: "deepseek-v41-flash".to_owned(),
        name: "DeepSeek-V4.1-Flash".to_owned(),
        version: "1.1.0".to_owned(),
        protocol_version: 1,
        platform: "windows-x86_64".to_owned(),
        entrypoint: "bot.exe".to_owned(),
        assets: Vec::new(),
    }
}

fn package(path: &Path, version: &str) -> Result<()> {
    let mut manifest = manifest();
    manifest.version = version.to_owned();
    let bot = fs::read(PLUGIN_EXE)?;
    let mut writer = ZipWriter::new(File::create(path)?);
    let options = SimpleFileOptions::default();
    for (name, data) in [
        ("manifest.json", serde_json::to_vec(&manifest)?),
        ("README.md", b"e2e".to_vec()),
        ("bot.exe", bot),
    ] {
        writer.start_file(name, options)?;
        writer.write_all(&data)?;
    }
    writer.finish()?;
    Ok(())
}

const COMPETITIVE: Rules = Rules {
    timed: false,
    physics: Physics::Compatible,
};

/// The real thing: a packaged plugin, two host processes, one seeded map.
#[test]
fn packaged_plugin_plays_a_competitive_round_without_faults() -> Result<()> {
    let temporary = tempdir()?;
    let root = temporary.path();
    let store = Store::new(root)?;
    let data = root.join("data");
    fs::create_dir_all(&data)?;

    let archive = root.join("deepseek.zip");
    package(&archive, "1.1.0")?;
    let (_, plugin) = store.import(&archive)?;

    let mut observer = |_update: tank_ai_arena::spectator::Update<'_>| Ok(());
    let report = series::run_round(
        &store,
        &data,
        20261204,
        100,
        [&plugin, &plugin],
        COMPETITIVE,
        &mut observer,
    )?;

    assert_eq!(report.physics, Physics::Compatible);
    assert!(!report.timed);
    for (seat, fault) in report.game.faults.iter().enumerate() {
        assert!(fault.is_none(), "seat {seat} faulted: {fault:?}");
    }
    assert!(
        report.game.applied_ticks > 60,
        "the match ended after {} ticks",
        report.game.applied_ticks
    );
    assert!(
        matches!(
            report.game.outcome,
            Outcome::Seat0 | Outcome::Seat1 | Outcome::Draw
        ),
        "unexpected outcome {:?}",
        report.game.outcome
    );
    // Mirror match: two copies of the same deterministic bot on an asymmetric
    // map must still produce a legal, terminating duel - and the stderr log the
    // host captured must be empty, because the plugin never writes to it.
    for log in ["game-001-seat0.log", "game-001-seat1.log"] {
        let path = report.directory.join(log);
        let text = fs::read_to_string(&path)?;
        assert!(text.is_empty(), "{log} is not silent: {text}");
    }

    println!(
        "outcome {:?} after {} ticks (decision budget 100 ms)",
        report.game.outcome, report.game.applied_ticks
    );
    Ok(())
}

/// Two different contestants, both packaged, both seats covered: the reference
/// plugin takes one seat and this one the other, then they swap. A wire-level
/// incompatibility between two independently written plugins shows up here and
/// nowhere else.
#[test]
fn packaged_plugin_duels_the_reference_plugin() -> Result<()> {
    let temporary = tempdir()?;
    let root = temporary.path();
    let store = Store::new(root)?;
    let data = root.join("data");
    fs::create_dir_all(&data)?;

    let archive = root.join("deepseek.zip");
    package(&archive, "1.0.1")?;
    let (_, mine) = store.import(&archive)?;

    let reference_zip = root.join("reference.zip");
    let mut reference_manifest = manifest();
    reference_manifest.id = "gpt-6-2".to_owned();
    reference_manifest.name = "GPT-6.2".to_owned();
    let mut writer = ZipWriter::new(File::create(&reference_zip)?);
    let options = SimpleFileOptions::default();
    for (name, data) in [
        ("manifest.json", serde_json::to_vec(&reference_manifest)?),
        ("README.md", b"reference".to_vec()),
        ("bot.exe", fs::read(env!("CARGO_BIN_EXE_gpt62-v3"))?),
    ] {
        writer.start_file(name, options)?;
        writer.write_all(&data)?;
    }
    writer.finish()?;
    let (_, reference) = store.import(&reference_zip)?;

    let mut wins = 0;
    for seed in [9001u32, 9002] {
        for swapped in [false, true] {
            let seats = if swapped {
                [&reference, &mine]
            } else {
                [&mine, &reference]
            };
            let mut observer = |_update: tank_ai_arena::spectator::Update<'_>| Ok(());
            let report =
                series::run_round(&store, &data, seed, 100, seats, COMPETITIVE, &mut observer)?;
            for (seat, fault) in report.game.faults.iter().enumerate() {
                assert!(fault.is_none(), "seed {seed} seat {seat}: {fault:?}");
            }
            let mine_seat = usize::from(swapped);
            if report.game.outcome == Outcome::Seat0 && mine_seat == 0
                || report.game.outcome == Outcome::Seat1 && mine_seat == 1
            {
                wins += 1;
            }
            println!(
                "seed {seed} swapped {swapped}: {:?} in {} ticks",
                report.game.outcome, report.game.applied_ticks
            );
        }
    }
    println!("won {wins} of 4 against the reference plugin");
    Ok(())
}
