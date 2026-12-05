#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

use std::ffi::OsString;
use std::path::PathBuf;

use anyhow::{ensure, Context, Result};
use tank_ai_arena::melee;
use tank_ai_arena::package::{Import, Store};
use tank_ai_arena::series::{self, Settings};
use tank_ai_arena::spectator::Frame;

#[cfg(windows)]
mod desktop;
#[cfg(windows)]
mod battlefield;
#[cfg(windows)]
mod tournament;
#[cfg(windows)]
mod sidebar;
#[cfg(windows)]
mod video;

fn main() {
    let mut args = std::env::args_os().skip(1);
    let Some(command) = args.next() else {
        #[cfg(windows)]
        if let Err(error) = desktop::run() {
            desktop::show_error(&format!("{error:#}"));
            std::process::exit(1);
        }
        #[cfg(not(windows))]
        eprintln!("The desktop interface runs on Windows. Use --smoke PLUGIN.zip DATA for a headless self-match.");
        return;
    };
    let zip = args.next();
    let data = args.next();
    let result = match (command.to_str(), args.next()) {
        (Some("--smoke"), None) => smoke(zip, data.clone()),
        (Some("--smoke-ffa"), None) => smoke_melee(zip, data.clone()),
        _ => Err(anyhow::anyhow!("usage: Arena.exe (--smoke | --smoke-ffa) PLUGIN.zip DATA")),
    };
    if let Err(error) = result {
        let message = format!("{error:#}");
        eprintln!("{message}");
        if let Some(data) = data {
            let path = PathBuf::from(data);
            let _ = std::fs::create_dir_all(&path);
            let _ = std::fs::write(path.join("smoke-error.txt"), message);
        }
        std::process::exit(1);
    }
}

fn smoke(zip: Option<OsString>, data: Option<OsString>) -> Result<()> {
    let zip = PathBuf::from(zip.context("missing plugin ZIP")?);
    let data = PathBuf::from(data.context("missing output directory")?);
    let store = Store::new(&data)?;
    let (_, plugin) = store.import(&zip)?;
    ensure!(
        store.import(&zip)? == (Import::AlreadyInstalled, plugin.clone()),
        "duplicate import was not detected"
    );
    store.set_default(&plugin)?;
    let mut frames = Vec::new();
    let result = series::run_observed(
        &store,
        &data,
        Settings {
            start_seed: 12345,
            seed_count: 1,
            decision_ms: 500,
        },
        plugin.clone(),
        plugin,
        |_, _, _| {},
        Some(&mut |game, swapped, obs| frames.push(Frame::capture(game, swapped, obs))),
    )?;
    ensure!(
        result.games.len() == 2
            && result
                .games
                .iter()
                .all(|game| { game.applied_ticks > 0 && game.faults.iter().all(Option::is_none) }),
        "self-match failed; inspect {}",
        result.directory.display()
    );
    let mut observed = frames.iter();
    for (index, game) in result.games.iter().enumerate() {
        for tick in 0..=game.applied_ticks {
            let frame = observed.next().context("missing spectator frame")?;
            ensure!(
                frame.game == index as u32 + 1 && frame.swapped == game.swapped && frame.tick == tick,
                "spectator frame does not match the engine tick"
            );
        }
    }
    ensure!(observed.next().is_none(), "unexpected spectator frame");
    ensure!(frames.iter().any(|frame| !frame.bullets.is_empty()), "spectator recorded no shots");
    serde_json::to_writer(std::fs::File::create(data.join("spectator.json"))?, &frames)?;
    println!("{}", result.directory.display());
    Ok(())
}


fn smoke_melee(zip: Option<OsString>, data: Option<OsString>) -> Result<()> {
    let zip = PathBuf::from(zip.context("missing plugin ZIP")?);
    let data = PathBuf::from(data.context("missing output directory")?);
    let store = Store::new(&data)?;
    let (_, plugin) = store.import(&zip)?;
    let mut frames = Vec::new();
    let result = melee::run(
        &store,
        &data,
        12345,
        500,
        vec![plugin; melee::MAX_TANKS],
        |view| frames.push(Frame::melee(view)),
    )?;
    ensure!(result.entrants.iter().all(|entry| entry.fault.is_none()), "free-for-all bot fault; inspect {}", result.directory.display());
    ensure!(
        frames.len() == result.applied_ticks as usize + 1
            && frames.iter().enumerate().all(|(tick, frame)| {
                frame.tick as usize == tick && frame.tanks.len() == melee::MAX_TANKS
            })
            && frames.first().is_some_and(|frame| frame.tanks.iter().all(|tank| tank.alive))
            && frames.iter().any(|frame| !frame.bullets.is_empty())
            && result.entrants.iter().any(|entry| entry.eliminated_at.is_some()),
        "missing live free-for-all states or eliminations"
    );
    serde_json::to_writer(std::fs::File::create(data.join("free-for-all.json"))?, &frames)?;
    println!("{}", result.directory.display());
    Ok(())
}
