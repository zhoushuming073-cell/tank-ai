use std::fs::{self, File};
use std::io::Write;
use std::path::Path;

use anyhow::Result;
use tank_ai_arena::package::{Import, Manifest, Store};
use tank_ai_arena::series::{self, Outcome, Settings};
use tempfile::tempdir;
use zip::write::SimpleFileOptions;
use zip::ZipWriter;

const PLUGIN_EXE: &str = env!("CARGO_BIN_EXE_test_v1_fixture");

fn zip(path: &Path, manifest: &Manifest, bot: &[u8], extra: &[(&str, &[u8])]) -> Result<()> {
    let mut writer = ZipWriter::new(File::create(path)?);
    let options = SimpleFileOptions::default();
    for (name, data) in [
        ("manifest.json", serde_json::to_vec(manifest)?.as_slice()),
        ("README.md", b"test plugin"),
        ("bot.exe", bot),
    ]
    .into_iter()
    .chain(extra.iter().copied())
    {
        writer.start_file(name, options)?;
        writer.write_all(data)?;
    }
    writer.finish()?;
    Ok(())
}

fn manifest(version: &str) -> Manifest {
    Manifest {
        id: "gpt-6-2".to_owned(),
        name: "GPT-6.2".to_owned(),
        version: version.to_owned(),
        protocol_version: 1,
        platform: "windows-x86_64".to_owned(),
        entrypoint: "bot.exe".to_owned(),
        assets: Vec::new(),
    }
}

#[test]
fn import_persists_versions_and_recovers_the_same_zip() -> Result<()> {
    let temporary = tempdir()?;
    let store = Store::new(temporary.path())?;
    let base = temporary.path().join("v3.zip");
    zip(&base, &manifest("3.0.0"), b"original", &[])?;
    let (kind, old) = store.import(&base)?;
    assert_eq!(kind, Import::Installed);
    assert_eq!(old.display_name(), "v3");
    assert_eq!(
        store.import(&base)?,
        (Import::AlreadyInstalled, old.clone())
    );
    let renamed = temporary.path().join("doubao.ZIP");
    fs::copy(&base, &renamed)?;
    let (kind, alias) = store.import(&renamed)?;
    assert_eq!(kind, Import::AlreadyInstalled);
    assert_eq!(alias, old);
    assert_eq!(alias.display_name(), "doubao");
    assert_eq!(store.catalog()?.plugins[0].display_name(), "doubao");
    store.set_default(&old)?;

    let changed = temporary.path().join("changed.zip");
    zip(&changed, &manifest("3.0.0"), b"different", &[])?;
    assert!(store
        .import(&changed)
        .unwrap_err()
        .to_string()
        .contains("different package"));
    let next = temporary.path().join("v3.1.zip");
    zip(&next, &manifest("3.1.0"), b"new", &[])?;
    let (_, new) = store.import(&next)?;
    let catalog = Store::new(temporary.path())?.catalog()?;
    assert_eq!(catalog.plugins, vec![new, old.clone()]);
    assert!(catalog.is_default(&old));

    let archive = temporary.path().join("plugins/gpt-6-2/3.0.0/package.zip");
    fs::write(archive, b"broken")?;
    assert!(store.prepare(&old, temporary.path()).is_err());
    assert_eq!(store.import(&base)?.0, Import::Repaired);
    let extracted = store.prepare(&old, temporary.path())?;
    assert_eq!(fs::read(extracted.path().join("bot.exe"))?, b"original");
    Ok(())
}

#[test]
fn reject_traversal_collisions_and_missing_assets() -> Result<()> {
    let temporary = tempdir()?;
    let directory = temporary.path();
    let store = Store::new(directory)?;
    let path = directory.join("bad.zip");
    let manifest = manifest("3.0.0");
    for extra in [
        vec![("../unexpected", &b"x"[..])],
        vec![
            ("model/file.bin", &b"x"[..]),
            ("MODEL/config.json", &b"x"[..]),
        ],
        vec![("CON.txt", &b"x"[..])],
    ] {
        zip(&path, &manifest, b"original", &extra)?;
        assert!(store.import(&path).is_err());
    }
    zip(&path, &manifest, b"original", &[("bad.exe", b"anything")])?;
    let mut data = fs::read(&path)?;
    for i in 0..data.len() - 7 {
        if &data[i..i + 7] == b"bad.exe" {
            data[i..i + 7].copy_from_slice(b"bot.exe");
        }
    }
    fs::write(&path, data)?;
    assert!(store
        .import(&path)
        .unwrap_err()
        .to_string()
        .contains("duplicate"));
    let mut with_asset = manifest.clone();
    with_asset.assets.push("model/weights.bin".to_owned());
    zip(&path, &with_asset, b"original", &[])?;
    assert!(store
        .import(&path)
        .unwrap_err()
        .to_string()
        .contains("model/weights.bin"));
    assert!(store.catalog()?.plugins.is_empty());
    Ok(())
}

#[test]
fn seed_is_replayed_with_swapped_seats_and_faults_are_scored() -> Result<()> {
    let temporary = tempdir()?;
    let data = temporary.path();
    let store = Store::new(data)?;
    let path = data.join("gpt.zip");
    zip(&path, &manifest("3.0.0"), &fs::read(PLUGIN_EXE)?, &[])?;
    let (_, actual) = store.import(&path)?;
    let broken = data.join("broken.zip");
    zip(&broken, &manifest("3.0.1"), b"not an executable", &[])?;
    let (_, broken) = store.import(&broken)?;
    let settings = Settings {
        start_seed: 12345,
        seed_count: 1,
        decision_ms: 500,
    };
    let result = series::run(
        &store,
        data,
        settings,
        actual.clone(),
        broken.clone(),
        |_, _| {},
    )?;
    assert_eq!(result.score.a_wins, 2);
    assert_eq!(result.games[0].outcome, Outcome::Seat0);
    assert_eq!(result.games[1].outcome, Outcome::Seat1);
    assert_eq!(result.games[0].seats, [actual.clone(), broken.clone()]);
    assert_eq!(result.games[1].seats, [broken.clone(), actual]);
    for (index, game) in result.games.iter().enumerate() {
        assert_eq!(game.seed, 12345);
        assert_eq!(game.swapped, index == 1);
        assert_eq!(game.applied_ticks, 0);
        assert!(game.faults[1 - index]
            .as_deref()
            .unwrap()
            .contains("launch bot.exe"));
        assert!(game.faults[index].is_none());
    }
    assert!(result.directory.join("result.json").is_file());
    let result = series::run(&store, data, settings, broken.clone(), broken, |_, _| {})?;
    assert_eq!(result.score.invalid, 2);
    assert!(result
        .games
        .iter()
        .all(|game| game.faults.iter().all(Option::is_some)));
    Ok(())
}
