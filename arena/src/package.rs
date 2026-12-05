use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File};
use std::io::{self, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

use anyhow::{bail, ensure, Context, Result};
use serde::{de::DeserializeOwned, Deserialize, Serialize};
use sha2::{Digest, Sha256};
use tempfile::{NamedTempFile, TempDir};
use zip::ZipArchive;

use crate::protocol;

const MAX_ZIP: u64 = 128 * 1024 * 1024;
const MAX_EXPANDED: u64 = 256 * 1024 * 1024;
const MAX_ITEMS: usize = 512;
const MAX_JSON: u64 = 64 * 1024;
const PLATFORM: &str = "windows-x86_64";

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Manifest {
    pub id: String,
    pub name: String,
    pub version: String,
    pub protocol_version: u32,
    pub platform: String,
    pub entrypoint: String,
    pub assets: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Plugin {
    pub manifest: Manifest,
    pub sha256: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub archive_name: Option<String>,
}

// The import filename is presentation metadata. The manifest and hash still
// identify the same locked package when it is renamed or replayed.
impl PartialEq for Plugin {
    fn eq(&self, other: &Self) -> bool {
        self.manifest == other.manifest && self.sha256 == other.sha256
    }
}

impl Eq for Plugin {}

impl Plugin {
    pub fn display_name(&self) -> &str {
        self.archive_name.as_deref().unwrap_or(&self.manifest.name)
    }

    pub fn label(&self) -> String {
        format!("{}  ·  v{}", self.display_name(), self.manifest.version)
    }
}

#[derive(Debug, PartialEq, Eq)]
pub enum Import {
    Installed,
    AlreadyInstalled,
    Repaired,
}

#[derive(Default)]
pub struct Catalog {
    pub plugins: Vec<Plugin>,
    pub defaults: BTreeMap<String, String>,
    pub warnings: Vec<String>,
}

impl Catalog {
    pub fn is_default(&self, plugin: &Plugin) -> bool {
        self.defaults.get(&plugin.manifest.id) == Some(&plugin.manifest.version)
    }
}

#[derive(Clone)]
pub struct Store {
    root: PathBuf,
}

impl Store {
    pub fn new(data: &Path) -> Result<Self> {
        fs::create_dir_all(data)?;
        let root = fs::canonicalize(data)?.join("plugins");
        fs::create_dir_all(&root)?;
        Ok(Self { root })
    }

    fn installed_dir(&self, plugin: &Plugin) -> PathBuf {
        self.root
            .join(&plugin.manifest.id)
            .join(&plugin.manifest.version)
    }

    pub fn import(&self, source: &Path) -> Result<(Import, Plugin)> {
        let stage = tempfile::Builder::new()
            .prefix(".import-")
            .tempdir_in(&self.root)?;
        let zip_path = stage.path().join("package.zip");
        let mut staged_zip = File::create(&zip_path)?;
        let len = io::copy(&mut File::open(source)?.take(MAX_ZIP + 1), &mut staged_zip)?;
        ensure!(len <= MAX_ZIP, "ZIP exceeds 128 MiB");
        staged_zip.sync_all()?;
        drop(staged_zip);
        let mut zip = File::open(&zip_path)?;
        let sha256 = hash(&mut zip)?;
        let manifest = inspect(zip, None)?;
        let plugin = Plugin {
            manifest,
            sha256,
            archive_name: archive_name(source),
        };
        write_json(&stage.path().join("plugin.json"), &plugin)?;
        let dest = self.installed_dir(&plugin);
        fs::create_dir_all(dest.parent().context("missing plugin parent")?)?;

        if let Err(error) = fs::rename(stage.path(), &dest) {
            if !dest.is_dir() {
                return Err(error).context("publish plugin");
            }
            let installed: Plugin = read_json(&dest.join("plugin.json"))?;
            ensure!(
                installed == plugin,
                "{} {} already exists with a different package; increase the version",
                plugin.manifest.id,
                plugin.manifest.version
            );
            let archive_path = dest.join("package.zip");
            if File::open(&archive_path)
                .and_then(|mut f| hash(&mut f))
                .as_ref()
                .ok()
                == Some(&plugin.sha256)
            {
                if installed.archive_name != plugin.archive_name {
                    write_json(&dest.join("plugin.json"), &plugin)?;
                }
                return Ok((Import::AlreadyInstalled, plugin));
            }
            let mut replacement = NamedTempFile::new_in(&dest)?;
            io::copy(&mut File::open(zip_path)?, &mut replacement)?;
            replacement.as_file().sync_all()?;
            replacement.persist(&archive_path)?;
            if installed.archive_name != plugin.archive_name {
                write_json(&dest.join("plugin.json"), &plugin)?;
            }
            return Ok((Import::Repaired, plugin));
        }
        Ok((Import::Installed, plugin))
    }

    /// Older receipts can recover their names when the original ZIPs are still
    /// next to the executable. Only an exact checksum match can supply a name.
    pub fn recover_archive_names(&self, folder: &Path, catalog: &mut Catalog) -> Result<()> {
        let mut missing: BTreeMap<_, _> = catalog
            .plugins
            .iter_mut()
            .filter(|plugin| plugin.archive_name.is_none())
            .map(|plugin| (plugin.sha256.clone(), plugin))
            .collect();
        if missing.is_empty() {
            return Ok(());
        }
        let mut archives: Vec<_> = fs::read_dir(folder)?
            .filter_map(|entry| entry.ok())
            .map(|entry| entry.path())
            .filter(|path| {
                path.extension()
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("ZIP"))
            })
            .collect();
        archives.sort();
        for path in archives {
            let Ok(digest) = File::open(&path).and_then(|mut file| hash(&mut file)) else {
                continue;
            };
            if let Some(plugin) = missing.remove(&digest) {
                plugin.archive_name = archive_name(&path);
                write_json(&self.installed_dir(plugin).join("plugin.json"), plugin)?;
                if missing.is_empty() {
                    break;
                }
            }
        }
        Ok(())
    }

    pub fn catalog(&self) -> Result<Catalog> {
        let mut catalog = Catalog::default();
        for entrant in fs::read_dir(&self.root)? {
            let entrant = entrant?;
            let id = entrant.file_name().to_string_lossy().into_owned();
            if !entrant.file_type()?.is_dir() || !valid_id(&id) {
                continue;
            }
            let mut versions = Vec::new();
            for entry in fs::read_dir(entrant.path())? {
                let entry = entry?;
                let version = entry.file_name().to_string_lossy().into_owned();
                if !entry.file_type()?.is_dir() || version_parts(&version).is_none() {
                    continue;
                }
                let result = (|| {
                    let plugin: Plugin = read_json(&entry.path().join("plugin.json"))?;
                    validate_manifest(&plugin.manifest)?;
                    ensure!(
                        plugin.manifest.id == id && plugin.manifest.version == version,
                        "receipt path mismatch"
                    );
                    ensure!(
                        plugin.sha256.len() == 64
                            && plugin.sha256.bytes().all(|c| c.is_ascii_hexdigit()),
                        "invalid SHA-256"
                    );
                    ensure!(
                        entry.path().join("package.zip").is_file(),
                        "package.zip is missing"
                    );
                    Ok(plugin)
                })();
                match result {
                    Ok(plugin) => versions.push(plugin),
                    Err(error) => catalog.warnings.push(format!("{id} {version} · {error:#}")),
                }
            }
            versions.sort_by_key(|p| std::cmp::Reverse(version_parts(&p.manifest.version)));
            let selected = read_json::<String>(&entrant.path().join("default.json")).ok();
            if let Some(default) = versions
                .iter()
                .find(|p| Some(&p.manifest.version) == selected.as_ref())
                .or_else(|| versions.first())
            {
                catalog
                    .defaults
                    .insert(id, default.manifest.version.clone());
            }
            catalog.plugins.extend(versions);
        }
        catalog.plugins.sort_by(|a, b| {
            a.manifest.id.cmp(&b.manifest.id).then_with(|| {
                version_parts(&b.manifest.version).cmp(&version_parts(&a.manifest.version))
            })
        });
        Ok(catalog)
    }

    pub fn set_default(&self, plugin: &Plugin) -> Result<()> {
        validate_manifest(&plugin.manifest)?;
        let dir = self.installed_dir(plugin);
        ensure!(
            &read_json::<Plugin>(&dir.join("plugin.json"))? == plugin,
            "installed version changed"
        );
        write_json(
            &self.root.join(&plugin.manifest.id).join("default.json"),
            &plugin.manifest.version,
        )
    }

    pub fn prepare(&self, plugin: &Plugin, working: &Path) -> Result<TempDir> {
        validate_manifest(&plugin.manifest)?;
        let archive = self.installed_dir(plugin).join("package.zip");
        let mut zip = File::open(&archive)
            .with_context(|| format!("open {}; reimport the original ZIP", plugin.label()))?;
        ensure!(
            hash(&mut zip)? == plugin.sha256,
            "{} ZIP checksum changed; reimport the original ZIP",
            plugin.label()
        );
        let sandbox = tempfile::Builder::new()
            .prefix("bot-")
            .tempdir_in(working)?;
        ensure!(
            inspect(zip, Some(sandbox.path()))? == plugin.manifest,
            "locked manifest changed"
        );
        Ok(sandbox)
    }
}

fn archive_name(path: &Path) -> Option<String> {
    path.file_stem()
        .map(|name| name.to_string_lossy().into_owned())
}

fn hash(file: &mut File) -> io::Result<String> {
    if file.metadata()?.len() > MAX_ZIP {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "ZIP exceeds 128 MiB",
        ));
    }
    let mut digest = Sha256::new();
    io::copy(&mut file.take(MAX_ZIP + 1), &mut digest)?;
    file.rewind()?;
    Ok(format!("{:x}", digest.finalize()))
}

fn reserved(segment: &str) -> bool {
    let stem = segment
        .split('.')
        .next()
        .unwrap_or("")
        .trim_end()
        .to_ascii_uppercase();
    matches!(stem.as_str(), "CON" | "PRN" | "AUX" | "NUL")
        || (stem.len() == 4
            && (stem.starts_with("COM") || stem.starts_with("LPT"))
            && matches!(stem.as_bytes()[3], b'0'..=b'9'))
}

fn valid_id(id: &str) -> bool {
    let alnum = |c: u8| c.is_ascii_lowercase() || c.is_ascii_digit();
    !id.is_empty()
        && id.len() <= 64
        && alnum(id.as_bytes()[0])
        && alnum(id.as_bytes()[id.len() - 1])
        && !reserved(id)
        && id.bytes().all(|c| alnum(c) || c == b'-')
}

fn version_parts(version: &str) -> Option<[u32; 3]> {
    let mut parts = version.split('.');
    let mut numbers = [0; 3];
    for number in &mut numbers {
        let part = parts.next()?;
        if part.is_empty()
            || (part.len() > 1 && part.starts_with('0'))
            || !part.bytes().all(|c| c.is_ascii_digit())
        {
            return None;
        }
        *number = part.parse().ok()?;
    }
    parts.next().is_none().then_some(numbers)
}

fn validate_path(path: &str) -> Result<()> {
    ensure!(
        !path.is_empty() && path.len() <= 180,
        "invalid ZIP path length"
    );
    for segment in path.split('/') {
        ensure!(
            !segment.is_empty()
                && segment.len() <= 80
                && !segment.ends_with(['.', ' '])
                && !segment.starts_with(' ')
                && !reserved(segment)
                && segment
                    .bytes()
                    .all(|c| c.is_ascii_alphanumeric() || b"._- ".contains(&c)),
            "invalid Windows ZIP path: {path}"
        );
    }
    Ok(())
}

fn validate_manifest(manifest: &Manifest) -> Result<()> {
    ensure!(valid_id(&manifest.id), "invalid plugin ID");
    ensure!(
        !manifest.name.trim().is_empty()
            && manifest.name.chars().count() <= 100
            && !manifest.name.chars().any(char::is_control),
        "invalid plugin name"
    );
    ensure!(
        version_parts(&manifest.version).is_some(),
        "invalid version (expected x.y.z)"
    );
    ensure!(
        matches!(
            manifest.protocol_version,
            protocol::VERSION | protocol::FULL_FIELD_VERSION
        ),
        "unsupported protocol {}",
        manifest.protocol_version
    );
    ensure!(
        manifest.platform == PLATFORM,
        "unsupported platform {}",
        manifest.platform
    );
    ensure!(
        manifest.entrypoint == "bot.exe",
        "entrypoint must be bot.exe"
    );
    let mut assets = BTreeSet::new();
    for path in &manifest.assets {
        validate_path(path)?;
        ensure!(
            !["manifest.json", "bot.exe", "README.md"]
                .iter()
                .any(|name| path.eq_ignore_ascii_case(name))
                && assets.insert(path.to_ascii_lowercase()),
            "invalid or duplicate asset: {path}"
        );
    }
    Ok(())
}

fn inspect(mut reader: File, destination: Option<&Path>) -> Result<Manifest> {
    let (entries, directory_offset) = zip_directory(&mut reader)?;
    let mut archive = ZipArchive::new(reader).context("invalid ZIP archive")?;
    ensure!(
        archive.len() == entries
            && archive.central_directory_start() == directory_offset
            && archive.offset() == 0,
        "duplicate ZIP entries or inconsistent central directory"
    );
    let mut paths = BTreeMap::new();
    let mut explicit = BTreeSet::new();
    let mut files = BTreeSet::new();
    let mut manifest = None;
    let mut total = 0u64;

    // Using decompressed sizes both before and during each copy bounds disk use.
    for index in 0..archive.len() {
        let mut entry = archive.by_index(index)?;
        let directory = entry.is_dir();
        let name = entry.name().trim_end_matches('/').to_owned();
        ensure!(
            !directory || entry.name().strip_suffix('/') == Some(&name),
            "invalid directory path"
        );
        validate_path(&name)?;
        let mode = entry.unix_mode().unwrap_or(0) & 0o170000;
        ensure!(
            mode == 0 || (directory && mode == 0o040000) || (!directory && mode == 0o100000),
            "links and special files are forbidden: {name}"
        );
        ensure!(
            explicit.insert(name.to_ascii_lowercase()),
            "duplicate ZIP path: {name}"
        );
        for (end, _) in name.match_indices('/') {
            register_path(&mut paths, &name[..end], true)?;
        }
        register_path(&mut paths, &name, directory)?;
        if directory {
            ensure!(entry.size() == 0, "directory contains data: {name}");
            continue;
        }

        let size = entry.size();
        total = total.checked_add(size).context("size overflow")?;
        ensure!(total <= MAX_EXPANDED, "expanded ZIP exceeds 256 MiB");
        files.insert(name.clone());
        let mut output = match destination {
            Some(root) => {
                let path = root.join(&name);
                fs::create_dir_all(path.parent().context("missing output parent")?)?;
                Some(File::options().write(true).create_new(true).open(path)?)
            }
            None => None,
        };
        let mut bounded = entry.by_ref().take(size + 1);
        let written = if name == "manifest.json" {
            ensure!(size <= MAX_JSON, "manifest exceeds 64 KiB");
            let mut bytes = Vec::new();
            bounded.read_to_end(&mut bytes)?;
            if let Some(file) = &mut output {
                file.write_all(&bytes)?;
            }
            manifest =
                Some(serde_json::from_slice::<Manifest>(&bytes).context("invalid manifest.json")?);
            bytes.len() as u64
        } else if let Some(file) = &mut output {
            io::copy(&mut bounded, file)?
        } else {
            io::copy(&mut bounded, &mut io::sink())?
        };
        ensure!(written == size, "ZIP size mismatch for {name}");
        ensure!(name != "bot.exe" || size != 0, "bot.exe is empty");
    }

    let manifest = manifest.context("missing root manifest.json")?;
    validate_manifest(&manifest)?;
    for name in ["bot.exe", "README.md"]
        .into_iter()
        .chain(manifest.assets.iter().map(String::as_str))
    {
        ensure!(files.contains(name), "missing package file: {name}");
    }
    Ok(manifest)
}

// The ZIP library indexes entries by name. Compare its entry count with the
// central directory count to detect exact duplicate names before extracting.
fn zip_directory(file: &mut File) -> Result<(usize, u64)> {
    let size = file.metadata()?.len();
    ensure!((22..=MAX_ZIP).contains(&size), "invalid ZIP size");
    let start = size.saturating_sub(22 + u16::MAX as u64);
    file.seek(SeekFrom::Start(start))?;
    let mut tail = Vec::new();
    file.take(size - start).read_to_end(&mut tail)?;
    let footer = (0..=tail.len().saturating_sub(22))
        .rev()
        .find(|&i| {
            tail.get(i..i + 4) == Some(b"PK\x05\x06")
                && i + 22 + u16::from_le_bytes([tail[i + 20], tail[i + 21]]) as usize == tail.len()
        })
        .context("missing ZIP central directory footer")?;
    let bytes = &tail[footer..];
    let short = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]) as usize;
    let long = |i: usize| u32::from_le_bytes(bytes[i..i + 4].try_into().unwrap()) as u64;
    let entries = short(10);
    let directory_offset = long(16);
    ensure!(
        (1..=MAX_ITEMS).contains(&entries) && short(8) == entries,
        "ZIP must contain 1–512 entries in one archive"
    );
    ensure!(
        short(4) == 0 && short(6) == 0 && directory_offset + long(12) == start + footer as u64,
        "split, ZIP64 or wrapped ZIP archives are unsupported"
    );
    file.rewind()?;
    Ok((entries, directory_offset))
}

fn register_path(
    paths: &mut BTreeMap<String, (String, bool)>,
    path: &str,
    directory: bool,
) -> Result<()> {
    let key = path.to_ascii_lowercase();
    if let Some((spelling, was_dir)) = paths.get(&key) {
        if spelling != path || *was_dir != directory {
            bail!("ZIP path collision: {path} and {spelling}");
        }
    } else {
        paths.insert(key, (path.to_owned(), directory));
    }
    Ok(())
}

fn read_json<T: DeserializeOwned>(path: &Path) -> Result<T> {
    let file = File::open(path).with_context(|| format!("read {}", path.display()))?;
    ensure!(
        file.metadata()?.len() <= MAX_JSON,
        "oversized JSON: {}",
        path.display()
    );
    Ok(serde_json::from_reader(file.take(MAX_JSON))?)
}

fn write_json(path: &Path, data: &impl Serialize) -> Result<()> {
    let mut temporary = NamedTempFile::new_in(path.parent().context("missing JSON parent")?)?;
    serde_json::to_writer_pretty(&mut temporary, data)?;
    temporary.write_all(b"\n")?;
    temporary.as_file().sync_all()?;
    temporary.persist(path)?;
    Ok(())
}
