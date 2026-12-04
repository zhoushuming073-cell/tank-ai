"""Build an Arena v1 Windows plugin ZIP from a compiled entrypoint and its assets."""
import argparse
import json
import re
import struct
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

ROOT_FILES = {"manifest.json", "bot.exe", "readme.md"}
DEVICE = re.compile(r"CON|PRN|AUX|NUL|COM[0-9]|LPT[0-9]", re.IGNORECASE)


def require_x64_exe(path):
    with path.open("rb") as executable:
        header = executable.read(64)
        if len(header) == 64 and header.startswith(b"MZ"):
            offset = struct.unpack_from("<I", header, 60)[0]
            executable.seek(offset)
            pe = executable.read(26)
            if (len(pe) == 26 and pe.startswith(b"PE\0\0\x64\x86")
                    and pe[24:] == b"\x0b\x02"
                    and struct.unpack_from("<H", pe, 22)[0] & 0x2000 == 0):
                return
    raise ValueError(f"Expected a Windows x64 PE executable: {path}")


def write_zip(path, files):
    path.parent.mkdir(parents=True, exist_ok=True)
    with ZipFile(path, "w", compression=ZIP_DEFLATED, allowZip64=False) as archive:
        for name, source in files:
            entry = ZipInfo(name, date_time=(2000, 1, 1, 0, 0, 0))
            archive.writestr(entry, source.read_bytes(), compress_type=ZIP_DEFLATED)


def safe_member(name):
    return isinstance(name, str) and 1 <= len(name) <= 180 and all(
        1 <= len(part) <= 80
        and re.fullmatch(r"[a-zA-Z0-9_. -]+", part)
        and not part.startswith(" ")
        and not part.endswith((".", " "))
        and not DEVICE.fullmatch(part.split(".")[0].rstrip())
        for part in name.split("/")
    )


def package(executable, manifest, readme, assets_root, output):
    require_x64_exe(executable)
    meta = json.loads(manifest.read_text(encoding="utf-8"))
    expected = {"id", "name", "version", "protocol_version", "platform", "entrypoint", "assets"}
    if (not isinstance(meta, dict) or meta.keys() != expected
            or type(meta["protocol_version"]) is not int or meta["protocol_version"] not in (1, 2)
            or meta["platform"] != "windows-x86_64" or meta["entrypoint"] != "bot.exe"):
        raise ValueError("Expected a v1 windows-x86_64 manifest with entrypoint bot.exe")
    plugin_id, title, version = meta["id"], meta["name"], meta["version"]
    if (not isinstance(plugin_id, str) or not re.fullmatch(r"[a-z0-9](?:[a-z0-9-]{0,62}[a-z0-9])?", plugin_id)
            or DEVICE.fullmatch(plugin_id)
            or not isinstance(title, str) or not 1 <= len(title.strip()) <= len(title) <= 100
            or any(ord(char) < 32 or 127 <= ord(char) <= 159 for char in title)
            or not isinstance(version, str) or not re.fullmatch(r"(0|[1-9][0-9]*)(\.(0|[1-9][0-9]*)){2}", version)
            or any(int(part) > 4294967295 for part in version.split("."))):
        raise ValueError("Invalid id, name or version")
    files = [("manifest.json", manifest), ("bot.exe", executable), ("README.md", readme)]
    root = assets_root.resolve()
    paths = {name: (name, False) for name in ROOT_FILES}
    assets = meta["assets"]
    if not isinstance(assets, list):
        raise ValueError("assets must be an array of file paths")
    for name in assets:
        if not safe_member(name):
            raise ValueError(f"Invalid asset path: {name!r}")
        parts = name.split("/")
        for index in range(1, len(parts) + 1):
            prefix = "/".join(parts[:index])
            directory = index < len(parts)
            previous = paths.setdefault(prefix.lower(), (prefix, directory))
            if previous != (prefix, directory) or (not directory and prefix.lower() in ROOT_FILES):
                raise ValueError(f"Case or path collision: {name!r}")
        if any(member.lower() == name.lower() for member, _ in files):
            raise ValueError(f"Duplicate asset path: {name!r}")
        source = (root / name).resolve(strict=True)
        if not source.is_relative_to(root) or not source.is_file():
            raise ValueError(f"Asset must be a file under {root}: {name}")
        files.append((name, source))

    if (len(files) > 512 or manifest.stat().st_size > 64 * 1024
            or sum(path.stat().st_size for _, path in files) > 256 * 1024 * 1024):
        raise ValueError("Package exceeds Arena's file count or expanded size limits")
    # Build only after inputs are verified, then replace the output in one step.
    from tempfile import TemporaryDirectory

    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as stage:
        candidate = Path(stage) / "plugin.zip"
        write_zip(candidate, files)
        if candidate.stat().st_size > 128 * 1024 * 1024:
            raise ValueError("Compressed package exceeds 128 MiB")
        candidate.replace(output)
    print(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, required=True)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--readme", type=Path, required=True)
    parser.add_argument("--assets-root", type=Path, default=Path("."))
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    try:
        package(args.exe, args.manifest, args.readme, args.assets_root, args.out)
    except (OSError, ValueError) as error:
        parser.exit(1, f"Packaging failed: {error}\n")


if __name__ == "__main__":
    main()
