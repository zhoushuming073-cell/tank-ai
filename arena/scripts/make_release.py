"""Create the Windows desktop archive and GPT-6.2 v4 plugin ZIP."""
import argparse
from pathlib import Path

from package_plugin import package, require_x64_exe, write_zip

ARENA = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bin-dir", type=Path, required=True)
    parser.add_argument("--out", type=Path, default=ARENA / "dist")
    args = parser.parse_args()
    host = args.bin_dir / "Arena.exe"
    require_x64_exe(host)
    contestant = ARENA / "contestants" / "gpt-6.2"
    package(args.bin_dir / "gpt62-v4.exe", contestant / "manifest.json",
            contestant / "README.md", contestant, args.out / "GPT-6.2-v4-plugin.zip")
    output = args.out / "Tank-AI-Arena-Windows-x64.zip"
    write_zip(output, [
        ("Arena.exe", host),
        ("README.md", ARENA / "WINDOWS.md"),
        ("licenses/Arena.txt", ARENA / "LICENSE"),
        ("licenses/Killfield.txt", ARENA.parent / "killfield" / "LICENSE"),
    ])
    print(output)


if __name__ == "__main__":
    main()
