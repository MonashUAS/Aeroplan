"""Obtain and set up Aeroplan, Aerolink and Proptimiser on Linux, macOS or Windows."""

import argparse
import subprocess
import sys
from pathlib import Path

AEROPLAN = Path(__file__).resolve().parents[1]
REPOSITORIES = (
    ("Aerolink", "https://github.com/MonashUAS/Aerolink.git"),
    ("Proptimiser", "https://github.com/MonashUAS/Propcalc-2_prop-er_faster_stronger.git"),
)


def run(*args, cwd):
    subprocess.run(args, cwd=cwd, check=True)


def checkout(parent, name, url):
    path = parent / name
    if path.exists() or path.is_symlink():
        if path.is_symlink() or not (path / ".git").exists() or not (path / "tools" / "setup_env.py").is_file():
            raise RuntimeError(f"{path} exists but is not a usable {name} checkout with tools/setup_env.py; it was not changed")
        print(f"Using existing {name} checkout without changing its branch or files: {path}", flush=True)
    else:
        print(f"Cloning {name} from its default branch into {path}", flush=True)
        run("git", "clone", url, str(path), cwd=parent)
        if not (path / "tools" / "setup_env.py").is_file():
            raise RuntimeError(f"{path} has no tools/setup_env.py; use a revision containing the suite setup support")
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full", action="store_true", help="enable full setup in each checkout")
    parser.add_argument("--parent", type=Path, default=AEROPLAN.parent, help="directory for the other project checkouts")
    args = parser.parse_args()
    if sys.platform not in ("linux", "darwin", "win32") or sys.version_info < (3, 12):
        raise RuntimeError("Suite setup needs Python 3.12 or newer on Linux, macOS or Windows.")
    parent = args.parent.resolve()
    if not parent.is_dir():
        raise RuntimeError(f"Suite parent {parent} is not a directory; create it first")
    projects = [("Aeroplan", AEROPLAN)] + [(name, checkout(parent, name, url)) for name, url in REPOSITORIES]
    for name, path in projects:
        print(f"\nSetting up {name} ({'full' if args.full else 'core'})", flush=True)
        command = [sys.executable, str(path / "tools" / "setup_env.py")]
        if args.full:
            command.append("--full")
            if name == "Aerolink":
                command.extend(["--aeroplan", str(AEROPLAN)])
        run(*command, cwd=path)
    print("\nSuite setup complete. Each checkout has its own .venv.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, subprocess.CalledProcessError) as err:
        print(f"Suite setup failed: {err}", file=sys.stderr)
        sys.exit(1)
