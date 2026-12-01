"""Set up the AeroPlan checkout on Linux, macOS or Windows."""

import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VENV = ROOT / ".venv"
SUPPORTED = ("linux", "darwin", "win32")


def run(*args):
    subprocess.run(args, cwd=ROOT, check=True)


def python_in_venv():
    if VENV.is_symlink():
        raise RuntimeError(f"{VENV} is a symlink; use a checkout with its own .venv")
    python = VENV / ("Scripts/python.exe" if sys.platform == "win32" else "bin/python")
    if VENV.exists():
        if not (VENV / "pyvenv.cfg").is_file() or not python.is_file():
            raise RuntimeError(f"{VENV} is not a usable virtual environment; inspect it before removing or replacing it")
    else:
        run(sys.executable, "-m", "venv", str(VENV))
    run(str(python), "-c", "import sys; assert sys.version_info >= (3, 12), 'setup needs Python 3.12 or newer'")
    run(str(python), "-m", "pip", "--version")
    return python


def check_existing_prop(python):
    import tomllib

    with (ROOT / "pyproject.toml").open("rb") as f:
        requirements = tomllib.load(f)["project"]["optional-dependencies"]["prop"]
    pins = [m.group(1) for req in requirements if (m := re.search(r"@([0-9a-f]{40})(?:\s|;|$)", req))]
    if len(pins) != 1:
        raise RuntimeError("The prop extra must specify exactly one pinned Proptimiser commit in pyproject.toml.")
    pin = pins[0]
    code = (
        "import importlib.metadata as m; "
        "d = next(m.distributions(name='proptimiser'), None); "
        "print(d.read_text('direct_url.json') or '{}' if d else '')"
    )
    text = subprocess.run([str(python), "-c", code], cwd=ROOT, check=True, capture_output=True, text=True).stdout.strip()
    if text:
        source = json.loads(text)
        if source.get("vcs_info", {}).get("commit_id") != pin:
            raise RuntimeError(
                f"{VENV} already contains a Proptimiser installation that is not Aeroplan's pinned revision {pin}. "
                "It was not replaced; use a separate checkout/environment or explicitly remove that installation first."
            )


def configure_openvsp():
    from aeroplan.openvsp import runner

    if runner.available():
        version = runner.run({"job": "version"})["version"]
        print(f"OpenVSP bridge already works: {version}", flush=True)
        return
    try:
        vsp = runner.find_openvsp()
    except runner.OpenVSPError:
        if os.environ.get("OPENVSP_DIR"):
            raise
        print("OpenVSP not found: install it separately and set OPENVSP_DIR to its extracted folder.", flush=True)
        return
    if runner.VENV.exists():
        raise RuntimeError(f"{runner.VENV} exists but is not usable; inspect it before reconfiguring OpenVSP")
    runner.setup(str(vsp))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full", action="store_true", help="install sizing, pinned Proptimiser/CAD and developer tools")
    parser.add_argument("--configure-openvsp", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.configure_openvsp:
        configure_openvsp()
        return
    if sys.platform not in SUPPORTED or sys.version_info < (3, 12):
        raise RuntimeError("This setup command needs Python 3.12 or newer on Linux, macOS or Windows.")
    if not (ROOT / "standards" / "adh" / "build_adh.py").is_file():
        raise RuntimeError("The AeroPlan checkout is incomplete: standards/adh/build_adh.py is missing.")
    python = python_in_venv()
    if args.full:
        check_existing_prop(python)
    run(str(python), "-m", "pip", "install", "-e", ".[all]" if args.full else ".")
    run(str(python), "-c", "import aeroplan; print('AeroPlan and patched ADH are ready')")
    if args.full:
        run(str(python), "-c", "import aerosandbox, proptimiser, OCP; print('Sizing, Proptimiser and CAD imports work')")
        check_existing_prop(python)
        run(str(python), str(Path(__file__).resolve()), "--configure-openvsp")
    print(f"AeroPlan {'full' if args.full else 'core'} setup complete. Use {python} -m aeroplan.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, subprocess.CalledProcessError) as err:
        print(f"AeroPlan setup failed: {err}", file=sys.stderr)
        sys.exit(1)
