# Install

The setup commands target Linux and Windows through an existing WSL2 Linux installation. You need Git, network access,
Python 3.12 or newer with `venv` and `pip`, and a usable shell. Install WSL and any missing operating-system packages
separately; setup does not use sudo. The prebuilt ArduPilot SITL binary is for x86-64 Linux. A desktop or WSLg is
needed for the Proptimiser GUI. Python 3.12 is the initial tested baseline; the project package minimum remains 3.10.

## Set up all three projects

From the folder where you want the checkouts, on a fresh machine:

```sh
git clone https://github.com/MonashUAS/Aeroplan.git Aeroplan && python3 Aeroplan/tools/setup_suite.py --full
```

Omit `--full` for the core libraries. On subsequent runs use `python3 Aeroplan/tools/setup_suite.py --full`.
The suite clones missing Aerolink and Proptimiser checkouts from their default branches and uses existing checkouts
without changing their branches or files. Each checkout must contain `tools/setup_env.py`; use revisions that include
the setup scripts. Clone permissions and Git LFS support are prerequisites where repository data requires them.
`--parent PATH` chooses the folder for the two other checkouts.

Each checkout has its own `.venv`. Aeroplan installs the pinned Proptimiser revision from its `prop` extra, not the
suite's Proptimiser checkout. If an existing Aeroplan environment contains a different Proptimiser, full setup stops
without replacing it; inspect it and explicitly remove that installation or use a separate checkout/environment.

## Set up AeroPlan alone

From an existing checkout, run `python3 tools/setup_env.py` for core, or
`python3 tools/setup_env.py --full` for sizing, the pinned Proptimiser with CAD, notebooks and developer tools.
The commands create or reuse `.venv` without deleting it. An incomplete or symlinked `.venv` stops setup with a fix.
Run `./.venv/bin/python -m aeroplan doctor`, `./.venv/bin/python -m aeroplan check currawong`, or
`./.venv/bin/python -m pytest` for further checks.

For native Windows, the existing manual installation remains available: create a Python virtual environment and run
`pip install -e ".[all]"`. The suite setup command itself runs within WSL.

`doctor` gives one line for each item. A `FAIL` line gives its fix. A `--` line is an optional tool.
The first `import aeroplan` builds the patched ADH package in `standards/adh/build/` (git ignores it).

## The extras of pyproject.toml

| Extra | What it installs | When you need it |
|---|---|---|
| `all` | `sizing`, `prop` and `dev` | The normal install |
| `sizing` | AeroSandbox 4.2.9, matplotlib, plotly, JupyterLab and the notebook kernel | The AeroSandbox spoke and the notebooks |
| `prop` | Proptimiser, commit fbef09c, from its public GitHub repository, with CAD | The propeller models: the sizing notebook and the `cruise_trim` job. Python 3.12 or newer |
| `dev` | pytest, ruff, pylint, pre-commit | The checks that CI runs |
| `test` | pytest | A test run only |

On a Python older than 3.12, pip skips `prop`. Everything else works, but the propeller models and the sizing notebook
do not. To use a local Proptimiser checkout in place of the pinned commit, run `pip install -e <checkout>` in the `.venv`.

## The Python of the AeroSandbox jobs

The AeroSandbox spoke runs its jobs in a second process. It selects the Python in this order:

1. The Python that `AEROSANDBOX_PYTHON` names.
2. The Python that runs `aeroplan`, when AeroSandbox imports in it.
3. The old `aeroplan/aerosandbox/.venv`.

Run `aeroplan` from the activated `.venv`, so that step 2 selects the `.venv`. If another Python on the PATH runs
`aeroplan` and has no Proptimiser, set the variable to the `.venv` Python:

```
export AEROSANDBOX_PYTHON="$PWD/.venv/bin/python"            # Windows PowerShell: $env:AEROSANDBOX_PYTHON = "$PWD\.venv\Scripts\python.exe"
```

## OpenVSP (only for the OpenVSP spoke)

OpenVSP needs its own Python, because its compiled module fixes the Python version (OpenVSP 3.54: Python 3.13).

Install OpenVSP separately. Full setup detects an existing installation and configures its Python bridge automatically;
set `OPENVSP_DIR` to the extracted folder if it is not in a searched location. If OpenVSP is absent, setup reports that
the spoke remains unavailable. If it is found but its bridge or shared libraries fail, setup reports the error instead
of claiming success. Existing bridges are checked but not replaced by the one-command setup.

For manual configuration, run `python -m aeroplan setup OpenVSP`, optionally with `--vsp <the OpenVSP folder>`.

The setup installs that Python with uv into your user profile and makes `aeroplan/openvsp/.venv`. It needs no admin
rights and writes nothing into the OpenVSP folder. For a new OpenVSP version, unzip it and run the setup again.

## Other optional tools

| Tool | For | Install |
|---|---|---|
| flow5 | `aeroplan sweep flow5` | Install flow5, then put it on the PATH or set `FLOW5_EXE` |
| Graphviz `dot` | The drawing of the ADH tree only | Install Graphviz and put `dot` on the PATH |

## The notebooks

Open `aeroplan/aerosandbox/notebooks/rosella_sizing.ipynb` in VS Code or Jupyter. Select the `.venv` Python as the kernel.
The notebook needs 4 blade files. [The AeroSandbox reference](aeroplan/aerosandbox/README.md#blade-files) tells you where
to put them.
