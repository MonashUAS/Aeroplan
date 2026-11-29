# Install

You need Python 3.12 or newer, git and a network connection. One Python, the repository `.venv`, runs AeroPlan, the
AeroSandbox models and the notebooks. Only OpenVSP has its own Python.

## The full install (about 5 minutes)

```
git clone <AeroPlan repository URL>
cd Aeroplan
python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -e ".[all]"
python -m aeroplan doctor
python -m aeroplan check currawong
python -m pytest
```

`doctor` gives one line for each item. A `FAIL` line gives its fix. A `--` line is an optional tool.
The first `import aeroplan` builds the patched ADH package in `standards/adh/build/` (git ignores it).

## The extras of pyproject.toml

| Extra | What it installs | When you need it |
|---|---|---|
| `all` | `sizing`, `prop` and `dev` | The normal install |
| `sizing` | AeroSandbox 4.2.9, matplotlib, plotly, JupyterLab and the notebook kernel | The AeroSandbox spoke and the notebooks |
| `prop` | Proptimiser, commit 711ef86, from its public GitHub repository | The propeller models: the sizing notebook and the `cruise_trim` job. Python 3.12 or newer |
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

## OpenVSP (only for the OpenVSP spoke, about 5 minutes)

OpenVSP needs its own Python, because its compiled module fixes the Python version (OpenVSP 3.54: Python 3.13).

1. Download OpenVSP from openvsp.org. Unzip it to any folder.
2. In the activated `.venv`, run `python -m aeroplan setup OpenVSP`.
3. If the setup does not find OpenVSP, add `--vsp <the OpenVSP folder>`.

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
