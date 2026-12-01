# Install Aeroplan, Aerolink and Proptimiser

## Prerequisites

Internet, Git with Git LFS (`git lfs install` once), and Python 3.12+ with `venv` and `pip`. Setup does not use admin rights.

| System | Install first |
|---|---|
| Linux (x86-64) | Your distribution's `git git-lfs curl python3 python3-venv python3-pip` |
| macOS | Xcode command-line tools (`xcode-select --install`), then `brew install git-lfs python@3.12` or python.org Python |
| Windows 10/11 | [Git for Windows](https://git-scm.com/download/win) (includes LFS) and [python.org Python](https://www.python.org/downloads/) (includes `py`). For SITL: `wsl --install -d Ubuntu-24.04` in an administrator PowerShell, restart, then in Ubuntu `sudo apt install python3-venv curl` |

## Full suite

From the folder where you want the repositories:

```sh
# Linux, macOS, WSL
git clone https://github.com/MonashUAS/Aeroplan.git Aeroplan && python3 Aeroplan/tools/setup_suite.py --full
```

```powershell
# Windows (PowerShell)
git clone https://github.com/MonashUAS/Aeroplan.git Aeroplan; if ($?) { py -3 Aeroplan\tools\setup_suite.py --full }
```

The suite clones Aerolink and Proptimiser from their default branches, each with its own `.venv`. Use `--parent PATH` to choose the other checkouts' location. Setup will not replace a different existing installation.

`--full` installs sizing, notebooks, CAD, GUI, developer tools and configured ArduPilot SITL releases. SITL hashes are recorded, not independently verified. Native Windows runs SITL inside WSL; without WSL, or on macOS (no prebuilt SITL), setup skips SITL and says why. Omit `--full` for core only. Retry with the second half of the command; for one checkout, run `tools/setup_env.py --full` there.

For OpenVSP features, first install [OpenVSP](https://openvsp.org/) separately. If needed, set `OPENVSP_DIR` to its extracted folder.

## Aircraft data and checks

- Supply an aircraft `.muas` package and twin parameters as described in [Aerolink's aircraft guide](https://github.com/MonashUAS/Aerolink/blob/main/aircraft/README.md); setup does not supply missing flight data.
- Sizing studies often need separate [blade files](aeroplan/aerosandbox/README.md#blade-files). Proptimiser reads designs from `PROPTIMISER_HOME`, or the current directory.
- Run `Aeroplan/.venv/bin/python -m aeroplan doctor` and `Aerolink/.venv/bin/aerolink doctor` (Windows: `.venv\Scripts\…`). Start the GUI from `Proptimiser` with `.venv/bin/proptimiser-gui`; select Aeroplan's `.venv` for notebooks.
- flow5, MATLAB, Mission Planner, Graphviz `dot` and GPU-specific JAX are separate, optional installs.
