# AeroPlan

AeroPlan keeps each aircraft as a source tree in git: `aircraft/<aircraft>/`. This tree is the single source of truth
(SSOT). It is one [Aircraft Data Hierarchy](https://github.com/Boeing/aircraft-data-hierarchy) (ADH) document, with one JSON
file for each ADH node and one for each dataset. `aeroplan pack` makes a `.muas` package from it: a ZIP archive that holds one
immutable, hashed snapshot of the aircraft. Each tool has a **spoke** in `aeroplan/<tool>/` that moves data between the tool
and the source tree.

```
 aeroplan/<tool>/  aerosandbox  flow5  specsheet  propalyser  creo  openvsp  daveml  ardupilot
                        |         |        |           |        |      |        |        |
                        +---------+--------+-----------+--------+------+--------+--------+
                                                       |  aeroplan build
                                                       v
                                         aircraft/<aircraft>/   (ADH source tree, committed)
                                                       |  aeroplan pack --profile aerolink
                                                       v
                                dist/<aircraft>-<version>-aerolink.muas  ->  Aerolink  ->  fly
```

| Folder | What it holds |
|---|---|
| `aircraft/` | The source tree of each aircraft: one `<wbs>.<key>.json` for each node, and `datasets/` |
| `aeroplan/` | The core code, and one subpackage for each tool (`aeroplan/<tool>/`) |
| `standards/` | `adh/` (the vendored ADH, its patches, the extension register), `schema/` (JSON Schema), `spec/` (DAVE-ML DTDs) |
| `tests/` | Tests (synthetic numbers only). `tests/architecture/` holds the rules of the code |
| `work/` | Raw tool files, `work/<tool>/<aircraft>/` (git ignores it) |
| `dist/` | Packages (git ignores it) |

AeroPlan uses the Boeing ADH as it is. It adds a MUAS extension under the key `muas` only where ADH has no field.
[standards/adh/EXTENSIONS.md](standards/adh/EXTENSIONS.md) gives the reason for each `muas` key.

## Start

1. Install: [INSTALL.md](INSTALL.md).
2. Check an aircraft: `python -m aeroplan check currawong`.
3. Build it after a tool change: `python -m aeroplan build currawong`.
4. Pack it for Aerolink: `python -m aeroplan pack currawong --profile aerolink`.

`python -m aeroplan --help` gives every command. Contributors read [CLAUDE.md](CLAUDE.md) first.

## Spokes

| Spoke | Reference | Job |
|---|---|---|
| AeroSandbox | [aeroplan/aerosandbox](aeroplan/aerosandbox/README.md) | Sizing, the quadplane model, the fixed-wing and multirotor jobs, the aero dataset of a quadplane |
| flow5 | [aeroplan/flow5](aeroplan/flow5/README.md) | Geometry, mass model and aero model from a flow5 sweep |
| SpecSheet | [aeroplan/specsheet](aeroplan/specsheet/README.md) | The mass model from the Master Specification Sheet |
| Propalyser | [aeroplan/propalyser](aeroplan/propalyser/README.md) | The propulsion system (contract B) |
| CREO | [aeroplan/creo](aeroplan/creo/README.md) | CAD meshes, skins and tubes |
| OpenVSP | [aeroplan/openvsp](aeroplan/openvsp/README.md) | Geometry round trip and the VSPAERO analysis |
| DAVEML | [aeroplan/daveml](aeroplan/daveml/README.md) | Published DAVE-ML models (the NASA F-16) |
| ArduPilot | [aeroplan/ardupilot](aeroplan/ardupilot/README.md) | Flight events and the flight files |
| Aerolink | [aeroplan/aerolink](aeroplan/aerolink/README.md) | The package that Aerolink flies |
