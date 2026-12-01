# AeroSandbox spoke

The AeroSandbox models of an aircraft and the jobs that run on them. `ingest` writes the sizing result into the source
tree. `generate` runs the jobs on the tree.

| Item | Place |
|---|---|
| Settings | `settings/<aircraft>.yaml` (the jobs of `generate`) and `settings/<aircraft>.json` (the model file of a sized quadplane) |
| Input | `work/aerosandbox/<aircraft>/athena_outputs.txt` (the Athena sizing printout of a fixed wing), the blade files |
| Writes (ingest) | node 1.2 `performance` ("sizing"). A sized quadplane also gets its parts, masses, limits and the aero dataset |
| Writes (generate) | `work/aerosandbox/<aircraft>/asb/`: `report.md`, `results.json`, `polar.csv`, the plots, and `neutral_point.json` |

| File | Job |
|---|---|
| `spoke.py` | `ingest`, `generate`, `setup`. Runs in the AeroPlan Python. The other files run in the AeroSandbox Python |
| `component.py` | `Param` and the components (tube, rotor, motor, ESC, battery, fuselage, airframe). The level functions |
| `model.py` | `QuadplaneModel`, `FixedWingModel`, `MultirotorModel`, and the jobs. `python model.py job.json result.json` |
| `mission.py`, `optimise.py`, `result.py` | The flight conditions, the `asb.Opti` problem and the fidelity ladder, the result |
| `plot.py`, `window.py` | Plots (they never solve), and the window of the notebook (Evaluate, Optimise, a live 3D view) |

## Size a quadplane (Rosella)

The notebook `notebooks/rosella_sizing.ipynb` loads the complete model from `settings/rosella.json` and runs the fidelity
ladder. It saves the updated model back to that file, preserving its other component parameters. It never writes the source tree.

| Level | Rotor model | Limits on |
|---|---|---|
| L0 | momentum theory | mass, CG, energy, thrust (tip Mach) |
| L1 | fitted CT and CP table | and motor, ESC, duty, current, C-rate |
| L2 | table | and boom structure, boom frequency, clearance, control |
| L3 | BEMT in the take-off hover states, table elsewhere | all |
| L4 | BEMT in every state (Proptimiser, NeuralFoil sections) | all |

A param has a value, units, a source and a `placeholder` flag. A free param is a design variable. `model.fix(...)` fixes
a bought part, and `model.free(...)` frees it again. Each level starts with an elastic feasibility phase: the report
names each limit with a slack above the tolerance, and you must relax those limits. `result.active()` lists the
limits that set the design. `cost_Wh_per_unit` gives the energy that one unit of relaxation saves.

To check your own parts, run the last cell (`Window(model, "L1").show()`). Type the values, then press Evaluate.

Then build the tree: `python -m aeroplan build rosella`. The spoke reads the model file and writes the booms, rotors,
masses, the `sizing` record and the limits as `muas.target` requirements of node 1.2.
The copied tail boom is rendered from its ADH body sections. Rotor blade meshes require the `prop` extra
(`pip install -e '.[prop]'`) and the blade files described below; otherwise the build reports that it uses translucent discs.
Rebuild and export the Aerolink package after installing the extra.

## The aero dataset of a quadplane

1. `python -m aeroplan build rosella`
2. `python -m aeroplan generate AeroSandbox rosella` (about 2.5 minutes)
3. `python -m aeroplan sweep OpenVSP rosella`
4. `python -m aeroplan build rosella`

`generate` runs the fixed-wing jobs on the tree and the job `stability` at the cruise trim. The next build writes the
aero dataset (contract C, DAVE-ML in ADH form) and the ground contacts. It writes the dataset only when the sha256 of
the model file and the CG of the job agree with the tree. Else the build gives one change line and removes the old dataset.

The settings key `aero_method` selects the method of `stability`:

| Method | Derivatives from | Use |
|---|---|---|
| `combined` (default) | Vortex lattice of the surfaces (with the downwash on the tail) plus the AeroBuildup bodies | The aero dataset |
| `aerobuildup` | AeroBuildup of the whole airplane (no downwash: Cma 2.5 to 3.4 times too stable) | A comparison only |

K comes from the AeroBuildup polar. For Rosella fusion, CD0 uses the current-version OpenVSP sweep's wings-and-body
parasite-drag result (recorded with the VSPAERO sweep); the sizing drag areas of the lift booms, nacelles and stopped
props are added to that value. The sweep result must exist under `work/openvsp/rosella/sweeps/` before the final
build can write the aero dataset.

Two guards stop the job with an error when the vortex lattice fails. The lattice runs again at coarser panels
(`panel_mismatch`). For each control, the slope below the trim must agree with the slope above it (`slope_mismatch`).
The `vlm` docstring gives the faults of AeroSandbox 4.2.9 and the fixes.

Validation against the Navion and a high-wing light aircraft: `AEROPLAN_VALIDATION=1 python -m pytest
tests/test_asb_validation.py` (about 4 minutes). The sources and the bands are in that file.

## Fixed-wing and multirotor jobs

| Job | What it does |
|---|---|
| `geometry` | Area, span and MAC of AeroSandbox against the ADH reference. Three-view and 3D view |
| `polar` | CL, CD and Cm of AeroBuildup against the flow5 aero model |
| `cruise_trim` | Level flight at the sizing cruise speed. Unknowns: alpha, elevator, shaft speed, duty. Gives the power and the endurance |
| `static_check` | Full command at V = 0 against the Propalyser Ct/Cp table and the shaft power |
| `neutral_point` | Vortex lattice neutral point plus the body term. The SpecSheet spoke reads `neutral_point.json` |

The propeller is the Proptimiser BEMT. The motor is the Drela first-order model behind an ESC chopper (Propalyser
`estimate/chain.py`). The battery has no internal resistance (no sourced value). `report.md` lists every placeholder.

A multirotor (settings `kind: multirotor`) gets its seed from the settings and the jobs `multirotor_drag`,
`emst_segments`, `emst_endurance` and `emst_sensitivity` (Bershadsky, Haviland, Johnson, AIAA 2016-0581). The settings
keys `proptimiser_design` and `proptimiser_compare` add the job `emst_live` (about 40 s).

## Blade files

A blade is a Proptimiser design: `designs/<name>.yaml` and `propellers/<name>.state.json`. The model reads them from
`work/aerosandbox/<aircraft>/proptimiser/` first, then from `data/proptimiser/<aircraft>/`. Copy them there by hand.
`data/proptimiser/SOURCE.md` names the source of each file. The Rosella needs `MAD_FLUXER_22x6_6_jung` (lift) and
`Currawong_V1` (cruise).

To make a new blade, use the Proptimiser checkout:
- Measured chord and twist: `python -m proptimiser.fit_prop --shape <csv> --no-fit --name <name> --save`.
- A maker bench table: `python -m proptimiser.fit_prop --table <csv> --name <name> --save`.

Then set `design`, `design_aircraft`, `reference_radius_m`, `blade_diameter_m` and `blade_pitch_m` of the rotor in the
notebook. The CT/CP table cache holds the sha256 of the design, so a changed blade makes new samples.

## Known limits

- The propeller sees the axial inflow V cos(alpha) only.
- AeroBuildup has no interference between parts. The vortex lattice has no fuselage.
- AeroBuildup takes the section lift from NeuralFoil. At Re 2e5 the NACA 0012 tail gets a 2D slope of about 8 per rad,
  so AeroBuildup gives too much static margin. Use the vortex lattice for the neutral point.
- The bent camber of a control surface has no gap loss and no viscous loss. CLde and Cmde are about twice the
  published values in the validation.
- The sizing printout gives no units: see `UNITS` in `spoke.py`.
- The boom frequency assumes a rigid clamp and a rigid wing. The real first mode is lower.
