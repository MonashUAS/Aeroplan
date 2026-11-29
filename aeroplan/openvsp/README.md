# OpenVSP spoke

The ADH geometry (wings, tail, fin, fuselage, control surfaces) goes into an OpenVSP model. A changed model comes back
into the source tree with `aeroplan build`. `aeroplan sweep` runs the OpenVSP analyses.

| Item | Place |
|---|---|
| Runtime | `aeroplan/openvsp/.venv`, made by `python -m aeroplan setup OpenVSP` ([INSTALL.md](../../INSTALL.md#openvsp-only-for-the-openvsp-spoke-about-5-minutes)) |
| Generate | `aeroplan generate OpenVSP <aircraft>` writes `work/<aircraft>/generated/<aircraft>.vsp3` and the CAD skin STL |
| Input | `work/<aircraft>/<model>`: your changed copy of the generated model |
| Settings | `settings/<aircraft>.yaml`: the OpenVSP version, the model file name, the wings, the body, the skin, `analysis`, `rotors` |
| Writes | The changed items only: the lifting surface and planform, the foils, `geometry.body`, the eta and hinge of a control surface, `muas.geometry_tool`, an OpenVSP pointer |

## Change the geometry

1. `python -m aeroplan generate OpenVSP <aircraft>`.
2. Copy `work/<aircraft>/generated/<aircraft>.vsp3` to `work/<aircraft>/<aircraft>.vsp3`.
3. Open the copy in `vsp.exe`. Change it and save it.
4. `python -m aeroplan build <aircraft>`. Read the change lines and the datum table.

You can change the wing sections (span, chords, sweep, dihedral, twist), the number of sections, the foils, the position
and the X/Y rotation of a wing, the control surfaces (eta start and end, chord fraction) and the fuselage sections. The
component names must stay the ADH instance names (`wing_main`, `htail`, `fin`, `fuselage`).

The build refuses a model that the ADH form cannot hold: a new component, a twist location other than 0.25 of the chord,
the relative dihedral or twist switches, or a control surface with a changing chord fraction.

## Rules

- The changed file wins. The build reads the model only when its sha256 differs from the OpenVSP pointer. A later flow5
  sweep with new files replaces the geometry again.
- After an OpenVSP change, the datum table warns that the aero model comes from older geometry. Run the aero spoke again.
- y is the projected span station. A section twists about its quarter chord in the x-z plane. Its dihedral sets the panel
  outboard of it. OpenVSP has no slot for the dihedral of the last section, so the document keeps its value.
- The ADH `eta_span` is a fraction of the projected half span. The OpenVSP eta is a fraction of the span along the panels.
  The spoke converts between them.
- The two ailerons are one OpenVSP control surface, `aileron_l+aileron_r`. A change to it changes both sides.
- The shape check (`tests/test_openvsp.py`): each value comes back within 1e-9, and each ADH section point lies on the
  OpenVSP surface within 10 um (`SHAPE_TOL`). Between two sections, OpenVSP uses straight lines. AeroPlan interpolates
  the chord and the twist. The difference is second order (0.28 mm at an aileron end of the test wing).

## Analysis (`aeroplan sweep OpenVSP <aircraft>`)

The settings block `analysis` names the sets and the VSPAERO runs. The flight condition comes from the flow5 settings, or
from ADH with `analysis.condition.source: adh`. The moment reference is the MRP of node 1.2. The air is ISA 1976 at
`altitude_m`.

| Result | Meaning |
|---|---|
| `geometry.<set>.compgeom` | Wetted area and volume of each component |
| `geometry.<set>.parasite_drag` | Parasite drag build-up: Swet, Re, Cf, form factor, CD0 of each component |
| `runs.<run>` | The rows of the alpha sweep (beta 0) and the beta sweep (alpha = trim) |
| `summaries.<run>` | CLa, Cma, CL0, Cm0, NP_x (alpha +-4 deg about the trim), Cnb, CYb, Clb, per rad |

Runs: `wings` (thin wings only), `body` (wings + the ADH body), `skin` (wings + the CAD skin), `body_alone`, `skin_alone`.
The wake is fixed.

- `generate` removes the zero-area sliver triangles of the Creo skin (`skin_body.drop_slivers`), because VSPAERO needs 1
  or 2 triangles on each edge.
- A thick closed body gives a large false CDi. Use CL and Cm of the runs, not CDi.

## Rotors as actuator disks

The settings list `rotors` puts each ADH propeller in the model as an OpenVSP disk. The disk axis is the slipstream
direction, opposite the ADH `thrust_axis`. `ingest` does not read the disks back. Each `disk_states` entry names the
prefix of three outputs of node 1.2 (`<prefix>_rpm`, `_thrust`, `_shaft_power`). The spoke makes CT = T / (rho n^2 D^4)
and CP = P / (rho n^3 D^5). A run with `state: <name>` has the disks of that state.

Limits: VSPAERO is a potential-flow solver, so it gives no download of a wing in a lift-rotor slipstream. The hover run
uses 1 m/s, because VSPAERO needs a free stream. Coaxial pairs need a `disk_states` entry for each rotor, and the model
has no interaction between two disks.
