# Design spoke

A design session (Aerolink `aerolink design <aircraft>`, or a script) changes named parameters of the aircraft in
memory. This spoke writes the saved changes into the source tree.

| Item | Place |
|---|---|
| Settings and saved design | `settings/<aircraft>.yaml`: `parts`, `masses`, `movable_masses`, `changes`, `conditions`, `closure` |
| Writes | the geometry of the changed items, the wing reference values, the point masses, the mass roll-up and the MRP of node 1.2 |

| File | Job |
|---|---|
| `params.py` | The parameters: read, set and apply them on a document. The docstring says what moves with each one |
| `settings.py` | Read and write the settings file |
| `spoke.py` | `ingest`: apply `changes` to the document |

## Save a design and build it

1. Save the design in the design session. It writes `changes` and `conditions` into `settings/<aircraft>.yaml`.
2. Run `python -m aeroplan build <aircraft>`. The spoke applies the changes. A second build changes nothing.
3. Run the flow5 and AeroSandbox jobs again. The aero model of the tree is older than the new geometry.

The values are absolute. A change in a CAD or flow5 file after the save wins at the next build, then the spoke applies
the saved values again. Empty `changes` before you bring a new CAD design.

When a change moves a point mass, the spoke writes the mass roll-up of node 1.2 and sets `placeholder: true`.
