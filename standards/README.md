# Standards

The standards that AeroPlan builds on. Nothing in this folder is aircraft data.

| Folder | What it holds |
|---|---|
| `adh/upstream/` | The Aircraft Data Hierarchy (ADH) of Boeing, pristine. The commit is in `adh/upstream_commit.txt` |
| `adh/patches/` | The AeroPlan patch series, applied in name order |
| `adh/build_adh.py` | Copies `upstream/src` to `adh/build/src` and applies the patches (git ignores `adh/build/`). `import aeroplan` runs it when the build is missing |
| `adh/EXTENSIONS.md` | The extension register: each `muas` key, what ADH has, and why MUAS adds the key |
| `schema/v<version>/` | The JSON Schema of the MUAS extension types of the current `MUAS_SCHEMA_VERSION` (`aeroplan schema --out standards/schema`). Git history holds the old versions |
| `spec/dave-ml/2p0/`, `spec/mathml/2p0/` | The DAVE-ML 2.0 DTD and the MathML 2.0 DTD, so the DTD check needs no network |

## The ADH

- Source: [Boeing/aircraft-data-hierarchy](https://github.com/Boeing/aircraft-data-hierarchy), commit `96179ca`
  (2025-10-17). On 2026-10-29 this commit was the head of `main`. The docs site is
  <https://boeing.github.io/aircraft-data-hierarchy/> (an API reference only).
- The design document: R. M. Engelbeck et al., "Model-Based Systems Analysis and Engineering: Aircraft Data Hierarchy",
  NASA/CR-20250007045, NASA Glenn Research Center, 2025-08-01 (<https://ntrs.nasa.gov/citations/20250007045>). No AIAA paper
  or later report exists.
- ADH is a prototype. It has no mass-properties class and no inertia. Its units are free text, and the report lists unit
  conversion as "planned". The extension register shows where MUAS fills these gaps.

## Patch policy

- `adh/upstream/` stays pristine. Never edit it.
- A fix goes in a new file `adh/patches/NNNN-<name>.patch` (a `git apply` patch against `upstream/`).
- A patch must not break an upstream ADH test. CI runs them on the patched copy:
  `PYTHONPATH=standards/adh/build/src pytest standards/adh/upstream/tests`.
- To move to a new upstream commit: copy the new upstream into `adh/upstream/`, write its commit into `upstream_commit.txt`,
  run `python standards/adh/build_adh.py`, and run the upstream tests and the AeroPlan tests.

| Patch | What it changes | Why |
|---|---|---|
| 0001 | The schema example of `AsymmetricControl` holds the enum value, not the enum object | The JSON Schema export cannot write an enum object |
| 0002 | The point count check of a spline runs after the degree is known | Upstream always checked for degree 3, so it refused a polyline of 2 points (degree 1) |
| 0003 | `Reference.date` takes DAVE-ML date text | DAVE-ML 2.0 declares the date as text (`1992`, `2013-08-00`) |
| 0004 | The descriptions of `ReferenceData` say m^2 and m, not ft^2 and ft | AeroPlan stores SI. The values and the aliases do not change |
| 0005 | `ReferenceData` accepts its field names too (`populate_by_name`) | Upstream took the aliases only. A field name passed the validation as an unknown key, and the value was lost |

## Known faults of upstream

- `behavior.py` has its own `CommonBaseModel` and `Metadata`, which differ from the ones in `common_base_model.py`. Check which
  one a class imports.
- The ADH classes have `extra="allow"`, so a misspelled key passes the validation as an unknown key.
  `adh_doc.validate_document` refuses every key of `reference_data` but the aliases (`Sref`, `BLref`, `Cbar`), so
  each fact has one spelling in the tree. (Patch 0005 removes the loss of a field name.)
- The parameter classes of `airframe_parameters.py` are DATCOM inputs. The upstream file says that they need a refactor.
  `hingeline_chord_ratio` has no clear meaning, so AeroPlan does not use it.
