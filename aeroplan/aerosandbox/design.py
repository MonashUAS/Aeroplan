"""The AeroSandbox side of a live design: the fixed-wing model of an aircraft in memory, and its aero dataset.

    model = fixed_wing_model(acft)                       # FixedWingModel of the document (after design changes)
    trims = model.trim(conditions)                       # every flight condition
    sm = static_margin(model)                            # fast: two vortex lattice runs
    write_aero_dataset(acft, model)                      # the aero model of contract C, in memory (never the tree)

The settings of the AeroSandbox spoke (`settings/<aircraft>.yaml`) give the surfaces, bodies and propeller. Nothing
here writes a file of the source tree. `write_aero_dataset` replaces the aero dataset of node 1.2 of the aircraft in
memory (a design session packs that aircraft with `package.pack_draft`).

The contract with the Aerolink design space. Aerolink uses only these names: `settings_of`, `cruise_speed`,
`fixed_wing_model`, `static_margin`, `write_aero_dataset`, `FAST_PANELS` and `FULL_PANELS` (with `design.params`,
`design.settings` and `conditions`). Keep their signatures and results stable. AeroSandbox studies and sizing stay in
Python and Jupyter in this repo, and there is no general AeroSandbox wrapper in Aerolink: the studies change too fast for
a wrapper to follow. A study writes the source tree only through the spoke model file. The source tree (the ADH) is the
one interface between a study and the design space. A study feature gets to the design page only when it adds a function
to this contract.
"""
from __future__ import annotations

import copy
import math
from datetime import date
from typing import Any, Dict, Optional

import numpy as np
import yaml

from aeroplan import adh_doc, assets
from aeroplan.aero_buildup import to_daveml
from aeroplan.conditions import FlightCondition
from aeroplan.daveml_adh import from_xml
from aeroplan.dml_validate import validate_dml

from . import component
from .model import FixedWingModel, _f, at_origin, camber_deflected
from .spoke import _sizing_output, from_aerosandbox, spec_from_doc

#: the panels of the vortex lattice for a design session (8 x 6 is within 1 % of 16 x 12 in Cma on the Currawong)
FAST_PANELS = (8, 6)
FULL_PANELS = (16, 12)
POLAR_ALPHA_DEG = tuple(float(a) for a in range(-8, 15))
TOOL = "AeroSandbox"


class _Datasets:
    """The `ctx.dataset` reader that `spec_from_doc` needs, for an aircraft in memory."""

    def __init__(self, acft):
        self.acft = acft

    def dataset(self, ref: str) -> Any:
        return assets.dataset(self.acft, ref)


def settings_of(aircraft: str) -> Dict[str, Any]:
    f = component.HERE / "settings" / f"{aircraft}.yaml"
    if not f.is_file():
        raise ValueError(f"{aircraft} has no AeroSandbox settings ({f.name})")
    return yaml.safe_load(f.read_text(encoding="utf-8")) or {}


def cruise_speed(acft, settings: Optional[Dict[str, Any]] = None) -> float:
    """The cruise speed of the aircraft (m/s): the sizing output that the settings name."""
    st = settings_of(acft.name) if settings is None else settings
    out = _sizing_output(acft.doc, st["cruise_speed_output"])
    if out["units"] != "m/s":
        raise ValueError(f"the sizing output {out['name']!r} has units {out['units']!r}, not m/s")
    return float(out["value"])


def fixed_wing_model(acft, settings: Optional[Dict[str, Any]] = None) -> FixedWingModel:
    """The AeroSandbox fixed-wing model of an aircraft in memory. Its flight speed is the sizing cruise speed."""
    st = settings_of(acft.name) if settings is None else settings
    if st.get("kind") not in (None, "fixed_wing"):
        raise ValueError(f"{acft.name} is a {st['kind']}: a design session needs a fixed wing")
    return FixedWingModel(acft.name, spec_from_doc(acft.doc, st, _Datasets(acft)))


def static_margin(model: FixedWingModel, trim: Dict[str, Any], panels=FAST_PANELS, step_deg: float = 1.0
                  ) -> Dict[str, float]:
    """{static_margin, x_np_m, x_cg_m} in the AeroSandbox frame (x aft) at a trim (an item of `model.trim`).
    static_margin = -dCm/dCL about the CG, by two runs of the combined method of `FixedWingModel.stability` (vortex
    lattice of the surfaces with the camber of the trim elevator, AeroBuildup of the bodies) at the trim angle of attack
    +- `step_deg`. So the fast value agrees with the derivatives of a full run at the same panels."""
    import aerosandbox as asb

    spec = model.spec
    cg = spec["mass"]["cg"]
    surf, bodies = model.surfaces_and_bodies(cg)
    surf = camber_deflected(at_origin(surf, cg), {"elevator": trim["elevator_deg"], "aileron": 0.0, "rudder": 0.0})
    out = []
    for da in (-step_deg, step_deg):
        op = asb.OperatingPoint(atmosphere=asb.Atmosphere(altitude=trim["altitude_m"]), velocity=trim["speed_m_s"],
                                alpha=trim["alpha_deg"] + da)
        v = model.vlm(surf, op, panels[0], panels[1]).run()
        b = asb.AeroBuildup(airplane=bodies, op_point=op).run()
        out.append((_f(v["CL"]) + _f(b["CL"]), _f(v["Cm"]) + _f(b["Cm"])))
    d_cl, d_cm = out[1][0] - out[0][0], out[1][1] - out[0][1]
    if not 1.0 < d_cl / math.radians(2 * step_deg) < 10.0:          # the lattice fails at some panel counts (see `vlm`)
        raise ValueError(f"the vortex lattice is not converged at {panels[0]} x {panels[1]} panels: lift slope "
                         f"{d_cl / math.radians(2 * step_deg):.3g} per rad")
    sm = -d_cm / d_cl
    x_cg = float(cg[0])
    return {"static_margin": sm, "x_np_m": x_cg + sm * float(spec["reference"]["c_m"]), "x_cg_m": x_cg}


def polar_rows(model: FixedWingModel, alphas=POLAR_ALPHA_DEG):
    """CL, CD and Cm of AeroBuildup over the angles of attack at the cruise speed (one vectorized run)."""
    import aerosandbox as asb

    fl = model.spec["flight"]
    al = np.asarray(alphas, float)
    op = asb.OperatingPoint(atmosphere=asb.Atmosphere(altitude=fl["altitude_m"]), velocity=fl["speed_m_s"], alpha=al)
    r = asb.AeroBuildup(airplane=model.with_ref(model.spec["mass"]["cg"]), op_point=op).run()
    return [{"alpha_deg": float(a), "CL": _f(r["CL"][i]), "CD": _f(r["CD"][i]), "Cm": _f(r["Cm"][i])}
            for i, a in enumerate(al)]


def write_aero_dataset(acft, model: Optional[FixedWingModel] = None, panels=FAST_PANELS,
                       method: str = "combined", session: bool = True) -> Dict[str, Any]:
    """Make the aero model of the aircraft in memory and set it as the aero dataset of node 1.2. Return a summary
    {trim, stability, coefficients, panels}. The cruise trim gives the point of the derivatives. The stall limits come
    from node 1.2 `muas.aero_settings`. ValueError when the lattice is not converged (`panel_mismatch`).
    `session` is True for a design session (the dataset is `aero.<name>.design`, a draft). The AeroSandbox spoke
    passes False: its dataset is `aero.<name>.asb`, a model of the source tree."""
    model = fixed_wing_model(acft) if model is None else model
    air = adh_doc.node(acft.doc, "1.2")
    am = air["muas"]
    settings = am.get("aero_settings")
    if not settings:
        raise ValueError("node 1.2 has no muas.aero_settings (cl_max, cl_min)")
    fl = model.spec["flight"]
    trim = model.trim([FlightCondition("cruise", float(fl["speed_m_s"]), float(fl["altitude_m"]))])[0]
    if not trim["converged"]:
        raise ValueError(f"no cruise trim at {fl['speed_m_s']:g} m/s: the elevator or the angle of attack is outside the grid")
    stab = model.stability(trim["alpha_deg"], trim["elevator_deg"], method=method, spanwise=panels[0],
                           chordwise=panels[1])["stability"]
    mp = am["mass_properties"]
    stall = {"CL_max": settings["cl_max"], "CL_min": settings["cl_min"], "placeholder": settings.get("placeholder", True)}
    today = date.today().isoformat()
    origin = "design session" if session else "AeroSandbox spoke"
    suffix = "design" if session else "asb"
    bu = from_aerosandbox(polar_rows(model), stab, {}, adh_doc.reference(acft.doc)["s_ref"]["value"], stall,
                          mp["mass"]["value"], mp["cg"]["xyz"], f"{acft.name} {origin} ({today})")
    xml = to_daveml(bu, name=f"{acft.name.capitalize()} design aerodynamic model", author=f"AeroPlan {origin}",
                    org="MUAS", created=today,
                    description=f"{acft.name} aero build-up from AeroSandbox ({method}, {panels[0]} x {panels[1]} panels). "
                                "Moments about the MRP (the mass CG). " + " ".join(bu.notes))
    errors = validate_dml(xml)
    if errors:
        raise ValueError(f"the aero model fails the DAVE-ML 2.0 DTD: {errors[:3]}")
    assets.drop_item_dataset(acft.doc, air, "aero")
    acft.prune()
    aid = assets.register_dataset(
        acft, f"aero.{acft.name}.{suffix}", from_xml(xml), tool=TOOL, role="aero model (DAVE-ML in ADH form)",
        dataset_role="aero",
        meta={"form": "daveml-adh", "fidelity": "L1", "units_system": "SI",
              "model_description": {"generation_tool": "AeroSandbox + AeroPlan aero build-up",
                                    "model_name": f"{acft.name} {suffix} aero build-up",
                                    "description": f"AeroSandbox {method} stability, {panels[0]} x {panels[1]} panels"},
              "mrp": copy.deepcopy(am["reference"]["mrp"]["point"]), "analysis_mass_model": copy.deepcopy(mp),
              "placeholder": True,
              "notes": (["A design-session model: not a source-tree model."] if session else [])
              + ["No uncertainty estimate exists in the source (sigma not given)."] + list(bu.notes)})
    assets.set_item_dataset(air, "aero", aid)
    return {"trim": trim, "stability": {k: stab[k] for k in ("CL", "CD", "Cm", "derivatives", "trim_check")},
            "coefficients": {k: c.value for k, c in bu.coefs.items()}, "panels": list(panels),
            "static_margin": -stab["derivatives"]["Cma"] / stab["derivatives"]["CLa"],
            "cn_beta": stab["derivatives"]["Cnb"], "check_alpha_deg": math.degrees(bu.trim["alpha_rad"])}
