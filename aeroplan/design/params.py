"""Named design parameters of a fixed-wing aircraft: read, set and apply them on an ADH document in memory.

    cfg = settings.load("currawong")
    doc = copy.deepcopy(start_doc)
    params.apply_changes(doc, cfg, {"wing.span": 3.5, "mass.PROPULSION-BAT.x": 0.45})
    params.table(doc, cfg, start_doc)          # every parameter with its value and slider range

A value is absolute (not a step), so a second application of the same values changes nothing. The changes apply in the
order of PARAM_ORDER, from the start document. So a set of changes always gives the same document.

What moves with a parameter (project choices, each is a stand-in for a structural model):
  - A point mass attached to a surface (the tag prefixes of the settings key `masses`) keeps its chord fraction, its span
    fraction and its height above the local leading edge. With `mass_follows_area` its mass is proportional to the
    planform area (constant areal density).
  - The wing reference values S, b and c change by the ratios of the planform area, span and mean chord.
  - `tail.arm` moves the horizontal tail and the fin, and stretches the aft end of the tail boom.
  - `fuselage.nose_length` stretches the fuselage forward of the wing root leading edge (x > 0), with the masses of
    that part and the propeller hub.
  - A change of the point masses writes the mass roll-up and moves the nominal CG and the MRP to the new CG.

The design frame origin is the wing root leading edge, so no parameter moves the wing along x.
"""
from __future__ import annotations

import copy
import math
from dataclasses import dataclass
from typing import Any, Callable, Dict, Iterable, List, Optional, Tuple

import numpy as np

from aeroplan import adh_doc
from aeroplan.geometry import (_edges, body_adh, body_frames, foils_of, planform_of, planform_reference, planform_wing,
                               set_planform)
from aeroplan.mass_model import rollup

from .settings import DesignError, Settings

TOOL = "Design"
MASS_NOTE = "Design spoke: point masses moved or scaled by design parameters (placeholder)."
ROLLUP_TOL_KG, ROLLUP_TOL_M = 1e-3, 1e-3        # the stored mass properties must be the roll-up of the point masses

#: the parameters of a lifting surface part, in the order of application: (suffix, label, units, range rule)
_SURFACE = {"wing": ("span", "root_chord", "taper", "sweep_deg", "dihedral_deg", "washout_deg", "incidence_deg"),
            "htail": ("span", "root_chord", "taper", "incidence_deg"),
            "fin": ("span", "root_chord")}
_LABEL = {"span": "span", "root_chord": "root chord", "taper": "taper ratio", "sweep_deg": "leading edge sweep",
          "dihedral_deg": "dihedral", "washout_deg": "tip washout", "incidence_deg": "incidence"}
_UNITS = {"span": "m", "root_chord": "m", "taper": "-", "sweep_deg": "deg", "dihedral_deg": "deg", "washout_deg": "deg",
          "incidence_deg": "deg"}
_GROUP = {"wing": "wing", "htail": "tail", "fin": "tail", "tail": "tail", "fuselage": "fuselage", "mass": "mass"}


@dataclass(frozen=True)
class Param:
    """One design parameter: its value now, the start value and the slider range (a tool setting, not aircraft data)."""
    id: str
    group: str
    label: str
    units: str
    value: float
    start: float
    lo: float
    hi: float


def ids(cfg: Settings) -> List[str]:
    """Every parameter id of the aircraft, in the order of application."""
    out = [f"{part}.{key}" for part, keys in _SURFACE.items() if part in cfg.parts for key in keys]
    if "htail" in cfg.parts:
        out.append("tail.arm")
    if "fuselage" in cfg.parts:
        out.append("fuselage.nose_length")
    out += [f"mass.{tag}.x" for tag in cfg.movable_masses]
    return out


# ----------------------------------------------------------------------------------------------------------- helpers
def _item(doc: Dict[str, Any], cfg: Settings, part: str) -> Dict[str, Any]:
    try:
        return adh_doc.find(doc, cfg.parts[part])
    except KeyError as e:
        raise DesignError(f"the aircraft has no item {cfg.parts.get(part)!r} (settings parts.{part})") from e


def _semi(pf: Dict[str, Any]) -> float:
    return float(pf["sections"][-1]["y"])


def _mirrored(pf: Dict[str, Any]) -> bool:
    return bool(planform_wing(pf).mirrored)


def _surface_value(pf: Dict[str, Any], key: str) -> float:
    s = pf["sections"]
    if key == "span":
        return (2.0 if _mirrored(pf) else 1.0) * _semi(pf)
    if key == "root_chord":
        return float(s[0]["chord"])
    if key == "taper":
        return float(s[-1]["chord"] / s[0]["chord"])
    if key == "sweep_deg":
        return math.degrees(math.atan2(s[-1]["x_offset"] - s[0]["x_offset"], s[-1]["y"] - s[0]["y"]))
    if key == "dihedral_deg":
        return float(s[0]["dihedral_deg"])
    if key == "washout_deg":
        return float(s[0]["twist_deg"] - s[-1]["twist_deg"])
    if key == "incidence_deg":
        return float(pf.get("ry_deg", 0.0))
    raise DesignError(f"unknown surface parameter {key}")


def _set_surface(pf: Dict[str, Any], key: str, value: float) -> None:
    s = pf["sections"]
    old = _surface_value(pf, key)
    semi = _semi(pf)
    eta = [sec["y"] / semi for sec in s]
    if key == "span":
        k = value / old
        for sec in s:
            sec["y"] = sec["y"] * k
    elif key == "root_chord":
        k = value / old                                    # the leading edge stays: the root stays at the frame origin
        for sec in s:
            sec["chord"] = sec["chord"] * k
    elif key == "taper":
        for sec, e in zip(s, eta):
            sec["chord"] = sec["chord"] * (1.0 + (value / old - 1.0) * e)
    elif key == "sweep_deg":
        d = math.tan(math.radians(value)) - math.tan(math.radians(old))
        for sec in s:
            sec["x_offset"] = sec["x_offset"] + (sec["y"] - s[0]["y"]) * d
    elif key == "dihedral_deg":
        for sec in s:
            sec["dihedral_deg"] = sec["dihedral_deg"] + (value - old)
    elif key == "washout_deg":
        for sec, e in zip(s, eta):
            sec["twist_deg"] = sec["twist_deg"] - (value - old) * e
    elif key == "incidence_deg":
        pf["ry_deg"] = value


def _tagged(points: Iterable[Dict[str, Any]], prefixes: Iterable[str]) -> List[Dict[str, Any]]:
    prefixes = tuple(prefixes)
    return [p for p in points if p["tag"].startswith(prefixes)] if prefixes else []


def _points(doc: Dict[str, Any]) -> List[Dict[str, Any]]:
    return adh_doc.node(doc, "1.2")["muas"].get("point_masses") or []


def _move_on_surface(points: List[Dict[str, Any]], old: Dict[str, Any], new: Dict[str, Any], follow_area: bool) -> None:
    """Move the point masses of a surface from the old planform to the new one (the module docstring)."""
    if not points:
        return
    if old["kind"] == "FIN":
        raise DesignError("a point mass on a fin is not supported: the settings key masses.fin must be empty")
    (le0, te0), (le1, te1) = _edges(planform_wing(old)), _edges(planform_wing(new))
    s0, s1 = _semi(old), _semi(new)
    e0 = np.array([s["y"] / s0 for s in old["sections"]])
    e1 = np.array([s["y"] / s1 for s in new["sections"]])
    pos0, pos1 = old["position"]["xyz"], new["position"]["xyz"]
    ratio = planform_reference(new)["area_m2"] / planform_reference(old)["area_m2"]

    def at(edge, e, eta):
        return np.array([np.interp(eta, e, edge[:, k]) for k in range(3)])

    for p in points:
        x, y, z = p["position"]["xyz"]
        eta = min(abs(y - pos0[1]) / s0, 1.0)
        le_a, te_a = at(le0, e0, eta), at(te0, e0, eta)
        le_b, te_b = at(le1, e1, eta), at(te1, e1, eta)
        chord_a, chord_b = le_a[0] - te_a[0], le_b[0] - te_b[0]
        frac = (le_a[0] - x) / chord_a
        side = -1.0 if y < pos0[1] else 1.0
        p["position"]["xyz"] = [float(le_b[0] - frac * chord_b), float(pos1[1] + side * eta * s1),
                                float(le_b[2] + (z - le_a[2]))]
        if follow_area:
            p["mass"]["value"] = float(p["mass"]["value"] * ratio)


def _surface_change(doc: Dict[str, Any], cfg: Settings, part: str, change: Callable[[Dict[str, Any]], None]) -> None:
    """Change the planform of a surface part, and move its masses (and the reference values for the wing)."""
    item = _item(doc, cfg, part)
    old = planform_of(item)
    new = copy.deepcopy(old)
    change(new)
    set_planform(item, new, foils_of(item))
    item["muas"]["geometry_tool"] = TOOL
    _move_on_surface(_tagged(_points(doc), cfg.masses.get(part, ())), old, new, cfg.mass_follows_area)
    if part == "wing":
        a, b = planform_reference(old), planform_reference(new)
        rv = adh_doc.reference(doc)
        adh_doc.set_reference(doc, rv["s_ref"]["value"] * b["area_m2"] / a["area_m2"],
                              rv["b_ref"]["value"] * b["span_m"] / a["span_m"],
                              rv["c_ref"]["value"] * b["mac_m"] / a["mac_m"])


def _body_x(doc: Dict[str, Any], cfg: Settings, part: str) -> Tuple[Dict[str, Any], List[np.ndarray]]:
    item = _item(doc, cfg, part)
    if "body" not in (item.get("geometry") or {}):
        raise DesignError(f"{cfg.parts[part]} has no geometry.body")
    return item, [f.copy() for f in body_frames(item["geometry"]["body"])]


def _set_body(item: Dict[str, Any], frames: List[np.ndarray]) -> None:
    item["geometry"]["body"] = body_adh(frames)
    item["muas"]["geometry_tool"] = TOOL


def _nose_length(doc: Dict[str, Any], cfg: Settings) -> float:
    _, frames = _body_x(doc, cfg, "fuselage")
    return float(max(f[:, 0].max() for f in frames))


def _set_nose_length(doc: Dict[str, Any], cfg: Settings, value: float) -> None:
    k = value / _nose_length(doc, cfg)
    item, frames = _body_x(doc, cfg, "fuselage")
    for f in frames:
        f[:, 0] = np.where(f[:, 0] > 0, f[:, 0] * k, f[:, 0])
    _set_body(item, frames)
    for p in _tagged(_points(doc), cfg.masses.get("nose", ())):
        x = p["position"]["xyz"][0]
        if x > 0:
            p["position"]["xyz"] = [float(x * k), *p["position"]["xyz"][1:]]
    if "propeller" in cfg.parts:
        prop = _item(doc, cfg, "propeller")["muas"].get("propeller")
        if prop and prop["hub"]["xyz"][0] > 0:
            prop["hub"]["xyz"] = [float(prop["hub"]["xyz"][0] * k), *prop["hub"]["xyz"][1:]]


def _tail_arm(doc: Dict[str, Any], cfg: Settings) -> float:
    return -float(planform_of(_item(doc, cfg, "htail"))["position"]["xyz"][0])


def _set_tail_arm(doc: Dict[str, Any], cfg: Settings, value: float) -> None:
    dx = -(value - _tail_arm(doc, cfg))                      # x is positive forward: a longer arm moves the tail aft

    def shift(pf):
        pf["position"]["xyz"] = [pf["position"]["xyz"][0] + dx, *pf["position"]["xyz"][1:]]

    for part in ("htail", "fin"):
        if part in cfg.parts:
            _surface_change(doc, cfg, part, shift)
    if "tail_boom" in cfg.parts:
        item, frames = _body_x(doc, cfg, "tail_boom")
        front = max(f[:, 0].max() for f in frames)
        aft = min(f[:, 0].min() for f in frames)
        k = (front - (aft + dx)) / (front - aft)
        if k <= 0:
            raise DesignError(f"tail.arm {value:g} m is too short for the tail boom")
        for f in frames:
            f[:, 0] = front + (f[:, 0] - front) * k
        _set_body(item, frames)
        for p in _tagged(_points(doc), cfg.masses.get("tail_boom", ())):
            x = p["position"]["xyz"][0]
            p["position"]["xyz"] = [float(front + (x - front) * k), *p["position"]["xyz"][1:]]


def _mass_point(doc: Dict[str, Any], tag: str) -> Dict[str, Any]:
    for p in _points(doc):
        if p["tag"] == tag:
            return p
    raise DesignError(f"the aircraft has no point mass {tag!r}")


# ------------------------------------------------------------------------------------------------------------ public
def get(doc: Dict[str, Any], cfg: Settings, pid: str) -> float:
    """The value of a parameter in the document."""
    if pid not in ids(cfg):
        raise DesignError(f"unknown design parameter {pid!r} (parameters: {', '.join(ids(cfg))})")
    if pid == "tail.arm":
        return _tail_arm(doc, cfg)
    if pid == "fuselage.nose_length":
        return _nose_length(doc, cfg)
    if pid.startswith("mass."):
        return float(_mass_point(doc, pid[len("mass."):-len(".x")])["position"]["xyz"][0])
    part, key = pid.split(".", 1)
    return _surface_value(planform_of(_item(doc, cfg, part)), key)


def _check_value(pid: str, value: float) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
        raise DesignError(f"{pid}: the value must be a finite number, not {value!r}")
    key = pid.rsplit(".", 1)[-1]
    if key in ("span", "root_chord", "taper", "arm", "nose_length") and value <= 0:
        raise DesignError(f"{pid} must be above 0")
    if key.endswith("_deg") and abs(value) >= 80:
        raise DesignError(f"{pid} must be inside +-80 deg")
    return float(value)


def _apply_one(doc: Dict[str, Any], cfg: Settings, pid: str, value: float) -> None:
    if pid == "tail.arm":
        _set_tail_arm(doc, cfg, value)
    elif pid == "fuselage.nose_length":
        _set_nose_length(doc, cfg, value)
    elif pid.startswith("mass."):
        p = _mass_point(doc, pid[len("mass."):-len(".x")])
        p["position"]["xyz"] = [value, *p["position"]["xyz"][1:]]
    else:
        part, key = pid.split(".", 1)
        _surface_change(doc, cfg, part, lambda pf: _set_surface(pf, key, value))


def _check_rollup(doc: Dict[str, Any]) -> None:
    """The stored mass properties of node 1.2 are the roll-up of the point masses (else a change would lose data)."""
    air = adh_doc.node(doc, "1.2")["muas"]
    mp = air.get("mass_properties")
    if not mp or not air.get("point_masses"):
        raise DesignError("node 1.2 needs muas.mass_properties and muas.point_masses")
    r = rollup([{"mass_kg": p["mass"]["value"], "xyz": p["position"]["xyz"], "inertia_own": p.get("inertia_own")}
                for p in air["point_masses"]])
    gap = np.linalg.norm(np.array(r["cg"]) - np.array(mp["cg"]["xyz"], float))
    if abs(r["mass_kg"] - mp["mass"]["value"]) > ROLLUP_TOL_KG or gap > ROLLUP_TOL_M:
        raise DesignError(f"muas.mass_properties ({mp['mass']['value']:.4f} kg) is not the roll-up of the point masses "
                          f"({r['mass_kg']:.4f} kg, CG gap {1000 * gap:.1f} mm)")


def _snapshot(doc: Dict[str, Any]) -> List[Tuple[float, ...]]:
    return [(p["mass"]["value"], *p["position"]["xyz"]) for p in _points(doc)]


def _write_rollup(doc: Dict[str, Any]) -> None:
    air = adh_doc.node(doc, "1.2")["muas"]
    mp = air["mass_properties"]
    r = rollup([{"mass_kg": p["mass"]["value"], "xyz": p["position"]["xyz"], "inertia_own": p.get("inertia_own")}
                for p in air["point_masses"]])
    mp["mass"]["value"] = r["mass_kg"]
    mp["cg"]["xyz"] = r["cg"]
    if mp.get("inertia"):
        mp["inertia"].update(r["inertia"])
    mp["placeholder"] = True
    notes = mp.setdefault("notes", [])
    if MASS_NOTE not in notes:
        notes.append(MASS_NOTE)
    ref = air.get("reference") or {}
    if "mrp" in ref:                                         # the MRP is the nominal CG: move both points together
        ref["mrp"]["point"]["xyz"] = list(r["cg"])
        ref["mrp"].pop("mass_properties_sha256", None)
        if "nominal_cg" in ref:
            ref["nominal_cg"]["xyz"] = list(r["cg"])


def apply_changes(doc: Dict[str, Any], cfg: Settings, changes: Dict[str, float]) -> List[str]:
    """Set each parameter of `changes` (id -> value) on the document. Return one line for each value that changed."""
    known = ids(cfg)
    unknown = sorted(set(changes) - set(known))
    if unknown:
        raise DesignError(f"unknown design parameter {unknown} (parameters: {', '.join(known)})")
    wanted = {pid: _check_value(pid, changes[pid]) for pid in known if pid in changes}
    if any(pid.startswith("mass.") or cfg.moves_masses(pid) for pid in wanted):
        _check_rollup(doc)
    before = _snapshot(doc)
    lines = []
    for pid, value in wanted.items():
        old = get(doc, cfg, pid)
        if abs(value - old) <= 1e-9 * max(abs(old), 1.0):
            continue
        _apply_one(doc, cfg, pid, value)
        lines.append(f"design: {pid} {old:.6g} -> {value:.6g}")
    after = _snapshot(doc)
    if after != before:
        _write_rollup(doc)
    return lines


def _range(cfg: Settings, doc: Dict[str, Any], pid: str, v: float) -> Tuple[float, float]:
    """The slider range of a parameter around its start value. The settings key `bounds` replaces it."""
    if pid in cfg.bounds:
        return cfg.bounds[pid]
    key = pid.rsplit(".", 1)[-1]
    if pid.startswith("mass."):
        if "fuselage" in cfg.parts:
            _, frames = _body_x(doc, cfg, "fuselage")
            return float(min(f[:, 0].min() for f in frames)), float(max(f[:, 0].max() for f in frames))
        return v - 0.5, v + 0.5
    if key in ("span", "root_chord"):
        return 0.6 * v, 1.5 * v
    if key == "taper":
        return max(0.1, v - 0.4), min(1.5, v + 0.4)
    if key == "sweep_deg":
        return v - 15.0, v + 15.0
    if key == "dihedral_deg":
        return v - 8.0, v + 8.0
    if key in ("washout_deg", "incidence_deg"):
        return v - 5.0, v + 5.0
    return 0.7 * v, 1.4 * v                                   # tail.arm, fuselage.nose_length


def _label(pid: str) -> str:
    if pid == "tail.arm":
        return "tail arm"
    if pid == "fuselage.nose_length":
        return "nose length"
    if pid.startswith("mass."):
        return f"{pid[len('mass.'):-len('.x')]} x position"
    part, key = pid.split(".", 1)
    return f"{'horizontal tail' if part == 'htail' else part} {_LABEL[key]}"


def _units(pid: str) -> str:
    return _UNITS.get(pid.rsplit(".", 1)[-1], "m")


def table(doc: Dict[str, Any], cfg: Settings, start: Optional[Dict[str, Any]] = None) -> List[Param]:
    """Every parameter of the aircraft with its value, its start value (the document `start`) and its slider range."""
    start = doc if start is None else start
    out = []
    for pid in ids(cfg):
        v0 = get(start, cfg, pid)
        lo, hi = _range(cfg, start, pid, v0)
        group = _GROUP[pid.split(".", 1)[0]]
        out.append(Param(pid, group, _label(pid), _units(pid), get(doc, cfg, pid), v0, lo, hi))
    return out
