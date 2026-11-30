"""Ground contacts from the parts: STRUCTURE points at the extreme points of the generated part meshes.

`contacts_from_parts` reads the part meshes of `aeroplan.parts` (design frame FRD, metres, the frame of `muas.ground_contacts`,
so no conversion) and gives one STRUCTURE contact for each extreme point: the fuselage nose, the lowest point of the tail
surfaces, the two wing tips, the lowest point of each propeller disc, and the ends of each boom and arm. Each point is a
vertex of a part mesh, so it lies on the surface of the part. `update_contacts` merges them into `muas.ground_contacts` of the
node 1.2.2 (no new key) and the build calls it after the spokes.

A contact that this module did not make stays as it is: the sourced BOGEY points (wheels), the skids and feet that a spoke
estimates (no gear part exists: the skid and the foot are points, not meshes), and any hand point with another name. A contact that
this module made earlier, or with the name of a new one, is replaced. Spring and damping stay placeholders: they are a copy of the
existing STRUCTURE contact (the TAIL_SKID when there is one), with its source.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from . import adh_doc
from .parts import PartSet

#: Every contact that this module makes starts its source with this text. The next build then knows it can replace it.
DERIVED = "Derived from the generated part"
#: A vertex within this distance (m) of an extreme counts as at the extreme. Among them the lowest one is the contact.
EXTREME_TOL_M = 0.001
#: The parts of the tail: the lowest of them is the tail contact.
TAIL_PARTS = ("fin", "rudder", "htail", "elevator")


def _airframe(doc: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    try:
        return adh_doc.node(doc, "1.2.2")
    except KeyError:
        return None


def _verts(tri: np.ndarray) -> np.ndarray:
    return np.unique(np.asarray(tri, dtype=float).reshape(-1, 3), axis=0)


def _lowest_at(v: np.ndarray, score: np.ndarray) -> np.ndarray:
    """The lowest vertex (largest z, z is down) among those within EXTREME_TOL_M of the largest score."""
    near = v[score >= score.max() - EXTREME_TOL_M]
    return near[np.argmax(near[:, 2])]


def _ends(v: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """The two end points of a long part (a boom or an arm): the lowest vertex at each end of its main axis. The axis points
    to larger x (or larger y when it is across the aircraft)."""
    c = v - v.mean(axis=0)
    axis = np.linalg.svd(c, full_matrices=False)[2][0]
    if abs(axis[0]) > 1e-9 and axis[0] < 0 or abs(axis[0]) <= 1e-9 and axis[1] < 0:
        axis = -axis
    t = c @ axis
    return _lowest_at(v, -t), _lowest_at(v, t)


def _contact(name: str, xyz: np.ndarray, what: str, part: str, spring: Dict[str, Any]) -> Dict[str, Any]:
    return {"name": name, "type": "STRUCTURE",
            "position": {"frame": "design", "xyz": [round(float(c), 4) for c in xyz], "units": "m"},
            "spring_N_per_m": spring["spring_N_per_m"], "damping_N_per_m_s": spring["damping_N_per_m_s"],
            "source": f"{DERIVED} {part} (aeroplan.parts, generated shapes with no CAD): {what}. Spring and damping: "
                      f"{spring['why']}",
            "placeholder": True}


def _spring(existing: List[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
    """The spring and damping to copy: the TAIL_SKID, else the first STRUCTURE contact, else the first contact."""
    mine = [c for c in existing if not c["source"].startswith(DERIVED)]
    pick = next((c for c in mine if c["name"] == "TAIL_SKID"), None) or next(
        (c for c in mine if c["type"] == "STRUCTURE"), None) or (mine[0] if mine else None)
    if pick is None:
        return None
    return {"spring_N_per_m": pick["spring_N_per_m"], "damping_N_per_m_s": pick["damping_N_per_m_s"],
            "why": f"placeholder values, a copy of the contact {pick['name']} of this node (its source: {pick['source']})"}


def _disc_low(doc: Dict[str, Any], instance: str, v: np.ndarray) -> np.ndarray:
    """The lowest point of the propeller disc of `instance`: the hub plus the radius along the downward direction in the
    disc plane. Design decision (2026-11-30): a mesh vertex is not enough, because the mesh is one blade pose (the
    generated Currawong propeller is a level bar). A stopped blade can point down, so the disc bottom is the contact.
    Without `muas.propeller` the lowest vertex of the mesh stays the contact."""
    prop = (adh_doc.find(doc, instance).get("muas") or {}).get("propeller")
    if not prop:
        return v[np.argmax(v[:, 2])]
    hub = np.asarray(prop["hub"]["xyz"], float)
    axis = prop["thrust_axis"]
    a = np.asarray(axis["xyz"] if isinstance(axis, dict) else axis, float)
    a = a / np.linalg.norm(a)
    down = np.array([0.0, 0.0, 1.0]) - a[2] * a            # z is down (FRD)
    if np.linalg.norm(down) < 1e-6:          # a level disc (a lift rotor): the rim is level, the blade mesh gives the lowest point
        return v[np.argmax(v[:, 2])]
    rim = hub + 0.5 * float(prop["diameter"]["value"]) * down / np.linalg.norm(down)
    low = v[np.argmax(v[:, 2])]
    return rim if rim[2] >= low[2] else low


def contacts_from_parts(doc: Dict[str, Any], parts: PartSet) -> List[Dict[str, Any]]:
    """The STRUCTURE contacts at the extreme points of the parts of `parts` (the result of `parts.part_meshes`).
    Returns [] when the node 1.2.2 has no contact to take the spring and damping from."""
    airframe = _airframe(doc)
    spring = _spring(((airframe or {}).get("muas") or {}).get("ground_contacts") or [])
    if spring is None:
        return []
    ps = parts.parts
    out: List[Dict[str, Any]] = []

    if "fuselage" in ps:
        v = _verts(ps["fuselage"].tri)
        out.append(_contact("NOSE_TIP", _lowest_at(v, v[:, 0]), "the most forward vertex (the nose)", "fuselage", spring))
    tail = [p for p in TAIL_PARTS if p in ps]
    if tail:
        v = np.vstack([_verts(ps[p].tri) for p in tail])
        low = v[np.argmax(v[:, 2])]
        part = next(p for p in tail if np.any(np.all(np.isclose(_verts(ps[p].tri), low), axis=1)))
        out.append(_contact("TAIL_LOW", low, f"the lowest vertex of the tail surfaces ({', '.join(tail)})", part, spring))
    if "wing" in ps:
        v = _verts(ps["wing"].tri)
        out.append(_contact("LEFT_TIP", _lowest_at(v, -v[:, 1]), "the lowest vertex at the left wing tip", "wing", spring))
        out.append(_contact("RIGHT_TIP", _lowest_at(v, v[:, 1]), "the lowest vertex at the right wing tip", "wing", spring))
    for name, p in ps.items():
        v = _verts(p.tri)
        if name == "propeller" or name.startswith("rotor"):
            out.append(_contact(f"{p.instance.upper()}_LOW", _disc_low(doc, p.instance, v),
                                "the lowest point of the propeller disc (a stopped blade can point down)", name, spring))
        elif name.startswith("boom_"):
            a, b = _ends(v)
            out.append(_contact(f"{name.upper()}_END_1", a, "the lowest vertex at the end of the boom (smaller x)", name, spring))
            out.append(_contact(f"{name.upper()}_END_2", b, "the lowest vertex at the end of the boom (larger x)", name, spring))
        elif name.startswith("arm_"):
            a, b = _ends(v)
            far = max((a, b), key=lambda e: float(np.linalg.norm(e)))
            out.append(_contact(f"{name.upper()}_END", far, "the lowest vertex at the outer end of the arm", name, spring))
    return out


def update_contacts(doc: Dict[str, Any], root: Path) -> List[str]:
    """Put the contacts of `contacts_from_parts` into `muas.ground_contacts` of the node 1.2.2. Returns the change lines
    (empty when the aircraft has no airframe node, no contact or no part)."""
    from .parts import part_meshes

    airframe = _airframe(doc)
    if not airframe or not (airframe.get("muas") or {}).get("ground_contacts"):
        return []
    new = contacts_from_parts(doc, part_meshes(doc, root, generated_only=True))
    if not new:
        return []
    names = {c["name"] for c in new}
    kept = [c for c in airframe["muas"]["ground_contacts"] if not c["source"].startswith(DERIVED) and c["name"] not in names]
    airframe["muas"]["ground_contacts"] = kept + new
    return [f"ground contacts: {len(kept)} kept (wheels, skids, feet, hand points), {len(new)} STRUCTURE points from the "
            f"parts ({', '.join(c['name'] for c in new)})"]
