"""Part meshes of the aircraft in the design frame, made from the `muas.visual` entries of the ADH document.

For each entry:
  - a CAD mesh (`mesh`, an asset of the register): read the raw file when it is on this machine with the
    registered hash. Else the part has no CAD mesh here (`missing`).
  - generator "planform": the lifting surface of the item (planform and foils), cut at the hinge of each of its control
    surfaces, so the control surface part fits behind it. On the fin it stops at the rudder hinge.
  - generator "tube" with `tube`: the boom, from the aft end of the fuselage to the root quarter chord of the
    horizontal tail. Rule of Aerolink 6f7edb7 visual/airframe.py.
  - generator "body": the lofted ADH `geometry.body` of the item (a fuselage with no CAD, for example the Rosella fuselage).
  - generators box, tube, cylinder, disc with `shape`: demo shapes from numbers (the body, arms, motors and rotor
    discs of a multirotor). No CAD. A disc part carries `alpha` in its node extras (semi-transparent view).
  - generator "blade" with `mesh` and `shape` (centre, axis, spin): a rotor, the blades and the hub of a Proptimiser design.
    The mesh is an STL file asset that the AeroSandbox spoke made (aeroplan.aerosandbox.blade). It is in the CAD frame of
    Proptimiser (spin axis and thrust axis +Z, hub at the origin, metres) and has the spin cw. The part mirrors it in x
    for a ccw rotor, turns +Z onto `axis` and moves it to `centre`. It is opaque. The mesh is not a CAD part of the
    aircraft, so `generated_only` reads it too. When the file is not on this machine, the part is a disc of the
    propeller diameter and the note says so.

Fallback when a CAD mesh is missing: an item with a planform gets its full lifting surface, an item with an ADH body
gets the lofted body. The note says so. A part with no fallback is left out.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

from . import adh_doc, assets
from .geometry import body_mesh, foils_of, has_planform, planform_of, planform_wing, surface_mesh
from .frame import planform_le_x
from .visual import COARSE, PIVOT, Detail, _wing_to_design, box, cylinder, disc, lifting_surface, mirror_y, read_stl, to_design, tube

#: The thickness of the disc that stands in for a rotor mesh that is not on this machine (a view value, not aircraft data).
BLADE_FALLBACK_THICKNESS_M = 0.004


@dataclass
class Part:
    name: str
    instance: str
    tri: np.ndarray
    hinge: Optional[List[List[float]]]
    material: Optional[str]
    source: str
    placeholder: bool = False
    alpha: Optional[float] = None


@dataclass
class PartSet:
    parts: Dict[str, Part] = field(default_factory=dict)
    notes: List[str] = field(default_factory=list)


def _local(doc: Dict[str, Any], ref: Dict[str, Any], root: Path) -> Optional[Path]:
    """The local file of a SourceRef when it is on this machine with the registered hash, else None."""
    try:
        return assets.local_path(assets.entry(doc, ref["asset"]), root)
    except assets.AssetError:
        return None


def mesh_name(doc: Dict[str, Any], ref: Dict[str, Any]) -> str:
    """The registered name of the file of a SourceRef (for notes)."""
    try:
        return assets.entry(doc, ref["asset"])["name"]
    except assets.AssetError:
        return ref["asset"]


def _cad(doc: Dict[str, Any], entry: Dict[str, Any], root: Path) -> Optional[np.ndarray]:
    path = _local(doc, entry["mesh"], root)
    if path is None:
        return None
    return to_design(read_stl(path.read_bytes(), path.name), entry.get("units", "m"), entry.get("transform"))


def skin_mesh(doc: Dict[str, Any], item: Dict[str, Any], root: Path) -> Optional[np.ndarray]:
    """The `muas.skin` of an item in the design frame (m), or None when the file is not on this machine (or changed)."""
    skin = (item.get("muas") or {}).get("skin")
    if not skin:
        return None
    path = _local(doc, skin["mesh"], root)
    if path is None:
        return None
    if skin["format"] == "step_faceted":
        from .step_mesh import read_step_faceted

        return to_design(read_step_faceted(path)[0], "m", skin["transform"])
    return to_design(read_stl(path.read_bytes(), path.name), skin.get("units", "m"), skin["transform"])


def part_meshes(doc: Dict[str, Any], root: Path, generated_only: bool = False, detail: Detail = COARSE) -> PartSet:
    """The parts of the aircraft. A generated wing is always cut at the hinge of its control surfaces. With
    `generated_only` no CAD mesh is read (a changed design does not match the CAD): every part comes from the ADH shapes
    and the propeller is a bar of the propeller diameter. `detail` sets the mesh density of the generated shapes (a CAD mesh stays as it is)."""
    out = PartSet()
    entries = []
    for _, item, _ in adh_doc.iter_nodes(doc):
        for v in (item.get("muas") or {}).get("visual") or []:
            entries.append((item, v))
    generated = []
    for item, v in entries:
        inst = item["muas"]["instance"]
        if v.get("generator") == "blade":
            tri, note = _blade_part(doc, item, v, root)
            if note:
                out.notes.append(f"{v['part']}: {note}")
            out.parts[v["part"]] = Part(v["part"], inst, tri, None, v.get("material"), v["source"] if not note else note,
                                        bool(v.get("placeholder", False)) or bool(note))
            continue
        if "mesh" in v:
            tri = None if generated_only else _cad(doc, v, root)
            if tri is not None:
                out.parts[v["part"]] = Part(v["part"], inst, tri, v.get("hinge"), v.get("material"), v["source"],
                                            v.get("placeholder", False))
                continue
            fb = _fallback(doc, item, generated_only, detail)
            if fb is None:
                out.notes.append(f"{v['part']}: CAD mesh {mesh_name(doc, v['mesh'])} is not on this machine (or changed). "
                                 "No fallback shape: the part is left out")
            else:
                out.parts[v["part"]] = Part(v["part"], inst, fb[0], fb[2], v.get("material"), fb[1], True)
                out.notes.append(f"{v['part']}: CAD mesh not on this machine, {fb[1]}")
        else:
            generated.append((item, v))
    # control surfaces first: a fin stops at the rudder hinge (_planform_part), so the rudder part must exist before the fin
    generated.sort(key=lambda e: adh_doc.control_surface(e[0]) is None)
    for item, v in generated:
        inst = item["muas"]["instance"]
        cs = adh_doc.control_surface(item)
        if v["generator"] == "planform" and cs is not None:       # a control surface: its span of the parent planform
            tri, _, hinge = _control_surface(doc, cs, detail)
            out.parts[v["part"]] = Part(v["part"], inst, tri, hinge, v.get("material"), v["source"], v.get("placeholder", False))
            continue
        if v["generator"] == "planform":
            # always cut at the hinges: the control surface parts are drawn too, so a full chord holds them inside it
            tri = _planform_part(item, out, _cuts(doc, item), detail)
        elif v["generator"] == "body":
            tri = body_mesh(item["geometry"]["body"], detail)
        elif v.get("shape") is not None:
            tri = _shape_part(v)
        else:
            tri = _tube_part(doc, v, out)
        alpha = (v.get("shape") or {}).get("alpha") if v["generator"] == "disc" else None
        out.parts[v["part"]] = Part(v["part"], inst, tri, None, v.get("material"), v["source"], v.get("placeholder", False),
                                    alpha)
    return out


def _fallback(doc: Dict[str, Any], item: Dict[str, Any], generated_only: bool = False, detail: Detail = COARSE):
    """(triangles, note, hinge) of an item with no CAD mesh here, made from its ADH shape, or None."""
    cs = adh_doc.control_surface(item)
    if cs:
        return _control_surface(doc, cs, detail)
    if has_planform(item):
        # cut at the hinges: every control surface has a part of its own (CAD or generated), so a full chord holds it
        cuts = _cuts(doc, item)
        tri = _cut_surface(item, cuts, detail) if cuts else surface_mesh(item, detail=detail)
        return _both_halves(item, tri), "lifting surface from the ADH planform, cut at the control surface hinges", None
    if generated_only and (item.get("muas") or {}).get("propeller"):
        prop = item["muas"]["propeller"]
        d = float(prop["diameter"]["value"])
        return box(prop["hub"]["xyz"], [0.012, d, 0.06 * d]), "propeller bar of the propeller diameter (no CAD)", None
    if "body" in (item.get("geometry") or {}):
        return body_mesh(item["geometry"]["body"], detail), "body lofted from the ADH body cross sections", None
    return None


def _cuts(doc: Dict[str, Any], item: Dict[str, Any]) -> list:
    """The control surfaces of a lifting surface item: (span fraction low, high, hinge x/c), sorted by span."""
    inst, out = item["muas"].get("instance"), []
    for _, other, _ in adh_doc.iter_nodes(doc):
        cs = adh_doc.control_surface(other)
        if cs and cs["parent"] == inst:
            out.append((cs["eta_span"][0], cs["eta_span"][1], cs["hinge_x_over_c"]))
    return sorted(set(out))


def _cut_surface(item: Dict[str, Any], cuts: list, detail: Detail = COARSE) -> np.ndarray:
    """The right half of a lifting surface with the part aft of each control surface hinge removed."""
    wing = planform_wing(planform_of(item))
    semi = wing.sections[-1].y
    root = wing.sections[0].y
    edges = sorted({root, semi, *(e * semi for lo, hi, _ in cuts for e in (lo, hi))})
    tris = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        if hi - lo < 1e-6:
            continue
        mid = 0.5 * (lo + hi) / semi
        hinge = min([h for a, b, h in cuts if a <= mid <= b] or [1.0])
        tris.append(lifting_surface(wing, foils_of(item), hinge, y_range=(lo, hi), detail=detail))
    return np.concatenate(tris)


def _hinge_point(wing, h: float, y: float) -> np.ndarray:
    """The point at chord fraction h on the chord line at span station y (twist about the quarter chord)."""
    secs = wing.sections
    sy = np.array([s.y for s in secs])
    zd = np.array(wing.section_z())
    k = int(min(max(np.searchsorted(sy, y, side="right") - 1, 0), len(secs) - 2))
    t = (y - sy[k]) / (sy[k + 1] - sy[k])
    a, b = secs[k], secs[k + 1]
    c, xo = a.chord + t * (b.chord - a.chord), a.x_offset + t * (b.x_offset - a.x_offset)
    tw = np.radians(a.twist_deg + t * (b.twist_deg - a.twist_deg))
    local = np.array([[xo + PIVOT * c + (h - PIVOT) * c * np.cos(tw), y,
                       zd[k] + t * (zd[k + 1] - zd[k]) - (h - PIVOT) * c * np.sin(tw)]])
    return _wing_to_design(local, wing)[0]


def _control_surface(doc: Dict[str, Any], cs: Dict[str, Any], detail: Detail = COARSE):
    """A control surface from its parent planform: the span fraction eta_span, from the hinge to the trailing edge."""
    parent = adh_doc.find(doc, cs["parent"])
    wing = planform_wing(planform_of(parent))
    semi = wing.sections[-1].y
    tri = lifting_surface(wing, foils_of(parent), 1.0, x_over_c_min=cs["hinge_x_over_c"],
                          y_range=(cs["eta_span"][0] * semi, cs["eta_span"][1] * semi), detail=detail)
    side = cs.get("side", "both")
    if side == "left":
        tri = mirror_y(tri)
    elif side == "both" and wing.mirrored:
        tri = np.concatenate([mirror_y(tri), tri])
    ends = [_hinge_point(wing, cs["hinge_x_over_c"], e * semi) for e in cs["eta_span"]]
    if side == "left":
        ends = [e * np.array([1.0, -1.0, 1.0]) for e in ends[::-1]]
    elif side == "both" and wing.mirrored:
        ends = [ends[1] * np.array([1.0, -1.0, 1.0]), ends[1]]
    hinge = [[round(float(c), 6) for c in p] for p in ends]
    note = (f"control surface from the {cs['parent']} planform (span {cs['eta_span']}, hinge at "
            f"{cs['hinge_x_over_c']} of the chord)")
    return tri, note, hinge


def _both_halves(item: Dict[str, Any], tri: np.ndarray) -> np.ndarray:
    """The right half and its mirror image for a mirrored surface. A fin keeps its triangles (its span stands up)."""
    wing = planform_wing(planform_of(item))
    if wing.mirrored and wing.kind != "FIN":
        return np.concatenate([mirror_y(tri), tri])
    return tri


def _planform_part(item: Dict[str, Any], out: PartSet, cuts: Optional[list] = None, detail: Detail = COARSE) -> np.ndarray:
    """The lifting surface of an item. A fin stops at the rudder hinge when the rudder part has one. `cuts` (a list from
    _cuts, also an empty one) asks for both halves, cut at the control surface hinges."""
    rudder = out.parts.get("rudder")
    if cuts is not None and item["muas"]["lifting_surface"]["kind"] != "FIN":
        return _both_halves(item, _cut_surface(item, cuts, detail) if cuts else surface_mesh(item, detail=detail))
    if item["muas"]["lifting_surface"]["kind"] != "FIN":
        return _both_halves(item, surface_mesh(item, detail=detail))   # surface_mesh gives the right half only
    if rudder is None or rudder.hinge is None:
        return surface_mesh(item, detail=detail)
    wing = planform_wing(planform_of(item))
    h0, h1 = (np.array(p) for p in rudder.hinge)

    def cut(y, le_x, chord):
        z = wing.position[2] - y                  # a fin stands up: z falls with y (z down)
        hx = float(h0[0] + (z - h0[2]) / (h1[2] - h0[2]) * (h1[0] - h0[0]))
        return min(1.0, (le_x - hx) / chord)      # x falls from the leading edge to the trailing edge

    return surface_mesh(item, cut, detail)


def place_blade(tri: np.ndarray, centre, axis, spin: str) -> np.ndarray:
    """A rotor mesh (CAD frame, +Z the thrust axis, spin cw) placed in the design frame: mirrored in x for `spin` ccw (the
    vertex order flips, so the normals stay out), +Z turned onto the unit vector `axis`, moved to `centre`."""
    tri = np.asarray(tri, float)
    if spin == "ccw":
        tri = (tri * np.array([-1.0, 1.0, 1.0]))[:, ::-1, :]
    elif spin != "cw":
        raise ValueError(f"spin {spin!r} is not cw or ccw")
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    z = np.array([0.0, 0.0, 1.0])
    v, c = np.cross(z, a), float(z @ a)
    if np.linalg.norm(v) < 1e-12:                          # +Z or -Z: turn by pi about x for -Z
        r = np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    else:
        k = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
        r = np.eye(3) + k + k @ k / (1.0 + c)             # Rodrigues: the shortest turn of +Z onto the axis
    return tri @ r.T + np.asarray(centre, float)


def _blade_part(doc: Dict[str, Any], item: Dict[str, Any], v: Dict[str, Any], root: Path):
    """(triangles, note) of a `blade` part. The note is None, or says that the part is a disc (the mesh file is missing)."""
    s = v["shape"]
    path = _local(doc, v["mesh"], root)
    if path is None:
        p = item["muas"]["propeller"]
        return (disc(s["centre"], s["axis"], 0.5 * float(p["diameter"]["value"]), BLADE_FALLBACK_THICKNESS_M),
                f"the rotor mesh {mesh_name(doc, v['mesh'])} is not on this machine (or changed): disc of the propeller diameter")
    return place_blade(read_stl(path.read_bytes(), path.name), s["centre"], s["axis"], s["spin"]), None


def _shape_part(v: Dict[str, Any]) -> np.ndarray:
    """The triangles of a demo shape (generator box, tube, cylinder or disc) from `shape`."""
    s, g = v["shape"], v["generator"]
    if g == "box":
        return box(s["centre"], s["size"])
    if g == "tube":
        return tube(s["p0"], s["p1"], float(s["radius_m"]))
    if g == "cylinder":
        return cylinder(s["centre"], s["axis"], float(s["length_m"]), float(s["radius_m"]))
    return disc(s["centre"], s["axis"], float(s["radius_m"]), float(s["thickness_m"]))


def _tube_part(doc: Dict[str, Any], v: Dict[str, Any], out: PartSet) -> np.ndarray:
    fus = out.parts.get("fuselage")
    if fus is None:
        raise ValueError("the boom tube needs the fuselage part")
    pts = fus.tri.reshape(-1, 3)
    aft = pts[pts[:, 0] <= pts[:, 0].min() + 0.02]
    start = np.array([aft[:, 0].min() + 0.001, 0.0, aft[:, 2].mean()])
    htail = adh_doc.find(doc, v["tube"]["to_instance"])
    wing = planform_wing(planform_of(htail))
    s0 = wing.sections[0]
    end = np.array([planform_le_x(wing.position[0], s0.x_offset) - PIVOT * s0.chord, 0.0, wing.position[2]])
    return tube(start, end, float(v["tube"]["radius_m"]))
