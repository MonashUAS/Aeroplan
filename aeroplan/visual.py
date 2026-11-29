"""Visual parts: CAD meshes in the design frame, for the glTF view of a `.muas` package (aeroplan.gltf).

Each part has a mesh, a transform into the design frame (`axes`, `origin_m`), an optional `hinge` (two points,
metres, design frame) and a `material`. A movable part (elevator, rudder, aileron_l, aileron_r) turns about its
hinge. The part `propeller` turns about the thrust axis through the hub.

AeroPlan writes each hinge into the glTF node extras, so the reader does not guess it. The hinge is a line through the front
edge of the movable mesh: the vertices in the front 10 % of its x extent (the highest x, FRD), fitted with a
least-squares line. It points along +y (or up, -z, for the rudder), so a positive turn about it moves the trailing edge
down (or to the right).
Method: hand copy of Aerolink `visual/cad.front_edge_axis`.

Parts that the CAD does not hold come from other sources and say so in `source`:
  - `fin`: the flow5 Fin wing of the analysed plane XML, with its foil, cut at the rudder hinge.
  - `boom`: a tube from the aft end of the fuselage mesh to the elevator root quarter chord. Its diameter is a
    hand-config placeholder. The rule is the one of Aerolink 6f7edb7 `visual/airframe.py`.
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

from .constants import INCH_M
from .wing import Wing
from .frame import flip_array

UNIT_SCALE = {"m": 1.0, "mm": 1e-3, "cm": 1e-2, "in": INCH_M}
MOVABLE = ("elevator", "rudder", "aileron_l", "aileron_r")
PIVOT = 0.25                       # flow5 sections twist about the quarter chord


@dataclass(frozen=True)
class Detail:
    """The mesh density of the generated shapes (a view setting, not aircraft data).

    n_chord: foil points along the chord (cosine spacing) on each side. n_span: the fewest span stations of a panel.
    span_step: the largest step between span stations, as a fraction of the root chord (0: n_span only). A planform
    changes little along the span, so the span needs fewer points than the chord.
    ring: the points of each body frame after a smooth resample (0: the frames as they are).
    station_factor: the body stations between two frames, plus one (1: the frames only).
    """

    n_chord: int = 24
    n_span: int = 8
    span_step: float = 0.0
    ring: int = 0
    station_factor: int = 1


COARSE = Detail()
FINE = Detail(n_chord=48, n_span=4, span_step=0.5, ring=48, station_factor=3)
DETAILS = {"coarse": COARSE, "fine": FINE}


def detail_of(name: str) -> Detail:
    """The Detail of a name ("coarse" or "fine")."""
    if name not in DETAILS:
        raise ValueError(f"unknown mesh detail {name!r} (known: {sorted(DETAILS)})")
    return DETAILS[name]


def catmull_rom(points: np.ndarray, factor: int, closed: bool) -> np.ndarray:
    """Points of a uniform Catmull-Rom curve through `points` (n, ...), with `factor` points for each span.

    The curve goes through every input point. A closed curve also joins the last point to the first one.
    """
    p = np.asarray(points, float)
    if factor <= 1 or len(p) < 2:
        return p
    n = len(p)
    idx = np.arange(n)
    if closed:
        prev, nxt, nxt2 = (idx - 1) % n, (idx + 1) % n, (idx + 2) % n
        spans = n
    else:
        prev, nxt, nxt2 = np.maximum(idx - 1, 0), np.minimum(idx + 1, n - 1), np.minimum(idx + 2, n - 1)
        spans = n - 1
    t = np.arange(factor) / factor
    t2, t3 = t * t, t * t * t
    w = np.stack([-0.5 * t3 + t2 - 0.5 * t, 1.5 * t3 - 2.5 * t2 + 1, -1.5 * t3 + 2 * t2 + 0.5 * t, 0.5 * t3 - 0.5 * t2])
    i = np.arange(spans)
    ctrl = np.stack([p[prev[i]], p[i], p[nxt[i]], p[nxt2[i]]], axis=1)         # (spans, 4, ...)
    out = np.tensordot(w.T, ctrl, axes=([1], [1]))                             # (factor, spans, ...)
    out = np.moveaxis(out, 0, 1).reshape((spans * factor,) + p.shape[1:])
    return np.concatenate([out, p[-1:]]) if not closed else out


def resample_ring(ring: np.ndarray, count: int) -> np.ndarray:
    """A closed ring (n, 3) resampled to `count` points at even arc length along a Catmull-Rom curve. The first point
    stays the first point. A ring of one repeated point stays that point."""
    fine = catmull_rom(ring, 8, closed=True)
    loop = np.vstack([fine, fine[:1]])
    seg = np.linalg.norm(np.diff(loop, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < 1e-12:
        return np.repeat(ring[:1], count, axis=0)
    target = np.arange(count) / count * s[-1]
    return np.column_stack([np.interp(target, s, loop[:, k]) for k in range(3)])
_STL = np.dtype([("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("a", "<u2")])


def read_stl(data: bytes, name: str) -> np.ndarray:
    """Triangles (T, 3, 3) of a binary or ASCII STL, in file units."""
    count = int.from_bytes(data[80:84], "little") if len(data) >= 84 else -1
    if len(data) == 84 + 50 * count:
        return np.frombuffer(data, _STL, count=count, offset=84)["v"].astype(float)
    import re

    pts = re.findall(rb"vertex\s+(\S+)\s+(\S+)\s+(\S+)", data)
    if not pts or len(pts) % 3:
        raise ValueError(f"{name} is not a readable STL file")
    return np.array([[float(c) for c in p] for p in pts]).reshape(-1, 3, 3)


def write_stl(tri: np.ndarray, header: str) -> bytes:
    """A binary STL of triangles (T, 3, 3) in metres. Deterministic bytes. Only for the OpenVSP reference mesh: the
    package uses glTF."""
    tri = np.asarray(tri, float)
    out = bytearray(header.encode("ascii", "replace")[:80].ljust(80, b" ")) + struct.pack("<I", len(tri))
    for t in tri:
        n = np.cross(t[1] - t[0], t[2] - t[0])
        ln = np.linalg.norm(n)
        n = n / ln if ln > 0 else n
        out += struct.pack("<12fH", *n, *t.ravel(), 0)
    return bytes(out)


def to_design(tri: np.ndarray, units: str, transform: Optional[dict]) -> np.ndarray:
    """Scale to metres, map the axes, subtract origin_m. Same rule as the Aerolink reader."""
    pts = tri.reshape(-1, 3) * UNIT_SCALE[units]
    t = transform or {}
    cols = []
    for a in t.get("axes", ["x", "y", "z"]):
        cols.append((-1.0 if a.startswith("-") else 1.0) * pts[:, "xyz".index(a.lstrip("-"))])
    pts = np.column_stack(cols) - np.array(t.get("origin_m", [0.0, 0.0, 0.0]), float)
    return pts.reshape(-1, 3, 3)


def front_edge_axis(tri: np.ndarray, vertical: bool, band: float = 0.1) -> Tuple[np.ndarray, np.ndarray]:
    """Hinge axis of a control surface: a line through the front edge (the highest 10 % of x). The axis points to
    +y, or up (-z) for a vertical surface."""
    v = np.unique(np.round(tri.reshape(-1, 3), 6), axis=0)
    sel = v[v[:, 0] >= v[:, 0].max() - band * np.ptp(v[:, 0])]
    c = sel.mean(axis=0)
    d = np.linalg.svd(sel - c)[2][0]
    d = d if (d[2] < 0 if vertical else d[1] > 0) else -d
    t = (sel - c) @ d
    return c + t.min() * d, c + t.max() * d


def bounds(tri: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    p = tri.reshape(-1, 3)
    return p.min(axis=0), p.max(axis=0)


# ---------------------------------------------------------------------------------------------------------- generated parts
def _foil_surfaces(foil: np.ndarray, xs: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Upper and lower ordinates of a Selig-ordered foil at the chord fractions xs."""
    i = int(np.argmin(foil[:, 0]))
    up, lo = foil[: i + 1][::-1], foil[i:]
    return np.interp(xs, up[:, 0], up[:, 1]), np.interp(xs, lo[:, 0], lo[:, 1])


def _wing_to_design(points: np.ndarray, wing: Wing) -> np.ndarray:
    """Local wing coordinates (x aft, y right, z up, as in flow5) to the design frame (FRD): Rx (about -x), then Ry
    (nose up), then the flip to FRD, then the root position (FRD)."""
    rx, ry = -math.radians(wing.rx_deg), math.radians(wing.ry_deg)
    rot_x = np.array([[1, 0, 0], [0, math.cos(rx), -math.sin(rx)], [0, math.sin(rx), math.cos(rx)]])
    p = (rot_x @ points.T).T
    c, s = math.cos(ry), math.sin(ry)
    p = np.column_stack([p[:, 0] * c + p[:, 2] * s, p[:, 1], -p[:, 0] * s + p[:, 2] * c])
    return flip_array(p) + np.array(wing.position)


def lifting_surface(wing: Wing, foils: Dict[str, np.ndarray], x_over_c_max=1.0, x_over_c_min: float = 0.0,
                    y_range=None, detail: Detail = COARSE) -> np.ndarray:
    """A closed solid of the right half of a flow5 wing, from `x_over_c_min` to `x_over_c_max` of the chord.

    `x_over_c_max` is a number, or a function f(y, le_x, chord) of the local span station, the design-frame x of the
    leading edge and the chord (a cut along a hinge line). `y_range` (lo, hi) limits the span (a control surface).
    `detail` sets the mesh density.
    """
    xs1 = (1 - np.cos(np.linspace(0, np.pi, detail.n_chord))) / 2
    secs = wing.sections
    sy = np.array([s.y for s in secs])
    zd = np.array(wing.section_z())
    lo, hi = y_range if y_range is not None else (sy[0], sy[-1])
    step = detail.span_step * secs[0].chord

    def stations(a: float, b: float) -> int:
        """The span stations of one panel from a to b."""
        return max(detail.n_span, math.ceil((b - a) / step) + 1) if step > 0 else detail.n_span

    ys = np.unique(np.concatenate([np.linspace(max(a, lo), min(b, hi), stations(max(a, lo), min(b, hi)))
                                   for a, b in zip(sy[:-1], sy[1:]) if min(b, hi) > max(a, lo)]))
    rings = []
    for y in ys:
        k = int(min(max(np.searchsorted(sy, y, side="right") - 1, 0), len(secs) - 2))
        t = (y - sy[k]) / (sy[k + 1] - sy[k])
        a, b = secs[k], secs[k + 1]
        chord, xo = a.chord + t * (b.chord - a.chord), a.x_offset + t * (b.x_offset - a.x_offset)
        le_x = float(_wing_to_design(np.array([[xo, y, 0.0]]), wing)[0, 0])
        cut = x_over_c_max(y, le_x, chord) if callable(x_over_c_max) else x_over_c_max
        if not x_over_c_min < cut <= 1:
            raise ValueError(f"wing {wing.name}: the cut at y {y:.3f} m is {cut:.3f} of the chord")
        xs = x_over_c_min + xs1 * (cut - x_over_c_min)
        tw = math.radians(a.twist_deg + t * (b.twist_deg - a.twist_deg))
        ua, la = _foil_surfaces(foils[a.foil], xs)
        ub, lb = _foil_surfaces(foils[b.foil], xs)
        up, lo = ua + t * (ub - ua), la + t * (lb - la)
        rx = np.concatenate([xs[::-1], xs[1:]])
        rz = np.concatenate([up[::-1], lo[1:]])
        px, pz = (rx - PIVOT) * chord, rz * chord
        pts = np.column_stack([xo + PIVOT * chord + px * math.cos(tw) + pz * math.sin(tw), np.full_like(px, y),
                               zd[k] + t * (zd[k + 1] - zd[k]) - px * math.sin(tw) + pz * math.cos(tw)])
        rings.append(_wing_to_design(pts, wing))
    return _loft(np.array(rings))


def mirror_y(tri: np.ndarray) -> np.ndarray:
    """The mirror image of triangles about the y = 0 plane (winding reversed, so the normals point out)."""
    return (np.asarray(tri) * np.array([1.0, -1.0, 1.0]))[:, ::-1]


def _loft(rings: np.ndarray) -> np.ndarray:
    """Triangles of a closed solid through rings (stations, points, 3), with flat end caps. The normals point out.

    Design decision (2026-11-30): the winding of the loft follows the ring direction and the station order of the caller.
    The tube rings gave outward normals, the wing and body rings gave inward normals (a negative signed volume), so a
    glTF viewer drew the wing, the tails and the fuselage dark. The loft now reverses every triangle when the signed
    volume is negative. The caller does not need to know the direction of its rings."""
    n_st, n_pt = rings.shape[:2]
    tri = []
    for i in range(n_st - 1):
        for j in range(n_pt):
            a, b = rings[i, j], rings[i, (j + 1) % n_pt]
            c, d = rings[i + 1, j], rings[i + 1, (j + 1) % n_pt]
            tri += [(a, b, d), (a, d, c)]
    for ring, flip in ((rings[0], True), (rings[-1], False)):
        c = ring.mean(axis=0)
        for j in range(n_pt):
            a, b = ring[j], ring[(j + 1) % n_pt]
            tri.append((c, b, a) if flip else (c, a, b))
    tri = np.array(tri)
    return tri[:, ::-1] if signed_volume(tri) < 0.0 else tri


def signed_volume(tri: np.ndarray) -> float:
    """The signed volume (m^3) of a closed triangle mesh (T, 3, 3): positive when the normals point out."""
    t = np.asarray(tri, float)
    return float(np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6.0)


def tube(p0: np.ndarray, p1: np.ndarray, radius: float, sides: int = 16) -> np.ndarray:
    """A closed round tube from p0 to p1."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    ax = (p1 - p0) / np.linalg.norm(p1 - p0)
    u = np.cross(ax, [0.0, 0.0, 1.0] if abs(ax[2]) < 0.9 else [0.0, 1.0, 0.0])
    u /= np.linalg.norm(u)
    v = np.cross(ax, u)
    ang = np.linspace(0, 2 * np.pi, sides, endpoint=False)
    ring = np.outer(np.cos(ang), u) + np.outer(np.sin(ang), v)
    return _loft(np.array([p0 + radius * ring, p1 + radius * ring]))


def box(centre, size) -> np.ndarray:
    """A closed box with its edges along x, y and z: centre (x, y, z) and size (lx, ly, lz), metres. 12 triangles with
    outward normals (the demo body of a multirotor)."""
    c, s = np.asarray(centre, float), np.asarray(size, float)
    if s.shape != (3,) or np.any(s <= 0):
        raise ValueError("a box needs three positive edge lengths")
    lo, hi = c - s / 2, c + s / 2
    v = np.array([[lo[0], lo[1], lo[2]], [hi[0], lo[1], lo[2]], [hi[0], hi[1], lo[2]], [lo[0], hi[1], lo[2]],
                  [lo[0], lo[1], hi[2]], [hi[0], lo[1], hi[2]], [hi[0], hi[1], hi[2]], [lo[0], hi[1], hi[2]]])
    quads = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (1, 2, 6, 5), (3, 0, 4, 7)]   # -z +z -y +y +x -x
    return np.array([t for a, b, c_, d in quads for t in ((v[a], v[b], v[c_]), (v[a], v[c_], v[d]))])


def cylinder(centre, axis, length: float, radius: float, sides: int = 24) -> np.ndarray:
    """A closed round cylinder of the given length about the unit vector `axis` through `centre` (a motor)."""
    centre, axis = np.asarray(centre, float), np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    if length <= 0 or radius <= 0:
        raise ValueError("a cylinder needs a positive length and radius")
    return tube(centre - 0.5 * length * axis, centre + 0.5 * length * axis, radius, sides)


def disc(centre, axis, radius: float, thickness: float, sides: int = 48) -> np.ndarray:
    """A thin closed disc (a rotor disc of the demo view): a cylinder of small thickness about `axis`."""
    return cylinder(centre, axis, thickness, radius, sides)
