"""Rotor mesh: the Proptimiser blade solid and hub, as triangles in metres (the visual part `blade` of a rotor).

    rotor_mesh(home, design, scale, n_blades)   -> RotorMesh (triangles of the whole rotor in the CAD frame)

The CAD frame is the one of Proptimiser `export_propeller_step`: the origin is on the spin axis, +Y runs along the first blade
and +Z is the thrust axis and the spin axis. The blade solid and the hub solid come from `proptimiser.geometry`
(`blade_solid_named`, `default_hub`, `hub_solid`). The OpenCascade join of the blades fails in some cases, so this module
does not use `rotor_solid`. It tessellates the blade once and the hub once, then it copies the blade triangles about +Z for
each blade. No boolean operation runs.

The mesh has the spin "cw" of `muas.propeller.spin`: the angular velocity points along +Z (right-hand rule), so the blade
moves toward -X at +Y. A design with the opposite sense is mirrored in x when the mesh is made. The sense of the design
itself is in `RotorMesh.design_spin`. The generator `blade` of aeroplan.parts mirrors the mesh again for a ccw rotor.

OpenCascade (OCP) and proptimiser are imported inside the functions only, so the rest of AeroPlan runs without them.
OCP comes with the `prop` extra of pyproject.toml (the `cad` extra of Proptimiser).
"""
from __future__ import annotations

import math
import shutil
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Tuple

import numpy as np

#: Largest distance in mm from a surface point to its triangle (tessellation).
LINEAR_DEFLECTION_MM = 1.0
#: Largest angle in rad between the normals of two neighbour triangles (tessellation).
ANGULAR_DEFLECTION_RAD = 0.5
#: The blade solid of a view mesh has fewer sections than the Creo solid. The Proptimiser default of 41 sections with 100 points on
#: each side gives about 10000 triangles for one blade, whatever the deflection, because the B-spline surface has a span
#: for each section. These two values, with the deflections above, keep a 2-blade rotor and its hub under MAX_TRIANGLES
#: and still show the chord, the twist and the airfoil of the blade (checked on MAD_FLUXER_22x6_6_jung and Currawong_V1).
SECTIONS = 10
POINTS_PER_SIDE = 30
#: The tip rule of the view mesh: the blade ends at the last design station (chord fraction 0). Design decision (2026-11-30):
#: the Proptimiser default (geometry.TIP_MIN_CHORD_FRACTION, 0.25) ends a Creo or mould solid where the chord falls to 25 % of the
#: largest aero chord. That cut gave Currawong_V1 a tip diameter of 0.4885 m, but the BEMT, the package and the user give
#: 0.508 m. A view mesh shows the aero blade, so it keeps the full radius. The Fluxer blade does not change (its chord stays
#: above 25 %). The tip section of Currawong_V1 has a chord of 4.3 mm, which meshes with no fault.
TIP_CHORD_FRACTION = 0.0
#: The triangle limit of one rotor mesh (a view mesh, not a CAD part).
MAX_TRIANGLES = 3000
MM = 1.0e-3


@dataclass(frozen=True)
class RotorMesh:
    """tri: triangles (T, 3, 3) in m, CAD frame, spin cw. design_spin: the sense of the design before the mirror.
    hub_mm: (radius, z_low, z_high) of the hub in mm at scale 1. tip_radius_m: the largest radius of the blade triangles.
    linear_mm and angular_rad: the deflections that made the mesh. n_blades and scale: the inputs."""

    tri: np.ndarray
    design_spin: str
    hub_mm: Tuple[float, float, float]
    tip_radius_m: float
    linear_mm: float
    angular_rad: float
    n_blades: int
    scale: float


def _triangles(shape, linear_mm: float, angular_rad: float) -> np.ndarray:
    """The triangles (T, 3, 3) of an OpenCascade shape, in the units of the shape. Each face gives its triangles in the order
    that points the normal out of the solid: a reversed face flips the order."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRepTools import BRepTools
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    BRepTools.Clean_s(shape)                         # a finer mesh that exists already would stay
    BRepMesh_IncrementalMesh(shape, float(linear_mm), False, float(angular_rad), True)
    out = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is not None:
            transform = location.Transformation()
            points = []
            for i in range(1, mesh.NbNodes() + 1):
                p = mesh.Node(i).Transformed(transform)
                points.append((p.X(), p.Y(), p.Z()))
            points = np.asarray(points)
            flip = face.Orientation() == TopAbs_REVERSED
            for i in range(1, mesh.NbTriangles() + 1):
                a, b, c = mesh.Triangle(i).Get()
                idx = (a - 1, c - 1, b - 1) if flip else (a - 1, b - 1, c - 1)
                out.append(points[list(idx)])
        explorer.Next()
    return np.asarray(out, float).reshape(-1, 3, 3)


def design_spin(surface) -> str:
    """The spin of a blade design (`muas.propeller.spin`): "cw" when the leading edge points to -X at +Y (the blade then moves
    toward -X when it turns about +Z). The test uses the mid-span section: the leading edge point against the trailing edge point."""
    pts = surface.section_points()
    k = pts.shape[0] // 2
    lead = int(np.argmin(surface.coords[k, :, 0]))
    trail = 0.5 * (pts[k, 0, 0] + pts[k, -1, 0])
    return "cw" if pts[k, lead, 0] < trail else "ccw"


def _rotated_z(tri: np.ndarray, angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    r = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return tri @ r.T


def rotor_mesh(home, design: str, scale: float, n_blades: int, linear_mm: float = LINEAR_DEFLECTION_MM,
               angular_rad: float = ANGULAR_DEFLECTION_RAD) -> RotorMesh:
    """The rotor mesh of a Proptimiser design: the blade (copied n_blades times about +Z) and the hub.

    home: the Proptimiser home folder (designs/<design>.yaml and propellers/<design>.state.json, as
    component.proptimiser_home gives it), or a folder with both files. scale: the geometric scale of the design
    (Proptimiser `scale`). The result is in metres at that scale. Raises RuntimeError when OpenCascade is not installed
    or the solid is not valid."""
    try:
        import OCP  # noqa: F401
        from proptimiser import geometry, init
    except ImportError as err:
        raise RuntimeError(f"the rotor mesh needs OpenCascade and Proptimiser: pip install -e '.[prop]' ({err})") from err
    home = Path(home)
    files = {".yaml": home / "designs" / f"{design}.yaml", ".state.json": home / "propellers" / f"{design}.state.json"}
    if not all(f.is_file() for f in files.values()):
        files = {ext: home / f"{design}{ext}" for ext in files}
    with tempfile.TemporaryDirectory() as tmp:       # Proptimiser reads a design from one folder: <folder>/<name>.yaml
        for ext, f in files.items():
            shutil.copyfile(f, Path(tmp) / f"{design}{ext}")
        prop = init.Propeller.load(Path(tmp) / design)
    stations = np.unique(np.concatenate([r for _, r in geometry.standard_stations(prop, fraction=TIP_CHORD_FRACTION).zones]))
    stations = stations[np.unique(np.round(np.linspace(0, len(stations) - 1, SECTIONS)).astype(int))]
    surface = geometry.from_propeller(prop, stations=stations, n_points_per_side=POINTS_PER_SIDE)
    solid, _ = geometry.blade_solid_named(surface)
    hub = tuple(float(v) for v in geometry.default_hub(prop, surface, n_blades))
    blade = _triangles(solid, linear_mm, angular_rad)
    hub_tri = _triangles(geometry.hub_solid(*hub), linear_mm, angular_rad)
    spin = design_spin(surface)
    blades = np.concatenate([_rotated_z(blade, 2.0 * math.pi * k / n_blades) for k in range(n_blades)])
    tri = np.concatenate([blades, hub_tri]) * scale * MM
    if spin == "ccw":                                # the stored mesh has the spin cw
        tri = tri * np.array([-1.0, 1.0, 1.0])[None, None, :]
        tri = tri[:, ::-1, :]
    radius = np.hypot(blade[..., 0], blade[..., 1]).max() * scale * MM
    return RotorMesh(tri=np.ascontiguousarray(tri), design_spin=spin, hub_mm=hub, tip_radius_m=float(radius),
                     linear_mm=float(linear_mm), angular_rad=float(angular_rad), n_blades=int(n_blades), scale=float(scale))
