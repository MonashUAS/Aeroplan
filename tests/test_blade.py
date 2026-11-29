"""The rotor mesh (aeroplan.aerosandbox.blade) and the part generator `blade` (aeroplan.parts).

The mesh tests make a synthetic design with `Propeller.default` (constant chord and twist, no aircraft data). They skip when
OpenCascade or Proptimiser is not on this machine. The placement tests use a synthetic STL."""
import collections
import importlib.util
import math

import numpy as np
import pytest

from aeroplan import adh_doc, assets
from aeroplan.muas.aircraft import VisualPart
from aeroplan.parts import part_meshes, place_blade
from aeroplan.visual import read_stl, write_stl

from test_multirotor import make_quad

needs_ocp = pytest.mark.skipif(importlib.util.find_spec("OCP") is None or importlib.util.find_spec("proptimiser") is None,
                               reason="needs OpenCascade and Proptimiser (the prop extra)")
SCALE, BLADES = 1.2, 2


@pytest.fixture(scope="module")
def home(tmp_path_factory):
    """A folder with a synthetic design file and state file (constant chord 0.03 m, constant twist 15 deg)."""
    from proptimiser import init
    folder = tmp_path_factory.mktemp("proptimiser")
    import contextlib
    import io
    with contextlib.redirect_stdout(io.StringIO()):
        init.Propeller.default(c=0.03, beta_deg=15.0).save(folder / "synth")
    return folder


@pytest.fixture(scope="module")
def mesh(home):
    from aeroplan.aerosandbox import blade
    return blade.rotor_mesh(home, "synth", SCALE, BLADES)


def _edges_and_parts(tri):
    """(count of each edge, number of connected parts) of triangles, with vertices welded at 0.1 micrometre."""
    key = np.round(tri.reshape(-1, 3) * 1e7).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_inverse=True)
    idx = idx.reshape(-1, 3)
    edges, parent = collections.Counter(), list(range(int(idx.max()) + 1))

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x
    for a, b, c in idx:
        for u, v in ((a, b), (b, c), (c, a)):
            edges[(min(u, v), max(u, v))] += 1
        parent[find(a)] = find(b)
        parent[find(b)] = find(c)
    return edges, len({find(a) for a in idx[:, 0]})


@needs_ocp
def test_the_rotor_mesh_is_small_closed_and_has_one_part_for_each_blade_and_the_hub(mesh):
    assert 0 < len(mesh.tri) < 3000
    edges, parts = _edges_and_parts(mesh.tri)
    assert set(edges.values()) == {2}                       # every edge is shared by two triangles: the mesh is closed
    assert parts == BLADES + 1                              # the blades and the hub do not share vertices
    assert mesh.design_spin in ("cw", "ccw") and mesh.n_blades == BLADES


@needs_ocp
def test_the_tip_radius_is_the_scale_times_the_tip_radius_of_the_design(mesh, home):
    from proptimiser import geometry, init
    surface = geometry.from_propeller(init.Propeller.load(home / "synth"))
    r_tip = float(np.max(surface.origin[:, 1]))
    assert mesh.tri[..., 1].max() == pytest.approx(SCALE * r_tip, rel=0.01)
    assert np.hypot(mesh.tri[..., 0], mesh.tri[..., 1]).max() == pytest.approx(mesh.tip_radius_m)


def _tri():
    """One synthetic triangle in the CAD frame of a rotor (metres)."""
    return np.array([[[0.1, 0.0, 0.0], [0.3, 0.05, 0.01], [0.2, 0.2, 0.0]]])


def test_the_mirror_for_the_opposite_spin_is_the_mirror_image_with_the_vertex_order_flipped():
    cw = place_blade(_tri(), [0, 0, 0], [0, 0, 1], "cw")
    ccw = place_blade(_tri(), [0, 0, 0], [0, 0, 1], "ccw")
    assert np.allclose(cw, _tri())
    assert np.allclose(ccw * np.array([-1.0, 1.0, 1.0]), cw[:, ::-1, :])
    normal = lambda t: np.cross(t[0, 1] - t[0, 0], t[0, 2] - t[0, 0])
    assert normal(cw)[2] > 0 and normal(ccw)[2] > 0         # both face +z: the mirror keeps the normal outward
    with pytest.raises(ValueError, match="cw or ccw"):
        place_blade(_tri(), [0, 0, 0], [0, 0, 1], "left")


def test_the_placement_turns_z_onto_the_thrust_axis_and_moves_the_hub():
    hub = np.array([1.0, -2.0, 0.5])
    up = place_blade(_tri(), hub, [0, 0, -1], "cw")           # thrust up is -z in FRD: a turn by pi about x
    assert np.allclose(up[0, 0] - hub, [0.1, 0.0, 0.0])
    assert np.allclose(up[0, 1] - hub, [0.3, -0.05, -0.01])
    cant = np.array([math.sin(0.05), 0.0, -math.cos(0.05)])
    tilted = place_blade(_tri(), hub, cant, "cw")
    assert np.allclose(np.linalg.norm(tilted - hub, axis=2), np.linalg.norm(_tri(), axis=2))    # a rigid turn
    z = np.array([[[0.0, 0.0, 1.0], [0.0, 0.0, 2.0], [0.0, 0.0, 3.0]]])
    assert np.allclose(place_blade(z, [0, 0, 0], cant, "cw")[0, 0], cant)             # CAD +z lands on the axis


def _doc_with_blade(tmp_path, spin):
    acft, _ = make_quad(tmp_path, sheet=False, propulsion=False, results=False)
    stl = tmp_path / "work" / "rotor.stl"
    stl.parent.mkdir(parents=True, exist_ok=True)
    stl.write_bytes(write_stl(_tri(), "synthetic"))
    aid = assets.register_file(acft.doc, stl, tmp_path, tool="test", role="rotor mesh", name="visual.test_rotor")
    item = adh_doc.find(acft.doc, "prop_lift_1")
    item["muas"]["visual"] = [{"part": "rotor_1", "generator": "blade", "material": "rotor",
                               "mesh": {"tool": "test", "asset": aid, "role": "rotor mesh"},
                               "shape": {"centre": [1.0, 2.0, 3.0], "axis": [0.0, 0.0, -1.0], "spin": spin},
                               "source": "synthetic", "placeholder": True}]
    return acft.doc, stl


@pytest.mark.parametrize("generated_only", [True, False])
def test_the_blade_part_reads_the_stl_and_places_it(tmp_path, generated_only):
    doc, _ = _doc_with_blade(tmp_path, "ccw")
    p = part_meshes(doc, tmp_path, generated_only=generated_only).parts["rotor_1"]
    want = place_blade(read_stl(write_stl(_tri(), "x"), "x"), [1.0, 2.0, 3.0], [0, 0, -1], "ccw")
    assert np.allclose(p.tri, want, atol=1e-6) and p.alpha is None and p.material == "rotor"


def test_the_blade_part_is_a_disc_when_the_mesh_file_is_missing(tmp_path):
    doc, stl = _doc_with_blade(tmp_path, "cw")
    stl.unlink()
    ps = part_meshes(doc, tmp_path, generated_only=True)
    assert ps.parts["rotor_1"].placeholder and len(ps.parts["rotor_1"].tri) > 12
    assert any("not on this machine" in n for n in ps.notes)


def test_the_blade_visual_part_is_checked():
    ok = {"part": "r", "generator": "blade", "source": "t",
          "mesh": {"tool": "t", "asset": "asset:sha256:" + "0" * 64, "role": "m"},
          "shape": {"centre": [0, 0, 0], "axis": [0, 0, 1], "spin": "cw"}}
    VisualPart.model_validate(ok)
    with pytest.raises(ValueError, match="needs a `mesh`"):
        VisualPart.model_validate({k: v for k, v in ok.items() if k != "mesh"})
    with pytest.raises(ValueError, match="cw or ccw"):
        VisualPart.model_validate({**ok, "shape": {**ok["shape"], "spin": "left"}})
