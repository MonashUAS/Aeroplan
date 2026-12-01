"""Ground contacts from the parts (aeroplan/ground.py) in the committed trees.

Each derived contact is a vertex of a generated part mesh. The CG stays inside the support polygon of the wheels (BOGEY) or,
when the aircraft has no wheel, of the skids and feet. The test types no aircraft number.
"""
import copy

import numpy as np
import pytest

from aeroplan import REPO_ROOT as ROOT
from aeroplan import adh_doc, ground, source_tree
from aeroplan.parts import part_meshes

AIRCRAFT = ("currawong", "rosella", "redback")
ON_SURFACE_M = 0.005


def _doc(name):
    return source_tree.read(source_tree.aircraft_dir(name, ROOT)).doc


def _contacts(doc):
    return adh_doc.node(doc, "1.2.2")["muas"]["ground_contacts"]


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _inside(point, polygon):
    """True when `point` is inside the convex hull of `polygon` (2D)."""
    pts = sorted({tuple(p) for p in polygon})
    hull = []
    for seq in (pts, pts[::-1]):
        half = []
        for p in seq:
            while len(half) >= 2 and _cross(half[-2], half[-1], p) <= 0:
                half.pop()
            half.append(p)
        hull += half[:-1]
    return all(_cross(hull[i], hull[(i + 1) % len(hull)], point) >= 0 for i in range(len(hull)))


@pytest.mark.parametrize("name", AIRCRAFT)
def test_each_derived_contact_is_on_a_part(name):
    doc = _doc(name)
    meshes = [p.tri.reshape(-1, 3) for p in part_meshes(doc, ROOT, generated_only=True).parts.values()]
    derived = [c for c in _contacts(doc) if c["source"].startswith(ground.DERIVED)]
    assert derived and all(c["type"] == "STRUCTURE" and c["placeholder"] for c in derived)
    for c in derived:
        xyz = np.array(c["position"]["xyz"])
        if c["source"].find("propeller disc") >= 0 and _on_disc_rim(doc, c, xyz):
            continue                                        # the bottom of the disc: a stopped blade can point there
        assert min(float(np.linalg.norm(m - xyz, axis=1).min()) for m in meshes) < ON_SURFACE_M, c["name"]


def _on_disc_rim(doc, c, xyz):
    """True when `xyz` is on the rim of the disc of the propeller that the contact names (within ON_SURFACE_M)."""
    inst = c["name"][: -len("_LOW")].lower()
    prop = adh_doc.find(doc, inst)["muas"]["propeller"]
    hub = np.array(prop["hub"]["xyz"], float)
    axis = prop["thrust_axis"]
    a = np.array(axis["xyz"] if isinstance(axis, dict) else axis, float)
    a = a / np.linalg.norm(a)
    d = xyz - hub
    return abs(d @ a) < ON_SURFACE_M and abs(np.linalg.norm(d) - 0.5 * prop["diameter"]["value"]) < ON_SURFACE_M


def test_the_currawong_nose_gear_is_shorter_than_the_main_gear():
    cs = {c["name"]: c for c in _contacts(_doc("currawong"))}
    assert cs["NOSE"]["type"] == "BOGEY"
    assert cs["NOSE"]["position"]["xyz"][2] == pytest.approx(cs["LEFT_MAIN"]["position"]["xyz"][2] - 0.05, abs=1e-6)
    parts = part_meshes(_doc("currawong"), ROOT, generated_only=True).parts
    assert {"nose_strut", "nose_wheel"} <= set(parts)
    wheel = parts["nose_wheel"].tri.reshape(-1, 3)
    assert wheel[:, 2].max() == pytest.approx(cs["NOSE"]["position"]["xyz"][2], abs=0.002)   # the wheel touches the contact


@pytest.mark.parametrize("name", AIRCRAFT)
def test_the_cg_is_inside_the_support_polygon(name):
    doc = _doc(name)
    cs = _contacts(doc)
    support = [c for c in cs if c["type"] == "BOGEY"] or [c for c in cs if "SKID" in c["name"] or c["name"].startswith("FOOT")]
    assert len(support) >= 3
    cg = adh_doc.node(doc, "1.2")["muas"]["mass_properties"]["cg"]["xyz"]
    assert _inside(tuple(cg[:2]), [tuple(c["position"]["xyz"][:2]) for c in support])


def test_wheels_stay_and_the_update_is_stable():
    doc = _doc("currawong")
    before = [c for c in _contacts(doc) if c["type"] == "BOGEY"]
    assert {c["name"] for c in before} == {"NOSE", "LEFT_MAIN", "RIGHT_MAIN"}
    again = copy.deepcopy(doc)
    ground.update_contacts(again, ROOT)
    assert _contacts(again) == _contacts(doc)
    assert [c for c in _contacts(again) if c["type"] == "BOGEY"] == before


def test_every_rotor_and_the_main_extremes_have_a_contact():
    names = {c["name"] for c in _contacts(_doc("rosella"))}
    assert {"PROP_CRUISE_LOW", "NOSE_TIP", "LEFT_TIP", "RIGHT_TIP", "TAIL_LOW"} <= names
    assert {f"PROP_LIFT_{k}_LOW" for k in range(1, 5)} <= names
    assert {"TAIL_SKID", "LEFT_SKID", "RIGHT_SKID"} <= names          # no gear part: the estimates stay


def test_no_contact_means_no_derived_contacts():
    doc = {"wbs_no": "1.0", "name": "t"}
    assert ground.contacts_from_parts(doc, part_meshes(doc, ROOT, generated_only=True)) == []
