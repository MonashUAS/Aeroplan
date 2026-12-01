import pytest
from pydantic import ValidationError

from aeroplan.muas.mission import Mission, mission_requirement
from aeroplan import MUAS_SCHEMA_VERSION, adh_doc


def _m(**kw):
    d = dict(name="circuit_x", params={"WP_RADIUS": 35}, items=[
        {"type": "takeoff", "pitch_rad": 0.21, "alt_agl_m": 50},
        {"type": "waypoint", "label": "a", "ahead_m": 300, "right_m": 0, "alt_agl_m": 80},
        {"type": "waypoint", "ahead_m": 0, "right_m": 250, "alt_agl_m": 80},
        {"type": "jump", "to": "a", "repeat": 1},
        {"type": "land", "ahead_m": -60, "right_m": 0}])
    d.update(kw)
    return Mission(**d)


def test_mission_ok_and_is_an_adh_requirement():
    req = mission_requirement(_m())
    assert req["category"] == "mission" and req["muas"]["mission"]["items"][-1]["type"] == "land"
    doc = adh_doc.new_document("T", "synthetic")
    air = adh_doc.node(doc, "1.2", create=True)
    air.update({"requirements": [req], "muas": {"ext_version": MUAS_SCHEMA_VERSION, "instance": "x"}})
    adh_doc.validate_document(doc)


def test_mission_must_end_with_land():
    with pytest.raises(ValidationError, match="ends with land"):
        _m(items=[{"type": "takeoff", "pitch_rad": 0.21, "alt_agl_m": 50},
                  {"type": "waypoint", "ahead_m": 1, "right_m": 0, "alt_agl_m": 50}])


def test_jump_needs_an_earlier_label():
    with pytest.raises(ValidationError, match="jump target"):
        _m(items=[{"type": "takeoff", "pitch_rad": 0.21, "alt_agl_m": 50},
                  {"type": "jump", "to": "nowhere", "repeat": 1},
                  {"type": "land", "ahead_m": 0, "right_m": 0}])


def test_unknown_item_type_rejected():
    with pytest.raises(ValidationError):
        _m(items=[{"type": "takeoff", "pitch_rad": 0.21, "alt_agl_m": 50}, {"type": "rtl"},
                  {"type": "land", "ahead_m": 0, "right_m": 0}])


def _vtol(**kw):
    d = dict(name="vtol_x", items=[
        {"type": "vtol_takeoff", "alt_agl_m": 30},
        {"type": "transition", "to": "fixed_wing"},
        {"type": "waypoint", "label": "a", "ahead_m": 300, "right_m": 0, "alt_agl_m": 80},
        {"type": "jump", "to": "a", "repeat": 2},
        {"type": "transition", "to": "multicopter"},
        {"type": "loiter_time", "time_s": 60, "ahead_m": 0, "right_m": 0, "alt_agl_m": 30},
        {"type": "vtol_land", "ahead_m": 0, "right_m": 0}])
    d.update(kw)
    return Mission(**d)


def test_vtol_mission_is_an_adh_requirement():
    req = mission_requirement(_vtol())
    assert req["muas"]["mission"]["items"][0]["type"] == "vtol_takeoff"
    doc = adh_doc.new_document("T", "synthetic")
    air = adh_doc.node(doc, "1.2", create=True)
    air.update({"requirements": [req], "muas": {"ext_version": MUAS_SCHEMA_VERSION, "instance": "x"}})
    adh_doc.validate_document(doc)


def test_vtol_items_are_checked():
    land = {"type": "vtol_land", "ahead_m": 0, "right_m": 0}
    with pytest.raises(ValidationError):
        _vtol(items=[{"type": "vtol_takeoff", "alt_agl_m": 0}, land])
    with pytest.raises(ValidationError):
        _vtol(items=[{"type": "vtol_takeoff", "alt_agl_m": 30}, {"type": "transition", "to": "hover"}, land])
    with pytest.raises(ValidationError):
        _vtol(items=[{"type": "vtol_takeoff", "alt_agl_m": 30},
                     {"type": "loiter_time", "time_s": 0, "ahead_m": 0, "right_m": 0, "alt_agl_m": 30}, land])
    with pytest.raises(ValidationError, match="starts with"):
        _vtol(items=[{"type": "transition", "to": "fixed_wing"}, land])


def test_route_repeats_the_jump():
    r = _vtol().route()
    assert [p[0] for p in r].count(300.0) == 3 and r[0] == (0.0, 0.0, 30) and r[-1] == (0.0, 0.0, 0.0)
