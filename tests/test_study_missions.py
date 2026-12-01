"""The three Rosella missions in the committed tree (aircraft/rosella): shape, speeds, the 400 m limit and the path length.

The test types no aircraft number: it reads the model file `aeroplan/aerosandbox/settings/rosella.json` and the committed tree.
"""
import json
import math

import pytest

from aeroplan import REPO_ROOT as ROOT
from aeroplan import adh_doc, source_tree
from aeroplan.aerosandbox.spoke import SETTINGS
from aeroplan.aerosandbox.study_missions import (AIRSPEED_MIN_OVER_VS, ASSIST_BELOW_MIN_MS, DEMO_LIMIT_M, SHORT_HOVER_S,
                                                  rosella_missions)
from aeroplan.muas.mission import Mission

MODEL = json.loads((SETTINGS / "rosella.json").read_text(encoding="utf-8"))
MP = {k: v["value"] for k, v in MODEL["components"]["mission"]["params"].items()}
NAMES = MODEL["result"]["names"]


def _missions():
    doc = source_tree.read(source_tree.aircraft_dir("rosella", ROOT)).doc
    reqs = adh_doc.node(doc, "1.2").get("requirements") or []
    return {r["muas"]["mission"]["name"]: Mission(**r["muas"]["mission"]) for r in reqs if r.get("category") == "mission"}


def _length(route):
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(route, route[1:]))


def test_all_missions_are_in_the_tree_and_parse():
    ms = _missions()
    assert set(ms) == {"rosella_study", "rosella_demo", "rosella_short"}
    for m in ms.values():
        assert m.site == "pdarcs"
        assert m.items[0].type == "vtol_takeoff" and m.items[-1].type == "vtol_land"
        types = [i.type for i in m.items]
        assert [i.to for i in m.items if i.type == "transition"] == ["fixed_wing", "multicopter"]
        assert types.index("loiter_time") > max(k for k, i in enumerate(m.items) if i.type == "transition")
        hover_time = SHORT_HOVER_S if m.name == "rosella_short" else MP["deployment_hover_s"]
        assert m.items[types.index("loiter_time")].time_s == hover_time
        assert m.items[0].alt_agl_m == MP["vtol_climb_m"]


def test_tree_missions_equal_the_generator():
    ms = _missions()
    for gen in rosella_missions(MP, NAMES):
        assert ms[gen.name] == gen


def test_the_demo_stays_inside_the_limit():
    demo = _missions()["rosella_demo"]
    assert max(math.hypot(a, b) for a, b, _ in demo.route()) < DEMO_LIMIT_M
    for it in demo.items:
        if it.type == "loiter_to_alt":                      # the circle, not only its centre
            assert math.hypot(it.ahead_m, it.right_m) + it.radius_m < DEMO_LIMIT_M
    assert sum(1 for i in demo.items if i.type == "jump") == 0          # one lap


def test_the_study_flies_every_lap_and_matches_the_sizing_path():
    study = _missions()["rosella_study"]
    jump = next(i for i in study.items if i.type == "jump")
    assert jump.repeat == MP["lap_count"] - 1
    r_sizing = MODEL["components"]["cruise_aero"]["params"]["map_turn_radius_m"]["value"]
    survey = MP["survey_lines"] * MP["survey_line_length_m"] + (MP["survey_lines"] - 1) * math.pi * r_sizing
    descent = NAMES["V_lap"] * (MP["climb_height_m"] - MP["vtol_climb_m"]) / MP["back_sink_m_s"]
    sizing = MP["transit_m"] + MP["lap_length_m"] * MP["lap_count"] + MP["rtl_m"] + survey + descent
    assert abs(_length(study.route()) / sizing - 1.0) < 0.05


def test_speeds_and_params():
    for m in _missions().values():
        speeds = [i.airspeed_ms for i in m.items if i.type == "speed"]
        assert speeds[0] == round(NAMES["V_lap"], 3)
        if m.name == "rosella_short":
            assert speeds == [round(NAMES["V_lap"], 3)]
        else:
            assert round(NAMES["V_map"], 3) in speeds
        p = m.params
        assert p["AIRSPEED_CRUISE"] == round(NAMES["V_lap"], 3)
        assert p["AIRSPEED_MIN"] == pytest.approx(AIRSPEED_MIN_OVER_VS * NAMES["Vs"], abs=1e-3)
        assert p["Q_ASSIST_SPEED"] == pytest.approx(p["AIRSPEED_MIN"] - ASSIST_BELOW_MIN_MS)
        assert p["Q_WP_SPD_UP"] == MP["vtol_climb_rate_m_s"] and p["Q_WP_SPD_DN"] == MP["vtol_descent_rate_m_s"]
        assert p["Q_TRANSITION_MS"] == 1000.0 * MP["transition_s"]
        assert p["AIRSPEED_MIN"] > NAMES["Vs"]


def test_a_climb_that_does_not_fit_stops():
    with pytest.raises(ValueError, match="does not fit"):
        rosella_missions({**MP, "transit_m": 100.0}, NAMES)
