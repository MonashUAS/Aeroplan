"""The two Rosella missions: the study mission and the demo mission, as `muas.mission` profiles (schema 0.6.2).

The study mission flies the legs of the sizing (aeroplan.aerosandbox.mission): the VTOL take-off, the transition, the climb, the
transit, the laps, the survey, the return, the back transition, the deployment hover and the VTOL landing. The demo mission
has the same segment order and the same speeds and heights. It has one lap and a smaller survey, so that every point is
inside DEMO_LIMIT_M of home. Positions are relative to the site (`ahead_m` along the take-off heading, `right_m` to the right).

Every number comes from the model file (`components.mission.params`), from the sizing result (V_lap, V_map, Vs) or from an
ArduPilot source named at the number. A layout choice has a name and a reason in this file.
"""
from __future__ import annotations

import math
from typing import Any, Dict, List

from aeroplan.constants import G0
from aeroplan.muas.mission import Mission

#: The demo stays inside this distance of home (user decision 2026-11-30, plan "rosella_demo ... inside 400 m").
DEMO_LIMIT_M = 400.0
#: Demo layout (a choice, not a sizing number): the lap straight, the survey lines and the length of each survey line.
#: Three lines of 120 m with the turns of the study fit inside DEMO_LIMIT_M (checked by tests/test_study_missions.py).
DEMO_LAP_STRAIGHT_M = 200.0
DEMO_SURVEY_LINES = 3
DEMO_SURVEY_LINE_M = 120.0
#: Points on each 180 degree survey turn. The sizing counts a half circle of length pi R. Three points on the arc give a
#: polyline of 3.06 R (2.6 % short), which keeps the flown length near the sizing.
ARC_ANGLES_DEG = (45.0, 90.0, 135.0)

#: ArduPlane 4.7.0 `AIRSPEED_MIN` description (ArduPlane/Parameters.cpp): "Should be set to 20% higher than level flight stall speed."
AIRSPEED_MIN_OVER_VS = 1.2
#: ArduPlane 4.7.0 `Q_ASSIST_SPEED` description (ArduPlane/quadplane.cpp): "set to 3 m/s below the minimum airspeed you will fly at"
#: (a vehicle with an airspeed sensor).
ASSIST_BELOW_MIN_MS = 3.0

SOURCES = ("Plane-4.7.0 sources: ArduPlane/Parameters.cpp (AIRSPEED_MIN), ArduPlane/quadplane.cpp (Q_ASSIST_SPEED, "
           "Q_TRANSITION_MS), libraries/AC_WPNav/AC_WPNav.cpp (Q_WP_SPD_UP, Q_WP_SPD_DN, m/s)")

PARAMS = ("climb_height_m", "climb_rate_m_s", "transit_m", "lap_length_m", "lap_count", "rtl_m", "survey_lines",
          "survey_line_length_m", "survey_turn_bank_deg", "deployment_hover_s", "vtol_climb_m", "vtol_climb_rate_m_s",
          "vtol_descent_rate_m_s", "transition_s")


def turn_radius_m(speed_ms: float, bank_deg: float) -> float:
    """The radius of a level turn: V^2 / (g tan(bank))."""
    return speed_ms ** 2 / (G0 * math.tan(math.radians(bank_deg)))


def _r(x: float) -> float:
    return round(float(x), 2)


class _Items:
    """A growing list of mission items with the shorthand of this module."""

    def __init__(self):
        self.items: List[Dict[str, Any]] = []

    def add(self, type_: str, **kw: Any) -> None:
        self.items.append({"type": type_, **{k: (_r(v) if isinstance(v, float) and k != "airspeed_ms" else v)
                                             for k, v in kw.items()}})

    def wp(self, ahead: float, right: float, alt: float, label: str = "") -> None:
        self.add("waypoint", ahead_m=ahead, right_m=right, alt_agl_m=alt, **({"label": label} if label else {}))


def _survey(it: _Items, x0: float, lines: int, line_m: float, radius_m: float, alt: float) -> tuple:
    """The survey from (x0, 0): lines along the heading, spaced 2 R to the right, a half circle of ARC_ANGLES_DEG points at each
    end. The first line starts at the last point of the caller. Returns the last point (ahead, right)."""
    spacing = 2.0 * radius_m
    y = 0.0
    x = x0
    for k in range(1, lines + 1):
        odd = k % 2 == 1                                            # an odd line flies ahead, an even line flies back
        x = x0 + line_m if odd else x0                              # the end of line k
        it.wp(x, y, alt)
        if k == lines:
            break
        d = 1.0 if odd else -1.0                                    # the turn bulges beyond the end of the line
        for a in ARC_ANGLES_DEG:
            th = math.radians(a)
            it.wp(x + d * radius_m * math.sin(th), y + radius_m * (1.0 - math.cos(th)), alt)
        y += spacing
        it.wp(x, y, alt)                                            # the start of line k + 1
    return x, y


def _mission(name: str, p: Dict[str, float], v_lap: float, v_map: float, vs: float, *, lap_straight: float,
             laps: int, lines: int, line_m: float, climb_loiter: bool, notes: List[str]) -> Mission:
    """One mission. `climb_loiter`: climb in a loiter circle over the transit start (the demo) in place of a straight climb."""
    alt, vtol_alt = p["climb_height_m"], p["vtol_climb_m"]
    r_lap, r_map = turn_radius_m(v_lap, p["survey_turn_bank_deg"]), turn_radius_m(v_map, p["survey_turn_bank_deg"])
    width = 2.0 * r_lap
    it = _Items()
    it.add("vtol_takeoff", alt_agl_m=vtol_alt)
    it.add("transition", to="fixed_wing")
    it.add("speed", airspeed_ms=round(v_lap, 3))
    if climb_loiter:
        a0 = 2.0 * r_lap
        it.add("loiter_to_alt", radius_m=r_lap, ahead_m=a0, right_m=0.0, alt_agl_m=alt)
    else:
        a0 = p["transit_m"]
        climb_run = v_lap * (alt - vtol_alt) / p["climb_rate_m_s"]      # ground run of the climb: V t, t = dh / climb rate
        if climb_run > a0:
            raise ValueError(f"the climb needs {climb_run:.0f} m and the transit is {a0:.0f} m: the climb does not fit")
        it.wp(climb_run, 0.0, alt, "climb_end")
    it.wp(a0, 0.0, alt, "lap_start")
    it.wp(a0 + lap_straight, 0.0, alt)
    it.wp(a0 + lap_straight, width, alt)
    it.wp(a0, width, alt)
    if laps > 1:
        it.add("jump", to="lap_start", repeat=laps - 1)
    it.wp(a0, 0.0, alt)                                         # the last leg of the last lap, and the first point of the survey
    it.add("speed", airspeed_ms=round(v_map, 3))
    x_e, y_e = _survey(it, a0, lines, line_m, r_map, alt)
    it.add("speed", airspeed_ms=round(v_lap, 3))
    x_mc = v_lap * p["transition_s"] / 2.0                      # the back transition runs 15 s at a mean speed of V_lap / 2
    it.wp(x_mc, 0.0, vtol_alt, "return_end")
    it.add("transition", to="multicopter")
    it.add("loiter_time", time_s=p["deployment_hover_s"], ahead_m=0.0, right_m=0.0, alt_agl_m=vtol_alt)
    it.add("vtol_land", ahead_m=0.0, right_m=0.0)
    params = {"AIRSPEED_CRUISE": round(v_lap, 3), "AIRSPEED_MIN": round(AIRSPEED_MIN_OVER_VS * vs, 3),
              "Q_ASSIST_SPEED": round(AIRSPEED_MIN_OVER_VS * vs - ASSIST_BELOW_MIN_MS, 3),
              "Q_WP_SPD_UP": p["vtol_climb_rate_m_s"], "Q_WP_SPD_DN": p["vtol_descent_rate_m_s"],
              "WP_LOITER_RAD": _r(r_map), "Q_TRANSITION_MS": 1000.0 * p["transition_s"]}
    return Mission(name=name, site="pdarcs", params=params, items=it.items, notes=notes)


def study_notes(p: Dict[str, float], v_lap: float, v_map: float, vs: float) -> List[str]:
    """The notes that both missions carry: the source of each number and the stand-ins."""
    r_lap, r_map = turn_radius_m(v_lap, p["survey_turn_bank_deg"]), turn_radius_m(v_map, p["survey_turn_bank_deg"])
    return [
        "Placeholder mission: the speeds Vs, V_lap and V_map are results of the H4_12S sizing (an estimate, not a flight test).",
        f"Heights, rates, distances and times: settings/rosella.json components.mission.params. Speeds: V_lap {v_lap:.3f}, "
        f"V_map {v_map:.3f}, Vs {vs:.3f} m/s (sizing result names).",
        f"Turn radius V^2 / (g tan {p['survey_turn_bank_deg']:g} deg): {r_lap:.1f} m at V_lap (laps), {r_map:.1f} m at V_map "
        f"(survey, line spacing {2 * r_map:.1f} m). The sizing model uses the stand-in 40 m (cruise_aero.map_turn_radius_m): its "
        "survey path is shorter. The lap bank angle is the survey bank angle (the sizing has none for the laps).",
        "AIRSPEED_MIN is 1.2 Vs: ArduPlane 4.7.0 AIRSPEED_MIN says 'Should be set to 20% higher than level flight stall speed'. "
        "Q_ASSIST_SPEED is AIRSPEED_MIN less 3 m/s: ArduPlane 4.7.0 Q_ASSIST_SPEED says 'set to 3 m/s below the minimum airspeed "
        "you will fly at'.",
        "Q_WP_SPD_UP and Q_WP_SPD_DN are in m/s in Plane-4.7.0 (the old names Q_WP_SPEED_UP and Q_WP_SPEED_DN were in cm/s). "
        "Q_TRANSITION_MS is the time after the minimum airspeed is reached: the sizing transition_s (the whole transition) is a "
        "stand-in for it. WP_LOITER_RAD is the survey turn radius.",
        f"The back transition ends over home. Its start is {v_lap * p['transition_s'] / 2:.0f} m before home at "
        f"{p['vtol_climb_m']:g} m: V_lap times transition_s over 2 (a constant deceleration, a stand-in).",
        "Survey: the lines run along the take-off heading from the end of the laps, to the right. Each turn has three waypoints "
        "on its half circle. The place of the survey is a stand-in: no site survey area exists yet.",
    ]


def rosella_missions(params: Dict[str, float], names: Dict[str, float]) -> List[Mission]:
    """[rosella_study, rosella_demo] from the model file mission params and the sizing result names (V_lap, V_map, Vs)."""
    p = {k: float(params[k]) for k in PARAMS}
    v_lap, v_map, vs = float(names["V_lap"]), float(names["V_map"]), float(names["Vs"])
    base = study_notes(p, v_lap, v_map, vs)
    r_lap = turn_radius_m(v_lap, p["survey_turn_bank_deg"])
    study_straight = p["lap_length_m"] / 2.0 - 2.0 * r_lap
    study = _mission("rosella_study", p, v_lap, v_map, vs, lap_straight=study_straight, laps=int(p["lap_count"]),
                     lines=int(p["survey_lines"]),
                     line_m=p["survey_line_length_m"], climb_loiter=False,
                     notes=base + [f"Laps: {int(p['lap_count'])} racetracks of {p['lap_length_m']:g} m along the heading: two straights "
                                   f"of {study_straight:.1f} m and two legs of {2 * r_lap:.1f} m (corner waypoints, the polyline "
                                   "length is the lap length). The fixed-wing climb is inside the transit leg."])
    demo = _mission("rosella_demo", p, v_lap, v_map, vs, lap_straight=DEMO_LAP_STRAIGHT_M, laps=1, lines=DEMO_SURVEY_LINES,
                    line_m=DEMO_SURVEY_LINE_M, climb_loiter=True,
                    notes=base + [f"Demo: every point is inside {DEMO_LIMIT_M:g} m of home. The same speeds, heights and "
                                  f"turn radii as the study. One lap with a {DEMO_LAP_STRAIGHT_M:g} m straight (study "
                                  f"{study_straight:.0f} m). {DEMO_SURVEY_LINES} survey lines of {DEMO_SURVEY_LINE_M:g} m (study "
                                  f"{int(p['survey_lines'])} lines of {p['survey_line_length_m']:g} m). The transit is gone: the "
                                  "climb is a loiter circle (loiter_to_alt) at the start of the lap, because the climb run "
                                  f"{v_lap * (p['climb_height_m'] - p['vtol_climb_m']) / p['climb_rate_m_s']:.0f} m does not fit. "
                                  "The layout numbers are choices for the limit, not sizing numbers."])
    return [study, demo]
