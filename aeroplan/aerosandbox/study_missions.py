"""The Rosella missions: the study mission, the demo mission and the short SITL test mission, as `muas.mission` profiles (schema 0.6.2).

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

#: Back transition (user decision 2026-11-30, from the SITL flight rosella_20261130_155728). ArduPlane 4.7.0 does the back transition
#: at the DO_VTOL_TRANSITION item and then brakes with the VTOL position controller. The first flight started it at 51 m (30 m
#: asked, the descent leg was too short), at 18.7 m/s, and the aircraft ballooned and overshot the loiter point by 133 m.
#: So the return has three parts: a descent leg to the VTOL height, a level leg (BACK_LEVEL_S) so that TECS settles on that
#: height, and the transition point at BACK_STOP_MARGIN times the stopping distance V^2 / (2 Q_TRANS_DECEL) before the loiter point.
#: Q_TRANS_DECEL default 2.0 m/s^2 (ArduPlane/quadplane.cpp, Plane-4.7.0). The factor 1.5 is the one that quadplane.cpp
#: `transition_threshold_m` uses for the approach decision.
#: The twin sinks at 1.17 m/s at idle throttle and 20 m/s (SITL flight rosella_20261130_221802, 116 to 136 s, 86.3 to 62.9 m).
#: The model file uses a 1.0 m/s descent rate, with margin: the aircraft cannot sink faster without gaining speed (TECS holds
#: the speed).
Q_TRANS_DECEL_MSS = 2.0
BACK_STOP_MARGIN = 1.5
BACK_LEVEL_S = 10.0
#: The short SITL mission (rosella_short): the same take-off, climb, speeds, heights and back transition as the study, with one
#: leg out and one back and a short hover. About 3.5 min of simulation, so that a test of the back transition costs minutes.
SHORT_OUT_M = 350.0
SHORT_HOVER_S = 10.0
#: The short mission cruises this far above the VTOL height, so that the descent run is half of the study descent run.
SHORT_CRUISE_ABOVE_M = 30.0

SOURCES = ("Plane-4.7.0 sources: ArduPlane/Parameters.cpp (AIRSPEED_MIN), ArduPlane/quadplane.cpp (Q_ASSIST_SPEED, "
           "Q_TRANSITION_MS), libraries/AC_WPNav/AC_WPNav.cpp (Q_WP_SPD_UP, Q_WP_SPD_DN, m/s)")

PARAMS = ("climb_height_m", "climb_rate_m_s", "transit_m", "lap_length_m", "lap_count", "rtl_m", "survey_lines",
          "survey_line_length_m", "survey_turn_bank_deg", "deployment_hover_s", "vtol_climb_m", "vtol_climb_rate_m_s",
          "vtol_descent_rate_m_s", "transition_s", "back_sink_m_s")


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


def _params(p: Dict[str, float], v_lap: float, v_map: float, vs: float) -> Dict[str, float]:
    """The ArduPlane params of a mission (the same for every Rosella mission)."""
    return {"AIRSPEED_CRUISE": round(v_lap, 3), "AIRSPEED_MIN": round(AIRSPEED_MIN_OVER_VS * vs, 3),
            "Q_ASSIST_SPEED": round(AIRSPEED_MIN_OVER_VS * vs - ASSIST_BELOW_MIN_MS, 3),
            "Q_WP_SPD_UP": p["vtol_climb_rate_m_s"], "Q_WP_SPD_DN": p["vtol_descent_rate_m_s"],
            "WP_LOITER_RAD": _r(turn_radius_m(v_map, p["survey_turn_bank_deg"])), "Q_TRANSITION_MS": 1000.0 * p["transition_s"]}


def back_transition_x(v_lap: float) -> float:
    """Distance before the loiter point (home) where the back transition starts: BACK_STOP_MARGIN V^2 / (2 Q_TRANS_DECEL)."""
    return BACK_STOP_MARGIN * v_lap ** 2 / (2.0 * Q_TRANS_DECEL_MSS)


def _return(it: _Items, x0: float, y0: float, p: Dict[str, float], v_lap: float, *, alt: float | None = None,
            loiter_descent: bool = False) -> None:
    """The return from the point (x0, y0) at the height `alt` (default the cruise height): a descent leg, a level leg, then the
    transition point. The descent has the sink `back_sink_m_s` from the model file. It starts on the x axis, at `descent_start`,
    when the direct leg from (x0, y0) is too short. The level leg is BACK_LEVEL_S long. `loiter_descent`: the descent is a loiter
    circle (loiter_to_alt) at the end of the descent leg, as the demo climb, because the demo has no room for the descent run."""
    alt = p["climb_height_m"] if alt is None else alt
    vtol_alt = p["vtol_climb_m"]
    x_mc = back_transition_x(v_lap)
    x_d = x_mc + v_lap * BACK_LEVEL_S
    if loiter_descent:
        it.add("loiter_to_alt", radius_m=turn_radius_m(v_lap, p["survey_turn_bank_deg"]), ahead_m=x_d, right_m=0.0, alt_agl_m=vtol_alt)
    else:
        sink = p["back_sink_m_s"]
        run = v_lap * (alt - vtol_alt) / sink                        # ground run of the descent: V t, t = dh / sink
        if math.hypot(x0 - x_d, y0) < run:
            it.wp(x_d + run, 0.0, alt, "descent_start")
        it.wp(x_d, 0.0, vtol_alt, "descent_end")
    it.wp(x_mc, 0.0, vtol_alt, "return_end")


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
    _return(it, x_e, y_e, p, v_lap, loiter_descent=climb_loiter)
    it.add("transition", to="multicopter")
    it.add("loiter_time", time_s=p["deployment_hover_s"], ahead_m=0.0, right_m=0.0, alt_agl_m=vtol_alt)
    it.add("vtol_land", ahead_m=0.0, right_m=0.0)
    return Mission(name=name, site="pdarcs", params=_params(p, v_lap, v_map, vs), items=it.items, notes=notes)


def _short(p: Dict[str, float], v_lap: float, v_map: float, vs: float, notes: List[str]) -> Mission:
    """The short SITL mission: take-off, transition, climb, one leg out, a half circle, the return and back transition, the
    hover (SHORT_HOVER_S) and the VTOL landing. The same params as the study mission."""
    vtol_alt = p["vtol_climb_m"]
    alt = vtol_alt + SHORT_CRUISE_ABOVE_M
    width = 2.0 * turn_radius_m(v_lap, p["survey_turn_bank_deg"])
    climb_run = v_lap * (alt - vtol_alt) / p["climb_rate_m_s"]
    x_far = climb_run + SHORT_OUT_M
    it = _Items()
    it.add("vtol_takeoff", alt_agl_m=vtol_alt)
    it.add("transition", to="fixed_wing")
    it.add("speed", airspeed_ms=round(v_lap, 3))
    it.wp(climb_run, 0.0, alt, "climb_end")
    it.wp(x_far, 0.0, alt)
    it.wp(x_far, width, alt)
    _return(it, x_far, width, p, v_lap, alt=alt)
    it.add("transition", to="multicopter")
    it.add("loiter_time", time_s=SHORT_HOVER_S, ahead_m=0.0, right_m=0.0, alt_agl_m=vtol_alt)
    it.add("vtol_land", ahead_m=0.0, right_m=0.0)
    return Mission(name="rosella_short", site="pdarcs", params=_params(p, v_lap, v_map, vs), items=it.items,
                   notes=notes + [f"Short SITL test: one leg of {SHORT_OUT_M:g} m after the climb, one half circle, the study return and "
                                  f"back transition, a hover of {SHORT_HOVER_S:g} s (study {p['deployment_hover_s']:g} s). "
                                  "About 3.5 min of simulation. Not a sizing mission."])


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
        f"The back transition ends over home. Its start is {back_transition_x(v_lap):.0f} m before home at "
        f"{p['vtol_climb_m']:g} m: {BACK_STOP_MARGIN:g} V_lap^2 / (2 Q_TRANS_DECEL), Q_TRANS_DECEL {Q_TRANS_DECEL_MSS:g} m/s^2 "
        f"(ArduPlane default). The descent leg ends {BACK_LEVEL_S:g} s ({v_lap * BACK_LEVEL_S:.0f} m) before it, so the aircraft "
        "is level at the VTOL height when the transition starts. The descent sinks at "
        f"{p['back_sink_m_s']:g} m/s (idle glide of the twin), so it takes "
        f"{v_lap * (p['climb_height_m'] - p['vtol_climb_m']) / p['back_sink_m_s']:.0f} m.",
        "Survey: the lines run along the take-off heading from the end of the laps, to the right. Each turn has three waypoints "
        "on its half circle. The place of the survey is a stand-in: no site survey area exists yet.",
    ]


def rosella_missions(params: Dict[str, float], names: Dict[str, float]) -> List[Mission]:
    """[rosella_study, rosella_demo, rosella_short] from the model file mission params and the sizing result names (V_lap, V_map, Vs)."""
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
    short = _short(p, v_lap, v_map, vs, base)
    return [study, demo, short]
