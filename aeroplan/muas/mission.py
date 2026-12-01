"""Missions as ADH requirements (user decision 2026-10-08: "standardise missions inside the ADH").

ADH has no mission class. A mission is an ADH `Requirement` with category "mission". The typed profile sits under the
requirement's `muas.mission` key. The item set is the one the Aerolink mission compiler used (site-relative offsets).

Positions: `ahead_m` along the take-off heading of the site, `right_m` to its right, `alt_agl_m` above ground.
The site itself (GPS point, heading) is operational data and stays in the Aerolink config.

Schema 0.6.2 adds the VTOL items `vtol_takeoff`, `transition`, `vtol_land` and `loiter_time`. Each item names its MAVLink
command (MAVLink common.xml). A mission starts with `takeoff` or `vtol_takeoff`. It ends with `land` or `vtol_land`.
"""
from __future__ import annotations

from typing import Annotated, Dict, List, Literal, Optional, Union

from pydantic import Field, model_validator

from .base import MuasModel


class _Item(MuasModel):
    label: Optional[str] = None


class Takeoff(_Item):
    type: Literal["takeoff"]
    pitch_rad: float = Field(description="Take-off pitch, rad (ArduPilot NAV_TAKEOFF param 1 is in deg: convert at the "
                             "file edge)")
    alt_agl_m: float = Field(gt=0)


class Speed(_Item):
    type: Literal["speed"]
    airspeed_ms: float = Field(gt=0)


class Waypoint(_Item):
    type: Literal["waypoint"]
    ahead_m: float
    right_m: float
    alt_agl_m: float


class Jump(_Item):
    type: Literal["jump"]
    to: str
    repeat: int = Field(ge=1)


class LoiterTurns(_Item):
    type: Literal["loiter_turns"]
    turns: float = Field(gt=0)
    radius_m: float = Field(gt=0)
    ahead_m: float
    right_m: float
    alt_agl_m: float


class LoiterToAlt(_Item):
    type: Literal["loiter_to_alt"]
    radius_m: float = Field(gt=0)
    ahead_m: float
    right_m: float
    alt_agl_m: float


class Land(_Item):
    type: Literal["land"]
    ahead_m: float
    right_m: float


class VtolTakeoff(_Item):
    """MAV_CMD_NAV_VTOL_TAKEOFF (84): a vertical climb at the home position to `alt_agl_m`."""
    type: Literal["vtol_takeoff"]
    alt_agl_m: float = Field(gt=0)


class Transition(_Item):
    """MAV_CMD_DO_VTOL_TRANSITION (3000). `fixed_wing` is param 1 = 4 (MAV_VTOL_STATE_FW). `multicopter` is param 1 = 3
    (MAV_VTOL_STATE_MC)."""
    type: Literal["transition"]
    to: Literal["fixed_wing", "multicopter"]


class VtolLand(_Item):
    """MAV_CMD_NAV_VTOL_LAND (85): a vertical landing at the position."""
    type: Literal["vtol_land"]
    ahead_m: float
    right_m: float


class LoiterTime(_Item):
    """MAV_CMD_NAV_LOITER_TIME (19): hold the position for `time_s`. A multicopter hovers. A plane circles."""
    type: Literal["loiter_time"]
    time_s: float = Field(gt=0)
    ahead_m: float
    right_m: float
    alt_agl_m: float


MissionItem = Annotated[Union[Takeoff, Speed, Waypoint, Jump, LoiterTurns, LoiterToAlt, Land, VtolTakeoff, Transition,
                              VtolLand, LoiterTime], Field(discriminator="type")]


class Mission(MuasModel):
    name: str = Field(pattern=r"^[a-z0-9_]+$")
    site: Optional[str] = Field(None, description="Site name in the Aerolink config. None: chosen at run time")
    params: Dict[str, float] = Field(default_factory=dict, description="ArduPilot parameters the mission needs")
    items: List[MissionItem] = Field(min_length=2)
    notes: List[str] = Field(default_factory=list)

    @model_validator(mode="after")
    def _check(self):
        if self.items[0].type not in ("takeoff", "vtol_takeoff"):
            raise ValueError("a mission starts with takeoff or vtol_takeoff")
        if self.items[-1].type not in ("land", "vtol_land"):
            raise ValueError("a mission ends with land or vtol_land (an RTL ending circles for ever)")
        labels = [i.label for i in self.items if i.label]
        if len(labels) != len(set(labels)):
            raise ValueError("item labels must be unique")
        for i, item in enumerate(self.items):
            if item.type == "jump":
                if item.to not in labels:
                    raise ValueError(f"jump target {item.to!r} is not a label")
                target = next(k for k, x in enumerate(self.items) if x.label == item.to)
                if target >= i:
                    raise ValueError("a jump must go back to an earlier item")
        return self

    def route(self) -> List[tuple]:
        """The points (ahead_m, right_m, alt_agl_m) that the aircraft flies, in order. A jump repeats the items from its
        target. A takeoff is at the home position (0, 0). A land item has the height 0. The result is the polyline of the
        waypoints (the loiter and turn circles are not in it)."""
        out: List[tuple] = []
        left = {i: it.repeat for i, it in enumerate(self.items) if it.type == "jump"}
        labels = {it.label: k for k, it in enumerate(self.items) if it.label}
        i = 0
        while i < len(self.items):
            it = self.items[i]
            if it.type == "jump" and left[i] > 0:
                left[i] -= 1
                i = labels[it.to]
                continue
            if it.type in ("takeoff", "vtol_takeoff"):
                out.append((0.0, 0.0, it.alt_agl_m))
            elif it.type in ("land", "vtol_land"):
                out.append((it.ahead_m, it.right_m, 0.0))
            elif hasattr(it, "ahead_m"):
                out.append((it.ahead_m, it.right_m, it.alt_agl_m))
            i += 1
        return out


def mission_requirement(m: Mission, priority: str = "medium", status: str = "draft") -> dict:
    """The ADH `Requirement` that carries one mission. Validated against the upstream class."""
    from aircraft_data_hierarchy.requirements import Requirement

    req = {
        "name": f"mission:{m.name}",
        "description": f"Mission profile {m.name}",
        "category": "mission",
        "priority": priority,
        "verification_method": "SITL run, then flight test",
        "status": status,
        "acceptance_criteria": "The aircraft flies every item and lands. The flight ends disarmed.",
        "muas": {"mission": m.model_dump(mode="json", exclude_none=True)},
    }
    Requirement.model_validate(req)
    return req
