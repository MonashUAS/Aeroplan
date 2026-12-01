"""The design settings of one aircraft: `aeroplan/design/settings/<aircraft>.yaml` (parts, mass groups, changes).

    cfg = load("currawong")          # the committed file of the aircraft
    cfg = from_dict(data)            # a dict (a test, a script)

The file holds the tool settings of the parameters (which ADH item is the wing, which point masses move with a part) and
the design that a member saved: `changes` (parameter id -> value) and `conditions` (flight conditions in SI units, with
the flight path angle as `gamma_rad`). `save` writes the file again with new changes and keeps the other keys.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml

from aeroplan import REPO_ROOT
from aeroplan.conditions import FlightCondition, check_conditions

SETTINGS_DIR = REPO_ROOT / "aeroplan" / "design" / "settings"
PARTS = ("wing", "htail", "fin", "fuselage", "tail_boom", "propeller")
MASS_GROUPS = ("wing", "htail", "fin", "tail_boom", "nose")
KEYS = ("parts", "masses", "movable_masses", "mass_follows_area", "bounds", "changes", "conditions", "closure")


class DesignError(ValueError):
    """The design settings or a design parameter is wrong."""


@dataclass
class Settings:
    """`parts`: role -> muas.instance. `masses`: group -> point mass tag prefixes. `closure`: the parameter that holds the
    static margin, and the target (see the Aerolink design session)."""
    parts: Dict[str, str]
    masses: Dict[str, List[str]] = field(default_factory=dict)
    movable_masses: List[str] = field(default_factory=list)
    mass_follows_area: bool = True
    bounds: Dict[str, Tuple[float, float]] = field(default_factory=dict)
    changes: Dict[str, float] = field(default_factory=dict)
    conditions: List[FlightCondition] = field(default_factory=list)
    closure: Dict[str, Any] = field(default_factory=dict)

    def moves_masses(self, pid: str) -> bool:
        """True when a change of the parameter moves or scales a point mass."""
        part = pid.split(".", 1)[0]
        if pid == "tail.arm":
            return any(self.masses.get(g) for g in ("htail", "fin", "tail_boom"))
        if pid == "fuselage.nose_length":
            return bool(self.masses.get("nose"))
        return bool(self.masses.get(part))


def from_dict(data: Dict[str, Any], where: str = "design settings") -> Settings:
    extra = sorted(set(data) - set(KEYS))
    if extra:
        raise DesignError(f"{where}: unknown key {extra} (known: {list(KEYS)})")
    parts = data.get("parts") or {}
    bad = sorted(set(parts) - set(PARTS))
    if bad or "wing" not in parts:
        raise DesignError(f"{where}: parts needs `wing`, and its keys are from {list(PARTS)} (unknown: {bad})")
    masses = data.get("masses") or {}
    bad = sorted(set(masses) - set(MASS_GROUPS))
    if bad:
        raise DesignError(f"{where}: unknown mass group {bad} (known: {list(MASS_GROUPS)})")
    bounds = {}
    for k, v in (data.get("bounds") or {}).items():
        if len(v) != 2 or not v[0] < v[1]:
            raise DesignError(f"{where}: bounds.{k} must be [low, high]")
        bounds[k] = (float(v[0]), float(v[1]))
    try:
        conditions = [FlightCondition.from_dict(c) for c in data.get("conditions") or []]
        if conditions:
            check_conditions(conditions)
    except (TypeError, ValueError) as e:
        raise DesignError(f"{where}: {e}") from e
    return Settings(dict(parts), {k: list(v) for k, v in masses.items()}, list(data.get("movable_masses") or []),
                    bool(data.get("mass_follows_area", True)), bounds,
                    {k: float(v) for k, v in (data.get("changes") or {}).items()}, conditions, dict(data.get("closure") or {}))


def path_of(aircraft: str, folder: Path = SETTINGS_DIR) -> Path:
    return folder / f"{aircraft}.yaml"


def load(aircraft: str, folder: Path = SETTINGS_DIR) -> Settings:
    f = path_of(aircraft, folder)
    if not f.is_file():
        raise DesignError(f"{aircraft} has no design settings: write {f.name} in aeroplan/design/settings/")
    return from_dict(yaml.safe_load(f.read_text(encoding="utf-8")) or {}, f.name)


def save(aircraft: str, changes: Dict[str, float], conditions: Optional[List[FlightCondition]] = None,
         closure: Optional[Dict[str, Any]] = None, header: str = "", folder: Path = SETTINGS_DIR) -> Path:
    """Write the changes (and the conditions and the closure) into the settings file of the aircraft. The comment block at
    the top of the file is replaced by `header`. Every other key stays."""
    f = path_of(aircraft, folder)
    if not f.is_file():
        raise DesignError(f"{aircraft} has no design settings: write {f.name} in aeroplan/design/settings/")
    data = yaml.safe_load(f.read_text(encoding="utf-8")) or {}
    data["changes"] = {k: float(v) for k, v in changes.items()}
    if conditions is not None:
        data["conditions"] = [c.to_dict() for c in check_conditions(conditions)] if conditions else []
    if closure is not None:
        data["closure"] = dict(closure)
    from_dict(data, f.name)                                      # never write a file that does not load
    comment = "".join(f"# {line}".rstrip() + "\n" for line in header.splitlines())
    body = yaml.safe_dump(data, sort_keys=False, allow_unicode=True, default_flow_style=None, width=120)
    f.write_text(comment + body, encoding="utf-8", newline="\n")
    return f
