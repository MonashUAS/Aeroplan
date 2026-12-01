"""Flight conditions of a fixed-wing aircraft: one steady state each, with an objective weight (SI units, radians).

    c = FlightCondition("cruise", speed_m_s=15.0)
    c = FlightCondition("turn", speed_m_s=15.0, load_factor=1.3, weight=0.2)

The design tools evaluate every condition on one aircraft. The multi-point optimiser minimises the weighted sum of the
condition powers. The pattern follows the condition table of Proptimiser (one row for each condition, one weight each).
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, fields
from typing import Any, Dict, Iterable, List


@dataclass(frozen=True)
class FlightCondition:
    """
    name         unique in a list of conditions
    speed_m_s    true airspeed
    altitude_m   ISA altitude
    load_factor  lift over weight in a level turn (1: wings level). The pitch rate is g (n - 1/n) / V
    gamma_rad    flight path angle, positive up
    weight       objective weight of the condition (0 or more)
    """
    name: str
    speed_m_s: float
    altitude_m: float = 0.0
    load_factor: float = 1.0
    gamma_rad: float = 0.0
    weight: float = 1.0

    def __post_init__(self):
        if not str(self.name).strip():
            raise ValueError("a flight condition needs a name")
        for k in ("speed_m_s", "altitude_m", "load_factor", "gamma_rad", "weight"):
            v = getattr(self, k)
            if not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(v):
                raise ValueError(f"condition {self.name}: {k} must be a finite number, not {v!r}")
        if self.speed_m_s <= 0:
            raise ValueError(f"condition {self.name}: the speed must be above 0")
        if self.load_factor < 1.0:
            raise ValueError(f"condition {self.name}: the load factor of a level turn is 1 or more")
        if abs(self.gamma_rad) >= math.pi / 2:
            raise ValueError(f"condition {self.name}: the flight path angle must be inside +-pi/2 rad")
        if self.weight < 0:
            raise ValueError(f"condition {self.name}: the weight must be 0 or more")

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "FlightCondition":
        known = {f.name for f in fields(cls)}
        extra = sorted(set(d) - known)
        if extra:
            raise ValueError(f"condition {d.get('name')}: unknown key {extra} (known: {sorted(known)})")
        return cls(**d)


def check_conditions(conditions: Iterable[FlightCondition]) -> List[FlightCondition]:
    """The list form of the conditions. Raises ValueError for an empty list or a repeated name."""
    out = list(conditions)
    if not out:
        raise ValueError("give one flight condition or more")
    names = [c.name for c in out]
    repeated = sorted({n for n in names if names.count(n) > 1})
    if repeated:
        raise ValueError(f"repeated condition name: {repeated}")
    return out
