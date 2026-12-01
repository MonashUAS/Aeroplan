"""MUAS extension types of the aircraft ADH document.

ADH has no slot for these items, so they sit under the `muas` key of a node (rule D03). Each type says where it
comes from: the spoke that writes it, and the source file it points to (`SourceRef`, an asset of the register).
A spoke writes them. Nobody types them in.
"""
from __future__ import annotations

from datetime import date
from typing import Any, Dict, List, Literal, Optional

from pydantic import Field, model_validator

from .base import MuasModel
from .reference import Position
from .units import Quantity

ASSET_ID = r"^asset:sha256:[0-9a-f]{64}$"


class SourceRef(MuasModel):
    """A pointer to a raw file that a spoke read: an asset of the register (1.10.2). The file stays linked."""

    tool: str = Field(min_length=1, description="The spoke that read the file, for example flow5")
    asset: str = Field(pattern=ASSET_ID)
    role: str = Field(min_length=1, description="What the file gave, for example 'T7 stability point'")
    note: Optional[str] = None


class LiftingSurfaceExt(MuasModel):
    """The tool facts of a lifting surface that ADH has no field for. The shape is the ADH `geometry.lifting_surface`
    of the same item, and only there (ADR 0027).

    The tool sections (flow5 convention: right half, root first, x aft, y right, z up) are a local frame. `position`,
    `rx` and `ry` put that frame into the design frame: Rx (about -x), then Ry (nose up), then the flip to FRD, then
    `position`. geometry.planform_of gives the sections back from the ADH splines and this frame."""

    surface_name: str = Field(min_length=1, description="Name of the surface in its tool, for example 'Main Wing'")
    kind: Literal["MAINWING", "SECONDWING", "ELEVATOR", "FIN", "OTHERWING"]
    position: Position = Field(description="Origin of the section frame (the root leading edge before twist), design frame")
    rx: float = Field(0.0, description="Rotation of the section frame about -x, rad (-pi/2 stands a fin up)")
    ry: float = Field(0.0, description="Rotation of the section frame about +y, nose up positive, rad")
    symmetric: bool = True
    two_sided: bool = True
    foils: List[str] = Field(min_length=2, description="The foil name of each ADH airfoil section, root first")
    structural_mass: Optional[Quantity] = Field(None, description="Mass of the surface structure, when the tool gives it")
    source: str = Field(min_length=1)
    placeholder: bool = False


class PointMass(MuasModel):
    """A concentrated mass of the mass model (for example a battery or a motor)."""

    tag: str = Field(min_length=1)
    mass: Quantity
    position: Position
    source: str = Field(min_length=1)
    placeholder: bool = False


class Transform(MuasModel):
    """Puts a CAD part into the design frame: each design axis is a signed CAD axis, then a shift in metres."""

    axes: List[Literal["x", "-x", "y", "-y", "z", "-z"]] = Field(min_length=3, max_length=3)
    origin_m: List[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0], min_length=3, max_length=3)


class VisualPart(MuasModel):
    """The 3D shape of a part for a simulator view. The mesh is a raw file. The `.muas` holds its pointer and pose."""

    part: str = Field(min_length=1, description="Part name, for example 'aileron_l'")
    mesh: Optional[SourceRef] = Field(None, description="The CAD mesh, when the part comes from CAD")
    generator: Optional[Literal["planform", "tube", "box", "cylinder", "disc", "body", "blade"]] = Field(
        None, description="How a tool makes the mesh when no CAD mesh exists. planform, tube (boom), body: from the ADH "
        "items (body: the lofted ADH `geometry.body` of the same item). box, tube, cylinder, disc with `shape`: demo shapes from numbers (no CAD). "
        "blade: a rotor mesh (a Proptimiser blade and hub, STL file asset in `mesh`, made with spin cw) placed with `shape`")
    units: str = Field("m", description="Units of the CAD mesh")
    transform: Optional[Transform] = None
    hinge: Optional[List[List[float]]] = Field(None, description="Two points of the hinge axis, design frame, m")
    tube: Optional[Dict[str, Any]] = Field(
        None, description="For generator tube (boom): radius_m and to_instance (the item whose root quarter chord ends it)")
    shape: Optional[Dict[str, Any]] = Field(
        None, description="The numbers of a demo shape, design frame, metres. box: centre [x, y, z], size [lx, ly, lz]. "
        "tube: p0, p1, radius_m. cylinder: centre, axis (unit vector), length_m, radius_m. disc: centre, axis, "
        "radius_m, thickness_m, alpha (0 to 1: the view draws it semi-transparent). "
        "blade: centre (the hub), axis (unit thrust axis), spin (cw or ccw, as muas.propeller.spin)")
    material: Optional[str] = None
    source: str = Field(min_length=1)
    placeholder: bool = False

    @model_validator(mode="after")
    def _one_shape(self):
        if self.generator == "blade":
            if self.mesh is None:
                raise ValueError(f"visual part {self.part}: the blade generator needs a `mesh` (the rotor STL asset)")
        elif (self.mesh is None) == (self.generator is None):
            raise ValueError(f"visual part {self.part}: give a CAD mesh or a generator, not both and not neither")
        if self.hinge is not None and (len(self.hinge) != 2 or any(len(p) != 3 for p in self.hinge)):
            raise ValueError(f"visual part {self.part}: hinge must be two points of three numbers")
        need = {"box": {"centre", "size"}, "tube": {"p0", "p1", "radius_m"},
                "cylinder": {"centre", "axis", "length_m", "radius_m"},
                "disc": {"centre", "axis", "radius_m", "thickness_m"},
                "blade": {"centre", "axis", "spin"}}
        if self.shape is not None:
            if self.generator not in need:
                raise ValueError(f"visual part {self.part}: `shape` needs the generator box, tube, cylinder, disc or blade")
            keys = set(self.shape) - ({"alpha"} if self.generator == "disc" else set())
            if keys != need[self.generator]:
                raise ValueError(f"visual part {self.part}: the {self.generator} shape needs exactly "
                                 f"{sorted(need[self.generator])}")
            for k in ("centre", "size", "axis", "p0", "p1"):
                if k in self.shape and (not isinstance(self.shape[k], list) or len(self.shape[k]) != 3):
                    raise ValueError(f"visual part {self.part}: shape.{k} must be three numbers")
            if self.generator == "blade" and self.shape["spin"] not in ("cw", "ccw"):
                raise ValueError(f"visual part {self.part}: shape.spin must be cw or ccw")
        elif self.generator in need and not (self.generator == "tube" and self.tube is not None):
            raise ValueError(f"visual part {self.part}: the {self.generator} generator needs `shape`")
        return self


class BodyFit(MuasModel):
    """How the ADH `geometry.body` of the item was cut from the skin (aeroplan.skin_body), and how well it fits."""

    method: str = Field(min_length=1, description="The slicer and its version")
    frames: int = Field(ge=5)
    points: int = Field(ge=5, description="Points of each right-half frame, top to bottom")
    cut: Optional[Dict[str, Any]] = Field(None, description="The wing panel that the skin holds and the body leaves out: "
                                          "x_m [x0, x1] and y_max_m (m)")
    min_height: Optional[Quantity] = Field(None, description="The body ends where the skin section is this tall. The thin "
                                           "tail end of the skin (a sheet) is left out")
    rms_gap: Quantity = Field(description="RMS gap from the skin vertices (the wing panel left out) to the body")
    largest_gap: Quantity
    body_volume: Quantity
    skin_volume: Quantity = Field(description="Includes the wing panel when the skin holds one")


class Skin(MuasModel):
    """The outer skin of a part from CAD (for example a Creo shrinkwrap). It is a reference shape for the datum checks
    and the tool views, and the source of the ADH body when `body_fit` is present. The file stays on the user's machine."""

    mesh: SourceRef
    format: Literal["step_faceted", "stl"] = Field(description="step_faceted: a STEP file of flat faces, with its own "
                                                   "length unit. stl: an STL file in `units`")
    units: str = Field("m", description="Units of an STL file. A STEP file gives its own unit")
    transform: Transform
    source: str = Field(min_length=1)
    body_fit: Optional[BodyFit] = None


class TubeMaterial(MuasModel):
    """The material of a tube: the numbers that the beam formulas of the sizing read. ADH has no material model, so it sits here
    (ADR 0024). `youngs_modulus` is the bending (tension) modulus, `youngs_modulus_compression` the modulus for local buckling."""

    name: str = Field(min_length=1)
    youngs_modulus: Quantity = Field(description="Bending modulus (tension)")
    youngs_modulus_compression: Optional[Quantity] = None
    density: Quantity
    tensile_strength: Optional[Quantity] = None
    compressive_strength: Optional[Quantity] = None
    source: str = Field(min_length=1)
    placeholder: bool = False

    @model_validator(mode="after")
    def _dimensions(self):
        for f in ("youngs_modulus", "youngs_modulus_compression", "tensile_strength", "compressive_strength"):
            q = getattr(self, f)
            if q is not None:
                q.require("pressure", f)
        self.density.require("density", "density")
        return self


class Tube(MuasModel):
    """A round tube between two items (for example the tail boom). The ADH `geometry.body` of the same item holds the
    shape. This record gives the inputs of that shape, its source and its placeholder flag."""

    radius: Quantity = Field(description="Outer radius")
    from_instance: Optional[str] = Field(None, min_length=1, description="The tube starts at the aft end of the body of "
                                         "this item")
    to_instance: Optional[str] = Field(None, min_length=1, description="The tube ends at the root quarter chord of the "
                                       "planform of this item")
    inner_radius: Optional[Quantity] = Field(None, description="Bore radius of a hollow tube (the wall is radius less "
                                             "inner_radius)")
    material: Optional[str] = Field(None, min_length=1, description="For example a roll-wrapped carbon tube")
    material_data: Optional[TubeMaterial] = Field(None, description="The numbers of the material (modulus, density, strength)")
    p0: Optional[List[float]] = Field(None, min_length=3, max_length=3, description="First end point, design frame, m. "
                                      "Used when the tube has no from_instance and to_instance (a lift boom)")
    p1: Optional[List[float]] = Field(None, min_length=3, max_length=3, description="Second end point, design frame, m")
    source: str = Field(min_length=1)
    placeholder: bool = False

    @model_validator(mode="after")
    def _ends(self):
        self.radius.require("length", "radius")
        by_item = self.from_instance is not None and self.to_instance is not None
        by_point = self.p0 is not None and self.p1 is not None
        if by_item == by_point or (self.from_instance is None) != (self.to_instance is None) or (self.p0 is None) != (self.p1 is None):
            raise ValueError("a tube has either from_instance and to_instance, or p0 and p1")
        if self.inner_radius is not None:
            self.inner_radius.require("length", "inner_radius")
            if not 0.0 < self.inner_radius.value < self.radius.value:
                raise ValueError("inner_radius must be above 0 and below radius")
        return self


class Table(MuasModel):
    """Columns of a lookup table. Every column has the same length. `units` maps each column to its units."""

    columns: Dict[str, List[float]]
    units: Dict[str, str]

    @model_validator(mode="after")
    def _shape(self):
        n = {len(v) for v in self.columns.values()}
        if len(n) != 1 or n == {0}:
            raise ValueError("every table column must have the same, non-zero length")
        if set(self.units) != set(self.columns):
            raise ValueError("units must name every column")
        return self


class PropulsionTables(MuasModel):
    """The tables of a propulsion system: a dataset of form `tables`, role propulsion."""

    prop_ctcp: Table = Field(description="Columns J, CT, CP")
    throttle_map: Table = Field(description="Columns esc_command_norm, power_fraction")

    @model_validator(mode="after")
    def _columns(self):
        if set(self.prop_ctcp.columns) != {"J", "CT", "CP"}:
            raise ValueError("prop_ctcp needs the columns J, CT and CP")
        if set(self.throttle_map.columns) != {"esc_command_norm", "power_fraction"}:
            raise ValueError("throttle_map needs the columns esc_command_norm and power_fraction")
        return self


class MotorData(MuasModel):
    """The motor of a propulsion system (contract B /motor). kappa, r_tot and q0 are the constants of the chain that
    made the contract file: d*V_bus = omega/(kappa*Kv) + r_tot*I, I = i0 + (Q + q0)*Kv."""

    model: Optional[str] = None
    kv: Quantity = Field(description="Speed constant, given as rpm/V")
    r: Quantity = Field(description="Winding resistance (maker value)")
    i0: Quantity = Field(description="No-load current")
    kappa: Optional[float] = Field(None, description="ESC voltage factor of the chain (nd)")
    r_tot: Optional[Quantity] = Field(None, description="Motor, ESC and lead resistance of the chain")
    q0: Optional[Quantity] = Field(None, description="Friction torque of the chain (only when the rpm was measured)")
    pole_pairs: Optional[int] = None
    mass: Optional[Quantity] = None
    imax_continuous: Optional[Quantity] = None
    vmax: Optional[Quantity] = None


class EscData(MuasModel):
    """The ESC of a propulsion system (contract B /esc). Schema 0.6.3 adds `efficiency` and `standby_current` (user decision
    2026-11-30). The efficiency is the conversion loss of the switching stage. It is in addition to the ESC resistance in
    `motor.r_tot`, as in the chain model of AIAA 2016-0581 (equation 9 and E = 97 %). The standby current flows from the
    bus while the ESC has power, also at zero command."""

    model: Optional[str] = None
    protocol: Optional[str] = None
    pwm_low: Optional[Quantity] = None
    pwm_high: Optional[Quantity] = None
    imax_continuous: Optional[Quantity] = None
    vmax: Optional[Quantity] = None
    efficiency: Optional[float] = Field(None, gt=0.0, le=1.0, description="Electrical power out over power in (nd)")
    standby_current: Optional[Quantity] = Field(None, description="Bus current of one ESC at zero command")
    efficiency_source: Optional[str] = Field(None, min_length=1, description="Where the efficiency comes from")
    standby_source: Optional[str] = Field(None, min_length=1, description="Where the standby current comes from")
    placeholder: bool = Field(False, description="True when the efficiency or the standby current is a stand-in")


class AvionicsLoad(MuasModel):
    """One electrical load of the avionics (schema 0.6.3, user decision 2026-11-30). ADH has no power field for a system."""

    name: str = Field(min_length=1, description="The item, for example 'flight controller'")
    part: Optional[str] = Field(None, description="The maker part, for example 'CubePilot Cube Orange+'")
    power: Quantity = Field(description="Mean electrical power in flight, at the pack terminals")
    source: str = Field(min_length=1)
    placeholder: bool = False


class AvionicsPower(MuasModel):
    """The electrical loads of node 1.2.5 Avionics. The pack gives their sum at all times (armed or not)."""

    loads: List[AvionicsLoad] = Field(min_length=1)

    @model_validator(mode="after")
    def _unique(self) -> "AvionicsPower":
        names = [x.name for x in self.loads]
        if len(set(names)) != len(names):
            raise ValueError("an avionics load name is used twice")
        return self


class BatteryData(MuasModel):
    """The battery of a propulsion system (contract B /battery). Contract B has no internal resistance. Schema 0.6.2 adds
    `resistance`: the internal resistance of the whole pack (cells in series times the cell value, over the strings)."""

    model: Optional[str] = None
    cells_s: int = Field(ge=1)
    cells_p: int = Field(ge=1)
    capacity: Optional[Quantity] = None
    v_nominal: Quantity
    cell_v_min: Optional[Quantity] = None
    cell_v_max: Optional[Quantity] = None
    mass: Optional[Quantity] = None
    resistance: Optional[Quantity] = Field(None, description="Internal resistance of the pack, ohm (cells_s times the cell "
                                           "resistance, over cells_p)")


class PropulsionSystemData(MuasModel):
    """The propulsion system that flies, from a Propalyser contract B file. Its Ct/Cp table and throttle map are a
    dataset (`PropulsionTables`, role propulsion) in `muas.datasets` of the same node."""

    system_id: str = Field(min_length=1)
    basis: str = Field(min_length=1, description="stand, vendor or mixed (contract B)")
    p_max: Quantity = Field(description="Shaft power at full command, the scale of power_fraction")
    diameter: Quantity
    blades: int = Field(ge=1)
    ixx: Quantity = Field(description="Propeller moment of inertia about the shaft")
    model: Optional[str] = None
    motor: Optional[MotorData] = None
    esc: Optional[EscData] = None
    battery: Optional[BatteryData] = None
    warnings: List[str] = Field(default_factory=list)
    source: SourceRef
    placeholder: bool = False


class AeroSettings(MuasModel):
    """Hand values that shape the aero model where the analysis has no data (the stall)."""

    cl_max: float
    cl_min: float
    source: str = Field(min_length=1)
    placeholder: bool = True


class BuildRecord(MuasModel):
    """Who built the file, with which AeroPlan commit, and which spokes gave data."""

    aeroplan_commit: str
    aeroplan_dirty: bool
    built: date
    author: str = Field(min_length=1)
    version: str = Field(pattern=r"^\d+\.\d+\.\d+$")
    spokes: Dict[str, str] = Field(default_factory=dict, description="Spoke name -> what it gave in this build")
    placeholder_items: List[str] = Field(default_factory=list, description="Every value marked placeholder")
