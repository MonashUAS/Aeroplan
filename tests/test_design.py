"""The design session in AeroPlan: the parameters, the settings, the generated parts, the draft package, the trim and
the aero dataset. Every number is synthetic. The trim and the dataset tests need AeroSandbox in this Python."""
import copy
import math
from types import SimpleNamespace

import numpy as np
import pytest

from aeroplan import adh_doc, package, source_tree
from aeroplan.conditions import FlightCondition, check_conditions
from aeroplan.design import params, settings
from aeroplan.geometry import planform_of, planform_reference
from aeroplan.mass_model import rollup
from aeroplan.parts import part_meshes
from aeroplan.spokes import load
from test_aerosandbox import STAND_IN, Ctx, make_full_doc

runner = load("AeroSandbox")
needs_asb = pytest.mark.skipif(not runner.available(), reason="no AeroSandbox here: run `pip install -e .[sizing]`")

CFG = {"parts": {"wing": "wing_main", "htail": "htail", "fin": "fin", "fuselage": "fuselage", "propeller": "prop_cruise"},
       "masses": {"wing": ["WINGS-"], "htail": ["TAIL-S"], "nose": ["PROPULSION-"]},
       "movable_masses": ["PROPULSION-BAT"]}


def q(value, units):
    return {"value": value, "units": units}


def point(tag, mass, xyz):
    return {"tag": tag, "mass": q(mass, "kg"), "position": {"frame": "design", "xyz": xyz, "units": "m"},
            "placeholder": True}


def make_doc():
    """The synthetic aircraft with point masses whose roll-up is the stored mass properties (CG near 0.25 MAC)."""
    doc = make_full_doc()
    am = adh_doc.node(doc, "1.2")["muas"]
    am["point_masses"] = [point("WINGS-R", 0.4, [-0.2, 0.7, -0.05]), point("WINGS-L", 0.4, [-0.2, -0.7, -0.05]),
                          point("TAIL-S1", 0.1, [-1.38, 0.15, -0.05]), point("PROPULSION-BAT", 0.6, [0.2, 0.0, 0.0]),
                          point("REST", 0.5, [-0.4, 0.0, 0.0])]
    r = rollup([{"mass_kg": p["mass"]["value"], "xyz": p["position"]["xyz"]} for p in am["point_masses"]])
    am["mass_properties"] = {"mass": q(r["mass_kg"], "kg"), "cg": {"frame": "design", "xyz": r["cg"], "units": "m"},
                             "inertia": dict(r["inertia"]), "source": "estimate", "placeholder": True}
    cg = list(r["cg"])
    am["reference"] = {"nominal_cg": {"frame": "design", "xyz": cg, "units": "m"},
                       "mrp": {"config_id": "t", "point": {"frame": "design", "xyz": list(cg), "units": "m"}}}
    am["aero_settings"] = {"cl_max": 1.3, "cl_min": -0.8, "placeholder": True}
    return doc


def cfg(**more):
    return settings.from_dict({**CFG, **more})


def masses(doc):
    return {p["tag"]: (p["mass"]["value"], p["position"]["xyz"]) for p in adh_doc.node(doc, "1.2")["muas"]["point_masses"]}


# ------------------------------------------------------------------------------------------------------ conditions
def test_a_condition_refuses_bad_values_and_unknown_keys():
    for bad in ({"speed_m_s": 0.0}, {"speed_m_s": 10.0, "load_factor": 0.5}, {"speed_m_s": 10.0, "weight": -1.0},
                {"speed_m_s": float("nan")}):
        with pytest.raises(ValueError, match="condition c"):
            FlightCondition("c", **bad)
    with pytest.raises(ValueError, match="unknown key"):
        FlightCondition.from_dict({"name": "c", "speed_m_s": 10.0, "speed": 1.0})
    with pytest.raises(ValueError, match="repeated"):
        check_conditions([FlightCondition("a", 10.0), FlightCondition("a", 11.0)])


# ------------------------------------------------------------------------------------------------------ parameters
def test_the_table_reads_every_parameter_of_the_aircraft():
    doc = make_doc()
    rows = {p.id: p for p in params.table(doc, cfg())}
    assert rows["wing.span"].value == pytest.approx(2.8) and rows["htail.span"].value == pytest.approx(0.7)
    assert rows["tail.arm"].value == pytest.approx(1.3) and rows["mass.PROPULSION-BAT.x"].value == pytest.approx(0.2)
    assert all(p.lo < p.value < p.hi for p in rows.values() if p.id != "wing.sweep_deg")


def test_a_second_application_of_the_same_values_changes_nothing():
    doc = make_doc()
    changes = {"wing.span": 3.2, "tail.arm": 1.5, "wing.washout_deg": 4.0}
    assert len(params.apply_changes(doc, cfg(), changes)) == 3
    before = copy.deepcopy(doc)
    assert params.apply_changes(doc, cfg(), changes) == [] and doc == before


def test_the_order_of_the_dict_does_not_change_the_result():
    a, b = make_doc(), make_doc()
    params.apply_changes(a, cfg(), {"wing.sweep_deg": 5.0, "wing.span": 3.2, "wing.taper": 0.7})
    params.apply_changes(b, cfg(), {"wing.taper": 0.7, "wing.span": 3.2, "wing.sweep_deg": 5.0})
    assert a == b


def test_the_wing_change_scales_the_reference_and_moves_the_wing_masses():
    doc = make_doc()
    old_ref = adh_doc.reference(doc)["s_ref"]["value"]
    old_area = planform_reference(planform_of(adh_doc.find(doc, "wing_main")))["area_m2"]
    old = masses(doc)
    params.apply_changes(doc, cfg(), {"wing.span": 3.5})
    new_area = planform_reference(planform_of(adh_doc.find(doc, "wing_main")))["area_m2"]
    ratio = new_area / old_area
    assert adh_doc.reference(doc)["s_ref"]["value"] == pytest.approx(old_ref * ratio)
    assert adh_doc.reference(doc)["b_ref"]["value"] == pytest.approx(2.8 * 3.5 / 2.8)
    mass, xyz = masses(doc)["WINGS-R"]
    assert mass == pytest.approx(old["WINGS-R"][0] * ratio) and xyz[1] == pytest.approx(old["WINGS-R"][1][1] * 3.5 / 2.8)
    assert masses(doc)["WINGS-L"][1][1] == pytest.approx(-xyz[1])
    assert masses(doc)["REST"] == old["REST"]


def test_a_mass_change_moves_the_cg_and_the_mrp_together():
    doc = make_doc()
    params.apply_changes(doc, cfg(mass_follows_area=False), {"mass.PROPULSION-BAT.x": 0.5})
    am = adh_doc.node(doc, "1.2")["muas"]
    r = rollup([{"mass_kg": p["mass"]["value"], "xyz": p["position"]["xyz"]} for p in am["point_masses"]])
    assert am["mass_properties"]["cg"]["xyz"] == pytest.approx(r["cg"])
    assert am["mass_properties"]["inertia"]["iyy"] == pytest.approx(r["inertia"]["iyy"])
    assert am["reference"]["mrp"]["point"]["xyz"] == am["reference"]["nominal_cg"]["xyz"] == r["cg"]
    assert params.MASS_NOTE in am["mass_properties"]["notes"]


def test_the_tail_arm_moves_the_tail_and_its_masses():
    doc = make_doc()
    x0 = masses(doc)["TAIL-S1"][1][0]
    params.apply_changes(doc, cfg(), {"tail.arm": 1.5})
    for name in ("htail", "fin"):
        assert planform_of(adh_doc.find(doc, name))["position"]["xyz"][0] == pytest.approx(-1.5)
    assert masses(doc)["TAIL-S1"][1][0] == pytest.approx(x0 - 0.2)


def test_the_nose_length_stretches_the_forward_body_and_the_propeller_hub():
    doc = make_doc()
    old = params.get(doc, cfg(), "fuselage.nose_length")
    params.apply_changes(doc, cfg(), {"fuselage.nose_length": old * 1.2})
    assert params.get(doc, cfg(), "fuselage.nose_length") == pytest.approx(old * 1.2)
    assert masses(doc)["PROPULSION-BAT"][1][0] == pytest.approx(0.24)


def test_a_bad_parameter_and_a_broken_roll_up_are_refused():
    with pytest.raises(settings.DesignError, match="unknown design parameter"):
        params.apply_changes(make_doc(), cfg(), {"wing.colour": 1.0})
    with pytest.raises(settings.DesignError, match="above 0"):
        params.apply_changes(make_doc(), cfg(), {"wing.span": -1.0})
    doc = make_doc()
    adh_doc.node(doc, "1.2")["muas"]["mass_properties"]["mass"]["value"] += 0.5
    with pytest.raises(settings.DesignError, match="not the roll-up"):
        params.apply_changes(doc, cfg(), {"mass.PROPULSION-BAT.x": 0.1})


def test_the_settings_file_keeps_its_parts_when_a_design_is_saved(tmp_path):
    (tmp_path / "t.yaml").write_text("# old comment\nparts: {wing: wing_main}\n", encoding="utf-8")
    settings.save("t", {"wing.span": 3.0}, [FlightCondition("c", 12.0, load_factor=1.2)], header="Saved design",
                  folder=tmp_path)
    got = settings.load("t", folder=tmp_path)
    assert got.parts == {"wing": "wing_main"} and got.changes == {"wing.span": 3.0}
    assert got.conditions == [FlightCondition("c", 12.0, load_factor=1.2)]
    assert (tmp_path / "t.yaml").read_text(encoding="utf-8").startswith("# Saved design\n")
    with pytest.raises(settings.DesignError, match="unknown key"):
        settings.from_dict({"parts": {"wing": "w"}, "wings": []})


def test_the_design_spoke_applies_the_saved_changes_once(tmp_path):
    spoke = load("Design")
    doc = make_doc()
    ctx = spoke.Context("t", tmp_path, "Design", source_tree.Aircraft("t", doc))
    assert spoke.ingest(doc, ctx) is None                     # no settings file
    ctx.settings_file.parent.mkdir(parents=True)
    import yaml
    ctx.settings_file.write_text(yaml.safe_dump({**CFG, "changes": {"wing.span": 3.2}}), encoding="utf-8")
    first = spoke.ingest(doc, ctx)
    assert any("wing.span" in line for line in first)
    assert spoke.ingest(doc, ctx) == ["design: the document has every saved value"]


# ------------------------------------------------------------------------------------------------ parts and package
def with_visuals(doc):
    for inst in ("wing_main", "htail", "fin"):
        adh_doc.find(doc, inst)["muas"]["visual"] = [
            {"part": inst, "generator": "planform", "units": "m", "source": "test", "placeholder": False}]
    for inst in ("aileron_l", "aileron_r", "elevator", "rudder"):
        adh_doc.find(doc, inst)["muas"]["visual"] = [
            {"part": inst, "generator": "planform", "units": "m", "source": "test", "placeholder": False}]
    adh_doc.find(doc, "prop_cruise")["muas"]["visual"] = [
        {"part": "propeller", "units": "m", "source": "cad", "placeholder": False,
         "mesh": {"tool": "t", "asset": "asset:sha256:" + "0" * 64, "role": "mesh"}}]
    return doc


def test_generated_parts_have_both_halves_a_cut_wing_and_a_propeller_bar(tmp_path):
    doc = with_visuals(make_doc())
    parts = part_meshes(doc, tmp_path, generated_only=True).parts
    wing = parts["wing_main"].tri.reshape(-1, 3)
    assert wing[:, 1].min() == pytest.approx(-1.4) and wing[:, 1].max() == pytest.approx(1.4)
    aft = lambda y: wing[np.abs(wing[:, 1] - y) < 0.02, 0].min()
    assert aft(1.0) > aft(0.2) - 0.2 and aft(1.0) > aft(0.2)      # x is positive forward: the cut wing ends further forward
    assert parts["aileron_l"].hinge is not None and parts["propeller"].tri.size
    assert part_meshes(doc, tmp_path).parts.get("propeller") is None       # without CAD and no generated mode: left out


def test_a_draft_package_never_goes_into_dist(tmp_path):
    acft = source_tree.Aircraft("t", make_doc(), info={"kind": "aircraft", "consumers": ["review"]})
    with pytest.raises(package.PackageError, match="dist"):
        package.pack_draft(acft, tmp_path, tmp_path / "dist" / "x", profile="review")


# ------------------------------------------------------------------------------------------------ AeroSandbox needed
@pytest.fixture
def asb_acft(monkeypatch):
    from aeroplan.aerosandbox import design

    monkeypatch.setattr(design._Datasets, "dataset", lambda self, ref: Ctx().dataset(ref))
    return source_tree.Aircraft("t", make_doc(), info={"kind": "aircraft", "consumers": ["review"]}), design


@needs_asb
def test_the_trim_balances_the_forces_and_the_moment_of_every_condition(asb_acft):
    import aerosandbox as asb

    acft, design = asb_acft
    model = design.fixed_wing_model(acft, STAND_IN)
    conds = [FlightCondition("cruise", 15.0), FlightCondition("turn", 15.0, load_factor=1.4),
             FlightCondition("climb", 15.0, gamma_rad=0.1)]
    trims = model.trim(conds)
    assert all(t["converged"] for t in trims)
    assert trims[1]["thrust_N"] > trims[0]["thrust_N"] and trims[2]["thrust_N"] > trims[0]["thrust_N"]
    W, cg = model.spec["flight"]["weight_N"], model.spec["mass"]["cg"]
    for c, t in zip(conds, trims):
        q_rate = 9.80665 * (c.load_factor - 1 / c.load_factor) / c.speed_m_s
        r = asb.AeroBuildup(airplane=model.with_ref(cg).with_control_deflections({"elevator": t["elevator_deg"]}),
                            op_point=asb.OperatingPoint(velocity=c.speed_m_s, alpha=t["alpha_deg"], q=q_rate)).run()
        a = math.radians(t["alpha_deg"])
        lift = float(np.ravel(-r["F_w"][2])[0]) + t["thrust_N"] * math.sin(a)
        assert lift == pytest.approx(c.load_factor * W * math.cos(c.gamma_rad), rel=2e-3)
        moment = float(np.ravel(r["M_b"][1])[0]) + t["thrust_N"] * (cg[2] - model.spec["propulsion"]["hub"][2])
        assert abs(moment) < 0.006 * W * model.spec["reference"]["c_m"]      # the spline of the elevator runs


@needs_asb
def test_the_aero_dataset_replaces_the_old_one_and_matches_the_static_margin(asb_acft):
    acft, design = asb_acft
    model = design.fixed_wing_model(acft, STAND_IN)
    res = design.write_aero_dataset(acft, model, panels=(8, 6))
    air = adh_doc.node(acft.doc, "1.2")
    assert [d["role"] for d in air["muas"]["datasets"]] == ["aero"] and len(acft.datasets) == 1
    fast = design.static_margin(model, res["trim"], panels=(8, 6))
    assert fast["static_margin"] == pytest.approx(res["static_margin"], abs=0.01)
    design.write_aero_dataset(acft, model, panels=(8, 6))
    assert len(acft.datasets) == 1


FLOW5_META = {"form": "daveml-adh", "fidelity": "L2", "model_description": {"generation_tool": "flow5"}}


def test_the_spoke_makes_no_aero_dataset_without_the_setting(asb_acft):
    from aeroplan.aerosandbox import spoke as asb_spoke

    acft, _ = asb_acft
    assert asb_spoke._ingest_fixed_wing_aero(acft.doc, SimpleNamespace(acft=acft), STAND_IN) is None
    assert not acft.datasets


@needs_asb
def test_the_spoke_dataset_takes_the_aero_role_and_a_flow5_dataset_stays_as_comparison(asb_acft):
    from aeroplan import assets
    from aeroplan.aerosandbox import spoke as asb_spoke

    acft, _ = asb_acft
    air = adh_doc.node(acft.doc, "1.2")
    old = assets.register_dataset(acft, "aero.t", {"a": 1}, tool="flow5", role="aero model", dataset_role="aero",
                                  meta=FLOW5_META)
    assets.set_item_dataset(air, "aero", old)
    st = dict(STAND_IN, aero_dataset={"method": "combined", "panels": [8, 6]})
    lines = asb_spoke._ingest_fixed_wing_aero(acft.doc, SimpleNamespace(acft=acft), st)
    assert "static margin" in lines[0] and "8 x 6" in lines[0]
    new = assets.item_dataset(air, "aero")["ref"]
    entry = assets.entry(acft.doc, new)
    assert entry["name"] == "aero.t.asb" and entry["tool"] == "AeroSandbox" and entry["dataset_role"] == "aero"
    assert "design-session" not in " ".join(entry["dataset"]["notes"])
    # the flow5 spoke, with `aero_dataset_role: other`, then adds its model under the role other
    assets.set_item_dataset(air, "other", assets.register_dataset(
        acft, "aero.t", {"a": 1}, tool="flow5", role="aero model", dataset_role="other",
        meta=FLOW5_META))
    assert assets.entry(acft.doc, assets.item_dataset(air, "aero")["ref"])["tool"] == "AeroSandbox"
    assert assets.entry(acft.doc, assets.item_dataset(air, "other")["ref"])["tool"] == "flow5"
