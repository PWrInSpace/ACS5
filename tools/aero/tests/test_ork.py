import xml.etree.ElementTree as ET
import zipfile
from dataclasses import replace
from pathlib import Path

import pytest

from acs5_aero.motor import Motor
from acs5_aero.ork import write_ork
from acs5_aero.rocket import FinSet, MassOverride, Rocket


@pytest.fixture(scope="module")
def rocket(nominal_rocket: Rocket) -> Rocket:
    return nominal_rocket


@pytest.fixture(scope="module")
def motor(nominal_motor: Motor) -> Motor:
    return nominal_motor


def _tree(rocket: Rocket, motor: Motor, path: Path) -> ET.Element:
    write_ork(rocket, motor, path)
    with zipfile.ZipFile(path) as z:
        assert z.namelist() == ["rocket.ork"]
        return ET.fromstring(z.read("rocket.ork"))


@pytest.fixture(scope="module")
def root(rocket: Rocket, motor: Motor, tmp_path_factory: pytest.TempPathFactory) -> ET.Element:
    return _tree(rocket, motor, tmp_path_factory.mktemp("ork") / "nominal.ork")


def _num(element: ET.Element, tag: str) -> float:
    child = element.find(tag)
    assert child is not None, f"<{element.tag}> has no <{tag}>"
    return float(child.text)


def _density(element: ET.Element) -> float:
    material = element.find("material")
    assert material.get("type") == "bulk"
    return float(material.get("density"))


def test_root_is_an_openrocket_document_with_one_stage(root: ET.Element) -> None:
    assert root.tag == "openrocket"
    assert len(root.findall("./rocket/subcomponents/stage")) == 1


def test_nose_cone_matches_toml(root: ET.Element, rocket: Rocket) -> None:
    (nose,) = root.iter("nosecone")
    assert nose.findtext("shape") == "ogive"
    assert _num(nose, "shapeparameter") == 1.0
    assert _num(nose, "length") == pytest.approx(rocket.nose.length_m)
    assert _num(nose, "thickness") == pytest.approx(rocket.nose.wall_thickness_m)
    assert _num(nose, "aftradius") == pytest.approx(rocket.body.diameter_m / 2)
    assert _density(nose) == pytest.approx(rocket.nose.density_kgm3)


@pytest.mark.parametrize(
    ("shape", "or_shape", "parameter"), [("cone", "conical", None), ("vonkarman", "haack", 0.0)]
)
def test_nose_shapes_map_to_openrocket_shapes(
    rocket: Rocket, motor: Motor, tmp_path: Path, shape: str, or_shape: str, parameter: float | None
) -> None:
    variant = replace(rocket, nose=replace(rocket.nose, shape=shape))
    (nose,) = _tree(variant, motor, tmp_path / "v.ork").iter("nosecone")
    assert nose.findtext("shape") == or_shape
    if parameter is not None:
        assert _num(nose, "shapeparameter") == parameter


def test_body_tube_matches_toml(root: ET.Element, rocket: Rocket) -> None:
    (body,) = root.iter("bodytube")
    assert _num(body, "radius") == pytest.approx(rocket.body.diameter_m / 2)
    assert _num(body, "length") == pytest.approx(rocket.body.length_m)
    assert _num(body, "thickness") == pytest.approx(rocket.body.wall_thickness_m)
    assert _density(body) == pytest.approx(rocket.body.density_kgm3)
    # nominal roughness 2 um is OpenRocket's "polished" finish
    assert body.findtext("finish") == "polished"


def _check_fin_set(element: ET.Element, fins: FinSet, rocket: Rocket) -> None:
    assert int(element.findtext("fincount")) == fins.count
    assert _num(element, "rootchord") == pytest.approx(fins.root_chord_m)
    assert _num(element, "tipchord") == pytest.approx(fins.tip_chord_m)
    assert _num(element, "height") == pytest.approx(fins.span_m)
    assert _num(element, "sweeplength") == pytest.approx(fins.sweep_m)
    assert _num(element, "thickness") == pytest.approx(fins.thickness_m)
    assert element.findtext("crosssection") == fins.leading_edge
    assert _density(element) == pytest.approx(fins.density_kgm3)
    offset = element.find("axialoffset")
    assert offset.get("method") == "top"
    assert float(offset.text) == pytest.approx(fins.x_root_le_m - rocket.nose.length_m)


def test_two_trapezoid_fin_sets_match_toml(root: ET.Element, rocket: Rocket) -> None:
    sets = sorted(root.iter("trapezoidfinset"), key=lambda e: float(e.findtext("axialoffset")))
    assert len(sets) == 2
    _check_fin_set(sets[0], rocket.canards.fins, rocket)
    _check_fin_set(sets[1], rocket.tail, rocket)


def test_square_leading_edge_maps_to_square_cross_section(
    rocket: Rocket, motor: Motor, tmp_path: Path
) -> None:
    variant = replace(rocket, tail=replace(rocket.tail, leading_edge="square"))
    root = _tree(variant, motor, tmp_path / "v.ork")
    sections = {e.findtext("crosssection") for e in root.iter("trapezoidfinset")}
    assert sections == {"square", "rounded"}


def test_point_masses_are_mass_components_centred_on_their_position(
    root: ET.Element, rocket: Rocket
) -> None:
    components = list(root.iter("masscomponent"))
    assert [c.findtext("name") for c in components] == [m.name for m in rocket.masses]
    for element, pm in zip(components, rocket.masses, strict=True):
        assert _num(element, "mass") == pytest.approx(pm.mass_kg)
        offset = element.find("axialoffset")
        assert offset.get("method") == "absolute"
        centre = float(offset.text) + _num(element, "packedlength") / 2
        assert centre == pytest.approx(pm.x_m)


def test_motor_referenced_by_designation_in_default_configuration(
    root: ET.Element, rocket: Rocket, motor: Motor
) -> None:
    (config,) = root.findall("./rocket/motorconfiguration")
    assert config.get("default") == "true"
    (mount,) = [e for e in root.iter("innertube") if e.find("motormount") is not None]
    (entry,) = mount.findall("./motormount/motor")
    assert entry.get("configid") == config.get("configid")
    assert "K360" in entry.findtext("designation")
    assert _num(entry, "diameter") == pytest.approx(motor.diameter_m)
    offset = mount.find("axialoffset")
    assert offset.get("method") == "absolute"
    assert float(offset.text) + _num(mount, "length") == pytest.approx(rocket.motor_x_aft_m)
    assert _num(mount.find("motormount"), "overhang") == 0.0


def test_simulation_uses_launch_conditions(root: ET.Element, rocket: Rocket) -> None:
    (sim,) = root.findall("./simulations/simulation")
    conditions = sim.find("conditions")
    config_id = root.find("./rocket/motorconfiguration").get("configid")
    assert conditions.findtext("configid") == config_id
    assert _num(conditions, "launchrodlength") == pytest.approx(rocket.launch.rail_length_m)
    assert _num(conditions, "launchrodangle") == 0.0
    assert _num(conditions, "launchaltitude") == pytest.approx(rocket.launch.site_altitude_m)
    assert _num(conditions, "windaverage") == 0.0
    assert _num(conditions, "windturbulence") == 0.0
    assert conditions.find("atmosphere").get("model") == "isa"


def test_no_mass_override_without_one_in_toml(root: ET.Element) -> None:
    assert root.find(".//overridemass") is None


def test_mass_override_applies_to_the_stage(rocket: Rocket, motor: Motor, tmp_path: Path) -> None:
    variant = replace(rocket, mass_override=MassOverride(dry_mass_kg=4.2, dry_x_cg_m=1.05))
    stage = _tree(variant, motor, tmp_path / "v.ork").find("./rocket/subcomponents/stage")
    assert _num(stage, "overridemass") == pytest.approx(4.2)
    assert stage.findtext("overridesubcomponentsmass") == "true"
    assert _num(stage, "overridecg") == pytest.approx(1.05)
    assert stage.findtext("overridesubcomponentscg") == "true"
