import xml.etree.ElementTree as ET
import zipfile
from dataclasses import replace
from pathlib import Path

import pytest

from acs5_aero.motor import Motor
from acs5_aero.ork import write_ork
from acs5_aero.rocket import FinSet, MassOverride, NoseShape, Rocket


def _tree(rocket: Rocket, motor: Motor, path: Path) -> ET.Element:
    write_ork(rocket, motor, path)
    with zipfile.ZipFile(path) as z:
        assert z.namelist() == ["rocket.ork"]
        return ET.fromstring(z.read("rocket.ork"))


@pytest.fixture(scope="module")
def root(nominal_rocket: Rocket, nominal_motor: Motor, tmp_path_factory: pytest.TempPathFactory) -> ET.Element:
    return _tree(nominal_rocket, nominal_motor, tmp_path_factory.mktemp("ork") / "nominal.ork")


def _child(element: ET.Element, path: str) -> ET.Element:
    child = element.find(path)
    assert child is not None, f"<{element.tag}> has no <{path}>"
    return child


def _text(element: ET.Element, path: str) -> str:
    text = _child(element, path).text
    assert text is not None, f"<{path}> in <{element.tag}> is empty"
    return text


def _num(element: ET.Element, tag: str) -> float:
    return float(_text(element, tag))


def _density(element: ET.Element) -> float:
    material = _child(element, "material")
    assert material.get("type") == "bulk"
    density = material.get("density")
    assert density is not None
    return float(density)


def test_root_is_an_openrocket_document_with_one_stage(root: ET.Element) -> None:
    assert root.tag == "openrocket"
    assert len(root.findall("./rocket/subcomponents/stage")) == 1


def test_nose_cone_matches_toml(root: ET.Element, nominal_rocket: Rocket) -> None:
    (nose,) = root.iter("nosecone")
    assert nose.findtext("shape") == "ogive"
    assert _num(nose, "shapeparameter") == 1.0
    assert _num(nose, "length") == pytest.approx(nominal_rocket.nose.length_m)
    assert _num(nose, "thickness") == pytest.approx(nominal_rocket.nose.wall_thickness_m)
    assert _num(nose, "aftradius") == pytest.approx(nominal_rocket.body.diameter_m / 2)
    assert _density(nose) == pytest.approx(nominal_rocket.nose.density_kgm3)


@pytest.mark.parametrize(
    ("shape", "or_shape", "parameter"), [("cone", "conical", None), ("vonkarman", "haack", 0.0)]
)
def test_nose_shapes_map_to_openrocket_shapes(
    nominal_rocket: Rocket,
    nominal_motor: Motor,
    tmp_path: Path,
    shape: NoseShape,
    or_shape: str,
    parameter: float | None,
) -> None:
    variant = replace(nominal_rocket, nose=replace(nominal_rocket.nose, shape=shape))
    (nose,) = _tree(variant, nominal_motor, tmp_path / "v.ork").iter("nosecone")
    assert nose.findtext("shape") == or_shape
    if parameter is not None:
        assert _num(nose, "shapeparameter") == parameter


def test_body_tube_matches_toml(root: ET.Element, nominal_rocket: Rocket) -> None:
    (body,) = root.iter("bodytube")
    assert _num(body, "radius") == pytest.approx(nominal_rocket.body.diameter_m / 2)
    assert _num(body, "length") == pytest.approx(nominal_rocket.body.length_m)
    assert _num(body, "thickness") == pytest.approx(nominal_rocket.body.wall_thickness_m)
    assert _density(body) == pytest.approx(nominal_rocket.body.density_kgm3)
    # nominal roughness 2 um is OpenRocket's "polished" finish
    assert body.findtext("finish") == "polished"


def _check_fin_set(element: ET.Element, fins: FinSet, rocket: Rocket) -> None:
    assert int(_text(element, "fincount")) == fins.count
    assert _num(element, "rootchord") == pytest.approx(fins.root_chord_m)
    assert _num(element, "tipchord") == pytest.approx(fins.tip_chord_m)
    assert _num(element, "height") == pytest.approx(fins.span_m)
    assert _num(element, "sweeplength") == pytest.approx(fins.sweep_m)
    assert _num(element, "thickness") == pytest.approx(fins.thickness_m)
    assert element.findtext("crosssection") == fins.leading_edge
    assert _density(element) == pytest.approx(fins.density_kgm3)
    assert _child(element, "axialoffset").get("method") == "top"
    assert _num(element, "axialoffset") == pytest.approx(fins.x_root_le_m - rocket.nose.length_m)


def test_two_trapezoid_fin_sets_match_toml(root: ET.Element, nominal_rocket: Rocket) -> None:
    sets = sorted(root.iter("trapezoidfinset"), key=lambda e: _num(e, "axialoffset"))
    assert len(sets) == 2
    _check_fin_set(sets[0], nominal_rocket.canards.fins, nominal_rocket)
    _check_fin_set(sets[1], nominal_rocket.tail, nominal_rocket)


def test_square_leading_edge_maps_to_square_cross_section(
    nominal_rocket: Rocket, nominal_motor: Motor, tmp_path: Path
) -> None:
    variant = replace(nominal_rocket, tail=replace(nominal_rocket.tail, leading_edge="square"))
    root = _tree(variant, nominal_motor, tmp_path / "v.ork")
    sections = {e.findtext("crosssection") for e in root.iter("trapezoidfinset")}
    assert sections == {"square", "rounded"}


def test_point_masses_are_mass_components_centred_on_their_position(
    root: ET.Element, nominal_rocket: Rocket
) -> None:
    components = list(root.iter("masscomponent"))
    assert [c.findtext("name") for c in components] == [m.name for m in nominal_rocket.masses]
    for element, pm in zip(components, nominal_rocket.masses, strict=True):
        assert _num(element, "mass") == pytest.approx(pm.mass_kg)
        assert _child(element, "axialoffset").get("method") == "absolute"
        centre = _num(element, "axialoffset") + _num(element, "packedlength") / 2
        assert centre == pytest.approx(pm.x_m)


def test_motor_referenced_by_designation_in_default_configuration(
    root: ET.Element, nominal_rocket: Rocket, nominal_motor: Motor
) -> None:
    (config,) = root.findall("./rocket/motorconfiguration")
    assert config.get("default") == "true"
    (mount,) = [e for e in root.iter("innertube") if e.find("motormount") is not None]
    (entry,) = mount.findall("./motormount/motor")
    assert entry.get("configid") == config.get("configid")
    assert "K360" in _text(entry, "designation")
    assert _num(entry, "diameter") == pytest.approx(nominal_motor.diameter_m)
    assert _child(mount, "axialoffset").get("method") == "absolute"
    assert _num(mount, "axialoffset") + _num(mount, "length") == pytest.approx(nominal_rocket.motor_x_aft_m)
    assert _num(_child(mount, "motormount"), "overhang") == 0.0


def test_simulation_uses_launch_conditions(root: ET.Element, nominal_rocket: Rocket) -> None:
    (sim,) = root.findall("./simulations/simulation")
    conditions = _child(sim, "conditions")
    config_id = _child(root, "./rocket/motorconfiguration").get("configid")
    assert conditions.findtext("configid") == config_id
    assert _num(conditions, "launchrodlength") == pytest.approx(nominal_rocket.launch.rail_length_m)
    assert _num(conditions, "launchrodangle") == 0.0
    assert _num(conditions, "launchaltitude") == pytest.approx(nominal_rocket.launch.site_altitude_m)
    assert _num(conditions, "windaverage") == 0.0
    assert _num(conditions, "windturbulence") == 0.0
    assert _child(conditions, "atmosphere").get("model") == "isa"


def test_no_mass_override_without_one_in_toml(root: ET.Element) -> None:
    assert root.find(".//overridemass") is None


def test_mass_override_applies_to_the_stage(nominal_rocket: Rocket, nominal_motor: Motor, tmp_path: Path) -> None:
    variant = replace(nominal_rocket, mass_override=MassOverride(dry_mass_kg=4.2, dry_x_cg_m=1.05))
    stage = _child(_tree(variant, nominal_motor, tmp_path / "v.ork"), "./rocket/subcomponents/stage")
    assert _num(stage, "overridemass") == pytest.approx(4.2)
    assert stage.findtext("overridesubcomponentsmass") == "true"
    assert _num(stage, "overridecg") == pytest.approx(1.05)
    assert stage.findtext("overridesubcomponentscg") == "true"
