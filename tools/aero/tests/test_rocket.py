from dataclasses import replace
from pathlib import Path

import pytest
from conftest import K360, MINIMAL, write_variant

from acs5_aero.errors import RocketFileError
from acs5_aero.motor import load_rasp
from acs5_aero.rocket import (
    Canards,
    FinSet,
    MassOverride,
    PointMass,
    Rocket,
    check_motor_fit,
    load_rocket,
)


def test_minimal_values(simple_rocket: Rocket) -> None:
    r = simple_rocket
    assert r.name == "minimal"
    assert r.nose.shape == "ogive"
    assert r.nose.length_m == 0.30
    assert r.body.diameter_m == 0.098
    assert r.body.roughness_m == 2.0e-6
    assert r.tail == FinSet(
        count=4, root_chord_m=0.15, tip_chord_m=0.06, span_m=0.10, sweep_m=0.08,
        thickness_m=0.003, x_root_le_m=1.65, density_kgm3=1850.0, leading_edge="rounded",
    )
    assert isinstance(r.canards, Canards)
    assert r.canards.fins.count == 4
    assert r.canards.fins.x_root_le_m == 0.40
    assert r.canards.max_deflection_deg == 15.0
    assert r.canards.stall_deg == 15.0
    assert r.motor_file.resolve() == K360.resolve()
    assert r.motor_file.is_file()
    assert r.motor_x_aft_m == 1.80
    assert [m.name for m in r.masses] == ["avionics", "servos", "recovery"]
    assert r.masses[1] == PointMass(
        name="servos", mass_kg=0.20, x_m=0.45, shape="cylinder", radius_m=0.04, length_m=0.05,
    )
    assert r.masses[2].width_m == 0.0
    assert r.mass_override is None
    assert r.launch.rail_length_m == 6.0
    assert r.launch.site_altitude_m == 100.0
    assert r.mission.qbar_floor_pa == 150.0


def test_nominal_loads(nominal_rocket: Rocket) -> None:
    assert nominal_rocket.name == "nominal"


def test_integer_values_become_float(tmp_path: Path) -> None:
    r = load_rocket(write_variant(MINIMAL, tmp_path, ("site_altitude_m = 100.0", "site_altitude_m = 100")))
    assert r.launch.site_altitude_m == 100.0
    assert isinstance(r.launch.site_altitude_m, float)


def test_mass_override(tmp_path: Path) -> None:
    override = "[mass_override]\ndry_mass_kg = 4.2\ndry_x_cg_m = 1.1\n\n[launch]"
    path = write_variant(MINIMAL, tmp_path, ("[launch]", override))
    assert load_rocket(path).mass_override == MassOverride(dry_mass_kg=4.2, dry_x_cg_m=1.1)


def test_unknown_key(tmp_path: Path) -> None:
    path = write_variant(MINIMAL, tmp_path, ("diameter_m = 0.098", "diamter_m = 0.098\ndiameter_m = 0.098"))
    with pytest.raises(RocketFileError, match="diamter_m"):
        load_rocket(path)


def test_unknown_section(tmp_path: Path) -> None:
    path = write_variant(MINIMAL, tmp_path, ("[launch]", "[lanch]\nx = 1\n\n[launch]"))
    with pytest.raises(RocketFileError, match="lanch"):
        load_rocket(path)


def test_unknown_key_in_mass_entry(tmp_path: Path) -> None:
    path = write_variant(MINIMAL, tmp_path, ('shape = "point"', 'shape = "point"\nmass_g = 600'))
    with pytest.raises(RocketFileError, match="mass_g"):
        load_rocket(path)


def test_dimension_of_another_shape_rejected(tmp_path: Path) -> None:
    path = write_variant(MINIMAL, tmp_path, ("radius_m = 0.04\n", "radius_m = 0.04\nwidth_m = 0.05\n"))
    with pytest.raises(RocketFileError, match=r"mass\[1\]: unknown key\(s\) width_m"):
        load_rocket(path)


def test_name_with_whitespace_rejected(tmp_path: Path) -> None:
    path = write_variant(MINIMAL, tmp_path, ('name = "minimal"', 'name = "two words"'))
    with pytest.raises(RocketFileError, match=r"rocket\.toml: name 'two words'"):
        load_rocket(path)


def test_misspelt_key_is_named_in_the_error(tmp_path: Path) -> None:
    path = write_variant(MINIMAL, tmp_path, ("roughness_m = 2.0e-6", "roughnes_m = 2.0e-6"))
    with pytest.raises(RocketFileError, match=r"missing key 'roughness_m' \(is it misspelt as 'roughnes_m'\?\)"):
        load_rocket(path)


def test_missing_key(tmp_path: Path) -> None:
    path = write_variant(MINIMAL, tmp_path, ("roughness_m = 2.0e-6\n", ""))
    with pytest.raises(RocketFileError, match="roughness_m"):
        load_rocket(path)


def test_missing_section(tmp_path: Path) -> None:
    path = write_variant(MINIMAL, tmp_path, ("[mission]\nqbar_floor_pa = 150.0\n", ""))
    with pytest.raises(RocketFileError, match="mission"):
        load_rocket(path)


@pytest.mark.parametrize(
    ("old", "new", "key"),
    [
        ("diameter_m = 0.098", "diameter_m = 98", "diameter_m"),
        ("diameter_m = 0.098", "diameter_m = 0.01", "diameter_m"),
        ("diameter_m = 0.098", 'diameter_m = "0.098"', "diameter_m"),
        ("[tail]\ncount = 4", "[tail]\ncount = 2", "count"),
        ("[tail]\ncount = 4", "[tail]\ncount = 9", "count"),
        ("[tail]\ncount = 4", "[tail]\ncount = 4.0", "count"),
        ("[canards]\ncount = 4", "[canards]\ncount = 3", "count"),
        ("mass_kg = 0.60", "mass_kg = -0.60", "mass_kg"),
        ("max_deflection_deg = 15.0", "max_deflection_deg = 0.0", "max_deflection_deg"),
        ("max_deflection_deg = 15.0", "max_deflection_deg = 31.0", "max_deflection_deg"),
        ('shape = "ogive"', 'shape = "parabolic"', "shape"),
        ('leading_edge = "rounded"\nmax', 'leading_edge = "sharp"\nmax', "leading_edge"),
        ("radius_m = 0.04\n", "", "radius_m"),
    ],
)
def test_invalid_value(tmp_path: Path, old: str, new: str, key: str) -> None:
    with pytest.raises(RocketFileError, match=key):
        load_rocket(write_variant(MINIMAL, tmp_path, (old, new)))


MASS_OVERRIDE = "[mass_override]\ndry_mass_kg = 4.2\ndry_x_cg_m = 1.9\n\n[launch]"


@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        ("x_root_le_m = 1.65", "x_root_le_m = 0.20", r"tail\.x_root_le_m = 0\.2 is ahead of the body tube"),
        ("x_root_le_m = 0.40", "x_root_le_m = 0.20", r"canards\.x_root_le_m = 0\.2 is ahead of the body tube"),
        ("x_root_le_m = 1.65", "x_root_le_m = 1.70", r"tail extends to 1\.85 m .* past the aft end"),
        ("sweep_m = 0.08", "sweep_m = 0.12", r"tail extends to 1\.83 m .* past the aft end"),
        ("x_root_le_m = 0.40", "x_root_le_m = 1.78", r"canards extends to 1\.84 m .* past the aft end"),
        ("x_root_le_m = 0.40", "x_root_le_m = 1.65", r"canards\.x_root_le_m = 1\.65 is not ahead of tail\.x_root_le_m"),
        ("x_m = 0.90", "x_m = 1.85", r"mass\[2\]\.x_m = 1\.85 outside the rocket"),
        ("[launch]", MASS_OVERRIDE, r"mass_override\.dry_x_cg_m = 1\.9 outside the rocket"),
        ("x_aft_m = 1.80", "x_aft_m = 1.85", r"motor\.x_aft_m = 1\.85 outside the rocket"),
    ],
)
def test_inconsistent_geometry(tmp_path: Path, old: str, new: str, message: str) -> None:
    with pytest.raises(RocketFileError, match=message):
        load_rocket(write_variant(MINIMAL, tmp_path, (old, new)))


def test_motor_front_ahead_of_body_rejected(tmp_path: Path) -> None:
    rocket = load_rocket(write_variant(MINIMAL, tmp_path, ("x_aft_m = 1.80", "x_aft_m = 0.50")))
    motor = load_rasp(rocket.motor_file)
    assert rocket.nose.length_m == 0.30 and motor.length_m == 0.236
    with pytest.raises(RocketFileError, match=r"motor front end .* = 0\.264.* is ahead of the body tube"):
        check_motor_fit(rocket, motor)


def test_motor_as_wide_as_body_rejected(simple_rocket: Rocket) -> None:
    rocket = replace(simple_rocket, body=replace(simple_rocket.body, diameter_m=0.054))
    with pytest.raises(RocketFileError, match="motor diameter"):
        check_motor_fit(rocket, load_rasp(rocket.motor_file))


def test_minimal_motor_fits(simple_rocket: Rocket) -> None:
    check_motor_fit(simple_rocket, load_rasp(simple_rocket.motor_file))


def test_missing_motor_file(tmp_path: Path) -> None:
    path = tmp_path / "rocket.toml"
    path.write_text(MINIMAL.read_text().replace('file = "../../motors/', 'file = "no_such_'))
    with pytest.raises(RocketFileError, match="no_such_Cesaroni"):
        load_rocket(path)


def test_invalid_toml(tmp_path: Path) -> None:
    path = tmp_path / "rocket.toml"
    path.write_text("name = \n")
    with pytest.raises(RocketFileError, match=r"rocket\.toml"):
        load_rocket(path)


def test_non_utf8_file(tmp_path: Path) -> None:
    path = tmp_path / "rocket.toml"
    path.write_bytes(b'name = "rak\xeata"\n')
    with pytest.raises(RocketFileError, match=r"rocket\.toml"):
        load_rocket(path)
