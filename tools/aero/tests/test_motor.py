import itertools
import math
import re
from pathlib import Path

import numpy as np
import pytest

from acs5_aero.errors import AeroError
from acs5_aero.motor import Motor, load_rasp


def test_header(k360: Motor) -> None:
    assert k360.designation == "1281-K360-WH-13A"
    assert k360.diameter_m == 0.054
    assert k360.length_m == 0.236
    assert k360.propellant_mass_kg == 0.747
    assert k360.total_mass_kg == 1.232
    assert k360.burn_time_s == 3.5
    assert k360.total_impulse_ns == pytest.approx(1281, rel=0.02)


def test_curve_starts_at_origin(k360: Motor) -> None:
    assert k360.t_s[0] == 0.0
    assert k360.thrust_n[0] == 0.0


def test_thrust_zero_outside_curve(k360: Motor) -> None:
    assert k360.thrust(-1.0) == 0.0
    assert k360.thrust(3.6) == 0.0


def test_thrust_interpolates_linearly(k360: Motor) -> None:
    assert 289.25 < k360.thrust(0.0385) < 362.318
    assert k360.thrust(0.0385) == pytest.approx(289.25 + (0.0385 - 0.034) / (0.077 - 0.034) * (362.318 - 289.25))
    assert k360.thrust(0.017) == pytest.approx(289.25 / 2)


def test_propellant_mass(k360: Motor) -> None:
    assert k360.propellant_mass(0.0) == 0.747
    assert k360.propellant_mass(3.5) == 0.0
    assert k360.propellant_mass(-1.0) == 0.747
    assert k360.propellant_mass(10.0) == 0.0
    masses = [k360.propellant_mass(t) for t in np.linspace(-0.5, 4.0, 451)]
    assert all(b <= a for a, b in itertools.pairwise(masses))


def write(tmp_path: Path, text: str) -> Path:
    path = tmp_path / "motor.eng"
    path.write_text(text)
    return path


SYNTHETIC = """\
; leading comment
TEST-M1 29 100 P 0.05 0.12 ACME
0.0 50.0
; mid-curve comment
0.5 100.0 ; trailing comment
1.0 80.0
"""


def test_synthetic_file(tmp_path: Path) -> None:
    m = load_rasp(write(tmp_path, SYNTHETIC))
    assert m.designation == "TEST-M1"
    assert m.diameter_m == 0.029
    assert m.burn_time_s == 1.0
    assert m.t_s[0] == 0.0
    assert m.thrust_n[0] == 50.0
    assert m.total_impulse_ns == pytest.approx(82.5)
    assert m.thrust(0.75) == pytest.approx(90.0)
    assert m.thrust(1.0) == pytest.approx(80.0)
    assert m.thrust(1.01) == 0.0
    assert m.propellant_mass(1.0) == 0.0


def test_propellant_mass_follows_impulse(tmp_path: Path) -> None:
    m = load_rasp(write(tmp_path, SYNTHETIC))
    # I(0.5 s) = 0.5 * (50 + 100) / 2 = 37.5 Ns of 82.5 Ns total.
    assert m.propellant_mass(0.5) == pytest.approx(0.05 * (1 - 37.5 / 82.5))
    # I(0.25 s) = 0.25 * (50 + 75) / 2 = 15.625 Ns.
    assert m.propellant_mass(0.25) == pytest.approx(0.05 * (1 - 15.625 / 82.5))


def test_curve_without_t0_gets_origin(tmp_path: Path) -> None:
    m = load_rasp(write(tmp_path, "X 29 100 P 0.05 0.12 ACME\n0.5 100.0\n1.0 0.0\n"))
    assert list(m.t_s) == [0.0, 0.5, 1.0]
    assert list(m.thrust_n) == [0.0, 100.0, 0.0]
    assert m.total_impulse_ns == pytest.approx(50.0)


@pytest.mark.parametrize("t", [math.nan, math.inf, -math.inf])
def test_non_finite_time(k360: Motor, t: float) -> None:
    with pytest.raises(AeroError):
        k360.thrust(t)
    with pytest.raises(AeroError):
        k360.propellant_mass(t)


def test_missing_header(tmp_path: Path) -> None:
    path = write(tmp_path, "; no header\n0.1 10.0\n0.5 0.0\n")
    with pytest.raises(AeroError, match=re.escape(str(path))):
        load_rasp(path)


@pytest.mark.parametrize(
    "curve",
    [
        "",
        "0.0 10.0\n",
        "0.5 0.0\n1.0 0.0\n",
        "0.5 10.0\n0.5 0.0\n",
        "0.5 10.0\n0.3 0.0\n",
        "0.5 -1.0\n",
        "0.5 abc\n",
        "0.5\n",
        "-0.1 10.0\n0.5 0.0\n",
    ],
)
def test_bad_curve(tmp_path: Path, curve: str) -> None:
    path = write(tmp_path, "X 29 100 P 0.05 0.12 ACME\n" + curve)
    with pytest.raises(AeroError, match=re.escape(str(path))):
        load_rasp(path)


def test_non_numeric_header_field(tmp_path: Path) -> None:
    path = write(tmp_path, "X 29 abc P 0.05 0.12 ACME\n0.5 10.0\n")
    with pytest.raises(AeroError, match=re.escape(str(path))):
        load_rasp(path)


def test_missing_file(tmp_path: Path) -> None:
    path = tmp_path / "absent.eng"
    with pytest.raises(AeroError, match=re.escape(str(path))):
        load_rasp(path)
