import math

import pytest

from acs5_aero.atmosphere import isa
from acs5_aero.errors import AeroError


def test_sea_level() -> None:
    s = isa(0.0)
    assert s.temperature_k == pytest.approx(288.15)
    assert s.pressure_pa == pytest.approx(101325.0)
    assert s.density_kgm3 == pytest.approx(1.225, abs=0.001)
    assert s.speed_of_sound_mps == pytest.approx(340.29, abs=0.05)
    assert s.kinematic_viscosity_m2s == pytest.approx(1.46e-5, rel=0.02)


def test_1000_m() -> None:
    s = isa(1000.0)
    assert s.temperature_k == pytest.approx(281.65)
    assert s.density_kgm3 == pytest.approx(1.1117, abs=0.001)


def test_below_sea_level_site() -> None:
    assert isa(-500.0).density_kgm3 > isa(0.0).density_kgm3


@pytest.mark.parametrize("altitude_m", [12000.0, 11000.1, -2000.1, math.nan])
def test_out_of_range(altitude_m: float) -> None:
    with pytest.raises(AeroError):
        isa(altitude_m)
