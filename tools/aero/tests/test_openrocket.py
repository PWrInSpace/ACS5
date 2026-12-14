from pathlib import Path

import pytest

from acs5_aero.barrowman import total_normal
from acs5_aero.drag import drag
from acs5_aero.mass import mass_props
from acs5_aero.motor import Motor
from acs5_aero.openrocket import OrResult, default_jar_path, run_openrocket
from acs5_aero.ork import write_ork
from acs5_aero.rocket import Rocket
from acs5_aero.trajectory import Trajectory, fly

pytestmark = pytest.mark.openrocket


@pytest.fixture(scope="session")
def jar() -> Path:
    pytest.importorskip("jpype")
    pytest.importorskip("orhelper")
    path = default_jar_path()
    if not path.is_file():
        pytest.skip(f"OpenRocket jar not found at {path} (set ACS5_OPENROCKET_JAR)")
    return path


@pytest.fixture(scope="module")
def ours(nominal_rocket: Rocket, nominal_motor: Motor) -> Trajectory:
    return fly(nominal_rocket, nominal_motor)


# OpenRocket's JVM starts once per process, so one run serves every comparison.
@pytest.fixture(scope="session")
def theirs(
    nominal_rocket: Rocket, nominal_motor: Motor, jar: Path, tmp_path_factory: pytest.TempPathFactory
) -> OrResult:
    path = tmp_path_factory.mktemp("openrocket") / "nominal.ork"
    write_ork(nominal_rocket, nominal_motor, path)
    # OpenRocket's bundled K360 has a 329 mm case but CG data for this RASP file's 236 mm motor.
    return run_openrocket(path, jar, nominal_rocket.motor_file)


def test_launch_mass_and_cg(nominal_rocket: Rocket, nominal_motor: Motor, theirs: OrResult) -> None:
    props = mass_props(nominal_rocket, nominal_motor, 0.0)
    assert theirs.mass_kg == pytest.approx(props.mass_kg, rel=0.01)
    assert theirs.x_cg_m == pytest.approx(props.x_cg_m, abs=0.005)


def test_normal_force_slope_and_cp_at_mach_0_3(nominal_rocket: Rocket, theirs: OrResult) -> None:
    normal = total_normal(nominal_rocket, 0.3)
    assert theirs.cna == pytest.approx(normal.cna_per_rad, rel=0.10)
    assert theirs.x_cp_m == pytest.approx(normal.x_cp_m, abs=0.03 * nominal_rocket.length_m)


def test_drag_coefficient_at_low_mach_and_burnout_mach(
    nominal_rocket: Rocket, nominal_motor: Motor, theirs: OrResult
) -> None:
    assert {0.1, 0.3} < set(theirs.cd_by_mach)
    for mach, cd in theirs.cd_by_mach.items():
        altitude = nominal_rocket.launch.site_altitude_m
        expected = drag(nominal_rocket, nominal_motor, mach, altitude, motor_on=False).total
        assert cd == pytest.approx(expected, rel=0.15), f"Mach {mach}"


def test_burnout_speed(ours: Trajectory, theirs: OrResult) -> None:
    assert theirs.burnout_speed_mps == pytest.approx(ours.speed_mps[ours.burnout_index], rel=0.05)


def test_apogee(nominal_rocket: Rocket, ours: Trajectory, theirs: OrResult) -> None:
    apogee = ours.altitude_m[ours.apogee_index] - nominal_rocket.launch.site_altitude_m
    assert theirs.apogee_m == pytest.approx(apogee, rel=0.10)
