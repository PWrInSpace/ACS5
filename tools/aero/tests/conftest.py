import pytest
from helpers import K360, MINIMAL, NOMINAL

from acs5_aero.checks import CheckReport, run_checks
from acs5_aero.motor import Motor, load_rasp
from acs5_aero.rocket import Rocket, load_rocket


@pytest.fixture(scope="session")
def k360() -> Motor:
    return load_rasp(K360)


@pytest.fixture(scope="session")
def simple_rocket() -> Rocket:
    return load_rocket(MINIMAL)


@pytest.fixture(scope="session")
def nominal_rocket() -> Rocket:
    return load_rocket(NOMINAL)


@pytest.fixture(scope="session")
def nominal_motor(nominal_rocket: Rocket) -> Motor:
    return load_rasp(nominal_rocket.motor_file)


@pytest.fixture(scope="session")
def nominal_report(nominal_rocket: Rocket, nominal_motor: Motor) -> CheckReport:
    return run_checks(nominal_rocket, nominal_motor)
