import re
from pathlib import Path

import pytest

from acs5_aero.checks import CheckReport, run_checks
from acs5_aero.motor import Motor, load_rasp
from acs5_aero.rocket import Rocket, load_rocket

AERO_DIR = Path(__file__).parent.parent
DATA_DIR = Path(__file__).parent / "data"
MINIMAL = DATA_DIR / "minimal.toml"
NOMINAL = AERO_DIR / "rockets/nominal.toml"
K360 = AERO_DIR / "motors/Cesaroni_1281K360.eng"
G = 9.80665


def write_variant(src: Path, directory: Path, *replacements: tuple[str, str]) -> Path:
    """Copy a rocket file into directory with its motor path made absolute and each replacement applied once."""
    text = re.sub(
        r'^file = "(.+)"$',
        lambda m: f'file = "{(src.parent / m.group(1)).resolve()}"',
        src.read_text(),
        count=1,
        flags=re.MULTILINE,
    )
    for old, new in replacements:
        assert text.count(old) == 1, old
        text = text.replace(old, new)
    out = directory / "rocket.toml"
    out.write_text(text)
    return out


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
