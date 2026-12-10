import math
import re

import pytest
from conftest import AERO_DIR

from acs5_aero.checks import CheckReport
from acs5_aero.rocket import Rocket

AIRFRAME_H = AERO_DIR.parent.parent / "Core/Inc/config/airframe.h"


def _header_constant(name: str) -> float:
    match = re.search(rf"^\s*#define\s+{name}\s+([-+0-9.eE]+)f?\b", AIRFRAME_H.read_text(), re.MULTILINE)
    assert match, f"{name} not found in {AIRFRAME_H}"
    return float(match.group(1))


def test_nominal_passes_all_checks(nominal_report: CheckReport) -> None:
    assert nominal_report.failures == ()


def test_nominal_burnout_margin_near_two_calibres(nominal_report: CheckReport) -> None:
    assert 1.7 <= nominal_report.burnout_margin_cal <= 2.3


def test_max_deflection_matches_firmware(nominal_rocket: Rocket) -> None:
    limit_deg = math.degrees(_header_constant("AIRFRAME_MAX_DEFLECTION_RAD"))
    assert nominal_rocket.canards.max_deflection_deg == pytest.approx(limit_deg, abs=0.01)


def test_qbar_floor_matches_firmware(nominal_rocket: Rocket) -> None:
    assert nominal_rocket.mission.qbar_floor_pa == _header_constant("AIRFRAME_QBAR_FLOOR_PA")
