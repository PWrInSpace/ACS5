"""ISA troposphere (ISO 2533) with Sutherland viscosity."""

import math
from dataclasses import dataclass

from acs5_aero.errors import AeroError

_T0_K = 288.15
_P0_PA = 101325.0
_LAPSE_K_PER_M = 0.0065
G0_MS2 = 9.80665
_R_AIR_JKGK = 287.05287
_GAMMA_AIR = 1.4
_SUTHERLAND_BETA = 1.458e-6
_SUTHERLAND_S_K = 110.4
_TROPOPAUSE_M = 11000.0
# ISO 2533 tabulates the troposphere down to -2 km; launch sites may lie below sea level.
_MIN_ALTITUDE_M = -2000.0
_PRESSURE_EXPONENT = G0_MS2 / (_R_AIR_JKGK * _LAPSE_K_PER_M)


@dataclass(frozen=True)
class AtmosphereState:
    temperature_k: float
    pressure_pa: float
    density_kgm3: float
    speed_of_sound_ms: float
    kinematic_viscosity_m2s: float


def isa(altitude_m: float) -> AtmosphereState:
    """ISA state at geopotential altitude [m] within the troposphere; raises AeroError outside it."""
    if not _MIN_ALTITUDE_M <= altitude_m <= _TROPOPAUSE_M:
        raise AeroError(
            f"altitude {altitude_m} m outside ISA troposphere [{_MIN_ALTITUDE_M}, {_TROPOPAUSE_M}] m"
        )
    t = _T0_K - _LAPSE_K_PER_M * altitude_m
    p = _P0_PA * (t / _T0_K) ** _PRESSURE_EXPONENT
    rho = p / (_R_AIR_JKGK * t)
    mu = _SUTHERLAND_BETA * t**1.5 / (t + _SUTHERLAND_S_K)
    return AtmosphereState(
        temperature_k=t,
        pressure_pa=p,
        density_kgm3=rho,
        speed_of_sound_ms=math.sqrt(_GAMMA_AIR * _R_AIR_JKGK * t),
        kinematic_viscosity_m2s=mu / rho,
    )


def mach_qbar(speed_ms: float, altitude_m: float) -> tuple[float, float]:
    """Mach number and dynamic pressure [Pa] of an air-relative speed at an ISA altitude."""
    state = isa(altitude_m)
    return speed_ms / state.speed_of_sound_ms, 0.5 * state.density_kgm3 * speed_ms**2
