"""Solid motor thrust curve loaded from a RASP (.eng) file."""

import functools
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from acs5_aero.errors import AeroError

_HEADER_FIELDS = 7
_MM_PER_M = 1000.0


@dataclass(frozen=True, eq=False)
class Motor:
    designation: str
    diameter_m: float
    length_m: float
    propellant_mass_kg: float
    total_mass_kg: float
    t_s: NDArray[np.float64]  # starts at t = 0; thrust there is 0 unless the file lists a t = 0 point
    thrust_n: NDArray[np.float64]

    @property
    def burn_time_s(self) -> float:
        return float(self.t_s[-1])

    @functools.cached_property
    def _impulse_at_points(self) -> NDArray[np.float64]:
        segments = np.diff(self.t_s) * (self.thrust_n[:-1] + self.thrust_n[1:]) / 2
        return np.concatenate([[0.0], np.cumsum(segments)])

    @property
    def total_impulse_ns(self) -> float:
        return float(self._impulse_at_points[-1])

    def thrust(self, t: float) -> float:
        """Thrust [N] at time t [s]; zero outside [0, burn_time_s]."""
        _check_time(t)
        if not 0.0 <= t <= self.burn_time_s:
            return 0.0
        return float(np.interp(t, self.t_s, self.thrust_n))

    def _impulse(self, t: float) -> float:
        k = int(np.searchsorted(self.t_s, t, side="right")) - 1
        before = float(self._impulse_at_points[k])
        return before + (t - float(self.t_s[k])) * (float(self.thrust_n[k]) + self.thrust(t)) / 2

    def propellant_mass(self, t: float) -> float:
        """Propellant mass [kg] at time t [s], proportional to the impulse still to be delivered."""
        _check_time(t)
        if t <= 0.0:
            return self.propellant_mass_kg
        if t >= self.burn_time_s:
            return 0.0
        burnt = self._impulse(t) / self.total_impulse_ns
        return max(0.0, self.propellant_mass_kg * (1.0 - burnt))


def _check_time(t: float) -> None:
    if not math.isfinite(t):
        raise AeroError(f"motor time {t!r} is not finite")


def _positive(path: Path, lineno: int, name: str, text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        raise AeroError(f"{path}:{lineno}: {name} {text!r} is not a number") from None
    if not math.isfinite(value) or value <= 0.0:
        raise AeroError(f"{path}:{lineno}: {name} = {value!r} must be positive")
    return value


def load_rasp(path: Path) -> Motor:
    """Load a RASP motor file; raises AeroError on any problem."""
    path = Path(path)
    try:
        text = path.read_text()
    except OSError as e:
        raise AeroError(f"{path}: {e.strerror or e}") from e
    except UnicodeDecodeError as e:
        raise AeroError(f"{path}: {e}") from e

    lines = [
        (n, line.split(";", 1)[0].split()) for n, line in enumerate(text.splitlines(), start=1)
    ]
    lines = [(n, fields) for n, fields in lines if fields]
    if not lines:
        raise AeroError(f"{path}: no header line")

    n, header = lines[0]
    if len(header) != _HEADER_FIELDS:
        raise AeroError(
            f"{path}:{n}: expected a {_HEADER_FIELDS}-field header "
            f"(name diameter_mm length_mm delays propellant_kg total_kg maker), got {' '.join(header)!r}"
        )
    designation = header[0]
    diameter_m = _positive(path, n, "diameter", header[1]) / _MM_PER_M
    length_m = _positive(path, n, "length", header[2]) / _MM_PER_M
    propellant_mass_kg = _positive(path, n, "propellant mass", header[4])
    total_mass_kg = _positive(path, n, "total mass", header[5])
    if propellant_mass_kg > total_mass_kg:
        raise AeroError(
            f"{path}:{n}: propellant mass {propellant_mass_kg} exceeds total mass {total_mass_kg}"
        )

    t_s: list[float] = []
    thrust_n: list[float] = []
    for n, fields in lines[1:]:
        if len(fields) != 2:
            raise AeroError(f"{path}:{n}: expected 'time thrust', got {' '.join(fields)!r}")
        try:
            t, f = float(fields[0]), float(fields[1])
        except ValueError:
            raise AeroError(f"{path}:{n}: non-numeric point {' '.join(fields)!r}") from None
        if not (math.isfinite(t) and math.isfinite(f)) or f < 0.0:
            raise AeroError(f"{path}:{n}: invalid point ({t}, {f})")
        if t < 0.0 or (t_s and t <= t_s[-1]):
            raise AeroError(f"{path}:{n}: time {t} negative or not increasing")
        if not t_s and t > 0.0:
            # RASP curves start implicitly at (0, 0); a listed t = 0 point is a step ignition.
            t_s.append(0.0)
            thrust_n.append(0.0)
        t_s.append(t)
        thrust_n.append(f)
    if len(t_s) < 2:
        raise AeroError(f"{path}: no thrust curve points after the header")

    t_arr = np.array(t_s)
    f_arr = np.array(thrust_n)
    t_arr.flags.writeable = False
    f_arr.flags.writeable = False
    motor = Motor(
        designation=designation,
        diameter_m=diameter_m,
        length_m=length_m,
        propellant_mass_kg=propellant_mass_kg,
        total_mass_kg=total_mass_kg,
        t_s=t_arr,
        thrust_n=f_arr,
    )
    if motor.total_impulse_ns <= 0.0:
        raise AeroError(f"{path}: thrust curve has zero total impulse")
    return motor
