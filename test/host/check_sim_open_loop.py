"""Cross-check sim6dof open-loop flights against the 3DOF trajectory of acs5_aero."""

import subprocess
import sys
import tempfile
from pathlib import Path
from typing import NamedTuple

from acs5_aero.mc import dispersion_text
from acs5_aero.motor import load_rasp
from acs5_aero.rocket import load_rocket
from acs5_aero.trajectory import fly


class Case(NamedTuple):
    tilt_deg: float
    headwind_mps: float


VERTICAL = Case(0.0, 0.0)
TILTED = Case(10.0, 0.0)
TILTED_WIND = Case(10.0, 10.0)
ANGLE = "burnout_air_angle_deg"
AZIMUTH = "burnout_air_azimuth_deg"
AZIMUTH_TOL_DEG = 5.0
# key -> (tolerance, relative)
TOLERANCES: dict[str, tuple[float, bool]] = {
    "rail_exit_t_s": (0.01, False),
    "burnout_speed_mps": (0.01, True),
    "apogee_m": (0.02, True),
    "apogee_t_s": (0.02, True),
}
TILTED_TOLERANCES = TOLERANCES | {ANGLE: (2.0, False)}


def run_6dof(sim: str, aero: str, tilt_deg: float, headwind_mps: float) -> dict[str, float]:
    """Open-loop sim6dof result lines as key -> value; exits on a sim6dof failure."""
    # The rail leans toward world +x and the headwind blows from there, as in fly().
    disp = dispersion_text({"rail_tilt_deg": tilt_deg, "wind_mps": headwind_mps, "wind_from_deg": 0.0})
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "case.disp"
        path.write_text(disp)
        cmd = [sim, "--aero", aero, "--open-loop", "--dispersion", str(path)]
        proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        sys.exit(f"{' '.join(cmd)}: exit {proc.returncode}\n{proc.stderr}")
    return {key: float(value) for key, value in (line.split() for line in proc.stdout.splitlines())}


def run_3dof(toml: str, tilt_deg: float, headwind_mps: float) -> dict[str, float]:
    """The same quantities from fly(); exits on a 3DOF failure."""
    rocket = load_rocket(Path(toml))
    tr = fly(rocket, load_rasp(rocket.motor_file), tilt_deg, headwind_mps)
    if tr.failure is not None:
        sys.exit(f"3DOF tilt {tilt_deg} deg, headwind {headwind_mps} m/s: {tr.failure}")
    b, a = tr.burnout_index, tr.apogee_index
    return {
        "rail_exit_t_s": float(tr.t_s[tr.rail_exit_index]),
        "burnout_speed_mps": float(tr.speed_ms[b]),
        "burnout_air_angle_deg": float(tr.air_angle_from_vertical_deg[b]),
        "apogee_m": float(tr.altitude_m[a]) - rocket.launch.site_altitude_m,
        "apogee_t_s": float(tr.t_s[a]),
    }


def main() -> int:
    sim, aero, toml = sys.argv[1:4]
    cases = (VERTICAL, TILTED, TILTED_WIND)
    six = {case: run_6dof(sim, aero, *case) for case in cases}
    three = {case: run_3dof(toml, *case) for case in cases}
    failed = False
    for case, checks in ((VERTICAL, TOLERANCES), (TILTED, TILTED_TOLERANCES)):
        for key, (tol, relative) in checks.items():
            diff = six[case][key] - three[case][key]
            bound = tol * abs(three[case][key]) if relative else tol
            ok = abs(diff) <= bound
            failed |= not ok
            print(
                f"tilt {case.tilt_deg:g} deg, headwind {case.headwind_mps:g} m/s: {key} 6dof {six[case][key]:.4f} "
                f"3dof {three[case][key]:.4f} diff {diff:+.4f} (limit {bound:.4f}) {'ok' if ok else 'MISMATCH'}"
            )

    # Zero-AoA point mass: the 3DOF turns its thrust into the wind instantly, so it only bounds the 6DOF's turn.
    calm, windy, bound = six[TILTED][ANGLE], six[TILTED_WIND][ANGLE], three[TILTED_WIND][ANGLE]
    ok = calm < windy <= bound
    failed |= not ok
    print(
        f"tilt {TILTED_WIND.tilt_deg:g} deg, headwind {TILTED_WIND.headwind_mps:g} m/s: {ANGLE} 6dof {windy:.4f} "
        f"in (6dof calm {calm:.4f}, 3dof {bound:.4f}] {'ok' if ok else 'MISMATCH'}"
    )

    # Rail and headwind both lie along world +x, so the flight path must stay in the x-z plane.
    for case in (TILTED, TILTED_WIND):
        az = six[case][AZIMUTH]
        ok = abs(az) <= AZIMUTH_TOL_DEG
        failed |= not ok
        print(
            f"tilt {case.tilt_deg:g} deg, headwind {case.headwind_mps:g} m/s: {AZIMUTH} 6dof {az:.4f} "
            f"(limit {AZIMUTH_TOL_DEG:g}) {'ok' if ok else 'MISMATCH'}"
        )
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
