"""Monte Carlo of closed-loop sim6dof runs over the dispersion ranges, gated on the acceptance table."""

import csv
import math
import os
import subprocess
from collections.abc import Callable, Mapping, Sequence
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
from typing import Final

import numpy as np

from acs5_aero.errors import AeroError

Sampler = Callable[[np.random.Generator], float]


def _uniform(lo: float, hi: float) -> Sampler:
    return lambda rng: float(rng.uniform(lo, hi))


def _log_uniform(lo: float, hi: float) -> Sampler:
    return lambda rng: float(math.exp(rng.uniform(math.log(lo), math.log(hi))))


AZIMUTH = _uniform(0.0, 360.0)

# Ranges of docs/design.md#monte-carlo, in the order the generator draws them.
DISPERSIONS: tuple[tuple[str, Sampler], ...] = (
    ("inertia_scale", _log_uniform(0.5, 2.0)),
    ("stability_shift_cal", _uniform(-1.0, 1.0)),
    ("canard_eff_scale", _log_uniform(0.7, 2.0)),
    ("roll_interaction", _uniform(-0.5, 1.0)),
    ("gyro_bias_x_dps", _uniform(-0.15, 0.15)),
    ("gyro_bias_y_dps", _uniform(-0.15, 0.15)),
    ("gyro_bias_z_dps", _uniform(-0.15, 0.15)),
    ("accel_noise_scale", _uniform(1.0, 3.0)),
    ("wind_mps", _uniform(0.0, 7.0)),
    ("wind_from_deg", AZIMUTH),
    ("rail_tilt_deg", _uniform(0.0, 10.0)),
    ("rail_azimuth_deg", AZIMUTH),
    ("pad_roll_deg", AZIMUTH),
    ("imu_delay_ms", _uniform(0.0, 4.0)),
    ("cd_scale", _uniform(0.85, 1.15)),
    ("canard_stall_deg", _uniform(10.0, 20.0)),
    ("thrust_misalign_deg", _uniform(0.0, 0.25)),
    ("thrust_misalign_az_deg", AZIMUTH),
    ("impulse_scale", _uniform(0.95, 1.05)),
    ("burn_time_scale", _uniform(0.95, 1.05)),
    ("tail_cant_deg", _uniform(-0.25, 0.25)),
)

# Share of runs that must pass each per-run criterion sim6dof --check-dispersed reports.
REQUIRED: Final[Mapping[str, float]] = {
    "run_completed": 1.0,
    "burnout": 0.95,
    "window_end_below_burnout": 1.0,
    "window_end": 0.95,
    "saturation": 1.0,
    "gyro_bias": 1.0,
}
MIN_RUNS: Final = 500
SHOWN_FAILED_RUNS: Final = 10
SIM_CHECK_FAILED: Final = 1
SIM_INPUT_ERROR: Final = 2
SIM_PLANT_ERROR: Final = 3
GUST_FRACTION = _uniform(0.0, 0.2)
ROLL_REPORT_DPS = 30.0  # reported, not gated: the Monte Carlo table has no roll criterion


def sample(rng: np.random.Generator) -> dict[str, float]:
    """One run's dispersion keys; gusts are a fraction of the steady wind."""
    drawn = {name: draw(rng) for name, draw in DISPERSIONS}
    drawn["gust_intensity_mps"] = GUST_FRACTION(rng) * drawn["wind_mps"]
    return drawn


def dispersion_text(values: dict[str, float]) -> str:
    """The values as an acs5_dispersion file."""
    return "acs5_dispersion 1\n" + "".join(f"{key} {value!r}\n" for key, value in values.items())


@dataclass
class Run:
    """One sim6dof run: its inputs, exit status and printed results."""

    index: int
    seed: int
    dispersion: Path
    returncode: int = 0
    values: dict[str, str] = field(default_factory=dict)
    stderr: str = ""
    drawn: dict[str, float] = field(default_factory=dict)
    command: list[str] = field(default_factory=list)

    def passed(self, criterion: str) -> bool:
        return self.values.get(f"pass_{criterion}") == "1"

    def number(self, key: str) -> float:
        try:
            return float(self.values[key])
        except (KeyError, ValueError):
            return math.nan


def sim_command(sim: Path, aero: Path, seed: int, dispersion: Path) -> list[str]:
    """The sim6dof command line of one dispersed closed-loop run."""
    return [
        str(sim),
        "--aero",
        str(aero),
        "--closed-loop",
        "--check-dispersed",
        "--seed",
        str(seed),
        "--dispersion",
        str(dispersion),
    ]


def run_sim(run: Run) -> Run:
    """Runs run.command, filling the run's exit code, result lines and stderr."""
    proc = subprocess.run(run.command, capture_output=True, text=True, check=False)
    run.returncode = proc.returncode
    run.stderr = proc.stderr
    for line in proc.stdout.splitlines():
        key, _, value = line.partition(" ")
        run.values[key] = value
    return run


@dataclass
class Report:
    """Outcome of a Monte Carlo: every run, the pass share per criterion and the verdict."""

    runs: list[Run]
    shares: dict[str, float]
    failed: list[str]
    worst_saturation: float
    roll_above_share: float

    @property
    def gated(self) -> bool:
        return len(self.runs) >= MIN_RUNS

    @property
    def ok(self) -> bool:
        return not self.failed


def evaluate(runs: Sequence[Run]) -> Report:
    """Shares of runs passing each criterion against REQUIRED; a run stopped by a plant error fails them
    all, an input error or an unknown exit status is an error."""
    if not runs:
        raise AeroError("no runs")
    for run in runs:
        if run.returncode not in (0, SIM_CHECK_FAILED, SIM_PLANT_ERROR):
            raise AeroError(f"run {run.index}: sim6dof exit {run.returncode}: {run.stderr.strip()}")
        if run.returncode != SIM_PLANT_ERROR:
            missing = [c for c in REQUIRED if f"pass_{c}" not in run.values]
            if missing:
                raise AeroError(f"run {run.index}: sim6dof reported no pass_ line for {', '.join(missing)}")
    shares = {c: sum(r.passed(c) for r in runs) / len(runs) for c in REQUIRED}
    failed = [c for c, need in REQUIRED.items() if shares[c] < need]
    saturation = [r.number("saturation_frac") for r in runs]
    worst = max((s for s in saturation if not math.isnan(s)), default=math.nan)
    roll_above = sum(r.number("max_roll_rate_dps") > ROLL_REPORT_DPS for r in runs) / len(runs)
    return Report(list(runs), shares, failed, worst, roll_above)


def _write_results(report: Report, path: Path) -> None:
    keys = sorted({k for r in report.runs for k in r.values})
    drawn = sorted({k for r in report.runs for k in r.drawn})
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run", "seed", "exit", *keys, *(f"disp_{k}" for k in drawn)])
        for r in report.runs:
            w.writerow(
                [
                    r.index,
                    r.seed,
                    r.returncode,
                    *(r.values.get(k, "") for k in keys),
                    *(r.drawn.get(k, "") for k in drawn),
                ]
            )


def format_report(report: Report) -> str:
    """The share table, the failed runs with their reasons and commands, and the verdict."""
    lines = [f"{len(report.runs)} runs"]
    for criterion, need in REQUIRED.items():
        share = report.shares[criterion]
        verdict = "ok" if share >= need else "FAILED"
        lines.append(f"  {criterion:<26} {100 * share:6.1f} %  (>= {100 * need:g} %)  {verdict}")
    lines.append(f"  {'worst canard saturation':<26} {report.worst_saturation:6.3f}    of the window")
    roll = f"roll rate above {ROLL_REPORT_DPS:g} deg/s"
    lines.append(f"  {roll:<26} {100 * report.roll_above_share:6.1f} %  of runs (reported, not gated)")
    bad = [r for r in report.runs if r.returncode != 0]
    if bad:
        lines.append(f"{len(bad)} runs did not pass every criterion:")
        for r in bad[:SHOWN_FAILED_RUNS]:
            lines.append(f"  run {r.index} (exit {r.returncode}): {' '.join(r.command)}")
            lines.extend(f"    {reason}" for reason in r.stderr.splitlines())
        if len(bad) > SHOWN_FAILED_RUNS:
            lines.append(f"  ... {len(bad) - SHOWN_FAILED_RUNS} more in results.csv")
    lines.extend(f"FAILED: {reason}" for reason in report.failed)
    if not report.gated:
        verdict = "shares within the table" if report.ok else "shares below the table"
        lines.append(f"exploratory: {len(report.runs)} runs, not gated (the gate needs {MIN_RUNS}); {verdict}")
    elif report.ok:
        lines.append("Monte Carlo passed")
    return "\n".join(lines)


def run_monte_carlo(sim: Path, aero: Path, *, runs: int, seed: int, out: Path, jobs: int | None = None) -> Report:
    """Draws runs dispersions from seed, flies them in parallel, writes results.csv to out and keeps
    the dispersion files of failed runs there."""
    if runs < 1:
        raise AeroError(f"runs {runs}: at least 1")
    if not (sim.is_file() and os.access(sim, os.X_OK)):
        raise AeroError(f"{sim}: not an executable sim6dof (build it with the host preset)")
    if not aero.is_file():
        raise AeroError(f"{aero}: no such .aero model (write it with acs5-aero build)")
    out.mkdir(parents=True, exist_ok=True)
    for stale in out.glob("run_*.disp"):
        stale.unlink()
    root = np.random.SeedSequence(seed)
    dispersion_seq, sensor_seq = root.spawn(2)
    rng = np.random.default_rng(dispersion_seq)
    sensor_seeds = np.random.default_rng(sensor_seq).integers(1, 2**32, size=runs)
    planned = []
    for k in range(runs):
        path = out / f"run_{k}.disp"
        drawn = sample(rng)
        path.write_text(dispersion_text(drawn))
        run_seed = int(sensor_seeds[k])
        planned.append(Run(k, run_seed, path, drawn=drawn, command=sim_command(sim, aero, run_seed, path)))
    with ThreadPoolExecutor(max_workers=jobs or os.cpu_count() or 1) as pool:
        done = list(pool.map(run_sim, planned))
    report = evaluate(done)
    _write_results(report, out / "results.csv")
    for r in done:
        if r.returncode == 0:
            r.dispersion.unlink()
    return report
