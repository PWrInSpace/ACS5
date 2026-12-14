"""Command line: check a rocket design and export its .aero file."""

import argparse
import math
import sys
from collections.abc import Callable, Sequence
from pathlib import Path

from acs5_aero.barrowman import MACH_MAX
from acs5_aero.checks import MIN_COAST_S, MIN_MARGIN_CAL, WORST_TILT_DEG, WORST_WIND_MPS, CheckReport, run_checks
from acs5_aero.errors import AeroError
from acs5_aero.export import write_aero
from acs5_aero.mc import MIN_RUNS, format_report, run_monte_carlo
from acs5_aero.motor import Motor, load_rasp
from acs5_aero.rocket import Rocket, load_rocket

DEFAULT_SIM = Path("build/host-tests/test/host/sim6dof")
DEFAULT_MC_OUTPUT = Path("build/mc")


def _value(value: float, spec: str, unit: str = "") -> str:
    return "n/a" if math.isnan(value) else f"{value:{spec}}{unit}"


def _print_report(rocket: Rocket, motor: Motor, report: CheckReport) -> None:
    vertical = _value(report.time_to_vertical_s, ".2f", " s")
    if vertical == "n/a" and not math.isnan(report.body_angle_at_window_end_deg):
        vertical = "not reached"
    sections = (
        (
            f"rocket {rocket.name}, motor {motor.designation} (burn {motor.burn_time_s:.2f} s)",
            (("max Mach, both flights", _value(report.max_mach, ".3f"), f"<= {MACH_MAX}"),),
        ),
        (
            "nominal flight: vertical rail, no wind",
            (
                ("min static margin", _value(report.min_margin_cal, ".2f", " cal"), f">= {MIN_MARGIN_CAL} cal"),
                ("burnout static margin", _value(report.burnout_margin_cal, ".2f", " cal"), ""),
                ("burnout speed", _value(report.burnout_speed_mps, ".1f", " m/s"), ""),
                ("apogee above site", _value(report.apogee_m, ".0f", " m"), ""),
                ("coast above qbar floor", _value(report.coast_above_floor_s, ".2f", " s"), f">= {MIN_COAST_S} s"),
            ),
        ),
        (
            f"worst case: {WORST_TILT_DEG:g} deg rail tilt, {WORST_WIND_MPS:g} m/s headwind",
            (
                ("burnout air angle", _value(report.burnout_air_angle_deg, ".1f", " deg"), "from vertical"),
                ("canard trim alpha", _value(report.canard_trim_deg, ".2f", " deg"), "at nominal burnout"),
                ("time to vertical", vertical, "within the window"),
                ("body angle at window end", _value(report.body_angle_at_window_end_deg, ".1f", " deg"), ""),
            ),
        ),
    )
    rows = [row for _, section in sections for row in section]
    label_width = max(len(label) for label, _, _ in rows)
    value_width = max(len(value) for _, value, _ in rows)
    for heading, section in sections:
        print(heading)
        for label, value, requirement in section:
            print(f"  {label:<{label_width}}  {value:<{value_width}}  {requirement}".rstrip())
    for failure in report.failures:
        print(f"FAILED: {failure}")
    if not report.failures:
        print("all checks passed")


def _check(rocket_path: Path) -> tuple[Rocket, Motor, CheckReport]:
    rocket = load_rocket(rocket_path)
    motor = load_rasp(rocket.motor_file)
    report = run_checks(rocket, motor)
    _print_report(rocket, motor, report)
    return rocket, motor, report


def _remove_stale(output: Path) -> None:
    if output.is_file():
        output.unlink()
        print(f"removed stale {output}", file=sys.stderr)


def _build(args: argparse.Namespace) -> int:
    if args.output is None:
        args.output = args.rocket.with_suffix(".aero")
    if args.output.is_dir():
        raise AeroError(f"output {args.output} is a directory")
    try:
        rocket, motor, report = _check(args.rocket)
    except (AeroError, OSError):
        _remove_stale(args.output)
        raise
    if report.failures:
        print(f"{args.output} not written")
        _remove_stale(args.output)
        return 1
    try:
        args.output.parent.mkdir(parents=True, exist_ok=True)
    except OSError as e:
        raise AeroError(f"cannot create the output directory: {e}") from e
    write_aero(rocket, motor, args.output)
    print(f"wrote {args.output}")
    return 0


def _report(args: argparse.Namespace) -> int:
    _, _, report = _check(args.rocket)
    return 1 if report.failures else 0


def _integer(text: str, minimum: int) -> int:
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not an integer") from None
    if value < minimum:
        raise argparse.ArgumentTypeError(f"{value}: must be at least {minimum}")
    return value


def _count(text: str) -> int:
    return _integer(text, 1)


def _seed(text: str) -> int:
    return _integer(text, 0)


def _mc(args: argparse.Namespace) -> int:
    report = run_monte_carlo(args.sim, args.aero, runs=args.runs, seed=args.seed, out=args.output, jobs=args.jobs)
    print(format_report(report))
    return 0 if report.ok else 1


def main(argv: Sequence[str] | None = None) -> int:
    """Run the acs5-aero command line; returns the exit code (0 ok, 1 checks failed, 2 error)."""
    parser = argparse.ArgumentParser(
        prog="acs5-aero",
        description="Check a rocket design against the mission and export its .aero model.",
        epilog="exit status: 0 all checks passed; 1 the design fails a check, e.g. it flies above "
        f"Mach {MACH_MAX}; 2 an input is invalid or the flight leaves the model's domain. "
        "On 1 and 2 build removes a previous output file.",
    )
    commands = parser.add_subparsers(required=True, metavar="command")
    build = commands.add_parser(
        "build",
        help="check a rocket and write its .aero file",
        description="Check a rocket design and, if every check passes, write its .aero model.",
    )
    build.add_argument("rocket", type=Path, help="rocket TOML file")
    build.add_argument(
        "-o", "--output", type=Path, help=".aero file to write (default: the rocket file with .aero suffix)"
    )
    build.set_defaults(run=_build)
    report = commands.add_parser(
        "report",
        help="check a rocket and print the report",
        description="Check a rocket design and print the report; writes nothing.",
    )
    report.add_argument("rocket", type=Path, help="rocket TOML file")
    report.set_defaults(run=_report)
    mc = commands.add_parser(
        "mc",
        help="run the closed-loop Monte Carlo and check the acceptance table",
        description="Fly sim6dof over random dispersions and check the Monte Carlo acceptance table; "
        f"exit 1 when a share falls below it. Fewer than {MIN_RUNS} runs are exploratory: reported, not gated.",
    )
    mc.add_argument("--sim", type=Path, default=DEFAULT_SIM, help=f"sim6dof executable (default {DEFAULT_SIM})")
    mc.add_argument("--aero", type=Path, required=True, help="nominal .aero model")
    mc.add_argument("--runs", type=_count, default=MIN_RUNS, metavar="N", help=f"number of runs (default {MIN_RUNS})")
    mc.add_argument("--seed", type=_seed, default=1, metavar="N", help="Monte Carlo seed (default 1)")
    mc.add_argument(
        "-o",
        "--output",
        type=Path,
        default=DEFAULT_MC_OUTPUT,
        help=f"directory for results.csv and failed runs (default {DEFAULT_MC_OUTPUT})",
    )
    mc.add_argument("--jobs", type=_count, metavar="N", help="parallel runs (default: CPU count)")
    mc.set_defaults(run=_mc)
    args = parser.parse_args(argv)
    run: Callable[[argparse.Namespace], int] = args.run
    try:
        return run(args)
    except (AeroError, OSError) as e:
        print(f"acs5-aero: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
