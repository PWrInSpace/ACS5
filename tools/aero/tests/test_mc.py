import math
import stat
import sys
from pathlib import Path

import numpy as np
import pytest

from acs5_aero import cli, mc
from acs5_aero.errors import AeroError

FAKE_SIM = """\
import os
import sys
args = sys.argv[1:]
seed = int(args[args.index("--seed") + 1])
text = open(args[args.index("--dispersion") + 1]).read()
assert text.startswith("acs5_dispersion 1\\n")
all_pass = "FAKE_SIM_ALL_PASS" in os.environ
if seed % 7 == 0 and not all_pass:
    print("sim6dof: Mach above the aero table", file=sys.stderr)
    sys.exit(3)
burnout = int(seed % 5 != 0 or all_pass)
if not burnout:
    print("sim6dof: dispersed: burnout direction: burnout_dir_err_deg 12", file=sys.stderr)
print("saturation_frac 0.05")
for key in ("run_completed", "window_end_below_burnout", "window_end", "saturation", "gyro_bias"):
    print(f"pass_{key} 1")
print(f"pass_burnout {burnout}")
sys.exit(0 if burnout else 1)
"""


@pytest.fixture
def fake_sim(tmp_path: Path) -> Path:
    path = tmp_path / "fake_sim"
    path.write_text(f"#!{sys.executable}\n{FAKE_SIM}")
    path.chmod(path.stat().st_mode | stat.S_IXUSR)
    return path


@pytest.fixture
def aero(tmp_path: Path) -> Path:
    path = tmp_path / "model.aero"
    path.write_text("placeholder")
    return path


def _run(index: int, returncode: int, passes: dict[str, int], saturation: float = 0.1, roll: float = 2.0) -> mc.Run:
    run = mc.Run(index, index + 1, Path(f"run_{index}.disp"), returncode)
    run.values = {f"pass_{c}": str(v) for c, v in passes.items()} | {
        "saturation_frac": repr(saturation),
        "max_roll_rate_dps": repr(roll),
    }
    return run


ALL_PASS = dict.fromkeys(mc.REQUIRED, 1)


def test_sample_is_reproducible_and_in_range() -> None:
    assert mc.sample(np.random.default_rng(3)) == mc.sample(np.random.default_rng(3))
    rng = np.random.default_rng(11)
    draws = [mc.sample(rng) for _ in range(2000)]
    for key, lo, hi in (
        ("inertia_scale", 0.5, 2.0),
        ("canard_eff_scale", 0.7, 2.0),
        ("stability_shift_cal", -1.0, 1.0),
        ("roll_interaction", -0.5, 1.0),
        ("wind_mps", 0.0, 7.0),
        ("rail_tilt_deg", 0.0, 10.0),
        ("imu_delay_ms", 0.0, 4.0),
        ("canard_stall_deg", 10.0, 20.0),
        ("thrust_misalign_deg", 0.0, 0.25),
        ("tail_cant_deg", -0.25, 0.25),
        ("accel_noise_scale", 1.0, 3.0),
    ):
        values = [d[key] for d in draws]
        assert lo <= min(values) and max(values) <= hi, key
        assert max(values) - min(values) > 0.9 * (hi - lo), key
    assert all(d["gust_intensity_mps"] <= 0.2 * d["wind_mps"] + 1e-12 for d in draws)
    assert "gust_fraction" not in draws[0]
    # Log-uniform: half the inertia draws below 1.
    assert abs(np.mean([d["inertia_scale"] < 1.0 for d in draws]) - 0.5) < 0.05


def test_dispersion_text_round_trips() -> None:
    values = mc.sample(np.random.default_rng(5))
    text = mc.dispersion_text(values)
    lines = text.splitlines()
    assert lines[0] == "acs5_dispersion 1"
    assert text.endswith("\n")
    parsed = {k: float(v) for k, v in (line.split(" ") for line in lines[1:])}
    assert parsed == values


def test_evaluate_shares_and_thresholds() -> None:
    runs = [_run(k, 0, ALL_PASS) for k in range(mc.MIN_RUNS)]
    report = mc.evaluate(runs)
    assert report.ok
    assert report.shares["burnout"] == 1.0
    assert report.worst_saturation == pytest.approx(0.1)

    for k in range(30):
        runs[k] = _run(k, 1, ALL_PASS | {"burnout": 0})
    report = mc.evaluate(runs)
    assert report.shares["burnout"] == pytest.approx(0.94)
    assert report.failed == ["burnout"]

    runs = [_run(k, 0, ALL_PASS) for k in range(mc.MIN_RUNS)]
    runs[0] = _run(0, 1, ALL_PASS | {"saturation": 0}, saturation=0.3)
    report = mc.evaluate(runs)
    assert report.failed == ["saturation"]
    assert report.worst_saturation == pytest.approx(0.3)


def test_roll_rate_is_reported_not_gated() -> None:
    runs = [_run(k, 0, ALL_PASS, roll=50.0 if k < 100 else 2.0) for k in range(mc.MIN_RUNS)]
    report = mc.evaluate(runs)
    assert report.ok
    assert report.roll_above_share == pytest.approx(0.2)
    assert "20.0 %  of runs (reported, not gated)" in mc.format_report(report)


def test_plant_error_fails_every_criterion() -> None:
    runs = [_run(k, 0, ALL_PASS) for k in range(mc.MIN_RUNS)]
    runs[4] = mc.Run(4, 5, Path("run_4.disp"), mc.SIM_PLANT_ERROR)
    report = mc.evaluate(runs)
    assert set(report.failed) == {c for c, need in mc.REQUIRED.items() if need == 1.0}
    assert math.isclose(report.shares["window_end"], 1 - 1 / mc.MIN_RUNS)


def test_too_few_runs_are_exploratory() -> None:
    report = mc.evaluate([_run(k, 0, ALL_PASS) for k in range(10)])
    assert report.ok
    assert not report.gated
    text = mc.format_report(report)
    assert f"exploratory: 10 runs, not gated (the gate needs {mc.MIN_RUNS}); shares within the table" in text
    assert "Monte Carlo passed" not in text


def test_failed_runs_listing_is_capped() -> None:
    runs = [_run(k, 1, ALL_PASS | {"burnout": 0}) for k in range(mc.SHOWN_FAILED_RUNS + 5)]
    text = mc.format_report(mc.evaluate(runs))
    assert text.count("  run ") == mc.SHOWN_FAILED_RUNS
    assert "  ... 5 more in results.csv" in text


def test_input_error_and_missing_lines_are_errors() -> None:
    bad = mc.Run(0, 1, Path("run_0.disp"), mc.SIM_INPUT_ERROR, stderr="sim6dof: run_0.disp: line 2: unknown key 'x'")
    with pytest.raises(AeroError, match="unknown key"):
        mc.evaluate([bad])
    with pytest.raises(AeroError, match="no pass_ line for gyro_bias"):
        mc.evaluate([_run(0, 0, {c: 1 for c in mc.REQUIRED if c != "gyro_bias"})])
    with pytest.raises(AeroError, match="no runs"):
        mc.evaluate([])


def test_run_monte_carlo_keeps_failed_runs(fake_sim: Path, aero: Path, tmp_path: Path) -> None:
    out = tmp_path / "mc"
    out.mkdir()
    (out / "run_999.disp").write_text("stale")
    report = mc.run_monte_carlo(fake_sim, aero, runs=40, seed=9, out=out, jobs=4)
    failed = {r.index for r in report.runs if r.returncode != 0}
    assert failed
    assert {int(p.stem.split("_")[1]) for p in out.glob("run_*.disp")} == failed
    header = (out / "results.csv").read_text().splitlines()[0].split(",")
    assert header[:3] == ["run", "seed", "exit"]
    assert "disp_wind_mps" in header and "disp_gust_intensity_mps" in header
    text = mc.format_report(report)
    assert "FAILED: burnout" in text
    assert f"--seed {report.runs[min(failed)].seed}" in text
    assert "    sim6dof: dispersed: burnout direction: burnout_dir_err_deg 12" in text


def test_run_monte_carlo_is_reproducible(fake_sim: Path, aero: Path, tmp_path: Path) -> None:
    first = mc.run_monte_carlo(fake_sim, aero, runs=12, seed=4, out=tmp_path / "a", jobs=2)
    second = mc.run_monte_carlo(fake_sim, aero, runs=12, seed=4, out=tmp_path / "b", jobs=3)
    assert [r.seed for r in first.runs] == [r.seed for r in second.runs]
    for r in first.runs:
        if r.returncode != 0:
            assert r.dispersion.read_text() == (tmp_path / "b" / r.dispersion.name).read_text()


@pytest.mark.parametrize("all_pass, status", [(True, 0), (False, 1)])
def test_cli_mc_exit_status(
    fake_sim: Path,
    aero: Path,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    all_pass: bool,
    status: int,
) -> None:
    monkeypatch.setattr(mc, "MIN_RUNS", 15)
    if all_pass:
        monkeypatch.setenv("FAKE_SIM_ALL_PASS", "1")
    argv = ["mc", "--sim", str(fake_sim), "--aero", str(aero), "--runs", "15", "-o", str(tmp_path / "o")]
    assert cli.main(argv) == status
    assert ("Monte Carlo passed" in capsys.readouterr().out) == all_pass


@pytest.mark.parametrize("flag, value", [("--runs", "0"), ("--jobs", "-2"), ("--seed", "-1"), ("--runs", "x")])
def test_cli_mc_rejects_bad_counts(flag: str, value: str, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    argv = ["mc", "--sim", "s", "--aero", "a", "-o", str(tmp_path), flag, value]
    with pytest.raises(SystemExit) as exit_info:
        cli.main(argv)
    assert exit_info.value.code == 2
    assert "_count" not in capsys.readouterr().err


@pytest.mark.parametrize("missing", ["sim", "aero"])
def test_cli_mc_checks_inputs_before_drawing(
    fake_sim: Path, aero: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str], missing: str
) -> None:
    sim = tmp_path / "no_sim" if missing == "sim" else fake_sim
    model = tmp_path / "no.aero" if missing == "aero" else aero
    out = tmp_path / "o"
    argv = ["mc", "--sim", str(sim), "--aero", str(model), "--runs", "3", "-o", str(out)]
    assert cli.main(argv) == 2
    assert not out.exists()
    assert str(tmp_path / ("no_sim" if missing == "sim" else "no.aero")) in capsys.readouterr().err
