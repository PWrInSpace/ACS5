import re
from pathlib import Path

import pytest
from helpers import MINIMAL, NOMINAL, write_variant

from acs5_aero import cli
from acs5_aero.checks import CheckReport
from acs5_aero.export import read_aero


def test_build_nominal_writes_file(
    tmp_path: Path, nominal_report: CheckReport, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.setattr(cli, "run_checks", lambda rocket, motor: nominal_report)
    out = tmp_path / "sub/dir/nominal.aero"
    assert cli.main(["build", str(NOMINAL), "-o", str(out)]) == 0
    assert read_aero(out)["name"] == "nominal"
    stdout = capsys.readouterr().out
    assert "static margin" in stdout and "cal" in stdout
    assert "FAILED" not in stdout


def test_build_defaults_output_next_to_rocket(
    tmp_path: Path, nominal_report: CheckReport, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(cli, "run_checks", lambda rocket, motor: nominal_report)
    rocket = write_variant(NOMINAL, tmp_path)
    assert cli.main(["build", str(rocket)]) == 0
    assert read_aero(tmp_path / "rocket.aero")["name"] == "nominal"


def test_build_failing_checks_writes_nothing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.setattr(cli, "run_checks", lambda rocket, motor: _canned_report(("static margin 1.20 cal",)))
    out = tmp_path / "small.aero"
    assert cli.main(["build", str(NOMINAL), "-o", str(out)]) == 1
    assert not out.exists()
    stdout = capsys.readouterr().out
    assert "FAILED: static margin" in stdout
    assert "not written" in stdout


def test_build_over_mach_design_fails_and_removes_stale_output(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    override = "[mass_override]\ndry_mass_kg = 1.5\ndry_x_cg_m = 0.9\n\n[launch]"
    rocket = write_variant(NOMINAL, tmp_path, ("[launch]", override))
    out = tmp_path / "light.aero"
    out.write_text("stale")
    assert cli.main(["build", str(rocket), "-o", str(out)]) == 1
    assert not out.exists()
    captured = capsys.readouterr()
    assert "FAILED: nominal flight: exceeds the model limit Mach 0.8" in captured.out
    assert re.search(r"apogee above site +n/a", captured.out)
    assert f"removed stale {out}" in captured.err


def test_build_on_invalid_input_exits_2_and_removes_stale_output(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    out = tmp_path / "x.aero"
    out.write_text("stale")
    assert cli.main(["build", str(tmp_path / "missing.toml"), "-o", str(out)]) == 2
    assert not out.exists()
    stderr = capsys.readouterr().err
    assert "missing.toml" in stderr
    assert f"removed stale {out}" in stderr


def test_build_into_directory_fails_before_checks(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    assert cli.main(["build", str(NOMINAL), "-o", str(tmp_path)]) == 2
    captured = capsys.readouterr()
    assert "is a directory" in captured.err
    assert captured.out == ""


def test_report_rejects_motor_ahead_of_body_tube(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    rocket = write_variant(MINIMAL, tmp_path, ("x_aft_m = 1.80", "x_aft_m = 0.50"))
    assert cli.main(["report", str(rocket)]) == 2
    assert "motor front end" in capsys.readouterr().err


def test_report_on_missing_file_exits_2(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    assert cli.main(["report", str(tmp_path / "missing.toml")]) == 2
    captured = capsys.readouterr()
    assert "missing.toml" in captured.err
    assert captured.out == ""


def test_missing_subcommand_is_usage_error() -> None:
    with pytest.raises(SystemExit) as e:
        cli.main([])
    assert e.value.code == 2


def _canned_report(failures: tuple[str, ...]) -> CheckReport:
    return CheckReport(
        min_margin_cal=2.0,
        burnout_margin_cal=2.1,
        max_mach=0.6,
        burnout_speed_mps=190.0,
        apogee_m=1500.0,
        coast_above_floor_s=12.0,
        burnout_air_angle_deg=50.0,
        canard_trim_deg=3.5,
        body_angle_at_window_end_deg=0.0,
        time_to_vertical_s=float("nan"),
        failures=failures,
    )


@pytest.mark.parametrize(("failures", "code"), [((), 0), (("coast above qbar floor 1.00 s below 5.0 s",), 1)])
def test_report_exit_code_follows_failures(
    failures: tuple[str, ...], code: int, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.setattr(cli, "run_checks", lambda rocket, motor: _canned_report(failures))
    assert cli.main(["report", str(NOMINAL)]) == code
    stdout = capsys.readouterr().out
    assert "apogee" in stdout and "time to vertical" in stdout
    assert ("FAILED: coast" in stdout) == bool(failures)
