"""Verify paired forecasts against independently calculated wind displacement."""

import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "compare_wind_references.py"


@pytest.fixture
def forecast_record():
    return {
        "schema_version": 1,
        "frame": "world_xy",
        "units": "m/s",
        "direction": "flow_to",
        "velocity_xy_mps": [2.0, -1.0],
        "issued_at_s": -10.0,
        "valid_from_s": -5.0,
        "valid_until_s": 600.0,
        "uncertainty_mps": 0.5,
        "source": "test designation",
    }


def run_comparison(tmp_path, forecast_record, *options):
    forecast = tmp_path / "forecast.json"
    forecast.write_text(json.dumps(forecast_record), encoding="utf-8")
    output = tmp_path / "comparison.json"
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--wind-forecast", str(forecast),
         "--output", str(output), *options],
        cwd=ROOT, capture_output=True, text=True, timeout=30, check=False,
    )
    return result, output


def read_comparison(tmp_path, forecast_record, *options):
    result, output = run_comparison(tmp_path, forecast_record, *options)
    assert result.returncode == 0, result.stderr + result.stdout
    report = json.loads(output.read_text(encoding="utf-8"))
    assert report["wind_forecast"] == forecast_record
    return report


def assert_paired_references(report, model, speed, forecast_ne, tolerance):
    sample_times = np.asarray(report["time_s"])
    assert sample_times[0] == 0.0
    assert sample_times[-1] == report["duration_s"] == 3.0
    assert np.diff(sample_times) == pytest.approx(report["dt_s"] * np.ones(len(sample_times) - 1))
    assert report["injected_wind_ne_m_s"] == [0.0, 2.0]
    trial = report[model]
    position = np.asarray(trial["observed_position_neu_m"])
    observed = position[:, :2] - position[0, :2]
    assert observed == pytest.approx(sample_times[:, None] * [speed, 2.0], abs=tolerance)
    for label, (north, east) in {"calm": (0.0, 0.0), "forecast": forecast_ne}.items():
        reference = trial["references"][label]
        predicted = sample_times[:, None] * [speed + north, east]
        wind_residual = sample_times[:, None] * [-north, 2.0 - east]
        observed_residual = observed - predicted
        assert reference["assumed_wind_ne_m_s"] == [north, east]
        assert reference["wind_velocity_error_ne_m_s"] == [-north, 2.0 - east]
        assert np.asarray(reference["predicted_displacement_ne_m"]) == pytest.approx(predicted)
        assert np.asarray(reference["analytical_truth_minus_reference_ne_m"]) == pytest.approx(wind_residual)
        assert reference["final_wind_only_displacement_error_ne_m"] == pytest.approx(wind_residual[-1])
        assert np.asarray(reference["observed_minus_reference_ne_m"]) == pytest.approx(observed_residual)
        assert reference["final_observed_displacement_error_ne_m"] == pytest.approx(observed_residual[-1])
        assert reference["peak_observed_displacement_error_m"] == pytest.approx(
            np.linalg.norm(observed_residual, axis=1).max()
        )
    return trial


def test_native_forecasts_share_one_crosswind_trace(tmp_path, forecast_record):
    trials = {}
    for label, vector in {"calm": (0.0, 0.0), "matched": (0.0, 2.0), "wrong": (2.0, -1.0)}.items():
        case_dir = tmp_path / label
        case_dir.mkdir()
        record = {**forecast_record, "velocity_xy_mps": list(vector), "valid_until_s": 3.0}
        report = read_comparison(case_dir, record)
        assert "jsbsim" not in report
        trials[label] = assert_paired_references(report, "native", 12.0, vector, 1e-9)

    calm = trials["calm"]
    assert calm["references"]["calm"] == calm["references"]["forecast"]
    for trial in trials.values():
        assert trial["states"] == calm["states"]
        assert trial["observed_position_neu_m"] == calm["observed_position_neu_m"]
        assert trial["held_commands"] == calm["held_commands"]
        assert trial["references"]["calm"] == calm["references"]["calm"]
    no_forecast_error = calm["references"]["calm"]["peak_observed_displacement_error_m"]
    assert no_forecast_error == pytest.approx(6.0)
    assert trials["matched"]["references"]["forecast"]["peak_observed_displacement_error_m"] < 1e-9
    wrong_error = trials["wrong"]["references"]["forecast"]["peak_observed_displacement_error_m"]
    assert wrong_error == pytest.approx(np.hypot(-6.0, 9.0))
    assert wrong_error > no_forecast_error


def test_jsbsim_uses_eastward_wind_for_both_predictions(tmp_path, forecast_record):
    pytest.importorskip("jsbsim")
    forecast_record["velocity_xy_mps"] = [0.0, 2.0]
    report = read_comparison(tmp_path, forecast_record, "--jsbsim")
    trial = assert_paired_references(report, "jsbsim", 44.0, (0.0, 2.0), 1.0)
    wind = np.asarray(trial["wind_readback_ned_m_s"])
    assert wind.shape == (len(report["time_s"]), 3)
    assert wind == pytest.approx(np.tile([0.0, 2.0, 0.0], (len(wind), 1)), abs=1e-9)
    assert trial["references"]["forecast"]["peak_observed_displacement_error_m"] < 1.0
    assert trial["references"]["calm"]["peak_observed_displacement_error_m"] > 5.0


@pytest.mark.parametrize(
    ("field", "value", "diagnostic"),
    [
        ("schema_version", 2, "schema_version"),
        ("frame", "ned", "frame"),
        ("units", "knots", "units"),
        ("direction", "flow_from", "direction"),
        ("velocity_xy_mps", [2.0, -1.0, 3.0], "velocity_xy_mps"),
        ("velocity_xy_mps", [float("inf"), -1.0], "finite"),
        ("issued_at_s", 1.0, "designation"),
        ("valid_from_s", 1.0, "valid"),
    ],
)
def test_cli_rejects_invalid_forecast(tmp_path, forecast_record, field, value, diagnostic):
    forecast_record[field] = value
    result, output = run_comparison(tmp_path, forecast_record)
    assert result.returncode != 0
    assert diagnostic in result.stderr.lower()
    assert not output.exists()


def test_cli_rejects_forecast_expiring_during_trial(tmp_path, forecast_record):
    forecast_record["valid_until_s"] = 2.99
    result, output = run_comparison(tmp_path, forecast_record)
    assert result.returncode != 0
    assert "validity" in result.stderr.lower()
    assert "full" in result.stderr.lower()
    assert not output.exists()
