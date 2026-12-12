"""Independent checks for the offline civilian survey qualification."""

import json
from pathlib import Path
import runpy
import subprocess
import sys

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "validate_survey_fleet.py"


@pytest.fixture
def evaluate_separation(monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPT.parent))
    return runpy.run_path(str(SCRIPT))["evaluate_separation"]


@pytest.fixture
def parallel_tracks():
    time = np.arange(3001) / 100
    # At the equator and prime meridian, +Z is north and +Y is east.
    first = np.column_stack((np.full_like(time, 6_378_237), np.zeros_like(time), 44 * time))
    second = first + [0., 80., 0.]
    return time, first, second


def test_parallel_ecef_tracks_clear_interval_bound(evaluate_separation, parallel_tracks):
    time, first, second = parallel_tracks
    result = evaluate_separation(time, first, time, second)
    assert result["passed"]
    assert 60 <= result["interval_lower_bound_m"] <= 80


def test_insufficient_ecef_gap_fails(evaluate_separation, parallel_tracks):
    time, first, second = parallel_tracks
    second[:, 1] = 59.
    result = evaluate_separation(time, first, time, second)
    assert not result["passed"]
    assert result["interval_lower_bound_m"] <= 59


def test_sampled_clearance_alone_cannot_pass(evaluate_separation, parallel_tracks):
    time, first, second = parallel_tracks
    second[1500:, 1] = -80.
    result = evaluate_separation(time, first, time, second)
    assert not result["passed"]
    assert result["minimum_sampled_distance_m"] == 80
    assert not result["chord_speed_check_passed"]


def test_interval_bound_can_fail_with_clear_samples(evaluate_separation, parallel_tracks):
    time, first, second = parallel_tracks
    second[:, 1] = 60.5
    result = evaluate_separation(time, first, time, second)
    assert result["minimum_sampled_distance_m"] == 60.5
    assert result["chord_speed_check_passed"]
    assert result["interval_lower_bound_m"] == pytest.approx(59.75)
    assert not result["passed"]


@pytest.mark.parametrize("prefix", [
    [0., .01, .01, .03],
    [0., .02, .01, .03],
    [0., .01, float("nan"), .03],
    [.001, .011, .021, .031],
])
def test_corrupt_or_unsynchronized_clock_is_rejected(
    evaluate_separation, parallel_tracks, prefix,
):
    time, first, second = parallel_tracks
    clock = time.copy()
    clock[:4] = prefix
    with pytest.raises(ValueError):
        evaluate_separation(time, first, clock, second)


def test_partial_clocks_cannot_qualify(evaluate_separation, parallel_tracks):
    time, first, second = parallel_tracks
    with pytest.raises(ValueError):
        evaluate_separation(time[:-1], first[:-1], time[:-1], second[:-1])


@pytest.fixture
def forecast_record():
    fixture = ROOT / "examples" / "scenarios" / "designation_wind_forecast.json"
    return json.loads(fixture.read_text(encoding="utf-8")) | {"velocity_xy_mps": [0., 2.]}


def run_cli(tmp_path, forecast_record):
    forecast = tmp_path / "forecast.json"
    forecast.write_text(json.dumps(forecast_record), encoding="utf-8")
    output = tmp_path / "fleet.json"
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--wind-forecast", str(forecast), "--output", str(output)],
        cwd=ROOT, capture_output=True, text=True, timeout=60, check=False,
    )
    report = json.loads(output.read_text(encoding="utf-8")) if output.exists() else None
    return result, report


@pytest.mark.parametrize("valid_until", [-0.5, 0.1])
def test_stale_forecast_cannot_qualify_fleet(tmp_path, forecast_record, valid_until):
    result, report = run_cli(tmp_path, forecast_record | {"valid_until_s": valid_until})
    assert result.returncode != 0
    assert "Traceback" not in result.stderr
    assert report["status"] == "technical_failure"
    assert "valid" in " ".join(report["errors"]).lower()
    assert report["aircraft"] == []
    assert report["separation"] is None


@pytest.mark.parametrize(("wind", "expected"), [
    ([0., 2.], "passed"),
    ([1., -1.], "failed"),
])
def test_actual_fleet_qualification(tmp_path, forecast_record, wind, expected):
    pytest.importorskip("jsbsim")
    forecast = forecast_record | {"velocity_xy_mps": wind}
    result, report = run_cli(tmp_path, forecast)
    assert report is not None, result.stderr
    assert report["status"] == expected, report.get("error")
    assert (result.returncode == 0) == (expected == "passed")
    assert report["wind_forecast"] == forecast
    assert report["true_wind_ne_m_s"] == [0., 2.]
    assert len(report["aircraft"]) == 2
    assert np.asarray(report["time_s"]) == pytest.approx(np.arange(3001) * .01, abs=1e-8)
    profile_path = ROOT / "examples" / "aircraft" / "c172p_jsbsim_approx.json"
    acceleration_limit = json.loads(profile_path.read_text(encoding="utf-8"))[
        "limits"
    ]["max_vertical_acceleration_m_s2"]
    positions = []
    assert report["aircraft"][0]["time_s"] == report["aircraft"][1]["time_s"]
    for aircraft in report["aircraft"]:
        assert np.asarray(aircraft["time_s"]) == pytest.approx(report["time_s"], abs=1e-8)
        xyz = np.asarray(aircraft["earth_fixed_position_xyz_m"])
        assert xyz.shape == (3001, 3)
        assert xyz[-1, 2] - xyz[0, 2] > 1200
        positions.append(xyz)
        # A surveyed meridian's signed distance follows from its longitude
        # difference and the sample's radius in the equatorial plane.
        longitude = np.arctan2(xyz[:, 1], xyz[:, 0])
        reference = np.deg2rad(aircraft["reference"]["longitude_deg"])
        lateral = np.hypot(xyz[:, 0], xyz[:, 1]) * np.sin(longitude - reference)
        assert aircraft["signed_cross_track_m"] == pytest.approx(lateral, abs=1e-7)
        peak = np.max(np.abs(lateral))
        assert aircraft["max_abs_cross_track_m"] == pytest.approx(peak)
        checks = aircraft["sampled_envelope_checks"]
        assert checks and all(checks.values())
        assert aircraft["sampled_envelope_passed"]
        velocity = np.asarray(aircraft["ground_velocity_ned_m_s"])
        observed_speed = np.linalg.norm(velocity, axis=1)
        peak_vertical_acceleration = np.max(np.abs(np.diff(velocity[:, 2]))) / .01
        assert peak_vertical_acceleration <= acceleration_limit
        wind_readback = aircraft["other_observed_samples"]["wind_readback_ned_m_s"]
        assert np.asarray(wind_readback) == pytest.approx(np.tile([0., 2., 0.], (3001, 1)))
        assert aircraft["peak_sampled_ground_speed_m_s"] == pytest.approx(observed_speed.max())
        assert observed_speed.max() < 75
        assert aircraft["sampled_ground_speed_check_passed"]
        assert aircraft["passed"] == (peak <= 10)
    delta = positions[0] - positions[1]
    distance = np.sqrt(np.einsum("ij,ij->i", delta, delta))
    separation = report["separation"]
    assert separation["sampled_distance_m"] == pytest.approx(distance)
    assert separation["minimum_sampled_distance_m"] == pytest.approx(distance.min())
    bounds = (distance[:-1] + distance[1:]) / 2 - .75
    assert separation["interval_lower_bounds_m"] == pytest.approx(bounds)
    assert separation["interval_lower_bound_m"] == pytest.approx(bounds.min())
    assert bounds.min() >= 60
    assert separation["passed"]


@pytest.mark.parametrize("failure", [
    "sampled_envelope", "missing_leg", "clock", "missing_speed", "missing_envelope", "speed",
])
def test_single_leg_cannot_qualify_fleet(monkeypatch, parallel_tracks, failure):
    monkeypatch.syspath_prepend(str(SCRIPT.parent))
    import jsbsim_survey_flight

    validate = runpy.run_path(str(SCRIPT))["validate_survey_fleet"]
    time, first, _ = parallel_tracks

    def replay(heading, longitude, wind):
        is_second = longitude > 0
        if is_second and failure == "missing_leg":
            raise RuntimeError("second leg unavailable")
        # Rotate the first track to the second strip's reference meridian.
        angle = np.deg2rad(longitude)
        xyz = first.copy()
        xyz[:, 0] *= np.cos(angle)
        xyz[:, 1] = first[:, 0] * np.sin(angle)
        envelope_passed = not (is_second and failure == "sampled_envelope")
        clock = time.copy()
        if is_second and failure == "clock":
            clock[100] = clock[99]
        checks = dict.fromkeys((
            "airspeed", "bank", "bank_rate", "flight_path", "flight_path_rate",
            "vertical_speed", "vertical_acceleration", "load", "stall_margin",
            "thrust_acceleration",
        ), True)
        checks["airspeed"] = envelope_passed
        if is_second and failure == "missing_envelope":
            del checks["load"]
        velocity = np.zeros_like(xyz)
        velocity[:, 0] = 76. if is_second and failure == "speed" else 44.
        trace = {} if is_second and failure == "missing_speed" else {
            "ground_velocity_ned_m_s": velocity,
        }
        return {
            "time_s": clock,
            "earth_fixed_position_xyz_m": xyz,
            "sampled_envelope_checks": checks,
            "sampled_envelope_passed": envelope_passed,
            "cross_track": {},
            "trace": trace,
        }

    monkeypatch.setattr(jsbsim_survey_flight, "run_survey_leg", replay)
    report = validate()
    assert report["aircraft"][0]["passed"]
    if failure in ("missing_leg", "clock", "missing_speed", "missing_envelope"):
        assert report["status"] == "technical_failure"
        assert report["aircraft"][1]["error"]
        if failure in ("missing_leg", "clock"):
            assert report["separation"] is None
    else:
        assert report["status"] == "failed"
        assert not report["aircraft"][1]["passed"]
        assert report["separation"]["passed"]
