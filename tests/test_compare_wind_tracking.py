"""Verify the paired offline C172P ground-line tracking experiment."""

import json
import math
from pathlib import Path
import runpy
import subprocess
import sys

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "compare_wind_tracking.py"


@pytest.fixture
def instrumented_replay(monkeypatch):
    jsbsim = pytest.importorskip("jsbsim")
    runs = []

    class ObservedPlant(jsbsim.FGFDMExec):
        def __init__(self, *args, **kwargs):
            self.steps = []
            runs.append(self.steps)

        def run(self):
            initial_velocity = None
            if not self.steps:
                initial_velocity = tuple(self[f"velocities/v-{axis}-fps"] for axis in ("north", "east", "down"))
            accepted = super().run()
            if accepted:
                # Read native properties independently of the comparison's report.
                self.steps.append({
                    "time": self.get_sim_time(),
                    "initial_velocity": initial_velocity,
                    "altitude": self["position/h-sl-ft"],
                    "ecef": tuple(self[f"position/ecef-{axis}-ft"] for axis in "xyz"),
                    "wind": tuple(
                        self[f"atmosphere/total-wind-{axis}-fps"]
                        for axis in ("north", "east", "down")
                    ),
                    "velocity": tuple(
                        self[f"velocities/v-{axis}-fps"]
                        for axis in ("north", "east", "down")
                    ),
                    "airspeed": self["velocities/vtrue-fps"],
                    "controller": tuple(
                        self[name] for name in (
                            "ap/heading_hold", "ap/altitude_hold",
                            "ap/altitude_setpoint", "fcs/throttle-cmd-norm",
                        )
                    ),
                    "heading_setpoint": self["ap/heading_setpoint"],
                    "aileron_command": self["ap/aileron_cmd"],
                    "elevator_command": self["ap/elevator_cmd"],
                })
            return accepted

    monkeypatch.setattr(jsbsim, "FGFDMExec", ObservedPlant)
    monkeypatch.syspath_prepend(str(SCRIPT.parent))
    return runpy.run_path(str(SCRIPT)), runs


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
        "source": "QA designation",
    }


def comparison_args(tmp_path, forecast_record):
    forecast = tmp_path / "forecast.json"
    forecast.write_text(json.dumps(forecast_record), encoding="utf-8")
    output = tmp_path / "comparison.json"
    return ["--wind-forecast", str(forecast), "--output", str(output)], output


def run_comparison(tmp_path, forecast_record, *, hide_jsbsim=False):
    args, output = comparison_args(tmp_path, forecast_record)
    if hide_jsbsim:
        # Exercise the installed-dependency failure path without changing the environment.
        command = [
            "-c",
            "import runpy, sys; sys.modules['jsbsim'] = None; "
            "sys.argv.pop(0); sys.path.insert(0, 'scripts'); "
            "runpy.run_path(sys.argv[0], run_name='__main__')",
            str(SCRIPT),
        ]
    else:
        command = [str(SCRIPT)]
    result = subprocess.run(
        [sys.executable, *command, *args],
        cwd=ROOT, capture_output=True, text=True, timeout=60, check=False,
    )
    return result, output


def test_stale_forecast_fails_before_replay(tmp_path, forecast_record):
    forecast_record["valid_until_s"] = -0.5
    result, output = run_comparison(tmp_path, forecast_record)
    assert result.returncode != 0
    assert "valid" in result.stderr.lower()
    assert "Traceback" not in result.stderr
    assert not output.exists()


def test_forecast_expiring_during_replay_fails(tmp_path, forecast_record):
    forecast_record["valid_until_s"] = 0.001
    result, output = run_comparison(tmp_path, forecast_record)
    assert result.returncode != 0
    assert "valid" in result.stderr.lower()
    assert "Traceback" not in result.stderr
    assert not output.exists()


@pytest.mark.parametrize(("field", "value"), [("units", "knots"), ("direction", "flow_from")])
def test_ambiguous_wind_units_or_direction_fail(tmp_path, forecast_record, field, value):
    forecast_record[field] = value
    result, output = run_comparison(tmp_path, forecast_record)
    assert result.returncode != 0
    assert field in result.stderr.lower()
    assert not output.exists()


def test_unavailable_jsbsim_reports_dependency_failure(tmp_path, forecast_record):
    result, output = run_comparison(tmp_path, forecast_record, hide_jsbsim=True)
    assert result.returncode != 0
    assert "jsbsim" in result.stderr.lower()
    assert "Traceback" not in result.stderr
    assert not output.exists()


def assert_case_scoring(report, case):
    trace = case["trace"]
    time = np.asarray(trace["time_s"])
    altitude = np.asarray(trace["altitude_m"])
    origin, *positions = np.asarray(trace["earth_fixed_position_xyz_m"])
    # At the equator and prime meridian, ECEF +Z is north and +Y is east.
    initial_neu = [0., 0., altitude[0]]
    expected_position = np.vstack((
        initial_neu,
        [[z - origin[2], y - origin[1], h] for (_, y, z), h in zip(positions, altitude[1:], strict=True)],
    ))
    assert np.asarray(case["actual_position_neu_m"]) == pytest.approx(expected_position, abs=1e-8)

    line = report["ground_line"]
    assert case["peak_absolute_altitude_error_m"] == pytest.approx(
        np.max(np.abs(altitude - line["origin_neu_m"][2]))
    )
    east_error = expected_position[:, 1] - line["origin_neu_m"][1]
    abs_error = np.abs(east_error)
    assert case["signed_cross_track_m"] == pytest.approx(east_error, abs=1e-8)
    assert case["cross_track"] == pytest.approx({
        "rms_m": np.sqrt(east_error @ east_error / len(east_error)),
        "p95_absolute_m": np.percentile(abs_error, 95),
        "peak_absolute_m": np.max(abs_error),
        "peak_time_s": time[np.argmax(abs_error)],
        "final_signed_m": east_error[-1],
    }, abs=1e-8)


@pytest.mark.parametrize("wind_ne", [(0., 0.), (0., 2.), (2., -1.)])
def test_cases_are_separately_propagated_under_shared_conditions(
    tmp_path, forecast_record, instrumented_replay, wind_ne,
):
    script, simulations = instrumented_replay
    forecast_record["velocity_xy_mps"] = list(wind_ne)
    args, output = comparison_args(tmp_path, forecast_record)
    exit_code = script["main"](args)
    report = json.loads(output.read_text(encoding="utf-8"))
    assert report["status"] == "completed", report.get("error", report["cases"].keys())
    assert report["wind_forecast"] == forecast_record
    assert report["jsbsim"]["aircraft"] == "c172p"
    assert report["injected_wind_ned_m_s"] == [0., 2., 0.]
    times = np.asarray(report["time_s"])
    dt = report["dt_s"]
    assert times[0] == 0.
    assert times[-1] == report["duration_s"]
    assert np.diff(times) == pytest.approx(np.full(len(times) - 1, dt))
    speed = report["trim_request"]["airspeed_m_s"]
    altitude = report["trim_request"]["altitude_m"]
    line = report["ground_line"]
    assert line["origin_neu_m"] == [0., 0., altitude]
    assert line["direction_neu"] == [1., 0., 0.]
    assert np.asarray(line["nominal_samples_neu_m"]) == pytest.approx(
        np.column_stack((times * speed, np.zeros_like(times), np.full_like(times, altitude)))
    )
    assert len(simulations) == 2
    baseline, forecast = (report["cases"][name] for name in ("baseline", "forecast"))
    assert baseline["trace"].keys() == forecast["trace"].keys()
    assert all(baseline["trace"][key][0] == forecast["trace"][key][0] for key in baseline["trace"])
    assert baseline["heading_setpoint_deg"] == 0.
    heading_rad = math.radians(forecast["heading_setpoint_deg"])
    assert speed * math.sin(heading_rad) + wind_ne[1] == pytest.approx(0., abs=1e-10)
    assert speed * math.cos(heading_rad) + wind_ne[0] > 0.
    controllers = []
    for case, steps in zip((baseline, forecast), simulations, strict=True):
        assert case["status"] == "completed", case.get("error")
        assert case["altitude_setpoint_m"] == altitude
        trace = case["trace"]
        assert trace["time_s"] == pytest.approx(times, abs=1e-8)
        assert len(steps) == len(times) - 1
        assert trace["ground_velocity_ned_m_s"][0] == pytest.approx(
            0.3048 * np.array(steps[0]["initial_velocity"]), abs=1e-9
        )
        native_time = np.array([row["time"] for row in steps])
        assert native_time - native_time[0] + dt == pytest.approx(times[1:], abs=1e-8)
        for field, raw in (
            ("airspeed_m_s", "airspeed"), ("altitude_m", "altitude"),
            ("earth_fixed_position_xyz_m", "ecef"),
            ("ground_velocity_ned_m_s", "velocity"), ("wind_readback_ned_m_s", "wind"),
        ):
            expected = 0.3048 * np.array([row[raw] for row in steps])
            assert np.asarray(trace[field][1:]) == pytest.approx(expected, abs=1e-9)
        for axis in ("aileron", "elevator"):
            assert trace[f"autopilot_{axis}_command_norm"][1:] == pytest.approx(
                np.array([row[f"{axis}_command"] for row in steps])
            )
        assert np.asarray(trace["wind_readback_ned_m_s"]) == pytest.approx(
            np.tile([0., 2., 0.], (len(times), 1)), abs=1e-9
        )
        assert [row["heading_setpoint"] for row in steps] == pytest.approx(
            np.full(len(steps), case["heading_setpoint_deg"])
        )
        settings = np.array([row["controller"] for row in steps])
        assert settings[:, :3] == pytest.approx(np.tile([1., 1., altitude / 0.3048], (len(steps), 1)))
        assert settings[:, 3] == pytest.approx(np.full(len(steps), settings[0, 3]))
        controllers.append(settings)
        assert_case_scoring(report, case)
        assert_envelope(report, case)
    assert controllers[0] == pytest.approx(controllers[1])
    if wind_ne == (0., 0.):
        assert baseline == forecast
    else:
        assert baseline["trace"]["autopilot_aileron_command_norm"] != (
            forecast["trace"]["autopilot_aileron_command_norm"]
        )
    assert report["forecast_minus_baseline_cross_track"] == pytest.approx({
        metric: forecast["cross_track"][metric] - baseline["cross_track"][metric]
        for metric in ("rms_m", "p95_absolute_m", "peak_absolute_m")
    })
    # A completed experiment may retain envelope failures from either replay.
    assert exit_code == 0


def assert_envelope(report, case):
    checks = case["sampled_envelope_checks"]
    assert checks
    assert case["sampled_envelope_passed"] == all(checks.values())
    velocity = np.asarray(case["trace"]["ground_velocity_ned_m_s"])
    max_vertical_acceleration = np.max(np.abs(np.diff(velocity[:, 2]))) / report["dt_s"]
    profile = json.loads(
        (ROOT / "examples/aircraft/c172p_jsbsim_approx.json").read_text(encoding="utf-8")
    )
    assert report["envelope_profile"]["profile"] == profile
    maximum = profile["limits"]["max_vertical_acceleration_m_s2"]
    assert case["peak_absolute_vertical_acceleration_m_s2"] == pytest.approx(max_vertical_acceleration)
    assert checks["vertical_acceleration"] == (max_vertical_acceleration <= maximum)
