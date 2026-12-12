import json
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture
def qualify(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    import qualify_trajectory_controller

    return qualify_trajectory_controller


def synthetic_trace(qualify, wind_case="calm", speed=20.0):
    times = np.linspace(0.0, 30.0, 1501)
    reference = np.column_stack((speed * times, np.zeros((times.size, 2))))
    wind = qualify.expected_wind(wind_case, times)
    samples = [
        {
            "time_s": float(time),
            "actual_position_neu_m": position.tolist(),
            "reference_position_neu_m": [0.0, 999.0, 0.0],
            "commanded_wind_ned_m_s": vector.tolist(),
            "observed_wind_ned_m_s": vector.tolist(),
            "actual_airspeed_m_s": speed,
            "actual_bank_deg": 0.0,
            "actual_vertical_speed_m_s": 0.0,
            "actual_thrust_over_weight": 0.05,
            "actual_lift_over_weight": 1.0,
        }
        for time, position, vector in zip(times, reference, wind, strict=True)
    ]
    return {"reference": {"time_s": times.tolist(), "position_neu_m": reference.tolist()}, "samples": samples}


def score(qualify, trace, wind_case="calm"):
    return qualify.score_trace(trace, wind_case, qualify.model_envelope("x8"))


def test_uses_separate_reference_and_interpolates_crossing_after_scheduled_time(qualify):
    trace = synthetic_trace(qualify)
    for sample in trace["samples"]:
        sample["actual_position_neu_m"][0] -= 0.3
    result = score(qualify, trace)
    assert result["passed"]
    assert result["gate"]["crossing"]["time_s"] == pytest.approx(25.015)
    assert result["metrics"]["max_timed_position_error_m"] == pytest.approx(0.3)


@pytest.mark.parametrize(
    ("along_offset", "lateral_offset", "expected"),
    [
        (21.0, 11.0, ["premature_crossing", "off_gate_crossing"]),
        (-21.0, 0.0, ["late_crossing"]),
        (-110.0, 0.0, ["missing_forward_crossing"]),
        (0.0, 11.0, ["off_gate_crossing"]),
    ],
)
def test_timing_and_tracking_failures_are_retained(qualify, along_offset, lateral_offset, expected):
    trace = synthetic_trace(qualify)
    for sample in trace["samples"]:
        point = sample["actual_position_neu_m"]
        point[0] += along_offset
        point[1] += lateral_offset
    result = score(qualify, trace)
    assert not result["passed"]
    assert result["failures"]["timing"] == expected
    assert "max_timed_position_error_m" in result["failures"]["tracking"]


def test_first_forward_crossing_skips_touch_and_reverse(qualify):
    clock = np.arange(8.0)
    positions = np.column_stack(([-2.0, 0.0, -2.0, 2.0, -2.0, -1.0, 1.0, 2.0],
                                 np.linspace(0.0, 7.0, 8), np.zeros(8)))
    crossing = qualify.first_forward_crossing(clock, positions, np.zeros(3), np.array([1.0, 0.0, 0.0]))
    assert crossing["time_s"] == 2.5
    assert crossing["radial_error_m"] == 2.5


def test_gate_normal_uses_incoming_reference_tangent(qualify):
    trace = synthetic_trace(qualify)
    for point, sample in zip(trace["reference"]["position_neu_m"], trace["samples"], strict=True):
        point[:] = [0.0, point[0], 0.0]
        sample["actual_position_neu_m"] = [0.0, point[1] + 2.0, 0.0]
    result = score(qualify, trace)
    assert result["gate"]["normal_neu"] == [0.0, 1.0, 0.0]
    assert result["gate"]["crossing"]["time_s"] == pytest.approx(24.9)
    assert result["passed"]


def test_full_horizon_tracking_includes_after_crossing(qualify):
    trace = synthetic_trace(qualify)
    trace["samples"][-1]["actual_position_neu_m"][1] = 1.1
    result = score(qualify, trace)
    assert result["failures"]["tracking"] == ["max_final_interval_lateral_error_m"]
    assert result["failures"]["timing"] == []


def test_wind_and_envelope_are_independent_of_replay_checks(qualify):
    trace = synthetic_trace(qualify, "steady_east")
    trace["checks"] = {"sampled_wind": True}
    trace["envelope"] = {"passed": True}
    trace["samples"][0]["observed_wind_ned_m_s"][1] = 0.02
    trace["samples"][1]["actual_bank_deg"] = 31.0
    result = score(qualify, trace, "steady_east")
    assert "max_wind_readback_error_m_s" in result["failures"]["wind"]
    assert {"bank_deg", "bank_rate_deg_s"} <= set(result["failures"]["envelope"])
    assert result["failures"]["tracking"] == []


def test_missing_clock_and_nonfinite_wind_fail_closed(qualify):
    trace = synthetic_trace(qualify)
    del trace["samples"][-1]["time_s"]
    trace["samples"][0]["observed_wind_ned_m_s"][1] = float("nan")
    result = score(qualify, trace)
    assert not result["passed"]
    assert result["gate"] is None
    assert result["failures"]["technical"][0].startswith("sample_clock_invalid")
    assert result["failures"]["wind"][0].startswith("wind_evidence_invalid")


def test_campaign_archives_all_outcomes_and_frozen_limits(qualify, monkeypatch, tmp_path):
    output = tmp_path / "campaign"
    called = []

    def run(model, shape, wind_case, *, x8_root):
        assert (output / "limits.json").is_file()
        assert x8_root == tmp_path
        called.append((model, shape, wind_case))
        if len(called) == 1:
            raise RuntimeError("simulator startup failed")
        speed = 44.0 if model == "c172p" else 20.0
        trace = synthetic_trace(qualify, wind_case, speed)
        if len(called) == 2:
            del trace["reference"]
            trace["samples"][0]["observed_wind_ned_m_s"][0] = float("inf")
        return trace

    monkeypatch.setattr(qualify.replay, "run_qualification_trace", run)
    code = qualify.main(["--output-dir", str(output), "--x8-root", str(tmp_path)])
    assert code == 1
    summary = json.loads((output / "summary.json").read_text())
    assert len(set(called)) == summary["case_count"] == 16
    assert summary["failed_count"] == 2
    assert summary["cases"][0]["failures"]["technical"] == ["RuntimeError: simulator startup failed"]
    for case in summary["cases"]:
        assert (output / case["evidence"]).is_file()
    evidence = json.loads((output / summary["cases"][1]["evidence"]).read_text())
    assert evidence["trace"]["samples"][0]["observed_wind_ned_m_s"][0] is None
