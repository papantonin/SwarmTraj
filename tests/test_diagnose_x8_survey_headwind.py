"""Regression checks for the single-aircraft straight-survey A/B."""

import json
import math
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]
X8_ROOT = ROOT / "results/jsbsim-models/x8-swarmtraj-v1"


def test_wind_compensation_requires_boolean(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    from replay_trajectory_controller import run_qualification_trace

    with pytest.raises(ValueError, match="wind_compensation must be a boolean"):
        run_qualification_trace("x8", "straight", "headwind", wind_compensation="false")


def test_straight_x8_headwind_comparison_archives_cause_evidence(monkeypatch, tmp_path):
    pytest.importorskip("jsbsim")
    if not (X8_ROOT / "aircraft/x8/x8.xml").is_file():
        pytest.skip("pinned offline X8 model cache unavailable")
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    from diagnose_x8_survey_headwind import run_comparison

    output = tmp_path / "comparison"
    summary = run_comparison(output, x8_root=X8_ROOT)
    assert summary["paired_inputs_verified"]
    assert not summary["all_trials_qualified"]
    calm, headwind = (summary["cases"][wind] for wind in ("calm", "headwind"))
    assert calm["off"]["qualification"]["passed"]
    assert calm["on"]["qualification"]["passed"]
    assert headwind["off"]["qualification"]["failures"]["tracking"] == ["max_timed_position_error_m"]
    assert headwind["on"]["qualification"]["passed"]

    off = headwind["off"]["diagnosis"]
    on = headwind["on"]["diagnosis"]
    first = off["first_over_position_limit"]
    peak = off["peak_position_error"]
    assert first["time_s"] == pytest.approx(9.86)
    assert peak["time_s"] == pytest.approx(23.30)
    assert first["position_error_m"] > 10.
    assert peak["position_error_m"] == pytest.approx(15.316, abs=0.01)
    assert peak["position_error_m"] == math.hypot(
        peak["longitudinal_error_m"], peak["lateral_error_m"], peak["vertical_error_m"]
    )
    assert first["measured_north_ground_speed_m_s"] < first["reference_ground_speed_m_s"]
    assert first["preceding_control"]["requested_airspeed_m_s"] < 22.
    assert on["first_over_position_limit"] is None
    assert on["peak_position_error"]["position_error_m"] == pytest.approx(5., abs=0.01)

    for enabled, mode in ((False, "off"), (True, "on")):
        case = headwind[mode]
        trace = json.loads((output / case["trace"]).read_text())
        assert trace["controller"]["settings"]["wind_compensation"] is enabled
        assert trace["samples"][0]["preceding_control"] is None
        for previous, current in zip(trace["samples"], trace["samples"][1:]):
            control = current["preceding_control"]
            assert control["time_s"] == previous["time_s"]
            if not control["throttle_clipped"]:
                assert control["throttle_demand_reconstructed"] == pytest.approx(
                    control["applied_throttle"], abs=1e-12, rel=0.
                )
        gate = case["diagnosis"]["through_scheduled_gate"]
        assert gate["upper_throttle_clipped_steps"] == 0
        assert gate["airspeed_setpoint_clipped_steps"] == 0
        assert gate["first_post_ramp_sample_reaching_reference_airspeed"]["time_s"] < 25.
        assert not gate["peak_requested_airspeed_reached"]
