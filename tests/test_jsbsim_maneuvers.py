"""Verify the optional bench through its public command."""

import json
from pathlib import Path
import subprocess
import sys

import pytest


def test_stock_jsbsim_trims_are_held_and_negative_case_is_retained(tmp_path):
    pytest.importorskip("jsbsim")
    script = Path(__file__).resolve().parents[1] / "scripts/validate_jsbsim_maneuvers.py"
    path = tmp_path / "report.json"
    subprocess.run([sys.executable, str(script), "--output", str(path)], check=True)

    report = json.loads(path.read_text())
    assert report["all_expectations_met"]
    assert report["aircraft"] == "c172p" and len(report["model_sha256"]) == 3
    level, turn, descent, negative = (report["cases"][name]
                                      for name in ("level", "turn", "descent", "steep_descent"))
    assert [row["status"] for row in (level, turn, descent, negative)] == ["held"] * 3 + ["trim_failed"]
    assert turn["mean_turn_rate_deg_s"] == pytest.approx(turn["point_mass"]["turn_rate_deg_s"], abs=0.1)
    assert descent["mean_vertical_speed_m_s"] == pytest.approx(descent["point_mass"]["vertical_speed_m_s"], abs=0.1)
    assert level["initial"]["drag_over_weight"] > 0
    assert negative["point_mass"]["extra_drag_required_over_weight"] > 0
    assert "final" not in negative


def test_stock_jsbsim_transitions_settle_and_record_descent_recovery_loss(tmp_path):
    pytest.importorskip("jsbsim")
    script = Path(__file__).resolve().parents[1] / "scripts/validate_jsbsim_maneuvers.py"
    path = tmp_path / "report.json"
    transitions = ("turn_entry", "turn_exit", "descent_recovery")
    subprocess.run([sys.executable, str(script), "--cases", *transitions, "--output", str(path)], check=True)

    report = json.loads(path.read_text())
    assert tuple(report["cases"]) == transitions
    for row in report["cases"].values():
        assert row["status"] == "settled"
        assert row["source_trim_converged"] and row["target_trim_converged"]
        assert len(row["trace"]) == 1501
        assert row["trace"][0]["time_s"] == 0 and row["trace"][-1]["time_s"] == 15
        assert 0 < row["settled_at_s"] <= 13
        for sample in row["trace"][-201:]:
            for key, limit in report["transition_settings"]["settling_limits"].items():
                assert abs(sample[key] - row["destination_request"][key]) <= limit
    recovery = report["cases"]["descent_recovery"]
    assert recovery["altitude_loss_m"] > 0 and recovery["reference_altitude_change_m"] < 0
    assert recovery["peak_lift_over_weight"] > 1
