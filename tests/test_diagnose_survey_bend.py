"""Regression tests for the offline survey-bend diagnosis."""

from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture
def diagnosis(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    import diagnose_survey_bend

    return diagnose_survey_bend


def test_onset_requires_strict_threshold_and_sample_span(diagnosis):
    clock = np.arange(8) * .1
    signal = np.array([1.1, 1., -.9, -2., -2., -2., -2., 1.])
    assert diagnosis.first_crossing(clock, signal, 1.) == 0.
    assert diagnosis.first_crossing(clock, signal, 1., .3) == pytest.approx(.3)
    assert diagnosis.first_crossing(clock, signal, 1., .4) is None


def test_diagnosis_aligns_held_heading_wrap_and_local_axes(diagnosis, tmp_path):
    north_speed = np.sqrt(44.**2 - 2.**2)
    heading = np.arcsin(-2. / 44.)
    radius = 6_378_237.
    aircraft = {
        "aircraft_id": 1,
        "model": "c172p",
        "origin": {"latitude_deg": 0., "longitude_deg": 0., "altitude_m": 100.},
        "time_s": [0., .5, 1.],
        "air_reference": [[44., heading, 0., 0.], [44., heading, 0., 0.], [44., .1, 0., .01]],
        "position_neu_m": [[0., 0., 0.], [north_speed / 2., 0., 0.], [north_speed, 0., 0.]],
    }
    plan = {
        "shape": "shallow_bend", "schema_version": 1, "frame": "local_neu_displacement",
        "air_reference_columns": ["airspeed_m_s", "air_heading_rad", "flight_path_angle_rad", "bank_rad"],
        "wind_forecast": {"velocity_xy_mps": [0., 2.]}, "aircraft": [aircraft],
    }
    plan_path = tmp_path / "plan.json"
    plan_path.write_text(json.dumps(plan))
    heading_deg = np.rad2deg(heading)
    trace = {
        "time_s": aircraft["time_s"],
        "earth_fixed_position_xyz_m": [
            [radius, 0., 0.], [radius, -1., north_speed / 2.], [radius, -3., north_speed],
        ],
        "ground_velocity_ned_m_s": [[north_speed, 0., 0.]] * 3,
        "wind_readback_ned_m_s": [[0., 2., 0.]] * 3,
        "heading_deg": [heading_deg % 360., heading_deg, heading_deg % 360.],
        "bank_deg": [0., 0., .5],
        "left_aileron_deg": [0., 0., 0.],
        "right_aileron_deg": [0., 0., 0.],
        "autopilot_aileron_command_norm": [0., 0., 0.],
    }
    replay = {
        "plan_sha256": sha256(plan_path.read_bytes()).hexdigest(),
        "schema": "swarmtraj-civilian-survey-replay-v1", "errors": [], "status": "failed",
        "aircraft": [{"aircraft_id": 1, "model": "c172p", "trace": trace, "jsbsim": {}}],
        "acceptance_limits": {"max_abs_lateral_error_m": 2., "max_timed_position_error_m": 2.},
    }
    replay_path = tmp_path / "replay.json"
    replay_path.write_text(json.dumps(replay))
    report = diagnosis.diagnose(plan_path, replay_path, 1)
    series = report["series"]
    assert series["heading_error_deg"] == pytest.approx([0., 0., 0.])
    assert series["held_heading_setpoint_deg"][2] == pytest.approx(heading_deg % 360.)
    assert series["scheduled_heading_deg"][2] == pytest.approx(np.rad2deg(.1))
    assert series["actual_air_track_deg"] == pytest.approx([heading_deg] * 3)
    assert series["actual_ground_track_deg"] == pytest.approx([0.] * 3)
    assert series["lateral_error_m"] == pytest.approx([0., -1., -3.])
    assert report["first_limit_exceedance_s"]["lateral_error_m"] == 1.
    assert report["sustained_onset_s"]["lateral_error_m"] is None
    with pytest.raises(SystemExit) as failure:
        diagnosis.main(["--plan", str(plan_path), "--replay", str(replay_path), "--output", str(plan_path)])
    assert failure.value.code == 2
    original = plan_path.read_text()
    assert json.loads(original) == plan
    plan_path.write_text(original + "\n")
    with pytest.raises(ValueError, match="frozen plan file SHA-256"):
        diagnosis.diagnose(plan_path, replay_path, 1)
