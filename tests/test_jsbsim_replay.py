"""Exercise planning, isolated replay and rejection through the public CLI."""

import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest


def test_full_c172p_replay_and_strict_tracking_rejection(tmp_path):
    pytest.importorskip("jsbsim")
    pytest.importorskip("swarm_sim._trajectory_native")
    script = Path(__file__).resolve().parents[1] / "scripts/validate_jsbsim_replay.py"
    command = [sys.executable, str(script)]

    nominal_path = tmp_path / "nominal"
    subprocess.run([*command, "--output", str(nominal_path)], check=True)
    mission_path = nominal_path / "mission.json"
    original = mission_path.read_bytes()
    mission = json.loads(original)
    assert mission["status"] == "validated"
    assert mission["config"]["position_error"] == 12.
    nominal = json.loads((nominal_path / "replay.json").read_text())
    assert nominal["execution_validated"] and all(nominal["checks"].values())
    assert nominal["mission_sha256"] == mission["sha256"]
    assert nominal["trace"][0]["time_s"] == 0.
    assert nominal["trace"][-1]["time_s"] == nominal["horizon_s"] == 200.
    for angle in ("bank_deg", "pitch_deg", "heading_deg"):
        assert np.isfinite([sample[angle] for sample in nominal["trace"]]).all()
    assert nominal["actual_sampled_passage_s"] < 60.
    assert 6. < nominal["max_sampled_tracking_error_m"] <= 12.

    strict_path = tmp_path / "strict"
    strict = subprocess.run([*command, "--mission", str(mission_path), "--tracking-limit", "6",
                             "--output", str(strict_path)], check=False)
    assert strict.returncode == 2
    rejected = json.loads((strict_path / "replay.json").read_text())
    assert not rejected["execution_validated"]
    assert {key for key, passed in rejected["checks"].items() if not passed} == {"sampled_tracking"}
    assert rejected["trace"] == nominal["trace"]
    assert (strict_path / "mission.json").read_bytes() == original == mission_path.read_bytes()


def test_fleet_replay_uses_all_aircraft_and_reports_all_full_horizon_pairs(tmp_path):
    pytest.importorskip("jsbsim")
    pytest.importorskip("swarm_sim._trajectory_native")
    script = Path(__file__).resolve().parents[1] / "scripts/validate_jsbsim_replay.py"
    path = tmp_path / "fleet"
    subprocess.run([sys.executable, str(script), "--fleet", "--output", str(path)], check=True)

    mission = json.loads((path / "mission.json").read_text())
    report = json.loads((path / "replay.json").read_text())
    assert mission["planning_diagnostics"]["replicated_planning"]["agreed"]
    assert report["execution_validated"] and report["mission_sha256"] == mission["sha256"]
    assert report["drone_ids"] == [0, 1, 2, 3]
    assert len(report["pairs"]) == 6
    assert all(row["verified"] for row in report["pairs"])

    positions = []
    for row in report["aircraft_replays"]:
        assert row["execution_validated"]
        assert len(row["trace"]) == 10001 and row["trace"][-1]["time_s"] == 200.
        positions.append([[sample[key] for key in ("x_m", "y_m", "altitude_m")] for sample in row["trace"]])
    first_pair = report["pairs"][0]
    distances = np.linalg.norm(np.subtract(*positions[:2]), axis=1)
    assert first_pair["minimum_sampled_center_distance_m"] == pytest.approx(np.min(distances))
    assert first_pair["conditional_surface_clearance_lower_bound_m"] == pytest.approx(np.min(distances) - 13.)

    wind_path = tmp_path / "wind"
    wind_run = subprocess.run([sys.executable, str(script), "--fleet", "--mission", str(path / "mission.json"),
                               "--wind-ne", "0", "-2", "--output", str(wind_path)], check=False)
    assert wind_run.returncode == 2
    wind = json.loads((wind_path / "replay.json").read_text())
    assert wind["mission_sha256"] == report["mission_sha256"]
    assert wind["checks"] == {"individual_replays": False, "pair_separation": True}
    assert wind["wind"]["target_ned_m_s"] == [0., -2., 0.]
    for row in wind["aircraft_replays"]:
        assert row["checks"]["sampled_wind"]
        assert not row["checks"]["sampled_tracking"]
        assert row["trace"][0]["observed_wind_ned_m_s"] == pytest.approx([0., 0., 0.], abs=1e-9)
        assert row["trace"][125]["observed_wind_ned_m_s"] == pytest.approx([0., -1., 0.], abs=1e-9)
        assert row["trace"][250]["observed_wind_ned_m_s"] == pytest.approx([0., -2., 0.], abs=1e-9)
    wind_pair = wind["pairs"][0]
    assert wind_pair["conditional_surface_clearance_lower_bound_m"] == pytest.approx(
        wind_pair["minimum_sampled_center_distance_m"] - 13.04)


def test_pair_check_rejects_insufficient_between_sample_clearance(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    from validate_jsbsim_replay import DT_S, pair_separation

    times = np.array([0., DT_S])
    positions = [np.zeros((2, 3)), np.array([[21.5, 0., 0.], [20.5, 0., 0.]])]
    pair, = pair_separation(times, positions, [0, 1], [6., 6.], [50., 50.], 8., [True, True])
    assert pair["minimum_sampled_center_distance_m"] == 20.5
    assert pair["minimum_sample_time_s"] == DT_S
    assert pair["conditional_surface_clearance_lower_bound_m"] == 7.5
    assert not pair["verified"]

    pair, = pair_separation(times, positions, [0, 1], [6., 6.], [50., 50.], 8., [True, False])
    assert pair["conditional_surface_clearance_lower_bound_m"] is None
    assert not pair["verified"]
