"""The configurable replay selects models and profiles without planner changes."""

from dataclasses import replace
import json
from pathlib import Path
import subprocess
import sys

import pytest


ROOT = Path(__file__).resolve().parents[1]
BINDINGS = ROOT / "examples/scenarios/jsbsim_c172_mix_bindings.json"
REPLAY = ROOT / "scripts/validate_jsbsim_replay.py"


def test_bindings_reject_wrong_plan_profile_and_modified_model(monkeypatch, tmp_path):
    jsbsim = pytest.importorskip("jsbsim")
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    from jsbsim_aircraft_bindings import load_bindings
    from validate_jsbsim_replay import ADAPTERS, PROFILE_PATH, load_aircraft_profile

    profiles = {0: load_aircraft_profile(PROFILE_PATH.with_name("c172r_jsbsim_approx.json")),
                1: load_aircraft_profile(PROFILE_PATH)}
    stock = Path(jsbsim.get_default_root_dir())
    assert [binding.model for binding in load_bindings(BINDINGS, stock, profiles, ADAPTERS).values()] == ["c172r", "c172p"]
    with pytest.raises(ValueError, match="different planning profile"):
        load_bindings(BINDINGS, stock, dict.fromkeys(profiles, profiles[1]), ADAPTERS)
    record = json.loads(BINDINGS.read_text())
    record["aircraft"][0]["assets"]["aircraft/c172r/c172r.xml"] = "0" * 64
    bad = tmp_path / "bindings.json"
    bad.write_text(json.dumps(record))
    with pytest.raises(ValueError, match="asset hash mismatch"):
        load_bindings(bad, stock, profiles, ADAPTERS)


def test_new_model_replays_in_a_mixed_archive(monkeypatch, tmp_path):
    pytest.importorskip("jsbsim")
    pytest.importorskip("swarm_sim._trajectory_native")
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    from swarm_sim.trajectory2d import Config, Snapshot, plan_mission
    from swarm_sim.trajectory2d.planning import mission_document
    from validate_jsbsim_replay import PROFILE_PATH, demo_mission, load_aircraft_profile

    c172r = load_aircraft_profile(PROFILE_PATH.with_name("c172r_jsbsim_approx.json"))
    c172p = load_aircraft_profile(PROFILE_PATH)
    example, base, _ = demo_mission(c172p)
    first, = (Snapshot(**row) for row in example["snapshots"])
    second = replace(first, drone_id=1, state=(840., -575., *first.state[2:]))
    config = Config(
        target=base.target, target_altitude=base.target_altitude, target_radius=base.target_radius,
        position_error=base.position_error, horizon=base.horizon, descent_angle_deg=base.descent_angle_deg,
        approach_routing=base.approach_routing, max_extra_loiter=base.max_extra_loiter,
        planning_strategy=base.planning_strategy, initial_candidates=6, aircraft_profiles=((0, c172r), (1, c172p)),
    )
    snapshots = (first, second)
    result = plan_mission(snapshots, config)
    assert result.validated
    path = tmp_path / "mission.json"
    path.write_text(json.dumps(mission_document(result, config, snapshots)))
    output = tmp_path / "replay"
    subprocess.run([sys.executable, str(REPLAY), "--fleet", "--mission", str(path),
                    "--bindings", str(BINDINGS), "--output", str(output)], check=True)
    report = json.loads((output / "replay.json").read_text())
    assert report["execution_validated"]
    assert [row["model"] for row in report["aircraft_bindings"]] == ["c172r", "c172p"]
    assert report["pairs"][0]["verified"]

    baseline_bindings = json.loads(BINDINGS.read_text())
    for aircraft in baseline_bindings["aircraft"]:
        aircraft["settings"].pop("roll_rate_feedforward")
    baseline = tmp_path / "baseline-bindings.json"
    baseline.write_text(json.dumps(baseline_bindings))
    baseline_output = tmp_path / "baseline-replay"
    subprocess.run([sys.executable, str(REPLAY), "--fleet", "--mission", str(path),
                    "--bindings", str(baseline), "--output", str(baseline_output)], check=True)
    reference = json.loads((baseline_output / "replay.json").read_text())
    assert reference["mission_sha256"] == report["mission_sha256"]
    for before, after in zip(reference["aircraft_replays"], report["aircraft_replays"], strict=True):
        assert after["max_sampled_tracking_error_m"] < before["max_sampled_tracking_error_m"]
        assert after["tracking_limit_m"] == before["tracking_limit_m"]
        assert after["checks"]["sampled_passage"] and after["checks"]["sampled_bank_rate"]

    old_settings = json.loads(BINDINGS.read_text())
    old_settings["aircraft"][0]["settings"]["climb_command_fraction"] = 0.60
    old_binding = tmp_path / "old-climb-binding.json"
    old_binding.write_text(json.dumps(old_settings))
    wind_command = [sys.executable, str(REPLAY), "--drone-id", "0", "--mission", str(path),
                    "--wind-ne", "1", "0", "--bindings"]
    windy_before = tmp_path / "wind-before"
    rejected = subprocess.run([*wind_command, str(old_binding), "--output", str(windy_before)], check=False)
    assert rejected.returncode == 2
    windy_after = tmp_path / "wind-after"
    subprocess.run([*wind_command, str(BINDINGS), "--output", str(windy_after)], check=True)
    before, after = (json.loads((folder / "replay.json").read_text()) for folder in (windy_before, windy_after))
    assert before["mission_sha256"] == after["mission_sha256"] == report["mission_sha256"]
    assert not before["checks"]["sampled_vertical_speed"]
    assert after["execution_validated"]
    assert after["maximum_sampled_vertical_speed_m_s"] <= 3. < before["maximum_sampled_vertical_speed_m_s"]
    peak = max(before["trace"], key=lambda row: row["vertical_speed_m_s"])
    assert peak["applied_vertical_speed_setpoint_estimate_m_s"] < 3.
    assert peak["reference_vertical_speed_m_s"] <= 3.
