"""Regression checks for the staged offline flight experiments."""

from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("fleet_size", [1, 2])
def test_generated_progression_report_loads_in_viewer(monkeypatch, tmp_path, fleet_size):
    jsbsim = pytest.importorskip("jsbsim")
    pytest.importorskip("swarm_sim._trajectory_native")
    model = ROOT / "results/jsbsim-models/rascal110"
    if not (model / "LICENSE").exists():
        pytest.skip("optional Rascal model fixture has not been fetched")
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import validate_jsbsim_progression as campaign
    from view_jsbsim_replay import load_tracks

    campaign.verify_model(model, download=False)
    trim, check = campaign.solve_trim(jsbsim, model)
    assert check["verified"]
    rascal = campaign.load_aircraft_profile(campaign.RASCAL_PROFILE)
    c172 = campaign.load_aircraft_profile(campaign.PROFILE_PATH)
    snapshots, config = campaign.fixtures(rascal, c172, fleet_size)
    result = campaign.plan_mission(snapshots, config)
    assert result.validated
    replay = campaign.run_replay(jsbsim, Path(jsbsim.get_default_root_dir()), model, trim, rascal,
                                 config, result.plans, campaign.CASES["calm"])
    assert replay["execution_validated"]
    mission = campaign.mission_document(result, config, snapshots,
                                        aircraft_profile=rascal if fleet_size == 1 else None)
    report = {"mission_sha256": mission["sha256"], **replay}
    path = tmp_path / "replay.json"
    campaign.save(path, report)
    tracks = load_tracks(path)
    ids = [snapshot.drone_id for snapshot in snapshots]
    assert [track.drone_id for track in tracks] == ids
    assert [track.model for track in tracks] == ["rascal110", "c172p"][:fleet_size]
    assert [binding["profile_sha256"] for binding in report["aircraft_bindings"]] == [
        profile.sha256 for profile in (rascal, c172)[:fleet_size]
    ]
    assert report["dt_s"] == campaign.DT_S
    assert report["horizon_s"] == config.horizon
    assert all(track.times[-1] == config.horizon for track in tracks)
    assert [track.drone_id for track in load_tracks(path, ids[-1])] == ids[-1:]

    historical = {key: value for key, value in report.items()
                  if key not in {"schema", "drone_id", "aircraft_bindings", "dt_s", "horizon_s", "jsbsim_version", "wind"}}
    adapted = campaign.historical_view_report(historical, mission)
    assert set(adapted) - set(historical) == ({"schema", "drone_id"} if fleet_size == 1 else {"schema"})
    assert all(adapted[key] is value for key, value in historical.items())
    with pytest.raises(ValueError, match="matching, intact mission"):
        campaign.historical_view_report({**historical, "mission_sha256": "wrong"}, mission)
    historical_path = tmp_path / "historical-view.json"
    campaign.save(historical_path, adapted)
    assert [track.drone_id for track in load_tracks(historical_path)] == ids

    if fleet_size != 1:
        return
    assert replay["trace"][0]["tracking_error_m"] < 0.1
    assert replay["trace"][-1]["time_s"] == config.horizon
    assert replay["actual_sampled_passage_s"] < config.horizon

    raw = campaign.run_replay(jsbsim, Path(jsbsim.get_default_root_dir()), model, trim, rascal,
                              config, result.plans, campaign.WEAK_GUST_DELAYED)
    compensated = campaign.run_replay(
        jsbsim, Path(jsbsim.get_default_root_dir()), model, trim, rascal,
        config, result.plans, campaign.WEAK_GUST_DELAYED, compensate_position_age=True,
    )
    assert raw["conditions"] == compensated["conditions"]
    assert compensated["position_age_compensation"]
    assert compensated["max_sampled_tracking_error_m"] < raw["max_sampled_tracking_error_m"]
    assert compensated["tracking_limit_m"] == raw["tracking_limit_m"] == config.position_error


def test_partial_activation_covers_all_subsets_and_keeps_readiness_faults(monkeypatch):
    pytest.importorskip("swarm_sim._trajectory_native")
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import validate_jsbsim_progression as campaign

    rascal = campaign.load_aircraft_profile(campaign.RASCAL_PROFILE)
    c172 = campaign.load_aircraft_profile(campaign.PROFILE_PATH)
    snapshots, config = campaign.fixtures(rascal, c172, 4)
    result = campaign.plan_mission(snapshots, config)
    assert result.validated
    readiness = {row["case"]: row["all_ready"] for row in campaign.readiness_samples(snapshots, config, result)}
    assert readiness["nominal_modeled"]
    assert not readiness["late"] and not readiness["missing_ack"] and not readiness["replica_disagreement"]
    branches = campaign.partial_activation_samples(snapshots, config, result.plans)
    assert len({tuple(row["activated_ids"]) for row in branches}) == 16
    assert all(len(row["pairs"]) == 6 for row in branches)
    assert branches[-1]["minimum_pair_margin_m"] >= 0.
