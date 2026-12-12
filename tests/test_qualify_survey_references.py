"""Checks for the finite qualification matrix and independent obstacle observer."""

from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest

from swarm_sim.trajectory2d.aircraft_profiles import load_aircraft_profile
from swarm_sim.trajectory2d.survey_reference import (
    DEFAULT_FORECAST,
    generate_survey_reference,
    write_survey_reference,
)


REPO = Path(__file__).resolve().parents[1]


@pytest.fixture
def campaign(monkeypatch):
    monkeypatch.syspath_prepend(str(REPO / "scripts"))
    import qualify_survey_references

    return qualify_survey_references


@pytest.fixture
def candidates(tmp_path):
    profile = load_aircraft_profile(REPO / "examples/aircraft/c172p_jsbsim_approx.json")
    inputs = {}
    for shape in ("straight", "bend"):
        path = tmp_path / f"{shape}.json"
        plan = generate_survey_reference(DEFAULT_FORECAST, profile, bend=shape == "bend")
        write_survey_reference(path, plan)
        inputs[path] = plan
    return inputs


def test_obstacle_bound_deducts_motion_and_checks_the_entire_clock(campaign):
    time = campaign.TIME_S
    threshold = campaign.OBSTACLE_RADIUS_M + campaign.MIN_OBSTACLE_CLEARANCE_M
    measured = np.tile(campaign.OBSTACLE_ECEF_M, (time.size, 1)).astype(float)
    measured[:, 1] += threshold + 0.25
    result = campaign.evaluate_obstacle(time, measured)
    assert result["minimum_sampled_clearance_m"] > campaign.MIN_OBSTACLE_CLEARANCE_M
    assert result["interval_lower_bound_m"] == pytest.approx(
        campaign.MIN_OBSTACLE_CLEARANCE_M + .25 - .375,
    )
    assert not result["passed"]
    measured[:, 1] += 1.
    assert campaign.evaluate_obstacle(time, measured)["passed"]
    measured[-2:, 1] -= 1.
    evidence = campaign.evaluate_obstacle(time, measured)
    assert evidence["worst_interval_start_s"] == pytest.approx(time[-2])
    assert not evidence["passed"]
    with pytest.raises(ValueError, match="sample clock"):
        campaign.evaluate_obstacle(time[:-1], measured[:-1])


def test_complete_matrix_required_and_selection_is_deterministic(campaign, candidates, monkeypatch):
    paths = tuple(candidates)
    expected = min(paths, key=lambda path: sha256(path.read_bytes()).hexdigest())
    calls = []
    unavailable = set()
    rejected = set()

    def replay(path, wind):
        calls.append((path, wind))
        if (path, wind) in unavailable:
            return {"status": "technical_failure"}
        return {"status": "failed" if (path, wind) in rejected else "passed"}

    def check(evidence, *_):
        if evidence["status"] == "technical_failure":
            raise ValueError("missing measured trace")
        return (["local timing"] if evidence["status"] == "failed" else []), []

    monkeypatch.setattr(campaign, "replay", replay)
    monkeypatch.setattr(campaign, "check_replay", check)
    monkeypatch.setattr(campaign, "supplemental_sensitivity", lambda: {"status": "unavailable"})
    matrix = campaign.matrix()
    result = campaign.qualify(reversed(paths))
    assert calls == [(path, wind) for path in sorted(paths) for _, wind in matrix]
    assert result["selection"]["path"] == str(expected)
    assert all(len(row["cases"]) == len(matrix) for row in result["candidates"])
    assert campaign.qualify(paths)["selection"] == result["selection"]

    other = next(path for path in paths if path != expected)
    unavailable.add((expected, matrix[-1][1]))
    assert campaign.qualify(paths)["selection"]["path"] == str(other)
    rejected.add((other, matrix[0][1]))
    result = campaign.qualify(paths)
    assert result["status"] == "technical_failure"
    assert result["selection"] is None
    assert result["failure"]["reason"] == "no_qualifying_candidate"
    assert "missing measured trace" in str(result["failure"])
    assert "local timing" in str(result["failure"])


def test_real_replay_requires_bound_wind_and_both_measured_tracks(campaign, candidates):
    pytest.importorskip("jsbsim")
    path, plan = next(iter(candidates.items()))
    wind = campaign.matrix()[0][1]
    digest = sha256(path.read_bytes()).hexdigest()
    evidence = campaign.replay(path, wind)
    failures, obstacles = campaign.check_replay(evidence, digest, plan, wind)
    assert failures == []
    assert len(obstacles) == 2
    assert min(row["interval_lower_bound_m"] for row in obstacles) > 40.
    trace = evidence["aircraft"][0]["trace"]
    trace["wind_readback_ned_m_s"][0] = [0., 0., 0.]
    with pytest.raises(ValueError, match="measured wind"):
        campaign.check_replay(evidence, digest, plan, wind)
    evidence["aircraft"].pop()
    with pytest.raises(ValueError, match="both survey aircraft"):
        campaign.check_replay(evidence, digest, plan, wind)
    assert sha256(path.read_bytes()).hexdigest() == digest


def test_cli_qualifies_every_candidate_in_requested_mode(campaign, candidates, monkeypatch, tmp_path):
    import json

    calls = []

    def replay(path, wind, *, local_wind=False):
        calls.append((path, wind, local_wind))
        return {"local_wind": local_wind}

    def check(evidence, digest, plan, wind, *, local_wind=False):
        assert evidence["local_wind"] is local_wind
        if wind == campaign.matrix()[-1][1]:
            raise ValueError("missing control provenance")
        return [], []

    monkeypatch.setattr(campaign, "replay", replay)
    monkeypatch.setattr(campaign, "check_replay", check)
    monkeypatch.setattr(campaign, "supplemental_sensitivity", lambda: {})
    for mode in (False, True):
        output = tmp_path / f"mode-{mode}.json"
        args = ["--output", str(output)]
        for path in candidates:
            args.extend(("--candidate", str(path)))
        if mode:
            args.append("--local-wind")
        assert campaign.main(args) == 2
        report = json.loads(output.read_text())
        assert report["manifest"]["local_wind"] is mode
        assert report["selection"] is None
        assert [r["cases"][-1]["error"] for r in report["candidates"]] == [
            "ValueError: missing control provenance",
        ] * len(candidates)
    assert calls == [
        (path, wind, mode)
        for mode in (False, True)
        for path in sorted(candidates)
        for _, wind in campaign.matrix()
    ]


def test_enabled_bend_rejects_missing_or_inconsistent_provenance(campaign, candidates):
    pytest.importorskip("jsbsim")
    path = next(path for path in candidates if path.stem == "bend")
    plan = candidates[path]
    wind = campaign.matrix()[0][1]
    digest = sha256(path.read_bytes()).hexdigest()
    evidence = campaign.replay(path, wind, local_wind=True)

    def audit():
        return campaign.check_replay(evidence, digest, plan, wind, local_wind=True)

    _, obstacles = audit()
    assert len(obstacles) == 2
    assert sha256(path.read_bytes()).hexdigest() == digest
    with pytest.raises(ValueError, match="replay mode"):
        campaign.check_replay(evidence, digest, plan, wind)
    del evidence["local_wind"]
    with pytest.raises(ValueError, match="replay mode"):
        audit()
    evidence["local_wind"] = True

    row = evidence["aircraft"][0]
    controls = row.pop("step_controls")
    with pytest.raises(ValueError, match="control provenance"):
        audit()
    row["step_controls"] = controls
    first_estimate = controls[0]["estimated_wind_ne_m_s"]
    controls[0]["estimated_wind_ne_m_s"] = (18., 24.)
    with pytest.raises(ValueError, match="own-state provenance"):
        audit()
    controls[0]["estimated_wind_ne_m_s"] = first_estimate

    row["jsbsim"] = {}
    with pytest.raises(ValueError, match="model provenance"):
        audit()
