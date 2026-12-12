"""Checks for the signed survey sweep and its treatment of unavailable cases."""

import gzip
from hashlib import sha256
import json
from pathlib import Path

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
    import measure_survey_wind_range

    return measure_survey_wind_range


def test_signed_matrix_keeps_the_other_component_nominal(campaign):
    cases = campaign.matrix()
    assert len(cases) == 21
    assert len({(wind.north_m_s, wind.east_m_s) for _, _, wind in cases}) == 21
    assert cases[0] == ("nominal", 0., campaign.WindCase(0., 2.))
    for direction, north_sign, east_sign in campaign.DIRECTIONS:
        tested = [(size, wind) for name, size, wind in cases if name == direction]
        assert [size for size, _ in tested] == [0.25, 0.5, 1., 1.5, 2.]
        for size, wind in tested:
            assert wind == campaign.WindCase(size * north_sign, 2. + size * east_sign)


def test_campaign_retains_missing_samples_and_rejections(campaign, monkeypatch, tmp_path):
    plan = tmp_path / "straight.json"
    profile = load_aircraft_profile(REPO / "examples/aircraft/c172p_jsbsim_approx.json")
    write_survey_reference(plan, generate_survey_reference(DEFAULT_FORECAST, profile))
    original = plan.read_bytes()
    digest = sha256(original).hexdigest()
    calls = []

    def replay(path, wind, *, local_wind=False):
        assert path == plan and path.read_bytes() == original
        calls.append((local_wind, wind))
        status = "technical_failure" if wind.north_m_s == -0.25 else "passed"
        return {"plan_sha256": digest, "status": status, "separation": {"passed": True},
                "local_wind": local_wind}

    def check(evidence, expected_digest, _, wind, *, local_wind):
        assert evidence["plan_sha256"] == expected_digest == digest
        assert evidence["local_wind"] is local_wind
        if evidence["status"] == "technical_failure":
            raise ValueError("trace unavailable")
        return (["aircraft 1: obstacle clearance"] if wind.north_m_s == -0.5 else []), []

    monkeypatch.setattr(campaign, "replay", replay)
    monkeypatch.setattr(campaign, "check_replay", check)
    monkeypatch.setattr(campaign, "diagnostics", lambda _: [])
    output = tmp_path / "reports"
    assert campaign.main(["--plan", str(plan), "--output", str(output)]) == 2
    assert calls == [(enabled, wind) for enabled in (False, True)
                     for _, _, wind in campaign.matrix()]
    report = json.loads((output / "summary.json").read_text())
    for mode in campaign.MODES:
        result = report["modes"][mode]
        assert result["directions"]["headwind"] == {
            "first_tested_failure_m_s": 0.5,
            "passing_samples_m_s": [1., 1.5, 2.],
            "missing_samples_m_s": [0.25],
        }
        assert result["missing_cases"] == [{"direction": "headwind", "magnitude_m_s": 0.25}]
        rejected = next(row for row in result["samples"] if row["status"] == "failed")
        assert rejected["replay_status"] == "passed"
        assert rejected["failures"] == ["aircraft 1: obstacle clearance"]
        raw = json.loads(gzip.decompress((output / rejected["replay_evidence"]).read_bytes()))
        assert raw["plan_sha256"] == digest
    assert plan.read_bytes() == original
