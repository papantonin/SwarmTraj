"""Regression checks for the archived parallel survey replay."""

from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import pytest

from swarm_sim.trajectory2d.aircraft_profiles import load_aircraft_profile
from swarm_sim.trajectory2d.survey_reference import (
    DEFAULT_FORECAST, generate_survey_reference, write_survey_reference,
)


REPO = Path(__file__).resolve().parents[1]


@pytest.fixture
def replay_module(monkeypatch):
    monkeypatch.syspath_prepend(str(REPO / "scripts"))
    import replay_survey_reference

    return replay_survey_reference


@pytest.fixture(scope="module")
def plans(tmp_path_factory):
    directory = tmp_path_factory.mktemp("survey-references")
    profile = load_aircraft_profile(REPO / "examples/aircraft/c172p_jsbsim_approx.json")
    result = {}
    for bend in (False, True):
        record = generate_survey_reference(DEFAULT_FORECAST, profile, bend=bend)
        path = directory / f"survey-{bend}.json"
        write_survey_reference(path, record)
        result[bend] = path, record
    return result


@pytest.mark.parametrize("bend", [False, True])
def test_replay_preserves_nominal_and_bend_outcomes(replay_module, plans, bend):
    pytest.importorskip("jsbsim")
    path, plan = plans[bend]
    original = path.read_bytes()
    report = replay_module.replay(path)
    assert path.read_bytes() == original
    assert report["plan_sha256"] == sha256(original).hexdigest()
    assert report["reference_sha256"] == plan["sha256"]
    assert report["status"] == ("failed" if bend else "passed")
    assert not report["errors"]
    assert report["separation"]["passed"]
    assert report["separation"]["interval_lower_bound_m"] == pytest.approx(119.25, abs=.01)
    for row, aircraft in zip(report["aircraft"], plan["aircraft"], strict=True):
        assert row["aircraft_id"] == aircraft["aircraft_id"]
        assert row["reference_position_neu_m"] == aircraft["position_neu_m"]
        assert row["trace"]["time_s"] == pytest.approx(aircraft["time_s"], abs=1e-8)
        assert row["checks"]["envelope"]
        assert row["checks"]["lateral"] is not bend
        assert row["checks"]["timed_3d_position"] is not bend
        assert row["max_abs_local_timing_error_s"] < .1


def test_gust_step_times_and_readback_are_independent_of_forecast(replay_module, plans):
    pytest.importorskip("jsbsim")
    path, plan = plans[False]
    wind = replay_module.WindCase(north_m_s=-1., gust_north_m_s=2., gust_east_m_s=1.)
    report = replay_module.replay(path, wind)
    assert report["wind_forecast"] == plan["wind_forecast"]
    assert report["status"] == "failed"
    steps = np.asarray(report["requested_step_wind_ned_m_s"])
    assert steps[0] == pytest.approx([-1., 2., 0.])
    assert steps[1250] == pytest.approx([1., 3., 0.])
    assert steps[1500] == pytest.approx(steps[0])
    for row in report["aircraft"]:
        trace = row["trace"]
        assert row["injected_step_start_time_s"] == trace["time_s"][:-1]
        assert np.asarray(trace["wind_readback_ned_m_s"])[1:] == pytest.approx(steps, abs=1e-9)


def test_missing_plan_records_failure_and_skips_simulator(replay_module, tmp_path, monkeypatch):
    def forbidden(*args):
        pytest.fail("attempted to simulate without an archived plan")

    monkeypatch.setattr(replay_module, "run_survey_reference", forbidden)
    output = tmp_path / "report.json"
    assert replay_module.main(["--plan", str(tmp_path / "missing.json"), "--output", str(output)]) == 2
    report = json.loads(output.read_text())
    assert report["status"] == "technical_failure"
    assert report["errors"][0].startswith("FileNotFoundError:")
    assert report["aircraft"] == []


def test_plant_failure_preserves_other_aircraft(replay_module, plans, monkeypatch):
    pytest.importorskip("jsbsim")
    runner = replay_module.run_survey_reference

    def run(heading, latitude, longitude, *other):
        if longitude == 0.:
            raise RuntimeError("synthetic trim failure")
        return runner(heading, latitude, longitude, *other)

    monkeypatch.setattr(replay_module, "run_survey_reference", run)
    report = replay_module.replay(plans[False][0])
    assert report["status"] == "technical_failure"
    assert report["aircraft"][0]["error"] == "RuntimeError: synthetic trim failure"
    assert report["aircraft"][1]["passed"]
    assert report["separation"] is None


def test_single_aircraft_local_wind_ab_keeps_timing_failure(replay_module, plans):
    pytest.importorskip("jsbsim")
    from compare_survey_local_wind import compare

    path, plan = plans[False]
    original = path.read_bytes()
    report = compare(path, aircraft_id=2)
    assert path.read_bytes() == original
    assert report["matching_plan_hashes"]
    assert report["status"] == "failed"
    for pair in report["cases"].values():
        baseline, compensated = pair["baseline"], pair["local_wind"]
        for run in (baseline, compensated):
            assert run["reference_sha256"] == plan["sha256"]
            assert run["plan_sha256"] == sha256(original).hexdigest()
            assert [row["aircraft_id"] for row in run["aircraft"]] == [2]
            assert run["separation"] is None
            assert not run["errors"]
        base_row = baseline["aircraft"][0]
        row = compensated["aircraft"][0]
        assert row["trace"]["throttle_norm"] == base_row["trace"]["throttle_norm"]
        assert base_row["peak_wind_estimate_error_m_s"] is None
        assert np.linalg.norm(row["estimated_minus_observed_wind_ne_m_s"][-1]) < .01
        assert all(step["applied_airspeed_setpoint_m_s"] is None for step in row["step_controls"])
    cross = report["cases"]["steady_cross_discrepancy"]
    base_row = cross["baseline"]["aircraft"][0]
    row = cross["local_wind"]["aircraft"][0]
    assert not base_row["checks"]["lateral"]
    assert not row["checks"]["lateral"]
    assert row["max_abs_lateral_error_m"] < .35 * base_row["max_abs_lateral_error_m"]
    head = report["cases"]["steady_head_discrepancy"]["local_wind"]
    assert head["status"] == "failed"
    row = head["aircraft"][0]
    assert not row["checks"]["local_timing"]
    assert row["step_controls"][-1]["requested_airspeed_m_s"] > row["sampled_airspeed_range_m_s"][1]


def test_local_wind_cli_replays_pair_on_straight_archive(replay_module, plans, tmp_path):
    pytest.importorskip("jsbsim")
    output = tmp_path / "pair.json"
    assert replay_module.main([
        "--plan", str(plans[False][0]), "--output", str(output), "--local-wind", "--wind-east", "4",
    ]) == 1
    report = json.loads(output.read_text())
    assert report["local_wind"]
    assert report["status"] == "failed"
    assert report["separation"]["passed"]
    assert len(report["aircraft"]) == 2


def test_local_wind_replays_paired_shallow_bend_only(replay_module, plans):
    pytest.importorskip("jsbsim")
    path, plan = plans[True]
    report = replay_module.replay(path, local_wind=True)
    assert report["status"] in ("passed", "failed")
    assert report["reference_sha256"] == plan["sha256"]
    assert len(report["aircraft"]) == 2 and report["separation"] is not None
    for row in report["aircraft"]:
        headings = [step["applied_heading_setpoint_deg"] for step in row["step_controls"]]
        assert len(set(headings)) > 1
        assert row["peak_wind_estimate_error_m_s"] is not None
    bend_report = replay_module.replay_one(path, local_wind=True)
    assert bend_report["status"] == "technical_failure"
    assert bend_report["aircraft"] == []


def test_out_of_profile_speed_is_logged_without_commanding_throttle(replay_module, plans):
    pytest.importorskip("jsbsim")
    report = replay_module.replay_one(
        plans[False][0], replay_module.WindCase(north_m_s=-25.), local_wind=True,
    )
    assert report["status"] == "failed"
    row = report["aircraft"][0]
    assert row["control_step_counts"]["airspeed_request_outside_profile"] > 0
    assert row["step_controls"][-1]["airspeed_request_outside_profile"]
    assert row["sampled_airspeed_range_m_s"][1] < row["airspeed_request_profile_bounds_m_s"][1]
    assert len(set(row["trace"]["throttle_norm"])) == 1
