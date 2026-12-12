import json
from pathlib import Path

import numpy as np
import pytest

from test_qualify_trajectory_controller import synthetic_trace


ASSETS = {"test-x8.xml": "a" * 64}


@pytest.fixture
def survey(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    import qualify_four_x8_survey as survey

    monkeypatch.setattr(survey.replay, "prepare_model", lambda root, *, fetch: ASSETS)
    return survey


def fake_trace(survey, model, shape, wind_case, *, aircraft_id, strip_east_m, x8_root, wind_compensation=False):
    replay = survey.replay
    canonical = replay.transect_trajectory(20., shape, replay.TIMED_TRAJECTORY_CAPABILITY)
    positions = np.asarray(canonical.position_neu_m) + (0., strip_east_m, 0.)
    reference = survey.TimedTrajectory(
        aircraft_id, canonical.frame, canonical.origin, canonical.time_s, positions,
    )
    trace = synthetic_trace(survey.single, wind_case)
    trace.update(model=model, shape=shape, wind_case=wind_case)
    trace["controller"] = {
        "adapter": replay.MODELS["x8"][0].__name__,
        "capability": replay.TIMED_TRAJECTORY_CAPABILITY,
        "kind": "simulation_test_controller",
        "settings": {"wind_compensation": wind_compensation},
    }
    trace["profile"] = {"sha256": survey.single.model_envelope(model).profile_sha256}
    trace["model_assets_sha256"] = ASSETS
    trace["jsbsim_version"] = "test-version"
    trace["reference"] = {
        **replay.reference_record(reference),
        "time_s": reference.time_s, "position_neu_m": reference.position_neu_m,
    }
    for index, (sample, time, point) in enumerate(zip(trace["samples"], reference.time_s, positions, strict=True)):
        sample["time_s"] = time
        sample["reference_position_neu_m"] = point.tolist()
        sample["actual_position_neu_m"] = (point + (0., 5. * max(0., 1. - index / 100), 0.)).tolist()
        sample["earth_fixed_position_xyz_m"] = survey.to_ecef(
            sample["actual_position_neu_m"], canonical.origin.altitude_m,
        ).tolist()
        sample["actual_ground_velocity_ned_m_s"] = [20., 0., 0.]
        sample["actual_ground_speed_m_s"] = 20.
    return trace


@pytest.mark.parametrize("wind_compensation", [False, True])
def test_cli_writes_evidence_for_every_strip_pair_and_obstacle(survey, monkeypatch, tmp_path, wind_compensation):
    calls = []

    def plant(model, shape, wind_case, **kwargs):
        calls.append((model, shape, wind_case, kwargs))
        return fake_trace(survey, model, shape, wind_case, **kwargs)

    monkeypatch.setattr(survey.replay, "run_qualification_trace", plant)
    out = tmp_path / "evidence"
    flags = ["--wind-compensation"] if wind_compensation else []
    assert survey.main(["--output-dir", str(out), "--x8-root", str(tmp_path), *flags]) == 0
    assert calls == [("x8", "straight", "calm", {
        "aircraft_id": index, "strip_east_m": east, "x8_root": tmp_path,
        "wind_compensation": wind_compensation,
    })
                     for index, east in survey.STRIPS.items()]
    summary = json.loads((out / "summary.json").read_text())
    assert summary["passed"]
    assert summary["wind_compensation"] is wind_compensation
    assert [row["aircraft_ids"] for row in summary["pairs"]] == [
        [1, 2], [1, 3], [1, 4], [2, 3], [2, 4], [3, 4],
    ]
    pair = summary["pairs"][0]
    assert pair["minimum_sampled_distance_m"] == pytest.approx(120.)
    assert pair["interval_lower_bound_m"] == pytest.approx(118.5)
    assert 0. <= pair["minimum_sample_time_s"] <= 30.
    assert summary["global_minimum_sampled_pair"] in summary["pairs"]
    assert summary["global_worst_pair_interval"] in summary["pairs"]
    assert summary["obstacle"]["center_ecef_xyz_m"] == [6378257., 60., 300.]
    assert len(summary["obstacle_clearances"]) == 4
    assert summary["obstacle_clearances"][0]["minimum_sampled_distance_m"] == pytest.approx(45.)
    for row in summary["aircraft"]:
        raw = json.loads((out / row["evidence"]).read_text())
        assert raw["score"]["passed"]
        assert raw["trace"]["controller"]["settings"]["wind_compensation"] is wind_compensation
        assert len(raw["trace"]["samples"]) == 1501


@pytest.mark.parametrize("problem", [
    "missing", "partial", "duplicate", "stale", "stale_position", "shifted_clock", "missing_ecef", "inconsistent_ecef",
    "nonfinite_velocity", "inconsistent_speed", "sampled_speed", "chord_speed", "tail", "missing_envelope", "missing_wind",
    "wrong_mode", "missing_mode", "numeric_mode", "wrong_controller", "wrong_assets", "wrong_profile", "wrong_digest",
])
def test_invalid_evidence_fails_closed(survey, monkeypatch, tmp_path, problem):
    def plant(model, shape, wind_case, **kwargs):
        if kwargs["aircraft_id"] != 2:
            return fake_trace(survey, model, shape, wind_case, **kwargs)
        if problem == "missing":
            raise RuntimeError("plant failed")
        if problem == "duplicate":
            return fake_trace(survey, model, shape, wind_case, **(kwargs | {"aircraft_id": 1, "strip_east_m": 0.}))
        trace = fake_trace(survey, model, shape, wind_case, **kwargs)
        if problem == "partial":
            trace["samples"].pop()
        elif problem == "stale":
            trace["samples"][100]["reference_position_neu_m"] = trace["samples"][99]["reference_position_neu_m"]
        elif problem == "stale_position":
            for key in ("actual_position_neu_m", "earth_fixed_position_xyz_m"):
                trace["samples"][100][key] = trace["samples"][99][key]
        elif problem == "shifted_clock":
            trace["samples"][100]["time_s"] += 1e-9
        elif problem == "missing_ecef":
            del trace["samples"][100]["earth_fixed_position_xyz_m"]
        elif problem == "inconsistent_ecef":
            trace["samples"][100]["earth_fixed_position_xyz_m"][0] += 1.
        elif problem == "nonfinite_velocity":
            trace["samples"][100]["actual_ground_velocity_ned_m_s"][2] = float("nan")
        elif problem == "inconsistent_speed":
            trace["samples"][100]["actual_ground_speed_m_s"] = 21.
        elif problem == "sampled_speed":
            trace["samples"][100]["actual_ground_speed_m_s"] = 76.
            trace["samples"][100]["actual_ground_velocity_ned_m_s"][0] = 76.
        elif problem == "chord_speed":
            trace["samples"][200]["actual_position_neu_m"][0] += 2.
            trace["samples"][200]["earth_fixed_position_xyz_m"][2] += 2.
        elif problem == "tail":
            trace["samples"][-1]["actual_position_neu_m"][1] += 1.01
            trace["samples"][-1]["earth_fixed_position_xyz_m"][1] += 1.01
        elif problem == "missing_envelope":
            del trace["samples"][100]["actual_lift_over_weight"]
        elif problem == "missing_wind":
            del trace["samples"][100]["observed_wind_ned_m_s"]
        elif problem == "wrong_mode":
            trace["controller"]["settings"]["wind_compensation"] = False
        elif problem == "missing_mode":
            del trace["controller"]["settings"]["wind_compensation"]
        elif problem == "numeric_mode":
            trace["controller"]["settings"]["wind_compensation"] = 1
        elif problem == "wrong_controller":
            trace["controller"]["capability"] = "other"
        elif problem == "wrong_assets":
            trace["model_assets_sha256"] = {}
        elif problem == "wrong_profile":
            trace["profile"]["sha256"] = "b" * 64
        elif problem == "wrong_digest":
            trace["reference"]["trajectory_sha256"] = "c" * 64
        return trace

    monkeypatch.setattr(survey.replay, "run_qualification_trace", plant)
    summary = survey.run_qualification(tmp_path / "run", wind_compensation=True)
    assert not summary["passed"]
    assert not summary["aircraft"][1]["passed"]
    assert len(summary["pairs"]) == 6
    assert len(summary["obstacle_clearances"]) == 4
    if problem != "tail":
        assert not summary["pairs"][0]["passed"]
        assert not summary["obstacle_clearances"][1]["passed"]
    else:
        assert summary["aircraft"][1]["qualification_failures"]["tracking"] == [
            "max_final_interval_lateral_error_m",
        ]


@pytest.mark.parametrize(("movers", "radius", "minimum"), [(2, 0., 60.), (1, 15., 10.)])
def test_intersample_bound_uses_actual_dt_and_can_reject_safe_sample_endpoints(survey, movers, radius, minimum):
    spacing = minimum + radius + 0.25
    result = survey.distance_evidence(
        np.array([0., 0.01, 0.02, 0.05]), np.tile([spacing, 0., 0.], (4, 1)), movers=movers,
        radius_m=radius, minimum_m=minimum, speed_sane=True,
    )
    assert result["minimum_sampled_distance_m"] == minimum + 0.25
    assert result["worst_interval_s"] == [0.02, 0.05]
    assert result["interval_lower_bound_m"] == pytest.approx(minimum + 0.25 - movers * 75. * 0.03 / 2.)
    assert not result["passed"]
