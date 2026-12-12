"""Exercise archived civilian survey references through real JSBSim replay."""

from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
FORECAST = ROOT / "examples/scenarios/survey_wind_forecast.json"


def run_script(script, *args, status=0):
    result = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / script), *map(str, args)],
        cwd=ROOT, capture_output=True, text=True, timeout=120, check=False,
    )
    assert result.returncode == status, result.stdout + result.stderr


def read(path):
    return json.loads(path.read_bytes())


@pytest.fixture
def references(tmp_path):
    paths = {}
    for name, options in (("straight", ()), ("bend", ("--bend",))):
        first = tmp_path / f"{name}.json"
        repeat = tmp_path / f"{name}-repeat.json"
        for path in (first, repeat):
            run_script("generate_survey_reference.py", "--wind-forecast", FORECAST,
                       "--output", path, *options)
        assert first.read_bytes() == repeat.read_bytes()
        paths[name] = first
    return paths


def test_export_uses_frozen_forecast_with_equal_air_reference(references, tmp_path):
    changed_forecast = tmp_path / "forecast-headwind.json"
    changed_forecast.write_text(json.dumps(read(FORECAST) | {"velocity_xy_mps": [-2., 2.]}))
    changed_reference = tmp_path / "forecast-headwind-reference.json"
    run_script("generate_survey_reference.py", "--wind-forecast", changed_forecast,
               "--output", changed_reference)

    nominal, headwind = map(read, (references["straight"], changed_reference))
    assert nominal["sha256"] != headwind["sha256"]
    for original, changed in zip(nominal["aircraft"], headwind["aircraft"], strict=True):
        assert original["air_reference"] == changed["air_reference"]
        clock = np.asarray(original["time_s"])
        position_change = np.asarray(changed["position_neu_m"]) - original["position_neu_m"]
        np.testing.assert_allclose(position_change[:, 0], -2. * clock, atol=1e-8, rtol=0.)
        np.testing.assert_array_equal(position_change[:, 1:], 0.)
        assert position_change[-1, 0] == pytest.approx(-60.)
    bend = read(references["bend"])
    assert bend["sha256"] != nominal["sha256"]
    assert np.max(np.abs(np.asarray(bend["aircraft"][0]["air_reference"])[:, 3])) > 0.


def audit_replay(report, plan, path_hash, wind):
    assert report["plan_sha256"] == path_hash
    assert not report["errors"]
    assert len(report["aircraft"]) == len(plan["aircraft"]) == 2
    positions = []
    for row, reference in zip(report["aircraft"], plan["aircraft"], strict=True):
        trace = row["trace"]
        np.testing.assert_allclose(trace["time_s"], reference["time_s"], atol=1e-8, rtol=0.)
        observed_wind = np.asarray(trace["wind_readback_ned_m_s"])
        np.testing.assert_allclose(observed_wind, np.broadcast_to(wind, observed_wind.shape),
                                   atol=1e-8, rtol=0.)
        earth_fixed = np.asarray(trace["earth_fixed_position_xyz_m"])
        positions.append(earth_fixed)
        lon = np.deg2rad(reference["origin"]["longitude_deg"])
        east = earth_fixed[:, 1] * np.cos(lon) - earth_fixed[:, 0] * np.sin(lon)
        radius = 6_378_137. + reference["origin"]["altitude_m"]
        up = earth_fixed[:, 0] * np.cos(lon) + earth_fixed[:, 1] * np.sin(lon) - radius
        observed = np.column_stack((earth_fixed[:, 2], east, up))
        np.testing.assert_allclose(observed, row["observed_position_neu_m"], atol=1e-8, rtol=0.)
        delta = observed - reference["position_neu_m"]
        np.testing.assert_allclose(np.linalg.norm(delta, axis=1), row["timed_position_error_m"],
                                   atol=1e-8, rtol=0.)
        assert row["max_abs_lateral_error_m"] == pytest.approx(np.abs(east).max(), abs=1e-8)
        north_speed = reference["position_neu_m"][-1][0] / reference["time_s"][-1]
        np.testing.assert_allclose(-delta[:, 0] / north_speed, row["local_timing_error_s"],
                                   atol=1e-8, rtol=0.)
    distance = np.linalg.norm(positions[1] - positions[0], axis=1)
    interval_bound = np.maximum(0., (distance[1:] + distance[:-1]) * .5 - .75)
    assert report["separation"]["minimum_sampled_distance_m"] == pytest.approx(distance.min())
    assert report["separation"]["interval_lower_bound_m"] == pytest.approx(interval_bound.min())
    assert interval_bound.min() > 60.


def test_frozen_plan_under_nominal_and_mismatched_true_wind(references, tmp_path):
    pytest.importorskip("jsbsim")
    plan_path = references["straight"]
    plan_bytes = plan_path.read_bytes()
    path_hash = sha256(plan_bytes).hexdigest()
    nominal, mismatch = [], []
    for north, output, expected_status in ((0., nominal, "passed"), (-2., mismatch, "failed")):
        path = tmp_path / f"replay-{north}.json"
        run_script("replay_survey_reference.py", "--plan", plan_path, "--output", path,
                   "--wind-north", north, status=int(expected_status == "failed"))
        report = read(path)
        assert report["status"] == expected_status
        audit_replay(report, json.loads(plan_bytes), path_hash, [north, 2., 0.])
        output.extend(report["aircraft"])
    assert plan_path.read_bytes() == plan_bytes

    for known, wrong in zip(nominal, mismatch, strict=True):
        assert known["reference_position_neu_m"] == wrong["reference_position_neu_m"]
        assert known["trace"]["throttle_norm"] == wrong["trace"]["throttle_norm"]
        assert all(known["checks"].values())
        assert wrong["checks"]["lateral"]
        assert wrong["checks"]["envelope"]
        assert not wrong["checks"]["timed_3d_position"]
        assert not wrong["checks"]["local_timing"]
        terminal_north_change = (wrong["observed_position_neu_m"][-1][0]
                                 - known["observed_position_neu_m"][-1][0])
        assert terminal_north_change == pytest.approx(-60., abs=.05)


def test_required_case_rejections_prevent_selection(references, tmp_path):
    pytest.importorskip("jsbsim")
    paths = {path.name: path for path in references.values()}
    original = {name: path.read_bytes() for name, path in paths.items()}
    output = tmp_path / "qualification.json"
    run_script("qualify_survey_references.py", "--candidate", references["straight"],
               "--candidate", references["bend"], "--output", output, status=1)
    report = read(output)
    assert report["status"] == "failed"
    assert report["selection"] is None
    assert report["failure"]["reason"] == "no_qualifying_candidate"
    assert len(report["candidates"]) == 2
    expected = {
        "straight.json": ["passed", "failed", "failed", "passed"],
        "bend.json": ["failed", "failed", "failed", "passed"],
    }
    for candidate in report["candidates"]:
        name = Path(candidate["path"]).name
        digest = sha256(original[name]).hexdigest()
        cases = candidate["cases"]
        assert candidate["status"] == "failed"
        assert candidate["plan_sha256"] == digest
        assert [case["name"] for case in cases] == [
            "known_wind", "headwind_discrepancy", "crosswind_discrepancy", "east_gust",
        ]
        assert [case["status"] for case in cases] == expected[name]
        for case in cases:
            replay = case["replay"]
            assert replay["plan_sha256"] == digest
            assert replay["separation"]["passed"]
            assert len(case["obstacle_clearance"]) == len(replay["aircraft"]) == 2
            for obstacle, row in zip(case["obstacle_clearance"], replay["aircraft"], strict=True):
                assert row["checks"]["envelope"]
                trace = row["trace"]
                positions = np.asarray(trace["earth_fixed_position_xyz_m"])
                radii = np.linalg.norm(positions - [6_378_237., 60., 650.], axis=1)
                clearance = np.maximum(0., (radii[:-1] + radii[1:] - .75) * .5) - 15.
                assert obstacle["interval_lower_bound_m"] == pytest.approx(clearance.min())
                assert clearance.min() >= 10.
            if case["name"] == "east_gust":
                east = np.asarray(replay["aircraft"][0]["trace"]["wind_readback_ned_m_s"])[:, 1]
                assert east[0] == pytest.approx(2.)
                assert east.max() == pytest.approx(4.)
                assert east[-1] == pytest.approx(2.)

    assert {name: path.read_bytes() for name, path in paths.items()} == original
