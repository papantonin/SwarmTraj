"""Independently check retained traces from the simulated four-X8 survey."""

from hashlib import sha256
from itertools import combinations
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from swarm_sim.trajectory2d.dynamics import G


ROOT = Path(__file__).resolve().parents[1]
EARTH_X_ORIGIN_M = 6_378_137. + 120.
CASES = (
    ("straight", "calm", 0),
    ("straight", "steady_east", 0),
    ("straight", "headwind", 1),
    ("gentle_bend", "calm", 0),
)
CLOCK = np.arange(1501) / 50


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def campaign(tmp_path_factory):
    supplied = os.environ.get("FOUR_X8_SURVEY_EVIDENCE")
    if supplied:
        return Path(supplied)
    pytest.importorskip("jsbsim")
    x8_root = ROOT / "results/jsbsim-models/x8-swarmtraj-v1"
    if not (x8_root / "aircraft/x8/x8.xml").is_file():
        pytest.skip("pinned offline X8 model cache unavailable")
    output = tmp_path_factory.mktemp("four-x8-survey")
    for shape, wind, status in CASES:
        directory = output / f"{shape}-{wind}"
        run = subprocess.run(
            [sys.executable, "scripts/qualify_four_x8_survey.py",
             "--output-dir", str(directory), "--shape", shape, "--wind-case", wind],
            cwd=ROOT, capture_output=True, text=True, check=False,
        )
        assert run.returncode == status, run.stdout + run.stderr
    return output


def measure_gate(time, positions, reference_time, reference_positions):
    gate_index = np.searchsorted(reference_time, 25)
    assert reference_time[gate_index] == 25
    center = reference_positions[gate_index]
    direction = center - reference_positions[gate_index - 1]
    offsets = (positions - center) @ direction
    left = np.flatnonzero((offsets[:-1] < 0) & (offsets[1:] >= 0))[0]
    fraction = offsets[left] / (offsets[left] - offsets[left + 1])
    crossing_time = time[left] + fraction * (time[left + 1] - time[left])
    crossing_point = positions[left] + fraction * (positions[left + 1] - positions[left])
    return crossing_time, np.linalg.norm(crossing_point - center)


def measure_tracking(time, positions, reference_time, reference_positions):
    expected = np.array([
        np.interp(time, reference_time, coordinate) for coordinate in reference_positions.T
    ]).T
    error = positions - expected
    legs = np.diff(reference_positions[:, :2], axis=0)
    leg_index = np.minimum(np.searchsorted(reference_time, time, side="right") - 1, len(legs) - 1)
    direction = legs[leg_index]
    lateral = np.abs(direction[:, 0] * error[:, 1] - direction[:, 1] * error[:, 0])
    lateral /= np.linalg.norm(direction, axis=1)
    return np.linalg.norm(error, axis=1).max(), lateral.max(), lateral[CLOCK >= 25].max()


def inspect_trace(trace, wind, *, wind_compensation=False):
    reference = trace["reference"]
    identity = {key: reference[key] for key in ("aircraft_id", "frame", "time_s", "position_neu_m")}
    identity["origin"] = [
        reference["origin"][axis] for axis in ("latitude_deg", "longitude_deg", "altitude_m")
    ]
    identity["capability"] = trace["controller"]["capability"]
    encoded = json.dumps(identity, sort_keys=True, separators=(",", ":"), allow_nan=False)
    assert sha256(encoded.encode()).hexdigest() == reference["trajectory_sha256"]
    assert trace["controller"]["settings"]["wind_compensation"] is wind_compensation

    def column(key):
        values = np.asarray([sample[key] for sample in trace["samples"]])
        assert np.isfinite(values).all()
        return values

    time = column("time_s")
    assert time == pytest.approx(CLOCK, abs=1e-8, rel=0)
    wind_expected = np.zeros((len(CLOCK), 3))
    ramp = 2 * np.sin(np.pi * np.minimum(CLOCK, 5) / 10) ** 2
    if wind == "steady_east":
        wind_expected[:, 1] = ramp
    elif wind == "headwind":
        wind_expected[:, 0] = -ramp
    elif wind == "lateral_gust":
        phase = np.clip((CLOCK - 10) / 5, 0, 1)
        wind_expected[:, 1] = 2 * np.sin(np.pi * phase) ** 2
    for key in ("commanded_wind_ned_m_s", "observed_wind_ned_m_s"):
        assert column(key) == pytest.approx(wind_expected, abs=1e-6, rel=0)

    local = column("actual_position_neu_m")
    ecef = column("earth_fixed_position_xyz_m")
    assert local.shape == ecef.shape == (len(CLOCK), 3)
    assert ecef[:, [2, 1]] == pytest.approx(local[:, :2], abs=1e-7, rel=0)
    planned = np.asarray(reference["position_neu_m"])
    planned_time = np.asarray(reference["time_s"])
    assert local[0] - planned[0] == pytest.approx([0, 5, 0], abs=0.1)
    ground_speed = np.linalg.norm(column("actual_ground_velocity_ned_m_s"), axis=1)
    assert column("actual_ground_speed_m_s") == pytest.approx(ground_speed, abs=1e-8, rel=0)
    return (
        time, ecef, ground_speed.max(),
        measure_gate(time, local, planned_time, planned),
        measure_tracking(time, local, planned_time, planned),
    )


def check_envelope(trace, limits):
    assert trace["profile"]["sha256"] == limits["profile_sha256"]
    samples = trace["samples"]
    dt = np.diff([sample["time_s"] for sample in samples])
    speed = np.array([sample["actual_airspeed_m_s"] for sample in samples])
    bank = np.array([sample["actual_bank_deg"] for sample in samples])
    vertical = np.array([
        sample["actual_vertical_speed_m_s"] + sample["observed_wind_ned_m_s"][2] for sample in samples
    ])
    angle = np.degrees(np.arcsin(vertical / speed))
    thrust = G * np.array([sample["actual_thrust_over_weight"] for sample in samples])
    lift = np.array([sample["actual_lift_over_weight"] for sample in samples])
    stall_ceiling = np.minimum(limits["max_load_factor"], (speed / limits["stall_speed_with_margin_m_s"]) ** 2)

    assert trace["envelope"]["passed"]
    for values, lower, upper in (
        (speed, limits["min_airspeed_m_s"], limits["max_airspeed_m_s"]),
        (bank, -limits["max_bank_deg"], limits["max_bank_deg"]),
        (np.diff(bank) / dt, -limits["max_roll_rate_deg_s"], limits["max_roll_rate_deg_s"]),
        (angle, -limits["max_flight_path_deg"], limits["max_flight_path_deg"]),
        (np.diff(angle) / dt, -limits["max_flight_path_rate_deg_s"], limits["max_flight_path_rate_deg_s"]),
        (vertical, -limits["max_descent_rate_m_s"], limits["max_climb_rate_m_s"]),
        (np.diff(vertical) / dt, -limits["max_vertical_acceleration_m_s2"], limits["max_vertical_acceleration_m_s2"]),
        (thrust, 0, limits["max_thrust_acceleration_m_s2"]),
        (lift, limits["min_load_factor"], stall_ceiling),
    ):
        assert np.all((values >= lower) & (values <= upper))


def check_clearance(row, clock, displacement, radius, speed, required):
    center_distance = np.linalg.norm(displacement, axis=1)
    distances = center_distance - radius
    interval_bounds = np.maximum(
        0, 0.5 * (center_distance[1:] + center_distance[:-1] - speed * np.diff(clock))
    ) - radius
    interval = interval_bounds.argmin()
    assert row["minimum_sampled_distance_m"] == pytest.approx(distances.min(), abs=1e-8, rel=0)
    assert row["minimum_sample_time_s"] == pytest.approx(clock[distances.argmin()])
    assert row["interval_lower_bound_m"] == pytest.approx(interval_bounds[interval], abs=1e-8, rel=0)
    assert row["worst_interval_s"] == pytest.approx(clock[interval:interval + 2])
    assert row["passed"] is bool(distances.min() >= required and interval_bounds[interval] >= required)
    return distances.min(), interval_bounds[interval]


@pytest.mark.parametrize(("shape", "wind", "status"), CASES)
def test_physical_surveys_from_retained_samples(campaign, shape, wind, status):
    directory = campaign / f"{shape}-{wind}"
    summary = read_json(directory / "summary.json")
    envelope = read_json(directory / summary["single_aircraft_limits"])["sampled_envelopes"]["x8"]
    assert (summary["shape"], summary["wind_case"]) == (shape, wind)
    assert summary["minimum_pair_center_distance_m"] == 60
    assert summary["minimum_obstacle_surface_clearance_m"] == 10
    assert summary["conditional_continuous_center_speed_limit_m_s"] == 75
    tracks = {}
    digests = set()
    timing = []
    aircraft = summary["aircraft"]
    assert [row["aircraft_id"] for row in aircraft] == [1, 2, 3, 4]
    assert [row["strip_east_m"] for row in aircraft] == [0, 120, 240, 360]
    for row in aircraft:
        aircraft_id = row["aircraft_id"]
        saved = read_json(directory / row["evidence"])
        assert saved["failures"] == row["technical_failures"] == []
        trace, score = saved["trace"], saved["score"]
        assert trace["model"] == "x8"
        assert (trace["shape"], trace["wind_case"]) == (shape, wind)
        assert trace["reference"]["aircraft_id"] == aircraft_id
        check_envelope(trace, envelope)
        digests.add(trace["reference"]["trajectory_sha256"])
        clock, ecef, ground_speed, (gate_time, gate_miss), tracking = inspect_trace(trace, wind)
        timing.append(clock)
        tracks[aircraft_id] = ecef
        assert ecef[0, 1] == pytest.approx(row["strip_east_m"] + 5, abs=0.1)
        assert 24 <= gate_time <= 26
        assert gate_miss <= 10
        assert score["gate"]["crossing"]["time_s"] == pytest.approx(gate_time)
        assert score["gate"]["crossing"]["radial_error_m"] == pytest.approx(gate_miss)
        limits = {
            "max_timed_position_error_m": 10,
            "max_lateral_error_m": 10,
            "max_final_interval_lateral_error_m": 1,
        }
        assert score["failures"] == row["qualification_failures"]
        assert score["failures"]["tracking"] == [
            key for (key, limit), value in zip(limits.items(), tracking, strict=True) if value > limit
        ]
        for key, value in zip(limits, tracking, strict=True):
            assert score["metrics"][key] == pytest.approx(value)
        assert all(not score["failures"][key] for key in ("technical", "wind", "timing", "envelope"))
        assert row["passed"] == score["passed"] == (status == 0)
        assert row["qualification_failures"]["tracking"] == (
            ["max_timed_position_error_m"] if status else []
        )
        chord_speed = (np.linalg.norm(np.diff(ecef, axis=0), axis=1) / np.diff(clock)).max()
        assert max(chord_speed, ground_speed) <= 75
        assert row["peak_ecef_chord_speed_m_s"] == pytest.approx(chord_speed)
        assert row["peak_sampled_ground_speed_m_s"] == pytest.approx(ground_speed)

    assert len(digests) == 4
    assert all(np.array_equal(timing[0], other) for other in timing[1:])
    clock = timing[0]
    pair_ids = list(combinations(tracks, 2))
    assert [tuple(row["aircraft_ids"]) for row in summary["pairs"]] == pair_ids
    pair_values = [
        check_clearance(row, clock, tracks[first] - tracks[second], 0, 150, 60)
        for row, (first, second) in zip(summary["pairs"], pair_ids, strict=True)
    ]
    for column, key in enumerate(("global_minimum_sampled_pair", "global_worst_pair_interval")):
        index = min(range(len(pair_values)), key=lambda i: pair_values[i][column])
        assert summary[key] == summary["pairs"][index]

    obstacle = summary["obstacle"]
    assert obstacle["center_neu_m"] == [300, 60, 0]
    assert obstacle["origin_altitude_m"] == 120
    assert obstacle["radius_m"] == 15
    center = np.asarray([EARTH_X_ORIGIN_M, 60, 300])
    assert obstacle["center_ecef_xyz_m"] == pytest.approx(center, abs=1e-8, rel=0)
    obstacle_rows = summary["obstacle_clearances"]
    assert [row["aircraft_id"] for row in obstacle_rows] == list(tracks)
    for row in obstacle_rows:
        check_clearance(row, clock, tracks[row["aircraft_id"]] - center, 15, 75, 10)
    assert summary["passed"] == (status == 0)


@pytest.mark.parametrize("mutation", ("missing_position", "truncated_trace", "clock_mismatch"))
def test_invalid_trace_cannot_produce_partial_success(campaign, monkeypatch, tmp_path, mutation):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import qualify_four_x8_survey as fleet

    def damaged_replay(*args, aircraft_id, **kwargs):
        path = campaign / f"straight-calm/evidence/x8-{aircraft_id}.json"
        trace = read_json(path)["trace"]
        if aircraft_id == 2:
            samples = trace["samples"]
            if mutation == "missing_position":
                del samples[750]["earth_fixed_position_xyz_m"]
            elif mutation == "truncated_trace":
                samples.pop()
            else:
                samples[750]["time_s"] += 1e-9
        return trace

    monkeypatch.setattr(fleet.replay, "run_qualification_trace", damaged_replay)
    summary = fleet.run_qualification(tmp_path / "partial")
    assert not summary["passed"]
    assert summary["aircraft"][1]["technical_failures"]
    assert summary["global_minimum_sampled_pair"] is None
    assert summary["global_worst_pair_interval"] is None
    assert len(summary["pairs"]) == 6
    for pair in summary["pairs"]:
        assert pair["passed"] == (2 not in pair["aircraft_ids"])
    assert [row["passed"] for row in summary["obstacle_clearances"]] == [True, False, True, True]


def test_cli_rejects_existing_output_directory(campaign):
    output = campaign / "straight-calm"
    summary = output / "summary.json"
    before = summary.read_bytes()
    run = subprocess.run(
        [sys.executable, "scripts/qualify_four_x8_survey.py", "--output-dir", str(output)],
        cwd=ROOT, capture_output=True, text=True, check=False,
    )
    assert run.returncode == 2
    assert "File exists" in run.stderr
    assert summary.read_bytes() == before


@pytest.mark.parametrize("shape", ("straight", "gentle_bend"))
@pytest.mark.parametrize("wind", ("calm", "steady_east", "headwind", "lateral_gust"))
def test_compensation_campaign_matches_inputs_and_retains_every_gate(shape, wind):
    supplied = os.environ.get("FOUR_X8_COMPENSATION_EVIDENCE")
    if not supplied:
        pytest.skip("supply the measured OFF/ON campaign")
    off, on = (Path(supplied) / mode / f"{shape}-{wind}" for mode in ("off", "on"))
    limits = [read_json(path / "limits.json") for path in (off, on)]
    assert limits[0] == limits[1]
    summaries = [read_json(path / "summary.json") for path in (off, on)]
    for summary in summaries:
        assert [row["aircraft_id"] for row in summary["aircraft"]] == [1, 2, 3, 4]
        assert (summary["shape"], summary["wind_case"]) == (shape, wind)
        assert summary["minimum_pair_center_distance_m"] == 60
        assert summary["minimum_obstacle_surface_clearance_m"] == 10
        assert summary["conditional_continuous_center_speed_limit_m_s"] == 75

    tracks = ({}, {})
    for aircraft_id in range(1, 5):
        traces = []
        for mode, (path, summary) in enumerate(zip((off, on), summaries, strict=True)):
            assert summary["wind_compensation"] is bool(mode)
            aircraft = summary["aircraft"][aircraft_id - 1]
            saved = read_json(path / aircraft["evidence"])
            assert saved["failures"] == aircraft["technical_failures"] == []
            trace = saved["trace"]
            traces.append(trace)
            assert trace["reference"]["aircraft_id"] == aircraft_id
            check_envelope(trace, limits[mode]["sampled_envelopes"]["x8"])
            time, ecef, speed, gate, tracking = inspect_trace(trace, wind, wind_compensation=bool(mode))
            assert max(speed, (np.linalg.norm(np.diff(ecef, axis=0), axis=1) / np.diff(time)).max()) <= 75
            tracks[mode][aircraft_id] = ecef
            score = saved["score"]
            assert aircraft["passed"] == score["passed"] == (not any(score["failures"].values()))
            assert all(not score["failures"][key] for key in ("technical", "wind", "timing", "envelope"))
            assert score["failures"]["tracking"] == (
                ["max_timed_position_error_m"] if mode == 0 and wind == "headwind" else []
            )
            assert gate == pytest.approx(tuple(score["gate"]["crossing"][key]
                                               for key in ("time_s", "radial_error_m")))
            for key, value in zip(("max_timed_position_error_m", "max_lateral_error_m",
                                   "max_final_interval_lateral_error_m"), tracking, strict=True):
                assert score["metrics"][key] == pytest.approx(value)
        first, second = traces
        for key in ("reference", "profile", "model_assets_sha256", "jsbsim_version", "conditions"):
            assert first[key] == second[key]
        for key in ("adapter", "capability", "kind", "trim_commands"):
            assert first["controller"][key] == second["controller"][key]
        assert first["controller"]["settings"] | {"wind_compensation": True} == second["controller"]["settings"]

    center = np.array([EARTH_X_ORIGIN_M, 60., 300.])
    for summary, mode_tracks in zip(summaries, tracks, strict=True):
        for row, (first, second) in zip(summary["pairs"], combinations(mode_tracks, 2), strict=True):
            assert row["aircraft_ids"] == [first, second]
            check_clearance(row, CLOCK, mode_tracks[first] - mode_tracks[second], 0, 150, 60)
            assert row["passed"]
        for row, (aircraft_id, positions) in zip(summary["obstacle_clearances"], mode_tracks.items(), strict=True):
            assert row["aircraft_id"] == aircraft_id
            check_clearance(row, CLOCK, positions - center, 15, 75, 10)
            assert row["passed"]
        assert summary["passed"] is all(
            row["passed"] for key in ("aircraft", "pairs", "obstacle_clearances") for row in summary[key]
        )
