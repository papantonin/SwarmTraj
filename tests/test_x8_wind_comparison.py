"""Recompute the civil survey timing and clearance from physical samples."""

from hashlib import sha256
from itertools import combinations
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile

import numpy as np
import pytest

from test_four_x8_survey_integration import (
    CLOCK, ROOT, check_clearance, check_envelope, measure_gate, measure_tracking, read_json,
)


SHAPES = ("straight", "gentle_bend")
WINDS = ("calm", "steady_east", "headwind", "lateral_gust")


def straight_events(trace):
    """Return the first forward gate crossing and the peak sampled timed error."""
    samples = trace["samples"]

    def read_column(key):
        data = np.asarray([sample[key] for sample in samples], dtype=float)
        assert np.isfinite(data).all()
        return data

    clock = read_column("time_s")
    positions = read_column("actual_position_neu_m")
    reference = trace["reference"]
    plan_time = np.asarray(reference["time_s"])
    plan_pos = np.asarray(reference["position_neu_m"])
    gate_center = plan_pos[np.searchsorted(plan_time, 25)]
    north_offset = positions[:, 0] - gate_center[0]
    first = np.flatnonzero((north_offset[:-1] < 0) & (north_offset[1:] >= 0))[0]
    weight = -north_offset[first] / (north_offset[first + 1] - north_offset[first])
    crossing_time = (1 - weight) * clock[first] + weight * clock[first + 1]

    def reference_at(query):
        return np.stack([np.interp(query, plan_time, axis) for axis in plan_pos.T], axis=-1)

    errors = positions - reference_at(clock)
    peak = np.linalg.norm(errors, axis=1).argmax()
    controls = {
        "airspeed_m_s": read_column("actual_airspeed_m_s"),
        "ground_speed_m_s": read_column("actual_ground_speed_m_s"),
        "ground_north_speed_m_s": read_column("actual_ground_velocity_ned_m_s")[:, 0],
        "throttle_norm": read_column("actual_throttle_norm"),
        "bank_deg": read_column("actual_bank_deg"),
    }
    for surface in samples[0]["surface_deflections_deg"]:
        controls[surface + "_deg"] = np.array([
            row["surface_deflections_deg"][surface] for row in samples
        ])

    def event(time, position, values):
        delta = position - reference_at(time)
        return {
            "time_s": float(time),
            "along_m": float(delta[0]),
            "lateral_east_m": float(delta[1]),
            "vertical_up_m": float(delta[2]),
            "timed_error_m": float(np.linalg.norm(delta)),
            **{key: float(value) for key, value in values.items()},
        }

    crossing_point = (1 - weight) * positions[first] + weight * positions[first + 1]
    crossing = event(crossing_time, crossing_point, {
        key: (1 - weight) * series[first] + weight * series[first + 1]
        for key, series in controls.items()
    })
    crossing.update({
        "delay_s": float(crossing_time - 25),
        "gate_miss_m": float(np.linalg.norm(crossing_point - gate_center)),
        "gate_lateral_east_m": float(crossing_point[1] - gate_center[1]),
        "gate_vertical_up_m": float(crossing_point[2] - gate_center[2]),
    })
    peak_event = event(clock[peak], positions[peak], {key: series[peak] for key, series in controls.items()})
    if "preceding_control" in samples[first + 1]:
        # The command for the interval ending at the right sample is held at the crossing.
        crossing["held_control"] = samples[first + 1]["preceding_control"]
        peak_event["preceding_control"] = samples[peak]["preceding_control"]
    return {
        "crossing": crossing,
        "peak": peak_event,
        "clipped_command_samples": trace["controller"]["clipped_command_samples"],
    }


def test_disabled_straight_events(tmp_path):
    directory = os.environ.get("X8_WIND_BASELINE")
    if directory:
        directory = Path(directory)
    else:
        pytest.importorskip("jsbsim")
        if not (ROOT / "results/jsbsim-models/x8-swarmtraj-v1/aircraft/x8/x8.xml").is_file():
            pytest.skip("pinned offline X8 model cache unavailable")
        directory = tmp_path / "straight-headwind"
        run = subprocess.run(
            [sys.executable, "scripts/qualify_four_x8_survey.py",
             "--output-dir", str(directory), "--wind-case", "headwind"],
            cwd=ROOT, capture_output=True, text=True, check=False,
        )
        assert run.returncode == 1, run.stdout + run.stderr

    events = []
    for aircraft_id in range(1, 5):
        saved = read_json(directory / "evidence" / f"x8-{aircraft_id}.json")
        assert saved["trace"]["controller"]["settings"]["wind_compensation"] is False
        result = straight_events(saved["trace"])
        crossing, peak = result["crossing"], result["peak"]
        score = saved["score"]
        assert score["gate"]["crossing"]["time_s"] == pytest.approx(crossing["time_s"])
        assert score["gate"]["crossing"]["radial_error_m"] == pytest.approx(crossing["gate_miss_m"])
        assert score["metrics"]["max_timed_position_error_m"] == pytest.approx(peak["timed_error_m"])
        assert 0.75 < crossing["delay_s"] < 0.77
        assert crossing["along_m"] == pytest.approx(-20 * crossing["delay_s"], abs=1e-8)
        assert abs(crossing["gate_lateral_east_m"]) < 0.01
        assert abs(crossing["gate_vertical_up_m"]) > 0.99
        assert peak["time_s"] == pytest.approx(23.3)
        assert not any(result["clipped_command_samples"].values())
        events.append(result)

    assert round(max(row["peak"]["timed_error_m"] for row in events), 2) == 15.32
    output = os.environ.get("X8_WIND_AUDIT_OUTPUT")
    if output:
        Path(output).write_text(json.dumps({"disabled": events}, indent=2) + "\n", encoding="utf-8")


def audit_fleet_case(read, shape, wind, enabled):
    summary = read("summary.json")
    assert (summary["shape"], summary["wind_case"], summary["wind_compensation"]) == (shape, wind, enabled)
    assert [summary[key] for key in (
        "minimum_pair_center_distance_m", "minimum_obstacle_surface_clearance_m",
        "conditional_continuous_center_speed_limit_m_s",
    )] == [60, 10, 75]
    envelope = read(summary["single_aircraft_limits"])["sampled_envelopes"]["x8"]
    expected_wind = np.zeros((len(CLOCK), 3))
    ramp = 2 * np.sin(np.pi * np.minimum(CLOCK, 5) / 10) ** 2
    if wind == "steady_east":
        expected_wind[:, 1] = ramp
    elif wind == "headwind":
        expected_wind[:, 0] = -ramp
    elif wind == "lateral_gust":
        expected_wind[:, 1] = 2 * np.sin(np.pi * np.clip((CLOCK - 10) / 5, 0, 1)) ** 2

    tracks, identities, events, gates, errors, failures = {}, [], [], [], [], []
    aircraft = summary["aircraft"]
    assert [row["aircraft_id"] for row in aircraft] == [1, 2, 3, 4]
    for row in aircraft:
        aircraft_id = row["aircraft_id"]
        saved = read(row["evidence"])
        trace, score = saved["trace"], saved["score"]
        assert saved["failures"] == row["technical_failures"] == []
        assert (trace["model"], trace["shape"], trace["wind_case"]) == ("x8", shape, wind)
        samples = trace["samples"]

        def series(key):
            values = np.asarray([sample[key] for sample in samples], dtype=float)
            assert np.isfinite(values).all()
            return values

        clock = series("time_s")
        assert clock == pytest.approx(CLOCK, abs=1e-8, rel=0)
        if tracks:
            assert np.array_equal(clock, common_clock)
        common_clock = clock
        for key in ("commanded_wind_ned_m_s", "observed_wind_ned_m_s"):
            assert series(key) == pytest.approx(expected_wind, abs=1e-6, rel=0)

        controller = trace["controller"]
        settings = {**controller["settings"]}
        assert settings.pop("wind_compensation") is enabled
        reference = trace["reference"]
        assert reference["aircraft_id"] == aircraft_id
        origin = reference["origin"]
        digest_data = {key: reference[key] for key in ("aircraft_id", "frame", "time_s", "position_neu_m")}
        digest_data["origin"] = [origin[key] for key in ("latitude_deg", "longitude_deg", "altitude_m")]
        digest_data["capability"] = controller["capability"]
        digest_input = json.dumps(digest_data, sort_keys=True, separators=(",", ":"), allow_nan=False)
        assert reference["trajectory_sha256"] == sha256(digest_input.encode()).hexdigest()
        assert reference["origin"] == {"latitude_deg": 0, "longitude_deg": 0, "altitude_m": 120}
        assert trace["conditions"]["strip_east_m"] == row["strip_east_m"] == (aircraft_id - 1) * 120
        planned = np.asarray(reference["position_neu_m"])
        plan_time = np.asarray(reference["time_s"])
        assert plan_time == pytest.approx(CLOCK, abs=1e-12, rel=0)
        assert np.all(planned[:, 2] == 0)
        assert planned[0] == pytest.approx([0, row["strip_east_m"], 0])
        assert np.linalg.norm(np.diff(planned, axis=0), axis=1) / np.diff(CLOCK) == pytest.approx(20)
        if shape == "straight":
            assert planned[:, 0] == pytest.approx(20 * CLOCK)
            assert np.all(planned[:, 1] == row["strip_east_m"])
        local = series("actual_position_neu_m")
        assert local[0] - planned[0] == pytest.approx([0, 5, 0], abs=0.1)
        identities.append({
            "reference": reference, "settings": settings, "conditions": trace["conditions"],
            "model_assets": trace["model_assets_sha256"], "jsbsim_version": trace["jsbsim_version"],
            "profile": trace["profile"], "initial_sample": samples[0],
            "trim": controller["trim_commands"],
        })

        gate_time, gate_miss = measure_gate(clock, local, plan_time, planned)
        assert score["gate"]["crossing"]["time_s"] == pytest.approx(gate_time)
        assert score["gate"]["crossing"]["radial_error_m"] == pytest.approx(gate_miss)
        assert 24 <= gate_time <= 26 and gate_miss <= 10
        gates.append((gate_time, gate_miss))
        tracking = measure_tracking(clock, local, plan_time, planned)
        limits = {"max_timed_position_error_m": 10, "max_lateral_error_m": 10,
                  "max_final_interval_lateral_error_m": 1}
        expected_failures = [key for (key, limit), value in zip(limits.items(), tracking, strict=True)
                             if value > limit]
        for key, value in zip(limits, tracking, strict=True):
            assert score["metrics"][key] == pytest.approx(value)
        assert score["failures"] == row["qualification_failures"]
        assert score["failures"]["tracking"] == expected_failures
        assert all(not score["failures"][key] for key in ("technical", "wind", "timing", "envelope"))
        assert score["passed"] is row["passed"] is (not expected_failures)
        check_envelope(trace, envelope)
        errors.append(tracking)
        failures.append(expected_failures)

        if shape == "straight" and wind == "headwind":
            events.append(straight_events(trace))
            control = [sample["preceding_control"] for sample in samples[1:]]
            estimate = control[-1]["estimated_wind_ne_m_s"]
            if enabled:
                assert estimate == pytest.approx([-2, 0], abs=0.01)
            else:
                assert all(item["estimated_wind_ne_m_s"] is None for item in control)
            assert not any(item["throttle_clipped"] for item in control)

        ecef = series("earth_fixed_position_xyz_m")
        assert ecef.shape == (len(CLOCK), 3)
        assert ecef[:, [2, 1]] == pytest.approx(local[:, :2], abs=1e-7, rel=0)
        speed = np.linalg.norm(series("actual_ground_velocity_ned_m_s"), axis=1)
        chord_speed = np.linalg.norm(np.diff(ecef, axis=0), axis=1) / np.diff(clock)
        assert series("actual_ground_speed_m_s") == pytest.approx(speed, abs=1e-8, rel=0)
        assert row["peak_ecef_chord_speed_m_s"] == pytest.approx(chord_speed.max())
        assert row["peak_sampled_ground_speed_m_s"] == pytest.approx(speed.max())
        assert max(speed.max(), chord_speed.max()) <= 75
        tracks[aircraft_id] = ecef

    pair_ids = list(combinations(tracks, 2))
    assert [tuple(row["aircraft_ids"]) for row in summary["pairs"]] == pair_ids
    pairs = [check_clearance(row, common_clock, tracks[a] - tracks[b], 0, 150, 60)
             for row, (a, b) in zip(summary["pairs"], pair_ids, strict=True)]
    assert summary["global_minimum_sampled_pair"] == min(
        summary["pairs"], key=lambda row: row["minimum_sampled_distance_m"])
    assert summary["global_worst_pair_interval"] == min(
        summary["pairs"], key=lambda row: row["interval_lower_bound_m"])
    obstacle = summary["obstacle"]
    assert obstacle["center_neu_m"] == [300, 60, 0] and obstacle["radius_m"] == 15
    assert obstacle["center_ecef_xyz_m"] == [6_378_257, 60, 300]
    assert [row["aircraft_id"] for row in summary["obstacle_clearances"]] == list(tracks)
    obstacles = [check_clearance(row, common_clock, tracks[row["aircraft_id"]] -
                                 obstacle["center_ecef_xyz_m"], 15, 75, 10)
                 for row in summary["obstacle_clearances"]]
    assert all(bound >= 60 for _, bound in pairs)
    assert all(bound >= 10 for _, bound in obstacles)
    assert summary["passed"] is (not any(failures))
    digests = [row["reference"]["trajectory_sha256"] for row in identities]
    assert len(set(digests)) == 4
    return identities, {
        "reference_digests": digests,
        "passed": summary["passed"], "tracking_failures_by_aircraft": failures,
        "worst_timed_error_m": max(error[0] for error in errors),
        "worst_lateral_error_m": max(error[1] for error in errors),
        "worst_tail_lateral_error_m": max(error[2] for error in errors), "latest_gate_s": max(time for time, _ in gates),
        "largest_gate_miss_m": max(miss for _, miss in gates),
        "minimum_sampled_pair_m": min(sampled for sampled, _ in pairs),
        "minimum_pair_bound_m": min(bound for _, bound in pairs),
        "minimum_sampled_obstacle_m": min(sampled for sampled, _ in obstacles),
        "minimum_obstacle_bound_m": min(bound for _, bound in obstacles),
        **({"headwind_events": events} if events else {}),
    }


def run_fleet(directory, shape, wind, enabled):
    if not (ROOT / "results/jsbsim-models/x8-swarmtraj-v1/aircraft/x8/x8.xml").is_file():
        pytest.skip("pinned offline X8 model cache unavailable")
    pytest.importorskip("jsbsim")
    command = [
        sys.executable, "scripts/qualify_four_x8_survey.py",
        "--output-dir", str(directory), "--shape", shape, "--wind-case", wind,
    ]
    if enabled:
        command.append("--wind-compensation")
    run = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, check=False)
    assert run.returncode == int(wind == "headwind" and not enabled), run.stdout + run.stderr


def test_paired_fleet_evidence(tmp_path):
    supplied = os.environ.get("X8_WIND_MATRIX")
    campaign = Path(supplied) if supplied else tmp_path
    cases = [(shape, wind) for shape in SHAPES for wind in WINDS] if supplied else [("straight", "headwind")]
    if campaign.is_file():
        with tarfile.open(campaign, "r:gz") as archive:
            root = archive.getnames()[0].rstrip("/")
            results = audit_matrix(campaign, cases, supplied, archive, root)
    else:
        results = audit_matrix(campaign, cases, supplied)

    headwind = results["straight-headwind"]
    assert headwind["off"]["worst_timed_error_m"] == pytest.approx(15.3159, abs=0.001)
    assert headwind["on"]["worst_timed_error_m"] == pytest.approx(5.0069, abs=0.001)
    assert headwind["off"]["latest_gate_s"] - headwind["on"]["latest_gate_s"] > 0.7
    audit_dir = os.environ.get("X8_WIND_AUDIT_DIR")
    if audit_dir:
        output = Path(audit_dir) / "paired-matrix-audit.json"
        output.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")


def audit_matrix(campaign, cases, supplied, archive=None, root=None):
    results = {}
    for shape, wind in cases:
        mode_reports = {}
        matched_inputs = []
        for mode, enabled in (("off", False), ("on", True)):
            directory = campaign / mode / f"{shape}-{wind}"
            if not supplied:
                run_fleet(directory, shape, wind, enabled)
            def read(name):
                if archive is None:
                    return read_json(directory / name)
                with archive.extractfile(f"{root}/{mode}/{shape}-{wind}/{name}") as member:
                    return json.load(member)

            identities, report = audit_fleet_case(read, shape, wind, enabled)
            assert report["passed"] is (wind != "headwind" or enabled)
            mode_reports[mode] = report
            matched_inputs.append(identities)
        assert matched_inputs[0] == matched_inputs[1]
        results[f"{shape}-{wind}"] = mode_reports
    return results


def test_single_x8_control_evidence(tmp_path):
    supplied = os.environ.get("X8_WIND_SINGLE")
    directory = Path(supplied) if supplied else tmp_path / "single"
    if not supplied:
        if not (ROOT / "results/jsbsim-models/x8-swarmtraj-v1/aircraft/x8/x8.xml").is_file():
            pytest.skip("pinned offline X8 model cache unavailable")
        pytest.importorskip("jsbsim")
        run = subprocess.run(
            [sys.executable, "scripts/diagnose_x8_survey_headwind.py", "--output-dir", str(directory)],
            cwd=ROOT, capture_output=True, text=True, check=False,
        )
        assert run.returncode == 1, run.stdout + run.stderr

    summary = read_json(directory / "summary.json")
    results = {}
    for wind in ("calm", "headwind"):
        off_record, on_record = (summary["cases"][wind][mode] for mode in ("off", "on"))
        off, on = (read_json(directory / record["trace"]) for record in (off_record, on_record))
        assert off["reference"] == on["reference"]
        assert off["samples"][0] == on["samples"][0]
        assert off["controller"]["trim_commands"] == on["controller"]["trim_commands"]
        assert off["conditions"] == on["conditions"]
        results[wind] = {}
        for enabled, trace, record in ((False, off, off_record), (True, on, on_record)):
            assert trace["controller"]["settings"]["wind_compensation"] is enabled
            assert record["qualification"]["passed"] is (wind == "calm" or enabled)
            events = straight_events(trace)
            before_gate = [row["preceding_control"] for row in trace["samples"][1:] if row["time_s"] <= 25]
            requests = [row["requested_airspeed_m_s"] for row in before_gate]
            throttle = [row["applied_throttle"] for row in before_gate]
            assert requests == [row["applied_airspeed_setpoint_m_s"] for row in before_gate]
            assert max(requests) < 24
            assert max(throttle) < 1
            assert not any(row["throttle_clipped"] for row in before_gate)
            results[wind]["on" if enabled else "off"] = {
                **events, "maximum_airspeed_request_through_gate_m_s": max(requests),
                "maximum_throttle_through_gate": max(throttle),
            }

    headwind = results["headwind"]
    assert headwind["off"]["peak"]["timed_error_m"] == pytest.approx(15.3159, abs=0.001)
    assert headwind["on"]["peak"]["timed_error_m"] == pytest.approx(5.0001, abs=0.001)
    assert headwind["off"]["crossing"]["held_control"]["estimated_wind_ne_m_s"] is None
    assert headwind["on"]["crossing"]["held_control"]["estimated_wind_ne_m_s"] == pytest.approx([-2, 0], abs=0.01)
    assert headwind["on"]["crossing"]["gate_miss_m"] > headwind["off"]["crossing"]["gate_miss_m"]

    audit_dir = os.environ.get("X8_WIND_AUDIT_DIR")
    if audit_dir:
        output = Path(audit_dir) / "single-control-audit.json"
        output.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
