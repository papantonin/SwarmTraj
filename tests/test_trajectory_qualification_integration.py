"""Trace-level checks for the offline single-aircraft survey campaign."""

from bisect import bisect_left, bisect_right
from hashlib import sha256
from itertools import product
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from swarm_sim.trajectory2d.dynamics import G


ROOT = Path(__file__).resolve().parents[1]
MODELS = ("c172p", "x8")
SHAPES = ("straight", "gentle_bend")
WINDS = ("calm", "steady_east", "headwind", "lateral_gust")


@pytest.fixture(scope="module")
def campaign(tmp_path_factory):
    supplied = os.environ.get("TRAJECTORY_QUALIFICATION_EVIDENCE")
    if supplied:
        return Path(supplied)
    pytest.importorskip("jsbsim")
    x8_root = ROOT / "results/jsbsim-models/x8-swarmtraj-v1"
    if not (x8_root / "aircraft/x8/x8.xml").is_file():
        pytest.skip("pinned offline X8 model cache unavailable")
    output = tmp_path_factory.mktemp("trajectory-qualification") / "campaign"
    run = subprocess.run(
        [sys.executable, "scripts/qualify_trajectory_controller.py",
         "--output-dir", str(output), "--x8-root", str(x8_root)],
        cwd=ROOT, capture_output=True, text=True, check=False,
    )
    assert run.returncode == 1, run.stdout + run.stderr
    return output


def read_json(path):
    return json.loads(path.read_text())


def wind_at(case, time):
    amplitude = 2 * math.sin(math.pi * min(time, 5) / 10) ** 2
    if case == "steady_east":
        return (0, amplitude, 0)
    if case == "headwind":
        return (-amplitude, 0, 0)
    if case == "lateral_gust" and 10 <= time <= 15:
        return (0, 2 * math.sin(math.pi * (time - 10) / 5) ** 2, 0)
    return (0, 0, 0)


def gate_crossing(times, actual, center, incoming):
    normal = incoming / np.linalg.norm(incoming)
    offsets = (actual - center) @ normal
    for index in range(1, len(times)):
        if offsets[index - 1] < 0 <= offsets[index]:
            assert offsets[index] > 0  # Physical matrix crossings use strict brackets.
            fraction = offsets[index - 1] / (offsets[index - 1] - offsets[index])
            elapsed = times[index - 1] + fraction * (times[index] - times[index - 1])
            point = actual[index - 1] + fraction * (actual[index] - actual[index - 1])
            return elapsed, np.linalg.norm(point - center)
    pytest.fail("no measured forward gate crossing")


def verify_envelope(column, times, bounds, row):
    speed = column("actual_airspeed_m_s")
    bank = column("actual_bank_deg")
    vertical = column("actual_vertical_speed_m_s") + column("observed_wind_ned_m_s")[:, 2]
    gamma = np.degrees(np.arcsin(vertical / speed))
    lift = column("actual_lift_over_weight")
    ceiling = np.minimum(bounds["max_load_factor"], (speed / bounds["stall_speed_with_margin_m_s"]) ** 2)
    intervals = np.diff(times)
    quantities = {
        "airspeed_m_s": speed,
        "bank_deg": bank,
        "bank_rate_deg_s": np.diff(bank) / intervals,
        "air_flight_path_deg": gamma,
        "air_flight_path_rate_deg_s": np.diff(gamma) / intervals,
        "air_vertical_speed_m_s": vertical,
        "air_vertical_acceleration_m_s2": np.diff(vertical) / intervals,
        "thrust_acceleration_m_s2": G * column("actual_thrust_over_weight"),
        "lift_over_weight": lift,
        "loaded_stall_margin": ceiling - lift,
    }
    for key, values in quantities.items():
        assert np.isfinite(values).all()
        check = row[key]
        assert check["minimum"] == pytest.approx(values.min())
        assert check["maximum"] == pytest.approx(values.max())
        assert values.min() >= check["lower_limit"]
        if check["upper_limit"] is not None:
            assert values.max() <= check["upper_limit"]
        assert check["passed"]


def test_physical_campaign_from_raw_positions_and_wind(campaign):
    summary = read_json(campaign / "summary.json")
    envelopes = read_json(campaign / summary["limits"])["sampled_envelopes"]
    cases = summary["cases"]
    assert [(r["model"], r["shape"], r["wind_case"]) for r in cases] == list(
        product(MODELS, SHAPES, WINDS)
    )
    matched = {}
    passed = 0
    for row in cases:
        model, shape, wind = (row[key] for key in ("model", "shape", "wind_case"))
        evidence = read_json(campaign / row["evidence"])
        trace = evidence["trace"]
        assert evidence["case"] == {"model": model, "shape": shape, "wind_case": wind}
        assert evidence["result"] == {key: row[key] for key in ("passed", "failures", "metrics", "gate")}
        identity = tuple(trace[key] for key in (
            "reference", "profile", "model_assets_sha256", "jsbsim_version", "conditions",
        ))
        controller = trace["controller"]
        settings = (controller["settings"], controller["trim_commands"])
        assert (identity, settings) == matched.setdefault((model, shape), (identity, settings))
        samples = trace["samples"]

        def column(key):
            return np.asarray([sample[key] for sample in samples])

        times = column("time_s")
        assert times == pytest.approx(np.arange(1501) / 50, rel=0, abs=1e-8)
        expected = np.asarray([wind_at(wind, t) for t in times])
        actual_wind = column("observed_wind_ned_m_s")
        assert actual_wind == pytest.approx(expected, rel=0, abs=1e-6)
        assert column("commanded_wind_ned_m_s") == pytest.approx(actual_wind, rel=0, abs=1e-6)
        assert actual_wind[625, 1] == pytest.approx(2 if wind in ("lateral_gust", "steady_east") else 0)

        actual = column("actual_position_neu_m")
        assert actual[0, 1] == pytest.approx(5, abs=0.1)
        reference = trace["reference"]
        ref_times = reference["time_s"]
        ref = np.asarray(reference["position_neu_m"])
        digest_fields = {key: reference[key] for key in ("aircraft_id", "frame", "time_s", "position_neu_m")}
        digest_fields["capability"] = controller["capability"]
        digest_fields["origin"] = [
            reference["origin"][axis] for axis in ("latitude_deg", "longitude_deg", "altitude_m")
        ]
        encoded = json.dumps(digest_fields, sort_keys=True, separators=(",", ":"), allow_nan=False)
        assert sha256(encoded.encode()).hexdigest() == reference["trajectory_sha256"]
        on_clock = np.array([np.interp(times, ref_times, axis) for axis in ref.T]).T
        assert column("reference_position_neu_m") == pytest.approx(on_clock, abs=1e-7)
        index = bisect_left(ref_times, 25)
        assert ref_times[index] == 25
        elapsed, radius = gate_crossing(times, actual, ref[index], ref[index] - ref[index - 1])
        assert 24 <= elapsed <= 26
        assert radius <= 10
        assert row["gate"]["crossing"]["time_s"] == pytest.approx(elapsed)
        assert row["gate"]["crossing"]["radial_error_m"] == pytest.approx(radius)
        assert row["failures"]["timing"] == []

        error = actual - on_clock
        tangents = np.diff(ref[:, :2], axis=0)
        indices = [min(bisect_right(ref_times, t) - 1, len(tangents) - 1) for t in times]
        along = tangents[indices]
        lateral = np.abs(along[:, 0] * error[:, 1] - along[:, 1] * error[:, 0]) / np.linalg.norm(along, axis=1)
        checks = {
            "max_timed_position_error_m": (np.linalg.norm(error, axis=1).max(), 10),
            "max_lateral_error_m": (lateral.max(), 10),
            "max_final_interval_lateral_error_m": (lateral[1250:].max(), 1),
        }
        assert row["failures"]["tracking"] == [key for key, (value, limit) in checks.items() if value > limit]
        for key, (value, _) in checks.items():
            assert row["metrics"][key] == pytest.approx(value)
        assert row["failures"]["envelope"] == []
        assert trace["envelope"]["passed"]
        verify_envelope(column, times, envelopes[model], trace["envelope"]["checks"])
        assert row["failures"]["technical"] == row["failures"]["wind"] == []
        assert row["passed"] == (wind != "headwind" and (model == "x8" or shape == "straight"))
        passed += row["passed"]
    assert (summary["case_count"], summary["passed_count"], summary["failed_count"]) == (16, passed, 16 - passed)
    assert passed == 9


@pytest.mark.parametrize(
    ("mutation", "group", "reason"),
    [
        ("truncated", "technical", "sample_clock_invalid"),
        ("wind_missing", "wind", "wind_evidence_invalid"),
        ("wind_wrong", "wind", "max_wind_readback_error_m_s"),
        ("reference_missing", "technical", "position_or_reference_invalid"),
        ("never_crossed", "timing", "missing_forward_crossing"),
        ("early", "timing", "premature_crossing"),
        ("late", "timing", "late_crossing"),
        ("outside", "timing", "off_gate_crossing"),
        ("overspeed", "envelope", "airspeed_m_s"),
    ],
)
def test_qualification_rejects_mutated_evidence(campaign, monkeypatch, mutation, group, reason):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    from qualify_trajectory_controller import model_envelope, score_trace

    trace = read_json(campaign / "evidence/c172p-straight-calm.json")["trace"]
    samples = trace["samples"]
    if mutation == "truncated":
        samples.pop()
    elif mutation == "wind_missing":
        del samples[625]["observed_wind_ned_m_s"]
    elif mutation == "wind_wrong":
        samples[625]["observed_wind_ned_m_s"] = [0, 2, 0]
    elif mutation == "reference_missing":
        del trace["reference"]
    elif mutation == "overspeed":
        samples[625]["actual_airspeed_m_s"] = 1000
    else:
        for sample in samples:
            position = sample["actual_position_neu_m"]
            if mutation == "never_crossed":
                position[0] = 0
            elif mutation == "early":
                position[0] += 88
            elif mutation == "late":
                position[0] -= 88
            elif mutation == "outside":
                position[1] += 20
    result = score_trace(trace, "calm", model_envelope("c172p"))
    assert not result["passed"]
    assert any(failure.startswith(reason) for failure in result["failures"][group])
