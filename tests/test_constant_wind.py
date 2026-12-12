"""Check the wind bench against hand-computed displacement vectors."""

import json
from pathlib import Path
import subprocess
import sys

import pytest


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/validate_constant_wind.py"


def run_bench(tmp_path, *options):
    output = tmp_path / "report.json"
    subprocess.run([sys.executable, str(SCRIPT), "--output", str(output), *options], check=True)
    report = json.loads(output.read_text())
    assert report["passed"] and report["duration_s"] == 3.
    return report


def assert_displacements(bench, expected, tolerance):
    cases = bench["cases"]
    assert bench["passed"]
    assert set(cases) == {"calm", "headwind", "tailwind", "crosswind", "mismatched_forecast"}
    for row, displacement in zip(cases.values(), expected, strict=True):
        assert row["passed"]
        assert row["analytical_displacement_ne_m"] == displacement
        assert row["observed_displacement_ne_m"] == pytest.approx(displacement, abs=tolerance)
    mismatch = cases["mismatched_forecast"]
    assert mismatch["observed_displacement_ne_m"] == cases["crosswind"]["observed_displacement_ne_m"]
    assert mismatch["analytical_minus_forecast_ne_m"] == [-3., 9.]
    assert mismatch["observed_minus_forecast_ne_m"] == pytest.approx([-3., 9.], abs=tolerance)


def test_native_held_segment_displacement_and_forecast_independence(tmp_path):
    native = run_bench(tmp_path)["native"]
    assert_displacements(native, [[36., 0.], [30., 0.], [42., 0.], [36., 6.], [36., 6.]], 1e-9)
    for row in native["cases"].values():
        assert row["peak_errors"]["airspeed_m_s"] < 1e-10
        assert row["peak_errors"]["altitude_m"] < 1e-9


def test_jsbsim_initialization_preserves_airspeed_and_injects_vector(tmp_path):
    pytest.importorskip("jsbsim")
    bench = run_bench(tmp_path, "--jsbsim")["jsbsim"]
    assert_displacements(bench, [[132., 0.], [126., 0.], [138., 0.], [132., 6.], [132., 6.]], 1.)
    cases = bench["cases"]
    calm_ne = cases["calm"]["initial_ground_velocity_ne_m_s"]
    for row, wind in zip(cases.values(), [(0., 0.), (-2., 0.), (2., 0.), (0., 2.), (0., 2.)], strict=True):
        assert row["initial_airspeed_m_s"] == pytest.approx(44., abs=1e-6)
        assert row["initial_wind_ned_m_s"] == pytest.approx([*wind, 0.], abs=1e-9)
        delta = [actual - calm for actual, calm in zip(row["initial_ground_velocity_ne_m_s"], calm_ne, strict=True)]
        assert delta == pytest.approx(wind, abs=1e-6)
        assert row["peak_errors"]["paired_drift_m"] <= 0.25
