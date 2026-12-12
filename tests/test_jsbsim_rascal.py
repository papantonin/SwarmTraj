"""Exercise the optional hash-pinned Rascal bench when its model is available."""

import json
from pathlib import Path
import subprocess
import sys

import pytest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/validate_jsbsim_rascal.py"


def test_rascal_model_hash_mismatch_stops_before_simulation(tmp_path):
    pytest.importorskip("jsbsim")
    model = tmp_path / "aircraft/rascal110/rascal110.xml"
    model.parent.mkdir(parents=True)
    model.write_text("<invalid/>")
    output = tmp_path / "report.json"
    run = subprocess.run([sys.executable, str(SCRIPT), "--model-root", str(tmp_path), "--output", str(output)],
                         capture_output=True, text=True)
    assert run.returncode == 2
    assert "Rascal model hash mismatch" in run.stderr
    assert not output.exists()


def test_rascal_trim_and_tracking_with_gust_and_delayed_position(tmp_path):
    pytest.importorskip("jsbsim")
    model = ROOT / "results/jsbsim-models/rascal110"
    if not (model / "LICENSE").exists():
        pytest.skip("optional Rascal model fixture has not been fetched")
    output = tmp_path / "report.json"
    subprocess.run([sys.executable, str(SCRIPT), "--model-root", str(model), "--output", str(output)], check=True)
    report = json.loads(output.read_text())
    trim = report["trim"]
    assert trim["verified"] and trim["propeller_rpm"] > 1000.
    assert trim["free_hold_maximum_changes"]["altitude_m"] < 0.25
    assert all(abs(value) < 1e-5 for value in trim["linear_acceleration_residual_m_s2"])
    cases = report["cases"]
    assert cases["calm"]["maximum_3d_error_m"] < 0.05
    assert cases["crosswind"]["maximum_observed_wind_m_s"] == pytest.approx(2.)
    perfect, delayed = (cases[name] for name in ("gust", "gust_delayed_position"))
    assert perfect["trace"][-1]["time_s"] == delayed["trace"][-1]["time_s"] == 40.
    assert perfect["trace"][-1]["observed_wind_ned_m_s"] == delayed["trace"][-1]["observed_wind_ned_m_s"]
    assert delayed["maximum_3d_error_m"] > perfect["maximum_3d_error_m"]
    assert delayed["trace"][20]["position_measurement_error_m"] > 2.
