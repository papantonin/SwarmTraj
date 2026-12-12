"""Verify the documented X8 model corrections and replay acceptance gates."""

import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def x8(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import validate_jsbsim_x8

    return validate_jsbsim_x8


def test_x8_corrections_and_unsupported_initial_trim(x8):
    source = b"""<fdm_config>
      <fileheader><author>Example source author</author></fileheader>
      <mass_balance><ixx>1.2290</ixx><iyy>0.1702</iyy>
        <izz>0.8808</izz><ixz>0.9343</ixz></mass_balance>
      <aerodynamics>
        <function name="aero/coefficient/Clda"><product><value>0.1202</value></product></function>
        <function name="aero/coefficient/Cnda"><product><value>0.1202</value></product></function>
      </aerodynamics>
      <output name="JSBoutX8.csv"/>
    </fdm_config>"""
    fixed = ET.fromstring(x8.corrected_xml(source))
    assert fixed.findtext("fileheader/author") == "Example source author"
    assert fixed.find("mass_balance").get("negated_crossproduct_inertia") == "false"
    assert [float(fixed.findtext(f"mass_balance/{axis}")) for axis in ("ixx", "iyy", "izz", "ixz")] == [
        0.325, 0.140, 0.400, 0.029,
    ]
    assert fixed.findtext(".//function[@name='aero/coefficient/Clda']/product/value") == "0.1202"
    assert fixed.findtext(".//function[@name='aero/coefficient/Cnda']/product/value") == "-0.00339"
    assert fixed.find("output") is None

    for request in (x8.Maneuver(bank_deg=2., airspeed_m_s=20.),
                    x8.Maneuver(flight_path_deg=-1., airspeed_m_s=20.),
                    x8.Maneuver(airspeed_m_s=24.)):
        with pytest.raises(ValueError, match="requires level flight"):
            x8.solve_level_trim(None, None, request)


def test_campaign_classifies_wind_relative_to_initial_heading(x8):
    from validate_jsbsim_x8_campaign import wind_cases

    heading = math.pi / 2.
    cases = {name: (option, wind) for name, option, wind in wind_cases(heading)}
    assert len(cases) == 15
    expected = {"tail": (0., 1.), "head": (0., -1.), "cross-right": (-1., 0.), "cross-left": (1., 0.)}
    for speed in (1, 3, 5):
        for label, direction in expected.items():
            option, wind = cases[f"{label}-{speed}"]
            assert option == "--wind-ne"
            assert wind == pytest.approx(tuple(speed * component for component in direction))
    assert cases["gust-cross-5"][0] == "--gust-ne"
    assert cases["gust-cross-5"][1] == pytest.approx((-5., 0.))


def test_local_wind_projection_and_speed_compensation(x8):
    from jsbsim_wind import air_velocity_ne, estimate_wind_ne, wind_corrected_velocity

    state = {"angle_of_attack_deg": 10., "sideslip_deg": 0., "bank_deg": 0., "pitch_deg": 10.,
             "heading_deg": 90., "airspeed_m_s": 20., "north_speed_m_s": -3., "east_speed_m_s": 21.}
    air_ne = air_velocity_ne(state)
    assert air_ne == pytest.approx((0., 20.), abs=1e-12)
    wind = estimate_wind_ne((1., -3.), state, air_ne, 0.5)
    assert wind == pytest.approx((-1., -1.))
    assert wind_corrected_velocity(20., math.pi / 2., 0., wind) == pytest.approx((1., 21., 0.))
    banked = {**state, "angle_of_attack_deg": 30., "pitch_deg": 0., "heading_deg": 0., "bank_deg": 90.}
    assert air_velocity_ne(banked) == pytest.approx((10. * math.sqrt(3.), -10.))


def test_x8_cached_model_end_to_end_and_strict_tracking_rejection(x8, tmp_path):
    pytest.importorskip("jsbsim")
    pytest.importorskip("swarm_sim._trajectory_native")
    cache = ROOT / x8.DEFAULT_ROOT
    if not (cache / x8.EFFECTIVE_XML).is_file():
        pytest.skip("pinned X8 cache is optional, populate with validate_jsbsim_x8.py --fetch-model")
    model_root = tmp_path / "model"
    shutil.copytree(cache, model_root)
    output = tmp_path / "nominal"
    subprocess.run([sys.executable, str(ROOT / "scripts/validate_jsbsim_x8.py"),
                    "--model-root", str(model_root), "--output", str(output)], check=True)
    trim = json.loads((output / "trim.json").read_text())
    report = json.loads((output / "flight/replay.json").read_text())
    assert [case["request"]["airspeed_m_s"] for case in trim["cases"]] == [16., 20., 23.]
    assert all(case["verified"] and case["maximum_hold_errors"]["altitude_m"] < 0.001 for case in trim["cases"])
    assert report["aircraft_bindings"][0]["assets"] == trim["assets"]
    assert report["execution_validated"] and all(report["checks"].values())
    assert report["trace"][-1]["time_s"] == 125.
    assert report["maximum_sampled_bank_deg"] > 10.
    assert report["max_sampled_tracking_error_m"] < 3.
    assert report["sampled_passage_time_error_s"] == pytest.approx(0., abs=0.02)

    command = [sys.executable, str(ROOT / "scripts/validate_jsbsim_replay.py"),
               "--mission", str(output / "mission.json"), "--bindings", str(output / "bindings.json")]
    strict = tmp_path / "strict"
    rejected = subprocess.run([*command, "--output", str(strict), "--tracking-limit", "1.5"], check=False)
    assert rejected.returncode == 2
    rejected_report = json.loads((strict / "replay.json").read_text())
    assert {key for key, passed in rejected_report["checks"].items() if not passed} == {"sampled_tracking"}
    assert rejected_report["trace"] == report["trace"]

    gust = tmp_path / "gust"
    subprocess.run([*command, "--output", str(gust), "--gust-ne", "0", "3"], check=True)
    gust_report = json.loads((gust / "replay.json").read_text())
    assert gust_report["mission_sha256"] == report["mission_sha256"]
    assert gust_report["wind"]["model"] == "gust"
    assert gust_report["wind"]["horizontal_speed_bound_m_s"] == 3.
    assert gust_report["checks"]["sampled_wind"]
    assert gust_report["trace"][0]["observed_wind_ned_m_s"] == pytest.approx([0., 0., 0.], abs=1e-10)
    from swarm_sim.trajectory2d.perturbations import wind_at

    assert gust_report["trace"][350]["observed_wind_ned_m_s"] == pytest.approx(
        wind_at(7., 0, 3., "gust", 90.), abs=1e-9)

    from validate_jsbsim_x8_campaign import run_replay

    cardinal = run_replay("cardinal-wind", output / "mission.json", output / "bindings.json",
                          tmp_path, wind=(-6.123233995736766e-17, -1.))
    assert cardinal["status"] == "validated"
    assert cardinal["wind"]["target_ned_m_s"] == [-6.123233995736766e-17, -1., 0.]

    binding_path = output / "bindings.json"
    binding = json.loads(binding_path.read_bytes())
    tailwind = (3. * math.cos(0.1), 3. * math.sin(0.1))
    baseline = run_replay("tailwind-baseline", output / "mission.json", binding_path, tmp_path, wind=tailwind)
    assert baseline["status"] == "rejected"
    binding["aircraft"][0]["settings"] = {"wind_compensation": True}
    binding_path.write_text(json.dumps(binding))
    compensated = run_replay("tailwind-estimated", output / "mission.json", binding_path, tmp_path, wind=tailwind)
    assert compensated["status"] == "validated"
    assert compensated["mission_sha256"] == baseline["mission_sha256"] == report["mission_sha256"]
    aircraft, = compensated["aircraft"]
    assert aircraft["maximum_tracking_error_m"] < 10.
    assert aircraft["wind_estimation"]["final_estimate_ne_m_s"] == pytest.approx(tailwind, abs=1e-6)

    reduced = tmp_path / "reduced"
    binding["aircraft"][0]["settings"] = {"test_thrust_cap_n": 5.}
    binding_path.write_text(json.dumps(binding))
    assert subprocess.run([*command, "--output", str(reduced)], check=False).returncode == 2
    reduced_report = json.loads((reduced / "replay.json").read_text())
    assert reduced_report["mission_sha256"] == report["mission_sha256"]
    assert reduced_report["clipped_command_samples"]["throttle"] > 0
    assert reduced_report["maximum_sampled_thrust_acceleration_m_s2"] < report["maximum_sampled_thrust_acceleration_m_s2"]

    with (model_root / x8.EFFECTIVE_XML).open("ab") as stream:
        stream.write(b"\n")
    assert subprocess.run([*command, "--output", str(tmp_path / "tampered")], check=False).returncode == 2
