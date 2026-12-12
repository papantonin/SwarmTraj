from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from swarm_sim.trajectory2d.aircraft_profiles import load_aircraft_profile
from swarm_sim.trajectory2d.flight3d import trim_control
from swarm_sim.trajectory2d.native_backend import propagate
from swarm_sim.trajectory2d.planning import Config
from swarm_sim.trajectory2d.survey_reference import (
    DEFAULT_FORECAST,
    generate_aircraft_reference,
    generate_survey_reference,
    load_survey_reference,
    write_survey_reference,
)

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def profile():
    return load_aircraft_profile(ROOT / "examples/aircraft/c172p_jsbsim_approx.json")


def test_calm_equivalence_and_forecast_changes_reference(profile):
    calm = replace(DEFAULT_FORECAST, velocity_xy_mps=(0., 0.))
    reference = generate_aircraft_reference(1, calm, profile)
    time = np.asarray(reference["time_s"])
    position = np.asarray(reference["position_neu_m"])
    np.testing.assert_allclose(position[:, 0], 44. * time, atol=1e-9, rtol=0.)
    np.testing.assert_array_equal(position[:, 1:], 0.)
    np.testing.assert_array_equal(reference["air_reference"], np.tile([44., 0., 0., 0.], (len(time), 1)))

    wind = generate_aircraft_reference(1, DEFAULT_FORECAST, profile)
    wind_position = np.asarray(wind["position_neu_m"])
    np.testing.assert_allclose(wind_position[:, 0], np.sqrt(44.**2 - 2.**2) * time, atol=1e-9, rtol=0.)
    np.testing.assert_allclose(wind_position[:, 1:], 0., atol=1e-9, rtol=0.)
    assert wind["initial_state"]["air_heading_rad"] < 0.
    assert wind_position[-1, 0] < position[-1, 0]


def test_equal_fixed_commands_preserve_sixty_metre_offset(profile):
    config = profile.apply(Config())
    initial = np.array([0., 0., 100., 44., .1, 0., .01])
    offset = np.array([0., 60., 0., 0., 0., 0., 0.])
    first, second = initial, initial + offset
    control = trim_control(initial, config.flight)
    wind = (*DEFAULT_FORECAST.velocity_xy_mps, 0.)
    for _ in range(150):
        first = propagate(first, control, .2, config, wind=wind)
        second = propagate(second, control, .2, config, wind=wind)
        np.testing.assert_allclose(second - first, offset, rtol=0., atol=1e-10)


@pytest.mark.parametrize("bend", [False, True])
def test_independent_generation_round_trips(tmp_path, profile, bend):
    reference = generate_survey_reference(DEFAULT_FORECAST, profile, bend=bend)
    first, second = reference["aircraft"]
    assert second == generate_aircraft_reference(2, DEFAULT_FORECAST, profile, bend=bend)
    assert first == generate_aircraft_reference(1, DEFAULT_FORECAST, profile, bend=bend)
    assert first["position_neu_m"] == second["position_neu_m"]
    assert reference["point_mass_profile"] == profile.record()
    east = np.asarray(first["position_neu_m"])[:, 1]
    if bend:
        assert 30. < east[-1] < 59.
        bank = np.asarray(first["air_reference"])[:, 3]
        assert bank.max() == pytest.approx(np.deg2rad(1.))
        assert bank[-1] == pytest.approx(0., abs=1e-12)
    else:
        np.testing.assert_allclose(east, 0., atol=1e-9, rtol=0.)
    path = tmp_path / "survey.json"
    write_survey_reference(path, reference)
    assert load_survey_reference(path) == reference


def test_validation_rejects_inconsistent_trace_even_with_updated_digest(tmp_path, profile):
    record = generate_survey_reference(DEFAULT_FORECAST, profile)
    record["aircraft"][0]["position_neu_m"][100][1] += 1.
    del record["sha256"]
    content = json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n"
    record["sha256"] = sha256(content.encode()).hexdigest()
    path = tmp_path / "survey.json"
    path.write_text(json.dumps(record), encoding="utf-8")
    with pytest.raises(ValueError, match="positions disagree"):
        load_survey_reference(path)


@pytest.mark.parametrize("forecast, message", [
    (replace(DEFAULT_FORECAST, valid_until_s=29.), "full 30 s"),
    (replace(DEFAULT_FORECAST, velocity_xy_mps=(0., 44.)), "northbound solution"),
    (replace(DEFAULT_FORECAST, velocity_xy_mps=(40., 0.)), "groundspeed"),
])
def test_invalid_forecast_rejected(profile, forecast, message):
    with pytest.raises(ValueError, match=message):
        generate_survey_reference(forecast, profile)


def test_cli_exports_identical_canonical_bytes(tmp_path):
    command = [sys.executable, str(ROOT / "scripts/generate_survey_reference.py"),
               "--wind-forecast", str(ROOT / "examples/scenarios/survey_wind_forecast.json")]
    first, second = tmp_path / "first.json", tmp_path / "second.json"
    for path in (first, second):
        subprocess.run([*command, "--output", str(path)], check=True, cwd=ROOT)
    assert first.read_bytes() == second.read_bytes()
    assert load_survey_reference(first)["wind_forecast"] == DEFAULT_FORECAST.record()
