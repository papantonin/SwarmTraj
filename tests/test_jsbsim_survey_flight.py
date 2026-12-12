"""Verify the observed survey startup and the local cross-track projection."""

import math
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture
def survey(monkeypatch):
    jsbsim = pytest.importorskip("jsbsim")
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    import jsbsim_survey_flight

    return jsbsim, jsbsim_survey_flight


def test_survey_starts_at_assigned_heading_with_complete_native_trace(survey):
    _, flight = survey
    heading, longitude = 35., 120.
    result = flight.run_survey_leg(heading, longitude, (0., 2.))
    trace = result["trace"]
    assert result["sampled_envelope_passed"]
    assert all(result["sampled_envelope_checks"].values())
    assert result["time_s"] == trace["time_s"]
    assert result["time_s"] == pytest.approx(np.arange(3001) * .01, abs=1e-8)
    assert result["earth_fixed_position_xyz_m"] == trace["earth_fixed_position_xyz_m"]
    assert trace["heading_deg"][0] == pytest.approx(heading)
    assert trace["airspeed_m_s"][0] == pytest.approx(44.)
    assert np.asarray(trace["wind_readback_ned_m_s"]) == pytest.approx(
        np.tile([0., 2., 0.], (3001, 1)), abs=1e-9,
    )
    position = np.asarray(result["earth_fixed_position_xyz_m"])
    assert math.degrees(math.atan2(position[0, 1], position[0, 0])) == pytest.approx(longitude)
    displacement = position - position[0]
    lon, course = math.radians(longitude), math.radians(heading)
    east_m = displacement[:, 1] * math.cos(lon) - displacement[:, 0] * math.sin(lon)
    cross = east_m * math.cos(course) - displacement[:, 2] * math.sin(course)
    assert result["cross_track"]["rms_m"] == pytest.approx(np.sqrt(np.mean(cross**2)))
    assert result["signed_cross_track_m"] == pytest.approx(cross, abs=1e-8)


@pytest.mark.parametrize("dt", [.01, .005, .0025])
def test_reference_initialization_removes_stock_ap_startup_transient(survey, dt):
    jsbsim, flight = survey
    directory, profile, _ = flight._survey_fixture(jsbsim)
    root = Path(directory.name)
    limit = profile.performance.max_vertical_acceleration

    def peak(**options):
        trace = flight.run_tracking(jsbsim, root, 0., dt=dt, **options)
        assert trace["time_s"][0] == 0.
        assert len(trace["time_s"]) == round(30. / dt) + 1
        vertical = trace["ground_velocity_ned_m_s"][:, 2]
        acceleration = np.abs(np.diff(vertical)) / np.diff(trace["time_s"])
        return np.max(acceleration), np.argmax(acceleration)

    trim_only, _ = peak(engage_ap=False)
    initialized, _ = peak(initialize_ap_references=True)
    historical, step = peak()
    assert trim_only < .01
    assert initialized < limit
    assert historical > limit
    assert historical == pytest.approx(3.007, abs=.002)
    assert step == 1
