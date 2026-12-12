from dataclasses import FrozenInstanceError, fields
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import pytest

from swarm_sim.trajectory2d.aircraft_profiles import load_aircraft_profile
from swarm_sim.trajectory2d.survey_reference import DEFAULT_FORECAST, generate_survey_reference
from swarm_sim.trajectory2d.trajectory_controller import (
    GeodeticOrigin,
    LOCAL_NEU_FRAME,
    TIMED_TRAJECTORY_CAPABILITY,
    TimedTrajectory,
    load_controller_trajectory,
    make_controller_trajectory,
)


def _make(**changes):
    options = {
        "aircraft_id": 1,
        "frame": LOCAL_NEU_FRAME,
        "origin": GeodeticOrigin(0, 0, 100),
        "time_s": [0, 1],
        "position_neu_m": [[0, 0, 0], [44, 0, 0]],
        "capability": TIMED_TRAJECTORY_CAPABILITY,
    }
    return make_controller_trajectory(**(options | changes))


def test_own_payload_is_immutable_and_deterministically_identified():
    positions = np.array([[0., -0., 0.], [44., 0., 0.]])
    trajectory = _make(position_neu_m=positions)
    positions[1, 0] = 55.
    assert trajectory.position_neu_m == ((0., 0., 0.), (44., 0., 0.))
    assert trajectory.time_s == (0., 1.)
    assert trajectory.source_sha256 is None
    assert trajectory.trajectory_sha256 == _make().trajectory_sha256
    assert trajectory.trajectory_sha256 != _make(aircraft_id=2).trajectory_sha256
    assert trajectory.trajectory_sha256 != _make(time_s=[0, 2]).trajectory_sha256
    assert trajectory.trajectory_sha256 != _make(position_neu_m=positions).trajectory_sha256
    assert trajectory.trajectory_sha256 != _make(origin=GeodeticOrigin(1, 0, 100)).trajectory_sha256
    assert {item.name for item in fields(TimedTrajectory)} == {
        "aircraft_id", "frame", "origin", "time_s", "position_neu_m",
        "source_sha256", "trajectory_sha256",
    }
    with pytest.raises(FrozenInstanceError):
        trajectory.time_s = (0., 2.)
    with pytest.raises(FrozenInstanceError):
        trajectory.origin.altitude_m = 0.
    with pytest.raises(TypeError):
        trajectory.position_neu_m[1][0] = 0.


@pytest.mark.parametrize("changes, message", [
    ({"capability": None}, "capability"),
    ({"capability": "heading_altitude"}, "capability"),
    ({"capability": "waypoints"}, "capability"),
    ({"frame": "ned"}, "frame"),
    ({"origin": None}, "GeodeticOrigin"),
    ({"aircraft_id": True}, "aircraft_id"),
    ({"time_s": None}, "sequences"),
    ({"time_s": [1, 2]}, "starting at zero"),
    ({"time_s": [0, 0]}, "increasing"),
    ({"time_s": [0, False]}, "finite"),
    ({"time_s": [0, float("inf")]}, "finite"),
    ({"time_s": {0: 0, 1: 1}}, "sequences"),
    ({"position_neu_m": [[0, 100], [1, 100]]}, "north, east, up"),
    ({"position_neu_m": [[0, 0, 0]]}, "each time"),
    ({"position_neu_m": [[0, 0, 0], [44, float("nan"), 0]]}, "finite"),
])
def test_rejects_invalid_controller_inputs(changes, message):
    with pytest.raises(ValueError, match=message):
        _make(**changes)


def test_survey_v1_projection_preserves_samples_and_provenance(tmp_path):
    profile = load_aircraft_profile(
        Path(__file__).resolve().parents[1] / "examples/aircraft/c172p_jsbsim_approx.json"
    )
    archive = generate_survey_reference(DEFAULT_FORECAST, profile, bend=True)
    path = tmp_path / "survey.json"
    data = json.dumps(archive)
    path.write_text(data, encoding="utf-8")
    with pytest.raises(ValueError, match="capability"):
        load_controller_trajectory(path, 2)
    with pytest.raises(ValueError, match="absent"):
        load_controller_trajectory(path, 3, capability=TIMED_TRAJECTORY_CAPABILITY)
    payload = load_controller_trajectory(path, 2, capability=TIMED_TRAJECTORY_CAPABILITY)
    own = archive["aircraft"][1]
    assert payload.aircraft_id == 2
    assert payload.origin == GeodeticOrigin(**own["origin"])
    assert payload.time_s == tuple(own["time_s"])
    assert payload.position_neu_m == tuple(map(tuple, own["position_neu_m"]))
    assert payload.source_sha256 == archive["sha256"]
    assert payload.trajectory_sha256 == _make(
        aircraft_id=2, origin=payload.origin, time_s=payload.time_s,
        position_neu_m=payload.position_neu_m,
    ).trajectory_sha256
    assert path.read_text(encoding="utf-8") == data
    archive["aircraft"][1].pop("time_s")
    path.write_text(json.dumps(archive), encoding="utf-8")
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        load_controller_trajectory(path, 2, capability=TIMED_TRAJECTORY_CAPABILITY)
    del archive["sha256"]
    canonical = json.dumps(archive, sort_keys=True, separators=(",", ":")) + "\n"
    archive["sha256"] = sha256(canonical.encode("utf-8")).hexdigest()
    path.write_text(json.dumps(archive), encoding="utf-8")
    with pytest.raises(ValueError, match="survey aircraft"):
        load_controller_trajectory(path, 2, capability=TIMED_TRAJECTORY_CAPABILITY)


@pytest.mark.parametrize("legacy", [
    {"heading_deg": [0, 1], "altitude_m": [100, 100]},
    {"origin": [0, 0, 100], "waypoints_neu_m": [[0, 0, 0], [44, 0, 0]]},
])
def test_archive_cannot_infer_timing_or_positions(tmp_path, legacy):
    path = tmp_path / "legacy.json"
    path.write_text(json.dumps(legacy), encoding="utf-8")
    with pytest.raises(ValueError, match="invalid survey reference fields"):
        load_controller_trajectory(path, 1, capability=TIMED_TRAJECTORY_CAPABILITY)
