from dataclasses import FrozenInstanceError, asdict, replace
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from swarm_sim.trajectory2d.aircraft_profiles import load_aircraft_profile
from swarm_sim.trajectory2d.survey_reference import (
    DEFAULT_FORECAST,
    generate_survey_reference,
    write_survey_reference,
)
from swarm_sim.trajectory2d.trajectory_controller import (
    LOCAL_NEU_FRAME,
    TIMED_TRAJECTORY_CAPABILITY,
    GeodeticOrigin,
    load_controller_trajectory,
    make_controller_trajectory,
)

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def calm_survey(tmp_path_factory):
    profile = load_aircraft_profile(ROOT / "examples/aircraft/c172p_jsbsim_approx.json")
    forecast = replace(DEFAULT_FORECAST, velocity_xy_mps=(0.0, 0.0))
    record = generate_survey_reference(forecast, profile)
    path = tmp_path_factory.mktemp("civil-survey") / "reference.json"
    write_survey_reference(path, record)
    return path, record


@pytest.mark.parametrize("capability", [None, "heading_only", "untimed_waypoints"])
def test_unsupported_capability_fails_before_opening_archive(tmp_path, capability):
    with pytest.raises(ValueError, match="capability"):
        load_controller_trajectory(tmp_path / "missing.json", 1, capability=capability)


@pytest.mark.parametrize("capability", ["heading_only", "untimed_waypoints"])
def test_bench_cli_refuses_unsupported_capability(tmp_path, capability):
    output = tmp_path / "replay.json"
    result = subprocess.run(
        [
            sys.executable, str(ROOT / "scripts/replay_trajectory_controller.py"),
            "--model", "x8", "--x8-root", str(tmp_path / "missing-model"),
            "--controller-capability", capability, "--lateral-offset-m", "5",
            "--output", str(output),
        ],
        capture_output=True, text=True, cwd=ROOT,
    )
    assert result.returncode != 0
    assert "capability" in result.stderr
    assert not output.exists()


def test_controller_receives_only_selected_immutable_reference(calm_survey):
    path, record = calm_survey
    projections = [
        load_controller_trajectory(path, row["aircraft_id"], capability=TIMED_TRAJECTORY_CAPABILITY)
        for row in record["aircraft"]
    ]
    assert projections[0].origin != projections[1].origin
    assert projections[0].trajectory_sha256 != projections[1].trajectory_sha256
    for projection, row in zip(projections, record["aircraft"], strict=True):
        assert set(asdict(projection)) == {
            "aircraft_id", "frame", "origin", "time_s", "position_neu_m",
            "trajectory_sha256", "source_sha256",
        }
        assert projection.aircraft_id == row["aircraft_id"]
        assert projection.frame == "local_neu_displacement"
        assert asdict(projection.origin) == row["origin"]
        assert projection.time_s == tuple(row["time_s"])
        assert projection.position_neu_m == tuple(map(tuple, row["position_neu_m"]))
        assert projection.source_sha256 == record["sha256"]
        with pytest.raises(FrozenInstanceError):
            projection.aircraft_id = 3
        with pytest.raises(TypeError):
            projection.position_neu_m[0][0] = 12


@pytest.fixture
def bench(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import replay_trajectory_controller

    return replay_trajectory_controller


@pytest.mark.parametrize("capability", ["heading_only", "untimed_waypoints"])
def test_bench_rejects_before_resolving_model_profile(bench, monkeypatch, capability):
    def unexpected_profile(*args):
        pytest.fail("unsupported capability reached model setup")

    monkeypatch.setattr(bench, "load_aircraft_profile", unexpected_profile)
    with pytest.raises(ValueError, match="capability"):
        bench.run_bench("c172p", 5.0, capability=capability)


def test_controller_step_consumes_retimed_positions_on_own_clock(bench):
    class LocalController:
        def __init__(self, jsbsim, root, initial, config):
            self.initial = initial
            self.fdm = {"simulation/sim-time-sec": 10.0}
            self.measurement = {"x_m": 40.0, "y_m": 5.0}

        def observe(self):
            return self.measurement

        def advance(self, reference, nominal_axial, state):
            self.received = reference, state

    profile = load_aircraft_profile(ROOT / "examples/aircraft/c172p_jsbsim_approx.json")
    for segment_time, expected_north, expected_speed in [(1.0, 22.0, 44.0), (0.9, 44 / 1.8, 44 / 0.9)]:
        trajectory = make_controller_trajectory(
            aircraft_id=2,
            frame=LOCAL_NEU_FRAME,
            origin=GeodeticOrigin(0., 0., bench.ALTITUDE_M),
            time_s=(0., segment_time, 2.),
            position_neu_m=((0., 0., 0.), (44., 0., 0.), (88., 0., 0.)),
            capability=TIMED_TRAJECTORY_CAPABILITY,
        )
        replay = bench.TimedTransectReplay(None, None, LocalController, profile, trajectory, 5.)
        assert replay.aircraft.initial.drone_id == 2
        assert replay.aircraft.initial.flight_states[0, 1] == 5.
        replay.aircraft.fdm["simulation/sim-time-sec"] = 10.5
        replay.step()
        reference, state = replay.aircraft.received
        assert state is replay.aircraft.measurement
        assert reference == pytest.approx([expected_north, 0., bench.ALTITUDE_M, expected_speed, 0., 0., 0.])


@pytest.mark.parametrize("model", ["c172p", "x8"])
def test_calm_physical_offset_recovery_from_position_trace(bench, model):
    pytest.importorskip("jsbsim")
    x8_root = ROOT / bench.DEFAULT_ROOT
    if model == "x8" and not (x8_root / "aircraft/x8/x8.xml").is_file():
        pytest.skip("pinned offline X8 model cache unavailable")
    report = bench.run_bench(model, 5., x8_root=x8_root)
    samples = report["samples"]
    time = np.asarray([sample["time_s"] for sample in samples])
    actual = np.asarray([sample["actual_position_neu_m"] for sample in samples])
    reference = np.asarray([sample["reference_position_neu_m"] for sample in samples])
    wind = np.asarray([sample["observed_wind_ned_m_s"] for sample in samples])
    error = actual - reference
    cross = error[:, 1]

    assert time == pytest.approx(np.linspace(0., 30., 1501), abs=1e-8, rel=0.)
    assert np.max(np.linalg.norm(wind, axis=1)) <= 1e-8
    assert cross[0] == pytest.approx(5., abs=0.1)
    assert np.all(reference[:, 1:] == 0.)
    tail_peak = np.max(np.abs(cross[time >= 25. - 1e-8]))
    assert tail_peak <= 1.
    assert report["metrics"]["sustain_maximum_absolute_cross_track_m"] == pytest.approx(tail_peak)
    assert report["metrics"]["final_along_track_error_m"] == pytest.approx(error[-1, 0])
    assert report["passed"]
