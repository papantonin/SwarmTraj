"""Plant evidence for independent X8 flights in a shared survey frame."""

from pathlib import Path

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
X8_ROOT = ROOT / "results/jsbsim-models/x8-swarmtraj-v1"
STRIPS_EAST_M = (0., 120., 240., 360.)


@pytest.mark.parametrize("shape", ("straight", "gentle_bend"))
def test_x8_parallel_strip_starts_and_independent_tracking(monkeypatch, shape):
    pytest.importorskip("jsbsim")
    if not (X8_ROOT / "aircraft/x8/x8.xml").is_file():
        pytest.skip("pinned offline X8 model cache unavailable")
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    from replay_trajectory_controller import run_qualification_trace

    baseline = run_qualification_trace("x8", shape, "steady_east", x8_root=X8_ROOT)
    baseline_errors = None
    digests = set()
    starts = []
    for aircraft_id, east in enumerate(STRIPS_EAST_M, start=1):
        trace = baseline if aircraft_id == 1 else run_qualification_trace(
            "x8", shape, "steady_east", x8_root=X8_ROOT, aircraft_id=aircraft_id, strip_east_m=east,
        )
        assert trace["reference"]["aircraft_id"] == aircraft_id
        digests.add(trace["reference"]["trajectory_sha256"])
        assert all(trace["checks"].values())
        assert trace["envelope"]["passed"]

        reference = np.asarray(trace["reference"]["position_neu_m"])
        reference_local = reference - [0., east, 0.]
        np.testing.assert_allclose(reference_local, baseline["reference"]["position_neu_m"], rtol=0., atol=1e-12)

        samples = trace["samples"]
        ecef = np.asarray([row["earth_fixed_position_xyz_m"] for row in samples])
        actual = np.asarray([row["actual_position_neu_m"] for row in samples])
        velocity = np.asarray([row["actual_ground_velocity_ned_m_s"] for row in samples])
        speed = np.asarray([row["actual_ground_speed_m_s"] for row in samples])
        assert np.isfinite(ecef).all()
        np.testing.assert_array_equal(ecef[:, [2, 1]], actual[:, :2])
        np.testing.assert_allclose(np.linalg.norm(velocity, axis=1), speed, rtol=1e-14)
        assert np.max(speed) < 25.
        starts.append(ecef[0])

        errors = actual - reference
        if baseline_errors is None:
            baseline_errors = errors
        np.testing.assert_allclose(errors, baseline_errors, rtol=0., atol=0.02)

    assert len(digests) == len(STRIPS_EAST_M)
    starts = np.array(starts)
    np.testing.assert_allclose(starts[:, 1], np.array(STRIPS_EAST_M) + 5., rtol=0., atol=0.01)
    np.testing.assert_allclose(np.linalg.norm(np.diff(starts, axis=0), axis=1), 120., rtol=0., atol=0.01)
