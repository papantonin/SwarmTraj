"""Verify the plotting frame and replay reader independently of JSBSim."""

import json
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture
def viewer(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    import view_jsbsim_replay

    return view_jsbsim_replay


def test_body_attitude_in_north_east_up_frame(viewer):
    axes = np.eye(3)
    np.testing.assert_allclose(viewer.body_to_world(axes, [0, 0, 0]), np.diag([1, 1, -1]))
    np.testing.assert_allclose(viewer.body_to_world(axes, [0, 0, 90])[0], [0, 1, 0], atol=1e-12)
    np.testing.assert_allclose(viewer.body_to_world(axes, [90, 0, 0])[1], [0, 0, -1], atol=1e-12)
    np.testing.assert_allclose(viewer.body_to_world(axes, [0, 90, 0])[0], [0, 0, 1], atol=1e-12)


def test_fleet_view_preserves_attitude_and_opens_legacy_tracks(viewer, tmp_path):
    pytest.importorskip("matplotlib")
    path = tmp_path / "replay.json"
    trace = [{"time_s": t, "reference_xyz_m": [t, 0., 120.], "x_m": t, "y_m": 2. * t,
              "altitude_m": 120., "bank_deg": 10.} for t in (0., 1.)]
    attitude_trace = [{**sample, "pitch_deg": 3., "heading_deg": 90.} for sample in trace]
    report = {
        "schema": "swarmtraj-jsbsim-fleet-replay-v1",
        "aircraft_bindings": [{"drone_id": 1, "model": "x8"}],
        "aircraft_replays": [{"drone_id": 0, "trace": trace}, {"drone_id": 1, "trace": attitude_trace}],
    }
    path.write_text(json.dumps(report))

    legacy, x8 = viewer.load_tracks(path)
    assert legacy.attitude_deg is None
    assert x8.model == "x8"
    np.testing.assert_allclose(x8.attitude_deg[0], [10., 3., 90.])
    assert viewer.load_tracks(path, drone_id=1)[0].drone_id == 1
    with pytest.raises(ValueError, match="no matching aircraft"):
        viewer.load_tracks(path, drone_id=2)

    output = tmp_path / "peak.png"
    assert viewer.main([str(path), "--snapshot", str(output)]) == 0
    assert output.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")

    import matplotlib.pyplot as plt
    from matplotlib.backend_bases import MouseEvent

    fig, jump = viewer.create_view([legacy, x8], 4.)
    try:
        view = next(axis for axis in fig.axes if axis.name == "3d")
        overview = view.get_xlim()
        assert overview[0] < 0. < 1. < overview[1]
        jump(None)
        camera = fig._replay_controls[3]
        point = camera.ax.transAxes.transform((0.5, 0.5))
        for expected_width in (60., overview[1] - overview[0]):
            for name in ("button_press_event", "button_release_event"):
                event = MouseEvent(name, fig.canvas, *point, button=1)
                fig.canvas.callbacks.process(name, event)
            left, right = view.get_xlim()
            assert right - left == pytest.approx(expected_width)
    finally:
        plt.close(fig)

    report["aircraft_replays"][1]["trace"][1]["time_s"] = 2.
    path.write_text(json.dumps(report))
    with pytest.raises(ValueError, match="share one clock"):
        viewer.load_tracks(path)
