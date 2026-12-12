import json
from pathlib import Path

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def bench(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import replay_trajectory_controller

    return replay_trajectory_controller


def test_fixed_wind_schedules(bench):
    times = (0., 2.5, 5., 10., 12.5, 15., 30.)
    east = [bench.qualification_wind_ned(t, "steady_east")[1] for t in times]
    head = [bench.qualification_wind_ned(t, "headwind")[0] for t in times]
    gust = [bench.qualification_wind_ned(t, "lateral_gust")[1] for t in times]
    assert east == pytest.approx([0., 1., 2., 2., 2., 2., 2.])
    assert head == pytest.approx([0., -1., -2., -2., -2., -2., -2.])
    assert gust == pytest.approx([0., 0., 0., 0., 2., 0., 0.])


def test_bend_geometry_is_shared_at_nominal_speed_scale(bench):
    paths = [
        bench.transect_trajectory(speed, "gentle_bend", bench.TIMED_TRAJECTORY_CAPABILITY)
        for speed in (44., 20.)
    ]
    fast, slow = (np.asarray(path.position_neu_m) for path in paths)
    time = np.asarray(paths[0].time_s)
    assert paths[0].time_s == paths[1].time_s
    np.testing.assert_allclose(fast / 44., slow / 20., atol=1e-12)
    assert np.all(fast[:, 2] == 0.)
    assert np.all(fast[time <= 8., 1] == 0.)
    assert np.all(fast[time >= 22., 1] == fast[-1, 1])
    assert fast[-1, 1] > 0.
    steps = np.diff(fast[:, :2], axis=0)
    assert np.max(np.degrees(np.arctan2(steps[:, 1], steps[:, 0]))) == pytest.approx(8., abs=1e-3)


@pytest.mark.parametrize("model", ["c172p", "x8"])
@pytest.mark.parametrize("shape", ["straight", "gentle_bend"])
def test_physical_transect_conditions(bench, model, shape):
    pytest.importorskip("jsbsim")
    x8_root = ROOT / bench.DEFAULT_ROOT
    if model == "x8" and not (x8_root / "aircraft/x8/x8.xml").is_file():
        pytest.skip("pinned offline X8 model cache unavailable")

    reports = [bench.run_qualification_trace(model, shape, case, x8_root=x8_root)
               for case in bench.WIND_CASES]
    calm = reports[0]
    for report in reports:
        json.dumps(report, allow_nan=False)
        assert all(report["checks"].values())
        assert report["reference"] == calm["reference"]
        assert report["controller"]["settings"]["wind_compensation"] is False
        samples = report["samples"]
        clock = [row["time_s"] for row in samples]
        assert clock == pytest.approx(np.linspace(0., 30., 1501), abs=1e-8, rel=0.)
        reference = np.asarray([row["reference_position_neu_m"] for row in samples])
        np.testing.assert_allclose(reference, calm["reference"]["position_neu_m"], atol=1e-8)
        actual = np.asarray([row["actual_position_neu_m"] for row in samples])
        assert actual[0, 1] == pytest.approx(5., abs=0.1)
        observed = np.asarray([row["observed_wind_ned_m_s"] for row in samples])
        imposed = np.asarray([row["commanded_wind_ned_m_s"] for row in samples])
        np.testing.assert_allclose(observed, imposed, atol=1e-6, rtol=0.)
        assert imposed[0].tolist() == [0., 0., 0.]
        assert report["envelope"]["checks"]["airspeed_m_s"]["minimum"] == min(
            row["actual_airspeed_m_s"] for row in samples)
        assert report["envelope"]["passed"] == all(
            row["passed"] for row in report["envelope"]["checks"].values())
    assert reports[1]["samples"][-1]["actual_position_neu_m"] != calm["samples"][-1]["actual_position_neu_m"]
