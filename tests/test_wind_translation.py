import sys
from pathlib import Path

import numpy as np
import pytest

from swarm_sim.trajectory2d.wind_forecast import WindForecast

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from validate_wind_translation import validate_translation


@pytest.mark.parametrize("wind, expected", [
    ((0., 2.), (0., 60.)), ((-2., 0.), (-60., 0.)), ((0., 0.), (0., 0.)),
])
def test_forward_native_drift_and_inverse_reference(wind, expected):
    forecast = WindForecast(wind, -1., 0., 30., 0., "fixture")
    report = validate_translation(forecast, dt_s=0.1)
    assert report["passed"]
    assert report["native_windy_minus_calm_m"][-1] == pytest.approx(expected, abs=1e-8)
    assert report["ground_reference_m"][-1] == [360., 0.]
    assert report["air_reference_m"][-1] == pytest.approx(np.array([360., 0.]) - expected)


def test_forecast_expiring_during_segment():
    with pytest.raises(ValueError, match="entire segment"):
        validate_translation(WindForecast((0., 2.), -1., 0., 10., 0., "fixture"))
