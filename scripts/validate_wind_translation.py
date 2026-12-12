"""Check the constant-wind change of frame on one time-stamped level transect."""

import argparse
import json
from pathlib import Path

import numpy as np

from swarm_sim.trajectory2d.native_backend import propagate
from swarm_sim.trajectory2d.planning import Config
from swarm_sim.trajectory2d.wind_forecast import load_wind_forecast


def validate_translation(forecast, duration_s=30., dt_s=0.01):
    if not (np.isfinite(duration_s) and np.isfinite(dt_s) and 0 < dt_s <= duration_s):
        raise ValueError("invalid simulation duration or timestep")
    if forecast.valid_until_s < duration_s:
        raise ValueError("wind forecast must cover the entire segment")
    steps = round(duration_s / dt_s)
    if not np.isclose(steps * dt_s, duration_s, rtol=0., atol=1e-10):
        raise ValueError("duration must be a whole number of timesteps")
    times = np.arange(steps + 1) * dt_s
    config = Config()
    initial = [0., 0., 100., 12., 0., 0., 0.]
    control = [config.flight.drag(initial[3], 1.), 0., 1., 0.]
    wind = np.array(forecast.velocity_xy_mps)
    ground_reference = np.column_stack((initial[3] * times, np.zeros_like(times)))
    air_reference = ground_reference - times[:, None] * wind
    # Independent forward check with identical air-relative motion in both runs.
    # This verifies the frame translation without requiring a controller.
    position = []
    for disturbance in ((0., 0., 0.), (*wind, 0.)):
        states = [initial]
        for _ in range(steps):
            states.append(propagate(states[-1], control, dt_s, config, wind=disturbance))
        position.append(np.asarray(states)[:, :2])
    residual = position[1] - position[0] - times[:, None] * wind
    peak = float(np.max(np.linalg.norm(residual, axis=1)))
    return {
        "forecast": forecast.record(), "dt_s": dt_s, "duration_s": duration_s,
        "axes": ["north", "east"], "time_s": times.tolist(),
        "ground_reference_m": ground_reference.tolist(), "air_reference_m": air_reference.tolist(),
        "native_windy_minus_calm_m": (position[1] - position[0]).tolist(),
        "peak_translation_residual_m": peak, "tolerance_m": 1e-8, "passed": peak <= 1e-8,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wind-forecast", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    report = validate_translation(load_wind_forecast(args.wind_forecast))
    args.output.parent.mkdir(exist_ok=True, parents=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, allow_nan=False)
    raise SystemExit(0 if report["passed"] else 1)
