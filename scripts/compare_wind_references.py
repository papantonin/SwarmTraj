"""Compare two predicted ground tracks against one held-control trace per model."""

import argparse
from dataclasses import asdict
from importlib.metadata import version
import json
import math
from pathlib import Path

import numpy as np

from swarm_sim.trajectory2d import Config, load_wind_forecast
from swarm_sim.trajectory2d.flight3d import trim_control
from swarm_sim.trajectory2d.native_backend import propagate
from validate_constant_wind import CASES, DT_S, DURATION_S, TIME_S, summarize


INJECTED_NE_M_S = CASES["crosswind"][1]


def _native_trace():
    config = Config()
    initial = [0., 0., 100., 12., 0., 0., 0.]
    control = trim_control(initial, config.flight)
    states = [initial]
    for _ in TIME_S[1:]:
        states.append(propagate(states[-1], control, DT_S, config, wind=(*INJECTED_NE_M_S, 0.)))
    states = np.asarray(states)
    return states[:, :3], states[:, 3], initial[3], {
        "flight_parameters": asdict(config.flight),
        "held_commands": dict(zip(("thrust_per_mass_m_s2", "brake_per_mass_m_s2",
                                   "load_factor", "roll_rate_rad_s"), control, strict=True)),
        "state_columns": ["north_m", "east_m", "altitude_m", "airspeed_m_s",
                          "air_heading_rad", "flight_path_angle_rad", "bank_rad"],
        "states": states.tolist(),
        "rk4_substeps": 2,
    }


def _jsbsim_trace():
    import jsbsim
    from validate_jsbsim_maneuvers import (
        AIRCRAFT, METRES_PER_FOOT, TRIM_NAMES, Maneuver, fingerprint_model,
        initialize, trim, trim_commands,
    )
    from validate_jsbsim_replay import read_wind

    root = Path(jsbsim.get_default_root_dir())
    model = fingerprint_model(root, AIRCRAFT)
    request = Maneuver()
    fdm = initialize(jsbsim, root, request, dt=DT_S)
    if not trim(jsbsim, fdm, request)[1]:
        raise RuntimeError("JSBSim calm trim did not converge")
    commands = trim_commands(fdm)
    attitude = {ic: fdm[f"attitude/{prop}-deg"]
                for ic, prop in (("phi", "phi"), ("theta", "theta"), ("psi-true", "psi"))}
    axes = ("north", "east", "down")
    trim_velocity = [fdm[f"velocities/v-{axis}-fps"] for axis in axes]
    # Initialize the moving airmass before the measured interval, with the
    # same trim attitude and air-relative velocity as in the calm setup.
    fdm["ic/vw-mag-fps"] = math.hypot(*INJECTED_NE_M_S) / METRES_PER_FOOT
    fdm["ic/vw-dir-deg"] = math.degrees(math.atan2(INJECTED_NE_M_S[1], INJECTED_NE_M_S[0])) % 360.
    for axis, value in attitude.items():
        fdm[f"ic/{axis}-deg"] = value
    for axis, velocity, wind in zip(("n", "e", "d"), trim_velocity, (*INJECTED_NE_M_S, 0.), strict=True):
        fdm[f"ic/v{axis}-fps"] = velocity + wind / METRES_PER_FOOT
    if not fdm.run_ic():
        raise RuntimeError("JSBSim wind initialization failed")
    for trim_name in TRIM_NAMES.values():
        fdm[f"fcs/{trim_name}-trim-cmd-norm"] = 0.
    for axis, value in commands.items():
        fdm[f"fcs/{axis}-cmd-norm"] = value

    samples = []
    for step in range(len(TIME_S)):
        if step and not fdm.run():
            raise RuntimeError("JSBSim stopped during the hold")
        samples.append([
            *(fdm[f"velocities/v-{axis}-fps"] * METRES_PER_FOOT for axis in axes),
            fdm["position/h-sl-ft"] * METRES_PER_FOOT,
            fdm["velocities/vtrue-fps"] * METRES_PER_FOOT,
            *read_wind(fdm),
        ])
    samples = np.asarray(samples)
    if not np.isfinite(samples).all():
        raise RuntimeError("nonfinite JSBSim flight measurements")
    ground_ne = samples[:, :2]
    ne = np.vstack(([0., 0.], np.cumsum((ground_ne[:-1] + ground_ne[1:]) * (DT_S / 2), axis=0)))
    return np.column_stack((ne, samples[:, 3])), samples[:, 4], request.airspeed_m_s, {
        "aircraft": AIRCRAFT,
        "version": version("jsbsim"),
        "model_sha256": model,
        "trim_request": asdict(request),
        "trim_attitude": attitude,
        "held_commands": commands,
        "ground_velocity_ned_m_s": samples[:, :3].tolist(),
        "wind_readback_ned_m_s": samples[:, 5:].tolist(),
        "peak_wind_readback_error_m_s": float(np.max(np.linalg.norm(
            samples[:, 5:] - [*INJECTED_NE_M_S, 0.], axis=1))),
    }


def _compare(trace, forecast_ne):
    position, airspeed, nominal_speed, details = trace
    observed = position[:, :2] - position[0, :2]
    nominal_air_ne = np.array([nominal_speed, 0.])
    analytical_truth = TIME_S[:, None] * (nominal_air_ne + INJECTED_NE_M_S)
    references = {}
    for name, wind_ne in (("calm", (0., 0.)), ("forecast", forecast_ne)):
        predicted = TIME_S[:, None] * (nominal_air_ne + wind_ne)
        observation = summarize(position, airspeed, INJECTED_NE_M_S, wind_ne, nominal_speed)
        observed_error = observed - predicted
        references[name] = {
            "assumed_wind_ne_m_s": list(wind_ne),
            "wind_velocity_error_ne_m_s": (np.asarray(INJECTED_NE_M_S) - wind_ne).tolist(),
            "predicted_displacement_ne_m": predicted.tolist(),
            "observed_minus_reference_ne_m": observed_error.tolist(),
            "analytical_truth_minus_reference_ne_m": (analytical_truth - predicted).tolist(),
            "peak_observed_displacement_error_m": float(np.max(np.hypot(*observed_error.T))),
            "final_observed_displacement_error_ne_m": observation["observed_minus_forecast_ne_m"],
            "final_wind_only_displacement_error_ne_m": observation["analytical_minus_forecast_ne_m"],
        }
    return {
        **details,
        "nominal_air_velocity_ne_m_s": nominal_air_ne.tolist(),
        "observed_position_neu_m": position.tolist(),
        "observed_airspeed_m_s": airspeed.tolist(),
        "analytical_truth_displacement_ne_m": analytical_truth.tolist(),
        "peak_trace_minus_analytical_truth": observation["peak_errors"],
        "references": references,
    }


def compare_wind_references(forecast, *, jsbsim=False):
    """Run one injected-wind trace per requested model and score both references."""
    if forecast.valid_until_s < DURATION_S:
        raise ValueError(f"wind forecast validity must cover the full {DURATION_S:g} s segment")
    report = {
        "schema": "swarmtraj-wind-reference-comparison-v1",
        "dt_s": DT_S,
        "duration_s": DURATION_S,
        "time_s": TIME_S.tolist(),
        "frame": "local north, east, up in SI; forecast world X maps to north and Y to east",
        "injected_wind_ne_m_s": list(INJECTED_NE_M_S),
        "wind_forecast": forecast.record(),
        "assumptions": [
            "Both references use the same nominal level northbound air velocity and initial position.",
            "Each model runs once under held commands and uniform horizontal wind present at initialization.",
            "JSBSim north/east displacement is trapezoidally integrated from sampled ground velocity. "
            "JSBSim velocity and wind read-back arrays use north/east/down.",
            "Signed residuals subtract the prediction from truth or observation. The analytical residual "
            "isolates wind-vector error; the observed residual also includes physical and numerical drift.",
            "Forecast uncertainty is archived as metadata. These are open-loop prediction errors.",
        ],
        "native": _compare(_native_trace(), forecast.velocity_xy_mps),
    }
    if jsbsim:
        try:
            report["jsbsim"] = _compare(_jsbsim_trace(), forecast.velocity_xy_mps)
        except (ImportError, OSError, RuntimeError, ValueError) as error:
            report["jsbsim"] = {"error": str(error)}
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wind-forecast", type=Path, required=True, help="Versioned wind forecast JSON")
    parser.add_argument("--output", type=Path, required=True, help="New JSON report path")
    parser.add_argument("--jsbsim", action="store_true", help="Also compare using the stock C172P model")
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error("output exists; choose a new report path")
    try:
        report = compare_wind_references(load_wind_forecast(args.wind_forecast), jsbsim=args.jsbsim)
        serialized = json.dumps(report, indent=2, allow_nan=False)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as stream:
            stream.write(serialized + "\n")
    except (OSError, RuntimeError, ValueError) as error:
        parser.error(str(error))
    print(f"Wind reference comparison report at {args.output}")
    if "error" in report.get("jsbsim", {}):
        print(f"JSBSim comparison failed: {report['jsbsim']['error']}")
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
