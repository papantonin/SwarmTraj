"""Verify held-command displacement in a single-aircraft constant wind."""

import argparse
from importlib.metadata import version
import json
import math
from pathlib import Path

import numpy as np

from swarm_sim.trajectory2d.native_backend import propagate
from swarm_sim.trajectory2d.planning import Config


DT_S = 0.01
DURATION_S = 3.0
TIME_S = np.arange(round(DURATION_S / DT_S) + 1) * DT_S
CASES = {
    # Each entry gives (forecast, injected) in north/east m/s.
    "calm": ((0., 0.), (0., 0.)),
    "headwind": ((-2., 0.), (-2., 0.)),
    "tailwind": ((2., 0.), (2., 0.)),
    "crosswind": ((0., 2.), (0., 2.)),
    "mismatched_forecast": ((1., -1.), (0., 2.)),
}
NATIVE_LIMITS = {"position_m": 1e-9, "airspeed_m_s": 1e-10, "altitude_m": 1e-9}
JSBSIM_LIMITS = {"position_m": 1.0, "airspeed_m_s": 0.25, "altitude_m": 0.5,
                 "paired_drift_m": 0.25, "wind_readback_m_s": 1e-9}


def summarize(position, airspeed, injected, forecast, nominal_speed):
    """Compare every sample to the closed-form northbound trajectory."""
    airspeed = np.asarray(airspeed)
    if not (np.isfinite(position).all() and np.isfinite(airspeed).all()):
        raise RuntimeError("nonfinite flight measurements")
    truth = TIME_S[:, None] * (np.asarray(injected) + [nominal_speed, 0.])
    prediction = TIME_S[:, None] * (np.asarray(forecast) + [nominal_speed, 0.])
    displacement = position - position[0]
    return {
        "forecast_ne_m_s": forecast, "injected_ne_m_s": injected,
        "observed_displacement_ne_m": displacement[-1, :2].tolist(),
        "analytical_displacement_ne_m": truth[-1].tolist(),
        "forecast_displacement_ne_m": prediction[-1].tolist(),
        "observed_minus_forecast_ne_m": (displacement[-1, :2] - prediction[-1]).tolist(),
        "analytical_minus_forecast_ne_m": (truth[-1] - prediction[-1]).tolist(),
        "peak_errors": {
            "position_m": float(np.max(np.linalg.norm(displacement[:, :2] - truth, axis=1))),
            "airspeed_m_s": float(np.max(np.abs(airspeed - nominal_speed))),
            "altitude_m": float(np.max(np.abs(displacement[:, 2]))),
        },
    }


def passed(cases, limits):
    for row in cases.values():
        row["passed"] = all(row["peak_errors"][key] <= limit for key, limit in limits.items())
    return all(row["passed"] for row in cases.values())


def native_bench():
    config = Config()
    initial = [0., 0., 100., 12., 0., 0., 0.]
    speed = initial[3]
    commands = [config.flight.drag(speed, 1.), 0., 1., 0.]
    cases = {}
    for name, (forecast, injected) in CASES.items():
        states = [initial]
        for _ in TIME_S[1:]:
            states.append(propagate(states[-1], commands, DT_S, config, wind=(*injected, 0.)))
        states = np.asarray(states)
        cases[name] = summarize(states[:, :3], states[:, 3], injected, forecast, speed)
    return {"held_commands": dict(zip(("thrust_per_mass_m_s2", "brake_per_mass_m_s2",
                                       "load_factor", "roll_rate_rad_s"), commands, strict=True)),
            "nominal_airspeed_m_s": speed, "limits": NATIVE_LIMITS,
            "cases": cases, "passed": passed(cases, NATIVE_LIMITS)}


def jsbsim_bench():
    import jsbsim
    from validate_jsbsim_maneuvers import (
        AIRCRAFT, METRES_PER_FOOT, TRIM_NAMES, Maneuver, fingerprint_model,
        initialize, trim, trim_commands,
    )

    root = Path(jsbsim.get_default_root_dir())
    model = fingerprint_model(root, AIRCRAFT)
    request = Maneuver()
    cases = {}
    commands = None
    calm = None
    for name, (forecast, injected) in CASES.items():
        fdm = initialize(jsbsim, root, request, dt=DT_S)
        # Repeat calm trim to initialize the propulsion state in each fresh FDM.
        if not trim(jsbsim, fdm, request)[1]:
            raise RuntimeError("JSBSim calm trim did not converge")
        if commands is None:
            commands = trim_commands(fdm)
        attitude = {ic: fdm[f"attitude/{prop}-deg"]
                    for ic, prop in (("phi", "phi"), ("theta", "theta"), ("psi-true", "psi"))}
        trim_velocity = [fdm[f"velocities/v-{axis}-fps"] for axis in ("north", "east", "down")]
        # Set the airmass through the initial conditions so the aircraft
        # starts with the corresponding ground velocity and no wind step.
        fdm["ic/vw-mag-fps"] = math.hypot(*injected) / METRES_PER_FOOT
        fdm["ic/vw-dir-deg"] = math.degrees(math.atan2(injected[1], injected[0])) % 360.
        for axis, value in attitude.items():
            fdm[f"ic/{axis}-deg"] = value
        for axis, velocity_fps, wind_m_s in zip(("n", "e", "d"), trim_velocity, (*injected, 0.), strict=True):
            fdm[f"ic/v{axis}-fps"] = velocity_fps + wind_m_s / METRES_PER_FOOT
        if not fdm.run_ic():
            raise RuntimeError("JSBSim wind initialization failed")
        for trim_name in TRIM_NAMES.values():
            fdm[f"fcs/{trim_name}-trim-cmd-norm"] = 0.
        for axis, value in commands.items():
            fdm[f"fcs/{axis}-cmd-norm"] = value
        velocity = []
        altitude = []
        airspeed = []
        wind = []
        for step in range(len(TIME_S)):
            if step and not fdm.run():
                raise RuntimeError("JSBSim stopped during the hold")
            velocity.append([fdm[f"velocities/v-{axis}-fps"] * METRES_PER_FOOT
                             for axis in ("north", "east")])
            altitude.append(fdm["position/h-sl-ft"] * METRES_PER_FOOT)
            airspeed.append(fdm["velocities/vtrue-fps"] * METRES_PER_FOOT)
            wind.append([fdm[f"atmosphere/total-wind-{axis}-fps"] * METRES_PER_FOOT
                         for axis in ("north", "east", "down")])
        velocity = np.asarray(velocity)
        wind = np.asarray(wind)
        if not np.isfinite(wind).all():
            raise RuntimeError("nonfinite JSBSim wind read-back")
        ne = np.vstack(([0., 0.], np.cumsum((velocity[:-1] + velocity[1:]) * (DT_S / 2), axis=0)))
        if calm is None:
            calm = ne
        row = summarize(np.column_stack((ne, altitude)), airspeed, injected, forecast, request.airspeed_m_s)
        row["initial_ground_velocity_ne_m_s"] = velocity[0].tolist()
        row["initial_airspeed_m_s"] = airspeed[0]
        row["initial_wind_ned_m_s"] = wind[0].tolist()
        row["peak_errors"]["paired_drift_m"] = float(np.max(np.linalg.norm(
            ne - calm - TIME_S[:, None] * injected, axis=1)))
        row["peak_errors"]["wind_readback_m_s"] = float(np.max(np.linalg.norm(
            wind - [*injected, 0.], axis=1)))
        cases[name] = row
    return {"aircraft": AIRCRAFT, "version": version("jsbsim"), "model_sha256": model,
            "held_commands": commands, "nominal_airspeed_m_s": request.airspeed_m_s,
            "limits": JSBSIM_LIMITS, "cases": cases, "passed": passed(cases, JSBSIM_LIMITS)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="New JSON report path")
    parser.add_argument("--jsbsim", action="store_true", help="Also run the isolated stock C172P check")
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error("output exists; choose a new report path")

    report = {"schema": "swarmtraj-constant-wind-v1", "dt_s": DT_S, "duration_s": DURATION_S,
              "frame": "local north, east, up", "initial_altitude_m": 100.,
              "native": native_bench()}
    if args.jsbsim:
        try:
            report["jsbsim"] = jsbsim_bench()
        except (ImportError, OSError, RuntimeError, ValueError) as error:
            report["jsbsim"] = {"passed": False, "error": str(error)}
    report["passed"] = report["native"]["passed"] and report.get("jsbsim", {"passed": True})["passed"]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(f"Constant wind bench {'passed' if report['passed'] else 'failed'}. Report at {args.output}")
    return 0 if report["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
