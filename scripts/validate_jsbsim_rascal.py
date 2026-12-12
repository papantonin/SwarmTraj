"""Characterize the public Rascal 110 model in isolated simulation."""

import argparse
from dataclasses import asdict, dataclass
import hashlib
from importlib.metadata import version
import json
import math
from pathlib import Path
from urllib.request import urlopen

import numpy as np
from scipy.optimize import least_squares

from swarm_sim.trajectory2d.dynamics import wrap
from swarm_sim.trajectory2d.perturbations import PositionSensor, position_bias_vectors, wind_at
from validate_jsbsim_maneuvers import AXES, METRES_PER_FOOT, measure
from validate_jsbsim_replay import horizontal_position, read_wind


REVISION = "add3958a81a7e9676f83859b8bf564377ecbbe03"
SOURCE = f"https://raw.githubusercontent.com/ThunderFly-aerospace/FlightGear-Rascal/{REVISION}"
FILES = {
    "aircraft/rascal110/rascal110.xml": (
        "Rascal110-JSBSim.xml", "d325b74cb363e945cc876e3ee4e67957cd4cad410f32183f9814ae57a55baeb6"),
    "engine/18x8.xml": (
        "Engines/18x8.xml", "9c8a1543ab05eea716753fb516272d8f71cc08cb175ee5c523eb8f7d8f5f41f6"),
    "engine/Hacker-A60.xml": (
        "Engines/Hacker-A60.xml", "fcf35c205f942c6a57d58db2217cc5e4bc33895ce2edcfb717d126c4caa5a1b8"),
    "LICENSE": ("LICENSE", "3972dc9744f6499f0f9b2dbf76696f2ae7ad8af9b23dde66d6af86c9dfb36986"),
}
INTEGRATORS = tuple(f"simulation/integrator/{kind}/{axis}"
                    for kind in ("rate", "position") for axis in ("rotational", "translational"))
DT_S = 0.01
AIRSPEED_M_S = 16.
ALTITUDE_M = 120.
TRACK_DURATION_S = 40.
RESIDUAL_LIMIT = 1e-5


@dataclass(frozen=True)
class Conditions:
    wind_m_s: float = 0.
    wind_model: str = "constant"
    position_update_s: float = DT_S
    position_delay_s: float = 0.
    position_bias_m: float = 0.
    position_noise_m: float = 0.


CASES = {
    "calm": Conditions(),
    "crosswind": Conditions(wind_m_s=2.),
    "gust": Conditions(wind_m_s=3., wind_model="gust"),
    "gust_delayed_position": Conditions(3., "gust", 0.1, 0.2, 0.3, 0.15),
}


def verify_model(root, download):
    for local, (upstream, expected) in FILES.items():
        path = root / local
        if path.exists():
            contents = path.read_bytes()
        elif download:
            with urlopen(f"{SOURCE}/{upstream}", timeout=15) as response:
                contents = response.read()
        else:
            raise ValueError(f"Missing {path}. Fetch the pinned input files with --fetch-model.")
        if hashlib.sha256(contents).hexdigest() != expected:
            raise ValueError(f"Rascal model hash mismatch for {local}")
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("xb") as stream:
                stream.write(contents)


def step(fdm):
    if not fdm.run():
        raise RuntimeError("JSBSim stopped during the Rascal experiment")


def set_commands(fdm, commands):
    for axis, value in zip(AXES, commands, strict=True):
        fdm[f"fcs/{axis}-cmd-norm"] = value


def fixed_state(jsbsim, root, controls, *, latitude_deg=0., longitude_deg=0., heading_deg=0.):
    alpha, bank, *commands = controls
    fdm = jsbsim.FGFDMExec(str(root))
    fdm.set_debug_level(0)
    if not fdm.load_model("rascal110"):
        raise ValueError("JSBSim could not load the pinned Rascal 110 model")
    fdm.set_dt(DT_S)
    for key, value in (("h-sl-ft", ALTITUDE_M / METRES_PER_FOOT), ("vt-fps", AIRSPEED_M_S / METRES_PER_FOOT),
                       ("phi-deg", bank), ("alpha-deg", alpha), ("gamma-deg", 0.),
                       ("lat-geod-deg", latitude_deg), ("long-gc-deg", longitude_deg),
                       ("psi-true-deg", heading_deg)):
        fdm[f"ic/{key}"] = value
    if not fdm.run_ic():
        raise ValueError("JSBSim could not initialize the Rascal 110")
    integrators = [fdm[name] for name in INTEGRATORS]
    for name in INTEGRATORS:
        fdm[name] = 0.
    fdm["propulsion/set-running"] = -1
    set_commands(fdm, commands)
    rpm_property = "propulsion/engine/propeller-rpm"
    for _ in range(200):
        step(fdm)
    prior_rpm = fdm[rpm_property]
    for _ in range(20):
        step(fdm)
    rpm = fdm[rpm_property]
    residual = [fdm[f"accelerations/{c}dot-ft_sec2"] * METRES_PER_FOOT for c in "uvw"]
    residual += [fdm[f"accelerations/{c}dot-rad_sec2"] for c in "pqr"]
    for name, setting in zip(INTEGRATORS, integrators, strict=True):
        fdm[name] = setting
    # Preserve the Earth frame established during the propeller warm-up.
    # Replays use elapsed time relative to this moment.
    return fdm, residual, rpm, abs(rpm - prior_rpm)


def solve_trim(jsbsim, root, **initial_pose):
    solution = least_squares(
        lambda values: fixed_state(jsbsim, root, values, **initial_pose)[1],
        [3., 0., 0.3, 0., 0., 0.],
        bounds=([-5., -10., 0.05, -1., -1., -1.], [12., 10., 0.85, 1., 1., 1.]),
        diff_step=1e-3, gtol=1e-9, max_nfev=60,
    )
    fdm, residual, rpm, rpm_change = fixed_state(jsbsim, root, solution.x, **initial_pose)
    passed = (solution.success and max(map(abs, residual)) <= RESIDUAL_LIMIT and rpm > 0. and rpm_change <= 0.1)
    initial = measure(fdm)
    errors = dict.fromkeys(("airspeed_m_s", "flight_path_deg", "bank_deg", "altitude_m"), 0.)
    for _ in range(round(5. / DT_S)):
        step(fdm)
        sample = measure(fdm)
        for key in errors:
            errors[key] = max(errors[key], abs(sample[key] - initial[key]))
    held = (errors["airspeed_m_s"] <= 0.2 and errors["flight_path_deg"] <= 0.3
            and errors["bank_deg"] <= 0.5 and errors["altitude_m"] <= 0.25)
    report = {
        "verified": bool(passed and held), "optimizer_converged": bool(solution.success),
        "linear_acceleration_residual_m_s2": residual[:3],
        "angular_acceleration_residual_rad_s2": residual[3:],
        "propeller_rpm": rpm, "propeller_rpm_change_last_0p2_s": rpm_change,
        "angle_of_attack_deg": initial["angle_of_attack_deg"], "free_hold_duration_s": 5.,
        "free_hold_maximum_changes": errors,
    }
    return solution.x, report


def position(fdm):
    return np.array([*horizontal_position(fdm), fdm["position/h-sl-ft"] * METRES_PER_FOOT])


def characterize(jsbsim, root, trim, conditions):
    fdm, _, _, _ = fixed_state(jsbsim, root, trim)
    origin = position(fdm)
    samples = [origin]
    times = np.arange(round(TRACK_DURATION_S / DT_S) + 1) * DT_S
    bias = position_bias_vectors([0], conditions.position_bias_m, 3)[0]
    sensor = PositionSensor(0, 3, bias, conditions.position_noise_m, seed=23)
    updates = round(conditions.position_update_s / DT_S)
    latency = round(conditions.position_delay_s / DT_S)
    trace = []
    clips = dict.fromkeys(AXES, 0)
    speed_integral = 0.
    measured = samples[0]
    for index, time in enumerate(times):
        own = measure(fdm)
        if index % updates == 0:
            measured = samples[max(0, index - latency)] + sensor.error()
        reference = origin + np.array([AIRSPEED_M_S * time, 0., 0.])
        true_error = samples[-1] - reference
        trace.append({
            "time_s": float(time), "position_error_xyz_m": true_error.tolist(),
            "position_measurement_error_m": float(np.linalg.norm(measured - samples[-1])),
            "airspeed_m_s": own["airspeed_m_s"], "bank_deg": own["bank_deg"],
            "air_flight_path_deg": math.degrees(math.asin(float(np.clip(
                -fdm["velocities/v-down-fps"] * METRES_PER_FOOT / own["airspeed_m_s"], -1., 1.)))),
            "observed_wind_ned_m_s": read_wind(fdm),
        })
        if index == len(times) - 1:
            break

        # Simulated controller inputs are local measurement and reference only.
        along, across, altitude_error = measured - reference
        speed_demand = AIRSPEED_M_S - float(np.clip(0.14 * along, -2., 2.))
        speed_error = speed_demand - own["airspeed_m_s"]
        speed_integral = float(np.clip(speed_integral + speed_error * DT_S, -4., 4.))
        course_error = wrap(-math.atan2(across, 32.) - own["ground_track_rad"])
        bank_demand = float(np.clip(math.degrees(course_error), -20., 20.))
        slope_demand = math.degrees(math.atan2(-altitude_error, 30.))
        throttle, elevator, aileron, rudder = trim[2:]
        throttle += 0.06 * speed_error + 0.045 * speed_integral
        elevator += -0.032 * (slope_demand - own["flight_path_deg"]) + 0.10 * fdm["velocities/q-rad_sec"]
        aileron += 0.028 * (bank_demand - own["bank_deg"]) - 0.12 * fdm["velocities/p-rad_sec"]
        commands = np.array([throttle, elevator, aileron, rudder])
        bounded = np.clip(commands, [0., -1., -1., -1.], 1.)
        for axis, clipped in zip(AXES, commands != bounded, strict=True):
            clips[axis] += int(clipped)
        set_commands(fdm, bounded)

        # Environmental input is applied after the controller reads its sensors.
        next_time = times[index + 1]
        fraction = min(next_time / 5., 1.)
        north, east, _ = wind_at(next_time, 0, conditions.wind_m_s, conditions.wind_model, 90.)
        wind_fraction = fraction**2 * (3. - 2. * fraction)
        fdm["atmosphere/wind-north-fps"] = north * wind_fraction / METRES_PER_FOOT
        fdm["atmosphere/wind-east-fps"] = east * wind_fraction / METRES_PER_FOOT
        step(fdm)
        samples.append(position(fdm))
    xyz_errors = np.array([row["position_error_xyz_m"] for row in trace])
    errors = np.linalg.norm(xyz_errors, axis=1)
    time_errors = xyz_errors[:, 0] / AIRSPEED_M_S
    return {
        "conditions": asdict(conditions), "duration_s": float(times[-1]),
        "maximum_3d_error_m": float(np.max(errors)), "p95_3d_error_m": float(np.quantile(errors, 0.95)),
        "maximum_absolute_along_track_time_equivalent_s": float(np.max(np.abs(time_errors))),
        "minimum_airspeed_m_s": min(row["airspeed_m_s"] for row in trace),
        "maximum_airspeed_m_s": max(row["airspeed_m_s"] for row in trace),
        "maximum_observed_wind_m_s": max(math.hypot(*row["observed_wind_ned_m_s"]) for row in trace),
        "clipped_command_samples": clips, "trace": trace,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-root", type=Path, default=Path("results/jsbsim-models/rascal110"))
    parser.add_argument("--fetch-model", action="store_true", help="Download the hash-pinned public model files")
    parser.add_argument("--cases", nargs="+", choices=tuple(CASES), default=tuple(CASES))
    parser.add_argument("--output", type=Path, required=True, help="New JSON report path")
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error("output already exists; choose a new report path")
    try:
        import jsbsim
    except ImportError:
        parser.error("Install the bench dependencies with .venv/bin/python -m pip install -e '.[trajectory2d,jsbsim]'")
    try:
        verify_model(args.model_root, args.fetch_model)
        trim, evaluation = solve_trim(jsbsim, args.model_root)
        cases = {name: characterize(jsbsim, args.model_root, trim, CASES[name])
                 for name in dict.fromkeys(args.cases)} if evaluation["verified"] else {}
    except (ValueError, RuntimeError, OSError) as error:
        parser.error(str(error))
    report = {
        "schema": "swarmtraj-jsbsim-rascal-characterization-v1", "jsbsim_version": version("jsbsim"),
        "model_revision": REVISION, "model_sha256": {name: checksum for name, (_, checksum) in FILES.items()},
        "initial_conditions": {"true_airspeed_m_s": AIRSPEED_M_S, "altitude_m": ALTITUDE_M},
        "dt_s": DT_S, "position_sensor_seed": 23, "trim": evaluation, "cases": cases,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(f"Rascal trim {'verified' if evaluation['verified'] else 'failed'}. Report at {args.output}")
    return 0 if evaluation["verified"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
