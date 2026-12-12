"""Compare isolated JSBSim trims and measure single-aircraft transitions."""

import argparse
from dataclasses import asdict, dataclass
from importlib.metadata import version
import json
import math
from pathlib import Path

from jsbsim_aircraft_bindings import fingerprint_model
from swarm_sim.trajectory2d.flight3d import FlightLimits, G, derivative, trim_control


METRES_PER_FOOT = 0.3048
KILOGRAMS_PER_SLUG = 14.5939029372
AIRCRAFT = "c172p"
DT_S = 0.01
HOLD_STEPS = 300
MODEL_FILES = ("aircraft/c172p/c172p.xml", "engine/eng_io320.xml", "engine/prop_75in2f.xml")
HOLD_LIMITS = {"airspeed_m_s": 0.25, "flight_path_deg": 0.3, "bank_deg": 0.5}
TRANSITION_RAMP_S = 5.
TRANSITION_DURATION_S = 15.
TRANSITION_HOLD_S = 2.
TRANSITION_LIMITS = {"airspeed_m_s": 0.5, "flight_path_deg": 0.5, "bank_deg": 1.}
AXES = ("throttle", "elevator", "aileron", "rudder")
TRIM_NAMES = {"elevator": "pitch", "aileron": "roll", "rudder": "yaw"}


@dataclass(frozen=True)
class Maneuver:
    flight_path_deg: float = 0.
    bank_deg: float = 0.
    airspeed_m_s: float = 44.
    altitude_m: float = 100.
    expect_trim: bool = True


CASES = {
    "level": Maneuver(),
    "turn": Maneuver(bank_deg=20.),
    "descent": Maneuver(flight_path_deg=-3.),
    "steep_descent": Maneuver(flight_path_deg=-22., expect_trim=False),
}
TRANSITIONS = {
    "turn_entry": ("level", "turn"),
    "turn_exit": ("turn", "level"),
    "descent_recovery": ("descent", "level"),
}


def measure(fdm):
    weight = fdm["inertia/weight-lbs"]
    values = {
        "airspeed_m_s": fdm["velocities/vtrue-fps"] * METRES_PER_FOOT,
        "altitude_m": fdm["position/h-sl-ft"] * METRES_PER_FOOT,
        "flight_path_deg": fdm["flight-path/gamma-deg"],
        "bank_deg": fdm["attitude/phi-deg"],
        "ground_track_rad": fdm["flight-path/psi-gt-rad"],
        "angle_of_attack_deg": fdm["aero/alpha-deg"],
        "sideslip_deg": fdm["aero/beta-deg"],
        "drag_over_weight": fdm["forces/fwx-aero-lbs"] / weight,
        "lift_over_weight": fdm["forces/fwz-aero-lbs"] / weight,
        "thrust_over_weight": fdm["propulsion/engine/thrust-lbs"] / weight,
        "throttle_norm": fdm["fcs/throttle-cmd-norm"],
        "elevator_deg": fdm["fcs/elevator-pos-deg"],
        "left_aileron_deg": fdm["fcs/left-aileron-pos-deg"],
        "right_aileron_deg": fdm["fcs/right-aileron-pos-deg"],
        "rudder_deg": fdm["fcs/rudder-pos-deg"],
    }
    if not all(math.isfinite(value) for value in values.values()):
        raise RuntimeError("nonfinite JSBSim measurements")
    return values


def reduced_equilibrium(fdm, request):
    # Use the fixture's initial mass and atmosphere for the reduced polar.
    # CD0 is from the XML. The induced term assumes Oswald efficiency 0.8.
    area = fdm["metrics/Sw-sqft"] * METRES_PER_FOOT**2
    span = fdm["metrics/bw-ft"] * METRES_PER_FOOT
    mass = fdm["inertia/mass-slugs"] * KILOGRAMS_PER_SLUG
    density = fdm["atmosphere/rho-slugs_ft3"] * KILOGRAMS_PER_SLUG / METRES_PER_FOOT**3
    induced_factor = 1 / (math.pi * (span**2 / area) * 0.8)
    dynamic_pressure_factor = 0.5 * density * area
    flight = FlightLimits(
        parasitic_drag=dynamic_pressure_factor * 0.027 / mass,
        induced_drag=induced_factor * mass * G**2 / dynamic_pressure_factor,
        max_brake_acceleration=0.,
    )
    speed = request.airspeed_m_s
    state = [0., 0., request.altitude_m, speed, 0.,
             math.radians(request.flight_path_deg), math.radians(request.bank_deg)]
    thrust, brake, load, _ = control = trim_control(state, flight)
    rates = derivative(state, control, flight)
    return {
        "mass_kg": mass, "density_kg_m3": density,
        "cd0": 0.027, "oswald_efficiency_assumed": 0.8, "induced_drag_factor": induced_factor,
        "drag_over_weight": flight.drag(speed, load) / G,
        "lift_over_weight": float(load),
        "signed_axial_force_over_weight": float((thrust - brake) / G),
        "extra_drag_required_over_weight": float(brake / G),
        "vertical_speed_m_s": float(rates[2]), "turn_rate_deg_s": math.degrees(rates[4]),
    }


def initialize(jsbsim, root, request, *, latitude_deg=0., longitude_deg=0., heading_deg=0., dt=DT_S,
               model=AIRCRAFT):
    fdm = jsbsim.FGFDMExec(str(root))
    fdm.set_debug_level(0)
    if not fdm.load_model(model):
        raise RuntimeError(f"JSBSim could not load {model}")
    engine_count = fdm.get_propulsion().get_num_engines()
    if engine_count != 1:
        raise ValueError(f"JSBSim model {model} has {engine_count} engines. This bench requires exactly one engine.")
    fdm.set_dt(dt)
    fdm["ic/lat-geod-deg"] = latitude_deg
    fdm["ic/long-gc-deg"] = longitude_deg
    fdm["ic/psi-true-deg"] = heading_deg
    fdm["ic/h-sl-ft"] = request.altitude_m / METRES_PER_FOOT
    fdm["ic/vt-fps"] = request.airspeed_m_s / METRES_PER_FOOT
    fdm["ic/gamma-deg"] = request.flight_path_deg
    fdm["ic/phi-deg"] = request.bank_deg
    if not fdm.run_ic():
        raise RuntimeError("JSBSim initialization failed")
    return fdm


def trim(jsbsim, fdm, request):
    fdm["propulsion/set-running"] = -1
    mode = jsbsim.TrimMode.TURN if request.bank_deg else jsbsim.TrimMode.FULL
    return mode.name, jsbsim.FGTrim(fdm, mode).do_trim()


def run_case(jsbsim, root, request):
    fdm = initialize(jsbsim, root, request)
    point_mass = reduced_equilibrium(fdm, request)
    mode, converged = trim(jsbsim, fdm, request)
    report = {
        "request": asdict(request), "point_mass": point_mass, "trim_mode": mode,
        "trim_converged": converged,
    }
    if not converged:
        return {**report, "status": "trim_failed", "expectation_met": not request.expect_trim}

    initial = measure(fdm)
    samples = [initial]
    for _ in range(HOLD_STEPS):
        if not fdm.run():
            raise RuntimeError("JSBSim stopped before the end of the hold")
        samples.append(measure(fdm))
    final = samples[-1]
    errors = {name: max(abs(s[name] - getattr(request, name)) for s in samples)
              for name in HOLD_LIMITS}
    held = all(errors[name] <= limit for name, limit in HOLD_LIMITS.items())
    duration = DT_S * HOLD_STEPS
    track_change = math.remainder(final["ground_track_rad"] - initial["ground_track_rad"], 2 * math.pi)
    return {
        **report, "status": "held" if held else "hold_drift", "expectation_met": request.expect_trim and held,
        "initial": initial, "final": final, "maximum_request_errors": errors,
        "mean_vertical_speed_m_s": (final["altitude_m"] - initial["altitude_m"]) / duration,
        "mean_turn_rate_deg_s": math.degrees(track_change) / duration,
        "drag_over_weight_difference": initial["drag_over_weight"] - point_mass["drag_over_weight"],
        "lift_over_weight_difference": initial["lift_over_weight"] - point_mass["lift_over_weight"],
    }


def trim_commands(fdm):
    return {
        axis: fdm[f"fcs/{axis}-cmd-norm"] + (
            fdm[f"fcs/{TRIM_NAMES[axis]}-trim-cmd-norm"] if axis in TRIM_NAMES else 0.)
        for axis in AXES
    }


def run_transition(jsbsim, root, start_name, end_name):
    start, end = CASES[start_name], CASES[end_name]
    fdm = initialize(jsbsim, root, start)
    target = initialize(jsbsim, root, end)
    _, source_trim = trim(jsbsim, fdm, start)
    _, target_trim = trim(jsbsim, target, end)
    report = {"source": start_name, "destination": end_name,
              "source_request": asdict(start), "destination_request": asdict(end),
              "source_trim_converged": source_trim, "target_trim_converged": target_trim}
    if not (source_trim and target_trim):
        return {**report, "status": "trim_failed", "expectation_met": False}

    source_commands, target_commands = trim_commands(fdm), trim_commands(target)
    for name in TRIM_NAMES.values():
        fdm[f"fcs/{name}-trim-cmd-norm"] = 0.

    initial = measure(fdm)
    samples = [initial]
    clipped_samples = dict.fromkeys(AXES, 0)
    reference_altitude_change = 0.
    for step in range(round(TRANSITION_DURATION_S / DT_S)):
        fraction = min(step * DT_S / TRANSITION_RAMP_S, 1.)
        blend = fraction**2 * (3. - 2. * fraction)
        # Trim feedforward plus feedback on the current simulated aircraft.
        commands = {axis: source_commands[axis] + blend * (target_commands[axis] - source_commands[axis])
                    for axis in AXES}
        sample = samples[-1]
        bank = start.bank_deg + blend * (end.bank_deg - start.bank_deg)
        slope = start.flight_path_deg + blend * (end.flight_path_deg - start.flight_path_deg)
        reference_altitude_change += end.airspeed_m_s * math.sin(math.radians(slope)) * DT_S
        commands["aileron"] += 0.02 * (bank - sample["bank_deg"]) - 0.08 * fdm["velocities/p-rad_sec"]
        commands["elevator"] += -0.025 * (slope - sample["flight_path_deg"]) + 0.12 * fdm["velocities/q-rad_sec"]
        commands["throttle"] += 0.08 * (end.airspeed_m_s - sample["airspeed_m_s"])
        for axis, value in commands.items():
            bounded = min(max(value, 0. if axis == "throttle" else -1.), 1.)
            clipped_samples[axis] += int(bounded != value)
            fdm[f"fcs/{axis}-cmd-norm"] = bounded
        if not fdm.run():
            raise RuntimeError("JSBSim stopped during the transition")
        samples.append(measure(fdm))

    # Find the first sample after which the destination stays within tolerance.
    last_outside = max(
        (step for step, sample in enumerate(samples)
         if any(abs(sample[name] - getattr(end, name)) > limit for name, limit in TRANSITION_LIMITS.items())),
        default=-1,
    )
    settled_at = (last_outside + 1) * DT_S if last_outside < len(samples) - 1 else None
    held = settled_at is not None and settled_at <= TRANSITION_DURATION_S - TRANSITION_HOLD_S
    minimum_altitude = min(sample["altitude_m"] for sample in samples)
    return {
        **report, "status": "settled" if held else "did_not_settle", "expectation_met": held,
        "initial": initial, "final": samples[-1], "settled_at_s": settled_at,
        "minimum_altitude_m": minimum_altitude,
        "altitude_loss_m": initial["altitude_m"] - minimum_altitude,
        "reference_altitude_change_m": reference_altitude_change,
        "peak_lift_over_weight": max(sample["lift_over_weight"] for sample in samples),
        "peak_sideslip_deg": max(abs(sample["sideslip_deg"]) for sample in samples),
        "clipped_command_samples": clipped_samples,
        "trace": [{**sample, "time_s": step * DT_S} for step, sample in enumerate(samples)],
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cases", nargs="+", choices=(*CASES, *TRANSITIONS), default=tuple(CASES))
    parser.add_argument("--output", type=Path, required=True, help="New JSON report path")
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error("output exists; choose a new report path")
    try:
        import jsbsim
    except ImportError:
        parser.error("Install the optional bench dependency with .venv/bin/python -m pip install -e '.[jsbsim]'")

    root = Path(jsbsim.get_default_root_dir())
    try:
        model = fingerprint_model(root, AIRCRAFT)
        cases = {name: run_transition(jsbsim, root, *TRANSITIONS[name]) if name in TRANSITIONS
                 else run_case(jsbsim, root, CASES[name]) for name in dict.fromkeys(args.cases)}
    except (ValueError, RuntimeError, OSError) as error:
        parser.error(str(error))
    report = {
        "schema": "swarmtraj-jsbsim-maneuvers-v1", "jsbsim_version": version("jsbsim"),
        "aircraft": AIRCRAFT, "model_sha256": model, "dt_s": DT_S,
        "hold_duration_s": DT_S * HOLD_STEPS, "hold_limits": HOLD_LIMITS, "cases": cases,
        "all_expectations_met": all(row["expectation_met"] for row in cases.values()),
    }
    if any(name in TRANSITIONS for name in cases):
        report["transition_settings"] = {
            "command_ramp_s": TRANSITION_RAMP_S, "duration_s": TRANSITION_DURATION_S,
            "minimum_final_hold_s": TRANSITION_HOLD_S, "settling_limits": TRANSITION_LIMITS,
        }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    for name, row in cases.items():
        print(f"{name}: {row['status']} (expectation met: {row['expectation_met']})")
    print(f"Report written to {args.output}")
    return 0 if report["all_expectations_met"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
