"""Run one offline JSBSim timed-position survey transect from a lateral offset."""

import argparse
from dataclasses import asdict
from importlib.metadata import version
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.interpolate import CubicSpline

from jsbsim_aircraft_bindings import fingerprint_model
from swarm_sim.trajectory2d import Config, load_aircraft_profile
from swarm_sim.trajectory2d.dynamics import G
from swarm_sim.trajectory2d.trajectory_controller import (
    GeodeticOrigin,
    LOCAL_NEU_FRAME,
    TIMED_TRAJECTORY_CAPABILITY,
    make_controller_trajectory,
)
from validate_jsbsim_replay import AircraftReplay, DT_S, METRES_PER_FOOT, read_wind
from validate_jsbsim_x8 import DEFAULT_ROOT, JSBSIM_THROTTLE_PER_UNIT_COMMAND, X8Replay, prepare_model


DURATION_S = 30.0
ALTITUDE_M = 120.0
RECOVERY_TOLERANCE_M = 1.0
SUSTAIN_S = 5.0
INITIAL_OFFSET_TOLERANCE_M = 0.1
PROFILE_DIR = Path(__file__).resolve().parents[1] / "examples/aircraft"
MODELS = {
    "c172p": (AircraftReplay, "c172p_jsbsim_approx.json", 44.0),
    "x8": (X8Replay, "skywalker_x8_jsbsim_approx.json", 20.0),
}
SHAPES = ("straight", "gentle_bend")
WIND_CASES = ("calm", "steady_east", "headwind", "lateral_gust")
BEND_START_S = 8.
BEND_END_S = 22.
BEND_MAX_HEADING_DEG = 8.
WIND_READBACK_TOLERANCE_M_S = 1e-6


class TimedTransectReplay:
    """Receive own timed positions and run the existing JSBSim test controller."""

    def __init__(self, jsbsim, root, controller, profile, trajectory, lateral_offset_m, *,
                 wind_compensation=False):
        if trajectory.frame != LOCAL_NEU_FRAME or trajectory.origin != GeodeticOrigin(0., 0., ALTITUDE_M):
            raise ValueError("the local transect adapter requires its equatorial bench origin")
        self.times = np.asarray(trajectory.time_s)
        self.positions = np.asarray(trajectory.position_neu_m)
        self.altitude_m = trajectory.origin.altitude_m
        north = self.positions[:, 0]
        if (self.times[0] != 0. or np.any(self.positions[:, 2] != 0.)
                or north[0] != 0. or np.any(np.diff(north) <= 0.)):
            raise ValueError("the local transect adapter requires a level reference advancing from zero north")
        segments = np.diff(self.positions[:, :2], axis=0) / np.diff(self.times)[:, None]
        self.segment_speeds = np.linalg.norm(segments, axis=1)
        self.curve = None
        if np.any(self.positions[:, 1] != self.positions[0, 1]):
            self.curve = CubicSpline(self.times, self.positions[:, :2],
                                     bc_type=((1, segments[0]), (1, segments[-1])))
        self.config = profile.apply(Config())
        if (self.segment_speeds.min() < self.config.limits.min_speed
                or self.segment_speeds.max() > self.config.limits.max_speed):
            raise ValueError("transect reference speed lies outside the illustrative profile")

        # The historical adapter seeds trim from the first plan state. Supply
        # the physical start separately from the immutable reference sampled in step().
        initial = self.reference_at(0.)
        initial[1] += lateral_offset_m
        trim_seed = SimpleNamespace(drone_id=trajectory.aircraft_id, flight_states=initial[None, :])
        options = {"wind_compensation": True} if wind_compensation else {}
        self.aircraft = controller(jsbsim, root, trim_seed, self.config, **options)
        self.start_s = self.aircraft.fdm["simulation/sim-time-sec"]

    def elapsed_s(self):
        return self.aircraft.fdm["simulation/sim-time-sec"] - self.start_s

    def reference_at(self, elapsed_s):
        if self.curve is not None:
            time = np.clip(elapsed_s, self.times[0], self.times[-1])
            north, east = self.curve(time)
            vn, ve = self.curve(time, 1)
            an, ae = self.curve(time, 2)
            speed = math.hypot(vn, ve)
            # Coordinated level-turn geometry from the timed ground path.
            bank = math.atan2(vn * ae - ve * an, G * speed)
            return np.array([north, east, self.altitude_m, speed, math.atan2(ve, vn), 0., bank])
        north = np.interp(elapsed_s, self.times, self.positions[:, 0])
        segment = min(max(np.searchsorted(self.times, elapsed_s, side="right") - 1, 0),
                      self.segment_speeds.size - 1)
        # In calm air on this level northbound line, tangent speed is the
        # nominal airspeed. Zero bank, slope and axial increment describe trim.
        return np.array([north, self.positions[0, 1], self.altitude_m,
                         self.segment_speeds[segment], 0., 0., 0.])

    def step(self, *, record_control=False):
        aircraft = self.aircraft
        time = self.elapsed_s()
        reference = self.reference_at(time)
        state = aircraft.observe()
        if record_control:
            clipped_before = aircraft.clipped["throttle"]
        aircraft.advance(reference, 0., state)
        if record_control:
            north, east, _, speed, heading, _, _ = reference
            along = (state["x_m"] - north) * math.cos(heading) + (state["y_m"] - east) * math.sin(heading)
            # Reconstruct the existing trim-plus-PI request using the controller's
            # updated integral. This transect always passes zero axial feedforward.
            setpoint = aircraft.airspeed_setpoint
            throttle_demand = (aircraft.trim_commands["throttle"]
                               + 0.085 * (setpoint - state["airspeed_m_s"]) + 0.008 * aircraft.speed_integral)
            scale = JSBSIM_THROTTLE_PER_UNIT_COMMAND if isinstance(aircraft, X8Replay) else 1.
            throttle_applied = aircraft.fdm["fcs/throttle-cmd-norm"] / scale
            return {
                "time_s": time,
                "input_airspeed_m_s": state["airspeed_m_s"],
                "input_ground_speed_m_s": state["ground_speed_m_s"],
                "desired_ground_speed_m_s": speed - aircraft.along_track_gain * along,
                "estimated_wind_ne_m_s": aircraft.wind_ne if aircraft.wind_compensation else None,
                "requested_airspeed_m_s": aircraft.airspeed_demand,
                "applied_airspeed_setpoint_m_s": setpoint,
                "throttle_demand_reconstructed": throttle_demand,
                "applied_throttle": throttle_applied,
                "throttle_limit": aircraft.throttle_limit,
                "throttle_clipped": aircraft.clipped["throttle"] > clipped_before,
            }

    def sample(self, *, commanded_wind=None):
        elapsed = self.elapsed_s()
        reference = self.reference_at(elapsed)
        actual = self.aircraft.observe()
        sample = {
            "time_s": elapsed,
            "reference_position_neu_m": [reference[0], reference[1], reference[2] - self.altitude_m],
            "actual_position_neu_m": [actual["x_m"], actual["y_m"], actual["altitude_m"] - self.altitude_m],
            "actual_airspeed_m_s": actual["airspeed_m_s"],
            "actual_bank_deg": actual["bank_deg"],
            "actual_flight_path_deg": actual["flight_path_deg"],
            "observed_wind_ned_m_s": read_wind(self.aircraft.fdm),
            "surface_deflections_deg": {
                surface: actual[surface + "_deg"]
                for surface in ("left_aileron", "right_aileron", "elevator", "rudder")
            },
        }
        if commanded_wind is not None:
            sample.update(
                earth_fixed_position_xyz_m=[
                    self.aircraft.fdm[f"position/ecef-{axis}-ft"] * METRES_PER_FOOT
                    for axis in ("x", "y", "z")
                ],
                actual_ground_velocity_ned_m_s=[
                    actual["north_speed_m_s"], actual["east_speed_m_s"], -actual["vertical_speed_m_s"],
                ],
                actual_ground_speed_m_s=actual["ground_speed_m_s"],
                actual_heading_deg=actual["heading_deg"],
                actual_pitch_deg=actual["pitch_deg"],
                commanded_wind_ned_m_s=tuple(commanded_wind),
                reference_ground_speed_m_s=reference[3],
                reference_heading_rad=reference[4],
                reference_bank_deg=math.degrees(reference[6]),
                actual_vertical_speed_m_s=actual["vertical_speed_m_s"],
                actual_lift_over_weight=actual["lift_over_weight"],
                actual_thrust_over_weight=actual["thrust_over_weight"],
                actual_throttle_norm=actual["throttle_norm"],
            )
        return sample


def transect_trajectory(nominal_speed, shape, capability, *, aircraft_id=1, strip_east_m=0.):
    times = np.arange(round(DURATION_S / DT_S) + 1) * DT_S
    positions = np.column_stack((nominal_speed * times, np.zeros((len(times), 2))))
    if shape == "gentle_bend":
        midpoints = (times[:-1] + times[1:]) / 2.
        phase = np.clip((midpoints - BEND_START_S) / (BEND_END_S - BEND_START_S), 0., 1.)
        heading = math.radians(BEND_MAX_HEADING_DEG) * np.sin(np.pi * phase)**4
        steps = nominal_speed * DT_S * np.column_stack((np.cos(heading), np.sin(heading)))
        positions[1:, :2] = np.cumsum(steps, axis=0)
    positions[:, 1] += strip_east_m
    return make_controller_trajectory(
        aircraft_id=aircraft_id, frame=LOCAL_NEU_FRAME, origin=GeodeticOrigin(0., 0., ALTITUDE_M),
        time_s=times, position_neu_m=positions,
        capability=capability,
    )


def initialize_transect(model, trajectory, lateral_offset_m, x8_root, *, wind_compensation=False):
    import jsbsim

    controller, profile_file, _ = MODELS[model]
    profile = load_aircraft_profile(PROFILE_DIR / profile_file)
    if model == "c172p":
        root = Path(jsbsim.get_default_root_dir())
        assets = fingerprint_model(root, model)
    else:
        root = x8_root
        assets = prepare_model(root, fetch=False)
    replay = TimedTransectReplay(jsbsim, root, controller, profile, trajectory, lateral_offset_m,
                                 wind_compensation=wind_compensation)
    return replay, profile, assets


def reference_record(trajectory):
    return {
        "aircraft_id": trajectory.aircraft_id,
        "frame": trajectory.frame,
        "origin": asdict(trajectory.origin),
        "trajectory_sha256": trajectory.trajectory_sha256,
        "source_sha256": trajectory.source_sha256,
    }


def run_bench(model, lateral_offset_m, *, capability=TIMED_TRAJECTORY_CAPABILITY, x8_root=DEFAULT_ROOT):
    if model not in MODELS or capability != TIMED_TRAJECTORY_CAPABILITY:
        raise ValueError("no simulation controller for the requested model and timed trajectory capability")
    if not math.isfinite(lateral_offset_m):
        raise ValueError("lateral offset must be finite")
    controller, _, nominal_speed = MODELS[model]
    trajectory = transect_trajectory(nominal_speed, "straight", capability)
    replay, profile, assets = initialize_transect(model, trajectory, lateral_offset_m, x8_root)
    times = trajectory.time_s
    samples = [replay.sample()]
    for _ in times[1:]:
        replay.step()
        samples.append(replay.sample())

    actual_positions = np.asarray([sample["actual_position_neu_m"] for sample in samples])
    reference_positions = np.asarray([sample["reference_position_neu_m"] for sample in samples])
    errors = actual_positions - reference_positions
    cross_track = errors[:, 1]
    clock = np.asarray([sample["time_s"] for sample in samples])
    tail = cross_track[clock >= DURATION_S - SUSTAIN_S - 1e-8]
    wind_max = max(math.hypot(*sample["observed_wind_ned_m_s"]) for sample in samples)
    tail_max = float(np.max(np.abs(tail))) if tail.size else None
    checks = {
        "initial_offset_matched": abs(cross_track[0] - lateral_offset_m) <= INITIAL_OFFSET_TOLERANCE_M,
        "complete_sample_clock": bool(np.allclose(clock, times, rtol=0., atol=1e-8)),
        "calm_wind": wind_max <= 1e-8,
        "settled_cross_track": tail_max is not None and tail_max <= RECOVERY_TOLERANCE_M,
    }
    return {
        "schema": "swarmtraj-jsbsim-timed-transect-v1",
        "scenario": "civil_straight_transect",
        "controller": {
            "adapter": controller.__name__,
            "capability": capability,
            "kind": "simulation_test_controller",
            "limitations": "Python test controller operating inside the JSBSim bench with ideal own-state feedback. "
                           "This adapter supports the calm, straight, level bench only. "
                           "The demonstration establishes sampled simulation behavior only and makes no "
                           "claim about stock flight firmware.",
        },
        "reference": reference_record(trajectory),
        "model": model,
        "jsbsim_version": version("jsbsim"),
        "model_assets_sha256": assets,
        "profile": profile.record(),
        "conditions": {
            "duration_s": DURATION_S, "step_s": DT_S, "altitude_m": ALTITUDE_M,
            "nominal_airspeed_m_s": nominal_speed, "requested_lateral_offset_m": lateral_offset_m,
            "initial_offset_tolerance_m": INITIAL_OFFSET_TOLERANCE_M,
            "recovery_tolerance_m": RECOVERY_TOLERANCE_M, "sustain_s": SUSTAIN_S,
        },
        "metrics": {
            "initial_cross_track_m": float(cross_track[0]),
            "final_cross_track_m": float(cross_track[-1]),
            "maximum_absolute_cross_track_m": float(np.max(np.abs(cross_track))),
            "sustain_maximum_absolute_cross_track_m": tail_max,
            "final_along_track_error_m": float(errors[-1, 0]),
            "maximum_absolute_vertical_error_m": float(np.max(np.abs(errors[:, 2]))),
            "maximum_observed_wind_m_s": wind_max,
            "clipped_command_samples": replay.aircraft.clipped,
        },
        "checks": {name: bool(passed) for name, passed in checks.items()},
        "passed": all(checks.values()),
        "samples": samples,
    }


def qualification_wind_ned(time_s, wind_case):
    ramp = (1. - math.cos(math.pi * min(max(time_s / 5., 0.), 1.))) / 2.
    if wind_case == "steady_east":
        return 0., 2. * ramp, 0.
    if wind_case == "headwind":
        return -2. * ramp, 0., 0.
    if wind_case == "lateral_gust" and 10. <= time_s <= 15.:
        return 0., 1. - math.cos(2. * math.pi * (time_s - 10.) / 5.), 0.
    return 0., 0., 0.


def sampled_envelope(samples, config):
    clock = np.array([sample["time_s"] for sample in samples])

    def series(key):
        return np.array([sample[key] for sample in samples])

    speed = series("actual_airspeed_m_s")
    bank = series("actual_bank_deg")
    lift = series("actual_lift_over_weight")
    air_vertical = series("actual_vertical_speed_m_s") + series("observed_wind_ned_m_s")[:, 2]
    air_gamma = np.degrees(np.arcsin(np.clip(air_vertical / speed, -1., 1.)))
    thrust = G * series("actual_thrust_over_weight")
    stall_load_limit = config.flight.load_ceiling(speed)
    dt = np.diff(clock)
    bounds = {
        "airspeed_m_s": (speed, config.limits.min_speed, config.limits.max_speed),
        "bank_deg": (bank, -config.limits.max_bank_deg, config.limits.max_bank_deg),
        "bank_rate_deg_s": (np.diff(bank) / dt, -config.limits.max_roll_rate_deg_s,
                            config.limits.max_roll_rate_deg_s),
        "air_flight_path_deg": (air_gamma, -config.flight.max_flight_path_deg,
                                config.flight.max_flight_path_deg),
        "air_flight_path_rate_deg_s": (np.diff(air_gamma) / dt, -config.flight.max_flight_path_rate_deg_s,
                                       config.flight.max_flight_path_rate_deg_s),
        "air_vertical_speed_m_s": (air_vertical, -config.descent_rate_limit, config.max_climb_rate),
        "air_vertical_acceleration_m_s2": (np.diff(air_vertical) / dt, -config.max_vertical_acceleration,
                                           config.max_vertical_acceleration),
        "thrust_acceleration_m_s2": (thrust, 0., config.flight.max_thrust_acceleration),
        "lift_over_weight": (lift, config.flight.min_load_factor, config.flight.max_load_factor),
        "loaded_stall_margin": (stall_load_limit - lift, 0., None),
    }
    evidence = {}
    for name, (values, lower, upper) in bounds.items():
        minimum, maximum = float(np.min(values)), float(np.max(values))
        violations = values < lower
        if upper is not None:
            violations |= values > upper
        evidence[name] = {
            "minimum": minimum, "maximum": maximum, "lower_limit": lower, "upper_limit": upper,
            "violating_samples": int(np.count_nonzero(violations)),
            "passed": bool(np.all(np.isfinite(values)) and not np.any(violations)),
        }
    return {
        "checks": evidence,
        "passed": all(row["passed"] for row in evidence.values()),
        "method": "Rates use consecutive sample differences. Load and loaded stall use the model's measured "
                  "aerodynamic lift divided by weight as the profile load proxy. Thrust uses measured engine "
                  "thrust divided by weight times standard gravity.",
        "unassessed": ["independent airbrake acceleration", "intersample extrema", "structural load distribution"],
    }


def run_qualification_trace(model, shape, wind_case, *, x8_root=DEFAULT_ROOT, aircraft_id=1, strip_east_m=0.,
                            wind_compensation=False):
    """Return a JSON-ready, single-aircraft physical trace on a fixed timed ground route."""
    if model not in MODELS or shape not in SHAPES or wind_case not in WIND_CASES:
        raise ValueError("unknown model, shape or wind case for the timed qualification")
    if not math.isfinite(strip_east_m):
        raise ValueError("strip east offset must be finite")
    if not isinstance(wind_compensation, bool):
        raise ValueError("wind_compensation must be a boolean")
    controller, _, nominal_speed = MODELS[model]
    trajectory = transect_trajectory(nominal_speed, shape, TIMED_TRAJECTORY_CAPABILITY,
                                     aircraft_id=aircraft_id, strip_east_m=strip_east_m)
    replay, profile, assets = initialize_transect(model, trajectory, 5., x8_root,
                                                wind_compensation=wind_compensation)
    aircraft = replay.aircraft
    samples = [replay.sample(commanded_wind=qualification_wind_ned(0., wind_case))]
    samples[0]["preceding_control"] = None
    for time in trajectory.time_s[1:]:
        requested = qualification_wind_ned(time, wind_case)
        for axis, value in zip(("north", "east", "down"), requested, strict=True):
            aircraft.fdm[f"atmosphere/wind-{axis}-fps"] = value / METRES_PER_FOOT
        control = replay.step(record_control=True)
        samples.append({**replay.sample(commanded_wind=requested), "preceding_control": control})

    clock = np.array([sample["time_s"] for sample in samples])
    observed = np.array([sample["observed_wind_ned_m_s"] for sample in samples])
    commanded = np.array([sample["commanded_wind_ned_m_s"] for sample in samples])
    if not np.all(np.isfinite(observed)):
        raise RuntimeError("nonfinite JSBSim wind read-back")
    wind_error = float(np.max(np.abs(observed - commanded)))
    initial_east = samples[0]["actual_position_neu_m"][1]
    settings = {name: getattr(aircraft, name) for name in (
        "wind_compensation", "course_lookahead_m", "altitude_lookahead_m",
        "slope_acceleration_fraction", "along_track_gain", "axial_feedforward",
        "throttle_limit", "climb_command_fraction", "roll_rate_feedforward",
    )}
    if hasattr(aircraft, "thrust_cap_n"):
        settings["thrust_cap_n"] = aircraft.thrust_cap_n
    return {
        "schema": "swarmtraj-jsbsim-timed-qualification-trace-v1",
        "model": model, "shape": shape, "wind_case": wind_case,
        "jsbsim_version": version("jsbsim"), "model_assets_sha256": assets,
        "controller": {"adapter": controller.__name__, "capability": TIMED_TRAJECTORY_CAPABILITY,
                       "kind": "simulation_test_controller", "settings": settings,
                       "trim_commands": aircraft.trim_commands, "clipped_command_samples": aircraft.clipped},
        "reference": {**reference_record(trajectory), "time_s": trajectory.time_s,
                      "position_neu_m": trajectory.position_neu_m},
        "profile": profile.record(),
        "conditions": {
            "duration_s": DURATION_S, "step_s": DT_S, "altitude_m": ALTITUDE_M,
            "nominal_airspeed_m_s": nominal_speed, "reference_ground_speed_m_s": nominal_speed,
            "requested_lateral_offset_m": 5., "initial_offset_tolerance_m": INITIAL_OFFSET_TOLERANCE_M,
            "strip_east_m": strip_east_m,
            "wind_readback_tolerance_m_s": WIND_READBACK_TOLERANCE_M_S,
            "wind_timing": "Calm trim at t=0. Each subsequent command is applied before the step ending at "
                           "its timestamp, and read back after that step.",
            "wind_schedule": "Steady cases use a 5 s half-cosine ramp from calm. The lateral gust is a single "
                             "raised cosine eastward pulse on [10, 15] s with a 2 m/s peak.",
            "bend_geometry": {"start_s": BEND_START_S, "end_s": BEND_END_S,
                              "maximum_heading_deg_east_of_north": BEND_MAX_HEADING_DEG,
                              "heading_function": "8 deg * sin(pi * phase)^4 with phase clipped to [0, 1]. "
                                                  "Midpoint integrate at the sample step."}
            if shape == "gentle_bend" else None,
        },
        "checks": {
            "initial_offset_matched": abs(initial_east - strip_east_m - 5.) <= INITIAL_OFFSET_TOLERANCE_M,
            "complete_sample_clock": bool(np.allclose(clock, trajectory.time_s, rtol=0., atol=1e-8)),
            "wind_readback_verified": wind_error <= WIND_READBACK_TOLERANCE_M_S,
        },
        "maximum_wind_readback_component_error_m_s": wind_error,
        "envelope": sampled_envelope(samples, replay.config),
        "samples": samples,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", choices=MODELS, required=True)
    parser.add_argument("--lateral-offset-m", type=float, default=5.,
                        help="signed eastward displacement of the simulated initial pose")
    parser.add_argument("--controller-capability", choices=(TIMED_TRAJECTORY_CAPABILITY,),
                        default=TIMED_TRAJECTORY_CAPABILITY)
    parser.add_argument("--x8-root", type=Path, default=DEFAULT_ROOT, help="local pinned X8 model cache")
    parser.add_argument("--output", type=Path, required=True, help="new JSON evidence file")
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error(f"output already exists: {args.output}")
    try:
        report = run_bench(args.model, args.lateral_offset_m, capability=args.controller_capability,
                           x8_root=args.x8_root)
        encoded = json.dumps(report, allow_nan=False, separators=(",", ":"))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as stream:
            stream.write(encoded + "\n")
    except ModuleNotFoundError as exc:
        if exc.name != "jsbsim":
            raise
        parser.error("install the optional project dependency with .venv/bin/python -m pip install -e '.[jsbsim]'")
    except (OSError, ValueError, RuntimeError) as exc:
        parser.error(str(exc))
    print(f"{args.model} {'passed' if report['passed'] else 'failed'}: {args.output}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
