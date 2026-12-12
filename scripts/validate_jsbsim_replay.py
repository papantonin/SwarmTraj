"""Replay an immutable SwarmTraj trajectory in the stock C172P simulator."""

import argparse
from dataclasses import dataclass, replace
from importlib.metadata import version
from itertools import combinations
import json
import math
from pathlib import Path

import numpy as np

from benchmark_native_execution import load_document
from jsbsim_aircraft_bindings import fingerprint_model, load_bindings, make_aircraft_factory
from jsbsim_wind import air_velocity_ne, estimate_wind_ne, wind_corrected_velocity
from validate_jsbsim_maneuvers import (
    AIRCRAFT, AXES, METRES_PER_FOOT, TRIM_NAMES, Maneuver, initialize, measure, trim, trim_commands,
)
from swarm_sim.trajectory2d import (
    Config, Trajectory, load_aircraft_profile, plan_mission, plan_replicated_mission, separate_loiter_snapshot,
)
from swarm_sim.trajectory2d.dynamics import G, wrap
from swarm_sim.trajectory2d.aircraft_profiles import aircraft_profile_from_dict
from swarm_sim.trajectory2d.obstacles import execution_clearance
from swarm_sim.trajectory2d.perturbations import wind_at
from swarm_sim.trajectory2d.planning import mission_document


PROFILE_PATH = Path(__file__).resolve().parents[1] / "examples/aircraft/c172p_jsbsim_approx.json"
DT_S = 0.02
WIND_RAMP_S = 5.
WIND_FILTER_TIME_S = 1.5
WIND_FILTER_WEIGHT = -math.expm1(-DT_S / WIND_FILTER_TIME_S)
CALM_WIND = (0., 0.)
PASSAGE_TIMING_LIMIT_S = 0.75
EARTH_EQUATORIAL_RADIUS_M = 6378137.
EARTH_EQUATORIAL_MERIDIONAL_RADIUS_M = 6335439.327


def demo_mission(profile, *, fleet=False):
    config = profile.apply(Config(
        target=(280., 1800.), target_altitude=90., target_radius=30., position_error=12.,
        horizon=200., descent_angle_deg=2., approach_routing="tangent", max_extra_loiter=40.,
        planning_strategy="adaptive", initial_candidates=2, attempts=80,
    ))
    snapshots = tuple(replace(snapshot, altitude=110., cruise_altitude=120.)
                      for snapshot in separate_loiter_snapshot(1, radius=600., speed=44., spacing=1600.))
    planner = plan_mission
    if fleet:
        start = snapshots[0]
        x, y, heading, rate = start.state
        snapshots = tuple(
            replace(start, drone_id=index, state=(x + 240. * index, y - 575. * index, heading, rate))
            for index in range(4)
        )
        config = replace(config, initial_candidates=6, max_extra_loiter=55., attempts=120)
        planner = plan_replicated_mission
    result = planner(snapshots, config)
    if not result.validated:
        raise RuntimeError(f"demonstration planning failed: {result.status}")
    return mission_document(result, config, snapshots, aircraft_profile=profile), config, result.plans


def horizontal_position(fdm):
    # The demonstration frame is tangent to the WGS84 ellipsoid at 0°N, 0°E.
    return np.array([fdm["position/ecef-z-ft"], fdm["position/ecef-y-ft"]]) * METRES_PER_FOOT


def observe_aircraft(fdm):
    state = measure(fdm)
    state["x_m"], state["y_m"] = map(float, horizontal_position(fdm))
    state["pitch_deg"] = fdm["attitude/theta-deg"]
    state["heading_deg"] = fdm["attitude/psi-deg"]
    state["vertical_speed_m_s"] = -fdm["velocities/v-down-fps"] * METRES_PER_FOOT
    state["north_speed_m_s"] = fdm["velocities/v-north-fps"] * METRES_PER_FOOT
    state["east_speed_m_s"] = fdm["velocities/v-east-fps"] * METRES_PER_FOOT
    state["ground_speed_m_s"] = math.hypot(
        state["north_speed_m_s"], state["east_speed_m_s"], state["vertical_speed_m_s"],
    )
    if not all(math.isfinite(value) for value in state.values()):
        raise RuntimeError("nonfinite JSBSim replay measurements")
    return state


class AircraftReplay:
    """One simulated airframe. The controller only consumes its own reference."""

    course_lookahead_m = 110.
    altitude_lookahead_m = 80.
    slope_acceleration_fraction = 0.8
    along_track_gain = 0.08
    axial_feedforward = 0.265
    throttle_limit = 1.

    def __init__(self, jsbsim, root, plan, config, *, model=AIRCRAFT, climb_command_fraction=0.76,
                 roll_rate_feedforward=0., wind_compensation=False):
        x, y, altitude, speed, heading, slope, bank = plan.flight_states[0]
        request = Maneuver(math.degrees(slope), math.degrees(bank), speed, altitude)
        self.fdm, self.trim_commands = self.initialize_trim(
            jsbsim, root, request, model, plan.drone_id,
            latitude_deg=math.degrees(x / EARTH_EQUATORIAL_MERIDIONAL_RADIUS_M),
            longitude_deg=math.degrees(y / EARTH_EQUATORIAL_RADIUS_M), heading_deg=math.degrees(heading),
        )
        self.limits = config.limits
        self.flight = config.flight
        self.climb_rate = config.max_climb_rate
        self.climb_command_fraction = climb_command_fraction
        self.descent_rate = config.descent_rate_limit
        self.vertical_acceleration = config.max_vertical_acceleration
        self.slope_setpoint = slope
        self.vertical_speed_setpoint_estimate = speed * math.sin(slope)
        self.bank_setpoint = bank
        self.previous_reference_bank = bank
        self.roll_rate_feedforward = roll_rate_feedforward
        self.speed_integral = 0.
        self.wind_compensation = wind_compensation
        self.wind_ne = (0., 0.)
        self.airspeed_demand = speed
        self.airspeed_setpoint = speed
        self.clipped = dict.fromkeys(AXES, 0)

    def initialize_trim(self, jsbsim, root, request, model, drone_id, **pose):
        fdm = initialize(jsbsim, root, request, dt=DT_S, model=model, **pose)
        _, converged = trim(jsbsim, fdm, request)
        if not converged:
            raise ValueError(f"JSBSim initial trim did not converge for aircraft {drone_id} ({model})")
        commands = trim_commands(fdm)
        for name in TRIM_NAMES.values():
            fdm[f"fcs/{name}-trim-cmd-norm"] = 0.
        return fdm, commands

    def write_command(self, axis, value):
        self.fdm[f"fcs/{axis}-cmd-norm"] = value

    def observe(self):
        state = observe_aircraft(self.fdm)
        state["applied_ground_flight_path_setpoint_deg"] = math.degrees(self.slope_setpoint)
        state["applied_vertical_speed_setpoint_estimate_m_s"] = self.vertical_speed_setpoint_estimate
        if self.wind_compensation:
            state["estimated_wind_ne_m_s"] = self.wind_ne
            state["requested_airspeed_m_s"] = self.airspeed_demand
            state["applied_airspeed_setpoint_m_s"] = self.airspeed_setpoint
        return state

    def advance(self, reference, nominal_axial, state):
        x, y, altitude, speed, heading, slope, bank = reference
        dx, dy = state["x_m"] - x, state["y_m"] - y
        along = dx * math.cos(heading) + dy * math.sin(heading)
        across = -dx * math.sin(heading) + dy * math.cos(heading)
        course = heading - math.atan2(across, self.course_lookahead_m)
        speed_demand = speed - self.along_track_gain * along
        track_error = wrap(course - state["ground_track_rad"])
        if self.wind_compensation:
            air_ne = air_velocity_ne(state)
            self.wind_ne = estimate_wind_ne(self.wind_ne, state, air_ne, WIND_FILTER_WEIGHT)
            desired_air = wind_corrected_velocity(speed_demand, course, slope, self.wind_ne)
            speed_demand = math.hypot(*desired_air)
            if math.hypot(*desired_air[:2]) > 1e-6:
                track_error = wrap(math.atan2(desired_air[1], desired_air[0]) - math.atan2(air_ne[1], air_ne[0]))
        max_bank = math.radians(self.limits.max_bank_deg)
        bank_demand = float(np.clip(bank + 1.3 * track_error, -max_bank, max_bank))
        bank_step = DT_S * math.radians(0.95 * self.limits.max_roll_rate_deg_s)
        self.bank_setpoint = float(np.clip(bank_demand, self.bank_setpoint - bank_step, self.bank_setpoint + bank_step))
        reference_roll_rate = (bank - self.previous_reference_bank) / DT_S
        self.previous_reference_bank = bank
        airspeed = state["airspeed_m_s"]
        max_slope = math.radians(self.flight.max_flight_path_deg)
        max_climb_slope = min(max_slope, math.atan2(self.climb_command_fraction * self.climb_rate, airspeed))
        max_descent_slope = min(max_slope, math.atan2(0.8 * self.descent_rate, airspeed))
        slope_demand = float(np.clip(slope + math.atan2(altitude - state["altitude_m"], self.altitude_lookahead_m),
                                     -max_descent_slope, max_climb_slope))
        slope_step = DT_S * min(math.radians(self.flight.max_flight_path_rate_deg_s),
                                self.slope_acceleration_fraction * self.vertical_acceleration / airspeed)
        self.slope_setpoint = float(np.clip(
            slope_demand, self.slope_setpoint - slope_step, self.slope_setpoint + slope_step))
        self.vertical_speed_setpoint_estimate = state["ground_speed_m_s"] * math.sin(self.slope_setpoint)
        self.airspeed_demand = speed_demand
        self.airspeed_setpoint = float(np.clip(speed_demand, self.limits.min_speed, self.limits.max_speed))
        speed_error = self.airspeed_setpoint - airspeed
        self.speed_integral = float(np.clip(self.speed_integral + speed_error * DT_S, -12., 12.))
        commands = dict(self.trim_commands)
        commands["throttle"] += self.axial_feedforward * nominal_axial + 0.085 * speed_error + 0.008 * self.speed_integral
        commands["elevator"] += (-0.033 * (math.degrees(self.slope_setpoint) - state["flight_path_deg"])
                                 + 0.21 * self.fdm["velocities/q-rad_sec"])
        commands["aileron"] += (0.026 * (math.degrees(self.bank_setpoint) - state["bank_deg"])
                                - 0.10 * self.fdm["velocities/p-rad_sec"]
                                + self.roll_rate_feedforward * reference_roll_rate)
        for axis, value in commands.items():
            bounded = (min(max(value, 0.), self.throttle_limit) if axis == "throttle" else
                       min(max(value, -1.), 1.))
            self.clipped[axis] += int(bounded != value)
            self.write_command(axis, bounded)
        if not self.fdm.run():
            raise RuntimeError("JSBSim stopped before the end of the replay")


def first_sampled_passage(distances, radius):
    inside = np.flatnonzero(distances <= radius)
    return None if not len(inside) else int(inside[0])


@dataclass
class ReplayRun:
    plan: Trajectory
    aircraft: AircraftReplay
    start_time: float
    reference: np.ndarray
    axial: np.ndarray
    observations: list
    observed_wind: list

    def positions(self):
        return np.array([[row[name] for name in ("x_m", "y_m", "altitude_m")] for row in self.observations])


def read_wind(fdm):
    return tuple(fdm[f"atmosphere/total-wind-{axis}-fps"] * METRES_PER_FOOT
                 for axis in ("north", "east", "down"))


def simulate_replays(jsbsim, root, plans, config, wind=CALM_WIND, *,
                     make_aircraft=AircraftReplay, wind_at_time=None):
    step_count = round(config.horizon / DT_S)
    if not math.isclose(step_count * DT_S, config.horizon):
        raise ValueError("mission horizon must be a multiple of the JSBSim replay step")
    times = np.arange(step_count + 1) * DT_S
    fraction = np.clip(times / WIND_RAMP_S, 0., 1.)
    ramp = fraction**2 * (3. - 2. * fraction)
    if wind_at_time is None:
        wind_schedule = np.outer(ramp, (*wind, 0.))
    else:
        wind_schedule = ramp[:, None] * np.array([wind_at_time(time) for time in times])
    runs = []
    for plan in plans:
        local = config.for_drone(plan.drone_id)
        if plan.dt != config.dt or not math.isclose(plan.horizon, config.horizon):
            raise ValueError("saved plan grid differs from the mission configuration")
        if plan.flight_parameters != local.flight or plan.airspeed_limit != local.limits.max_speed:
            raise ValueError("saved plan physics differs from the mission configuration")
        if np.any(plan.flight_controls[:, 1] > 1e-10):
            raise ValueError("JSBSim replay requires a plan without airbrake commands")
        indices = np.minimum((times / plan.dt + 1e-9).astype(int), len(plan.flight_controls) - 1)
        axial = plan.flight_controls[indices, 0] - plan.flight_controls[0, 0]
        aircraft = make_aircraft(jsbsim, root, plan, local)
        runs.append(ReplayRun(plan, aircraft, aircraft.fdm["simulation/sim-time-sec"],
                              plan.sample_flight(times), axial, [aircraft.observe()], [read_wind(aircraft.fdm)]))
    for step in range(step_count):
        north, east, _ = wind_schedule[step + 1] / METRES_PER_FOOT
        for run in runs:
            run.aircraft.fdm["atmosphere/wind-north-fps"] = north
            run.aircraft.fdm["atmosphere/wind-east-fps"] = east
            run.aircraft.advance(run.reference[step], run.axial[step], run.observations[-1])
        for run in runs:
            run.observations.append(run.aircraft.observe())
            run.observed_wind.append(read_wind(run.aircraft.fdm))
    return times, runs, wind_schedule


def evaluate_replay(times, run, config, tracking_limit, wind_schedule, wind_bound):
    plan, observations, reference = run.plan, run.observations, run.reference
    actual = run.positions()
    errors = np.linalg.norm(actual - reference[:, :3], axis=1)
    vertical_errors = np.abs(actual[:, 2] - reference[:, 2])
    speed, bank, load, vertical_speed = (
        np.array([row[name] for row in observations]) for name in
        ("airspeed_m_s", "bank_deg", "lift_over_weight", "vertical_speed_m_s")
    )
    actual_wind = np.array(run.observed_wind)
    wind_error = float(np.max(np.abs(actual_wind - wind_schedule)))
    wind_verified = wind_error <= 1e-9
    wind_diagnostics = {}
    if "estimated_wind_ne_m_s" in observations[0]:
        estimate = np.array([row["estimated_wind_ne_m_s"] for row in observations])
        errors_ne = np.linalg.norm(estimate - actual_wind[:, :2], axis=1)
        requests = np.array([row["requested_airspeed_m_s"] for row in observations])
        wind_diagnostics["wind_estimation"] = {
            "filter_time_constant_s": WIND_FILTER_TIME_S,
            "maximum_horizontal_error_m_s": float(np.max(errors_ne)),
            "p95_horizontal_error_m_s": float(np.quantile(errors_ne, .95)),
            "final_estimate_ne_m_s": estimate[-1].tolist(),
            "requested_airspeed_outside_limits_samples": int(np.count_nonzero(
                (requests < config.limits.min_speed) | (requests > config.limits.max_speed))),
        }
    # Match the planner's air-relative slope. The controller still tracks the ground path.
    slope = np.degrees(np.arcsin(np.clip((vertical_speed + actual_wind[:, 2]) / speed, -1., 1.)))
    roll_rate = np.abs(np.diff(bank)) / DT_S
    slope_rate = np.abs(np.diff(slope)) / DT_S
    vertical_acceleration = np.abs(np.diff(vertical_speed)) / DT_S
    thrust_acceleration = np.array([row["thrust_over_weight"] * G for row in observations])
    maximum_ground_speed = max(row["ground_speed_m_s"] for row in observations)
    target = np.array([*config.target, config.target_altitude])
    sampled = first_sampled_passage(np.linalg.norm(actual - target, axis=1), config.target_radius)
    nominal = first_sampled_passage(np.linalg.norm(reference[:, :3] - target, axis=1), config.target_radius)
    passage_time = None if sampled is None else float(times[sampled])
    contact_angle = None if sampled is None else float(slope[sampled])
    passage_offset = None if sampled is None or nominal is None else float(times[sampled] - times[nominal])
    if plan.approach_angle is None:
        approach_verified = config.approach_spread_deg == 0
    elif sampled is None:
        approach_verified = False
    else:
        offset = actual[sampled, :2] - target[:2]
        bearing_error = wrap(math.atan2(offset[1], offset[0]) - plan.approach_angle)
        row = observations[sampled]
        air_heading = math.atan2(row["east_speed_m_s"] - actual_wind[sampled, 1],
                                 row["north_speed_m_s"] - actual_wind[sampled, 0])
        heading_error = wrap(air_heading - plan.approach_angle - math.pi)
        approach_verified = max(abs(bearing_error), abs(heading_error)) <= math.radians(15.)
    bounds = {
        "simulation_horizon": math.isclose(run.aircraft.fdm["simulation/sim-time-sec"] - run.start_time,
                                           config.horizon, rel_tol=0., abs_tol=1e-7),
        "sampled_tracking": np.max(errors) <= tracking_limit,
        "sampled_airspeed": np.min(speed) >= config.limits.min_speed and np.max(speed) <= config.limits.max_speed,
        "sampled_wind": wind_verified,
        "sampled_ground_speed_bound": wind_verified and maximum_ground_speed <= config.limits.max_speed + wind_bound,
        "sampled_altitude": np.min(actual[:, 2]) >= config.min_altitude and np.max(actual[:, 2]) <= config.max_altitude,
        "sampled_bank": np.max(np.abs(bank)) <= config.limits.max_bank_deg,
        "sampled_bank_rate": np.max(roll_rate) <= config.limits.max_roll_rate_deg_s,
        "sampled_flight_path": np.max(np.abs(slope)) <= config.flight.max_flight_path_deg,
        "sampled_flight_path_rate": np.max(slope_rate) <= config.flight.max_flight_path_rate_deg_s,
        "sampled_stall_margin": np.all(load <= config.flight.load_ceiling(speed)),
        "sampled_load": np.min(load) >= config.flight.min_load_factor and np.max(load) <= config.flight.max_load_factor,
        "sampled_vertical_speed": (np.min(vertical_speed) >= -config.descent_rate_limit
                                   and np.max(vertical_speed) <= config.max_climb_rate),
        "sampled_vertical_acceleration": np.max(vertical_acceleration) <= config.max_vertical_acceleration,
        "sampled_thrust_acceleration": np.max(thrust_acceleration) <= config.flight.max_thrust_acceleration,
        "sampled_passage": passage_time is not None and plan.release_time <= passage_time <= config.latest_nominal_arrival,
        "sampled_passage_timing": passage_offset is not None and abs(passage_offset) <= PASSAGE_TIMING_LIMIT_S,
        "sampled_passage_angle": contact_angle is not None and abs(contact_angle + config.descent_angle_deg) <= 1.,
        "sampled_approach_sector": approach_verified,
    }
    obstacle = execution_clearance(actual[:, None, :], (plan,), config, DT_S, wind_bound,
                                   bounds["sampled_ground_speed_bound"])
    bounds["obstacle_clearance"] = obstacle["obstacle_clearance_verified_in_execution_model"]
    checks = {name: bool(passed) for name, passed in bounds.items()}
    return {
        "execution_validated": all(checks.values()), "checks": checks,
        "tracking_limit_m": tracking_limit, "max_sampled_tracking_error_m": float(np.max(errors)),
        "p95_sampled_tracking_error_m": float(np.quantile(errors, .95)),
        "max_sampled_vertical_tracking_error_m": float(np.max(vertical_errors)),
        "max_error_time_s": float(times[np.argmax(errors)]),
        "minimum_sampled_airspeed_m_s": float(np.min(speed)), "maximum_sampled_airspeed_m_s": float(np.max(speed)),
        "maximum_sampled_ground_speed_m_s": maximum_ground_speed,
        "maximum_sampled_wind_component_error_m_s": wind_error,
        **wind_diagnostics,
        "minimum_sampled_vertical_speed_m_s": float(np.min(vertical_speed)),
        "maximum_sampled_vertical_speed_m_s": float(np.max(vertical_speed)),
        "maximum_sampled_bank_deg": float(np.max(np.abs(bank))),
        "maximum_sampled_bank_rate_deg_s": float(np.max(roll_rate)),
        "maximum_sampled_flight_path_rate_deg_s": float(np.max(slope_rate)),
        "maximum_sampled_vertical_acceleration_m_s2": float(np.max(vertical_acceleration)),
        "maximum_sampled_thrust_acceleration_m_s2": float(np.max(thrust_acceleration)),
        "passage_timing_limit_s": PASSAGE_TIMING_LIMIT_S, "actual_sampled_passage_s": passage_time,
        "nominal_sampled_passage_s": None if nominal is None else float(times[nominal]),
        "sampled_passage_time_error_s": passage_offset, "actual_sampled_passage_slope_deg": contact_angle,
        "clipped_command_samples": run.aircraft.clipped, "obstacles": obstacle,
        "trace": [{"time_s": float(time), "reference_xyz_m": demand[:3].tolist(),
                   "reference_flight_path_deg": math.degrees(demand[5]),
                   "reference_vertical_speed_m_s": float(demand[3] * math.sin(demand[5])),
                   "tracking_error_m": float(error), "air_flight_path_deg": float(air_slope),
                   "observed_wind_ned_m_s": wind.tolist(), **row}
                  for time, demand, error, air_slope, wind, row in
                  zip(times, reference, errors, slope, actual_wind, observations, strict=True)],
    }


def replay(jsbsim, root, plan, config, tracking_limit, wind=CALM_WIND, *, make_aircraft=AircraftReplay,
           wind_at_time=None):
    times, (run,), wind_schedule = simulate_replays(
        jsbsim, root, (plan,), config, wind, make_aircraft=make_aircraft, wind_at_time=wind_at_time)
    return evaluate_replay(times, run, config.for_drone(plan.drone_id), tracking_limit, wind_schedule, math.hypot(*wind))


def pair_separation(times, positions, drone_ids, radii, speed_bounds, required_surface_gap, speed_ok):
    pairs = []
    for i, j in combinations(range(len(drone_ids)), 2):
        sampled_distances = np.linalg.norm(positions[i] - positions[j], axis=1)
        index = int(np.argmin(sampled_distances))
        sampled = float(sampled_distances[index])
        surface_lower = None
        if speed_ok[i] and speed_ok[j]:
            padding = (speed_bounds[i] + speed_bounds[j]) * DT_S / 2.
            surface_lower = sampled - radii[i] - radii[j] - padding
        pairs.append({
            "drone_ids": [drone_ids[i], drone_ids[j]], "minimum_sample_time_s": float(times[index]),
            "minimum_sampled_center_distance_m": sampled,
            "conditional_surface_clearance_lower_bound_m": surface_lower,
            "verified": surface_lower is not None and surface_lower >= required_surface_gap,
        })
    return pairs


def replay_fleet(jsbsim, root, plans, config, tracking_limit, wind=CALM_WIND, *, make_aircraft=AircraftReplay,
                 wind_at_time=None):
    times, runs, wind_schedule = simulate_replays(
        jsbsim, root, plans, config, wind, make_aircraft=make_aircraft, wind_at_time=wind_at_time)
    return evaluate_fleet(times, runs, config, tracking_limit, wind_schedule, math.hypot(*wind))


def evaluate_fleet(times, runs, config, tracking_limit, wind_schedule, wind_bound):
    drone_ids = [run.plan.drone_id for run in runs]
    own_configs = [config.for_drone(identifier) for identifier in drone_ids]
    individual = [
        evaluate_replay(times, run, own, tracking_limit, wind_schedule, wind_bound)
        for run, own in zip(runs, own_configs, strict=True)
    ]
    pairs = pair_separation(
        times, [run.positions() for run in runs], drone_ids, [own.aircraft_radius for own in own_configs],
        [own.limits.max_speed + wind_bound for own in own_configs], config.separation,
        [r["checks"]["sampled_ground_speed_bound"] and r["checks"]["simulation_horizon"] for r in individual],
    )
    checks = {
        "individual_replays": all(result["execution_validated"] for result in individual),
        "pair_separation": all(pair["verified"] for pair in pairs),
    }
    return {
        "execution_validated": all(checks.values()), "checks": checks,
        "drone_ids": drone_ids, "required_surface_clearance_m": config.separation,
        "pairs": pairs,
        "aircraft_replays": [{"drone_id": identifier, **row} for identifier, row in zip(drone_ids, individual)],
    }


def replay_profiles(document, config, ids):
    if config.aircraft_profiles:
        return dict(config.aircraft_profiles)
    record = document.get("aircraft_profile")
    if not record:
        raise ValueError("a saved aircraft profile is required for explicit JSBSim bindings")
    profile = aircraft_profile_from_dict(record["profile"])
    if profile.record() != record:
        raise ValueError("saved common aircraft profile identity differs from its contents")
    profile.require_matches(config)
    return dict.fromkeys(ids, profile)


def wind_compensation_setting(binding):
    enabled = binding.settings.get("wind_compensation", False)
    if type(enabled) is not bool:
        raise ValueError("wind_compensation must be a boolean")
    return enabled


def conventional_adapter(binding, _jsbsim):
    if set(binding.settings) - {"climb_command_fraction", "roll_rate_feedforward", "wind_compensation"}:
        raise ValueError("unsupported conventional adapter settings")
    fraction = binding.settings.get("climb_command_fraction", 0.76)
    if type(fraction) not in (int, float) or not 0. < fraction <= 1.:
        raise ValueError("climb_command_fraction must be in (0, 1]")
    roll_feedforward = binding.settings.get("roll_rate_feedforward", 0.)
    if type(roll_feedforward) not in (int, float) or not math.isfinite(roll_feedforward) or roll_feedforward < 0.:
        raise ValueError("roll_rate_feedforward must be finite and nonnegative")
    wind_compensation = wind_compensation_setting(binding)
    return lambda jsbsim, _stock_root, plan, own: AircraftReplay(
        jsbsim, binding.root, plan, own, model=binding.model, climb_command_fraction=fraction,
        roll_rate_feedforward=roll_feedforward, wind_compensation=wind_compensation)


def rascal_adapter(binding, jsbsim):
    from validate_jsbsim_progression import RascalReplay
    from validate_jsbsim_rascal import CASES, FILES, solve_trim, verify_model

    if binding.model != "rascal110" or binding.settings:
        raise ValueError("rascal_level requires the pinned rascal110 model and empty adapter settings")
    if binding.assets != {name: digest for name, (_, digest) in FILES.items()}:
        raise ValueError("rascal_level bindings must fingerprint the pinned model assets and license")
    verify_model(binding.root, download=False)
    trim, report = solve_trim(jsbsim, binding.root)
    if not report["verified"]:
        raise ValueError("Rascal trim failed the standalone bench")
    return lambda jsbsim, _stock_root, plan, own: RascalReplay(
        jsbsim, binding.root, plan, own, trim, CASES["calm"], False)


def x8_adapter(binding, _jsbsim):
    from validate_jsbsim_x8 import THRUST_LIMIT_N, X8Replay, prepare_model

    if binding.model != "x8" or set(binding.settings) - {"test_thrust_cap_n", "wind_compensation"}:
        raise ValueError("x8_level requires the pinned x8 model and supported adapter settings")
    cap = binding.settings.get("test_thrust_cap_n", THRUST_LIMIT_N)
    if type(cap) not in (int, float) or not 0. < cap <= THRUST_LIMIT_N:
        raise ValueError("test_thrust_cap_n must be positive and no greater than the model's thrust cap")
    if binding.assets != prepare_model(binding.root, fetch=False):
        raise ValueError("x8_level bindings must fingerprint the source and all effective model assets")
    wind_compensation = wind_compensation_setting(binding)
    return lambda jsbsim, _stock_root, plan, own: X8Replay(
        jsbsim, binding.root, plan, own, thrust_cap_n=cap, wind_compensation=wind_compensation)


ADAPTERS = {
    "conventional": conventional_adapter,
    "rascal_level": rascal_adapter,
    "x8_level": x8_adapter,
}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", type=Path, help="Saved mission instead of the built-in C172P demonstration")
    parser.add_argument("--bindings", type=Path, help="Explicit per-aircraft JSBSim model bindings for a saved mission")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--drone-id", type=int, default=0, help="Aircraft ID to replay independently (default 0)")
    mode.add_argument("--fleet", action="store_true", help="Replay all aircraft on a common simulation clock")
    parser.add_argument("--tracking-limit", type=float, help="Optional stricter tracking limit in metres")
    wind_mode = parser.add_mutually_exclusive_group()
    wind_mode.add_argument("--wind-ne", nargs=2, type=float, metavar=("NORTH", "EAST"),
                           help="Constant horizontal wind in m/s, ramped in over 5 s")
    wind_mode.add_argument("--gust-ne", nargs=2, type=float, metavar=("NORTH", "EAST"),
                           help="Peak vector of the deterministic horizontal gust model in m/s")
    parser.add_argument("--output", type=Path, required=True, help="New output directory")
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error("output directory already exists")
    if args.bindings and args.mission is None:
        parser.error("--bindings requires --mission")
    wind = args.gust_ne if args.gust_ne is not None else (args.wind_ne or CALM_WIND)
    wind_bound = math.hypot(*wind)
    if not math.isfinite(wind_bound):
        parser.error("wind components and magnitude must be finite")
    gust = None
    if args.gust_ne is not None:
        heading_deg = math.degrees(math.atan2(wind[1], wind[0]))

        def gust(time):
            return wind_at(time, 0, wind_bound, "gust", heading_deg)
    try:
        import jsbsim
    except ImportError:
        parser.error("Install the optional dependency with .venv/bin/python -m pip install -e '.[jsbsim]'")

    profile = load_aircraft_profile(PROFILE_PATH)
    try:
        document, config, plans = (load_document(args.mission, allow_aircraft_assignments=bool(args.bindings)) if args.mission else
                                   demo_mission(profile, fleet=args.fleet))
        if (document["status"] != "validated" or document["schema"] != "swarm-flight3d-v3"
                or config.target_altitude is None):
            raise ValueError("a validated XYZ mission is required")
        if not args.bindings:
            if document.get("aircraft_profile") != profile.record():
                raise ValueError("the stock C172P experiment profile or explicit --bindings are required")
            profile.require_matches(config)
        if config.reservation_policy != "none":
            raise ValueError("JSBSim replay does not support grid reservations")
        own = [plan for plan in plans if plan.drone_id == args.drone_id]
        ids = [plan.drone_id for plan in plans]
        if len(ids) != len(set(ids)) or sorted(ids) != sorted(s["drone_id"] for s in document["snapshots"]):
            raise ValueError("replay requires one plan for each aircraft in the mission snapshot")
        if args.fleet and len(ids) < 2:
            raise ValueError("fleet replay requires at least two aircraft")
        if not args.fleet and len(own) != 1:
            raise ValueError("exactly one saved plan must match the requested aircraft ID")
        limit = config.position_error if args.tracking_limit is None else args.tracking_limit
        if not 0. < limit <= config.position_error:
            raise ValueError("tracking limit must be positive and at most the mission position error")
        root = Path(jsbsim.get_default_root_dir())
        bindings = None
        factory = AircraftReplay
        if args.bindings:
            bindings = load_bindings(args.bindings, root, replay_profiles(document, config, ids), ADAPTERS)
            factory = make_aircraft_factory({
                identifier: ADAPTERS[binding.adapter](binding, jsbsim) for identifier, binding in bindings.items()
            })
        else:
            model_assets = fingerprint_model(root, AIRCRAFT)
        result = (replay_fleet(jsbsim, root, plans, config, limit, wind, make_aircraft=factory, wind_at_time=gust)
                  if args.fleet else
                  replay(jsbsim, root, own[0], config, limit, wind, make_aircraft=factory, wind_at_time=gust))
    except (ValueError, RuntimeError, OSError, KeyError) as error:
        parser.error(str(error))

    report = {
        "schema": "swarmtraj-jsbsim-fleet-replay-v1" if args.fleet else "swarmtraj-jsbsim-individual-replay-v1",
        "jsbsim_version": version("jsbsim"),
        "mission_sha256": document["sha256"],
        "wind": {"target_ned_m_s": [*wind, 0.], "ramp_duration_s": WIND_RAMP_S,
                 "horizontal_speed_bound_m_s": wind_bound},
        "dt_s": DT_S, "horizon_s": config.horizon, **result,
    }
    if gust is not None:
        report["wind"]["model"] = "gust"
    if not args.fleet:
        report["drone_id"] = args.drone_id
    if bindings is None:
        report.update(aircraft=AIRCRAFT, aircraft_profile_sha256=profile.sha256,
                      model_sha256=model_assets)
    else:
        report["aircraft_bindings"] = [
            bindings[plan.drone_id].record() for plan in (plans if args.fleet else own)
        ]
    args.output.mkdir(parents=True)
    for name, value in (("mission.json", document), ("replay.json", report)):
        (args.output / name).write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")
    failed = ", ".join(name for name, passed in result["checks"].items() if not passed)
    print(f"JSBSim replay {'validated' if not failed else 'failed ' + failed}. Report at {args.output / 'replay.json'}")
    return 0 if result["execution_validated"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
