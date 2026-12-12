"""Run the individual, mixed-fleet and simulated readiness qualification fixtures."""

import argparse
from dataclasses import asdict, replace
import hashlib
from importlib.metadata import version
from itertools import combinations, product
import json
import math
from pathlib import Path
import platform
from time import perf_counter

import numpy as np

from swarm_sim.trajectory2d import (
    Config, Snapshot, load_aircraft_profile, plan_mission, plan_replicated_mission, separate_loiter_snapshot,
)
from swarm_sim.trajectory2d.dynamics import propagate, wrap
from swarm_sim.trajectory2d.perturbations import PositionSensor, position_bias_vectors, wind_at
from swarm_sim.trajectory2d.planning import mission_document
from swarm_sim.trajectory2d.preparation import Preparation, readiness
from jsbsim_aircraft_bindings import AircraftBinding, make_aircraft_factory
from validate_jsbsim_maneuvers import AIRCRAFT, AXES, MODEL_FILES
from validate_jsbsim_rascal import (
    AIRSPEED_M_S, ALTITUDE_M, CASES, FILES, REVISION, fixed_state, set_commands, solve_trim, step, verify_model,
)
from validate_jsbsim_replay import (
    AircraftReplay, DT_S, EARTH_EQUATORIAL_MERIDIONAL_RADIUS_M, EARTH_EQUATORIAL_RADIUS_M, PROFILE_PATH, WIND_RAMP_S,
    evaluate_fleet, evaluate_replay, observe_aircraft, simulate_replays,
)


RASCAL_PROFILE = PROFILE_PATH.with_name("rascal110_fuelled_approx.json")
WEAK_GUST = replace(CASES["gust"], wind_m_s=0.5)
WEAK_GUST_DELAYED = replace(CASES["gust_delayed_position"], wind_m_s=0.5)
INDIVIDUAL_SCHEMA = "swarmtraj-jsbsim-individual-replay-v1"
FLEET_SCHEMA = "swarmtraj-jsbsim-fleet-replay-v1"


def fixtures(rascal, c172, fleet_size, seed=7):
    shared = dict(seed=seed, approach_routing="tangent", planning_strategy="adaptive",
                  initial_candidates=6, attempts=120, max_extra_loiter=40.)
    if fleet_size == 1:
        snapshots = (Snapshot(0, (0., 0., 0.1, 0.), 16., 120., 125.),)
        config = rascal.apply(Config(**shared, target=(850., 130.), target_altitude=100.,
                                     target_radius=25., position_error=10., horizon=160., descent_angle_deg=3.))
        return snapshots, config
    c172_start, = separate_loiter_snapshot(1, radius=600., speed=44., spacing=1600.)
    snapshots = (
        Snapshot(0, (-170., 400., 1.2, 0.), 16., 120., 120.),
        replace(c172_start, drone_id=1, altitude=110., cruise_altitude=120.),
        Snapshot(2, (-470., 200., 1.2, 0.), 16., 120., 120.),
        replace(c172_start, drone_id=3, state=(840., -575., *c172_start.state[2:]),
                altitude=110., cruise_altitude=120.),
    )[:fleet_size]
    profiles = tuple(zip((snapshot.drone_id for snapshot in snapshots), (rascal, c172, rascal, c172)[:fleet_size]))
    return snapshots, Config(**shared, target=(280., 1800.), target_altitude=90., target_radius=30.,
                             position_error=12., horizon=200., descent_angle_deg=2., aircraft_profiles=profiles)


class RascalReplay:
    """Local simulated follower for a Rascal starting at the verified level trim."""

    def __init__(self, jsbsim, root, plan, config, trim, conditions, compensate_position_age):
        x, y, altitude, speed, heading, slope, bank = plan.flight_states[0]
        if not np.allclose([altitude, speed, slope, bank], [ALTITUDE_M, AIRSPEED_M_S, 0., 0.]):
            raise ValueError("Rascal replay requires the verified level initial trim")
        pose = {"latitude_deg": math.degrees(x / EARTH_EQUATORIAL_MERIDIONAL_RADIUS_M),
                "longitude_deg": math.degrees(y / EARTH_EQUATORIAL_RADIUS_M),
                "heading_deg": math.degrees(heading)}
        self.fdm, residual, rpm, drift = fixed_state(jsbsim, root, trim, **pose)
        # With propagation held, the Earth frame still rotates during warm-up.
        # Precompensate the starting longitude, then verify the released state.
        longitude_error = wrap(math.radians(pose["longitude_deg"] - self.fdm["position/long-gc-deg"]))
        pose["longitude_deg"] += math.degrees(longitude_error)
        self.fdm, residual, rpm, drift = fixed_state(jsbsim, root, trim, **pose)
        if max(map(abs, residual)) > 1e-5:
            trim, trimmed = solve_trim(jsbsim, root, **pose)
            if not trimmed["verified"]:
                raise ValueError("Rascal local trim failed the free-flight hold")
            self.fdm, residual, rpm, drift = fixed_state(jsbsim, root, trim, **pose)
        if max(map(abs, residual)) > 1e-5 or rpm <= 0. or drift > 0.1:
            raise ValueError("Rascal trim residual at the initial position exceeds the bench tolerance")
        measured = observe_aircraft(self.fdm)
        if math.hypot(measured["x_m"] - x, measured["y_m"] - y) > 0.1:
            raise ValueError("Rascal initial position differs from the frozen mission snapshot")
        self.fdm.set_dt(DT_S)
        self.trim_commands = trim[2:]
        self.config = config
        self.clipped = dict.fromkeys(AXES, 0)
        self.speed_integral = 0.
        self.bank_demand = 0.
        self.slope_demand = 0.
        self.history = []
        self.compensate_position_age = compensate_position_age
        self.odometry = []
        self.last_velocity = None
        self.measurement_index = 0
        self.measured = None
        self.sensor_period = max(1, round(conditions.position_update_s / DT_S))
        self.sensor_delay = round(conditions.position_delay_s / DT_S)
        bias = position_bias_vectors([plan.drone_id], conditions.position_bias_m, 3)[0]
        self.sensor = PositionSensor(plan.drone_id, 3, bias, conditions.position_noise_m, seed=23)

    def observe(self):
        return observe_aircraft(self.fdm)

    def advance(self, reference, nominal_axial, state):
        # The simulator samples only this aircraft and applies its own sensor model.
        position = np.array([state["x_m"], state["y_m"], state["altitude_m"]])
        index = len(self.history)
        self.history.append(position)
        if self.compensate_position_age:
            velocity = np.array([state[name] for name in ("north_speed_m_s", "east_speed_m_s", "vertical_speed_m_s")])
            offset = (self.odometry[-1] + (velocity + self.last_velocity) * (DT_S / 2.)
                      if index else np.zeros(3))
            self.odometry.append(offset)
            self.last_velocity = velocity
        if index % self.sensor_period == 0:
            self.measurement_index = max(0, index - self.sensor_delay)
            self.measured = self.history[self.measurement_index] + self.sensor.error()
        # Extrapolate only from the aircraft's own simulated velocity sensor.
        estimate = self.measured
        if self.compensate_position_age:
            estimate = estimate + (self.odometry[-1] - self.odometry[self.measurement_index])
        self.control(reference, nominal_axial, estimate,
                     {name: state[name] for name in ("ground_track_rad", "airspeed_m_s", "flight_path_deg", "bank_deg")})

    def control(self, reference, nominal_axial, measured, own):
        flight, limits = self.config.flight, self.config.limits
        x, y, altitude, speed, heading, slope, bank = reference
        dx, dy, height_error = measured - (x, y, altitude)
        along = dx * math.cos(heading) + dy * math.sin(heading)
        across = -dx * math.sin(heading) + dy * math.cos(heading)
        course_error = wrap(heading - math.atan2(across, 32.) - own["ground_track_rad"])
        bank_limit = math.radians(0.9 * limits.max_bank_deg)
        desired_bank = float(np.clip(bank + course_error, -bank_limit, bank_limit))
        bank_step = DT_S * math.radians(0.85 * limits.max_roll_rate_deg_s)
        bank_change = float(np.clip(desired_bank - self.bank_demand, -bank_step, bank_step))
        self.bank_demand += bank_change
        airspeed = own["airspeed_m_s"]
        desired_slope = float(np.clip(
            slope + math.atan2(-height_error, 30.),
            -math.atan2(0.75 * self.config.descent_rate_limit, airspeed),
            math.atan2(0.5 * self.config.max_climb_rate, airspeed),
        ))
        slope_step = DT_S * min(math.radians(flight.max_flight_path_rate_deg_s),
                                0.55 * self.config.max_vertical_acceleration / airspeed)
        self.slope_demand += float(np.clip(desired_slope - self.slope_demand, -slope_step, slope_step))
        speed_demand = speed - float(np.clip(0.14 * along, -2., 2.))
        speed_error = speed_demand - airspeed
        self.speed_integral = float(np.clip(self.speed_integral + speed_error * DT_S, -4., 4.))
        throttle, elevator, aileron, rudder = self.trim_commands
        throttle += 0.025 * nominal_axial + 0.06 * speed_error + 0.045 * self.speed_integral
        elevator += (-0.028 * (math.degrees(self.slope_demand) - own["flight_path_deg"])
                     + 0.25 * self.fdm["velocities/q-rad_sec"])
        aileron += (0.07 * (math.degrees(self.bank_demand) - own["bank_deg"])
                    + 0.25 * (bank_change / DT_S - self.fdm["velocities/p-rad_sec"]))
        commands = np.array([throttle, elevator, aileron, rudder])
        bounded = np.clip(commands, [0., -1., -1., -1.], [0.46, 1., 1., 1.])
        for axis, clipped in zip(AXES, commands != bounded, strict=True):
            self.clipped[axis] += int(clipped)
        set_commands(self.fdm, bounded)
        step(self.fdm)


def save(path, record):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(record, stream, indent=2, allow_nan=False)
        stream.write("\n")


def historical_view_report(report, mission):
    """Supply the viewer's dispatch fields using the matching archived mission."""
    digest = mission["sha256"]
    canonical = {key: value for key, value in mission.items() if key != "sha256"}
    expected = hashlib.sha256(json.dumps(canonical, sort_keys=True, allow_nan=False).encode()).hexdigest()
    if report["mission_sha256"] != digest or digest != expected:
        raise ValueError("historical replay requires its matching, intact mission archive")
    if "schema" in report or "conditions" not in report:
        raise ValueError("expected an unversioned progression replay")
    ids = {plan["drone_id"] for plan in mission["plans"]}
    if "aircraft_replays" in report:
        row_ids = [row["drone_id"] for row in report["aircraft_replays"]]
        if len(row_ids) < 2 or set(row_ids) != ids or len(row_ids) != len(ids):
            raise ValueError("historical fleet replay IDs differ from the mission plans")
        return {**report, "schema": FLEET_SCHEMA}
    if len(ids) != 1 or "trace" not in report:
        raise ValueError("historical individual replay requires exactly one mission plan")
    identifier, = ids
    if report.get("drone_id", identifier) != identifier:
        raise ValueError("historical individual replay ID differs from the mission plan")
    return {**report, "schema": INDIVIDUAL_SCHEMA, "drone_id": identifier}


def run_replay(jsbsim, stock_root, rascal_root, trim, rascal_profile, config, plans, conditions, *,
               compensate_position_age=False, wind_heading_deg=90.):
    def rascal_factory(jsbsim, _root, plan, own):
        rascal_profile.require_matches(own)
        return RascalReplay(jsbsim, rascal_root, plan, own, trim, conditions, compensate_position_age)

    def wind_at_time(time):
        return wind_at(time, 0, conditions.wind_m_s, conditions.wind_model, wind_heading_deg)

    # These IDs belong to the fixed campaign fixtures. The driver routes by ID.
    make_aircraft = make_aircraft_factory({0: rascal_factory, 1: AircraftReplay,
                                         2: rascal_factory, 3: AircraftReplay})
    started = perf_counter()
    times, runs, winds = simulate_replays(jsbsim, stock_root, plans, config,
                                        make_aircraft=make_aircraft, wind_at_time=wind_at_time)
    if len(plans) == 1:
        own = config.for_drone(plans[0].drone_id)
        result = evaluate_replay(times, runs[0], own, config.position_error, winds, conditions.wind_m_s)
        identity = {"schema": INDIVIDUAL_SCHEMA, "drone_id": plans[0].drone_id}
    else:
        result = evaluate_fleet(times, runs, config, config.position_error, winds, conditions.wind_m_s)
        identity = {"schema": FLEET_SCHEMA}
    rascal_assets = {name: digest for name, (_, digest) in FILES.items()}
    bindings = []
    for plan in plans:
        identifier = plan.drone_id
        if identifier in (0, 2):
            binding = AircraftBinding(identifier, rascal_profile.sha256, "rascal_level", "rascal110",
                                      rascal_root, rascal_assets, {})
        else:
            profile = config.profile_for(identifier) or load_aircraft_profile(PROFILE_PATH)
            assets = {name: hashlib.sha256((stock_root / name).read_bytes()).hexdigest() for name in MODEL_FILES}
            binding = AircraftBinding(identifier, profile.sha256, "conventional", AIRCRAFT, stock_root, assets, {})
        bindings.append(binding.record())
    angle = math.radians(wind_heading_deg)
    wind = {"target_ned_m_s": [conditions.wind_m_s * math.cos(angle), conditions.wind_m_s * math.sin(angle), 0.],
            "model": conditions.wind_model, "ramp_duration_s": WIND_RAMP_S,
            "horizontal_speed_bound_m_s": conditions.wind_m_s}
    return {**identity, "jsbsim_version": version("jsbsim"), "dt_s": DT_S, "horizon_s": config.horizon,
            "aircraft_bindings": bindings, "wind": wind,
            "conditions": asdict(conditions), "position_age_compensation": compensate_position_age,
            "wall_s": perf_counter() - started, **result}


def replay_summary(result):
    rows = result.get("aircraft_replays", (result,))
    return {
        "passed": result["execution_validated"],
        "individual": [
            {"drone_id": row["drone_id"], "max_tracking_error_m": row["max_sampled_tracking_error_m"],
             "p95_tracking_error_m": row["p95_sampled_tracking_error_m"],
             "passage_time_error_s": row["sampled_passage_time_error_s"],
             "failed_checks": [name for name, passed in row["checks"].items() if not passed]}
            for row in rows
        ],
        "pairs": result.get("pairs", []),
    }


def planning_samples(rascal, c172):
    rows = []
    for fleet_size in (1, 2, 4):
        for seed in (7, 19, 31):
            snapshots, config = fixtures(rascal, c172, fleet_size, seed)
            result = plan_mission(snapshots, config)
            rows.append({"case": "seed_sweep", "aircraft_count": fleet_size, "seed": seed, "status": result.status,
                         "wall_s": result.timings["total_wall_s"], "search_nodes": result.search_nodes,
                         "candidate_counts": result.counts})
    snapshots, config = fixtures(rascal, c172, 4)
    for name, trial in (
        ("search_budget", replace(config, max_search_nodes=1)),
        ("outside_horizon", replace(config, target=(20000., 20000.))),
    ):
        result = plan_mission(snapshots, trial)
        rows.append({"case": name, "aircraft_count": 4, "seed": trial.seed, "status": result.status,
                     "wall_s": result.timings["total_wall_s"], "search_nodes": result.search_nodes,
                     "candidate_counts": result.counts})
    return rows


def readiness_samples(snapshots, config, result):
    measured = result.timings["total_wall_s"]
    cases = (
        ("nominal_modeled", .5, (), True, True),
        ("late", config.activation_time, (), True, False),
        ("missing_ack", .5, (snapshots[-1].drone_id,), True, False),
        ("replica_disagreement", .5, (), False, False),
        ("measured_desktop", measured, (), True, None),
    )
    rows = []
    for name, delay, missing, available, expected in cases:
        timeline = readiness(snapshots, config, Preparation(missing_ack_ids=missing), delay,
                             replicated=True, plan_available=available and result.validated)
        rows.append({"case": name, "planning_s": delay, "all_ready": timeline["all_ready"],
                     "expected_all_ready": expected, "latest_ready_time_s": timeline["latest_ready_time_s"]})
    return rows


def partial_activation_samples(snapshots, config, plans):
    """Compare nominal and continued-holding paths as offline counterfactuals."""
    times = np.arange(round(config.horizon / config.dt) + 1) * config.dt
    by_id = {plan.drone_id: plan for plan in plans}
    ids = [snapshot.drone_id for snapshot in snapshots]
    nominal = [by_id[identifier].sample_flight(times)[:, :3] for identifier in ids]
    held = [np.column_stack((propagate(s.state, s.speed, 0., times)[:, :2], np.full(len(times), s.altitude)))
            for s in snapshots]
    local = [config.for_drone(identifier) for identifier in ids]
    cases = []
    for active in product((False, True), repeat=len(ids)):
        positions = [fly if activated else hold
                     for fly, hold, activated in zip(nominal, held, active, strict=True)]
        pairs = []
        for i, j in combinations(range(len(ids)), 2):
            speed_sum = local[i].limits.max_speed + local[j].limits.max_speed
            radii = local[i].aircraft_radius + local[j].aircraft_radius
            distances = np.linalg.norm(positions[i] - positions[j], axis=1)
            index = int(np.argmin(distances))
            margin = (distances[index] - radii - speed_sum * config.dt / 2.
                      - config.separation - 2. * config.position_error - speed_sum * config.clock_error)
            pairs.append({"drone_ids": [ids[i], ids[j]], "minimum_sample_time_s": float(times[index]),
                          "margin_after_tracking_and_clock_m": float(margin)})
        cases.append({"activated_ids": [identifier for identifier, flag in zip(ids, active, strict=True) if flag],
                      "minimum_pair_margin_m": min(row["margin_after_tracking_and_clock_m"] for row in pairs),
                      "pairs": pairs})
    return cases


def record_special_case(output, name, snapshots, config, model_runner):
    result = plan_mission(snapshots, config)
    profile = model_runner["rascal_profile"] if len(snapshots) == 1 else None
    document = mission_document(result, config, snapshots, aircraft_profile=profile)
    save(output / f"mission-{name}.json", document)
    row = {"planning_status": result.status, "mission_sha256": document["sha256"]}
    if result.validated:
        replay = run_replay(**model_runner, config=config, plans=result.plans, conditions=CASES["calm"])
        save(output / f"replay-{name}.json", {"mission_sha256": document["sha256"], **replay})
        row.update(replay_summary(replay))
    return row


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-root", type=Path, default=Path("results/jsbsim-models/rascal110"))
    parser.add_argument("--historical-replay", type=Path, help="Unversioned progression replay to adapt for viewing")
    parser.add_argument("--mission", type=Path, help="Matching archive for --historical-replay")
    parser.add_argument("--output", type=Path, required=True, help="New campaign directory or adapted replay JSON file")
    args = parser.parse_args(argv)
    if (args.historical_replay is None) != (args.mission is None):
        parser.error("--historical-replay and --mission must be supplied together")
    if args.historical_replay is not None:
        try:
            report = json.loads(args.historical_replay.read_text(encoding="utf-8"))
            mission = json.loads(args.mission.read_text(encoding="utf-8"))
            save(args.output, historical_view_report(report, mission))
        except (ValueError, KeyError, OSError) as error:
            parser.error(str(error))
        return 0
    if args.output.exists():
        parser.error("output directory already exists")
    try:
        import jsbsim
    except ImportError:
        parser.error("Install the optional JSBSim dependency with .venv/bin/python -m pip install -e '.[trajectory2d,jsbsim]'")
    try:
        verify_model(args.model_root, download=False)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    stock_root = Path(jsbsim.get_default_root_dir())
    rascal, c172 = load_aircraft_profile(RASCAL_PROFILE), load_aircraft_profile(PROFILE_PATH)
    trim, trim_report = solve_trim(jsbsim, args.model_root)
    if not trim_report["verified"]:
        parser.error("Rascal trim did not pass the standalone bench")
    args.output.mkdir(parents=True)
    model_runner = dict(jsbsim=jsbsim, stock_root=stock_root, rascal_root=args.model_root,
                        trim=trim, rascal_profile=rascal)
    summary = {
        "schema": "swarmtraj-jsbsim-progression-v1",
        "scope": "Offline simulation on a desktop with experimental controllers",
        "host": platform.platform(), "jsbsim_version": version("jsbsim"), "rascal_revision": REVISION,
        "rascal_files": {name: digest for name, (_, digest) in FILES.items()},
        "c172_files": {name: hashlib.sha256((stock_root / name).read_bytes()).hexdigest() for name in MODEL_FILES},
        "trim": trim_report, "missions": [], "flights": [],
    }
    for fleet_size in (1, 2, 4):
        snapshots, config = fixtures(rascal, c172, fleet_size)
        planner = plan_mission if fleet_size == 1 else plan_replicated_mission
        result = planner(snapshots, config)
        document = mission_document(result, config, snapshots, aircraft_profile=rascal if fleet_size == 1 else None)
        save(args.output / f"mission-{fleet_size}.json", document)
        summary["missions"].append({"aircraft_count": fleet_size, "sha256": document["sha256"],
                                    "planning_status": result.status, "tracking_limit_m": config.position_error})
        print(f"{fleet_size} aircraft: {result.status}", flush=True)
        if result.validated:
            cases = ({**CASES, "weak_gust": WEAK_GUST, "weak_gust_delayed_position": WEAK_GUST_DELAYED,
                      "weak_gust_delayed_compensated": WEAK_GUST_DELAYED,
                      "gust_delayed_compensated": CASES["gust_delayed_position"]}
                     if fleet_size == 1 else {"calm": CASES["calm"], "gust": CASES["gust"]})
            if fleet_size == 1:
                # Flow directly opposite the frozen initial heading.
                cases["headwind"] = CASES["crosswind"]
            for name, conditions in cases.items():
                wind_heading = math.degrees(snapshots[0].state[2]) + 180. if name == "headwind" else 90.
                try:
                    replay = run_replay(**model_runner, config=config, plans=result.plans, conditions=conditions,
                                        compensate_position_age=name.endswith("_compensated"),
                                        wind_heading_deg=wind_heading)
                except (ValueError, RuntimeError) as error:
                    summary["flights"].append({"aircraft_count": fleet_size, "case": name,
                                               "passed": False, "technical_error": str(error)})
                    print(f"  {name}: {error}", flush=True)
                    continue
                filename = f"replay-{fleet_size}-{name}.json"
                save(args.output / filename, {"mission_sha256": document["sha256"], **replay})
                row = {"aircraft_count": fleet_size, "case": name, "file": filename, **replay_summary(replay)}
                summary["flights"].append(row)
                print(f"  {name}: {'passed' if row['passed'] else 'rejected'}", flush=True)
        if fleet_size == 4:
            summary["simulated_readiness"] = readiness_samples(snapshots, config, result)
            if result.validated:
                summary["partial_activation_pair_checks"] = partial_activation_samples(snapshots, config, result.plans)
    snapshots, config = fixtures(rascal, c172, 1)
    abrupt = replace(snapshots[0], state=(0., 0., -0.2, 0.))
    summary["sharper_turn"] = record_special_case(args.output, "sharper-turn", (abrupt,), config, model_runner)
    snapshots, config = fixtures(rascal, c172, 2)
    closer = replace(snapshots[0], state=(535., 50., 1.6, 0.))
    summary["closer_pair"] = record_special_case(args.output, "closer-pair", (closer, snapshots[1]), config, model_runner)
    summary["planning_samples"] = planning_samples(rascal, c172)
    save(args.output / "summary.json", summary)
    print(f"Evidence written to {args.output / 'summary.json'}", flush=True)
    nominal = [row for row in summary["flights"] if row["case"] == "calm"]
    return 0 if len(nominal) == 3 and all(row["passed"] for row in nominal) else 2


if __name__ == "__main__":
    raise SystemExit(main())
