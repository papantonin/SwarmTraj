"""Run the X8 wind, individual, fleet and model-onboarding simulation campaign."""

import argparse
from contextlib import redirect_stderr
from dataclasses import replace
from io import StringIO
import json
import math
import os
from pathlib import Path

import numpy as np

from benchmark_native_execution import load_document
from jsbsim_aircraft_bindings import SCHEMA, load_bindings
from swarm_sim.trajectory2d import Config, Snapshot, load_aircraft_profile, plan_mission, plan_replicated_mission
from swarm_sim.trajectory2d.obstacles import Obstacle
from swarm_sim.trajectory2d.planning import mission_document
from validate_jsbsim_progression import RASCAL_PROFILE
from validate_jsbsim_rascal import FILES as RASCAL_FILES, verify_model as verify_rascal
from validate_jsbsim_replay import ADAPTERS, main as replay_main, replay_profiles
from validate_jsbsim_x8 import THRUST_LIMIT_N, save


DEFAULT_EXAMPLE = Path("results/jsbsim-replay/x8-rejeu-3d")
DEFAULT_RASCAL_ROOT = Path("results/jsbsim-models/rascal110")
DIRECTIONS = (("tail", 0.), ("head", math.pi), ("cross-right", math.pi / 2.), ("cross-left", -math.pi / 2.))


def wind_cases(initial_heading):
    yield "calm", "--wind-ne", (0., 0.)
    for speed in (1, 3, 5):
        for label, offset in DIRECTIONS:
            angle = initial_heading + offset
            yield f"{label}-{speed}", "--wind-ne", (speed * math.cos(angle), speed * math.sin(angle))
    angle = initial_heading + math.pi / 2.
    for speed in (3, 5):
        yield f"gust-cross-{speed}", "--gust-ne", (speed * math.cos(angle), speed * math.sin(angle))


def replay_metrics(report):
    aircraft = []
    for row in report.get("aircraft_replays", [report]):
        trace = row["trace"]
        aircraft.append({
            "drone_id": row["drone_id"],
            "maximum_tracking_error_m": row["max_sampled_tracking_error_m"],
            "p95_tracking_error_m": row["p95_sampled_tracking_error_m"],
            "maximum_vertical_tracking_error_m": row["max_sampled_vertical_tracking_error_m"],
            "minimum_airspeed_m_s": row["minimum_sampled_airspeed_m_s"],
            "maximum_airspeed_m_s": row["maximum_sampled_airspeed_m_s"],
            "maximum_bank_deg": row["maximum_sampled_bank_deg"],
            "minimum_vertical_speed_m_s": row["minimum_sampled_vertical_speed_m_s"],
            "maximum_vertical_speed_m_s": row["maximum_sampled_vertical_speed_m_s"],
            "maximum_vertical_acceleration_m_s2": row["maximum_sampled_vertical_acceleration_m_s2"],
            "maximum_thrust_acceleration_m_s2": row["maximum_sampled_thrust_acceleration_m_s2"],
            "throttle_clipped_samples": row["clipped_command_samples"]["throttle"],
            "passage_s": row["actual_sampled_passage_s"],
            "passage_time_error_s": row["sampled_passage_time_error_s"],
            "first_sample_s": trace[0]["time_s"], "last_sample_s": trace[-1]["time_s"],
            "obstacles": row["obstacles"],
            **({"wind_estimation": row["wind_estimation"]} if "wind_estimation" in row else {}),
            "failed_checks": [name for name, passed in row["checks"].items() if not passed],
        })
    return {"wind": report["wind"], "checks": report["checks"],
            "horizon_s": report["horizon_s"], "aircraft": aircraft, "pairs": report.get("pairs", [])}


def run_replay(case, mission, bindings, output, *, fleet=False, wind_option="--wind-ne", wind=(0., 0.)):
    target = output / case / "replay"
    expected_hash = json.loads(mission.read_bytes())["sha256"]
    # argparse may read a negative component in scientific notation as an option.
    components = [np.format_float_positional(value, trim="-") for value in wind]
    args = ["--mission", str(mission), "--bindings", str(bindings), "--output", str(target),
            wind_option, *components]
    if fleet:
        args.append("--fleet")
    else:
        identifier, = [row["drone_id"] for row in json.loads(bindings.read_bytes())["aircraft"]]
        args.extend(("--drone-id", str(identifier)))
    row = {"case": case, "mission_sha256": expected_hash,
           "requested_wind": {"option": wind_option, "north_east_m_s": wind}}
    error_output = StringIO()
    try:
        with redirect_stderr(error_output):
            exit_code = replay_main(args)
    except SystemExit as error:
        if error.code != 2:
            raise
        message = error_output.getvalue().strip().splitlines()
        return {**row, "status": "not_replayed", "error": message[-1] if message else str(error)}
    report_path = target / "replay.json"
    report = json.loads(report_path.read_bytes())
    if report["mission_sha256"] != expected_hash or exit_code != (0 if report["execution_validated"] else 2):
        raise RuntimeError(f"Inconsistent replay provenance for {case}")
    return {**row, "status": "validated" if exit_code == 0 else "rejected",
            "report": str(report_path.relative_to(output)), **replay_metrics(report)}


def write_bindings(path, members):
    rows = []
    for identifier, template in members:
        row, root = template
        rows.append({**row, "drone_id": identifier, "root": os.path.relpath(root, path.parent.resolve())})
    save(path, {"schema": SCHEMA, "aircraft": rows})
    return path


def planned_case(case, stage, snapshots, config, members, *, common_profile=None):
    folder = stage / case
    folder.mkdir()
    fleet = len(snapshots) > 1
    planner = plan_replicated_mission if fleet else plan_mission
    result = planner(snapshots, config)
    document = mission_document(result, config, snapshots, aircraft_profile=common_profile)
    mission = folder / "mission.json"
    save(mission, document)
    summary = {"case": case, "mission_sha256": document["sha256"], "planning_status": result.status,
               "planning_reason": result.reason, "mission": str(mission.relative_to(stage)),
               "initial_airspeed_m_s": [snapshot.speed for snapshot in snapshots],
               "descent_angle_deg": config.descent_angle_deg}
    if not result.validated:
        return {**summary, "status": "plan_rejected"}
    bindings = write_bindings(folder / "bindings.json", members)
    return {**summary, **run_replay(case, mission, bindings, stage, fleet=fleet),
            "reference_maximum_bank_deg": [math.degrees(float(np.max(np.abs(plan.flight_states[:, 6]))))
                                           for plan in result.plans]}


def characterize(output, mission, config, snapshots, profile, x8):
    sensitivity = []
    for thrust in (THRUST_LIMIT_N, 10., 7., 5.):
        case = f"thrust-cap-{thrust:g}"
        folder = output / case
        folder.mkdir()
        identifier = snapshots[0].drone_id
        row, root = x8
        binding = write_bindings(folder / "bindings.json", ((identifier, ({**row, "settings": {
            "test_thrust_cap_n": thrust}}, root)),))
        sensitivity.append({**run_replay(case, mission, binding, output), "test_thrust_cap_n": thrust})

    fixture_config = replace(config, horizon=140., max_extra_loiter=55.)
    transitions = []
    for speed, heading in ((16., 0.1), (18., -0.3), (22., 0.6), (23., -0.8), (20., 2.8)):
        base = snapshots[0]
        snapshot = replace(base, speed=speed, state=(*base.state[:2], heading, 0.))
        case = "large-turn" if speed == 20. else f"departure-{speed:g}"
        transitions.append(planned_case(case, output, (snapshot,), fixture_config,
                                        ((base.drone_id, x8),), common_profile=profile))
    return {"thrust_sensitivity": sensitivity, "transitions": transitions}


def fleet_case(output, count, mixed, variant, profiles, models):
    target = (850., 130.)
    if variant == "baseline":
        states = [(-220. * i, (-1.)**i * 120. * i, 0.1, 0.) for i in range(count)]
        cruise = [125. + 4 * i for i in range(count)]
        model_indices = [i % 2 if mixed else 0 for i in range(count)]
    else:
        heading = math.atan2(target[1], target[0])
        states = [(-235. * i * math.cos(heading), -235. * i * math.sin(heading), heading, 0.)
                  for i in range(count)]
        cruise = [120.] * count
        # The faster X8s start in front of the Rascals in the aligned fixture.
        model_indices = [int(mixed and i >= count // 2) for i in range(count)]
    snapshots = tuple(
        Snapshot(i, state, 16. if model_index else 20., 120., altitude)
        for i, (state, altitude, model_index) in enumerate(zip(states, cruise, model_indices, strict=True))
    )
    assignments = tuple((i, profiles[index]) for i, index in enumerate(model_indices))
    config = Config(seed=7, target=target, target_altitude=100., target_radius=25., position_error=10.,
                    approach_routing="tangent", planning_strategy="adaptive", initial_candidates=6, attempts=120,
                    horizon=185., max_extra_loiter=55., descent_angle_deg=3.,
                    obstacles=(Obstacle.cylinder(410., 210., 30., 0., 160.),), aircraft_profiles=assignments)
    members = tuple((i, models[index]) for i, index in enumerate(model_indices))
    return planned_case(f"{'mixed' if mixed else 'x8'}-{count}-{variant}", output, snapshots, config, members)


def binding_probe(output, mission, identifier, x8):
    folder = output / "wrong-profile"
    folder.mkdir()
    row, root = x8
    invalid = write_bindings(folder / "bindings.json", ((identifier, ({**row, "profile_sha256": "0" * 64}, root)),))
    result = run_replay("wrong-profile", mission, invalid, output)
    result["expected_rejection_observed"] = (result["status"] == "not_replayed"
                                             and "different planning profile" in result["error"])
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", type=Path, default=DEFAULT_EXAMPLE / "mission.json")
    parser.add_argument("--bindings", type=Path, default=DEFAULT_EXAMPLE / "bindings.json")
    parser.add_argument("--rascal-root", type=Path, default=DEFAULT_RASCAL_ROOT)
    parser.add_argument("--wind-only", action="store_true", help="Run the same wind matrix for any bound single-aircraft mission")
    parser.add_argument("--output", type=Path, required=True, help="New results directory")
    args = parser.parse_args(argv)
    try:
        import jsbsim

        document, config, plans = load_document(args.mission, allow_aircraft_assignments=True)
        if document["status"] != "validated" or len(plans) != 1:
            raise ValueError("the wind matrix requires a validated single-aircraft mission")
        plan, = plans
        identifiers = (plan.drone_id,)
        profiles = replay_profiles(document, config, identifiers)
        binding = load_bindings(args.bindings, Path(jsbsim.get_default_root_dir()), profiles, ADAPTERS)[plan.drone_id]
        if not args.wind_only and (binding.adapter != "x8_level" or binding.settings or config.aircraft_profiles):
            raise ValueError("the full campaign requires the nominal X8 binding and a common profile")
        args.output.mkdir(parents=True)
        wind_output = args.output / "wind"
        wind_output.mkdir()
        winds = [
            run_replay(case, args.mission, args.bindings, wind_output, wind_option=option, wind=wind)
            for case, option, wind in wind_cases(float(plan.flight_states[0, 4]))
        ]
        summary = {"schema": "swarmtraj-jsbsim-campaign-v1", "frozen_mission_sha256": document["sha256"], "wind": winds}
        required = {"calm_reference_replayed": winds[0]["status"] == "validated",
                    "wind_matrix_completed": all(case["status"] in ("validated", "rejected") for case in winds)}
        if not args.wind_only:
            x8 = binding.record(), binding.root
            snapshots = tuple(Snapshot(**row) for row in document["snapshots"])
            profile = profiles[plan.drone_id]
            individual_output = args.output / "individual"
            individual_output.mkdir()
            individual = characterize(individual_output, args.mission, config, snapshots, profile, x8)
            summary["individual"] = individual
            required["nominal_thrust_replayed"] = individual["thrust_sensitivity"][0]["status"] == "validated"
            required["multiple_individual_starts_replayed"] = sum(
                row["status"] == "validated" for row in individual["transitions"]) >= 2
            rascal_root = args.rascal_root.resolve()
            verify_rascal(rascal_root, download=False)
            rascal_profile = load_aircraft_profile(RASCAL_PROFILE)
            rascal = ({
                "profile_sha256": rascal_profile.sha256, "adapter": "rascal_level", "model": "rascal110",
                "assets": {path: digest for path, (_source, digest) in RASCAL_FILES.items()}, "settings": {},
            }, rascal_root)
            fleet_output = args.output / "fleet"
            fleet_output.mkdir()
            fleets = [
                fleet_case(fleet_output, count, mixed, variant, (profile, rascal_profile), (x8, rascal))
                for count, mixed in ((2, False), (4, False), (4, True)) for variant in ("baseline", "aligned")
            ]
            summary["fleet"] = fleets
            for label in ("x8-2", "x8-4", "mixed-4"):
                required[f"{label}_replayed_with_clearance"] = any(
                    row["status"] == "validated" for row in fleets if row["case"].startswith(label + "-"))
            integration = args.output / "integration"
            integration.mkdir()
            probe = binding_probe(integration, args.mission, plan.drone_id, x8)
            summary["integration"] = probe
            required["wrong_profile_rejected"] = probe["expected_rejection_observed"]
        save(args.output / "summary.json", {**summary, "required_checks": required,
                                           "required_checks_passed": all(required.values())})
    except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as error:
        parser.error(str(error))
    print(f"Campaign summary at {args.output / 'summary.json'}")
    return 0 if all(required.values()) else 2


if __name__ == "__main__":
    raise SystemExit(main())
