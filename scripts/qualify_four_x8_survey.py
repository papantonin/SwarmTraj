"""Qualify four parallel civilian survey strips in offline JSBSim replays."""

import argparse
from itertools import combinations
from pathlib import Path

import numpy as np

import qualify_trajectory_controller as single
import replay_trajectory_controller as replay
from validate_jsbsim_replay import EARTH_EQUATORIAL_RADIUS_M
from swarm_sim.trajectory2d.trajectory_controller import GeodeticOrigin, TimedTrajectory


STRIPS = {1: 0., 2: 120., 3: 240., 4: 360.}
CLOCK = np.arange(round(single.DURATION_S / single.STEP_S) + 1) * single.STEP_S
OBSTACLE_NEU_M = (300., 60., 0.)
OBSTACLE_RADIUS_M = 15.
MIN_SEPARATION_M = 60.
MIN_SURFACE_CLEARANCE_M = 10.
CENTER_SPEED_LIMIT_M_S = 75.


def to_ecef(neu_m, origin_altitude_m):
    """Map the bench's equatorial tangent frame into Earth-fixed coordinates."""
    return np.asarray(neu_m)[..., [2, 1, 0]] + (EARTH_EQUATORIAL_RADIUS_M + origin_altitude_m, 0., 0.)


def validate_controller_identity(trace, wind_compensation, profile_sha256, assets):
    controller = trace["controller"]
    settings = controller["settings"]
    if settings["wind_compensation"] is not wind_compensation:
        raise ValueError("controller wind compensation does not match the requested mode")
    if (controller["adapter"] != replay.MODELS["x8"][0].__name__
            or controller["capability"] != replay.TIMED_TRAJECTORY_CAPABILITY
            or controller["kind"] != "simulation_test_controller"):
        raise ValueError("unexpected timed X8 controller identity")
    if trace["profile"]["sha256"] != profile_sha256 or trace["model_assets_sha256"] != assets:
        raise ValueError("trace profile or model assets do not match the qualification inputs")
    jsbsim_version = trace["jsbsim_version"]
    if not isinstance(jsbsim_version, str) or not jsbsim_version:
        raise ValueError("missing JSBSim version")
    return jsbsim_version, settings


def validate_trace(trace, aircraft_id, strip_east_m, shape, wind_case, canonical):
    """Validate provenance and synchronize observer data in the common local frame."""
    if (trace["model"], trace["shape"], trace["wind_case"]) != ("x8", shape, wind_case):
        raise ValueError("trace case does not match the requested run")
    reference = trace["reference"]
    trajectory = TimedTrajectory(
        reference["aircraft_id"], reference["frame"], GeodeticOrigin(**reference["origin"]),
        reference["time_s"], reference["position_neu_m"],
    )
    if (trajectory.aircraft_id != aircraft_id or trajectory.origin != canonical.origin
            or trajectory.trajectory_sha256 != reference["trajectory_sha256"]):
        raise ValueError("reference identity, digest or common origin mismatch")
    expected = np.asarray(canonical.position_neu_m) + (0., strip_east_m, 0.)
    if (trajectory.time_s != canonical.time_s
            or not np.allclose(trajectory.position_neu_m, expected, rtol=0., atol=1e-8)):
        raise ValueError("reference does not match the prescribed timed strip")

    samples = trace["samples"]
    clock = single.numeric_array([row["time_s"] for row in samples], CLOCK.shape, "sample clock")
    if np.any(np.diff(clock) <= 0.) or not np.allclose(clock, CLOCK, rtol=0., atol=single.CLOCK_TOLERANCE_S):
        raise ValueError("sample clock must cover each elapsed 50 Hz tick")
    positions = single.numeric_array(
        [row["actual_position_neu_m"] for row in samples], expected.shape, "actual positions",
    )
    sampled_reference = single.numeric_array(
        [row["reference_position_neu_m"] for row in samples], expected.shape, "controller reference positions",
    )
    if not np.allclose(sampled_reference, expected, rtol=0., atol=1e-5):
        raise ValueError("controller reference samples are stale or assigned to the wrong strip")
    if np.linalg.norm(positions[0] - expected[0] - (0., 5., 0.)) > replay.INITIAL_OFFSET_TOLERANCE_M:
        raise ValueError("measured initial position must be 5 m east of its strip")
    ecef = single.numeric_array(
        [row["earth_fixed_position_xyz_m"] for row in samples], expected.shape, "Earth-fixed positions",
    )
    projected = to_ecef(positions, canonical.origin.altitude_m)
    # The replay reports geodetic altitude for Up. Its difference from tangent
    # Up stays within 0.1 m over these short equatorial strips.
    if not np.allclose(ecef, projected, rtol=0., atol=(0.1, 1e-8, 1e-8)):
        raise ValueError("Earth-fixed position contradicts local position evidence")
    velocity = single.numeric_array(
        [row["actual_ground_velocity_ned_m_s"] for row in samples], expected.shape, "ground velocities",
    )
    speed = single.numeric_array(
        [row["actual_ground_speed_m_s"] for row in samples], CLOCK.shape, "ground speeds",
    )
    if np.any(speed < 0.) or not np.allclose(speed, np.linalg.norm(velocity, axis=1), rtol=0., atol=1e-8):
        raise ValueError("ground speeds disagree with measured 3D velocity norms")
    chord_speeds = np.linalg.norm(np.diff(ecef, axis=0), axis=1) / np.diff(clock)
    if np.any(chord_speeds == 0.):
        raise ValueError("repeated Earth-fixed position on an advancing clock")
    return clock, ecef, float(chord_speeds.max()), float(speed.max())


def distance_evidence(clock, displacement, *, movers, radius_m, minimum_m, speed_sane):
    center_distance = np.linalg.norm(displacement, axis=1)
    # Average the two endpoint Lipschitz bounds for each actual sample interval.
    interval_bound = np.maximum(
        0., (center_distance[:-1] + center_distance[1:]) / 2.
        - movers * CENTER_SPEED_LIMIT_M_S * np.diff(clock) / 2.,
    ) - radius_m
    measured = center_distance - radius_m
    sample = int(measured.argmin())
    interval = int(interval_bound.argmin())
    return {
        "minimum_sampled_distance_m": float(measured[sample]),
        "minimum_sample_time_s": float(clock[sample]),
        "interval_lower_bound_m": float(interval_bound[interval]),
        "worst_interval_s": clock[interval:interval + 2].tolist(),
        "measured_speed_sanity_passed": speed_sane,
        "passed": bool(speed_sane and measured[sample] >= minimum_m and interval_bound[interval] >= minimum_m),
    }


def run_qualification(
    output_dir, *, shape="straight", wind_case="calm", x8_root=replay.DEFAULT_ROOT, wind_compensation=False,
):
    if shape not in single.SHAPES or wind_case not in single.WIND_CASES:
        raise ValueError("unknown shape or wind case")
    if type(wind_compensation) is not bool:
        raise ValueError("wind_compensation must be a boolean")
    envelope = single.model_envelope("x8")
    canonical = replay.transect_trajectory(replay.MODELS["x8"][2], shape, replay.TIMED_TRAJECTORY_CAPABILITY)
    output_dir.mkdir(parents=True, exist_ok=False)
    (output_dir / "evidence").mkdir()
    single.write_json(output_dir / "limits.json", single.campaign_limits({"x8": envelope}))
    aircraft = []
    tracks = {}
    common_clock = None
    controller_identity = None
    assets = None
    for aircraft_id, strip_east_m in STRIPS.items():
        trace = None
        score = None
        failures = []
        peak_chord_speed = peak_sampled_speed = None
        try:
            if assets is None:
                assets = replay.prepare_model(x8_root, fetch=False)
            trace = replay.run_qualification_trace(
                "x8", shape, wind_case, aircraft_id=aircraft_id, strip_east_m=strip_east_m, x8_root=x8_root,
                wind_compensation=wind_compensation,
            )
            identity = validate_controller_identity(trace, wind_compensation, envelope.profile_sha256, assets)
            score = single.score_trace(trace, wind_case, envelope)
            if score["failures"]["technical"]:
                raise ValueError("incomplete or invalid single-aircraft evidence")
            if score["failures"]["wind"]:
                raise ValueError("wind evidence does not verify the requested schedule")
            clock, positions, peak_chord_speed, peak_sampled_speed = validate_trace(
                trace, aircraft_id, strip_east_m, shape, wind_case, canonical,
            )
            if controller_identity is None:
                controller_identity = identity
            if identity != controller_identity:
                raise ValueError("aircraft controller settings or JSBSim versions disagree")
            if common_clock is None:
                common_clock = clock
            if not np.array_equal(clock, common_clock):
                raise ValueError("aircraft clocks disagree")
            speed_sane = max(peak_chord_speed, peak_sampled_speed) <= CENTER_SPEED_LIMIT_M_S
            tracks[aircraft_id] = (positions, speed_sane)
        except Exception as exc:
            failures.append(f"{type(exc).__name__}: {exc}")
        evidence = f"evidence/x8-{aircraft_id}.json"
        single.write_json(output_dir / evidence, {"trace": trace, "score": score, "failures": failures})
        aircraft.append({
            "aircraft_id": aircraft_id, "strip_east_m": strip_east_m, "evidence": evidence,
            "passed": not failures and score["passed"] and speed_sane,
            "technical_failures": failures, "qualification_failures": None if score is None else score["failures"],
            "peak_ecef_chord_speed_m_s": peak_chord_speed,
            "peak_sampled_ground_speed_m_s": peak_sampled_speed,
        })

    pairs = []
    for first_id, second_id in combinations(STRIPS, 2):
        row = {"aircraft_ids": [first_id, second_id], "passed": False}
        if first_id in tracks and second_id in tracks:
            first, first_sane = tracks[first_id]
            second, second_sane = tracks[second_id]
            row.update(distance_evidence(
                common_clock, first - second, movers=2, radius_m=0.,
                minimum_m=MIN_SEPARATION_M, speed_sane=first_sane and second_sane,
            ))
        else:
            row["failure"] = "missing valid synchronized trace"
        pairs.append(row)

    obstacle_ecef = to_ecef(OBSTACLE_NEU_M, canonical.origin.altitude_m)
    obstacles = []
    for aircraft_id in STRIPS:
        row = {"aircraft_id": aircraft_id, "passed": False}
        if aircraft_id in tracks:
            positions, speed_sane = tracks[aircraft_id]
            row.update(distance_evidence(
                common_clock, positions - obstacle_ecef, movers=1, radius_m=OBSTACLE_RADIUS_M,
                minimum_m=MIN_SURFACE_CLEARANCE_M, speed_sane=speed_sane,
            ))
        else:
            row["failure"] = "missing valid synchronized trace"
        obstacles.append(row)

    complete_pairs = all("interval_lower_bound_m" in row for row in pairs)
    summary = {
        "schema": "swarmtraj-jsbsim-four-x8-survey-v1",
        "shape": shape, "wind_case": wind_case, "wind_compensation": wind_compensation,
        "single_aircraft_limits": "limits.json",
        "obstacle": {"center_neu_m": OBSTACLE_NEU_M, "center_ecef_xyz_m": obstacle_ecef,
                     "origin_altitude_m": canonical.origin.altitude_m,
                     "radius_m": OBSTACLE_RADIUS_M},
        "minimum_pair_center_distance_m": MIN_SEPARATION_M,
        "minimum_obstacle_surface_clearance_m": MIN_SURFACE_CLEARANCE_M,
        "conditional_continuous_center_speed_limit_m_s": CENTER_SPEED_LIMIT_M_S,
        "aircraft": aircraft, "pairs": pairs, "obstacle_clearances": obstacles,
        "global_minimum_sampled_pair": min(pairs, key=lambda row: row["minimum_sampled_distance_m"])
        if complete_pairs else None,
        "global_worst_pair_interval": min(pairs, key=lambda row: row["interval_lower_bound_m"])
        if complete_pairs else None,
        "passed": all(row["passed"] for row in aircraft + pairs + obstacles),
    }
    single.write_json(output_dir / "summary.json", summary)
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", required=True, type=Path, help="new directory for qualification evidence")
    parser.add_argument("--shape", choices=single.SHAPES, default="straight")
    parser.add_argument("--wind-case", choices=single.WIND_CASES, default="calm")
    parser.add_argument("--wind-compensation", action="store_true",
                        help="enable the local wind compensation setting for all four independent replays")
    parser.add_argument("--x8-root", type=Path, default=replay.DEFAULT_ROOT, help="local pinned X8 model cache")
    args = parser.parse_args(argv)
    try:
        summary = run_qualification(
            args.output_dir, shape=args.shape, wind_case=args.wind_case, x8_root=args.x8_root,
            wind_compensation=args.wind_compensation,
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(f"{'PASS' if summary['passed'] else 'FAIL'} {args.output_dir / 'summary.json'}")
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
